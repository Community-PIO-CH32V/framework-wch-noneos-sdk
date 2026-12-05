#!/usr/bin/env python3
"""Maintainer tool for framework-wch-noneos-sdk.

Each chip series is WCH's released SDK plus our patches:

    tag wch/<series>/<version>   WCH's files, normalised (UTF-8, LF), in our folder
                                 layout. An orphan commit; never part of a branch.
    patches/<series>/*.patch     our changes, one concern per patch, the reason in
                                 its message (git format-patch format).
    the branch                   tag + patches, applied and committed. This is
                                 what PlatformIO downloads, so it works as-is.

vendor/manifest.json says, per series, which WCH package and version it is,
where that came from, and which upstream file each of our files is.

Commands
    tag   <series>...   create the baseline tag(s) from the manifest
    check [series...]   verify the tree equals tag + patches (default: all)
    apply <series>...   write tag + patches into the working tree
    diff  <series>      show working tree vs baseline
    record <series> [file...] -m/-F
                        save what differs from tag + patches as the next patch
    update <series> <commit> <version>
                        move to another WCH release: new file list and tag,
                        our patches rebased onto it (stops on a conflict)

Needs git and Python 3.8+. Upstream repositories are cloned without file
contents into .cache/ and fetch only the files that are needed.
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "vendor" / "manifest.json"
PATCHES = ROOT / "patches"
CACHE = ROOT / ".cache" / "upstream"
BINARY_SUFFIXES = {".a", ".o", ".bin", ".lib"}


def git(*args, cwd=ROOT, inp=None, env=None, check=True, retries=1):
    for attempt in range(retries):
        r = subprocess.run(["git", *args], cwd=str(cwd), input=inp, capture_output=True,
                           env={**os.environ, **(env or {})})
        if r.returncode == 0 or not check:
            return r
        if attempt + 1 < retries:
            time.sleep(3 * (attempt + 1))
    raise SystemExit(f"git {' '.join(map(str, args[:4]))} failed:\n{r.stderr.decode(errors='replace')}")


def normalise(path: str, data: bytes) -> bytes:
    """WCH ships GBK and CRLF; we keep UTF-8 and LF. Binaries stay as they are."""
    if Path(path).suffix.lower() in BINARY_SUFFIXES:
        return data
    try:
        text = data.decode("utf-8")
    except UnicodeDecodeError:
        text = data.decode("gb18030")
    if text.startswith("﻿"):
        text = text[1:]
    return text.replace("\r\n", "\n").replace("\r", "\n").encode("utf-8")


def load_manifest():
    return json.loads(MANIFEST.read_text(encoding="utf-8"))


def series_paths(entry):
    return [f["path"] for f in entry["files"]]


# ---------------------------------------------------------------- baselines

def upstream_repo(url: str) -> Path:
    """Blobless clone of an upstream repository, kept in .cache/."""
    dest = CACHE / url.rstrip("/").rsplit("/", 1)[-1]
    if not dest.exists():
        CACHE.mkdir(parents=True, exist_ok=True)
        git("clone", "-q", "--filter=blob:none", "--no-checkout", url, str(dest), retries=3)
    return dest


def fetch_blobs(repo: Path, specs):
    """Read <commit>:<path> objects, fetching all missing blobs in one go."""
    # Trees are present in a blobless clone, so paths resolve to blob ids locally.
    oids = []
    for spec in specs:
        r = git("rev-parse", "--verify", "-q", spec, cwd=repo, env={"GIT_NO_LAZY_FETCH": "1"}, check=False)
        if r.returncode:
            raise SystemExit(f"{repo.name}: {spec} does not exist")
        oids.append(r.stdout.decode().strip())
    for _ in range(3):
        have = git("cat-file", "--batch-check", cwd=repo, inp="\n".join(oids).encode() + b"\n",
                   env={"GIT_NO_LAZY_FETCH": "1"}).stdout.decode().splitlines()
        missing = [l.split()[0] for l in have if l.endswith("missing")]
        if not missing:
            break
        git("-c", "fetch.negotiationAlgorithm=noop", "fetch", "-q", "--no-tags", "--no-write-fetch-head",
            "--filter=blob:none", "origin", *missing, cwd=repo, check=False)
    return [git("cat-file", "blob", o, cwd=repo, env={"GIT_NO_LAZY_FETCH": "1"}).stdout for o in oids]


def baseline_files(name, entry):
    """{our path: normalised WCH content} for one series."""
    src = entry["source"]
    if src["kind"] == "openwch":
        repo = upstream_repo(src["repo"])
        specs = [f"{f.get('commit', src['commit'])}:{f['from']}" for f in entry["files"]]
        datas = fetch_blobs(repo, specs)
    elif src["kind"] == "history":
        specs = [f"{src['commit']}:{f.get('from', f['path'])}" for f in entry["files"]]
        datas = [git("show", s).stdout for s in specs]
    else:
        raise SystemExit(f"{name}: unknown source kind {src['kind']!r}")
    files = {f["path"]: normalise(f["path"], d) for f, d in zip(entry["files"], datas)}
    if src.get("reverse_patches"):
        # The import commit already carried our patches: take them back out.
        files = run_patches(name, files, reverse=True)
    return files


def make_tree(files: dict) -> str:
    """Write a tree holding just these files; return its id."""
    with tempfile.TemporaryDirectory() as tmp:
        env = {"GIT_INDEX_FILE": str(Path(tmp) / "index")}
        info = []
        for path, data in sorted(files.items()):
            oid = git("hash-object", "-w", "--stdin", inp=data).stdout.decode().strip()
            info.append(f"100644 {oid}\t{path}")
        git("update-index", "--add", "--index-info", inp=("\n".join(info) + "\n").encode(), env=env)
        return git("write-tree", env=env).stdout.decode().strip()


def tree_files(treeish: str, paths) -> dict:
    out = {}
    for p in paths:
        r = git("cat-file", "blob", f"{treeish}:{p}", check=False)
        if r.returncode == 0:
            out[p] = r.stdout
    return out


def cmd_tag(args):
    manifest = load_manifest()
    for name in args.series:
        entry = manifest["series"][name]
        tag = entry["tag"]
        if git("rev-parse", "-q", "--verify", f"refs/tags/{tag}", check=False).returncode == 0 and not args.force:
            print(f"{tag} exists (use --force to recreate)")
            continue
        files = baseline_files(name, entry)
        tree = make_tree(files)
        src = entry["source"]
        msg = [f"{entry['package']} {entry['version']}: WCH's files for {name}", "",
               f"Package:   {entry['package']} {entry['version']}",
               f"Download:  {entry['page']}", f"           {entry['page_en']}"]
        if src["kind"] == "openwch":
            msg += [f"Taken from {src['repo']} at {src['commit']}"]
            held = [f for f in entry["files"] if "commit" in f]
            for f in held:
                msg += [f"  {f['path']}: from {f['commit']} ({f.get('note', 'other release')})"]
        else:
            msg += [f"Taken from this repository at {src['commit']}" +
                    (", with patches/" + name + " reversed" if src.get("reverse_patches") else ""),
                    src.get("note", "")]
        msg += ["", "Normalised to UTF-8 and LF line endings. Nothing else is changed."]
        commit = git("commit-tree", tree, "-m", "\n".join(msg).strip() + "\n",
                     env={"GIT_AUTHOR_NAME": "WCH SDK import", "GIT_AUTHOR_EMAIL": "noreply@wch.cn",
                          "GIT_COMMITTER_NAME": "WCH SDK import", "GIT_COMMITTER_EMAIL": "noreply@wch.cn"}
                     ).stdout.decode().strip()
        git("tag", "-a", *(["-f"] if args.force else []), tag, commit,
            "-m", f"{name}: {entry['package']} {entry['version']}")
        print(f"{tag} -> {commit[:10]} ({len(files)} files)")


# ---------------------------------------------------------------- patches

def patch_files(name):
    d = PATCHES / name
    return sorted(d.glob("*.patch")) if d.is_dir() else []


def run_patches(name, files: dict, reverse=False) -> dict:
    """Apply (or reverse) a series' patches to {path: content}; return the result."""
    patches = patch_files(name)
    if not patches:
        return dict(files)
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        git("init", "-q", str(tmp))
        # Never let a user's core.autocrlf turn our LF files into CRLF.
        git("config", "core.autocrlf", "false", cwd=tmp)
        git("config", "core.eol", "lf", cwd=tmp)
        for path, data in files.items():
            (tmp / path).parent.mkdir(parents=True, exist_ok=True)
            (tmp / path).write_bytes(data)
        for p in (reversed(patches) if reverse else patches):
            r = git("apply", *(["-R"] if reverse else []), "--whitespace=nowarn", str(p), cwd=tmp, check=False)
            if r.returncode:
                raise SystemExit(f"{p.relative_to(ROOT)} does not apply{' in reverse' if reverse else ''}:\n"
                                 f"{r.stderr.decode(errors='replace')}")
        return {path: (tmp / path).read_bytes() for path in files if (tmp / path).exists()}


def expected(name, entry):
    base = tree_files(entry["tag"], series_paths(entry))
    if not base:
        raise SystemExit(f"{name}: tag {entry['tag']} missing — run 'tag {name}' or fetch tags")
    return run_patches(name, base)


def cmd_check(args):
    manifest = load_manifest()
    names = args.series or list(manifest["series"])
    bad = 0
    for name in names:
        entry = manifest["series"][name]
        want = expected(name, entry)
        diffs = [p for p in series_paths(entry)
                 if want.get(p) != ((ROOT / p).read_bytes() if (ROOT / p).exists() else None)]
        status = "ok" if not diffs else f"{len(diffs)} file(s) differ"
        print(f"{name:10} {entry['tag']:28} {len(patch_files(name)):2} patches  {status}")
        for p in diffs[:20]:
            print(f"    {p}")
        bad += bool(diffs)
    if bad:
        raise SystemExit(f"{bad} series do not match tag + patches")


def cmd_apply(args):
    manifest = load_manifest()
    for name in args.series:
        entry = manifest["series"][name]
        for path, data in expected(name, entry).items():
            (ROOT / path).parent.mkdir(parents=True, exist_ok=True)
            (ROOT / path).write_bytes(data)
        print(f"{name}: {entry['tag']} + {len(patch_files(name))} patches written")


def cmd_record(args):
    """Save what differs from tag + patches as the series' next patch."""
    entry = load_manifest()["series"][args.series]
    want = expected(args.series, entry)
    only = {Path(p).as_posix() for p in args.paths}
    changed = {p: (ROOT / p).read_bytes() for p in series_paths(entry)
               if (not only or p in only)
               and (ROOT / p).exists() and (ROOT / p).read_bytes() != want.get(p)}
    if not changed:
        raise SystemExit(f"{args.series}: nothing differs from {entry['tag']} + patches")
    msg = Path(args.file).read_text(encoding="utf-8") if args.file else args.message
    if not msg:
        raise SystemExit("give the reason with -m or -F")
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        git("init", "-q", str(tmp))
        for k, v in (("core.autocrlf", "false"), ("core.eol", "lf"), ("user.name", "Community-PIO-CH32V"),
                     ("user.email", "noreply@github.com")):
            git("config", k, v, cwd=tmp)
        for path, data in want.items():
            (tmp / path).parent.mkdir(parents=True, exist_ok=True)
            (tmp / path).write_bytes(data)
        git("add", "-A", cwd=tmp)
        git("commit", "-q", "-m", "base", cwd=tmp)
        for path, data in changed.items():
            (tmp / path).write_bytes(data)
        git("add", "-A", cwd=tmp)
        git("commit", "-q", "-F", "-", cwd=tmp, inp=msg.encode("utf-8"))
        number = max((int(p.name[:4]) for p in patch_files(args.series) if p.name[:4].isdigit()), default=0) + 1
        out = PATCHES / args.series
        out.mkdir(parents=True, exist_ok=True)
        name = git("format-patch", "-1", "--zero-commit", "--no-signature", "--no-stat",
                   f"--start-number={number}", "-o", str(out), cwd=tmp).stdout.decode().strip()
    print(f"{Path(name).relative_to(ROOT)}: {', '.join(changed)}")


def scratch_repo(path: Path):
    git("init", "-q", str(path))
    for k, v in (("core.autocrlf", "false"), ("core.eol", "lf"), ("user.name", "Community-PIO-CH32V"),
                 ("user.email", "noreply@github.com"), ("am.keepcr", "false")):
        git("config", k, v, cwd=path)


def commit_files(repo: Path, files: dict, message: str):
    """Make the work tree exactly `files` and commit it."""
    git("rm", "-r", "-q", "--ignore-unmatch", ".", cwd=repo)  # index and work tree
    for path, data in files.items():
        (repo / path).parent.mkdir(parents=True, exist_ok=True)
        (repo / path).write_bytes(data)
    git("add", "-A", cwd=repo)
    git("commit", "-q", "--allow-empty", "-m", message, cwd=repo)


def new_file_list(entry, repo: Path, commit: str):
    """Map the files of a new upstream release onto our paths, like the old one."""
    tree = {}
    for line in git("ls-tree", "-r", commit, cwd=repo).stdout.decode("utf-8", "replace").splitlines():
        meta, path = line.split("\t", 1)
        tree[path] = meta.split()[2]
    by_dir = {}
    for p in tree:
        by_dir.setdefault(p.rsplit("/", 1)[0], []).append(p)
    files, notes = [], []
    dir_map = {}
    for f in entry["files"]:
        up, ours = f["from"], f["path"]
        dir_map.setdefault(up.rsplit("/", 1)[0], set()).add(ours.rsplit("/", 1)[0])
        if up in tree:
            files.append({"path": ours, "from": up})
            continue
        same = [p for p in by_dir.get(up.rsplit("/", 1)[0], []) if p.rsplit("/", 1)[1].lower() == up.rsplit("/", 1)[1].lower()]
        if same:
            files.append({"path": ours, "from": same[0]})
            notes.append(f"renamed upstream: {up} -> {same[0]}")
        else:
            notes.append(f"gone upstream, removed: {ours}")
    known = {f["from"] for f in files} | {f["from"] for f in entry["files"]}
    for up_dir, our_dirs in sorted(dir_map.items()):
        # only folders that map 1:1 (not Startup or an example's User/ folder)
        if len(our_dirs) != 1 or up_dir.endswith("/Startup") or up_dir.endswith("/User"):
            continue
        our_dir = next(iter(our_dirs))
        for p in sorted(by_dir.get(up_dir, [])):
            if p not in known and not p.lower().endswith(".ld"):
                files.append({"path": f"{our_dir}/{p.rsplit('/', 1)[1]}", "from": p})
                notes.append(f"new upstream, added: {our_dir}/{p.rsplit('/', 1)[1]}")
    return files, notes


def export_patches(name, repo: Path, base: str):
    """Write the commits after `base` in `repo` as patches/<name>/."""
    out = PATCHES / name
    for p in patch_files(name):
        p.unlink()
    count = int(git("rev-list", "--count", f"{base}..HEAD", cwd=repo).stdout.decode().strip())
    if count:
        out.mkdir(parents=True, exist_ok=True)
        git("format-patch", "-q", "--zero-commit", "--no-signature", "--no-stat", "-o", str(out), base, cwd=repo)
    return count


def write_series(name, entry, old_paths=()):
    """Write tag + patches into the tree; delete files the series no longer has."""
    want = expected(name, entry)
    for path, data in want.items():
        (ROOT / path).parent.mkdir(parents=True, exist_ok=True)
        (ROOT / path).write_bytes(data)
    for path in set(old_paths) - set(want):
        if (ROOT / path).exists():
            (ROOT / path).unlink()


def cmd_update(args):
    manifest = load_manifest()
    entry = manifest["series"][args.series]
    if args.resume:
        repo = Path(args.resume)
        if (repo / ".git" / "rebase-merge").exists() or (repo / ".git" / "rebase-apply").exists():
            raise SystemExit(f"{repo}: the rebase is not finished (resolve, 'git add', 'git rebase --continue')")
        n = export_patches(args.series, repo, "new-release")
        write_series(args.series, entry, json.loads((repo / ".git" / "old-paths.json").read_text()))
        print(f"{args.series}: {n} patches exported from {repo}; run 'check {args.series}' and build")
        return
    src = entry["source"]
    if src["kind"] != "openwch":
        raise SystemExit(f"{args.series}: source kind {src['kind']!r} has no upstream history to update from")
    up = upstream_repo(src["repo"])
    git("fetch", "-q", "--filter=blob:none", "origin", cwd=up, retries=3)
    commit = git("rev-parse", "--verify", f"{args.commit}^{{commit}}", cwd=up).stdout.decode().strip()
    old_entry = json.loads(json.dumps(entry))
    old_paths = series_paths(old_entry)
    old_files = tree_files(old_entry["tag"], old_paths)
    files, notes = new_file_list(entry, up, commit)
    for n in notes:
        print("  " + n)
    entry.update(version=args.version, tag=f"wch/{args.series}/{args.version}", files=files)
    entry["source"]["commit"] = commit
    MANIFEST.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8", newline="\n")
    cmd_tag(argparse.Namespace(series=[args.series], force=args.force))
    new_files = tree_files(entry["tag"], series_paths(entry))

    repo = Path(tempfile.mkdtemp(prefix=f"wch-{args.series}-"))
    scratch_repo(repo)
    (repo / ".git" / "old-paths.json").write_text(json.dumps(old_paths))
    commit_files(repo, old_files, f"{old_entry['tag']}")
    git("tag", "old-release", cwd=repo)
    patches = patch_files(args.series)
    if patches:
        r = git("am", "-q", "--whitespace=nowarn", *map(str, patches), cwd=repo, check=False)
        if r.returncode:
            raise SystemExit(f"patches do not apply to {old_entry['tag']} (run 'check' first):\n{r.stderr.decode()}")
    git("branch", "patched", cwd=repo)
    git("checkout", "-q", "old-release", cwd=repo)
    commit_files(repo, new_files, entry["tag"])
    git("tag", "new-release", cwd=repo)
    git("checkout", "-q", "patched", cwd=repo)
    r = git("rebase", "-q", "--onto", "new-release", "old-release", cwd=repo, check=False)
    if r.returncode:
        status = git("status", "--short", cwd=repo).stdout.decode()
        current = (repo / ".git" / "rebase-merge" / "message")
        subject = current.read_text(encoding="utf-8").splitlines()[0] if current.exists() else "?"
        print(f"\nPatch '{subject}' conflicts with {entry['tag']}:\n{status}")
        print(f"Resolve in {repo} ('git add', 'git rebase --continue'; 'git rebase --skip' if WCH fixed it),\n"
              f"then: python tools/wch_sdk.py update {args.series} --resume {repo}")
        raise SystemExit(1)
    n = export_patches(args.series, repo, "new-release")
    write_series(args.series, entry, old_paths)
    dropped = len(patches) - n
    print(f"{args.series}: {old_entry['tag']} -> {entry['tag']}, {n} patches"
          + (f" ({dropped} no longer needed, dropped)" if dropped else ""))


def cmd_diff(args):
    entry = load_manifest()["series"][args.series]
    sys.exit(subprocess.call(["git", "diff", entry["tag"], "--", *series_paths(entry)], cwd=str(ROOT)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("tag"); p.add_argument("series", nargs="+"); p.add_argument("--force", action="store_true")
    p.set_defaults(fn=cmd_tag)
    p = sub.add_parser("check"); p.add_argument("series", nargs="*"); p.set_defaults(fn=cmd_check)
    p = sub.add_parser("apply"); p.add_argument("series", nargs="+"); p.set_defaults(fn=cmd_apply)
    p = sub.add_parser("diff"); p.add_argument("series"); p.set_defaults(fn=cmd_diff)
    p = sub.add_parser("record"); p.add_argument("series")
    p.add_argument("paths", nargs="*", help="only these files (default: every changed file of the series)")
    p.add_argument("-m", "--message"); p.add_argument("-F", "--file")
    p.set_defaults(fn=cmd_record)
    p = sub.add_parser("update", help="move a series to another WCH release, rebasing our patches")
    p.add_argument("series"); p.add_argument("commit", nargs="?", help="upstream commit or ref")
    p.add_argument("version", nargs="?", help="release name for the tag, e.g. V3.2")
    p.add_argument("--resume", metavar="REPO", help="export after resolving a conflict in REPO")
    p.add_argument("--force", action="store_true", help="recreate the tag if it exists")
    p.set_defaults(fn=cmd_update)
    args = ap.parse_args()
    if args.cmd == "update" and not args.resume and not (args.commit and args.version):
        ap.error("update needs <commit> <version> (or --resume)")
    args.fn(args)


if __name__ == "__main__":
    main()
