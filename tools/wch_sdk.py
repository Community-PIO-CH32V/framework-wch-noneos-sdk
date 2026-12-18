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

The tags are only a cache of what the manifest describes: a clone without them
builds a missing tag from WCH's repository (or this repository's history) on
first use. The tags are deterministic, so a rebuilt one has the same id as the
original.

Needs git and Python 3.8+. Upstream repositories are cloned without file
contents into .cache/ and fetch only the files that are needed.
"""
import argparse
import hashlib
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


# Set by git for hooks and the like; they would point our commands (also those
# in temporary repositories) at the caller's repository or index.
GIT_LOCATION_VARS = ("GIT_DIR", "GIT_WORK_TREE", "GIT_INDEX_FILE", "GIT_OBJECT_DIRECTORY",
                     "GIT_ALTERNATE_OBJECT_DIRECTORIES", "GIT_COMMON_DIR", "GIT_NAMESPACE", "GIT_PREFIX")


def clean_env(extra=None):
    env = {k: v for k, v in os.environ.items() if k not in GIT_LOCATION_VARS}
    env.update(extra or {})
    return env


def git(*args, cwd=ROOT, inp=None, env=None, check=True, retries=1):
    for attempt in range(retries):
        r = subprocess.run(["git", *args], cwd=str(cwd), input=inp, capture_output=True, env=clean_env(env))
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


def is_text(path: str) -> bool:
    return Path(path).suffix.lower() not in BINARY_SUFFIXES


def from_tree(path: str, data: bytes) -> bytes:
    """A working tree file in the form of tags and patches (LF). The repository
    stores LF; a checkout with core.autocrlf has CRLF, which is the same."""
    return data.replace(b"\r\n", b"\n") if is_text(path) else data


def load_manifest():
    return json.loads(MANIFEST.read_text(encoding="utf-8"))


def save_manifest(manifest):
    with MANIFEST.open("w", encoding="utf-8", newline="\n") as f:
        f.write(json.dumps(manifest, indent=2) + "\n")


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


def ensure_commits(repo: Path, commits):
    """A cached clone (or a CI cache restored from an older manifest) may not
    have a newer commit yet: fetch it."""
    missing = [c for c in set(commits) if git("cat-file", "-e", f"{c}^{{commit}}", cwd=repo,
                                               env={"GIT_NO_LAZY_FETCH": "1"}, check=False).returncode]
    if missing:
        git("fetch", "-q", "--filter=blob:none", "--no-tags", "origin", cwd=repo, retries=3)
        for c in missing:
            if git("cat-file", "-e", f"{c}^{{commit}}", cwd=repo, env={"GIT_NO_LAZY_FETCH": "1"}, check=False).returncode:
                git("fetch", "-q", "--filter=blob:none", "--no-tags", "origin", c, cwd=repo, retries=3)


def fetch_blobs(repo: Path, specs):
    """Read <commit>:<path> objects, fetching all missing blobs in one go."""
    ensure_commits(repo, [s.split(":", 1)[0] for s in specs])
    # Trees are present in a blobless clone, so paths resolve to blob ids locally.
    oids = []
    for spec in specs:
        r = git("rev-parse", "--verify", "-q", spec, cwd=repo, env={"GIT_NO_LAZY_FETCH": "1"}, check=False)
        if r.returncode:
            raise SystemExit(f"{repo.name}: {spec} does not exist")
        oids.append(r.stdout.decode().strip())
    # Fetch every blob in one request. (Asking which ones are missing with
    # lazy fetching off fails on some git versions instead of saying
    # "missing"; blobs that are already here cost almost nothing.)
    git("-c", "fetch.negotiationAlgorithm=noop", "fetch", "-q", "--no-tags", "--no-write-fetch-head",
        "--filter=blob:none", "origin", *sorted(set(oids)), cwd=repo, retries=3)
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


def fingerprint(entry) -> str:
    """What a tag is built from. Kept in the tag, so a cached tag that no longer
    matches the manifest (source or file list changed, same release name) is
    rebuilt instead of trusted."""
    data = json.dumps({"source": entry["source"], "files": entry["files"]}, sort_keys=True)
    return hashlib.sha256(data.encode("utf-8")).hexdigest()[:16]


def tag_fingerprint(tag):
    text = git("tag", "-l", "--format=%(contents)", tag).stdout.decode("utf-8", "replace")
    for line in text.splitlines():
        if line.startswith("Manifest: "):
            return line.split(": ", 1)[1].strip()
    return None


def cmd_tag(args):
    manifest = load_manifest()
    for name in args.series:
        build_tag(name, manifest["series"][name], args.force)


def build_tag(name, entry, force=False):
    """Create the tag of one series entry (also one not saved in the manifest yet)."""
    tag = entry["tag"]
    exists = git("rev-parse", "-q", "--verify", f"refs/tags/{tag}", check=False).returncode == 0
    if exists and not force:
        if tag_fingerprint(tag) == fingerprint(entry):
            print(f"{tag} exists (use --force to recreate)")
            return
        print(f"{tag} doesn't match the manifest, rebuilding it")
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
    # Fixed names and WCH's commit date: everyone who rebuilds the tag from
    # the manifest gets the same objects, so a tag can be checked by its id.
    date = (git("show", "-s", "--format=%cI", src["commit"], cwd=upstream_repo(src["repo"])).stdout.decode().strip()
            if src["kind"] == "openwch" else "2000-01-01T00:00:00Z")
    ident = {"GIT_AUTHOR_NAME": "WCH SDK import", "GIT_AUTHOR_EMAIL": "noreply@wch.cn", "GIT_AUTHOR_DATE": date,
             "GIT_COMMITTER_NAME": "WCH SDK import", "GIT_COMMITTER_EMAIL": "noreply@wch.cn",
             "GIT_COMMITTER_DATE": date}
    commit = git("commit-tree", tree, "-m", "\n".join(msg).strip() + "\n", env=ident).stdout.decode().strip()
    git("tag", "-a", "-f", tag, commit,
        "-m", f"{name}: {entry['package']} {entry['version']}\n\nManifest: {fingerprint(entry)}", env=ident)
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
        # Everything left, also files a patch creates (e.g. one WCH dropped that we keep).
        return {f.relative_to(tmp).as_posix(): f.read_bytes()
                for f in tmp.rglob("*") if f.is_file() and ".git" not in f.relative_to(tmp).parts}


def ensure_tag(name, entry):
    """The tags are only a cache: a clone without them (e.g. a pull request's
    target repository) rebuilds a missing one from WCH's repository, as the
    manifest describes it."""
    if git("rev-parse", "-q", "--verify", f"refs/tags/{entry['tag']}", check=False).returncode:
        print(f"{name}: tag {entry['tag']} missing, building it from {entry['source'].get('repo', 'the manifest')}")
        cmd_tag(argparse.Namespace(series=[name], force=False))
    elif tag_fingerprint(entry["tag"]) != fingerprint(entry):
        print(f"{name}: tag {entry['tag']} doesn't match the manifest, rebuilding it")
        cmd_tag(argparse.Namespace(series=[name], force=True))


def owned_paths(name, entry):
    """The manifest's paths and every path a patch touches, also one a later
    patch deletes again: if such a file turns up in the tree, it is noticed."""
    paths = set(series_paths(entry))
    for p in patch_files(name):
        for line in p.read_text(encoding="utf-8", errors="replace").splitlines():
            if line.startswith(("--- a/", "+++ b/")):
                paths.add(line[6:].rstrip("\t").rstrip())
    return sorted(paths)


def expected(name, entry):
    ensure_tag(name, entry)
    base = tree_files(entry["tag"], series_paths(entry))
    if not base:
        raise SystemExit(f"{name}: tag {entry['tag']} has none of the manifest's files")
    return run_patches(name, base)


def cmd_check(args):
    manifest = load_manifest()
    names = args.series or list(manifest["series"])
    bad = 0
    for name in names:
        entry = manifest["series"][name]
        want = expected(name, entry)
        diffs = [p for p in sorted(set(owned_paths(name, entry)) | set(want))
                 if want.get(p) != (from_tree(p, (ROOT / p).read_bytes()) if (ROOT / p).exists() else None)]
        status = "ok" if not diffs else f"{len(diffs)} file(s) differ"
        print(f"{name:10} {entry['tag']:32} {len(patch_files(name)):2} patches  {status}")
        for p in diffs[:20]:
            print(f"    {p}")
        bad += bool(diffs)
    if bad:
        raise SystemExit(f"{bad} series do not match tag + patches")


def cmd_apply(args):
    manifest = load_manifest()
    for name in args.series:
        entry = manifest["series"][name]
        write_series(name, entry, owned_paths(name, entry))
        print(f"{name}: {entry['tag']} + {len(patch_files(name))} patches written")


def cmd_record(args):
    """Save what differs from tag + patches as the series' next patch."""
    entry = load_manifest()["series"][args.series]
    want = expected(args.series, entry)
    only = {Path(p).as_posix() for p in args.paths}
    changed = {}  # path: new content, None = deleted
    for p in sorted(set(owned_paths(args.series, entry)) | set(want)):
        if only and p not in only:
            continue
        now = from_tree(p, (ROOT / p).read_bytes()) if (ROOT / p).exists() else None
        if now != want.get(p):
            changed[p] = now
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
            if data is None:
                (tmp / path).unlink()
            else:
                (tmp / path).parent.mkdir(parents=True, exist_ok=True)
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


def foreign_files(paths, old_paths, want=None):
    """Paths the series takes over that hold a file it didn't have: one of the
    repository's own, or one created meanwhile. Files equal to `want` are fine."""
    old = set(old_paths)
    return [p for p in sorted(paths) if p not in old and (ROOT / p).exists()
            and (want is None or from_tree(p, (ROOT / p).read_bytes()) != want.get(p))]


def write_series(name, entry, old_paths=(), guard=None):
    """Write tag + patches into the tree; delete files the series no longer has.
    With guard (the update's scratch repository), refuse to overwrite a file
    the series didn't have before."""
    want = expected(name, entry)
    if guard:
        foreign = foreign_files(want, old_paths, want)
        if foreign:
            raise SystemExit(f"{name}: the new release has files where the tree already has others (not part of "
                             f"the series before). Move them away, then run\n"
                             f"  python tools/wch_sdk.py update {name} --resume {guard}\n  " + "\n  ".join(foreign))
    for path, data in want.items():
        (ROOT / path).parent.mkdir(parents=True, exist_ok=True)
        (ROOT / path).write_bytes(data)
    for path in set(old_paths) - set(want):
        if (ROOT / path).exists():
            (ROOT / path).unlink()


def tree_state(paths):
    """Hashes of the series' files in the tree, to notice edits during an update."""
    return {p: hashlib.sha256((ROOT / p).read_bytes()).hexdigest() if (ROOT / p).exists() else None
            for p in sorted(paths)}


def cmd_update(args):
    manifest = load_manifest()
    entry = manifest["series"][args.series]
    if args.resume:
        repo = Path(args.resume)
        if (repo / ".git" / "rebase-merge").exists() or (repo / ".git" / "rebase-apply").exists():
            raise SystemExit(f"{repo}: the rebase is not finished (resolve, 'git add', 'git rebase --continue')")
        old_paths = json.loads((repo / ".git" / "old-paths.json").read_text())
        if tree_state(old_paths) != json.loads((repo / ".git" / "tree-state.json").read_text()):
            raise SystemExit(f"{args.series}: the series' files changed since the update started; "
                             f"they would be overwritten. Undo them (or record them after the update).")
        n = export_patches(args.series, repo, "new-release")
        write_series(args.series, entry, old_paths, guard=repo)
        print(f"{args.series}: {n} patches exported from {repo}; run 'check {args.series}' and build")
        return
    src = entry["source"]
    if src["kind"] != "openwch":
        raise SystemExit(f"{args.series}: source kind {src['kind']!r} has no upstream history to update from")
    if not args.commit or not args.version:
        raise SystemExit("update needs <commit> and <version> (or --resume REPO)")
    # The tree is rewritten from tag + patches at the end: edits that aren't
    # patches yet would be lost.
    old_entry = json.loads(json.dumps(entry))
    # Every path the series owns now (manifest, patches, their result); all of
    # these are cleaned up if gone after. Snapshot first: an edit made while
    # the update runs is noticed before anything is written.
    want = expected(args.series, old_entry)
    old_paths = sorted(set(owned_paths(args.series, old_entry)) | set(want))
    start_state = tree_state(old_paths)
    unrecorded = [p for p in old_paths
                  if want.get(p) != (from_tree(p, (ROOT / p).read_bytes()) if (ROOT / p).exists() else None)]
    if unrecorded:
        raise SystemExit(f"{args.series}: files differ from {old_entry['tag']} + patches; save them with "
                         f"'record' (or undo them) first:\n  " + "\n  ".join(unrecorded))
    up = upstream_repo(src["repo"])
    git("fetch", "-q", "--filter=blob:none", "origin", cwd=up, retries=3)
    commit = git("rev-parse", "--verify", f"{args.commit}^{{commit}}", cwd=up).stdout.decode().strip()
    old_files = tree_files(old_entry["tag"], series_paths(old_entry))

    # Replay the current patches first: nothing is changed if that fails.
    repo = Path(tempfile.mkdtemp(prefix=f"wch-{args.series}-"))
    scratch_repo(repo)
    (repo / ".git" / "old-paths.json").write_text(json.dumps(old_paths))
    (repo / ".git" / "tree-state.json").write_text(json.dumps(start_state))
    commit_files(repo, old_files, f"{old_entry['tag']}")
    git("tag", "old-release", cwd=repo)
    patches = patch_files(args.series)
    if patches:
        r = git("am", "-q", "--whitespace=nowarn", *map(str, patches), cwd=repo, check=False)
        if r.returncode:
            raise SystemExit(f"patches do not apply to {old_entry['tag']}:\n{r.stderr.decode()}")
    git("branch", "patched", cwd=repo)

    files, notes = new_file_list(entry, up, commit)
    for n in notes:
        print("  " + n)
    foreign = foreign_files([f["path"] for f in files], old_paths)
    if foreign:
        raise SystemExit(f"{args.series}: the new release has files where the tree already has others (not part "
                         f"of the series); nothing was changed. Move or rename them first:\n  " + "\n  ".join(foreign))
    entry.update(version=args.version, tag=f"wch/{args.series.lower()}/{args.version}", files=files)
    entry["source"]["commit"] = commit
    build_tag(args.series, entry, args.force)  # before the manifest names it: a failure changes nothing
    save_manifest(manifest)
    new_files = tree_files(entry["tag"], series_paths(entry))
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
    if tree_state(old_paths) != start_state:
        raise SystemExit(f"{args.series}: files changed while the update ran; nothing was written to them. "
                         f"Undo the change, then: python tools/wch_sdk.py update {args.series} --resume {repo}")
    n = export_patches(args.series, repo, "new-release")
    write_series(args.series, entry, old_paths, guard=repo)
    dropped = len(patches) - n
    print(f"{args.series}: {old_entry['tag']} -> {entry['tag']}, {n} patches"
          + (f" ({dropped} no longer needed, dropped)" if dropped else ""))


def cmd_diff(args):
    entry = load_manifest()["series"][args.series]
    ensure_tag(args.series, entry)
    sys.exit(subprocess.call(["git", "diff", "--ignore-cr-at-eol", entry["tag"], "--", *owned_paths(args.series, entry)],
                             cwd=str(ROOT), env=clean_env()))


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
