# Maintaining the SDKs

Every chip series in `Core/`, `Debug/`, `Peripheral/`, `Startup/` and `System/`
is **WCH's release plus our patches**, and the branch holds the result with
the patches applied. PlatformIO uses this repository as it is; nothing has to
run before a build.

| What | Where |
|---|---|
| WCH's files, untouched apart from UTF-8 and LF | tag `wch/<series>/<version>` (one orphan commit per release, not on any branch) |
| Our changes, one concern each, with the reason | `patches/<series>/NNNN-*.patch` (`git format-patch` format) |
| Which WCH package and version each series is, and which WCH file each of ours is | `vendor/manifest.json` |
| The tool | `tools/wch_sdk.py` |
| What each patch is for, at a glance | `docs/INVENTORY.md` |

The baseline tags are only a cache: a missing or outdated one is built from
the manifest on first use (WCH's GitHub repository, or this repository's
history for ch32v205 and ch57x), about a minute for all series and seconds
afterwards. Fetching them (`git fetch origin 'refs/tags/wch/*:refs/tags/wch/*'`)
is optional. GitHub Actions runs `check` on every push and pull request
(`.github/workflows/check.yml`).

## Checking

```
python tools/wch_sdk.py check            # all series
python tools/wch_sdk.py check ch32v30x   # one
```

`check` rebuilds each series from its tag plus its patches and compares with
the working tree. It fails if any file was edited without a patch.

## Changing a vendor file

1. Edit the file.
2. Turn the change into a patch with a message that says **why**, e.g.

   ```
   python tools/wch_sdk.py diff ch32v30x > /tmp/all.diff   # everything vs WCH
   ```

   Simplest is a scratch commit and `git format-patch -1 -o patches/ch32v30x`,
   then renumber the file to follow the existing ones. One patch per concern;
   a change that touches several series gets one patch per series.
3. `python tools/wch_sdk.py check ch32v30x` must pass.
4. Add the patch to `docs/INVENTORY.md`.

## Updating a series to a new WCH release

1. Find the release in WCH's GitHub mirror (`github.com/openwch/<chip>`;
   commit messages name the release).
2. `python tools/wch_sdk.py update <series> <commit> <version>`, e.g.
   `update ch32v30x 39c03f8 V3.2`. It
   - maps the release's files onto ours (new files in the same folders are
     added, vanished ones removed, held-back files move to the release),
   - updates `vendor/manifest.json` and creates the tag
     `wch/<series>/<version>`,
   - rebases our patches from the old release onto the new one (`git am`
     onto the old tag, `git rebase --onto` the new one) and writes the result.
   A patch that WCH made unnecessary is dropped. If one conflicts, the tool
   stops and names the scratch repository: resolve there, `git add`,
   `git rebase --continue` (or `--skip` if WCH fixed it), then
   `update <series> --resume <repo>`.
3. Read `git diff wch/<series>/<old> wch/<series>/<new>` for what WCH changed,
   `check`, build the examples (also the RTOS ones), commit, and push the tag:
   `git push origin wch/<series>/<version>`.

Where WCH publishes no history (CH573, CH32V205 V1.1), `source.kind` is
`history`: the baseline is taken from a commit in this repository, with our
patches reversed if they were already in it. A new release of those can come
from WCH's download page or MounRiver Studio's project templates; switch
`source` to whatever it is imported from and say so in the tag message.

## Normalisation

WCH ships GBK and CRLF. Baselines are converted to UTF-8 and LF before
anything else, so patches never contain encoding or line-ending changes.
`.gitattributes` keeps it that way.
