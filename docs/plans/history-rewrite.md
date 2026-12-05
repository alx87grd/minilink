# History rewrite: notebook outputs out of git

**Where it sits:** a one-time clean-up of this repository's history, run by the maintainer from a
local machine before the `0.4.0` tag (TODO §1.10). It changes no file of the current tree.

Notebook outputs were committed by mistake between March and May 2026. They make up four
fifths of the history a clone downloads. This plan strips them from every past version of every
notebook and leaves everything else as it is.

## 1. What was measured

On 2026-12-05, on a full clone (Linux, git 2.x, `git cat-file --batch-check` on-disk sizes):

| | Size |
| --- | --- |
| A full clone, every branch | 278 MiB |
| The release history: `main`, `dev`, the version tags | 177 MB |
| of which notebook files (1,318 versions) | 143 MB |
| The 18 notebooks of `dev` today | 0.3 MB |

By month of the commit: 34 MB in 2026-03, 50 MB in 2026-04, 57 MB in 2026-05, under 1 MB in
every other month. The largest are saves of `examples/notebooks/demo.ipynb`,
`demo_animations.ipynb` and `demo_colab.ipynb`, up to 20 MB a version.

Dry runs of §4's commands, as written, on scratch copies (`main`, `dev`, `dev-alex` and the
tags, then a fresh mirror of GitHub with every branch); nothing was pushed:

- the history is **35 MiB** after `git gc --aggressive`, from 177 MB (132 MiB with every branch
  of 2026-12-05 kept, `claude/cleanroom-run`'s run data being the difference);
- the rewrite takes 15 seconds;
- the trees of `main`, `dev`, `dev-alex` and of the tags `0.0.2` to `0.3.0` are identical before
  and after (the same tree hash); `0.0.1`'s differs, in its notebooks only;
- about 3,100 commits get a new hash, and §4's script updates the cited ones in 14 files.

## 2. What it costs

- **Every commit hash changes,** and the tags move to the new commits. The PyPI releases are
  built files and do not change.
- **Hashes cited in text go stale:** 135 distinct commits are cited 341 times in 13 files of
  this repository, nearly all in `docs/plans/cleanroom/round2/`. §4 rewrites them from the
  tool's old-to-new map. Another repository that cites a minilink commit is updated from the
  same map, by hand.
- **138 signed commits lose their signature** (the merge commits made on GitHub).
- **Every clone is thrown away and cloned again.** One push from an old clone, or one merge of
  a branch that still has the old history, puts the 140 MB back.
- **Every branch that stays is rewritten in the same pass.** A branch left out keeps the old
  history alive.
- **Pull request #99** comes from a fork on the old history: it cannot be merged afterwards.
  The fork itself keeps the old history; nothing can be done about that.
- **GitHub keeps the old objects** on its side, reachable by hash, until its support purges
  them. Clones shrink at once.
- **`main` is a protected branch:** the force-push needs "Allow force pushes" turned on for the
  time of the push, then off again.

## 3. Before the rewrite

1. The pull request from `dev` to `main` is merged, or the maintainer decides to rewrite with
   it open (it survives a force-push of both branches; check its diff afterwards).
2. Pull request #99 is closed, or its author told to redo it on the new history.
3. The branches that will not stay are deleted (TODO §1.10, the branches step). What is left is
   the list §4 rewrites: `main`, `dev`, `dev-alex`, and `claude/cleanroom-run` if it stays.
4. **`claude/cleanroom-run` [ask]:** it holds 104 MB of run data (`.npz` files) that this
   rewrite does not touch, some of it produced from private repositories. Options: (a) take
   its reports into `dev` as plain files and delete the branch before the rewrite
   (recommended); (b) keep the branch and rewrite it too, with its run data removed in the
   same pass (`--path-glob 'cleanroom/**/*.npz' --invert-paths` added to §4's command).
   Either way its run data never merges into `dev`.
5. Nothing is pushed by anyone, agent sessions included, from here to the end of §5.
6. A backup: `git clone --mirror https://github.com/alx87grd/minilink minilink-before-rewrite.git`,
   kept outside the working folders (a tarball, or a private repository). It is the only place
   where an old hash can still be looked up.

## 4. The rewrite

It needs `git-filter-repo` (`pip install git-filter-repo`). Run it in a new, empty folder.

```bash
git clone --mirror https://github.com/alx87grd/minilink minilink-rewrite.git
cd minilink-rewrite.git

# The state to compare with afterwards: every file of each branch and tag
mkdir ../before
git for-each-ref --format='%(refname)' refs/heads refs/tags > ../refs.txt
while read ref; do
  git ls-tree -r "$ref" | sort > "../before/$(echo "$ref" | tr / _).txt"
done < ../refs.txt

# One file version to replace: docs/plans/TODO.md as commit 3cf3a724 wrote it holds text that
# the next commit removed. It takes the next commit's version, and that commit, now empty,
# drops out of the history.
git cat-file blob c4a92e88cb7f5619b3c2653d124ab47c856e8b84 > ../todo_clean.md
```

The callback, saved as `../strip_outputs.py`:

```python
import json
import os

# The one version of docs/plans/TODO.md to replace (see above)
if blob.original_id == b"53176238d95fba91b4d969d076e24a4d36680f02":
    blob.data = open(os.path.abspath("../todo_clean.md"), "rb").read()

data = blob.data
if b'"nbformat"' in data and b'"cells"' in data:
    try:
        nb = json.loads(data)
    except Exception:
        nb = None
    if isinstance(nb, dict) and isinstance(nb.get("cells"), list):
        dirty = False
        for cell in nb["cells"]:
            has_output = cell.get("outputs") or cell.get("execution_count") is not None
            if cell.get("cell_type") == "code" and has_output:
                cell["outputs"] = []
                cell["execution_count"] = None
                dirty = True
        # A notebook already without outputs keeps its bytes, so today's tree does not change
        if dirty:
            blob.data = (json.dumps(nb, indent=1, ensure_ascii=False) + "\n").encode("utf-8")
```

```bash
git filter-repo --force --blob-callback "$(cat ../strip_outputs.py)"
git reflog expire --expire=now --all && git gc --prune=now --aggressive
git count-objects -vH        # size-pack: about 35 MiB without claude/cleanroom-run
```

**The check.** Every branch and tag holds the files it held, or differs in notebooks only:

```bash
while read ref; do
  changed=$(git ls-tree -r "$ref" | sort | diff - "../before/$(echo "$ref" | tr / _).txt" | grep '^[<>]')
  echo "$(echo "$changed" | grep -c .) lines differ, $(echo "$changed" | grep . | grep -vc '\.ipynb$') outside notebooks: $ref"
done < ../refs.txt
```

The rewrite is good when `main`, `dev` and `dev-alex` read `0 lines differ`, and every other
line reads `0 outside notebooks` (an old tag or branch whose tip still held outputs). Stop, and
push nothing, if a line reads otherwise.

**The cited hashes.** `filter-repo/commit-map` in the rewritten folder lists `old new` for
every commit. In a working clone of the rewritten `dev`, each cited hash is replaced by the new
one, cut to the length it was cited at:

```python
import pathlib, re, subprocess, sys

commit_map = dict(
    line.split() for line in open(sys.argv[1]) if not line.startswith("old")
)
files = subprocess.run(
    ["git", "ls-files", "*.md", "*.py", "*.yml", "*.toml", "*.json", "*.txt"],
    capture_output=True, text=True,
).stdout.split()

for name in files:
    path = pathlib.Path(name)
    text = path.read_text(encoding="utf-8")

    def renamed(match):
        cited = match.group(0)
        found = [new for old, new in commit_map.items() if old.startswith(cited)]
        return found[0][: len(cited)] if len(found) == 1 else cited

    moved = re.sub(r"(?<![0-9a-zA-Z_./-])[0-9a-f]{7,40}(?![0-9a-zA-Z_])", renamed, text)
    if moved != text:
        path.write_text(moved, encoding="utf-8")
        print("updated", name)
```

It is one ordinary commit on `dev` after the push of §5 ("Docs: the cited commits, after the
history rewrite"). This file's own hashes are of the old history: the file is deleted in that
commit, its job done.

## 5. The push, and after

```bash
git remote add origin https://github.com/alx87grd/minilink    # filter-repo removes the remote
git push --force origin 'refs/heads/*:refs/heads/*' 'refs/tags/*:refs/tags/*'
```

`main`'s protection allows force pushes for this one command (§2). Then:

1. Every local clone is deleted and cloned again, on every machine. No old clone pushes again.
2. CI is run on the new `dev` (a push of the cited-hashes commit starts it) and the nightly
   once (`workflow_dispatch`).
3. The pull request to `main`, if it was open, is checked: same diff as before.
4. The teaching repository and any other that names a minilink commit (not a branch or a
   release) is updated from the map.
5. Optional: GitHub support is asked to purge the unreachable objects and the cached views of
   the old commits.
6. The `0.4.0` tag is made on the new `main` (TODO §1.10).
