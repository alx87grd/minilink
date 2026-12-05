# History rewrite: past outputs out of git

**Where it sits:** a one-time clean-up of this repository's history, run by the maintainer from a
local machine before the `0.4.0` tag (TODO §1.10). It changes no file of any branch as it
stands today.

Notebook outputs were committed by mistake between March and May 2026: they make up four
fifths of the history a clone downloads. Old versions of generated pictures and result files
make up half of the rest. This plan removes both from the past and keeps the whole history of
the code and the docs:

- every past version of a notebook loses its outputs;
- every past version of a generated file (a GIF, a PNG, an SVG, an HTML page, a result array)
  that no branch holds today is dropped;
- one notebook version that is a cut-off save, not a readable notebook, is dropped.

## 1. What was measured

On 2026-12-05, on a full clone (Linux, `git cat-file --batch-check` on-disk sizes):

| | Size |
| --- | --- |
| A full clone, every branch | 278 MiB |
| The release history: `main`, `dev`, `dev-alex`, the tags | 177 MB |
| of which notebook files (1,318 versions) | 143 MB |
| The 18 notebooks of `dev` today | 0.3 MB |

By month of the commit, the notebooks weigh 34 MB in 2026-03, 50 MB in 2026-04, 57 MB in
2026-05, and under 1 MB in every other month. The largest are saves of
`examples/notebooks/demo.ipynb`, `demo_animations.ipynb` and `demo_colab.ipynb`, up to 20 MB a
version.

The release history after each step, each a real run on a scratch copy, `git gc --aggressive`
done, nothing pushed:

| | Size |
| --- | --- |
| Today | 177 MB |
| Notebook outputs stripped | 35 MiB |
| and the old generated files and the cut-off notebook dropped (**this plan**) | **22 MiB** |
| For scale: no history at all, one commit of today's `dev` | 7 MiB |

What is left in the 35 MiB, before the second step: GIFs 9.5 MB (2.0 in `dev` today, 7.4 old
versions), PNGs 6.9 MB (1.0 and 5.9), notebooks 4.6 MB (0.1 today; 3.8 is the cut-off save of
`examples/notebooks/animation_colab.ipynb`, 8 MiB of text that is not valid JSON), Python
4.4 MB, Markdown 4.2 MB, HTML 2.3 MB (all of it in `dev` today), commits and trees 3.0 MB. The
old pictures are mostly `examples/scripts/trajectory_optimization/outputs/*.gif` and about ten
past versions of `docs/_static/pipeline_map.png`.

§4's commands were run as written on a fresh mirror of GitHub (`main`, `dev`, `dev-alex` and
the tags): 113 versions dropped, 22.5 MiB, the three branches unchanged file for file, 14 files
updated by the cited-hashes script. The rewrite takes under 30 seconds. About 3,100 commits get
a new hash.

## 2. What it costs

- **Every commit hash changes,** and the tags move to the new commits. The PyPI releases are
  built files and do not change.
- **Three old tags lose files when checked out:** `0.1.0` and `0.1.1` lose the six README
  pictures of `docs/_static/` that were replaced since (broken images in that README), and
  `0.0.1`'s notebook has no outputs. `0.0.2`, `0.0.3`, `0.2.0` and `0.3.0` are unchanged, and
  every branch keeps exactly the files it has today.
- **Hashes cited in text go stale:** 135 distinct commits are cited 341 times in 13 files of
  this repository, nearly all in `docs/plans/cleanroom/round2/`. §4 rewrites them from the
  tool's old-to-new map. Another repository that cites a minilink commit is updated from the
  same map, by hand.
- **138 signed commits lose their signature** (the merge commits made on GitHub).
- **Every clone is thrown away and cloned again.** One push from an old clone, or one merge of
  a branch that still has the old history, puts the 150 MB back.
- **Every branch that stays is rewritten in the same pass.** A branch left out keeps the old
  history alive.
- **Pull request #99** comes from a fork on the old history: it cannot be merged afterwards.
  The fork itself keeps the old history; nothing can be done about that.
- **GitHub keeps the old objects** on its side, reachable by hash, until its support purges
  them. Clones shrink at once.
- **`main` is a protected branch:** the force-push needs "Allow force pushes" turned on for the
  time of the push, then off again.

## 3. Before the rewrite

1. The pull request from `dev` to `main` stays open: it survives a force-push of both
   branches, and merging after §4's cited-hashes commit gives `main` the updated hashes (check
   its diff afterwards).
2. Pull request #99 is closed, or its author told to redo it on the new history.
3. The branches that will not stay are deleted (TODO §1.10, the branches step). What is left is
   the list §4 rewrites: `main`, `dev`, `dev-alex` and `claude/cleanroom-run`.
4. **`claude/cleanroom-run` stays, with its files as they are** (the maintainer, 2026-12-04):
   it is never merged, and it is deleted once the simplified core is done (TODO §1.10). It
   holds 104 MB of run data (`.npz` files), some of it produced from private repositories. §4
   rewrites it with the other branches, because it grows out of `dev`'s history, and keeps
   what it holds today: a clone carries that data until the branch is deleted, and no second
   rewrite is needed then.
5. Nothing is pushed by anyone, agent sessions included, from here to the end of §5.
6. A backup: `git clone --mirror https://github.com/alx87grd/minilink minilink-before-rewrite.git`,
   kept outside the working folders (a tarball, or a private repository). It is the only place
   where an old hash, or an old picture, can still be looked up.

## 4. The rewrite

It needs `git-filter-repo` (`pip install git-filter-repo`). Run it in a new, empty folder.

```bash
git clone --mirror https://github.com/alx87grd/minilink minilink-rewrite.git
cd minilink-rewrite.git

# The pull requests' refs are GitHub's own and cannot be pushed back: leave them out
git for-each-ref --format='delete %(refname)' refs/pull | git update-ref --stdin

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

**The versions to drop**, listed by `../list_dropped.py` into `../drop_ids.txt`: every version
of a generated file that no branch holds today, and the cut-off notebook.

```python
import os
import subprocess

GENERATED = {".gif", ".png", ".svg", ".html", ".npz", ".jpg", ".jpeg", ".mp4", ".pdf"}
# examples/notebooks/animation_colab.ipynb, the save cut off at 8 MiB
CUT_OFF_NOTEBOOK = "2baa4a449cddeea8f132cbb4fad158d7421f9734"


def git(*args):
    return subprocess.run(["git", *args], capture_output=True, text=True, check=True).stdout


# What a branch holds today stays
kept = set()
for branch in git("for-each-ref", "--format=%(refname)", "refs/heads").split():
    kept.update(line.split()[2] for line in git("ls-tree", "-r", branch).splitlines())

dropped = {CUT_OFF_NOTEBOOK}
for line in git("rev-list", "--objects", "--all").splitlines():
    blob, _, path = line.partition(" ")
    if os.path.splitext(path)[1].lower() in GENERATED and blob not in kept:
        dropped.add(blob)

with open("../drop_ids.txt", "w") as out:
    out.write("\n".join(sorted(dropped)) + "\n")
print(len(dropped), "versions to drop")
```

**The callback**, saved as `../strip_outputs.py`: the outputs out of every notebook version.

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
python ../list_dropped.py
git filter-repo --force \
  --strip-blobs-with-ids ../drop_ids.txt \
  --blob-callback "$(cat ../strip_outputs.py)"
git reflog expire --expire=now --all && git gc --prune=now --aggressive
git count-objects -vH        # size-pack: about 22 MiB, plus about 104 MB for claude/cleanroom-run
```

**The check.** Every branch holds the files it held; a tag differs in notebooks and dropped
generated files only:

```bash
while read ref; do
  changed=$(git ls-tree -r "$ref" | sort | diff - "../before/$(echo "$ref" | tr / _).txt" | grep '^[<>]')
  other=$(echo "$changed" | grep . | grep -Evc '\.(ipynb|gif|png|svg|html|npz|jpg|jpeg|mp4|pdf)$')
  echo "$(echo "$changed" | grep -c .) lines differ, $other in other files: $ref"
done < ../refs.txt
```

The rewrite is good when every branch (`refs/heads/…`) reads `0 lines differ` and every tag
reads `0 in other files`. Stop, and push nothing, if a line reads otherwise.

**The cited hashes.** `filter-repo/commit-map` in the rewritten folder lists `old new` for
every commit. In a working clone of the rewritten `dev`, each cited hash is replaced by the new
one, cut to the length it was cited at (`python update_hashes.py path/to/commit-map`):

```python
import pathlib
import re
import subprocess
import sys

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
        # A commit the rewrite emptied has no new hash (all zeros): its citation stays
        if len(found) != 1 or not found[0].strip("0"):
            return cited
        return found[0][: len(cited)]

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
3. The pull request to `main` is checked (same diff as before, plus the cited-hashes commit),
   then merged.
4. The teaching repository and any other that names a minilink commit (not a branch or a
   release) is updated from the map.
5. Optional: GitHub support is asked to purge the unreachable objects and the cached views of
   the old commits.
6. The `0.4.0` tag is made on the new `main` (TODO §1.10).
