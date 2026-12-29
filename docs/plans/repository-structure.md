# The repositories and the examples tree

## 1. The repositories

| Repository | Visibility | Holds |
| --- | --- | --- |
| `minilink` | public | the library, the tutorials, the curated demos, the tests, the docs |
| `alx87grd/teaching` | public | the course and topic notebooks and the advanced examples, sorted by topic, one list per course |
| `alx87grd/workbench` | private | the maintainer's prototypes and private course material |

The others depend on minilink, never the reverse. Code that moves up into minilink is rewritten, not
moved. Research projects get a private repository of their own when a student needs one; its name is
not chosen.

## 2. What a course needs

The course notes link to files on teaching `main`, and those links never change. A notebook on an
active course's list is not renamed or moved during its term.

## 3. Branches and pins

| Branch | minilink | teaching and workbench |
| --- | --- | --- |
| `main`, stable | the latest release, on PyPI | pinned to that release |
| `dev`, beta | the latest API | installs minilink `dev`, fixed as soon as it changes |
| `dev-<name>`, alpha | experiments | the same branch name, only when a change spans repositories |

- Work flows alpha, then `dev`, then `main`; a branch that spans repositories merges together.
- **During a term**, teaching `main` takes fixes and patch releases only. A mistake in a notebook is
  fixed on teaching `main`, then merged into `dev`. A bug in minilink is fixed from `main` with a
  test, released as a patch (`0.5.x`: fixes only, never an API change), and teaching moves its pin
  with `python tests/set_minilink.py 0.5.x`.
- If minilink `main` has already moved to the next minor release, the patch is cut from the older
  tag on a `release/0.x` branch.
- **Between terms**, minilink `dev` goes to `main` with a minor release, then teaching and workbench
  move their pins and merge `dev` into `main`. If the courses overlap so that no gap is left, each
  notebook's install cell can carry its own pin.

## 4. The examples tree

```
tutorials/        notebooks, read in order, opened in Colab
examples/         scripts only: the showcase at the top level, one story each
  game_mode/      games: they need a display or a gamepad and never end on their own
  new_features/   demos of the latest features, on their way elsewhere
benchmarks/       how fast and how accurate minilink is
tests/            one folder per package
```

- **One folder per kind of reader:** `tutorials/` for someone learning minilink, `examples/` for
  someone who wants a result, `benchmarks/` for its developers.
- **No second tier of examples.** An example outside the showcase is a notebook in the teaching
  repository, run by that repository's CI. A demo in `new_features/` moves to the showcase,
  `game_mode/` or teaching, or is deleted.
- **An example shows how to use minilink; a benchmark measures it.**
- CI runs the showcase and the tutorials, and a short headless pass of the games.

## 5. Open **[ask]**

- Which 6 to 8 of the 18 notebooks stay in `tutorials/`, grouped by layer or in one sequence.
- Whether a teaching notebook that needs the examples tree clones a release tag; the others install
  the release with pip.
