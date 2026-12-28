# Test suite organization

**Entry points (human · agent · CI):** see [Entry points](#entry-points) below — authoritative for all three audiences.

---

## Entry points

**Prerequisites:** repo root, conda env **`minilink`**, `PYTHONPATH=.` (the
[README's Install](../README.md#install)), and the once-per-clone setup below.

### Setup, once per clone

The conda environment, then the dev tools and the two git hooks:

```bash
pip install -e ".[dev]"      # conda env: already installed
pre-commit install            # non-interactive runs: conda run -n minilink python -m pytest
nbstripout --install
git config filter.nbstripout.extrakeys "metadata.kernelspec metadata.language_info metadata.colab metadata.accelerator cell.metadata.colab cell.metadata.id cell.metadata.outputId cell.metadata.executionInfo"
```

The hooks run ruff and strip notebook outputs on commit; the filter keeps a local notebook
run from dirtying `git status` (one key list, the same as `.pre-commit-config.yaml`). If
`git pull` refuses on notebooks you never edited, the filter is missing or behind the hook:
run the block above, then `git -c filter.nbstripout.clean=cat pull --ff-only` once.

### Folder layout (everything under `tests/` or `benchmarks/`)

```
tests/
  README.md              ← this file (entry points)
  run/                   ← the levels (levels.py) and the IDE launchers (click Run)
  demo_checks/           ← catalog, demo, notebook and packaging check scripts
  core/ analysis/ …      ← pytest: one folder per package of minilink/
  repo/                  ← pytest: links, notebooks, imports, CI jobs, style
  nightly/               ← pytest: the outcomes of long solves
  breaks.py              ← breaks the library on purpose and lists what no test notices
  helpers.py             ← what several test files share
  fixtures/              ← the poses the graphics runner draws

benchmarks/
  scenarios/             ← the gated scenarios
  comparisons/           ← the side-by-side tables, never gated
  values.json            ← the committed values and ratios
  baselines/             ← one file per known host
  requirements.txt       ← the pinned speed environment the baselines are recorded in
```

The kept scripts live in `examples/`. **Demo-check runners** in `tests/demo_checks/` execute that tree; the flagship manifest lists the examples (the games aside) and two scripts outside `examples/`.

### The three levels

Every check sits on one level, by how long it takes; a level includes the ones below it.
[`tests/run/levels.py`](run/levels.py) lists them once, and every entry below reads it.

| Level | Budget | What runs |
| --- | --- | --- |
| **Fast** | about a minute on the Mac | lint, format, notebooks stripped; `pytest` on the Basic install and the full one (the `slow` tests left out); `tests/repo/test_demos.py`; packaging |
| **Medium** | a few minutes | the fast level; the scenarios at `tiny`, gated; the flagship examples; the tutorial notebooks; the docs build |
| **Long** | up to an hour or more | the medium level; the `slow`, Ipopt and learning tests; the scenarios at `full`, with a saved report; every example and every notebook; the other Pythons and the laptops (CI only) |

| User | Fast | Medium | Long |
| --- | --- | --- | --- |
| The maintainer | [`run/run_fast.py`](run/run_fast.py) | [`run/run_medium.py`](run/run_medium.py) | [`run/run_long.py`](run/run_long.py) |
| An agent | `python -m tests.run fast` | `python -m tests.run medium` | `python -m tests.run long` |
| CI | the `fast` job | the `medium` job, after `fast` passes | `nightly.yml`, and its `workflow_dispatch` button |

`python -m tests.run --job medium-scenarios` runs one CI job's checks; `--against REF`
gates the scenarios against another commit; `--keep-going` runs on past a failure.

### Human (IDE — open script, click **Run**)

| When | Open and Run |
| --- | --- |
| **A level** | [`run_fast.py`](run/run_fast.py), [`run_medium.py`](run/run_medium.py), [`run_long.py`](run/run_long.py) |
| **Daily** | [`tests/run/run_contract_tests.py`](run/run_contract_tests.py) |
| **Before push** | [`tests/run/run_pre_push.py`](run/run_pre_push.py) |
| **After sim/trajopt/MPC/value-iteration work** | [`benchmarks/run_all.py`](../benchmarks/run_all.py): the scenarios at `tiny`; set `AGAINST = "dev"` to compare with `dev` |
| **One scenario** | its file in [`benchmarks/scenarios/`](../benchmarks/scenarios/), or [`benchmarks/run_all.py`](../benchmarks/run_all.py); to save a report, [`benchmarks/run_save_all.py`](../benchmarks/run_save_all.py) |
| **Demo/catalog sanity** | [`tests/run/run_demo_checks.py`](run/run_demo_checks.py) |
| **Notebook smoke** | [`tests/run/run_notebook_checks.py`](run/run_notebook_checks.py) |
| **Pick one check** | [`tests/run/run_checks.py`](run/run_checks.py) — set `CHECK = "contract_tests"` at top |

Graphics visual checklist (local only): [`tests/demo_checks/run_graphics_visual_check.py`](demo_checks/run_graphics_visual_check.py).

Optional toggles: constants at the top of each `tests/run/*.py` file.

### Agent (terminal / CI — exact commands)

This table is the one written copy of the commands. AGENTS.md says *when* to run each row,
by its name here.

| Situation | Command |
| --- | --- |
| Always before push | `ruff check . && ruff format --check .` (the pre-commit hooks run the same two); fix with `ruff check --fix . && ruff format .` |
| Docs/markdown only | skip pytest |
| Narrow module change | `pytest tests/<package> tests/core/test_contract.py`: `minilink/control/siso.py` → `tests/control`. A change under `minilink/core/` → `pytest -n auto` |
| New equation, refusal or option | `python -m tests.breaks --since <base>`: each line it prints is a break no test noticed |
| Cross-cutting or handoff | `python -m tests.run fast` (`pytest -n auto` alone for the tests only; the tests marked `slow` are deselected) |
| Slow tests | `pytest --runslow -m "slow or ipopt or rl"`; every test: `pytest --runslow` |
| Scenarios against the base (compile / `Simulator` / trajopt / MPC / value iteration) | `python -m benchmarks check --against dev` |
| Medium level, before a handoff | `python -m tests.run medium --against dev` |
| Scenarios at full size (a big review pass) | `python -m benchmarks check --size full --against dev` |
| Demo-check change | `python tests/demo_checks/run_catalog_checks.py --fast` and/or `run_flagship_demos.py` |
| Notebook change | `MPLBACKEND=Agg python tests/demo_checks/run_notebook_checks.py` |
| Docs build (when editing `docs/` or docstrings) | `sphinx-build -W --keep-going -b html docs docs/_build/html` |
| Headless pygame (optional) | `SDL_VIDEODRIVER=dummy pytest` |

`--update-values` on `benchmarks check` writes the scenarios' committed values: only after
an intentional change, with the JSON diff read before committing; the gate's rules are in
[benchmarks/README.md](../benchmarks/README.md).

Agent workflow: [AGENTS.md](../AGENTS.md). Code and review rules: [RULES.md](../docs/dev/RULES.md).

### CI (GitHub Actions)

Merge gate: [`.github/workflows/test.yml`](../.github/workflows/test.yml). Each job runs
`python -m tests.run --job <job>`, the checks `levels.py` lists for it.

| Job | When | Steps |
| --- | --- | --- |
| **`fast`** (basic, full, packaging) | every push and pull request | py 3.12. Basic tier: lint, format, notebooks stripped, `pytest -n auto` with a coverage report (no gate; JAX tests skip), `tests/repo/test_demos.py`. Full stack: `pytest -n auto`, JAX tests included. Packaging: `python -m build`, wheel/sdist check (no `experimental/`), `twine check`, the wheel installed and imported |
| **`medium`** (scenarios, examples, notebooks, docs) | pull requests, and pushes to `dev`, `main` and `dev-alex`; after `fast` passes | py 3.12, the full stack; the scenarios on py 3.13 in the pinned speed environment (`benchmarks/requirements.txt`). Scenarios: `python -m benchmarks check --size tiny --against <base>` (a pull request's base branch, a push's previous commit), the report uploaded. Examples: `tests/repo/test_demos.py` with `--runslow` (the **flagship demos**). Notebooks: the **notebook smoke**, three at once. Docs: the Sphinx build, warnings as errors |
| **`pythons`** | pull requests into `main`, on demand | py 3.10, 3.11, 3.13: `pytest -n auto` |
| **`laptops`** | pull requests into `main`, on demand | Basic tier on `windows-latest` and `macos-latest`, py 3.12: `pytest -n auto` + **notebook smoke** (notebooks that need an extra skip) |

A change to Markdown only skips `test.yml`; [`markdown.yml`](../.github/workflows/markdown.yml)
checks its links (`tests/repo/test_repository.py`). A newer push to a branch cancels the
run it replaces.

Not merge gates: [`nightly.yml`](../.github/workflows/nightly.yml) runs the long level on a
branch that moved in the last day (a scheduled run is `main`'s; its `branches` job starts
the same on `dev` and `dev-alex`) and from its button: the full optional stack (every extra,
Ipopt, Stable-Baselines3) with the slow, Ipopt and learning tests, every example and every
notebook (`run_notebook_checks.py --all`: those marked `smoke: false` in
`notebook_overrides.json` too, except those marked `nightly: false`, run only by name), the
scenarios at `full` in the pinned speed environment with their report and the GitHub
machine's baseline uploaded, the other Pythons and the laptops.
`publish.yml` runs on a `0.*` tag: its **`check`** job (ruff + `pytest --runslow`) and
**`build`** job (sdist and wheel, checked) must pass before **`publish`** uploads to PyPI;
`docs.yml` deploys the Sphinx site from `main`.

### Validation layers

| Layer | Purpose | Human IDE (`tests/run/`) | Agent / CI | Level |
| --- | --- | --- | --- | --- |
| **Contract tests** | API types, shapes, compile/sim/MPC behavior | `run_contract_tests.py` | `pytest` | fast |
| **Scenarios** | Speed and accuracy of the compute-heavy tools | `benchmarks/run_all.py`, a scenario's file | `python -m benchmarks check` | medium (`tiny`), long (`full`) |
| **Graphics visual** | You confirm Meshcat/MPL/Plotly locally | `tests/demo_checks/run_graphics_visual_check.py` | local | — |
| **Demo checks** | Catalog + flagship demos must not throw | `run_demo_checks.py` | `run_catalog_checks.py`, `run_flagship_demos.py` | fast (catalog), medium (flagships), long (every example) |
| **Notebook smoke** | Teaching notebooks' code cells must not throw | `run_notebook_checks.py` | `tests/demo_checks/run_notebook_checks.py` | medium (tutorials), long (`--all`) |
| **Repository** | Links resolve, notebooks open in Colab, exported names are documented, the Basic install works | (in contract tests) | `tests/repo` (in `pytest`) | fast |
| **Pre-push** | Lint and format, then the contract tests | `run_pre_push.py` | ruff + `pytest` | fast |
| **Packaging** | Wheel/sdist ship the library (teaching surface and provisional bands), not `experimental/` | — | `tests/demo_checks/check_packaging.py` | fast |

### Performance

The scenarios, the host record, the gate and the comparisons are
[benchmarks/README.md](../benchmarks/README.md)'s.

---

## What a test is for

The suite protects the core and stays quick enough to run after every edit. A test earns
its place when it notices a break that no other test notices.

**What is tested:**

- **Every public object, once, on both backends:** `core/test_contract.py` and
  `dynamics/test_catalog.py` walk the exported systems, so a new plant, block or law is
  called on the day it is exported; a new cost, set, distribution or field needs its row in
  `other_cases()`. This finds a crash, a parameter that is not read and a
  difference between backends, never a wrong equation.
- **Every equation, against a value worked out in the test:** a closed form, a textbook or
  Newton's law. "NumPy and JAX agree" never stands alone on an equation: both would be wrong
  together. The point is general: every state, rate and input nonzero, no two parameters
  equal. A new plant or law needs its row in `dynamics/test_physics.py` or
  `control/test_equations.py`: without it, a wrong sign passes every other test.
- **Every planner, on one problem with a known optimum:** `planning/test_known_optimum.py`.
- **A refusal that prevents a wrong number,** by its error type and one key word.
- **The first lessons on the Basic install, the notebooks, the kept examples.**

**What is not tested:** a preference of wording or layout, the text of a message or a print,
private helpers, pixels, a list of names that repeats the code. A remark in a review becomes
a test only when breaking it gives a user a wrong number or an error.

**Adding one:** a row in an existing table before a function, a function before a file. A case
takes under 2 s; over 15 s it is marked `slow` and lives in `nightly/`. Then
`python -m tests.breaks --since <base>` (the branch the work
started from) shows what the new code still hides.

**Removing one:** break what it guards, and see another test fail.

JAX keeps what it compiled in `.pytest_cache/jax`, so a second run takes about a third
of the time of the first. Deleting the folder is always safe.

Demos and teaching notebooks never branch on a test variable: the runners of
[`tests/demo_checks/`](demo_checks/) set headless display knobs only. The graphics runner
draws the poses of `fixtures/`; regenerate its manifest with
`python tests/fixtures/kinematic_baseline/regenerate_manifest.py`.

## Full functionality run

With the **`minilink`** conda env:

```bash
conda activate minilink
SDL_VIDEODRIVER=dummy pytest
```

Or the pip stack in another Python 3.10+ environment (no Jupyter, Stable-Baselines3,
Graphviz or Ipopt; the [README's Install](../README.md#install) has the full story):

```bash
pip install -e ".[dev,full]"
SDL_VIDEODRIVER=dummy pytest
```


`SDL_VIDEODRIVER=dummy` lets pygame tests initialize in headless CI or
cloud agent sessions.

`MINILINK_HEADLESS=1` (set by `tests/conftest.py`, the demo and notebook
runners and CI) shows no figure, whatever `show=` asks.

## Marker policy

- `jax`: tests requiring `jax` / `jaxlib`; skipped without them (`tests/conftest.py`)
- `ipopt`: tests requiring `cyipopt`
- `rl`: tests requiring `gymnasium`; the Stable-Baselines3 bridge test also needs
  `stable_baselines3` and skips without it (the nightly installs it)
- `slow`: a test over ~15 s on a 4-worker run; `tests/conftest.py` deselects it
  unless `--runslow` is given, so the per-change runs (`pytest`, CI's `fast` job) skip it
  and the nightly run, the release check (`publish.yml`) and the `medium` job's demo-check
  bridge run it

A test that needs another optional library starts with `pytest.importorskip("plotly")`. A
module-level `pytest.importorskip("jax")` skips every test of its module, so it belongs only
in a module that is JAX from end to end.
