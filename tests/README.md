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
  unittest/              ← contract tests (pytest)
  math/                  ← accuracy: each number against a closed form or a tight reference (pytest)
  fixtures/              ← graphics/regression fixtures
  interfaces/            ← test_c_harness.c, a C harness no test or workflow references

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
| **Fast** | about a minute on the Mac | lint, format, notebooks stripped; `pytest` on the Basic install and the full one (the `slow` tests left out); the demo-check bridge; packaging |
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
| Narrow module change | `pytest tests/unittest/test_<domain>.py` |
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
| **`fast`** (basic, full, packaging) | every push and pull request | py 3.12. Basic tier: lint, format, notebooks stripped, `pytest -n auto` with a coverage report (no gate; JAX tests skip), the demo-check bridge. Full stack: `pytest -n auto`, JAX tests included. Packaging: `python -m build`, wheel/sdist check (no `experimental/`), `twine check`, the wheel installed and imported |
| **`medium`** (scenarios, examples, notebooks, docs) | pull requests, and pushes to `dev`, `main` and `dev-alex`; after `fast` passes | py 3.12, the full stack; the scenarios on py 3.13 in the pinned speed environment (`benchmarks/requirements.txt`). Scenarios: `python -m benchmarks check --size tiny --against <base>` (a pull request's base branch, a push's previous commit), the report uploaded. Examples: the demo-check bridge with `--runslow` (the **flagship demos**). Notebooks: the **notebook smoke**, three at once. Docs: the Sphinx build, warnings as errors |
| **`pythons`** | pull requests into `main`, on demand | py 3.10, 3.11, 3.13: `pytest -n auto` |
| **`laptops`** | pull requests into `main`, on demand | Basic tier on `windows-latest` and `macos-latest`, py 3.12: `pytest -n auto` + **notebook smoke** (notebooks that need an extra skip) |

A change to Markdown only skips `test.yml`; [`markdown.yml`](../.github/workflows/markdown.yml)
checks its links and prose (`test_repo_contract.py`). A newer push to a branch cancels the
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
| **Graphics contract** | Draw-list + headless PNG checks | (in contract tests) | `test_flagship_graphics_contract.py` (in `pytest`) | fast |
| **Graphics visual** | You confirm Meshcat/MPL/Plotly locally | `tests/demo_checks/run_graphics_visual_check.py` | local | — |
| **Demo checks** | Catalog + flagship demos must not throw | `run_demo_checks.py` | `run_catalog_checks.py`, `run_flagship_demos.py` | fast (catalog), medium (flagships), long (every example) |
| **Notebook smoke** | Teaching notebooks' code cells must not throw | `run_notebook_checks.py` | `tests/demo_checks/run_notebook_checks.py` | medium (tutorials), long (`--all`) |
| **Repo contract** | Doc links resolve, public prose names no other tool, no pseudo-private methods | (in contract tests) | `test_repo_contract.py` (in `pytest`) | fast |
| **Pre-push** | Lint and format, then the contract tests | `run_pre_push.py` | ruff + `pytest` | fast |
| **Packaging** | Wheel/sdist ship the library (teaching surface and provisional bands), not `experimental/` | — | `tests/demo_checks/check_packaging.py` | fast |

### Performance

The scenarios, the host record, the gate and the comparisons are
[benchmarks/README.md](../benchmarks/README.md)'s.

---

## Philosophy

Tests guard **stable public contracts** (compile evaluators, planning transcriptions,
graphics frame keys, catalog equation references)—not implementation trivia or
third-party print formatting. Prefer one parametrized or table-driven test over
many near-duplicate files.

**Domain modules**: one `tests/unittest/test_<domain>.py` per band or contract; add a test
to the module of the band it exercises before creating a new file.

**The equations** are checked in `tests/math/`, against values worked out in the test:

- The expected value comes from a closed form, a textbook or the geometry of the body, never
  from the library. "NumPy and JAX agree" never stands alone on an equation.
- The point is general: every state, rate and input nonzero, no two parameters equal.
- A new plant or law is a row of `test_plant_physics.py` or `test_law_equations.py`.
- A new test shows what it catches: change a sign in the equation, see the test fail. The same
  check comes before deleting a test of a number: another test must fail.
- A case takes under 2 s or shares a compiled function.

Kinematic render check (graphics contract): ``run_flagship_graphics.py`` and manifest under
``tests/fixtures/kinematic_baseline/``.
Regenerate manifest: `python tests/fixtures/kinematic_baseline/regenerate_manifest.py`.

Shared fixtures: `graphics_contract_helpers.py` (draw-list resolution),
`planning_helpers.py` (RRT holonomic obstacle scene).

The benchmark scenarios live under repo-root `benchmarks/`; the harness, the host record and
the gate have their tests in `test_benchmark_harness.py`. See [Entry points](#entry-points)
for the commands and [benchmarks/README.md](../benchmarks/README.md).

**Demo checks** live in [`tests/demo_checks/`](demo_checks/) (assertions and reports
there). A thin pytest bridge ([`test_demo_check_runners.py`](unittest/test_demo_check_runners.py))
invokes those runners so the CI ``fast`` job covers catalog / non-JAX flagships /
graphics without re-implementing checks as pytest cases. The ``medium`` job's examples part
(JAX installed) re-runs it with ``--runslow`` so the flagships are gated; its notebooks part
runs ``run_notebook_checks.py`` so teaching notebooks' code cells do not throw, and the
``laptops`` job runs the same smoke on the Basic tier under Windows and macOS.

Demos and teaching notebooks must **not** branch on smoke/CI env vars — the runner
only sets headless display knobs. A contract test scans ``tutorials/``,
``examples/`` for forbidden harness names (see
``test_examples_have_no_smoke_env_hooks``).

The demo and notebook runners are the "Demo-check change" and "Notebook change" rows of the
Agent table above.

Opt-in pytest bridge for notebooks: `MINILINK_NOTEBOOK_CHECKS=1 pytest tests/unittest/test_demo_check_runners.py`.

IDE launchers: [`tests/run/`](run/). Headless PNG check: `tests/demo_checks/run_flagship_graphics.py`.


## Core behavior without optional extras

```bash
pytest -m "not optional"
```

Optional tests skip at runtime when their dependency is not installed (see [Marker policy](#marker-policy)).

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

- `optional`: any test that needs a dependency outside the base package
- `jax`: tests requiring `jax` / `jaxlib`
- `visualization`: tests requiring `meshcat` or `pygame`
- `plotting`: tests requiring `plotly`
- `ipopt`: tests requiring `cyipopt`
- `rl`: tests requiring `gymnasium`; the Stable-Baselines3 bridge test also needs
  `stable_baselines3` and skips without it (the nightly installs it)
- `slow`: a test over ~15 s on a 4-worker run; `tests/conftest.py` deselects it
  unless `--runslow` is given, so the per-change runs (`pytest`, CI's `fast` job) skip it
  and the nightly run, the release check (`publish.yml`) and the `medium` job's demo-check
  bridge run it

When adding optional behavior, put the import inside a guarded block and add the
appropriate marker(s). This keeps `pytest -m "not optional"` a dependable
behavior suite for minimal installations.

A test marked `jax` is skipped when jax is not installed (`tests/conftest.py`).
Guard JAX tests per test or per class: a module-level `pytest.importorskip("jax")`
skips every test of its module, so it belongs only in the modules that are JAX
from end to end (listed in `test_repo_contract.py`).
