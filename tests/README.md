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
  run/                   ← human IDE launchers (click Run)
  demo_checks/           ← catalog + demo check scripts
  unittest/              ← contract tests (pytest)
  experimental/          ← the experimental tier's tests (nightly only, off the merge gate)
  fixtures/              ← graphics/regression fixtures
  interfaces/            ← test_c_harness.c, a C harness no test or workflow references

benchmarks/
  run_regression_check.py   ← regression gates (+ host speed context)
  public_names.py           ← the public-name inventory (a test tool: test_public_names.py)
  host_profiles/*.json      ← recorded timings per machine (context only)
  baselines/*.json          ← committed regression goldens
```

The kept scripts live in `examples/`. **Demo-check runners** in `tests/demo_checks/` execute that tree; the flagship manifest lists the ten examples (the games aside) and three scripts outside `examples/`; the two undecided candidates of `examples/triage/` are run by no check.

### Human (IDE — open script, click **Run**)

| When | Open and Run |
| --- | --- |
| **Daily** | [`tests/run/run_contract_tests.py`](run/run_contract_tests.py) |
| **Before push** | [`tests/run/run_pre_push.py`](run/run_pre_push.py) |
| **After sim/trajopt/MPC/value-iteration work** | [`tests/run/run_regression_gates.py`](run/run_regression_gates.py) |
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
| Cross-cutting or handoff | `pytest` (the tests marked `slow` are deselected) |
| Slow tests | `pytest --runslow -m slow`; every test: `pytest --runslow` |
| Regression gates, CI flags (compile / `Simulator` / trajopt / MPC / value iteration) | `PYTHONPATH=. python benchmarks/run_regression_check.py --suite all --tiny --factor 10 --speed-gate-suffixes solve_s,nlp_s,speedup --speed-slack-s 0.1` |
| Regression gates, full local (big review pass) | `PYTHONPATH=. python benchmarks/run_regression_check.py --suite all` (per-suite factors from the baseline JSON) |
| Demo-check change | `python tests/demo_checks/run_catalog_checks.py --fast` and/or `run_flagship_demos.py` |
| Notebook change | `MPLBACKEND=Agg python tests/demo_checks/run_notebook_checks.py` |
| Docs build (when editing `docs/` or docstrings) | `sphinx-build -W --keep-going -b html docs docs/_build/html` |
| Headless pygame (optional) | `SDL_VIDEODRIVER=dummy pytest` |

The regression flags live in two places in code as well: the `regression` job of
`.github/workflows/test.yml` and `run_regression(ci_mode=True)` in `tests/run/_common.py`.
Change them with this row, in the same commit. Add `--update` only after an intentional
perf or trajectory change, and review the JSON diff before committing; what each flag
means is in [benchmarks/README.md](../benchmarks/README.md).

Agent workflow: [AGENTS.md](../AGENTS.md). Code and review rules: [RULES.md](../docs/dev/RULES.md).

### CI (GitHub Actions)

Merge gate: [`.github/workflows/test.yml`](../.github/workflows/test.yml), on pushes and
pull requests to the branches its `on:` block lists (`main` and `dev` among them).

| Job | Steps |
| --- | --- |
| **`test`** | py 3.12, the Basic tier: ruff, the `nbstripout` hook over every notebook (committed notebooks carry no outputs and no volatile metadata), `pytest -n auto` with a coverage report (no gate; JAX tests and demos skip; the slow tests deselected), then the demo-check bridge on its own (catalog and graphics; the flagship demos are slow) |
| **`regression`** | py 3.12 with the full optional stack: `pytest -n auto` (the JAX tests included; the slow tests and the experimental tier's tests are nightly only), the demo-check bridge with `--runslow` (the **flagship demos**, JAX ones included), the regression gates (CI flags above) |
| **`notebooks`** | **notebook smoke** with the full stack, three notebooks at once (`run_notebook_checks.py --jobs 3`) |
| **`docs`** | the Sphinx build, warnings as errors (`docs.yml` deploys it from `main`) |
| **`packaging`** | `python -m build` + wheel/sdist check (no `experimental/`) + `twine check` + install the wheel and `import minilink` |
| **`pythons`** | py 3.10, 3.11, 3.13: `pytest -n auto`; on pull requests into `main`, on demand (`workflow_dispatch`), and nightly |
| **`laptops`** | Basic tier (`pip install -e ".[dev]"`, no extras) on `windows-latest` and `macos-latest`, py 3.12: `pytest -n auto` + **notebook smoke** (notebooks that need an extra skip); when `pythons` runs |

The jobs run side by side, and a newer push to a branch cancels the run it replaces.

Not merge gates: `publish.yml` runs on a `0.*` tag, and its **`check`** job (ruff +
`pytest --runslow`) and **`build`** job (sdist and wheel, checked) must pass before **`publish`**
uploads to PyPI; `nightly.yml` installs the full optional stack (every extra, Ipopt,
Stable-Baselines3) and runs `pytest --runslow` (the Ipopt and slow tests included), the other Pythons and the laptops, the experimental tier's
tests (`pytest tests/experimental`: the symbolic mechanics and the contact engines), every demo
script, and every notebook (`run_notebook_checks.py --all`: those marked `smoke: false`
in `notebook_overrides.json` too, except those marked `nightly: false`, run only by name);
a scheduled run is `main`'s, and its `branches` job starts the same nightly on `dev` and `dev-alex`, each from its own copy of the workflow, when the branch holds commits `main` lacks;
`docs.yml` deploys the Sphinx site from `main`.

### Validation layers

| Layer | Purpose | Human IDE (`tests/run/`) | Agent / CI | CI job |
| --- | --- | --- | --- | --- |
| **Contract tests** | API types, shapes, compile/sim/MPC behavior | `run_contract_tests.py` | `pytest` | `test` (Basic tier) + `regression` (w/ JAX); `pythons` + `laptops` on PRs into `main` |
| **Regression gates** | Accuracy goldens + guarded NLP/trajopt solve time | `run_regression_gates.py` | `benchmarks/run_regression_check.py` | `regression` |
| **Graphics contract** | Draw-list + headless PNG checks | (in contract tests) | `test_flagship_graphics_contract.py` (in `pytest`) | `test` |
| **Graphics visual** | You confirm Meshcat/MPL/Plotly locally | `tests/demo_checks/run_graphics_visual_check.py` | local | — |
| **Demo checks** | Catalog + flagship demos must not throw | `run_demo_checks.py` | `run_catalog_checks.py`, `run_flagship_demos.py` | `test` (pytest bridge) + `regression` (full flagships w/ JAX) |
| **Notebook smoke** | Teaching notebooks' code cells must not throw | `run_notebook_checks.py` | `tests/demo_checks/run_notebook_checks.py` | `notebooks` (full stack) + `laptops` (Basic tier); nightly with `--all` |
| **Repo contract** | Doc links resolve, public prose names no other tool, no pseudo-private methods | (in contract tests) | `test_repo_contract.py` (in `pytest`) | `test` |
| **Pre-push** | Lint and format, then the contract tests | `run_pre_push.py` | ruff + `pytest` | `test` |
| **Packaging** | Wheel/sdist ship the library (teaching surface and provisional bands), not `experimental/` | — | `python -m build` + `tests/demo_checks/check_wheel.py` | `packaging` |

### Performance

Regression gates (pass/fail against `benchmarks/baselines/`, run by CI) and the recorded
host profiles are [benchmarks/README.md](../benchmarks/README.md)'s.

---

## Philosophy

Tests guard **stable public contracts** (compile evaluators, planning transcriptions,
graphics frame keys, catalog equation references)—not implementation trivia or
third-party print formatting. Prefer one parametrized or table-driven test over
many near-duplicate files.

**Domain modules**: one `tests/unittest/test_<domain>.py` per band or contract; add a test
to the module of the band it exercises before creating a new file.

Kinematic render check (graphics contract): ``run_flagship_graphics.py`` and manifest under
``tests/fixtures/kinematic_baseline/``.
Regenerate manifest: `python tests/fixtures/kinematic_baseline/regenerate_manifest.py`.

Shared fixtures: `graphics_contract_helpers.py` (draw-list resolution),
`planning_helpers.py` (RRT holonomic obstacle scene).

Benchmark regression lives under repo-root `benchmarks/`; helper API
drift guards in `test_benchmark_helpers.py`. See [Entry points](#entry-points) for
regression CI vs local commands and [benchmarks/README.md](../benchmarks/README.md).

**Demo checks** live in [`tests/demo_checks/`](demo_checks/) (assertions and reports
there). A thin pytest bridge ([`test_demo_check_runners.py`](unittest/test_demo_check_runners.py))
invokes those runners so the CI ``test`` job covers catalog / non-JAX flagships /
graphics without re-implementing checks as pytest cases. The CI ``regression``
job (JAX installed) re-runs ``run_flagship_demos.py`` so JAX flagships are gated; the
``notebooks`` job runs ``run_notebook_checks.py`` so teaching notebooks' code cells do not
throw, and the ``laptops`` job runs the same smoke on the Basic tier under Windows and macOS.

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

`MINILINK_HEADLESS=1` (set by `tests/unittest/conftest.py`, the demo and notebook
runners and CI) shows no figure, whatever `show=` asks.

## Marker policy

- `optional`: any test that needs a dependency outside the base package
- `jax`: tests requiring `jax` / `jaxlib`
- `symbolic`: tests requiring `sympy`
- `visualization`: tests requiring `meshcat` or `pygame`
- `plotting`: tests requiring `plotly`
- `ipopt`: tests requiring `cyipopt`
- `rl`: tests requiring `gymnasium`
- `slow`: a test over ~15 s on a 4-worker run; `tests/unittest/conftest.py` deselects it
  unless `--runslow` is given, so the per-change runs (`pytest`, CI's `test` and
  `regression` jobs) skip it and the nightly run, the release check (`publish.yml`) and the
  `regression` job's demo-check bridge run it

When adding optional behavior, put the import inside a guarded block and add the
appropriate marker(s). This keeps `pytest -m "not optional"` a dependable
behavior suite for minimal installations.

A test marked `jax` is skipped when jax is not installed (`tests/unittest/conftest.py`).
Guard JAX tests per test or per class: a module-level `pytest.importorskip("jax")`
skips every test of its module, so it belongs only in the modules that are JAX
from end to end (listed in `test_repo_contract.py`).
