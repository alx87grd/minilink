# Tests and benchmarks: the rebuild

**What it is:** the plan for the tests' rebuild, the second of two overnight runs. The first,
the benchmarks and the ladder of three levels, is built: its design lives in
[`benchmarks/README.md`](../../benchmarks/README.md) and [`tests/README.md`](../../tests/README.md).
Iterated with the maintainer on 2026-12-15; section 7 lists his rulings for the tests.  
**What it is not:** a record of work done.  
**Inputs:** the independent review of the suite, [test-suite-review.md](test-suite-review.md);
the usage measurement, [consolidation.md](consolidation.md) §13; the code of `tests/` on `dev`.

## 1. What the maintainer asked for

**Unit tests, delegated:** the layers, what is overkill and what is good practice are the
agent's call. Rebuild, refactor or a mix: the plan recommends. The tests run on the ladder's
three levels (fast, medium, long), whose entries and CI jobs are built.

## 2. Where things stand (measured on `dev`, 2026-12-15)

**Tests:** 77 test files, 47 600 lines, 3 295 cases, 90 s on the Mac on all cores.

- 28 % of the lines are setup: 100 plants defined inside test files, 264 problems built by
  hand, one pytest fixture in the whole suite (the review's count).
- 258 of the cases reach 95 % of the line coverage of the whole suite (the review).
- About 7 900 lines exist only for code no consumer runs, and 2 700 check words and
  conventions ([consolidation.md](consolidation.md) §13).
- The review's size for a rebuilt suite: 13 000 to 16 000 lines.
- The math layer is started: `tests/math/`, five files against closed forms (simulation,
  compile, optimization, trajectory optimization, MPC), and `tests/math/conftest.py` with
  the `backend` fixture. About ten files in `tests/unittest/` run both backends their own way
  (`parametrize("backend", ...)`, a local `BACKENDS` list).

## 3. The strategic recommendation

**Hybrid:** keep the files that already have the right shape, rebuild the rest package by
package, delete what checks words. A suite dumped at once leaves the library unguarded for
the whole rebuild; package by package, coverage is compared before each old file goes. The
benchmark scenarios are the end-to-end net under the rebuild.

## 4. The tests, rebuilt

### 4.1 The layers

A test is kept when it answers one of four questions. Folder names say which.

| Layer | The question | Size | Runs |
| --- | --- | --- | --- |
| `tests/contract/` | does every public object build, wire, run on both backends and differentiate? One file per kind of object, parametrized over the catalog | about 2 000 | every push |
| `tests/math/` | is the number right against a textbook value or a closed form? One file per chapter: linear analysis, control design, simulation, optimization, trajectory optimization, dynamic programming, MPC and MPPI, learning, estimation, plant physics | about 6 500 | every push |
| `tests/core/` | the machinery a user never sees but every tool stands on: the parameter tree, the draws, the scoring formula, compile against the reference | about 2 500 | every push |
| `tests/behaviour/` | the refusals whose absence gives a wrong number, as one table per package; the plot verbs, as one table of "returns its record on every renderer" | about 1 600 | every push |
| `tests/repo/` | the repository's own rules, reduced (section 4.6) | about 900 | every push |
| `tests/conftest.py` | shared plants at fixed points, four reference problems, a `backend` fixture | about 400 | |

**Target:** 13 000 to 15 000 lines, under 60 s on the Mac.

**Outside pytest, as today:** the demo and notebook runners, and the benchmark scenarios,
which are the end-to-end layer.

### 4.2 What good practice says here

- **Test what a user can observe.** A number, a shape, a refusal, a figure's record. A test
  of an internal helper follows the helper and is not rebuilt.
- **One statement, one place.** "Every plant has ports and `params`" is one parametrized
  test, not a test in each family's file.
- **Shared fixtures, no local plants.** A test file defines a plant only when the plant is
  the subject.
- **A backend is a parameter.** The `backend` fixture, moved up to `tests/conftest.py`, replaces
  the twin classes and the files' own `parametrize("backend", ...)` loops in one pass.
- **Each number says where it comes from:** a closed form in the test, or a textbook page.
  A number pinned from the code's own output guards against change, not against error; it
  belongs to the scenarios.
- **A message is tested by its error type and one key word,** never its full text.
- **Slow is rare and marked.** A case over two seconds is shortened, shares a compiled
  function, or is marked `slow`.

### 4.3 What is kept as it is

The review's list, checked against `dev`: `test_contract.py`, `test_catalog_backends.py`,
`test_engine.py`, the short law-in-symbols files (`test_tires.py`, `test_terrain.py`,
`test_geometric_control.py`, `test_finite_horizon.py`, `test_lqr_planner.py`,
`test_analysis_riccati.py`), and the physics of the suspension car and the racecar. They
move into their layer unchanged.

### 4.4 What is deleted without a replacement

- Tests of renderer internals and of printed text.
- Tests of internal mechanisms no user reaches, and of options no consumer takes, when the
  option has no code of its own (the option's code is the maintainer's ruling, TODO §1.12).
- The twin classes, `test_v03_core.py` as a file (three or four of its numbers move to the
  math layer), `test_benchmark_helpers.py`.

### 4.5 How a package is rebuilt

One package at a time, in the order core, simulation, analysis and control, planning,
learning, catalog, graphics:

1. write the new files;
2. **coverage:** the package's statement coverage under the new files is not below the old
   one, apart from a written list of dropped lines;
3. **mutation:** flip a sign in five to ten of the package's equations, one at a time, and
   confirm a new test fails for each; an equation no test catches gets a test;
4. only then delete the old files, in the same commit.

### 4.6 The repository's own rules, reduced

Ruled by the maintainer (2026-12-15): from 2 700 lines to about 900. A rule stays when
breaking it is invisible in a diff; a name pinned in a list is dropped, since the diff
already shows the change.

| Rule | Fate |
| --- | --- |
| Doc links resolve | stays |
| Packaging: the wheel ships the library, not the experimental folder | stays |
| Every public name has a test | stays |
| No leading-underscore pseudo-privacy | stays |
| Public prose names no other tool | stays |
| The textbook style check | stays, as a lint outside pytest (a pre-commit hook and a step of the `fast` level) |
| The teaching surface, pinned name by name | reduced: the list is generated from the facades; the test holds only that every import of the examples and tutorials resolves |
| The vocabulary lists | most dropped; kept, the few cases that guard the spelling of a public keyword |
| The tutorials' import allowlist | stays |
| The demos' knob count (RULES 6.16) | stays, as it is |

## 5. The overnight run

A cloud agent on minilink alone, under AGENTS' rules for automatic runs: its own feature
branch from `dev`, one commit per package, one pull request at the end, never merged by the
agent. First the layers' folders and the shared fixtures, then section 4.5 package by
package.

**The agent stops and asks when:** a package's coverage cannot be held without a test of an
internal; a mutation survives and the equation is in a demo's path; anything needs a change
inside `minilink/`. Every other open choice takes this plan's recommendation and is logged in
the pull request ("decisions taken during the run").

## 6. What the plan does not change

- The demo, notebook and catalog runners (`tests/demo_checks/`).
- Any code under `minilink/`: a defect a new test finds is reported (KNOWN_ISSUES), fixed in
  its own change.
- The benchmarks (`benchmarks/`) and the ladder (`tests/run/`).

## 7. What the maintainer ruled (2026-12-15)

1. **The repository-rule tests:** reduced as in section 4.6.
2. **Two runs:** the benchmarks and the ladder first, the tests after, on top of them.
3. **The `backend` fixture:** stays in `tests/math/conftest.py` until the rebuild, which moves
   it up and converts the other files in the same pass (section 4.2).
