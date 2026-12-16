# Tests and benchmarks: the rebuild

**What it is:** the plan for the next phase after the feature cut: what the benchmarks and the
tests are for, who runs them, what they look like rebuilt, and how an agent runs the rebuild
overnight. Iterated with the maintainer on 2026-12-15; section 9 lists his rulings.  
**What it is not:** a record of work done. Nothing here is built yet.  
**Inputs:** the maintainer's brief of 2026-12-15 (section 1); the independent review of the
suite, [test-suite-review.md](test-suite-review.md); the usage measurement,
[consolidation.md](consolidation.md) §13; the code of `benchmarks/` and `tests/` on `dev`.

## 1. What the maintainer asked for

**Benchmarks, specified:**

1. **Speed and accuracy of the compute-heavy tools are guarded:** simulation, trajectory
   optimization, MPC, the training phase of reinforcement learning, value iteration, and the
   JAX backend above all. A change that slows or breaks the fast path is caught.
2. **Three users, one set of scenarios:**
   - **the maintainer:** a simple file to open and run, "speed test of trajectory
     optimization", "of MPC";
   - **an agent:** one command, and the means to know which machine it runs on (a cloud
     machine, a Colab GPU, the maintainer's Mac) and to read the numbers accordingly;
   - **continuous integration:** on every push, on the same slow GitHub machine.
3. **About ten scenarios, twelve at most,** written like the demos: each one a tool on a plant
   (trajectory optimization on a cart-pole, MPC on a car, PPO on a drone), together covering
   most tools and most kinds of plant.
4. **The same scripts benchmark a machine:** a warm-up, then two or three repeats, to show the
   compile time, the warm time and that the result repeats; the report is saved with the date,
   the machine and the commit ("an A100 on Colab", "the Mac").
5. **Side-by-side studies stay, outside the automatic tests:** tables of internal options on a
   standard problem (every ODE solver, NumPy against JAX, PPO against SAC, direct collocation
   against shooting), with a tool to build them.

**A ladder of levels:** from very quick tests, to slower ones of a couple of minutes, to long
ones run overnight; an entry point for each, and a CI that runs the minimum, never the long
tests without need.

**Unit tests, delegated:** the layers, what is overkill and what is good practice are the
agent's call. Rebuild, refactor or a mix: the plan recommends.

## 2. Where things stand (measured on `dev`, 2026-12-15)

**Benchmarks:** 31 Python files, about 7 100 lines, and 1 500 lines of committed numbers.

| What | Today | Against the brief |
| --- | --- | --- |
| Entry | one command, `run_regression_check.py --suite …`, six suites | an agent can run it; the maintainer's entry is one file for all suites, not one per tool |
| Scenarios | spread over `suites/`, `scenarios/`, five helper modules; 43 speed and 65 accuracy numbers | names an outsider cannot read (`e4`, `f_mpc`, `core_perf`); the plants are the pendulum, the cart-pole, a bicycle and synthetic networks |
| Coverage | simulation, compile, the optimizer, trajectory optimization, MPC, value iteration | **no reinforcement learning, no MPPI**, no gradient through a loop, no car or drone |
| Host | one committed baseline (the Mac); two "host profiles" printed as context | the gate does not know its machine: CI passes by a factor of 10 and 0.1 s of slack |
| Compile against warm | measured for `f` only | not separated for a solve, a training or an MPC |
| Reports | none saved; `--record-host-profile` writes a few numbers by hand | no date, machine and commit report |
| Side-by-side studies | five scripts in `manual/`, each with its own table code | no shared tool; PPO against SAC and the transcriptions are not there |

**Tests:** 77 test files, 47 600 lines, 3 295 cases, 90 s on the Mac on all cores.

- 28 % of the lines are setup: 100 plants defined inside test files, 264 problems built by
  hand, one pytest fixture in the whole suite (the review's count).
- 258 of the cases reach 95 % of the line coverage of the whole suite (the review).
- About 7 900 lines exist only for code no consumer runs, and 2 700 check words and
  conventions ([consolidation.md](consolidation.md) §13).
- The review's size for a rebuilt suite: 13 000 to 16 000 lines.

## 3. The strategic recommendation

| | Recommendation | Why |
| --- | --- | --- |
| **Benchmarks** | **Rebuild from scratch**, the new beside the old until its CI gate is green, then the old deleted | the brief is a different design (scenarios like demos, the host known, reports saved), not an edit of six suites; the old numbers are ported where a scenario matches |
| **Tests** | **Hybrid:** keep the files that already have the right shape, rebuild the rest package by package, delete what checks words | a suite dumped at once leaves the library unguarded for the whole rebuild; package by package, coverage is compared before each old file goes |
| **Order** | benchmarks first, tests second | the scenarios are the end-to-end net under the test rebuild, and they are the part the maintainer specified |

The two share one idea: **a small number of things, each stated once.** Twelve scenarios in
place of 108 metrics; one contract per kind of object in place of a file per family.

## 4. The benchmarks, rebuilt

### 4.1 Three things, one scenario format

| | What it answers | Who runs it | Gated |
| --- | --- | --- | --- |
| **Scenarios** (`benchmarks/scenarios/`) | is this tool still right and still fast? | the maintainer, an agent, CI | yes |
| **Machine report** (the same scenarios, `--report`) | how fast is this machine, on this commit? | the maintainer, an agent | no: it is a record |
| **Comparisons** (`benchmarks/comparisons/`) | which internal option is better on a standard problem? | the maintainer, an agent | no |

### 4.2 A scenario is a short script, like a demo

One file per scenario. It builds a plant and a problem, and returns what was measured. The
maintainer opens it and clicks Run; the runner imports the same function. A sketch, the
planner's arguments left out:

```python
"""Trajectory optimization: cart-pole swing-up, direct collocation on JAX."""

from benchmarks.harness import measure, report
from minilink import CartPole, PlanningProblem, QuadraticCost, TrajectoryOptimizationPlanner

SIZES = {"tiny": 21, "full": 101}        # collocation nodes


def scenario(size="full"):
    plant = CartPole()
    problem = PlanningProblem(plant, ...)                   # the swing-up of the example
    planner = TrajectoryOptimizationPlanner(problem, ...)   # collocation, SIZES[size] nodes, JAX

    solution = measure(planner.solve)     # one cold call, then three warm ones

    return {"J": solution.cost, "x_final": solution.traj.x[:, -1]}


if __name__ == "__main__":
    report(scenario)
```

**What `measure` records, for every scenario:**

| Number | Meaning |
| --- | --- |
| `cold_s` | the first call: tracing and compilation included |
| `warm_s` | the fastest of the next three calls: interference only adds time, so the minimum is the closest to the code's own cost |
| `compile_s` | `cold_s − warm_s` |
| `repeats_equal` | the three warm results are bit for bit the same (a seeded scenario must repeat) |
| the returned values | the accuracy numbers: a cost, a final state, a gain, a return |

A scenario with a rate of its own adds it: steps per second for a training, the solve time of
one MPC tick for a closed loop, sweeps per second for value iteration.

**Two sizes:** `tiny` for CI (a few seconds each warm), `full` for a machine report.

### 4.3 The scenarios (twelve)

Each mirrors a kept example where one exists, so the benchmark guards what the demos show.
Ruled by the maintainer (2026-12-15): the arm's dynamics take the place of a SAC training,
which stays a row of the learners' comparison (section 4.7).

| # | Scenario | Tool | Plant | Backends | Its own rate |
| --- | --- | --- | --- | --- | --- |
| 1 | `simulation_racecar_loop` | `Simulator` on a closed-loop diagram | dynamic racecar and its controller | NumPy, JAX | simulated seconds per second |
| 2 | `simulation_batch_family` | a batch of rollouts over a family of parameters | pendulum | JAX | rollouts per second |
| 3 | `compile_dense_diagram` | `compile()` and one `f` call | a dense diagram of many blocks | NumPy, JAX | `f` calls per second |
| 4 | `trajopt_cartpole_collocation` | direct collocation | cart-pole swing-up | JAX | |
| 5 | `trajopt_pendulum_shooting` | shooting, the Basic install | pendulum | NumPy | |
| 6 | `mpc_racecar` | MPC in a sampled loop | dynamic racecar on a track | JAX | solve time per tick |
| 7 | `mppi_racecar` | MPPI | kinematic racecar | JAX | solve time per tick |
| 8 | `value_iteration_pendulum` | value iteration | pendulum on a grid | NumPy, JAX | sweeps per second |
| 9 | `ppo_drone` | PPO, a fixed budget of steps | planar drone | JAX | steps per second |
| 10 | `dynamics_ur5_arm` | the plant's own equations: forward dynamics `f`, inverse dynamics, and a short simulation under an impedance law | UR5 arm, six links | NumPy, JAX | `f` calls per second |
| 11 | `gradient_pid_autotuning` | the gradient of a cost through a closed loop | pendulum and a PID | JAX | gradients per second |
| 12 | `evaluation_cartpole_lqg` | Monte Carlo evaluation of a noisy loop | cart-pole with an observer | JAX | trials per second |

**Covered:** simulation, compile, the batch path, two transcriptions, MPC, MPPI, value
iteration, a learner's training, a heavy plant's equations, the differentiable path, the
stochastic judge. **Plants:** pendulum, cart-pole, racecar (kinematic and dynamic), drone,
the UR5 arm, a large diagram. **Left to the tests:** linear analysis, search (RRT),
estimation: fast code whose risk is a wrong number, not a slow one.

**Sized for a GPU report:** the batch of rollouts (2) and the PPO training (9) take a large
batch at `full` size (thousands of rollouts, of parallel environments): a small problem is
slower on a GPU than on a processor, and says nothing of the machine.

### 4.4 The machine is known

**The host record,** read at every run:

| Field | From |
| --- | --- |
| `host_id` | a short name: given (`--host mac_m3`), else detected (`github_ubuntu` when `GITHUB_ACTIONS` is set, `colab_<gpu>` in Colab, else `unknown_<os>_<cpu>`) |
| the machine | the OS, the processor, the core count, the memory |
| the accelerator | JAX's devices: `cpu`, or the GPU's name |
| the software | Python, NumPy, SciPy, JAX versions; whether Ipopt is there |
| the commit | the hash and whether the tree is dirty |
| the date | UTC |

**One baseline file per known host:** `benchmarks/baselines/<host_id>.json`, the numbers of
the twelve scenarios on that machine.

**The gate, by kind of number:**

| Number | Compared with | Rule |
| --- | --- | --- |
| Accuracy, one step (one evaluation, one integration step, one converged solve) | one committed value, the same on every host | a tolerance per number; a failure on any host is a failure |
| Accuracy, a long run (a closed loop, a training) | the base commit's beside it under `--against`, else the host's own value in its baseline, else printed only | the same |
| `repeats_equal` | `True` | a failure on any host |
| `warm_s`, the rates | **the baseline of this host** | slower than a factor of 2 fails, on a quiet named machine (the Mac); never used on the GitHub machine |
| JAX against NumPy, in the same run | the baseline's ratio | a ratio is nearly independent of the machine: gated on every host |
| `cold_s`, `compile_s` | this host's baseline | reported, and gated at a wide factor only: compile time moves with the JAX version |

**On an unknown host** (a new cloud machine, a new Colab GPU) nothing is compared in seconds.
The runner checks accuracy, repeatability and the ratios, then prints each time beside every
known host's, so an agent reads "2.1 times the Mac, 0.6 times the GitHub machine" and judges
for itself. This is what the agent needs to analyse a run independently: it never mistakes a
slow machine for a regression.

**Against the base, on any machine, with no baseline at all:** `--against <commit>` runs the
scenarios on the other commit and on this one, alternating, and compares the two. Both sides
ran on the same machine in the same minutes, so the host cancels out. It is the check an agent
uses before claiming "nothing moved" (AGENTS, "Measure before claiming"), and it is **CI's
speed gate** (the maintainer, 2026-12-15): the GitHub machine is shared and its times swing by
more than the slowdown to catch, so no stored number of seconds is gated there.

| On the GitHub machine | Rule |
| --- | --- |
| A pull request | its head against its base branch; a warm time over 1.5 times the base's fails |
| A push to `dev` or `main` | the pushed commit against the one before it, the same rule |
| Accuracy, repeatability, JAX against NumPy | gated in every run, as on any host |
| Seconds | recorded in the uploaded report, never gated; the nightly run's reports are the history where a slow drift over many small changes shows |

A scenario at `tiny` size lasts at least a few tenths of a second warm: a timing of
milliseconds is mostly noise. A scenario the base does not have is new: it is run and
recorded, not compared.

### 4.5 The three entry points

| User | Entry | What happens |
| --- | --- | --- |
| The maintainer | open `benchmarks/scenarios/mpc_racecar.py` and Run; or `benchmarks/run_all.py`, a list of names at the top | the table of that scenario on this machine, beside its baseline |
| An agent | `python -m benchmarks check` (all, tiny) · `check mpc_racecar ppo_drone --size full` · `check --against dev` | pass or fail per number, the host named in the first line, the exit code |
| CI | the `regression` job: `python -m benchmarks check --size tiny --against <base>` | the change against its base in the same job (section 4.4); the report uploaded as an artifact |

`tests/run/run_regression_gates.py`, the maintainer's present entry, calls the new runner.

### 4.6 The machine report

`python -m benchmarks report --host colab_a100 --size full` runs every scenario (cold, three
warm) and writes two files:

- `benchmarks/reports/2026-12-15_colab_a100_09dc6d21.json`: the host record and every number;
- the same as a Markdown table, readable on GitHub.

**Which reports are committed** (the maintainer, 2026-12-15): a report of a named host (the
Mac, a Colab GPU, a workstation) is committed in `benchmarks/reports/`, a few kilobytes
each, so the machines' history reads on GitHub. A report of an unknown host is written and
left untracked. The GitHub machine's reports are uploaded as artifacts of their job and
never committed: a run every night would bury the named ones.

`--save-baseline` also writes `baselines/<host_id>.json`, the step that makes a machine a
known host.

**On Colab** (the maintainer, 2026-12-15): no notebook; `benchmarks/README.md` gives the two
lines to paste in a cell, the clone with its install and the report command. The report's
files are downloaded and committed by hand: no token is put in a notebook.

### 4.7 Comparisons

`benchmarks/comparisons/`, one script per question, each a table of every option on a
standard problem. Never gated, run by hand or by an agent.

| Script | Rows | Columns |
| --- | --- | --- |
| `ode_solvers.py` | every solver, on NumPy and on JAX | error against a tight reference, time, function evaluations |
| `backends.py` | the twelve scenarios | NumPy and JAX: cold, warm, the ratio |
| `transcriptions.py` | direct collocation, shooting, multiple shooting, by solver | cost, iterations, solve time, constraint residual |
| `optimizer_methods.py` | every `Optimizer` method on textbook programs | optimum error, iterations, time |
| `value_iteration_backends.py` | the value-iteration backends by grid size | time per sweep, agreement of `J` |
| `rl_methods.py` | PPO, SAC on two or three plants | return against steps, steps per second |

**One tool for all of them:** `benchmarks.harness.table(rows, columns)` runs a grid of
options through `measure` and prints, and saves, one table. Where the library already has
the comparison (`problem.compare(...)` on planners), the script uses it and adds the timing.

### 4.8 The layout and the size

```
benchmarks/
  README.md            the three users, the commands, how to add a scenario
  __main__.py          check · report · compare
  harness.py           measure, report, table
  host.py              the host record and its detection
  gate.py              baselines, the comparison rules
  run_all.py           the maintainer's file: a list of scenario names
  scenarios/           twelve files
  comparisons/         six files
  baselines/           one JSON per known host
  reports/             the saved machine reports
```

About 2 000 to 2 500 lines of Python against 7 100 today. `public_names.py`, which is not a
benchmark, moves beside the test that uses it.

### 4.9 What moves from the old benchmarks

- **Accuracy numbers on a matching scenario** (the cart-pole collocation cost, the MPC
  trajectories, the value-iteration agreement) are ported as that scenario's values.
- **Accuracy numbers that are textbook checks** (a final state against a tight reference, the
  compiled `f` against the native one) move to the tests' math layer.
- **The synthetic fixture systems** stay only where scenario 3 uses them.
- **The old suites, baselines and host profiles** are deleted once the new gate is green in CI.

**The old accuracy numbers no scenario took** are replaced by the first files of the
tests' math layer, `tests/math/`, each number against a closed form or a tight reference
rather than a pinned output, on both backends:

| Old number | Its replacement |
| --- | --- |
| simulation final states and checkpoints against a SciPy reference | `test_simulation.py`: each fixed-step solver's order on `ẋ = Ax` against `e^{At} x₀`; each adaptive preset within its tolerance; a state-feedback loop against `e^{(A − BK)t} x₀`; a sampled loop against `(A_d − B_d K)ᵏ x₀`; the double pendulum against an eighth-order solve at 10⁻¹³ |
| the dense diagram's `dx_residual` | `test_compile.py`: the compiled dense diagram against its linear equations `ẋ = N x + e₀`; the compiled pendulum against its equation of motion |
| the optimizer goldens | `test_optimization.py`: each method at the known optimum of five textbook programs; gradient descent's closed-form contraction on a quadratic; Adam's first step |
| the trajectory-optimization rebuild parity | `test_trajectory_optimization.py`: the minimum-energy transfer `J* = 12/T³` reached at second order by every transcription; multiple and single shooting on one discrete optimum |
| the MPC loop parity | `test_mpc.py`: the LQ plan's cost against the Riccati value `x₀ᵀPx₀` at second order; the sampled loop and the dual-rate loop against the loop by hand |

A sign flipped in an equation (the pendulum's gravity, an RK4 weight, the Euler step, the
collocation defect, the cost's quadrature, the gradient step, Adam's bias correction) fails
at least two of them.

Ported as scenario tolerances: the value-iteration agreement of JAX with NumPy
(`max_rel_dJ` within 0.01, policy disagreement within 0.02). Not ported: the cart-pole
showcase cost (another problem than the collocation scenario's) and every number of
seconds.

## 5. The tests, rebuilt

### 5.1 The layers

A test is kept when it answers one of four questions. Folder names say which.

| Layer | The question | Size | Runs |
| --- | --- | --- | --- |
| `tests/contract/` | does every public object build, wire, run on both backends and differentiate? One file per kind of object, parametrized over the catalog | about 2 000 | every push |
| `tests/math/` | is the number right against a textbook value or a closed form? One file per chapter: linear analysis, control design, simulation, optimization, trajectory optimization, dynamic programming, MPC and MPPI, learning, estimation, plant physics | about 6 500 | every push |
| `tests/core/` | the machinery a user never sees but every tool stands on: the parameter tree, the draws, the scoring formula, compile against the reference | about 2 500 | every push |
| `tests/behaviour/` | the refusals whose absence gives a wrong number, as one table per package; the plot verbs, as one table of "returns its record on every renderer" | about 1 600 | every push |
| `tests/repo/` | the repository's own rules, reduced (section 5.6) | about 900 | every push |
| `tests/conftest.py` | shared plants at fixed points, four reference problems, a `backend` fixture | about 400 | |

**Target:** 13 000 to 15 000 lines, under 60 s on the Mac.

**Outside pytest, as today:** the demo and notebook runners, and the benchmark scenarios,
which are the end-to-end layer.

### 5.2 What good practice says here

- **Test what a user can observe.** A number, a shape, a refusal, a figure's record. A test
  of an internal helper follows the helper and is not rebuilt.
- **One statement, one place.** "Every plant has ports and `params`" is one parametrized
  test, not a test in each family's file.
- **Shared fixtures, no local plants.** A test file defines a plant only when the plant is
  the subject.
- **A backend is a parameter.** The `backend` fixture replaces the twin classes.
- **Each number says where it comes from:** a closed form in the test, or a textbook page.
  A number pinned from the code's own output guards against change, not against error; it
  belongs to the scenarios.
- **A message is tested by its error type and one key word,** never its full text.
- **Slow is rare and marked.** A case over two seconds is shortened, shares a compiled
  function, or is marked `slow`.

### 5.3 What is kept as it is

The review's list, checked against `dev`: `test_contract.py`, `test_catalog_backends.py`,
`test_engine.py`, the short law-in-symbols files (`test_tires.py`, `test_terrain.py`,
`test_geometric_control.py`, `test_finite_horizon.py`, `test_lqr_planner.py`,
`test_analysis_riccati.py`), and the physics of the suspension car and the racecar. They
move into their layer unchanged.

### 5.4 What is deleted without a replacement

- Tests of renderer internals and of printed text.
- Tests of internal mechanisms no user reaches, and of options no consumer takes, when the
  option has no code of its own (the option's code is the maintainer's ruling, TODO §1.12).
- The twin classes, `test_v03_core.py` as a file (three or four of its numbers move to the
  math layer), `test_benchmark_helpers.py`.

### 5.5 How a package is rebuilt

One package at a time, in the order core, simulation, analysis and control, planning,
learning, catalog, graphics:

1. write the new files;
2. **coverage:** the package's statement coverage under the new files is not below the old
   one, apart from a written list of dropped lines;
3. **mutation:** flip a sign in five to ten of the package's equations, one at a time, and
   confirm a new test fails for each; an equation no test catches gets a test;
4. only then delete the old files, in the same commit.

### 5.6 The repository's own rules, reduced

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

## 6. The ladder: three levels, one entry each

Everything that checks the library (the tests, the scenarios, the demos, the notebooks) sits
on one of three levels, by how long it takes. A level includes the ones below it.

| Level | Budget | What runs | When |
| --- | --- | --- | --- |
| **Fast** | about a minute on the Mac | lint and format; the test layers, the `slow` cases left out; the Basic install (no JAX) and the full one | every push, every pull request; an agent after each commit |
| **Medium** | a few minutes | the fast level; the scenarios at `tiny` size, gated; the examples and the tutorial notebooks; the docs build | every pull request and every push to `dev` or `main`; an agent before a handoff |
| **Long** | up to an hour or more | the medium level; the `slow` tests; the scenarios at `full` size with a saved report; every demo and every notebook; the other Python versions and the laptops' operating systems; the comparisons, on demand | nightly on `dev`, before a release, and on demand |

**One entry per level, for each user:**

| User | Fast | Medium | Long |
| --- | --- | --- | --- |
| The maintainer | `tests/run/run_fast.py` | `tests/run/run_medium.py` | `tests/run/run_long.py` |
| An agent | `python -m tests.run fast` | `python -m tests.run medium` | `python -m tests.run long` |
| CI | the `fast` job | the `medium` job, after `fast` passes | the `nightly` workflow, and a `workflow_dispatch` button |

The single checks stay reachable on their own (`pytest tests/math`, one scenario's file,
`python -m benchmarks check mpc_racecar`): a level is a list of those, written once, in
`tests/run/levels.py`, which the three entries and the workflows read.

**How a check gets its level:**

- **A test** is fast unless it is marked `slow`. The mark is given by measurement: a case
  over two seconds on the Mac is shortened, or marked. No third mark: a test is not
  "medium".
- **A scenario** is medium at `tiny` and long at `full`. The size is the only difference, so
  the two levels cannot drift apart.
- **A demo or a notebook** is medium when it is one of the kept examples and tutorials, long
  otherwise.
- **A comparison** is never on a level: it answers a question, it is run when the question
  is asked.

**CI stays minimal by construction** (the triggers ruled by the maintainer, 2026-12-15):

- A push to a feature branch runs `fast` only. A pull request adds `medium`, which starts
  only when `fast` is green, so a lint failure costs one minute and not twenty.
- A change that touches only Markdown runs the document checks and nothing else (a path
  filter on the workflow).
- `long` never runs on a push. It runs nightly on `dev` when `dev` moved that day, and from
  the button; its scenario report is uploaded, so the GitHub machine's speed has a history.
- The jobs of today's workflow (`test`, `regression`, `notebooks`, `docs`, `packaging`,
  `pythons`, `laptops`) are sorted onto the three levels, with nothing dropped: `test` and
  `packaging` are fast; `regression`, `notebooks` and `docs` are medium; `pythons`,
  `laptops` and the nightly demo sweep are long.

## 7. The overnight run

Two runs, each by a cloud agent on minilink alone, under AGENTS' rules for automatic runs:
one feature branch from `dev`, one commit per row, one pull request at the end, never merged
by the agent.

**Night one, the benchmarks:**

| Step | Done when |
| --- | --- |
| The harness, the host record, the gate | `measure` and the host record have their own tests; a scenario runs from its file and from the runner |
| The twelve scenarios, tiny and full | each runs cold and warm, repeats bit for bit, in the time budget |
| The gate against the base (`--against`) | the two commits run alternating in one job; on the agent's machine, the same commit against itself passes five times of five |
| The CI gate switched to the new runner | the `regression` job is green on the pull request |
| The ladder (section 6): `tests/run/levels.py`, the three entries, the workflows sorted onto the levels | each level runs from its entry on the agent's machine in its budget; the pull request's `fast` and `medium` jobs are green |
| The comparisons and the table tool | each script prints its table on the agent's machine |
| The old benchmarks deleted, the docs updated | `benchmarks/README.md`, tests/README.md's tables, AGENTS' gate table name the new commands |
| A proof the gate works | a deliberate slowdown (a `sleep` in a solve, a JAX path forced to NumPy) on a scratch commit fails the gate; reported, not committed |

**Night two, the tests,** started only once the first pull request is merged into `dev`: its
own branch and pull request; the layers' folders and the shared fixtures, then section 5.5
package by package, one commit per package.

**The agent stops and asks when:** a scenario cannot be made to repeat bit for bit; a number
ported from an old baseline does not reproduce; a package's coverage cannot be held without a
test of an internal; a mutation survives and the equation is in a demo's path; anything
needs a change inside `minilink/`. Every other open choice takes this plan's recommendation
and is logged in the pull request ("decisions taken during the run").

**What the cloud agent cannot do:** record the Mac's baseline or a Colab GPU's. Each is one
command for the maintainer afterwards (`python -m benchmarks report --host mac_m3
--save-baseline`).

## 8. What the plan does not change

- The demo, notebook and catalog runners (`tests/demo_checks/`).
- Any code under `minilink/`: a defect a new test finds is reported (KNOWN_ISSUES), fixed in
  its own change.
- The examples: a scenario mirrors an example, it does not import it, so the maintainer
  tunes a demo without moving a benchmark.

## 9. What the maintainer ruled (2026-12-15)

The seven answers the draft waited for, each recorded in the section it shapes. Nothing
waits: the first run can start.

1. **The twelve scenarios** (section 4.3): ruled, the arm's dynamics in place of SAC. The
   `tiny` budget holds on the fastest GitHub runner too: the arm's JAX calls and the
   racecar's JAX loop are sized up until they last a few tenths of a second there.
2. **Seconds in CI:** ruled, the change against its base in the same job (section 4.4), at a
   factor of 1.5 with three alternating rounds a side, the fastest of each side compared. The
   measured spread of one library against itself: within 0.76 to 1.25 on the cloud agent's
   machine, 0.73 to 1.41 on GitHub, the widest the multiple-shooting solve on NumPy; a third
   round narrows every timing's minimum without a rule of its own for one scenario.
3. **The saved reports:** ruled, committed for named hosts, the GitHub machine's as artifacts
   only (section 4.6). The GitHub machine still gets a baseline, never gated in seconds: the
   nightly run writes it at both sizes, and it is committed by hand, so a run elsewhere prints
   its times beside the GitHub machine's.
4. **The Colab entry:** ruled, a documented one-liner in `benchmarks/README.md` (section 4.6).
5. **The repository-rule tests:** ruled, reduced as in section 5.6.
6. **The ladder's triggers:** ruled, as section 6 writes them. A push to a branch with an open
   pull request runs `fast` twice, once for the push and once for the pull request: kept, so
   a branch without a pull request still has CI. The full install's test run prints its
   twenty slowest tests, the means to find what slows it.
7. **Accuracy across machines:** ruled after the Mac's first report, where four scenarios'
   long-run values (the racecar's 60 s JAX loop, the MPC lap, the PPO training, the arm's
   impedance run) left their tolerance while every one-step value held. A long run's values
   are checked against the host's own, recorded by `report --save-baseline`; each such
   scenario also gives a one-step value, held on every host: the racecar's first RK4 step,
   the MPC's first plan solved to convergence (the loop's loose stop moves its first command
   by 300 % under a 1e-13 change of the start; converged, by 2e-8), MPPI's first plan, and
   the untrained PPO law. A host with no baseline of its own (a GitHub runner, whose
   processor model changes between runs) gates a long run's values only against the base
   commit run beside it (`--against`); otherwise they are printed. Ruled after the MPC lap
   ended 11 % apart on an AMD EPYC runner, and the arm's run moved between a pip and a
   conda environment on one machine.
   The host record also holds the environment under the versions: each package's
   installer (pip or conda), the BLAS each was built against and the BLAS, LAPACK and
   OpenMP libraries loaded, the thread variables. When it differs from the baseline's, the
   seconds are printed, not gated, and the run asks for the baseline again. Ruled after the
   same versions measured 22 times apart on one scenario between conda-forge builds and pip
   wheels on one machine. The baselines are recorded in one pinned speed environment, pip
   wheels at exact versions on Python 3.13 (`benchmarks/requirements.txt`), where CI's
   scenarios run too; a change of a pin records every baseline again.
8. **One night or two:** ruled, two runs: the benchmarks and the ladder first, as one pull
   request the maintainer reviews and merges; the tests after, on top of it (section 7).
