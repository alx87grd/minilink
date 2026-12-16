# The consolidation: the inputs of the maintainer's pass over demos and features

**What it is:** everything the maintainer's pass needs in one place: the demos to add later
(§4; the demo set itself is sorted), what the kept surface runs of the library (§5), one
recommendation per area of the repository (§6, §7), the candidates behind the kept surface
(§8), and the test layers of the clean slate that follows (§9). The sums, a suggested order
and the open questions close it (§10 to §12); §13 measures the candidates again on `dev`, by what every consumer runs. Its decision ids carry the `MS-` prefix
(docs/plans/README.md). The row and its "done when": [TODO.md](TODO.md) §1.12; the size
orientations: §1 below.

**Written against** release `0.4.0`: a name or file the core simplification has since merged, moved or removed is cited as it was (CHANGELOG, "Unreleased").

## 1. The goal and the rulings

**The goal:** a surface designed from the core outward, small enough that the maintainer
knows every demo and every test layer, and a CI that answers in minutes.

- **Nothing is deleted before the maintainer's pass.** He decides himself which demos and
  which features stay. This document lists candidates, recommendations and drafts, not
  decisions: "delete", "move" and "reduce" name what the maintainer may choose, not what an
  agent does. The pass is under way (2026-12-02): the demos are sorted (the kept set in `examples/`, the
  others in the teaching repository or the workbench, the holding folder `triage/` and the
  top-level `experimental/` gone); the features are next. The `triage/` paths
  below are those the scripts had when each table was drawn.
- **The value-iteration animations stay** (`animate_cost_to_go`, `animate_control_law`): they
  are used in class, whatever the demo set. They are in no candidate row. The sweep history
  they replay (`record_history=True`, `record.history`) is not separately removable: the
  animations read it.
- **MS-D1, tests (2026-11-07):** at the end of v0.4 the maintainer rebuilds a minimalist
  demo set himself; once the new demos are what he wants, the test infrastructure is rebuilt
  from scratch around the new library (§9).
- **MS-D4, the demo set (2026-11-07):** the maintainer's; sorted on 2026-12-03 into the 11
  scripts and 4 games of `examples/` ([repository-structure.md](repository-structure.md) §4).
- **The notebooks (2026-11-13):** the course and topic notebooks live in the teaching
  repository ([repository-structure.md](repository-structure.md)); their content and their
  teaching are the maintainer's, and no row here changes what one does.

**How the consolidation is judged** (the maintainer, 2026-11-12). It is a consolidation, not a
redraft at equal size: the code converged over v0.3 and v0.4 while what surrounds it grew (a
test per rule, a doc section per ruling, a plan doc per run). Its success is measured in lines
removed; the orientations below guide whoever does the work, they are not a budget and no check
enforces them.

| Part | Measured 2026-12-04 (tracked files) | Orientation after the consolidation |
| --- | --- | --- |
| Library (`minilink/`) | 82 685 lines, 284 files | 55 000 to 60 000 lines |
| Tests | 46 787 lines, 103 files | 12 000 to 15 000 lines |
| Benchmarks | 6 151 lines | 1 000 to 2 000 lines (the regression gate) |
| Demos | 11 scripts and 4 games in `examples/` | 12 to 15 scripts |
| Tutorial notebooks | 18 | 6 to 8 |
| Governance and plan docs | 9 431 lines, the clean-room reports aside | 1 500 to 2 000 lines |

- **The order:** the list of examples, each naming the core tools it shows (the maintainer's);
  the core cut, one decision at a time, by what no example and no course notebook uses, with
  the tests still in place; the tests rebuilt around the examples and each module's
  mathematical contracts; the docs collapsed; the release.
- **The tests are the net of the core cut:** rebuilt after it, not before. The ones that check
  words and conventions rather than numbers can go first.
- **"Reads like a textbook" is the bar of the core math objects** (the plants' equations, the
  control laws, the planners' algorithms), not of the whole library: the machinery and the
  drawing code are judged on robustness, and their size is not a concern.
- **A rule is held by a test only when breaking it gives a wrong number or a broken example;**
  the others live in RULES and in review. A pass that adds more scaffolding than it removes is
  not a consolidation.

**The constraint:** the course PDFs link course notebooks by path, on minilink's `main`
(`Notes_OptiRL.pdf` 12, `Notes_SystemesAsservis.pdf` 4, checked 2026-10-30). The links move
with the merge of `dev` into `main` after the term (repository-structure.md §2); a notebook
on an active course's list is not renamed or moved during its term.

## 2. How to read the tables

### 2.1 How each area was judged (§6, §7)

Usage by the current demos is one input among nine, and never the deciding one.

| # | Criterion | What it asks |
| --- | --- | --- |
| 1 | **Course material** | Does a chapter, a lab or a homework of GRO860, GRO501 or GMC714 need it? If yes it stays, used by a demo today or not. |
| 2 | **Direction** | Is it a building block of where the library goes (one problem for every planner, the evaluation pipeline, differentiable everything, certificates, the vehicle ladder)? |
| 3 | **Coupling** | A leaf nobody imports costs almost nothing to keep. A gear many files import costs on every refactor. |
| 4 | **Noise for a reader** | Does it sit in the path of someone learning the library (the top-level names, a package's listing), or out of the way in a catalog? |
| 5 | **Textbook value** | Is it a readable reference implementation of a chapter of the notes (the way `dp.py` is)? |
| 6 | **Trust** | Is it exercised by anything, or is it code that claims to work and never runs? |
| 7 | **Dependency weight** | Does it pull an optional install (SB3, torch, MeshCat, pygame, Plotly, Ipopt) or CI time? |
| 8 | **Duplication** | Is it a second way to do what another part already does? |
| 9 | **Reversibility and timing** | A move after a snapshot tag is reversible; a rename during a term breaks course links. |

**Recommendations:** keep · clean (keep, tidy the code) · minimize the surface (keep the
feature, fewer public names and options) · reduce to core (keep one small feature, drop the rest) ·
move to the teaching repo (public, pinned to a release) · move to the research repo (private) ·
move to the scratchpad (personal, private) · delete.

**Priority:** 1 = do first (safe, large gain in clarity) · 2 = do with the API review ·
3 = when the file is next touched, or leave.
**Confidence:** H = I would do it without asking · M = sound but your call matters ·
L = I miss information; the row says what.

**Measured columns.** Lines: `wc -l` on the files named, blank lines included, rounded
(re-counted 2026-11-18, after the plotting contract; the library is 81 600 lines, 65 900 of
them not blank). Use: share of statements run by the kept surface (the showcase, the
tutorials, the nine proposed demos, the 25 course and topic notebooks, since moved to the
teaching repository; §5.1), with its blind spots (MeshCat, pygame, real
time, the SB3 notebooks did not run). The use column is the run of 2026-11-12 and was not
repeated: the plotting files and the region of attraction changed since. Imported by: library
files that import the module.

### 2.2 How the internals were measured (§8)

- **Every definition counted.** All 3 837 functions, methods and classes of the kept library
  were listed with where their name appears (library, kept examples, old demos and projects,
  tests) and whether the kept surface runs them (the coverage run of §5.1).
- **Three independent readers**, one per zone (core, compile and simulation; planning,
  optimization and learning; graphics, analysis and control), each told to verify a claim by
  search before reporting it. Their 66 findings were then checked here: about fifteen against
  the code, each of them holding with one correction; the rest are as reported.
- **"No caller"** means none in the library, the tutorials, the proposed demos or the course
  notebooks. A test does not count as a caller.
- **Line counts are estimates** from the readers, to the nearest ten or so, unless a file is
  named with its size (`wc -l`; "not blank" where said).
- **Re-checked 2026-11-18,** after the plotting contract and the cut of the region of
  attraction: every name in the tables exists, the callers are re-counted by search over
  `minilink/`, `examples/`, `tests/` and `benchmarks/`, and the rows whose subject is gone
  are removed. The readers' line estimates and the "written N times" counts of §8.1 and §8.5
  were not re-measured.

## 3. What the courses need

| Course | Topics (the site, the notes' table of contents) | What it pins in the library |
| --- | --- | --- |
| **GRO860**, reinforcement learning and optimal control (fall) | cost and policy; dynamic programming on a grid; stochastic and minimax control; partial observation and estimation; Bellman equations, value iteration, policy evaluation; LQR and LQG; planning algorithms, receding horizon; Q-learning, SARSA, exploration; function approximation; policy gradient, actor-critic, PPO; Gymnasium and Stable-Baselines3 lab | `PlanningProblem`, the grid and `DynamicProgrammingPlanner`, `LookupPolicy`, the cost-to-go and control-law plots, `lqr`, `kalman`, `lqg`, the tabular learners and exploration rules, the linear approximators and features, REINFORCE, actor-critic, PPO, `NeuralPolicy`, `evaluate` and `compare`, MPC and MPPI, the Gymnasium interface, pendulum, cart-pole, double integrator, drone, quarter-car suspension, the grid world |
| **GRO501**, classical control (the racecar APP) | modelling and block diagrams, linearization, transfer functions; poles, root locus, Bode, margins, step specifications; PID, lead; sensitivity functions; digital implementation; state space, controllability, LQR, pole placement, nested loops, observer and Kalman filter, reference scaling | the whole of `analysis/` except the region of attraction, `control/siso.py`, `state.py`, `design.py`, `estimation/`, `blocks/`, `core/discrete/`, the diagram operators, `KinematicBicycle`, `LongitudinalTorqueCar` |
| **GMC714**, robotics: modelling and control (winter, from January 9) | phase plane; arm kinematics and dynamics; impedance control; computed torque, sliding mode, adaptive control; vehicle modelling with tire slip, the dynamic bicycle; trajectory optimization and RRT | the phase plane, the manipulators and `UR5Manipulator`, `Impedance`, `JointImpedance`, `TaskImpedance`, the task-space kinematic laws, `ComputedTorque`, `SlidingMode`, the vehicle ladder and tires, `TrajectoryOptimizationPlanner`, `RRTPlanner` |

Research on the site that points the direction: low-adhesion and off-road vehicle control,
dimensionless policies, closed-loop stability of learned policies, estimation for inspection
drones, impedance and force control of arms, sampling-based planning.

Three corrections this makes to the usage-only reading of §5.1: the
computed-torque and sliding-mode laws (0 % run) are GMC714 week 5; the tabular learners (27 %)
and the linear approximators (0 %) are the centre of GRO860; the region of attraction (0 %)
is the direction of the stability research.

## 4. Demos to add later

The demo set is sorted (2026-12-03): `examples/` holds 11 scripts and 4 games, `tutorials/` 18
notebooks, and the rest went to the teaching repository, the workbench or deletion
([repository-structure.md](repository-structure.md) §4). What stays here is the list of
candidates for later and the rule that keeps the set small.

### 4.1 Candidates (noted 2026-11-12, none drafted)

The maintainer's to pick:

- **Identification of a car from a driving log, by gradient through the simulator:** the
  differentiable path has no demo on anything larger than a pendulum's gains; the numbers
  to find are the tire parts' (`params["tire"]`).
- **A rocket landing that works:** the README's front row shows one, and
  `rl/rocket_landing_rl.py` did not learn it; by a larger training budget, or by
  trajectory optimization with feedback.
- **One controller on the kinematic, the dynamic and the 3-D car:** after the ruling on the
  3-D car's rear axle (QUESTIONS.md).

### 4.2 The rule that keeps the set small

- A new demo tells a story none of the others tells.
- A new plant goes in the catalog, with its own hello-world.
- A new tool gets a tutorial section, and a line in demo 1 when it is a planner.

Decided with the set (TODO §1.12): the supported plants (K8-3).

## 5. What the library carries, measured

### 5.1 What the kept surface runs of the library (measured 2026-11-12)

A first input for the core cut. Every notebook and script of the surface as proposed was
run under line coverage of `minilink/`: the showcase, the 16 tutorials, the 9 proposed
demos and the 25 course and topic notebooks, 51 runs on one cloud machine. The library had
32 741 executable statements. Not repeated since: the plotting contract rewrote the plot
code of `graphical` and `planning`, the region of attraction went from 910 lines to 400, and
a ninth core notebook (plots and animations) joined, so the `graphical`, `planning` and
`analysis` rows are the ones to re-run before they decide anything.

| Package | Statements | Run by the showcase, basics, advanced and demos | + core notebooks | + course notebooks |
| --- | ---: | ---: | ---: | ---: |
| `planning` | 7 386 | 62 % | 65 % | 72 % |
| `core` | 6 762 | 72 % | 77 % | 79 % |
| `graphical` | 5 060 | 48 % | 48 % | 54 % |
| `dynamics` | 4 989 | 44 % | 45 % | 45 % |
| `analysis` | 1 481 | 49 % | 51 % | 66 % |
| `control` | 1 360 | 47 % | 47 % | 53 % |
| `simulation` | 1 333 | 32 % | 35 % | 35 % |
| `experimental` | 1 326 | 0 % | 0 % | 0 % |
| `learning` | 1 113 | 57 % | 57 % | 57 % |
| `optimization` | 1 105 | 73 % | 79 % | 79 % |
| the rest | 826 | | | |
| **all** | **32 741** | **54 %** | **57 %** | **61 %** |

- **Never imported by anything kept:** 29 files, 3 258 statements: `experimental/` whole
  (1 326); `analysis/lyapunov.py` (321 statements then) and `modal.py`; `control/geometric.py`,
  `modelbased.py` and `stochastic.py` (454 together); `dp_jax.py` and `approximation.py`
  of dynamic programming (306); the boat and the three bodies with the boat's skin; the
  Plotly live signal plot (the Plotly control-plot backend is gone); `multiple_shooting.py`; the static
  simulator.
- **Imported and mostly not run:** catalog plants nothing kept uses (the plane, the arms
  other than the UR5, the double pendulum, the longitudinal cars, the mountain car, the
  linear mass-spring-dampers: about 1 300 statements); the tabular learners and SAC
  (240); `core/inspect.py` (106 of 154 not run).
- **Kept alive by the course notebooks alone:** the Gymnasium interface, the sensitivity
  functions and the time responses, parts of the fields, the costs and the step problems.
- **What the measure cannot say:** the MeshCat and pygame renderers, the realtime simulator
  and most of the 3-D car read as unused because the runs replaced MeshCat by matplotlib
  and skipped the games; four course notebooks did not run (Stable-Baselines3, PyTorch and
  Gymnasium's extras are not installed); a statement not run is not a statement to remove
  (refusals, the other backend, an option nobody passed here). The Ipopt optimizer reads as
  unused for the same reason.

### 5.2 What a count of every definition says

| Fact | Measure |
| --- | --- |
| Code named nowhere at all | 5 definitions, 120 lines |
| Code named only by tests | 18 definitions, 300 lines |
| Departing features (experimental, path-tracking laws, boat, three-body) | referenced outside their own files only by export-table lines: they lift out with no surgery |
| Plotly | the exception: 22 library files name it |
| Validators (`require_*`) | 299 functions, 2 340 lines, 3 % of the lines; 47 never run by the kept surface and about ten exact duplicates (the count of 2026-11-12) |
| Docstrings | 13 000 lines of the library's 81 600 (65 900 not blank) |
| `if __name__ == "__main__"` blocks inside the library | 37 files, 490 lines |
| Export tables | 267 public names in 389 entries; 120 names are listed in two tables (the count of 2026-11-12) |

So the library is not carrying dead weight in the plain sense. What it carries is of five
kinds: **twins** (the same logic written twice), **reporting extras** (animations, histories,
live plots built for old demos), **the large drawing code** (a second plot library, the 3-D
renderer, the skins), **options nobody passes**, and **leftovers** of removed designs.

## 6. The library by area (`minilink/`, 81 600 lines at the 2026-11-12 count)

### 6.1 Core and compile

| Chunk | Lines | Use | Recommendation | Pri. | Conf. | Why |
| --- | --- | --- | --- | --- | --- | --- |
| The `System` family, diagrams, wiring, params, roles, signals, kinematics (`core/system.py`, `diagram.py`, `wiring.py`, `assembly.py`, `closed_loop.py`, `operators.py`, `params.py`, …) | 5 500 | 70–90 % | keep, clean | 2 | H | The gear everything turns on (`system.py` imported by 78 files). Only your API review should move it; the 19 inconsistencies logged in QUESTIONS are its input. |
| The core math objects (`trajectory.py`, `sets.py`, `costs.py`, `distributions.py`) | 2 400 | 68–86 % | keep, clean to textbook | 2 | H | The objects a student reads. The place where "reads like a textbook" matters most. |
| Fields (`core/fields.py`: `Field`, `GridField`, `MarginField`, `QuadraticField`, `EllipsoidSet`, field costs) | 950 | 50 % | minimize the surface | 2 | M | A building block of the direction (cost-to-go as a terminal cost, margins, safety), imported by 16 files. Too many classes for what is used today; decide in the API review which ones are the object and which are helpers. |
| Shaping (`core/shaping.py`: hinge, excess, barrier, occupancy) | 175 | 56 % | keep | 3 | H | Small, and the lane costs of the racecar demos and both research projects use it. |
| Inspection text (`core/inspect.py`, `reporting.py`) | 320 | 27 % | minimize the surface | 3 | M | One formatter per object type, imported by 16 files, mostly not run. Worth one pass: keep `repr` and the notebook display, drop what no object calls. |
| Compile (`core/compile/`: plan, compiler, evaluators) | 3 900 | 57–93 % | keep, clean | 2 | H | A gear: every simulation, planner and gradient goes through it. `evaluators/discrete.py` (846 lines) and `jacobian.py` (57 %) are the two to read first; the three defects in KNOWN_ISSUES live here. |
| Sampled and step systems (`core/discrete/`) | 1 400 | 57–79 % | keep | 3 | H | GRO501's digital implementation and the `%` operator. |
| Facades (`core/facades/`: the methods `sys.plot…`, `sys.animate`, `sys.compute_trajectory`) | 1 700 | 50–63 % | minimize the surface | 2 | M | The first thing a student types. Half of each file is options nobody passes; the API review decides which keywords stay. |
| Paths and shapes (`core/geometry/`) | 600 | 62–80 % | keep | 3 | M | Tracks and obstacles need it; its plan doc (geometry-module.md) is open. |

### 6.2 Analysis, control, estimation, blocks

| Chunk | Lines | Use | Recommendation | Pri. | Conf. | Why |
| --- | --- | --- | --- | --- | --- | --- |
| Linear analysis (`linearization`, `linear`, `frequency`, `time_response`, `sensitivity_functions`, `structural`, `riccati`, `derivatives`, `equilibria`, `discretization`) | 3 300 | 75–100 % with the course notebooks | keep | 3 | H | All of GRO501. Leaves, well tested, low upkeep. |
| Region of attraction (`analysis/lyapunov.py`) | 400 | 0 % | keep | 3 | H | Reduced to its core: `region_of_attraction`, its certificate and one plot. A leaf (nothing imports it), the direction of the stability research. One old demo calls it. |
| Modal analysis (`analysis/modal.py`: `poles`, `modal_analysis`, `animate_modal`) | 200 | 0 % | keep | 3 | M | A small leaf, a classic of vibrations teaching, and `poles` is used by GRO501. No course of the three animates modes today; if none will, it goes to the scratchpad. |
| Classical and state-space laws (`control/siso.py`, `state.py`, `design.py`) | 1 200 | 86–96 % | keep | 3 | H | GRO501. |
| Arm laws (`control/impedance.py`, `robotic.py`) | 770 | 63 % | keep | 3 | H | GMC714 weeks 4–5 and the UR5 demo. |
| Computed torque and sliding mode (`control/modelbased.py`) | 270 | 0 % | keep | 3 | H | GMC714 week 5. Unused by the kept demos, needed by the course. |
| Path-tracking laws (`control/geometric.py`: pure pursuit, Stanley, line of sight, heading) | 620 | 0 % | move to the research repo | 1 | M | You called path tracking research. Four public names at the top level for a topic no course teaches. Called by four old racecar demos, no project and no tutorial; they would travel with the path-tracking research. If one stays as a teaching example, keep pure pursuit alone. |
| Neural policy (`control/neural.py`) | 340 | 70 % | keep | 3 | H | What every learner returns. |
| Gaussian policies (`control/stochastic.py`) | 260 | 0 % | delete, or keep as the notes' stochastic-policy object | 2 | M | Traced: no library file calls them (only the export table of `control/` names them; the learners sample through their own `policy.py`), no example either; three test files do. Your call: they are the textbook object `π(u | x)` as a block. |
| Observers (`estimation/`) | 375 | 87–92 % | keep | 3 | H | GRO501, the LQG chapter of GRO860, the estimation research. |
| Signal blocks (`blocks/`) | 1 230 | 48–100 % | keep | 3 | H | Small leaves, the vocabulary of diagrams. |

### 6.3 Dynamics catalog

A catalog plant is a leaf: nothing depends on it, and it is out of a reader's path. The
question for each is trust and size, not use.

| Chunk | Lines | Use | Recommendation | Pri. | Conf. | Why |
| --- | --- | --- | --- | --- | --- | --- |
| Abstractions (`state_space`, `mechanical`, `manipulator`) | 1 070 | 67–72 % | keep | 3 | H | The base classes of the catalog. |
| `GeneralizedMechanicalSystem` | 230 | 17 % | keep, check | 3 | M | Two plants subclass it, the boat and the 3-D plane. If the boat leaves it has one subclass, and it is `MechanicalSystem` with one extra matrix: fold it then. |
| Pendulum, cart-pole, double pendulum | 1 250 | 16–62 % | keep | 3 | H | The teaching plants of all three courses. A third pendulum file is a leaf. |
| Mass-spring-damper, integrators, oscillators | 720 | 23–48 % | keep | 3 | H | The README's example, the double integrator of GRO860, Van der Pol and Lorenz for the phase plane. |
| Manipulators (`arms.py`: one to five links, kinematic; `ur5.py`) | 1 650 | 13 % / 82 % | keep, clean `arms.py` | 2 | H | GMC714 weeks 2–5. `arms.py` is 1 040 lines and the file a robotics student opens to see `M`, `C`, `g`: the best candidate in the catalog for a textbook pass. |
| The vehicle ladder (kinematic bicycle, dynamic bicycle, drivetrain, racecar, tires, terrain) | 2 200 | 70–92 % | keep | 2 | H | GRO501, GMC714 week 6, the vehicle research. Its open design points are in QUESTIONS. |
| The 3-D car (`suspension_car.py`, presets, 3-D skins) | 1 750 | 22 % | keep, marked as a prototype | 3 | M | The direction of the off-road research and the game demo. Valid on mostly flat ground only (stated in its docstring). If it stops growing, it belongs in the research repo. |
| Longitudinal cars (`propulsion.py`), quarter car (`suspension.py`), mountain car | 630 | 17–23 % | keep | 3 | H | GRO501 and GMC714 week 6; the active-suspension exercises of GRO860; a classic RL problem. Small leaves. |
| Drone, rocket | 550 | 62 % / 20 % | keep | 3 | H | The RL demos and the project page. The rocket-landing training does not learn here: a known issue, not a reason to drop the plant. |
| Planes (`aerial/plane.py`: 2-D and 3-D) | 840 | 10 % | reduce to core | 2 | L | The largest unused plant. I do not know whether "learning to fly" in GRO860 uses the plane or the drone. If the plane: keep the 2-D one, move the 3-D one to the scratchpad. If the drone: move both. |
| Boat and its skin, three-body | 840 | 0 % | move to the scratchpad | 1 | M | No course, no research project on the site, no demo in the kept set. Cheap leaves, so low gain; the reason to move them is trust (never run) more than size. |

### 6.4 Planning, learning, optimization

| Chunk | Lines | Use | Recommendation | Pri. | Conf. | Why |
| --- | --- | --- | --- | --- | --- | --- |
| The planning framework (`problems.py`, `evaluator.py`, `evaluation.py`, `comparison.py`, `results.py`, `planner.py`, `environment.py`, `step_model.py`, `step_problems.py`, `policies.py`) | 6 100 | 52–86 % | keep, clean; own subpackage | 2 | H | The direction of the library and just built; normal that few demos use `evaluate` and `compare` yet. `evaluator.py` (1 415 lines) and `problems.py` (1 253) are the two largest files of the library and the first to split. The subpackage question is in QUESTIONS. |
| Value iteration and LQR, the reference (`dp.py`, `discretizer.py`, `lookup_policy.py`, `lqr.py`, `progress.py`) | 2 600 | 54–80 % | keep | 3 | H | GRO860's centre and the textbook reference of the code base. |
| Value iteration on JAX (`dp_jax.py`) | 450 | 0 % | keep, and give it a kept demo | 2 | M | The fast path of the same algorithm. It is tested (`test_dynamic_programming.py` runs both backends), benchmarked (`benchmarks/suites/dp_speed.py`) and called by three old demos, but by nothing in the kept surface: one demo (the cart-pole swing-up table) keeps it in view. |
| Linear approximators and features (`approximation.py`) | 200 | 0 % | keep | 3 | M | GRO860 week 8. The course notebook builds its own by hand today; the library version is the tidy one a later term can use. |
| Planner plots (`dynamic_programming/plotting.py`, `planning/plotting.py`, `spatial/plotting.py`, `search/plotting.py`, `mpc/viz.py`, the two live plots) | 2 600 | 35–51 % without the courses | minimize the surface | 2 | M | Five plotting files and two live plots, a seventh of the planning code by volume. Each plot builds a figure description now (DESIGN §7), so what is left to cut is options and whole plots, not drawing code: one pass per file with the notebooks open. The value-iteration animations stay (ruled). |
| RRT and RRT* (`planning/search/`) | 1 800 without plots | 81–96 % | keep | 3 | H | GMC714 week 7. Dubins steering (115 lines, 9 %) is a leaf worth keeping for cars. |
| Scenes, tracks, collision (`planning/spatial/`) | 900 without plots | 58–73 % | keep | 3 | H | Every obstacle and racecar demo, both research projects. |
| Trajectory optimization and MPC (`planner.py`, `direct_collocation.py`, `shooting.py`, `transcription.py`, `compiled.py`, `mpc/predictive.py`, `path_integral.py`) | 3 800 | 66–95 % | keep | 3 | H | GMC714 week 7, GRO860 chapters 12–13 and 21, every racecar demo. |
| Multiple shooting | 160 | 0 % | keep | 3 | M | A leaf the roadmap names for GRO860; one line in a tutorial would run it. |
| Policy-gradient learners (`planner.py`, `ppo.py`, `reinforce.py`, `actor_critic.py`, `policy.py`, `critics.py`, `collect.py`) | 2 100 | 23–98 % | keep | 3 | H | REINFORCE and actor-critic are chapters 18 and 19 of the notes: textbook value beyond their use. |
| SAC (`sac.py`) | 200 | 14 % | keep | 3 | M | The advanced chapter and the project page name it. A leaf; drop it only if it fails where PPO works. |
| Tabular learners (`tabular.py`: Q-learning, SARSA, Monte Carlo, ε-greedy, UCB) | 620 | 27 % | keep | 3 | H | GRO860 chapters 14 to 16. |
| Gymnasium and SB3 interface (`interfaces/gymnasium.py`) | 420 | 38 % | keep | 3 | H | GRO860 week 5 is a lab on exactly this. |
| Optimization boundary (`mathematical_program.py`, `optimizer.py`, evaluators, first-order, SciPy) | 2 560 | 60–100 % | keep | 2 | H | The second pillar of the showcase. `optimizer.py` (754 lines) is the one to clean. |
| Ipopt backend | 110 | 0 % | keep | 3 | M | An optional leaf; the conda stack installs it. Untested on this machine. |

### 6.5 Simulation and graphics

| Chunk | Lines | Use | Recommendation | Pri. | Conf. | Why |
| --- | --- | --- | --- | --- | --- | --- |
| Simulator and solvers | 1 750 | 42–86 % | keep | 3 | H | A gear, stable. |
| Static simulator, clock runner | 270 | 0 % | keep the first; the second is a candidate | 2 | M | Traced: `compute_trajectory` on a static block reaches the static simulator (164 lines), so it is a user path. The host clock runner (105 lines) is reached only by `solver="scipy"` on a sampled system, which one test passes (§8.4). |
| Real time and games (`simulation/realtime/`, the pygame renderer) | 1 700 | not measured | keep, and fix the two-window bug first | 2 | M | Games are the best first contact for a student. The Matplotlib-plus-pygame bug you named decides whether it deserves its place. |
| Animation core (animator, camera, primitives, drawables, the Matplotlib renderer, the records) | 2 800 | 24–97 % | keep | 3 | H | Every `animate()`. |
| MeshCat renderer | 1 080 (955 not blank) | not measured | keep | 3 | M | The 3-D view of the UR5 and the cars: the showcase and the plotting tutorial, five proposed demos and fourteen old demos select it. The largest renderer, untouched by the plotting contract; hangs without a browser (known issue). A candidate for a cleaning pass, not a removal (§8.3). |
| Plotly: the animation renderer (730 lines), the figure renderer (470), the live signal plot (240) | 1 440 | not measured | keep (the maintainer, 2026-11-24) | 3 | M | Stays, all three pieces: the live signal plot is `game()`'s default when Plotly is installed (a browser page that redraws itself, where the Matplotlib live plot takes about 60 ms a redraw), the figure renderer draws every plot's description (`renderer="plotly"`) and the animation renderer plays `animate(renderer="plotly")`. Not a removal candidate. |
| Skins (`racecar_skin.py` 1 330 lines, `car_skins_3d.py` 640, `skins.py`, `shapes.py`) | 2 660 | 11–83 % | clean | 3 | M | Drawing code, leaves, but the racecar skin alone is larger than half the vehicle ladder's dynamics, and the two car files are 1 660 lines not blank. Worth shrinking when touched, not before (§8.3). |
| Mesh tools (`graphical/meshes.py`: STL and Collada loaders, weld, simplify, refine) | 610 | 45 % | minimize the surface | 3 | M | Needed for the UR5; the simplify and refine tools look like one-time build tools. |
| The figure description and its Matplotlib renderer, diagram pictures, phase plane, port map, time signals | 4 100 | 45–97 % | keep | 3 | H | Used by all three courses. One description every plot builds (`graphical/figure.py`) and the renderer that draws it; `port_map.py` (660 lines) is the one to read with the notebooks open. |

### 6.6 Experimental

| Chunk | Lines | Use | Recommendation | Pri. | Conf. | Why |
| --- | --- | --- | --- | --- | --- | --- |
| C export, the contact and tire engines, the world (`experimental/c_export.py`, `engines/`) | 1 400 | 0 % | move to the research repo | 1 | H | Research prototypes with their own tests; nothing on the kept surface touches them. One course notebook mentions `experimental`: check it before the move. |

## 7. Outside the library

The research projects, the old demo folders and the proposed demos are sorted (2026-12-03):
to the workbench, the teaching repository, `examples/` or deletion.

| Chunk | Size | Recommendation | Pri. | Conf. | Why |
| --- | --- | --- | --- | --- | --- |
| Showcase, basics, advanced tutorials | 9 notebooks | keep | 3 | H | Just brought up to date; one per audience. |
| Core notebooks (`tutorials/core/`, 9) | 9 notebooks | keep until the API review, then turn into the developer docs or delete | 2 | H | Your working documents for that review. |
| Unit tests (`tests/unittest/`, 80 files) | 41 400 lines | reduce, by rewriting around contracts | 2 | M | Half the size of the library. Five files over 1 500 lines. Not a deletion: each file is rewritten when its module passes the API review, keeping the contract tests and the textbook checks. |
| Vocabulary test (`test_vocabulary.py`) | 1 090 lines | minimize | 2 | M | Guards the public names; shrinks with the surface. |
| Demo and notebook checks (`tests/demo_checks/`, `tests/run/`) | 1 600 lines | keep | 3 | H | The gate that kept the tutorials honest in this run. |
| Benchmarks (`benchmarks/`, 35 files) | 5 900 lines | reduce to core | 2 | M | Keep the regression gate CI runs and the speed claims the README makes (four suites). The scenarios and host profiles beyond that are the scratchpad's. |
| Developer docs (`docs/dev/`) | 4 600 lines | reduce | 2 | M | DESIGN and RULES are law; ROADMAP and QUESTIONS shrink as v0.4 closes. |
| Plan docs (`docs/plans/`, 13 and the index beside TODO) | 3 050 lines | keep | 3 | H | The landed plans are deleted; what remains is the design of what is not built, and this document. The pyro parity table is re-audited after the demo pass. |
| API docs (`docs/api/`, Sphinx) | 550 lines | keep | 3 | H | Generated from docstrings. |

## 8. Behind the kept surface: what could be cleaned

A second look at the library's internals, assuming the public surface of §6 stays. The
question: which plumbing, duplicates and options exist for a feature, a caller or a demo that
is leaving, or for none?

### 8.1 Twins: the same logic twice

The largest gain, and the kind that most hurts a reader: two places to read, two places to
fix, and they drift.

| Where | What | Lines | Risk | Conf. |
| --- | --- | --- | --- | --- |
| Trajectory optimization: `direct_collocation.py`, `shooting.py`, `multiple_shooting.py` | Each transcription is written once for NumPy and once for JAX. They have drifted: the NumPy shooting path adds bound rows that are always infinite on an unconstrained problem, the JAX path skips them. One program written on `(z, params)`, looped on NumPy and vectorized on JAX, replaces both. | 300 | behaviour (NumPy programs gain `params`) | M |
| Compile: the step diagram's own plan and evaluator (`plan.py`, `evaluators/discrete.py`, `compiler.py`) | A tick diagram is the sampled diagram with one rate. Its plan, evaluator and trace check are line-for-line copies of the sampled ones. | 200 | behaviour; feasibility not proven (nested boxes are flattened by one and kept whole by the other) | L |
| Value iteration on JAX: three chunked table builders | Three near-identical `jit(vmap)` builders (`build_jax_sa_chunks` and `build_jax_node_chunks` in `dp_jax.py`, `build_xnext_jax_chunks` in `discretizer.py`), and a second copy of the out-of-bound penalty of `dp.py`. | 80 | none | H |
| Value-iteration plots against the generic planning plots | The heatmap panel and the 3-D surface panel are described twice (`field_figure`, `value_surface_figure` in `dynamic_programming/plotting.py`; `cost_to_go_panel`, `cost_to_go_surface` in `planning/plotting.py`). The drawing itself and the state-label helper are one since the plotting contract. | 40 | none | H |
| The "problem leaves" tree | The parameter tree of a problem is assembled in six places; two of them differ by one argument. | 30 | none | H |
| "The problem's box, else the plant's" | Coded five times (problem, plot, grid, RRT, step problem). | 15 | none | H |
| The closed-loop score of a step problem (`step_model.step_evaluation`) | Repeats `score_run` line for line. The two discount the terminal cost differently (γᴺ against e^(−ρT)), so the merge needs care. | 50 | behaviour | M |
| The Gymnasium environment's episode rules | `ProblemEnv.step` repeats the failure and termination rules of `RolloutEnvironment.step`. | 20 | none | M |
| Evaluators | `input_sequence_of` on the continuous and discrete evaluators differ by one argument; the dynamic and static evaluators repeat their constructor; `step_body` and `step_path` repeat the substep loop. | 50 | none (the last one: trace shape, unchecked) | M |
| Simulation facade | `compute_trajectory` and `compute_rollout` of a stepped system repeat the same setup and the same roles block. | 25 | none | H |
| Small exact twins | `costs.unique_term_id` = `assembly.unique_id`; `frequency.caller_stacklevel` = `core.options`; two spring coils; two Rodrigues rotations; `meshes.translation_matrix` = `kinematics.translation`; `require_mechanical_plant` (`robotic.py`, `modelbased.py`), `require_manipulator` (`robotic.py`, `arms.py`), `require_axis` (`port_map.py`, `phase_plane.py`), `require_integer_key` (`evaluator.py`, `problems.py`) each twice; `plot_bode` redoing `bode` and `margins`. | 150 | none | H |
| The two mechanical base classes | `GeneralizedMechanicalSystem` (231 lines) has two subclasses, the boat and the 3-D plane; if the boat leaves it has one, and it is `MechanicalSystem` with one extra matrix. | 200 | public base class | M |

**Not twins, checked:** the paired analysis names (`step_response`, `margins`, `root_locus`,
`poles` in two files each) are a kernel on matrices and a verb on systems, each with its own
callers. The three `plot_control_law` are three layers. The two `shapes.py` do different
jobs. The NumPy and JAX program evaluators are legitimately different.

### 8.2 Reporting extras built for the old demos

Animations, histories and live plots whose only callers are scripts of `triage/demos/` or
the projects. The algorithms do not need them. Whether a demo that shows one stays is the
maintainer's pass; a row here goes only with its last caller.

| Where | What | Called by | Lines | Risk | Conf. |
| --- | --- | --- | --- | --- | --- |
| RRT: `animate_search`, `animate_convergence`, the snapshot history | The tree growing, and RRT*'s path improving. `plot_tree` and the live plot (`LiveSearchPlot`) are used by the kept surface and stay. | one old demo each (`rrt_pendulum_swingup.py`, `rrt_star_live.py`) | 300 | two public methods | M |
| Trajectory optimization: `live_plot=`, `record_history=`, the iteration record, `live_plot.py`; the planning plots' `live_plot` | `callback=` could stay as a plain pass-through to the optimizer; no example passes it to this planner. | `live_plot=`: one old demo (`trajopt_cartpole_collocation_jax.py`); the evaluator's: one old demo (`pid_autotuning_native.py`); `record_history=` on this planner: none | 230 | public keywords | M |
| Soft cost fields in a `Scene` (`workspace_fields`, `cost_density`, `GaussianField` drawing) | The kept surface uses a scene for obstacles and clearance only. | one old demo (`rrt_holonomic_obstacles.py`) | 200 | a `Scene` argument | M |
| The cost-field figure, `plot_cost_field` and its surface (`is_3d=True`) | The raster of a spatial cost and its 3-D surface. | three project scripts and one project notebook, one old demo (`mpc_car_circuit.py`); the surface by two project scripts, the notebook and that demo | 190 | none: it moves with the projects | H |
| The MPC run pictures (`mpc/viz.py`, 491 lines): the horizon and trail overlays (`mpc_animation_overlays`), the sampled-futures plot (`plot_sampled_futures`) | Pictures of a closed-loop MPC run; the planner and the loop do not need them. No tutorial and no proposed demo draws them: the three proposed racecar demos animate the lap without the horizon. | the overlays: five old demos, three project scripts and one project notebook; the plot: one old demo (`mppi_pendulum.py`) | 490 | public functions; the horizon over the car is the MPC's teaching picture | M |
| Racecar skin: `palette`, `equipment`, `scene`, `heading_arrow`, `wheel_radius`; a debug look (`frame_axes_skin`) | A skin is only ever attached as `car.skin = racecar_skin_3d` and called as `skin(plant)`; the keywords are never passed. | none | 55 | public keywords | H |

A judgment that is yours: an animation of the search tree is a strong teaching picture, as
the value sweeps are. If a course will show one, it stays and gets a demo; the point of the
row is that today nothing kept shows it.

### 8.3 The large drawing code

The plotting contract (one figure description, two renderers that draw it, one record) left
the library the same size: net +207 lines on about 66 000 not blank. It removed the second
copy of each plot's drawing, not the drawing code that is large on its own. Three pieces
remain large and are candidates; the column says what a user loses. Plotly, large too
(1 240 lines not blank in three pieces), stays by the maintainer's ruling of 2026-11-24 and
is not one.

| Where | Lines (not blank) | Who uses it | What a removal would cost the user | Risk | Conf. |
| --- | --- | --- | --- | --- | --- |
| The MeshCat animation renderer (`graphical/animation/renderers/meshcat_renderer.py`) | 955 | the showcase and the plotting tutorial, five proposed demos, fourteen old demos | every 3-D animation in the browser: the UR5, the racecar and 3-D car skins, the saved `.html` clips. Matplotlib's 3-D view is the fallback, without meshes at a usable speed. A cleaning pass (22 underscore methods, the flipbook of changing geometry) is the realistic candidate, not a removal. | behaviour, for every 3-D demo | M |
| The port map and the block control-law plot (`graphical/port_map.py`: `plot_input_output_map`, `plot_control_law` on a block) | 569 | `plot_control_law`: three tutorials (on a controller, and behind `solution.plot_control_law` and `Comparison.plot_control_law`) and eleven old demos; `plot_input_output_map`: no example, one line of the systems notebook | the picture of a law `u(x)` on a plane, for any block, a neural policy included: a GRO860 and GMC714 picture. The candidate is its inside (the sweep axes and the error-space options: 360 of its lines are helpers under the two plots), read with the notebooks open; `plot_input_output_map` alone has no caller. | public methods | M |
| The racecar skin and the 3-D car skins (`graphical/catalog/racecar_skin.py`, `car_skins_3d.py`) | 1 658 | the racecar skin: three proposed demos and seven old ones; the two 3-D car skins: the two presets | the look of the flagship platform and of the two 3-D presets; `car_skin_3d` (in `skins.py`) is the plain fallback. The racecar skin holds a scene (floor tiles, walls, painted lines), a 2-D top view, a lidar, a camera and a shadow: the candidate is those extras, each a few dozen lines. | looks only | M |

### 8.4 Options and paths nobody uses

| Where | What | Lines | Risk | Conf. |
| --- | --- | --- | --- | --- |
| Sampled systems: `solver="scipy"` and the host clock runner (`simulation/discrete/clock_runner.py`) | Reached only by that keyword on a sampled system; one test passes it. | 140 | a keyword value refused | M |
| The evaluator's adaptive SciPy path (`ProblemEvaluator`, `solver="scipy…"`) | Tests only. | 70 | a keyword value | M |
| `compile(flatten=True)` | Tests only; on a step diagram it raises "not supported yet". | 50 | public keyword | H |
| The `"direct"` transcription backend | Passed nowhere. | 15 | behaviour | M |
| Dubins steering for RRT (`search/dubins.py`; `DubinsSteering` in `search/steering.py`) | Tests only: no demo, tutorial or project. Keep with a car demo, or it goes to the scratchpad. | 115 | public class | L |
| `Tree(nearest_method="kd_tree")` | Tests only. | 35 | none | M |
| The reward-rebuild branch of the learning planner (`reward="stage"`) | A keyword no caller passes; the environment's own option stays. | 15 | none | M |
| Custom gravity hook on the arm impedance laws (`gravity=`, signature probing) | Tests only; two of its guards can never fire. | 35 | public keyword | M |
| Law keywords: label and unit overrides on `Impedance`, `y_filt0`, integrator clamps, `autowire(strict=)` | Passed by no example, except `autowire(strict=True)` in two old demos. | 50 | public keywords | M |
| A pluggable diagram-exporter layer with one backend (`graphical/diagrams/export.py`) | Graphviz is the only exporter; the layer exists for a test. | 69 | exported names | H |
| Mesh tools: the Collada loader (`load_collada`, `collada_mesh`), `split_by_radius`, `refine` | No caller, tests included. | 200 | none | H |
| JAX setup: `configure_jax`, two backend tuples | No library caller; called by the projects, the benchmarks and the tests, always with the default. | 35 | a public name | M |
| Save and load of a grid's successor tables (`Discretizer.save`, `load`) | No caller, tests included. Useful for a long solve; keep if a course uses it. | 15 | public methods | L |

### 8.5 Leftovers of removed designs

Small, safe, and each one a line a reader stops on.

| Where | What | Lines |
| --- | --- | --- |
| `core/closed_loop.py` | `resolve_standard_feedback`, its record and helper: the docstring says "shared by the closed loop and the sampled loop"; neither calls it. | 65 |
| `core/roles.py` | A branch for a system with a `.computer` attribute; no class has one (verified). | 15 |
| `core/inspect.py` | The LaTeX path goes out and comes back to one class; its generic branch would recurse forever if reached. | 18 |
| `optimization/optimizer.py` | The method table is an identity copy of the presets; a method is validated three times. | 25 |
| `planning/evaluator.py` | `numbers_key` builds a cache key, and is only tested for `None`. | 10 |
| Records | Fields written and read by no library code: `frozen_at` on the value-iteration record (read by nothing); `last_program` and `last_optimizer` on the trajectory-optimization planner (read by tests and one benchmark scenario); `last_traj` on the two simulators (read by tests). | 60 |
| Fallbacks that cannot fire | About twenty `getattr(x, name, default)` on attributes every object has; six spellings of "is this a diagram"; `if problem.X is not None` (always true). | 60 |
| Forwarders | Functions that only pass their arguments on; variadic helpers every caller gives one argument; a dataclass around one dict. | 130 |
| `SampledSystem` | Three different fixes for one problem (defaults written through the view). | 8 |
| Gymnasium interface | A termination hook nothing overrides, so its branch never runs. | 15 |
| Helpers no library code calls | `require_complete_part`, `split_by_radius` (no caller at all); `signal_stack_figsize`, `camera_eye_position`, `bounding_radius`, `stiff_tires`, `resolve_standard_feedback` (tests only). | 80 |

About 490 lines, almost all at no risk.

### 8.6 Where the readers and the plan disagree

A reader does not know the rulings; these are its claims set against them.

| Reader's proposal | Why it does not apply as stated |
| --- | --- |
| Delete the linear approximators (no caller) | GRO860 week 8. Stays; a tutorial line would exercise it. |
| Delete value iteration on JAX (no user caller, 620 lines with its plumbing) | The tests run both backends and the speed benchmark runs it (`benchmarks/suites/dp_speed.py`), so it is exercised; three old demos call it; and it is the path to large grids. Keep, merge its three builders, give it a kept demo. |
| Drop the loop form of value iteration (`method="loop"`) | The textbook reference the docstrings point to. Stays. |
| Delete the Gaussian policies (`control/stochastic.py`, 259 lines, no caller outside tests) | Open, and yours: no library code and no example calls them (three test files do). Deleted, unless you want them as the notes' stochastic-policy object. |

### 8.7 Three of the largest files, by what is inside

| File | Lines | The core | The rest |
| --- | --- | --- | --- |
| `planning/evaluator.py` | 1 415 | about 400: construct, evaluate, program, realize, run, score | validation 150; sampled-loop support 70; batch-axis tree utilities 70 (they belong with params); program packing 60; failure-cost recompute 60; held plans 40; the adaptive path and the live plot (above) |
| `planning/problems.py` | 1 253 | about 500, of which 120 are the class docstring | coercers and validators 350; the stochastic-draw helpers 150; print text 60 |
| `planning/dynamic_programming/dp.py` | 1 141 | about 350: the backup, the two cost tables, the solution | policy evaluation 100 (used in teaching); the loop reference 60; JAX dispatch and plot forwarders; the table and record classes |

For the first two, the split into a subpackage (the open question in QUESTIONS) would put the
core in a file a student can read in one sitting.

### 8.8 House-rule debts seen in passing

- **Leading underscores** (RULES 5.8), counted as methods: 22 in the MeshCat renderer, 26 in
  the Plotly animation renderer, 9 in the Matplotlib and pygame ones, 5 in the Gymnasium
  interface; the `_jit_*` attributes of the JAX program evaluator.
- **One primitive with two names:** `Line = CustomLine`, both used at about twenty sites each.
- **The racecar skin reads an STL file at import time** (`GEOMETRY = racecar_geometry()`).
- **`core/inspect.py` reads planning-layer attributes** (`scene`, `track`) from core.

## 9. The tests' clean slate (MS-D1, MS-D2)

### 9.1 What the audit found (2026-10-31)

Kept for the clean slate:
- six test files check the repository, not the library: `test_textbook_style`,
  `test_repo_contract`, `test_public_names`, `test_teaching_imports`, `test_packaging`,
  `test_demo_check_runners`;
- the demos held pyro ports (six robotics, two control), one-concept step toys (six),
  duplicates (six value-iteration demos, five racecar MPCs, two hybrid sliding modes, the
  closed loop wired three times), and few demos written for the v0.3 core;
- about 40 tests made half of the suite's time.

### 9.2 The test layers (MS-D2)

**Taken (the maintainer, 2026-10-31):** the layers are cut by what they prove, one folder per
layer; two are essential, the contract and the textbook math. The rest is decided at the
clean slate (deferred 2026-11-07).

| Layer | The question it answers | Status |
| --- | --- | --- |
| `tests/contract/` | Does every public object build, wire and run: each catalog plant, block, law, planner, solver, its ports and its `params`? | **essential** |
| `tests/math/` | Are the numbers right against a textbook worked example or a closed form: Riccati and LQR gains, an RK4 convergence order, a known optimum, a value-iteration fixed point, a Kalman covariance? | **essential** |
| Backend parity | Does NumPy equal JAX, and does a gradient exist through a loop, a planner, a solver? | open (MS-D2a) |
| Composition | Do the pieces work together: diagrams, sampled loops, problem → evaluator → optimizer? | open (MS-D2b) |
| Examples | Do the kept demos and the course notebooks run? | open (MS-D2c) |
| Repo rules | Textbook style, prose, public names, imports, packaging | open (MS-D2d) |

- **MS-D2a. Backend parity.** A. one clause of the contract (each object also runs on JAX, its
  outputs equal to NumPy's on one input); B. its own layer; C. none beyond what the math
  layer runs on both backends. *Agent:* A.
- **MS-D2b. Composition.** A. the core's end-to-end scripts only (`test_v03_core.py`, a dozen
  cases) as a third layer; B. inside the contract (a composition is a public object);
  C. none, the demos show it. *Agent:* A.
- **MS-D2c. Examples.** A. a runner, outside pytest, nightly and before a release; B. inside
  pytest; C. none in CI, the maintainer runs them. *Agent:* A.
- **MS-D2d. Repo rules.** A. a pre-commit and CI check outside pytest (seconds); B. a test
  layer; C. drop the ones nobody acts on. *Agent:* A, with C for any rule the maintainer
  does not want enforced.
- **MS-D2e. When each runs.** *Agent's proposal:* contract and repo rules on every change, math
  and composition on every pull request, examples nightly and before a release.

Once the layers are answered, each file of `tests/unittest/` is sorted case by case into
contract, math, the open layers, or deletion. The obvious ones: **repo rules**
`test_textbook_style`, `test_repo_contract`, `test_public_names`, `test_public_imports`,
`test_teaching_imports`, `test_teaching_surface`, `test_packaging`; **composition**
`test_v03_core`, `test_loop_grammar`, `test_sampled_loop`; **contract** `test_contract`,
`test_catalog_backends`, `test_blocks`; **deleted with their subject** `test_demo_check_runners`
(MS-D2c), the pyro-port cases inside `test_mechanical_robotics` and `test_dynamics_catalog`.
The slowest cases (`pytest --durations=40`) are flagged in the sort.

## 10. The sums

### 10.1 The areas, by destination (§6, §7)

| Destination | What goes there | Lines leaving the library |
| --- | --- | --- |
| **Research repo** (private) | the three projects; the experimental package and its tests; the path-tracking laws | about 3 100, plus 7 900 of projects |
| **Scratchpad** (personal) | the old demos worth a second look; boat, three-body, the 3-D plane; the extra benchmark scenarios | about 1 400 |
| **Deleted** | the old demos the pass does not keep; the Gaussian policies and the host clock runner, if you say so | about 370 |
| **Reduced in place** | the planner plots; fields, facades, inspection; the skins | about 1 800 to 2 800, an estimate, not a measure (the earlier 3 000 to 4 000 less Plotly's 1 240 lines, which stay) |
| **Kept as is** | everything a course names, the planning framework, compile, the catalog's teaching plants | |

The course and topic notebooks are in the teaching repository already
([repository-structure.md](repository-structure.md) §1).

The library would land near 73 000 lines from these rows alone. The 55 000 to 60 000
orientation of §1 is reached only by the cleaning pass of the large files
(`evaluator.py`, `problems.py`, `dp.py`, `arms.py`, `racecar_skin.py`, the renderers, the
plotting files), which is the API review's work, not a move. For scale: the plotting contract
rewrote every plot onto one description and left the library the same size (net +207 lines).

### 10.2 The internals, by kind (§8)

| Kind | Lines, about | Mostly at risk of |
| --- | --- | --- |
| Twins | 1 150 | behaviour, for the two large ones |
| Reporting extras | 1 500 | public methods and keywords |
| The large drawing code | 2 560 not blank in all (Plotly's 1 240 lines stay and are not counted), by cleaning | looks |
| Unused options and paths | 1 000 | public keywords |
| Leftovers | 490 | nothing |

The first, second, fourth and fifth rows sum to about 4 100 lines; the drawing code is of
another kind, since most of it is kept and cleaned, not removed. This is on top of the moves
of §10.1, and smaller than them: the internals are in better shape than the surface
around them.

## 11. A suggested order

Each step waits for the maintainer's choice of its rows.

1. **Tag a snapshot**, so every later move is reversible.
2. **The feature pass:** the demos are sorted; which features stay with them.
3. **Moves that touch no kept code** (priority 1, high confidence): done for the projects, the
   top-level experimental folder and the old demos; left, the experimental package's rest.
4. **The small reductions** (priority 1): the path-tracking laws, value iteration on JAX
   under a kept demo.
5. **The internals that move no public name:** the leftovers (§8.5) and the small exact
   twins; the seeded baselines stay byte-identical, one commit per file.
6. **The reporting extras** (§8.2), once the maintainer says which pictures a course will
   show; the other drawing code (§8.3) when its file is opened.
7. **The API review**, module by module, with the test file of each module rewritten in the
   same step (priority 2 rows), and with it the unused options (§8.4), since each is a
   keyword.
8. **The two large twins** (the transcriptions, the step plan, §8.1): each is a refactor of
   its own with a baseline first, after the API review of that module.
9. **The tests' clean slate** (§9), once the demos are what the maintainer wants.
10. **Priority 3 rows**: only when a file is opened for another reason.

## 12. What I need from you

- **The planes:** does "learning to fly" in GRO860 use `Plane2D` or the drone?
- **Modal analysis:** will a course animate vibration modes?
- **Path-tracking laws:** all to the research repo, or pure pursuit stays as a teaching law?
- **Gaussian policies:** deleted, or kept as the notes' stochastic-policy object?
- **The reporting extras** (§8.2): which pictures will a course show (the search tree
  growing, the horizon over the car, the live trajectory-optimization plot)?
- **The test layers** (§9.2): the four open layers (MS-D2a to MS-D2d) and when each runs
  (MS-D2e).

## 13. Candidates by execution (measured 2026-12-15, on `dev`)

Sections 5 to 8 read the library against the kept demos and the course notebooks, on `0.4.0`.
This section measures it again on `dev`, by what runs, for every function and method, against
every consumer: minilink's demos, games and tutorials, the teaching repository's scripts and
notebooks (the long ones included), the workbench and jaxnet. Each row is a recommendation for
the maintainer's pick; nothing here is decided.

### 13.1 How it was measured

- Every consumer was run under an execution tracer (`coverage`, one data set per consumer),
  then minilink's tests on their own, the slow ones included, each line tagged with the test
  that ran it. A function counts as run when a statement of its body ran.
- A test "exists for" a piece of code when the only code it reaches that no consumer runs is
  in that piece: it leaves with it.
- Limits: three reinforcement-learning notebooks of the teaching repository could not run on
  the measuring machine (PyTorch would not import), so the Gymnasium interface and SAC, which
  they name, are kept out of the candidates. A function traced by JAX runs once, at the trace,
  and is counted. Every run was headless, so the code that opens a window or a page (the
  `show` paths, the live signal plot's server) did not run and is judged by who asks for it,
  not by the trace. Run by no consumer today does not mean unwanted: the columns "course" and
  "roadmap" below are what a count cannot see.

### 13.2 The totals

| Body run by | Functions and methods | Lines |
| --- | --- | --- |
| at least one consumer | 2 814 | 50 575 (83 %) |
| minilink's tests only | 627 | 8 714 (14 %) |
| nothing | 179 | 1 793 (3 %) |

Inside the functions a consumer runs, 2 234 of 20 604 statements are reached by tests only:
options and branches. 543 tests, 7 900 lines of them and 136 s of the suite, exist for code no
consumer runs.

**What the totals say about the size orientation of §1:** the consumers run 83 % of the
library's function lines, so removing what nothing uses frees a few thousand lines, not the
twenty thousand between 82 000 and 55 000 to 60 000. The rest of that distance is structure
(§13.5, and the assessment's 3 000 to 4 000 lines) or features a consumer does use.

### 13.3 Whole features no consumer runs

"Tests" is the test code that exists for the feature alone. "Ruled" is the maintainer's pick of
2026-12-15; the other rows are recommendations.

| Feature | Lines | Tests | Pick |
| --- | --- | --- | --- |
| The tabular learners and exploration rules (`reinforcement_learning/tabular.py`) | 379 | 9 tests, 126 lines | **delete, ruled** |
| REINFORCE, actor-critic | 158 | shared | **delete, ruled** |
| The linear approximators and features (`dynamic_programming/approximation.py`) | 141 | 4 tests, 58 lines | **delete, ruled** |
| C export (`experimental/c_export/transpiler.py`) | 453 | none; nothing runs it | **keep, ruled**: a direction of interest |
| The Plotly animation renderer (`renderers/plotly_renderer.py`) | 606 of 621 | 6 tests, 88 lines | **keep, ruled** |
| Dubins steering (`search/dubins.py`, `DubinsSteering`) | 196 | 2 tests, 36 lines | **keep, ruled**: the exact connection RRT* needs on a car; it lacks a demo |
| The Gymnasium interface, SAC | 438 | 16 tests, 211 lines | **keep**: GRO860's lab, named by notebooks that could not run here |
| The live signal plot's Plotly page (`graphical/signals/plotly_backend.py`) | 69 | none | **keep**: two games ask for it; headless runs skip it |
| The static simulator (`simulation/static_simulator.py`) | 117 | 6 tests, 79 lines | **keep** (recommended): `compute_trajectory` on a static block is a user path |
| Mesh tools (`graphical/meshes.py`: the Collada loader, `split_by_radius`, `refine`) | 238 | none; nothing runs or names them | **delete, ruled** |
| Gaussian policies (`control/stochastic.py`) | 184 | 8 tests, 131 lines | **delete, ruled**, if nothing that stays calls them |
| The host clock runner (`simulation/discrete/clock_runner.py`) | 79 | 5 tests, 49 lines | **leaves the library, ruled**: `solver="scipy"` on a sampled loop goes with the evaluator's hook that served it; the check stays in the tests, written by hand |
| The animation of a search's convergence (`planning/search/plotting.py`, part) | 64 | none | **keep, ruled** |

The three deletions ruled take what only they use: to check at the cut, the policy heads and
critics that REINFORCE and actor-critic alone call, and the roadmap's lines on them
(ROADMAP §2, a maintainer-owned edit). The maintainer re-adds the learners under his own
design if a course calls for them.

### 13.4 Catalog plants no consumer runs

**Ruled (2026-12-15):** the catalog stays, but for three plants.

| Plant | Lines | Pick |
| --- | --- | --- |
| `Plane3D`, with its airframe and skin (`graphical/catalog`, 142) | 333 + 142 | **delete, ruled** |
| `ThreeLinkManipulator` | 282 | **delete, ruled** (the GMC714 notebook to create writes its own three-link arm) |
| `TripleIntegrator` | 44 | **delete, ruled** |
| Every other plant | | **keep, ruled** |

A plant costs little to keep: the catalog's tests are shared (the contract and the two-backend
checks run on each), so a plant is a row of those tests, rarely a test of its own.

### 13.5 Intermediate layers only the tests run

Outside the catalog, the drawing code and the learners: 300 functions and methods, 3 418 lines,
in the core, planning, simulation and control; 165 carry a name no consumer writes. A method
only tests call is most often a layer to merge into its one real caller, which is the second
simplification round (RULES 7.7's bar, what a demo shows), not a deletion of a feature.

| Where | Lines | Tests | What it is | Recommendation |
| --- | --- | --- | --- | --- |
| The step problem and the step model (`planning/step_problems.py`, `step_model.py`) | 236 | 12 tests, 193 lines | `step_evaluation`; `StepPlanningProblem.replace`, `realize`, `evaluate`, `params` | **merge**: the sampled problem is the assessment's first structure |
| The compiled evaluators (`core/compile/evaluators/discrete.py`, `base.py`) | 148 | 22 tests, 346 lines | `rollout_dense`, `rollout_batch`, `looped_rollout` | **merge** into the rollout the consumers run |
| The sampled diagram (`core/discrete/sampled_diagram.py`) | 51 | shared | `rebuilt_trajectory` | **merge or delete**, to read with the MPC test that calls it |
| The planner base (`planning/planner.py`) | 91 | 1 test | `planner_at`, `plot_cost_to_go` | **merge** `planner_at`; the plot stays if a course shows it |
| The problem (`planning/problems.py`) | 113 | 40 tests, 585 lines, 24 s | `program` (the program export), `entries_changed` | **keep** `program` (the roadmap's identification reads it); the 40 tests are the place to look for the suite's size |
| The grid (`dynamic_programming/discretizer.py`) | 45 | 36 tests, 506 lines, 19 s | options of the grid | **keep the code, cut the tests**: 506 lines hold 45 |
| Value iteration (`dp.py`, `dp_jax.py`) | 120 | 4 tests | `backward_step_loop`, `sweeps_to_tolerance` | **keep**: the loop is the reference a reader compares the fast paths with |
| The sampled system (`core/discrete/sampled_system.py`) | 140 | 7 tests, 104 lines | `exact_update`, the native law's construction | **keep**: the exact discretization is GRO501's digital implementation; the native law waits for its name (QUESTIONS) |
| Linear state space (`dynamics/abstraction/state_space.py`) | 118 | 34 tests, 441 lines | `DiscreteLTISystem`, `relabel_deviations` | **keep the code** (GRO501), **cut the tests** |
| The simulation reports (`simulation/sim_reporting.py`) | 78 | 1 test | the preamble and report printers | **keep** if `verbose` stays a demo's tool; else delete |
| Sets, shapes, fields, shaping (`core/`) | 270 | 36 tests, 575 lines | `BallSet.sample`, shape methods, `DistanceGrid.outlines` | **keep**: small mathematical objects, each a few lines |
| The mechanical abstractions | 106 | 18 tests, 235 lines | options of the mechanical family | **wait** for the review of the mechanical hierarchy (TODO §2) |

### 13.6 The sums

| | Library lines | Test lines that leave with them |
| --- | --- | --- |
| Ruled to delete: the learners, the approximators, three plants, the mesh tools, the Gaussian policies, the host clock runner | about 1 980 | about 430, and a row each of the shared tests |
| To merge in the second simplification round (§13.5) | about 500 of 3 418 named here; the assessment's 3 000 to 4 000 in all | follows the merge |
| Tests to cut with their code kept (§13.5: the problem, the grid, linear state space) | none | about 1 500 of 7 900 |

The larger lever on the suite is the last row and its like: tests that hold options and
branches no consumer reaches, in files whose code stays.

### 13.7 What it asks of the maintainer

- Whether the tests of the options no consumer reaches (§13.5, §13.6) are cut before the test
  layers are ruled (§9.2), as "the ones that check words and conventions" may be (§1).

### 13.8 The cut (run 2026-12-15)

**Checked before the cut.** No file of the teaching repository, the workbench or jaxnet names
a feature of the cut, the three notebooks that could not run included (a text search of every
script and notebook). Nothing that stays in the library calls one, but for the points below.

**What each cut takes with it:**

| Cut | In the library | Elsewhere |
| --- | --- | --- |
| The tabular learners | `tabular.py`; three package indexes | `test_rl_tabular.py`; the tabular case of six shared test files (the planners' parameters, the solution, the step problems, the last answer); the vocabulary and surface lists; DESIGN's section; `docs/api/learning.rst`; RULES 5.x's two examples |
| REINFORCE, actor-critic | two files; the planner's `method=` accepts `"ppo"` and `"sac"`; PPO's docstring stands on its own | the tests that train with `"reinforce"` move to PPO or leave |
| The linear approximators | `approximation.py`; two package indexes | their tests; DESIGN; `docs/api/planning.rst` |
| The Gaussian policies | `control/stochastic.py`; one index; one docstring that cites them | `test_stochastic_policy.py`; `docs/api/control.rst` |
| `Plane3D`, `ThreeLinkManipulator`, `TripleIntegrator` | the classes, the 3-D airframe and skin, the catalog indexes | the catalog tests' rows; the demo-check registry; KNOWN_ISSUES' line on the 3-D plane |
| The mesh tools | `load_collada`, `collada_mesh`, `refine`, `split_by_radius`; `simplify` and `weld` stay (the level of detail uses them) | none |
| The host clock runner | `clock_runner.py`; `solver="scipy"` is refused on a sampled loop, with the branches that served it and the evaluator's `plant=` hook | its tests become one check written by hand (the plant integrated adaptively between the ticks, the law applied at each tick, on one or two loops); DESIGN's lines |

**What went with it:** the roadmap's reinforcement-learning line and the workboard rows that
built on a cut feature (the Q-learning demo, approximate dynamic programming, the field
object's tabular `Q` and `LinearApproximator`). With REINFORCE went the episodic collection,
the no-critic case and `returns_to_go`; the backward sum they shared with the advantage
estimate is written in `gae`.

**Measured after the cut:** the library 82 068 → 79 307 lines, the tests 48 301 → 47 636;
one commit per row of the table, the CHANGELOG entry ("Features removed") in each. Lint, the
full suite, the slow tests, the flagship demos, the regression gates, the docs build, the
tutorial notebooks, the teaching repository's scripts and notebooks, and jaxnet's suite pass
on it, but for the one teaching notebook that fails on the PyTorch import, as before the cut.

### 13.9 Intermediate code, read again

Of the 3 418 lines of intermediate code only tests run (§13.5), 198 have no caller in the
library: the rest is reached from code the consumers run, down a branch they do not take. It is
options, not dead methods, and each is cut as an option, by a ruling:

| Option no consumer takes | Lines | |
| --- | --- | --- |
| Simulating a static block (`StaticSimulator`, the static `compute_trajectory`) | 187 | |
| A step problem evaluated, realized, replaced (`StepPlanningProblem`, `step_evaluation`) | 236 | the sampled problem of the second round |
| The simulator's `verbose` reports | 97 | |
| The Jacobian handed to a stiff solver | 23 | |
| Adaptive integration in the planning evaluator | 15 and its branch | |
| A learner solved at other parameters (`planner_at`) | 34 | |
| `PlanningProblem.program`, `Trajectory.save`, `BallSet.sample`, `angle_features` | 126 | |
| The cost-density field and its surface plot | 71 | |
| The 198 lines with no caller | 198 | read one by one: seven deleted with the cut (about 65 lines); kept, the small methods of mathematical objects (`Shape.inflate`, `ReferenceTrack.corridor_margin`, `StateSpaceGrid.nearest_node`) and the helpers a test uses as its oracle (UR5's matrix-form dynamics, `stiff_tires`), which could move into the tests |
