# Minilink Roadmap

Maturity and priorities, the **plan of record**; the steps themselves are the workboard,
[docs/plans/TODO.md](../plans/TODO.md), and the doc map is [AGENTS.md](../../AGENTS.md).

This document holds the plan only: what is next and why. Landed work and its history leave it;
the history is git's, and a change a user must make to their code is in
[CHANGELOG.md](../../CHANGELOG.md).

## 1. Releases

Identity: [CONSTITUTION.md](CONSTITUTION.md).

| Release | Milestone | When |
| --- | --- | --- |
| **v0.1** | **GRO860 end to end**, plus a working **`pip install minilink` on PyPI**. Every topic of the running optimal-control & RL course runs on the teaching surface, in Colab (git-clone cell) and in the conda env: value iteration / DP on a grid · LQR + linearization · trajectory optimization · RL via native `ReinforcementLearningPlanner` (with `Sys2Gym` + SB3 as an optional bridge). See §4.1. | Fall 2026 — `0.1.0` on PyPI (2026-09-16); `0.1.1` (2026-09-26) is the first release a GitHub tag published. Conda from `environment.yml` is the recommended install. The course notebooks' names are frozen until v1.0, with the freeze paused between terms (§4.1 gate 7). |
| **v0.2** | **GRO501 end to end** (the classical-control course: multi-physics modelling · root locus / Bode / margins · PID to spec · digital implementation · state feedback, pole placement, LQR, observers — see §4.2). Conda stays the recommended install. | `0.2.0` on PyPI (2026-10-17), from the GitHub tag; every §4.2 row green |
| **v0.3** | **The complete core** (§5.3): one architecture from the plant to the evaluation and the optimizer, supporting stochastic problems and the sampled loop, built in the natural order of the code. First (DESIGN §4–§6): **the convergence pass** (the core kept, side features to the experimental tier) and **the continuous core** (one step model under every sampled tool, one evaluation of any run, and the deterministic differentiable path to the cost behind a clean API: `evaluate`, `compare`, `problem.compile(loop)`, the program export, cost parameters; a closing PID-tuning example by hand and by the pipeline). Then two invariants (every object pure, every number a parameter; the step algebra first-class) and seven pillars (the eight items the maintainer named, the parametric and the stochastic programs grouped as one): one discrete judge, the draws over starts, parameters, disturbances and block seeds, the seeded stochastic policy, the sampled loop as a step diagram with two run verbs, one generic parametric program with the stochastic program its case, a native solver and an MPC on the planner's pure face as a proof of concept (MPPI on the same face), Fields. The teaching surface covers every GMC714 lab (§4.3); the course material stays on `main` until v0.3 merges. | `0.3.0` on PyPI (2026-10-30), from the GitHub tag; the core's small leftovers carried into v0.4 |
| **v0.4** | **The clean surface** (§5.4, [TODO §1](../plans/TODO.md#1-v04--the-clean-surface)): the API one vocabulary and one shape across the tools (RULES 2.4 and 2.7, the planner's four kinds of argument; landed on `dev` after the tag), the tutorials in three layers (landed), the one parameters model and no cache (DESIGN §4; landed 2026-11-05), the nine API surface rulings (landed 2026-11-05), plans as policies (one face for every planner, value iteration's finite horizon, the cost-to-go as fields; [plans-as-policies.md](../plans/plans-as-policies.md); its first two changes landed 2026-11-08), the core API proposals and the root exports (landed 2026-11-08), the v0.3 core's small leftovers (mostly landed 2026-11-08), the API naming sweep (landed 2026-11-08, PR #138), the API review's defects (landed 2026-11-10) and the rest of the API settled before the demo rebuild (landed 2026-11-11, PR #139), one home for each shared number (landed 2026-11-29, PR #147), the scoring layer on its two layers (landed 2026-12-02, PR #148), and the demos, notebooks, tests and CI redrafted on the core (left; the examples' sort under way). Breaking names land here, once, with every notebook in the same change. | After v0.3 (no date) |
| **v0.5** | **Features on the core** (§5.5), not intertwined with it: identification as the program export's first data consumer; `LQGPlanner`; workspace geometry; the RL follow-ups; native solvers beyond the proof of concept; the general serial chain (C6); pyro parity and the former wave G rows; traceable linear analysis. | After v0.3 (no date) |
| **v0.9** | **Freeze candidate** (§5.6): the foundation questions that could still break a public name are decided (Diffrax as an optional solve, the glyph/solid rename, the frozen surface); the trust contract is in place (deprecation policy, pinned export list, CHANGELOG, pinned installs); the standard-syllabus holes close (estimation; the discrete-time one closed with the step model in v0.3); the docs site renders the tutorials. | Spring 2027 (indicative, set before 2026-10-26; the releases carry no dates now) |
| **v1.0** | **A colleague can build a course on it and trust it for three years** (§5.7): the API frozen under the deprecation policy, the standard control syllabus covered and checked against textbook worked examples, course-neutral labs an instructor adopts outside UdeS, green on Windows, macOS and Linux; after two cohorts. Two Stable-Baselines3 teaching notebooks retire (S49) and the GRO860 name freeze becomes the general one. | 2027 (indicative, set before 2026-10-26; v1.0 comes when the API feels mature) |

## 2. Two lanes

Philosophy: [CONSTITUTION.md](CONSTITUTION.md) §3 (the student syntax never
breaks). Placement shorthand: [RULES.md](RULES.md) §3.3. The operating
contract is the table below — not a pointer.

Minilink serves two audiences with one codebase. The boundary between them is
a **contract**, not a documentation convention.

| Lane | What it is | Rules |
| --- | --- | --- |
| **Teaching surface** | The names students meet: root prelude (`from minilink import …`) and the band facades (`minilink.catalog`, `.blocks`, `.control`, `.estimation`, `.analysis`, `.simulation`, `.planning`, `.learning`, `.optimization`, `.dynamics`, `.core`). Registered in one place, tested as a set. | *Soft rule:* nothing enters without a demo or notebook, a both-backends test where it defines dynamics, and a docstring. Names and semantics change only with a deprecation note. Student-facing examples and notebooks import **only** through it (CI-checked). |
| **Research lane** | Everything else: the provisional bands (hybrid, MPC, realtime), the experimental tier (`minilink/experimental/`: C export with its demos, the unsupported plants once the catalog clean-up moves them). | No stability promise, no entry requirements, out of the release contract. The provisional bands ship in the wheel. The experimental tier is **out of the wheel**, **untested by default** (nightly smoke at most; `c_export`'s flagship smoke the one gate exception), off the docs site, never cited by a course, and the staging area for what may leave into its own project at v1.0. Deep imports always remain valid. |

**Provisional teaching names:** the spatial names the planning facade exports (`Scene`,
`mount`, `ReferenceTrack`, `car_outline`, `plot_track`, …) sit in the teaching lane under
`planning.spatial`, checked like every band-facade name (a docstring, a teaching-lane home)
but outside the registry, and stay provisional until A3 moves them to `core/geometry/`.

**Wheel scope:** the published wheel is the `minilink` package without
`minilink/experimental/`: the teaching surface, the provisional bands with no stability
promise, and the provisional spatial names. `minilink/experimental/` is repo-only.

## 3. Maturity (TRL)

Readiness levels are an internal maturity scale for planning and review — not
a release process by themselves.

| Level | Name | Description |
| --- | --- | --- |
| **TRL 1** | Agent MVP | Initial code exists and works |
| **TRL 2** | User-check MVP | User performs a high-level functional review |
| **TRL 3** | Architecture Validated | High-level architecture is approved |
| **TRL 4** | Integration Proposed | Final integration/refactor is proposed |
| **TRL 5** | Integration Validated | User approves main-codebase integration |
| **TRL 6** | Automated Tests Pass | Final pytest coverage exists and passes |
| **TRL 7** | Details Validated | Naming and implementation details are approved |
| **TRL 8** | Demo Released | Demo script is created and validated |
| **TRL 9** | Mission Complete | Tests, demo, and user approval are all complete |

Step ids (`S32`, `P4`, `A3`, …) are the rows of
[docs/plans/TODO.md](../plans/TODO.md).

| Area | Lane | TRL | State | Next |
| --- | --- | --- | --- | --- |
| Core + diagrams | teaching | 7 | Public API and diagram API stable; compile-vs-reference parity tested; wrong-shape `f` / `h` fails at `compile()`, and so does an output, `h` or a port function, that moves with an input it does not declare; `connect` refuses a rewire (`disconnect` first); the modules by job (the operators, the closed loop, the roles, the port graph; the discrete-time pieces in `core/discrete/`, the `System` shortcuts in `core/facades/`); three owners of a start (the block, the problem, the evaluator's tree), a block's state size fixed once built; `System(state_dim, *, input_dim=, output_dim=)` on every system kind, a static one feeding its input through; `h` the `"y"` port on every block and evaluator. | Automation by convention, the rest (P10: plots and animation by role). |
| Compile (`core/compile/`) | teaching (frozen subset) | 4 | Integrated; the frozen evaluator subset is named in DESIGN §5; one evaluator class per system kind on either backend, one body per method compiled on JAX; the step model (`ev.step` / `ev.rollout`, `solver=`, `substeps=`, `hold=`) under every sampled tool, `discretize` on it. Speed lives in batches (1000 rollouts × 1000 RK4 steps in 0.12–0.16 s on a cloud CPU); `rollout_batch` takes a `params` family; float64 on JAX by default. Step evaluators that trace and batch, one signal pass per tick, the sampled plan; the step problem answers its own equations (`transition`, `terminal`, `rollout`), on the internal `StepModel` (`planning/step_model.py`). One automatic-backend rule (`build_on_auto`, falling back on a missing JAX or a `NotTraceableError` only); the batch claim gated in CI, a parameter family's price measured (about 4–6× the plain batch on a one-joint plant, none where `H(q)` varies) and accepted, the catalog's readability first. | Diffrax (S27, v0.9). |
| Simulation | teaching | 7 | Mature; fixed 10 001-point default grid; `verbose` names unified; one automatic step from the blocks' physics (the linear blocks' eigenvalues, the catalog's `fastest_mode()`), a held block read at each RK4 stage like any block (first order at its switches); `scipy_stiff` at `scipy`'s tolerances with the Jacobian on both backends. | Two points of one owner per rule waiting for the maintainer's go (S65); the rest of the catalog declaring its `τ` (TODO §2). |
| Dynamics (abstraction + catalog) | teaching | 7 | Plants QA'd; `MechanicalSystem` / `Manipulator`; UR5 ABA/RNEA; **every catalog plant compiles on both backends** (contract test); the vehicle ladder (point, kinematic bicycle, dynamic bicycle and its rate rung, `DrivetrainBicycle`, the 3-D `SuspensionCar3D` with its formula and off-road presets and looks), on a tire module (the linear, brush and magic-formula laws, and the transitional saturated linear one) held per wheel as parts, a terrain module (flat, slope, bumps) under the 3-D car, the heading `psi` and one frame set on every car; UdeS racecar a preset on the kinematic and drivetrain bicycles (`wheel_angles=True` for the 3-D look); every plant states its own bounds, the mechanical bases invent none; every bicycle gives its state on `y` and `x`, every dynamic rung its speed, slips, grip, IMU and load transfer ratios (`ltr`), each from its own equations. | The catalog clean-up (K8, v0.4, after the maintainer's pass over the demos and features); of its car part (K8-0), the maintainer's review of the choices taken while building the ladder, then the demos' tire and slip switch and the UdeS Racecar on the 3-D car ([vehicle-models.md](../plans/vehicle-models.md)); the kinematic cars and the rest of the catalog declaring their time constant (TODO §2); one mechanical family (S32; postponed until the maintainer reviews the mechanical hierarchy, TODO §2); catalog hygiene (S64) and the general serial chain (C6), v0.5. |
| Control | teaching | 6 | Linear, LQR (infinite horizon, finite horizon, along a trajectory), pole placement, reference scaling (`N`), `P` / `PI` / `PD` / `PID` and the rate-measured `Impedance` / `IntegralImpedance` as one family (what is measured decides the derivative; limits with infinite defaults, anti-windup once a limit is declared; the shared pieces three pure functions; the joint and task impedance laws on the same error rule), model-based SMC and computed torque, robotic impedance and kinematic laws, neural policy block; the geometric path-tracking laws `PurePursuit`, `Stanley` and `LineOfSight` on a `core/geometry` path, with the heading loop `HeadingController` (forward driving; unit-tested and JAX-traced, the racecar demos and their comparison, not yet in a course); a controller is a plain `System`; MPC's teaching name `ModelPredictiveController` on `minilink.control` (G3). | The path-tracking laws taking the plant, so each closes on every catalog car with `@` (TODO §2); the robotic PID wrappers (C2, v0.5); the path-tracking laws on a `Track` (A3). |
| Analysis | teaching | 6 | Jacobians, linearize, structural, equilibria, modal; one-channel Bode with grid-free margins, pole-zero, root locus, Nyquist, the linear step response on matplotlib and plotly; the sensitivity functions `S` / `T` / `PS` / `CS`. Every verb takes any `System`, the linear model as is, the rest linearized at the operating point; a step or sampled system in `z`, the root locus and the step response included, and the four linear plots (`plot_bode`, `plot_pzmap`, `plot_root_locus`, `plot_step_response`) on continuous, step and sampled systems alike. | Nichols and overlays later; Bode, poles and margins traceable for sensitivity to params (idea to review, S73). |
| Blocks | teaching | 5 | Routing, nonlinear, filters, sources (with `Sine`; `NoiseSource`, sampled noise of any law, `WhiteNoise` its subclass), TF, `MLP`, `UnitDelay`. | `Ramp` / `Chirp` / `Delay` / `Switch` (C3, v0.5). |
| Planning / policy synthesis (DP) | teaching (GRO860) | 6 | Grid + value iteration (`method="loop"`, or the table on `numpy` / `jax`), lookup controller, policy evaluation (`evaluate_policy`), `LQRPlanner`; every planner returns a `PlanningSolution` (the controller as handed out, its cost-to-go a `Field`: a `GridField` for value iteration, a `QuadraticField` for LQR); value iteration's two horizons (an infinite one to convergence; a finite one with a law per stage and `J(x, t)`) and the receding `solve_steps`, LQR's finite law past the horizon, discounted LQR; the score of `problem.evaluate(solution)` on the solution's own step `solution.dt`; `problem.compare(…, dt=)` reads the solutions side by side and scores them on the problem; an inadmissible pair priced by the problem's cost bound; `dp.py` is the textbook reference of the style; the grid reads the problem's step model; the sweep animations `animate_cost_to_go` and `animate_control_law`, which stay (the maintainer uses them in class). | The compiled faces of LQR and value iteration (v0.4's phase 7, [plans-as-policies.md](../plans/plans-as-policies.md)); policy iteration (S51), v0.5. |
| Planning / trajopt | teaching (GRO860) | 5 | Collocation, shooting, multiple shooting; live plot; `success` means defects satisfied to `feasibility_tol`; float64 by default on JAX. | Harden SciPy/Ipopt before TRL 6. |
| Optimization | teaching (via trajopt) | 5 | `MathematicalProgram` + `Optimizer`, SciPy/Ipopt; the method table (`gd`, `adam`, `l-bfgs`, `method="auto"`) with a first-order backend, `z0` optional; the generic parametric program on the backend table, the stochastic program its case; a native fixed-step solver with `n_iterations=K` as a proof of concept. | Harden SciPy/Ipopt before TRL 6; the friction-aware MPC example from a port (S76's rest, TODO §1.7); native solvers beyond the proof of concept in v0.5 ([native-optimizers.md](../plans/native-optimizers.md)). |
| Interfaces / RL bridge | research lane (bridge) | 4 | `Sys2Gym` + `SB3Controller`; the env step is one compiled RK4 call. | Keep for external interop; courses solve with the native planner. |
| Analysis / region of attraction | provisional (research) | 4 | `region_of_attraction` → the `EllipsoidSet` `{V ≤ c}` of a quadratic `V` (`P` from the Lyapunov equation), `c` shrunk by samples inside it until none blocks it: `method="lyapunov"` blocks on `V̇ ≥ 0` (an estimate, not a proof), `method="simulation"` on a start that does not converge (the same ellipse by brute force); `plot_region_of_attraction` draws one or several with the simulated basin; demo. | Cohort validation; a certificate (a bound between samples, or SOS) only with the research that needs it; discrete time later. |
| Planning / RL planner | teaching (GRO860) | 6 | `ReinforcementLearningPlanner` (REINFORCE, actor-critic, PPO, SAC in pure JAX), `TabularLearningPlanner` (Q-learning, SARSA, Monte Carlo control), the stochastic `PlanningProblem` (a law as its start, laws in `params`, by its parts), `problem.evaluate` and its `Evaluation`; the discount from the problem, `gamma=` a training override; `NeuralPolicy` as `planner.actor`, the critic as the solution's `CriticField`; training on a native step problem too; on the root prelude; the example `examples/drone_learns_to_fly_with_PPO.py`, the tutorial `tutorials/advanced/04_reinforcement_learning`, and the course's native notebooks in the teaching repository. | SAC actor step (S50); deep Q-learning (S52); automatic reward scaling ([rl-reward-scaling.md](../plans/rl-reward-scaling.md)). |
| Planning / evaluation (the path to the cost) | provisional until a course runs it | 4 | `J = problem.compile(controller, dt)` → the problem evaluator, `J(p)` its objective; `problem.evaluate` (one run or `n_trials` draws of the continuous loop, integrated to `tf`, each trial realizing the loop's random blocks) and `problem.compare(…)` its facades, `evaluate_trajectory` for a held run, `least_margins` for each named set's least margin along it; `jax.grad(J)` reaches every gain, plant parameter, cost weight and start; `problem.program(controller, wrt)` to the `Optimizer`, `program.unpack(z)` its read-back, `live_plot(J, program)` its progress figure; the closing PID example by hand, by the JAX pipeline and by the native optimizers; the draws by path on both backends (`realize`), disturbances as source blocks, the problem stochastic by its parts, the sampled loop, the judge on the step problem's own `rollout`, a step problem realizing from its own tree with `t0` its tick offset. The maintainer's review held. | Identification's data cost (C4, v0.5). |
| Planning / search (RRT) | teaching (G3) | 5 | RRT / RRT*; `RRTPlanner(problem)` works from the problem's input box alone (bang-bang extender; an unbounded `U` refused with the line to write); returns a `PlanningSolution`; the live figure a `LiveSearchPlot` hook of `solve(callback=)`. | RRT-Connect later. |
| Planning / path integral (MPPI) | provisional (research), on `minilink.planning` | 5 | `MPPIPlanner` / `MPPIRecord` on the compiled planner face (`n_z = N m + 1`, the method's numbers and the seed in `params`), the MPC in every form on it, the closed-loop fans of sampled futures redrawn from a run on each solve's own key (`mpc_sampled_futures`, the animation overlay, `plot_sampled_futures`) and its account on the MPC's `verbose` line, `test_mppi.py`, the example `racecar_kinematic_mppi` (the kinematic racecar laps the UdeS circuit at a lower closed-loop cost than the collocation MPC); deterministic only. Contract: DESIGN §6. | The stochastic branch (S72's rest, MP-3); the teaching decision (MP-6, V3). |
| Geometry / spatial | provisional (teaching) | 4 | SDF + `Scene` / fields / bodies under `planning/spatial/`, JAX twins tested; the shapes and the paths in `core/geometry/`, their one home (a path's distance differentiable on the path itself, `resample` for even waypoints); the planning facade's spatial names are provisional teaching names (§2). | Package move and course catalog (A3); bicubic SDF and CBF filter (research). |
| Graphics (plots, animation) | teaching | 5 | One plotting contract (DESIGN §7): a figure description of seven layer kinds, drawn by matplotlib, the reference, and by Plotly as closely as it can; every public `plot_*` takes `renderer=`, `show=`, `ax=` and returns a `PlotResult` (`test_plot_contract.py` walks every definition; `plot_diagram`, a Graphviz graph, is the exception and returns a `PlotResult` too), composition on matplotlib axes through `ax=`; the drawing libraries imported only by the renderer modules (an import test); one show resolver, its table tested (`test_show.py`), call-time display in notebooks, `MINILINK_HEADLESS=1`; every animation an `AnimationResult`, Meshcat's changing geometry a flipbook clip (2.4–7.2 s to build, 7.5–19.5 MB, on three racecar scenes); the tutorial `tutorials/core/09_plots_and_animations`. Frame-keyed `tf` / geometry / overlays; the animation renderers (matplotlib, Plotly, Meshcat, pygame); auto-fit camera. | Building the animation frames (22–120 s on the racecar demos, TODO §3); one plot vocabulary, the rest (S67); camera and plot defaults from roles (P10); constructor-derived camera hints (S43); glyph/solid rename (S30, v0.9). |
| Hybrid / step / MPC | provisional (research); MPC's teaching name `ModelPredictiveController` (G3) | 4 | `StepSystem`; the sampled loop: `SampledSystem` (`sys % dt`, `discretize`), `SampledDiagramSystem` with periods on blocks, its compiled plan (divisors, held outputs, the time each block reads), `>>` / `+` / `@` on step operands, `compute_rollout` and `compute_trajectory` agreeing at the ticks, the host clock runner over the same blocks, `problem.compile(pid % dt)` differentiable; the loop's grammar: `%` the computer, the plant a loop closes on integrated at the continuous simulator's step (`dt=` at the runs, `substeps=` at the compiles), `linearize` in `z` on a step or sampled system; the MPC on the planner's compiled face (`planning/trajectory_optimization/mpc/`), one architecture: the box `solve`, `command`, `memory`, a visible `delay` when asked, inputs as bindings, `PlanFollower` for dual rate, its closed loop one scan on JAX on a native fixed-iteration planner and tuned by gradient. | Cohort validation. |
| Realtime simulation | provisional | 2 | `RealtimeSimulator` + pygame I/O. | Architectural review (v1.0); later the human-demonstration recorder of the behavior-cloning pipeline (after v1.0). |
| Estimation | teaching (GRO501) | 6 | `StateObserver` (innovation form, operating point on the block, hat labels), `luenberger` and `kalman` on arrays, a linear model or the plant (the duals of `place` and `lqr`); `lqg` returns the observer + gain box; an observer is refused as a controller; `closed_loop(gain, plant, observer=obs)` wires the LQG loop by role. | the trajectory observer and the finite-horizon filter, the EKF, the estimation problem and its tools (v0.9, [the plan](../plans/estimation-and-state-feedback.md)); the sampled filters on the core's sampled loop. |
| Identification | planned | 1 | No library module (the `identification/` stub deleted; its home `minilink.learning` when C4 lands); the teaching repository's `identification/pendulum_identification.py` fits plant parameters by `Optimizer` (L-BFGS) on the equation error. | The program export with a data cost (C4, v0.5). |
| C export (`experimental/c_export/`) | research | 1 | JAX→C transpiler; its two demos beside it; flagship smoke in the JAX regression job. | Keep isolated; repo-only. |
| External multibody leaf (MJX) | research | 0 | Not started. | Spike later. |
| Pyro 2.0 overall | v0.5 (C1) | 3 | 100 of pyro's 123 library symbols have an equivalent, 54 of its 198 examples; 101 more examples need only a script (audit 2026-12-04). | The maintainer's pick of what to port ([pyro-port-remaining.md](../plans/pyro-port-remaining.md) §1); S77 picked. |

## 4. Course objectives

Three courses drive the release contract: GRO860 (§4.1, v0.1, running now),
GRO501 (§4.2, v0.2) and GMC714 (§4.3, v0.3). A course is
"end to end" when every topic row is green on the teaching surface — in Colab
(git-clone cell) and in the conda env — and the cross-cutting gates hold.

### 4.1 v0.1 — GRO860 end to end

| Topic | Surface | Material | Gate |
| --- | --- | --- | --- |
| Value iteration / DP | `PlanningProblem`, `StateSpaceGrid`, `DynamicProgrammingPlanner`, `LookupPolicy`, `plot_cost_to_go` / `plot_control_law` | `examples/pendulum_value_iteration.py`; the course notebooks in the teaching repository | `tf` reads the problem's `t0 + horizon`; `success` reports convergence; notebooks wire with `vi_ctl @ plant` |
| LQR + linearization | `linearize`, `lqr` (on arrays, a linear model or the plant), `plot_control_law` | `tutorials/basics/02_analyze_and_control`, `examples/cartpole_lqg.py` | — (green today) |
| Trajectory optimization | `PlanningProblem`, `TrajectoryOptimizationPlanner` (`direct_collocation`, `multiple_shooting`, `single_shooting`), `QuadraticCost` | `tutorials/basics/03_plan_and_sample`, `tutorials/advanced/02_optimal_control`, `examples/cartpole_swingup_trajopt.py` | float64 by default on JAX; `success` means defects satisfied; canonical problems succeed with default optimizer |
| Reinforcement Learning (tabular on the grid, neural in native JAX) | `TabularLearningPlanner` (Q-learning, SARSA, Monte Carlo control; `EpsilonGreedy`, `UCB`), `PlanningProblem` with laws, `ReinforcementLearningPlanner` (REINFORCE / actor-critic / PPO / SAC), `NeuralPolicy`, `evaluate` | `advanced/04_reinforcement_learning.ipynb`, `tutorials/advanced/04_reinforcement_learning`, `examples/drone_learns_to_fly_with_PPO.py`; the course notebooks in the teaching repository | pure-JAX training on compiled plant (pendulum swing-up, 120k steps in 12.5 s on CPU, 0% failure over 50 trials); neural policy closed loop linearizes, simulates, and plots Bode; those names (plus `Evaluation`, `Gaussian` / `Uniform`) are on the root prelude. Notebooks solve with the native planner; Gymnasium stays taught as the domain standard and `Sys2Gym` + SB3 stay as the external bridge |

**Cross-cutting gates**

1. Wrong-shape `f` / `h` / port computes fail at `compile()` on both backends;
   a forgotten `super().__init__()` gives a named error; the README custom
   plant composes with `@`.
2. Default `compute_trajectory` returns a fixed output count (10 001, the fine
   reporting grid) and never selects a solver from the point count.
3. Every `examples/` and `tutorials/` file
   imports only through the teaching surface (CI test); the course notebooks moved to the teaching repository (2026-11-13).
4. The Basic tier (NumPy + SciPy + Matplotlib, nothing else) runs
   sim / plot / phase plane / animate / linearize / LQR / VI in a clean
   environment (CI test).
5. The Colab cell (git clone + path) and the conda environment from
   `environment.yml` both run every GRO860 notebook top to bottom (checked in the teaching
   repository's CI).
6. `ruff` + `pytest` + notebook smoke green; nightly full demo sweep green.
7. No name a GRO860 notebook imports changes before v1.0. **Paused**: between
   terms the teaching design is unfrozen; a rename migrates every
   course notebook that uses the name in the same commit, with no alias. The freeze
   resumes when the next term's notebooks are pinned.
8. `pip install minilink` installs the teaching surface, published from a GitHub tag
   (Trusted Publishing in `.github/workflows/publish.yml`, the version read from the
   tag); extras (`full`, `dev`) match `pyproject.toml`. Conda remains
   the Full local stack (JAX, Ipopt, notebooks).

Out of the v0.1 checklist by decision: MPC/hybrid (provisional, lesson keeps
shipping), estimation, identification, frequency-domain tools (gated by §4.2).

### 4.2 v0.2 — GRO501 end to end

The classical-control course (*Systèmes asservis*, BSc Génie Robotique):
an APP problem on the UdeS-Racecar. APP2 is multi-physics modelling of the
DC-motor propulsion plus SISO speed and position loops designed to time- and
frequency-domain specifications and implemented as difference equations on an
Arduino; APP4 is the bicycle-model MIMO plant with LQR, nested loops, pole
placement and a Kalman observer. Student guide: `GRO501_Guide.pdf`
(maintainer's copy); references Dorf & Bishop and Åström & Murray.

| Topic | Surface | Status | Gate |
| --- | --- | --- | --- |
| Multi-physics modelling — nonlinear `f`/`h`, block diagram, linearize, `H(s)` | custom `DynamicSystem`, `plot_diagram`, `linearize`, `transfer_function` | green | a longitudinal-vehicle plant in the catalog (met: `LongitudinalTorqueCar` on `minilink.catalog`; a DC-motor plant is off the critical path, S71); pole/zero cancellation by default; order reduction by fast-mode neglect is out of v0.2 |
| Closed-loop analysis — poles, root locus, Bode, margins, step specs | `pzmap`, `root_locus`, `bode`, `margins`, `step_info`, `P` / `PI` / `PD` / `PID` | green | every compensator form reports the poles and zeros of the hand calculation, and margins are found wherever the crossover sits |
| Design to specification — rise time, overshoot, final error, phase margin | `PI`, `PD`, `PID`, `Lead`, `step_info`, `margins` (`Lag` removed) | green | the Table 2 specs of the guide are checkable in one notebook |
| Loop-shaping specs — disturbance and measurement-noise sensitivity in dB at a frequency | `sensitivity`, `complementary_sensitivity`, `load_sensitivity`, `noise_sensitivity` | green | the `sensitivity_functions` notebook (teaching repository) |
| Digital implementation — difference equations on the Arduino | `discretize` (Euler / RK4 step models) | green | the law is designed in continuous time, discretized, and the sampled loop validated by simulation; no z-domain analysis family |
| State-space MIMO — bicycle model, controllability at every nominal speed | `KinematicBicycle`, `controllability`, `observability` | green | — |
| Optimal control — LQR on the guide's cost, closed-loop poles, nonlinear check | `lqr(plant, Q, R, x_bar=)`, `StateFeedback` | green | — |
| Pole placement — `K_sta` for a prescribed pole set | `place` (on a linear model or the plant; `place_gain` on arrays) | green | — |
| Nested loops — inner speed loop, outer position loop | `@` composition | green for error-driven compensators (`PID @ (PID @ G)`); an outer `r, y` or state controller is refused today | P10 (TODO §3) nests the inner loop as the outer loop's `plant`; stays green with the observer in the loop |
| State estimation — Luenberger observer and Kalman filter | `StateObserver`, `luenberger`, `kalman`, `lqg` | green | the observer closes the loop as a standard diagram block: by role with `closed_loop(gain, plant, observer=obs)`, in the `lqg` box, or by hand |
| Reference scaling — the `N` matrix giving `y = r` at steady state | `OutputReference(K, N)` | green | the student writes `N = -(C (A - B K)⁻¹ B)⁻¹`; the block takes the output reference |

**Cross-cutting gates**

1. Every topic row above is green, with a demo or a notebook.
2. No APP notebook in the repository: the students write the APP work themselves. The demos and notebooks of gate 1 run Colab-first on the Basic tier
   (NumPy + SciPy + Matplotlib) — no JAX on the GRO501 path.
3. Every tool agrees with the hand calculation for the guide's §9 exercises;
   the closed-loop analysis exercises (§9.6, §9.7) are the acceptance test.
4. Student-facing GRO501 material imports only through the teaching surface.

Out of the GRO501 checklist by decision: hardware, ROS, and the Arduino
firmware itself (the course owns those); system identification from logged
runs.

### 4.3 v0.3 — GMC714 end to end

The robotics course (*Robotique : modélisation et commande*), winter term, week 1 on
January 9. Syllabus: [the course page](https://www.alexandregirard.com/courses/gmc714/) and its
notes (*Notes_Robotique_UdeS*). Its labs run today on pyro, through Colab
notebooks one per homework. **GMC714 needs no new feature.** Its labs
move from pyro to minilink as the maintainer's teaching work, outside this roadmap; the
release's part is that the teaching surface covers every lab, checked the same day:

| Week | Topic (notes chapters) | The lab's numerical part | Surface | Status |
| --- | --- | --- | --- | --- |
| 1 | Phase space, model types (1, 7) | lateral control of a bicycle model, the phase plane of the closed loop | `KinematicBicycle`, `sys.plot_phase_plane` | on the surface |
| 2–3 | Arm kinematics, then dynamics (2–6) | forward and inverse kinematics, Jacobian, manipulability; `M`, `C`, `g` (mostly by hand) | `TwoLinkManipulator`, `ThreeLinkManipulator`, `UR5Manipulator` | on the surface |
| 4 | Arm control I, quasi-static (7, 8) | impedance control of a 3-DoF drilling robot in simulation | `ThreeLinkManipulator`, `Impedance`, `TaskImpedance`, `JointImpedance` | on the surface; the drilling contact is the notebook's |
| 5 | Arm control II, dynamic (9, 20) | computed torque, sliding mode, adaptive control | `ComputedTorque`, `SlidingMode`, `DynamicSystem` | on the surface; the adaptive law built by hand in the lab as a custom `DynamicSystem` with the controller's ports (pyro's `DynamicController`) |
| 6 | Vehicle modelling (11) | longitudinal model with tire slip; the dynamic bicycle, oversteer, linearization | `LongitudinalTorqueCar`, `DynamicBicycle`, `linearize` | on the surface |
| 7 | Vehicle planning (13, 16, 21) | trajectory optimization of a pendulum (`Q`, `R`, the torque limit, `n`, `dt`); RRT then trajectory optimization on a cart-pole | `TrajectoryOptimizationPlanner`, `RRTPlanner`, `QuadraticCost`, `Pendulum`, `CartPole` | on the surface |
| 8 | To come | — | — | — |
| 10–13 | Projects | "a new system or controller integrated into the library" | the `System` contract | on the surface |

Not a week of the syllabus: MPC (its teaching name stable all the same, when v0.4 merges),
robust control as a topic of its own
(one section of week 5, the sliding mode), the draws and Monte Carlo, gradient tuning.

**The gate:** every row above stays on the teaching surface through the v0.3 and v0.4 changes,
so a lab written against the release its notebook pins needs nothing more; and the tools the labs use carry
one public, stable teaching name when v0.4 merges (RRT, MPC, trajectory optimization, computed
torque, sliding mode, the task- and joint-space impedance laws, task-space position control
with a nullspace posture, `Manipulator`), frozen for the term (TODO §2, G3). The lab notebooks themselves are the
maintainer's teaching design (AGENTS), written when he chooses; agents draft on request.
The course material on `main` runs on `0.3.0` until v0.4 merges.

## 5. The path to v1.0

**How the rungs work:**
- Each rung names its open steps, one line each. The steps themselves, with files, order and
  "done when", are the rows of [docs/plans/TODO.md](../plans/TODO.md).
- A rung is done when every step in it has landed or the maintainer has dropped it.
- Landed work leaves this section; its history is in git.
- Wave D's rows (the T rows, D1–D3, S43, S67–S69, A4, P4) are named in TODO only, beyond §5.2's
  summary.

**The order is the commitment; the course calendar is secondary** **No course calendar
shapes a step.**
- The class material on `main` runs on the latest tag, and the releases carry no dates.
- GRO860 runs in the fall term and GMC714 in the winter term.
- Two windows the plan cites:
  - *between terms*, late December 2026 to early January 2027 (V11 and the teaching repository's pin, K6);
  - *between cohorts*, between GRO860 cohorts, whose material reads the Monte Carlo evaluator
    and the RL numbers.
- Neither window delays a step: a step that would move a running course's numbers ships behind
  the pinned release the course runs on (V6) rather than waiting.

**The shape the rungs build.** The spine is CONSTITUTION §1.1: a `System`, compiled,
rolled out to a `Trajectory`, scored by a cost, lowered to a `MathematicalProgram`, solved by the
`Optimizer`. There are two step paths on it:
- the continuous one (`Simulator`, the differentiable evaluator);
- the sampled one (the step model and the sampled loop, DESIGN §5).

The toolbox chapters on the spine are:
- classical and modern control;
- nonlinear control;
- trajectory optimization and MPC;
- reinforcement learning;
- identification and imitation;
- estimation.

**A direction to promote: the fair comparison across control approaches** (the maintainer,
2026-11-09). One `PlanningProblem` handed to every planner (dynamic programming, LQR, tree
search, trajectory optimization, MPC, reinforcement learning), each answer a `PlanningSolution`
whose controller is scored by the one judge, `problem.evaluate` and `problem.compare(...)`: the same
model, cost, sets, start law and disturbances for every approach. This is the contribution the
toolbox can make that the specialised tools do not, and it ranks above new planners:
- the `problem.compare` path is hardened first (its maturity is TRL 4 in §3, "Planning / evaluation");
  the README and the showcase notebook show it on one problem;
- a comparison is fair when it also reports what each approach was given and what it spent:
  the model access (equations, gradients, samples only), the compute time, the samples or
  iterations, and the numbers a user tuned;
- where the idea is stated (CONSTITUTION §1, the README's lead) is an open question for the
  maintainer: [QUESTIONS.md](QUESTIONS.md), "Where is the fair comparison stated?".

The releases: **v0.3 built the complete core** (§5.3), **v0.4 makes its surface clean**
(§5.4), **v0.5 adds the features built on it** (§5.5), v0.9 decides what can still break a name,
and v1.0 freezes when the API is mature.

| Rung | What | Rows |
| --- | --- | --- |
| v0.3 | The continuous core, two invariants and seven core pillars (shipped, `0.3.0`) | git history |
| v0.4 | The clean surface: one vocabulary, the core API proposals, the minimal surface, the core's leftovers; the clean-up lane | TODO §1, §2 |
| v0.5 | Features that read the core and never change it | TODO §4 |
| v0.9 | What could still break a name; the trust contract; the syllabus holes; the reference site | TODO §5 |
| v1.0 | A colleague can build a course on it | TODO §5 |

### 5.1 v0.1 — close-out

The GRO860 path is green (§4.1) and `0.1.1` is published; nothing is open.

### 5.2 v0.2 — shipped; the carry-over

`0.2.0` was tagged on 2026-10-17 with every §4.2 row green. The steps below were planned for
v0.2 and not needed for the tag; they carried into the later releases, each in the slot the order of
TODO §1 to §4 gives it, wave D standing. The core's rows among them (the later nouns, A5; one
owner per rule, S65) are in v0.4's leftovers (§5.4, TODO §1).

**Wave A — the textbook objects finish speaking.**
- **The later nouns** (A5), each with its first consumer: sets and distributions over
  parameter dictionaries, `UnionSet`, `PlanningProblem.hamiltonian()` only if a course
  teaches Pontryagin.

**Wave B — GRO501 end to end** (§4.2; its steps landed).
- **Automation by convention** (P10, TODO §3): standard port names drive the wiring, three
  reserved names (`plant`, `controller`, `observer`) are the roles every tool reads, and the
  cost is scored on the plant. Left: the plots and the animation by role, on the plotting
  contract (DESIGN §7).

**Wave D — the code reads like the textbook, and the demos like the API.** Standing work,
behaviour-preserving, one module per step.
- The textbook pass landed; what it left is TODO §3's T row (the dynamics catalog).
- **Demos to the minimal rule** (D1; RULES 6.1 / 6.10 / 6.11), on the demos the maintainer's
  pass keeps (§5.4). **[ask per file]**
- **Consolidation picks** (D2), each the maintainer's, after his pass.
- **Hardening rows** carried over (D3, research lane).
- **One owner per rule** (S65): one public point left, in the core's leftovers (§5.4);
  **one plot vocabulary**, the rest (S67); **contracts as tests** (S68).

### 5.3 v0.3 — shipped

`0.3.0` was tagged on 2026-10-30 (the merge of `dev` into `main`, PR #131) and published on
PyPI: every workstream's main rows, the acceptance scripts as tests and the budget as a
report script (retired with the benchmark studies in v0.4); the maintainer's review held and its six release points ruled. The
core's small leftovers and the clean-up lane carry into v0.4 (§5.4).

### 5.4 v0.4 — the clean surface

v0.4 makes the surface of the v0.3 core one thing to learn: one vocabulary, one shape per kind
of object, the demos, notebooks, tests and CI redrafted on it, and the core's leftovers closed.
It is the release where public names break (no alias, every call site and notebook in the same
change), so that v0.5's features land on names that hold. Ruled 2026-11-04: v0.4 is this
release, ROADMAP's former v0.4 features become v0.5. The rows are TODO §1 and §2, in the order
of TODO's "Next, in order": what changes a public name or a behaviour first, the surface
redrafted once on the settled names, the numbers re-pinned once, additive work last.

**Where it stands (2026-12-02).** The consolidation runs are merged into `dev`: the API settled on one vocabulary (PR #139), the car
models on one ladder (PR #141; [vehicle-models.md](../plans/vehicle-models.md)), the analysis
tools returning the object or the arrays they compute (2026-11-15), the plots on one
contract (PR #143, with a review pass after it), and one home for each shared number
(PR #147, 2026-11-29). Their contracts are DESIGN's; the names they changed are in git and in
CHANGELOG.md's 0.4.0 entry. The scoring layer on its two layers is merged too (PR #148, 2026-12-02). 

**The sort of the demos is done (2026-12-03).**
- **Sorted:** `examples/` holds the kept set, 11 scripts and the 4 games of
  `examples/game_mode/`; the 18 notebooks are in `tutorials/`, and each plot, renderer and
  printed object the deleted demos showed has a running line there. The holding folder
  `triage/` is empty and gone: its scripts went to the teaching repository (by topic), to the
  workbench log (the projects and the prototypes), or were deleted where a tutorial runs the
  same thing. The top-level `experimental/` folder is sorted and gone (2026-12-03): C export's
  two demos sit beside it in `minilink/experimental/c_export/`; the engine, the symbolic
  mechanics, the boat comparison and the MPPI demos went to the workbench, the boat and UR5
  laws to the teaching repository, and the rest was deleted.
  Of the last two candidates, the MPC tuning is kept (`examples/pendulum_mpc_autotuning.py`)
  and the nested network-and-MPC loop became a test (`tests/unittest/test_differentiable_loops.py`).
- **The checks read the kept tree:** the demo runners, the flagship list, the knob and import
  rules and the graphics check read `examples/` and `tutorials/`.

**No feature is deleted yet.** The maintainer's own pass over which demos and which
features stay is under way (TODO §1.12); the removals follow that pass, and until then no demo,
feature or public name on a candidate list is deleted. Ruled already: the value-iteration
animations (`animate_cost_to_go`, `animate_control_law`) stay, the maintainer uses them in
class.

**Left**, in order (TODO §1, "Next, in order"):
- **Phase 5, the maintainer's pass, then the surface redrafted on it** (TODO §1.12 and §2):
  the maintainer's pass over the demos and the features (under way: the demos are sorted into
  the kept examples, the teaching repository, the workbench or deletion; two candidates and
  `experimental/` are left), the kept demo set, then the tests
  rebuilt from a clean slate around it; the course notebooks, their content the
  maintainer's; the clean-up lane below. The cart-pole RL demo's budget and the root list are decided with the kept set.
- **Phase 6, the release** (TODO §1.10): the student-facing numbers re-pinned once, after the
  maintainer checks the demos on `dev`, with the pendulum's point-mass default; the course
  notebooks on the new names; the merge to `main`; the `0.4.0` tag.
- **Phase 7, the compiled faces of LQR and value iteration and the MPC reading the state**
  (plans as policies, its third change; TODO §1.8): additive, so before the tag if ready, else
  a 0.4.x or v0.5 with the RL and RRT faces.

**The consolidation: its order and its targets** (the maintainer, 2026-11-12). Phase 5 is a
consolidation, not a redraft at equal size: the code converged over v0.3 and v0.4 while what
surrounds it grew (a test per rule, a doc section per ruling, a plan doc per run). Its success
is measured in lines removed. The numbers below are orientation for whoever does the work,
not a budget and not enforced by a check; measured on `dev` as the scoring layer left it (PR #148,
2026-12-02), tracked `.py` files and notebooks only. Since 2026-11-18 the library grew by
3 063 lines and the tests by 4 028: the cut has not started.

| Part | Today (2026-12-02) | Target after the consolidation |
| --- | --- | --- |
| Library (`minilink/`) | 84 661 lines, 290 files | 55 000 to 60 000 lines |
| Tests | 47 614 lines, 106 files | 12 000 to 15 000 lines |
| Benchmarks | 6 199 lines | 1 000 to 2 000 lines (the regression gate) |
| Demos | 15 scripts in `examples/` (4 of them games) | 12 to 15 scripts |
| `experimental/` and `minilink/experimental/` | 4 158 lines (the projects left for `workbench`) | none here (`workbench`, private) |
| Tutorial notebooks | 18, in `tutorials/` | 6 to 8 |
| Course and topic notebooks | none here: moved to `teaching` (2026-11-13) | none here |
| Governance and plan docs | 9 684 lines, 24 files | 1 500 to 2 000 lines |

- **Three repositories:** `minilink` (the library, the minimal examples, a compact
  architecture page); `teaching` (public, `alx87grd/teaching`: the course and topic notebooks
  sorted by topic, one list per course, its own CI; following `dev` until it is pinned on
  `0.4.0`); `workbench` (private, `alx87grd/workbench`: the maintainer's log of quick tests,
  references, prototypes and private course material). Created 2026-11-13, the course
  notebooks moved ([repository-structure.md](../plans/repository-structure.md) §1).
- **Under way: sort the examples and the experimental folder** (the maintainer, 2026-11-14),
  the first part of his pass. Go through the demos, the tutorials, the projects, the draft set (done, the holding
  folder `triage/` emptied 2026-12-02, its last two candidates ruled 2026-12-03) and the
  top-level `experimental/` folder (done 2026-12-03), and decide for each item: a
  minilink example (one of the minimal set, in `examples/`), a prototype in `workbench`, a
  notebook in `teaching`, or deleted. Its inputs, none of them a decision:
  [consolidation.md](../plans/consolidation.md).
- **The order:** the snapshot tag; the list of examples, each naming the core tools it
  shows (the maintainer's); the new examples built, the rest moved out; the core cut, one
  decision at a time, by what no example and no course notebook uses, with the tests still
  in place; the tests rebuilt around the examples and each module's mathematical contracts;
  the docs collapsed; the release.
- **The tests are the net of the core cut:** they are rebuilt after it, not before. The ones
  that check words and conventions rather than numbers (10 files, 3 009 lines) can go first.
- **"Reads like a textbook" is the bar of the core math objects** (the plants' equations,
  the control laws, the planners' algorithms), not of the whole library: the machinery and
  the drawing code (a skin's geometry) are judged on robustness, and their size is not a
  concern.
- **A rule is held by a test only when breaking it gives a wrong number or a broken
  example;** the others live in RULES and in review. A pass that adds more scaffolding than
  it removes is not a consolidation.

**The v0.3 core's leftovers.** One number per workstream, the same as TODO §1.N; each is small:

| § | Workstream | Left (TODO §1.N) |
| --- | --- | --- |
| 1 | Every object pure, every number a parameter (invariant) | the later nouns, each with its first consumer (A5); the sets-as-costs demos on the program export |
| 2 | The step algebra first-class (invariant) | one point of one owner per rule (S65) waiting for the maintainer's go: the empty-cache rule |
| 3 | The draws | nothing (the contract is DESIGN §4 and §6) |
| 4 | The seeded stochastic policy | nothing |
| 5 | The sampled loop: a step diagram, two runners | nothing (the realtime runner on the pure blocks is v0.5) |
| 6 | One score | nothing (the contract is DESIGN §4 and §6) |
| 7 | The parametric program; the stochastic program its seed case | the friction-aware MPC example from a port (S76's rest); the MPC tuning demo is kept, `examples/pendulum_mpc_autotuning.py` |
| 8 | The native proof of concept | plans as policies' third change, the compiled faces (phase 7) |
| 9 | Fields | nothing |
| 10 | Hardening and the release | the release (phase 6), the pendulum's point-mass default built with its re-pin |

Beside them, from the clean surface's own rows: the parameters model's internal follow-up
(TODO §1.11: the problem's helpers folded into its held tree; no number moves), and the root
list regenerated from the kept demos, for the maintainer's review (TODO §1.13).

**The clean-up lane** (TODO §2), part of phase 5: its moves and removals are drafted for the
maintainer's review and applied after his pass.
- **One demo per feature** (K4) is now the maintainer's pass over the demos, above.
- **The catalog clean-up** (K8):
  - its car part (K8-0) is built, the ladder from the point to the 3-D car; left, the
    maintainer's review of the choices taken while building it (the presets' names and
    numbers, the locked axle; the design questions are in [QUESTIONS.md](QUESTIONS.md)), then
    the demos' tire and slip switch and the UdeS Racecar on the 3-D car;
  - the root prelude trimmed to the course set;
  - `minilink.catalog` the flat index of tested plants;
  - the unsupported plants moved to the experimental tier, chosen by rule after the
    maintainer's pass (ruled 2026-11-07).
- **The experimental tier out of the CI gate** (K9). Its last items, the unsupported plants'
  tests, leave with the catalog clean-up.
- **GMC714's names** (G3), pinned once at the very end of v0.4, after the maintainer's pass
  (ruled 2026-11-07); the moves and renames landed.
- **The kinematic car family declares its time constant**, then the rest of the catalog.
- **The path-tracking laws take the plant** (the maintainer's ruling 10 of 2026-11-10), so
  each closes with `@` on every catalog car.
- **One mechanical family** (S32), postponed: the maintainer first reviews the mechanical
  hierarchy and the car models' base, with his pass or later.

**GMC714**: no new feature. The teaching surface already covers every lab (§4.3).

### 5.5 v0.5 — features on the core

v0.5 adds features built on the finished core, not
intertwined with it; any order, each independent. The rows are TODO §4; a row that reads
a core pillar names it.
- The remaining compiled faces on the plans-as-policies contract
  ([plans-as-policies.md](../plans/plans-as-policies.md) §2): the RL and RRT planners (and
  the LQR and value-iteration faces, if they miss `0.4.0`).
- The realtime runner on the pure blocks: game mode and hardware in the loop on the
  sampled loop's blocks (TODO §4).
- **The path-integral planner (MPPI), the rest** (S72, TODO §4): the stochastic branch, each
  control sample scored over the problem's draws; the planner itself is on the compiled face
  (DESIGN §6).
- **C4** Identification as the path's first data consumer: the program export with a
  data-mismatch cost; trajectory generation and experiment design beside it.
- **LQGPlanner** with RN-4 (the core).
- **A3** Workspace geometry, `core/geometry/` ([geometry-module.md](../plans/geometry-module.md)),
  the path-tracking laws on a `Track` (the shapes and paths landed). **[ask — core]** The CBF safety filter after it (unscheduled).
- **C5** RL follow-ups: **S50** SAC actor step, **S51** policy iteration on the grid,
  **S52** deep Q-learning, approximate dynamic programming; the RL heads rebuilt on the seeded
  policy (with the block or here: a placement detail of its row).
- **Native solvers beyond the proof of concept** ([native-optimizers.md](../plans/native-optimizers.md)):
  the tolerance form, implicit differentiation, least squares, the augmented Lagrangian, the
  stochastic category, convergence as stability.
- **C6** General serial chain: one mechanism description (DH or URDF) feeding RNEA / ABA, the
  GMC714 arm topic's modelling rung, useful to the course but not required by its labs; design
  first. **[ask — core]**
- **S78** The plan's acceleration fed forward in computed torque and sliding mode, as the
  textbook writes them.
- **S77** Polynomial trajectory generation (min-snap through waypoints), one function returning
  a `Trajectory`, ported from pyro, with a differential-flatness notebook in the teaching
  repository.
- The former wave G rows: **C1** pyro parity and the pyro → minilink migration guide,
  **C2**'s robotic PID wrappers, **C3** the blocks (`Ramp` / `Chirp` / `Delay` / `Switch`),
  **S64** catalog hygiene.
- **S73** Traceable linear analysis, any time, self-contained.

### 5.6 v0.9 — freeze candidate (spring 2027, indicative, set before 2026-10-26)

What v1.0 asks is adoption, not architecture: a colleague builds a course on minilink and
trusts it for three years. An
adoption review found the
engine ready and three things missing around it: a stability promise, the two syllabus
holes every course hits (estimation, discrete time), and material packaged for an
instructor. The discrete-time hole closed with the step model in v0.3 (§5.3); v0.9 closes the stability
promise and the estimation hole, and settles every question that could still break a
public name; v1.0 (§5.7) freezes.

**The foundations that can break names** — decided before the freeze:
- **S27** Diffrax as an optional JAX solve, beside the step model's integrators in
  `core/compile/`. **[ask — core]**
- **S30** The glyph / solid rename; **S44** one posed-geometry hook. **[ask]**
- **V3** The frozen surface: which names the freeze covers. **[ask — public names]**

**The repository's shape:**
- **K5** Where the research projects live and which scripts are the showcase; the examples
  tree's layout is agreed ([repository-structure.md](../plans/repository-structure.md) §4.1,
  2026-11-26), and the course material is ruled and moved to the teaching repository
  (2026-11-13). **[ask — student-facing]**
- **K6** The teaching repository's switch to `0.4.0`, after the fall term, once `0.4.0` is
  tagged: every notebook pinned on it, the citing course documents updated. **[maintainer]**

**The trust contract:**
- **V4** The policy for changing a public name after v1.0: open (QUESTIONS; a one-release
  `DeprecationWarning` shim was declined), no alias meanwhile; a snapshot test pins the
  teaching-surface export list. The pending renames landed before the freeze (the
  vocabulary of RULES 2.7); the policy is for the names changed after v1.0. **[ask]**
- **V5** `CHANGELOG.md` for users: every release carries its entry (the file exists; the
  release check that refuses a tag without its entry is left).
- **V6** The Colab cell installs a pinned release (the install story itself landed:
  conda recommended, `pip install minilink` plus one `full` extra, no
  `install.md`).
- **S70** A `MinilinkError` family (wiring, shape, solver) under the plain
  `ValueError` / `TypeError`, raised by the wiring-time checks and the refusals of the
  automation by convention (P10). **[ask — core]**
- **V11** A light history: the notebook outputs committed before `nbstripout` leave the
  git history, once, after the v0.3 tag. **[ask]**

**The syllabus holes** (beyond GRO501's P4):
- **Estimation follow-ups** after P4: EKF, time-varying and discrete Kalman; online parameter
  estimators (recursive least squares, gradient laws).
- **C4** Identification: moved to v0.5 (the program export with a data cost).
- **S71** The classic first plants (DC motor, tank / thermal process, ball and beam,
  differential drive, 3-D quadrotor); LQI beside the `N` matrix.

**The reference site:**
- **V7** The docs site renders the tutorials, a plant gallery with pictures, and a short
  concept guide.

### 5.7 v1.0 — a colleague can build a course on it (2027, indicative, set before 2026-10-26)

After two cohorts have run on v0.2 and the freeze candidate has held a term:
- **V8** A textbook-validation suite: Dorf / Ogata / Franklin worked examples asserted
  numerically; GRO501 gate 3 is its seed.
- **V9** Course-neutral labs (10–15 in the teaching repository's topic folders) and a "For
  instructors" page. **[maintainer]**
- **V10** The public face: a teaching quickstart in the README; no internal vocabulary in
  user-facing files; `CONTRIBUTING.md`, issue templates, a code of conduct. **[ask]**
- **V2** Release hygiene: Zenodo archive and DOI, `CITATION.cff`; the JOSS decision.
- **S49** The four Stable-Baselines3 notebooks of GRO860 (teaching repository): `drone_ppo_sb3` and
  `pendulum_value_iteration_vs_lqr_vs_ppo_sb3` retire; `particle_gymnasium_environment` and
  `gymnasium_interface` are decided then. **[ask]**
- The realtime band's architectural review (`RealtimeSimulator`, the pygame I/O). **[ask —
  core]**
- The freeze: the V3 surface under the V4 policy; the GRO860 name freeze becomes the
  general one.

**After v1.0 (1.x features, additive by construction):** **S36** iLQR from parts (research lane); a
**behavior-cloning pipeline** end to end:
a game mode on `RealtimeSimulator` that records human demonstrations (keyboard or joystick
driving the plant live) as trajectory datasets, a planner that fits a policy to them
(imitation beside the RL planner, the neural policy block as its output), and the cloned
controller closed on the plant and compared against the demonstrator **[ask]**; diffusion
policy after it. Its design notes are its TODO row.

**Simplify and consolidate — a standing principle, not a rung.** The repo must stay
manageable by one maintainer, so every rung carries consolidation work, and the target is
*maintenance cost*, never features: text edited twice when code changes, dead API,
boilerplate a flag would replace, twins one `xp` body covers, research scenarios inside the
teaching tree, plan docs already self-marked complete. A deliberate ladder of
implementations (the DP planner's three backends) is not duplication. The maintainer picks
each item; agents execute only what was picked.

## 6. Decisions

The open design questions live in [QUESTIONS.md](QUESTIONS.md), one entry each; details and
the rows waiting for the maintainer's go are in TODO. A decision leaves it when it is taken: a ruling the maintainer takes updates the doc it
changes (DESIGN, ROADMAP, TODO or the plan doc it shapes) in the same change, and the commit
message carries its why.

## 7. Out of scope

By decision — see [CONSTITUTION.md](CONSTITUTION.md) §1.4:

Full Simulink parity (GUI, DAE, arbitrary multi-clock scheduling,
event-driven switching as a framework feature); becoming a multibody/contact
OS or a batched RL physics engine.

What *is* in scope but subsidiary: the sampled loop (`StepSystem`, `SampledSystem`,
`SampledDiagramSystem` and the host clock runner), so discrete control laws can close the loop on
continuous plants; it is provisional, and MPC is its exemplar in the tutorials (RULES 3.7).
