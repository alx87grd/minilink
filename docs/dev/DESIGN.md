# Minilink Technical Design

Architecture and public contracts, under the law of [CONSTITUTION.md](CONSTITUTION.md).

## 1. NumPy and JAX

NumPy required; JAX optional (the `full` extra, or `pip install jax jaxlib`), imported lazily via
`minilink.core.backends` (`require_jax_numpy()`, `array_module()`). No `minilink.jax`
package, no global mode. Explicit `backend` and evaluator backend args.

**One class by default** (`xp = array_module(x)`). Law: CONSTITUTION §6, 'Backend-native
math'.

**Precision policy.**
JAX evaluators enable 64-bit floats on construction; `MINILINK_JAX_X64=0`
opts out for GPU/RL workloads. Tools built on JAX evaluators (trajopt,
`Optimizer`, DP) never require the caller to call `configure_jax` first.

**The Basic tier.** With NumPy, SciPy and Matplotlib only, simulation, plots, linearization,
LQR and value iteration run (`test_teaching_surface.py`, `TestBasicTier`).

## 2. Interface Layers

| Layer | Use | Examples |
| --- | --- | --- |
| 1 Facades | Teaching, quick looks | `compute_trajectory`, `plot_trajectory`, `jacobian`, `linearize`, `+`/`>>`/`@` (`C >> G` is the loop gain, `C @ G` the loop closed through an Error block, `feedback(L)` an open loop closed on itself) |
| 2 Tools and orchestrators | Scripts, projects, repeat runs, trajopt, NLP | `Simulator`, `analysis.jacobian`, `analysis.bode`, `TrajectoryOptimizationPlanner`, `Optimizer` |
| 3 Contracts | Custom wiring, extension | `DiagramSystem.connect`, `compile()`, `MathematicalProgram` |

### Public imports (teaching-first)

Three public layers (shortest → deepest). Prefer the shortest that stays clear;
deep defining-module paths stay valid but are not what README / intro show.

| Layer | Example | Role |
| --- | --- | --- |
| **Root prelude** | `from minilink import Pendulum, Impedance, lqr, QuadraticCost, DynamicProgrammingPlanner, ReinforcementLearningPlanner` | **The teaching surface, one import line** — every name a student meets (tested as a set in `test_teaching_surface.py`) |
| **Band facades** | `from minilink.catalog import Pendulum` · `from minilink.control import Impedance` · `from minilink.analysis import bode` · `from minilink.control import lqr` · `from minilink.analysis import linearize` | Canonical course / script API |
| **Defining module** | `from minilink.dynamics.catalog.pendulum.pendulum import Pendulum` | Implementation home; always valid |

Rules:

- `minilink.catalog` is a **teaching alias** of `dynamics/catalog/` (plants still
  live under `dynamics/`; no math moves).
- Band packages (`control/`, `analysis/`, `simulation/`, `learning/`, …)
  re-export their teaching symbols via `__all__` / lazy `__getattr__`. A
  module never takes the name of a function it defines (`control/design.py`
  holds `lqr`), so the facade can export the function.
- Root `minilink/__init__.py` exports the **whole teaching surface** (lazily) so
  student-facing code needs one import line; band facades organise the same
  names by role.
- Do **not** use `from minilink import *`. Do **not** re-export the
  `experimental/` tier from teaching surfaces.

### Two lanes (teaching surface vs research lane)

Minilink serves two audiences with one codebase (CONSTITUTION §3); the boundary between them
is a contract, not a documentation convention.

| Lane | What it is | Rules |
| --- | --- | --- |
| **Teaching surface** | The names students meet: root prelude (`from minilink import …`) and the band facades (`minilink.catalog`, `.blocks`, `.control`, `.estimation`, `.analysis`, `.simulation`, `.planning`, `.learning`, `.optimization`, `.dynamics`, `.core`). Registered in one place, tested as a set. | *Soft rule:* nothing enters without a demo or notebook, a both-backends test where it defines dynamics, and a docstring. Names and semantics change only with a CHANGELOG entry. Student-facing examples and notebooks import **only** through it (CI-checked). |
| **Research lane** | Everything else: the provisional bands (hybrid, MPC, realtime), the experimental tier (`minilink/experimental/`: C export with its demos). | No stability promise, no entry requirements, out of the release contract. The provisional bands ship in the wheel. The experimental tier is **out of the wheel**, **untested by default** (nightly smoke at most; `c_export`'s flagship smoke the one gate exception), off the docs site, never cited by a course. Deep imports always remain valid. |

**Provisional teaching names:** the spatial names the planning facade exports (`Scene`,
`mount`, `ReferenceTrack`, `car_outline`, `plot_track`, …) sit in the teaching lane under
`planning.spatial`, checked like every band-facade name (a docstring, a teaching-lane home)
but outside the registry, and provisional.

**Wheel scope:** the published wheel is the `minilink` package without
`minilink/experimental/`: the teaching surface, the provisional bands with no stability
promise, and the provisional spatial names. `minilink/experimental/` is repo-only.

The teaching surface is the root prelude plus the band facades, registered in `minilink/__init__.py` and the band
`__init__` files, and checked as a set by `test_teaching_surface.py`. A name reaches the root
when a lesson uses it: `StepPlanningProblem` (`minilink.planning`), `StepCost` and
`SampledCost` (`minilink.core`) are on their bands only; `StepSystem` is
on the root. The core band facade exports the core's mathematical types, the composites
included (`MarginField`, `GridField`, `CallableSet`, `IntersectionSet`,
`IntersectionInputSet`, `SumCost`,
`ScaledCost`, `SampledSystem`, `DigitalSystem`, `DiscretizedSystem`, `SampledDiagramSystem`) and the shaping functions
(`quadratic_hinge`, `quadratic_excess`, `inverse_barrier`, `occupancy`); of the fields, the
concrete `QuadraticField` and `GridField` are also on the root. The model families a design
verb names are on the root too (`LTISystem`, `LinearizedSystem`, `MechanicalSystem`), with
`step_info` and `poles`; `margins` returns `(gm, pm, w_pc, w_gc)`, `gm` a ratio, and `step_info` a dict of the step
figures by name.

## 3. Package Map

Component maturity is tracked only in [ROADMAP.md](ROADMAP.md); this section
describes package ownership. Every package belongs to one of four bands; the open steps are
the workboard's, [docs/plans/TODO.md](../plans/TODO.md).

**Framework** — defines what a `System` is and how diagrams execute
(NumPy-only; changes are design events):

| Package | Role |
| --- | --- |
| `core/` | `System` (+ its shortcuts, `facades/` by what they do: `simulation.py`, `analysis.py`, `plotting.py`, `animation.py`), the package import tables (`exports.py`), `DynamicSystem`, `DiagramSystem` (subclasses `DynamicSystem`), shared diagram wiring (`wiring.py`: `WiredDiagramMixin`, gather, params nesting), the port-dependency graph (`topology.py`: evaluation order, algebraic loops), the composition grammar (`operators.py`: `+`, `>>`, `autowire`; `closed_loop.py`: `@`, `closed_loop`, `feedback`; `assembly.py`: the operands laid out flat, their ids, default ports and camera, which both build on; `roles.py`: the block roles the port names declare), signals/ports (`signals.py`), backend policy & helpers (`backends.py`), the parameter trees (`params.py`: `ParamTree`, the path lookup, merge and flatten of nested `params`, a shared part one dict), `Trajectory`, sets, distributions (`distributions.py`), costs, geometry (the package `core/geometry/`: `shapes.py`, the solids by their signed distance, and `paths.py`, the reference paths, a polyline open or `closed`; the track, the scene, `mount` and the spatial fields are in `planning/spatial/`) |
| `core/discrete/` | the discrete-time sibling, `x_{k+1} = F(x_k, u_k, k)` on an integer index: `StepSystem` (`step_system.py`), `SampledSystem` and its two types, `DigitalSystem` and `DiscretizedSystem` (`sampled_system.py`: a system on a clock), `StepDiagramSystem` (`step_diagram.py`), `SampledDiagramSystem` (`sampled_diagram.py`: the sampled loop, its holds and the plant's trajectory inside it) |
| `core/compile/` | the compiler, its two execution plans (`ExecutionPlan` for a flow, `StepExecutionPlan` for a tick or sampled diagram) and its evaluators, two families, one per time model (`FlowEvaluator`, `StepEvaluator`), one class per kind of system |

**System libraries** — `System` subclasses you drop into a diagram, shelved by
*role in the diagram*, never by implementation technology (linear, Lagrangian,
or neural network alike):

| Package | Role |
| --- | --- |
| `blocks/` | plant-agnostic wiring: sources (`PolynomialSource` in `polynomial.py`), `Integrator`, `TransferFunction` (and `Lead`, its lead compensator), routing (`Error`/`Sum`/`Gain`/`Mux`/`Demux`), nonlinear (`Saturation`), filters (`LowPassFilter`), neural (`MLP`), the step block `UnitDelay` |
| `dynamics/` | plants: `abstraction/` mother classes, `catalog/` by physical domain |
| `catalog/` | **teaching alias** of `dynamics/catalog/` — flat re-exports for short imports (`from minilink.catalog import Pendulum`); ownership stays in `dynamics/` |
| `control/` | control laws and design verbs: `design.py` (`lqr`, `place`, `lqr_finite_horizon`, `lqg`, `lqr_trajectory` on a linear model or a plant; their gains on arrays), `siso.py` (`P`, `PI`, `PD`, `PID`), `state.py`, `impedance.py`, `robotic.py`, `modelbased.py`, `neural.py`, `geometric.py` (the path-tracking laws `PurePursuit`, `Stanley`, `LineOfSight`, each reading a `core/geometry` path, and the heading loop `HeadingController`); `ModelPredictiveController` re-exported from `planning/trajectory_optimization/mpc/`. The port contract is §4, 'Control laws' |
| `estimation/` | state observers and their designs: `observer.py` (`StateObserver(model, L)`, the innovation form on a linear model, its operating point and its drift `f(x̄, ū)`, ports `u`, `y` → `x`, role `observer`; continuous, a step model refused, `observer % dt` puts it on a clock), `design.py` (`luenberger`, `kalman`, the duals of `place` and `lqr`; on a step model `luenberger_gain` gives the gain, its poles in `z`) |

**Tools** — verbs on a `System`; they return data or plots and never define
user-facing systems (factories are fine: `linearize_matrices()` returns arrays,
`linearize()` wraps them as a `LinearizedSystem`, and an LQR design function returns a
state-feedback block):

| Package | Role |
| --- | --- |
| `simulation/` | `Simulator`, `StaticSimulator`, the solvers (one function per preset), the input coercion and the time grid; `discrete/` (`step_simulations.py`: a step system's rollout of ticks and its dense trajectory); `realtime/` (`RealtimeSimulator`, its two steppers, `RealtimeInput`/`RealtimeOutput`, `PygameInput`, `LiveSignalPlotOutput`) |
| `analysis/` | one calling pattern `tool(sys, x_bar, u_bar, t, params, *, method="auto", eps)` on any `System` (the linear model as is, the rest linearized at the operating point): `jacobian`, `linearize` (→ `LinearizedSystem`, `ẋ = f(x̄, ū) + A (x − x̄) + B (u − ū)` in the plant's own coordinates, ports, labels and units, `deviation_model()` its pure `LTISystem`; a step or sampled system → `LinearizedStepSystem`, `x_{k+1} = F(x̄, ū) + A_d (x_k − x̄) + B_d (u_k − ū)`, a tick law as `DiscreteLTISystem` (no period of its own: seconds come from a clock, `model % Δ`), its poles in `z`, its frequency tools at `G(e^{jω})` per tick and at `G(e^{jωΔ})` up to `π/Δ` on `model % Δ`, its `plot_pzmap` and `plot_root_locus` with the unit circle, its `step_response` the samples `y_k` at `t_k = k` (`k Δ` on the clock)), the one-channel frequency and time tools (`bode`, `pzmap`, `nyquist`, `margins`, `root_locus`, `step_response`, `step_info`, `transfer_function` (continuous only: a step or sampled system refused), the sensitivity functions `sensitivity(plant, controller, x_bar, …, *, filter=, of=, wrt=)`, the plant read on `bode`'s channel, the controller and the filter SISO) with their `plot_` twins, `structural` (controllability, observability), `linear` (the one-channel matrix math, `minreal`), `equilibria` (`find_equilibrium`, `f = 0` on every state; `find_steady_motion(sys, x_guess, u_guess, zero=, free=)`, a trim: the rates named in `zero` vanish over the states and inputs named in `free`, returning `(x, u)`; a tool only, no method on the blocks), `modal` (`poles(sys, x_bar)`, the eigenvalues of the linear model's `A`, in `z` on a step system; `modal_analysis` with the mode shapes), `lyapunov`, `riccati`, `discretization`. The API reference is the docs site |
| `planning/` | `problems.py`, `step_problems.py` (the step problem, which answers its own equations) and `step_model.py` (the internal evaluator they delegate to), `planner.py` (the `Planner` base every planner subclasses), `results.py`, `policies.py` (a controller block read as its policy `u = π(x, t)`), `evaluator.py` (the problem evaluator, `evaluate`), `evaluation.py` (`evaluation_row`, `evaluate_trajectory`, `least_margins`, the `Evaluation` record), `environment.py` (`RolloutEnvironment`: the problem as step functions for the learners and MPPI), `plotting.py` (a solution's cost-to-go, control-law and trajectory views), `comparison.py`; `dynamic_programming/` (value iteration, policy evaluation, `LQRPlanner`, the lookup policy), `trajectory_optimization/` (collocation, shooting; `compiled.py` the planner's face; `path_integral.py` MPPI; `mpc/`, the receding-horizon block), `search/` (RRT), `spatial/` (scenes, obstacles and the workspace fields; the paths and shapes they read live in `core/geometry/` and import from there, never through `planning.spatial`) |
| `learning/` | policies learned on a problem: `reinforcement_learning/` (from interaction), `imitation/` (from demonstrations) |
| `system_identification/` | a model fitted to recorded trajectories: `fitting.py` (`identify(sys, trajectories, wrt) -> System`), research lane (§6) |
| `optimization/` | `MathematicalProgram`, `LeastSquaresProgram`, `Optimizer` (generic NLP); `decision.py`, the named leaves of a parameter tree read from the decision vector |
| `graphical/` | the figure description and `draw` (`figure.py`), its two renderers (`figure_renderers/`), the records and the show step (`common/`); the plots' builders (signals, phase plane, port map, the control style), diagrams, animation (`animation/`, its four renderers in `animation/renderers/`) and the matplotlib-only figures (the grid and search animations, the live figures) |
| `interfaces/` | lazy facade: `load_urdf` (a URDF file → `SerialManipulator`, the standard library's XML reader), `Sys2Gym` / `SB3Controller` (gymnasium in the `full` extra; stable-baselines3 from `environment-bridge.yml`) |

**Experimental tier** — unproven modules under `experimental/`:

| Module | Role |
| --- | --- |
| `experimental/c_export/` | JAX → C transpiler for controller leaves, with its two demos |

### Dependency law

- Libraries import only `core`, plus `dynamics/abstraction` interfaces —
  never catalog content. (The abstraction modules are the shared mathematical
  bases of the library band: `blocks/` builds LTI wiring on them, `control/`
  computed torque.)
- **Exception:** the `minilink.control` facade re-exports `ModelPredictiveController` and `PlanFollower`
  from `planning/trajectory_optimization/mpc/` (the receding-horizon block wraps a
  trajectory optimization planner, so it lives with it).
- **Exception:** `learning/` builds on `planning/`: the problem, the planner base
  and the solution.
- **Exception:** `system_identification/` imports `optimization`: a fit is a least-squares
  program.
- **Exception:** `learning.imitation` runs an expert in game mode through `simulation.realtime`.
- **Exception:** `learning.reinforcement_learning`, `learning.imitation` and `planning` (the planner base, the
  problem evaluator, the MPC block) may import `control.neural` and `blocks` (a learned
  law is a control block, the critics share its multilayer perceptron, an
  open-loop plan is a `TrajectorySource` block, which the evaluator reads as a held plan,
  and the MPC's plan memory is a `UnitDelay`).
- **Exception:** `control.neural` imports `blocks`
  (`blocks.neural.MLP`, the policy's multilayer perceptron).
- **Exception:** `core/closed_loop.py` imports `blocks.routing` (`Error`, `Sum`,
  `Gain`, `Demux`): `@` and `feedback` build those blocks.
- **Exception:** `analysis/` imports `blocks.TransferFunction`: the transfer
  function and sensitivity tools return one, so `bode` and `margins` apply.
- **Exception:** `planning/trajectory_optimization/mpc/` imports `planning.spatial.overlays`
  (its plots draw the track).
- **Exception:** `graphical/animation` imports `planning.spatial.Scene`, to
  draw a scene as an overlay.
- **Exception:** the LQR planner (`planning/dynamic_programming/lqr.py`) imports
  `control.design` and `control.state`: it solves with the design verb and returns its
  state-feedback law.
- **Exception:** `core/facades/simulation.py` imports `simulation.discrete.step_simulations`
  lazily: a step system's `compute_rollout` and `compute_trajectory` run there.
- **Exception:** `graphical/diagrams/` imports `blocks.routing.Sum`, to draw a summing
  junction.
- A new import across libraries needs an exception here, with its reason.
- Libraries may ship **design verbs for their own blocks**, a model in, block out
  (`control.design.lqr(sys, Q, R) -> StateFeedback`,
  `estimation.design.kalman(sys, Q_n, R_n) -> StateObserver`), and their gains on
  arrays (`lqr_gain(A, B, Q, R) -> K`); the linearization producing the model lives in
  `analysis/`.
- **Exception:** `estimation.design` imports `control.design.place_gain`: the observer
  gains are the dual designs; and `control.design.lqg` imports `estimation.design.kalman`, inside the
  function: an LQR gain on a Kalman estimate.
- **Exception:** `control/` (and `estimation/`) import `analysis`
  (`derivatives.jacobian`, `linearization.design_model`, `riccati`, `structural`): a design on a plant is
  an adapter on its linearization (RULES 4.3), and the Riccati equations are
  analysis-tier math shared with the planners.
- Tools import `core`; they may consume libraries in demos and benchmarks.
- **Exception:** `interfaces/urdf.py` imports `dynamics/abstraction`: a robot file is read as a
  `SerialManipulator`.
- `graphical/` is imported lazily from anywhere; rendering stays optional. The modules
  imported at the top are its plain-data ones, which load no drawing library, by the
  modules that build a figure (a band's `plotting.py`, the analysis plots): the figure
  description (`figure.py`), the records (`common/plot_result.py`,
  `common/animation_result.py`), the labels and styles (`common/labels.py`,
  `control/style.py`, `colormaps.py`), the signal figure (`signals/time_signals.py`) and the
  geometry descriptions a plant or an overlay declares (`animation/primitives.py`,
  `animation/drawables.py`, `animation/visualization.py`, `catalog/shapes.py`,
  `catalog/skins.py`, `phase_plane/phase_plane.py`).
- The `experimental/` tier is imported by nothing.

### Placement algorithm

1. New `System` subclass → shelf by diagram role: wiring → `blocks/`, plant →
   `dynamics/catalog/` (then re-export from domain `__init__` and
   `minilink.catalog` if teaching-facing), control law → `control/`, estimator →
   `estimation/`. Do **not** put plant math under top-level `catalog/` — that
   package is a teaching alias only.
2. New verb → tool: integrate time (`simulation`), characterize (`analysis`),
   find inputs/policies (`planning`), learn them or fit models to data
   (`learning`), solve NLPs (`optimization`), render (`graphical`), talk to another ecosystem
   (`interfaces`).
3. Neither, and unproven → `experimental/` with a TRL tag.

Student-facing taxonomy: wiring from `blocks/`, plants from `minilink.catalog`
(or `dynamics/catalog/…`), controllers from `control/`, analysis verbs from
`analysis/` — everything is a `System`.
`blocks/` holds plant-agnostic wiring primitives; `dynamics/catalog/equations/`
holds canonical textbook ODEs (the double integrator, `VanDerPol`) with
graphics, labels, and bounds for teaching demos; the single integrator is the `Integrator`
block. The one-signal blocks are one channel unless told otherwise (`dim=1` on `Integrator`,
`Gain(2.0)`, `Sum`, `Saturation`, `UnitDelay`); `Saturation` also takes one end stop per
channel (`Saturation([-1, -2], [1, 2])`, its `dim` the bounds' size).

### Continuous-time core; step/hybrid subsidiary

The law is CONSTITUTION §2 (invariants 1, 3, 4). Its mechanics here: the evolution kind is
the type (`isinstance(sys, StepSystem)`), never a flag or a solver option, so `f` is always a
rate; step and sampled systems live on sibling types and separate compile and simulation paths
(`StepSystem` beside `DynamicSystem`), and nothing of theirs enters `DynamicSystem`, flow
`compile()` or `Simulator`.

**The sampled loop is a step diagram on a clock**. `%` means one thing: this
block runs on the computer at period `Δ`. The block's kind (its base class) decides what its
third argument is, never the operator:

| Block | `block % Δ` | Its third argument |
| --- | --- | --- |
| a continuous law (`System` with states) | its Euler difference equation, `z_{k+1} = z_k + Δ·f(z_k, e_k, t_k)` | seconds, `t_k = t0 + kΔ` |
| a static block (`n = 0`) | sampled and held | seconds |
| a tick law (`StepSystem`) | its clock | `k`, its own count of firings, never seconds or `Δ` |
| a sampled-data law (`NativeSampledSystem`, a `DigitalSystem`) | refused: its period is set at construction | seconds |
| a box | each block on the clock | each block's own |

A static block in a *pure* step diagram (no clock anywhere) receives `t = k`. The systems on a
clock share the base `SampledSystem`, never built directly; the type says what the clock made of
the source. `block % Δ` is a `DigitalSystem`, a law: never integrated inside its period (no
substeps, no dense points, never adaptive). `discretize(sys, Δ, solver=, substeps=)` is the
textbook verb, a `DiscretizedSystem`: a discrete-time model of physics for the discrete tools
(the step problem, value iteration, the RL environment, z-domain analysis), refinable
(`with_steps`), never needed to close a loop: a loop built on one is a
loop of step systems, which has only its ticks. On a step diagram (a box
of tick laws and static blocks, the MPC box among them) `box % dt` clocks each block with
its own face kept, a static block reading seconds and a tick law its count, and returns a
`SampledDiagramSystem` of the same wiring and kind (`diagram_on_clock`); a box holding a clocked
block is clocked once, block by block. The operators `>>`, `+`
and `@` compose step systems with the meaning they have on continuous ones, on the same assembly
code; the operands decide the algebra (`core/assembly.py`, `algebra_of`): a clocked operand
makes a `SampledDiagramSystem`, a tick law a `StepDiagramSystem`, continuous and static operands
a `DiagramSystem`; a static block joins any of them; a continuous operand with states beside a
step one is refused, naming `%`, except `sampled @ continuous`, the one place the two worlds
meet: the continuous plant joins the sampled diagram as it is (`plant` role), the one
continuous block a sampled diagram holds, a diagram wired by hand included, and the compiled
plan integrates it inside every base period. Its integration step is the continuous
simulator's, one rule (`automatic_step_of`, §5 "Automatic grid"): RK4 at
`Δt = AUTO_DT_SCALE·τ_min` from the plant's physics, `substeps = ⌈Δ / Δt⌉`;
`dt=` at the simulation verbs (`loop.compute_trajectory(tf, dt=0.01)`, `loop.compute_rollout(N,
dt=0.01)`) and `substeps=` at the compiles (`loop.compile(substeps=20)`,
`problem.compile(mpc % Δ, substeps=20)`) choose another, `solver=` beside them (`"rk4"`,
`"euler"`). More than `UNROLLED_SUBSTEPS` substeps run in one rolled
`lax.scan` under JAX. A sampled diagram holds at most one continuous system, found by its type,
never by id: two are refused ("compose them into one continuous system first"). The refusals
of the grammar, each naming the fix: a clocked plant under a continuous law
(`pid @ (plant % Δ)`: write `(pid % Δ) @ plant`), a tick law meeting a continuous plant with no
clock (`UnitDelay() @ plant`). Composition stays simple: `>>` into a closed loop is always
legal, it feeds the loop's reference, and `@` binds before `>>`, so `filt >> ctl @ plant` is
the filter feeding the loop from outside; a filter on the measurement is `((filt % Δ) >> (ctl %
Δ)) @ plant` with the parentheses, or `closed_loop(ctl, plant, filter=filt)`.
A
`SampledDiagramSystem`'s base period `Δ` is the greatest common divisor of its clocked blocks'
periods (on a nanosecond grid); a block of divisor `d > 1` fires on `k mod d = 0`, its held
outputs state slots after the blocks' states (`hold_index`, labelled `controller:u (memory)`:
the memory of the last firing, one period behind the signal a trajectory records at the same tick),
their start `hold_x0` a leaf of the evaluator's tree (`J.params["hold_x0"]`, differentiable
like every `x0`; a layout change under a start that is not zero is refused); its compiled plan
(`build_step_execution_plan`, nested boxes inlined into one flat schedule) forms
`t_k = t0 + k·Δ` once per tick and hands it to every block whose equations are in seconds
(a static block, a `SampledSystem`'s seconds face), `k // d` to a tick law on a clock, `k` to a
bare tick law; the firing is a `lax.cond` on the tick on JAX, a branch on NumPy, never a
`where`. A bare tick law reads the base count of the loop it runs in, so a tick law designed
for a rate names it (`filt % 0.01`); one inside a nested box clocked slower than the loop's base
is refused at compile, since it would tick faster there than in its box alone. The loop's plant
(the one continuous system, at any depth) is what the dense simulation keeps the substeps of; the dense simulation and the substeps exist exactly
when the loop has one. Signals propagate within the tick: a delay is a
block. A simulation records signals from its own signal pass, by the one `record=` rule of every
diagram's simulation (below, `DiagramSystem`): `compute_trajectory(record=…)` keeps each tick's value
held over its period (the end sample the last tick's) in the trajectory's `signals`,
`compute_rollout(record=)` the same at the ticks; by default the plant's input `"plant:u"`, so
`traj.of("plant")`, the plots, the animation and the MPC overlays compute nothing again; the
planning evaluator's simulation takes its signals from the same pass (`rollout(running_cost=, record=)`).

The reusable bases are `dynamics/abstraction`: `StateSpaceSystem` builds its matrices
through methods `A(t, params)`, `B(t, params)`, `C(t, params)`, `D(t, params)`
(`dx = A @ x + B @ u`), as `MechanicalSystem` builds `H(q, params)`; `LTISystem` is the
constant-matrix convenience built from arrays, pure `dx = A @ x + B @ u` about the origin
(`DiscreteLTISystem` its difference equation); `LinearizedSystem` is what `linearize`
returns, the affine model `dx = f(x̄, ū) + A (x − x̄) + B (u − ū)`,
`y = h(x̄, ū) + C (x − x̄) + D (u − ū)` in the plant's own coordinates, ports, labels and
units, its `params` the Jacobians and the point (`x_bar`, `u_bar`, `y_bar`, and the drift
`dx_bar = f(x̄, ū)`, zero at an equilibrium), its nominal state `x̄` and input `ū`, so
`lqr(lin, Q, R) @ lin` regulates to `x̄`; `lin.deviation_model()` is the pure `LTISystem` in
`Δx`, `Δu`, `Δy` (labels with a Δ). `LinearizedStepSystem` is its twin on a step or sampled
system (`x_next_bar = F(x̄, ū)`), its deviation model a `DiscreteLTISystem`. The analysis
verbs read only `A, B, C, D` and warn on a linearization off an equilibrium; a design verb
reads the point from the linearization's `params` (the origin of an `LTISystem`), and a point
given with a linear model linearizes it there. The matrices are methods, `lin.A()`;
a method passed where its matrix goes is refused with the call to write; `Manipulator` (`MechanicalSystem` plus the
task ports `p`, `pdot`; `forward_kinematics`, `J`, `inverse_kinematics`) is the base of the
serial arms, read straight by the robotic laws (`ctl @ plant` on `y = [q; dq]`).
`SerialManipulator` is the general one: a `SerialChain`, the constant poses
`T(q) = T₀ A(q₁) T₁ ⋯ A(qₙ) Tₙ` between joints that turn about or slide along their frame's `z`,
stored as positions and roll-pitch-yaw angles (`params["chain"]`, valid at any value), and the
mass, center of mass and inertia of each link in its link frame. A robot format is a function
into it (`dh_chain`, `dh_manipulator`, `load_urdf`), never a second path in the dynamics. Mixed
inputs are named ports with concrete allocation hooks, never inheritance branches. The
vehicle ladder (from the point to the 3-D car on its suspension, dual-backend) is in the
catalog; its research rungs and
the named car profiles live with their scenarios in the car trajectory-optimization
project, outside this repository.

## 4. Core Object Contracts

### `System`

- **Math:** `h(x,u,t,params)` on the model and port `compute` functions; continuous
  evolution `f(x,u,t,params)` is on :class:`DynamicSystem` only (and stacked on
  :class:`DiagramSystem`). **Default output:** on :class:`DynamicSystem` and
  :class:`StepSystem`, `h` returns the full state `y = x` when the `y` port has
  the state dimension (`p == n`) and zeros otherwise, so a
  plant declared with `output_dim=n` composes with `controller @ plant` without
  overriding `h`.
- **Dims:** `n` defaults to 0 (static IO shell); `m` from input ports; `p` from primary output
  `"y"` only (aux `"x"` does not change `p`; no `"y"` ⇒ `p==0`).
- **Shape:** Inheritance for core system types (`System`, `DynamicSystem`,
  `StepSystem`); composition for diagrams and optional behaviors.
- **Nominal and start, two quantities with one owner each:** `state.nominal_value` is
  the nominal state x̄ and the input ports' `nominal_value` the nominal inputs ū, the
  operating point every analysis and design verb reads when `x_bar` / `u_bar` are
  omitted (`analysis.derivatives.operating_point`); `x0` is the start of a simulation
  and nothing else. A signal's `nominal_value` is a property: an assignment is checked
  against its `dim` and kept as its own flat float copy. Both default to zeros; a diagram derives both from its blocks. Where
  the point lives: on a system, the nominal value of its signals; in a block whose law
  reads it (`OutputReference`, `StateObserver`), its `params`; in a tool, the
  `x_bar` / `u_bar` arguments, defaulting to the nominal (the target of
  `QuadraticCost.from_system` included); on a linearization, its `params` `x_bar`, `u_bar`,
  `y_bar` (read as `lin.x_bar`), where its deviations are measured from; an `LTISystem`
  sits at the origin. The input ports' nominal values, stacked, are `sys.u_nominal`
  (read-only).
- **Ports:** explicit, ID-first; infer `dim` from metadata or default 1. Extract
  slices with `ports(u, "r", "y")`.
- **Constructor shortcuts:** `System(state_dim=0, *, input_dim=, output_dim=, expose_state=,
  y_dependencies=)`, the same on `DynamicSystem(state_dim, ...)` and
  `StepSystem(state_dim, ...)`, create the standard ports `u`/`y`/`x`. Words in the
  constructor, textbook symbols as attributes: `state_dim`, `input_dim`, `output_dim` build
  the block, `n`, `m`, `p` read its dimensions (`m` and `p` totals over the ports). A static
  `System` given an input feeds it through by definition: its `y_dependencies` default to
  `("u",)` (`()` on `DynamicSystem` and `StepSystem`, which declare their feedthrough).
- **StepSystem (discrete leaf):** same port shortcut as `DynamicSystem`; evolution is
  `step(x, u, k, params)` → `x_new`. Facades: `compute_rollout` (a `Trajectory` of the
  ticks, kept on `self.traj` like every trajectory) / `plot_rollout`.
  A flow `DiagramSystem` refuses it at `add_subsystem` (a `StepDiagramSystem`
  likewise refuses a `DynamicSystem` with states); it meets a continuous plant
  only on a clock, in a sampled loop: `block % dt @ plant`.
- **Realtime (live sessions):** `RealtimeSimulator` (`simulation/realtime/simulator.py`), behind
  `sys.game()`, runs a system on the wall clock: a continuous one, a sampled loop or a step diagram.
  The session is one loop for all: at each frame it polls a `RealtimeInput` (`u`, `should_stop`; the
  nominal `u` when none), draws through the `Animator`, publishes `(t, x, u, outputs)` to an optional
  `RealtimeOutput` (a `LiveSignalPlotOutput` beside it when `plot=True` or `plot=(signals)`, drawn by
  `plot_renderer`; `game` draws it with Plotly when Plotly is installed, else with matplotlib), and
  advances the state with `u` held. Frames follow absolute instants: a late simulation catches up, a lag over
  `MAX_LAG_FRAMES` frames is dropped. Sample `k` of the returned `Trajectory` is the state at `t_k`
  and the input applied from it, as in `compute_rollout`; the end sample repeats the last input.
  `game()` caches it on `self.traj`. What a frame computes belongs to the system's kind
  (`steppers.py`):
  - `ContinuousStepper`: `f` integrated over `frame_dt` in steps of `sim_dt`, sized to the machine
    at `run` unless given (a simulation with no view, `renderer=None`, keeps the finest automatic step and
    is deterministic). `sync="realtime"` advances by the measured wall time instead of `frame_dt`.
  - `ClockedStepper`: a whole number of ticks per frame, one unless `frame_dt=` is given, the period
    a sampled loop's own or `period=` on a step diagram. The first tick's signals are evaluated once,
    for the view, the output and the step, so a solve in the loop runs once per tick. The view draws
    the loop's continuous plant at the input the loop holds on it, and the blocks named by `blocks=`.
    The tick runs on NumPy, the plant's advance over the period compiled when JAX traces it; the
    whole diagram is swept at its base clock.

  `PygameInput` maps held keys or a connected gamepad (`joystick_axes`, 3-D `camera_axes` orbit) to
  the input ports' bounds, from and back to their nominal values, or slews a setpoint, staying
  windowless when a controller is connected.
- **Path integral control:** `MPPIPlanner(problem, *, dt, n_rollouts, temperature, noise,
  alpha, n_iterations, solver, seed)` (`planning/trajectory_optimization/path_integral.py`,
  JAX) plans a held input sequence `U` on a grid of `dt`: each pass samples `V^k = U + ε^k`,
  rolls each out on `RolloutEnvironment(reward="stage")`'s `step(x, u, t, key, params=None, *, t_origin=None)` (the one owner of the stage cost, the exit cost
  and the terminal cost), weighs the samples by `exp(−(S^k − S_min) / λ)` and moves `U` by the
  weighted noise. Its compiled face (`n_z = N m + 1`, `shift` holding the last input,
  `command` the held input, `predicts = False`) is the trajectory face, so
  `ModelPredictiveController(MPPIPlanner(...))` runs in every form; its tree is the problem's
  leaves (`cost`, `discount_rate`, `X`'s numbers among them), `temperature`, `noise`,
  `alpha` under `params["method"]`, `seed` under `params["seed"]` with the tick folded in.
  `pv.samples(params, z0, n_shown)` redraws a solve's own samples on that key (one `passes`
  owns the sampling for both), so after a simulation `mpc_sampled_futures(run, mpc, loop=)` rebuilds
  every tick's fan from the solve inputs read back through the loop
  (`StepDiagramEvaluator.block_input`: the block's ancestors alone, the solve not run);
  `mpc_animation_overlays(..., samples=n)` draws them and `plot_sampled_futures` gives the
  static figure. Each face reads its plan as a trajectory (`planned_trajectory`), and the MPC's
  verbose line appends a planner's own account (MPPI's `S_min`, `effective_rollouts` of `K`).
- **MPC on the planner's face:** `ModelPredictiveController(planner, *, inputs=None,
  delay=False, warm_start=True, backend=None, verbose=False)` closes a planner's compiled face
  `pv = planner.compile()` on the loop, one solve per tick, `(mpc % dt) @ plant`. Every
  MPC is one architecture, a box of pure blocks (the class itself, a
  `SampledDiagramSystem`; `mpc % dt` clocks its blocks): `PlanSolver` under the id `solve`
  (static, `(y, z_prev) → z*_k = pv.solve(P_k, z0)`), `PlanCommand` under `command`
  (`z → u_k = pv.command(z, x, t_k)`, `x` unread by an open-loop plan, and `x_ref`, `u_ref` from `pv.prediction` when the plan
  carries states) and `PlanMemory` under `memory` (a `UnitDelay` holding the last plan, from
  the default guess); the loop computes each signal once per tick, so a tick solves once. The
  two switches are independent: `warm_start=True` starts each solve from the last plan shifted
  to the tick, its first state knot at the measurement (`pv.shift(z_prev, t_k, x0=x̂_k)`,
  the default guess at `P_k` while there is no plan yet), `False` from the default guess at
  every tick; `delay=True` adds a visible `UnitDelay` under `delay` between the solve and the
  command, so tick `k` applies the plan solved at `k − 1` (one period of computation delay, as
  on a real computer), `False` applies it at once (the textbook MPC). A failed solve (a
  non-finite cost or plan) keeps the last plan. `P_k` is the planner's tree (the solve block's
  `params`: the one tuning path is `controller.solve.cost.R`,
  `J.params["controller"]["solve"]["cost"]["R"]`) with each leaf named in `inputs` read from
  its port (default `{"x0": "y"}`) and `t0` the tick's time. Delay compensation is
  the user's predictor block on the port that binds `x0`, on the face verb
  `pv.predict_start(x, u, t, Δ, params)` (the planner's model, the command held). The face's
  default guess `pv.initial(params)` traces: under a trace it follows the traced `x0`
  and `t0` (the guess is affine in its start), so a traced loop's first plan equals the
  host's. `verbose=True` prints one line per solve on a host simulation (the tick's time, success,
  iterations, `J`, wall time). Ports out: `u`, `z` (the plan solved at this tick) and
  `x_ref`, `u_ref` when the plan carries states. `PlanFollower(planner)` applies a received
  plan, `u = pv.command(z, x, t)`: the dual rate is `(mpc % slow) >> (PlanFollower(planner) %
  fast)`, the plan read at the slow tick itself; the one-period-late plan is the user's
  `UnitDelay(dim=n_z)` between them. A native fixed-iteration planner (single shooting,
  `method="adam"`, `n_iterations=K`) makes the tick traceable: `problem.compile(mpc % Δ)` is
  one scan on JAX, `vmap`s over starts and differentiates in the plan's weights. Post-simulation
  horizons and animation overlays: `planning/trajectory_optimization/mpc/viz.py`
  (`mpc_plans_from_rollout`, `mpc_animation_overlays`, the plan read from the trajectory's `z` or
  from the memory's state). A sampled-data law written in seconds whose equation needs its
  period is a `NativeSampledSystem(state_dim, sample_period=Δ)`: its period set at construction, `%`
  on it refused; `output_dim=` gives it the output `y = h(x, u, t)`, its own `h` in seconds (a
  law that writes none is refused: the inherited `h` reads its first output port). Out of the MPC's contract: a shrinking horizon (`N` is structural) and
  event-triggered replanning.
- **Observer:** a block that reads the plant's `u` and `y` and gives the estimate on `x`
  (`StateObserver`; the ports define the role, and an estimator's state may be larger
  than its estimate). Under the id `observer`, top level or inside the controller box, `roles()`
  finds it. A block that reads a measurement and gives the state back with no `u` and no
  `y` is refused as a controller by `@`, `closed_loop`, `%` and `plot_control_law`
  (`core.roles.require_command`): pass it with its gain as
  `closed_loop(gain, plant, observer=obs)`, put the two in a controller box, or design
  the pair with `lqg`. The designs read the plant's command port for `B` (every other
  input held at its nominal; `LQRPlanner` too) and, for an observer, its `y` for `C`: a
  plant without `y` is refused, and another output is designed on
  `linearize(plant, x_bar, of=...)`.
- **Visualization contract:** keyed `get_kinematic_geometry`, `tf`,
  `get_dynamic_geometry` are part of the core `System` contract in
  `core/system.py` (graphical primitives imported lazily). Camera hints
  (`camera_target`, `camera_scale`, `camera_follow_frame`, …) are resolved by
  the animator via `resolve_camera_from_hints`; custom views use
  `animate(camera=…)`.
  **`tf` returns only computed frames** (body, joints, axles, …); **`"world"` is
  implicit** — the animator injects identity so world-fixed geometry can key to
  `"world"` without every plant returning `"world": I`. In **diagrams**, `"world"`
  stays unprefixed (one shared root); articulated frames are namespaced
  (``vehicle:body``). A diagram's `get_kinematic_geometry` is its subsystems'
  kinematic geometry and its `get_dynamic_geometry` their per-frame geometry, each
  keyed under the subsystem's id. Controllers may own their own visualization frames the
  same way (e.g. optional `TaskImpedance` `task_force` → `controller:task_force`); the
  arrow shows the pre-gravity task wrench `f_task`, not `Jᵀ f_task` or `g(q)`.
  How each renderer plays and saves the frames: §7, "Animations".
- **Facades:** user shortcuts only (lazy simulation/graphics); split across
  `core/facades/` by what they do, one mixin per category and system kind:
  `simulation.py` (`SystemSimulation`: `compile`, static `compute_trajectory` (the nominal
  input, or `u=`), `compute_cost`; `DynamicSimulation`: the continuous one and `compute_rollout_batch`;
  `StepSimulation`: its `compute_trajectory` and `compute_rollout`), `analysis.py` (`SystemAnalysis`:
  `jacobian`; `LinearAnalysis`: `linearize` (in `s` or in `z`) and `transfer_function`
  (continuous: a step or sampled system is refused, "design on the continuous plant, then
  `% dt`");
  `DynamicAnalysis`: `discretize`, `find_equilibrium`; `StepAnalysis`: `jacobian` with `k`;
  both inherit `LinearAnalysis`), `plotting.py`
  (`SystemPlotting`: `plot_trajectory`, `plot_cost`, the maps, `plot_diagram`;
  `DynamicPlotting`: `plot_phase_plane`; `StepPlotting`: `plot_rollout`; both inherit
  `LinearPlotting`: `plot_bode`, `plot_pzmap`, `plot_root_locus`, `plot_nyquist`, `plot_step_response`,
  one channel's plots in `s` or in `z`) and
  `animation.py` (`SystemAnimation`: `render`, `animate`; `LiveAnimation`: `game`, on a
  `DynamicSystem` and a `StepDiagramSystem`; `DynamicAnimation`: `animate_modal`). `System`, `DynamicSystem` and `StepSystem` list
  their kind's mixins as bases. The
  analysis shortcuts are written out, so every
  editor shows their parameters, and `tests/unittest/test_system_shortcuts.py` pins each
  to its band function (parameters, defaults, forwarding, docstring target). Every facade is a two-line delegation to the tool's module and
  stores no run state on the system (RULES 2.4): `jacobian` compiles its
  evaluator per call, about a millisecond on the eager JAX path, and a loop
  holds a compiled evaluator and takes its `jacobian` as the function instead. The exception
  is `self.traj`, a convenience cache of the latest facade rollout; library
  code never reads it as an input. **MRO**
  picks `compute_trajectory` implementation; no
  façade-layer `isinstance` routers.

### Native-array equation rule

Applies to every method CONSTITUTION §2 names ('One signature'), and also to port
computes, transcriptions and the `MathematicalProgram` `J`/`h`/`g`.
Native in, native out; no `np.asarray` / `float()` inside equation paths. Convert at
boundaries (evaluators, solvers, plotting, `Trajectory`, I/O). Every core object reads its
`params`; the written exceptions are listed below.

### Parameters

One model for every object, in seven rules:

1. **Every object has `params`**, one dict of its numbers, `{}` when it has none (the one
   `None` is `MathematicalProgram.params`, a `J(z)` signature on a record); its mathematics
   reads that dict when a call passes `params=None` (never `params or self.params`).
2. **A composite holds its parts' own dicts at the parts' keys**, beside its own numbers, so
   every number has one home and a write anywhere lands in it: `loop.params["plant"] is
   plant.params`, `problem.params["X"] is problem.X.params`. Keys are diagram ids, cost term
   ids, problem roles, a scaled cost's `"cost"`, an intersection's, a union's or a scene's
   members by class name, a repeat numbered (`"BallSet"`, `"BallSet_2"`), so a recorded tree still
   names a member after a reorder. A composite value (an intersection, a field set, a field cost, a union, an
   inflated shape, a track, a scene, a state field, a scaled cost) holds its parts' trees by
   reference (`held_params`); a wrapper is what it wraps (`delegated_params`: an input box its
   box, a uniform law its box, a margin field its set, a sampled view its source); a diagram
   and a sum, with no numbers of their own, assemble the view from their parts at each read.
   A subsystem is added to a diagram once, a cost to a sum once.
   A part two holders of a tree hold (a car that is the plant and a limit's system; a track a
   law and a cost both read) is one dict at every path, in the live objects and in every
   tool's tree (`ParamTree`, `core/params.py`): every path to a number is that number. An
   edit, a law, an MPC port or `wrt` at `plant.k` or at `U.field.k` acts on the one number
   (`bounds` name it as `wrt` does; a law at `U.field.k` is the plant's law, read at the
   design point and drawn by the RL episode), and naming it twice in one list, or naming a
   whole part, is refused (`require_named_once`); `jax.grad` gives the number's derivative,
   read the same at every path, and JAX names it by its first path. Sharing is by dict, never by array: an array two dicts hold is two numbers. A part
   that should differ is a copy: `OutputField(copy.deepcopy(car), …)`. How every tree keeps
   a shared part one dict is `ParamTree`'s docstring.
3. **Structure is the constructor's**: sizes, ports, a method, a clock, a part's key, a
   leaf's name, which spread a Gaussian takes (`std` or `cov`), which bounds a field set has,
   which part a holder holds.
   A value is written by item, `plant.params["m"] = 2.0`; a named attribute is a view of its
   leaf (`box.upper`, `law.mean`, `cost.Q`, `problem.discount_rate`), never a second home.
   Assigning a leaf's `params` declares it anew inside the dict it already holds, its
   nested dicts too, so a composite holding that dict, and a part another object also
   holds, stay current (`own_params`). An assignment declares numbers, never structure:
   given another object's dict, it copies the numbers and the two objects stay apart
   (`b.params = {"spring": a.params["spring"]}`). Two objects share a part when both are
   built on it (`SpringCart(spring)` twice) or when its dict is written by item
   (`b.params["spring"] = a.params["spring"]`). Derived quantities (`dim`,
   `cov`, a uniform law's and a particle law's `mean`) are computed, never stored.
4. **A `params` argument is `None` or the whole tree**, the same shape as `.params`: on an
   equation method (`f h tf g margin value sdf sample step`, which read it as given, no
   merge, no check) and on every tool verb (`Simulator.solve`, `ev.f/step/rollout/
   rollout_batch`, `J(p)`, `J.trajectory/evaluate/program`, `planner.solve`, `pv.solve/
   solution/initial`, `Optimizer.solve`). Nothing merges anywhere. **A tree of several trials**
   is that tree with one more leading dimension on some leaves, one value per trial: there is
   one trial axis, every such leaf of the same length, read member by member (nothing is
   broadcast or crossed; all combinations are a grid the caller builds and flattens), the
   other leaves shared. `ev.rollout_batch`, `J(p)`, `J.evaluate` and `J.program` take such a
   tree, and `problem.realize` and `J.realize` return one; every other verb takes one trial
   and refuses a leaf of another shape. A one-off
   tree is the tool's own, edited: a tool's `params` is a copy (`p = sim.params;
   p["m"] = 2.0; sim.solve(params=p)`), a planner's on every problem too
   (`p = planner.params; p["plant"]["m"] = 2.0; planner.solve(params=p)`), read from its
   problem at each access. `planner.solve()` reads the live problem, so an edit meant for
   every later solve is written on the problem (`problem.params["plant"]["m"] = 2.0`). On a
   problem with a law on the plant, the planner's tree holds the plant at the law's mean
   wherever the plant is held (a random plant's seeds its own). A copy of an object at
   other numbers is Python's own, `copy.deepcopy(plant)` then the edit; there is no copying
   verb.
5. **A tree that crosses a boundary is checked** against the structure it enters (`checked`,
   `require_complete` in `core/params.py`): a tool's `params=`, a composite's assignment. An
   unknown key, a missing one, a subtree for a leaf or a leaf of another shape raises, naming
   the known entries; a distribution standing where a number goes is not shape-checked. A
   part the structure holds at two paths is given as one dict: given as two (a tree read back
   from a file, a plain dict a JAX transform flattened), it is refused, so a tree comes from
   the tool's own, edited, and a JAX transform takes the tool's `ParamTree`. A composite's
   assignment (a diagram's, a sum's, a problem's, a composite value's) checks it before any
   write, and a compiled evaluator's verbs against the paths its compiled tree holds once. The
   bare item write on a leaf (`plant.params["mass"] = 2.0`) is a dict write, unchecked.
6. **A tool snapshots at build**: `tool.params` is what `params=None` runs on (the compiled
   evaluators, the `Simulator`, the problem evaluator, the planner's compiled face, the
   `Optimizer`), and reading it gives a copy, so an edit of it never changes the tool (whose
   frozen form compiled the snapshot as constants); nothing reads the objects or compares
   trees per call. A convenience call (`compute_trajectory`, `problem.compile`,
   `planner.solve`) builds each time, so it sees every edit, and keeps nothing but its last
   answer: Minilink keeps no cache. A held
   tool is the fast route for repeated calls: its pure functions (`pv.solve`, `shift`,
   `command`, `prediction`) compile once, at the build or the first call, and never for new
   numbers, which are their arguments (`tests/unittest/test_no_recompile.py`); a NumPy program
   has no compile, and a face on it binds new numbers to its one program. `pv.solution` is the
   face's host-side read-back, on the face's numbers: it builds what it reads back (the plant's
   rates) each call. A planner's `solve(params=)` rebuilds at the tree (`planner_at`): a
   method number the tree changes is given, one it leaves at the planner's value is derived
   again on the new problem (a new discount rate re-derives the factor).
7. **A problem's uncertain numbers are `Distribution`s in `problem.distributions`**, a sparse
   tree of the same shape (`distributions={"plant": {"m": Uniform([0.9], [1.1])}}`, the
   start's law `x0=law`); `problem.params` holds numbers only, and a law written into it is
   refused. `realize(key, n_trials)` turns the laws into numbers with a trial axis, one tree
   (rule 4).

Every number that is not structure is a leaf: a field's numbers are leaves of the set's and
the cost's tree (`{"field": …}`, a shaping's under `"shaping"`), a shape's and a path's of the
scene's and the track's, an LTI block's matrices of its own (`{"A", "B", "C", "D"}`), a lookup
policy's table and levels, a replayed signal's times and values, a model-based law's model
under `"model"`. A number stays out only for a written structural reason: a size, a count, a
choice of method, a boolean switch, a clock's period (it decides the plan), a summing
junction's signs, the action box of a neural policy (the plant's input bounds), the drawn
geometry of a skin (link lengths drawn, wheel tracks), an LTI model's operating point (it
never enters `f`). `tests/unittest/test_contract.py` walks every public system, cost, set and
law on both backends (`params=None` its defaults, the same values twice, the JAX numbers the
NumPy ones, a finite gradient through a float leaf); `tests/unittest/test_params_model.py`
pins the seven rules. The leaves are numbers and numeric arrays, an integer leaf (a seed)
never in `wrt`; every function is deterministic given its parameters, the seed among them.
A car is assembled from parts the same way: a tire given to a car (`tire=`) owns its numbers
(`mu`, the stiffnesses, its slip floor, its shape), and the car holds each wheel's tire's dict at
`params["tire"][wheel]` (`car.params["tire"]["f"] is car.tire["f"].params`), beside its own
numbers (a bicycle built without `tire=` keeps the default tire's `Ca`, `Ck`, `mu` and
`v_min_epsilon` among its own), and its terrain's dict at `"terrain"`, whose friction factor (1 on the reference
surface) multiplies every tire's `mu`; the car declares them with `param_parts()`, so a
whole-tree assignment is routed to the parts. The 3-D car also holds each corner's
spring-damper at `params["suspension"][wheel]`; a `TerrainBlock` holds its terrain's dict
at `"terrain"`.
The car models form a ladder (`dynamics/catalog/vehicles/`):
  - **The ladder appends.** Each rung keeps the states of the rung below it, in order, and
    adds its own after them: `x, y, psi`, then `vx, vy, yaw_rate`, then `w_rear, delta`, then
    `P`; the 3-D car adds `z, phi, theta, vz, p, q`, and the wheel rolling angles of
    `wheel_angles=True` come last. A law written for a rung reads the first states of every
    rung above it.
  - **A tire is a map from slip to force:** `tire.slip(vx, vy, w, R, params) -> (kappa,
    alpha)` and `tire.forces(kappa, alpha, Fz, friction, params) -> (Fx, Fy)`
    (`LinearSaturation`, the bicycles' default, `LinearTire`, `BrushTire`,
    `MagicFormulaTire`). The normal load `Fz` is an argument, never computed in the law.
  - **A terrain is three fields over the plane:** `height(x, y, t, params)`,
    `gradient(x, y, t, params)` and `friction(x, y, t, params)`. Every car holds one, flat by
    default; `TerrainBlock` gives the same fields as a static block.
  - **One input layout.** Every car takes one stacked `u`; `named_ports=True` gives the named
    ports.
  - **One state output.** Every bicycle gives its state on `y` and on `x` (the port a state
    feedback reads), both labeled as the state, so `lqr(...) @ car` wires on each rung. Every
    dynamic rung (`DynamicBicycle`, `BicycleDynRate`, `DrivetrainBicycle`) adds `speed`, `slip`,
    `grip`, `imu` and `ltr`, the rigid car's load transfer ratios `LTR_x`, `LTR_y` from its
    specific force, each coded in the rung's own class from its own equations; the drivetrain
    bicycle adds `power`. Where the wheel rate and the steer are states, a port reads the
    state alone and a limit on it is a state set (`OutputField(car, "ltr", "LTR_y").as_set(
    lower=-0.8, upper=0.8)`); on `DynamicBicycle`, where they are inputs, the ports read `u`
    and a limit is an input set (`as_input_set`). The planar equations keep the static axle
    loads: `h_cg` and `track`, in `params`, enter `ltr` and the look only, and `tf` places the
    body frame at the centre of gravity, `h_cg` above the ground, where every car look
    expects it.
    `KinematicBicycle` gives `y` and `x` alone: it carries no mass, tire or force, and a model
    that reads limits from the turn it holds (the forces it demands, its grip, its load
    transfer) is a class of its own beside it, not a port added to it. A model that differs by its numbers is a preset class with no equations
    (`UdeSRacecar`, `UdeSRacecarDyn`, `FormulaCar3D`, `OffRoadCar3D`); one that differs by its
    look is a skin.
- **One keyword per kind of choice.** `backend=` is the array module (`"numpy"`,
  `"jax"`, or `"auto"` where a tool can fall back) on every tool and facade that compiles;
  `solver=` is the time integration; `method=` is the verb's own numerical method (the
  optimizer's algorithm on `Optimizer` and on every planner that optimizes, value
  iteration's `method="loop"`, RRT's `nearest_method=`); the optimizer's solver adapter,
  which a method binds, is `Optimizer.adapter`; `renderer=` is the drawing library on every
  drawing verb (`plot_renderer=` on `game` and the realtime simulator).
- **One word for a trajectory's origin:** `t0`, on every runner (`compute_trajectory`,
  `Simulator`, the evaluator's `rollout`, the realtime
  simulator, the gym bridge). A trajectory's first sample is its `t0` property.
- **Two words for two times.** `dt` is the step of a computation and names it at every
  call (`discretize(sys, dt)`, `sys % dt`, `problem.discretize(dt)`, the evaluator's `step(…, dt=)`);
  `sample_period` is the clock a block holds and names it on every such block (the sampled
  system, the noise sources). `discretize(plant, dt, substeps=4)` shows the
  two: the period above, the integration step `dt / 4` underneath. A noise block's period is
  never a `dt`: its physics does not change with the tool's step.
- **Diagram params are nested by subsystem id**: `{"plant": {…}, "controller": {…}}`,
  each the subsystem's own dict (rule 2); nested diagrams nest recursively. A tree passed to `f`
  / `outputs` / `step`, or assigned to `diagram.params`, names every subsystem and every key.
- Compile: a diagram's compile copies every subsystem's params into the plan, as a leaf's does,
  in one deep copy of the whole tree, so a part two blocks hold stays one dict.
  The evaluator's `params` is that snapshot; `params=None` reads it (rule 6). On JAX the dict is a pytree argument
  (numeric leaves required): values vary without retracing, and
  `evaluator.jacobian("f", "params")` / `jax.grad` differentiate dynamics
  w.r.t. parameters (`tutorials/core/02_parameters.ipynb`).
  `evaluator.jacobian(of, wrt, x, u, t, params)` returns the array at the point on every
  evaluator (`t` the tick `k` on a step evaluator; `jax.jacfwd` eagerly on JAX, central
  differences on NumPy), as `sys.jacobian` does: a derivative is a matrix at a point, and its
  function form is the method itself, `partial(ev.jacobian, "f", "x")`; the evaluator keeps
  each built derivative by `(of, wrt)`, machinery keyed on structure (rule 6); the
  callable is jit-compatible for blocks written with `array_module` all the
  way through, and diagrams address internal wires as `"block:port"`, as
  output or as an additive perturbation.
- **A problem's parameters are its parts' trees by role**: `problem.params` is `{"plant",
  "cost", "X", "U", "X0", "Xf", "x0", "t0", "discount_rate"}` (`X0` and `Xf` when the problem
  has them), each part's entry the part's
  own dict (the start's singleton `X0` is not an entry: its point is `x0`, one home), its own
  numbers `x0`, `t0` and `discount_rate` held in the tree (the attributes are views of them).
  Assigning the complete tree routes each entry to its part (a singleton `X0` moves with
  `x0`; a set's entry is written into the set, its one home). Library costs hold their
  parameters on the System pattern (`QuadraticCost.params` is `Q`, `R`, `S`, `x_bar`,
  `u_bar`, its attributes views; `QuadraticCost(Q, R)` takes `S`, `x_bar`, `u_bar` zero,
  sized by `Q` and `R`); a `SumCost` keys its terms by id like a diagram (the class
  name verbatim, `QuadraticCost2` for a repeat, a scaled term the id of the cost it scales).
  Anonymous `+` and `sum()` flatten into one level of terms; `SumCost.of(**named)` and a cost
  with an `id` stay nested. A sum holds each cost object once (`q + 10 * q` is refused;
  write `11 * q`, or add a copy). A `ScaledCost`'s params are `{"weight": w, "cost": {...}}`,
  the weight held there. `FieldCost`'s params are its weight and its field's tree. Planners
  read each part's own parameters; a random plant's nominal draw is
  `nominal_plant_params(problem)`.
  A new start is a number of the tree like a mass: offline, `planner.solve(params=p)` with
  the new `p["x0"]`; in real time, the compiled face `pv.solve(p, z0)` (§6).

### `DiagramSystem`

Subclasses :class:`~minilink.core.system.DynamicSystem` (diagrams are continuous
evolution systems with a compile fast path). Composes subsystems by named ports;
flattens state; compiled `ExecutionPlan` is the main execution path (reference
recursive path must stay equivalent).
Wiring, port gather and params nesting live on `WiredDiagramMixin` in `wiring.py`;
the port-dependency graph is `topology.py`: `check_algebraic_loops` (raises on a loop,
returns nothing; also a diagram method) and `evaluation_order_of` (the port order the
compilers read); `DiagramSystem` adds flow-only `f`,
`compile` and `reconstruct_internal_signals`; the wiring methods reach `DiagramSystem` through
the mixin, `diagram.of("plant")` the subsystem by its id or role (a path, `"inner/plant"`, inside a
nested diagram or one on a clock; or its id alone, `"mpc"`, when one block inside carries it,
two of one id refused with their paths) and `subsystem_id` a subsystem or its id. **One subsystem selector on every trajectory:** a
diagram's trajectory carries `roles`, every subsystem's state slice by id (a nested subsystem by its path), so
`traj.of("plant")` is the plant's own `(t, x, u)` by static indexing on a continuous loop as on
a sampled one; the input is the recorded signal `"<subsystem>:u"`, else empty, `(0, N)`.
**What a diagram's simulation records**, one rule on every solver and both kinds of
loop: `record="plant"`, the default, the plant's whole input `"plant:u"` when the diagram has a
`plant` subsystem, so `traj.of("plant")` is complete on every default simulation; `record=None` nothing
(the fastest simulation: hand sweeps, benchmarks, library loops); a tuple of names (`"block:port"` an
output port, `"block:u"` a subsystem's whole input when it has no output port named `u`, a nested
subsystem by its path, `"plant/arm:u"`); `record="all"` every output port and the plant's input. A lone system records
nothing and refuses names. A fixed-step simulation reads the record off each step's own first stage
(`rollout(record=)`: `k₁` and the record from one signal pass, the states bit for bit the
unrecorded trajectory's, its program the same when the record is empty); an adaptive simulation and a trajectory
forced by a function of time take one signal pass per saved
sample after the simulation, inside the `Simulator`, on the numbers the trajectory was made with. A cost
written for the plant alone scores the plant inside any loop, `loop.compute_cost(cost,
of="plant")` (the subsystem or its id). One method gives a block's trajectory inside a diagram's,
`diagram.subsystem_trajectory(path, traj)`: as recorded (`traj.of(path)`), else the block's input
rebuilt, from the stored states on a continuous diagram and, for the plant of a sampled loop,
gathered again at each tick (`rebuilt_trajectory`, which, with `reconstruct_internal_signals` and `port_samples`,
takes `params=`, the simulation's tree, and reads the subsystems' current numbers without it). Scoring a
trajectory whose plant input was not recorded (`evaluate_trajectory`, the MPC overlays) is refused,
naming `record=("plant:u",)`.
**What a diagram's animation draws:** a continuous diagram draws every block that has a
drawing, evaluating itself at each frame: each signal is a function of the state at that
instant. A sampled loop cannot (a held command is the controller's answer to the state at the
last tick, and a controller may be a solve), so it draws its plant, at its states and its
recorded input. Another block of the loop is drawn when asked, by a `BlockOverlay(block, t, u,
x=None)` built on the signals of the trajectory it read and passed in `animate(overlays=[...])`:
nothing of the computer is drawn, or evaluated, unless named.
Every `System` has the two cost shortcuts over that path:
`sys.compute_cost(cost, *, of=None, traj=None)` returns `J` as a number and
`sys.plot_cost(...)` plots the running cost and `J(t)`; `of=None` scores the
whole system in its own `(x, u)`, `of=subsystem` one subsystem of a diagram, and `traj`
defaults to the last trajectory computed (a user shortcut; library code passes
it).
`connect()` validates port existence and dimensions at wiring time and prints nothing
(`print(diagram)` lists the connections).
It refuses to rewire a subsystem input that already reads a source (`ValueError`, naming
both ends); `disconnect(sys_id, port_id)` opens the input and returns the source it read,
so a rewire is the two calls. At compile, each leaf's `y = h(x, u, t)` is probed once more
per input its `dependencies` leave out (that input moved, `h` evaluated at `x0`, the nominal
inputs and `t = 0`): an output seen to move there with an undeclared input is a hidden
feedthrough the evaluation order would miss, and compile refuses it, naming the block, the
port, the input and the declaration to add. It is a probe at one point, not a proof: a
feedthrough that vanishes there (`h = x u` at `x0 = 0`, a saturated output) passes.
A diagram boundary output (`connect_new_output_port`, and every shortcut's `y`)
derives its direct feedthrough from the current wiring — the boundary inputs its
source reaches through `dependencies` edges — unless declared explicitly. A closed
loop nested with `add_subsystem` therefore declares what the same leaf would, and
closing an outer loop around it is not a false algebraic loop.

Shortcuts (`core.operators`, `core.closed_loop`): `+` flat add only, `>>` series, `@` closed loop
(``closed_loop(C, plant, reference=, disturbance=, noise=, filter=, observer=)`` is
`@` with options: the keywords are words, the ports the letters ``r``, ``d``, ``n``;
each is `True` (an edge port), `False` (none) or a source block driving it inside
the loop, named after the word (``reference=Step()``,
``disturbance=WhiteNoise(...)``); a plant that declares ``d`` or ``n`` owns it,
otherwise a visible `Sum` adds it to the command (``disturbance_sum``) or the
measurement (``noise_sum``); `@` keeps the single input ``r``),
`autowire()` connects by name only: each unconnected input takes the one output
with the same name and size, an output may feed several inputs, and an input
with no match or several stays open and is listed in a warning (`strict=True`
raises); a disturbance `d` or a noise `n` left open reads its nominal value
silently. It never inserts a block. `box.expose(*names, autowire=True)` wires by name, then
puts the named ports on the edge: the inputs it exposes are meant to stay open inside, so the
warning lists only an input neither wired nor exposed.
Sources name their signal at creation (`Step(port="r")`). `PolynomialSource` solves its
motion through the waypoints from its `params` at each evaluation; it carries one port per
derivative beside its signal `r = [q; dq]` (`[q; dq; ddq]` with `acceleration=True`), and
`to_trajectory()` samples it. Blocks name their ports
with `rename_ports` (the renames of one call apply at once; a collision with an
untouched port is refused). A block reads numbers of its `params` from input ports with
`block.param_ports({leaf: port})`: a view of the block (`ParamPorts`, `core/param_ports.py`)
that carries its ports and one more input per leaf, and evaluates its equations on its tree
with those leaves read from the ports, `f(x, u, t; p[w])`; the block is not modified, an
unwired port reads the leaf's own value, and a block is bound before it is put on a clock.
`+` and `>>` lay a diagram operand out flat; only
`@` nests, a box on either side under its role name as one subsystem.
Explicit `add_subsystem` / `connect` remains canonical for general topology;
`add_subsystem(sys)` without an id takes the operators' default (the block's `id`, else its
class name, numbered on a repeat, a role once per level) and returns the id it gave.

**No operator modifies its operands.** `+`, `>>` and `@` (the continuous loop
`ctl @ plant` and the sampled loop `ctl % dt @ plant`), like `feedback()`, return
a new diagram that shares the operands' subsystems: a diagram operand is laid out
flat in the result with its ids, wiring and boundary ports, and the left operand
keeps its subsystems, wiring, ports, name and camera settings, which `+` and `>>`
carry into the result (its `x0` comes with the shared subsystems, which own it); a `>>` chain is named after every operand
(`"Step >> PID >> Pendulum"`). Subsystems are shared, never copied, so `a >> b >> c`
chains stay cheap. `connect()`, `autowire()` and `expose()` are methods and
change the diagram they are called on.

**`A >> B` connects one output of A to one input of B** by a fixed rule on their
edges, with no memory of how either was built: A has one output and B one input;
else exactly one output of A and one input of B share a name; else A has `y` and B
has `u`; else it refuses. A diagram counts its edge (its boundary outputs and its
free boundary inputs), a leaf its ports, and a leaf left operand puts all its
inputs on the edge. Sizes are a check, never a choice. One guard, the only special
case: a source into a block that reads both `r` and `y` is refused, since the
name match would feed the measurement (`Step(port="r")` names the signal). The
result keeps A's free inputs as its inputs and B's `y` (else its only output) as
its output `y`. `feedback(L)` closes an open loop on its command input
(`command_port`: `u`, else the one free input), refuses a block or a diagram
that reads its own measurement, and brings back `y` or the only output.
**`expose(*names)`** names the edge of a box: the open inputs of a name become
one edge input feeding all of them, the one inside output of a name becomes an
edge output, and `"x"` with no such port is the box's own state as an output.

**Shortcut subsystem ids.** `@` names its two sides `controller` and `plant`,
`feedback(leaf)` names the leaf `plant`; `+` and `>>` keep each subsystem's own
name (``System.id``, else the class name verbatim: `Step`, `PID`, `Integrator2` on a repeat).
The reserved names `plant`, `controller` and `observer` are never suffixed: a
second subsystem under one of them is refused.
Block titles in ``plot_diagram()`` read ``name::id``.
A diagram nested with ``add_subsystem`` is drawn expanded: its subsystems sit in a
box labelled ``name::id``, at every depth, and the wires go straight to the inner
block ports, with no boundary nodes. ``plot_diagram(expand=False)`` draws each
nested diagram as one block with its boundary ports.
:func:`~minilink.graphical.diagrams.build_diagram_topology` accepts
``abstract_boundary=True`` to omit external Inputs/Outputs routing nodes and record
``boundary_inputs`` / ``boundary_outputs`` port anchors.

Visualization: subsystem `"world"` geometry merges into one shared diagram
`"world"` frame; only articulated frames get `{sys_id}:` prefixes.

### Control laws: the port names are the declaration

**Compensators and the Error block.** Classical laws are one family: what is
measured decides the derivative (one measurement per axis, the filtered derivative of
`PD` / `PID`, a pole at `−1/tau`; a measured `[q; dq]`, the rate as read by the impedance
pair), the limits are parameters with infinite defaults, and the integrator hold, the
filtered rate and the clip are the three functions of `control/siso.py` every member
calls. They are written once on the tracking error and take a port-layout switch:
`ports="error"` declares one input `e` and command `u` (the compensator
form, `P`, `PI`, `PD`, `PID`, `Lead`, `TransferFunction(ports="error")`),
`ports="reference"` declares `r` and `y` (the controller form the generic
framework uses). A bare `TransferFunction` stays a plant (`u`, `y`). An
error-driven block (`core.roles.subsystem_roles`: an input `e`, or a single
input with no measurement — a compensator, a transfer function, a plant, a
series diagram `C >> G`) gets an `Error` block (`e = r - y`, ports `+`, `-`,
`e`) inserted by `core.closed_loop` (`@`, `closed_loop` and `feedback` alike). `@` always means controller at
plant and refuses a number on the right; `feedback(sys)` closes any such system
on itself, through a `Gain` (`feedback(sys, K)`) or a sensor or filter block
(`feedback(sys, F)`), the return block named `filter` either way;
`closed_loop(C, plant, filter=F)` puts the same block between the plant's `y`
and what reads the measurement, a noise `n` entering before it, and refuses a
controller that reads `x` without an observer (a filter on the state is an
observer). `closed_loop(gain, plant, observer=E)` wires the estimator by role:
the plant's `y` and the controller's `u` go into `E` (named `observer`), and
`E`'s `x` (labelled x̂) goes to a controller that reads `x` alone, so the plant's
own state is never read; it is the loop the `lqg` box gives. Positive
feedback still uses a signed `Sum`. A scalar error against a vector output takes
component 0 through a visible `Demux`; equal dimensions close a vector loop;
anything else raises and names `feedback(sys, of=(port, index))`. No `Loop`
block, no new operator.

A controller is an ordinary `System`: explicit ports, and `ctl` as the port
compute — `ctl` *is* the control law. **The port names are the declaration**,
and `minilink/core/roles.py` reads them, never a class or an `isinstance`:

- `subsystem_roles(sys)` says what a subsystem measures (`y`, `x`, or both), its
  reference `r`, its command `u`, and whether an `Error` block drives it (an
  input `e`, or the one input of a plain compensator; a disturbance `d` or a
  noise `n` is never the entry);
- `command_port(sys)` is the input a decision drives on a plant or a box: `u`,
  else the one input that is not `d` or `n`;
- `roles(diagram)` returns the subsystems under the reserved names
  `plant`, `controller` and `observer` (the observer may sit inside the
  controller; a leaf is its own plant; a sampled loop answers from its two
  sides). One of each per diagram level: a second subsystem under a reserved
  name is refused, never suffixed, so two loops cannot be laid side by side
  (`loop >> loop`, `loop + loop`): run them separately and compare.

The one explicit hint left is `plot_space`, read only by `plot_control_law`
(`plot_space_of`) where the ports cannot say the sweep: the `(e, de)` and
`(q, dq)` planes of the robotic laws, and `None` the value a block sets to refuse the sweep (no library block sets it).
Otherwise the ports decide: `x` sweeps the state, `y` with a same-size `r` the
error `e = r - y`, `y` alone the measurement, an error-driven block its entry.
There is no profile table and no port override attribute.

The port names drive three tools:

- **`@` composition** reads `subsystem_roles`: every
  controller input named `y` or `x` is wired to the plant output of the same
  name (a mechanical plant's `y` is its state `[q; dq]`, read straight; a
  plant box gives its own state), a controller with neither gets an `Error`
  block on its command entry, the loop's output is the plant's `y`, and a
  box on either side is nested under its role name; dimensions are a check,
  never a choice.
- **`plot_control_law()`** on every `System`, beside the generic
  `plot_input_output_map()`. There are no controller base classes: a
  controller is a `System`, or a `DynamicSystem` when it has state, and the
  port names are what make the method draw. The zero-argument call sweeps
  the textbook slice the ports or `plot_space` name (error space for
  error-driven laws, absolute measurement or state otherwise), pinning the
  reference, unswept components, and any internal state (`x0`) at nominal; a
  block that gives no command (an observer), or that sets `plot_space = None`, refuses (a plant is swept on its one input, as any block),
  and `plot_input_output_map()` sweeps any input of any block. Engine in `graphical/port_map.py` (module
  twin for third-party blocks).
- **`DynamicProgrammingPlanner.evaluate_policy(block)`** reads a block that reads the
  state on `x` (or `y`) and commands `u` as its law `u = π(x)` (grid state on the
  measurement port, reference pinned) and returns its cost-to-go `J^π` on the grid.

A block with other port names still simulates, compiles, and wires by hand —
the standard names only unlock the shortcuts and the tools. A law on `y` with
a same-size `r` and a law on `y` used absolutely wire identically and differ
only in what `plot_control_law` sweeps. The library's control modules, by what
they read and what the zero-argument sweep draws:

| Module | Measurement | `plot_control_law` sweep |
| --- | --- | --- |
| (a law on `y` used absolutely, `u = c(y, r)`: learned policies) | `y`, `r` of another size or absent | measurement, `r` pinned |
| `impedance.py` (`Impedance`, `IntegralImpedance`) | `y = [q; dq]` dim `2n`, the rate measured so no filter state; `Kp`, `Kd` are `n×n` (a scalar or vector is diagonal, a matrix couples the axes), `Ki` per axis; the same limits and integrator hold as `siso.py`; optional robotic `+ g(q)` via `robotic.py` | `(e, de)` plane (`plot_space = "error_qdq"`) |
| `state.py` | full state `x`; constant gain `K` (`StateFeedback`, what `lqr` returns: `u = u_bar - K (x - r)` on a state reference, `r` defaulting to `x_bar`; its read-only `K`, printed as an observer prints `L`; `OutputReference(K, N)`, the textbook output reference `u = u_bar - K (x - x_bar) + N r`, `r` of the output's dimension) or a gain schedule `K(t)` interpolated between samples and held or replaced past its end (`TimeVaryingFeedback`, what `lqr_finite_horizon` returns; the schedule itself comes from `lqr_gain_schedule`, the Riccati differential equation propagated exactly through the Hamiltonian system); feedback around a reference trajectory `u = u_d(t) - K(t)(x - x_d(t))` (`TrajectoryFeedback`, no reference port — the trajectory is the reference; what `lqr_trajectory` returns: the plant linearized at every sample of the reference, the Riccati equation swept backward interval by interval from the stationary solution at the end point) | `(x0, x1)` |
| `siso.py` (`P`, `PI`, `PD`, `PID`) | `e` per axis, or `y` with `r` (decoupled loops) | error per axis |
| `robotic.py` (task laws) | Joint ``[q; dq]`` feedback; internal FK/J; optional ``+ g(q)``; optional task-force arrow | `(q0, dq0)` absolute (`plot_space = "absolute_qdq"`) |
| `robotic.py` (kinematic laws) | Joint ``q`` only; outputs ``dq`` for speed-controlled plants | measurement (`plot_space = "measurement"`: the task reference is not a joint error) |
| `modelbased.py` | ``y = [q; dq]``; computed torque; sliding mode ``τ = ID(q,dq,ddq_r) - K(q) sign(s)`` | `(q0, dq0)` absolute (`plot_space = "absolute_qdq"`) |

**Controller naming conventions.** PID-style gain params keys are
uppercase (`Kp`, `Ki`, `Kd`, `K_null`) across `impedance`, `siso`, `robotic`,
and `modelbased`; non-PID shaping constants keep their textbook lowercase
names (`tau`, sliding-mode `lam` / `gain` / `nab`). `tracking_ref` defaults
follow the law's nature and are deliberately **not** uniform: spring-damper
laws default to regulation (`tracking_ref=False`, ``r = pos_d``), the kinematic
laws take a task-position reference and have no switch; model-based trajectory laws (`ComputedTorque`,
`SlidingMode`) default to tracking (`tracking_ref=True`,
``r = [q_d; dq_d]``, the reference's acceleration taken as zero);
`acceleration=True` stacks that acceleration in the reference, ``r = [q_d; dq_d; ddq_d]``.

**Embedded-model params rule.** Model-based controllers (`JointImpedance`,
`TaskImpedance`, `ComputedTorque`, `SlidingMode`, `TaskKinematic`,
`TaskKinematicNullspace`) hold the plant's equations and their own copy of its
numbers, ``params["model"]``, taken at construction; the model hooks (`g(q)`,
`H(q)`, `inverse_dynamics`, `forward_kinematics`, `J`) are called with that
subtree. A model mismatch is one edit of it (``law.params["model"]["m"] = 2``),
and the model's numbers sweep, draw and differentiate like any other leaf; an
edit of the plant's own ``params`` after the law is built, or a diagram-level
``params={"plant": {...}}`` override, moves the plant and not the model.

### `Trajectory`, sets, costs, geometry

- `Trajectory`: `t (N,)`, `x (n,N)`, `u (m,N)`, optional `signals`; array-module native
  (JAX arrays kept) and a JAX pytree, its reporting verbs (`t0`, `tf`, `resample`, `save`,
  the plots) NumPy by contract; `traj.at(t, name="x")` reads one channel at a time, linear
  between the samples and held outside (`interpolate_schedule`, the one time-interpolation
  the gain schedules read too); a diagram's trajectory carries `roles`, every subsystem's state slice by
  id, so `traj.of("plant")` is the plant's trajectory by static indexing (its input recorded by
  default, `DiagramSystem` above).
  `print(traj)` is `N`, the time span, and the array shapes, not the sample dump.
- Sets: `margin ≥ 0` feasible; `contains` is that test on the array module (a traceable
  boolean under JAX); `sample(key, n=None, params=None)` follows the distributions' draw
  convention below (a set that has a design point gives it for `key=None`) (`BoxSet.sample` traces;
  `BallSet.sample` draws uniformly inside, a singleton gives its point); `dim` on every set and
  field that knows its vector's size (not a callable set); an input box and `Uniform` read
  `lower`, `upper`, `dim` as a box does;
  `bounding_box()` is the tightest box containing the set, or `None` — tools that need a
  box (decision bounds, a grid's extent, a sampler's box) ask for it and never probe the
  set's type. Compose with
  `&` → `IntersectionSet`, and input sets with `&` → `IntersectionInputSet`, its mirror over
  `u` at `(x, t)` (`U = car.input_box & phi.as_input_set(upper=0.9)`): the members' rows
  stacked, one row for each limit, their boxes met. `margin(z, t, params=None)`, the member first on every set (an
  input set's `margin(u, x, t, params=None)`; a box, a ball or a singleton refuses a member of
  another size, a static shape check that traces): a set's numbers are its `params`
  (`{"lower", "upper"}` on a box, `{"center", "radius"}` on a ball, `{"point"}` on a
  singleton, the members' by class name `{"BoxSet", "BallSet", …}` on an intersection, `{}` for a set with
  none), read when `params` is `None`, so they enter the problem's tree by role (`X.upper`);
  a set holds its numbers as a plant does (rule 3): `X.params["upper"] = ...` moves it, and
  a problem's entry for the role is the set's own tree.
- Fields (`core/fields.py`): `Field`, a scalar `value(x, u=None, t=0.0, params=None)` (it reads
  the arguments it depends on), `gradient` (`jax.grad` on JAX, central differences on NumPy),
  and four conversions named by what they return: `as_set(lower=, upper=)` (a `FieldSet`;
  `as_set(upper=level)` is the sublevel set), `as_input_set` (an `InputSet` over `u` at `x`),
  `as_cost(weight=, shaping=)` (the running cost `g = weight · shaping(V)`) and
  `as_terminal_cost` (the terminal cost `h`). Time goes by keyword, `V(x, t=t)`: the
  second positional argument is `u`. The shaping functions (`quadratic_hinge`,
  `quadratic_excess`, `inverse_barrier`, `occupancy`) are in `core/shaping.py`, exported on
  `minilink.core`.
  `OutputField(system, port, entry)` is one entry of a system's output port as a field,
  `V(x, u, t) = y_port(x, u, t)[entry]` (the entry by label or by index), its `params` the
  system's: a quantity the model publishes becomes a constraint or a cost in one line,
  `OutputField(car, "grip", "phi_r").as_set(upper=0.9)` (a port that reads the input:
  `as_input_set`; read without `u`, as a state set or a terminal cost, it is refused), the
  model the one home of its equations.
  `Set.as_cost(weight=, shaping=)` is `Field.as_cost` on the set's least margin
  `V(x) = minᵢ mᵢ(x)`, its default shaping the quadratic hinge `max(−V, 0)²` (zero inside:
  the soft form of the constraint). The workspace fields subclass it (`planning/spatial/`).
  `QuadraticField(center, P, t=None)` is `V = (x − c)ᵀ P(t) (x − c)` with the exact gradient
  `2 P(t) (x − c)`; `P` one symmetric matrix (a non-symmetric one is refused), or a schedule
  `(N, n, n)` on `N ≥ 2` times `t` (the Riccati `S(t)` of `lqr_gain_schedule`), read linearly
  in `t` and held past its ends. The sublevel set of a constant `P`, `as_set(upper=level)`
  with `lower` 0 or `None`, is an `EllipsoidSet` (any other band, or a schedule, a plain
  `FieldSet`): its `params` are `{"center", "P", "level"}`, its `field` derived from them; it
  draws uniformly inside (`sample` on a NumPy generator, an integer seed or a JAX key; like a
  distribution, the center, its design point, for `key=None`) and bounds itself
  (`bounding_box`, `half_width = √(level · diag(P⁻¹))`); `EllipsoidSet.from_matrix(center, P,
  level)` builds it from its numbers. A `CallableSet(margin)` is its user margin
  `margin(z, t, params)`, membership derived (`margin ≥ 0`).
  `V(x)` calls `value`. `region_of_attraction` returns that ellipsoid, `{V ≤ c}` with
  `V = QuadraticField(x̄, P)`; the LQR value `QuadraticField(x̄, S).as_terminal_cost()` ends
  a short-horizon MPC, and `LQRPlanner`'s `cost_to_go` is `QuadraticField(x̄, P)` (or
  `(x̄, S, t)` on a finite horizon `T`, `t` on the problem's clock `t0 … t0 + T`; its law
  applies the stationary gain `K∞` at `x̄` past the horizon, `K(t0 + T)` held when the
  algebraic equation has no stabilizing solution).
  `GridField(levels, values, t=None, *, method="linear", outside=None)` is a table on a
  regular grid read as a field: multilinear in the cell holding `x` (`"nearest"` its closest
  node; both trace), `"cubic"` and `"quintic"` SciPy's splines on NumPy only (the cubic spline
  has that one name: `"spline"` is refused naming `"cubic"`, on the field, on the value-iteration
  grid's `field` and interpolator and so on the planner's `interpolation`); a leading time
  axis on `t` read linearly and held past its ends, the `QuadraticField` rule. Outside the grid
  the edge holds (`x` clamped on each axis), or `V = outside` when a number is given. Its
  `params` are `{"levels", "values"}` and, as given, `t` and `outside`; its gradient is the
  cell's exact multilinear one. The cell reading is one function (`grid_value`), which
  `LookupPolicy` shares for its command table (extending the edge cell past the grid, then
  clipping `u`); the field and the lookup law each take their table into the point's array
  module, so both trace with their table a constant: a JAX closed loop runs the law, and
  `backend="auto"` scores it on JAX like every law that traces. Value iteration's `cost_to_go` is one (`StateSpaceGrid.field`).
- Distributions (`core/distributions.py`): one small base class, `Distribution` — `dim`, `mean` (an array),
  `sample(key, n=None, params=None)` with `key` a NumPy generator, an integer seed or a JAX
  PRNG key (JAX arrays out, traceable); `(dim,)` for one draw, `(n, dim)` with `n`; `support`
  an optional `Set`. **No key, no draw:** `sample(None)` is the mean at the law's numbers
  (`sample(None, params=p)` the mean at other numbers; `(n, dim)` tiled with `n`), as a noise block's `seed=None` is its mean
  signal: the design point. A library law's numbers are its `params`, and `cov` is the covariance of
  one draw: `Gaussian(mean, std=None, cov=None)` (one spread, `{"mean", "std"}` or
  `{"mean", "cov"}`, a full `cov` drawn through its Cholesky factor), `Uniform(lower, upper)`
  (its `BoxSet`'s bounds, `cov = diag((b − a)² / 12)`), `Particles(points)` (`{"points"}`, the
  law's own covariance); so a family of noise levels vmaps like a family of masses. Sets are
  support, distributions are probability.
- Randomness (`blocks/sources.py`, `core/distributions.py`): a `Distribution` has no time; a
  noise signal is a block holding draws over a sample period. `WhiteNoise(dim, *, psd,
  sample_period, seed, hold)` is white noise of two-sided intensity `psd`, each sample
  `w_k ~ N(0, psd / Δ)` held over `Δ` (`hold="zoh"`; `"linear"` interpolates), so the physics
  does not change with the period; `seed`, `sample_period` and `psd` are params, and `h`
  computes `w(t)` from `(t, params)` with a counter-based cipher (Threefry-2x32, the same bits
  on NumPy and JAX), so the block is pure, traces, and edits in place. `seed=None` is
  the mean, and such a block is not random (`is_random` reads the seed): no realization or
  evaluation reseeds it. `System.realize(key)` returns the params of one realization: every random block
  reseeded under its own stream, named by its id (a diagram nests it like `params`), or every
  seed `None` for `key=None`; the analysis verbs (`operating_point`, `find_equilibrium`) and a
  `PlanningProblem` on a random system resolve `params=None` through `realize(None)`, so a
  noisy loop is linearized and planned at `E[w] = 0`. Three periods: the block's `Δ`, a
  controller's period, the solver's step. A block publishes `Δ` as
  `solver_info["sample_period"]` (a diagram gathers the base period of its blocks', their
  greatest common divisor); a hold period places the grid's points and is never a time
  constant. With no solver named the simulator takes fixed-step RK4 at the automatic step
  (§5, "Automatic grid"), rounded down to divide `Δ`. A held block is read like any block,
  at each stage's time: the last RK4 stage of a step ending on a switch reads the next draw,
  first order at the switches, an approximation below what a held-noise model claims (a finer
  `dt` tightens it). A step that does not divide `Δ`, a forced
  adaptive solver, two blocks sharing a seed, and a declared disturbance the stepped tools
  never read are announced. Kalman reads `Q = B_w W B_wᵀ`, `R = D_v V D_vᵀ` for the
  continuous filter (`kalman(sys, Q_n, R_n)`, the intensities).
  `NoiseSource(law, *, sample_period, seed, hold)` is sampled noise: `w_k` the law drawn
  at the counter key `CounterKey(seed, k)` by the same cipher (each library law and `BoxSet`
  draw from one), held over `Δ`, the law's numbers under `params["law"]`; a per-sample
  covariance keeps each sample when `Δ` is edited (a datasheet sensor,
  `NoiseSource(Gaussian(0, cov=R_d), sample_period=Tₛ)`). `WhiteNoise` is its subclass whose
  per-sample law, `N(0, psd / Δ)`, is derived in `h`; both are in `minilink.blocks`.
- Costs: `g(x,u,t,params=None)`, `h(x,t,params=None)` on `CostFunction` in `core` (`h` zero
  unless a subclass writes one, a 0-d array on `x`'s array module, so a running cost writes
  `g` only); attach
  to `PlanningProblem`, not the plant. The cost is the integrand only: `integrate(traj, *,
  discount_rate, params, t0)` is its trapezoid on the trajectory's array module, `g_max(X, U)`
  and `h_max(X)` its upper bounds over boxes (exact for a quadratic, sampled otherwise),
  `traj.with_cost(cost)` the plotting signals `"dJ"` (the discounted rate) and `"J"` (its
  integral, `h` added at the last sample, so its last value is the trajectory's `J`). Compose with `+` → `SumCost` and `*` →
  `ScaledCost` (e.g. `base + w * obstacle_cost`); parameters nest by term id ('Parameters').
  The horizon, the discount, the sets and the failure cost are the problem's.
- Geometry (`core/geometry/shapes.py`; the rest of its package is in §3): `Shape.sdf(p)` is the signed distance to a workspace
  *solid* — `< 0` inside (occupied), the dual of an allowable `Set` (`margin ≥ 0`).
  Primitives `Sphere`/`Box`/`Union`/`Inflated`, and `DistanceGrid`, a planar signed distance
  tabulated at the centres of a grid placed by the pose of its corner, and read bilinearly
  (`{"values", "pose", "cell"}` and, as given, `outside`, the distance past the table in place of the held edge: a new map is a new `params`; `outlines(level)` gives the closed curves where the table is at `level`, by which `plot_scene` and a scene's animation skin draw it); native-array math path (NumPy and
  JAX-traceable). `sdf(p, t=0.0, params=None)` reads the shape's own numbers when `params` is
  `None` (`{"center", "radius"}` on a sphere, `{"lower", "upper"}` on a box, the members'
  trees by class name on a union, `{"base", "radius"}` on an inflated shape). Foundation for hard obstacles in a :class:`~minilink.planning.spatial.scene.Scene`,
  exported as a free-space `Set` (hard constraint) or soft `CostFunction`.
- **Sign convention** (shared): nonnegative ⇒ feasible/free — `Shape.sdf > 0` outside,
  `ClearanceField.value ≥ 0` collision-free, `Set.margin ≥ 0` feasible. The core stores
  signed *physical* quantities (clearance in length units, density in cost units), never a
  bounded `[0,1]` score: an SDF keeps a well-scaled gradient everywhere, which a squashed
  occupancy would lose. Normalized/occupancy views are derived at the **edge** via
  `as_cost(shaping=...)`, not stored in the field.
- **Notation collisions** (inherited, closed list; RULES 5.4): `h` — output map on a
  `System`, terminal cost on a `CostFunction`; `g` — running cost, `MechanicalSystem.g(q)`
  gravity, `MathematicalProgram.g ≥ 0`; `B` — `MechanicalSystem.B` actuator map,
  `StateSpaceSystem.B` input matrix; `C` — `MechanicalSystem.C` Coriolis,
  `StateSpaceSystem.C` output matrix; `c`, `p` — the centers of mass and the positions of a
  serial arm, the velocity term and the bias force inside its articulated-body algorithm. One meaning within each object; no new collision is added.

## 5. Compilation And Simulation

**Build vs run.** Law: CONSTITUTION §6, 'Build vs run'. The frozen structure is the
topology, the port dimensions and the backend; forcing and rollouts are runtime too.

Before lowering, every leaf's textbook hooks are probed once at
`(x0, u_nominal, t=0)` — `f` / `step` and the constructor-made `y` / `x`
ports — and a wrong-length result (or a wrong-length `x0`) raises `ValueError`
naming the block, the hook, and both shapes; a bare scalar is accepted for
`n = 1`, custom port computes are not probed. Leaf, diagram, and step-diagram
compiles all run this check.

Speed lives in batches and compiled integrators, not in single calls: a
jitted `f` call costs about the same as the NumPy one (dispatch dominates),
while `compute_rollout_batch` and the compiled `rollout` run 1000 rollouts of
1000 RK4 steps in a fraction of a second (0.12–0.16 s on a cloud CPU). Quote those; never a
per-call ratio. The `simulation_batch_family` benchmark scenario gates the batch: the
pendulum's plain batch and a family of rod lengths, each against its base in CI. A family costs about 4–6× the plain batch on CPU: the
pendulum's mass matrix `H = m l² + I` then differs per member, so each RK4 stage solves `B`
one-by-one systems where the plain batch solves one.

`compile(system, backend)` returns an evaluator of one of two families, one per time model,
on either backend (`backend` picked at construction; JAX imported only by a JAX evaluator).
Each family has one class per kind of system, so `isinstance(ev, FlowEvaluator)` and
`isinstance(ev, StepEvaluator)` tell the time model:

- the flow evaluators, on the base `FlowEvaluator` (`evaluators/flow.py`):
  `DynamicEvaluator` for a :class:`DynamicSystem` (`f`, `outputs`, the step model),
  `DiagramEvaluator` for a :class:`DiagramSystem` (a `DynamicEvaluator` whose `f` sweeps the
  plan, and the internal `signals`), `StaticEvaluator` for a static :class:`System` (`n=0`,
  `outputs` only: no `f`, `step` or `rollout`)
- the step evaluators (`evaluators/discrete.py`): `StepEvaluator` for a :class:`StepSystem`
  (`step`, `outputs`, state-only `rollout`; no `f`), and `StepDiagramEvaluator`, a
  `StepEvaluator`, for a tick diagram or a sampled diagram (the plan's sweep, `tick`,
  `signals`, the plant's input)

A dynamic evaluator (a leaf's or a flow diagram's) also offers `rollout_batch(x0s, u_sequences=None, *, t0,
dt, n_steps, params=None, solver="rk4")` — the held-input rollout over a family of
initial states, input sequences, and params (a params leaf with one more
dimension than the compiled value is swept): one `vmap` on JAX, a loop on NumPy. Its
shortcut is `system.compute_rollout_batch(x0, tf=None, u=None, *, t0=0.0, dt=None, n_steps=None,
params=None, solver="rk4", backend="auto")`, which resolves the time grid, compiles and
returns `(t, xs)`, `xs[member, sample, state]` of shape `(B, N + 1, n)`; one trajectory is
`compute_trajectory`. A step evaluator's `rollout_batch` is JAX only.

Leaf `compile` accepts `numpy` or `jax` only (`auto` / `direct` are simulator /
transcription concepts — see :mod:`minilink.core.backends`). Every automatic backend
(`compile_auto`, a simulator's `backend="auto"`) reads one rule, `build_on_auto` in
`compiler.py`: JAX, falling back to NumPy on two verdicts only, a missing JAX (the import
raises `ImportError`) or a model that does not trace (the trace check raises
`NotTraceableError`, a `RuntimeError`). Any other error of the JAX build (a wrong shape, a
bad parameter) surfaces as it is, never hidden by a NumPy build.

Diagrams → `ExecutionPlan` → `FlowEvaluator`. **Flatten** is a tool of its own,
applied before `compile()`: :func:`~minilink.core.assembly.flatten_diagram` copies the
diagram and inlines each
nested :class:`~minilink.core.diagram.DiagramSystem` subsystem so every leaf sits at the
top level. Inlined ids join with ``__`` (``inner__plant``), the same convention as
expanded topology (`controller__pi`); ``:`` stays ``block:port``, ``/`` stays the
hierarchical plot path on the **unflattened** diagram. After flatten, diagram
``params`` keys are those flat ids; :func:`~minilink.core.assembly.remap_params_nested_to_flat`
rewrites a nested tree for an explicit ``params`` argument. ``+`` / ``>>`` already
inline via :func:`~minilink.core.assembly.inline_diagram`; ``@`` nests until the
diagram is flattened. :func:`~minilink.core.assembly.flatten_diagram` preserves
global state stacking order: inlined leaves replace each nested box at the same stack
position as that box's inner states, so ``x``, ``x0``, and native
:meth:`~minilink.core.diagram.DiagramSystem.f` agree with the unflattened diagram.
Wires and diagram outputs that read a nested box are rewired to the inner subsystem
behind that port. The returned ``id_map`` keys each leaf by its nested path,
``/`` at every level (``"loop/inner/plant"``), to its flat id; the params remap reads it,
so a renamed subsystem (``loop__plant2`` when the name was taken) still gets its params.

**`outputs()` are boundary outputs
only** (dict keyed by port id, not diagram internals); a diagram's internal signals are
`signals(x, u, t, params=None)`, the buffer, which the evaluator's `layout` names (keyed
`"block:port"`). `h(x, u=None, t=0.0, params=None)` is the output map, the `"y"` port as
`sys.h` (empty when there is none, a `PID`'s output being its command `"u"`): one contract,
`h` *is* the `"y"` port on every block, plant and evaluator (`test_output_map.py`).

**One body per method, compiled on JAX.** Every evaluator method takes `params=None`
(`None` reads the parameters compiled in; a dict replaces them, a diagram's subsystem by
subsystem):

    ev.f(x, u, t=0.0, params=None)                                            # dx; a continuous evaluator
    ev.outputs(x, u, t=0.0, params=None)                                      # the boundary ports
    ev.step(x, u, t, params=None, *, dt, solver="rk4", substeps=1)            # x_{k+1}, u held
    ev.rollout(x0, u_seq, t0, dt, params=None, *, solver="rk4", substeps=1, hold="zoh", n_steps=None, record=(), running_cost=None)
    ev.rollout_batch(x0s, u_sequences=None, *, t0=0.0, dt, n_steps=None, params=None, solver="rk4")   # a family: one vmap on JAX, a loop on NumPy

A step evaluator has `step(x, u, k=0, params=None, *, t0=0.0)` (the system's own map on
the integer tick, no knobs), `outputs` and
`rollout(x0, u_seq=None, params=None, *, n_steps=None, t0=0.0, running_cost=None, record=())`
(`running_cost=g` integrates a sampled loop's running cost beside the plant's state);
a static evaluator has `outputs` only.   On NumPy each method is its plain body. On JAX each
is marked `@compiled` (a step evaluator's `rollout` through its scan, returning native
`(N + 1, n)` arrays) (`core/compile/evaluators/compiled.py`): `jax.jit` of the body, built
on first use and cached per evaluator, the knobs (`solver`, `substeps`, `hold`, `n_steps`)
static. Every leaf of `params` is numeric (floats, numeric arrays, or integer seeds; never
a `bool` or `str` mode switch, which belongs on the constructor), so the whole
`params` tree traces directly. A compiled method is fast from Python and composes inside an outer `jit`, `grad`,
`vmap` or `scan` with the numbers of the uncompiled body, so there is one name per method:
no parametric twin, no trace tier, no `jit` namespace.

**Compile once, in the form the call needs.** A compiled method has two forms behind its one
name: `params=None` is the frozen form (the compiled values are constants of the trace, the
fastest simulation of one fixed model), a tree is the parametric form (its leaves traced, so new
values never retrace). Before the jitted call, every scalar argument and every leaf of the
tree is made the dtype and shape of the compiled default (`9`, `9.0`, `np.float64(9.0)` and a
0-d array share one trace) and passed as it is: a host leaf transferred by the call, a JAX
leaf already in its compiled dtype and shape passed untouched, so a caller who repeats a value
holds it on the device (`jax.device_put(tree)`) and transfers nothing. No cache and no digest
run per call; the frozen form's only per-call work is one `is None` test. A tree holding a leaf
of more than 1000 numbers (a network's weights) always goes as an argument, never as
constants. The frozen form earns its keep: with the tree as an argument a 1000-step rollout is
13 % slower on a PID loop (13 leaves) and 42 % on the racecar
(29), because XLA folds the parameter-only algebra out of the scan body. A value sweep on one
held tool compiles the parametric form once (`sim.solve(params=p)`). A tool built inside a
planner's solve reads the problem's numbers at that solve (`evaluator.call_params()`, once per
solve, never per call). A convenience call (`compute_trajectory`, `problem.evaluate`,
`closed_loop`) compiles each time, so it sees every edit; speed is a tool held by the user
(`Simulator(sys, backend="jax")`, `J = problem.compile(ctl)`, `planner.compile()`), built
once and run many times (no cache, no hidden registry). The `jit` sits at the outermost pure
computation of each pipeline: the rollout (not `f`), the problem's trial function, the
fixed-count solve and the fused first-order step, the RL rollout; a host loop (SciPy, a
host SLSQP) calls jitted `f`, Jacobian, objective and gradient.

**The step model.** Every sampled consumer steps a continuous plant through `step` and
`rollout`, written once (`core/compile/evaluators/stepping.py`) for both backends.
`solver` is `"rk4"` or `"euler"`, `substeps` splits each period, `hold="zoh"` holds each
row of `u_seq` (shape `(N, m)`) and `hold="linear"` reads `N + 1` knots, linear between
them; `u_seq=None` holds the nominal input for `n_steps` periods; `rollout` returns
`[x_0, …, x_N]`, `t_k = t₀ + k dt`. `discretize`, the RL environment, the gym bridge,
value iteration (`StateSpaceGrid.successor`), shooting, the fixed-step solvers, RRT,
the Lyapunov sampler, the problem evaluator and the realtime simulator all
call them, or the one-period formula they share (`step_body`). The adaptive
SciPy solver adapts `f` for `solve_ivp` itself (`simulation/solvers/scipy_ivp.py`).
`discretize(sys, dt, *, solver="rk4", substeps=1) -> DiscretizedSystem` (its method facade
`plant.discretize(dt)`) is the system on a clock of period `dt`, the input held
(`core/discrete/sampled_system.py`). A system on a clock (a `DiscretizedSystem`, a
`DigitalSystem`, their base `SampledSystem`) is a view of its source: its `params`,
ports (their functions included) and state metadata are the source's, its `sample_period`
structural. One equation, two faces: the seconds face `update(x, u, t, params=None)`, the state
one period after the sampling instant `t` (a continuous source integrated by `solver`, `"rk4"`
or `"euler"` with `substeps` per period, or `"exact"`, the matrix exponential of a linear model
about its nominal point, a linearization's drift `f(x̄, ū)` kept;
a static source has `n = 0`), its output ports functions in seconds; the tick face
`step(x, u, k)` and `h(x, u, k)`, `t_k = k·sample_period` (the origin 0; a consumer with an origin
calls the seconds face). A tick source (a `StepSystem`) keeps its count and has no seconds
face (`is_tick_law` is true). The sample time is `dt` alone, never a key of the plant's `params`. The
hold belongs to sequences (`rollout`), never to a step.

Layout of `core/compile/`: `compiler.py` (`compile`, the one compile of every system,
`compile_auto`, `plan_of` a diagram's plan, the shape probe), `plan.py` (`ExecutionPlan`
of a flow diagram, `StepExecutionPlan` of a tick or a sampled diagram, their operation rows,
and the builders),
and `evaluators/`: `base.py` (the `Evaluator` base, `gather_u`), `flow.py` and
`discrete.py` (the two evaluator families, both backends; the flow one carries the continuous step
model), `compiled.py` (the mark), `stepping.py` (the step model's
formulas and the loop / `lax.scan` that runs them), `jacobian.py` (`jacobian`: central
differences on NumPy, `jax.jacfwd` on the uncompiled body on JAX).

**Frozen evaluator subset.** The stable evaluator API is the methods above: `f`, `h`,
`outputs`, `signals`, `step`, `rollout`, `rollout_batch` and `jacobian`, each with
`params=None`, `params`, `nominal_input`, and the read-only `layout` (the state slices by
path, the output slices of `signals` by `(path, port)`, the plant's path, each block's
divisor). A flow diagram's evaluator's `rollout(record=names)` returns `(x_samples, records)`, the
named signals at the start of each period from its first stage; `rollout(running_cost=g)`
returns `(x_samples, C)`, `C` the cumulative `∫ g(x_p, u_p, t) dt` of the plant's own state
and input at each sample, `C_0 = 0` (a leaf's own `x` and `u`; a sampled loop's plant over
each period). A flow evaluator takes no record beside a running cost; a sampled loop's
`rollout(running_cost=g, record=names)` returns `(x_samples, C, records)`, each tick's signals,
and its record without a running cost is `rollout_dense(record=)`. A function given to `running_cost=`
runs the method uncompiled, inside the caller's own trace.

Keep `ExecutionPlan.output_slices` and `external_output_slices` aligned.

**Default sim API:** `compute_trajectory(tf, u=None)` dispatches by **class MRO**
(façade mixins), enforced at simulator constructors:

- :class:`DynamicSystem` (including :class:`DiagramSystem`) →
  :class:`~minilink.simulation.simulator.Simulator` (ODE integration or the flow
  evaluator on a time grid)
- static :class:`System` leaf (`n=0`) →
  :class:`~minilink.simulation.static_simulator.StaticSimulator` (time grid +
  boundary outputs in `Trajectory.signals`; not state evolution)
- :class:`StepSystem` → `compute_rollout(n_steps, u=None, *, x0=None, t0=0.0)` (`u` a scalar
  on a one-input system, a constant vector, `(m, n_steps)` or `u(k)`), a
  :class:`~minilink.core.trajectory.Trajectory` of the ticks (`t = k` on a tick law,
  `t = t0 + k·Δ` on a system on a clock); its compiled evaluator's
  `rollout(x0, u_seq=None, params=None, *, n_steps=None, t0=0.0)` returns the states
  `(N + 1, n)` as native arrays (one `lax.scan` on JAX, traced and differentiable end to end),
  `rollout_batch` maps it over starts, inputs and a parameter family in one `vmap`, and a step
  diagram's `tick(x, u, k)` gives the next state and the boundary outputs from one signal pass;
  on a clock with a continuous plant underneath, `compute_trajectory(tf, u=None, *, x0=None,
  t0=0.0, dt=None, solver=None)` is the same scan with the plant's substeps kept, over
  `round((tf − t0) / Δ)` ticks (a loop stops on a tick: a `tf` off the ticks is warned, naming
  the end the trajectory reaches) (the evaluator's
  `rollout_dense`, `(N·S + 1, n)`, `S` the plant's substeps, `⌈Δ / dt⌉` when `dt` is given), equal to the ticks bit for
  bit at the ticks; a tick law refuses it

`animate` / `plot_trajectory` live on `SystemAnimation` / `SystemPlotting` for continuous and static
systems; a sampled loop caches its trajectory on ``self.traj`` alike.
Auto-sim fallback calls `compute_trajectory` (MRO picks engine on homogeneous diagrams).

**Two static paths:** a static *leaf* (`Gain`, `Step` source) uses
`StaticSimulator` — empty state, outputs in `traj.signals`, the whole grid one
`vmap` of the jitted outputs on JAX (a loop on NumPy). A static-only
*diagram* (`n=0` stacked state) still subclasses `DynamicSystem` and uses
`Simulator` with the flow evaluator (signal-flow on a time grid).

**Unconnected inputs read their port nominal value — by design, and silently.**
An input left unwired is a constant at its declared `nominal_value`,
never an error or a warning; `plot_diagram()`
shows it as unconnected. Time-varying sources belong in the diagram; forcing
via `compute_trajectory(u=)`. The `System` facades default `backend="numpy"`; the planning
entry points (`problem.compile`, `evaluate`, `compare`) default to `"auto"`.

**Trajectory and rollout.** A trajectory is a history in time, `x(t)` on `[t0, tf]`; a
rollout is a history in steps, `x_0 … x_N`, the input held on each. A system's
`compute_trajectory(tf)` and `compute_rollout(n_steps)` are the two views, and a sampled loop
on a continuous plant has both: the rollout's samples are the trajectory's at the ticks.
`compute_rollout_batch` is the rollout over a family, and a compiled evaluator's `rollout`,
`rollout_batch` and `rollout_dense` are the same word on arrays. `compute_` marks a system's
methods that integrate.

**What `n_steps` and `n_samples` count.** `n_steps` counts transitions, the textbook `N`
(`rollout`, `rollout_batch`, `compute_rollout`, `compute_rollout_batch`, a step problem, `solve_steps`: `N` periods,
`N + 1` samples `x_0 … x_N`; a transcription's intervals, `N + 1` knots). A count of time
samples on a horizon `[t0, tf]`, endpoints included, is `n_samples` (`Simulator`, a
continuous or static `compute_trajectory`, `step_response`, `bode`, `nyquist`,
`frequency_response`, the LQR gain schedule, `animate_modal`: `N`
samples, `N − 1` intervals). `n_samples=100` on `[0, 1]` is thus a step of `1/99`, and
`n_steps=100` is `100` steps of `dt` (`test_simulation.py` pins each verb). A simulation's grid of
`dt` ends at `tf`: a `dt` that does not divide the trajectory shortens its last step to land there
(`[0, 0.3, 0.6, 0.9, 1.0]` for `dt = 0.3` on `[0, 1]`), the fixed-step solvers taking that
last step as it is.

**Automatic grid.** With neither `n_samples` nor `dt`, the solver is chosen first
(user choice, else `euler` for discontinuous plants, else `rk4` when a block
holds a signal over a `sample_period`, else `scipy`) and the grid
is sized to it: adaptive solvers report on `DEFAULT_N_SAMPLES = 10001` points (`simulation/time_grid.py`; a
plotting resolution — the integrator picks its own steps); fixed-step solvers
step at the automatic step, one rule wherever a fixed-step simulation picks its own step (a
continuous diagram, discontinuous loops included; a sampled loop's plant; `problem.compile(law
% dt)`), three cases in order: the `dt=` given at the simulation (and `substeps=` at a compile);
else `Δt = AUTO_DT_SCALE × τ_min` (0.1, `core/system.py`, `automatic_step_of`), `τ_min` the
smallest time constant the blocks state; else `DEFAULT_STEP`, 1 ms, when no block states
one (`τ_min = ∞`). The step is rounded down so it divides every hold period of the loop.
A block states its time constant as a plain number, written once when it is built:
`sys.solver_info["smallest_time_constant"] = τ`. A linear block writes it from its
eigenvalues (`τ = 1 / max |λᵢ|`, `fastest_time_constant`: an LTI or linearized system's `A`
and the linear catalog plants', by `time_constant()`, which a user's own state-space subclass
calls in its constructor once its parameters are set, or it states none; an observer's `A − L C`, a PID's derivative filters; an all-zero spectrum, an integrator,
states none); a catalog plant writes its own from its linearization at the nominal point by a
closed formula (the pendulum's `√((m l² + I)/(m g l))`, the cart-pole's unstable pole, the
dynamic bicycle's tire modes at rest); the drivetrain bicycle, the 3-D car and their presets
write instead ten times the largest step Euler takes stably on their tire modes at rest, a
solver hint, not a mode of the model (their standstill modes come from the slip floor); a law
with a time constant of its own writes it (`SlidingMode`'s `1/λ`). A system that states
nothing has `τ = ∞`; no plant is linearized automatically. The number is the block's as
built: `params` edited afterwards do not move it, so a model whose physics change a lot
takes a number written by hand, or `dt=` at the simulation. Two hints are derived at each
read: a diagram's, the smallest time constant its subsystems state (`∞` when none does), so a
hint belongs on the subsystem and one set by hand on the diagram is replaced; and the sample
period of a block that holds a signal (a noise source), read from its
`params`.
`StaticSimulator` shares the 10001-point default.

**Three owners of a start.** A system owns its `x0`; a diagram's `x0` is a view
stacked from its subsystems' (a read-only array; assigning a whole vector writes each slice
through to its subsystem), a sampled loop's held outputs keep their own start (`hold_x0`), and a
`SampledSystem`'s `x0` is its source's. A block's state size is fixed once built, and a
diagram's layout is computed as subsystems are added. The problem owns the plant's start (`x0`), and the
evaluator's tree holds the start of every other stateful subsystem as a leaf of one entry, by
id (`subsystem_x0.controller`, `subsystem_x0.observer`), read from the subsystem at compile; a
subsystem's own entry is its `params` and nothing else.

Solver presets: `scipy`, `scipy_stiff` (Radau at `scipy`'s tolerances, `rtol=1e-4`,
`atol=1e-7`, with `∂f/∂x` from the evaluator: forward mode on JAX, central differences on
NumPy), `scipy_max`, `scipy_ultra`, `scipy_lsoda`,
and the two fixed-step solvers, the step model's words on every tool: `euler` (the step
model's Euler rollout) and `rk4` (the RK4 rollout; auto-picked when a block holds a signal over a `sample_period`, on either backend; never from the point count). Both refuse a non-uniform grid (a shorter last step, landing on `tf`, aside), with one relative check (`atol=0`) shared with the simulator, naming `solver="scipy"` or a uniform `dt`.
**One input rule on every solver** (`Simulator.solve(u=)`, `compute_trajectory(u=)`): a sampled
input `(m, N)` is held over each sample period (`u(t) = u_k` on `[t_k, t_{k+1})`; one off the
simulation's grid is refused, naming `n_samples=` and `dt=`), and a function
of time is read where the method evaluates `f`: the stage times of RK4, the adaptive solver's own
points, the grid times of Euler (where the held sample is the same read). The automatic solver
choice never changes the input model.
`sim.last_stats` holds the solver's statistics of the latest `solve` (`nfev`, `njev`, `nlu`, an
adaptive solver's `success` and `status`), overwritten by the next one, as a planner's
`last_solution` is.

### Discontinuous closed loops

A discontinuous law (`SlidingMode`'s `sign(s)`) on a continuous closed loop sets
`discontinuous_behavior`, which diagrams aggregate; the automatic solver choice then takes
explicit Euler at `dt = AUTO_DT_SCALE × τ_min` and warns on every solve (louder when
`rk4` or a SciPy solver is forced). The reason: a diagram's flow evaluator re-solves
the feedback at every call to `f`, so RK4's four sub-steps can flip `sign(s)` and nearly
cancel, and the adaptive SciPy solvers may stall near the switching surface; the
`Trajectory` records the output grid only, so a reconstructed `controller:u` at grid states
is the start-of-interval map, not the effective dynamics over the step. Digital sliding mode
is a sampled loop: `(ctl % dt) @ plant` holds the torque between ticks, the intended semantics.

## 6. Optimization And Planning

**NLP:** `minimize J(z)` s.t. `h=0`, `g≥0`, bounds. Pure `MathematicalProgram`;
`Optimizer(program, z0=None, method=, backend=)` binds a method: `method=` names the
algorithm, `gd` and `adam` (the first-order backend, projected on the box), `l-bfgs`,
`slsqp`, `trust-constr` (SciPy's spellings), `ipopt`; the default is `method="auto"`.
**The least-squares program:** `LeastSquaresProgram(n_z=, residual=r)` is the mathematical program
`J(z) = ½ ‖r(z)‖²`, `J` derived from `r`, so every method solves it; the method `least-squares`
(`scipy.optimize.least_squares`, the box included) reads the residual and its Jacobian
(`jac_residual=`, else autodiff on JAX and finite differences on NumPy) and scales its steps by the
Jacobian's columns. With constraint rows it is of the class `constrained`.
**The scaled solve:** `Optimizer(program, scale="auto")` solves in `w = z / s` on `J̃ = c J`: the
solver reads a view of the compiled program (`evaluators/scaled_evaluator.py`), which multiplies the
derivatives by `s` and `c` and compiles nothing of its own. `s` is half the box of a variable bounded on both sides,
else `|z0|`, else 1 (an array gives the sizes); `c` makes the largest entry of `c s ∇J(z0)` 100, so
the solve does not depend on the unit of `J` (1 when `z0` is a stationary point, its gradient under
`1e-6` of the one a size away). Both are powers of two, so `z = s w` is exact, and are fixed at
construction: a new value of the parameters or of the start rescales nothing. The program,
`optimizer.compiled`, the start, the callback and the result are in the program's units; a method's own
numbers (`ftol`, `learning_rate`), its message and `raw_result` are in the scaled ones, and the
constraint rows are not scaled. The default is `scale=None`. `TrajectoryOptimizationPlanner(scale="auto")` takes one
size per state and per input, the same at every knot (1 for an unbounded one whose guess is under
`1e-3`), so a plant in watts and radians needs no
model in scaled units; `identify` solves scaled.
`backend=` is the array module the program is evaluated on (`"numpy"`, `"jax"`, default the
program's). One method table (`optimizer.METHODS`) gives each method its adapter class and
default settings; each algorithm has one implementation on either backend (SciPy and Ipopt on
the host, the first-order loop on the program's array module). The compiled program,
`optimizer.compiled`, is one class on both backends: the program's functions as given on
NumPy, JIT-compiled with the missing derivatives by autodiff on JAX. The program's class is read from its
fields (`unconstrained`, `bounded`, `constrained`) or its type (`least squares`);
`method="auto"` picks L-BFGS for the first two, SLSQP for the third and `least-squares` for the
last, and a method the class does not admit (`gd` on
constraint rows) is refused. `z0` defaults to the program's own start, `program.z0` (an exported program sets it). A program may
declare parameters: `MathematicalProgram(..., params=tree)` takes callables of
`(z, params)`, `tree` their default; `Optimizer(program).solve(params=, z0=)` takes the
solve's complete tree (`optimizer.params`: the program's numbers and the method's under
`"method"`, a copy edited), checks it once (`core.params.checked`: an unknown or a missing
path raises naming the known ones, a new shape raises) and binds it, so one compiled program is
solved for many values without a recompile; a program without `params` keeps callables of `z` alone. One evaluator
body serves both: it holds the bound tree, the JAX one passes it as a traced argument and
differentiates in `z`. **The stochastic program is the seed case**: every program is
deterministic given its parameters, the seed one of them, an integer leaf found by the key
`seed` and never a decision (`J.program` refuses a seed in `wrt`); complete trees inside, one
merge at the boundary; sizes structural (the knots `N`, the iterations `K`, a batch size are
constructor arguments, never parameters); the warm start an argument of the solve (`z0=`). The
core's sample-average export is `problem.program(controller, wrt, n_trials=, key=)`: the
draws realized once from `key` and fixed in the program, so `J` is deterministic and any
method solves it. **The native
methods** `gd` and `adam` are pure laws on the array module of their input
(`optimizers/first_order.py`: `law.init(z0) -> state`, `law.update(grad, state) -> state`, the
gradient oracle beside it, the box projection in the step). `Optimizer(program, method=,
n_iterations=K)` takes exactly `K` steps: one `lax.scan` on a JAX program, so
`solve(params=, z0=)` traces under `jit`, `vmap` and `grad` (the result then holds JAX arrays,
`success=True`, `J` the final cost), and a loop of the same steps on NumPy; no callback.
`n_iterations=None` runs to the method's tolerance `tol` on the host (`max_iterations` its cap,
Adam's update jitted when JAX is at hand, plain NumPy without it). A native method's numbers are
keywords (`Optimizer(program, method="gd", max_iterations=50, tol=1e-6, learning_rate=0.1)`);
`options=`, an external solver's dict, is refused on it. The result counts its iterations,
`result.n_iterations` (`stats["nit"]`), and `stats["method"]` names the native method. `optimizer.as_step_system(params=None)` is
the solve as a `StepSystem`: the law's state flattened (`z` first), `compute_rollout(K)` the
iterates. The failure cost of
an evaluation follows its cost's numbers: the bound of the build at the compile's numbers, one
computed for the call at other weights, and under a trace the build's (a failure cost is a step,
with no gradient). One method table
serves every solve path: `make_optimizer_backend(method, options=)` gives the method's adapter
(`adapter.solve(compiled, z0)`), so a planner's compiled program takes every method, `ipopt`
among them, as the offline `Optimizer` does.

**Planning:** `PlanningProblem` (a plain class; `problem.replace(**fields)` derives one)
owns system, sets (`X` and `U` unconstrained unless declared: `X=plant.state_box`,
`U=plant.input_box`, or a `BoxSet` over the inputs, wrapped), cost, the continuous `horizon` `T` and its start `t0` (the
simulation spans `[t0, t0 + T]`, `t0 = 0` by default; a trajectory starts there, costs, sets and
references read absolute time, the discount counts from it, the fixed grids of the
transcriptions are `t0 + linspace(0, T, N)`; a leaf of `problem.params` and of the
evaluator's tree, so `jax.grad` differentiates it), the discount rate and the failure cost
switch (below). **The boundary dials**: `X0=` is the start constraint `x(0) ∈ X0` (a
vector is its singleton; by default the start's singleton, a law's support, else the
singleton at `sys.x0`); `Xf=` the terminal constraint (a vector its singleton, a hard terminal
equality for collocation and shooting; `None` a free end); `x0=` the evaluation start, a
point or a law (by default `X0`'s point: a singleton's, a region's bounding-box centre when
finite and inside, else `sys.x0` when inside), which must belong to `X0`; the cost's `x_bar` the
objective's target. There is no goal shortcut: `problem.goal_point()` (`Xf`'s point, else the
cost's `x_bar`, else the start) is what a heuristic aims at (an initial guess's end, RRT's goal
bias, a plot's anchor); it never constrains a plan. The planners pin the start from `x0`.
A planner that needs a finite box (value iteration's grid, RRT's bang-bang) refuses an
unbounded one with the line to write. Offline entry is
`Planner.solve()` → `PlanningSolution`, one result for every planner, a frozen
keyword-only record: the `problem` it solved (a reference); the
`controller`, the block you run, always as it is — a feedback law (LQR, value
iteration in every mode, deep learning) is continuous, `controller @
plant`, and a finite-horizon law reads the time (`u = pi(x, t)`); an open-loop plan
source (trajectory optimization, MPPI, RRT) is a `TrajectorySource` `u = pi(t)`,
`controller >> plant` (`solution.open_loop`); on a step problem the law ticks with the
plant; the `record` (one
frozen dataclass per planner with `success` and a one-line `str`, its cost named by its
quantity: RRT's `path_length` beside the path's `J` on the problem, the learners' `mean_episode_cost`, the objective `J` at the
solution of trajectory optimization (and of each iterate) and MPPI, as on the `Optimizer`'s
result and in a compiled solve's `status` (`{"success", "n_iterations", "J"}`); and the
solve's wall time, `solve_time_s`, measured at the user's verb (the sweeps, the Riccati design, the search, the path-integral solve, the
optimizer's backend solve, the training; `None` on a compiled face's solve, which has no wall
clock; the neural learner's `train_time_s` beside it counts every training of the planner);
the solution's `family` names the method; the LQR's `RiccatiRecord` ends its `str` with "U ignored" when the problem's `U`
bounds the command, since the Riccati law never reads `U` (the LQR does not warn about `U`)); the
`trajectory`, one meaning: the plan an open-loop planner computed, `None` for a
feedback law; the
`cost_to_go`, always a `Field` or `None` (a `GridField` for value iteration,
the failure cost past the grid, a `QuadraticField` for `LQRPlanner`,
read `J(x)` or `J(x, t=t)`; the RL critic's `CriticField`, `J(x) = −V_w(x)` its
weights its `params`, when the training discount equals the problem's); `dt`, the
planner's own step (`None` when it has none); and `params`, the numbers solved on, a copy of the planner's complete
tree (the problem's parts it reads, `"method"`, `"seed"`), so
`planner.solve(params=solution.params)` solves it again (a solution no planner made holds the
problem's tree). One rule: what is
handed out (`controller`) is exactly what is scored and drawn — no hidden
`% dt`. Everything on the solution is the solver's own claim under its
own model — `cost_to_go` is the method's estimate, never a measurement; a
measurement comes back from the problem as its own object. A planner
computes only what its solve computes natively: scoring is a second step,
`problem.evaluate(solution)`, the one door to the judge. The law as a function is the
compiled face's, `pv.command(z, x, t)`; the solution hands out the block. The planner
mirrors its latest solution: `planner.controller` (a read-only property),
`planner.cost_to_go(x, t=None)` (the field read, a `float`), `planner.plot_trajectory`,
`planner.animate`, `planner.plot_cost`, `planner.plot_control_law` and
`planner.plot_cost_to_go`. **The planner's output is a controller, and an open-loop
planner's its plan; the script closes the loop itself** (`solution.controller @ plant`):
the solution's views run on demand, nothing stored — `plot_control_law` (the law over
the problem's box, one colour scale from its inputs), `plot_cost_to_go` (the field over
the box, anchored at the goal; its colour scale topped by the field's value past its grid,
the failure cost, when it has one), both on one written-out keyword set
(`*, x_axis=, y_axis=, [u_axis=,] anchor=, bounds=, grid_shape=, t=, [jmax=,] is_3d=,
trajectory=, title=, figsize=, renderer=, show=, ax=`) that the planners repeat as a thin call to
their latest solution (value iteration adds only `field=`, another table of its grid), a
grid planner's table drawn on the grid's own nodes unless the call asks for another mesh;
these plots, like every plot, return a `PlotResult` and the animations an
`AnimationResult` (§7); `is_3d=True` draws the surface of the field in place of the
heatmap, one figure; `plot_trajectory`, `animate` and `plot_cost` draw the
nominal trajectory when there is one, else the controller simulated once from the problem's
start through the problem's evaluator (`problem.compile(controller, dt)`, the loop the score
runs: a continuous law integrated on the views' optional `dt`, `None` the evaluator's
automatic step, and the planner's mirrors pass the planner's own `dt`; nominal parameters; a
step problem's `rollout`), titled nominal trajectory or simulation. The words keep one role
each: a planner computes a **plan**; the `(t, x, u)` that plan predicts, `solution.trajectory`,
is its **nominal trajectory**, the reference a tracking law follows; what the judge computes with the
block handed out is its **simulation**. **Nominal** means the reference without
uncertainty, as in the nominal state `x̄` and the deterministic `problem.nominal()`.
`problem.compare(VI=..., PID=pid, dt=, n_trials=, key=)` → `Comparison` (or the entries as
one dict) names the answers side by side and scores every entry (a solution, a controller,
or a given `Evaluation`) by `problem.evaluate` on the same draws and one backend (NumPy for
all when one entry does not trace), its `dt` as `evaluate` reads it (a sampled controller on
its own clock, `dt` only for a continuous one); a comparison always holds its problem
(`Comparison.problem`), every entry's evaluation and the judge's trajectories in each
evaluation (`trajectories`, one per trial: memory grows with `n_trials`);
`plot_control_law` / `plot_cost_to_go` are the overlays on one scale;
`difference(a, b)` is the paired `J_a − J_b`. `print` is the table, a framed panel titled by
the judged system, its horizon and, on several draws, the criterion and their number: each
answer read twice (`J`, goal, constraints), its nominal trajectory, cut at `t0 + T` and
scored on the judged problem by `evaluate_trajectory` without simulation (`-` for an
answer without one), beside its simulation, the block it hands
out simulated by the judge (on several draws, the judged problem's criterion first when it
is not the expectation, then `E[J]`, `σ(J)` and `max J`, and the counts).
`plot_nominal_trajectory` draws each answer's nominal trajectory (the answers without one
left out); `plot_simulated_trajectory` draws each answer's simulations from its evaluation
(one solid, several thin, fainter the more draws there are). Both use one
colour per answer and mark the judged problem by each row's signal: the horizon on every
row, the goal's extent at `t0 + T` (`Xf.bounding_box()`) on the rows of `x`, the input
limits (`U.bounding_box()`) on the rows of `u`. `LQRPlanner
(problem)` is the linear-quadratic method on a `QuadraticCost` problem: `lqr_matrices`, the
first function of `lqr.py`, lowers it to the LQR problem in its matrices, `(A, B, Q, R, S)`, at
the cost's `(x_bar, u_bar)` (`B` and `R` over the command port; the planner's
`design_matrices()` at its own operating point), then the algebraic Riccati equation for an
infinite horizon, the differential one swept from `S` over a finite horizon (the Riccati
design functions `lqr_gain_schedule`, `lqr_finite_horizon` and `lqr_trajectory` take the
cost's `S` as `S_f`, the boundary condition `S(T) = S_f`). A discounted problem
(`discount_rate = ρ > 0`) is solved as its textbook equivalent, the undiscounted problem on
`A − (ρ/2) I` (the same law, in `x̃ = e^{−ρt/2} x`), with a warning, a discounted LQR being
unusual; the poles stay the plant's, `eig(A − B K)`. Its `RiccatiRecord` holds `K`, `P`, the
closed-loop poles (success = Hurwitz) and the finite-horizon schedule. `control.design` stays
the array-in / block-out factory the planner calls.

**Horizon and the constraint set:** the horizon has one owner, `problem.horizon` — a
finite length is a finite horizon and `h` is charged at `t0 + horizon`; `+inf` or unset is an
infinite horizon and `h` is never charged (`problem.horizon_kind()`). How long to run
an infinite-horizon problem is a tool setting, `episode_length` on the evaluator and
the RL planner.
The discount rate `rho` is the problem's, `problem.discount_rate`; value iteration and the
RL planner read its per-tick `gamma` from the problem's step model, `e^{−ρ dt}` (a step
problem's own `gamma`). `X` and `U` are hard
constraints in every tool: a trajectory that leaves them is a failure. **The failure switch**
`penalize_failure` (a bool, default off: an evaluation reports the plain cost and the
facts) adds the **failure cost** to a failed or missed trajectory's `J`; `failure_cost` is that cost (a
number, `None` for the cost bound). **The cost bound** is one formula owned by the problem,
`cost_bound(horizon=None, *, discount_rate=None, dt=None, params=None)`: `g_max ∫₀ᵀ e^{−ρt} dt + e^{−ρT} h_max`
over the declared boxes for the continuous judge, and with a tool's `dt` the same maxima on its
own sum, `g_max dt Σ_{k<N} γᵏ + γᴺ h_max`, `γ = e^{−ρ dt}` (it bounds every stage,
`c_k ≤ g_max dt`), else the plant's declared ranges; always finite (`1e6` with a warning naming
`failure_cost` when no bound exists). The step model reads it at its period
(`model.cost_bound`, `model.cost_bound_over(N, γ)`), each tool over the horizon its own sum runs:
the RL environment over its episode, value iteration over its sweeps (to convergence: the
geometric limit `g_max dt/(1 − γ)`), the step problem over its `N`; on a finite undiscounted problem
the judge's integral and the three sums are one number. Trajopt and RRT keep the sets exact;
value iteration, the RL environment and the Gym bridge always charge a
failure the failure cost (`failure_cost`, else that bound), and DP treats
leaving the *grid* as infeasible too (the table has no value off its domain). The learners also
take a **training zone** (`ReinforcementLearningPlanner(training_zone=)`, the
plant's state box by default): leaving it *truncates* the episode, the critic's
value at that state standing in for the rest, because the model is not studied
there; it is a training choice, not a constraint. An exit is always a failure:
terminating without cost would reward escaping under a cost. `h` keeps its one
job: the end of a finite horizon.

**One scoring formula** (`planning.evaluation.evaluation_row`, every evaluation's): a trajectory is
integrated from `t0` to `t_end = t0 + horizon` (no event, no cut; `horizon` the problem's, or the
episode's length on an infinite one), then

```
finite              = every x_k and u_k finite
feasibility_margin  = min over the trajectory of X.margin(x_k, t_k), U.margin(u_k, x_k, t_k)   (−inf when not finite)
failed              = not finite, or feasibility_margin < 0
reachability_margin = Xf.margin(x(t_end), t_end)  reached = finite and margin ≥ 0   (Xf = None: finite)
cost                = C_N + e^{−ρ horizon} h(x(t_end), t_end),  C_N = Σ_k γᵏ c_k = ∫ e^{−ρ(t − t0)} g dt  (+inf when not finite; no h on an infinite horizon)
J                   = cost, or with penalize_failure on cost + failure_cost · (failed or not reached),
                      and cost_bound + failure_cost for a trajectory not finite
```

**A problem without a cost is a feasibility question**: the judge scores every trajectory `cost = 0`
and `cost_bound = 0`, so it reports `failed`, `reached` and their margins, and a failure is
charged only a `failure_cost` the problem is given. A planner that minimizes a cost (LQR, value
iteration, trajectory optimization, MPPI, the learners) still refuses such a problem.

**The stage cost is integrated with the state**: the evaluator's trajectory carries the running
cost `C(t) = ∫ e^{−ρ(τ − t0)} g(x_plant, u_plant, τ) dτ` beside the loop's state, by the same
scheme and substeps, read at the plant block's own state and input in the pass that computes
`dx` (a sampled loop: inside the plant's period, `SampledSystem.update_with_cost`), recorded as
the signal `"plant:running_cost"`; its last value is the trajectory's running cost, the stage costs
`c_k` of the step problem summed with their discount. `evaluate_trajectory` reads that signal when
the simulation carries it (one score) and scores a logged trajectory, which has none, by the trapezoid on its
samples. A trajectory that is not finite has both margins `−inf` and its cost scored on zeros behind a safe `where`, and with the failure
charged its cost term is the problem's `cost_bound(horizon)`, the largest cost a finite trajectory can reach
(its `1e6` fallback, unannounced, when the boxes bound no cost and the failure cost is a number): its `J` stays
finite and above that of any finite trajectory, failed or not. Its gradient is not defined (the rollout
overflowed before the `where`). One function resolves the pair every judge charges,
`failure_charge(problem, horizon)` (`planning/evaluation.py`): the failure cost and the cost
that stands in for a trajectory not finite. A trajectory whose
states stay finite while its cost overflows scores `+inf`, charged or not. A trajectory is
scored on its `plant` role; one without roles is scored as the plant's trajectory only when `x`
has the plant's `n`, `u` its `m`, and it carries no recorded signals (a logged trajectory), and a
trajectory with recorded signals and no role is refused.
`least_margins(constraints, traj)` reads, after a simulation, each named set's least margin along it
(`{"corridor": X_corr, "phi_r": U_phi}` → `{"corridor": 0.42, "phi_r": -0.03}`), a state set on
`x`, an input set on `u` at `x`; the evaluation keeps its one `feasibility_margin`, the least of
them when the sets are the members of `X` and `U`, and computes none of them.
`evaluate_trajectory(problem, traj)` scores a trajectory already held (a loop's trajectory
through its `plant` role; a logged plant trajectory without signals). **The planning problem defines
the problem**: a tool may plan or train on a modified copy of it and its record names
the modification, but the score is always the problem's. RL *trains* on `r_k = −g(x_k, u_k, t_k)
dt`, one call of the cost's `g` at the period's start (`reward="stage"`: `−c_k`, the step model's stage
cost `∫₀^dt e^{−ρτ} g dτ`, the score's), with per-step factor `gamma`; `exp(-rho t)` is not folded
into the reward (that would discount twice); its record says "trained on −g dt, evaluated on the
problem's cost". A tool's own discount (value iteration's `gamma`, RL's `gamma` with the stage
reward) is internal and consistent: the tool plans on the problem at `ρ_tool = −ln γ / dt`, the
stage integral and the step both, names it in its record, and its policy is scored at the
problem's `ρ`.

**A problem stochastic by its parts:** there is no stochastic class; where a number
goes, a law may go. `x0=` takes a point, a `Set` (the uniform law on it, the set its
`X0`) or a `Distribution` (its mean the representative `x0`, its support the default
`X0`); `distributions=` takes laws in the tree's own shape (`{"plant": {"m": Uniform([0.9], [1.1])}}`,
a block inside a diagram plant by its id); `disturbances=` takes source blocks on the plant's
ports (`{"d": WhiteNoise(...)}`; a bare law is refused, naming the fix); `criterion`
(`"expectation"` default, `"worst_case"`, or `("cvar", alpha)`, the mean of the worst `alpha`
fraction; an evaluation's `objective` is this reduction of the trajectories' `J`, and the RL planner,
which optimizes the expectation, refuses the others). `problem.is_stochastic` is read off the
parts; `problem.params` holds numbers only and `problem.distributions` the laws, the
start's law its `start_law`;
`problem.realize(key, n)` is one tree: the problem's numbers with `"x0"` of shape
`(n, nx)`, each law's leaf drawn `n` times and each random source's `seed` a trial axis of
integers (`drawn_paths()` names them); every consumer draws from its own stream, named by its
path (`child_seed(key, "plant.m")`, a source's seed by its block and the trial), so adding a
law or a source leaves every other draw unchanged, and an integer key draws on the host: the
same trials on NumPy and JAX. `realize(None)` draws nothing: every law at its mean, every seed
`None`; `nominal()` is that tree written into a copy of the problem's parts (the caller's
untouched), the random sources kept with seed `None`, their mean signal. The evaluated loop is exactly the one `closed_loop` builds with the same sources (two forms, one diagram): the source of `d` is its block `disturbance`, of `n` its `noise` (a
`Sum` on the command or the measurement when the plant has no such port), any other port's
under the port's name; its seed is the leaf `"disturbance.seed"`. An evaluation draws a seed per
trial for every random block of the loop, the problem's sources or the loop's own, even on a
deterministic problem: a block's own seed is only its default realization, never the trials' seed. The stepped
environment reads each source at `t_k` with the episode's seed, and draws the plant's laws
only: a law on another number (the cost's, a set's, the discount) is refused, naming its
path. A deterministic planner given a stochastic problem plans
from the mean start and warns; `Sys2Gym(sys, cost, x0=law)` draws each episode's start
from a `Distribution` with its `np_random` (`None`: `sys.x0`), and
`Sys2Gym.from_problem(problem, dt=)` is the Gymnasium view
(draws of `x0`, the exit rule, `h` at a finite horizon). Distributions are §4's `Distribution`.

**The problem evaluator (the second verb, `planning/evaluator.py`):**
`J = problem.compile(controller, dt=None, *, solver="rk4", substeps=None, backend="auto", episode_length=None)` closes
a controller on the plant (`controller @ plant`; a source block drives the command; a built
loop is taken when its block `plant` is the problem's system) and compiles it once. A held
open-loop plan (a `TrajectorySource` with `hold="zoh"`, the controller of RRT, RRT* and MPPI)
enters by the simulator's held-input rule on a fixed-step solver: its sample, read inside each
step, is the plant's input held over the step, as `plant.compute_trajectory(u=plan.u, dt=…)`
holds it, so the score on the plan's own `dt` reproduces the plan; the block is unchanged,
and read at every stage it would take the next sample at a step's last stage. The
controller's kind decides the loop: a continuous law runs the continuous diagram on the
grid of `dt` (omitted: the loop's automatic step, below); a sampled controller (`pid % 0.01`, a held policy, a loop on a clock) runs its
`SampledDiagramSystem` on its own base period, `dt` omitted reading it and a differing `dt`
refused, naming the period, `solver` and `substeps` its plant's integration per base period (`None`, the
automatic step; a continuous loop's `substeps` is 1 by default); a tick law (an MPC box among
them) with no clock is refused, naming the clock.
`J.params` is the simulation's tree, a copy: the loop's subsystems by id, each its own `params`; the
starts of the stateful subsystems other than the plant by id under `"subsystem_x0"`; the
problem's own leaves (`"cost"`, the sets' parameters, `"x0"`, `"discount_rate"`); and each
free input at its nominal value. **`J` holds structure and numbers only, and every verb is a
pure function of the tree it is given** (§4, rule 4): `J.trajectory(p)` is one trajectory to the
horizon on the step model, every block output recorded (`"id:port"`, the plant's input
`"plant:u"`, the role `plant`), and refuses a tree of several trials; `J.evaluate(p)` is the
`Evaluation` (a pytree record, one row per trial of the tree: `raw_cost`, `J` (the raw cost
plus the failure cost of a failed or missed trajectory), the margins, `failed`, `reached`, `x0`;
`objective` the criterion over `J`, `mean` / `std` / `worst` / `cvar(alpha)` and the three
rates), the trajectories `vmap`ped on JAX, one jitted form per layout of the trial axis; `J(p)` is
that objective, one trajectory's cost or the criterion over the trajectories, so the instance reads as the
closed loop's performance index and `jax.grad(J)(p)` reaches every gain, plant parameter,
cost weight and the start. **The draws are data:** `J.realize(key, n_trials)` is the trajectory's
tree with each drawn leaf one value per trial (a start drawn from a law, each law's leaf,
each random subsystem's seed, a float leaf read as an integer inside the simulation), the other
leaves shared, a point start among them; `key=None` draws nothing, the laws at their means
and the seeds `None`; a sweep is the same tree written by hand (`p["plant"]["m"] = np.linspace(0.5, 2.0,
50)`). `J` answers the tree it is given: a one-trial tree on a problem with laws is the trajectory at
those numbers. `solver="scipy*"` is the
adaptive integral on NumPy, `dt` its reporting grid; `"auto"` falls back to NumPy when the
loop, the cost or a set does not trace. `J.program(wrt, bounds, params=)` lowers the tuning
`MathematicalProgram` over the leaves `wrt` (dotted paths, `"controller.Kp"`) at the tree
`params`, its draws fixed in the program: the objective `J(p)`, its reverse-mode gradient on
JAX, the per-trial feasibility margin as a row when `X` or `U` is bounded and the
reachability margin when `Xf` is set; a leaf with a trial axis is refused in `wrt`, and a cost
number with one is refused where the failure is charged (its bound is one per trial). The program
holds its start, `program.z0`, and its read-back, `program.unpack(z)`: the simulation's whole tree
at `z`, one trial's, so an entry assigns to its object (`pid.params = tuned["controller"]`)
and the tree runs in `J.trajectory`. `live_plot(J, program, ...)` (`minilink.planning`) is a
progress callback `callback(z, J, t)` for `Optimizer.solve(callback=)`, the closed loop at
the iterate `z` redrawn on one live figure. **The problem's verbs** build `J`, realize the
draws, call one pure function and return a core object: `problem.evaluate(controller,
dt=None, ..., n_trials=, key=)` is `J.evaluate(J.realize(key, n_trials))`,
`problem.compare(A=a, B=b, ...)` the same per entry on one key, and
`problem.program(controller, wrt, bounds, n_trials=, key=)` is `J.program(wrt, bounds,
params=J.realize(key, n_trials))`, refusing a number a law draws. A sampled controller runs on
its clock with `dt` omitted, a continuous one on `dt`, and with `dt` omitted on the
loop's automatic step, a block and a planner's solution alike: the continuous simulator's
`Δt` (`automatic_step_of`, §5) shortened to divide the trajectory, `dt = tf / ⌈tf / Δt⌉`. A step, given
or automatic, longer than the fastest time constant `1 / max |λᵢ(A)|` of the loop linearized at
its start is announced; the step and the score are unchanged. No backend clips the law:
port bounds are information, and saturation lives inside the law or in a `Saturation`
block. A stochastic problem's verbs need `n_trials`; its draws are `problem.realize(key,
n_trials)`, one tree (above), one key per call, and each trial realizes the loop's random
blocks under that key (trial `i` is `loop.realize(child_seed(key, "trial i"))`), the same
noise on both backends for an integer key, while a deterministic problem runs each block's
own seed. The program reads the same `J` as the report: with the failure charged, its cost is a step
with no gradient, and a non-finite objective at `z0` warns once. **Scoring a
solution is an explicit second step:** a planner solves, and `problem.evaluate(solution)`
scores the controller as it is handed out, on the real plant, a continuous law still
continuous, no hold, on the loop's automatic step when the call gives no `dt`. The solution
carries the planner's own step, `solution.dt` (value iteration its
grid's `dt`, deep learning its environment's, the LQR its reporting grid `dt`, an open-loop
plan its own knots, the interpolation its planner states; `None` when the planner has
none): the planner's views read it, the judge does not; every answer is scored over the problem's horizon, one judge (an open-loop
plan shorter than it holds its last input after it ends; an infinite horizon over the
evaluator's default simulation, 10 s with its warning (rounded up to whole periods of a `dt` that does
not divide it), or over `episode_length=`); a clocked
controller on its own clock. A step problem has its own verb,
`step_problem.evaluate(controller, n_trials=, key=)`, on its model's `rollout` (each trial the
step problem's `J = Σ γᵏ c_k + γᴺ h` with the judge's margins and failure charge, an
infinite horizon over an episode of 10 units of its time, or `episode_length=`). The planner's own `J` stays in
its record, beside the measurement and never in its place. A law held over each period
of its grid is another controller, `law % dt`, scored as such:
`problem.compile(law % dt).evaluate()`, `substeps=` for the planner's own physics.

**What the gradient path is not.** Three limits of the differentiable evaluation:
- **Single shooting is not collocation.** `J.program(wrt)` differentiates one forward simulation
  of the loop, single shooting (an open-loop source's leaves, a held input): through an unstable plant over a long horizon its gradients
  explode or vanish and the landscape is nonconvex. `ShootingTranscription` and
  `DirectCollocationTranscription` stay the trajectory-optimization path; the export is an
  evaluation and tuning tool.
- **Backpropagation through the dynamics and policy gradients are complementary.** The
  evaluator differentiates through `f` and the reparameterized draws; PPO and SAC
  differentiate the log-policy score and never `f`. Short smooth horizons favour the first;
  long horizons, saturations and stiff dynamics the second.
- **Crossover margins jump.** A gain or phase margin is read at a crossover that can appear,
  vanish or switch during a descent, and an eigenvalue has no derivative at a repeated pole:
  the margins are the numbers a course reports, not an NLP objective.

**The step problem answers its own equations (`planning/step_problems.py`):**
`problem.discretize(dt, solver="rk4", substeps=1)` is the textbook's discrete-time optimal
control problem, a `StepPlanningProblem`: `x_{k+1} = F(x_k, u_k)`, `c_k`,
`J = Σ_{k<N} γᵏ c_k + γᴺ h(x_N)`, and it evaluates them itself (no second noun):
`transition(x, u, k, params=None) -> (x_next, c_k)`, one period of the plant stepped with
the input held and `c_k = ∫₀^dt e^{−ρτ} g dτ` integrated beside the state by the same scheme
(`g·dt` to the last bit under one Euler step); `terminal(x)`, `h` at the horizon's end;
`rollout(controller)` (a `Trajectory` on the ticks, its running cost the signal `"J"`,
whose last value is `J = Σ γᵏ c_k + γᴺ h`; a controller block read on its measurement port,
or a function `u = π(x, t)`), with `n_steps` (`N = T/dt`, `T` the horizon), `gamma` (`e^{−ρ dt}`), `dt`,
the sets, `cost_bound()` and `failure_cost_at()`. `params=None` reads the problem's numbers
(the plant at its mean, a discretized problem's at its origin's, the cost, `x0`, `t0`, the
discount). `compile` is the controller's verb only: `problem.compile(controller, dt=None)`
takes the controller as a required argument, and a step problem has no `compile` (`rollout`
scores a controller). A `StepPlanningProblem(sys, *, n_steps, cost, gamma, ...)` is the
native form on a `StepSystem` with a `StepCost` (`c(x, u, k)`, `h(x, k)`), its start and
sets a `PlanningProblem`'s by composition, the same methods (`replace(**changes)` among
them; a discretized problem keeps the continuous problem it samples when only its start,
its failure's price or its criterion change). Its laws are over its own tree,
`params = {"plant", "cost", the sets', "x0", "t0", "gamma"}` (the cost's numbers among
them), and `realize(key, n)` draws them into that tree as a continuous problem's does (the
start from the stream `"x0"`, each law from its path's; `sample_params(key)` one draw); its
equations read the plant at its laws' mean. A native `t0 = k₀` is a whole tick offset: tick
`k` charges `c(x_k, u_k, k₀ + k)` discounted by `γᵏ` and `h` at `k₀ + N`, and the cost bound
reads `c` and `h` at `k₀`, so a problem started at `k₀` scores as from 0 on the cost shifted
by `k₀`. The methods delegate to `StepModel` (`planning/step_model.py`), internal machinery
built on each call (nothing cached, RULES 5.6) and exported on no facade: the one evaluator
value iteration's grid (`grid.model`), the RL environment (`env.model`) and the step
problem's `evaluate` read, built once per tool by `step_model_of(problem, dt)`; a continuous problem's
model at `dt` (`StepModel(problem, dt=)`) equals its discretization's to the bit.

The pipeline (its map: [docs/pipelines.md](../pipelines.md)). Every object carries its own
parameters `p`, and they form one tree `θ = J.params`, a branch per object under its key; the plant,
cost, sets and start (or, on a stochastic problem, the distributions) belong to the problem,
and the controller closes the loop on the problem's plant at compile. The problem evaluator
is its own object: it simulates the closed loop (integrated forward from `x₀` to `tf`),
scores its `Trajectory` (the cost `J`, and the margin `m` of the trajectory to the sets, negative
when it leaves one), and returns the objective with its `Evaluation`; `J.evaluate(θ)` alone
evaluates a solution. Tuning is an optional export: `J.program(wrt)` minimizes the objective
over the chosen leaves of `θ` (dotted paths such as `"controller.Kp"`) with `m ≥ 0` as its
rows, and `program.unpack(z)` gives the tree at the tuned leaves. On a stochastic problem the
noise's seed is a leaf of `θ` like any other, and so are the distributions' own parameters;
the draws `ωᵢ` (starts, drawn parameters, block seeds) are realized from one key, the `n` trajectories
go in one `vmap`, and the criterion `C` reduces their `Jᵢ`.

**Reinforcement learning (`learning/reinforcement_learning/`):** a
policy-family planner beside DP.

`ReinforcementLearningPlanner(problem, dt=, hidden=, features=, method=, n_rollouts=,
n_steps_per_update=)` learns a neural law in pure JAX, each update on `n_steps_per_update`
control periods of `n_rollouts` parallel rollouts: `solve(n_timesteps=)` → `PlanningSolution`
(a copy of the trained block as `controller`, a `ReinforcementLearningRecord`, the critic as
`cost_to_go`, a `CriticField`, when the discounts match), `planner.controller` →
`control.neural.NeuralPolicy` (`u = u_mid + u_half · squash(MLP(z(x)))`,
weights in `params["mlp"]`, features normalized by the state box or a user
map); the learned law's trajectories with draws are
`problem.evaluate(solution.controller, trajectories=True)`. The block being trained (given as `actor=`, else built
from `hidden=` and `features=`), updated in place every learning iteration, is `planner.actor`; the plant steps trained so far,
`planner.n_timesteps`. `solve` is the one verb: each call continues the training where the last
one stopped and hands out a copy of the law at its weights (no `learn`); the law is read as
`solution.controller` or `planner.actor.action(x)` (no `predict`; a Stable-Baselines3 model is read
through the bridge's `SB3Controller`).
What the algorithm trains is an `ExplorationPolicy` (`planner.exploration_policy`): the actor's
mean action (its `actor`, the planner's) with an exploration head around it (`GaussianHead` for the policy-gradient family,
`SquashedGaussianHead` for SAC), one pytree `theta = {"mlp", "head"}`, and the methods
`sample`, `log_prob`, `entropy` and `input(a)`. Critics `ValueFunction` and `QFunction` sit
on the same features; their `value(w, x)` and `value(w, x, a)` take the weights first, the
`jax.grad` idiom, an internal exception to the one signature. One file per algorithm under `algorithms/` (`PPO`, `SAC`), each owning only its update rule and train state; three class
attributes declare the family (`on_policy`, `head_kind`, `critic_kind`). Bare JAX, no
Flax/Optax dependency. Training is quiet by default; `solve(verbose=True)` prints one line per
update.

`RolloutEnvironment(problem, dt=, backend=)` is the problem's semantics as
step functions on either backend — the step model's `transition` with the training reward `r = −g dt` (`reward="stage"`: `r = −c_k`),
the judge's failure rule at the sample (`X` at `x_{k+1}`, `U` at `u_k`; the episode ends at
the first failure, a training device) and the horizon — used by the JAX collectors, so one object owns what a training episode means (an evaluation
scores the learned law by `evaluate`, the law as it is handed out). The heads draw at a JAX
key or at a `CounterKey(seed, k)`; the collectors carry one policy seed per episode and draw
tick `k = ⌊t/dt⌋` at it. The discount is
the step model's `γ` (the problem's `e^{−ρ dt}`) unless `gamma=` overrides it, and the record (`gamma`,
`problem_gamma`) says when the two differ. The environment reads the step model only: its `N`
(an episode's ticks on a finite horizon), its `γ` and its cost bound over the episode (the
failure charge). So a `StepPlanningProblem` trains through its own step model, on its own clock
(no `dt`: a native one's period is one tick, its time the tick `t0 + k`; a discretized one's
its `dt`), its reward `−c_k`, its start and laws drawn by its `sample_x0` and
`sample_params`, no source; a discretized problem steps as its origin at that `dt` with
`reward="stage"`, to the bit. `ReinforcementLearningPlanner` trains on either problem (`dt`
defaults to 0.05 s on a continuous one, none on a step problem); a step problem's learned
law is scored by its own `problem.rollout(controller)`, the block read as its law,
which `step_problem.evaluate(solution)` reports.
Teaching demos write the observation map by hand
(``z = (cos θ, sin θ, scaled rate)``). `control.angle_features(angles, scales)`
is the same map as a helper for scripts. The action port is `u` when the
plant has one, else its single input port — so an inner loop `impedance @
arm` (input `r`) is a plant for an outer learned law; a step that leaves the
box or blows up (non-finite state) ends the episode. The learned law is a `System`:
`ctl @ plant` compiles on both backends, `linearize` / `jacobian` differentiate
through the network, and the step model (`ev.step(x, u, t, params, dt=…)` with
`params={"controller": ..., "plant": ...}`) gives gradients of a rollout with respect
to the policy weights. Official demo: `examples/drone_learns_to_fly_with_PPO.py`; the tutorial chapter is
`tutorials/advanced/04_reinforcement_learning.ipynb`. The
spatial scene names (`ReferenceTrack`, `from_waypoints`, `Scene`, `mount`,
`car_outline`, `point_probe`, the shaping helpers, `TrackCorridorOverlay`,
`plot_track`) are exported on the `minilink.planning` facade so track demos
import through the teaching surface.

**Imitation learning (`learning/imitation/`, research lane):** a policy fitted to
demonstrations, on the same problem and under the same judge as every planner.

`collect_demonstrations(problem, expert, n_episodes, dt=, folder=)` runs an expert on starts
drawn from `problem.x0` and returns the successful trajectories (inside `X` and `U`, ending in `Xf`) as
a list of `Trajectory` at the period `dt`; a warning counts the trajectories dropped. The expert is a controller `problem.evaluate`
accepts, run in closed loop, or a `RealtimeInput`, run by a person in `RealtimeSimulator`;
the game mode draws the start only and refuses random parameters and disturbances. The
recorded input `u[:, k]` is the mean over `[t_k, t_{k+1})` of the input applied, which gives an
integrator the displacement of the trajectory.

`ImitationLearningPlanner(problem, demonstrations, method=, n_steps=, n_applied=)` fits
`U ≈ π_θ(x)`, `U` the `N` inputs that followed `x`. A model is two pure functions of its weights,
`loss(theta, z, a, key)` and `sample(theta, z, key)`: `Regression` gives the mean sequence,
`Diffusion` a draw. `solve()` returns a `PlanningSolution` whose controller is on the
demonstrations' clock: a `NeuralPolicy` for a regression on one step, else a `SequencePolicy`,
a sampled diagram of two blocks. Its `predictor` gives a sequence `U` every `M dt`,
`M = n_applied`, drawn at `CounterKey(seed, k)`; its `follower` applies the next input of `U`
every `dt`. Example: `examples/new_features/car_imitates_a_driver.py`.
`validation_fraction=` of the trajectories, whole trajectories, stay out of the training, and the record's
`validation_loss` is the loss on them, printed beside the training loss. The features are the
state scaled by its bounds; without finite bounds or `features=`, a warning names the
components that lack them.

`solution.plot_control_law()` draws a random policy at one draw of the noise. The views of a
`SequencePolicy` take the solution (`learning/imitation/plotting.py`): `plot_policy_draws`
(many draws of `u_0` over one state axis; their mean and standard deviation over two),
`plot_sequence_draws(solution, x)` (the sequences from one state against time, or the plant's
open-loop paths over two state axes, beside the nearest demonstrations),
`plot_denoising_field(solution, x, axes=)` (the field `da/dφ` a draw follows) and
`animate_denoising(solution, x)`. Example: `examples/new_features/diffusion_policy_two_answers.py`.

**System identification (`system_identification/`, research lane):**
`identify(sys, trajectories, wrt, bounds=, n_steps=, starts=, hold=, substeps=, scale=, backend=)`
returns a copy of a continuous system (a plant or a diagram) whose parameters `wrt`, dotted paths as
in `J.program`, minimize `½ Σ ‖(x̂ − x) / s‖²`. The trajectories are cut into segments of `n_steps`
samples (`None`: whole trajectories); `x̂` is simulated from the segment's start `x₀`, at its own
time, under the recorded input, held (`hold="zoh"`) or linear between the samples (`hold="linear"`,
a continuous loop's `traj.of("plant")`). `s` is each state's standard deviation over the
trajectories unless `scale=` gives it. The trajectories share one sampling period, record the full
state, and are of any lengths. The start is `sys.params`; `sys` is unchanged. The decisions are the
parameters and, with `starts="fitted"` (the default), every segment's `x₀`, so the noise of its
first sample does not enter the simulation, solved from the parameters fitted over the recorded
starts; `starts="recorded"` stops there and takes that sample as exact. Warnings read the answer:
the parameters the trajectories do not separate (the null directions of the residual's Jacobian),
those whose standard deviation is large beside their value (the inverse of `RᵀR`, grown for an error
that repeats), and a fit whose error repeats from sample to sample (a poor local minimum, a drifting
sensor, an effect the model lacks). Example:
`examples/new_features/car_tires_from_a_driving_log.py`.

**Trajopt:** `TrajectoryOptimizationPlanner` → transcription → NLP →
`PlanningSolution` whose controller is a linear `TrajectorySource` of the knot
inputs (the transcriptions integrate a linear input between knots, so
`controller >> plant` replays the plan). `TrajectoryOptimizationRecord.success`
means *the returned plan satisfies the program constraints to
`feasibility_tol`* — nothing else: an iteration-limit stop on a feasible plan
is not a failure, a solver that reports convergence on an infeasible plan is,
and the solver's own flag stays in `message` / `stats`. The worst equality
residual / inequality margin / bound violation are recorded on the record, with the
solve's whole account (`optimization_result`, the per-iteration `history` of a
`solve(record_history=True)`, `solve_time_s`, `step_time_s`); the planner keeps only the
diagnostics `last_program` and `last_optimizer` (RULES 2.4). A user's verb (`Optimizer.solve`,
`planner.solve`) always times the backend solve it wraps and fills `solve_time_s`; the
machine-side solves (the compiled face's `pv.solve`, the fixed-iteration pure solve) are traced,
have no wall clock, and leave it `None`.
**I-level constructors** take flat kwargs
(`n_steps=…`, `transcription="direct_collocation"`, `backend=…`) like `Simulator` /
`Optimizer`; teach demos pass `transcription=` explicitly. Tier-2 still accepts a
`Transcription` instance. Offline
`solve` always rebuilds a fresh
`MathematicalProgram`. A transcription's program, one body on NumPy and JAX, declares the problem's tree it reads: `x0` (the start's residual when `X0` is the start's singleton),
`t0`, the plant's, the cost's, `discount_rate`, and each set it reads as margins by role
(`X` and `U` when not lowered to the decision bounds, a non-singleton `X0`, `Xf`; a box in the
bounds is structure, not a leaf). Two routes replan from new numbers, a new start among them:
offline, `planner.solve(params=p, guess=prev)` with the new `p["x0"]` builds each call; in real
time, `pv = planner.compile()` then `pv.solve(p, z)`, which the MPC uses, compiles once and never
for new numbers (`params` is `None` or the complete tree, checked, an unknown or a missing path
raising and naming the known ones). Carrying the
tree stays under 2× the compile, the solve and an evaluator call of the same program with it
frozen (the bicycle MPC is the check). Every transcription's objective is the
problem's, discounted from `t0`, `Σ dt/2 (w_k g_k + w_{k+1} g_{k+1}) + w_N h`,
`w_k = e^{−ρ(t_k − t0)}`. The interval count
`n_steps` (`N`, `N + 1` knots) is a planner flat kwarg (or lives on a custom transcription's
options); the time grid is
`t0 + linspace(0, problem.horizon, n_steps + 1)` for a finite `horizon`.

**A planner's four kinds of argument** (every planner alike):
**structure**, what a change of rebuilds (the grid, the transcription, `n_steps`, `dt`,
`method`, `backend`, the stopping rules `n_iterations`, `max_iterations` and the
tolerances), a constructor keyword read back as an attribute; **numbers**, what a sweep, a
tuning loop or `jax.grad` varies without a rebuild (the problem's leaves, the method's numbers:
a native law's `learning_rate`, a discount `gamma`, MPPI's `temperature`, RRT's `goal_bias`;
the `seed`), given as flat keywords and held in `planner.params` (`params["method"]`),
taken per call by `solve(params=…)`, the complete tree edited (a method number the tree
leaves at its value is derived again on the solve's problem, one it changes is given); **an external solver's knobs** (SciPy `maxiter`,
`ftol`; Ipopt's), the dict `options=` passed through untouched, never in `params`; and
**workflow** (`verbose`, `callback`, trajectory optimization's `live_plot`, `record_history`
and RRT*'s `history_stride`), keywords that change what is shown, never what is computed:
`verbose=False` on every planner's `solve` (where a method has no progress of its own to show,
`verbose=True` prints the record), `callback` a callable or a list of callables wherever
there is one (`Optimizer.solve` included), `show=` on every plot. The constructor
takes the first three kinds; the workflow is a keyword of the verb, `solve` (and `solve_steps`,
with its `params=`, where it exists), as on `Optimizer.solve` and `compute_trajectory`, and travels as arguments
down to where it is read, never as planner state. A planner rebuilt for a sweep (`planner_at`,
`build_kwargs`, `rebuilt_on`) inherits no display: `solve(params=…)` hands its own workflow keywords to the
rebuilt planner's `solve`. Value iteration rebuilds its grid with the grid's own options
(`StateSpaceGrid.rebuilt_on`: `precompute`, `precompute_backend` and the grid's build report),
as `gamma=` does. The compiled face's `pv.solve(params, z0)` takes none: it stays pure,
silent and free of plots. There is no settings record on a planner. The RL planner's
`solve(params=)` trains a planner rebuilt there from its seed, its weights from their
initial draw.

**The compiled face**:
`planner.compile(backend=None)` gives `pv`, the planner's solve as functions of `(params, z)`:
`z` is the transcription's decision vector with the origin `t0` appended (`pv.n_z`);
`pv.params` the tree (`planner.params`: **one shape for every planner**, the problem's
leaves the plan reads, `"method"` the method's numbers (a native law's `learning_rate`, `b1`,
`b2`, `eps`; MPPI's `temperature`, `noise`, `alpha`; the RL planner's `gamma` and its
algorithm's and optimizer's numbers; `{}` for a host method, whose name and tolerances are
structure) and `"seed"` (`None` for a method that draws nothing); the method's name is a
constructor option); `pv.initial(params)` the default guess packed;
`pv.solve(params=None, z0=None) -> (z, status)` (`params` `None` or `pv.params` edited:
`pv.params` returns a copy, so an MPC holds one tree and sets its `x0` and `t0` each tick); `pv.shift(z, t)` the knot rows re-read at
`t + offset`, the tail held; `pv.command(z, x, t)` the input at `t`; `pv.prediction(z, t)` the
planned `(x, u)` (collocation); `pv.solution(z, params, status)` the host-side
`PlanningSolution`; `pv.pack(guess)`; `pv.program`. A native method with `n_iterations=K` (a
planner keyword, forwarded to its `Optimizer`) on a box-bounded JAX program (single shooting
with an input box) makes `pv.solve` pure: `jit`, `vmap` over starts, `grad`. The face keeps no
last solution; `planner.solve()` stays the offline verb (callbacks, history, live plot, the
report) and keeps `last_solution` for its shortcuts only (`plot_trajectory`,
`animate`, `plot_cost`, `controller`, `cost_to_go`, RULES 2.4); no solve and no tool reads it. Single backend-native
transcription classes; no parallel JAX transcription types. A transcription reads the
plant as `f(x, u, t, plant)` (`plant_function`), in the program and in the read-back of
its trajectory: NumPy transcriptions read the compiled evaluator's `f`.
**JAX transcriptions** embed `problem.sys.f` directly in the NLP (not the
evaluator's `f`). `backend="direct"` calls `system.f`
uncompiled (escape hatch). A `MathematicalProgram` carries the native backend of
its callables in its `backend` field, and the `Optimizer` compiles with it by
default.

**RRT / DP:** the four kinds of argument above — keywords on
`RRTPlanner` / `RRTStarPlanner` / `DynamicProgrammingPlanner`, read back as
attributes, their numbers in `params["method"]`. Keep fundamental seams explicit
(`extender`, `StateSpaceGrid`). The textbook DP setup
`DynamicProgrammingPlanner(problem, x_grid=, u_grid=, dt=)` builds that grid
itself (`grid=` for a custom one), and `solve()` then pins saturated
cost-to-go cells to `out_of_bound_cost`, `J > (1 − tol) INF` with `tol` relative (`1e-6`),
their action the one nearest the nominal input (`clean_infeasible=False` keeps the raw
table; `clean_infeasible_set(tol)` reruns the pass with another tolerance). A
callable `out_of_bound_cost` has no single saturation level, so it leaves the table as
solved.
`ValueIterationRecord.success` means the sweeps converged to `tol` (a finite
horizon, and `solve_steps`, always succeed); the record carries `mode`
(`"infinite"`, `"finite"` or `"receding"`; whether the sweeps reached `tol` is `converged`), the sweep count, the last cost-to-go change
and the tables themselves (`record.J` and `record.pi` by node, the ones the plots read;
`record.history` per recorded sweep; a finite horizon's stages in `record.schedule`).

**Dynamic programming** (`planning/dynamic_programming/`): offline dynamic programming on a
continuous plant. A `StateSpaceGrid` discretizes the `PlanningProblem` — grid *extent*
comes from the sets' bounding boxes (so it stays finite), grid *validity* from
the sets (`contains` on NumPy, `margin >= 0` on the JAX precompute, so `X = bounds & free`
works on both); `grid.X` and `grid.U` are the boxes it spans. The grid reads the problem's
step model (`grid.model`): the successors are one period of the plant, forward
Euler by default (`x_next = x + f(x,u,t)·dt`; the grid's `solver="rk4"` otherwise; the time
step `dt` lives on the grid, not on `System`), and the backup's stage cost is the model's
`c = ∫₀^dt e^{−ρτ} g dτ` integrated by the same scheme (`g·dt` to the last bit under Euler),
the discount the model's `γ` and the failure cost its rule; a `StepPlanningProblem` (a grid world)
solves on its own step and stage cost, its grid built without a step (the planner's `x_grid=` and `u_grid=` need no `dt`). `DynamicProgrammingPlanner` runs value iteration backward, and the problem's horizon
picks the mode of `solve` (LQR's rule): an infinite one sweeps until the change per sweep
falls under `tol` (not an error bound on `J`: with `γ < 1` the bound is `γ·tol/(1 − γ)`);
a finite one (`horizon = T`, `N = steps_of(T, dt)`, or a step problem's `n_steps`) runs
exactly `N` sweeps and keeps every stage forward in time, `J_0 … J_N` (`J_N = h`) and the
laws `π_0 … π_{N−1}`, stage `i` at `t_i = t0 + i dt` (`record.schedule = (t, J, pi)`,
refused past 1 GiB of tables, the failure cost summed over the `N` steps). `solve_steps(n_steps)`
is the receding `n_steps`-step law: `n_steps` sweeps, the last table used at every time. The
`PlanningSolution`'s `controller` is the `LookupPolicy` of the greedy table (on a finite horizon
a schedule: stage `i` for `t_i ≤ t < t_{i+1}`, a float tick a hair short of `t_i` counted in
it, and stage 0, the full-horizon law, outside `[t_0, t_N)`: past the horizon the
stationary law approximated without a second solve) and its `cost_to_go`
is `J` as a `GridField` on the grid (`J(x, t)` on a finite horizon, the stages read
linearly in `t`; `grid.field(J)`: read by the planner's interpolation,
the failure cost `out_of_bound_cost` past the grid, the edge held when that cost is a
callable; `planner.cost_to_go` reads it). The Bellman backup is `Q = G + γ J_next(x_next)` on
an admissible pair (its input in `U`, its successor in `X`) and `Q = G`, the penalty alone, on
any other, then `J = min_u Q` and `π = argmin_u Q`: the
`method="loop"` engine writes it in the body of its double loop, the reference written for
teaching, and the table engines write the same three lines on their tables, each reading the grid its own way at the successors (SciPy's
interpolator on NumPy, `map_coordinates` with the in-bounds mask on JAX, zero off the grid);
the three agree (the raw tables, `J` and `pi`
as action ids by node, are `solution.record.J` and `solution.record.pi`); out-of-domain
transitions are charged a finite `out_of_bound_cost`, or, when it is a callable, its cost `out_of_bound_cost(x_next, t)` at each
such transition's successor. Three interchangeable
backward steps share this workflow: `method="loop"` (per-node Python, the reference),
and the table method (`method="table"`, the default) on `backend="numpy"` (vectorized over
the precomputed lookup table, the default) or `backend="jax"` (the same backup as one jitted `lax.while_loop` with `map_coordinates` until the change falls under `tol`, a fixed count
of sweeps (a finite horizon's `N`, stacking the stages, or `solve_steps`) one `lax.scan`, on
tables built by one `table_by_chunks`, a chunked `vmap`, so the plant and cost must be
JAX-traceable; linear/nearest only, a nearest tie read at the lower node on both backends). The JAX
engine lives in `dp_jax.py` and the progress reports in `progress.py`, so `dp.py` reads as the
textbook algorithm. `precompute` trades the `(N,A,n)`
successor table for per-sweep recomputation (memory vs time-varying support); a precomputed
grid also freezes the running-cost table, so a time-varying `f` or `g` needs `precompute=False` and a
finite horizon, where both backends build the tables of each stage at its own time. `planner.controller` is a `LookupPolicy` (a static `System`; a variant with another
`interpolation` is built directly, `LookupPolicy(grid, pi, interpolation="nearest")`, with the
stage times on a finite horizon, `LookupPolicy(grid, pi_stages, t)`);
`planner.evaluate_policy(controller)` gives the cost-to-go `J^π` of any fixed law, a
`GridField` on the planner's grid and numbers (`J_pi(x)` reads it,
`planner.plot_cost_to_go(field=J_pi)` draws it). A grid passed to the planner is built on the problem's own `X`
and `U` (the same objects, a `problem.replace(...)` copy included; another problem's sets are
refused), so the loop and table engines and the policy evaluation read one owner.

**Spatial scene** (`planning/spatial/`): two domains — **workspace** `p ∈ ℝ²/ℝ³` and
**state** `x`. On W: hard `Shape` obstacles and soft `WorkspaceField` sources live in
`Scene` (`obstacles`, `workspace_fields`). On X: a `Field`'s `value(x)` fuses the robot
placement with scene queries (`clearance_field`, `cost_field`). Export separately —
`clearance_field(body)` for collision (hard `Set` or barrier `CostFunction`) and
`cost_field(body)` for terrain (soft `CostFunction` or hard band via
`as_set(upper=...)`). The field's `value(x)` is a **scalar** (min clearance, max
density over body probes). **Collision reuse:** frameless geometry (`disc`,
`car_outline`, `point_probe`) binds to the **planner** plant with
`mount(geometry, on=sys, frame="body")`; world probes use ``sys.tf(x,u,t)[frame]``
via :func:`~minilink.core.kinematics.apply` — the same FK as rendering. Frameless
geometry: :func:`~minilink.planning.spatial.collision.disc`,
:func:`~minilink.planning.spatial.collision.point_probe`,
:func:`~minilink.planning.spatial.collision.car_outline`. A soft obstacle cost shapes the
clearance with `quadratic_hinge` or `inverse_barrier` (`core/shaping.py`). Compose at
`PlanningProblem`: `X = bounds & free`, `cost = base + w * terrain`. A scene's numbers are
leaves of the tree of every set and cost built from it, under `"scene"` in the field's tree
(`problem.params["X"]["FieldSet"]["field"]["scene"]["obstacles"]["Sphere"]["center"]` for
`X = box & scene.clearance_field(body).as_set()`), so an obstacle moves by an edit of the tree.
A workspace field holds its body's system too, under `"system"`, so its probes follow that
system's numbers: a body mounted on the plant is another path of the plant (rule 2), and a
link length's edit, law or gradient at `plant` moves the clearance.

**Reference track** (`core/geometry/paths.py`, `planning/spatial/track.py`): workspace centerlines
from waypoint polylines via `from_waypoints` (default `kind="polyline"`; `closed=True` adds the
segment back to the first waypoint and wraps the arc length round the loop, a structural
switch held on the path, not in its `params`; `path.at(s)` is the point at arc length `s`,
`path.tangent(s)` its unit tangent; the distance has a zero derivative on the path itself,
the guarded norm of `core/backends.py`, so a trajectory that starts on its line has a gradient;
`resample(waypoints, spacing, closed=)` evens the waypoints' arc-length spacing, the one
`circuit_waypoints` takes), wrapped in
`ReferenceTrack(path, half_width)`. Same export pattern as obstacles —
`distance_field(robot).as_cost(shaping=quadratic_excess)` for soft path following,
`corridor_field(body).as_set(lower=0)` for a hard tube. Probe semantics match
clearance (subtract body radius). Compose with obstacles:
`X = bounds & scene.clearance_field(body).as_set() & track.corridor_field(body).as_set()`.

**Workspace cost raster** (`plot_cost_field` in `planning/spatial/plotting.py`, a heatmap or with `is_3d=True` a surface,
sampling its costs on a `grid=` of workspace points): rasterize shaped ``FieldCost`` terms
at workspace points ``p = (x, y)`` with a **point probe** body (heading-independent).
Build viz costs with ``mount(point_probe(), on=sys)``; MPC may still use ``car_outline``.

**Search / RRT** (`planning/search/`): `RRTPlanner(Planner)` owns the invariant loop and
sources every concern from the problem — collision `problem.X.contains` (optional
orchestrator `edge_resolution` densification along edges), goal region `problem.Xf` (a ball
written as one, `Xf=BallSet(goal, tol)`; a singleton or no `Xf` is refused), its goal bias
toward `problem.goal_point()`,
free-space sampling from `problem.X` (direct `Set.sample` or rejection from the bounding box of `X`), dynamics `problem.sys.f` — so the system stays pure. After
`solve()` (at most `max_iterations` sample-and-extend iterations), `reached_goal` and `solution_node` report success vs
best-effort fallback (`return_best_effort`). The two swappable pieces are an injected
`TrajectoryExtender` (`propose(from, toward, problem, rng) → Iterable[Edge]`:
`KinodynamicExtender` forward-integrates controls, `SteeringExtender` connects exactly
via a `SteeringFunction` including `DubinsSteering`) and a `metric(a,b)` callable
(nearest-neighbour distance). Every system is an ODE, so an `Edge` always carries real
`(t,x,u)`; `solve() → PlanningSolution` with a held (`hold="zoh"`)
`TrajectorySource` as its controller and a `TreeSearchRecord`. `RRTStarPlanner` extends the attach step
with near-neighbour parent selection and cost-based rewiring (`Tree.rewire`,
`Tree.propagate_cost`); `Edge.cost` is the edge's own cost and `Node.cost_to_come` the sum
of them from the root. With
`optimize_after_goal`, the search continues after the first goal connection until
the best path length (the record's `path_length`; a live step's and a snapshot's
`best_cost_to_come`) stops improving for `convergence_patience` extensions (the record's
`converged`); `solve(record_history=True)` keeps the snapshots in the record's `history`,
and `animate_convergence` replays the latest solution's tree growth and path refinement.
`solve(callback=…)` takes a callable or a list of callables and hands every successful
extension to each (a `TreeSearchIteration`), each hook filtering for itself; the live figure is
one such hook, `LiveSearchPlot(every=1, pause=…, after_goal_only=False, ax=None)`, exported on
`minilink.planning`; the `nearest_method` setting
selects brute-force or a SciPy ``cKDTree`` for Euclidean nearest queries.

## 7. Graphics And Benchmarks

Facades delegate to `graphical/`. Time plots: `signals=("x", "u", "block:port")`.

**Plots.** A plot builds a description of its figure and draws it:
`plot_x(...)` is `draw(x_figure(...), renderer=, show=, ax=)`. The description lives in
`graphical/figure.py`, exported on `minilink.graphical` (not on the root): a `FigureSpec`
is a title and a grid of `Panel`s read row by row (`n_cols`, `share_x`, `figsize`); a
`Panel` holds its labels, limits, `x_log`, `y_ticks`, `equal_aspect`, `is_3d`, `legend`
(a bool: a legend when a layer is labelled; matplotlib places it in the panel where it fits
best, and on a figure it draws itself whose panels share the time axis (`share_x`) gathers
the labels of every panel that asks into one legend beside the panels, given axes left as
they are; Plotly draws one per figure, beside the panels when they share the time axis,
none when no panel asks; each label once, its key at full opacity whatever its trace's)
and an ordered tuple of layers, of seven kinds: `Trace` (a polyline or a point set, NaN
breaking a line, `fill=True` closing and filling it), `RefLine`, `Note`, `Heatmap`,
`Contour`, `Surface`, `Arrows` (quiver or stream). The objects are frozen; a colour is a
CSS name or a hex code, and a `Trace` with `color=None` takes the renderer's colour cycle.
A field enters a layer only when a plot of the library needs it; no renderer keyword passes through, and a finish one library alone offers is the
caller's own call on `result.figure` or `result.axes`.

`draw(spec, *, figsize=None, renderer="matplotlib", show=True, ax=None)` draws with
`figure_renderers/matplotlib.py` or `figure_renderers/plotly.py`. Matplotlib is the
reference: it draws every plot, and overlays are its own. Plotly draws a figure of its own
from the same description, every layer kind, as closely as it can; a renderer is one module
with one function that draws a description, and nothing else in the library names a drawing
library.
Those two, the animation renderers, the show and save steps and the matplotlib-only
figures (the grid and line animations, the live figures, the colour maps) are the only
modules that import a drawing library; the search plot builds its animation and live frames
as data, and graphics import no planning module for them. Every drawing verb (`plot*`, `animate*`, `render`) writes its keywords out, its own first,
then the standard ones it takes, keyword-only and in one order: `renderer="matplotlib"`,
`show=True`, `ax=None`. Every `plot_*` takes the three, with `figsize=None` just before
them (the plot's own size, in inches, unless one is given), and returns one `PlotResult`,
annotated; `plot_diagram`, a Graphviz graph, takes `show=` (and its own `expand=`) without
`renderer=` and `ax=`. A trajectory drawn over a field
has one look on every plot: a black path, a green dot at its start, a red star at its end,
named "trajectory". An axis label writes its unit in brackets (`Time [s]`,
`Magnitude [dB]`).
`tests/unittest/test_plot_contract.py` checks these rules on the source.

- **The record:** `PlotResult(renderer, figure, axes, spec)`. `figure` is the drawn figure
  (matplotlib's or Plotly's; Graphviz's graph), `axes` matplotlib's `Axes` for a one-panel
  figure and a list in panel order for several, `spec` the description this call drew. On a
  record matplotlib did not draw (a Plotly figure, a Graphviz diagram, a description alone)
  `axes` holds nothing and says so by name when it is read, indexed or passed as `ax=`. It does not unpack into a pair. `.show()` shows it as `show=True`
  does; `.save(file_name)` writes it in the format of the extension and returns the path
  written (matplotlib any format it knows, a `.png` without an extension; Plotly an `.html`
  page, the default, or an image through kaleido; Graphviz `.pdf`, the default, `.svg`,
  `.png`); a suffix that is no format of the renderer is part of the name (`"step_0.5"` writes
  `step_0.5.png`). Saving is that one call, on the record.
- **`renderer=None`** draws nothing: the record holds `spec` alone, for tests and for grids
  assembled from descriptions.
- **Composition, `ax=`:** matplotlib axes, one `Axes` or a list of them for a multi-panel
  plot; a drawn plot's are its `result.axes`. The plot draws its layers on them. It sets a
  title or a label only where the axes has none, and a figure title only on a figure its
  panels fill and that has none. On empty axes it sets its limits unless the caller set its
  own; on axes that already show something, or that share an axis with axes that do, it
  widens the view to hold its limits and never shrinks it. A plot without limits of its own
  leaves a fixed view as it is. Its log scale, ticks, aspect and grid are applied as on a
  figure of its own, and its colours are its own: two plots of one kind on shared axes
  share their colours.
  Refused by name, before anything is drawn: a plot's record in place of its axes, another
  number of axes than panels, a 3-D plot on 2-D axes or a 2-D one on 3-D axes, a second
  colour bar on axes whose image or mesh carries one, and any `ax=` with
  `renderer="plotly"`. The grid and line animations take axes the same way. A record's `spec` describes what its
  own call drew: a figure drawn on by several plots is not described by one record.
  Several plots as one description, drawn once on any renderer, is
  `overlay(spec, layers_by_panel)` (`graphical/figure.py`) on descriptions built with `renderer=None`.
- **`show=`** is a yes or a no, `True` by default: a plot shows the figure it makes. `False`
  is strict, in a script, a console and a notebook alike: the figure is shown by its
  record's `.show()`. On axes it is given a plot only draws, whatever `show` says: that
  figure is its owner's to show.

```python
first = scene.plot(show=False)
track.plot(ax=first.axes)                  # the track on the scene's axes
first.show()
first.save("circuit.pdf")
```

**Where a figure is shown.** `show=` takes `True`, `False`, `"inline"` or
`"window"`. One resolver, `resolve_show(show, renderer)` in
`graphical/common/environment.py`, decides for every plot, animation and diagram
(`tests/unittest/test_show.py` enumerates its table). `show=True` goes to:

| Renderer | Script, terminal IPython | Jupyter | Colab |
| --- | --- | --- | --- |
| matplotlib | its window (blocks in a script) | inline with the inline backend; another backend shows it its own way | inline |
| plotly | a browser tab | inline | inline |
| meshcat | the browser viewer | inline, a self-contained page | inline |
| pygame | its window | its window | refused by name |
| graphviz | the vector PDF in the system viewer | inline SVG | inline SVG |

- **Shown at the line that draws it,** in code order: in a notebook a figure is displayed at
  its call, and an inline matplotlib figure is then closed, so a cell with a diagram, an
  animation and a plot shows each once, in that order. A matplotlib figure built and not
  shown is closed too where the inline backend would show it at the cell's end; its
  record's `.show()` still displays it, and a figure on the caller's own axes is left to
  the caller. The records display nothing as a cell's last expression. A change made after
  the call starts from `show=False`, then `.show()`. A window shows its own figure alone,
  and a bare script blocks on that figure until it closes.
- **Nowhere to show:** `show=True` shows nothing where the place cannot show it (a
  non-interactive matplotlib backend such as Agg, Linux without `DISPLAY` or
  `WAYLAND_DISPLAY`); an explicit `"inline"` or `"window"` there is refused by name, and so
  is pygame without a window (its off-screen driver counts as one).
- **`MINILINK_HEADLESS=1`** (any value but empty or `0`) shows nothing, explicit places
  included: the switch of the test suite, the demo and notebook runners and CI.

**Animations.** Every animation returns an `AnimationResult` with `.show()` and
`.save(file_name)`. `render`, `animate` on a system, a sampled loop or a planner, and
`animate_modal` take `renderer=` and `show=True`; `animate_modal(mode="all")` returns a list
of records, and `render(x, u, t)` a record of one frame. The DP and search animations
(`animate_cost_to_go`, `animate_control_law`, `animate_search`, `animate_convergence`, on
the module and the planner) are drawn with matplotlib alone: they take
`interval=`, `renderer="matplotlib"` (any other refused by name), `show=` and `ax=`, as a
plot does. The record holds the renderer and its clip; its `figure`
and `animation` are properties of the clip: `figure` is matplotlib's or Plotly's figure or
Meshcat's viewer (`None` on pygame); `animation` matplotlib's `FuncAnimation` or Meshcat's
`Animation` (`None` on Plotly, whose frames sit in its figure, and on pygame). The clip is
built on first use, so a record made with `show=False` starts no Meshcat viewer until it is
shown or saved. `.save` writes matplotlib's `.gif` (the default; one palette of 256 colours
for the whole clip when it holds the clip's colours, else one per frame) or a video through
ffmpeg
(`.mp4`), any other suffix refused by name, and Meshcat's and Plotly's self-contained
`.html` page; a pygame record has nothing to save and refuses by name.

Matplotlib, Plotly and Meshcat always play a clip; pygame, which has none, draws the frames
live. Meshcat keyframes rigid poses (and the camera's slide, below), and turns
geometry that changes (`Arrow`, `TorqueArrow`, the MPC trail and horizon, sampled
trajectories) into a flipbook: one page per run of frames with the same geometry, each shown
by a `visible` track. The clip, the saved page and the inline view are frame-accurate; their
size grows with the number of distinct geometries. In 3-D, polylines are thin ribbons
(matplotlib dash and width), not 1-pixel WebGL lines.

An animation or a live scene builds the system's kinematic geometry once, when it opens
(a Gym environment again at each `reset`), and draws the same primitives in every frame; `tf` and `get_dynamic_geometry` are read at
each frame. The kinematic geometry is drawn first, the per-frame geometry over it.
In a flat matplotlib view the grid and the ticks lie under every shape.

The live paths (`game`, `RealtimeSimulator`, the tuning program's `live_plot(J, program)`, `LiveSearchPlot`,
the trajectory-optimization live plot) are sessions, not records: they draw as they run and
take `renderer=` or `ax=` where they draw into a figure.

**Diagrams.** `plot_diagram(sys, *, show=True, expand=True)` lays the blocks out with
Graphviz and returns `PlotResult(renderer="graphviz", figure=<Digraph>)` (`spec` is `None`,
and `axes` holds nothing and says so by name); a graph takes no `renderer=` or `ax=`. Shown at the call: inline SVG in a notebook,
elsewhere the vector PDF in the system viewer (written to a per-user temp folder, named by
the diagram and a short hash of its source). `.save("loop.svg")` writes the format of the
extension (`.pdf`, `.svg`, `.png`; a PDF without one). Without Graphviz the diagram is
skipped with a warning and the record holds no figure.

**Inspect (`core/inspect.py`).** One text layout for textbook objects:
line 1 is `{TypeName}, …` identity tokens; further lines are two-space
indented `label: value`. One rule places each text: `core/inspect.py` writes the core
objects' (`System`, `Trajectory`, sets, distributions, costs including sums and quadratic
weights, fields) and the layout helpers, and `inspect_text` reads any other object's own
`str`; a tool band's object writes its text beside its class with those helpers
(`PlanningProblem`, a stochastic one with its laws and criterion, `PlanningSolution`,
`MathematicalProgram`, `Optimizer`, `OptimizationResult`, `Simulator`), so the core printer
imports no tool band. `print(obj)` and IPython `_repr_pretty_` read the same text; an
object without one prints its `repr`. The LaTeX summaries follow the same rule
(`latex_inspect` reads an object's own `_repr_latex_`).
Subclasses may append a deep block after the hub summary (`LTISystem`
matrices, `TransferFunction` `G(s)`, `StateObserver` gain and poles).

**Notebook-rich repr.** A bare last expression on a `System` prefers
`_repr_mimebundle_`: `text/plain` inspect plus `image/svg+xml` diagram
when Graphviz is available; `_repr_svg_` remains for SVG-only consumers.
Optional `_repr_latex_` on `LTISystem`, `QuadraticCost`,
and `MathematicalProgram` renders the textbook equation shape (not the
callable bodies). Optimizer `verbose=True` frames the same inspect lines
inside the solve panel (`core/reporting.py` rules).

Plotly under the `full` extra.

**Camera:** plain `camera_*` hints on `System` resolve to a 4×4 matrix
(`camera_matrix`) each frame via `resolve_camera_from_hints`; pass
`animate(camera=…)` for a constant matrix or callable override. One contract
for all renderers. `camera_scale=None` (the `System` default) means **auto-fit**:
the `Animator` frames the bounding box of everything drawn, fixed over the
whole animation (`fit_camera_to_frames`, margin 1.15; backdrops such as
`ground_line` and `Plane` and force glyphs such as `Arrow` are excluded via
`primitive.camera_fit = False`), so a plant whose
`params` change keeps a sensible view; a numeric `camera_scale` frames the
scene yourself. Meshcat consumes the same matrix: the mouse orbit of its viewer
is anchored at the origin, so the target is honoured by sliding the drawn world
(with the viewer's grid and axes) until the target sits there, and the eye sits
on the view-out side at the `T[3, 3]` distance (elevation capped at the
viewer's default); orbit, pan and zoom stay with the mouse, and the
clip keyframes the slide alongside the bodies. One backdrop hint sits
beside the camera's: `scene_grid=False` hides the viewer's ground grid and axes
(an underwater or open-sea scene); the flat renderers ignore it.

The benchmarks live in repo-root `benchmarks/` (`python -m benchmarks`, its
scenarios, comparisons, committed values and host baselines) — outside the shipped
package, importing minilink like an external user, and not a public contract.
