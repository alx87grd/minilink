# Consolidating the internals of minilink: an independent review

**What it is:** the report of an independent reviewer (2026-12-03), asked where the internals
of the library can be consolidated and simplified while every user-facing feature stays. It
was briefed with the code and the rules, not with an agent's conclusions, and told not to
repeat [surface-review.md](surface-review.md), which covers what to drop.  
**Written against** release `0.4.0`: a name or file the core simplification has since merged, moved or removed is cited as it was (CHANGELOG, "Unreleased").  
**What it is not:** a decision. Nothing here has been applied; every change to a public name
or behaviour below is the maintainer's.  
**Where it sits:** an input of the consolidation (TODO §1.12), beside
[surface-review.md](surface-review.md) and [consolidation.md](consolidation.md).

Read-only review of minilink at commit `c705f3b6` (`dev-alex`). No library code or test was
run, no merge was written and no baseline was captured: every line saving below is an
estimate from reading both sides, not a measured result.

## 1. Summary

The headline first: about **1,500 to 1,900 lines** can go without losing a feature, out of 82,200 library lines (experimental tier excluded). That is about 2 percent. The internals are not broadly duplicated; the duplication is concentrated in a few places. The largest single block of "forwarding" code (about 500 lines of plotting and analysis verbs that write their keywords out) is a recorded ruling of 2026-11-19 and is not counted.

The five biggest opportunities:

1. **The four animation renderers each rebuild the same shape geometry.** Matplotlib, pygame and Plotly each hold an `isinstance` ladder over the ten drawing primitives that recomputes the same box corners, rod endpoints and circle points. Giving each primitive one "wire in my own frame" method removes about 450 to 550 lines. Looks only, no numbers.
2. **Each trajectory-optimization transcription is written twice, once for NumPy and once for JAX.** The JAX constraint helpers are already plain Python that works on NumPy arrays; only three lines are truly JAX-specific. One program per transcription removes about 400 lines, and removes three places where the two backends have already drifted apart. Medium risk, numbers can move at rounding level.
3. **The rate-input bicycle and the drivetrain bicycle copy five output methods from the dynamic bicycle**, differing in four lines, while the parent already has the hook that makes the copies unnecessary. About 105 to 215 lines. A readability call for the maintainer.
4. **The compile machinery for step diagrams repeats the continuous one.** Two operation records, two plan records, two plan builders and two compile skeletons with the same fields. About 120 lines at low risk; up to 200 more as an unproven lead.
5. **Two exact class twins and one triple loop:** the fixed-step Euler and Runge-Kutta solver backends (about 115 lines), and three chunked JAX table builders in value iteration (about 85 lines). Both byte-identical, low risk.

Concepts that disappear: the second (NumPy-only) transcription path and its `stack_constraints` helper; one of two fixed-step solver classes; two of three chunked builders; the step-only plan and operation records; the optimizer's `METHODS` table, adapter keys and the evaluator compiler module; three per-renderer geometry ladders; one Meshcat transform twin; about nine modules with a single importer; about a dozen twin helper functions.

Separately, [consolidation.md](consolidation.md) section 8.5 already inventories about 490 lines of unused leftovers. The ones checked are still present (listed in recommendation 8), but they are not counted in the total.

## 2. How it was measured and what was read

**Measurement.** Three scratch scripts on Python's syntax tree gave:

- Size: 82,202 lines without the experimental tier, of which 47,421 code, 13,292 docstrings, 15,851 blank, 5,638 comments. By package: planning 19,637; core 17,989; graphical 14,088; dynamics 11,444; analysis 3,956; control 3,588; simulation 3,433; learning 2,931; optimization 2,695.
- 336 functions whose body is one forwarded call (2,243 lines). The largest holders: `core/facades/plotting.py` 366 lines, `planning/planner.py` 129, `core/facades/analysis.py` 121, `planning/problems.py` 115, `planning/results.py` 97.
- 348 validator functions (names starting `require_`, `check_`, `validate_`, `coerce_`), 3,146 lines. Largest: `planning/problems.py` 227 lines in 20 functions, `planning/evaluator.py` 171 in 15, `core/wiring.py` 157 in 15, `core/params.py` 131 in 9.
- 60 lazy imports commented "A real cycle", 15 of them in `core/facades/simulation.py` and 9 in `core/facades/plotting.py`.
- Functions with the same name in several modules, and near-identical bodies by text similarity.

**Read in depth (both sides of each claim):** the three transcriptions and `transcription.py`; `optimization/mathematical_program.py` and `optimization/optimizer.py`; the trajectory-optimization planner (lines 150 to 550); `core/compile/plan.py`, `compiler.py`, `evaluators/diagram.py`, `evaluators/discrete.py`; the four animation renderers' primitive code and `primitives.py`; `simulation/solvers/rk4_fixed.py` and `euler_fixed.py`; the chunked builders in `dp_jax.py` and `discretizer.py`; `planning/step_model.py` and `planning/evaluation.py`; the two bicycle files; `planning/plotting.py` and `planning/dynamic_programming/plotting.py`; `core/facades/simulation.py`; `planning/step_problems.py`.

**Rules read:** CONSTITUTION, RULES, surface-review.md, consolidation.md section 8, DESIGN §7 (the plotting contract).

## 3. Recommendations, ranked by payoff over risk

### 3.1 One fixed-step solver backend instead of two

- **What and where.** `minilink/simulation/solvers/rk4_fixed.py` (103 lines, `RK4SolverBackend`) and `euler_fixed.py` (87 lines, `EulerFixedStepSolverBackend`).
- **Evidence.** The two classes are the same code except the string `"rk4"` or `"euler"` passed to the step body and the count of function evaluations per step (4 or 1). Inside each class, `integrate` and `integrate_forced` differ only in whether the input sequence is `None` or `u[:, :n_steps].T`. The only users are `simulation/simulator.py` lines 401 to 405 and `tests/unittest/test_simulation.py` lines 354 to 382.
- **Proposed shape.** One file, one class `FixedStepSolverBackend(solver)` with `evaluations = {"euler": 1, "rk4": 4}[solver]`; `integrate` calls `integrate_forced` with no input sequence.
- **Stays identical for users.** `Simulator(solver="rk4")` and `solver="euler"`, every trajectory, the reported evaluation counts.
- **API change.** Internal only (two test imports change).
- **Lines removed.** About 110 to 120.
- **Risk.** Low. **Numbers:** should be byte-identical; a seeded baseline is cheap and worth having. **Confidence:** high.

### 3.2 One chunked builder for the JAX value-iteration tables

- **What and where.** `build_jax_sa_chunks` and `build_jax_node_chunks` in `minilink/planning/dynamic_programming/dp_jax.py` (lines 376 to 449) and `StateSpaceGrid.build_xnext_jax_chunks` in `discretizer.py` (lines 598 to 658).
- **Evidence.** All three run the same loop: compile a vectorized kernel for the full chunks, run the short last chunk without compiling, copy into host arrays, print progress on an interval. They differ in the kernel and the shape of what comes back.
- **Proposed shape.** `chunked_vmap(fn, indices, *, interval, verbose, prefix, unit)` returning the stacked result; each caller keeps its kernel and its reshape.
- **Stays identical.** The tables, the progress text, memory behaviour.
- **API change.** Internal only.
- **Lines removed.** About 85.
- **Risk.** Low. **Numbers:** byte-identical expected; baseline the tables. **Confidence:** high.

### 3.3 Each drawing primitive describes its own wire once; the renderers stop rebuilding it

- **What and where.** `minilink/graphical/animation/renderers/`: `MatplotlibCanvas.draw_primitive` (328 lines), `PygameCanvas.draw_primitive` (176 lines), `PlotlyRenderer._trace_for_primitive` (144 lines) plus its helpers `_pad_points`, `_transform_points`, `_circle_points`, `_box_vertices`, `_plane_vertices`, `_line_arrays_from_edges` (about 90 lines), and `bounding_points` in `graphical/animation/primitives.py` (lines 717 to 786).
- **Evidence.** Each is a ladder over Point, CustomLine, Arrow, TorqueArrow, Circle, Sphere, Plane, Rod, Box and ExtrudedPolygon that rebuilds the same local geometry and applies the same homogeneous transform. The box corners with the table of twelve edges are written three times (matplotlib lines 330 to 353, pygame 221 to 244, Plotly's `_box_vertices` and `_BOX_EDGES`). The rod endpoints `[[0,0,0],[0,-L,0]]` are written three times, and a fourth time in `bounding_points`. Circle points three times. The plane outline twice. Matplotlib additionally writes every plot call twice, for two and three dimensions. `ExtrudedPolygon` already shows the target shape: it has `vertices_local()` and `edges()`.
- **Also in Meshcat** (`meshcat_renderer.py`): `update_primitive` (lines 893 to 947) is an exact twin of `_rigid_effective_transform` (950 to 997), about 50 lines, since an update is `path.set_transform(_rigid_effective_transform(...))`. `set_geometry` (704 to 854) repeats the same material block six times. `_primitive_key` (621 to 702) is an 82-line ladder that a generic key over the primitive's own fields would replace.
- **Proposed shape.** In `primitives.py`:
  ```python
  class Box(Primitive):
      def wire(self):                 # local frame
          return corners, BOX_EDGES   # points (8, 3), segments (12, 2)

  def world_wire(primitive, T):       # one transform, one place
      points, segments = primitive.wire()
      return (T @ homogeneous(points).T).T[:, :3], segments
  ```
  Each renderer then draws "a set of segments" once and keeps only what is truly its own: the filled circle patch for a 2-D circle or sphere, the point marker, the two-part torque arrow head.
- **Stays identical.** Every primitive class and its constructor, every renderer and backend name, what an animation shows.
- **API change.** Internal only.
- **Lines removed.** Matplotlib 328 to about 90; pygame 176 to about 70; Plotly 234 to about 90; Meshcat about 150; `bounding_points` about 30; about 80 added in `primitives.py`. Net about 450 to 550.
- **Risk.** Low to medium. Looks only: a box may become one line object where it was twelve. Whether the layered-frames code in `matplotlib_frames.py` counts artists per primitive was not checked; that has to be checked before starting. Needs the graphics visual checklist, not a numeric baseline. **Numbers:** none. **Confidence:** high on the duplication, medium on the exact saving.

### 3.4 The bicycle variants use the hook the parent already has

- **What and where.** `minilink/dynamics/catalog/vehicles/dynamic_bicycle.py`: `BicycleDynRate(DynamicBicycle)` redefines `speed`, `slips`, `grip`, `imu` and `ltr` (lines 899 to 1005, about 105 lines). `drivetrain_bicycle.py`: `DrivetrainBicycle` repeats the same five (lines 274 to 401).
- **Evidence.** Against the parent's versions (lines 250 to 356) the rate variant differs in four lines: `u_in = xp.asarray(u)` becomes `x[6:8]`, and `delta = u[1]` becomes `x[7]`. `ltr` is identical. The parent already defines `wheel_rate_and_steer(self, x, u)`, documented as "overridden by the rate variant", and the override at line 1040 returns `x[6:8]`. The drivetrain copies add two cosmetic differences (`xp.array` against `xp.stack`, `params["tire"]["f"]` against `self.tire_params(params)`).
- **Proposed shape.** In the parent's output methods the unpack beat reads `u_in = self.wheel_rate_and_steer(x, u)`; the subclasses drop their copies.
- **Stays identical.** The plants, their ports, their outputs. These are output equations, not `f`.
- **API change.** Internal only in signature, but **this is the maintainer's readability decision**: RULES 7.8 says a plant's equations stay on that plant's page, and also allows a base class "when one class truly is the other". The rate variant already inherits `f`'s structure through the same hook, which is the argument for.
- **Lines removed.** About 105 for the rate variant, up to about 110 more for the drivetrain.
- **Risk.** Low for the rate variant, medium for the drivetrain (it is less sure every difference there is cosmetic). **Numbers:** should be identical; baseline both plants' outputs. **Confidence:** high for the rate variant, medium for the drivetrain.

### 3.5 One program per transcription, written once for NumPy and JAX

- **What and where.** `minilink/planning/trajectory_optimization/direct_collocation.py` (636 lines), `shooting.py` (543), `multiple_shooting.py` (165), `transcription.py` (300).
- **Evidence.** The NumPy side builds closures of `z` with the numbers closed over: for direct collocation `transcribe` (52 to 97), `dynamics_residual` (402 to 421), the boundary and terminal constraint adders (423 to 498), `add_path_constraints` (500 to 541), `objective` (543 to 562); the same set in shooting (50 to 96, 346 to 510) and multiple shooting (42 to 86, 143 to 165). The JAX side builds the same closures of `(z, params)`: `transcribe_jax`, `jax_objective_and_defects`, `jax_constraints` in each file, plus `knot_margin`, `state_margins`, `input_margins` (direct collocation 593 to 630).
  Four facts make one path possible: the JAX margin helpers are already plain list comprehensions with `native_concatenate`, so they work on NumPy unchanged; `trajectory_cost` already dispatches on the array module; `program_params` is already used by both sides; and `NumpyMathematicalProgramEvaluator.call(function, z, params)` already accepts programs of `(z, params)`. The only lines that are truly JAX are a `jax.vmap` of `f` over the knots (direct collocation line 334), a `jax.vmap` of the Runge-Kutta step (multiple shooting line 131) and a `jax.lax.scan` rollout (shooting line 230).
- **The two sides have already drifted**, which is the strongest reason to act:
  - NumPy shooting adds state-margin rows for any state set, the whole space included (line 448); JAX skips the whole space.
  - NumPy direct collocation lowers any set's bounding box into variable bounds (`decision_bounds(boxes_only=False)`); JAX uses true boxes only.
  - NumPy uses the compiled `f` with the nominal plant parameters; JAX calls `problem.sys.f(x, u, t, params["plant"])`.
  - The `"direct"` backend escape exists on NumPy only; `require_initial_guess` is defined twice; `reconstruct_result` takes `params` in one transcription and not in the other.
- **Proposed shape.** The program is written on `(z, params)` with `xp`, and `transcription.py` gains two small backend helpers:
  ```python
  def over_knots(fn, *arrays, xp):   # jax.vmap on JAX, a column loop on NumPy
  def scan_knots(step, x0, inputs, xp):   # jax.lax.scan on JAX, a loop on NumPy
  ```
  The NumPy `MathematicalProgram` is built with `params=program_params(problem)`. `stack_constraints` goes; `stack_parametric` stays.
- **Stays identical.** The planner's constructor and options, the three transcription names, both backends, NumPy without JAX installed (CONSTITUTION invariant 5). The equations read better, not worse: the defect and the cost are each written once.
- **API change.** Internal, with one visible effect: a NumPy program on `planner.last_program` gains `params`. Choosing which side wins each drift point above is a small behaviour decision for the maintainer.
- **Lines removed.** About 400 (direct collocation about 180, shooting about 170, multiple shooting about 70, less about 30 for the helpers).
- **Risk.** Medium. **Numbers:** can move at rounding level, and visibly where the drift points are resolved; a seeded baseline of every transcription on both backends comes first. NumPy shooting currently uses the compiled evaluator's rollout; its speed has to be measured against `dev` before and after. **Confidence:** high that it is feasible, medium on the exact saving.

### 3.6 One operation record, one plan record and one compile skeleton for continuous and step diagrams

- **What and where.** `minilink/core/compile/plan.py` and `compiler.py`.
- **Evidence.** `StateOperation` (116 to 150) and `StepOperation` (199 to 213) have the same fields, with `f_func` against `step_func`. `ExecutionPlan` (155 to 195) and `StepExecutionPlan` (217 to 231) differ in `state_ops` against `step_ops`. `execution_plan_from_order` (265 to 295) and `step_execution_plan_from_order` (298 to 323) are twins. `compile_diagram` (141 to 252) and `compile_step_diagram` (255 to 324) share the same timed-print skeleton. `SampledDiagramEvaluator` overrides `step`, `tick` and `outputs` (`evaluators/discrete.py` 438 to 460) only to pass `t0` through. `require_params` is identical in `diagram.py` line 198 and `discrete.py` line 296. There are three trace checks (`check_plan_traces`, `check_sampled_plan_traces`, `check_subsystems_trace`).
- **Proposed shape.** One record with a `func` field, one plan with an `ops` field, one `plan_from_order(diagram, order, stateful, func_name)`, one shared compile skeleton, and the step evaluator's three methods accept `t0` so the sampled overrides disappear.
- **Stays identical.** `sys.compile(...)`, the three evaluators, their numbers. The continuous `DiagramEvaluator` and its NumPy in-place fast path are not touched.
- **API change.** Internal only.
- **Lines removed.** About 120.
- **Risk.** Low to medium (compile is central; the regression gates apply). **Numbers:** byte-identical expected; baseline. **Confidence:** medium to high.

### 3.7 One table for optimizer methods, validated once

- **What and where.** `minilink/optimization/optimizer.py` and `optimization/evaluators/compiler.py` (80 lines).
- **Evidence.** `METHODS` (lines 65 to 69) is `PRESETS` copied once per compile backend, so `preset_of` can never fail on a valid backend. A method name is validated in `method_for` through `require_method`, again in `make_optimizer_backend` (`require_method`, `require_named_method`), then in `preset_of`. `PROGRAM_CLASSES["unconstrained"]` and `["bounded"]` are the same tuple. `adapter_of` is a three-branch string dispatch on a key stored in the preset. `compile_program_evaluator` is a two-branch factory with one caller. `require_gradient` exists in `optimizer.py` line 614 and `first_order.py` line 470; `box_of` in `first_order.py` and `evaluator.py`. Outside the module, only `method_params_of` and `NATIVE_METHODS` are imported (by the trajectory-optimization planner), so the tables are free to change.
- **Proposed shape.** One table from method name to adapter and defaults; validation once in `method_for`; the evaluator factory folded into the base evaluator module.
- **Stays identical.** `Optimizer(method=...)`, every method name, every default.
- **API change.** Internal only.
- **Lines removed.** About 60 to 80, and three concepts.
- **Risk.** Low. **Numbers:** none expected. **Confidence:** medium to high.

### 3.8 A batch of exact twin helpers

Each pair below was confirmed by reading or search; one owner each, the other imports it.

- `unique_term_id` (`core/costs.py` 753) and `unique_id` (`core/assembly.py` 466): identical bodies.
- `caller_stacklevel` in `analysis/frequency.py` 575 and `core/options.py` 16.
- `_import_pygame` in `pygame_renderer.py` 26 and `simulation/realtime/pygame_input.py` 413.
- `require_integer_key` in `planning/evaluator.py` 1384 and `planning/problems.py` 1179 (same test, different message).
- `require_mechanical_plant` in `control/robotic.py` 422 and `control/modelbased.py` 269; `require_manipulator` in `control/robotic.py` 428 and `arms.py` 1012.
- `require_initial_guess` in direct collocation and shooting; `require_members` in `core/sets.py` and `core/geometry/shapes.py`; `require_params` in the two compile evaluators.
- The racecar skin's own `rpy_matrix`, `axis_rotation`, `origin`, `join` beside `core/kinematics.py`.

API change: internal only. About 150 lines. Risk low, no numbers, confidence high.

The already-inventoried unused leftovers confirmed still present: `resolve_standard_feedback`, `numbers_key`, `split_by_radius`, `signal_stack_figsize`, `camera_eye_position`, `bounding_radius`, `stiff_tires`, `frozen_at`, and `graphical/diagrams/export.py` (an exporter interface with one backend).

### 3.9 The step-problem score uses the same judging formula as the continuous one

- **What and where.** `step_evaluation` in `minilink/planning/step_model.py` (lines 428 to 456) and `score_run` in `planning/evaluation.py` (196 to 239).
- **Evidence.** `score_run` documents itself as the formula every evaluation reports: finite check, margins to the state and input sets, failed flag, reaching the target, the failure charge. `step_evaluation` recomputes all of it; only the raw cost differs (a discounted sum against an integral).
- **Proposed shape.** Split `score_run` into the facts and the charge; both callers use them:
  ```python
  facts = judged(problem, x, u, t, t_end, params)
  return charged(raw_cost, facts, failure_cost, bound)
  ```
- **API change.** Internal only. **Lines removed.** About 30; the gain is one owner for the formula.
- **Risk.** Low to medium. **Numbers:** should be identical; baseline both problem kinds. **Confidence:** medium to high.

### 3.10 One description of a value or law slice

- **What and where.** `minilink/planning/dynamic_programming/plotting.py`: `field_figure` (466 to 488) and `value_surface_figure` (491 to 507), against `cost_to_go_panel` (381 to 393) and `cost_to_go_surface` (396 to 409) in `planning/plotting.py`. `require_history` and `require_planar_path` are each defined twice.
- **Proposed shape.** One `slice_figure(sys, x_level, y_level, Z, x_axis, y_axis, *, vmin, vmax, cmap, title, is_3d, layers)`.
- **API change.** Internal only. **Lines removed.** About 45. **Risk.** Low, looks only. **Confidence:** medium to high.

### 3.11 The two step-simulation runs share their setup and their plant block

- **What and where.** `StepSimulation.compute_trajectory` (329 to 453) and `compute_rollout` (455 to 562) in `minilink/core/facades/simulation.py`.
- **Evidence.** Same setup (stepped view, compile, rollout inputs, recorded names), an identical "plant role" block (433 to 439 and 542 to 548) and the same trajectory construction.
- **Proposed shape.** One helper `plant_roles(plant_op, signals)` and one shared setup.
- **API change.** Internal only. **Lines removed.** About 25 to 30. **Risk.** Low. **Confidence:** high.

### 3.12 Fold modules that have one importer into that importer

`graphical/colormaps.py` (15 lines), `core/compile/evaluators/static.py` (42) and `dynamic.py` (85), `graphical/signals/matplotlib_backend.py` (72), `graphical/animation/renderers/timing.py` (59), `planning/spatial/grid.py` (59), `graphical/animation/grid_animations.py` (63), `analysis/discretization.py` (33). Few lines saved; eight fewer files to know about. Deleting or moving files is on the "ask first" list in AGENTS.md, so this is **the maintainer's decision** even though no public name changes if the import paths are not documented. Risk low. Confidence medium: importers were counted inside the library, not in the teaching or workbench repositories.

### 3.13 The solve report prints the objects instead of formatting them again

- **What and where.** `TrajectoryOptimizationPlanner.print_solve_preamble` (387 to 428) and `print_solve_report` (541 to 583) in `planning/trajectory_optimization/planner.py`, about 85 lines of raw `print`.
- **Evidence.** The problem, the program and the solve record each already have a `__str__`, and `Optimizer` already prints its own lines.
- **Proposed shape.** The panel prints `problem`, `program`, `record` and one timing line.
- **API change.** **Public: maintainer's decision.** The text printed under `verbose=True` changes, and the teaching repository calls `.solve(` with `verbose` eleven times.
- **Lines removed.** About 60. **Risk.** Low. **Confidence:** medium. The simulation panel in `simulation/sim_reporting.py` stays, by RULES 4.7.

### 3.14 Lead: a shared base for the continuous and the step planning problem

- **What and where.** `minilink/planning/step_problems.py`: `StepPlanningProblem` holds a `PlanningProblem` as `self.parts`, forwards nine properties to it (107 to 141), and has its own versions of `realize` (238 to 266), the `params` setter (201 to 221), `replace` (157 to 187), `failure_cost_at`, `sample_x0` and `sample_params`.
- **Why a lead.** `step_problems.py` was read in full but `problems.py` only outlined, so the twins are compared by signature and docstring, not line by line.
- **Proposed shape.** A common base holding "the start, the sets and the laws", about 100 lines saved.
- **API change.** **Public: maintainer's decision.** This is a core object's shape and needs the two-independent-reviewers procedure. Risk medium to high.

### 3.15 Lead: the step-diagram evaluator as the sampled evaluator at one rate

`SampledDiagramEvaluator.port_signals` (616 to 643) and `next_from_signals` (645 to 681) reduce to the step versions (306 to 337) when the rate divisor is one and nothing is held. A full merge would remove up to about 200 more lines. What blocks it: the step plan keeps nested step boxes as leaves, while the sampled plan flattens the diagram, and `compile_step_diagram(flatten=True)` raises `NotImplementedError`. Unproven; medium to high risk; internal. Do recommendation 3.6 first and decide this afterwards.

## 4. Examined and recommended to leave

- **The explicit keyword forwarders** in `core/facades/plotting.py`, the `Planner` mirrors of `PlanningSolution` views (`planning/planner.py` 158 to 284), and `core/facades/analysis.py`, about 500 lines: ruled 2026-11-19 and held by `tests/unittest/test_plot_contract.py`. One cost worth knowing: a default such as `grid_shape=(51, 51)` now lives in three places, and `planning/plotting.py` depends on them agreeing.
- **`DoublePendulum` and `TwoLinkManipulator`** (identical `H`, `C`, `g`), the planar aircraft, drone and rocket, `Pendulum` and `OneLinkManipulator`: plant equations stay on each plant's page (RULES 7.8).
- **`GeneralizedMechanicalSystem` and `MechanicalSystem`**: two textbook pages; the surface review covers their fate.
- **The controllers' repeated laws** (PID, impedance, sliding mode in `f` and `ctl`): a textbook law in each method is not a helper (RULES 7.8).
- **The loop, table and JAX versions of value iteration in `dp.py`**: an implementation ladder is not duplication (RULES 7.2).
- **The continuous `DiagramEvaluator`** with its in-place NumPy fast path: not merged with the step evaluators.
- **`core/exports.py`** and its lazy facade: 53 lines, one small function.
- **The two figure renderers** (matplotlib and Plotly): one description and two drawers by design.
- **Validators in general**: no shared mechanism is hiding there; they are specific refusal messages. Only the named twins shrink.
- **`simulation/sim_reporting.py`**: kept by RULES 4.7.
- **The vehicle skins** (about 2,000 lines): drawing content; only the small kinematics helpers duplicate core.
- **The reinforcement-learning algorithms**: each `update` reads as its chapter. Outlined only, not read in depth.
- **The matrix kernels in `analysis/linear.py` beside the verbs in `frequency.py` and `time_response.py`**: taken from consolidation.md; not re-read.

## 5. What was not verified

- **Nothing was run.** No test, no demo, no baseline, no timing. Every "byte-identical expected" is a reading judgment, and every line count is an estimate.
- **Not read in depth:** the bodies of `planning/evaluator.py`, `planning/problems.py`, `core/params.py`, `core/wiring.py`, `core/closed_loop.py`; the reinforcement-learning planner and algorithms; `planning/search/`; `planning/spatial/plotting.py`; `graphical/port_map.py`; the model-predictive-control visualization; `path_integral.py`; `first_order.py`; the sampled system and sampled diagram modules; the analysis package; the body of `dp.py`; the Meshcat flipbook code. These hold about a third of the library, and more twins may sit there, especially among the 35 validators in the two planning files.
- **DESIGN was not read.** A contract written there could rule out a shape proposed above, most likely for recommendations 3.5, 3.6 and 3.14.
- **Tests' dependence on internal names** was checked only for the solver classes. Other merges may need test imports updated.
- **Callers in the teaching and workbench repositories** were checked only for `BicycleDynRate` and the `verbose` solve calls.
- **Whether the layered-frames matplotlib code depends on how many artists a primitive creates** (recommendation 3.3).
- **The speed of NumPy shooting** after recommendation 3.5.
