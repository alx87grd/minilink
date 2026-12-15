# Open design questions for the maintainer

The design questions that wait for the maintainer: the architecture, the API and its naming, the
vision, and what affects performance. Details, versions, process, tests and demos are not here:
they sit in their workboard rows, marked **[ask]** when they wait for the maintainer's go
([TODO.md](../plans/TODO.md)'s header gives the grep that lists them). Known defects are in
[KNOWN_ISSUES.md](KNOWN_ISSUES.md).

A ruling the maintainer takes updates the doc it changes (DESIGN, ROADMAP, TODO or the plan
doc it shapes) in the same change; the commit message carries its why. It then leaves this
file. The core's architecture is of record: the v0.3 rulings and the v0.4 rulings of
2026-11-04 to 2026-11-11 live in DESIGN and RULES. Open here: three small names the API
settlement (PR #139) left, three questions on the car ladder, four on the architecture, one on the vision and one toward v1.0.

## The API

### Three small names the API settlement left
- **Context:** the API settlement before the demo rebuild (PR #139, merged 2026-11-11) logged
  names it did not touch, because no ruling listed them; each is a public name, so each
  waits for you. They are small and independent; the rebuilt demos would meet the last.
  1. `StepDiagramEvaluator.block_input(path, x, u, k)`, a public method of the compiled
     evaluator (DESIGN §4, one test, the MPC drawing helper): it reads a subsystem's input,
     where ruling 1 made "subsystem" the word for a system placed in a diagram.
  2. `TrajectoryOptimizationPlanner.transcription_options()`, the verbose print's line: it
     names the option records the settlement deleted (the transcription now takes
     `n_steps=` itself) and returns `{"n_steps": N}`; its only caller is the print.
  3. The planners' `compile(backend=None)` (trajectory optimization, MPPI): `backend` stays
     positional (the MPC calls `planner.compile(backend)`), where `System.compile(*, backend=)`
     is keyword-only.
- **Options**, per name:
  1. `block_input` → `subsystem_input` (one library caller, one test), or kept as is.
  2. `transcription_options()` → `transcription_numbers()`, folded into the print (no method
     left), or kept as is.
  3. `compile(*, backend=None)` keyword-only, as the system's (two callers in the MPC), or
     kept positional.
- **Recommendation:** rename 1 and make 3 keyword-only (one word, one shape per idea,
  RULES 2.7 and DESIGN §4); fold 2 into the print, since nothing else reads it.
- **Blocks:** nothing; each is one commit with its callers, no alias.
- **Answer:**

### The 3-D car's rear axle: locked, or an open differential?
- **Context:** the 3-D car (`SuspensionCar3D`, the last rung of the car ladder) drives both rear wheels at one rate `w_rear`, a locked axle (ruled
  2026-11-11). Measured on the built car against the drivetrain bicycle with the same numbers,
  steady yaw rate at a steer of 0.01 rad, 5 and 15 m/s: 65 % of the bicycle's on the default
  car, 79 % on the off-road preset, 88 % on the formula preset. The two rear tires slip against
  each other and resist the yaw, like about 1 m more wheelbase on a 2 m car. The reduction test
  passes because it narrows the track to 0.3 m. So "the two rungs are the same car" and "a
  planar MPC drives the 3-D car" do not hold at the default track.
- **Code, today and under option 1:**
  ```python
  # Today: both rear wheels at the axle's rate (suspension_car.py)
  w = (vx_w[0] / r_f, vx_w[1] / r_f, w_rear, w_rear)
  # Open: each rear wheel at its own rate, w_rear their mean
  w = (vx_w[0] / r_f, vx_w[1] / r_f, w_rear + 0.5 * dw_rear, w_rear - 0.5 * dw_rear)
  ```
- **Options:**
  1. *An open differential by default.* Each rear wheel turns at its own rate, the drive torque
     split evenly; `w_rear` stays the axle's mean rate, so the first nine states keep their
     meaning (plan §4 already designs for it). The 3-D car then reduces to the bicycle at any
     track. Costs: the two rates are either two more states, or solved from the even torque
     split inside `f`.
  2. *Keep the locked axle,* and say in the class docstring and the tests that the car steers
     less than the bicycle, with the numbers above. Costs nothing; the model-mismatch study
     starts with a mismatch that is not the suspension's.
  3. *A `locked_axle=` option,* open by default. Both behaviours, one more structural switch.
- **Recommendation:** option 1: it is what makes the 3-D car the bicycle's limit, which the
  ladder promises.
- **Blocks:** the planar-controller-drives-the-3-D-car demo, and the presets' final numbers.
- **Answer:**

### The public face of the car's parts
- **Context:** the tires, the springs and the terrains are parts a car is built from. Three
  small inconsistencies, each a public name or call:
  1. tires and springs take their numbers at construction (`BrushTire(mu=1.6)`); terrains do
     not (`Bumps()`, then `car.params["terrain"]["amplitude"] = 0.8`);
  2. the parts are imported from their modules
     (`from minilink.dynamics.catalog.vehicles.terrain import Bumps`), which the demos'
     import check allowlists; the cars come from `minilink`;
  3. `TerrainBlock` (ruled: "also exported as a static block") has no car port to wire to:
     no car outputs its contact positions or takes ground heights.
- **Options,** per item:
  1. `Bumps(amplitude=0.8, wavelength=30.0)`, as the tires; or kept.
  2. the parts on `minilink.catalog` beside the cars; or kept in their modules.
  3. a `contacts` output on the 3-D car for the block; or the block waits for a diagram that
     needs it; or kept as it is.
- **Recommendation:** constructor numbers on the terrains and the parts on `minilink.catalog`
  (one way to build a car, one import line); the block waits.
- **Blocks:** nothing; each is one commit.
- **Answer:**

### Three small points the car ladder's review left
- **Context:** the independent review of the car ladder (PR #141) raised three points that
  change a public signature or name, so each waits for you. They are small and independent.
  1. *Where `t` sits on the bicycles' hooks.* To read a road that changes with time, the
     review added the time of the call as an optional last argument:
     `compute_tire_physics(v, u, params, q, t)`, `contact_friction(q, params, t)`,
     `generalized_d(q, v, u, params, t)`, `rear_wheel_ground_torque(v, w, delta, params, q, t)`.
     On the 3-D car it sits before `params`, as on `f`: `contact_forces(x, t, params)`. The
     trailing form keeps the project folders' positional calls working; those rungs
     therefore still read the
     road at `t = 0`.
  2. *The numbers and the command limits written twice.* The 3-D car is a model of its own,
     so the 23 default numbers it shares with the drivetrain bicycle, `bound_commands`,
     `commands`, `power` and the command ports are written on both classes, source-identical,
     held together by a test.
  3. *Two new method names:* `set_numbers(numbers)` (a preset's numbers over the car's own,
     the command limits and the rest state following) on `DrivetrainBicycle` and
     `SuspensionCar3D`, and `rest_state()` on the 3-D car.
- **Options,** per point:
  1. `t` before `params` everywhere (CONSTITUTION, 'One signature'), with the project folders'
     calls changed in the same commit; or the trailing form kept and stated.
  2. One `DRIVETRAIN_PARAMS` constant read by both cars, as `PUBLIC_RACECAR_PARAMS` is, and
     `bound_commands` as one module helper; or each model's numbers kept on its own page.
  3. The names kept; or others of your choosing.
- **Recommendation:** `t` before `params` everywhere once the project folders move to the
  private repository (the consolidation); the shared constant for the numbers, since a
  number has one home, the equations staying on each page; the two names kept.
- **Blocks:** nothing.
- **Answer:**

## The architecture

### Does the planning framework get a package of its own?
- **Context:** `minilink.planning` is the largest package (18 864 lines, the core is 17 585;
  measured 2026-12-09). A third of it is not a planner: the 13 files at its top level (7 329
  lines) are the
  framework every planner shares: the problem (`problems.py`, `step_problems.py`,
  `step_model.py`), the evaluation (`evaluator.py`, `evaluation.py`, `comparison.py`), the
  solution record (`results.py`), the planner base class and its helpers. The algorithms sit
  beside it in four subpackages (`trajectory_optimization`, `dynamic_programming`, `search`,
  `spatial`). CONSTITUTION §1 names `PlanningProblem` and `PlanningSolution` as a foundation
  beside `System`, and the RL planner in `minilink.learning` builds on them. The package
  layout was ruled by pillar on 2026-10-24.
- **Options:**
  1. *A subpackage inside `planning`* for the framework, beside the four algorithm ones,
     the facade unchanged (`from minilink.planning import PlanningProblem` still works). No
     user import moves; the folder shows what the structure already is.
  2. *Into `core`.* The problem and the solution are core objects by the constitution. Costs:
     the evaluator runs simulations and compares planners, tool-level code that would grow
     the core.
  3. *As it is:* the framework at the package's top level.
- **Recommendation:** option 1, decided and done during the consolidation's core cut, when
  it is known which of the 13 files stay.
- **Blocks:** nothing; it moves no public import.
- **Answer:**

### What the check of the core notebooks found in the API
- **Context:** to make the core notebooks exact (2026-11-12), every public signature of the
  core objects was resolved against the code. The list below is what looked inconsistent in
  the library itself, not in the notebooks; nothing was changed. It is input for the
  maintainer's API review, each item his to keep, change or drop. Three defects found the
  same way are in KNOWN_ISSUES ("The compiled evaluators").
- **Two names for one idea:**
  1. a diagram's member is `subsystem` (`subsystem_id`), `block` (`diagram.of`), `role`
     (`Trajectory.of`) and `of=` (`compute_cost`); `sys_id` on a diagram, a bare `id` on
     `add_input_port` and `add_output_port`;
  2. `OutputPort(function=...)` is read back as `port.compute`;
  3. `GridField` has `n` and `dim`; the other fields `dim` only;
  4. the program evaluator has `J` and `objective`, `h` and `equality_residual`, `g` and
     `inequality_margin`, but one name only for `grad_J`, `jac_h`, `jac_g`;
  5. `method=` is the optimizer's algorithm on trajectory optimization, the Jacobian's on
     `LQRPlanner`, the backward step (`"table"`, `"loop"`) on value iteration, the learning
     algorithm on the RL planners; its default is `"slsqp"` on one and `"auto"` on `Optimizer`;
  6. the default time is `t=0` on `DynamicSystem.f`, `System.h`, `tf` and `t=0.0` on the catalog plants, the
     sets, the costs and the fields.
- **Positional against keyword-only:**
  8. `solve` is keyword-only on `Optimizer` and `Planner`, positional on the compiled
     trajectory planner, which returns `(z, status)` and not a result object;
  9. `backend` defaults to `"numpy"` on `System.compile`, `None` on a planner's `compile`
     (positional), `"auto"` on `problem.compile`;
  10. `Field.as_set(*, lower, upper)` is keyword-only with a sentinel; `FieldSet(field,
      lower=0.0, upper=None)` is positional with another default;
  11. `StepPlanningProblem.transition(x, u, k, params)` has no default for `k`, and
      `terminal(x, t, params)` takes `t` where its sibling takes `k`;
  12. `SingletonSet.residual(z, params)` has no `t`; `margin(z, t, params)` has.
- **Siblings whose surfaces differ:**
  13. the step `compute_trajectory` has no `port` or `n_samples`, and
      another keyword order;
  15. `StepPlanningProblem` has no `compile`, `nominal`, `goal_point`, `discount_factor` or
      `drawn_paths`, and a `disturbances` property that always returns `{}`;
  16. three draw verbs on the problem with three defaults: `realize(key=None, n_trials=1)`,
      `sample_x0(key, n=None)`, `sample_params(key)`;
  17. the problem's parameter tree has an `"X0"` key only when the start is not the singleton
      at `x0`, so its keys depend on how the start was given;
  18. `Uniform.lower` and `upper` are read-only where `Gaussian.mean` and `BoxSet.lower` can
      be set; the base `Set` has no `dim`, so `MarginField(CallableSet(...)).dim` raises.
- **Public members that read as internal:** the wiring mixin's `init_wiring`,
  `new_subsystem_id`, `get_local_state`, `get_local_input`, `subsystem_params`,
  `compute_subsystem_output_port` and `check_algebraic_loops`; `SampledSystem`'s
  `source_params`, `write_source_params` and `update_with_cost` (it has no internal banner);
  `PlanningProblem.parts_view`, `Planner.build_kwargs` and `rebuilt_on`,
  `Optimizer.solve_count`, `SampledCost.laws_at`; `System.compute_state`,
  `get_input_port_slice` and `get_all_input_labels_and_units`.
- **Exports:** `ModelPredictiveController` is exported by `minilink.control` and defined under
  `planning/`; `MPPIPlanner` is the one planner not at the root; `array_module`, which a
  hand-written `f` needs to run on both backends, is exported by `minilink.core` only, not at the root.
- **Options:** take them one family at a time in the API review, with the core notebooks open
  beside the code; or rule a few now.
- **Recommendation:** the naming items 1, 5, 8 and 9 first: they are what a reader of the
  core notebooks meets on every page.
- **Blocks:** nothing.
- **Answer:**

### A batch of runs as one `Trajectory`
- **Context:** `t, xs = system.compute_rollout_batch(...)` returns arrays, `xs[member, sample,
  state]`, while one run is a `Trajectory` whose `x` is `(n, N)`: the index order differs
  between the two. `Evaluation.trajectories` is a list of `Trajectory`, one per trial, split
  from one batched pytree. Measured on a cloud CPU (warm, median of 7): building 1000
  `Trajectory` objects from a 1000 × 1001 batch costs 22 ms beside the 112 ms rollout.
- **Options:** keep the arrays (ruled for now); a list of `Trajectory`; one batched
  `Trajectory` (`x` of shape `(B, n, N)`, `t` shared), which the plots and `with_cost` would
  learn to read.
- **Recommendation:** reopen when a second tool needs batched runs; then the batched
  `Trajectory` for both `compute_rollout_batch` and `Evaluation.trajectories`.
- **Blocks:** nothing.
- **Answer:**

### A parameter read from a port
- **Context:** a block's numbers live in `params` and its signals arrive on ports. A loop
  where one block computes what another holds as a number needs that number to arrive as a
  signal: a friction estimate that sets a controller's saturation, the path a perception
  gives a path-tracking law, the map a plan's cost reads. The MPC block does it for its plan,
  `ModelPredictiveController(planner, inputs={leaf: port})`, and no other block can: the
  need is met elsewhere by a subclass that adds a port and overrides the block's equations
  to rebuild `params`.
- **Code, today and under option 1:**
  ```python
  # Today: the MPC only
  mpc = ModelPredictiveController(planner, inputs={"x0": "x_hat", "plant.m": "m_hat"})

  # Option 1: any block, at creation, as rename_ports
  law = PurePursuit(path, wheelbase=2.0).param_ports({"path.waypoints": "waypoints"})
  pi = PI(Kp=2.0, Ki=1.0, u_min=-5.0, u_max=5.0).param_ports({"u_max": "u_max"})
  ```
- **Numbers:** a prototype of option 1 is 25 lines (`add_input_port` per leaf, then `f` and
  each output evaluated on the tree with the leaves replaced by `with_leaf`). Checked on
  three cases: a pure pursuit reading its waypoints from a port gives the command of a
  hand-written subclass, bit for bit, on two paths; a PI's limit read from a port saturates
  the command and holds the integrator; the same PI's command differentiates through the
  port under `jax.grad`; and a loop with the port exposed compiles and simulates on NumPy and
  JAX, an unwired port reading the block's own number. The same prototype, written in place
  (the instance's `f` and port functions replaced by closures), fails four checks: a
  `copy.deepcopy` of the block reads the original's numbers; the block does not pickle; a
  mechanical plant, whose equations size the actuator matrix from `self.m`, raises on the
  added port; and a number written to `params` after the call does not reach an unwired
  port. A block given to a planner as its model shows the port as a command to optimize,
  under every option that adds a port.
- **Options:**
  1. *A method on every system,* in place and at creation, as `rename_ports` is. The block
     gains one input port per leaf, sized as the leaf, its nominal value the leaf's (an
     unwired port reads the block's number, silently); each output's dependencies gain the
     new ports; the block's own equations are not touched and still read `u` by position.
     Costs: one method on `System`; the instance's `f` and port functions become closures
     over the class's, with the four failures above.
  2. *A wrapping block,* as `%` wraps a block on a clock: the method returns a new block
     that holds the source untouched, carries its ports plus one per leaf, and calls the
     source's equations on `u` without the added ports and on the tree with the leaves
     replaced. A copy, a pickle and a block that reads `self.m` all work, the source being
     unchanged, and its `params` are the wrapper's, at the same place in a diagram's tree.
     A prototype (about 250 lines with its docstrings) passes the four checks the in-place one fails,
     runs on a clock and in a compiled loop on NumPy and JAX, and adds 2 µs to a 31 µs call
     (median of 7 × 2000 calls, an Apple laptop); `linearize` gives one more column of `B`
     per bound leaf, the sensitivity to it. Costs: a class that forwards the state, `x0`,
     the labels, the solver's numbers and the drawing, as the clocked wrapper does, and a
     second one for a source with a flow, the library telling one by its type.
  3. *In the wiring:* a connection may end on a parameter,
     `diagram.connect("perception", "waypoints", "law", param="path.waypoints")`. No port is
     added to the block. Costs: the diagram and its `compile` learn a second kind of edge,
     which CONSTITUTION §5 ranks against (the continuous core is not complicated).
  4. *Nothing:* a block that needs it declares its own port in a subclass. Costs nothing in
     the library; each case is 20 to 40 lines and an override of `f` and of the control law.
- **Recommendation:** option 2 behind option 1's call: `block.param_ports({...})` returns
  the wrapping block, as `block % dt` does. It is the MPC's `inputs=` made general and
  stays inside the contract (a parameter's value varies at run time, the structure does
  not). Three limits stated in its docstring: a structural number and a number read at
  construction (a table built in `__init__`, the solver's time constant) do not follow the
  port; the equations are evaluated at the port's value and carry no term in its rate; and
  a planner's model takes its varying numbers through the MPC's `inputs=`, not a port. The
  name is part of the decision: `param_ports` here, beside `rename_ports`.
- **Blocks:** a path port on the path-tracking laws; the MPC's own binding could then be
  written on it.
- **Answer:**

## The vision

### Where is the fair comparison stated?
- **Context:** the maintainer's direction of 2026-11-09 (ROADMAP §1): one problem handed to
  every planner and one judge for every answer is the toolbox's distinctive contribution, to be
  promoted in the vision. Today CONSTITUTION §1.1 names the three foundations and calls every
  approach "a tool on that path", without saying the approaches are compared on it; the README
  shows it in §3 of 5, after the model and the analysis tools.
- **Proposed wording, CONSTITUTION §1** (a new item after "One toolbox, one model"):
  "**One problem, one judge.** Every approach takes the same `PlanningProblem` and returns a
  `PlanningSolution`; every answer is scored by the same evaluation, on the same model, cost,
  sets, start law and disturbances. A method is never scored by a judge of its own."
- **Options:**
  1. *CONSTITUTION §1 and the README's lead.* The item above, and the README's first example
     the comparison table. Costs: the README leads with the advanced tool, before a student's
     first simulation.
  2. *CONSTITUTION §1 only, the README's order kept.* The item above; README §1's backbone
     paragraph gains one sentence. The teaching order stays.
  3. *A governing principle (CONSTITUTION §4) instead of the vision.* "One judge for every
     planner" beside "One set of tools for every System": a rule for reviews, not an identity.
- **Recommendation:** option 2 with the principle of option 3 as well: the identity in §1, the
  review rule in §4, and the README's teaching order kept until its example wins.
- **Blocks:** nothing in the code; the README's wording waits on it.
- **Answer:**

## Toward v1.0

### How does a public name change once v1.0 is frozen?
- **Your answer (2026-10-27):** not a `DeprecationWarning` shim for one minor release, as
  proposed; the policy stays open. No alias, one sweep, holds meanwhile.
- **Your answer (2026-11-03):** the pending renames land before the freeze, one sweep per
  group, under the vocabulary of RULES 2.7; so the freeze itself needs no shim.
- **Blocks:** the trust contract (V4), for the names changed after v1.0.
- **Today:** no alias or shim ever. The frozen names are drawn at v0.9 from RULES 2.7.
- **Options still open (after v1.0 only):** a shim of some length; a major version per rename;
  a snapshot test of the export list either way.
- **Detail:** [TODO, V4](../plans/TODO.md#v09--the-trust-contract)
- **Answer:**
