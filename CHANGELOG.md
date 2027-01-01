# Changelog

What a user must change in their code from one release to the next. Each release has one
entry, written in the same change as the code it describes:

- **Breaking:** each public name or behaviour that changed, as `old` → `new`, with the line to
  write instead; a number that moved (a default, a score) says by how much.
- **Added:** new public names, one line each.
- **Fixed:** defects a user could hit, one line each.

The design behind a change is in its commit message; how an object works is its docstring.

## Unreleased

**Breaking:**

- *Ipopt on JAX takes the exact second derivatives.* The default of `use_hessian` is `None`, on
  for `method="ipopt"` and off for the other methods; it was `False`. A solve takes fewer
  iterations, and may end on another local minimum: `use_hessian=False` gives the last
  behaviour.
- *The sample a live simulation records.* Sample `k` of the trajectory of `game()` and
  `RealtimeSimulator` holds the state at `t_k` and the input applied from it, as
  `compute_rollout` does; it held the input that led to the state. The states and the times
  are unchanged, `traj.u` is shifted by one sample.
- *The frame a `RealtimeOutput` receives and the view draws.* `publish(t, x, u, outputs)` is
  called at the start of the frame, with the input about to be applied; it was called at its
  end. The final state is on the trajectory and is not published.
- *A late live simulation* catches up over the next frames, at most four frames of lag; it stayed
  behind.

**Added:**

- `PlanningProblem(..., horizon=8.0, horizon_set=BoxSet(0.5, 8.0))`: a free final time. Trajectory
  optimization (the collocations and multiple shooting) chooses the duration in the set,
  and the plan ends at `solution.trajectory.tf`; `horizon` stays the duration an evaluation
  simulates. The other planners plan on `horizon` and warn.
- `examples/new_features/crane_minimum_time.py`: a hanging load moved from rest to rest in
  minimum time, with a free final time, Hermite-Simpson and Ipopt.
- A warning when `problem.evaluate`, `compare`, `compile` or `program` integrates a continuous
  loop with a step longer than the fastest time constant of the closed loop, linearized at its
  start: the cost may not represent the real behavior, and a smaller `dt=` corrects it. The
  step and the scores are unchanged.
- `PolynomialSource(t, waypoints, order=5)`: a reference block, the smooth motion through
  waypoints at rest at both ends, `r = [q; dq]`, or `[q; dq; ddq]` with
  `acceleration=True`; each derivative also has its own port, up to any order
  (`derivatives=4` adds `jerk` and `snap`). Order 3 gives the least acceleration, 5 the
  least jerk, 7 the least snap. The times and the waypoints are its `params`, so a
  gradient reaches them; `to_trajectory()` samples it as a `Trajectory`.
- `ComputedTorque(plant, acceleration=True)` and `SlidingMode(plant, acceleration=True)` read
  the reference's acceleration, `r = [q_d; dq_d; ddq_d]`, and add it to the law. The default
  (`acceleration=False`, `r = [q_d; dq_d]`) is unchanged.
- `load_urdf(file, tool=)` (`minilink.interfaces`): a serial robot read from its URDF file, with
  its limits, its masses and its shapes.
- `dh_manipulator` and `dh_chain` (`minilink.dynamics`): the same arm from a standard
  Denavit-Hartenberg table and its link data.
- `SerialManipulator` and `SerialChain` (`minilink.dynamics`): any serial arm of revolute and
  prismatic joints from the poses between its joints, with its accelerations from the
  articulated-body algorithm and its inverse dynamics from the recursive Newton-Euler
  algorithm; every number is a parameter.
- `pose`, `skew`, `motion_cross` and `spatial_inertia` (`minilink.core.kinematics`): the pose of
  a position and roll-pitch-yaw angles, and the spatial-vector algebra of rigid bodies.
- `serial_arm_skin` (`minilink.graphical.catalog`): the arm drawn with cylinders.
- `examples/new_features/robot_arm_from_urdf.py` (Franka Panda) and
  `examples/new_features/robot_arm_from_dh.py` (PUMA 560).
- `game()` and `RealtimeSimulator` run a sampled loop (`law % dt @ plant`) or a step diagram
  live, one tick per frame, or several with `frame_dt=`. A step diagram, which has no clock,
  takes `period=`; `blocks=` draws a loop's blocks beside its plant.
- `overlays=` on `game()` and `RealtimeSimulator`: fixed drawings in the live view.
- A live plot (`plot=`) of a loop on a clock shows any of its signals, as computed at the tick.
- An example, `examples/new_features/game_pendulum_pid.py`: a sampled PID loop run live.
- `collect_demonstrations(problem, expert, n_episodes, dt=)`: the successful trajectories of an expert
  on a planning problem, a list of `Trajectory`. The expert is a controller, run in closed
  loop, or an input device, run in game mode by a person (`EpisodeKeyboard`); `folder=` saves
  the trajectories, and a later call plays the missing ones. A warning counts the trajectories dropped.
- `ImitationLearningPlanner(problem, demonstrations, method=)`: a policy fitted to the
  demonstrations, by least squares (`"regression"`, behavior cloning) or as a denoising
  diffusion model (`"diffusion"`); on one input per state, or on a sequence of `n_steps`
  inputs of which `n_applied` are applied before the next. A tenth of the trajectories is held out of
  the training (`validation_fraction=`), and the record prints the loss on them beside the
  training loss; a warning says when the state has no finite bounds to scale it.
- `identify(sys, trajectories, wrt)` (`minilink.system_identification`): a copy of a continuous
  system with the parameters `wrt` that best reproduce one or several recorded trajectories, by
  least squares on the simulated states. `n_steps=` sets the length of the segments simulated,
  `starts=` whether each starts from a state fitted with the parameters or from its first sample,
  `hold=` how the recorded input is read between samples; warnings name the parameters the
  trajectories do not separate or leave uncertain, and tell a fit that misses the trajectories by
  more than noise.
- `LeastSquaresProgram(n_z=, residual=)` (`minilink.optimization`): the mathematical program
  `J(z) = ½ ‖r(z)‖²`, and `Optimizer(method="least-squares")`, its default method, which reads the
  residual.
- `Optimizer(program, scale="auto")` and `TrajectoryOptimizationPlanner(scale="auto")`: the solve
  in variables and with an objective of order one, the sizes read from the bounds and the start (or
  given as an array); the program, the callback and the result keep their units. The default,
  `scale=None`, is unchanged.
- `TrajectoryOptimizationPlanner(transcription="hermite_simpson")`, and
  `HermiteSimpsonTranscription`: direct collocation with the defects and the cost by Simpson's
  rule, fourth order in the step where `"direct_collocation"`, the default, is second order; the
  unknowns are the same, the plant is evaluated about twice as often.
- `MathematicalProgram(sparsity=)`: the places where the derivatives can differ from zero.
  `method="ipopt"` then computes and stores these places alone. Collocation and multiple shooting
  declare theirs, so a plan on many knots takes less time per iteration with nothing to set: 160
  steps of a cart-pole swing-up, 15 ms an iteration instead of 1.2 s.
- An example, `examples/new_features/car_tires_from_a_driving_log.py`: the grip, the tires and the
  yaw inertia of a car from two noisy logs.
- `PushT`: a disc pushes a T-shaped block to a goal pose on a table, by quasi-static contact.
- Four views of a sequence policy: `plot_policy_draws` (its draws over the state, or their mean
  and spread), `plot_sequence_draws` (its sequences from one state, beside the nearest
  demonstrations), `plot_denoising_field` and `animate_denoising`.
- Four examples, in `examples/new_features/`: `car_imitates_a_driver.py`,
  `push_t_diffusion_policy.py`, `diffusion_policy_two_answers.py` and `game_push_t.py`.

**Fixed:**

- `use_hessian=True` with `method="ipopt"` solves a program with constraints on JAX, with their
  exact second derivatives in the Hessian of the Lagrangian; it raised `NotImplementedError`. A
  program that supplies `hess_J` and has constraints without second derivatives (on NumPy) is
  solved with the solver's own approximation.
- `RotatingCartPole` carries the centrifugal terms of its tilted pole, `m2 l2² sin² θ2` in the
  arm's inertia and the matching Coriolis terms; its arm turned too fast with the pole tilted.
- `Plane2D().linearize()` works at its default start, at rest, with JAX installed; it raised on
  a NaN gradient.
- On JAX, a plant simulated with 5 to 64 integration steps per sample period compiles in about a
  second, where a gradient through it took up to a minute.
- `Manipulator.inverse_kinematics` keeps the finite joint limits of an arm that also has a
  joint without one; it ignored them all.
- The pygame view drew a wider picture than the scene, its square fitted to the 800 × 600
  window with two scales; one scale now serves both axes, and the wider side shows more of
  the scene.
- Value iteration on JAX, on a finite horizon with `precompute=False`, reads a plant or a cost
  that depends on time at each stage's time, as NumPy does; it used the final time throughout.
- Value iteration with `interpolation="nearest"` reads the same node on JAX as on NumPy for a
  successor halfway between two nodes.
- `record="all"` on a continuous loop records the plant's input, `plant:u`.
- `problem.evaluate(solution)` scores an RRT or RRT* result that is its root alone; it raised
  on the empty input.
- A cost whose `g` or `h` is not a scalar is refused with its shape; JAX reported the cost as
  not traceable.
- A sampled loop wired around a discretized plant is refused with what to wire, the
  continuous plant; the advice was a solver the plant already used.
- A recorded tick rollout of zero steps is refused on both backends.
- `jax.grad` reaches the frequency and the phase of `Sine`, and the time grid of a scheduled
  `QuadraticField` or `GridField`, at a Python time.
- `plot_region_of_attraction(..., basin=True)` without JAX simulates a 41 × 41 plane, under a
  minute instead of about ten; with JAX the plane stays 201 × 201.
- `.save("step_0.5")` writes `step_0.5.png`; the dot was read as a format.
- A phase plane drawn on its default window, -10 to 10, warns that no bounds were given.
- The Meshcat view prints nothing; in Colab, the note on third-party cookies is a warning.
- A port name that holds `<`, `>` or `&` no longer breaks the diagram's drawing.

## 0.5.1

The code of 0.5.0, unchanged.

**Added:**

- `CITATION.cff`: the title, author and license to cite minilink with; GitHub's "Cite this
  repository" reads it.

## 0.5.0

The core on fewer pieces: features no demo, tutorial or course notebook used are gone, each
tool has one compiled form for NumPy and JAX, and one rule sets the automatic step. A renamed
name has no alias. Two of the changes reach the teaching repository's files: MPPI's
`control_cost=` and the MPC module's `plant_run`.

**Breaking, features removed:**

- *The tabular learners.* `TabularLearningPlanner`, `QLearning`, `SARSA`,
  `MonteCarloControl`, `EpsilonGreedy` and `UCB` are gone, with
  `minilink.learning.reinforcement_learning.tabular`; value iteration on the same grid
  (`DynamicProgrammingPlanner`) and the neural learner (`ReinforcementLearningPlanner`) stay.
- *REINFORCE and actor-critic.* `REINFORCE`, `ActorCritic` and `returns_to_go` are gone;
  `ReinforcementLearningPlanner(method=)` takes `"ppo"` (the default) or `"sac"`, or an
  `Algorithm`. An `Algorithm` no longer declares `episodic`, and always has a critic.
- *The linear approximators.* `LinearApproximator`, `QuadraticFeatures` and
  `RadialBasisFeatures` are gone, with `minilink.planning.dynamic_programming.approximation`.
- *The Gaussian policy blocks.* `GaussianPolicy` and `SquashedGaussianPolicy` are gone, with
  `minilink.control.stochastic`; the learner explores through its own heads, and a noise
  block (`WhiteNoise`, `NoiseSource`) added to a law's command gives a random law.
- *Three plants.* `Plane3D` (with `plane_skin_3d` and `plane_airframe_3d`),
  `ThreeLinkManipulator` and `TripleIntegrator` are gone; `Plane2D`, the one-, two- and
  five-link arms, the UR5 and `DoubleIntegrator` stay.
- *Mesh tools.* `load_collada`, `refine` and `split_by_radius` of
  `minilink.graphical.meshes` are gone; `load_stl` and the mesh primitives stay.
- *The adaptive run of a sampled loop.* `compute_trajectory(solver="scipy")` on a sampled
  loop is refused: the run takes `None`, `"rk4"` or `"euler"`, and a finer `dt=` gives a
  more accurate plant. A continuous system's `solver="scipy"` is unchanged.
- *Helpers with no caller.* `frame_axes_skin`, `pad_bounds`, `bounding_radius`,
  `signal_stack_figsize`, `resolve_standard_feedback`, `StandardFeedbackWiring`, and the UR5's
  aliases `forward_dynamics_aba` and `inverse_dynamics_rnea` (`forward_dynamics` and
  `inverse_dynamics` are those algorithms).

**Breaking, names and calls:**

- *Simulation.*
  - `system.rollout_batch(x0, ...)` → `system.compute_rollout_batch(x0, ...)`, beside
    `compute_rollout`; a compiled evaluator's `ev.rollout_batch` is unchanged.
  - `game(max_steps=n)` → `game(tf=...)` (`RealtimeSimulator` keeps both).
  - `solver_warnings=` is gone from `Simulator` and `compute_trajectory`: the advisories are
    always issued, and Python's warning filters silence them or make them errors.
  - `Simulator.last_traj`, `last_solve_time_s` and `last_debug`, and the solver backends'
    `last_debug` and `last_solve_ivp_solution`, are gone: the run's counters go to the verbose
    panel and to `Simulator.last_stats`. The solver presets are the functions
    `integrate_euler`, `integrate_rk4` and `integrate_scipy`.
- *A block's trajectory.* `traj.of("plant")` is the plant's part of a loop's trajectory; the MPC
  module's `plant_run(traj, loop)` is gone. For a trajectory that kept no input, the function
  `core.diagram.subsystem_run(diagram, path, traj)` → the method
  `diagram.subsystem_trajectory(path, traj)`.
- *Systems on a clock.*
  - `SampledSystem(source, dt, kind=...)` → `DigitalSystem`, a law on the computer's clock
    (`block % dt`), and `DiscretizedSystem`, a model of physics (`plant.discretize(dt)`);
    `SampledSystem` is their base and is not built directly. `kind=`, `.kind` and `is_plant` →
    `isinstance` on the two types; `NativeSampledSystem` is a `DigitalSystem`.
  - A sampled loop holds the user's plant (`roles(loop).plant is plant`), and the run verb's
    `substeps=` and `solver=` integrate it: `with_plant_steps`, `replace_plant` and
    `plant_steps_of` are gone.
  - `on_the_loop_clock(blocks, plant)` is gone: a hand-built loop takes the plant as is, in
    `loop_algebra(blocks, plant)()`, the diagram class the loop's blocks call for.
- *Planners.*
  - MPPI: `control_cost=` and `params["method"]["control_cost"]` → `alpha=` and
    `params["method"]["alpha"]`; the old name raises.
  - RRT: `record.path_cost` → `record.path_length` (the tree's edge lengths); `record.J` is
    the path's cost on the problem, `NaN` without a cost or for the root alone.
  - The learning record: `record.scored_gamma` → `record.problem_gamma`, the problem's
    discount per period, beside `gamma`, the training's.
- *Optimizer.* `optimizer.program_evaluator` → `optimizer.compiled`, one
  `MathematicalProgramEvaluator` for NumPy and JAX (`NumpyMathematicalProgramEvaluator` and
  `JaxMathematicalProgramEvaluator` are gone); its `call` and its `decision_vector(z)` method →
  `ev.vector(z)`.
- *Compile.*
  - `compile(system, flatten=True)` → `flatten_diagram(diagram)`, then `compile()`;
    `compile_diagram` and `compile_step_diagram` → `diagram.compile()`.
  - `compile` returns one class per kind of system under two base names: `DynamicEvaluator`,
    `DiagramEvaluator` and `StaticEvaluator`, each a `FlowEvaluator` (was
    `ContinuousEvaluator`), and `StepEvaluator` or `StepDiagramEvaluator`, each a
    `StepEvaluator` (was `DiscreteEvaluator`); `SampledDiagramEvaluator` →
    `StepDiagramEvaluator`. A static block's evaluator has no `rollout_batch`.
  - `ev.compute_internal_signals_dict(x, u, t)` →
    `signals_by_name(ev.signals(x, u, t), ev.layout)` (of
    `minilink.core.compile.evaluators.base`).
  - `ev.rollout_with_cost(...)` → `ev.rollout(..., running_cost=...)`, on the flow and the step
    evaluator; on a step diagram `record=names` also returns the named signals of each tick,
    stacked.
- *Solver hints.* A block's time constant is a plain number, written once when the block is
  built: `sys.solver_info["smallest_time_constant"]`. `System.fastest_mode()` and
  `core.system.DEFAULT_SMALLEST_TIME_CONSTANT` are gone; a plant with a formula of its own
  writes its result in `__init__`. A subclass of `StateSpaceSystem` of your own states none
  unless its constructor ends with
  `self.solver_info["smallest_time_constant"] = self.time_constant()`.
- *Trajectory optimization, for a transcription of your own.*
  - The compiled planner's `optimizer_at` is gone: `planner.solve(params=)` binds a new tree to
    its one compiled program, on NumPy as on JAX; `problem_at` stays.
  - `transcribe(problem, dynamics=f)` and `reconstruct_result` take the plant's
    `f(x, u, t, plant)`, the parameters an argument, no longer the closed `(x, u, t) -> f`;
    `reconstruct_result(params=)` is gone.
  - `transcription.dynamics_function` → `plant_function`; `ShootingTranscription.make_rollout`
    and `rollout_loop` → `rollout_function`; `decision_bounds(problem)` has no `boxes_only=`.
  - The sampled cost's `stage_cost_at(x, u, t_k, ...)` → `stage_cost_law(t_k, ...)(x, u)`;
    `c(x, u, k)` is unchanged.
- *Planning's internal names.* `planning.evaluation.score_run` → `evaluation_row`,
  `plant_run_of` → `plant_trajectory_of`.
- *The conda environment.* `environment.yml` no longer holds PyTorch and Stable-Baselines3,
  and takes SciPy and JAX from PyPI's wheels; `environment-bridge.yml` adds the two on top,
  for `SB3Controller` (its header gives the two commands).

**Breaking, numbers that move with no change of name:**

- *Automatic step.* One rule in three cases: the `dt=` given; else 0.1 times the smallest time
  constant the blocks state; else `DEFAULT_STEP`, 1 ms. A system that states no time constant
  reads `solver_info["smallest_time_constant"] == inf` and is simulated on 1 ms: it took
  0.1 ms. In a diagram a block that states nothing bounds no step. A time constant no longer
  follows `params` edited after the block is built (a pendulum's length, an LTI block's `A`).
  Pass `dt=` for a finer grid.
- *Automatic solver.* A JAX run on a grid of 10 000 points or more stays on the solver a
  shorter one takes, so NumPy and JAX agree; it switched to RK4 (`solver="rk4"` still asks for
  it).
- *SLSQP.* The preset's `maxiter` goes from 100 to 500: a plan that stopped at 100 iterations
  can now converge, and takes longer.
- *Evaluation.* With `dt` omitted, `problem.evaluate(solution)` and `problem.compare` run a
  continuous loop on its automatic step, as they do for a block; they took `solution.dt`, the
  planner's step. Pass `dt=solution.dt` for the old number.
- *Derivatives.* The linearizing functions' `eps` defaults to `None` (exact under JAX,
  central differences of `1e-6` otherwise), and a given `eps` means central differences of
  that step on both backends (it was ignored under JAX); `method="jax"` still differentiates
  exactly.
- *Value iteration.* `clean_infeasible_set(tol=1.0)`, an absolute margin → `tol=1e-6`, relative
  to the out-of-bound cost; a flagged node keeps its nominal action. The table and the JAX
  backups charge an inadmissible pair its penalty alone, as the loop does, so the three
  methods agree at the edge of the feasible set.
- *LQR along a trajectory.* `lqr_trajectory`'s Riccati sweep holds `A` and `B` at each
  interval's mean (second order), no longer at its left knot.
- *Collocation.* NumPy direct collocation lowers only a true box (`BoxSet`, `BoxInputSet`) to
  the decision bounds, as JAX does: another set contributes its margins alone. Multiple
  shooting orders its defect rows state by state on both backends, so a NumPy plan moves at
  the solver's round-off.
- *Live input in hold mode.* A released key or a centred stick gives the port's nominal value
  `u0`, and a deflection `d` sweeps to the bound on its side, `u0 + d (u_max - u0)`. With
  `u0 = 0` nothing changes. A headless run keeps the finest automatic step.
- *Real-time simulation.* The plant's steps in one frame are `⌈frame / dt⌉`, steps of at most
  `sim_dt`: a frame of 1/30 s at `sim_dt = 0.01` takes 4 steps (it took 3, each longer than
  asked).

**Added:**

- `Simulator.last_stats`: the solver's statistics of the latest `solve`, its evaluations of
  `f` (`nfev`), of `∂f/∂x` (`njev`) and its LU decompositions (`nlu`).
- `mpc_animation_overlays(horizon_style=)`: the line style of the receding horizons; a
  scene tens of metres wide reads better with a solid line than with the default dashes.
- `block.param_ports({leaf: port})`: a view of a block that reads leaves of its `params`
  from input ports, the block untouched (`PurePursuit(path).param_ports({"path.waypoints":
  "waypoints"})`, `PI(...).param_ports({"u_max": "u_max"})`): a number another block
  computes arrives as a signal.
- `find_steady_motion(sys, x_guess, u_guess, zero=, free=)` (`minilink.analysis`): the
  trim of a plant, `(x, u)` where the rates named in `zero` vanish over the states and
  inputs named in `free`: a car's cruise, which `find_equilibrium` cannot give.
- `DistanceGrid(values, pose, cell)` (`minilink.core.geometry`): a planar solid from a
  table of signed distances on a grid placed by the pose `(x, y, θ)` of its corner, read
  bilinearly, its edge held past the table or `outside=` a number there: a map or a costmap
  as an obstacle. `plot_scene` and a scene's animation skin draw it by its boundary,
  `grid.outlines()`.
- `diagram.of("mpc")` finds a block inside nested diagrams by its id alone when one block
  carries it (two of one id are refused, with their paths), and a path crosses a diagram on
  a clock (`"controller/mpc"`).
- `box.expose(*names, autowire=True)`: a group wired by name and its edge named in one call;
  the warning lists only an input neither wired nor exposed, where `autowire()` then
  `expose(...)` warns of the inputs the second call exposes.
- `Source(value=0.9, port="mu_hat")`: a constant source takes its value, which sets its size;
  `Source(2)` still holds two zeros, and `Source(2, value=0.9)` the value on each channel.
- `mpc_animation_overlays(line_scale=)`, `TrackCorridorOverlay(line_scale=)` and
  `SampledFutures(line_scale=)`: one factor on the width of every overlay line, for a scene
  tens of metres wide in a 3-D view.
- `BlockOverlay(block, t, u, x=None)` (`minilink.graphical.animation.drawables`): a block's
  own drawing along a run, beside the plant's, in `animate(overlays=[...])`: a sensor's field
  of view, a perceived path, at the input the block read at each frame.
- A sampled loop warns at compile when it holds an output of more than 1000 numbers as
  state: a block on a clock slower than the loop's base tick keeps each output, which a run
  then carries and records at every sample.

**Faster:** an MPC block binds its leaves in one walk of the plan's tree, not one per leaf
(a tree of 160 leaves with 5 bound: 177 µs → 48 µs per tick, median of 7 × 200 calls, an
Apple laptop).

**Fixed:**

- NumPy single shooting on a problem with no state set `X` got rows of infinite margins, and
  SLSQP stopped at its start ("Inequality constraints incompatible"); NumPy now solves the
  program JAX solves (the power-limited cart: J 8.0 at `u = 0` → 4.9103, as on JAX).
- Single shooting on JAX returns its trajectory as NumPy arrays, as the other transcriptions do.
- JAX value iteration read a zero cost-to-go for a successor exactly on the grid's upper edge;
  it reads the table's value, as the loop does.
- `discretize(plant, 0.1).compute_trajectory(tf, dt=0.01)`, a discretized plant run on a finer
  step, returns its dense run; it raised on the trajectory's shape.
- `loop.compute_cost(cost, of="plant")` scores a sampled loop's rollout that recorded no input.
- The ball's margin, the sphere's and the box's distance have finite gradients at the centre and
  inside the box on JAX; they were `NaN`.
- `minimal=True` keeps the full model with a warning when the minimal realization fails; it
  raised.
- A trajectory that is not finite reports `feasibility_margin` and `reachability_margin` of
  `-inf` on a continuous problem as on a step problem; it reported the margins of the zero
  state.
- `DigitalSystem(block, dt)` is named as `block % dt` names it (`PID % 0.01`).
- A sampled loop's first call no longer imports `scipy.integrate` when a fixed-step formula
  integrates its plant.
- `plot_trajectory(signals=("f",))` plots an input port of more than one component by its
  name; it raised `ValueError: too many values to unpack`.
- `Comparison.plot_simulated_trajectory` draws an answer's draws at an opacity that follows
  their number (`1/√n`, never under 0.12): a few draws read as lines; every draw was at 0.12.

## 0.4.0

One vocabulary and one shape per kind of object across the tools. Every rename lands with no
alias: the old name raises. The examples tree is sorted (the kept set in `examples/`, the
notebooks in `tutorials/`); the course and topic notebooks live in the teaching repository.

**Breaking**, in the order the changes were made: where a name changed more than once, the last
line holds. The names an earlier line introduces and a later one removes, with what stands at
the release:

- the functions `evaluate(problem, controller, …)` and `compare(problem, …)` → the problem's
  verbs, `problem.evaluate(controller, dt=None, *, n_trials=, key=, trajectories=)` and
  `problem.compare(…, dt=)`; `solve(evaluate=True)` and `solution.evaluation` are gone, and a
  `PlanningSolution` holds `(problem, controller, record, trajectory, cost_to_go, dt, params)`;
- `Source.show_signal` and `plot_signal` → `source.compute_trajectory(tf=…)`, then
  `source.plot_trajectory`;
- `LyapunovCertificate` → `region_of_attraction` returns the region, an `EllipsoidSet`;
- `Margins`, `StepInfo`, `StructuralResult` and `StructuralProperties` → `margins` returns the
  tuple `(gm, pm, w_pc, w_gc)`, `step_info` a dict, `controllability` and `observability` the
  tuple `(matrix, rank)`;
- `DynamicProgrammingResult`, `ValueTables`, `planner.tables`, `record.tables` and
  `greedy_tables` → the arrays `solution.record.J` and `solution.record.pi`;
- a learner's `record.cost` and `record.episode_cost` → `record.mean_episode_cost`.


- 2026-11-04:
  the vocabulary of RULES 2.7: `x_start` → `x0`, `t_start` → `t0`, a problem's `tf` →
  `horizon` (`tf` is an absolute end time), `N` → `n_steps`, MPPI's `n_samples` →
  `n_rollouts`, `iterations` → `n_iterations`, the discount `alpha` → `gamma` (RRT*'s
  `gamma` → `radius_constant`), `algorithm=` → `method=`, `solution.solver` →
  `solution.record`, `xbar` / `ubar` / `ybar` → `x_bar` / `u_bar` / `y_bar`, `TimeCost(eps=)`
  → `radius=`, `plot_cost2go` / `plot_policy` → `plot_cost_to_go` / `plot_control_law`, the
  `solve_*` aliases gone, `verbose=False` by default, the `Optimizer`'s default method
  `"auto"`; the option records (`DynamicProgrammingOptions`, `RRTOptions`, `RRTStarOptions`,
  `TrajectoryOptimizationOptions`) gone for flat keywords, `options=` only the external
  solver's dict; every planner's `params` tree and `solve(params=)` (the neural RL planner's tree a report); trajectory
  optimization's `last_optimization_result`, `iteration_history`, `last_solve_time_s` and
  `last_step_time_s` gone for `solution.record` (RULES 2.4).
- 2026-11-05:
  `mean_at`, `mean_draw` and `Gaussian.full_cov` → `sample(None, params=)` and `cov`; `BoxSet.from_system_state`, `BoxInputSet.from_system_inputs` and
  `from_bounds` → `sys.state.box`, `sys.input_box`, `BoxSet(lower, upper)` (`U=` takes a box);
  `traj.sample` / `t2x` / `t2u` / `with_signal` / `time_duration` / `copy` → `traj.at(t, name)`,
  `with_signals`, `tf - t0`; `ev.jacobian(of, wrt)` returns the array at a point (no callable);
  the program evaluator's `gradient` / `hessian` / `jacobian_h` / `jacobian_g` → `grad_J` /
  `hess_J` / `jac_h` / `jac_g`; `record_solve_time` gone, the solve time always recorded at a
  user's verb; `solve_trajectory_from`, `step`, `compile_parametric_program` and the parametric
  transcription gone for `planner.solve(params=)` and `planner.compile`, the RL planner's
  rollout verb gone for `evaluate(problem, solution.controller, record=True)`,
  `PlanningProblem.start_point` gone for `x0`; `diagram.trajectory_of` → `traj.of("plant")` on
  every diagram run (`record=("plant:u",)` for the input), `diagram.of("plant")`;
  `compute_forced` / `solve_forced` → `compute_trajectory(u=)` / `solve(u=)`, one input rule on
  every solver (a sampled input held, a function read where the solver evaluates `f`),
  `compute_rollout`'s input sequence `(m, n_steps)`; an intersection's, a union's and a scene's
  members keyed by class name; the `input_interp` solver option gone.
- 2026-11-06: a diagram run records the plant's whole input by default, `record="plant"`, on every solver and on the sampled loop
  (`record=None` records nothing, a tuple names signals, nested paths included, `"all"` every
  output port), so `traj.of("plant")` is complete on every default run; `record=None` turns off
  the sampled loop's forced record of `"plant:u"`; a default adaptive run of a diagram takes one
  signal pass per saved sample after the run (about 0.13 s on 10 001 samples); a fixed-step run
  records from its own first stage at no measurable cost.
- 2026-11-07 and 2026-11-08:
  - *The controller is the block, the policy the function.* `PlanningSolution.policy` →
    `solution.controller`; on every planner `get_controller` → the property `controller`
    (its `interpolation=` variant built directly, `LookupPolicy(grid, pi, interpolation=)`),
    `value_at(x)` → `cost_to_go(x, t=None)`, `plot_solution` / `animate_solution` →
    `plot_trajectory` / `animate`; value iteration's `animate_policy` →
    `animate_control_law`; the deep RL planner's trained block is `planner.actor`, its
    exploration law `planner.exploration_policy`, and `ExplorationPolicy.controller` → `actor`.
  - *The solution's shape.* `PlanningSolution` is a keyword-only record `(problem, controller,
    record, trajectory, cost_to_go, evaluation, params)` with no function on it (the law as a
    function is the compiled face's `pv.command(z, x, t)`); `trajectory` is an open-loop
    planner's plan only, `None` for a feedback law; `cost_to_go` is a `Field` or `None`, read
    `J(x)` or `J(x, t=t)` (value iteration's and tabular learning's a `GridField`, LQR's a
    `QuadraticField`, the RL critic a `CriticField`); every planner's `nominal_trajectory` and
    `holds_policy` are gone.
  - *The evidence scores the controller as it is handed out* (scores moved once): a feedback law
    (value iteration, tabular and deep RL) is continuous, no longer held on its grid's `dt`, and
    is integrated on the planner's own `dt`, so `solve(evaluate=True)`, `evaluate(problem,
    sol.controller, dt=)` and `compare(..., dt=)` agree; `evaluate` on a continuous controller
    with no `dt` runs on the loop's automatic step. A step problem's planners score on its `run`.
  - *The planners' math.* Value iteration on a finite horizon runs exactly `N` sweeps, a law per
    stage and `J(x, t)` (it ran to convergence before; a script that means the stationary law
    solves `problem.replace(horizon=None)`); its record's `fixed_horizon` → `mode` (`"infinite"`,
    `"finite"`, `"receding"`) beside `converged`; `solve_steps(n_steps)` names its count;
    `bellman_backup` is gone (the backup is written in each engine); the interpolation
    `"spline"` → `"cubic"`. LQR solves a discounted problem as discounted (with a warning), its
    finite-horizon law applies the stationary gain past the horizon, and `LQRPlanner.lqr_matrices`
    → `design_matrices` (the module function `lqr_matrices` stays).
  - *The workflow on the verb.* `verbose`, `callback`, `live_plot`, `record_history` and RRT*'s
    `history_stride` leave every planner's constructor for `solve` (and `solve_steps`); RRT's
    `live_plot`, `live_plot_every`, `live_plot_pause`, `live_plot_after_goal_only` and
    `live_plot_ax` → the hook `LiveSearchPlot(every=, pause=, after_goal_only=, ax=)` given to
    `solve(callback=)`, which takes a callable or a list (`LiveSearchPlotCallback` →
    `LiveSearchPlot`); the training budgets `solve(episodes=)` → `n_episodes`,
    `solve(timesteps=)` → `n_timesteps`, the records' fields alike, and the RL planner's
    `num_timesteps` → `n_timesteps`.
  - *The problem.* `problem.compile(controller, dt=None, ...)` always takes the controller (the
    controller-less `problem.compile(dt=)` is gone); `problem.discretize(dt)` answers its own
    equations, `transition`, `terminal`, `run(controller)`, `cost_bound` and
    `failure_cost_at` (`StepPlanningProblem.compile` and `StepFace` are gone); the problem's
    and the planner base's helper methods are module functions (`require_cost(problem)`,
    `require_finite_horizon(problem)`, `default_x0_of`, `part_trees_of`, `sources_of`,
    `require_solution(planner)`; `require_goal` is gone).
  - *The systems.* `refresh` is gone (a block's state size is fixed once built); the
    constructor's `n` → `state_dim` on `System`, `DynamicSystem`, `StepSystem` and their
    subclasses, `StateSpaceSystem`'s `n`, `m`, `p` → `state_dim`, `input_dim`, `output_dim` (the
    attributes `n`, `m`, `p` unchanged); a static `System` takes the port shortcuts and feeds its
    input through by default (`y_dependencies=("u",)`); `h` is the `"y"` port on every block and
    on the evaluators (`ev.h`), so `Sum`, `Gain`, `Mux`, `Saturation` and `MLP`, whose `h`
    returned zeros, return their output.
  - *Imports.* The path names (`PolylinePath`, `ReferencePath`, `circuit_waypoints`,
    `from_waypoints`) import from `minilink.core.geometry`, no longer from
    `minilink.planning.spatial` (the `minilink.planning` facade keeps the two functions,
    `circuit_waypoints` and `from_waypoints`);
    `minilink.optimization.reporting` → `minilink.core.reporting`;
    `minilink.simulation.compile_backend` is gone (`build_on_auto` and `NotTraceableError` in
    `minilink.core.compile.compiler`). Added: the core's mathematical types on `minilink.core`,
    `QuadraticField` and `GridField` on the root, `LiveSearchPlot` on `minilink.planning`.
  - *Numbers and names that moved once.* `scipy_stiff` runs at `scipy`'s tolerances (`rtol=1e-4`,
    `atol=1e-7`) with the Jacobian on both backends; `PurePursuit`, `LineOfSight` and
    `HeadingController` are named by their class.
  - *Gone from the examples:* the topic notebooks `topics/reinforcement_learning/drone_ppo` and
    `pendulum_value_iteration_vs_lqr_vs_rl`.
- 2026-11-08, the naming:
  - *Counts.* `n_steps` counts transitions, the textbook `N`; a count of time samples is
    `n_samples`: `compute_trajectory(n_steps=)` and `Simulator(n_steps=)`, the LQR gain
    schedule's (`lqr_gain_schedule`, `lqr_finite_horizon`, `LQRPlanner`) and `animate_modal`'s
    `n_steps=`, and `step_response`, `bode`, `nyquist`, `frequency_response` and their `plot_`
    twins' `n=` → `n_samples=`; `Source.show_signal(n_pts=)` → `plot_signal(n_samples=)`.
    Trajectory optimization's `n_steps` counts intervals: a plan has `n_steps + 1` knots, one
    more than before for the same number (its numbers moved once).
  - *One keyword per kind of choice.* A plot's or an animation's drawing library is
    `renderer=` (`backend=` is the array module only), `game(plot_backend=)` and the realtime
    simulator's → `plot_renderer=`; value iteration's `backend="loop"` → `method="loop"`;
    RRT's `nearest_backend=` → `nearest_method=`.
  - *Value iteration's policy evaluation.* The `PolicyEvaluator` class is gone:
    `planner.evaluate_policy(controller)` returns `J^π` as a `GridField` on the planner's own
    grid and numbers, read `J_pi(x)` and drawn by `planner.plot_cost_to_go(field=J_pi)`;
    `DynamicProgrammingResult.value_at` is gone.
  - *A step problem's run.* `step_problem.run(controller)`, which returned `xs, us, cs, J`, →
    `step_problem.rollout(controller)`, a `Trajectory` (`x` is `(n, N + 1)`) whose signal
    `"cost"` is the running cost, `J` its last value (`traj.signals["cost"][0, -1]`).
  - *Records.* `iterations` → `n_iterations`, the learning records' `algorithm` → `method`,
    `PlanningSolution.method` → `family`, RRT's `nodes` / `tree_nodes` → `n_nodes` and
    `RRSearchIteration` → `TreeSearchIteration`, a trajectory-optimization iterate's `max_eq` /
    `min_ineq` → `max_equality_violation` / `min_inequality_margin`; `**algorithm_kwargs` /
    `**method_kwargs` → `**method_numbers`.
  - *Keywords.* `evaluate(..., record=True)` → `trajectories=True`; `StateSpaceGrid(x_grid_shape=,
    u_grid_shape=)` → `x_grid=`, `u_grid=`; `KinodynamicExtender(n_substeps=)` → `n_steps=`;
    `Sys2Gym(tf=)` and `env.tf` → `episode_length`; the channel count of the sources, white
    noise and the PID family, `p=` / `dof=` → `dim=`; `show_3d=` → `is_3d=`; the grid plots'
    `axes=(i, j)` and `slice_2d(axis_x, axis_y)` → `x_axis=i, y_axis=j`; `LyapunovCertificate.plot(limits=)` → `bounds=`;
    `animate(time_factor_video=)` → `speed=`; `region_of_attraction(samples=)` → `n_samples=`;
    `step_info(time, y)` → `step_info(t, y)`; `discretize(system=)` → `sys=`;
    `RRTPlanner.show_live_search` is gone for `solve(callback=LiveSearchPlot)`. The RL
    planner's `solve(params=)` takes the planner's whole tree, as every planner's.
- 2026-11-10, defects (one name breaks):
  - *Refused now:* `lqr`, `lqr_finite_horizon`, `kalman`, `lqg`, `trajectory_lqr` and
    `LQRPlanner` on a step or sampled model (they solved the continuous Riccati equation on
    the discrete matrices); `compute_trajectory` given both `n_samples=` and `dt=`; a
    first-order `Optimizer` method on a program without a gradient, at construction.
  - *Numbers that moved once:* `BoxSet.sample(None)` is the box's center (it drew fresh
    entropy); `field.as_set(upper=level)` is the sublevel set (it was the band
    `0 ≤ V ≤ level`); RRT and RRT* plans start at the problem's `t0` and their evidence runs
    the plan's own length.
  - *New warnings:* a design verb at a point the plant does not rest at (`u_bar=`,
    `find_equilibrium`); scoring a problem with no horizon (the 10 s it runs,
    `episode_length=`); every warning of a default points at the caller's line.
  - *Renamed:* `KinematicManipulator(effector_dim=)` → `task_dim=`, as `Manipulator`;
    `forward_differential_kinematic_effector` is gone.
  - Also: a one-line `repr` on systems, sets, fields, costs, laws and the `Optimizer`;
    refusals that name what to pass; `SumCost.g_max` / `h_max` index their terms as `g` does.
- 2026-11-10 and 2026-11-11:
  - *Subsystem, the one word for a system placed in a diagram.* `print(diagram)` lists
    `subsystems:` (it said `blocks:`); `get_subsys_input_port` → `get_subsystem_input_port`,
    `compute_subsys_output_port` → `compute_subsystem_output_port`. "Block" keeps one meaning,
    the standard components of `minilink.blocks`.
  - *Solver names.* `Simulator` and `compute_trajectory` take the step model's words, as
    `discretize`, the evaluators and the sampled loop do: `solver="rk4_fixedsteps"` →
    `"rk4"`, `"euler_fixedsteps"` → `"euler"`, both fixed-step; the variable-step Euler is
    gone, and a non-uniform grid on a fixed-step solver is refused, naming `solver="scipy"`
    or a uniform `dt`. The SciPy presets are unchanged.
  - *A set's `margin` takes its member first, on every set* (`X.margin(x, t)`,
    `U.margin(u, x, t)`), now written in CONSTITUTION §2; a box, a ball or a singleton refuses
    a member of another size (`Pendulum.input_box.margin(x, u)` returned four numbers).
  - *The author's reads.* `sys.get_port_values_from_u(u, "r", "y")` → `sys.ports(u, "r", "y")`
    (the same three return forms: every port as a dict, one port, a tuple of several);
    `traj.get_signal(name)` → `traj.signal(name)`.
  - *The transcriptions take their interval count.*
    `DirectCollocationTranscription(DirectCollocationOptions(n_steps=20))` →
    `DirectCollocationTranscription(n_steps=20)`, the same for `ShootingTranscription` and
    `MultipleShootingTranscription`; the option records are gone, and the grid
    (`t(problem)`, `dt(problem)`, `n_knots`) is read on the transcription.
  - *Every count is `n_<thing>`.* A compiled planner's `status["iterations"]` →
    `status["n_iterations"]` (trajectory optimization, MPPI, the MPC's verbose line);
    `MPPIRecord.effective_samples` → `effective_rollouts`; `StateSpaceGrid.nodes_n`,
    `actions_n` → `n_nodes`, `n_actions`; `LyapunovCertificate.verify(n=)` →
    `verify(n_rollouts=)`, and its plots' `n=` (`certificate.plot`,
    `plot_region_of_attraction`) → `n_samples=`.
  - *The plots' keywords.* `plot_sampled_futures(axes=("t", 0))` →
    `plot_sampled_futures(x_axis="t", y_axis=0)`; value iteration's
    `plot_control_law(axis=)` → `u_axis=`, as every other control-law plot, and its title
    reads "Control law u[0]";
    `StateSpaceGrid.plot_value` → `plot_cost_to_go`.
  - *`tf` is an absolute end time.* `DynamicProgrammingPlanner.final_time` → `planner.tf` (the
    problem's `t0 + horizon`); where a length was called `tf`, it is `horizon` or
    `episode_length`: `RolloutEnvironment.tf` → `env.episode_length`, and DESIGN's scoring
    formula reads `e^{−ρ horizon} h(x(t_end), t_end)` with `t_end = t0 + horizon` (the
    internal `score_run(horizon=)`, `planner_evidence(episode_length=)`, `steps_of(horizon,
    dt)` with it).
  - *Exported.* `DiscreteLTISystem`, the pure difference equation (a step linearization's
    deviation model), is on `minilink.dynamics` beside `LTISystem` (its `period=` then went).
  - *One signature order, the model's `(x, u, t; p)`.* `RolloutEnvironment.step(x, t, u, key,
    params)` → `step(x, u, t, key, params=None)`; `LookupPolicy.action(x, params=None, *,
    t=0.0)` and `NeuralPolicy.action(x, params=None)` → `action(x, t=0.0, params=None)`
    (pass `params=` by keyword).
  - *A word per idea.* `MPPIPlanner.method` (its dict of numbers, `params["method"]`'s
    defaults) → `planner.method_numbers`; `TabularLearningPlanner(eta=)` and `.eta` →
    `learning_rate` (the `params["method"]` key with them), as the `Optimizer`'s;
    `ReinforcementLearningPlanner.train_time` → `train_time_s`, as its record;
    `TrajectoryOptimizationRecord.solver_success` → `optimizer_success`.
  - *The optimizer's native numbers are keywords.* `Optimizer(program, method="gd",
    options={"maxiter": 5, "gtol": 1e-6})` → `Optimizer(program, method="gd",
    max_iterations=5, tol=1e-6)` (Adam's `max_grad_norm` too); `options=` is refused on `gd`
    and `adam` and stays the external solver's dict (SciPy, Ipopt); trajectory optimization
    takes `max_iterations=` and `tol=` on a native method the same way.
    `OptimizationResult.n_iterations` reads `stats["nit"]`; `stats["algorithm"]` →
    `stats["method"]`.
  - *One word per idea, on the runs and the sources.* `step_sys.plot_rollout(rollout=)` →
    `plot_rollout(traj=)`; `compute_trajectory(u=…, input_port_id="left")` and
    `Simulator.solve(input_port_id=)` → `port="left"`, as the blocks say; the hold between
    samples is one keyword and two words on the three tools that read it:
    `TrajectorySource(t, u, interpolation="previous")` → `TrajectorySource(t, u, hold="zoh")`
    (`"linear"` the default, `from_trajectory(hold=)` with it, `source.hold` the attribute),
    and the step model's `evaluator.rollout(…, hold="foh")` → `hold="linear"`, as the noise
    sources already said.
  - *Keyword-only where every sibling already is.* `PlanningProblem(sys, *, x0=, cost=, …)`;
    a system's `compile(*, backend=, verbose=)` (`plant.compile("jax")` →
    `plant.compile(backend="jax")`, the module function `compile(system, *, backend=, …)`
    with it); `sys.animate(traj=None, *, speed=, …)` and `sys.render(x, u, t, *, is_3d=, …)`;
    `MLP(input_dim, output_dim, *, hidden=, …)`; `Sys2Gym(sys, cost, *, dt=, …)`;
    `NativeSampledSystem(state_dim=0, *, sample_period=, input_dim=, expose_state=)`, the
    port shortcuts of a `System` but the output, declared in seconds (`output_dim=` then
    added). The reverse:
    `evaluate(problem, controller, dt=None, *, …)` takes `dt` by position, as
    `problem.compile(controller, dt)` does.
  - *Removed: no caller, or against a rule.* `validate=` on `feedback`, `closed_loop` and
    `autowire` (it switched off the algebraic-loop check, which now always runs);
    `PlanningProblem.has_goal` and `has_cost` (write `problem.Xf is not None`,
    `problem.cost is not None`); the `COMPILE_BACKEND_AUTO` re-export of
    `minilink.simulation.simulator` (`backend="auto"`); `InputPort.get_default_value` and
    `signal.set_nominal_value(v)` (read `port.nominal_value`, assign
    `signal.nominal_value = v`); `RRTPlanner.reached_goal` and `.iterations`, and RRT*'s,
    copies of the record (`solution.record.reached_goal`, `solution.record.n_iterations`);
    the comparison's record `GivenPolicy` → `GivenController`.
  - *Library-internal helpers, one name each.* The problem's five checks (`coerce_horizon`,
    `coerce_state`, `require_type`, `check_state_shape`, `require_member`) and the
    `Optimizer`'s `start_vector`, `decision_vector` and solve panel
    (`print_program_preamble`, `print_program_report`) are module functions, no longer
    methods; `steps_of`, `planner_tree_parts` and `require_cost_to_go` have one body each (MPPI's
    refusal of a `dt` that does not divide the horizon now says `dt=… must divide the horizon
    …`); MPPI's episode tree is `episode_leaves` and the step problem's check
    `coerce_n_steps`, beside `problem_leaves` and `coerce_horizon`. A sampled block's
    predicates read as questions: `SampledSystem.counts` → `is_tick_law`, `resolves` →
    `is_integrated`; `minilink.core.sets.is_bounded(box)` → `has_finite_face(box)`.
  - *The drawing shortcuts write their keywords out.* `sys.plot_input_output_map(…)`,
    `sys.plot_control_law(…)` and a sampled loop's `animate(…)` take the named keywords of the
    function they draw with, so an editor shows them (a misspelt keyword is refused at the call);
    `plot_diagram(show_inline=True)` → `plot_diagram(show="inline")`, `show_pdf=True` →
    `show="window"`, the vector PDF in the system's viewer; `show=True` still picks the place
    (inline in a notebook, a window in a script) and `show=False` builds the graph only.
  - *One plotting contract.* Every `plot_*` takes `renderer=`, `show=` and `ax=` and returns a
    `PlotResult`: `fig, ax = plot(...)` → `result.figure`, `result.axes` (the scene, track,
    tree, cost-field, cost-to-go and MPC-futures plots returned a pair); `show=True`, the
    default, shows the figure a plot makes, and `show=False` is strict: that figure is
    shown by `result.show`, not by `plt.show` or the end of a notebook cell. `ax=` takes
    matplotlib axes (`ax=first.axes`); a plot drawn on given axes only draws. Every drawing
    verb writes its keywords out, its own first, then `renderer`, `show`, `ax`
    (`Scene.plot`, `ReferenceTrack.plot` and the planners' `animate*` took `**kwargs`). A
    plot of several slices (`x_axis=[0, 2], y_axis=[1, 3]`) returns one record of panels
    side by side, where it returned a list. `plot_scene` and `plot_cost_field` take
    `grid_shape=` (was `grid=`), `animate_control_law` `u_axis=` (was `axis=`); the four
    control plots and `plot_trajectory` take `title=`, as `plot_bode`, and every plot takes
    `figsize=None` (the scene, track and tree plots had a size as their default). On the
    figures: the control plots write their units in brackets (`Time [s]`, `Magnitude [dB]`,
    `Frequency [rad/s]`, `Real axis [1/s]`; they read `Time (seconds)`, `Magnitude (dB)`),
    and a run over a field is a black path with a green dot and a red star, named
    "trajectory", on the phase plane as on the cost-to-go (the phase plane drew it orange,
    the cost-to-go named it "closed loop"). A file is written by the record:
    `plot_diagram(filename=)`, `animate(html=, save=, file_name=)`, RRT's
    `animate_search(save=)` and value iteration's `animate_cost_to_go(save_path=)` →
    `.save(file_name)` on what the call returns; `animate(native=)` is gone (Meshcat draws
    changing geometry itself) and `sys.render` and `animate_modal` return records.
    `plot_diagram(show="pdf")` → `show="window"`. Removed: `PlotResult.payload`, `FieldGrid`,
    `sample_field_costs`, `plot_cost_field_exports` (loop over the layers and `.save` each),
    `ControlFigure`, `SignalPlotSpec`, `PhasePlaneSpec` (one `FigureSpec`);
    `plot_cost_field_3d(...)` → `plot_cost_field(..., is_3d=True)`; `plot_track(waypoint_color="none")`
    → `show_waypoints=False`. `is_3d=True` on a cost-to-go draws the surface alone. A Plotly
    figure has the size of its matplotlib twin (150 px per inch).
  - *The impedance laws take the PID family's signature*:
    `Impedance(dof=1, *, Kp=10.0, Kd=1.0, …)` → `Impedance(Kp=10.0, Kd=1.0, *, dim=1,
    tracking_ref=False, …)` and `IntegralImpedance(Kp, Ki, Kd, *, dim=1, …)`, so
    `Impedance(10.0)` is a stiffness of 10, no longer a 10-axis block; `dof=` → `dim=` and the
    attribute `.dof` → `.dim`, as `PD(Kp, Kd, *, dim=1)`. `JointImpedance` and
    `TaskImpedance` take the plant and keep its `dof` (a manipulator's joints).
  - *The linear models*. `linearize(plant, x_bar)` returns a
    `LinearizedSystem`, `ẋ = f(x̄, ū) + A (x − x̄) + B (u − ū)`, `y = h(x̄, ū) + C (x − x̄) +
    D (u − ū)`, in the plant's own coordinates, ports, labels and units (it returned an
    `LTISystem` in the deviations whose `f` ignored the `x_bar` it stored, so
    `lqr(lin, Q, R) @ lin` settled the upright pendulum at 6.27 rad); its `params` hold
    `A, B, C, D` and the point (`x_bar`, `u_bar`, `y_bar`, the drift `dx_bar = f(x̄, ū)`),
    read as `lin.x_bar`; its nominal state is `x̄`, its `x0` the plant's; `lin.deviation_model()`
    is the pure `LTISystem` with Δ labels (they read `Delta θ`). A step or sampled system gives
    `LinearizedStepSystem` (`x_next_bar = F(x̄, ū)`), its deviation model a `DiscreteLTISystem`.
    `LTISystem(A, B, C, D)` and `DiscreteLTISystem` are pure: `x_bar=`, `u_bar=`, `y_bar=` and
    their attributes are gone (a model from arrays sits at the origin). The analysis verbs read
    `A, B, C, D` only, no number moved, and warn on a linearization off an equilibrium; a
    design verb reads the point from the linearization, and a point given with a linear model
    linearizes it there (it was refused). A linearization's step response is titled
    "Linearized" and drawn as the deviation `Δy`. The matrices stay methods, `lin.A`; a
    method passed where its matrix goes (`lqr_gain(lin.A, …)`) is refused with the call to
    write. `sys.get_u_from_input_ports` → the read-only `sys.u_nominal`.
  - *`Step` reads its final level first*:
    `Step(initial_value=None, final_value=None, step_time=1.0)` →
    `Step(final_value=1.0, initial_value=0.0, step_time=1.0, *, port="y")`, so `Step` is the
    unit step at `t = 1 s` (it was zero) and `Step(1.0)` steps up (it stepped down); a scalar
    level takes the other level's size. A bare `Step`'s numbers move once.
  - *A plant's signals*: positions, then their rates; a rate
    `d<position>` unless the textbook names it; bare units, the plot adds the brackets; default
    labels counted from 1. `QuarterCar` and `ConstantSpeedHelicopterTunnel` were rates first,
    `[dy, y, x]`: their state is `[x, y, dy]` (`x[0]` the forward position, `x[2]` the vertical
    rate). `MechanicalSystem`'s default labels `"Angle 0"`, `"Velocity 0"`, `"Torque 0"` →
    `q1`, `dq1`, `u1` (units `"rad"`, `"rad/s"`, `"Nm"`, they read `"[rad]"`, `"[rad/sec]"`,
    `"[Nm]"`), `GeneralizedMechanicalSystem`'s → `q1`, `v1`, `u1`; a manipulator's task ports
    read `p1…`, `dp1…` in `"m"`, `"m/s"`, and the robotic and model-based laws' inputs
    `q1…`, `dq1…`.
  - *`ModelPredictiveController` is the class*: it was a function
    returning a `PredictiveController`; the class takes the function's signature,
    `ModelPredictiveController(planner, *, inputs=None, delay=False, warm_start=True,
    backend=None, verbose=False)`, so `isinstance(mpc, ModelPredictiveController)` holds and
    `PredictiveController` is gone. Import it from the teaching facade,
    `from minilink.control import ModelPredictiveController` (the
    `minilink.planning.trajectory_optimization.mpc` export stays).
  - *The optimizer's method names the algorithm*:
    `method="scipy_slsqp"` → `method="slsqp"`, `"scipy_trust_constr"` → `"trust-constr"`
    (SciPy's own spellings), on `Optimizer`, trajectory optimization (its default is
    `"slsqp"`) and the MPC presets; the old strings are refused. `backend=` (the array module)
    and the method select the implementation through one table keyed `(method, backend)`;
    every method runs as before on NumPy and JAX.
  - *A port and the box it builds say the same word*:
    `add_input_port(…, lower_bound=, upper_bound=)` → `add_input_port(…, lower=, upper=)`,
    `add_output_port` and `connect_new_output_port` with it; the attributes
    `port.lower_bound`, `state.upper_bound` → `port.lower`, `state.upper`, as the box
    (`port.box.lower`), the sets, `Saturation` and the program already said. A limit a law
    applies to a named signal keeps that signal's name (`u_min`, `u_max`, `delta_max`).
  - *Added, nothing breaks:*
    `QuadraticCost(Q, R)` (`S`, `x_bar`, `u_bar` zero by default); `lower`, `upper`, `dim` on
    `BoxInputSet` and `Uniform`, `dim` on every set and field that knows its size,
    `BallSet.sample` and `SingletonSet.sample` (so a ball is a start a problem draws from);
    `CostFunction.h` zero by default (a running cost writes `g` only); `Gain(2.0)` one channel
    (`dim=1`, it was refused), `Integrator(dim=1)`, `Saturation` with one end stop per channel;
    `poles(sys, x_bar)` on `minilink.analysis` and the root (the linear model's eigenvalues, in
    `z` on a step system); `print(lqr(…))` shows `K`, read-only as `ctrl.K`;
    `sys.plot_nyquist(…)` beside the other one-channel plots; `step_sys.linearize(…)` as on
    a continuous system (`step_sys.transfer_function(…)` with it, then refused);
    `diagram.add_subsystem(sys)` without an id (the operators' default, returned); `StepPlanningProblem.replace`; a scalar
    `u` on a one-input `compute_rollout`; a sampled `u` off the run's grid refused naming
    `n_samples=` and `dt=`; `verbose=False` on the LQR, RRT, RRT* and MPPI planners' `solve`
    (the record printed), `callback` a list of callables on trajectory optimization and
    `Optimizer.solve`, `params=` on value iteration's `solve_steps`, `show=` on
    `plot_signal` and the learning curves; `sensitivity(plant, controller, …)` (and its three
    siblings) positional, the plant read on `bode`'s channel with `of=` / `wrt=` (a plant of
    several channels was refused); on the facades: `LTISystem`, `LinearizedSystem`,
    `MechanicalSystem`, `step_info` and `poles` on the root, `Margins` and `StepInfo` on
    `minilink.analysis`, the shaping functions on `minilink.core`.
  - *The planning plots take one keyword set and return a `PlotResult`*: `sol.plot_cost_to_go(*, x_axis=0, y_axis=1, anchor=None, bounds=None,
    grid_shape=(51, 51), t=0.0, jmax=None, is_3d=False, trajectory=None, title=None,
    renderer="matplotlib", show=True, ax=None)` and `sol.plot_control_law` alike (with `u_axis=`, no
    `jmax=`), written out instead of `**kwargs`, on `PlanningSolution` and every planner (a thin
    call to the latest solution; value iteration keeps `field=`), a grid planner's table drawn
    on its own nodes. Value iteration's and the tabular learner's plots returned `(fig, ax)`
    and the comparison's `(fig, axes)`: every planning plot returns a `PlotResult`, read
    `.figure` and `.axes` (`fig, ax = planner.plot_cost_to_go` →
    `result = planner.plot_cost_to_go; result.axes`). `jmax=None` is now the failure cost on
    a grid planner, as its default was; `jmax=np.inf` gives Matplotlib's own scale (it was
    `jmax=None`). Keywords outside the set (`cmap=`, `vmin=`, `overlay_labels=`) are the grid's
    and the controller's own plots'.
  - *A grid planner's tables, one name.* `DynamicProgrammingResult` → `ValueTables` (it holds
    `J` and `pi`), read as `solution.record.tables`; `planner.result` → `planner.tables` on
    value iteration and on the tabular learner, one meaning on both, the latest solution's
    (`None` before a solve). The tabular learner's `result` was the table as it stands: that is
    `planner.greedy_tables` (`J = min Q`, `pi = argmin Q` of the live `planner.Q`).
  - *A record's cost, named by its quantity.* RRT's (and RRT*'s) `record.cost` →
    `record.path_cost`; the tabular and the neural learners' `record.cost` →
    `record.episode_cost` (the mean episode cost at the end of training). The objective at
    the solution kept `cost`: the `Optimizer`'s result, trajectory optimization's and MPPI's
    records (then renamed `J`, and `episode_cost` `mean_episode_cost`).
  - *An evaluation's two costs.* `Evaluation.cost` → `raw_cost`: the run's discounted integral
    and terminal cost, before the failure charge; `J`, the score every statistic reads, is
    unchanged (the raw cost plus the failure cost of a failed or missed run). Its one-run
    `str` reads `raw cost = …`.
  - *Every record times its solve.* `solve_time_s` on every planner's record, as trajectory
    optimization's already had: value iteration's (`solve` and `solve_steps`), the LQR's
    Riccati record, RRT's and RRT*'s, MPPI's, the tabular and the neural learners'; the wall
    time of the user's verb without the evidence's scoring, `None` on a compiled face's solve.
    Each record's one-line `str` ends with "solved in … s". The neural learner's
    `train_time_s` stays beside it: it counts every training of the planner, its collections
    and updates only.
  - *The RL planner speaks minilink's words*:
    `ReinforcementLearningPlanner(n_envs=)` → `n_rollouts=` (the rollouts simulated in
    parallel, as MPPI says), its `n_steps=` → `n_steps_per_update=` (each rollout's control
    periods per collection, the data of one update; `n_steps` keeps one meaning, a horizon's
    transitions), read back as `planner.n_rollouts` and `planner.n_steps_per_update`;
    `policy=` → `actor=`, the block it trains, read back as `planner.actor` (the handed-out
    copy stays `solution.controller`; the `…Policy` classes keep their names).
    `planner.learn(n)` → `planner.solve(n_timesteps=n)`: each solve continues the training where
    the last one stopped, as `learn` did, and hands out its copy of the law;
    `planner.predict(x)` is gone: the law is `solution.controller` (or
    `planner.actor.action(x)`), an exploration draw the planner's `exploration_policy`
    (`sample`, then `input`); `predict` is Stable-Baselines3's word, read by `SB3Controller`.
  - *Four words, one meaning each*: `cost` the cost
    object, `J` a scalar, `objective` the criterion over draws, `cost_to_go` the function.
    A record's scalar `.cost` → `.J`: `OptimizationResult`, `TrajectoryOptimizationRecord` and
    its iterates (`TrajectoryOptimizationIteration`), `MPPIRecord`, and a compiled solve's
    `status["cost"]` → `status["J"]` (MPC's `STANDARD_STATUS`); the printouts still read
    `J* = …` / `J = …`.
  - *The running cost signals.* `traj.with_cost(cost)` and `plot_cost` write `"dJ"` (was
    `"cost_rate"`) and `"J"` (was `"cost"`); the continuous `"J"` now adds the discounted
    terminal cost `e^{−ρ(t_N − t0)} h(x_N, t_N)` at its last sample, as a step problem's
    rollout already did with `γᴺ h`, so its last value is the run's `J` (an evaluation's
    `raw_cost`, `compute_cost`): the one number that moved, and only where the cost writes an
    `h`. The step problem's `rollout` signal `"cost"` → `"J"`, its values unchanged.
  - *Cost-to-come.* RRT/RRT*'s `node.cost` → `node.cost_to_come`, a live step's and an RRT*
    snapshot's `best_cost` → `best_cost_to_come`, `planner.best_goal_cost` →
    `planner.best_path_cost`; `Edge.cost`, the
    edge's own cost, keeps its name. MPPI's internal `path_cost(...)` → `rollout_cost(...)`.
  - *The learners' records.* `episode_cost` → `mean_episode_cost`, on the tabular and the
    neural learner. `Evaluation.raw_cost` and tabular learning's `greedy_tables` are kept.
  - *One verb on both learners*:
    `TabularLearningPlanner.learn(n)` → `solve(n_episodes=n)`, which continues the learning
    from the table as it stands, as the RL planner's `solve` does, and hands out the greedy law.
    The learners' `record.history` entries write each episode's (tabular) or iteration's (RL)
    cost as `"J"` (was `"cost"`): a scalar is `J`.
  - *The design verbs*: `trajectory_lqr` → `lqr_trajectory`, beside
    `lqr`, `lqr_finite_horizon` and `lqr_gain_schedule`; their length `tf=` → `horizon=` (`tf` is
    an absolute end time). `StateObserver(A, B, C, L, D, x_bar=, u_bar=, y_bar=)` →
    `StateObserver(model, L)`, reading `A, B, C, D` and the operating point from a
    `LinearizedSystem` (an `LTISystem` about the origin): the matrix form is
    `StateObserver(LTISystem(A, B, C, D), L)`, the estimate's labels the model's with a hat.
    No number moves.
  - *Class names*: `VanderPol` → `VanDerPol`, `ThreeBodyProblem`
    → `ThreeBody`, `StructuralResult` → `StructuralProperties` (what `controllability` and
    `observability` return; its printout says so). Their display names follow the class.
  - *The smaller ones*: a `CallableSet(margin, params=None)`
    requires its margin (`margin_fn=` → `margin=`; `contains_fn=` is gone, membership is
    `margin ≥ 0`); `EllipsoidSet.from_matrix(center, P, level)` added; a path's
    `path.sample(s)` → `path.at(s)`; `Source.plot_signal` is gone with the sources demo and
    the `__main__` that existed for it (`source.compute_trajectory(tf=…)`, then
    `source.plot_trajectory`, which now plots a source's output by default);
    `diagram.connection_verbose` is gone (`connect` prints nothing); the program's start
    `program.metadata["z0"]` → `program.z0`, the `Optimizer`'s default;
    `RRTPlanner(max_nodes=)` (and RRT*'s) → `max_iterations=`, the cap it always was.
    `LowPassFilter(cutoff_hz=)` and `Sine(omega=)` keep their units, the docstrings say why.
  - *A run's grid ends at `tf`*: a `dt` that does not divide the run shortened
    nothing and overshot (`[0, 0.3, 0.6, 0.9, 1.2]` for `tf = 1`); its last step is now shorter
    and lands on `tf` (`[…, 0.9, 1.0]`), the fixed-step solvers (`rk4`, `euler`) taking it as
    it is. Numbers move only on such grids, and only at their last sample (a run on the
    automatic step of a loop whose step does not divide `tf`, for one).
  - *A held plan is scored as planned*: the evidence of RRT's,
    RRT*'s and MPPI's plan (a `TrajectorySource` holding each sample) feeds the plant its
    sample held over each step, as `plant.compute_trajectory(u=plan.u, dt=…)` does, so
    `solve(evaluate=True)` and `evaluate(problem, solution.controller, dt=…)` on the plan's own
    `dt` reproduce the plan (the swing-up's RRT plan, which reached its goal while its replay
    missed it at `dt = 0.05` and `0.01`); the block handed out is unchanged. Every planner is
    scored over the problem's horizon: a plan shorter than it holds its last input
    after it ends, and an infinite horizon runs the evaluator's default 10 s, as value
    iteration's and the LQR's evidence (RRT's ran its path's own length there); the record's
    "goal reached" stays the search's.
  - *The discrete models are tick laws*:
    `DiscreteLTISystem(A, B, C, D, period=Δ)` and `LinearizedStepSystem`'s `period` are gone,
    `x⁺ = A_d x + B_d u` per tick; seconds come only from a clock, `model % Δ`, whose
    `sample_period` the analysis reads, so `bode(lin % Δ)` is the rad/s Bode the period gave
    (the same numbers) and `bode(lin)` the per-tick one; `linearize` of a sampled loop returns
    the tick law, and the printouts say "per tick". A clocked linear model's step response is
    titled "Linear", as the model's.
  - *A length is a horizon*: the problem
    evaluator's `pe.tf` → `pe.horizon` (the run's length), `LyapunovCertificate.verify(tf=)` →
    `verify(horizon=)`.
  - *A transfer function is continuous*:
    `transfer_function` refuses a step or sampled system, "a transfer function is continuous;
    design on the continuous plant, then `% dt`" (it returned a continuous block holding the
    coefficients of `G(z)`); so do `StateObserver` on a step model (it ran the discrete
    matrices as a continuous `dx̂`) and `luenberger` on a step or sampled system, which hands
    out that observer. A gain stays fine on a discrete model, its poles read in `z`:
    `place(model, poles)` and `luenberger_gain(A, C, poles)`.
  - *`ThreeBody`'s state, positions first*:
    `[r1, v1, r2, v2, r3, v3]` → `[r1, r2, r3, v1, v2, v3]`, its labels, units and figure-eight
    `x0` with it (`x[0:9]` the positions, `x[9:18]` their rates); the numbers move only by
    that permutation. RULES words "positions, then rates" as a style guideline, not a rule
    enforced on a user's plant.
  - *A sampled-data law takes `output_dim=`*, like
    its siblings: `NativeSampledSystem(state_dim=0, *, sample_period=, input_dim=,
    output_dim=, expose_state=, y_dependencies=)`, the output `y = h(x, u, t)` the law's own
    `h`, in seconds; a law that writes no `h` is refused (the inherited `h` reads the law's
    first output port, so `y` would read itself).
  - *RRT*'s account is its record's*:
    the planner's copies `planner.converged`, `planner.best_path_cost` and `planner.history`
    are gone; read `solution.record.converged`, `record.path_cost` and `record.history`
    (`animate_convergence` reads the latest solution's).
  - *A port's nominal value is checked*:
    `signal.nominal_value` is a property; an assignment (`plant.inputs["u"].nominal_value =
    …`, `plant.state.nominal_value = …`) is checked against the signal's `dim`, as the
    constructor's keyword was, and kept as its own flat float copy (it was stored as given,
    any size); the module function `nominal_of` is gone.
  - *A solution holds the planner's tree*: `solution.params` is
    the planner's complete tree, a copy (the problem's parts it reads, `"method"`, `"seed"`),
    on every planner, so `planner.solve(params=solution.params)` solves it again (it held the
    problem's tree, and the call was refused for its missing `method` and `seed`). The
    problem's parts keep their paths (`solution.params["plant"]["m"]`).
- 2026-11-15 (a prototype returns the object it computes, not a certificate):
  `region_of_attraction(sys, x_bar, …, *,
  method, Q, n_samples)` returns the region itself, the `EllipsoidSet` `{V ≤ c}` (its center the
  equilibrium, `params["P"]`, `level`, `field` the `QuadraticField` `V`), and
  `plot_region_of_attraction(sys, regions, …, *, basin, trajectories)` draws one or several on
  its loop. `LyapunovCertificate`, `VerificationReport`, `verify` and the options
  `window=`, `search=` and the plot's `detail=`, `verified=`, `bounds=`, `n_samples=` are
  gone; `method=` now names what blocks the level, `"lyapunov"` (the default) or
  `"simulation"`. The level search shrinks the region by draws inside it until none has
  `V̇ ≥ 0`: the same levels in two states, and in four (the cart-pole) a level 3.3 times
  smaller, the old box sampling having missed states where `V` grows.
- 2026-11-15 (a tool returns arrays before a new object): `controllability` and `observability` return the tuple `(matrix,
  rank)` (`ctrb, rank = controllability(sys)`, controllable when `rank == sys.n`), and
  `StructuralProperties` is gone with its `is_full_rank` and printed verdict.
- 2026-11-15: `margins` returns the
  tuple `(gm, pm, w_pc, w_gc)`: the gain margin a ratio (`20 log10(gm)` in dB, the unit the
  Bode note still prints), read at the phase crossover `w_pc`, and the phase margin in degrees,
  read at the gain crossover `w_gc`; `Margins` is gone.
- 2026-11-15: `step_info` returns a
  dict of the step figures by name (`rise_time`, `settling_time`, `overshoot` in percent,
  `peak`, `peak_time`, `steady_state`), and `StepInfo` is gone.
- 2026-11-15: value iteration's and
  the tabular learner's tables are arrays on their record, `solution.record.J` and
  `solution.record.pi` by node (and value iteration's `record.history`, `record.schedule`);
  `ValueTables` is gone with `save`/`load`, the shortcut `planner.tables` and the tabular
  learner's `greedy_tables`; the grid plots take `(grid, J)` and `(grid, pi)`, the animations
  `(grid, record)`.
- 2026-12-02, the scoring layer on its two layers:
  - *The draws are a tree the caller holds.* `problem.compile` loses `n_trials` and `key`:
    `J.realize(key, n_trials)` returns the run's tree, the start and each drawn leaf one value
    per run, and `J(p)`, `J.evaluate(p)` and `J.program(wrt, bounds, params=p)` take a tree
    only (`J.evaluate(key=, n_trials=)`, `J(p, key, n_trials)`, `J.program(wrt, key=,
    n_trials=)` and `J.trajectory(key=)` are gone). A sweep written by hand (a leaf with one
    more leading dimension) is one call. The user-facing verbs keep `n_trials` and `key`.
  - *The program is a verb of the problem and reads its own `z` back.* `problem.program(
    controller, wrt, bounds, n_trials=, key=)`; `program.unpack(z)` is the run's tree at `z`
    and `program.z0` the start; `J.pack` and `J.unpack` are gone.
  - *Scoring a solution is an explicit second step.* `solve(evaluate=True)`, its `n_trials`
    and `solution.evaluation` are gone: `problem.evaluate(solution)` scores, on the solution's
    own step `solution.dt` when no `dt` is given (`problem.compile(solution)` reads it, so
    every verb does). A step problem has
    `step_problem.evaluate(controller, n_trials=, key=)`. The explicit score is the option's
    on the same backend and episode length.
  - *Names.* `realize(key, n_trials)` (the bare `n` gone); a stateful subsystem's start in the
    run's tree is `tree["subsystem_x0"][id]`, its own entry its `params` alone;
    `J.live_plot(wrt)` → `live_plot(J, program)` of `minilink.planning`; `planner.params` is a
    copy on every problem.

- 2026-12-03: `Boat2D`'s input box is the thrusters' force, `[-10000, 10000]` N surge and
  `[-1000, 1000]` N sway (it was `±5`).

Also gone, with what to write instead:

- the three car classes that were one plant in another look: `KinematicCar` →
  `KinematicBicycle()` with `car.params["a"] = 2.0`, `car.params["b"] = 3.0` and
  `car.skin = car_skin_3d` (of `minilink.graphical.catalog`); `DynamicBicycleCar3D` →
  `DynamicBicycle()` with `car.skin = car_skin_3d`; `UdeSRacecarDyn3D` →
  `UdeSRacecarDyn(wheel_angles=True)`;
- a planner's `solution_trajectory()` → `solution.trajectory`, and `open_loop_policy(traj)` →
  `solution.controller` (an open-loop planner's is the plan as a source block);
- a set's and a distribution's `with_params(p)` → the verbs take the numbers,
  `margin(z, t, params=p)`, `contains(z, t, params=p)`, `sample(key, n, params=p)`;
- a static block's `compute(u)` (`Gain`, `Sum`, `Mux`, `Saturation`, `MLP`) → its output map,
  `block.h(x, u, t, params)`;
- `DynamicProgrammingPlanner.animate_cost2go` → `animate_cost_to_go`;
- `Trajectory.nearest_index(t)` → `np.abs(traj.t - t).argmin()`;
- `PlanningProblem.move_start(x0)` → `problem.replace(x0=x0)`.

**Added:** the car ladder's upper rungs, `DrivetrainBicycle`, `SuspensionCar3D`, `FormulaCar3D`
and `OffRoadCar3D`; the path-tracking law `Stanley`; `BouncingSpheres` (contact); the
planner's compiled face (DESIGN §6) and the MPC on it (DESIGN §4); the scoring layer on its two layers
(DESIGN §6); `CHANGELOG.md`.

**Removed from the repository-only experimental tier** (no stability promise, not in the
wheel): the symbolic mechanics and the JAX engines (`experimental/symbolic/`,
`experimental/engines/`); the C export moved to `experimental/c_export/`.
