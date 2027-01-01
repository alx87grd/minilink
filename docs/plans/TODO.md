# Minilink workboard

The one list of open work. A row says what the step is, what was already decided about it, and
when it is done; its id, in parentheses, is only an anchor for commits and other documents.
**[ask]** marks a row that waits for the maintainer's choice, **(parked)** one he has seen and
postponed. List them with `grep -n "\[ask" docs/plans/TODO.md`. The other rows are
agent-managed. A row leaves this file when it lands or is dropped.

The open design questions are in [QUESTIONS.md](../dev/QUESTIONS.md), the defects a user can hit
in [KNOWN_ISSUES.md](../dev/KNOWN_ISSUES.md), the direction in [ROADMAP.md](../dev/ROADMAP.md).

**The former plans and reviews** were deleted on 2026-12-29. A row that says "design: `x.md`"
means the full text, read with `git show acbaab6a:docs/plans/x.md`.

| Section | Holds |
| --- | --- |
| [§1](#1-the-plan) | the plan, and how the simplification is judged |
| [§2](#2-the-simplified-core-paused) | the simplified core (paused) |
| [§3](#3-small-work-any-time) | small work, any time |
| [§4](#4-features-on-the-core) | features |
| [§5](#5-v09-and-v10) | the freeze, v0.9 and v1.0 |
| [§6](#6-ideas) | ideas, and what was declined |

## 1. The plan

**The order** (the maintainer, 2027-01-01): the finished features ship as v0.6, the fair
comparison follows (§4), then the simplified core as v0.7 (§2, paused since 2026-12-15 and
reopened part by part), then the other features of §4.

**What v0.6 waits for:**

- the maintainer's review of `dev-alex`: trajectory optimization on long horizons, imitation
  learning, system identification, scaled solves, and the new examples below.

**The examples to review** (all in `examples/new_features/`; a line leaves when it is reviewed):

- trajectory optimization: `crane_minimum_time.py`;
- system identification: `car_tires_from_a_driving_log.py`;
- imitation learning: `car_imitates_a_driver.py`, `diffusion_policy_two_answers.py`,
  `push_t_diffusion_policy.py`;
- robot arms: `robot_arm_from_urdf.py`, `robot_arm_from_dh.py`,
  `robot_arm_trajectory_tracking.py`;
- live simulation: `game_pendulum_pid.py`, `game_push_t.py`.

**The release that simplifies the core (v0.7).** Every name the kept examples, the
tutorials and the teaching notebooks use keeps its name and behaviour; a name nothing kept uses
may go, listed in the CHANGELOG under "Removed". What waits for it:

- the rows of §2;
- `Pendulum`'s default inertia becomes `I = 0`, the textbook point mass (ruled 2026-11-10:
  `ω = √(g/l)`, 3.13 rad/s for `m = l = 1`, against 2.21 today); the letter `I` stays;
- the numbers students see re-pinned once: notebook outputs, course figures, the figures of
  `docs/pipeline_figures.py`, the README's table.

**A release** takes the maintainer's go, on a commit where CI, the nightly, the scenarios at full
size, the docs build and jaxnet's tests all pass. Then the pull request into `main`, the tag
(pushing it publishes on PyPI) and the re-pins of the other repositories.

**How the simplification is judged** (the maintainer, 2026-11-12):

- It is measured in lines removed, not in code rewritten at equal size. The orientations, which
  no check enforces: library 55 000 to 60 000 lines (84 000 today), tests 12 000 to 15 000,
  benchmarks 1 000 to 2 000, governance and plans 1 500 to 2 000, 12 to 15 example scripts,
  6 to 8 tutorials.
- Nothing is deleted before his ruling, one decision at a time, with what each cut would lose.
- "Reads like a textbook" is the bar of the core math objects (the plants' equations, the laws,
  the planners' algorithms). The machinery and the drawing code are judged on robustness.

**The gates of a change of code:** a restructure agrees to `rtol 1e-6` against a seeded capture;
an intended number change is reported before and after, and re-pinned in its own commit; a rename
lands with all its callers and no alias.

`claude/cleanroom-run` is a read-only prototype: it is never merged, and it is deleted once the
simplified core is done.

## 2. The simplified core (paused)

### Whole pieces that could go

- [ ] **The maintainer's pass over the features** **[ask]**: the core is cut one decision at a
  time, by what no kept example and no course notebook uses; a feature's tests leave with it.
- [ ] **Options no consumer takes** **[ask]**, about 800 lines, one ruling and one commit each:

  | Option | Lines |
  | --- | --- |
  | a step problem evaluated, realized or replaced | 236 |
  | the simulation of a static block | 187 |
  | `PlanningProblem.program`, `Trajectory.save`, `BallSet.sample`, `angle_features` | 126 |
  | the simulator's `verbose` reports | 97 |
  | `CostDensityField` and its surface plot (teaching uses `plot_cost_field` once) | 71 |
  | `planner_at` | 34 |
  | the stiff solver's Jacobian | 23 |
  | adaptive integration in the planning evaluator | 15 |

  An option whose two cases share one body costs nothing to keep and is not a cut.
- [ ] **The catalog in two layers** (K8) **[ask]**: the root prelude trimmed to the course plants,
  `minilink.catalog` the flat index of every supported plant, and the unsupported plants moved
  to `minilink/experimental/catalog/`, out of the wheel. Ruled 2026-11-07: a plant is supported
  if a kept demo, a course notebook or a tutorial uses it; the list goes to the maintainer. Then
  CI's gate imports nothing under `minilink/experimental/` but the C export's smoke test (K9).
- [ ] **The root list** **[ask]**: at the end of v0.7 the agent drafts it from what the kept demos
  and the course notebooks import; a name that leaves the root stays on its band's facade.
- [ ] **Leftovers with one caller or none**: `camera_eye_position`, `ensure_objects`,
  `get_system_block_html`, `spring_line` beside `spring_between`; **[ask]** `track_scene` and its
  floor (about 190 lines, drawn by no demo) and the exporter interface of the diagrams (45).
  `numbers_key`, `frozen_at` and `stiff_tires` are read by the tests: check first.
- [ ] **Removals and moves proposed earlier** **[ask]**: the racecar's 3-D skin, `meshes.py` and
  its assets beside the plant; `Sys2Gym` and `SB3Controller` to the experimental tier once
  teaching retires its Stable-Baselines3 notebooks; `planning/search/` cut to what the two RRT
  demos use; the facade verbs `get_diagram`, `plot_input_output_map` and `render`; the 41
  `__main__` blocks inside library files.

**Ruled to stay:** the value-iteration animations, Plotly and its animation renderer, the C
export, the Dubins steering (it lacks a demo), the search convergence animation, the explicit
keyword forwarders. **Recommended to keep:** the static simulator, the Gym interface, SAC, the
live Plotly page, the Plotly field layers.

### The same thing written twice

- [ ] **The mechanical family** (S32) **[ask]**: which class is the child of which, first reviewed
  with the maintainer. Proposed: `GeneralizedMechanicalSystem` a child of `MechanicalSystem`
  beside `Manipulator`; one name `H` for the mass matrix; `C(q, v)` against `C(q, dq)`,
  `actuators=` and `qv2x` / `x2qv` aligned; the model-based laws on every mechanical plant.
  `DynamicBicycle` keeps its own base: its ports and extra states do not fit `[q; v]`. Ruled:
  computed torque on a body-frame plant is `v̇_des = Kp N(q)⁻¹ (q_d − q) + Kd (v_d − v)`, a
  non-square `N` refused, and a model-based law refuses an underactuated plant at construction.
- [ ] **The path-tracking laws take the plant** (ruled 2026-11-10): `PurePursuit(car, path) @ car`
  reads the wheelbase, the steering limit and the pose from the car; the same for `Stanley` and
  `LineOfSight`. Done when each law closes on three catalog cars.
- [ ] **The bicycles on one hook** **[ask]**: `DrivetrainBicycle` repeats the speed, slip, grip,
  IMU and load-transfer methods of the dynamic bicycle; written through `wheel_rate_and_steer`,
  105 to 215 lines go. The cost is readability: a rung no longer shows its equations on one page.
- [ ] **The sampled problem as one object** **[ask]**: `PlanningProblem` → `StepPlanningProblem` →
  `StepModel` → `SampledCost` → `RolloutEnvironment` are five layers for "the problem at `dt`".
  Not a clean-up of its own: it is the first step of the next feature built there (deep
  Q-learning, the discrete Kalman filter), with two design reviewers and a seeded capture of value
  iteration, MPPI and PPO. Dropped: one shared sweep for flow and step diagrams.
- [ ] **One outline per primitive for the flat renderers** **[ask]** (450 to 550 lines): matplotlib,
  Plotly and pygame each compute every shape's outline. A few small visible changes, checked by
  eye. With it: one overlay for `HorizonPolyline`, `TrajectoryPolyline` and `SceneHistory` (120
  lines, three importable names leave), Meshcat's geometry keys (150), and whether `is_3d` stays
  on the flat renderers, which no demo uses. Design: `graphical-simplification.md`.
- [ ] **Small twins**: `require_integer_key`, `require_mechanical_plant`, `require_manipulator`,
  `require_members` written twice; the heatmap, the surface and `plot_control_law` built in
  `planning/plotting.py` and again in the value-iteration plots; the two fixed-step solvers'
  shared setup; the `print_solve_*` functions (60 lines, public text).
- [ ] **The discounted cost in one home**: `∫ e^{−ρ(t−t₀)} g dt + e^{−ρT} h` on samples is written
  three times, equal to `rtol 1e-6` and not to the bit.
- [ ] **One Gaussian log-density and entropy** for the two policy heads; the RL baselines move.
- [ ] **`StepModel` built one way**, from `discretize_problem(problem, dt)`, which refuses today
  the disturbance sources the RL environment uses.
- [ ] **`parts_view` and `nominal_plant_params`** folded into the problem's held tree.

### The names and calls a user meets

Found by a review of the examples, the tutorials and the course notebooks. Each is a public name
or call, so each is the maintainer's **[ask]**; the longer list of small inconsistencies is in
QUESTIONS.md.

- [ ] `(PID() @ plant).compute_trajectory(x0=[1, 0])` refuses a start of the plant's size.
- [ ] After a loop is simulated, `plant.plot_trajectory()` simulates and plots the plant alone.
- [ ] `loop_trajectory.of(plant)` refuses the plant object; it takes its role or id.
- [ ] `ModelPredictiveController`, `MPPIPlanner`, `array_module` and the MPC drawing helpers are
  not at the root or on a facade.
- [ ] One spelling for the state box on the grid, and an error that names a missing bound.
- [ ] The solution's plots, rather than the planner's, taught everywhere.
- [ ] The operating point of `lqr` and its siblings, `best.params` on a tuning result, and the
  order and shapes of the rollout calls.
- [ ] Small ones: `traj=` against `trajectory=`, `jmax` against `vmax` (A4), and
  `NativeSampledSystem`'s name.

## 3. Small work, any time

### Defects and rules of the core

- [ ] **The MPC's "no plan yet" flag** **[ask]** (parked; KNOWN_ISSUES): a plan at rest equals the
  default guess, so a linearization at rest takes the wrong branch. Recommended: a one-number flag
  in the memory, one more state on every MPC loop. The other option is a NaN default guess.
- [ ] **A plant's list matrices under MPPI** (KNOWN_ISSUES). Done when MPPI solves a plant built
  from lists.
- [ ] **`LongitudinalTorqueCar` near standstill** (KNOWN_ISSUES). Done when a fixed step converges.
- [ ] **The time a precomputed value-iteration grid is read at** **[ask]** (parked; KNOWN_ISSUES): a
  plant that reads `t` is frozen, at `0` on NumPy and at the end on JAX. Recommended: warn, naming
  `precompute=False`.
- [ ] **RRT with sets that move in time** **[ask]** (parked): RRT and RRT* read every set at
  `t = 0` and say nothing. Recommended: refuse such a set now, give the nodes a time when a
  problem with a moving obstacle needs it.
- [ ] **How `dt` meets a horizon it does not divide** **[ask]**: three rules today (shrink the step,
  shorten the last one, refuse). No example or notebook is affected. Recommended: round up
  everywhere a step is numerical, refuse where `dt` is a controller's period.
- [ ] **Evaluate only the signals the state equations read** **[ask]** (parked): 8 to 22 % faster
  on common loops, 4.2 times on one, bit-identical; it changes the evaluator every simulation uses.
- [ ] **Recording** is about 98 % of the time of a default diagram simulation (92.6 ms against
  1.7 ms with `record=None`): look for what can be recorded faster.
- [ ] **A default reseed for random blocks** **[ask]**, in place of the same line in each block.
- [ ] **The default output port declared** **[ask]**, in place of reading an attribute named `port`.
- [ ] **A public face for the step evaluator** **[ask]**: the live simulator reads its internals.
- [ ] **A set that is not a box, as bounds on `U`** **[ask]**: shooting takes its bounding box,
  collocation leaves it to the constraint rows.
- [ ] **The empty `"method": {}`** in a SciPy or Ipopt planner's `params` **[ask]**: drop it or not.
- [ ] **`plot_rollout()` before any rollout raises** **[ask]** (S65): keep, or give a default length.
- [ ] **The two sample periods derived at each read** **[ask]**: plain numbers, as the other hints.
- [ ] Small: the sampled `@` drops a function output port of a one-block diagram; `backend="jax"`
  on a NumPy-only set or cost raises a raw trace error; a params setter that raises can leave a
  diagram half-updated; RRT* recomputes its goal nodes; the transcriptions lower a state set whole.

### The catalog

- [ ] **Every plant states its time constant**: 23 plants with a mode state none and run on the
  1 ms default. 27 of the 31 plants without one end within 1e-6 of a finer step; the two planes
  differ by 0.3 to 0.7 %. `KinematicBicycle` and `UdeSRacecar` take
  `τ = L / (v_max tan δ_max)` with default input bounds (their numbers move).
- [ ] **`BouncingSpheres`' floor** **[ask]**: 70 of the 120 spheres sink deeper than their radius.
  A stiffer floor or lower drops, or the comment corrected.
- [ ] **Catalog hygiene** (S64) **[ask]**: ports that copy the state read its labels; one port layout
  on the bicycles; the hidden `0.01` damping of `Drone2D` and `Rocket` named; `VanDerPol`'s input.
  With it the parameter keys, ruled 2026-11-10 as a judgment and not a hard rule: one textbook
  letter where it is clear (`m`, `l`, `k`, `d`), capitals for matrices, a word when a letter is
  not enough (`CdA`) or clashes (`gravity`), one spelling per quantity, the constructor's keyword
  the same as the key.
- [ ] **The dynamics files' leftovers** (T3): `from_manipulator` sets attributes from outside,
  `linear.py`'s `C` and `D` do not trace in JAX, a pygame game sits in `plane.py`, and the default
  `forward_kinematics` and `J` return zeros instead of raising.
- [ ] **Camera scales and ground lines** (S43) from the plant's lengths, not typed by hand.

### Plots and animations

- [ ] **The plots' port selection** (P10, AC-5): `signals="plant"` selects every port of the block;
  by default each wire is drawn once, colours follow the roles, and `compute_trajectory(show=True)`
  uses the same default. Open: how duplicates are dropped, and a filter for plants with many outputs.
- [ ] **The animation's camera** (P10, AC-6): found when animating, from the one drawable block,
  then the one inside `plant`, then an automatic fit; `camera_priority` goes.
- [ ] **Plots the demos write by hand** (D1.1): an optimizer's convergence, two planners side by
  side, a family of trajectories, several trajectories on one phase plane, the evaluation's costs
  and trajectories; `print(controller)` shows its gains. The demos then use them (D1.4) **[ask]**.
- [ ] **Plotly on a figure assembled by hand**: overlapping colour bars, `share_x` across columns,
  the limits and notes of a 3-D panel; its live plot shows outside the common show step.
- [ ] **`plot_*(show=False)` leaves its figure open** in a script: the record needs a way to close it.
- [ ] **One closing sentence on every plot's docstring**, pointing to `draw`.

### Demos, install, checks

- [ ] **The tutorials** **[ask]**: which 6 to 8 of the 18 notebooks stay, in one numbered sequence
  or grouped; then the sweep to the demo rules, one file at a time, each diff reviewed by the
  maintainer (D1.3). No kept demo names a plant `sys`.
- [ ] **A tutorial section on writing a controller** **[ask]**: no tutorial teaches it. It needs three
  facts: the port names, `dependencies=`, and `u` meaning this block's inputs.
- [ ] **The balance of the demos** **[ask]**: five of the eleven run on the pendulum, two of them
  much alike. Move some to other plants, and add one that builds a custom system and its diagram.
- [ ] **Teaching's cart-pole RL demo** **[ask]**: 1 seed of 8 swings up and balances (3 M steps,
  measured 2026-11-07). A larger budget, another reward, or the demo shown as one seed's result.
  Also: `evaluate` reports seed 5 feasible and reached at `J ≈ 1756`, to check.
- [ ] **Teaching's RRT against RRT* demo** **[ask]** scores both plans on a problem with no horizon.
- [ ] **Two robot arm demos and the two-link tracking demo** move to teaching once it installs a
  release with `load_urdf`, `dh_manipulator` and `PolynomialSource`.
- [ ] **Teaching's checks**: the Colab badges of three moved notebooks, and no linter configured.
- [ ] **The install's second line** **[ask]**: `pip install -e . --no-deps` in place of
  `PYTHONPATH`, which a notebook kernel started by an IDE does not see.
- [ ] **The checks that could still go** **[ask]**: [tests-and-benchmarks.md](tests-and-benchmarks.md) §3.
- [ ] **The Windows and macOS checks** (S69): confirm one green run. `RULES` 2.7's own rows and
  eight evaluation files still say "run" and "score" for a trajectory and an evaluation.
- [ ] The value-iteration speed gate times the cost table and the sweeps apart, and the tables on
  NumPy are built vectorized (2 to 2.6 times faster on four notebooks).

## 4. Features on the core

The fair comparison comes first, after v0.6. The others carry no release and their order is free.
**Which comes after it** **[ask]** (parked): of the small ones, the terminal set is recommended.

### The fair comparison

- [ ] **What each approach was given and spent** **[ask]**, in `problem.compare`: today its table
  shows the cost, the goal and the constraints. To add: the model access (equations, gradients or
  samples only), the compute time, the samples or iterations, the numbers a user tuned. The
  shape of the record and its names are the maintainer's, shown to him before any code. Done when
  one table says how good each approach is and what it cost.

### Small, ruled

- [ ] **Dynamic programming honours the terminal set** (S79): `problem.Xf` is ignored today. Read as
  `J_N(x) = 0` on `Xf` and `+∞` off it, a zero cost gives the backward reachable set. Done when
  pyro's `pendulum_reachability.py` runs on it.
- [ ] **The constant-speed kinematic car** (S80): state `[x, y, θ]`, the steering its one input, the
  speed a parameter; for the GMC714 lateral-control lab.
- [ ] **The plane's lift curve** (S81): `Plane2D.plot_lift_curve()`, `C_l(α)`.
- [ ] **A differential-flatness notebook in teaching** (S77's rest): min-snap on the drone, its angle
  and thrusts from the flat map written by hand.
- [ ] **The friction-aware MPC example** (S76): `inputs={"x0": "y", "plant.mu": "mu_hat"}`, the plan
  following a moved friction estimate without a recompile.

### Control and estimation

- [ ] **`LQGPlanner(problem)`** **[ask]**, beside `LQRPlanner`: a quadratic cost and noise sources on
  `d` and `n`, `Q_n = B_w W B_wᵀ` and `R_n = D_v V D_vᵀ` read from the linearization; the
  controller is the `lqg` box, the record holds both Riccati solutions.
- [ ] **The later estimators**, each the dual of a control tool that exists, reading `u`, `y` and
  giving `x`: `kalman_finite_horizon` (of `lqr_finite_horizon`), `trajectory_kalman` (of
  `lqr_trajectory`), `ExtendedKalmanFilter` (its covariance `P` a state, its Jacobians taken on the
  model's `f` and `h` inside its own `f`), then the discrete, unscented and particle filters on
  the sampled loop. Last, `EstimationProblem` and `*Estimator` tools mirroring the planning ones,
  and the parameter estimators (recursive least squares, gradient laws) under their own role.
  `Q_n`, `R_n` are the noise names everywhere. With the first of them, named input ports on the
  state-space base and a review of the `observer` role (P4). Design:
  `estimation-and-state-feedback.md`.
- [ ] **Traceable linear analysis** (S73) **[ask]**: `poles`, `frequency_response` and `margins`
  through the array module, so a gain is tuned on a margin with `jax.grad`. The crossover comes
  from a fixed number of Newton steps; the peaks `M_s` and `M_t` give a smooth robustness bound;
  zeros and root-locus matching stay on NumPy. Its first users: a metric as objective and a floor
  on the margins.
- [ ] **Robot laws**: one constructor contract, joint and task PID wrappers; blocks `Ramp`, `Chirp`,
  `Delay`, `Switch` (C2, C3).
- [ ] **A curve speed scaler** **[ask]**: the reference speed capped by the path ahead. Weigh PR #99's
  lookup tables against the textbook `v ≤ √(a_y,max / κ)`.

### Planning and optimization

- [ ] **LQR and value iteration in the MPC and dual-rate loops** (PP-7 to PP-9), ruled 2026-11-06.
  A compiled plan `z` gives a command, `u = command(z, x, t)`, open loop or feedback, stationary
  or time-varying; the state is always passed, a time-varying plan ends with `t0`. The MPC and the
  follower read the state only when the plan is a feedback, so the open-loop loops stay
  byte-identical. Past its horizon a feedback plan applies its stationary law at its final point,
  an open-loop plan holds its last input. Value iteration's `z` holds `J` and the command table;
  its finite mode closes in the follower only. The compiled solve equals `planner.solve()`.
  Design: `plans-as-policies.md`.
- [ ] **MPPI on a stochastic problem** (S72): each control sample scored over `M` plant draws, by the
  mean or by CVaR for `"worst_case"`; `M = 1` by default, its bias stated.
- [ ] **A user's own optimizer**: `Optimizer(method=)` accepts an adapter object beside the names.
- [ ] **Native solvers, the rest** (NS-2 to NS-7) **[ask]**: a tolerance form as `lax.while_loop`,
  implicit differentiation of the answer, Gauss–Newton and Levenberg–Marquardt, an augmented
  Lagrangian, SGD on a stochastic program, and the lesson "convergence is stability" (the poles of
  `I − ηH`). Decided: a pure law run by `Optimizer`, with a step-system view for the lesson; a
  category of program lands with the first solver that needs it; `n_iterations=K` is an exact count
  and `maxiter` a cap; a seed is a leaf of `params`, so a program is deterministic given its
  params, and a solver that redraws uses `child(seed, k)`, one seed per iteration. Design:
  `native-optimizers.md`.
- [ ] **The stochastic backup in value iteration**: `J(x) = min_u E_w[c + γ J(x⁺)]`, the loop engine
  first; a zero-variance law gives the deterministic backup.
- [ ] **Policy iteration on the grid** (S51) **[ask]** and **deep Q-learning** (S52), for course
  chapters 12 and 17. A `Q` table is a grid field over `(x, u)`, its minimum over `u` the
  cost-to-go (ruled 2026-11-06).
- [ ] **The rest of the fields** (A1) **[ask]**: `CallableField` for a critic, and
  `lqr_finite_horizon` giving its cost-to-go.
- [ ] **SAC's actor step** (S50) **[ask]**: the critic before its update (today) or after it.
- [ ] **One episode rule** **[ask]** for the RL environment, the Gym bridge and MPPI: `Sys2Gym` steps
  the step problem's own equations and `ProblemEnv` goes. It moves the GRO860 Gymnasium notebooks'
  numbers once, and waits for teaching's decision on its Stable-Baselines3 notebooks.
- [ ] **Automatic reward scaling for RL** **[ask]**: a large running cost makes PPO slow, because the
  critic's gradient fills the joint clip. Scaling by `1 / (g_max dt)` brought every seed tested to
  `J ≈ 3180`, against 4342 raw and 3162 for LQR. As `reward_scale="auto"`, everything reported
  stays in cost units; whether it is the default is the maintainer's, since every RL demo's numbers
  move once. Design: `rl-reward-scaling.md`.
- [ ] **System identification, the second layer** (C4): a problem and a solution object when a second
  method lands, fits on `y`, a robust loss, a delay, networks and physical parameters together,
  experiment design.
- [ ] **Imitation learning, what the first version leaves open** **[ask]**: whether fitting is a
  planner, a program or a `fit` verb; what `n_episodes` counts with a folder; demonstrations on
  `y` and policies with a history.

### Vehicles, robots and geometry

- [ ] **The tire and slip switch** **[ask]**, three moves decided together, one commit each: the two
  bicycles without a tire move to the brush law and `LinearSaturation` retires (its gradient is NaN
  at zero slip, and the default car is neutral-steer); every law uses the smooth slip
  `vx / √(vx² + ε²)`; the longitudinal cars join the tire module. A move stays if every solve still
  converges, with cost and tracking within noise and no slower. Design: `vehicle-models.md`.
- [ ] **The 3-D racecar and `Car3D`**: the UdeS racecar's numbers and look on the 3-D car (its name
  is the maintainer's, not `UdeSRacecarDyn3D`); a four-wheel car without suspension, its load
  transfer solved exactly inside `f`. A new rung appends its states and never reorders them.
- [ ] **The choices taken while building the cars** **[ask]**, for the maintainer's look: the presets'
  names and default numbers (unvalidated), one preloaded spring per wheel, no downforce, the
  contact-vector display, a parked car's wheel chatter in a coarse live game.
- [ ] **Workspace geometry** (A3) **[ask]**: the track, the scene, the probes, `mount` and the spatial
  fields move to `core/geometry/` (the test: needed to score a controller with no
  `PlanningProblem`), the drawing to `graphical/`, and `planning.spatial` is deleted with its call
  sites. A short catalog gives `track, scene = racecar_circuit()`, `oval_circuit()`,
  `holonomic_forest()`; the path-tracking laws take a track. `Shape` and `Field` stay two objects.
  Design: `geometry-module.md`.
- [ ] **The CBF safety filter**, research lane, after the geometry: the barrier is
  `scene.clearance_field(body)`, a `Field`; the filter solves
  `min ‖u − u_nom‖²` under `h(x⁺) ≥ (1 − γ) h(x) − ω`, `ω ≥ 0` penalized so that it always has an
  answer. Design: `cbf-safety-filter.md`.
- [ ] **The serial chain, the rest** (C6) **[ask]**: the UR5 rebuilt on it (less precise in float32),
  the export to URDF, the symbolic path, `load_urdf` at the root.

### Large diagrams and live simulation

- [ ] **A loop closed on blocks with named ports** **[ask]**: the open question in QUESTIONS.md.
- [ ] **A block found by its id in a trajectory** **[ask]**: `traj.of("mpc")`, and a query that says
  where a block is or that it is absent (`paths_named` does it and is not public).
- [ ] **A page on building a large diagram** **[ask]**: `autowire().expose(...)`, `diagram.of(path)`,
  named cost terms, ports bound to a plan's parameters, overlays.
- [ ] **The live simulator, the rest**: frames between the ticks of a slow loop, one compiled call per
  tick, a slow block beside a fast one, hardware in the loop, demonstrations recorded by it.

### Coming from pyro

- [ ] **A pyro to minilink migration guide** **[ask]** in the README. Every pyro feature is in
  minilink, a row above (S79, S80, S81) or a recorded non-goal. The name map of the 123 library
  symbols, the state of the 198 examples, the non-goals and the GMC714 material still on pyro:
  `pyro-port-remaining.md`.

## 5. v0.9 and v1.0

### v0.9: what could still break a name

- [ ] **The frozen surface** (V3) **[ask]**: a name joins the freeze when it has its demo, its test and
  one release unchanged; the docs mark each name frozen or provisional. With it, the `Compiled…`
  class names.
- [ ] **How a name changes after v1.0** (V4) **[ask]**: open in QUESTIONS.md.
- [ ] **Glyph names** (S30) **[ask]**: the drawn `Sphere` and `Box` renamed, so that only the geometry
  solids keep those names. **One hook for the pose** (S44), so a plant is `f` and a drawing.
- [ ] **An error family** (S70): `WiringError`, `ShapeError`, `SolverError`, subclassing what is raised.
- [ ] **The CHANGELOG checked** (V5): publishing refuses a tag without its heading.
- [ ] **The Colab cell pinned to a release** (V6) **[ask]**, in every tutorial.
- [ ] **The classic first plants** (S71): DC motor, tank, ball and beam, differential drive, 3-D
  quadrotor; LQI and the cross weight `N` with them.
- [ ] **The docs site as a guide** (V7): the tutorials rendered, a gallery of plants, a concept page.
- [ ] Diffrax as an optional solver (S27), only if a benchmark asks for it.

### v1.0 and after

- [ ] **Textbook validation** (V8): worked examples of Dorf and Bishop, Ogata, Franklin and Powell
  checked numerically, each citing its number.
- [ ] **The public face** (V10) **[ask]**: the README opens on a teaching quickstart, with
  `CONTRIBUTING.md` and issue templates. The JOSS entry is decided after v1.0 (V2).
- [ ] **The live simulator's architecture reviewed** **[ask]** before the freeze.
- [ ] iLQR from parts (S36), after v1.0.

## 6. Ideas

One line each, no plan and no promise.

- **The lower gain limit in `margins`** (parked by the maintainer, 2026-12-28): the upright pendulum
  under the PD `30 θ + 8 θ̇` is unstable below 0.327 times its gain, and `margins` says only
  `gm = inf`.
- **A solve-success port on the MPC** (the maintainer, 2026-12-28), to plot or to wire a fallback.
- The MPC's command on the plant's named ports, one output per input port.
- H∞ synthesis by the two Riccati equations (the maintainer, 2026-12-04).
- A planner over a controller's parameters, so that a tuned controller enters `problem.compare`;
  a tuning program solved again on new draws; a sweep crossed with draws.
- Event-triggered replanning; a robust problem with bounded uncertainty and a minimax criterion.
- A saved parameter tree read back; a sample stride on the fixed-step solvers; one record for the
  solver presets; a `library=` keyword on `Optimizer`.
- On long horizons with Ipopt: a solve started from the last one's multipliers.
- A `ClippedCost`; `UnionSet` via `|`; `PlanningProblem.hamiltonian()` if the course teaches
  Pontryagin; the entry time into a set and the Bellman residual, for a homework (A5).
- A plant that owns its noise ports, as a real example (a push on the cart-pole's tip, wind on the
  drone), replacing `NoisyPendulum` and `NoisyCartPole`; coloured noise as a demo.
- Order reduction by neglecting fast modes; a tutorial on gradient descent.
- On the 3-D car: wheel hop, independent wheel speeds, body contact, the contact along the
  suspension axis. A load-sensitive tire, a height map, a tracker written for the bicycle driving
  the 3-D car.
- A 3-D still of any animation, and overlays left out of the automatic camera fit.
- MJX, PyTorch and Flax wrappers, ROS 2, FMI, RRT-Connect.

**Declined, not to be proposed again:** scalar or list signal bounds; a coercing `x0`; scalar `Q`,
`R` or `S` in `QuadraticCost.from_system`; `controller @ plant` matching every port by name.
