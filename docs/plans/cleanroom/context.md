# Context for the area reviewers: the courses, the teaching repository, workbench, the direction

Facts, not verdicts: what the two courses teach and in which order, what the rest of the
teaching repository covers, what the maintainer's workbench builds on minilink, and where the
roadmap points. It sits beside the primary sources, which stay the authority: the notebooks
(`/home/user/teaching`, commit `3b7442e`, `origin/dev-alex`), workbench
(`/home/user/workbench`, branch `claude/inspiring-mayer-ks1ito`, commit `9542731`),
[ROADMAP](../../dev/ROADMAP.md) and [TODO](../TODO.md) on this branch. The
calls each course notebook makes, with their option values and the library lines they
execute, are in [courses.md](https://github.com/alx87grd/minilink/blob/claude/cleanroom-run/cleanroom/requirements/courses.md) and [courses.json](https://github.com/alx87grd/minilink/blob/claude/cleanroom-run/cleanroom/requirements/courses.json).

## 1. The two courses, read as a syllabus

Both course lists are in the teaching repository, `courses/gro501.md` and `courses/gro860.md`:
the notebooks the course notes cite, in the order of the notes, plus a few "also used"
notebooks. A notebook on a list is not renamed or moved while its course runs.

### GRO501 — classical control (BSc, *Systèmes asservis*)

ROADMAP §4.2 describes the course: an APP problem on the UdeS racecar; APP2 multi-physics
modelling of a DC-motor propulsion with SISO speed and position loops designed to time- and
frequency-domain specifications and implemented as difference equations on an Arduino; APP4 the
bicycle-model MIMO plant with LQR, nested loops, pole placement and a Kalman observer. The APP
work itself has no notebook (ROADMAP §4.2, gate 2: the students write it). The notes'
exercise chapter cites four notebooks; two more are templates used with the course.

| Order | Exercise | Notebook | What it teaches | Methods side by side |
| --- | --- | --- | --- | --- |
| 1 | C5.1, NumPy tutorial | `control/numpy_state_space` | Linear multivariable control on a mass-spring-damper ($k/m = 4$, $b/m = 1$): $A, B, C, D$, open-loop poles, controllability and observability, conversion to a transfer function and a pole-zero map, pole placement, LQR, a Kalman gain. In French. | The same steps three times: NumPy/SciPy by hand, python-control (`ss`, `place`, `lqr`, `lqe`), then minilink (`SingleMass`, `pzmap`, `controllability`, `observability`, `transfer_function`, `place_gain`/`place`, `lqr_gain`, `kalman_gain`/`kalman`). |
| 2 | C5.3, inverted cart-pole, LQR | `control/cartpole_static_controller` | A cart-pole's natural behaviour (phase planes, open-loop simulation and animation), then a static control law the student writes as a custom `System` with `y` and `r` inputs and a `u` output, closed on the plant with `@`. | One hand-written law (the exercise fills its gains). |
| 3 | C5.4 | `control/cartpole_dynamic_controller` | A dynamic controller (an observer-based law with its own state, written as a custom `DynamicSystem` from `linearize`'s $A, B, C, D$), wired by hand in a `DiagramSystem` with `connect`, on a noisy cart-pole (`NoisyCartPole`, two `WhiteNoise` sources). | One hand-written LQG-type law. |
| 4 | C5.5 (optional) | `optimal_control/racecar_toward_mpc` | From LQR to MPC on the UdeS racecar: the finite-horizon program, the circuit with a lane and cones (track, scene, clearance and corridor fields as costs), a planning model, trajectory optimization, the receding horizon (MPC on a clock, `% dt`), the closed-loop lap, then a sampling planner (MPPI) in the same MPC block, then the same MPC on a dynamic car that slips (a nested speed loop with a PID, wired by hand). | Trajectory optimization (direct collocation, JAX, SLSQP) inside MPC; MPPI inside MPC; kinematic vs dynamic plant. |
| — | template | `control/siso_transfer_function_analysis` | SISO analysis of a mass-spring-damper: the plant $H(s)$, open loop (step response, poles and zeros, Bode), a PID $C(s)$, the loop gain (root locus, Bode, margins), the closed loop (step response, poles). | The same steps three times: NumPy/SciPy, python-control, minilink (`TransferFunction`, `PID`, the `plot_*` facades). |
| — | template | `dynamics/ode_simulation` | State-space form $\dot x = f(x, u, t)$, $y = h(x, u, t)$, $u = \mathrm{ctl}(y, r, t)$; a nonlinear mass-spring-damper simulated in open and closed loop. | NumPy/SciPy (`solve_ivp`) by hand, then minilink (a custom `DynamicSystem`, a static controller `System`, `>>` and `@`, phase plane, animation with hand-built shapes). |

The sequence: state space and linear algebra by hand → the same through a library → a plant
from the catalog with a student-written static law → a student-written dynamic law with noise
→ (optional) MPC. Three of the six notebooks put minilink beside NumPy/SciPy (and python-control)
on the same example; the student-written controllers are plain `System` / `DynamicSystem`
subclasses with ports. ROADMAP §4.2 gate 2 puts GRO501 on the Basic tier (no JAX on its path);
the optional C5.5 notebook, `racecar_toward_mpc`, passes `backend="jax"` to its trajectory
optimizer and runs MPPI (courses.md has its calls).

### GRO860 — reinforcement learning and optimal control (graduate, *Notes-DynamicProgramming*)

ROADMAP §4.1 is the course's release checklist (v0.1): value iteration on a grid, LQR and
linearization, trajectory optimization, reinforcement learning (tabular on the grid, neural in
native JAX), with Gymnasium taught as the domain standard and `Sys2Gym` + Stable-Baselines3 as
an optional bridge. The list follows the chapters of the notes:

| Order | Chapter | Notebook | What it teaches | Methods side by side |
| --- | --- | --- | --- | --- |
| 1 | Introduction | `reinforcement_learning/drone_ppo` | A planar drone learns to hover: a catalog plant subclassed (normalized thrust), a cost, a planning problem with a Gaussian start law, the PPO planner; the policy plotted before and after training, the closed loop simulated, scored by Monte Carlo (`problem.evaluate`). | PPO alone (native). |
| 2 | Introduction | `dynamic_programming/pendulum_value_iteration` | An optimal policy from a cost: a torque-limited pendulum swing-up, a hand-written `CostFunction`, value iteration on a 201×201 grid, the cost-to-go and the control law, the closed loop, its animation, phase plane and cost. | Value iteration alone. A commented `backend="jax"` is offered. |
| 3 | Dynamic programming | `dynamic_programming/grid_world_dynamic_programming` | Exact dynamic programming on a 4×3 grid world in plain NumPy (backward recursion by hand, the detour on a longer horizon, why not brute force, complexity), then the same algorithm at scale on the pendulum with minilink. | Hand-written DP vs `DynamicProgrammingPlanner` (101×101). Commented `backend="loop"` and `backend="jax"` offered. |
| 4 | Dynamic programming | `dynamic_programming/pendulum_value_iteration_vs_lqr` | Two policies for the same swing-up and the same quadratic cost: global DP on a grid with torque limits vs local LQR on the linearization; the laws, the closed loops, animations, phase planes, costs, and one comparison (`problem.compare`). | Value iteration vs LQR. |
| 5 | Linear quadratic regulator | `optimal_control/cartpole_lqr` | LQR three times on the cart-pole: infinite horizon (`linearize`, `lqr`, algebraic Riccati), finite horizon (`lqr_finite_horizon`, the Riccati differential equation, the gain schedule), the two scored on the same cost as planners (`LQRPlanner`, `problem.compare`), and along a trajectory (a swing-up planned by trajectory optimization, then `lqr_trajectory` along it, `TrajectorySource` replay). | Infinite vs finite horizon LQR; open-loop replay vs LQR along the plan. |
| 6 | Planning algorithms | `dynamic_programming/double_integrator_minimum_time` | Minimum-time positioning of a double integrator by value iteration with a time cost (`TimeCost`), a fixed number of sweeps (`solve_steps`), the closed loop, and the cost-to-go checked against the Bellman equation by hand. | Converged value iteration vs a fixed number of sweeps. |
| 7 | Planning algorithms | `dynamic_programming/double_integrator_policy_evaluation` | Policy evaluation: the cost-to-go of a hand-written PD policy (a custom `System`) on the same grid, compared with the optimal cost-to-go, and with simulated runs. | Policy evaluation vs value iteration; evaluated $J^\pi$ vs simulated cost. |
| 8 | Function approximation | `machine_learning/sgd_line` | Stochastic gradient descent on a line fit, plain NumPy. | — (no minilink). |
| 9 | Function approximation | `dynamic_programming/pendulum_cost_to_go_approximation` | A cost-to-go from value iteration on the inverted pendulum, then fitted by least squares with approximator classes the notebook writes itself (`LinearFunctionApproximator`, multiple Gaussian kernels, quadratic features; minilink's own `QuadraticFeatures` / `RadialBasisFeatures` / `LinearApproximator` are not used), compared with the LQR cost-to-go. | Grid $J$ vs Gaussian-feature fit vs quadratic fit vs Riccati $J$. |
| 10 | Actor-critic | `reinforcement_learning/pendulum_value_iteration_vs_lqr_vs_rl` | Three policies for the same swing-up and cost: value iteration, LQR, PPO (native, with its learning curve); the laws, closed loops, animations, then one yardstick: Monte Carlo over many starts (`problem.compare` with `n_trials`). | Value iteration vs LQR vs PPO. |
| 11 | Software tools | `reinforcement_learning/gymnasium_interface` | The Gymnasium contract read in optimal-control terms; an environment written by hand from a planning problem, the same from minilink (`Sys2Gym.from_problem`), training through Stable-Baselines3 (two translations back: `predict` by hand, `SB3Controller`), and the same task native (`ReinforcementLearningPlanner`). | By-hand Gymnasium env vs `Sys2Gym`; SB3 PPO vs native PPO. Its SB3 cells cannot run here. |
| 12 | Software tools (lab) | `reinforcement_learning/stablebaseline_bridge/particle_gymnasium_sb3` | A lab in French: from a `step` function to an agent. Part 0 without a library (continuous dynamics, a step, reset, a policy, evaluation, a hand PD policy); part 1 a Gymnasium environment, SB3 PPO, normalization wrappers, reward scaling, a penalty exercise, SAC; part 2 the same problem in minilink as a demonstration (a custom `DynamicSystem` with a skin, `QuadraticCost.from_system`, a problem with a state box and failure cost, `Sys2Gym.from_problem`, `ReinforcementLearningPlanner`). The student cells are `raise NotImplementedError` templates. | Hand PD vs SB3 PPO (raw, normalized, scaled) vs SB3 SAC; minilink's native planner in part 2. Read, not run. |
| — | also used | `reinforcement_learning/stablebaseline_bridge/drone_ppo_sb3` | `drone_ppo` through `Sys2Gym` and SB3 PPO, wrapped back with `SB3Controller`. | SB3 PPO. Read, not run. |
| — | also used | `reinforcement_learning/stablebaseline_bridge/pendulum_value_iteration_vs_lqr_vs_ppo_sb3` | Notebook 10 with SB3 PPO in place of the native planner. | Value iteration vs LQR vs SB3 PPO. Read, not run. |

The sequence: a learned policy as the hook → an optimal policy from a cost on a grid → exact DP
by hand, then at scale → DP against LQR → LQR in depth (infinite, finite, along a trajectory)
→ planning ideas on the double integrator (minimum time, a fixed number of sweeps, policy
evaluation) → function approximation (SGD, fitted cost-to-go) → DP vs LQR vs RL on one
yardstick → the software interface (Gymnasium, SB3). The recurring comparison is one
`PlanningProblem` handed to several planners (value iteration, LQR, PPO), each returning a
controller closed with `@` on the same plant and scored on the same cost
(`problem.compare`). ROADMAP §5.7 (S49) plans to retire `drone_ppo_sb3` and
`pendulum_value_iteration_vs_lqr_vs_ppo_sb3` at v1.0 and to decide `particle_gymnasium_sb3`
and `gymnasium_interface` then.

### GMC714 — robotics (the third course; not a hard requirement of this run)

ROADMAP §4.3: its labs run on pyro today and move to minilink as the maintainer's teaching
work; the surface it lists (per week): `KinematicBicycle` and its phase plane; the
two-link, three-link and UR5 manipulators; `Impedance`, `TaskImpedance`, `JointImpedance`;
`ComputedTorque`, `SlidingMode`, a custom `DynamicSystem` for the adaptive law;
`LongitudinalTorqueCar`, `DynamicBicycle`, `linearize`; `TrajectoryOptimizationPlanner`,
`RRTPlanner`, `QuadraticCost` on `Pendulum` and `CartPole`. Its gate: these tools carry one
stable teaching name when v0.4 merges. Workbench's `courses/gmc714/` holds two pyro scripts.

## 2. The rest of the teaching repository at a glance

Eighteen topic folders (the README's folder table lists seven; the other eleven came with the
scripts moved out of minilink's examples). Counts are notebooks
(nb) and scripts (py); the course notebooks are among them.

| Folder | nb / py | What it covers | minilink it reaches (names imported) |
| --- | --- | --- | --- |
| `python/` | 3 / 0 | NumPy, Matplotlib and JAX basics | none |
| `dynamics/` | 1 / 2 | ODE simulation (course), Lorenz attractor, three-body | `Lorenz`, `ThreeBody` |
| `control/` | 7 / 5 | Besides the four course notebooks: frequency response (Bode, margins, Nyquist, root locus, step response), sensitivity functions (S, T, PS, CS under disturbance and noise), state-space design (placement, LQR, observers, LQG, `OutputReference`); scripts for the classical P/PI/PD/PID family, LQG on the cart-pole and its Monte Carlo, PID anti-windup, trajectory LQR on the cart-pole | the analysis verbs (`bode`, `margins`, `plot_nyquist`, `root_locus`, `step_response`, `step_info`, `sensitivity` family), `Lead`, `PID`, `closed_loop`, `feedback`, `lqg`, `kalman`, `luenberger`, `place`, `NoiseSource`, `WhiteNoise`, `Saturation` |
| `optimal_control/` | 3 / 0 | Two course notebooks; single shooting through a cart-pole rollout (gradients) | `CartPole`, `Trajectory` |
| `dynamic_programming/` | 6 / 2 | Five course notebooks; cart-pole value iteration on a 4-D grid (script); minimum time (script twin) | `DynamicProgrammingPlanner`, `StateSpaceGrid`, `TimeCost` |
| `reinforcement_learning/` | 6 / 4 | Six course notebooks; scripts for cart-pole, pendulum, drone and rocket RL | `ReinforcementLearningPlanner`, `Uniform`, `Gaussian`, `Rocket` |
| `machine_learning/` | 2 / 0 | SGD on a line (course); least squares and SGD function fitting | none |
| `non_linear/` | 0 / 3 | Computed torque and sliding mode on the pendulum, continuous and on a clock | `ComputedTorque`, `SlidingMode` |
| `robotic/` | 0 / 6 | Two-link computed torque, joint and task impedance, kinematic control, five-link nullspace, a custom one-link arm | `TwoLinkManipulator`, `FiveLinkManipulator`, `KinematicManipulator`, `Manipulator`, `TaskImpedance`, `JointImpedance`, `TaskKinematic(Nullspace)` |
| `driving/` | 0 / 6 | 3-D formula and off-road cars open loop; pure pursuit, Stanley, line of sight on the UdeS racecar, and their comparison | `UdeSRacecarDyn`, `FormulaCar3D`, `OffRoadCar3D`, `PurePursuit`, `Stanley`, `LineOfSight`, `HeadingController`, geometry paths, `ReferenceTrack` |
| `mpc/` | 0 / 6 | Dual-rate MPC, MPPI on the pendulum and the bicycle, kinematic and dynamic racecar MPC, kinematic MPPI | `ModelPredictiveController`, `PlanFollower`, `MPPIPlanner`, `TrajectoryOptimizationPlanner`, `Scene`, `ReferenceTrack` |
| `rrt/` | 0 / 3 | Holonomic RRT vs RRT* with extenders, kinodynamic RRT pendulum swing-up, RRT* drawn live | `RRTPlanner`, `RRTStarPlanner`, `KinodynamicExtender`, `SteeringExtender`, `StraightLineSteering`, `LiveSearchPlot` |
| `trajectory_optimization/` | 0 / 1 | Cart-pole swing-up by JAX direct collocation | `TrajectoryOptimizationPlanner` |
| `auto_tuning/` | 0 / 3 | MPC weights tuned by gradient; PID gains tuned through a JAX rollout, with a live plot | `Optimizer`, `IntegralImpedance`, `ModelPredictiveController`, `planning.live_plot` |
| `optimization/` | 0 / 2 | `MathematicalProgram` and `Optimizer` on a quadratic and a non-convex function | `MathematicalProgram`, `Optimizer` |
| `discrete_time/` | 0 / 4 | Step systems: unit delays in series, a custom accumulator, Fibonacci, unity feedback | `StepSystem`, `StepDiagramSystem`, `UnitDelay` |
| `hybrid_systems/` | 0 / 1 | Multi-rate filter and controller on a continuous integrator | `StepSystem`, `closed_loop`, `Integrator` |
| `system_identification/` | 0 / 1 | A pendulum's gravity and damping identified by the gradient of a closed-loop equation error | `MathematicalProgram`, `Optimizer`, `Impedance` |

The repository's CI runs every notebook per course and every script headless
(`tests/run_notebooks.py`, `tests/run_scripts.py`); long ones are marked in
`tests/notebooks.json` and `tests/scripts.json`. TODO §5 (v0.9) holds an unapplied proposal of
eleven topic folders for this repository (`repository-structure.md` §1).

## 3. What workbench builds on minilink

The maintainer's private repository (README): `log/` (quick tests by date, frozen with
`archive.py` at the library commit they ran on), `reference/` (tool tutorials, environment
files), `prototypes/` (growing ideas), `courses/` (private course material). `courses/` holds
no minilink import (GMC714's two scripts import pyro; GRO203 and GRO211 material is plain
Python). The minilink imports, by folder (from the syntax trees of every `.py` and `.ipynb`):

| Where | What it is | minilink modules and names it imports |
| --- | --- | --- |
| `prototypes/dynamic_supervisor/` (16 files) | Checks a geometric path-tracking law against what an off-road car can do on the road ahead: the corridor, rocks, load transfer, grip. Drivers: Stanley, pure pursuit, line of sight under a speed supervisor, kinematic and dynamic MPC, MPPI; an on-board friction estimate on its clock. | root: `DiagramSystem`, `DynamicSystem`, `System`, `Demux`, `Gain`, `PI`, `HeadingController`, `LineOfSight`, `PurePursuit`, `Stanley`, `PlanningProblem`, `QuadraticCost`, `TrajectoryOptimizationPlanner`; `control.ModelPredictiveController`; `planning`: `MPPIPlanner`, `ReferenceTrack`, `Scene`, `TrackCorridorOverlay`, `least_margins`, `quadratic_excess`, `quadratic_hinge`; `planning.spatial.collision`: `mount`, `point_probe`, `Sphere`; `planning.trajectory_optimization.mpc.mpc_animation_overlays`; `core`: `SampledSystem`, `discrete.sampled_diagram.SampledDiagramSystem`, `closed_loop.on_the_loop_clock`, `assembly` (`add_system_to_diagram`, `algebra_of`, `propagate_animation_camera`), `backends` (`array_module`, `require_jax`, `require_jax_numpy`), `fields.Field`, `sets` (`BoxSet`, `InputSet`, `Set`), `params` (`held_params`, `member_keys`, `with_leaf`), `geometry` (`Sphere`, `circuit_waypoints`, `PolylinePath`, `vertices_of`), `kinematics` (`SE2`, `translation`); `dynamics.catalog.vehicles`: `DrivetrainBicycle`, `terrain.Terrain`, `tires` (`BrushTire`, `GRIP_FLOOR`); `graphical.catalog.car_skins_3d.offroad_car_skin_3d`; `optimization.Optimizer`; `simulation.realtime.PygameInput`. It also carries a local `minilink_proto` (`least_margins`, `OutputField`, `from_waypoints`, `guarded_norm`, `resample`, `InputIntersection`, load-transfer helpers) that TODO §4 plans to delete once it imports minilink's own. |
| `prototypes/friction/` (4 files) | Online tire–ground friction estimation (slips, forces, friction, grip budget) as a diagram of blocks; an MPC round the circuit planning with the estimated friction. | root: `DiagramSystem`, `DynamicSystem`, `System`, `PlanningProblem`, `QuadraticCost`, `TrajectoryOptimizationPlanner`, `UdeSRacecarDyn`, `WhiteNoise`; `control.ModelPredictiveController`; `core.backends.array_module`; `graphical.catalog.racecar_skin_3d`; `planning`: `ReferenceTrack`, `Scene`, `Sphere`, `car_outline`, `circuit_waypoints`, `from_waypoints`, `mount`, `point_probe`, `quadratic_excess`, `quadratic_hinge`; `planning.trajectory_optimization.mpc` (`mpc_animation_overlays`, `plant_run`); `simulation.realtime.PygameInput`. |
| `log/2026/` (13 entries, minilink era) | Archived quick tests: a hand-wired pendulum loop; minimal sampled MPC on a car (JAX and NumPy); MPC slalom, MPC on a circuit, MPC along a path with spatial costs, a spatial MPC stack; lane-change trajectory optimization on the bicycle; path tracking (E26 project) with an MPC and a PID cascade; diagram auto-wiring; a neural controller trained through the rollout with JAX. | `BicycleDynRate`, `DynamicBicycle`, `UdeSRacecar`, `KinematicBicycle`; `ModelPredictiveController`, `TrajectoryOptimizationPlanner`, `DirectCollocationTranscription`, `default_initial_trajectory`; `QuadraticCost`, `core.shaping` (`inverse_barrier`, `quadratic_excess`, `quadratic_hinge`); `planning.spatial` (`Scene`, `ReferenceTrack`, `mount`, `point_probe`, `car_outline`, `disc`, `plot_cost_field`, `TrackCorridorOverlay`, `grid.pad_bounds`); `core.geometry` (`Sphere`, `from_waypoints`); `core.kinematics.SE2`; `core.backends` (`configure_jax`, `array_module`, `require_jax_numpy`); `core.trajectory.Trajectory`, `core.signals.VectorSignal`; `graphical.animation.primitives` and `graphical.catalog` skins and `SceneHistory`; `MathematicalProgram`, `Optimizer`, `MLP`, `Integrator`, `Mux`; `Pendulum`, `Impedance`, `Step`. |
| `log/2022`–`log/2025` (21 entries) | The pyro era and other libraries. | none |

Option values written in workbench's minilink calls (a text search of
`keyword="value"` over `prototypes/`, `log/2026/`, `courses/`): `transcription="direct_collocation"`
15, `backend="jax"` 14, `backend="numpy"` 1, `renderer="meshcat"` 13, `renderer="matplotlib"` 5,
`renderer="plotly"` 3, `method="slsqp"` 11, `method="ipopt"` 3, `method="gd"` 1,
`solver="euler"` 3.

## 4. The direction

A digest with section references; the sources are [ROADMAP](../../dev/ROADMAP.md) and
[TODO](../TODO.md) on this branch.

**The releases (ROADMAP §1).** v0.1 GRO860 end to end and `pip install` (shipped, 0.1.1);
v0.2 GRO501 end to end (shipped, 0.2.0); v0.3 the complete core (shipped, 0.3.0): the
continuous core, one step model under every sampled tool, one evaluation of any run, the
differentiable path to the cost, the stochastic problem and the sampled loop, a native solver
and an MPC on the planner's pure face, Fields; v0.4 the clean surface (in progress): one
vocabulary and shape across the tools, the demos, notebooks, tests and CI redrafted on the
core, breaking names landing once with every notebook in the same change; v0.5 features on the
core; v0.9 the freeze candidate; v1.0 "a colleague can build a course on it and trust it for
three years".

**The courses (ROADMAP §4).** §4.1 GRO860's topic rows (value iteration, LQR and
linearization, trajectory optimization with `direct_collocation`, `multiple_shooting`,
`single_shooting`, RL tabular and neural) and eight cross-cutting gates, among them: the
Basic tier (NumPy + SciPy + Matplotlib only) runs simulation, plots, phase plane, animation,
linearize, LQR and value iteration (gate 4); no name a GRO860 notebook imports changes before
v1.0, paused between terms (gate 7). §4.2 GRO501's eleven topic rows, all green (modelling,
closed-loop analysis, design to specification, loop-shaping specs, digital implementation by
`discretize`, state-space MIMO, LQR, pole placement, nested loops, estimation, reference
scaling), with the gate that GRO501 runs on the Basic tier, no JAX on its path. §4.3 GMC714:
no new feature; the listed tools keep one stable name when v0.4 merges.

**The path to v1.0 (ROADMAP §5).** The spine: a `System`, compiled, rolled out to a
`Trajectory`, scored by a cost, lowered to a `MathematicalProgram`, solved by the
`Optimizer`; two step paths (continuous: `Simulator` and the differentiable evaluator; sampled:
the step model and the sampled loop). A direction to promote (2026-11-09): the fair comparison
across control approaches, one `PlanningProblem` handed to every planner and scored by one
judge (`problem.evaluate`, `problem.compare`), ranking above new planners. §5.4, v0.4: the
consolidation measured in lines removed, with orientation targets (library 84 661 lines →
55 000–60 000; tests 47 614 → 12 000–15 000; tutorials 18 → 6–8; demos 12–15 scripts); the
order is the examples list, then the core cut "by what no example and no course notebook
uses", then the tests rebuilt; "reads like a textbook" is the bar of the core math objects,
not of the machinery; ruled already: the value-iteration animations (`animate_cost_to_go`,
`animate_control_law`) stay. §5.5, v0.5: compiled faces for RL and RRT; the realtime runner
on the pure blocks; MPPI's stochastic branch; identification (C4); `LQGPlanner`; workspace
geometry (A3); RL follow-ups (C5: SAC actor step, policy iteration on the grid, deep
Q-learning, approximate DP); native solvers beyond the proof of concept; the general serial
chain (C6); pyro parity, blocks `Ramp`/`Chirp`/`Delay`/`Switch`, catalog hygiene; traceable
linear analysis (S73). §5.6, v0.9: Diffrax as an optional solve (S27), the glyph/solid rename
(S30), one posed-geometry hook (S44), the frozen surface (V3), the deprecation policy (V4),
CHANGELOG, a pinned Colab cell, a `MinilinkError` family, estimation follow-ups (EKF,
time-varying and discrete Kalman), the classic first plants (DC motor, tank, ball and beam,
differential drive, 3-D quadrotor), the docs site. §5.7, v1.0: a textbook-validation suite,
course-neutral labs, the public face, S49 (two SB3 notebooks retire), the realtime band's
review; after v1.0: iLQR from parts, a behavior-cloning pipeline (game mode recording
demonstrations, a fitted policy), diffusion policy. "Simplify and consolidate" is a standing
principle; "a deliberate ladder of implementations (the DP planner's three backends) is not
duplication".

**TODO §4 onward.** §4 (v0.5, any order): the realtime runner on the pure blocks; identification
and trajectory generation (C4); `LQGPlanner`; the rest of the field object (tabular RL's `Q`
as a `GridField`, `CallableField`, `LinearApproximator` as a field, `lqr_finite_horizon`'s
`QuadraticField`); workbench's prototype on minilink's own input sets; workspace geometry
(A3: track, scene, probes, `mount`, spatial fields, overlays under `graphical/`,
`planning.spatial` deleted with its call sites); MPPI's stochastic branch (S72); the RL
follow-ups (C5); the Gymnasium view on the step problem's equations; the general serial
chain (C6); the former wave G rows (pyro parity C1, robotic PID wrappers C2, blocks C3,
catalog hygiene S64 with the parameter-key spelling ruling); traceable linear analysis (S73);
native solvers beyond the proof of concept. §5 (v0.9 and v1.0): the examples tree (K5), the
teaching repository's checks, folders and names, and switch to `0.4.0` (K6); S27, S44, S30,
V3; V4, V5, V6, S70, V11; estimation follow-ups, S71; V7; V8, V9, V10, V2, S49, the realtime
review; after v1.0 S36 iLQR and behavior cloning. §6, later ideas, among them: items left out
of the scoring layer (a planner over parameters, `program.unpack`, sweeps crossed with draws),
a `ClippedCost`, event-triggered replanning, an `Optimizer(library=)` keyword, a plant owning
its noise ports (revisiting `NoisyPendulum` and `NoisyCartPole`, which GRO501's
`cartpole_dynamic_controller` uses), order reduction, automatic reward scaling for the RL
planner, the CBF safety filter, `SimulationOptions` (weighed against RULES 2.5, no option bags),
a sample stride on fixed-step solvers, `RobustPlanningProblem`, `MjxPlant` and torch/flax
wrappers, Ipopt with the Lagrangian Hessian, colored noise, a 3-D still of an animation; and,
from the 2026-10-20 convergence analysis, not ruled: the racecar 3-D skin and `meshes.py` to
the racecar plant folder, `Sys2Gym`/`SB3Controller` to the experimental tier when the SB3
notebooks retire, `planning/search/` cut to what the two RRT demos use, and the facade verbs no
pillar needs (`get_diagram`, `plot_input_output_map`, `render`) decided before V3.
