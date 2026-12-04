# Pyro → minilink parity

The parity audit of [SherbyRobotics/pyro](https://github.com/SherbyRobotics/pyro), minilink's
predecessor: every public symbol of its library and every example it ships, each with its
minilink equivalent or what is missing. It is the input of the maintainer's pick of what is
still worth porting (C1, v0.5) and the source of the pyro → minilink migration guide (the
library table, §2, is the name map).

**Audited 2026-12-04**, every row redone from the code: pyro at `dev-alex` (`2f41962`, its
newest branch; `master` differs only in edits to the same files), minilink `dev-alex`
(`133cefa2`), the teaching repository and the workbench on their `dev-alex`. An equivalent is
named by repository: `minilink:`, `teaching:` or `workbench:`; a workbench log entry counts only
when it imports minilink.

**Statuses.** The library: **Done** (an equivalent does the same job) · **Partial** (a stated
capability is missing) · **Missing** · **Dropped** (a recorded non-goal, §4). The examples:
**Done** (a script or notebook tells the same story) · **Ready** (every library piece exists:
porting is writing the script) · **Needs feature** (a named library piece is missing) ·
**Dropped** (a recorded non-goal).

**Porting an example is teaching work, not a minilink task** (the maintainer, 2026-12-04).
minilink's part of the parity is the library (§1, §2): every missing piece is scheduled in TODO
§4 or a non-goal (§4). The Ready examples are stories the teaching repository already tells,
most on another plant; pyro is their archive. What is left of the course material to move off
pyro is the leftover teaching refresh (§6).

## Summary

| Bucket | Pyro | Done | Partial / Ready | Missing / Needs feature | Dropped |
| --- | ---: | ---: | ---: | ---: | ---: |
| Library symbols (`pyro/`) | 123 | 100 | 2 Partial | 4 Missing | 17 |
| Example scripts and notebooks (`examples/`) | 198 | 54 | 103 Ready | 10 Needs feature | 31 |

The examples by folder:

| Folder | Items | Done | Ready | Needs feature | Dropped |
| --- | ---: | ---: | ---: | ---: | ---: |
| `courses/` | 30 | 12 | 18 | 0 | 0 |
| `demos_by_system/` | 108 | 25 | 72 | 7 | 4 |
| `demos_by_tool/` | 34 | 13 | 13 | 3 | 5 |
| `projects/` | 23 | 1 | 0 | 0 | 22 |
| notebooks (`courses/udes_gro640/labo/`) | 3 | 3 | 0 | 0 | 0 |

The 103 Ready scripts by family: dynamic programming (10, `demos_by_tool/dynamicprogramming/`),
the double pendulum (9), the rotating cart-pole (8), the mass-spring-dampers (8), the GRO501
course scripts (7), the GRO640 course scripts (7), the steered car (7), the integrator equations
(6), the arms (15: one, two, three and five links), the CoRoM impedance course (3), the dynamic
car (3), the planar drone (3), and 17 more across the other plants.

## 1. What is missing in minilink

The pieces the pyro examples need and minilink lacks, by the number of examples each blocks.
Each is scheduled in TODO §4, its row named here.

| Missing piece | Pyro source | Blocks | Closest in minilink | What it takes |
| --- | --- | ---: | --- | --- |
| The desired acceleration `q̈_d` fed forward when a model-based law tracks a plan | `ComputedTorqueController(sys, traj)`, `SlidingModeController(sys, traj)` (`pyro/control/nonlinear.py`; `q̈_d` from `traj.dx`) | 7 scripts (10 pyro examples use the tracking mode) | `ComputedTorque` and `SlidingMode` with `tracking_ref=True` take `r = [q_d; q̇_d]` and set `q̈_d = 0` (`minilink/control/modelbased.py`) | **Scheduled**: S78 (TODO §4): the textbook law `q̈ = q̈_d + K_p e + K_d ė`, the reference carrying `q̈_d` |
| Polynomial trajectory generation, one segment and through waypoints (min-snap) | `SingleAxisPolynomialTrajectoryGenerator`, `MultiPointSingleAxisPolynomialTrajectoryGenerator` (`pyro/planning/trajectorygeneration.py`) | 2 scripts (and 2 dropped `RigidBody2D` demos) | `TrajectorySource`; `TrajectoryOptimizationPlanner` | **Scheduled**: S77 (TODO §4, ruled 2026-12-04): one function returning a `Trajectory`, with a differential-flatness notebook in the teaching repository |
| A reachability cost (0 on a target, infinite off it) | `Reachability` (`pyro/analysis/costfunction.py`) | 1 script | `PlanningProblem(..., Xf=...)`; the grid's out-of-bounds cost | **Scheduled**: S79 (TODO §4, ruled 2026-12-04): dynamic programming honours `problem.Xf` as `J_N = 0` on the set, `+∞` off it; no new cost |
| A constant-speed kinematic car | `ConstantSpeedKinematicCarModel` | 1 Ready script, and the 2 GMC714 lateral-control lab scripts (workbench, on pyro) | `KinematicBicycle` and a constant `Source` | **Scheduled**: S80 (TODO §4, ruled 2026-12-04): a catalog plant, from the workbench copy |
| A lift-curve plot of the plane | `plot_alpha2Cl` | 1 Ready script | `Plane2D.Cl` | **Scheduled**: S81 (TODO §4, ruled 2026-12-04): `Plane2D.plot_lift_curve()` |

Every other missing piece is a non-goal (§4). Absent and blocking only dropped examples: adaptive control (five project scripts) and `RigidBody2D`.

**Porting notes.** Seven pyro scripts load a saved plan that is not in the pyro repository
(`double_pendulum_directcollocation_hires.npy`, `pendulum_rrt.npy`,
`underactuatedcartpole_rrt.npy`): a port solves the plan instead. Sixteen pyro scripts (the
mass-spring-dampers, the GRO501 PID scripts, `plane_cobra.py`) use CR-only line endings, so
`wc -l` reports them empty. `courses/udes_gro860/rl_pendulum_swingup_basic_bangbang.py` and
`rl_pendulum_swingup_test.py` are the same file.

## 2. The library, symbol by symbol

The name map of the migration guide: every public top-level class and function of `pyro/`, in
pyro's module order.

| Pyro module | Pyro symbol | Status | Minilink symbol | Minilink module | Notes |
| --- | --- | --- | --- | --- | --- |
| analysis/costfunction.py | CostFunction | Done | CostFunction | minilink/core/costs.py | g, h, `integrate(traj)` (pyro `trajectory_evaluation`); also `+` and `*` |
| analysis/costfunction.py | QuadraticCostFunction | Done | QuadraticCost | minilink/core/costs.py | `from_system` replaces `from_sys` |
| analysis/costfunction.py | QuadraticCostFunctionVectorized | Done | QuadraticCost | minilink/core/costs.py | batched evaluation is `g_max`/`h_max` on the same class |
| analysis/costfunction.py | TimeCostFunction | Done | TimeCost | minilink/core/costs.py | g=1 outside a radius of `x_bar` |
| analysis/costfunction.py | QuadraticCostFunctionWithDomainCheck | Done | QuadraticCost + PlanningProblem `X` + DynamicProgrammingPlanner(`out_of_bound_cost=`) | minilink/core/costs.py, minilink/planning/dynamic_programming/dp.py | Done by composition: DP charges `out_of_bound_cost` when `X.contains(x_next)` fails (discretizer.py:290). `X` can be any Set (e.g. `CallableSet`, minilink/core/sets.py) |
| analysis/costfunction.py | Reachability | **Missing** | — | — | No new cost: the target is the problem's `Xf`, which dynamic programming honours once S79 lands (`J_N = 0` on `Xf`, `+∞` off it); the running side is the grid's out-of-bounds cost. Used by 1 example (`demos_by_tool/dynamicprogramming/pendulum_reachability.py`) |
| analysis/graphical.py | TrajectoryPlotter | Done | `System.plot_trajectory` (calls `plot_time_signals`) | minilink/core/facades/plotting.py, minilink/graphical/signals/time_signals.py | The 2-D phase-plane trajectory is `plot_phase_plane(traj=...)`. The 3-D phase trajectory (`phase_plane_trajectory_3d`) is dropped: see PhasePlot3 |
| analysis/graphical.py | Animator | Done | Animator; `System.animate` / `render` | minilink/graphical/animation/animator.py, minilink/core/facades/animation.py | `animate_simulation` keeps its name on Animator. pyro's linearized-mode animation is `animate_modal` |
| analysis/phaseanalysis.py | PhasePlot | Done | plot_phase_plane | minilink/graphical/phase_plane/phase_plane.py | also the method `DynamicPlotting.plot_phase_plane` |
| analysis/phaseanalysis.py | PhasePlot3 | Dropped | `plot_phase_plane` (two axes) | minilink/graphical/phase_plane/ | No course draws a 3-D phase space; its 2 examples are told on 2-D phase planes (§4) |
| analysis/simulation.py | Trajectory | Done | Trajectory | minilink/core/trajectory.py | save/load/resample/at. pyro `t2u`/`t2x` are `at(t, name)` |
| analysis/simulation.py | Simulator | Done | Simulator | minilink/simulation/simulator.py | |
| analysis/simulation.py | CLosedLoopSimulator | Done | `compute_trajectory` on the closed-loop diagram; Simulator | minilink/core/facades/simulation.py | |
| analysis/simulation.py | DynamicCLosedLoopSimulator | Done | Simulator | minilink/simulation/simulator.py | |
| control/controller.py | StaticController | Done | System (a static block); `plot_control_law` | minilink/core/system.py, minilink/core/facades/plotting.py, minilink/graphical/port_map.py | |
| control/controller.py | ClosedLoopSystem | Done | closed_loop (`@`), feedback | minilink/core/closed_loop.py, minilink/core/operators.py | |
| control/controller.py | DynamicController | Done | DynamicSystem | minilink/core/system.py | |
| control/controller.py | DynamicClosedLoopSystem | Done | closed_loop with a DynamicSystem controller → DiagramSystem | minilink/core/closed_loop.py, minilink/core/diagram.py | the stacked plant + controller state is the diagram's state. Controller internals plot via `plot_trajectory(signals=("controller:x",))`. §1 lists this as Partial and gives no gap |
| control/linear.py | to_2D_arr | Dropped | `np.atleast_2d` | — | an internal array helper, not a feature; 0 examples (§4) |
| control/linear.py | ProportionnalSingleVariableController | Done | P(Kp, dim=k) | minilink/control/siso.py | |
| control/linear.py | ProportionalController | Done | Gain(K) `@ plant` (MIMO `u = K(r − y)`); P for decoupled gains | minilink/blocks/routing.py, minilink/control/siso.py | |
| control/linear.py | PIDController | Done | PID, PI, PD | minilink/control/siso.py | |
| control/lqr.py | synthesize_lqr_controller | Done | lqr, lqr_gain | minilink/control/design.py | |
| control/lqr.py | linearize_and_synthesize_lqr_controller | Done | lqr(sys, Q, R, x_bar=, u_bar=) | minilink/control/design.py | |
| control/lqr.py | TrajectoryLQRController | Done | lqr_trajectory, TrajectoryFeedback | minilink/control/design.py, minilink/control/state.py | |
| control/nonlinear.py | ComputedTorqueController | **Partial** | ComputedTorque | minilink/control/modelbased.py | Missing: the acceleration feedforward q̈_d on tracking. pyro: `ddq_r = ddq_d − 2ζω₀ ė − ω₀² e`, with `ddq_d` from `traj.dx`. minilink `ctl_tracking`: `qdd_des = Kp(q_d−q) + Kd(dq_d−dq)`, with r = [q_d; dq_d] only. Also missing: the `traj=` / `load_trajectory` entry, now wired as TrajectorySource → `r`. 20 examples use the class; 10 pass `traj=` or call `load_trajectory` (uncommented) |
| control/nonlinear.py | SlidingModeController | **Partial** | SlidingMode | minilink/control/modelbased.py | Same gap: tracking sets `ddq_d = 0` (modelbased.py:244). 6 examples; the trajectory-following ones are counted in the 10 above |
| control/reinforcementlearning.py | stable_baseline3_controller | Done | SB3Controller | minilink/interfaces/gymnasium.py | |
| control/robotcontrollers.py | RobotController | Done | System (each robot law subclasses it directly, on y = [q; dq]) | minilink/core/system.py, minilink/control/robotic.py | there is no robot base class; the shared checks are the module helpers in robotic.py |
| control/robotcontrollers.py | JointPD | Done | JointImpedance (or Impedance) | minilink/control/robotic.py, minilink/control/impedance.py | |
| control/robotcontrollers.py | EndEffectorPD | Done | TaskImpedance | minilink/control/robotic.py | τ = Jᵀ(Kp e + Kd ė) |
| control/robotcontrollers.py | EndEffectorKinematicController | Done | TaskKinematic | minilink/control/robotic.py | dq = J⁺ Kp (p_d − p) |
| control/robotcontrollers.py | EndEffectorKinematicControllerWithNullSpaceTask | Done | TaskKinematicNullspace | minilink/control/robotic.py | |
| control/robotcontrollers.py | JointPID | Done | IntegralImpedance | minilink/control/impedance.py | u = Kp e + Ki∫e + Kd ė on [q; dq]. A root export |
| control/robotcontrollers.py | EndEffectorPID | Dropped | `TaskImpedance(arm, gravity_comp=True)` | minilink/control/robotic.py | The integral is taught per joint (`IntegralImpedance`); in task space, gravity compensation removes the final error (§4) |
| control/robotcontrollers.py | old_JointPID | Done | IntegralImpedance | minilink/control/impedance.py | a legacy duplicate of JointPID; 0 examples |
| control/robotcontrollers.py | old_EndEffectorPID | Dropped | — | — | a legacy duplicate of EndEffectorPID; 0 examples (§4) |
| dynamic/boat.py | Boat2D | Done | Boat2D | minilink/dynamics/catalog/marine/boat.py | |
| dynamic/boat.py | Boat2DwithCurrent | Done | Boat2DWithCurrent | minilink/dynamics/catalog/marine/boat.py | |
| dynamic/cartpole.py | RotatingCartPole | Done | RotatingCartPole | minilink/dynamics/catalog/pendulum/cartpole.py | |
| dynamic/cartpole.py | UnderActuatedRotatingCartPole | Done | UnderactuatedRotatingCartPole | minilink/dynamics/catalog/pendulum/cartpole.py | |
| dynamic/cartpole.py | CartPole | Done | CartPole | minilink/dynamics/catalog/pendulum/cartpole.py | |
| dynamic/drone.py | Drone2D | Done | Drone2D | minilink/dynamics/catalog/aerial/drone.py | |
| dynamic/drone.py | SpeedControlledDrone2D | Done | SpeedControlledDrone2D | minilink/dynamics/catalog/aerial/drone.py | |
| dynamic/drone.py | ConstantSpeedHelicopterTunnel | Done | ConstantSpeedHelicopterTunnel | minilink/dynamics/catalog/aerial/drone.py | |
| dynamic/drone.py | Drone2DwithSideTruster | Done | Drone2DWithSideThruster | minilink/dynamics/catalog/aerial/drone.py | |
| dynamic/equation.py | VanderPol | Done | VanDerPol | minilink/dynamics/catalog/equations/oscillators.py | |
| dynamic/integrator.py | SimpleIntegrator | Done | Integrator (block) | minilink/blocks/basic.py | |
| dynamic/integrator.py | DoubleIntegrator | Done | DoubleIntegrator | minilink/dynamics/catalog/equations/integrators.py | |
| dynamic/integrator.py | TripleIntegrator | Done | TripleIntegrator | minilink/dynamics/catalog/equations/integrators.py | |
| dynamic/manipulator.py | Manipulator | Done | Manipulator | minilink/dynamics/abstraction/manipulator.py | |
| dynamic/manipulator.py | SpeedControlledManipulator | Done | KinematicManipulator | minilink/dynamics/catalog/manipulators/arms.py | dq = u; `from_manipulator` |
| dynamic/manipulator.py | OneLinkManipulator | Done | OneLinkManipulator | minilink/dynamics/catalog/manipulators/arms.py | |
| dynamic/manipulator.py | TwoLinkManipulator | Done | TwoLinkManipulator | minilink/dynamics/catalog/manipulators/arms.py | |
| dynamic/manipulator.py | ThreeLinkManipulator3D | Done | ThreeLinkManipulator | minilink/dynamics/catalog/manipulators/arms.py | "three-link spatial manipulator" |
| dynamic/manipulator.py | FiveLinkPlanarManipulator | Done | FiveLinkManipulator | minilink/dynamics/catalog/manipulators/arms.py | |
| dynamic/manipulator.py | TwoLinkManipulatorwithObstacles | Dropped | Scene + mount | minilink/planning/spatial/scene.py, minilink/planning/spatial/collision.py | §5 drops `*withObstacles`; §1 still says Partial |
| dynamic/manipulator.py | FiveLinkPlanarManipulatorwithObstacles | Dropped | Scene + mount | minilink/planning/spatial/ | as above |
| dynamic/massspringdamper.py | SingleMass | Done | SingleMass | minilink/dynamics/catalog/mass_spring_damper/linear.py | |
| dynamic/massspringdamper.py | TwoMass | Done | TwoMass | minilink/dynamics/catalog/mass_spring_damper/linear.py | |
| dynamic/massspringdamper.py | ThreeMass | Done | ThreeMass | minilink/dynamics/catalog/mass_spring_damper/linear.py | |
| dynamic/massspringdamper.py | FloatingSingleMass | Done | FloatingSingleMass | minilink/dynamics/catalog/mass_spring_damper/linear.py | |
| dynamic/massspringdamper.py | FloatingTwoMass | Done | FloatingTwoMass | minilink/dynamics/catalog/mass_spring_damper/linear.py | |
| dynamic/massspringdamper.py | FloatingThreeMass | Done | FloatingThreeMass | minilink/dynamics/catalog/mass_spring_damper/linear.py | |
| dynamic/mechanical.py | MechanicalSystem | Done | MechanicalSystem | minilink/dynamics/abstraction/mechanical.py | |
| dynamic/mechanical.py | MechanicalSystemWithPositionInputs | Dropped | MechanicalSystem.generalized_force | minilink/dynamics/abstraction/mechanical.py | §1 Drop. Plane2D and Rocket override `generalized_force` |
| dynamic/mountaincar.py | MountainCar | Done | MountainCar | minilink/dynamics/catalog/vehicles/mountain_car.py | |
| dynamic/pendulum.py | SinglePendulum | Done | Pendulum | minilink/dynamics/catalog/pendulum/pendulum.py | |
| dynamic/pendulum.py | InvertedPendulum | Done | InvertedPendulum | minilink/dynamics/catalog/pendulum/pendulum.py | |
| dynamic/pendulum.py | DoublePendulum | Done | DoublePendulum | minilink/dynamics/catalog/pendulum/double_pendulum.py | |
| dynamic/pendulum.py | Acrobot | Done | Acrobot | minilink/dynamics/catalog/pendulum/double_pendulum.py | |
| dynamic/pendulum.py | TwoIndependentSinglePendulum | Done | TwoIndependentPendulums | minilink/dynamics/catalog/pendulum/pendulum.py | |
| dynamic/plane.py | Plane2D | Done | Plane2D | minilink/dynamics/catalog/aerial/plane.py | |
| dynamic/rigidbody.py | GeneralizedMechanicalSystem | Done | GeneralizedMechanicalSystem | minilink/dynamics/abstraction/generalized_mechanical.py | |
| dynamic/rigidbody.py | GeneralizedMechanicalSystemWithPositionInputs | Dropped | — | — | §1 Drop |
| dynamic/rigidbody.py | RigidBody2D | Dropped | GeneralizedMechanicalSystem | minilink/dynamics/abstraction/generalized_mechanical.py | §1/§5 Drop. 2 examples (differentialflatness/rigidbody*.py, which are dropped demos) |
| dynamic/rocket.py | Rocket | Done | Rocket | minilink/dynamics/catalog/aerial/rocket.py | |
| dynamic/statespace.py | StateSpaceSystem | Done | LTISystem, StateSpaceSystem | minilink/dynamics/abstraction/state_space.py | |
| dynamic/statespace.py | linearize | Done | linearize | minilink/analysis/linearization.py | |
| dynamic/statespace.py | StateObserver | Done | StateObserver; kalman, luenberger | minilink/estimation/observer.py, minilink/estimation/design.py | |
| dynamic/statespace.py | ObservedSystem | Done | closed_loop(..., observer=); lqg | minilink/core/closed_loop.py, minilink/control/design.py | |
| dynamic/stochastic.py | NoiseSignal | Done | NoiseSource(Gaussian(0, cov=...), sample_period, seed); WhiteNoise | minilink/blocks/sources.py, minilink/core/distributions.py | Pre-drawn, seeded, held noise. The holds are `zoh`/`linear`; pyro interpolates cubically. §1 still says Partial |
| dynamic/stochastic.py | StochasticSystemWrapper | Dropped | noise ports (NoisyPendulum, NoisyCartPole) | minilink/dynamics/catalog/pendulum/ | §1/§5 Drop |
| dynamic/suspension.py | QuarterCarOnRoughTerrain | Done | QuarterCar | minilink/dynamics/catalog/vehicles/suspension.py | |
| dynamic/system.py | ContinuousDynamicSystem | Done | System, DynamicSystem | minilink/core/system.py | pyro's `plot_linearized_bode`/`_pz_map` are `plot_bode`/`plot_pzmap`; `convert_to_gymnasium` is Sys2Gym; `convert_to_pygame` is `game()` |
| dynamic/tranferfunction.py | TransferFunction | Done | TransferFunction; bode/pzmap | minilink/blocks/transfer_function.py, minilink/analysis/frequency.py | |
| dynamic/tranferfunction.py | ss2tf | Done | transfer_function | minilink/analysis/frequency.py | |
| dynamic/vehicle_dynamic.py | TireModel | Done | Tire (base: `forces`, `slip`, `stiffnesses`, `friction_use`) | minilink/dynamics/catalog/vehicles/tires.py | §1 says "no tire ABC", which is stale |
| dynamic/vehicle_dynamic.py | LinearTire | Done | LinearSaturation | minilink/dynamics/catalog/vehicles/tires.py | Same law and same defaults (Ca=60000, Ck=100000, friction circle). Note: minilink's own `LinearTire` is the *unsaturated* law, so the name now means something else |
| dynamic/vehicle_dynamic.py | Pacejka | Done | MagicFormulaTire | minilink/dynamics/catalog/vehicles/tires.py | Combined-slip form, parametrized by (mu, c, C, E) instead of pyro's per-axis (B, C, D, E) |
| dynamic/vehicle_dynamic.py | DynamicBicycle | Done | DynamicBicycle | minilink/dynamics/catalog/vehicles/dynamic_bicycle.py | |
| dynamic/vehicle_propulsion.py | LongitudinalFrontWheelDriveCarWithWheelSlipInput | Done | LongitudinalSlipCar | minilink/dynamics/catalog/vehicles/propulsion.py | |
| dynamic/vehicle_propulsion.py | LongitudinalFrontWheelDriveCarWithTorqueInput | Done | LongitudinalTorqueCar | minilink/dynamics/catalog/vehicles/propulsion.py | |
| dynamic/vehicle_steering.py | KinematicBicyleModel | Done | KinematicBicycle | minilink/dynamics/catalog/vehicles/steering.py | |
| dynamic/vehicle_steering.py | HolonomicMobileRobot | Done | HolonomicMobileRobot | minilink/dynamics/catalog/vehicles/steering.py | |
| dynamic/vehicle_steering.py | HolonomicMobileRobotwithObstacles | Dropped | Scene + mount | minilink/planning/spatial/ | §5 `*withObstacles` |
| dynamic/vehicle_steering.py | Holonomic3DMobileRobot | Dropped | `Integrator(dim=3)` | minilink/blocks/basic.py | `ẋ = u` in `(x, y, z)` is the integrator block; 0 examples; the one copy in use stays in its workbench project (§4) |
| dynamic/vehicle_steering.py | Holonomic3DMobileRobotwithObstacles | Dropped | Scene + mount | minilink/planning/spatial/ | §5 `*withObstacles` |
| dynamic/vehicle_steering.py | KinematicCarModel | Done | KinematicBicycle (car look) | minilink/dynamics/catalog/vehicles/steering.py | |
| dynamic/vehicle_steering.py | KinematicCarModelwithObstacles | Dropped | Scene + mount | minilink/planning/spatial/ | §5 `*withObstacles` |
| dynamic/vehicle_steering.py | UdeSRacecar | Done | UdeSRacecar | minilink/dynamics/catalog/vehicles/racecar.py | |
| dynamic/vehicle_steering.py | ConstantSpeedKinematicCarModel | **Missing** | — | — | Scheduled as a catalog plant (S80), from `ConstantSpeedKinematicCar` in workbench `log/2026/11-18_car_trajopt/vehicles/extras.py`; the GMC714 lateral-control lab uses it |
| kinematic/drawing.py | transform_points_2D | Done | apply | minilink/core/kinematics.py | |
| kinematic/drawing.py | arrow_from_length_angle | Done | arrow_pts(base, vector); Arrow | minilink/graphical/animation/primitives.py | no `origin='tip'` option |
| kinematic/drawing.py | arrow_from_components | Done | arrow_pts; Arrow | minilink/graphical/animation/primitives.py | |
| kinematic/geometry.py | transformation_matrix_2D | Done | SE2 | minilink/core/kinematics.py | 4×4 instead of 3×3 |
| planning/discretizer.py | GridDynamicSystem | Done | StateSpaceGrid | minilink/planning/dynamic_programming/discretizer.py | |
| planning/dynamicprogramming.py | LookUpTableController | Done | LookupPolicy | minilink/planning/dynamic_programming/lookup_policy.py | |
| planning/dynamicprogramming.py | DynamicProgramming | Done | DynamicProgrammingPlanner | minilink/planning/dynamic_programming/dp.py | `clean_infeasible_set`, `plot_cost_to_go`, `animate_cost_to_go`, `animate_control_law` |
| planning/dynamicprogramming.py | DynamicProgrammingWithLookUpTable | Done | DynamicProgrammingPlanner (table backend) | minilink/planning/dynamic_programming/dp.py | |
| planning/dynamicprogramming.py | DynamicProgramming2DRectBivariateSpline | Dropped | — | — | §1/§5 Drop. 4 examples |
| planning/dynamicprogramming.py | PolicyEvaluator | Done | DynamicProgrammingPlanner.evaluate_policy | minilink/planning/dynamic_programming/dp.py | |
| planning/dynamicprogramming.py | PolicyEvaluatorWithLookUpTable | Done | DynamicProgrammingPlanner.evaluate_policy | minilink/planning/dynamic_programming/dp.py | |
| planning/filters.py | TrajectoryFilter | Dropped | trajectory optimization seeded from the plan | minilink/planning/ | Its one use, smoothing an RRT plan, is refining it by trajectory optimization, which keeps the states and inputs consistent; 0 examples (§4) |
| planning/plan.py | OpenLoopController | Done | TrajectorySource.from_trajectory(traj, "u") | minilink/blocks/sources.py | `load_from_file` is `Trajectory.load`. §1 still says Partial |
| planning/plan.py | Planner | Done | Planner | minilink/planning/planner.py | |
| planning/randomtree.py | Node | Done | Node (with Edge, Tree) | minilink/planning/search/tree.py | |
| planning/randomtree.py | RRT | Done | RRTPlanner, RRTStarPlanner | minilink/planning/search/rrt.py, minilink/planning/search/rrt_star.py | |
| planning/trajectorygeneration.py | SingleAxisPolynomialTrajectoryGenerator | **Missing** | — | — | Nothing polynomial or min-snap exists in minilink. Fix: a new module (§1 says `planning/trajectory_generation/`). 2 examples (differentialflatness/droneminsnap.py, rigidbody.py) |
| planning/trajectorygeneration.py | MultiPointSingleAxisPolynomialTrajectoryGenerator | **Missing** | — | — | Same new module. 2 examples (droneminsnap_waypoints.py, rigidbody_waypoints.py) |
| planning/trajectoryoptimisation.py | DirectCollocationTrajectoryOptimisation | Done | TrajectoryOptimizationPlanner + DirectCollocationTranscription | minilink/planning/trajectory_optimization/planner.py, minilink/planning/trajectory_optimization/direct_collocation.py | |
| tools/sys2game.py | InteractiveContinuousDynamicSystem | Dropped | RealtimeSimulator, PygameInput; `System.game()` | minilink/simulation/realtime/, minilink/core/facades/animation.py | §1/§5 Drop. 3 examples use it through `convert_to_pygame` |
| tools/sys2gym.py | Sys2Gym | Done | Sys2Gym | minilink/interfaces/gymnasium.py | 0 direct uses; 10 examples go through `convert_to_gymnasium` |

## 3. The examples, script by script

Every `.py` under pyro's `examples/` and its three notebooks, in pyro's path order. "Ready" says
the library is not in the way; whether a script is ported is the teaching repository's choice
(§6), not a minilink step.

### 3.1 `courses/`

| Pyro script | What it shows | Status | Equivalent or missing piece |
| --- | --- | --- | --- |
| `courses/corom_impedance_control/corom_robots.py` | Plant module (CoRoM): `DrillingRobot`, a 3-DoF spatial arm with custom kinematics and dynamics; `DrillingRobotOnJig` adds jig contact forces `f_ext(q, dq)` | **Ready** | `ThreeLinkManipulator` (params `l1..l3`) or a `Manipulator` subclass; contact through an override of `generalized_force` (`dynamics/abstraction/mechanical.py`); the tool-force arrow on port `f` |
| `courses/corom_impedance_control/custom_drilling_controller.py` | Student template: a custom end-effector force controller (`EndEffectorPD` subclass), returns zero torque | **Ready** | A `System` law beside `TaskImpedance` (`control/robotic.py`); `forward_kinematics`, `J` on the plant |
| `courses/corom_impedance_control/custom_drilling_controller_test.py` | Drilling robot on the jig under the template controller; plots contact forces; 3D animation | **Ready** | Plant above + `@` closed loop + `compute_trajectory` + `animate(is_3d=True)`; forces recomputed from the trajectory as in pyro |
| `courses/corom_impedance_control/twolinkrobot_effector_impedance_controller.py` | Two-link arm, end-effector PD (task impedance) to a point | **Done** | `teaching:robotics/two_link_task_impedance.py` |
| `courses/corom_impedance_control/twolinkrobot_joint_impedance_controller.py` | Two-link arm, joint PD (joint impedance) to a posture | **Done** | `teaching:robotics/two_link_joint_impedance.py` |
| `courses/udes_gmc714/demo_simple_pendulum_multiple_controller_options.py` | Pendulum with P, PD, PID, computed torque or sliding mode (one selected); phase plane, animation | **Done** | `teaching:classical_control/pendulum_pid_family.py` (P/PI/PD/PID/impedance) + `teaching:nonlinear_control/pendulum_computed_torque.py` + `teaching:nonlinear_control/pendulum_sliding_mode.py` |
| `courses/udes_gmc714/manipulator_dynamic_terms.py` | Two-link arm, no inertia, damping set, open-loop fall animated (the dynamic terms at work) | **Ready** | `TwoLinkManipulator` (params `I1`, `I2`, `d1`, `d2`, `gravity`) + `compute_trajectory` + `animate` |
| `courses/udes_gro501/float_mass_pids/one_mass_with_pid.py` | Floating mass, P (PID with ki = kd = 0) to a setpoint | **Ready** | `FloatingSingleMass` + `PID` + `Step` + `@` |
| `courses/udes_gro501/float_mass_pids/three_mass_with_pid.py` | Three floating masses, output mass 1, PID; trajectory, animation | **Ready** | `FloatingThreeMass(output_mass=1)` + `PID` |
| `courses/udes_gro501/float_mass_pids/two_mass_with_pid.py` | Two floating masses, output mass 1, PID; trajectory, animation | **Ready** | `FloatingTwoMass(output_mass=1)` + `PID` |
| `courses/udes_gro501/mass-spring-dampers/one_mass_with_pid.py` | Mass-spring-damper, PID to a setpoint; animation | **Ready** | `SingleMass` + `PID`; closest: `teaching:classical_control/sensitivity_functions.ipynb` (same plant and PID, frequency domain only) |
| `courses/udes_gro501/mass-spring-dampers/three_mass_with_pid.py` | Three-mass chain, PID on mass 1; animation | **Ready** | `ThreeMass(output_mass=1)` + `PID` |
| `courses/udes_gro501/mass-spring-dampers/two_mass_with_pid.py` | Two-mass chain, PID on mass 1; animation | **Ready** | `TwoMass(output_mass=1)` + `PID` |
| `courses/udes_gro501/phaseplane/demo.py` | Phase planes: floating mass at three dampings, pendulum (undamped, damped), a custom 2-state system, a mass under state feedback (closed-loop phase plane) | **Ready** | `plot_phase_plane` (on `DynamicSystem`, so on a closed-loop `DiagramSystem` too), `FloatingSingleMass`, `Pendulum`, a `DynamicSystem` subclass, `StateFeedback`; closest: `teaching:dynamics/ode_simulation.ipynb` (one phase plane) |
| `courses/udes_gro640/prob/abcd1234.py` | Student deliverable template: DH matrices (`dh2T`, `dhs2T`), forward kinematics `f(q)`, a kinematic position controller, a drilling force controller, `goal2r`, `r2q`, `q2torque` | **Ready** | Templates in plain NumPy; controller bases: `TaskKinematic`, `TaskImpedance` or a `System` subclass; frame helpers in `core/kinematics.py` |
| `courses/udes_gro640/prob/demo_crash_commande_en_position.py` | Laser robot (3-DoF planar, velocity-controlled) under the end-effector kinematic controller from a near-singular start ("crash") | **Ready** | A `KinematicManipulator` subclass (custom `forward_kinematics`, `J`) + `TaskKinematic` |
| `courses/udes_gro640/prob/gro640_robots.py` | Plant module: `LaserRobot` (3-DoF planar kinematic), `DrillingRobot` (3-DoF spatial), `DrillingRobotOnJig` (contact forces) | **Ready** | `KinematicManipulator` subclass; `ThreeLinkManipulator` / `Manipulator` subclass with a `generalized_force` contact override |
| `courses/udes_gro640/prob/test_commande_en_force.py` | Drilling robot on the jig under the student force controller; contact-force plots; end-effector path; 3D animation | **Ready** | Same pieces as `custom_drilling_controller_test.py`; the effector path from port `p` |
| `courses/udes_gro640/prob/test_commande_en_position.py` | Laser robot under the student kinematic controller | **Ready** | `KinematicManipulator` subclass + a `System` law |
| `courses/udes_gro640/prob/test_f.py` | Calls the student `f(q)` and prints it | **Ready** | NumPy only |
| `courses/udes_gro640/prob/test_trajectoire_3D.py` | Student trajectory `goal2r` → inverse kinematics `r2q`; joint trajectory pushed into the drilling robot to animate and plot | **Ready** | `Trajectory` built from arrays + `plant.animate(traj)` / `plot_trajectory(traj)`; `Manipulator.inverse_kinematics` |
| `courses/udes_gro860/dp_demo_swingup.py` | Pendulum swing-up by value iteration (201×201, 11 torques); cost-to-go 3D, policy, closed loop | **Done** | `minilink:examples/pendulum_value_iteration.py`; `teaching:dynamic_programming/pendulum_value_iteration.ipynb` |
| `courses/udes_gro860/dp_mass_min_time_optimal.py` | Floating mass, minimum-time value iteration, bang-bang policy | **Done** | `teaching:dynamic_programming/double_integrator_minimum_time_value_iteration.ipynb` (and `.py`) |
| `courses/udes_gro860/dp_mass_min_time_policy_evaluation.py` | Policy evaluation of a hand-written saturated PD on the floating mass (time-to-go); closed loop | **Done** | `teaching:dynamic_programming/double_integrator_policy_evaluation.ipynb` (`evaluate_policy`, `TimeCost`) |
| `courses/udes_gro860/lqr_cartpole_stab.py` | Cart-pole LQR about upright from a cart offset | **Done** | `teaching:state_space_control/cartpole_lqr.ipynb` |
| `courses/udes_gro860/lqr_cartpole_traj.py` | Cart-pole swing-up by direct collocation, then time-varying LQR along it | **Done** | `teaching:trajectory_optimization/cartpole_trajectory_lqr.py`; `minilink:examples/cartpole_swingup_trajopt.py` |
| `courses/udes_gro860/rl_drone_demo_learning2fly.py` | Normalized Drone2D, custom quadratic cost, gymnasium env, SB3 PPO trained 2e5 steps, policy map, closed loop | **Done** | `minilink:examples/drone_learns_to_fly_with_PPO.py`; `teaching:reinforcement_learning/drone_ppo.ipynb` (and `.py`) |
| `courses/udes_gro860/rl_drone_demo_training.py` | Same drone setup; PPO learning shown live (100 steps, render on) | **Done** | `teaching:reinforcement_learning/gymnasium_interface.ipynb` §5 (SB3 PPO on the normalized drone); `teaching:reinforcement_learning/drone_ppo.ipynb` |
| `courses/udes_gro860/rl_pendulum_swingup_basic_bangbang.py` | Pendulum swing-up: value iteration vs SB3 PPO (batched training with policy plots), closed loops | **Done** | `teaching:reinforcement_learning/pendulum_value_iteration_vs_lqr_vs_ppo_sb3.ipynb` (same plant params and cost); native PPO: `teaching:reinforcement_learning/pendulum_value_iteration_vs_lqr_vs_ppo.ipynb` |
| `courses/udes_gro860/rl_pendulum_swingup_test.py` | Byte-identical copy of the row above | **Done** | As above |

### 3.2 `demos_by_system/`

| Pyro script | What it shows | Status | Equivalent or missing piece |
| --- | --- | --- | --- |
| `demos_by_system/acrobot/acrobot_with_lqr.py` | Acrobot balanced upright by LQR on its linearization; plot and animation | Ready | `Acrobot` + `lqr(sys, Q, R, x_bar=)` |
| `demos_by_system/acrobot/acrobot_with_trajectory_optimization.py` | Acrobot swing-up: an RRT path seeds direct collocation | Ready | `Acrobot` + `RRTPlanner` (`KinodynamicExtender(controls=[±15, 0])`) + `TrajectoryOptimizationPlanner(guess=rrt_solution.trajectory)` |
| `demos_by_system/boat/boat_position_controller.py` | Boat2D in a current: cascade with a position loop over an LQR velocity loop, run here on a circular reference | Done | `teaching:vehicles/boat_parking_cascade.py` (same cascade with an LQR velocity loop, in a current; parks at a dock instead of following a circle) |
| `demos_by_system/boat/boat_with_ppo_demo.py` | Boat2D parking policy learned with SB3 PPO; control-law plot and closed loop | Done | `teaching:reinforcement_learning/boat_parking_ppo.py` (minilink's `ReinforcementLearningPlanner`, in a current) |
| `demos_by_system/car_dynamic/demo_oversteer.py` | DynamicBicycle open loop (wheel-speed ramp + fixed steer) with a stiff front and a soft rear linear tire: oversteer | Ready | `DynamicBicycle(tire={"f": LinearTire, "r": LinearTire})` + a ramp input (`TrajectorySource`) |
| `demos_by_system/car_dynamic/demo_understeer.py` | The same open loop with a soft front and a stiff rear tire: understeer | Ready | `DynamicBicycle(tire={...})` + `LinearTire` + `TrajectorySource` |
| `demos_by_system/car_dynamic/dynamic_bicycle.py` | DynamicBicycle open loop with a Pacejka front tire and a linear rear tire | Ready | `DynamicBicycle(tire={"f": MagicFormulaTire, "r": LinearTire})` + `TrajectorySource` |
| `demos_by_system/car_propulsion/longitudinal_car_braking_value_iteration.py` | Longitudinal car with a wheel-slip input: optimal braking by value iteration (3-D cost-to-go, closed loop) | Ready | `LongitudinalSlipCar` + `QuadraticCost` + `DynamicProgrammingPlanner` (`plot_cost_to_go(is_3d=True)`) |
| `demos_by_system/car_propulsion/longitudinal_car_with_torque_input.py` | Longitudinal car under a constant wheel torque, open loop | Ready | `LongitudinalTorqueCar` + constant input |
| `demos_by_system/car_steering/bicycle.py` | Kinematic bicycle under a constant speed and steer: circles | Ready | `KinematicBicycle` + constant input |
| `demos_by_system/car_steering/bicycle_exploration_with_rrt.py` | Kinematic bicycle RRT to a goal pose; tree plots (2-D and 3-D) and animation | Ready | `KinematicBicycle` + `RRTPlanner` + `KinodynamicExtender(controls=...)`. No 3-D tree view: `plot_tree` draws two axes only |
| `demos_by_system/car_steering/bicycle_parallel_parking_with_rrt.py` | Kinematic bicycle parallel parking by RRT with forward and reverse primitives | Dropped | Parity doc: "parking demo removed; kinodynamic RRT remains in `teaching:rrt/`" (that folder is now `teaching:motion_planning/`) |
| `demos_by_system/car_steering/car.py` | Kinematic car among obstacles, open loop in circles (obstacles drawn only) | Ready | `KinematicBicycle` (four-wheel skin) + constant input. Obstacles drawn with `Scene` + `plot_scene` |
| `demos_by_system/car_steering/car_trajectory_optimisation.py` | Kinematic car moved sideways by 1 m with direct collocation | Done | `workbench:log/2026/11-18_car_trajopt/car_trajopt_lanechange.py` (lane change by collocation on `BicycleDynRate`; the kinematic rung `BicycleKin` is in the same entry's `car_trajopt.ipynb`). Also Ready with `KinematicBicycle` + `TrajectoryOptimizationPlanner` |
| `demos_by_system/car_steering/car_trajectory_with_rrt.py` | Kinematic car through a corridor of obstacles by RRT | Ready | `KinematicBicycle` + `Scene` + `mount(car_outline(...))` (`X = box & scene.clearance_field(body).as_set()`) + `RRTPlanner`. No 3-D tree view |
| `demos_by_system/car_steering/car_with_custom_lateral_controller.py` | Constant-speed kinematic car under a hand-written lateral P law on y; phase plane and animation | Ready | `KinematicBicycle` with its speed held by a `Source` + a custom `System` law + `plot_phase_plane`. `ConstantSpeedKinematicCarModel` is not in the catalog (workbench project class only) |
| `demos_by_system/car_steering/car_with_valueiteration_minimum_time.py` | Kinematic car among obstacles: minimum-time value iteration on a 3-D grid; control-law plot, closed loop | Ready | `KinematicBicycle` + `Scene` clearance set as `problem.X` + `TimeCost` + `DynamicProgrammingPlanner` |
| `demos_by_system/car_steering/car_with_valueiteration_quadratic_cost.py` | Same scene, quadratic cost with a discount factor | Ready | `KinematicBicycle` + `Scene` + `QuadraticCost` + `DynamicProgrammingPlanner(gamma=)` |
| `demos_by_system/cartpole/cartpole_LQG.py` | Cart-pole LQG: hand-written observer and LQR gain, run on a stochastic plant; estimated states plotted | Done | `teaching:state_space_control/cartpole_dynamic_controller.ipynb` (the same hand-written `LQG_Controller` on `NoisyCartPole`); also `teaching:state_space_control/cartpole_lqg.py`, `minilink:examples/cartpole_lqg.py` |
| `demos_by_system/cartpole/cartpole_demo.py` | Cart-pole under an open-loop force of 5 cos 5t | Ready | `CartPole` + `Sine(amplitude=5, omega=5, phase=pi/2)`. `teaching:state_space_control/cartpole_static_controller.ipynb` shows only the free response |
| `demos_by_system/cartpole/cartpole_stabilization.py` | Cart-pole held upright by a hand-written static PD law on the pole angle | Done | `teaching:state_space_control/cartpole_static_controller.ipynb` (hand-written static law; a full-state gain instead of a pole-only PD) |
| `demos_by_system/cartpole/cartpole_with_lqr.py` | Cart-pole balanced by LQR (linearize and design) | Done | `teaching:state_space_control/cartpole_lqr.ipynb`; `minilink:tutorials/basics/02_analyze_and_control.ipynb` §2 |
| `demos_by_system/cartpole/cartpole_with_trajectory_optimization.py` | Cart-pole swing-up by direct collocation | Done | `minilink:examples/cartpole_swingup_trajopt.py`; `teaching:trajectory_optimization/cartpole_collocation.py` |
| `demos_by_system/cartpole_rotating/cartpole_modes.py` | Rotating cart-pole: linearized modes animated about the inverted point | Ready | `RotatingCartPole` + `animate_modal(x_bar, is_3d=True)` |
| `demos_by_system/cartpole_rotating/cartpole_natural_behavior.py` | Rotating cart-pole free response; phase plane and 3-D animation | Ready | `RotatingCartPole` + `plot_phase_plane` + `animate(is_3d=True)` |
| `demos_by_system/cartpole_rotating/cartpole_swingup_trajectory_optimisation.py` | Underactuated rotating cart-pole swing-up by collocation, seeded by a saved RRT plan (`.npy` missing) | Ready | `UnderactuatedRotatingCartPole` + `RRTPlanner` + `TrajectoryOptimizationPlanner(guess=)` |
| `demos_by_system/cartpole_rotating/cartpole_with_computed_torque.py` | Fully actuated rotating cart-pole regulated by computed torque | Ready | `RotatingCartPole` (2 actuators) + `ComputedTorque(tracking_ref=False, Kp=w0², Kd=2ζw0)` |
| `demos_by_system/cartpole_rotating/cartpole_with_rrt_and_computed_torque.py` | RRT swing-up plan, tracked by computed torque with the plan's acceleration fed forward | Needs feature | Desired-acceleration feedforward `ddq_d` in `ComputedTorque` tracking. Closest: `TrajectorySource.from_trajectory(traj, "x")` >> `ComputedTorque(tracking_ref=True)` (`ddq_d = 0`) |
| `demos_by_system/cartpole_rotating/underactuated_cartpole_swingup.py` | Underactuated rotating cart-pole: energy-shaping swing-up by partial feedback linearization, then a linear catch law | Ready | `UnderactuatedRotatingCartPole` (`H`, `C`, `d`, `g` of `MechanicalSystem`) + a custom `System` law |
| `demos_by_system/cartpole_rotating/underactuated_cartpole_with_partialfeedbacklinearization.py` | Collocated partial feedback linearization holding the pole by its PD | Ready | `UnderactuatedRotatingCartPole` (`H`, `C`, `d`, `g`) + a custom `System` law |
| `demos_by_system/cartpole_rotating/underactuated_cartpole_with_rrt.py` | Underactuated rotating cart-pole swing-up by RRT; tree and 3-D animation | Ready | `UnderactuatedRotatingCartPole` + `RRTPlanner` + `KinodynamicExtender(controls=[±50, 0])` |
| `demos_by_system/cartpole_rotating/undercartpole_with_rrt_and_direct_colocation.py` | RRT plan used as the guess for direct collocation | Ready | `UnderactuatedRotatingCartPole` + `RRTPlanner` + `TrajectoryOptimizationPlanner(guess=)` |
| `demos_by_system/drone/planar_drone_trajectory_optimisation.py` | Planar drone moved 5 m by direct collocation | Ready | `Drone2D` + `TrajectoryOptimizationPlanner` |
| `demos_by_system/drone/planar_drone_trajectory_optimisation_linearized.py` | Same move, collocation on the drone's linearization | Ready | `linearize(Drone2D, x_bar, u_bar)` + `TrajectoryOptimizationPlanner` |
| `demos_by_system/drone/planar_drone_with_lqr.py` | Planar drone: open-loop fall, then LQR hover about the hover thrust | Ready | `Drone2D` + `lqr(sys, Q, R, x_bar=, u_bar=)` |
| `demos_by_system/equations/double_integrator.py` | Double integrator under a constant input: phase plane, then the trajectory's quadratic and time costs (`'xuj'`) | Ready | `DoubleIntegrator` + `plot_phase_plane` + `plot_cost(QuadraticCost / TimeCost)` |
| `demos_by_system/equations/double_integrator_optimal_controller.py` | Hand-written plant and the analytic bang-bang minimum-time law; phase-plane trajectory | Ready | `DoubleIntegrator` (or a custom `DynamicSystem`) + a custom static `System` law. `teaching:dynamic_programming/double_integrator_minimum_time_value_iteration.py` solves the same problem by value iteration |
| `demos_by_system/equations/integrators_with_closed_loops.py` | P law on the single, double and triple integrators; phase planes, 3-D phase trajectory | Ready | `Integrator` block, `DoubleIntegrator`, `TripleIntegrator` + `P`. No 3-D phase-space plot |
| `demos_by_system/equations/simple_integrator.py` | Single integrator under a constant input; 1-D phase plane, cost | Ready | `Integrator` block + `Source` + `plot_phase_plane` (one state allowed) + `plot_cost` |
| `demos_by_system/equations/triple_integrator.py` | Triple integrator under a constant input; phase plane and 3-D phase trajectory | Ready | `TripleIntegrator` + `plot_phase_plane`. No 3-D phase-space plot |
| `demos_by_system/equations/vanderpol.py` | Van der Pol limit cycle from two starts, phase-plane trajectories | Ready | `VanDerPol` + `plot_phase_plane(traj)` |
| `demos_by_system/holonomic_mobile_robot/holonomic_mobile_robot_exploration_with_obstacles_with_rrt.py` | Holonomic robot RRT around three rectangles | Done | `teaching:motion_planning/holonomic_robot_rrt_vs_rrt_star.py` (sphere obstacles, RRT and RRT*); `teaching:motion_planning/holonomic_robot_rrt_star_live.py` |
| `demos_by_system/holonomic_mobile_robot/holonomic_mobile_robot_exploration_with_rrt.py` | Holonomic robot RRT in free space | Done | `teaching:motion_planning/holonomic_robot_rrt_vs_rrt_star.py` (same plant and planner, with obstacles) |
| `demos_by_system/holonomic_mobile_robot/holonomic_mobile_robot_with_valueiteration.py` | Holonomic robot among obstacles: value iteration, infeasible set cleaned, 3-D cost-to-go, closed loop | Ready | `HolonomicMobileRobot` + `Scene` clearance set as `problem.X` + `QuadraticCost` + `DynamicProgrammingPlanner(clean_infeasible=True)` |
| `demos_by_system/mass_spring_damper/single_mass_with_pid.py` | Single mass: open-loop Bode and pole-zero map, PID loop's Bode and pole-zero map, step simulation | Done | `teaching:classical_control/transfer_function_analysis.ipynb` (mass-spring-damper H(s) + PID: open- and closed-loop Bode, pole-zero map, step); `teaching:classical_control/sensitivity_functions.ipynb` (`SingleMass` + `PID`) |
| `demos_by_system/mass_spring_damper/three_mass_dynamic.py` | Three-mass chain: Bode, pole-zero map, free response, animation | Ready | `ThreeMass` + `plot_bode` + `plot_pzmap` + `animate` |
| `demos_by_system/mass_spring_damper/three_mass_eigen_modes.py` | Three-mass chain: modes 0, 2 and 4 animated | Ready | `ThreeMass` + `animate_modal(mode=)` |
| `demos_by_system/mass_spring_damper/three_mass_with_lqr.py` | Three-mass chain (custom masses and springs): LQR to a set point on mass 3; closed-loop pole-zero map and Bode | Ready | `ThreeMass` (state exposed) + `lqr` + `plot_bode(of=, wrt=)` |
| `demos_by_system/mass_spring_damper/three_mass_with_pid.py` | Three-mass chain: PID on mass 3's position; Bode and pole-zero map | Ready | `ThreeMass(output_mass=3)` + `PID` + `plot_bode`/`plot_pzmap` |
| `demos_by_system/mass_spring_damper/two_mass_dynamic.py` | Two-mass chain: Bode, pole-zero map, free response | Ready | `TwoMass` + `plot_bode` + `plot_pzmap` |
| `demos_by_system/mass_spring_damper/two_mass_eigen_modes.py` | Two-mass undamped chain: modes animated | Ready | `TwoMass(b=0)` + `animate_modal(mode=)` |
| `demos_by_system/mass_spring_damper/two_mass_with_lqr.py` | Two-mass chain: LQR, closed-loop pole-zero maps and Bode per channel | Ready | `TwoMass` + `lqr` + `plot_bode(of=, wrt=)` |
| `demos_by_system/mass_spring_damper/two_mass_with_pid.py` | Two-mass chain: PID, closed-loop pole-zero map and Bode | Ready | `TwoMass` + `PID` + `plot_pzmap`/`plot_bode` |
| `demos_by_system/mountain_car/mountain_car_with_valueiteration_quadratic.py` | Mountain car: value iteration (quadratic cost), cost-to-go, policy, closed loop | Ready | `MountainCar` + `QuadraticCost` + `DynamicProgrammingPlanner` |
| `demos_by_system/pendulum_double/double_pendulum.py` | Double pendulum under a small constant torque: plot, phase plane (q1, dq1), animation | Ready | `DoublePendulum` + constant input + `plot_phase_plane(x_axis=0, y_axis=2)` |
| `demos_by_system/pendulum_double/double_pendulum_game.py` | Collocation plan tracked by computed torque, played as a pygame game | Dropped | Parity doc: "sys2game interactive game; ported on demand" (minilink has `RealtimeSimulator`, used in `minilink:examples/game_mode/`) |
| `demos_by_system/pendulum_double/double_pendulum_modes.py` | Double pendulum modes 0 and 2 animated about the inverted point | Ready | `DoublePendulum` + `animate_modal(x_bar, mode=)` |
| `demos_by_system/pendulum_double/double_pendulum_with_computed_torque.py` | Double pendulum regulated by computed torque from hanging to upright | Ready | `DoublePendulum` + `ComputedTorque(tracking_ref=False)` |
| `demos_by_system/pendulum_double/double_pendulum_with_computed_torque_and_sinus_ref.py` | Computed torque following a sine reference on joint 2 | Ready | `DoublePendulum` + `Sine(amplitude=[0, 1], omega=5)` + `ComputedTorque(tracking_ref=False)` |
| `demos_by_system/pendulum_double/double_pendulum_with_lqr.py` | Double pendulum balanced upright by LQR | Ready | `DoublePendulum` + `lqr` |
| `demos_by_system/pendulum_double/double_pendulum_with_rrt.py` | Double pendulum swing-up by RRT with nine torque primitives | Ready | `DoublePendulum` + `RRTPlanner` + `KinodynamicExtender(controls=...)` |
| `demos_by_system/pendulum_double/double_pendulum_with_rrt_and_computed_torque.py` | RRT plan tracked by computed torque with acceleration feedforward | Needs feature | `ddq_d` feedforward in `ComputedTorque` tracking (closest: `TrajectorySource.from_trajectory(traj, "x")` >> `ComputedTorque(tracking_ref=True)`) |
| `demos_by_system/pendulum_double/double_pendulum_with_sliding_mode.py` | Double pendulum regulated by sliding mode (Euler) | Ready | `DoublePendulum` + `SlidingMode(tracking_ref=False)` |
| `demos_by_system/pendulum_double/double_pendulum_with_trajectory_following_computed_torque.py` | Saved collocation plan (`.npy` missing) tracked by computed torque with feedforward | Needs feature | `ddq_d` feedforward in `ComputedTorque` tracking; the plan is regenerated by `TrajectoryOptimizationPlanner` |
| `demos_by_system/pendulum_double/double_pendulum_with_trajectory_following_open_loop_controller.py` | Saved collocation plan (`.npy` missing) replayed open loop | Ready | `DoublePendulum` + `TrajectoryOptimizationPlanner` + `TrajectorySource(plan.t, plan.u)` (the `minilink:examples/cartpole_swingup_trajopt.py` pattern) |
| `demos_by_system/pendulum_double/double_pendulum_with_trajectory_following_sliding_mode_controller.py` | Saved plan (`.npy` missing) tracked by sliding mode with feedforward | Needs feature | `ddq_d` feedforward in `SlidingMode` tracking (`ctl_tracking` fixes `ddq_d = 0`) |
| `demos_by_system/pendulum_double/double_pendulum_with_trajectory_optimization.py` | Double pendulum swing-up by collocation from a linear initial guess | Ready | `DoublePendulum` + `TrajectoryOptimizationPlanner` (`linear_initial_trajectory`) |
| `demos_by_system/pendulum_double/double_pendulum_with_trajectory_optimization_and_computed_torque.py` | Collocation plan, then computed-torque tracking with feedforward | Needs feature | `ddq_d` feedforward in `ComputedTorque` tracking |
| `demos_by_system/pendulum_simple/pendulum_game.py` | Inverted pendulum value-iteration law, played as a pygame game | Dropped | Parity doc: "sys2game interactive game; ported on demand" |
| `demos_by_system/pendulum_simple/simple_pendulum.py` | Pendulum free response: plot, phase plane, animation | Done | `minilink:tutorials/basics/01_minilink.ipynb` §2 and §5 |
| `demos_by_system/pendulum_simple/simple_pendulum_custom_parameters.py` | Pendulum with custom length, mass, damping and gravity, simulated | Done | `minilink:tutorials/basics/01_minilink.ipynb` §1–2 (params edited in place, no new class); `minilink:tutorials/core/02_parameters.ipynb` |
| `demos_by_system/pendulum_simple/simple_pendulum_modes.py` | Pendulum linearized mode animated | Done | `minilink:tutorials/basics/02_analyze_and_control.ipynb` §1 (`pendulum.animate_modal()`) |
| `demos_by_system/pendulum_simple/simple_pendulum_trajectory_optimization.py` | Pendulum swing-up by collocation with asymmetric torque limits | Done | `minilink:tutorials/basics/03_plan_and_sample.ipynb` §2 |
| `demos_by_system/pendulum_simple/simple_pendulum_with_computed_torque.py` | Pendulum taken upright by computed torque | Done | `teaching:nonlinear_control/pendulum_computed_torque.py` |
| `demos_by_system/pendulum_simple/simple_pendulum_with_lqr.py` | Pendulum balanced upright by LQR | Done | `minilink:tutorials/basics/02_analyze_and_control.ipynb` §2 |
| `demos_by_system/pendulum_simple/simple_pendulum_with_open_loop_controller.py` | Saved RRT plan (`pendulum_rrt.npy`, missing) replayed open loop | Ready | `Pendulum` + `RRTPlanner` (its solution's controller is the input held by a source) or `TrajectorySource` |
| `demos_by_system/pendulum_simple/simple_pendulum_with_pid.py` | Pendulum angle PID to upright; controller states plotted | Done | `teaching:classical_control/pendulum_pid_family.py`; `minilink:tutorials/basics/02_analyze_and_control.ipynb` §3 |
| `demos_by_system/pendulum_simple/simple_pendulum_with_rrt.py` | Pendulum swing-up by RRT with seven torque primitives | Done | `teaching:motion_planning/pendulum_rrt.py` |
| `demos_by_system/pendulum_simple/simple_pendulum_with_sliding_mode_controller.py` | Pendulum taken upright by sliding mode; closed-loop phase plane | Done | `teaching:nonlinear_control/pendulum_sliding_mode.py` (and `_sampled.py`) |
| `demos_by_system/pendulum_simple/simple_pendulum_with_trajectory_following_computed_torque.py` | Saved RRT plan (missing) tracked by computed torque with feedforward | Needs feature | `ddq_d` feedforward in `ComputedTorque` tracking |
| `demos_by_system/pendulum_simple/simple_pendulum_with_trajectory_following_sliding_mode_controller.py` | Saved RRT plan (missing) tracked by sliding mode with feedforward | Needs feature | `ddq_d` feedforward in `SlidingMode` tracking |
| `demos_by_system/pendulum_simple/simple_pendulum_with_valueiteration_minimum_time.py` | Inverted pendulum: minimum-time value iteration (3 torque levels), closed loop | Ready | `InvertedPendulum` + `TimeCost` + `DynamicProgrammingPlanner`. The minimum-time demo that exists is on `DoubleIntegrator` (`teaching:dynamic_programming/double_integrator_minimum_time_value_iteration.py`) |
| `demos_by_system/pendulum_simple/simple_pendulum_with_valueiteration_quadratic.py` | Pendulum swing-up by value iteration (quadratic cost), cost-to-go, policy, closed loop | Done | `minilink:examples/pendulum_value_iteration.py`; `teaching:dynamic_programming/pendulum_value_iteration.ipynb` |
| `demos_by_system/plane/plane_cobra.py` | Plane2D Cl(alpha) curve, then an open-loop ramp in thrust and elevator (a cobra) | Ready | `Plane2D` (its `Cl(alpha)` method, plotted by hand) + ramp `TrajectorySource`. No built-in lift-curve plot (pyro `plot_alpha2Cl`) |
| `demos_by_system/plane/plane_simple_controller.py` | Plane2D with a hand-written speed and altitude cascade law | Ready | `Plane2D` + a custom static `System` law |
| `demos_by_system/robot_arm_1dof/onelinkrobot_joint_impedance_controller.py` | One-link arm held at 0.5 rad by a joint PD | Ready | `OneLinkManipulator` + `JointImpedance`. `teaching:robotics/one_link_arm_custom_class.py` uses a custom arm and `TaskImpedance` |
| `demos_by_system/robot_arm_2dof/twolinkrobot_computed_torque_controller.py` | Two-link arm regulated by computed torque | Done | `teaching:nonlinear_control/two_link_computed_torque.py` |
| `demos_by_system/robot_arm_2dof/twolinkrobot_effector_impedance_controller.py` | Two-link arm: end-effector PD (impedance) | Done | `teaching:robotics/two_link_task_impedance.py` |
| `demos_by_system/robot_arm_2dof/twolinkrobot_effector_pid_controller.py` | Two-link arm: end-effector PID with integral states | Ready | `TaskImpedance(arm, gravity_comp=True)` in place of the integral (§4) |
| `demos_by_system/robot_arm_2dof/twolinkrobot_joint_impedance_controller.py` | Two-link arm: joint PD; linearized Bode | Done | `teaching:robotics/two_link_joint_impedance.py` (no Bode; `plot_bode` exists) |
| `demos_by_system/robot_arm_2dof/twolinkrobot_joint_pid_controller.py` | Two-link arm: joint PID; integral states plotted | Ready | `TwoLinkManipulator` + `IntegralImpedance(dim=2)` on `[q; dq]` |
| `demos_by_system/robot_arm_2dof/twolinkrobot_kinematic_controller.py` | Velocity-controlled two-link arm: effector kinematic controller | Done | `teaching:robotics/two_link_task_kinematic.py` (same goal and start) |
| `demos_by_system/robot_arm_2dof/twolinkrobot_kinematic_vs_dynamic_openloop.py` | Same constant input on the torque-driven and the velocity-driven arm | Ready | `TwoLinkManipulator` + `KinematicManipulator.from_manipulator` + constant inputs |
| `demos_by_system/robot_arm_2dof/twolinkrobot_quasi_static_controllers.py` | Joint PD vs end-effector PD to the same target, side by side | Ready | `JointImpedance` + `TaskImpedance` (each is in its own teaching script) |
| `demos_by_system/robot_arm_2dof/twolinkrobot_sliding_mode_controller.py` | Two-link arm regulated by sliding mode (Euler) | Ready | `TwoLinkManipulator` + `SlidingMode(tracking_ref=False)` |
| `demos_by_system/robot_arm_2dof/twolinkrobot_with_obstacles_path_planning.py` | Velocity-driven two-link arm: joint-space RRT around workspace obstacles (link-segment collision) | Ready | `KinematicManipulator.from_manipulator(TwoLinkManipulator())` + `Scene(Box obstacles)` + `mount([("link0", ...), ("link1", ...)])` + `RRTPlanner`. Links must be modeled as `Sphere` chains: collision bodies are spheres only (`collision_spheres`) |
| `demos_by_system/robot_arm_3dof/threelinkrobot_computed_torque_controller.py` | Spatial three-link arm regulated by computed torque; 3-D animation | Ready | `ThreeLinkManipulator` (spatial, task_dim 3) + `ComputedTorque` + `animate(is_3d=True)` |
| `demos_by_system/robot_arm_3dof/threelinkrobot_effector_impedance_controller.py` | Spatial three-link arm: end-effector PD | Ready | `ThreeLinkManipulator` + `TaskImpedance` |
| `demos_by_system/robot_arm_3dof/threelinkrobot_effector_pid_controller.py` | Spatial three-link arm: end-effector PID; effector path plotted | Ready | `TaskImpedance(arm, gravity_comp=True)` in place of the integral (§4) |
| `demos_by_system/robot_arm_3dof/threelinkrobot_joint_impedance_controller.py` | Spatial three-link arm: joint PD | Ready | `ThreeLinkManipulator` + `JointImpedance` |
| `demos_by_system/robot_arm_3dof/threelinkrobot_kinematic_controller.py` | Velocity-driven spatial three-link arm: effector kinematic controller | Ready | `KinematicManipulator.from_manipulator(ThreeLinkManipulator())` + `TaskKinematic` |
| `demos_by_system/robot_arm_5dof/fivelinkrobot_kinematic_controller.py` | Velocity-driven five-link arm: effector kinematic controller | Ready | `KinematicManipulator.from_manipulator(FiveLinkManipulator())` + `TaskKinematic`. The teaching script uses the nullspace variant (next row) |
| `demos_by_system/robot_arm_5dof/fivelinkrobot_kinematic_nullspace_controller.py` | Same, with a joint posture held in the nullspace | Done | `teaching:robotics/five_link_task_kinematic_nullspace.py` |
| `demos_by_system/robot_arm_5dof/fivelinkrobot_with_obstacles_load_plan.py` | Saved five-link joint plan (`fivelinkplan.npy`, present, pyro format) animated among obstacles | Ready | `Trajectory.load` (minilink's own format: the plan is re-saved) + `KinematicManipulator` `animate` + `Scene` |
| `demos_by_system/robot_arm_5dof/fivelinkrobot_with_obstacles_path_planning.py` | Joint-space RRT for the five-link arm around workspace obstacles | Ready | `KinematicManipulator` + `Scene` + `mount` (link `Sphere` chains) + `RRTPlanner` |
| `demos_by_system/rocket/rocket_game.py` | Rocket LQR landing, played as a pygame game | Dropped | Parity doc: "sys2game interactive game; ported on demand" |
| `demos_by_system/rocket/rocket_landing_with_lqr.py` | Rocket landing by LQR about the hover thrust | Ready | `Rocket` + `lqr(sys, Q, R, x_bar=, u_bar=)`. Rocket appears elsewhere only with PPO (`teaching:reinforcement_learning/rocket_ppo.py`) |
| `demos_by_system/suspension/suspension.py` | Quarter car over a rough road, open loop | Ready | `QuarterCar` (road profile in `params`, `vx`) |

### 3.3 `demos_by_tool/`

| Pyro script | What it shows | Status | Equivalent or missing piece |
| --- | --- | --- | --- |
| `demos_by_tool/differentialflatness/droneminsnap.py` | Drone2D: min-snap polynomial per axis, flat outputs → θ and thrusts, open-loop trajectory animated | **Needs feature** | Min-snap polynomial trajectory generation (pyro `SingleAxisPolynomialTrajectoryGenerator`); closest: `TrajectorySource` (linear/ZOH replay) and `TrajectoryOptimizationPlanner`. `Drone2D`, `Trajectory`, `animate` exist |
| `demos_by_tool/differentialflatness/droneminsnap_waypoints.py` | Same, through four timed waypoints (multi-segment min-snap) | **Needs feature** | Multi-waypoint polynomial trajectory generation (pyro `MultiPointSingleAxisPolynomialTrajectoryGenerator`); closest as above |
| `demos_by_tool/differentialflatness/rigidbody.py` | RigidBody2D: min-snap flat outputs → inputs, animation | **Dropped** | Doc: "RigidBody2D not ported" (also needs the min-snap generator) |
| `demos_by_tool/differentialflatness/rigidbody_waypoints.py` | RigidBody2D through waypoints, multi-segment polynomial | **Dropped** | Doc: "RigidBody2D not ported" |
| `demos_by_tool/dynamicprogramming/2D_navigation.py` | Holonomic robot with obstacles, value iteration to a goal, closed loop | **Ready** | `HolonomicMobileRobot`, `Scene` + `mount` + `clearance_field(body).as_set()` as `X` (DP checks `X.contains`), `DynamicProgrammingPlanner`, `LookupPolicy`; closest: `teaching:motion_planning/holonomic_robot_rrt_vs_rrt_star.py` (same scene type, RRT) |
| `demos_by_tool/dynamicprogramming/active_suspension.py` | Quarter car on rough terrain, 3-D grid value iteration (discounted) for active force | **Ready** | `QuarterCar` (road profile in params), `DynamicProgrammingPlanner(gamma=…)`, `QuadraticCost` |
| `demos_by_tool/dynamicprogramming/braking_reachability.py` | Longitudinal slip-input car: which (x, v) can stop before x = 60 (terminal cost on speed only), cost-to-go animated | **Ready** | `LongitudinalSlipCar`, `QuadraticCost` (S only), `DynamicProgrammingPlanner.animate_cost_to_go` |
| `demos_by_tool/dynamicprogramming/car_braking.py` | Slip-input car, value iteration to stop at x = 45; control law, closed loop, phase plane | **Ready** | `LongitudinalSlipCar`, `DynamicProgrammingPlanner`, `LookupPolicy`, `plot_control_law` |
| `demos_by_tool/dynamicprogramming/car_parking.py` | Kinematic car with obstacles, 3-D grid discounted value iteration to park; closed loop | **Ready** | `KinematicBicycle`, `Scene` + `mount` set as `X`, `DynamicProgrammingPlanner(gamma=…)` |
| `demos_by_tool/dynamicprogramming/double_pendulum_optimal_swingup.py` | Double pendulum, 4-D grid, 50 finite-horizon sweeps; cost-to-go slices, closed loops from two starts | **Ready** | `DoublePendulum`, `DynamicProgrammingPlanner.solve_steps`, `plot_cost_to_go`, `LookupPolicy` |
| `demos_by_tool/dynamicprogramming/double_pendulum_optimal_swingup_load.py` | Loads a saved policy table (`.npy`), closed loops from three starts | **Ready** | `StateSpaceGrid` + `LookupPolicy(grid, pi)` with `np.load`; the table produced by the row above |
| `demos_by_tool/dynamicprogramming/float_mass_dp_optimal_controller.py` | Floating mass, quadratic-cost value iteration, control law, closed loop | **Ready** | `FloatingSingleMass` (or `DoubleIntegrator`), `QuadraticCost`, `DynamicProgrammingPlanner`; closest: `teaching:dynamic_programming/double_integrator_minimum_time_value_iteration.ipynb` (minimum-time cost) |
| `demos_by_tool/dynamicprogramming/helicopter_tunnel.py` | Constant-speed helicopter in a tunnel with box obstacles, discounted value iteration, closed loop | **Ready** | `ConstantSpeedHelicopterTunnel` (no obstacles in the plant), obstacles as `X` through `Scene` with `Box` shapes or a `CallableSet`, `DynamicProgrammingPlanner(gamma=…)` |
| `demos_by_tool/dynamicprogramming/pendulum_optimal_swingup.py` | Pendulum swing-up value iteration, 501×501 grid | **Done** | `minilink:examples/pendulum_value_iteration.py` (201×201) |
| `demos_by_tool/dynamicprogramming/pendulum_optimal_swingup_demo.py` | Same at 201×201 | **Done** | `minilink:examples/pendulum_value_iteration.py`; `teaching:dynamic_programming/pendulum_value_iteration.ipynb` |
| `demos_by_tool/dynamicprogramming/pendulum_optimal_swingup_low_def_fast_computation.py` | Same on a coarse 41×21 grid, 3 torques, dt = 0.2 | **Done** | `minilink:examples/pendulum_value_iteration.py` (the coarse-grid variant is a parameter change) |
| `demos_by_tool/dynamicprogramming/pendulum_reachability.py` | Pendulum backward reachable set: cost 0 in the target, INF outside the valid states, cost-to-go animated | **Needs feature** | dynamic programming honouring `problem.Xf` (S79) |
| `demos_by_tool/dynamicprogramming/policy_evaluator_with_computed_torque.py` | Pendulum: cost-to-go of a computed-torque law by policy evaluation on a 301×301 grid | **Ready** | `Pendulum`, `ComputedTorque`, `DynamicProgrammingPlanner.evaluate_policy` |
| `demos_by_tool/lqr_vs_valueiteration_for_a_simple_pendulum.py` | Pendulum: value-iteration law vs LQR law, maps and closed loops | **Done** | `teaching:dynamic_programming/pendulum_value_iteration_vs_lqr.ipynb` |
| `demos_by_tool/optimal_control_demo.py` | Pendulum swing-up: phase plane, PD, LQR, value iteration, direct collocation + computed-torque tracking; trajectory costs compared | **Done** | `minilink:examples/pendulum_compare_planner.py` (LQR, VI, trajopt, RRT, trajopt + `lqr_trajectory`, costs compared; tracking by LQR, not computed torque) |
| `demos_by_tool/rl_with_stable_baseline3/double_pendulum_with_ppo.py` | Double pendulum, SB3 PPO 2e6 steps, closed loop | **Dropped** | Doc: "External SB3 training" |
| `demos_by_tool/rl_with_stable_baseline3/drone_with_ppo.py` | Normalized Drone2D, SB3 PPO, closed loop | **Done** | `teaching:reinforcement_learning/gymnasium_interface.ipynb` §5 (SB3); `minilink:examples/drone_learns_to_fly_with_PPO.py` (native). Doc marks Drop |
| `demos_by_tool/rl_with_stable_baseline3/pendulum_dp_vs_ppo_bangbang.py` | Inverted pendulum swing-up: value iteration vs SB3 PPO, small torque penalty | **Done** | `teaching:reinforcement_learning/pendulum_value_iteration_vs_lqr_vs_ppo_sb3.ipynb`. Doc marks Drop |
| `demos_by_tool/rl_with_stable_baseline3/pendulum_dp_vs_ppo_pump.py` | Same, R = 0 (energy pumping), 201×201 grid | **Done** | Same notebook (cost weights differ). Doc marks Drop |
| `demos_by_tool/rl_with_stable_baseline3/pendulum_dp_vs_ppo_tmotor_bangbang.py` | PPO on the hardware prototype's pendulum params (DP commented out) | **Dropped** | Doc: "External SB3 training" |
| `demos_by_tool/rl_with_stable_baseline3/pendulum_with_PPO_baseline_gym_example.py` | SB3 PPO on gymnasium `Pendulum-v1`; no pyro | **Dropped** | Doc: "External SB3 training" |
| `demos_by_tool/rl_with_stable_baseline3/pendulum_with_PPO_baseline_pyro_reproduction.py` | A hand-written gymnasium env around the pyro pendulum, SB3 PPO | **Done** | `teaching:reinforcement_learning/gymnasium_interface.ipynb` (pendulum swing-up env by hand, then `Sys2Gym.from_problem`). Doc marks Drop |
| `demos_by_tool/trajectory_planning/double_pendulum_with_trajectory_optimization.py` | Double pendulum swing-up by direct collocation, live plot, animation | **Ready** | `DoublePendulum`, `TrajectoryOptimizationPlanner(transcription="direct_collocation")`, live plot, `animate` |
| `demos_by_tool/trajectory_planning/mountain_car_trajectory_optimization.py` | Mountain car by direct collocation | **Ready** | `MountainCar`, `TrajectoryOptimizationPlanner` |
| `demos_by_tool/trajectory_stabilization/cartpole_swing_up_with_lqr_stabilization.py` | Cart-pole direct collocation + time-varying LQR from a perturbed start | **Done** | `teaching:trajectory_optimization/cartpole_trajectory_lqr.py`; `minilink:examples/cartpole_swingup_trajopt.py` |
| `demos_by_tool/trajectory_stabilization/double_pendulum_with_trajectory_following_lqr_controller.py` | Double pendulum: saved trajectory loaded, time-varying LQR from a perturbed start | **Ready** | `DoublePendulum`, `Trajectory.load` (or a fresh `TrajectoryOptimizationPlanner` solve), `lqr_trajectory` |
| `demos_by_tool/trajectory_stabilization/pendulum_swing_up_with_lqr_stabilization.py` | Pendulum direct collocation + time-varying LQR from a perturbed start | **Done** | `minilink:examples/pendulum_compare_planner.py` (`TrajOpt_tracked`: `lqr_trajectory` on the trajopt solution, simulated over random starts) |
| `demos_by_tool/transfer_functions/mass_with_pid.py` | Mass-spring: transfer function Bode and pole-zero; PID closed loop linearized, Bode and pole-zero; time response | **Done** | `teaching:classical_control/transfer_function_analysis.ipynb` (mass-spring-damper `TransferFunction`, `PID`, loop and closed-loop Bode, pole-zero, step response) |
| `demos_by_tool/transfer_functions/pendulum_frequency_response.py` | Pendulum linearized → transfer function poles, num/den, Bode | **Done** | `teaching:classical_control/frequency_response.ipynb`; `minilink:examples/pendulum_classical_control.py` |

### 3.4 `projects/`

| Pyro script | What it shows | Status | Equivalent or missing piece |
| --- | --- | --- | --- |
| `projects/adaptive_controllers/adaptive_computed_torque.py` | Module: adaptive computed-torque controllers (single and double pendulum), parameter estimates as controller states | **Dropped** | Doc: "Research/course project; out of library demo scope". No adaptive controller in minilink |
| `projects/adaptive_controllers/double_pendulum_with_adaptative.py` | Double pendulum under the adaptive controller, internal states plotted | **Dropped** | As above |
| `projects/adaptive_controllers/simple_pendulum_with_adaptative.py` | Pendulum under the adaptive controller, estimates converge | **Dropped** | As above |
| `projects/adaptive_controllers/simple_pendulum_with_adaptative_traj_following.py` | Same, tracking a sinusoidal-plus-ramp reference | **Dropped** | As above |
| `projects/asimov/asimov.py` | Asimov arm plant (3D three-link and 2D two-link variants) | **Dropped** | Doc: "Research/course project; out of library demo scope" |
| `projects/asimov/asimov_computed_torque_controller.py` | Asimov under computed torque, 3D animation | **Dropped** | As above |
| `projects/asimov/asimov_endeffector_pid_controller.py` | Asimov under end-effector PID | **Dropped** | As above |
| `projects/asimov/asimov_joint_pid_controller.py` | Asimov under joint PID | **Dropped** | As above |
| `projects/asimov/asimov_kinematic_controller.py` | Velocity-controlled Asimov under the end-effector kinematic controller | **Dropped** | As above |
| `projects/pygame/boat_game.py` | Boat2D driven live from keyboard or joystick in pygame | **Dropped** | Doc: "sys2game; ported on `simulation/realtime/` only when a course or behavior cloning needs it". Pieces exist: `RealtimeSimulator`, `PygameInput`, `Boat2D` |
| `projects/pygame/double_pendulum_game.py` | Double pendulum live in pygame, with a trajopt + computed-torque assist | **Dropped** | As above |
| `projects/pygame/test_double_pendulum_joy.py` | Double pendulum driven by joystick axes | **Dropped** | As above |
| `projects/pygame/test_pendulum_joy.py` | Pendulum driven by a joystick axis | **Dropped** | As above |
| `projects/tmotor_robot/tmotor_robot_controller_simulation_tests.py` | Two-link arm with the prototype's estimated params: joint PD, computed torque, end-effector PD (one selected) | **Done** | `teaching:robotics/two_link_task_impedance.py`, `teaching:robotics/two_link_joint_impedance.py`, `teaching:nonlinear_control/two_link_computed_torque.py`. Doc marks Drop |
| `projects/ugv/ugv_backup.py` | Standalone UGV planning sandbox: Dubins paths, holonomic and car models, no pyro import | **Dropped** | Doc: "Research/course project; out of library demo scope" |
| `projects/ugv/ugv_dubins.py` | UGV with Dubins steering on a Gaussian-cost map with obstacles | **Dropped** | As above |
| `projects/ugv/ugv_gemini.py` | Copy-variant of `ugv_backup.py` | **Dropped** | As above |
| `projects/ugv/ugv_map.py` | Module: map with obstacles and Gaussian cost field | **Dropped** | As above |
| `projects/ugv/ugv_model.py` | Module: abstract UGV and particle UGV | **Dropped** | As above |
| `projects/ugv/ugv_planner.py` | Module: RRT and RRT* over the UGV map | **Dropped** | As above (closest: `teaching:motion_planning/holonomic_robot_rrt_vs_rrt_star.py`, `GaussianField` + obstacles + RRT vs RRT*) |
| `projects/wcrt/WCRT_with_adaptative.py` | WCRT 3D mechanism under an adaptive controller | **Dropped** | Doc: "Research/course project; out of library demo scope" |
| `projects/wcrt/wcrt.py` | WCRT mechanism plant (`MechanicalSystem`) | **Dropped** | As above |
| `projects/wcrt/wcrt_with_computed_torque.py` | WCRT under computed torque, 3D animation | **Dropped** | As above |

### 3.5 The notebooks (`courses/udes_gro640/labo/`)

| Pyro script | What it shows | Status | Equivalent or missing piece |
| --- | --- | --- | --- |
| `courses/udes_gro640/labo/2DoF_robot_arm_impedance_control.ipynb` | Two-link arm: free motion, joint impedance, task impedance, a custom-controller exercise with an evaluation cell; closed-loop Bode | **Done** | `teaching:robotics/two_link_joint_impedance.py` + `teaching:robotics/two_link_task_impedance.py` (scripts; no custom-controller exercise, no closed-loop Bode) |
| `courses/udes_gro640/labo/2DoF_robot_arm_kinematic_control.ipynb` | Velocity-controlled two-link arm: constant joint rates, then a custom end-effector kinematic controller exercise | **Done** | `teaching:robotics/two_link_task_kinematic.py` (`KinematicManipulator.from_manipulator`, `TaskKinematic`) |
| `courses/udes_gro640/labo/5DoF_robot_arm_nullspace_kinematic_control.ipynb` | Five-link arm: kinematic controller, then null-space posture task; custom exercise | **Done** | `teaching:robotics/five_link_task_kinematic_nullspace.py` (`TaskKinematicNullspace`) |

## 4. Non-goals

| Item | Decision | Replacement |
| --- | --- | --- |
| The `*WithPositionInputs` mechanical classes | **Drop** | named ports and `MechanicalSystem.generalized_force` |
| `RigidBody2D` standalone plant | **Drop** | `GeneralizedMechanicalSystem` or a catalog plant |
| `StochasticSystemWrapper` | **Drop** | noise ports (`NoiseSource`, `WhiteNoise`) |
| The 3-D phase plot (`PhasePlot3`, `plot_phase_plane_trajectory_3d`) | **Drop** | `plot_phase_plane` on two axes; a script that wants the 3-D picture draws it itself |
| The 3-D view of an RRT tree (`plot_tree_3d`) | **Drop** | the planar tree in `(x, y)`; a script that wants the heading axis draws it itself |
| The trajectory post-filter (`TrajectoryFilter`, `RRT.low_pass_solution`) | **Drop** | trajectory optimization seeded from the plan |
| `Holonomic3DMobileRobot`, `to_2D_arr` | **Drop** | `Integrator(dim=3)`; NumPy |
| `*withObstacles` plant subclasses | **Drop** | `Scene` and `mount` (`minilink/planning/spatial/`) |
| `DynamicProgramming2DRectBivariateSpline` | **Drop** | the grid DP's interpolations |
| RNN / recurrent blocks | **Drop** | — |
| Hybrid events (guards and resets, event-driven switching) | **Drop** | out of scope (ROADMAP §6) |
| Pyro's `sys2game` framework | **Drop** | `RealtimeSimulator`, `PygameInput`, `System.game()` (`minilink/simulation/realtime/`) |
| Stable-Baselines3 inside the library | **Drop** | `minilink/interfaces/gymnasium.py`; training outside, or the native `ReinforcementLearningPlanner` |
| Research projects (asimov, ugv, wcrt, adaptive controllers) | **Drop** | out of library scope |
| The task-space PID (`EndEffectorPID`, `old_EndEffectorPID`) | **Drop** | `TaskImpedance(arm, gravity_comp=True)`; the integral per joint is `IntegralImpedance` |

## 5. Minilink only

| Minilink | What | Notes |
| --- | --- | --- |
| `minilink/core/compile/` | `compile`, the execution plans, one evaluator per system kind on either backend | pyro has no compile layer |
| `minilink/core/geometry/shapes.py` | SDF shapes (`Shape`, `Sphere`, `Box`, `Union`, `Inflated`) | the rest of the package is [geometry-module.md](geometry-module.md) |
| `minilink/optimization/` | `MathematicalProgram`, `Optimizer` | general NLP; pyro's trajectory optimization is narrower |
| `minilink/planning/spatial/` | `Scene`, `WorkspaceField`, `CollisionBody` (`mount`) | the obstacle layer that replaces the `*withObstacles` plants |
| `minilink/planning/search/` | Dubins steering (`DubinsSteering`, `shortest_path`) | beyond pyro's RRT |
| `minilink/blocks/neural.py`, `minilink/learning/` | `MLP`, the native RL planners | pyro's RL is SB3 only |
| `minilink/planning/trajectory_optimization/mpc/` | MPC on the planner's compiled face | no pyro MPC |

## 6. Leftover teaching refresh (not a minilink task)

The GMC714 material that still runs on pyro, matched against the teaching repository
(`dev-alex`, 2026-12-04): the Colab exercises the robotics notes link (`origin/dev`; the Colabs
are in Google Drive, matched by title) and the course scripts. It is the maintainer's teaching
work, outside minilink's workboard; minilink's only dependency in it is the constant-speed car
(S80) and the plane's lift curve (S81).

| GMC714 material | In the teaching repository | Left |
| --- | --- | --- |
| Colab: NumPy tutorial | `python/numpy_basics` | — |
| Colab: null space of a redundant robot | `robotics/five_link_task_kinematic_nullspace` | — |
| Colab: planar robot under impedance control | `robotics/two_link_task_impedance` | — |
| Colab: robot under computed torque | `nonlinear_control/two_link_computed_torque` | — |
| Colab: collocation, cart-pole | `trajectory_optimization/cartpole_collocation` | — |
| Colab: introduction to trajectory optimization | `trajectory_optimization/cartpole_single_shooting` | — |
| Colab: manipulator position control | `robotics/two_link_task_kinematic` | — |
| Colab: low-speed planar boat model | `vehicles/boat_parking_cascade` | the model alone, open loop |
| Colab: robot under sliding mode | `nonlinear_control/pendulum_sliding_mode` | on an arm |
| Colab: collocation, pendulum | — | the notebook |
| Colab: manipulator with PIDs | — | the notebook (`IntegralImpedance`; pyro `twolinkrobot_joint_pid_controller.py`) |
| Colab: interactive manipulator equation | — | the notebook (pyro `udes_gmc714/manipulator_dynamic_terms.py`) |
| Colab: test your control law for a manipulator | — | the student template (pyro `corom_impedance_control/custom_drilling_controller*.py`) |
| Colab: RRT and trajectory optimization | — | the notebook (pyro `undercartpole_with_rrt_and_direct_colocation.py`, `acrobot_with_trajectory_optimization.py`) |
| Colab: dynamic bicycle model | — | the notebook (pyro `car_dynamic/`: open loop, under- and oversteer) |
| Colab: planar plane model | — | the notebook (pyro `plane/`; the lift curve is S81) |
| Colab: adaptive control, simple pendulum | — | the notebook, its law written in it (adaptive control is not a library feature, §4) |
| Colab: computation speed | workbench `courses/gro211/numpy_speed_exercise_solution.ipynb` | in the teaching repository |
| Lateral car lab (workbench `courses/gmc714/`, 2 scripts on pyro) | — | the two scripts, on the constant-speed car (S80) |
| Lab problem (pyro `courses/udes_gro640/prob/`: DH template, laser robot under kinematic control, drilling robot under force control, 3-D trajectory and inverse kinematics) | — | the problem, if GMC714 still uses it |
