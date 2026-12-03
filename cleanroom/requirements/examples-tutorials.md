# Requirements inventory: minilink's examples and tutorials

**What it is:** the facts of what the 14 scripts in `examples/` (the ten flagships and the four
games, the hard requirements) and the 18 notebooks in `tutorials/` (soft requirements) call in
minilink, with the option values they pass, the library modules and lines they execute, and the
catalog plants and blocks they build. Facts only; no recommendation.  
**Library commit:** `3f6a36173bbd` (the run branch's tree; `minilink/`, `examples/` and
`tutorials/` as on `dev-alex` when the run branch was cut).  
**Data for scripts:** [examples-tutorials.json](examples-tutorials.json) holds everything below
and more: every recorded argument set, the executed line ranges per run and per module, the
functions never run.

## How it was measured

- Each script runs in its own process under coverage.py (--source=minilink), headless (MINILINK_HEADLESS=1, MPLBACKEND=Agg, SDL_VIDEODRIVER=dummy), 20-minute limit.
- Calls: sys.monitoring CALL events on the script's own code objects (module level, its functions and classes, notebook cells); a call whose callable is defined in minilink is recorded with its site, and PY_START on the callee reads the bound arguments at entry (defaults included). explicit_args are those written at the call site; default_args are the rest. Up to five distinct argument sets per site are kept.
- Property reads and writes and operators (`@`) are not calls: attribute_uses lists them statically, resolved against the final binding of the base name in the script namespace.
- systems_built: every instance of a System subclass created (hook on System.__new__), from the script or inside the library; role plant = minilink.dynamics.catalog, block = minilink.blocks.
- Games run with RealtimeSimulator.tf forced to 2.0 s by the tracer (the script's own arguments are recorded unchanged); Meshcat open/wait are no-ops; webbrowser.open is recorded instead of opening a tab.
- Notebooks run in-process cell by cell in one namespace (no kernel); a cell error stops the notebook.
- Wall times are measured under tracing and coverage, on a 4-core cloud machine with one other agent beside, two runs in parallel.
- Coverage line counts include module-level lines executed at import; functions_run counts functions with at least one body line executed.
- "Lines run" are coverage.py statements executed; "hard" is the 14 scripts, "all" adds the
  18 tutorials.

## The set in numbers

- Runs to the end: 32 of 32.
- Statements in `minilink/` (coverage.py count, `experimental/` included): 33712; executed by the
  hard set 18697 (55 %), with the tutorials 21949 (65 %).
- Modules: 290; never executed by the hard set 68, by the whole set 50.
- Distinct minilink callables called from a script: 110 by the hard set,
  276 with the tutorials.
- Catalog plants built: 9 by the hard set, 14 with the tutorials; blocks:
  8 and 15.

## 1. The runs

| Script | Set | Status | Wall [s] | Call sites | Plants built | Blocks built |
| --- | --- | --- | ---: | ---: | --- | --- |
| `examples/cartpole_lqg.py` | example | ok | 21.02 | 25 | NoisyCartPole | WhiteNoise |
| `examples/cartpole_swingup_trajopt.py` | example | ok | 89.09 | 17 | CartPole | TrajectorySource |
| `examples/drone_learns_to_fly.py` | example | ok | 57.6 | 12 | NormalizedDrone (script class on Drone2D) | MLP |
| `examples/pendulum_classical_control.py` | example | ok | 11.03 | 36 | InvertedPendulum | Error, Saturation, TransferFunction |
| `examples/pendulum_compare_planner.py` | example | ok | 65.05 | 22 | Pendulum | TrajectorySource |
| `examples/pendulum_pid_autotuning.py` | example | ok | 7.94 | 17 | Pendulum | Demux, Error |
| `examples/pendulum_value_iteration.py` | example | ok | 112.19 | 13 | Pendulum |  |
| `examples/racecar_dynamic_mpc.py` | example | ok | 234.21 | 24 | UdeSRacecarDyn |  |
| `examples/racecar_kinematic_mppi.py` | example | ok | 68.75 | 41 | UdeSRacecar, UdeSRacecarDyn | Demux, Gain |
| `examples/robot_arm_impedance.py` | example | ok | 62.96 | 9 | UR5Manipulator | TrajectorySource |
| `examples/game_mode/game_cartpole.py` | game | ok (live loop stopped at tf=2 s) | 4.75 | 5 | CartPole |  |
| `examples/game_mode/game_offroad.py` | game | ok (live loop stopped at tf=2 s) | 14.7 | 4 | OffRoadCar3D |  |
| `examples/game_mode/game_udes_racecar.py` | game | ok (live loop stopped at tf=2 s) | 8.73 | 2 | UdeSRacecarDyn |  |
| `examples/game_mode/game_ur5_setpoint.py` | game | ok (live loop stopped at tf=2 s) | 54.45 | 9 | UR5Manipulator |  |
| `tutorials/advanced/01_discrete_and_hybrid.ipynb` | tutorial | ok | 8.28 | 19 | Pendulum, SingleMass | Demux, Error, LowPassFilter, Step |
| `tutorials/advanced/02_optimal_control.ipynb` | tutorial | ok | 71.88 | 22 | Pendulum | TrajectorySource |
| `tutorials/advanced/03_mpc_and_mppi.ipynb` | tutorial | ok | 224.94 | 55 | BicycleDynRate, Pendulum | Step, UnitDelay |
| `tutorials/advanced/04_reinforcement_learning.ipynb` | tutorial | ok | 72.58 | 27 | NormalizedDrone (script class on Drone2D), Pendulum | MLP |
| `tutorials/advanced/05_differentiable.ipynb` | tutorial | ok | 66.83 | 30 | InvertedPendulum, Pendulum | Demux, Error, MLP, Sum |
| `tutorials/basics/01_minilink.ipynb` | tutorial | ok | 5.0 | 26 | Pendulum | Error, Step |
| `tutorials/basics/02_analyze_and_control.ipynb` | tutorial | ok | 20.52 | 91 | CartPole, DoubleIntegrator, Pendulum | Demux, Error, Gain, LowPassFilter, Mux, Saturation, Source, Step, Sum, TransferFunction, WhiteNoise |
| `tutorials/basics/03_plan_and_sample.ipynb` | tutorial | ok | 13.24 | 22 | InvertedPendulum, Pendulum | Demux, Error, TrajectorySource |
| `tutorials/core/01_systems.ipynb` | tutorial | ok | 10.41 | 83 | Pendulum | Error, Integrator, Step |
| `tutorials/core/02_parameters.ipynb` | tutorial | ok | 3.37 | 26 | Pendulum | WhiteNoise |
| `tutorials/core/03_sets_fields_distributions.ipynb` | tutorial | ok | 0.59 | 51 | Pendulum |  |
| `tutorials/core/04_costs.ipynb` | tutorial | ok | 2.01 | 26 | Pendulum |  |
| `tutorials/core/05_problem.ipynb` | tutorial | ok | 0.46 | 32 | NoisyPendulum, Pendulum | WhiteNoise |
| `tutorials/core/06_compile_and_evaluate.ipynb` | tutorial | ok | 14.28 | 32 | InvertedPendulum | Demux, Error |
| `tutorials/core/07_program.ipynb` | tutorial | ok | 8.36 | 30 | InvertedPendulum | Demux, Error |
| `tutorials/core/08_planners.ipynb` | tutorial | ok | 21.88 | 38 | Pendulum | TrajectorySource |
| `tutorials/core/09_plots_and_animations.ipynb` | tutorial | ok | 16.3 | 35 | Pendulum |  |
| `tutorials/showcase_minilink.ipynb` | tutorial | ok | 360.96 | 121 | CartPole, Pendulum, Rocket, UR5Manipulator, UdeSRacecarDyn | Error, MLP, TrajectorySource, UnitDelay |

## 2. Per script

Each table lists the calls the script's own code makes into minilink, in source order:
"written" is what the call site passes, "option defaults" the string and boolean options it
leaves at their default (the value the callee received). `<Name>` is a minilink object of that
class; `ndarray[shape]` an array (its values when it has at most 12 entries).

### `examples/cartpole_lqg.py`

ok, 21.02 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| 31 | `dynamics.catalog.pendulum.cartpole.NoisyCartPole` |  |  | 1 |
| 38 | `NoisyCartPole.animate_modal` |  | `mode`='all'; `method`='auto'; `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| 40 | `NoisyCartPole.jacobian` | `of`='f'; `wrt`='x'; `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`='auto' | 1 |
| 41 | `NoisyCartPole.jacobian` | `of`='f'; `wrt`='u'; `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`='auto' | 1 |
| 43 | `NoisyCartPole.linearize` | `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`='auto' | 1 |
| 45 | `LinearizedSystem.A` |  |  | 1 |
| 46 | `LinearizedSystem.B` |  |  | 1 |
| 48 | `analysis.structural.controllability` | `sys`=<NoisyCartPole>; `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`='auto' | 1 |
| 49 | `analysis.structural.observability` | `sys`=<NoisyCartPole>; `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`='auto' | 1 |
| 64 | `NoisyCartPole.jacobian` | `of`='f'; `wrt`='d'; `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`='auto' | 1 |
| 75 | `control.design.lqr` | `sys`=<NoisyCartPole>; `Q`=ndarray[4, 4]:float64; `R`=ndarray[1, 1]=[[0.1]]; `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`='auto' | 1 |
| 76 | `estimation.design.kalman` | `sys`=<NoisyCartPole>; `Q_n`=ndarray[4, 4]:float64; `R_n`=ndarray[4, 4]:float64; `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`='auto' | 1 |
| 82 | `core.closed_loop.closed_loop` | `controller`=<StateFeedback>; `plant`=<NoisyCartPole>; `observer`=<StateObserver>; `disturbance`=<WhiteNoise>; `noise`=<WhiteNoise> | `reference`=True | 1 |
| 86 | `blocks.sources.WhiteNoise` | `dim`=1; `psd`=0.01; `seed`=1 | `hold`='zoh'; `port`='y' | 1 |
| 87 | `blocks.sources.WhiteNoise` | `dim`=4; `psd`=0.0001; `seed`=2 | `hold`='zoh'; `port`='y' | 1 |
| 89 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| 91 | `DiagramSystem.compute_trajectory` | `tf`=8.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| 92 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| 93 | `DiagramSystem.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| 99 | `QuadraticCost.from_system` | `sys`=<NoisyCartPole>; `Q`=ndarray[4, 4]:float64; `R`=ndarray[6, 6]:float64; `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] |  | 1 |
| 102 | `planning.problems.PlanningProblem` | `sys`=<NoisyCartPole>; `x0`=ndarray[4]=[-0.5, 3.341593, 0.0, 0.0]; `cost`=<QuadraticCost>; `horizon`=8.0; `disturbances`={'d': <WhiteNoise>, 'n': <WhiteNoise>} | `penalize_failure`=False; `criterion`='expectation' | 1 |
| 108 | `blocks.sources.WhiteNoise` | `dim`=1; `psd`=0.01; `sample_period`=0.01; `seed`=1 | `hold`='zoh'; `port`='y' | 1 |
| 109 | `blocks.sources.WhiteNoise` | `dim`=4; `psd`=0.0001; `sample_period`=0.01; `seed`=2 | `hold`='zoh'; `port`='y' | 1 |
| 112 | `control.design.lqg` | `sys`=<NoisyCartPole>; `Q`=ndarray[4, 4]:float64; `R`=ndarray[1, 1]=[[0.1]]; `Q_n`=ndarray[4, 4]:float64; `R_n`=ndarray[4, 4]:float64; `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`='auto' | 1 |
| 114 | `planning.problems.PlanningProblem.evaluate` | `controller`=<DiagramSystem>; `dt`=0.01; `backend`='jax'; `n_trials`=200; `key`=1 | `trajectories`=False; `solver`='rk4' | 1 |

Attributes and properties: `plant.n`, `plant.x0`, `plant.x0` (set).

Systems built: `WhiteNoise` (block, script), `StateFeedback` (other, library x2), `DiagramSystem` (other, library x3), `LinearizedSystem` (other, library x6), `NoisyCartPole` (plant, script), `StateObserver` (other, library x2).

Lines run per package: core 1997, planning 938, core.compile.evaluators 640, analysis 376, core.compile 317, graphical.animation.renderers 286, graphical.animation 277, graphical.diagrams 221, dynamics.catalog.pendulum 216, simulation 202, dynamics.abstraction 179, graphical 160, graphical.signals 160, graphical.common 146, core.discrete 143, estimation 117, blocks 116, control 107, core.facades 105, graphical.figure_renderers 90, simulation.solvers 66, graphical.control 26, planning.dynamic_programming 25, graphical.catalog 24, graphical.phase_plane 24, minilink 13, catalog 4, dynamics 4.

### `examples/cartpole_swingup_trajopt.py`

ok, 89.09 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| 25 | `dynamics.catalog.pendulum.cartpole.CartPole` |  |  | 1 |
| 36 | `QuadraticCost.from_system` | `sys`=<CartPole>; `Q`=ndarray[4, 4]:float64; `R`=ndarray[1, 1]=[[0.01]]; `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] |  | 1 |
| 39 | `planning.problems.PlanningProblem` | `sys`=<CartPole>; `x0`=ndarray[4]=[0.0, 0.0, 0.0, 0.0]; `Xf`=<SingletonSet>; `cost`=<QuadraticCost>; `X`=<BoxSet>; `U`=<BoxInputSet>; `horizon`=4.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| 42 | `core.sets.SingletonSet` | `point`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] |  | 1 |
| 53 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=40; `transcription`='direct_collocation'; `backend`='jax' | `method`='slsqp'; `use_hessian`=False | 1 |
| 56 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.solve` |  | `verbose`=False; `live_plot`=False; `record_history`=False | 1 |
| 57 | `planning.planner.Planner.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| 65 | `blocks.sources.TrajectorySource` | `t`=ndarray[41]:float64; `values`=ndarray[1, 41]:float64 | `hold`='linear'; `port`='y' | 1 |
| 66 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| 68 | `DiagramSystem.compute_trajectory` | `tf`=8.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| 70 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| 71 | `DiagramSystem.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| 77 | `control.design.lqr_trajectory` | `sys`=<CartPole>; `trajectory`=<Trajectory>; `Q`=ndarray[4, 4]:float64; `R`=ndarray[1, 1]=[[1.0]] | `method`='auto' | 1 |
| 81 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| 83 | `DiagramSystem.compute_trajectory` | `tf`=8.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| 85 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| 86 | `DiagramSystem.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `plan.t`, `plan.u`, `plant.input_box`, `plant.inputs`, `plant.state`, `plant.x0` (set).

Operators: `TrajectorySource(plan.t, plan.u) >> plant` (RShift), `controller @ plant` (MatMult).

Systems built: `TrajectorySource` (block, script, library x1), `TrajectoryFeedback` (other, library x1), `DiagramSystem` (other, library x2), `CartPole` (plant, script).

Lines run per package: core 1890, planning 690, core.compile.evaluators 480, planning.trajectory_optimization 387, core.compile 303, graphical.animation.renderers 286, graphical.animation 276, optimization.evaluators 226, optimization 221, graphical.diagrams 219, dynamics.catalog.pendulum 199, simulation 183, graphical.signals 167, graphical 160, graphical.common 146, core.discrete 143, analysis 138, dynamics.abstraction 127, control 106, core.facades 101, graphical.figure_renderers 91, blocks 90, simulation.solvers 63, optimization.optimizers 43, graphical.control 26, planning.dynamic_programming 25, graphical.catalog 24, graphical.phase_plane 24, minilink 13, catalog 4, dynamics 4.

### `examples/drone_learns_to_fly.py`

ok, 57.6 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| 26 | `NormalizedDrone.__init__` |  |  | 1 |
| 46 | `NormalizedDrone.f` | `x`=BatchTracer[6]:float64; `u`=BatchTracer[2]:float64; `t`=BatchTracer[]:float64; `params`={'mass': 1.0, 'inertia': 0.1, 'thruster_offset': 0.5, 'gravity': 9.... |  | 1275 |
| 53 | `NormalizedDrone.get_dynamic_geometry` | `x`=ndarray[6]=[-1.0, -2.0, 1.0, 0.0, 0.0, 0.0]; `u`=ndarray[2]=[6.867, 2.943]; `t`=0.0; `params`={'mass': 1.0, 'inertia': 0.1, 'thruster_offset': 0.5, 'gravity': 9.... |  | 335 |
| 76 | `planning.problems.PlanningProblem` | `sys`=<script NormalizedDrone>; `cost`=<script HoverCost>; `x0`=<Gaussian>; `U`=<BoxInputSet>; `horizon`=inf | `penalize_failure`=False; `criterion`='expectation' | 1 |
| 79 | `core.distributions.Gaussian` | `mean`=ndarray[6]=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]; `std`=[5.0, 5.0, 1.0, 1.0, 1.0, 0.2] |  | 1 |
| 88 | `learning.reinforcement_learning.planner.ReinforcementLearningPlanner` | `problem`=<PlanningProblem>; `dt`=0.05; `normalize`=False; `n_rollouts`=1; `n_steps_per_update`=2048; `gamma`=0.99; `method_numbers`={'batch_size': 64} | `activation`='tanh'; `method`='ppo'; `solver`='rk4'; `reward`='running' | 1 |
| 97 | `learning.reinforcement_learning.planner.ReinforcementLearningPlanner.solve` | `n_timesteps`=600000 | `verbose`=False | 1 |
| 98 | `learning.reinforcement_learning.planner.ReinforcementLearningPlanner.plot_learning_curve` |  | `renderer`='matplotlib'; `show`=True | 1 |
| 105 | `planning.problems.PlanningProblem.evaluate` | `controller`=<NeuralPolicy>; `dt`=0.05; `n_trials`=100; `episode_length`=10.0; `key`=1 | `trajectories`=False; `solver`='rk4'; `backend`='auto' | 1 |
| 109 | `DiagramSystem.compute_trajectory` | `tf`=10.0; `dt`=0.01 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| 110 | `DiagramSystem.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| 111 | `DiagramSystem.animate` | `traj`=<Trajectory> | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `planner.controller`, `plant.input_box`, `plant.x0` (set).

Operators: `controller @ plant` (MatMult).

Systems built: `NormalizedDrone` (plant, on `Drone2D`, script), `MLP` (block, library x3), `NeuralPolicy` (other, library x2), `DiagramSystem` (other, library x2).

Classes the script defines on minilink bases: `NormalizedDrone` (dynamics.catalog.aerial.drone.Drone2D), `HoverCost` (core.costs.CostFunction).

Lines run per package: core 1907, planning 1164, core.compile.evaluators 513, learning.reinforcement_learning 461, core.compile 292, graphical.animation.renderers 286, graphical.animation 273, simulation 196, planning.dynamic_programming 180, graphical 160, dynamics.catalog.aerial 157, learning.reinforcement_learning.algorithms 157, graphical.signals 156, graphical.common 144, core.discrete 143, blocks 113, core.facades 94, graphical.figure_renderers 92, control 89, optimization.optimizers 88, dynamics.abstraction 80, simulation.solvers 63, optimization 61, optimization.evaluators 42, graphical.catalog 37, graphical.phase_plane 24, minilink 13, catalog 4, dynamics 4, learning 4.

### `examples/pendulum_classical_control.py`

ok, 11.03 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| 31 | `dynamics.catalog.pendulum.pendulum.InvertedPendulum` |  |  | 1 |
| 36 | `InvertedPendulum.plot_phase_plane` |  | `streamplot`=False; `renderer`='matplotlib'; `show`=True | 1 |
| 42 | `InvertedPendulum.find_equilibrium` | `x_guess`=ndarray[2]=[3.141593, 0.0] |  | 1 |
| 44 | `InvertedPendulum.linearize` | `x_bar`=ndarray[2]=[3.141593, 0.0] | `method`='auto' | 1 |
| 51 | `InvertedPendulum.transfer_function` | `x_bar`=ndarray[2]=[3.141593, 0.0] | `method`='auto' | 1 |
| 53 | `TransferFunction.plot_pzmap` |  | `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| 54 | `TransferFunction.plot_bode` |  | `margins`=True; `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| 55 | `TransferFunction.plot_step_response` |  | `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| 57 | `control.siso.PID` | `Kp`=10.0; `Ki`=10.0; `Kd`=20.0; `tau`=0.2 | `ports`='error' | 1 |
| 60 | `DiagramSystem.plot_root_locus` |  | `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| 61 | `DiagramSystem.plot_bode` |  | `margins`=True; `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| 63 | `analysis.frequency.margins` | `sys`=<DiagramSystem> | `method`='auto' | 1 |
| 67 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| 68 | `DiagramSystem.plot_pzmap` |  | `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| 69 | `DiagramSystem.plot_bode` |  | `margins`=True; `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| 70 | `DiagramSystem.plot_step_response` |  | `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| 77 | `analysis.structural.controllability` | `sys`=<InvertedPendulum>; `x_bar`=ndarray[2]=[3.141593, 0.0] | `method`='auto' | 1 |
| 78 | `analysis.structural.observability` | `sys`=<InvertedPendulum>; `x_bar`=ndarray[2]=[3.141593, 0.0] | `method`='auto' | 1 |
| 87 | `control.design.lqr` | `sys`=<InvertedPendulum>; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 0.01]]; `R`=ndarray[1, 1]=[[0.01]]; `x_bar`=ndarray[2]=[3.141593, 0.0] | `method`='auto' | 1 |
| 89 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| 92 | `DiagramSystem.compute_trajectory` | `tf`=6.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| 93 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| 94 | `DiagramSystem.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| 100 | `InvertedPendulum.animate_modal` | `x_bar`=ndarray[2]=[3.141593, 0.0] | `mode`='all'; `method`='auto'; `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| 111 | `core.diagram.DiagramSystem` |  |  | 1 |
| 113 | `DiagramSystem.add_subsystem` | `sys`=<StateFeedback>; `sys_id`='controller' |  | 1 |
| 113 | `control.design.lqr` | `sys`=<InvertedPendulum>; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 0.01]]; `R`=ndarray[1, 1]=[[0.01]]; `x_bar`=ndarray[2]=[3.141593, 0.0] | `method`='auto' | 1 |
| 114 | `DiagramSystem.add_subsystem` | `sys`=<Saturation>; `sys_id`='limit' |  | 1 |
| 114 | `blocks.nonlinear.Saturation` | `lower`=-10.0; `upper`=10.0 |  | 1 |
| 115 | `DiagramSystem.add_subsystem` | `sys`=<InvertedPendulum>; `sys_id`='plant' |  | 1 |
| 116 | `DiagramSystem.connect` | `source_sys_id`='plant'; `source_port_id`='y'; `target_sys_id`='controller'; `target_port_id`='x' |  | 1 |
| 117 | `DiagramSystem.connect` | `source_sys_id`='controller'; `source_port_id`='u'; `target_sys_id`='limit'; `target_port_id`='u' |  | 1 |
| 118 | `DiagramSystem.connect` | `source_sys_id`='limit'; `source_port_id`='y'; `target_sys_id`='plant'; `target_port_id`='u' |  | 1 |
| 119 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| 121 | `analysis.lyapunov.region_of_attraction` | `sys`=<DiagramSystem>; `x_bar`=ndarray[2]=[3.141593, 0.0] | `method`='lyapunov' | 1 |
| 124 | `analysis.lyapunov.plot_region_of_attraction` | `sys`=<DiagramSystem>; `regions`=<EllipsoidSet> | `basin`=False; `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `loop.name` (set), `plant.inputs`, `plant.state`, `plant.x0`, `plant.x0` (set).

Operators: `C >> H` (RShift), `C @ H` (MatMult), `controller @ plant` (MatMult).

Systems built: `Saturation` (block, script), `Error` (block, library x1), `TransferFunction` (block, library x1), `PID` (other, script), `StateFeedback` (other, library x2), `DiagramSystem` (other, script, library x3), `LinearizedSystem` (other, library x5), `InvertedPendulum` (plant, script).

Lines run per package: core 1853, analysis 941, core.compile.evaluators 551, core.compile 313, graphical.animation 310, graphical.animation.renderers 286, control 236, graphical.diagrams 223, dynamics.abstraction 211, simulation 185, dynamics.catalog.pendulum 183, graphical 160, graphical.signals 158, graphical.common 151, core.discrete 143, graphical.figure_renderers 129, blocks 127, core.facades 119, graphical.phase_plane 95, simulation.solvers 63, graphical.control 43, graphical.catalog 24, minilink 13, catalog 4, dynamics 4.

### `examples/pendulum_compare_planner.py`

ok, 65.05 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| 30 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| 40 | `QuadraticCost.from_system` | `sys`=<Pendulum>; `x_bar`=ndarray[2]=[3.141593, 0.0]; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[0.1]] |  | 1 |
| 41 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=ndarray[2]=[0.0, 0.0]; `cost`=<QuadraticCost>; `X`=<BoxSet>; `U`=<BoxInputSet>; `Xf`=<BallSet>; `horizon`=5.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| 47 | `core.sets.BallSet` | `center`=ndarray[2]=[3.141593, 0.0]; `radius`=0.3 |  | 1 |
| 55 | `planning.dynamic_programming.lqr.LQRPlanner` | `problem`=<PlanningProblem> | `method`='auto' | 1 |
| 55 | `planning.dynamic_programming.lqr.LQRPlanner.solve` |  | `verbose`=False | 1 |
| 57 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner` | `problem`=<PlanningProblem>; `x_grid`=(101, 101); `u_grid`=(21); `dt`=0.05; `tol`=0.1; `max_iterations`=2000; `out_of_bound_cost`=500.0 | `solver`='euler'; `method`='table'; `backend`='numpy'; `interpolation`='linear'; `clean_infeasible`=True | 1 |
| 58 | `planning.problems.PlanningProblem.replace` | `changes`={'horizon': None} |  | 1 |
| 65 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve` |  | `verbose`=False; `record_history`=False | 1 |
| 67 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=25; `transcription`='direct_collocation' | `method`='slsqp'; `backend`='numpy'; `use_hessian`=False | 1 |
| 69 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.solve` |  | `verbose`=False; `live_plot`=False; `record_history`=False | 1 |
| 85 | `planning.search.rrt.RRTPlanner` | `problem`=<PlanningProblem>; `extender`=<KinodynamicExtender>; `seed`=0; `max_iterations`=20000 | `return_best_effort`=True; `nearest_method`='brute_force' | 1 |
| 87 | `planning.search.extenders.KinodynamicExtender` | `controls`=[ndarray[1]=[-5.0], ndarray[1]=[-2.0], ndarray[1]=[0.0], ndarray[1]...; `horizon`=0.3; `n_steps`=6 |  | 1 |
| 90 | `planning.search.rrt.RRTPlanner.solve` |  | `verbose`=False | 1 |
| 92 | `control.design.lqr_trajectory` | `sys`=<Pendulum>; `trajectory`=<Trajectory>; `Q`=ndarray[2, 2]=[[10.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[1.0]] | `method`='auto' | 1 |
| 98 | `planning.problems.PlanningProblem.compare` | `entries`={'LQR': <PlanningSolution>, 'VI': <PlanningSolution>, 'TrajOpt': <P... | `solver`='rk4'; `backend`='auto' | 1 |
| 107 | `planning.comparison.Comparison.plot_nominal_trajectory` |  | `title`='nominal trajectory'; `renderer`='matplotlib'; `show`=True | 1 |
| 108 | `planning.comparison.Comparison.plot_simulated_trajectory` |  | `title`='simulation'; `renderer`='matplotlib'; `show`=True | 1 |
| 114 | `core.distributions.Uniform` | `lower`=[-0.2, -0.5]; `upper`=[0.2, 0.5] |  | 1 |
| 114 | `planning.problems.PlanningProblem.replace` | `changes`={'x0': <Uniform>} |  | 1 |
| 116 | `planning.problems.PlanningProblem.compare` | `n_trials`=100; `entries`={'LQR': <PlanningSolution>, 'VI': <PlanningSolution>, 'TrajOpt': <P... | `solver`='rk4'; `backend`='auto' | 1 |
| 127 | `planning.comparison.Comparison.plot_simulated_trajectory` |  | `title`='simulation'; `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `plant.input_box`, `plant.state`, `trajopt.trajectory`.

Systems built: `TrajectorySource` (block, library x2), `TimeVaryingFeedback` (other, library x1), `TrajectoryFeedback` (other, library x1), `DiagramSystem` (other, library x10), `LinearizedSystem` (other, library x1), `Pendulum` (plant, script), `LookupPolicy` (other, library x1).

Lines run per package: core 1988, planning 1402, core.compile.evaluators 591, planning.dynamic_programming 590, planning.trajectory_optimization 373, core.compile 311, analysis 286, planning.search 277, optimization 221, dynamics.abstraction 171, dynamics.catalog.pendulum 166, control 161, optimization.evaluators 154, core.discrete 143, graphical 132, graphical.common 130, graphical.signals 119, graphical.figure_renderers 103, blocks 92, core.facades 73, simulation 72, graphical.animation 70, optimization.optimizers 45, simulation.solvers 40, graphical.control 26, graphical.catalog 24, graphical.phase_plane 24, minilink 13, catalog 4, dynamics 4.

### `examples/pendulum_pid_autotuning.py`

ok, 7.94 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| 20 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| 24 | `Pendulum.jacobian` | `of`='f'; `wrt`='params' | `method`='auto' | 1 |
| 27 | `QuadraticCost.from_system` | `sys`=<Pendulum>; `Q`=ndarray[2, 2]=[[0.2, 0.0], [0.0, 0.0]]; `R`=ndarray[1, 1]=[[0.002]]; `x_bar`=ndarray[2]=[1.0, 0.0]; `u_bar`=ndarray[1]=[8.25483] |  | 1 |
| 34 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `cost`=<QuadraticCost>; `horizon`=5.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| 40 | `control.siso.PID` | `Kp`=1.0; `Ki`=0.0; `Kd`=1.0 | `ports`='error' | 1 |
| 43 | `SampledDiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| 45 | `planning.problems.PlanningProblem.compile` | `controller`=<SampledDiagramSystem>; `substeps`=1 | `solver`='rk4'; `backend`='auto' | 1 |
| 54 | `planning.evaluator.ProblemEvaluator.evaluate` | `params`={'controller': {'Kp': ndarray[1]=[1.0], 'Ki': ndarray[1]=[0.0], 'e_... | `trajectories`=False | 1 |
| 55 | `planning.evaluator.ProblemEvaluator.trajectory` | `params`={'controller': {'Kp': ndarray[1]=[1.0], 'Ki': ndarray[1]=[0.0], 'e_... |  | 1 |
| 63 | `planning.evaluator.<unnamed function>` | `args`=({'controller': {'Kp': ndarray[1]=[1.0], 'Ki': ndarray[1]=[0.0], 'e... |  | 1 |
| 71 | `planning.evaluator.ProblemEvaluator.program` | `wrt`=['controller.Kp', 'controller.Ki', 'controller.Kd']; `params`={'controller': {'Kp': ndarray[1]=[1.0], 'Ki': ndarray[1]=[0.0], 'e_... |  | 1 |
| 74 | `optimization.optimizer.Optimizer` | `program`=<MathematicalProgram>; `method`='auto' | `use_hessian`=False | 1 |
| 74 | `optimization.optimizer.Optimizer.solve` |  | `verbose`=False | 1 |
| 81 | `planning.evaluator.ProblemEvaluator.program.<locals>.unpack` | `z`=ndarray[3]=[0.023362, 12.236086, 2.467156] |  | 1 |
| 83 | `planning.evaluator.ProblemEvaluator.evaluate` | `params`={'controller': {'Kp': ndarray[1]=[0.023362], 'Ki': ndarray[1]=[12.2... | `trajectories`=False | 1 |
| 86 | `planning.evaluator.ProblemEvaluator.trajectory` | `params`={'controller': {'Kp': ndarray[1]=[0.023362], 'Ki': ndarray[1]=[12.2... |  | 1 |
| 88 | `SampledDiagramSystem.animate` | `traj`=<Trajectory> | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `J.loop`, `J.params`, `best.z`, `plant.params`.

Operators: `pid % DT @ plant` (MatMult), `pid % DT` (Mod).

Systems built: `Demux` (block, library x1), `Error` (block, library x1), `PID` (other, script), `SampledDiagramSystem` (other, library x4), `SampledSystem` (other, library x3), `Pendulum` (plant, script).

Lines run per package: core 1836, planning 940, core.compile.evaluators 555, core.compile 329, core.discrete 325, graphical.animation 293, graphical.animation.renderers 286, optimization 231, graphical.diagrams 225, optimization.evaluators 194, dynamics.catalog.pendulum 177, control 145, graphical 141, graphical.common 126, blocks 90, core.facades 78, simulation 72, dynamics.abstraction 66, simulation.solvers 40, optimization.optimizers 39, analysis 36, planning.dynamic_programming 25, graphical.catalog 24, graphical.phase_plane 24, minilink 13, catalog 4, dynamics 4.

### `examples/pendulum_value_iteration.py`

ok, 112.19 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| 17 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| 29 | `QuadraticCost.from_system` | `sys`=<Pendulum>; `x_bar`=ndarray[2]=[-3.141593, 0.0]; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[1.0]]; `S`=ndarray[2, 2]=[[10.0, 0.0], [0.0, 10.0]] |  | 1 |
| 32 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `cost`=<QuadraticCost>; `U`=<BoxInputSet> | `penalize_failure`=False; `criterion`='expectation' | 1 |
| 38 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner` | `problem`=<PlanningProblem>; `x_grid`=(201, 201); `u_grid`=(21); `dt`=0.05; `tol`=0.1; `max_iterations`=2000; `out_of_bound_cost`=500.0 | `solver`='euler'; `method`='table'; `backend`='numpy'; `interpolation`='linear'; `clean_infeasible`=True | 1 |
| 47 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve` | `verbose`=True; `record_history`=True |  | 1 |
| 49 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner.animate_cost_to_go` |  | `renderer`='matplotlib'; `show`=True | 1 |
| 50 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner.animate_control_law` |  | `renderer`='matplotlib'; `show`=True | 1 |
| 52 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | `is_3d`=True | `renderer`='matplotlib'; `show`=True | 1 |
| 61 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| 63 | `DiagramSystem.compute_trajectory` | `tf`=10.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| 65 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| 66 | `planning.planner.Planner.plot_control_law` | `trajectory`=<Trajectory> | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| 67 | `DiagramSystem.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `planner.controller`, `plant.input_box`, `plant.inputs`, `plant.state`, `plant.x0` (set).

Operators: `planner.controller @ plant` (MatMult).

Systems built: `DiagramSystem` (other, library x1), `Pendulum` (plant, script), `LookupPolicy` (other, library x1).

Lines run per package: core 1709, planning 709, planning.dynamic_programming 596, core.compile.evaluators 381, graphical.animation 320, graphical.animation.renderers 286, core.compile 285, graphical.diagrams 219, simulation 183, dynamics.catalog.pendulum 177, graphical 160, graphical.common 160, graphical.signals 158, core.discrete 143, graphical.figure_renderers 122, core.facades 99, blocks 69, dynamics.abstraction 66, simulation.solvers 63, graphical.phase_plane 25, graphical.catalog 24, minilink 13, catalog 4, dynamics 4.

### `examples/racecar_dynamic_mpc.py`

ok, 234.21 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| 36 | `core.geometry.paths.circuit_waypoints` | `length`=6.0; `width`=4.0; `radius`=1.0 |  | 1 |
| 37 | `core.geometry.paths.from_waypoints` | `waypoints`=ndarray[73, 2]:float64 | `kind`='polyline'; `closed`=False | 1 |
| 37 | `planning.spatial.track.ReferenceTrack` | `path`=<PolylinePath>; `half_width`=0.6 |  | 1 |
| 38 | `core.geometry.paths.from_waypoints` | `waypoints`=ndarray[73, 2]:float64 | `kind`='polyline'; `closed`=False | 1 |
| 38 | `planning.spatial.track.ReferenceTrack` | `path`=<PolylinePath>; `half_width`=0.4 |  | 1 |
| 39 | `core.geometry.shapes.Sphere` | `center`=(0.0, 2.0); `radius`=0.15 |  | 1 |
| 39 | `planning.spatial.scene.Scene` | `obstacles`=[<Sphere>] |  | 1 |
| 45 | `dynamics.catalog.vehicles.racecar.UdeSRacecarDyn` |  | `named_ports`=False; `wheel_angles`=False | 1 |
| 58 | `planning.spatial.collision.mount` | `geometry`=<Sphere>; `on`=<UdeSRacecarDyn> | `frame`='body' | 1 |
| 58 | `planning.spatial.collision.point_probe` |  |  | 1 |
| 65 | `QuadraticCost.from_system` | `sys`=<UdeSRacecarDyn>; `Q`=ndarray[9, 9]:float64; `R`=ndarray[2, 2]=[[0.0005, 0.0], [0.0, 60.0]]; `S`=ndarray[9, 9]:float64; `x_bar`=ndarray[9]=[0.0, 0.0, 0.0, 5.5, 0.0, 0.0, 110.0, 0.0, 15.0]; `u_bar`=ndarray[2]=[15.0, 0.0] |  | 1 |
| 72 | `core.fields.Field.as_cost` | `weight`=400.0; `shaping`=<QuadraticHinge> |  | 1 |
| 72 | `planning.spatial.track.ReferenceTrack.corridor_field` | `body`=<BoundCollisionBody> |  | 1 |
| 73 | `core.shaping.quadratic_hinge` |  |  | 1 |
| 93 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=12; `backend`='jax'; `method`='slsqp'; `options`={'maxiter': 60, 'ftol': 0.3} | `use_hessian`=False | 1 |
| 94 | `planning.problems.PlanningProblem` | `sys`=<UdeSRacecarDyn>; `x0`=ndarray[9]=[2.90085, 0.986992, 1.701249, 0.0, 0.0, 0.0, 0.0, 0.0, 1...; `cost`=<SumCost>; `X`=<BoxSet>; `U`=<BoxInputSet>; `horizon`=1.2 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| 102 | `planning.trajectory_optimization.mpc.predictive.ModelPredictiveController` | `planner`=<TrajectoryOptimizationPlanner>; `delay`=False | `warm_start`=True; `verbose`=False | 1 |
| 104 | `dynamics.catalog.vehicles.racecar.UdeSRacecarDyn` |  | `named_ports`=False; `wheel_angles`=False | 1 |
| 109 | `SampledDiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| 111 | `SampledDiagramSystem.compute_trajectory` | `tf`=8.0; `dt`=0.002 | `backend`='numpy'; `record`='plant'; `show`=False; `verbose`=False | 1 |
| 117 | `core.trajectory.Trajectory.of` | `role`='plant' |  | 1 |
| 118 | `UdeSRacecarDyn.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| 120 | `planning.trajectory_optimization.mpc.viz.mpc_animation_overlays` | `rollout`=<Trajectory>; `mpc`=<ModelPredictiveController>; `loop`=<SampledDiagramSystem>; `scene`=<Scene>; `track`=<ReferenceTrack> | `trail`=True; `scene_color`='tab:red' | 1 |
| 121 | `UdeSRacecarDyn.animate` | `traj`=<Trajectory>; `overlays`=[<TrackCorridorOverlay>, <SceneVisualizer>, <SceneHistory>]; `renderer`='meshcat' | `is_3d`=False; `show`=True | 1 |

Attributes and properties: `car.skin` (set), `car.x0` (set), `model.input_box`, `model.n`, `model.params`, `model.state`.

Operators: `(mpc % 0.1) @ car` (MatMult), `mpc % 0.1` (Mod).

Systems built: `SampledDiagramSystem` (other, library x6), `SampledSystem` (other, library x5), `UdeSRacecarDyn` (plant, script, library x5), `ModelPredictiveController` (other, script, library x1), `PlanCommand` (other, library x1), `PlanMemory` (other, library x1), `PlanSolver` (other, library x1).

Lines run per package: core 2090, dynamics.catalog.vehicles 766, planning 691, core.compile.evaluators 485, planning.trajectory_optimization 434, graphical.animation 363, core.discrete 353, graphical.catalog 333, core.compile 301, graphical.diagrams 288, graphical.animation.renderers 286, graphical 251, planning.trajectory_optimization.mpc 251, optimization 228, optimization.evaluators 213, planning.spatial 186, core.geometry 176, graphical.common 145, core.facades 141, graphical.signals 123, graphical.figure_renderers 90, blocks 86, optimization.optimizers 44, planning.dynamic_programming 25, graphical.phase_plane 24, dynamics.abstraction 17, minilink 13, catalog 4, control 4, dynamics 4.

### `examples/racecar_kinematic_mppi.py`

ok, 68.75 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| 41 | `core.geometry.paths.circuit_waypoints` | `length`=6.0; `width`=4.0; `radius`=1.0 |  | 1 |
| 42 | `core.geometry.paths.from_waypoints` | `waypoints`=ndarray[73, 2]:float64 | `kind`='polyline'; `closed`=False | 1 |
| 42 | `planning.spatial.track.ReferenceTrack` | `path`=<PolylinePath>; `half_width`=0.6 |  | 1 |
| 43 | `core.geometry.shapes.Sphere` | `center`=(0.0, 2.0); `radius`=0.15 |  | 1 |
| 43 | `planning.spatial.scene.Scene` | `obstacles`=[<Sphere>] |  | 1 |
| 49 | `dynamics.catalog.vehicles.racecar.UdeSRacecar` |  |  | 1 |
| 58 | `planning.spatial.collision.mount` | `geometry`=<Sphere>; `on`=<UdeSRacecar> | `frame`='body' | 1 |
| 58 | `planning.spatial.collision.point_probe` |  |  | 1 |
| 61 | `QuadraticCost.from_system` | `sys`=<UdeSRacecar>; `Q`=ndarray[3, 3]=[[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]; `R`=ndarray[2, 2]=[[2.0, 0.0], [0.0, 1.0]]; `u_bar`=ndarray[2]=[3.0, 0.0] |  | 1 |
| 67 | `core.fields.Field.as_cost` | `weight`=20.0; `shaping`=<QuadraticHinge> |  | 1 |
| 67 | `core.shaping.quadratic_hinge` |  |  | 1 |
| 67 | `planning.spatial.track.ReferenceTrack.corridor_field` | `body`=<BoundCollisionBody> |  | 1 |
| 68 | `core.fields.Field.as_cost` | `weight`=40.0; `shaping`=<QuadraticHinge> |  | 1 |
| 68 | `planning.spatial.scene.Scene.clearance_field` | `body`=<BoundCollisionBody> |  | 1 |
| 69 | `core.shaping.quadratic_hinge` | `threshold`=0.2 |  | 1 |
| 82 | `planning.trajectory_optimization.path_integral.MPPIPlanner` | `problem`=<PlanningProblem>; `dt`=0.1; `n_rollouts`=2048; `temperature`=0.05; `noise`=ndarray[2]=[0.09, 0.0225]; `control_cost`=1.0 | `solver`='rk4' | 1 |
| 83 | `planning.problems.PlanningProblem` | `sys`=<UdeSRacecar>; `x0`=ndarray[3]=[2.90085, 0.986992, 1.701249]; `cost`=<SumCost>; `U`=<BoxInputSet>; `horizon`=1.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| 105 | `planning.trajectory_optimization.mpc.predictive.ModelPredictiveController` | `planner`=<MPPIPlanner>; `delay`=False | `warm_start`=True; `verbose`=False | 1 |
| 111 | `dynamics.catalog.vehicles.racecar.UdeSRacecarDyn` | `named_ports`=True | `wheel_angles`=False | 1 |
| 115 | `control.siso.PI` | `Kp`=40.0; `Ki`=40.0; `ports`='reference'; `u_min`=-80.0; `u_max`=80.0 |  | 1 |
| 117 | `core.diagram.DiagramSystem` |  |  | 1 |
| 118 | `DiagramSystem.add_subsystem` | `sys`=<UdeSRacecarDyn>; `sys_id`='car' |  | 1 |
| 119 | `DiagramSystem.add_subsystem` | `sys`=<PI>; `sys_id`='speed_loop' |  | 1 |
| 120 | `DiagramSystem.add_subsystem` | `sys`=<Demux>; `sys_id`='commands' |  | 1 |
| 120 | `blocks.routing.Demux` | `dims`=[1, 1] | `port`='u' | 1 |
| 121 | `DiagramSystem.add_subsystem` | `sys`=<Gain>; `sys_id`='pose' |  | 1 |
| 121 | `blocks.routing.Gain` | `K`=ndarray[3, 9]:float64 |  | 1 |
| 122 | `DiagramSystem.add_input_port` | `id`='u'; `dim`=2; `nominal_value`=ndarray[2]=[3.0, 0.0] |  | 1 |
| 123 | `DiagramSystem.connect` | `source_sys_id`='input'; `source_port_id`='u'; `target_sys_id`='commands'; `target_port_id`='u' |  | 1 |
| 124 | `DiagramSystem.connect` | `source_sys_id`='commands'; `source_port_id`='u[0]'; `target_sys_id`='speed_loop'; `target_port_id`='r' |  | 1 |
| 125 | `DiagramSystem.connect` | `source_sys_id`='car'; `source_port_id`='speed'; `target_sys_id`='speed_loop'; `target_port_id`='y' |  | 1 |
| 126 | `DiagramSystem.connect` | `source_sys_id`='speed_loop'; `source_port_id`='u'; `target_sys_id`='car'; `target_port_id`='P_cmd' |  | 1 |
| 127 | `DiagramSystem.connect` | `source_sys_id`='commands'; `source_port_id`='u[1]'; `target_sys_id`='car'; `target_port_id`='delta_cmd' |  | 1 |
| 128 | `DiagramSystem.connect` | `source_sys_id`='car'; `source_port_id`='y'; `target_sys_id`='pose'; `target_port_id`='u' |  | 1 |
| 129 | `DiagramSystem.connect_new_output_port` | `source_sys_id`='pose'; `source_port_id`='y'; `output_port_id`='y' |  | 1 |
| 137 | `SampledDiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| 139 | `SampledDiagramSystem.compute_trajectory` | `tf`=8.0; `dt`=0.01 | `backend`='numpy'; `record`='plant'; `show`=False; `verbose`=False | 1 |
| 141 | `core.trajectory.Trajectory.of` | `role`='plant' |  | 1 |
| 142 | `DiagramSystem.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| 144 | `planning.trajectory_optimization.mpc.viz.mpc_animation_overlays` | `rollout`=<Trajectory>; `mpc`=<ModelPredictiveController>; `loop`=<SampledDiagramSystem>; `scene`=<Scene>; `track`=<ReferenceTrack>; `samples`=32 | `trail`=True; `scene_color`='tab:red' | 1 |
| 152 | `DiagramSystem.animate` | `traj`=<Trajectory>; `overlays`=[<TrackCorridorOverlay>, <SceneVisualizer>, <SampledFutures>, <Scen...; `renderer`='meshcat' | `is_3d`=False; `show`=True | 1 |

Attributes and properties: `car.skin` (set), `car.x0`, `model.input_box`, `model.inputs`.

Operators: `(mpc % 0.1) @ inner_loop` (MatMult), `mpc % 0.1` (Mod).

Systems built: `Demux` (block, script), `Gain` (block, script), `PI` (other, script), `DiagramSystem` (other, script), `SampledDiagramSystem` (other, library x10), `SampledSystem` (other, library x5), `UdeSRacecar` (plant, script), `UdeSRacecarDyn` (plant, script), `ModelPredictiveController` (other, script, library x1), `PlanCommand` (other, library x1), `PlanMemory` (other, library x1), `PlanSolver` (other, library x1).

Lines run per package: core 2192, planning 833, dynamics.catalog.vehicles 718, core.compile.evaluators 523, graphical.animation 430, planning.trajectory_optimization 364, core.discrete 357, graphical.catalog 333, core.compile 301, graphical.diagrams 291, graphical.animation.renderers 286, planning.trajectory_optimization.mpc 264, graphical 254, planning.spatial 209, core.geometry 192, graphical.signals 158, graphical.common 146, core.facades 141, control 133, blocks 113, graphical.figure_renderers 90, optimization 61, planning.dynamic_programming 25, graphical.phase_plane 24, dynamics.abstraction 17, minilink 13, catalog 4, dynamics 4.

### `examples/robot_arm_impedance.py`

ok, 62.96 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| 39 | `blocks.sources.TrajectorySource` | `t`=[0.0, 1.0, 4.0, 5.0, 8.0, 9.0, 12.0, 13.0, ...]; `values`=ndarray[3, 9]:float64 | `hold`='linear'; `port`='y' | 1 |
| 45 | `dynamics.catalog.manipulators.ur5.UR5Manipulator` |  |  | 1 |
| 46 | `UR5Manipulator.inverse_kinematics` | `p_d`=ndarray[3]=[-0.5, 0.0, 0.5]; `q_guess`=[0.0, -1.0, 1.2, -1.4, 0.0, 0.0] | `method`='auto' | 1 |
| 47 | `UR5Manipulator.q2x` | `q`=ndarray[6]=[-0.387975, -1.185002, 1.0188, 1.420224, 0.236597, 0.0]; `v`=ndarray[6]=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0] |  | 1 |
| 53 | `control.robotic.TaskImpedance` | `plant`=<UR5Manipulator>; `gravity_comp`=True; `Kp`=[100.0, 100.0, 100.0]; `Kd`=[20.0, 20.0, 20.0]; `show_task_force`=True; `task_force_scale`=0.08 | `tracking_ref`=False | 1 |
| 63 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| 69 | `DiagramSystem.compute_trajectory` | `tf`=17.0; `n_samples`=260 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| 70 | `DiagramSystem.plot_trajectory` | `signals`=((<TrajectorySource>, 'y'), (<UR5Manipulator>, 'p')) | `renderer`='matplotlib'; `show`=True | 1 |
| 71 | `DiagramSystem.animate` | `traj`=<Trajectory>; `renderer`='meshcat'; `is_3d`=True | `show`=True | 1 |

Attributes and properties: `arm.x0` (set).

Operators: `target >> controller @ arm` (RShift), `controller @ arm` (MatMult).

Systems built: `TrajectorySource` (block, script), `TaskImpedance` (other, script), `DiagramSystem` (other, library x2), `UR5Manipulator` (plant, script).

Lines run per package: core 1385, core.compile.evaluators 357, dynamics.catalog.manipulators 345, core.compile 288, graphical.animation.renderers 286, graphical.animation 269, graphical.diagrams 220, simulation 187, control 160, graphical 160, graphical.common 146, graphical.signals 145, core.discrete 143, dynamics.abstraction 126, core.facades 96, blocks 90, graphical.figure_renderers 90, graphical.catalog 81, simulation.solvers 63, minilink 13, catalog 4, dynamics 4.

### `examples/game_mode/game_cartpole.py`

ok, 4.75 s under tracing; live loop stopped at 2 s.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| 21 | `dynamics.catalog.pendulum.cartpole.CartPole` |  |  | 1 |
| 34 | `simulation.realtime.simulator.RealtimeSimulator` | `sys`=<CartPole>; `frame_dt`=0.0333333333; `backend`='jax'; `renderer`='pygame'; `input`=<PygameInput> | `sync`='locked'; `is_3d`=False; `plot`=False; `plot_renderer`='matplotlib'; `verbose`=False | 1 |
| 41 | `simulation.realtime.pygame_input.PygameInput` | `key_axes`=[('right', 'left')] | `mode`='hold'; `joystick`=True; `window`='auto' | 1 |
| 43 | `simulation.realtime.simulator.RealtimeSimulator.run` |  |  | 1 |
| 44 | `CartPole.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `sys.inputs`, `sys.params`, `sys.x0` (set).

Systems built: `CartPole` (plant, script).

Lines run per package: core 886, graphical.animation.renderers 392, core.compile.evaluators 379, simulation.realtime 354, graphical.animation 255, core.compile 211, dynamics.catalog.pendulum 199, graphical 160, core.discrete 143, graphical.common 138, graphical.signals 124, graphical.figure_renderers 90, core.facades 79, dynamics.abstraction 61, graphical.catalog 24, minilink 13, simulation 10, catalog 4, dynamics 4.

### `examples/game_mode/game_offroad.py`

ok, 14.7 s under tracing; live loop stopped at 2 s.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| 19 | `dynamics.catalog.vehicles.car_presets_3d.OffRoadCar3D` | `terrain`=<Bumps>; `wheel_angles`=True | `named_ports`=False | 1 |
| 19 | `dynamics.catalog.vehicles.terrain.Bumps` |  |  | 1 |
| 33 | `OffRoadCar3D.game` | `renderer`='meshcat'; `is_3d`=True; `plot`=('loads', 'rollover'); `plot_renderer`='plotly'; `input`=<PygameInput> | `sync`='locked'; `verbose`=False | 1 |
| 38 | `simulation.realtime.pygame_input.PygameInput` | `key_axes`=[('up', 'down'), ('left', 'right')]; `joystick_axes`=[(1, 1.0), (0, -1.0)] | `mode`='hold'; `joystick`=True; `window`='auto' | 1 |

Attributes and properties: `car.params`, `car.scene_bounds` (set).

Systems built: `OffRoadCar3D` (plant, script).

Lines run per package: core 905, dynamics.catalog.vehicles 781, graphical.animation.renderers 523, simulation.realtime 480, core.compile.evaluators 379, graphical 252, graphical.animation 223, core.compile 219, graphical.signals 198, graphical.catalog 183, core.discrete 143, graphical.common 139, graphical.figure_renderers 84, core.facades 81, dynamics.abstraction 17, minilink 13, simulation 10, catalog 4, dynamics 4.

### `examples/game_mode/game_udes_racecar.py`

ok, 8.73 s under tracing; live loop stopped at 2 s.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| 10 | `dynamics.catalog.vehicles.racecar.UdeSRacecarDyn` | `wheel_angles`=True | `named_ports`=False | 1 |
| 17 | `UdeSRacecarDyn.game` | `renderer`='meshcat'; `is_3d`=True; `plot`=('slip', 'grip'); `plot_renderer`='plotly'; `joystick_axes`=[(1, 1.0), (0, -1.0)] | `sync`='locked'; `verbose`=False | 1 |

Attributes and properties: `sys.skin` (set).

Systems built: `UdeSRacecarDyn` (plant, script).

Lines run per package: core 925, dynamics.catalog.vehicles 750, simulation.realtime 479, graphical.animation.renderers 437, core.compile.evaluators 379, graphical.catalog 333, graphical 251, graphical.animation 249, core.compile 219, graphical.signals 198, core.discrete 143, graphical.common 139, graphical.figure_renderers 84, core.facades 82, dynamics.abstraction 17, minilink 13, simulation 10, catalog 4, dynamics 4.

### `examples/game_mode/game_ur5_setpoint.py`

ok, 54.45 s under tracing; live loop stopped at 2 s.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| 23 | `dynamics.catalog.manipulators.ur5.UR5Manipulator` |  |  | 1 |
| 27 | `UR5Manipulator.inverse_kinematics` | `p_d`=ndarray[3]=[-0.5, -0.0, 0.5]; `q_guess`=ndarray[6]=[0.0, -1.0, 1.2, -1.4, 0.0, 0.0] | `method`='auto' | 1 |
| 28 | `UR5Manipulator.q2x` | `q`=ndarray[6]=[-0.387975, -1.185002, 1.0188, 1.420224, 0.236597, 0.0]; `v`=ndarray[6]=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0] |  | 1 |
| 31 | `control.robotic.TaskImpedance` | `plant`=<UR5Manipulator>; `gravity_comp`=True; `Kp`=[200.0, 200.0, 200.0]; `Kd`=[40.0, 40.0, 40.0]; `show_task_force`=True; `task_force_scale`=0.05 | `tracking_ref`=False | 1 |
| 41 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| 48 | `simulation.realtime.simulator.RealtimeSimulator` | `sys`=<DiagramSystem>; `frame_dt`=0.0333333333; `renderer`='meshcat'; `is_3d`=True; `verbose`=True; `input`=<PygameInput> | `sync`='locked'; `plot`=False; `plot_renderer`='matplotlib' | 1 |
| 55 | `simulation.realtime.pygame_input.PygameInput` | `mode`='rate'; `rate`=0.3; `key_axes`=[('up', 'down'), ('right', 'left'), ('w', 's')] | `joystick`=True; `window`='auto' | 1 |
| 61 | `simulation.realtime.simulator.RealtimeSimulator.run` |  |  | 1 |
| 62 | `DiagramSystem.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `arm.x0` (set), `diagram.inputs`.

Operators: `ctl @ arm` (MatMult).

Systems built: `TaskImpedance` (other, script), `DiagramSystem` (other, library x1), `UR5Manipulator` (plant, script).

Lines run per package: core 1330, graphical.animation.renderers 445, core.compile.evaluators 423, simulation.realtime 411, dynamics.catalog.manipulators 345, core.compile 297, graphical.animation 240, graphical.diagrams 221, control 160, graphical 160, graphical.signals 157, core.discrete 143, graphical.common 140, dynamics.abstraction 126, graphical.figure_renderers 90, graphical.catalog 81, core.facades 79, simulation 42, blocks 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/advanced/01_discrete_and_hybrid.ipynb`

ok, 8.28 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell3:8 | `LowPass.__init__` | `state_dim`=1; `input_dim`=1; `output_dim`=1 | `expose_state`=False | 3 |
| cell3:21 | `LowPass.compute_rollout` | `n_steps`=5; `u`=ndarray[1]=[1.0] | `record`='plant'; `backend`='numpy'; `show`=False; `verbose`=False | 1 |
| cell5:2 | `SampledSystem.compute_rollout` | `n_steps`=5; `u`=ndarray[1]=[1.0] | `record`='plant'; `backend`='numpy'; `show`=False; `verbose`=False | 1 |
| cell7:3 | `blocks.filters.LowPassFilter` | `cutoff_hz`=3.0 |  | 1 |
| cell9:3 | `dynamics.catalog.mass_spring_damper.linear.SingleMass` |  |  | 1 |
| cell9:6 | `core.closed_loop.closed_loop` | `controller`=<SampledSystem>; `plant`=<SingleMass>; `reference`=<Step>; `filter`=<SampledSystem> | `disturbance`=False; `noise`=False | 1 |
| cell9:7 | `control.siso.P` | `Kp`=5.0; `ports`='reference' |  | 1 |
| cell9:9 | `blocks.sources.Step` | `final_value`=ndarray[1]=[0.5]; `initial_value`=ndarray[1]=[0.0]; `step_time`=0.5 | `port`='y' | 1 |
| cell9:10 | `blocks.filters.LowPassFilter` | `cutoff_hz`=3.0 |  | 1 |
| cell13:1 | `SampledDiagramSystem.compute_trajectory` | `tf`=3.0; `dt`=0.002 | `backend`='numpy'; `record`='plant'; `show`=False; `verbose`=False | 1 |
| cell13:2 | `SampledDiagramSystem.compute_rollout` | `n_steps`=300 | `record`='plant'; `backend`='numpy'; `show`=False; `verbose`=False | 1 |
| cell14:1 | `SampledDiagramSystem.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell16:4 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell16:5 | `control.siso.PID` | `Kp`=20.0; `Ki`=5.0; `Kd`=4.0 | `ports`='error' | 1 |
| cell16:9 | `analysis.linearization.linearize` | `sys`=<SampledDiagramSystem>; `x_bar`=ndarray[4]=[0.0, 0.0, 0.0, 0.0] | `method`='auto' | 4 |
| cell16:10 | `LinearizedStepSystem.A` |  |  | 1 |
| cell16:10 | `dynamics.abstraction.state_space.ConstantMatrices.A` |  |  | 3 |
| cell18:4 | `analysis.frequency.plot_pzmap` | `sys`=<LinearizedStepSystem> | `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| cell20:2 | `SampledDiagramSystem.plot_bode` | `x_bar`=ndarray[4]=[0.0, 0.0, 0.0, 0.0]; `margins`=False | `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `dense.t`, `dense.x`, `digital_filter.kind`, `digital_filter.sample_period`, `digital_loop.n`, `loop.sample_period`, `loop.state`, `loop_20hz.n`, `on_clock.t`, `on_clock.x`, `plant.params`, `tick_run.t`, `tick_run.x`, `ticks.t`, `ticks.x`.

Operators: `two_stages % 0.01` (Mod), `analog_filter % 0.01` (Mod), `(pid % dt) @ pendulum` (MatMult), `pid % dt` (Mod), `(pid % 0.05) @ pendulum` (MatMult), `pid % 0.05` (Mod).

Systems built: `LowPass` (other, on `StepSystem`, script), `LowPassFilter` (block, script), `Demux` (block, library x5), `Error` (block, library x5), `Step` (block, script), `P` (other, script), `PID` (other, script), `SampledDiagramSystem` (other, library x38), `SampledSystem` (other, library x18), `StepDiagramSystem` (other, library x1), `LinearizedStepSystem` (other, library x4), `SingleMass` (plant, script), `Pendulum` (plant, script).

Classes the script defines on minilink bases: `LowPass` (core.discrete.step_system.StepSystem).

Lines run per package: core 1766, core.compile.evaluators 640, analysis 493, core.discrete 373, core.compile 327, dynamics.abstraction 219, core.facades 169, blocks 167, dynamics.catalog.pendulum 166, control 159, graphical 132, graphical.common 131, graphical.signals 114, graphical.figure_renderers 109, graphical.animation 82, dynamics.catalog.mass_spring_damper 73, graphical.control 43, graphical.catalog 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/advanced/02_optimal_control.ipynb`

ok, 71.88 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell3:5 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell3:10 | `QuadraticCost.from_system` | `sys`=<Pendulum>; `x_bar`=ndarray[2]=[3.141593, 0.0]; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[0.1]] |  | 1 |
| cell3:11 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=ndarray[2]=[0.0, 0.0]; `cost`=<QuadraticCost>; `X`=<BoxSet>; `U`=<BoxInputSet>; `Xf`=<BallSet>; `horizon`=5.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell3:17 | `core.sets.BallSet` | `center`=ndarray[2]=[3.141593, 0.0]; `radius`=0.3 |  | 1 |
| cell5:3 | `planning.dynamic_programming.lqr.LQRPlanner` | `problem`=<PlanningProblem> | `method`='auto' | 1 |
| cell5:3 | `planning.dynamic_programming.lqr.LQRPlanner.solve` |  | `verbose`=False | 1 |
| cell7:5 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner` | `problem`=<PlanningProblem>; `x_grid`=(101, 101); `u_grid`=(21); `dt`=0.05; `tol`=0.1; `max_iterations`=2000; `out_of_bound_cost`=500.0 | `solver`='euler'; `method`='table'; `backend`='numpy'; `interpolation`='linear'; `clean_infeasible`=True | 1 |
| cell7:6 | `planning.problems.PlanningProblem.replace` | `changes`={'horizon': None} |  | 1 |
| cell7:14 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve` |  | `verbose`=False; `record_history`=False | 1 |
| cell9:3 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=25; `transcription`='direct_collocation' | `method`='slsqp'; `backend`='numpy'; `use_hessian`=False | 1 |
| cell9:6 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.solve` |  | `verbose`=False; `live_plot`=False; `record_history`=False | 1 |
| cell11:4 | `planning.search.extenders.KinodynamicExtender` | `controls`=[ndarray[1]=[-5.0], ndarray[1]=[-2.0], ndarray[1]=[0.0], ndarray[1]...; `horizon`=0.3; `n_steps`=6 |  | 1 |
| cell11:5 | `planning.search.rrt.RRTPlanner` | `problem`=<PlanningProblem>; `extender`=<KinodynamicExtender>; `seed`=0; `max_iterations`=20000 | `return_best_effort`=True; `nearest_method`='brute_force' | 1 |
| cell11:8 | `planning.search.rrt.RRTPlanner.solve` |  | `verbose`=False | 1 |
| cell13:1 | `planning.problems.PlanningProblem.compare` | `dt`=0.01; `entries`={'LQR': <PlanningSolution>, 'VI': <PlanningSolution>, 'TrajOpt': <P... | `solver`='rk4'; `backend`='auto' | 1 |
| cell15:1 | `planning.comparison.Comparison.plot_nominal_trajectory` |  | `title`='nominal trajectory'; `renderer`='matplotlib'; `show`=True | 1 |
| cell15:2 | `planning.comparison.Comparison.plot_simulated_trajectory` |  | `title`='simulation'; `renderer`='matplotlib'; `show`=True | 1 |
| cell17:1 | `planning.problems.PlanningProblem.compare` | `dt`=0.01; `entries`={'VI': <PlanningSolution>, 'LQR': <PlanningSolution>} | `solver`='rk4'; `backend`='auto' | 1 |
| cell17:2 | `planning.comparison.Comparison.plot_control_law` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell19:1 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | `jmax`=100.0 | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell21:1 | `planning.search.rrt.RRTPlanner.plot_tree` | `x_axis`=0; `y_axis`=1 | `path_style`='dense'; `renderer`='matplotlib'; `show`=True | 1 |
| cell23:1 | `planning.search.rrt.RRTPlanner.animate_search` | `x_axis`=0; `y_axis`=1 | `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `pendulum.input_box`, `pendulum.state`, `vi.record`.

Systems built: `TrajectorySource` (block, library x2), `TimeVaryingFeedback` (other, library x1), `DiagramSystem` (other, library x6), `LinearizedSystem` (other, library x1), `Pendulum` (plant, script), `LookupPolicy` (other, library x1).

Lines run per package: core 1908, planning 1391, planning.dynamic_programming 620, core.compile.evaluators 591, planning.trajectory_optimization 373, planning.search 371, core.compile 310, analysis 280, graphical 272, optimization 221, dynamics.abstraction 171, optimization.evaluators 154, dynamics.catalog.pendulum 153, graphical.common 146, core.discrete 143, graphical.figure_renderers 119, graphical.signals 119, control 116, graphical.animation 95, blocks 92, core.facades 75, simulation 72, optimization.optimizers 45, simulation.solvers 40, graphical.phase_plane 37, graphical.control 26, graphical.catalog 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/advanced/03_mpc_and_mppi.ipynb`

ok, 224.94 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell3:5 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell3:8 | `QuadraticCost.from_system` | `sys`=<Pendulum>; `x_bar`=ndarray[2]=[3.141593, 0.0]; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[0.1]] |  | 1 |
| cell3:9 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=ndarray[2]=[0.0, 0.0]; `cost`=<QuadraticCost>; `U`=<BoxInputSet>; `Xf`=<BallSet>; `horizon`=6.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell3:14 | `core.sets.BallSet` | `center`=ndarray[2]=[3.141593, 0.0]; `radius`=0.3 |  | 1 |
| cell3:18 | `QuadraticCost.from_system` | `sys`=<Pendulum>; `x_bar`=ndarray[2]=[3.141593, 0.0]; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[0.1]]; `S`=ndarray[2, 2]=[[10.0, 0.0], [0.0, 10.0]] |  | 1 |
| cell3:21 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=ndarray[2]=[0.0, 0.0]; `cost`=<QuadraticCost>; `U`=<BoxInputSet>; `horizon`=3.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell5:4 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=30; `transcription`='direct_collocation'; `backend`='jax'; `method`='slsqp'; `options`={'maxiter': 100} | `use_hessian`=False | 1 |
| cell5:12 | `planning.trajectory_optimization.mpc.predictive.ModelPredictiveController` | `planner`=<TrajectoryOptimizationPlanner>; `delay`=True | `warm_start`=True; `verbose`=False | 1 |
| cell5:16 | `SampledDiagramSystem.compute_trajectory` | `tf`=6.0 | `backend`='numpy'; `record`='plant'; `show`=False; `verbose`=False | 1 |
| cell7:1 | `Pendulum.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell7:1 | `core.trajectory.Trajectory.of` | `role`='plant' |  | 1 |
| cell9:3 | `SampledDiagramSystem.animate` | `traj`=<Trajectory>; `overlays`=[<SceneHistory>] | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell9:3 | `planning.trajectory_optimization.mpc.viz.mpc_animation_overlays` | `rollout`=<Trajectory>; `mpc`=<ModelPredictiveController>; `loop`=<SampledDiagramSystem> | `trail`=True; `scene_color`='tab:red' | 1 |
| cell11:1 | `planning.problems.PlanningProblem.evaluate` | `controller`=<ModelPredictiveController> | `trajectories`=False; `solver`='rk4'; `backend`='auto' | 1 |
| cell13:3 | `planning.trajectory_optimization.mpc.predictive.ModelPredictiveController` | `planner`=<TrajectoryOptimizationPlanner>; `delay`=True; `inputs`={'x0': 'y', 'cost.x_bar': 'r'} | `warm_start`=True; `verbose`=False | 1 |
| cell13:8 | `blocks.sources.Step` | `final_value`=ndarray[2]=[3.141593, 0.0]; `initial_value`=ndarray[2]=[0.0, 0.0]; `step_time`=1.0 | `port`='y' | 1 |
| cell13:9 | `core.closed_loop.closed_loop` | `controller`=<ModelPredictiveController>; `plant`=<Pendulum>; `reference`=<Step> | `disturbance`=False; `noise`=False | 1 |
| cell13:10 | `SampledDiagramSystem.compute_trajectory` | `tf`=6.0 | `backend`='numpy'; `record`='plant'; `show`=False; `verbose`=False | 1 |
| cell13:11 | `Pendulum.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell13:11 | `core.trajectory.Trajectory.of` | `role`='plant' |  | 1 |
| cell17:3 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=ndarray[2]=[0.0, 0.0]; `cost`=<script SwingUpCost>; `U`=<BoxInputSet>; `horizon`=2.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell17:6 | `planning.trajectory_optimization.path_integral.MPPIPlanner` | `problem`=<PlanningProblem>; `dt`=0.05; `n_rollouts`=512; `temperature`=0.1; `noise`=9.0 | `solver`='rk4' | 1 |
| cell17:7 | `planning.trajectory_optimization.mpc.predictive.ModelPredictiveController` | `planner`=<MPPIPlanner> | `delay`=False; `warm_start`=True; `verbose`=False | 1 |
| cell17:10 | `SampledDiagramSystem.compute_trajectory` | `tf`=6.0; `dt`=0.05 | `backend`='numpy'; `record`='plant'; `show`=False; `verbose`=False | 1 |
| cell17:11 | `Pendulum.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell17:11 | `core.trajectory.Trajectory.of` | `role`='plant' |  | 1 |
| cell19:3 | `planning.trajectory_optimization.mpc.viz.plot_sampled_futures` | `rollout`=<Trajectory>; `mpc`=<ModelPredictiveController>; `loop`=<SampledDiagramSystem>; `ticks`=(0, 20, 40); `x_axis`='t'; `y_axis`=0 | `renderer`='matplotlib'; `show`=True | 1 |
| cell21:1 | `planning.problems.PlanningProblem.evaluate` | `controller`=<ModelPredictiveController> | `trajectories`=False; `solver`='rk4'; `backend`='auto' | 1 |
| cell23:1 | `QuadraticCost.from_system` | `sys`=<Pendulum>; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 0.1]]; `R`=ndarray[1, 1]=[[0.01]] |  | 1 |
| cell23:4 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=ndarray[2]=[1.0, 0.0]; `cost`=<QuadraticCost>; `U`=<BoxInputSet>; `horizon`=3.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell23:8 | `QuadraticCost.from_system` | `sys`=<Pendulum>; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[1.0]] |  | 1 |
| cell23:9 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=10; `transcription`='single_shooting'; `backend`='jax'; `method`='adam'; `n_iterations`=30; `method_numbers`={'learning_rate': 0.05} | `use_hessian`=False | 1 |
| cell23:10 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=ndarray[2]=[1.0, 0.0]; `cost`=<QuadraticCost>; `U`=<BoxInputSet>; `horizon`=1.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell23:24 | `planning.trajectory_optimization.mpc.predictive.ModelPredictiveController` | `planner`=<TrajectoryOptimizationPlanner>; `delay`=True | `warm_start`=True; `verbose`=False | 1 |
| cell23:26 | `planning.problems.PlanningProblem.compile` | `controller`=<ModelPredictiveController>; `substeps`=1; `backend`='jax' | `solver`='rk4' | 1 |
| cell23:28 | `planning.evaluator.ProblemEvaluator.evaluate` | `params`={'controller': {'solve': {'x0': ndarray[2]=[1.0, 0.0], 't0': ndarra... | `trajectories`=False | 1 |
| cell25:4 | `planning.evaluator.ProblemEvaluator.program` | `wrt`=['controller.solve.cost.Q', 'controller.solve.cost.R']; `params`={'controller': {'solve': {'x0': ndarray[2]=[1.0, 0.0], 't0': ndarra... |  | 1 |
| cell25:5 | `optimization.optimizer.Optimizer` | `program`=<MathematicalProgram>; `method`='auto' | `use_hessian`=False | 1 |
| cell25:5 | `optimization.optimizer.Optimizer.solve` |  | `verbose`=False | 1 |
| cell25:6 | `planning.evaluator.ProblemEvaluator.program.<locals>.unpack` | `z`=ndarray[5]=[1.290728, 0.163663, 0.163663, 1.466097, 0.056239] |  | 1 |
| cell25:7 | `planning.evaluator.ProblemEvaluator.evaluate` | `params`={'controller': {'solve': {'x0': ndarray[2]=[1.0, 0.0], 't0': ndarra... | `trajectories`=False | 1 |
| cell26:1 | `Pendulum.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell26:1 | `core.trajectory.Trajectory.of` | `role`='plant' |  | 1 |
| cell26:1 | `planning.evaluator.ProblemEvaluator.trajectory` | `params`={'controller': {'solve': {'x0': ndarray[2]=[1.0, 0.0], 't0': ndarra... |  | 1 |
| cell28:3 | `dynamics.catalog.vehicles.dynamic_bicycle.BicycleDynRate` |  | `named_ports`=False | 1 |
| cell28:10 | `QuadraticCost.from_system` | `sys`=<BicycleDynRate>; `Q`=ndarray[8, 8]:float64; `R`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 25.0]]; `S`=ndarray[8, 8]:float64; `x_bar`=ndarray[8]=[0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 13.333333, 0.0] |  | 1 |
| cell28:17 | `planning.problems.PlanningProblem` | `sys`=<BicycleDynRate>; `x0`=ndarray[8]=[0.0, 3.0, 0.0, 3.2, 0.0, 0.0, 10.666667, 0.0]; `cost`=<QuadraticCost>; `horizon`=2.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell28:18 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=5; `transcription`='direct_collocation'; `backend`='jax'; `method`='slsqp'; `options`={'maxiter': 10, 'ftol': 1.0} | `use_hessian`=False | 1 |
| cell28:27 | `planning.trajectory_optimization.mpc.predictive.ModelPredictiveController` | `planner`=<TrajectoryOptimizationPlanner> | `delay`=False; `warm_start`=True; `verbose`=False | 1 |
| cell28:28 | `SampledDiagramSystem.compute_trajectory` | `tf`=5.0; `dt`=0.01 | `backend`='numpy'; `record`='plant'; `show`=False; `verbose`=False | 1 |
| cell28:29 | `BicycleDynRate.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell28:29 | `core.trajectory.Trajectory.of` | `role`='plant' |  | 1 |
| cell28:30 | `core.trajectory.Trajectory.of` | `role`='plant' |  | 1 |
| cell29:1 | `BicycleDynRate.animate` | `traj`=<Trajectory> | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell29:1 | `core.trajectory.Trajectory.of` | `role`='plant' |  | 1 |

Attributes and properties: `J.params`, `best.z`, `car.params`, `car.x0`, `car.x0` (set), `pendulum.input_box`, `pendulum.x0` (set).

Operators: `(mpc % 0.1) @ pendulum` (MatMult), `mpc % 0.1` (Mod), `mpc % 0.1` (Mod), `tracking_mpc % 0.1` (Mod), `(mppi_controller % 0.05) @ pendulum` (MatMult), `mppi_controller % 0.05` (Mod), `mppi_controller % 0.05` (Mod), `native_mpc % 0.1` (Mod), `(ModelPredictiveController(lane_planner) % 0.05) @ car` (MatMult).

Systems built: `Step` (block, script), `UnitDelay` (block, library x3), `SampledDiagramSystem` (other, library x34), `SampledSystem` (other, library x35), `Pendulum` (plant, script, library x22), `BicycleDynRate` (plant, script, library x4), `ModelPredictiveController` (other, script, library x7), `PlanCommand` (other, library x5), `PlanMemory` (other, library x5), `PlanSolver` (other, library x5).

Classes the script defines on minilink bases: `SwingUpCost` (core.costs.CostFunction).

Lines run per package: core 2130, planning 1341, planning.trajectory_optimization 807, dynamics.catalog.vehicles 656, core.compile.evaluators 598, graphical.animation 415, core.discrete 381, core.compile 322, planning.trajectory_optimization.mpc 303, graphical.animation.renderers 286, optimization 279, optimization.evaluators 235, dynamics.catalog.pendulum 177, optimization.optimizers 164, graphical 161, graphical.common 144, core.facades 140, graphical.signals 124, blocks 107, graphical.figure_renderers 102, planning.spatial 100, core.geometry 87, simulation 72, dynamics.abstraction 66, graphical.catalog 55, simulation.solvers 40, planning.dynamic_programming 25, graphical.phase_plane 24, minilink 13, catalog 4, control 4, dynamics 4.

### `tutorials/advanced/04_reinforcement_learning.ipynb`

ok, 72.58 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell3:6 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell5:3 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `cost`=<script SwingUpCost>; `horizon`=inf; `x0`=<Uniform>; `U`=<BoxInputSet> | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell5:7 | `core.distributions.Uniform` | `lower`=[-3.1415926536, -1.0]; `upper`=[3.1415926536, 1.0] |  | 1 |
| cell5:10 | `planning.problems.PlanningProblem.sample_x0` | `key`=0; `n`=3 |  | 1 |
| cell7:11 | `learning.reinforcement_learning.planner.ReinforcementLearningPlanner` | `problem`=<PlanningProblem>; `dt`=0.05; `features`=<function features (script)>; `hidden`=(32, 32); `method`='ppo'; `n_rollouts`=64; `n_steps_per_update`=32; `gamma`=0.97; `method_numbers`={'batch_size': 256, 'learning_rate': 0.003} | `activation`='tanh'; `normalize`=True; `solver`='rk4'; `reward`='running' | 1 |
| cell7:23 | `learning.reinforcement_learning.planner.ReinforcementLearningPlanner.solve` | `n_timesteps`=120000 | `verbose`=False | 1 |
| cell8:1 | `learning.reinforcement_learning.planner.ReinforcementLearningPlanner.plot_learning_curve` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell10:5 | `DiagramSystem.compute_trajectory` | `tf`=10.0; `dt`=0.01 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell10:6 | `DiagramSystem.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell12:1 | `NeuralPolicy.plot_control_law` | `x_axis`=0; `y_axis`=1; `u_axis`=0 | `is_3d`=False; `cmap`='bwr'; `renderer`='matplotlib'; `show`=True | 1 |
| cell14:4 | `control.state.StateFeedback` | `K`=[[30.0, 8.0]]; `x_bar`=ndarray[2]=[3.141593, 0.0] |  | 1 |
| cell14:8 | `PlanningProblem.evaluate` | `controller`=<StateFeedback> (*args/**kwargs at call site) | `trajectories`=False; `solver`='rk4'; `backend`='auto' | 1 |
| cell14:9 | `PlanningProblem.evaluate` | `controller`=<NeuralPolicy> (*args/**kwargs at call site) | `trajectories`=False; `solver`='rk4'; `backend`='auto' | 1 |
| cell16:1 | `planning.environment.RolloutEnvironment.describe` |  |  | 1 |
| cell18:1 | `DiagramSystem.linearize` | `x_bar`=ndarray[2]=[3.141593, 0.0] | `method`='auto' | 1 |
| cell18:2 | `LinearizedSystem.A` |  |  | 1 |
| cell20:6 | `NormalizedDrone.__init__` |  |  | 1 |
| cell20:32 | `NormalizedDrone.f` | `x`=BatchTracer[6]:float64; `u`=BatchTracer[2]:float64; `t`=BatchTracer[]:float64; `params`={'mass': 1.0, 'inertia': 0.1, 'thruster_offset': 0.5, 'gravity': 9.... |  | 453 |
| cell20:39 | `NormalizedDrone.get_dynamic_geometry` | `x`=ndarray[6]=[-1.0, -2.0, 1.0, 0.0, 0.0, 0.0]; `u`=ndarray[2]=[6.867, 2.943]; `t`=0.0; `params`={'mass': 1.0, 'inertia': 0.1, 'thruster_offset': 0.5, 'gravity': 9.... |  | 335 |
| cell20:56 | `planning.problems.PlanningProblem` | `sys`=<script NormalizedDrone>; `cost`=<script HoverCost>; `horizon`=inf; `x0`=<Gaussian>; `U`=<BoxInputSet> | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell20:60 | `core.distributions.Gaussian` | `mean`=ndarray[6]=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]; `std`=[5.0, 5.0, 1.0, 1.0, 1.0, 0.2] |  | 1 |
| cell22:1 | `learning.reinforcement_learning.planner.ReinforcementLearningPlanner` | `problem`=<PlanningProblem>; `dt`=0.05; `normalize`=False; `n_rollouts`=1; `n_steps_per_update`=2048; `gamma`=0.99; `method_numbers`={'batch_size': 64} | `activation`='tanh'; `method`='ppo'; `solver`='rk4'; `reward`='running' | 1 |
| cell22:10 | `learning.reinforcement_learning.planner.ReinforcementLearningPlanner.solve` | `n_timesteps`=150000 | `verbose`=False | 1 |
| cell22:12 | `PlanningProblem.evaluate` | `controller`=<NeuralPolicy> (*args/**kwargs at call site) | `trajectories`=False; `solver`='rk4'; `backend`='auto' | 1 |
| cell23:3 | `DiagramSystem.compute_trajectory` | `tf`=10.0; `dt`=0.01 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell23:4 | `DiagramSystem.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell24:1 | `DiagramSystem.animate` | `traj`=<Trajectory> | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `drone.input_box`, `drone.x0` (set), `flight_traj.x`, `pilot.controller`, `planner.controller`, `planner.env`, `plant.input_box`, `plant.inputs`, `plant.state`, `plant.x0` (set), `solution.record`.

Operators: `controller @ plant` (MatMult).

Systems built: `NormalizedDrone` (plant, on `Drone2D`, script), `MLP` (block, library x6), `NeuralPolicy` (other, library x4), `StateFeedback` (other, script), `DiagramSystem` (other, library x5), `LinearizedSystem` (other, library x1), `Pendulum` (plant, script).

Classes the script defines on minilink bases: `SwingUpCost` (core.costs.CostFunction), `NormalizedDrone` (dynamics.catalog.aerial.drone.Drone2D), `HoverCost` (core.costs.CostFunction).

Lines run per package: core 1963, planning 1175, core.compile.evaluators 582, learning.reinforcement_learning 468, core.compile 298, graphical.animation.renderers 286, graphical 284, graphical.animation 281, simulation 196, analysis 193, dynamics.abstraction 189, planning.dynamic_programming 180, dynamics.catalog.pendulum 166, dynamics.catalog.aerial 157, graphical.signals 157, learning.reinforcement_learning.algorithms 157, graphical.common 144, core.discrete 143, control 140, blocks 113, graphical.figure_renderers 101, core.facades 98, optimization.optimizers 88, simulation.solvers 63, optimization 61, optimization.evaluators 42, graphical.catalog 37, graphical.phase_plane 37, graphical.control 26, minilink 13, catalog 4, dynamics 4, learning 4.

### `tutorials/advanced/05_differentiable.ipynb`

ok, 66.83 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell3:7 | `dynamics.catalog.pendulum.pendulum.InvertedPendulum` |  |  | 1 |
| cell3:8 | `control.siso.PD` | `Kp`=12.0; `Kd`=2.0; `tau`=0.05 | `ports`='error' | 1 |
| cell3:9 | `DiagramSystem.compile` | `backend`='jax' | `verbose`=False; `flatten`=False | 1 |
| cell3:17 | `CompiledCall.__call__` | `args`=(ArrayImpl[3]:float64, None, 0.0, 0.01, {'controller': {'Kp': Linea...; `kwargs`={'n_steps': 400} |  | 2 |
| cell7:3 | `QuadraticCost.from_system` | `sys`=<InvertedPendulum>; `Q`=ndarray[2, 2]=[[10.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[0.1]] |  | 1 |
| cell7:4 | `planning.problems.PlanningProblem` | `sys`=<InvertedPendulum>; `cost`=<QuadraticCost>; `x0`=ndarray[2]=[0.4, 0.0]; `horizon`=4.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell7:5 | `control.siso.PD` | `Kp`=20.0; `Kd`=4.0 | `ports`='error' | 1 |
| cell7:5 | `planning.problems.PlanningProblem.compile` | `controller`=<SampledSystem> | `solver`='rk4'; `backend`='auto' | 1 |
| cell7:6 | `planning.evaluator.ProblemEvaluator.evaluate` |  | `trajectories`=False | 1 |
| cell7:9 | `planning.evaluator.ProblemEvaluator.program` | `wrt`=['plant.l', 'controller.Kp', 'controller.Kd']; `bounds`={'plant.l': (0.5, 1.5)} |  | 1 |
| cell7:10 | `optimization.optimizer.Optimizer` | `program`=<MathematicalProgram>; `method`='auto' | `use_hessian`=False | 1 |
| cell7:10 | `optimization.optimizer.Optimizer.solve` |  | `verbose`=False | 1 |
| cell9:1 | `optimization.optimizer.Optimizer` | `program`=<MathematicalProgram>; `method`='auto' | `use_hessian`=False | 1 |
| cell9:2 | `planning.evaluator.ProblemEvaluator.program` | `wrt`=['controller.Kp', 'controller.Kd'] |  | 1 |
| cell9:3 | `optimization.optimizer.Optimizer.solve` |  | `verbose`=False | 1 |
| cell11:7 | `DiagramSystem.rollout_batch` | `x0`=ArrayImpl[7, 3]:float64; `n_steps`=400; `dt`=0.01; `params`={'controller': {'Kp': ArrayImpl[1]:float64, 'Kd': ArrayImpl[1]:floa... | `solver`='rk4'; `backend`='auto' | 1 |
| cell13:5 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell13:7 | `MLP.rename_ports` | `names`={'u': 'x'} |  | 1 |
| cell13:7 | `blocks.neural.MLP` | `input_dim`=2; `output_dim`=1; `hidden`=(4); `output_gain`=0.1 | `activation`='tanh' | 1 |
| cell13:8 | `core.closed_loop.closed_loop` | `controller`=<MLP>; `plant`=<Pendulum>; `reference`=False; `disturbance`=True | `noise`=False | 1 |
| cell13:12 | `QuadraticCost.from_system` | `sys`=<DiagramSystem>; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 0.1]]; `R`=ndarray[1, 1]=[[0.01]] |  | 1 |
| cell13:13 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=5; `transcription`='single_shooting'; `backend`='jax'; `method`='adam'; `n_iterations`=5 | `use_hessian`=False | 1 |
| cell13:14 | `planning.problems.PlanningProblem` | `sys`=<DiagramSystem>; `cost`=<QuadraticCost>; `x0`=ndarray[2]=[1.0, 0.0]; `horizon`=0.5; `U`=<BoxInputSet> | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell13:23 | `planning.trajectory_optimization.mpc.predictive.ModelPredictiveController` | `planner`=<TrajectoryOptimizationPlanner>; `inputs`={'x0': 'y', 'cost.x_bar': 'r'} | `delay`=False; `warm_start`=True; `verbose`=False | 1 |
| cell15:1 | `planning.problems.PlanningProblem` | `sys`=<DiagramSystem>; `cost`=<QuadraticCost>; `x0`=ndarray[2]=[1.0, 0.0]; `horizon`=2.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell15:2 | `planning.problems.PlanningProblem.compile` | `controller`=<ModelPredictiveController>; `backend`='jax' | `solver`='rk4' | 1 |
| cell15:7 | `optimization.optimizer.Optimizer` | `program`=<MathematicalProgram>; `method`='adam'; `n_iterations`=20 | `use_hessian`=False | 1 |
| cell15:8 | `planning.evaluator.ProblemEvaluator.program` | `wrt`=['plant.plant.m', 'plant.controller.b1', 'controller.solve.cost.R']; `bounds`={'controller.solve.cost.R': (0.001, None)}; `params`={'controller': {'solve': {'x0': ndarray[2]=[1.0, 0.0], 't0': ndarra... |  | 1 |
| cell15:11 | `optimization.optimizer.Optimizer.solve` |  | `verbose`=False | 1 |
| cell17:4 | `analysis.frequency.plot_bode` | `sys`=<SampledDiagramSystem>; `of`=('y', 0); `wrt`=('r', 0); `method`='jax'; `margins`=False | `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `J.loop`, `J.params`, `codesign.J`, `gains_only.J`, `inner.input_box`, `inner.inputs`, `loop.params`, `pendulum.x0`, `pendulum.x0` (set).

Operators: `PD(Kp=12.0, Kd=2.0, tau=0.05) @ plant` (MatMult), `rollout_cost(shifted) - J` (Sub), `mpc % 0.1` (Mod).

Systems built: `MLP` (block, script, library x6), `Demux` (block, library x2), `Error` (block, library x2), `Sum` (block, library x7), `PD` (other, script), `DiagramSystem` (other, library x8), `SampledDiagramSystem` (other, library x13), `SampledSystem` (other, library x6), `InvertedPendulum` (plant, script), `Pendulum` (plant, script, library x6), `ModelPredictiveController` (other, script, library x1), `PlanCommand` (other, library x1), `PlanMemory` (other, library x1), `PlanSolver` (other, library x1).

Lines run per package: core 2119, planning 1078, core.compile.evaluators 658, planning.trajectory_optimization 429, core.compile 375, core.discrete 331, optimization 293, analysis 274, optimization.evaluators 210, planning.trajectory_optimization.mpc 188, dynamics.catalog.pendulum 169, blocks 164, optimization.optimizers 156, dynamics.abstraction 134, graphical 133, control 124, graphical.common 119, graphical.animation 105, graphical.figure_renderers 94, core.facades 86, simulation 72, simulation.solvers 40, graphical.control 34, planning.dynamic_programming 25, graphical.catalog 24, graphical.phase_plane 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/basics/01_minilink.ipynb`

ok, 5.0 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell3:8 | `MassSpringDamper.__init__` | `state_dim`=2; `input_dim`=1; `output_dim`=1 | `expose_state`=False | 1 |
| cell5:2 | `MassSpringDamper.compute_trajectory` | `tf`=10.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell5:3 | `MassSpringDamper.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell7:2 | `MassSpringDamper.compute_trajectory` | `tf`=10.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell7:3 | `MassSpringDamper.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell9:3 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell10:3 | `Pendulum.compute_trajectory` | `tf`=10.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell10:4 | `Pendulum.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell11:1 | `Pendulum.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell13:3 | `control.impedance.Impedance` | `Kp`=50.0; `Kd`=10.0 | `tracking_ref`=False | 1 |
| cell15:3 | `blocks.sources.Step` | `final_value`=[1.0]; `step_time`=2.0 | `port`='y' | 1 |
| cell15:4 | `core.closed_loop.closed_loop` | `controller`=<Impedance>; `plant`=<Pendulum>; `reference`=<Step> | `disturbance`=False; `noise`=False | 1 |
| cell15:5 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| cell17:1 | `DiagramSystem.compute_trajectory` | `tf`=10.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell17:2 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell18:1 | `DiagramSystem.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell20:3 | `control.siso.PID` | `Kp`=20.0; `Ki`=10.0; `Kd`=4.0 | `ports`='error' | 1 |
| cell20:4 | `blocks.sources.Step` | `final_value`=[0.5]; `step_time`=1.0 | `port`='y' | 1 |
| cell20:4 | `core.closed_loop.closed_loop` | `controller`=<PID>; `plant`=<script MassSpringDamper>; `reference`=<Step> | `disturbance`=False; `noise`=False | 1 |
| cell20:5 | `DiagramSystem.compute_trajectory` | `tf`=10.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell20:6 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell22:1 | `Pendulum.plot_trajectory` | `signals`=('x'); `renderer`='plotly' | `show`=True | 1 |
| cell24:1 | `Pendulum.plot_phase_plane` |  | `streamplot`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell26:1 | `Pendulum.plot_phase_plane` | `streamplot`=True | `renderer`='matplotlib'; `show`=True | 1 |
| cell28:2 | `Pendulum.animate` | `renderer`='plotly' | `is_3d`=False; `show`=True | 1 |
| cell30:1 | `Pendulum.animate` | `renderer`='meshcat' | `is_3d`=False; `show`=True | 1 |

Attributes and properties: `msd.params`, `pendulum.camera_scale` (set), `pendulum.params`, `pendulum.x0` (set).

Operators: `controller @ pendulum` (MatMult).

Systems built: `MassSpringDamper` (other, on `DynamicSystem`, script), `Error` (block, library x1), `Step` (block, script), `Impedance` (other, script), `PID` (other, script), `DiagramSystem` (other, library x3), `Pendulum` (plant, script).

Classes the script defines on minilink bases: `MassSpringDamper` (core.system.DynamicSystem).

Lines run per package: core 1351, core.compile.evaluators 371, graphical.animation 308, core.compile 299, graphical.animation.renderers 299, graphical.diagrams 220, control 208, graphical.figure_renderers 197, simulation 185, dynamics.catalog.pendulum 177, graphical.signals 170, graphical 160, graphical.common 151, core.discrete 143, core.facades 105, blocks 102, graphical.phase_plane 102, dynamics.abstraction 66, simulation.solvers 63, graphical.catalog 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/basics/02_analyze_and_control.ipynb`

ok, 20.52 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell3:5 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell3:7 | `Pendulum.linearize` | `x_bar`=ndarray[2]=[3.141593, 0.0] | `method`='auto' | 1 |
| cell5:1 | `LinearizedSystem.A` |  |  | 1 |
| cell5:2 | `LinearizedSystem.A` |  |  | 1 |
| cell5:2 | `Pendulum.linearize` | `x_bar`=ndarray[2]=[0.0, 0.0] | `method`='auto' | 1 |
| cell7:1 | `LinearizedSystem.plot_pzmap` |  | `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| cell9:1 | `Pendulum.animate_modal` |  | `mode`='all'; `method`='auto'; `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell11:5 | `control.design.lqr` | `sys`=<Pendulum>; `Q`=ndarray[2, 2]=[[10.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[1.0]]; `x_bar`=ndarray[2]=[3.141593, 0.0] | `method`='auto' | 1 |
| cell12:3 | `DiagramSystem.compute_trajectory` | `tf`=5.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell12:4 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell13:1 | `DiagramSystem.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell15:3 | `analysis.lyapunov.region_of_attraction` | `sys`=<DiagramSystem>; `x_bar`=ndarray[2]=[3.141593, 0.0] | `method`='lyapunov' | 1 |
| cell15:4 | `analysis.lyapunov.plot_region_of_attraction` | `sys`=<DiagramSystem>; `regions`=<EllipsoidSet> | `basin`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell17:3 | `dynamics.catalog.pendulum.cartpole.CartPole` |  |  | 1 |
| cell17:6 | `control.design.lqr` | `sys`=<CartPole>; `Q`=ndarray[4, 4]:float64; `R`=ndarray[1, 1]=[[1.0]]; `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`='auto' | 1 |
| cell17:8 | `DiagramSystem.compute_trajectory` | `tf`=8.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell17:9 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell18:1 | `DiagramSystem.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell20:5 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell20:7 | `blocks.sources.Step` | `final_value`=[0.5]; `step_time`=1.0 | `port`='y' | 1 |
| cell20:10 | `control.siso.P` | `Kp`=20.0 | `ports`='error' | 1 |
| cell20:11 | `control.siso.PI` | `Kp`=20.0; `Ki`=10.0 | `ports`='error' | 1 |
| cell20:12 | `control.siso.PD` | `Kp`=20.0; `Kd`=2.0; `tau`=0.05 | `ports`='error' | 1 |
| cell20:13 | `control.siso.PID` | `Kp`=20.0; `Ki`=10.0; `Kd`=2.0; `tau`=0.05 | `ports`='error' | 1 |
| cell20:14 | `control.impedance.Impedance` | `Kp`=20.0; `Kd`=2.0 | `tracking_ref`=False | 1 |
| cell20:18 | `core.closed_loop.closed_loop` | `controller`=<P>; `plant`=<Pendulum>; `reference`=<Step> | `disturbance`=False; `noise`=False | 5 |
| cell20:19 | `DiagramSystem.compute_trajectory` | `tf`=10.0; `verbose`=False | `show`=False; `backend`='numpy'; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell20:19 | `core.facades.simulation.DynamicSimulation.compute_trajectory` | `tf`=10.0; `verbose`=False | `show`=False; `backend`='numpy'; `solver_warnings`='warn'; `record`='plant' | 4 |
| cell20:20 | `core.trajectory.Trajectory.of` | `role`='plant' |  | 5 |
| cell22:1 | `DiagramSystem.plot_step_response` |  | `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| cell22:1 | `core.closed_loop.closed_loop` | `controller`=<PID>; `plant`=<Pendulum> | `reference`=True; `disturbance`=False; `noise`=False | 1 |
| cell24:3 | `control.siso.PID` | `Kp`=20.0; `Ki`=10.0; `Kd`=2.0; `tau`=0.05 | `ports`='error' | 1 |
| cell24:5 | `analysis.frequency.margins` | `sys`=<DiagramSystem> | `method`='auto' | 1 |
| cell25:1 | `DiagramSystem.plot_bode` |  | `margins`=True; `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| cell27:1 | `DiagramSystem.plot_root_locus` |  | `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| cell29:1 | `DiagramSystem.plot_nyquist` |  | `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| cell31:4 | `blocks.routing.Gain` | `K`=ndarray[2, 4]=[[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]] |  | 1 |
| cell31:12 | `estimation.design.kalman` | `sys`=<DiagramSystem>; `Q_n`=ndarray[4, 4]:float64; `R_n`=ndarray[2, 2]=[[0.0001, 0.0], [0.0, 0.0001]]; `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`='auto' | 1 |
| cell32:1 | `control.design.lqg` | `sys`=<DiagramSystem>; `Q`=ndarray[4, 4]:float64; `R`=ndarray[1, 1]=[[1.0]]; `Q_n`=ndarray[4, 4]:float64; `R_n`=ndarray[2, 2]=[[0.0001, 0.0], [0.0, 0.0001]]; `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`='auto' | 1 |
| cell32:2 | `DiagramSystem.compute_trajectory` | `tf`=8.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell32:3 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell34:3 | `blocks.sources.Step` | `final_value`=1.0; `step_time`=2.0 | `port`='y' | 1 |
| cell34:4 | `blocks.sources.Source` | `dim`=1 | `port`='y' | 1 |
| cell34:7 | `core.diagram.DiagramSystem` |  |  | 1 |
| cell34:9 | `DiagramSystem.add_subsystem` | `sys`=<Step>; `sys_id`='src' |  | 1 |
| cell34:10 | `DiagramSystem.add_subsystem` | `sys`=<Source>; `sys_id`='bias' |  | 1 |
| cell34:11 | `DiagramSystem.add_subsystem` | `sys`=<Gain>; `sys_id`='gain' |  | 1 |
| cell34:11 | `blocks.routing.Gain` | `K`=2.0; `dim`=1 |  | 1 |
| cell34:12 | `DiagramSystem.add_subsystem` | `sys`=<Saturation>; `sys_id`='sat' |  | 1 |
| cell34:12 | `blocks.nonlinear.Saturation` | `lower`=-0.5; `upper`=0.5 |  | 1 |
| cell34:13 | `DiagramSystem.add_subsystem` | `sys`=<LowPassFilter>; `sys_id`='lpf' |  | 1 |
| cell34:13 | `blocks.filters.LowPassFilter` | `cutoff_hz`=0.5 |  | 1 |
| cell34:14 | `DiagramSystem.add_subsystem` | `sys`=<Sum>; `sys_id`='sum' |  | 1 |
| cell34:14 | `blocks.routing.Sum` | `signs`=(1.0, -1.0) |  | 1 |
| cell34:15 | `DiagramSystem.add_subsystem` | `sys`=<Mux>; `sys_id`='mux' |  | 1 |
| cell34:15 | `blocks.routing.Mux` | `dims`=(1, 1) |  | 1 |
| cell34:18 | `DiagramSystem.connect` | `source_sys_id`='src'; `source_port_id`='y'; `target_sys_id`='gain'; `target_port_id`='u' |  | 1 |
| cell34:18 | `core.wiring.WiredDiagramMixin.connect` | `source_sys_id`='src'; `source_port_id`='y'; `target_sys_id`='sat'; `target_port_id`='u' |  | 2 |
| cell34:19 | `DiagramSystem.connect` | `source_sys_id`='src'; `source_port_id`='y'; `target_sys_id`='sum'; `target_port_id`='in0' |  | 1 |
| cell34:20 | `DiagramSystem.connect` | `source_sys_id`='bias'; `source_port_id`='y'; `target_sys_id`='sum'; `target_port_id`='in1' |  | 1 |
| cell34:21 | `DiagramSystem.connect` | `source_sys_id`='src'; `source_port_id`='y'; `target_sys_id`='mux'; `target_port_id`='in0' |  | 1 |
| cell34:22 | `DiagramSystem.connect` | `source_sys_id`='bias'; `source_port_id`='y'; `target_sys_id`='mux'; `target_port_id`='in1' |  | 1 |
| cell35:1 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| cell37:1 | `DiagramSystem.compute_trajectory` | `tf`=20.0; `solver`='euler'; `dt`=0.01 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell38:1 | `DiagramSystem.plot_trajectory` | `signals`=('src:y', 'gain:y', 'sat:y', 'lpf:y', 'sum:y', 'mux:y') | `renderer`='matplotlib'; `show`=True | 1 |
| cell40:1 | `Saturation.plot_input_output_map` | `bounds`=(-2.0, 2.0) | `is_3d`=False; `cmap`='bwr'; `renderer`='matplotlib'; `show`=True | 1 |
| cell40:1 | `blocks.nonlinear.Saturation` | `lower`=-0.5; `upper`=0.5 |  | 1 |
| cell42:4 | `blocks.transfer_function.TransferFunction` | `numerator`=[4.0]; `denominator`=[1.0, 1.2, 4.0] | `expose_state`=True | 1 |
| cell42:5 | `blocks.sources.Step` | `final_value`=1.0; `step_time`=1.0 | `port`='y' | 1 |
| cell42:6 | `DiagramSystem.compute_trajectory` | `tf`=10.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell42:7 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell44:3 | `blocks.nonlinear.Saturation` | `lower`=-0.5; `upper`=0.5 |  | 1 |
| cell44:3 | `control.siso.PID` | `Kp`=5.0; `Ki`=1.0; `Kd`=3.0 | `ports`='error' | 1 |
| cell44:3 | `dynamics.catalog.equations.integrators.DoubleIntegrator` |  |  | 1 |
| cell44:4 | `blocks.sources.Step` | `final_value`=4.0; `step_time`=1.0 | `port`='y' | 1 |
| cell44:4 | `core.closed_loop.feedback` | `sys`=<DiagramSystem> |  | 1 |
| cell44:5 | `DiagramSystem.compute_trajectory` | `tf`=20.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell44:6 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell46:1 | `control.siso.PID` | `Kp`=5.0; `Ki`=1.0; `Kd`=3.0; `u_min`=-0.5; `u_max`=0.5 | `ports`='error' | 1 |
| cell46:2 | `blocks.sources.Step` | `final_value`=4.0; `step_time`=1.0 | `port`='y' | 1 |
| cell46:2 | `dynamics.catalog.equations.integrators.DoubleIntegrator` |  |  | 1 |
| cell46:3 | `DiagramSystem.compute_trajectory` | `tf`=20.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell46:4 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell48:3 | `core.closed_loop.closed_loop` | `controller`=<Impedance>; `plant`=<Pendulum>; `reference`=<Step>; `disturbance`=<WhiteNoise>; `noise`=<WhiteNoise> |  | 1 |
| cell48:4 | `control.impedance.Impedance` | `Kp`=50.0; `Kd`=10.0 | `tracking_ref`=False | 1 |
| cell48:5 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell48:6 | `blocks.sources.Step` | `final_value`=[1.0]; `step_time`=1.0 | `port`='y' | 1 |
| cell48:7 | `blocks.sources.WhiteNoise` | `dim`=1; `psd`=0.1; `seed`=1 | `hold`='zoh'; `port`='y' | 1 |
| cell48:8 | `blocks.sources.WhiteNoise` | `dim`=2; `psd`=0.0001; `seed`=2 | `hold`='zoh'; `port`='y' | 1 |
| cell48:10 | `DiagramSystem.compute_trajectory` | `tf`=10.0; `solver`='euler'; `dt`=0.01 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell48:11 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `bias.params`, `cartpole.x0` (set), `diagram.name` (set), `lqr_controller.params`, `pendulum.x0` (set), `plant.params`, `traj.t`.

Operators: `lqr_controller @ pendulum` (MatMult), `lqr(cartpole, Q=np.eye(4), R=np.array([[1.0]]), x_bar=x_t...` (MatMult), `C >> plant` (RShift), `cartpole >> Gain(np.eye(4)[:2])` (RShift), `lqg(sensed, Q, R, Q_n, R_n, x_bar=x_up) @ sensed` (MatMult), `Step(final_value=1.0, step_time=1.0) >> G` (RShift), `pid @ DoubleIntegrator()` (MatMult).

Systems built: `LowPassFilter` (block, script), `Saturation` (block, script), `Demux` (block, library x5), `Error` (block, library x7), `Gain` (block, script), `Mux` (block, script), `Sum` (block, script, library x2), `Source` (block, script), `Step` (block, script), `WhiteNoise` (block, script), `TransferFunction` (block, script), `Impedance` (other, script), `P` (other, script), `PD` (other, script), `PI` (other, script), `PID` (other, script), `StateFeedback` (other, library x3), `DiagramSystem` (other, script, library x20), `LinearizedSystem` (other, library x6), `DoubleIntegrator` (plant, script), `CartPole` (plant, script), `Pendulum` (plant, script), `StateObserver` (other, library x2).

Lines run per package: core 2043, analysis 945, core.compile.evaluators 622, graphical.animation 345, control 327, core.compile 316, graphical.animation.renderers 286, blocks 279, dynamics.catalog.pendulum 271, graphical 261, simulation 217, graphical.diagrams 212, dynamics.abstraction 208, graphical.signals 161, graphical.common 146, core.discrete 143, graphical.figure_renderers 131, estimation 117, core.facades 115, simulation.solvers 89, dynamics.catalog.equations 54, graphical.control 43, graphical.phase_plane 37, graphical.catalog 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/basics/03_plan_and_sample.ipynb`

ok, 13.24 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell3:5 | `dynamics.catalog.pendulum.pendulum.InvertedPendulum` |  |  | 1 |
| cell3:6 | `QuadraticCost.from_system` | `sys`=<InvertedPendulum>; `Q`=ndarray[2, 2]=[[10.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[0.1]] |  | 1 |
| cell3:7 | `planning.problems.PlanningProblem` | `sys`=<InvertedPendulum>; `x0`=ndarray[2]=[0.4, 0.0]; `cost`=<QuadraticCost>; `horizon`=4.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell3:8 | `planning.dynamic_programming.lqr.LQRPlanner` | `problem`=<PlanningProblem> | `method`='auto' | 1 |
| cell3:8 | `planning.dynamic_programming.lqr.LQRPlanner.solve` |  | `verbose`=False | 1 |
| cell3:10 | `planning.problems.PlanningProblem.evaluate` | `controller`=<PlanningSolution> | `trajectories`=False; `solver`='rk4'; `backend`='auto' | 1 |
| cell4:1 | `planning.results.PlanningSolution.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell6:1 | `TimeVaryingFeedback.plot_gain_schedule` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell8:3 | `control.siso.PD` | `Kp`=20.0; `Kd`=4.0; `tau`=0.05 | `ports`='error' | 1 |
| cell8:4 | `planning.problems.PlanningProblem.compare` | `dt`=0.01; `entries`={'LQR': <PlanningSolution>, 'PD': <PD>} | `solver`='rk4'; `backend`='auto' | 1 |
| cell10:1 | `planning.comparison.Comparison.plot_simulated_trajectory` |  | `title`='simulation'; `renderer`='matplotlib'; `show`=True | 1 |
| cell12:3 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell12:5 | `QuadraticCost.from_system` | `sys`=<Pendulum>; `x_bar`=ndarray[2]=[3.141593, 0.0]; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[0.1]] |  | 1 |
| cell12:6 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=ndarray[2]=[0.0, 0.0]; `cost`=<QuadraticCost>; `U`=<BoxInputSet>; `Xf`=ndarray[2]=[3.141593, 0.0]; `horizon`=5.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell12:9 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=25; `transcription`='direct_collocation' | `method`='slsqp'; `backend`='numpy'; `use_hessian`=False | 1 |
| cell12:12 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.solve` |  | `verbose`=False; `live_plot`=False; `record_history`=False | 1 |
| cell14:1 | `Pendulum.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell15:1 | `Pendulum.animate` | `traj`=<Trajectory> | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell17:3 | `SampledDiagramSystem.compute_trajectory` | `tf`=4.0 | `backend`='numpy'; `record`='plant'; `show`=False; `verbose`=False | 1 |
| cell17:4 | `SampledDiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell19:2 | `SampledDiagramSystem.compute_trajectory` | `tf`=4.0 | `backend`='numpy'; `record`='plant'; `show`=False; `verbose`=False | 1 |
| cell19:3 | `SampledDiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `lqr_solution.controller`, `pendulum.input_box`, `plan.trajectory`, `plant.x0` (set).

Operators: `(hand_tuned % 0.01) @ plant` (MatMult), `hand_tuned % 0.01` (Mod), `(hand_tuned % 0.1) @ plant` (MatMult), `hand_tuned % 0.1` (Mod).

Systems built: `Demux` (block, library x3), `Error` (block, library x3), `TrajectorySource` (block, library x1), `PD` (other, script), `TimeVaryingFeedback` (other, library x1), `DiagramSystem` (other, library x4), `SampledDiagramSystem` (other, library x4), `SampledSystem` (other, library x4), `LinearizedSystem` (other, library x1), `InvertedPendulum` (plant, script), `Pendulum` (plant, script).

Lines run per package: core 1967, planning 1258, core.compile.evaluators 729, core.compile 378, planning.trajectory_optimization 370, graphical.animation 297, core.discrete 295, graphical.animation.renderers 286, analysis 280, control 245, optimization 221, dynamics.catalog.pendulum 180, dynamics.abstraction 171, graphical 160, optimization.evaluators 158, graphical.common 145, core.facades 141, planning.dynamic_programming 128, graphical.signals 124, graphical.figure_renderers 111, blocks 103, simulation 72, optimization.optimizers 42, simulation.solvers 40, graphical.control 26, graphical.catalog 24, graphical.phase_plane 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/core/01_systems.ipynb`

ok, 10.41 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell3:5 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell9:4 | `Pendulum.f` | `x`=ndarray[2]=[0.5, 0.0]; `u`=ndarray[1]=[0.0]; `t`=0.0 |  | 1 |
| cell10:1 | `Pendulum.h` | `x`=ndarray[2]=[0.5, 0.0]; `u`=ndarray[1]=[0.0]; `t`=0.0 |  | 1 |
| cell11:1 | `Pendulum.tf` | `x`=ndarray[2]=[0.5, 0.0]; `u`=ndarray[1]=[0.0]; `t`=0.0 |  | 1 |
| cell13:1 | `Pendulum.find_equilibrium` | `x_guess`=ndarray[2]=[3.0, 0.0] |  | 1 |
| cell14:1 | `Pendulum.jacobian` | `of`='f'; `wrt`='x'; `x_bar`=ndarray[2]=[3.141593, 0.0]; `u_bar`=ndarray[1]=[0.0] | `method`='auto' | 1 |
| cell14:2 | `Pendulum.jacobian` | `of`='f'; `wrt`='u'; `x_bar`=ndarray[2]=[3.141593, 0.0]; `u_bar`=ndarray[1]=[0.0] | `method`='auto' | 1 |
| cell15:1 | `Pendulum.linearize` | `x_bar`=ndarray[2]=[3.141593, 0.0]; `u_bar`=ndarray[1]=[0.0] | `method`='auto' | 1 |
| cell15:2 | `LinearizedSystem.A` |  |  | 1 |
| cell15:2 | `LinearizedSystem.B` |  |  | 1 |
| cell17:2 | `Pendulum.compute_trajectory` | `tf`=5.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell19:1 | `core.trajectory.Trajectory.at` | `t`=2.5 | `name`='x' | 2 |
| cell20:1 | `core.trajectory.Trajectory.resample` | `n_samples`=21 |  | 1 |
| cell21:1 | `Pendulum.compute_trajectory` | `tf`=5.0; `u`=<function <lambda> (script)> | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell22:1 | `Pendulum.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell23:1 | `Pendulum.plot_phase_plane` | `traj`=<Trajectory> | `streamplot`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell25:3 | `simulation.simulator.Simulator` | `sys`=<Pendulum>; `tf`=5.0; `dt`=0.01; `solver`='rk4' | `verbose`=False; `backend`='numpy'; `solver_warnings`='warn' | 1 |
| cell27:3 | `simulation.simulator.Simulator.solve` |  |  | 2 |
| cell29:7 | `SpringMass.__init__` | `state_dim`=2; `input_dim`=1; `output_dim`=1 | `expose_state`=False | 1 |
| cell29:11 | `SpringMass.add_output_port` | `id`='energy'; `dim`=1; `function`=<function SpringMass.energy (script)>; `labels`=['mechanical energy']; `units`=['J'] |  | 1 |
| cell29:21 | `core.backends.array_module` | `values`=(ndarray[2]=[1.0, 0.0]) |  | 322016 |
| cell29:44 | `core.backends.array_module` | `values`=(ndarray[2]=[1.0, 0.0]) |  | 10622 |
| cell29:60 | `SpringMass.compute_trajectory` | `tf`=6.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell30:1 | `SpringMass.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell32:3 | `control.siso.PID` | `Kp`=10.0; `Ki`=4.0; `Kd`=2.0 | `ports`='error' | 1 |
| cell34:1 | `DiagramSystem.of` | `block`='plant' |  | 1 |
| cell34:1 | `DiagramSystem.subsystem_id` | `subsystem`=<script SpringMass> |  | 1 |
| cell35:1 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| cell37:3 | `core.diagram.DiagramSystem` |  |  | 1 |
| cell37:4 | `DiagramSystem.add_subsystem` | `sys`=<Step>; `sys_id`='source' |  | 1 |
| cell37:4 | `blocks.sources.Step` | `final_value`=2.0 | `port`='y' | 1 |
| cell37:5 | `DiagramSystem.add_subsystem` | `sys`=<script SpringMass>; `sys_id`='plant' |  | 1 |
| cell37:6 | `DiagramSystem.connect` | `source_sys_id`='source'; `source_port_id`='y'; `target_sys_id`='plant'; `target_port_id`='u' |  | 1 |
| cell37:7 | `DiagramSystem.connect_new_output_port` | `source_sys_id`='plant'; `source_port_id`='y'; `output_port_id`='y' |  | 1 |
| cell37:8 | `DiagramSystem.expose` | `names`=('energy') |  | 1 |
| cell39:3 | `blocks.basic.Integrator` |  |  | 1 |
| cell39:4 | `blocks.basic.Integrator` |  |  | 1 |
| cell39:5 | `control.siso.P` | `Kp`=1.0; `ports`='reference' |  | 1 |
| cell39:6 | `control.siso.P` | `Kp`=4.0; `ports`='reference' |  | 1 |
| cell39:8 | `core.diagram.DiagramSystem` |  |  | 1 |
| cell39:9 | `DiagramSystem.add_subsystem` | `sys`=<Step>; `sys_id`='step' |  | 1 |
| cell39:9 | `blocks.sources.Step` | `final_value`=5.0; `step_time`=1.0 | `port`='y' | 1 |
| cell39:10 | `DiagramSystem.add_subsystem` | `sys`=<P>; `sys_id`='outer' |  | 1 |
| cell39:11 | `DiagramSystem.add_subsystem` | `sys`=<P>; `sys_id`='inner' |  | 1 |
| cell39:12 | `DiagramSystem.add_subsystem` | `sys`=<Integrator>; `sys_id`='velocity' |  | 1 |
| cell39:13 | `DiagramSystem.add_subsystem` | `sys`=<Integrator>; `sys_id`='position' |  | 1 |
| cell39:15 | `DiagramSystem.connect` | `source_sys_id`='step'; `source_port_id`='y'; `target_sys_id`='outer'; `target_port_id`='r' |  | 1 |
| cell39:16 | `DiagramSystem.connect` | `source_sys_id`='position'; `source_port_id`='y'; `target_sys_id`='outer'; `target_port_id`='y' |  | 1 |
| cell39:17 | `DiagramSystem.connect` | `source_sys_id`='outer'; `source_port_id`='u'; `target_sys_id`='inner'; `target_port_id`='r' |  | 1 |
| cell39:18 | `DiagramSystem.connect` | `source_sys_id`='velocity'; `source_port_id`='y'; `target_sys_id`='inner'; `target_port_id`='y' |  | 1 |
| cell39:19 | `DiagramSystem.connect` | `source_sys_id`='inner'; `source_port_id`='u'; `target_sys_id`='velocity'; `target_port_id`='u' |  | 1 |
| cell39:20 | `DiagramSystem.connect` | `source_sys_id`='velocity'; `source_port_id`='y'; `target_sys_id`='position'; `target_port_id`='u' |  | 1 |
| cell39:22 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| cell40:1 | `DiagramSystem.compute_trajectory` | `tf`=10.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell40:2 | `DiagramSystem.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell42:1 | `Integrator.rename_ports` | `names`={'u': 'F', 'y': 'v'} |  | 1 |
| cell42:1 | `blocks.basic.Integrator` |  |  | 1 |
| cell42:2 | `Integrator.rename_ports` | `names`={'u': 'v', 'y': 'x'} |  | 1 |
| cell42:2 | `blocks.basic.Integrator` |  |  | 1 |
| cell42:3 | `P.rename_ports` | `names`={'r': 'x_ref', 'y': 'x', 'u': 'v_ref'} |  | 1 |
| cell42:3 | `control.siso.P` | `Kp`=1.0; `ports`='reference' |  | 1 |
| cell42:4 | `P.rename_ports` | `names`={'r': 'v_ref', 'y': 'v', 'u': 'F'} |  | 1 |
| cell42:4 | `control.siso.P` | `Kp`=4.0; `ports`='reference' |  | 1 |
| cell42:5 | `blocks.sources.Step` | `final_value`=5.0; `step_time`=1.0; `port`='x_ref' |  | 1 |
| cell42:7 | `DiagramSystem.autowire` | `strict`=True |  | 1 |
| cell43:1 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| cell45:1 | `DiagramSystem.compute_trajectory` | `tf`=10.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell47:1 | `DiagramSystem.compute_trajectory` | `tf`=4.0; `record`=('plant:u', 'plant:energy') | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn' | 1 |
| cell47:2 | `core.trajectory.SampledSignals.signal` | `name`='plant:u' |  | 1 |
| cell48:1 | `core.trajectory.Trajectory.of` | `role`='plant' |  | 1 |
| cell49:1 | `DiagramSystem.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell51:6 | `MovingAverage.__init__` | `state_dim`=1; `input_dim`=1; `output_dim`=1 | `expose_state`=False | 1 |
| cell51:21 | `MovingAverage.compute_rollout` | `n_steps`=15; `u`=ndarray[1, 15]:float64 | `record`='plant'; `backend`='numpy'; `show`=False; `verbose`=False | 1 |
| cell52:1 | `MovingAverage.plot_rollout` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell54:1 | `SpringMass.discretize` | `dt`=0.05 | `solver`='rk4' | 1 |
| cell54:6 | `SampledSystem.update` | `x`=ndarray[2]=[1.0, 0.0]; `u`=ndarray[1]=[0.0]; `t`=0.0 |  | 1 |
| cell54:7 | `SampledSystem.step` | `x`=ndarray[2]=[1.0, 0.0]; `u`=ndarray[1]=[0.0]; `k`=0 |  | 1 |
| cell56:2 | `SampledDiagramSystem.compute_rollout` | `n_steps`=200 | `record`='plant'; `backend`='numpy'; `show`=False; `verbose`=False | 1 |
| cell56:3 | `SampledDiagramSystem.compute_trajectory` | `tf`=4.0 | `backend`='numpy'; `record`='plant'; `show`=False; `verbose`=False | 1 |
| cell56:4 | `core.trajectory.Trajectory.of` | `role`='plant' |  | 1 |
| cell57:1 | `SampledDiagramSystem.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell59:1 | `Pendulum.get_kinematic_geometry` |  |  | 1 |
| cell59:2 | `Pendulum.get_dynamic_geometry` | `x`=ndarray[2]=[0.5, 0.0]; `u`=ndarray[1]=[0.0]; `t`=0.0 |  | 1 |

Attributes and properties: `cascade_traj.x`, `coarse_traj.t`, `coarse_traj.x`, `diagram.connections`, `diagram.state_index`, `diagram.subsystems`, `digital_loop.sample_period`, `forced_traj.u`, `forced_traj.x`, `loop_traj.signal_names`, `named.connections`, `named_traj.x`, `plant.camera_plot_axes`, `plant.camera_target`, `plant.input_box`, `plant.inputs`, `plant.m`, `plant.n`, `plant.outputs`, `plant.p`, `plant.state`, `plant.u_nominal`, `plant.x0`, `plant.x0` (set), `plant_only_traj.u`, `plant_only_traj.x`, `rollout.t`, `rollout.x`, `sampled_spring.kind`, `sampled_spring.sample_period`, `sim.n_samples`, `sim.params`, `sim.solver_mode`, `spring.outputs`, `spring.x0`, `spring.x0` (set), `ticks.t`, `traj.n_samples`, `traj.t`, `traj.t0`, `traj.tf`, `traj.u`, `traj.x`.

Operators: `pd @ spring` (MatMult), `step + outer + inner + velocity + position` (Add), `step + outer + inner + velocity` (Add), `step + outer + inner` (Add), `step + outer` (Add), `pd % 0.02` (Mod).

Systems built: `MovingAverage` (other, on `StepSystem`, script), `SpringMass` (other, on `DynamicSystem`, script), `Integrator` (block, script), `Error` (block, library x2), `Step` (block, script), `P` (other, script), `PID` (other, script), `DiagramSystem` (other, script, library x5), `SampledDiagramSystem` (other, library x3), `SampledSystem` (other, library x3), `LinearizedSystem` (other, library x1), `Pendulum` (plant, script).

Classes the script defines on minilink bases: `SpringMass` (core.system.DynamicSystem), `MovingAverage` (core.discrete.step_system.StepSystem).

Lines run per package: core 1949, core.compile.evaluators 710, core.compile 378, core.discrete 302, analysis 234, simulation 233, graphical.diagrams 225, core.facades 205, dynamics.catalog.pendulum 177, dynamics.abstraction 171, graphical.signals 169, control 164, graphical.common 137, graphical 132, blocks 126, graphical.figure_renderers 112, graphical.phase_plane 102, simulation.solvers 99, graphical.animation 82, graphical.control 26, graphical.catalog 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/core/02_parameters.ipynb`

ok, 3.37 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell4:5 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell5:5 | `Pendulum.f` | `x`=ndarray[2]=[0.5, 0.0]; `u`=ndarray[1]=[0.0] |  | 1 |
| cell5:6 | `Pendulum.f` | `x`=ndarray[2]=[0.5, 0.0]; `u`=ndarray[1]=[0.0]; `t`=0.0; `params`={'m': 1.0, 'l': 2.0, 'I': 1.0, 'gravity': 9.81, 'd': 0.0} |  | 1 |
| cell6:3 | `Pendulum.f` | `x`=ndarray[2]=[0.5, 0.0]; `u`=ndarray[1]=[0.0] |  | 1 |
| cell8:4 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell8:6 | `Pendulum.f` | `x`=ArrayImpl[2]:float32; `u`=ArrayImpl[1]:float32; `t`=0.0; `params`={'I': LinearizeTracer[]:float32, 'd': LinearizeTracer[]:float32, 'g... |  | 1 |
| cell9:1 | `Pendulum.jacobian` | `of`='f'; `wrt`='params'; `x_bar`=ndarray[2]=[0.5, 0.0]; `u_bar`=ndarray[1]=[0.0] | `method`='auto' | 1 |
| cell11:3 | `control.impedance.Impedance` |  | `tracking_ref`=False | 1 |
| cell14:5 | `core.sets.BoxSet` | `lower`=[-1.0, -1.0]; `upper`=[1.0, 1.0] |  | 1 |
| cell14:9 | `core.sets.BoxSet.margin` | `z`=ndarray[2]=[1.5, 0.0] |  | 1 |
| cell15:1 | `core.fields.QuadraticField` | `center`=ndarray[2]=[0.0, 0.0]; `P`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 1.0]] |  | 1 |
| cell15:3 | `core.fields.QuadraticField.value` | `x`=ndarray[2]=[1.0, 0.0] |  | 2 |
| cell16:1 | `core.distributions.Gaussian` | `mean`=[0.0, 0.0]; `std`=[0.1, 0.2] |  | 1 |
| cell17:1 | `QuadraticCost.from_system` | `sys`=<Pendulum> |  | 1 |
| cell18:1 | `core.fields.Field.as_cost` | `weight`=3.0 |  | 1 |
| cell20:1 | `Pendulum.compile` |  | `backend`='numpy'; `verbose`=False | 1 |
| cell20:4 | `DynamicEvaluator.f` | `x`=ndarray[2]=[0.5, 0.0]; `u`=ndarray[1]=[0.0] |  | 2 |
| cell22:3 | `blocks.sources.WhiteNoise` | `dim`=1; `psd`=0.05; `sample_period`=0.01; `seed`=0 | `hold`='zoh'; `port`='y' | 1 |
| cell22:4 | `WhiteNoise.realize` | `key`=42 |  | 1 |
| cell23:1 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=<Uniform>; `cost`=<QuadraticCost>; `horizon`=3.0; `distributions`={'plant': {'m': <Uniform>}} | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell23:3 | `core.distributions.Uniform` | `lower`=[-0.2, -0.2]; `upper`=[0.2, 0.2] |  | 1 |
| cell23:6 | `core.distributions.Uniform` | `lower`=[0.8]; `upper`=[1.2] |  | 1 |
| cell23:8 | `planning.problems.PlanningProblem.drawn_paths` |  |  | 1 |
| cell24:2 | `planning.problems.PlanningProblem.realize` | `key`=0 |  | 1 |
| cell25:2 | `planning.problems.PlanningProblem.realize` | `key`=0; `n_trials`=3 |  | 1 |
| cell25:3 | `planning.problems.PlanningProblem.realize` | `key`=None |  | 1 |

Attributes and properties: `barrier.params`, `box.params`, `cost.Q` (set), `cost.params`, `evaluator.params`, `law.params`, `loop.params`, `moved_law.cov`, `moved_law.mean`, `moved_law.params`, `noise.is_random`, `noise.params`, `plant.params`, `problem.distributions`, `problem.params`, `wider_box.params`, `wider_box.upper`.

Operators: `Impedance() @ plant` (MatMult).

Systems built: `WhiteNoise` (block, script), `Impedance` (other, script), `DiagramSystem` (other, library x1), `Pendulum` (plant, script).

Lines run per package: core 1662, core.compile.evaluators 407, planning 258, core.compile 214, dynamics.catalog.pendulum 153, core.discrete 143, graphical 113, blocks 91, graphical.common 83, control 77, core.facades 75, graphical.animation 70, dynamics.abstraction 66, analysis 36, graphical.catalog 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/core/03_sets_fields_distributions.ipynb`

ok, 0.59 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell3:5 | `core.sets.BoxSet` | `lower`=[-3.1415926536, -4.0]; `upper`=[3.1415926536, 4.0] |  | 1 |
| cell5:1 | `core.sets.BoxSet.margin` | `z`=ndarray[2]=[1.0, 5.0] |  | 1 |
| cell5:1 | `core.sets.Set.contains` | `z`=ndarray[2]=[1.0, 5.0] |  | 1 |
| cell6:2 | `core.sets.BoxSet.margin` | `z`=ndarray[2]=[1.0, 2.0] |  | 1 |
| cell6:2 | `core.sets.Set.contains` | `z`=ndarray[2]=[1.0, 2.0] |  | 1 |
| cell8:1 | `core.sets.BoxSet.sample` | `key`=0 |  | 1 |
| cell8:2 | `core.sets.BoxSet.sample` | `key`=0; `n`=3 |  | 1 |
| cell10:1 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell11:1 | `core.sets.BallSet` | `center`=[3.1415926536, 0.0]; `radius`=0.2 |  | 1 |
| cell11:2 | `core.sets.BallSet.bounding_box` |  |  | 1 |
| cell11:2 | `core.sets.BallSet.margin` | `z`=ndarray[2]=[3.191593, 0.0] |  | 1 |
| cell13:1 | `core.sets.SingletonSet` | `point`=[3.1415926536, 0.0] |  | 1 |
| cell13:3 | `core.sets.Set.contains` | `z`=ndarray[2]=[3.141593, 0.0] |  | 1 |
| cell13:3 | `core.sets.SingletonSet.margin` | `z`=ndarray[2]=[3.0, 0.1] |  | 1 |
| cell13:3 | `core.sets.SingletonSet.residual` | `z`=ndarray[2]=[3.0, 0.1] |  | 1 |
| cell14:2 | `core.sets.IntersectionSet.bounding_box` |  |  | 1 |
| cell14:2 | `core.sets.IntersectionSet.margin` | `z`=ndarray[2]=[3.141593, 0.0] |  | 1 |
| cell16:20 | `core.sets.Set.contains` | `z`=ndarray[2]=[1.5, 0.0] |  | 1 |
| cell18:3 | `core.sets.BoxInputSet` | `box`=<BoxSet> |  | 1 |
| cell18:3 | `core.sets.BoxSet` | `lower`=[-5.0]; `upper`=[5.0] |  | 1 |
| cell18:4 | `core.sets.BoxInputSet.margin` | `u`=ndarray[1]=[3.0] |  | 1 |
| cell18:4 | `core.sets.InputSet.contains` | `u`=ndarray[1]=[6.0] |  | 1 |
| cell19:1 | `core.sets.BoxInputSet.bounding_box` |  |  | 1 |
| cell19:1 | `core.sets.BoxInputSet.sample` | `key`=0; `n`=3 |  | 1 |
| cell21:4 | `core.fields.QuadraticField` | `center`=ndarray[2]=[0.0, 0.0]; `P`=ndarray[2, 2]=[[2.0, 0.0], [0.0, 0.5]] |  | 1 |
| cell21:7 | `QuadraticField.__call__` | `x`=ndarray[2]=[1.0, 2.0] |  | 1 |
| cell21:7 | `core.fields.QuadraticField.gradient` | `x`=ndarray[2]=[1.0, 2.0] |  | 1 |
| cell21:7 | `core.fields.QuadraticField.value` | `x`=ndarray[2]=[1.0, 2.0] |  | 1 |
| cell22:1 | `core.fields.QuadraticField.as_set` | `upper`=1.0 |  | 1 |
| cell22:2 | `core.fields.QuadraticField.as_set` | `lower`=1.0; `upper`=4.0 |  | 1 |
| cell22:3 | `core.fields.EllipsoidSet.bounding_box` |  |  | 1 |
| cell22:3 | `core.sets.Set.contains` | `z`=ndarray[2]=[1.0, 2.0] |  | 2 |
| cell23:1 | `core.fields.Field.as_cost` | `weight`=2.0 |  | 1 |
| cell23:2 | `core.fields.Field.as_terminal_cost` | `weight`=5.0 |  | 1 |
| cell23:3 | `core.sets.Set.as_cost` | `weight`=10.0 |  | 1 |
| cell23:5 | `core.fields.FieldCost.g` | `x`=ndarray[2]=[1.0, 2.0]; `u`=ndarray[1]=[0.0] |  | 2 |
| cell23:5 | `core.fields.FieldTerminalCost.h` | `x`=ndarray[2]=[1.0, 2.0] |  | 1 |
| cell24:1 | `core.fields.MarginField` | `set_`=<BoxSet> |  | 1 |
| cell24:2 | `core.fields.Field.gradient` | `x`=ndarray[2]=[1.0, 2.0] |  | 1 |
| cell24:2 | `core.fields.MarginField.value` | `x`=ndarray[2]=[1.0, 2.0] |  | 1 |
| cell25:2 | `core.fields.GridField` | `levels`=(ndarray[5]=[-1.0, -0.5, 0.0, 0.5, 1.0], ndarray[5]=[-1.0, -0.5, 0....; `values`=ndarray[5, 5]:float64; `outside`=10.0 | `method`='linear' | 1 |
| cell25:3 | `GridField.__call__` | `x`=ndarray[2]=[0.5, 0.5] |  | 2 |
| cell25:3 | `core.fields.GridField.gradient` | `x`=ndarray[2]=[0.25, 0.5] |  | 1 |
| cell27:3 | `core.sets.BoxSet.sample` | `key`=0; `n`=2000 |  | 1 |
| cell27:4 | `core.sets.BallSet` | `center`=[0.5, 0.0]; `radius`=1.2 |  | 1 |
| cell27:6 | `core.sets.Set.contains` | `z`=ndarray[2]=[0.860556, -1.841706] |  | 2000 |
| cell29:4 | `core.distributions.Gaussian` | `mean`=[0.0, 0.0]; `std`=[0.1, 0.5] |  | 1 |
| cell31:2 | `core.distributions.Gaussian.sample` | `key`=0 |  | 3 |
| cell32:1 | `core.distributions.Uniform` | `lower`=[0.8]; `upper`=[1.2] |  | 1 |
| cell33:1 | `core.distributions.Particles` | `points`=ndarray[3, 2]=[[0.0, 0.0], [1.0, 1.0], [2.0, 0.0]] |  | 1 |
| cell33:2 | `core.distributions.Particles.sample` | `key`=0; `n`=4 |  | 1 |

Attributes and properties: `X.dim`, `X.params`, `cloud.cov`, `cloud.dim`, `cloud.mean`, `mass_law.cov`, `mass_law.mean`, `mass_law.support`, `plant.input_box`, `plant.state`, `safe_goal.params`, `start_law.cov`, `start_law.dim`, `start_law.mean`, `start_law.support`.

Operators: `X & goal_ball` (BitAnd), `E & ball` (BitAnd).

Systems built: `Pendulum` (plant, script).

Classes the script defines on minilink bases: `HalfspaceSet` (core.sets.Set).

Lines run per package: core 1313, dynamics.catalog.pendulum 120, graphical 113, graphical.common 83, core.facades 71, graphical.animation 57, dynamics.abstraction 35, core.compile.evaluators 31, graphical.catalog 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/core/04_costs.ipynb`

ok, 2.01 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell3:5 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell3:6 | `QuadraticCost.from_system` | `sys`=<Pendulum>; `Q`=ndarray[2, 2]=[[10.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[0.1]]; `S`=ndarray[2, 2]=[[5.0, 0.0], [0.0, 5.0]]; `x_bar`=ndarray[2]=[3.141593, 0.0] |  | 1 |
| cell4:4 | `core.costs.QuadraticCost.g` | `x`=ndarray[2]=[0.5, 0.0]; `u`=ndarray[1]=[1.0]; `t`=0.0 |  | 1 |
| cell4:4 | `core.costs.QuadraticCost.h` | `x`=ndarray[2]=[0.5, 0.0]; `t`=5.0 |  | 1 |
| cell5:2 | `core.costs.QuadraticCost.g_max` | `X`=<BoxSet>; `U`=<BoxSet> |  | 1 |
| cell5:2 | `core.costs.QuadraticCost.h_max` | `X`=<BoxSet> |  | 1 |
| cell7:2 | `Pendulum.compute_trajectory` | `tf`=5.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell7:4 | `core.costs.CostFunction.integrate` | `traj`=<Trajectory> |  | 1 |
| cell8:1 | `core.trajectory.Trajectory.with_cost` | `cost`=<QuadraticCost> |  | 1 |
| cell8:2 | `Pendulum.compute_cost` | `cost`=<QuadraticCost>; `traj`=<Trajectory> |  | 1 |
| cell8:2 | `core.trajectory.SampledSignals.signal` | `name`='J' |  | 1 |
| cell9:1 | `Pendulum.plot_cost` | `cost`=<QuadraticCost>; `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell11:3 | `core.sets.BoxSet` | `lower`=[-2.0, -3.0]; `upper`=[2.0, 3.0] |  | 1 |
| cell11:3 | `core.sets.Set.as_cost` |  |  | 1 |
| cell12:3 | `SumCost.of` | `named`={'tracking': <QuadraticCost>, 'barrier': <ScaledCost>} |  | 1 |
| cell12:4 | `core.costs.SumCost.g` | `x`=ndarray[2]=[2.5, 0.0]; `u`=ndarray[1]=[1.0] |  | 1 |
| cell13:1 | `TimeCost.from_system` | `sys`=<Pendulum>; `x_bar`=ndarray[2]=[3.141593, 0.0]; `radius`=0.05 |  | 1 |
| cell13:3 | `core.costs.TimeCost.g` | `x`=ndarray[2]=[0.0, 0.0]; `u`=ndarray[1]=[1.0] |  | 1 |
| cell13:4 | `core.costs.TimeCost.g` | `x`=ndarray[2]=[3.141593, 0.0]; `u`=ndarray[1]=[1.0] |  | 1 |
| cell13:5 | `core.costs.TimeCost.g_max` | `X`=<BoxSet>; `U`=<BoxSet> |  | 1 |
| cell15:13 | `core.backends.array_module` | `values`=(ndarray[2]=[-3.1, 0.0]) |  | 2 |
| cell15:33 | `core.costs.CostFunction.h` | `x`=ndarray[2]=[0.5, 0.0] |  | 1 |
| cell17:3 | `core.costs.SampledCost` | `cost`=<QuadraticCost>; `plant`=<Pendulum>; `dt`=0.05 | `solver`='rk4' | 1 |
| cell17:4 | `core.costs.SampledCost.c` | `x`=ndarray[2]=[0.5, 0.0]; `u`=ndarray[1]=[1.0]; `k`=0 |  | 1 |
| cell17:5 | `core.costs.SampledCost.h` | `x`=ndarray[2]=[0.5, 0.0]; `k`=0 |  | 1 |
| cell17:6 | `core.costs.SampledCost.stage_at` | `x`=ndarray[2]=[0.5, 0.0]; `u`=ndarray[1]=[1.0]; `t_k`=0.0 |  | 1 |

Attributes and properties: `named_total.params`, `named_total.terms`, `plant.input_box`, `plant.state`, `plant.x0` (set), `scored_traj.signal_names`.

Operators: `cost + 50.0 * wall` (Add), `50.0 * wall` (Mult), `50.0 * wall` (Mult).

Systems built: `Pendulum` (plant, script).

Classes the script defines on minilink bases: `SwingUpCost` (core.costs.CostFunction).

Lines run per package: core 1384, core.compile.evaluators 336, core.compile 210, simulation 172, dynamics.catalog.pendulum 157, core.discrete 143, graphical 132, graphical.common 128, graphical.signals 110, core.facades 103, graphical.figure_renderers 90, dynamics.abstraction 66, simulation.solvers 63, graphical.animation 57, graphical.catalog 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/core/05_problem.ipynb`

ok, 0.46 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell3:5 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell3:7 | `QuadraticCost.from_system` | `sys`=<Pendulum>; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 0.1]]; `R`=ndarray[1, 1]=[[0.01]]; `x_bar`=ndarray[2]=[3.141593, 0.0] |  | 1 |
| cell3:9 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=ndarray[2]=[0.0, 0.0]; `cost`=<QuadraticCost>; `X`=<BoxSet>; `U`=<BoxInputSet>; `Xf`=<BallSet>; `horizon`=5.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell3:15 | `core.sets.BallSet` | `center`=ndarray[2]=[3.141593, 0.0]; `radius`=0.2 |  | 1 |
| cell4:1 | `planning.problems.PlanningProblem.goal_point` |  |  | 1 |
| cell4:1 | `planning.problems.PlanningProblem.horizon_kind` |  |  | 1 |
| cell5:1 | `planning.problems.PlanningProblem.cost_bound` |  |  | 1 |
| cell5:1 | `planning.problems.PlanningProblem.failure_cost_at` |  |  | 1 |
| cell7:1 | `planning.problems.PlanningProblem.replace` | `changes`={'horizon': None, 'Xf': None, 'discount_rate': 0.5} |  | 1 |
| cell7:3 | `planning.problems.PlanningProblem.horizon_kind` |  |  | 1 |
| cell7:4 | `planning.problems.PlanningProblem.discount_factor` | `dt`=0.05 |  | 1 |
| cell7:5 | `planning.problems.PlanningProblem.cost_bound` |  |  | 1 |
| cell9:3 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=<Uniform>; `cost`=<QuadraticCost>; `horizon`=5.0; `distributions`={'plant': {'m': <Uniform>}} | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell9:5 | `core.distributions.Uniform` | `lower`=[-0.2, -0.2]; `upper`=[0.2, 0.2] |  | 1 |
| cell9:8 | `core.distributions.Uniform` | `lower`=[0.8]; `upper`=[1.2] |  | 1 |
| cell9:12 | `planning.problems.PlanningProblem.drawn_paths` |  |  | 1 |
| cell11:2 | `planning.problems.PlanningProblem.sample_x0` | `key`=0 |  | 2 |
| cell12:1 | `planning.problems.PlanningProblem.realize` | `key`=0; `n_trials`=3 |  | 1 |
| cell12:2 | `planning.problems.PlanningProblem.sample_params` | `key`=0 |  | 1 |
| cell13:2 | `planning.problems.PlanningProblem.nominal` |  |  | 1 |
| cell15:3 | `dynamics.catalog.pendulum.pendulum.NoisyPendulum` |  |  | 1 |
| cell15:4 | `QuadraticCost.from_system` | `sys`=<NoisyPendulum>; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 1.0]]; `R`=ndarray[3, 3]=[[1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]] |  | 1 |
| cell15:6 | `planning.problems.PlanningProblem` | `sys`=<NoisyPendulum>; `x0`=ndarray[2]=[0.0, 0.0]; `cost`=<QuadraticCost>; `horizon`=5.0; `disturbances`={'d': <WhiteNoise>} | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell15:11 | `blocks.sources.WhiteNoise` | `dim`=1; `psd`=0.04; `sample_period`=0.01; `seed`=1 | `hold`='zoh'; `port`='y' | 1 |
| cell15:13 | `planning.problems.PlanningProblem.drawn_paths` |  |  | 1 |
| cell15:13 | `planning.problems.PlanningProblem.realize` | `key`=0; `n_trials`=3 |  | 1 |
| cell17:1 | `planning.problems.PlanningProblem.discretize` | `dt`=0.05 | `solver`='rk4' | 1 |
| cell18:3 | `planning.step_problems.StepPlanningProblem.transition` | `x`=ndarray[2]=[0.0, 0.0]; `u`=ndarray[1]=[1.0]; `k`=0 |  | 1 |
| cell18:4 | `planning.step_problems.StepPlanningProblem.cost_bound` |  |  | 1 |
| cell18:4 | `planning.step_problems.StepPlanningProblem.terminal` | `x`=ndarray[2]=[3.141593, 0.0] |  | 1 |
| cell19:2 | `planning.step_problems.StepPlanningProblem.rollout` | `controller`=<function <lambda> (script)> |  | 1 |
| cell19:3 | `core.trajectory.SampledSignals.signal` | `name`='J' |  | 1 |

Attributes and properties: `noisy_plant.inputs`, `nominal.is_stochastic`, `nominal.sys`, `nominal.x0`, `plant.input_box`, `plant.state`, `problem.X0`, `problem.params`, `problem.x0`, `random_problem.X0`, `random_problem.is_stochastic`, `random_problem.start_law`, `step_problem.cost`, `step_problem.dt`, `step_problem.gamma`, `step_problem.n_steps`, `step_problem.params`, `step_problem.sys`, `traj.u`, `traj.x`.

Systems built: `WhiteNoise` (block, script), `SampledSystem` (other, library x1), `NoisyPendulum` (plant, script), `Pendulum` (plant, script, library x1).

Lines run per package: core 1444, planning 813, core.discrete 179, dynamics.catalog.pendulum 152, core.compile.evaluators 150, core.compile 125, graphical 113, graphical.common 83, blocks 71, core.facades 71, dynamics.abstraction 65, graphical.animation 57, graphical.catalog 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/core/06_compile_and_evaluate.ipynb`

ok, 14.28 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell3:5 | `dynamics.catalog.pendulum.pendulum.InvertedPendulum` |  |  | 1 |
| cell3:8 | `QuadraticCost.from_system` | `sys`=<InvertedPendulum>; `Q`=ndarray[2, 2]=[[10.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[0.1]] |  | 1 |
| cell3:9 | `planning.problems.PlanningProblem` | `sys`=<InvertedPendulum>; `cost`=<QuadraticCost>; `x0`=ndarray[2]=[0.4, 0.0]; `horizon`=4.0; `Xf`=<BallSet> | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell3:14 | `core.sets.BallSet` | `center`=ndarray[2]=[0.0, 0.0]; `radius`=0.05 |  | 1 |
| cell3:17 | `control.siso.PID` | `Kp`=20.0; `Kd`=4.0 | `ports`='error' | 1 |
| cell3:18 | `planning.problems.PlanningProblem.compile` | `controller`=<SampledSystem> | `solver`='rk4'; `backend`='auto' | 1 |
| cell4:1 | `planning.evaluator.ProblemEvaluator.evaluate` |  | `trajectories`=False | 1 |
| cell5:1 | `planning.evaluator.ProblemEvaluator.trajectory` |  |  | 1 |
| cell5:2 | `core.trajectory.Trajectory.of` | `role`='plant' |  | 1 |
| cell6:1 | `SampledDiagramSystem.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell9:4 | `planning.evaluator.ProblemEvaluator.evaluate` | `params`={'controller': {'Kp': ndarray[1]=[20.0], 'Ki': ndarray[1]=[0.0], 'e... | `trajectories`=False | 1 |
| cell11:3 | `planning.evaluator.<unnamed function>` | `args`=({'controller': {'Kp': ndarray[1]=[20.0], 'Ki': ndarray[1]=[0.0], '... |  | 1 |
| cell13:3 | `planning.problems.PlanningProblem.replace` | `changes`={'x0': <Uniform>, 'distributions': {'plant': {'m': <Uniform>}}} |  | 1 |
| cell13:4 | `core.distributions.Uniform` | `lower`=[0.2, -0.2]; `upper`=[0.6, 0.2] |  | 1 |
| cell13:5 | `core.distributions.Uniform` | `lower`=[0.8]; `upper`=[1.2] |  | 1 |
| cell13:7 | `planning.problems.PlanningProblem.evaluate` | `controller`=<SampledSystem>; `n_trials`=200; `key`=1 | `trajectories`=False; `solver`='rk4'; `backend`='auto' | 1 |
| cell14:6 | `planning.evaluation.Evaluation.cvar` | `alpha`=0.1 |  | 1 |
| cell16:3 | `planning.problems.PlanningProblem.compare` | `n_trials`=50; `key`=1; `entries`={'LQR': <SampledSystem>, 'PD': <SampledSystem>, 'PID': <SampledSyst... | `solver`='rk4'; `backend`='auto' | 1 |
| cell16:4 | `control.design.lqr` | `sys`=<InvertedPendulum>; `Q`=ndarray[2, 2]=[[10.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[0.1]] | `method`='auto' | 1 |
| cell16:6 | `control.siso.PID` | `Kp`=20.0; `Ki`=10.0; `Kd`=4.0 | `ports`='error' | 1 |
| cell17:1 | `planning.comparison.Comparison.difference` | `a`='PD'; `b`='LQR' |  | 1 |
| cell19:1 | `InvertedPendulum.compile` | `backend`='jax' | `verbose`=False | 1 |
| cell19:7 | `CompiledCall.__call__` | `args`=(ndarray[2]=[0.4, 0.0], ndarray[1]=[0.0]); `kwargs`={} |  | 1 |
| cell19:8 | `CompiledCall.__call__` | `args`=(ndarray[2]=[0.4, 0.0], ndarray[1]=[0.0]); `kwargs`={} |  | 1 |
| cell19:9 | `CompiledCall.__call__` | `args`=(ndarray[2]=[0.4, 0.0], ndarray[1]=[0.0], 0.0); `kwargs`={'dt': 0.01} |  | 1 |
| cell21:2 | `CompiledCall.__call__` | `args`=(ndarray[2]=[0.4, 0.0], ndarray[100, 1]:float64, 0.0, 0.01); `kwargs`={} |  | 1 |
| cell21:5 | `core.compile.evaluators.base.ContinuousEvaluator.rollout_batch` | `x0s`=ndarray[3, 2]=[[0.1, 0.0], [0.2, 0.0], [0.3, 0.0]]; `dt`=0.01; `n_steps`=100 | `solver`='rk4' | 1 |
| cell22:4 | `core.compile.evaluators.base.ContinuousEvaluator.rollout_batch` | `x0s`=ndarray[3, 2]=[[0.1, 0.0], [0.2, 0.0], [0.3, 0.0]]; `dt`=0.01; `n_steps`=100; `params`={'m': ndarray[3]=[0.5, 1.0, 2.0], 'l': 1.0, 'I': 1.0, 'gravity': 9.... | `solver`='rk4' | 1 |
| cell23:1 | `InvertedPendulum.discretize` | `dt`=0.01 | `solver`='rk4' | 1 |
| cell23:1 | `SampledSystem.compile` |  | `backend`='numpy'; `verbose`=False | 1 |
| cell23:4 | `StepEvaluator.step` | `x`=ndarray[2]=[0.4, 0.0]; `u`=ndarray[1]=[0.0]; `k`=0 |  | 1 |
| cell23:5 | `StepEvaluator.rollout` | `x0`=ndarray[2]=[0.4, 0.0]; `n_steps`=100 |  | 1 |

Attributes and properties: `J.backend`, `J.dt`, `J.loop`, `J.n_steps`, `J.params`, `evaluator.jacobian`, `evaluator.params`, `heavier.objective`, `monte_carlo.mean`, `monte_carlo.n_trials`, `monte_carlo.std`, `monte_carlo.success_rate`, `monte_carlo.worst`, `plant_traj.u`, `plant_traj.x`, `report.J`, `report.failed`, `report.feasibility_margin`, `report.objective`, `report.raw_cost`, `report.reachability_margin`, `report.reached`, `report.x0`, `traj.signal_names`.

Operators: `pd % 0.01` (Mod), `pd % 0.01` (Mod), `pd % 0.01` (Mod).

Systems built: `Demux` (block, library x4), `Error` (block, library x4), `PID` (other, script), `StateFeedback` (other, library x1), `SampledDiagramSystem` (other, library x10), `SampledSystem` (other, library x11), `LinearizedSystem` (other, library x1), `InvertedPendulum` (plant, script).

Lines run per package: core 1959, planning 1147, core.compile.evaluators 691, core.compile 330, core.discrete 289, analysis 265, control 236, dynamics.abstraction 176, dynamics.catalog.pendulum 169, graphical 132, graphical.common 131, graphical.signals 124, blocks 90, graphical.figure_renderers 90, core.facades 81, simulation 72, graphical.animation 70, simulation.solvers 40, graphical.control 26, planning.dynamic_programming 25, graphical.catalog 24, graphical.phase_plane 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/core/07_program.ipynb`

ok, 8.36 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell4:12 | `dynamics.catalog.pendulum.pendulum.InvertedPendulum` |  |  | 1 |
| cell4:13 | `QuadraticCost.from_system` | `sys`=<InvertedPendulum>; `Q`=ndarray[2, 2]=[[10.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[0.1]] |  | 1 |
| cell4:14 | `planning.problems.PlanningProblem` | `sys`=<InvertedPendulum>; `cost`=<QuadraticCost>; `x0`=ndarray[2]=[0.4, 0.0]; `horizon`=4.0; `Xf`=<BallSet> | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell4:19 | `core.sets.BallSet` | `center`=ndarray[2]=[0.0, 0.0]; `radius`=0.05 |  | 1 |
| cell4:21 | `control.siso.PID` | `Kp`=20.0; `Kd`=4.0 | `ports`='error' | 1 |
| cell4:21 | `planning.problems.PlanningProblem.compile` | `controller`=<SampledSystem> | `solver`='rk4'; `backend`='auto' | 1 |
| cell4:24 | `planning.evaluator.ProblemEvaluator.program` | `wrt`=['controller.Kp', 'controller.Kd'] |  | 1 |
| cell5:1 | `optimization.optimizer.Optimizer` | `program`=<MathematicalProgram> | `method`='auto'; `use_hessian`=False | 1 |
| cell5:2 | `optimization.optimizer.Optimizer.solve` |  | `verbose`=False | 1 |
| cell8:2 | `planning.evaluator.ProblemEvaluator.program.<locals>.unpack` | `z`=ndarray[2]=[9.789825, 2.166027] |  | 1 |
| cell9:1 | `planning.evaluator.ProblemEvaluator.evaluate` | `params`={'controller': {'Kp': ndarray[1]=[9.789825], 'Ki': ndarray[1]=[0.0]... | `trajectories`=False | 1 |
| cell10:1 | `SampledDiagramSystem.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell10:1 | `planning.evaluator.ProblemEvaluator.trajectory` | `params`={'controller': {'Kp': ndarray[1]=[9.789825], 'Ki': ndarray[1]=[0.0]... |  | 1 |
| cell12:24 | `optimization.mathematical_program.MathematicalProgram` | `n_z`=2; `J`=<function J (script)>; `h`=<function h (script)>; `g`=<function g (script)>; `lower`=[0.0, 0.0]; `upper`=[1.0, 1.0]; `backend`='jax' |  | 1 |
| cell12:33 | `optimization.optimizer.Optimizer` | `program`=<MathematicalProgram>; `z0`=ndarray[2]=[0.5, 0.5] | `method`='auto'; `use_hessian`=False | 1 |
| cell12:34 | `optimization.optimizer.Optimizer.solve` |  | `verbose`=False | 1 |
| cell14:3 | `optimization.evaluators.program_evaluator.MathematicalProgramEvaluator.objective` | `z`=ndarray[2]=[0.7, 0.3] |  | 1 |
| cell14:4 | `optimization.evaluators.jax_evaluator.JaxMathematicalProgramEvaluator.grad_J` | `z`=ndarray[2]=[0.7, 0.3] |  | 1 |
| cell14:5 | `optimization.evaluators.program_evaluator.MathematicalProgramEvaluator.equality_residual` | `z`=ndarray[2]=[0.7, 0.3] |  | 1 |
| cell14:6 | `optimization.evaluators.program_evaluator.MathematicalProgramEvaluator.inequality_margin` | `z`=ndarray[2]=[0.7, 0.3] |  | 1 |
| cell14:7 | `optimization.evaluators.jax_evaluator.JaxMathematicalProgramEvaluator.jac_h` | `z`=ndarray[2]=[0.7, 0.3] |  | 1 |
| cell14:8 | `optimization.evaluators.program_evaluator.MathematicalProgramEvaluator.constraint_violations` | `z`=ndarray[2]=[0.7, 0.3] |  | 1 |
| cell16:10 | `optimization.mathematical_program.MathematicalProgram` | `n_z`=2; `J`=<function J_target (script)>; `params`={'z_bar': ndarray[2]=[1.0, -0.5]}; `backend`='jax' |  | 1 |
| cell16:16 | `optimization.optimizer.Optimizer` | `program`=<MathematicalProgram>; `z0`=ndarray[2]=[0.0, 0.0]; `method`='l-bfgs' | `use_hessian`=False | 1 |
| cell16:19 | `optimization.optimizer.Optimizer.solve` |  | `verbose`=False | 2 |
| cell18:1 | `optimization.optimizer.Optimizer` | `program`=<MathematicalProgram>; `z0`=ndarray[2]=[0.0, 0.0]; `method`='gd'; `n_iterations`=20; `method_numbers`={'learning_rate': 0.3} | `use_hessian`=False | 1 |
| cell19:1 | `optimization.optimizer.Optimizer.as_step_system` |  |  | 1 |
| cell19:2 | `IterationSystem.compute_rollout` | `n_steps`=20 | `record`='plant'; `backend`='numpy'; `show`=False; `verbose`=False | 1 |
| cell20:1 | `IterationSystem.plot_rollout` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell22:7 | `optimization.optimizer.Optimizer.solve` | `params`={'z_bar': LinearizeTracer[2]:float64, 'method': {'learning_rate': 0... | `verbose`=False | 1 |

Attributes and properties: `best.J`, `best.n_iterations`, `best.success`, `best.z`, `descent.params`, `iter_sys.n`, `iter_sys.p`, `iterates.x`, `lbfgs_opt.params`, `nlp_opt.method`, `nlp_opt.program_evaluator`, `opt.method`, `program.z0`, `solution.J`, `solution.success`, `solution.z`.

Systems built: `Demux` (block, library x1), `Error` (block, library x1), `PID` (other, script), `SampledDiagramSystem` (other, library x2), `SampledSystem` (other, library x2), `InvertedPendulum` (plant, script), `IterationSystem` (other, library x1).

Lines run per package: core 1909, planning 941, core.compile.evaluators 507, optimization 340, core.compile 326, core.discrete 291, optimization.evaluators 246, dynamics.catalog.pendulum 169, optimization.optimizers 149, control 145, graphical 132, graphical.common 131, graphical.signals 124, core.facades 118, blocks 90, graphical.figure_renderers 90, simulation 72, graphical.animation 70, dynamics.abstraction 66, simulation.solvers 40, planning.dynamic_programming 25, graphical.catalog 24, graphical.phase_plane 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/core/08_planners.ipynb`

ok, 21.88 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell4:5 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell4:7 | `QuadraticCost.from_system` | `sys`=<Pendulum>; `x_bar`=ndarray[2]=[3.141593, 0.0]; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[0.1]] |  | 1 |
| cell4:8 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=ndarray[2]=[0.0, 0.0]; `cost`=<QuadraticCost>; `U`=<BoxInputSet>; `Xf`=ndarray[2]=[3.141593, 0.0]; `horizon`=5.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell4:10 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=20; `transcription`='direct_collocation'; `backend`='jax' | `method`='slsqp'; `use_hessian`=False | 1 |
| cell4:13 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.solve` |  | `verbose`=False; `live_plot`=False; `record_history`=False | 1 |
| cell6:1 | `planning.results.PlanningSolution.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell8:3 | `planning.problems.PlanningProblem.replace` | `changes`={'x0': ndarray[2]=[2.941593, 0.0], 'horizon': None, 'Xf': None} |  | 1 |
| cell8:5 | `planning.dynamic_programming.lqr.LQRPlanner` | `problem`=<PlanningProblem> | `method`='auto' | 1 |
| cell8:5 | `planning.dynamic_programming.lqr.LQRPlanner.solve` |  | `verbose`=False | 1 |
| cell8:6 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner` | `problem`=<PlanningProblem>; `x_grid`=(81, 81); `u_grid`=(11); `dt`=0.05; `tol`=0.1 | `solver`='euler'; `method`='table'; `backend`='numpy'; `interpolation`='linear'; `clean_infeasible`=True | 1 |
| cell8:7 | `planning.problems.PlanningProblem.replace` | `changes`={'discount_rate': 0.2} |  | 1 |
| cell8:9 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve` | `record_history`=True | `verbose`=False | 1 |
| cell9:3 | `GridField.__call__` | `x`=ndarray[2]=[0.0, 0.0] |  | 1 |
| cell9:4 | `GridField.__call__` | `x`=ndarray[2]=[3.141593, 0.0] |  | 1 |
| cell9:5 | `QuadraticField.__call__` | `x`=ndarray[2]=[0.0, 0.0] |  | 1 |
| cell11:1 | `planning.problems.PlanningProblem.compare` | `dt`=0.05; `episode_length`=8.0; `entries`={'LQR': <PlanningSolution>, 'VI': <PlanningSolution>} | `solver`='rk4'; `backend`='auto' | 1 |
| cell12:1 | `planning.comparison.Comparison.plot_control_law` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell13:1 | `planning.comparison.Comparison.plot_cost_to_go` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell15:1 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner.animate_cost_to_go` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell16:1 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner.animate_control_law` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell18:2 | `DiagramSystem.compute_trajectory` | `tf`=8.0; `x0`=ndarray[2]=[0.0, 0.0] | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell19:1 | `DiagramSystem.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell21:2 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=ndarray[2]=[2.641593, 0.0]; `cost`=<QuadraticCost>; `U`=<BoxInputSet>; `horizon`=4.0 | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell21:4 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=10; `transcription`='single_shooting'; `backend`='jax'; `method`='adam'; `n_iterations`=30; `method_numbers`={'learning_rate': 0.2} | `use_hessian`=False | 1 |
| cell21:5 | `planning.problems.PlanningProblem.replace` | `changes`={'horizon': 1.0} |  | 1 |
| cell21:13 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.compile` |  |  | 1 |
| cell22:1 | `planning.trajectory_optimization.compiled.CompiledTrajectoryPlanner.initial` |  |  | 1 |
| cell22:2 | `planning.trajectory_optimization.compiled.CompiledTrajectoryPlanner.solve` | `z0`=ndarray[12]=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,... |  | 1 |
| cell22:3 | `planning.trajectory_optimization.compiled.CompiledTrajectoryPlanner.command` | `z`=ndarray[12]=[4.779207, 4.682116, 4.504844, 4.285784, 4.01516, 3.676...; `x`=ndarray[2]=[2.641593, 0.0]; `t`=0.0 |  | 1 |
| cell22:7 | `planning.trajectory_optimization.compiled.CompiledTrajectoryPlanner.predict_start` | `x`=ndarray[2]=[2.641593, 0.0]; `u`=ndarray[1]=[4.779207]; `t`=0.0; `delta`=0.1 |  | 1 |
| cell22:8 | `planning.trajectory_optimization.compiled.CompiledTrajectoryPlanner.shift` | `z`=ndarray[12]=[4.779207, 4.682116, 4.504844, 4.285784, 4.01516, 3.676...; `t`=0.1 |  | 1 |
| cell22:12 | `planning.trajectory_optimization.compiled.CompiledTrajectoryPlanner.solve` | `params`={'x0': ndarray[2]=[2.641783, 0.003829], 't0': 0.1, 'plant': {'m': 1...; `z0`=ndarray[12]=[4.682116, 4.504844, 4.285784, 4.01516, 3.676325, 3.235... |  | 1 |
| cell23:2 | `planning.trajectory_optimization.compiled.CompiledTrajectoryPlanner.solution` | `z`=ndarray[12]=[4.779207, 4.682116, 4.504844, 4.285784, 4.01516, 3.676...; `status`={'success': True, 'n_iterations': 30, 'J': 1.6288170689} |  | 1 |
| cell25:3 | `planning.trajectory_optimization.mpc.predictive.ModelPredictiveController` | `planner`=<TrajectoryOptimizationPlanner> | `delay`=False; `warm_start`=True; `verbose`=False | 1 |
| cell26:1 | `planning.problems.PlanningProblem.compile` | `controller`=<ModelPredictiveController>; `substeps`=1; `backend`='jax' | `solver`='rk4' | 1 |
| cell26:2 | `planning.evaluator.ProblemEvaluator.evaluate` |  | `trajectories`=False | 1 |
| cell27:1 | `planning.evaluator.ProblemEvaluator.trajectory` |  |  | 1 |
| cell28:1 | `SampledDiagramSystem.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |

Attributes and properties: `J.loop`, `mpc.inputs`, `mpc.outputs`, `mpc.subsystems`, `plan.controller`, `plan.family`, `plan.open_loop`, `plan.params`, `plan.record`, `plan.success`, `plan.trajectory`, `plant.input_box`, `pv.knot_spacing`, `pv.n_z`, `pv.params`, `pv.predicts`, `rebuilt.record`, `rebuilt.trajectory`, `vi_loop.n`, `vi_solution.controller`.

Operators: `vi_solution.controller @ plant` (MatMult), `mpc % 0.1` (Mod).

Systems built: `TrajectorySource` (block, library x2), `StateFeedback` (other, library x1), `DiagramSystem` (other, library x3), `SampledDiagramSystem` (other, library x4), `SampledSystem` (other, library x5), `LinearizedSystem` (other, library x1), `Pendulum` (plant, script, library x9), `LookupPolicy` (other, library x1), `ModelPredictiveController` (other, script, library x1), `PlanCommand` (other, library x1), `PlanMemory` (other, library x1), `PlanSolver` (other, library x1).

Lines run per package: core 2220, planning 1431, core.compile.evaluators 739, planning.trajectory_optimization 682, planning.dynamic_programming 630, core.compile 385, core.discrete 352, graphical 273, optimization 273, analysis 259, optimization.evaluators 237, planning.trajectory_optimization.mpc 185, simulation 183, dynamics.abstraction 171, graphical.signals 167, dynamics.catalog.pendulum 166, optimization.optimizers 159, graphical.common 146, graphical.animation 117, graphical.figure_renderers 102, blocks 99, core.facades 95, control 78, simulation.solvers 63, graphical.phase_plane 37, graphical.control 26, graphical.catalog 24, minilink 13, catalog 4, dynamics 4.

### `tutorials/core/09_plots_and_animations.ipynb`

ok, 16.3 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell2:8 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell2:10 | `Pendulum.compute_trajectory` | `tf`=6.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell4:1 | `Pendulum.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell7:1 | `Pendulum.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell7:1 | `graphical.common.plot_result.PlotResult.save` | `file_name`=<pathlib._local.PosixPath> |  | 1 |
| cell9:1 | `Pendulum.plot_trajectory` | `traj`=<Trajectory>; `renderer`='plotly' | `show`=True | 1 |
| cell11:3 | `core.geometry.shapes.Sphere` | `center`=(4.0, 0.3); `radius`=0.4 |  | 1 |
| cell11:3 | `planning.spatial.scene.Scene` | `obstacles`=[<Sphere>] |  | 1 |
| cell11:4 | `core.geometry.paths.from_waypoints` | `waypoints`=[[0, 0], [5, 1], [10, 0]] | `kind`='polyline'; `closed`=False | 1 |
| cell11:4 | `planning.spatial.track.ReferenceTrack` | `path`=<PolylinePath>; `half_width`=0.8 |  | 1 |
| cell11:6 | `planning.spatial.scene.Scene.plot` | `show`=False | `show_obstacles`=True; `show_density`=True; `show_clearance_contour`=False; `renderer`='matplotlib' | 1 |
| cell11:7 | `planning.spatial.track.ReferenceTrack.plot` | `ax`=<matplotlib.axes._axes.Axes> | `show_waypoints`=True; `renderer`='matplotlib'; `show`=True | 1 |
| cell11:8 | `graphical.common.plot_result.PlotResult.show` |  |  | 1 |
| cell13:4 | `Pendulum.plot_phase_plane` | `traj`=<Trajectory>; `ax`=<matplotlib.axes._axes.Axes> | `streamplot`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell13:5 | `Pendulum.plot_pzmap` | `ax`=<matplotlib.axes._axes.Axes> | `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| cell16:1 | `Pendulum.plot_trajectory` | `traj`=<Trajectory>; `show`=False | `renderer`='matplotlib' | 1 |
| cell16:3 | `graphical.common.plot_result.PlotResult.show` |  |  | 1 |
| cell19:4 | `Pendulum.compute_trajectory` | `tf`=6.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell19:11 | `graphical.figure.FigureSpec` | `panels`=(<Panel>) | `title`=''; `share_x`=False | 1 |
| cell19:13 | `graphical.figure.Panel` | `layers`=(<Heatmap>, <Contour>, <Trace>); `title`='a level set and a run'; `x_label`='θ'; `y_label`='ω' | `z_label`=''; `x_log`=False; `equal_aspect`=False; `is_3d`=False; `legend`=True | 1 |
| cell19:15 | `graphical.figure.Heatmap` | `x`=ndarray[41]:float64; `y`=ndarray[41]:float64; `z`=ndarray[41, 41]:float64; `cmap`='YlOrRd'; `colorbar`='V' | `shading`='smooth' | 1 |
| cell19:16 | `graphical.figure.Contour` | `x`=ndarray[41]:float64; `y`=ndarray[41]:float64; `z`=ndarray[41, 41]:float64; `levels`=(1.0); `color`='black'; `label`='V = 1' | `filled`=False; `dash`='solid' | 1 |
| cell19:17 | `graphical.figure.Trace` | `x`=ndarray[10001]:float64; `y`=ndarray[10001]:float64; `color`='#1f77b4'; `label`='run' | `mode`='lines'; `marker`='o'; `dash`='solid'; `fill`=False; `arrows`=False | 1 |
| cell19:25 | `graphical.figure.draw` | `spec`=<FigureSpec> | `renderer`='matplotlib'; `show`=True | 1 |
| cell20:1 | `graphical.figure.draw` | `spec`=<FigureSpec>; `renderer`='plotly' | `show`=True | 1 |
| cell22:1 | `Pendulum.animate` | `traj`=<Trajectory> | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell23:1 | `Pendulum.animate` | `traj`=<Trajectory>; `show`=False | `is_3d`=False; `renderer`='matplotlib' | 1 |
| cell23:1 | `graphical.common.animation_result.AnimationResult.save` | `file_name`=<pathlib._local.PosixPath> |  | 1 |
| cell24:1 | `Pendulum.animate` | `traj`=<Trajectory>; `renderer`='plotly' | `is_3d`=False; `show`=True | 1 |
| cell26:1 | `Pendulum.animate` | `traj`=<Trajectory>; `renderer`='meshcat'; `show`=False | `is_3d`=False | 1 |
| cell26:1 | `graphical.common.animation_result.AnimationResult.save` | `file_name`=<pathlib._local.PosixPath> |  | 1 |
| cell29:1 | `control.siso.PID` | `Kp`=5.0 | `ports`='error' | 1 |
| cell29:1 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell29:2 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| cell30:1 | `graphical.common.plot_result.PlotResult.save` | `file_name`=<pathlib._local.PosixPath> |  | 1 |

Attributes and properties: `first.axes`, `other.x`, `pendulum.x0` (set), `result.axes`, `result.renderer`, `result.spec`.

Systems built: `PID` (other, script), `DiagramSystem` (other, library x1), `Pendulum` (plant, script).

Lines run per package: core 1402, graphical.animation.renderers 784, core.compile.evaluators 392, analysis 334, graphical.animation 283, graphical.figure_renderers 255, planning.spatial 240, graphical.diagrams 220, core.compile 215, graphical.common 179, dynamics.catalog.pendulum 177, simulation 172, graphical 160, core.discrete 143, core.geometry 136, dynamics.abstraction 134, graphical.signals 124, core.facades 102, graphical.phase_plane 102, control 71, simulation.solvers 63, graphical.control 36, blocks 24, graphical.catalog 24, minilink 13, catalog 4, dynamics 4, planning 4.

### `tutorials/showcase_minilink.ipynb`

ok, 360.96 s under tracing.

| Where | Call | Written | Option defaults | n |
| --- | --- | --- | --- | ---: |
| cell3:8 | `SimplePendulum.__init__` | `state_dim`=2; `input_dim`=1; `output_dim`=1 | `expose_state`=False | 1 |
| cell3:18 | `control.siso.PID` | `Kp`=10.0; `Ki`=1.0; `Kd`=2.0 | `ports`='error' | 1 |
| cell3:20 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| cell5:1 | `DiagramSystem.of` | `block`='plant' |  | 1 |
| cell5:2 | `DiagramSystem.compute_trajectory` | `tf`=10.0 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell6:1 | `DiagramSystem.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell8:3 | `dynamics.catalog.pendulum.pendulum.Pendulum` |  |  | 1 |
| cell8:6 | `Pendulum.plot_bode` |  | `margins`=True; `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| cell9:1 | `Pendulum.plot_root_locus` | `x_bar`=ndarray[2]=[3.141593, 0.0] | `method`='auto'; `renderer`='matplotlib'; `show`=True | 1 |
| cell10:1 | `Pendulum.compute_trajectory` | `tf`=6.0; `x0`=[2.0, 0.0] | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell10:2 | `Pendulum.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell11:1 | `Pendulum.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell13:4 | `control.design.lqr` | `sys`=<Pendulum>; `Q`=ndarray[2, 2]=[[1.0, 0.0], [0.0, 1.0]]; `R`=ndarray[1, 1]=[[1.0]]; `x_bar`=ndarray[2]=[3.141593, 0.0] | `method`='auto' | 1 |
| cell13:5 | `analysis.lyapunov.region_of_attraction` | `sys`=<DiagramSystem>; `x_bar`=ndarray[2]=[3.141593, 0.0] | `method`='lyapunov' | 1 |
| cell13:6 | `analysis.lyapunov.plot_region_of_attraction` | `sys`=<DiagramSystem>; `regions`=<EllipsoidSet> | `basin`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell15:1 | `DiagramSystem.compute_trajectory` | `tf`=4.0; `x0`=[2.1415926536, 0.0] | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell15:2 | `DiagramSystem.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell17:3 | `QuadraticCost.from_system` | `sys`=<Pendulum>; `x_bar`=ndarray[2]=[3.141593, 0.0]; `S`=ndarray[2, 2]=[[100.0, 0.0], [0.0, 100.0]] |  | 1 |
| cell17:4 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=[0.0, 0.0]; `Xf`=<BallSet>; `horizon`=6.0; `cost`=<QuadraticCost>; `X`=<BoxSet>; `U`=<BoxInputSet> | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell17:7 | `core.sets.BallSet` | `center`=ndarray[2]=[3.141593, 0.0]; `radius`=0.2 |  | 1 |
| cell19:3 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=60 | `method`='slsqp'; `backend`='numpy'; `use_hessian`=False | 1 |
| cell19:3 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.solve` | `live_plot`=True | `verbose`=False; `record_history`=False | 1 |
| cell20:1 | `planning.results.PlanningSolution.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell22:3 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner` | `problem`=<PlanningProblem>; `x_grid`=(101, 101); `u_grid`=(11); `dt`=0.05 | `solver`='euler'; `method`='table'; `backend`='numpy'; `interpolation`='linear'; `clean_infeasible`=True | 1 |
| cell22:6 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve` | `record_history`=True | `verbose`=False | 1 |
| cell22:7 | `planning.results.PlanningSolution.plot_cost_to_go` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell23:1 | `planning.dynamic_programming.dp.DynamicProgrammingPlanner.animate_cost_to_go` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell24:1 | `planning.results.PlanningSolution.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell26:3 | `planning.search.rrt.RRTPlanner` | `problem`=<PlanningProblem>; `seed`=0 | `return_best_effort`=True; `nearest_method`='brute_force' | 1 |
| cell26:4 | `planning.search.rrt.RRTPlanner.solve` |  | `verbose`=False | 1 |
| cell26:5 | `planning.search.rrt.RRTPlanner.plot_tree` |  | `path_style`='dense'; `renderer`='matplotlib'; `show`=True | 1 |
| cell27:1 | `planning.results.PlanningSolution.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell29:14 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `cost`=<script SwingUpCost>; `horizon`=inf; `x0`=<Uniform>; `U`=<BoxInputSet> | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell29:18 | `core.distributions.Uniform` | `lower`=[-3.1415926536, -1.0]; `upper`=[3.1415926536, 1.0] |  | 1 |
| cell29:21 | `learning.reinforcement_learning.planner.ReinforcementLearningPlanner` | `problem`=<PlanningProblem>; `dt`=0.05; `features`=<function <lambda> (script)>; `hidden`=(32, 32); `n_rollouts`=64; `n_steps_per_update`=32; `gamma`=0.97; `method_numbers`={'batch_size': 256, 'learning_rate': 0.003} | `activation`='tanh'; `normalize`=True; `method`='ppo'; `solver`='rk4'; `reward`='running' | 1 |
| cell29:32 | `learning.reinforcement_learning.planner.ReinforcementLearningPlanner.solve` | `n_timesteps`=120000 | `verbose`=False | 1 |
| cell29:33 | `learning.reinforcement_learning.planner.ReinforcementLearningPlanner.plot_learning_curve` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell30:2 | `DiagramSystem.compute_trajectory` | `tf`=8.0; `dt`=0.01; `x0`=[0.05, 0.0] | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell30:3 | `DiagramSystem.animate` |  | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell32:4 | `planning.problems.PlanningProblem.replace` | `changes`={'horizon': 2.0, 'Xf': None} |  | 1 |
| cell32:5 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=20; `backend`='jax' | `method`='slsqp'; `use_hessian`=False | 1 |
| cell32:6 | `planning.trajectory_optimization.mpc.predictive.ModelPredictiveController` | `planner`=<TrajectoryOptimizationPlanner> | `delay`=False; `warm_start`=True; `verbose`=False | 1 |
| cell32:9 | `SampledDiagramSystem.compute_trajectory` | `tf`=6.0 | `backend`='numpy'; `record`='plant'; `show`=False; `verbose`=False | 1 |
| cell33:1 | `SampledDiagramSystem.animate` | `traj`=<Trajectory>; `overlays`=[<SceneHistory>] | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell33:1 | `planning.trajectory_optimization.mpc.viz.mpc_animation_overlays` | `rollout`=<Trajectory>; `mpc`=<ModelPredictiveController>; `loop`=<SampledDiagramSystem> | `trail`=True; `scene_color`='tab:red' | 1 |
| cell35:1 | `core.distributions.Uniform` | `lower`=0.8; `upper`=1.2 |  | 1 |
| cell35:1 | `planning.problems.PlanningProblem.replace` | `changes`={'distributions': {'plant': {'m': <Uniform>}}} |  | 1 |
| cell35:2 | `planning.problems.PlanningProblem.compare` | `n_trials`=20; `entries`={'VI': <PlanningSolution>, 'RRT': <PlanningSolution>, 'TrajOpt': <P... | `solver`='rk4'; `backend`='auto' | 1 |
| cell36:1 | `planning.comparison.Comparison.plot_simulated_trajectory` |  | `title`='simulation'; `renderer`='matplotlib'; `show`=True | 1 |
| cell39:5 | `QuadraticCost.from_system` | `sys`=<Pendulum>; `R`=ndarray[1, 1]=[[0.1]] |  | 1 |
| cell39:6 | `planning.problems.PlanningProblem` | `sys`=<Pendulum>; `x0`=[2.0, 0.0]; `horizon`=5.0; `cost`=<QuadraticCost> | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell39:7 | `core.distributions.Uniform` | `lower`=0.8; `upper`=1.2 |  | 1 |
| cell39:7 | `planning.problems.PlanningProblem.replace` | `changes`={'distributions': {'plant': {'m': <Uniform>}}} |  | 1 |
| cell39:8 | `control.impedance.Impedance` | `Kp`=1.0; `Kd`=1.0 | `tracking_ref`=False | 1 |
| cell39:8 | `planning.problems.PlanningProblem.compile` | `controller`=<Impedance>; `backend`='jax' | `solver`='rk4' | 1 |
| cell39:9 | `planning.evaluator.ProblemEvaluator.realize` | `key`=0; `n_trials`=20 |  | 1 |
| cell39:11 | `planning.evaluator.<unnamed function>` | `args`=({'controller': {'Kp': ndarray[1, 1]=[[1.0]], 'Kd': ndarray[1, 1]=[... |  | 1 |
| cell41:5 | `planning.evaluator.ProblemEvaluator.program` | `wrt`=['controller.Kp', 'controller.Kd']; `bounds`={'controller.Kp': (0.0, 50.0), 'controller.Kd': (0.0, 20.0)}; `params`={'controller': {'Kp': ndarray[1, 1]=[[1.0]], 'Kd': ndarray[1, 1]=[[... |  | 1 |
| cell41:6 | `optimization.optimizer.Optimizer` | `program`=<MathematicalProgram> | `method`='auto'; `use_hessian`=False | 1 |
| cell41:6 | `optimization.optimizer.Optimizer.solve` |  | `verbose`=False | 1 |
| cell43:1 | `planning.evaluator.ProblemEvaluator.program.<locals>.unpack` | `z`=ndarray[2]=[0.777875, 3.542029] |  | 1 |
| cell43:2 | `planning.evaluator.ProblemEvaluator.trajectory` | `params`={'controller': {'Kp': ndarray[1, 1]=[[0.777875]], 'Kd': ndarray[1, ... |  | 1 |
| cell43:3 | `DiagramSystem.plot_trajectory` | `traj`=<Trajectory> | `renderer`='matplotlib'; `show`=True | 1 |
| cell44:1 | `DiagramSystem.animate` | `traj`=<Trajectory> | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell46:2 | `Pendulum.rollout_batch` | `x0`=ndarray[1000, 2]:float64; `tf`=5.0; `dt`=0.005; `backend`='jax' | `solver`='rk4' | 1 |
| cell50:4 | `dynamics.catalog.pendulum.cartpole.CartPole` |  |  | 1 |
| cell50:9 | `planning.problems.PlanningProblem` | `sys`=<CartPole>; `horizon`=4.0; `x0`=[-2.0, 1.0, 0.0, 0.0]; `Xf`=<SingletonSet>; `cost`=<QuadraticCost>; `U`=<BoxInputSet> | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell50:13 | `core.sets.SingletonSet` | `point`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] |  | 1 |
| cell50:14 | `QuadraticCost.from_system` | `sys`=<CartPole>; `Q`=ndarray[4, 4]:float64; `R`=ndarray[1, 1]=[[0.01]]; `x_bar`=ndarray[4]=[0.0, 3.141593, 0.0, 0.0] |  | 1 |
| cell50:19 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=40; `transcription`='direct_collocation'; `backend`='jax'; `method`='slsqp' | `use_hessian`=False | 1 |
| cell50:25 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.solve` |  | `verbose`=False; `live_plot`=False; `record_history`=False | 1 |
| cell50:26 | `planning.results.PlanningSolution.plot_trajectory` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell51:1 | `graphical.animation.primitives.camera_matrix` | `target`=(-1.0, 0.75, 0.0); `scale`=3.6 |  | 1 |
| cell51:1 | `planning.results.PlanningSolution.animate` | `camera`=ndarray[4, 4]:float64 | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell53:19 | `blocks.sources.TrajectorySource` | `t`=[0.0, 0.5, 2.0, 2.5, 4.0, 4.5, 6.0, 6.5, ...]; `values`=ndarray[3, 9]:float64 | `hold`='linear'; `port`='y' | 1 |
| cell53:21 | `dynamics.catalog.manipulators.ur5.UR5Manipulator` |  |  | 1 |
| cell53:22 | `UR5Manipulator.inverse_kinematics` | `p_d`=ndarray[3]=[-0.5, 0.0, 0.5]; `q_guess`=[0.0, -1.0, 1.2, -1.4, 0.0, 0.0] | `method`='auto' | 1 |
| cell53:23 | `UR5Manipulator.q2x` | `q`=ndarray[6]=[-0.387975, -1.185002, 1.0188, 1.420224, 0.236597, 0.0]; `v`=ndarray[6]=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0] |  | 1 |
| cell53:25 | `control.robotic.TaskImpedance` | `plant`=<UR5Manipulator>; `gravity_comp`=True; `Kp`=[100.0, 100.0, 100.0]; `Kd`=[20.0, 20.0, 20.0]; `show_task_force`=True; `task_force_scale`=0.08 | `tracking_ref`=False | 1 |
| cell53:34 | `DiagramSystem.plot_diagram` |  | `expand`=True; `show`=True | 1 |
| cell54:1 | `DiagramSystem.compute_trajectory` | `tf`=8.5; `n_samples`=260 | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell54:2 | `DiagramSystem.plot_trajectory` | `signals`=((<TrajectorySource>, 'y'), (<UR5Manipulator>, 'p')) | `renderer`='matplotlib'; `show`=True | 1 |
| cell55:1 | `DiagramSystem.animate` | `traj`=<Trajectory>; `renderer`='meshcat'; `is_3d`=True | `show`=True | 1 |
| cell57:19 | `core.geometry.paths.circuit_waypoints` | `length`=12.0; `width`=8.0; `radius`=2.0 |  | 1 |
| cell57:20 | `core.geometry.paths.from_waypoints` | `waypoints`=ndarray[146, 2]:float64 | `kind`='polyline'; `closed`=False | 1 |
| cell57:20 | `planning.spatial.track.ReferenceTrack` | `path`=<PolylinePath>; `half_width`=0.6 |  | 1 |
| cell57:22 | `core.geometry.shapes.Sphere` | `center`=(2.0, 3.87); `radius`=0.25 |  | 2 |
| cell57:22 | `planning.spatial.scene.Scene` | `obstacles`=[<Sphere>, <Sphere>] |  | 1 |
| cell58:7 | `dynamics.catalog.vehicles.racecar.UdeSRacecarDyn` | `named_ports`=False | `wheel_angles`=False | 1 |
| cell58:19 | `planning.spatial.collision.mount` | `geometry`=<Sphere>; `on`=<UdeSRacecarDyn> | `frame`='body' | 1 |
| cell58:19 | `planning.spatial.collision.point_probe` |  |  | 1 |
| cell58:20 | `planning.spatial.collision.car_outline` | `length`=0.34; `width`=0.2; `margin`=0.02 |  | 1 |
| cell58:20 | `planning.spatial.collision.mount` | `geometry`=(<Sphere>, <Sphere>, <Sphere>, <Sphere>, <Sphere>, <Sphere>, <Spher...; `on`=<UdeSRacecarDyn> | `frame`='body' | 1 |
| cell58:24 | `QuadraticCost.from_system` | `sys`=<UdeSRacecarDyn>; `Q`=ndarray[9, 9]:float64; `R`=ndarray[2, 2]=[[0.0005, 0.0], [0.0, 60.0]]; `S`=ndarray[9, 9]:float64; `x_bar`=ndarray[9]=[0.0, 0.0, 0.0, 4.5, 0.0, 0.0, 90.0, 0.0, 10.0]; `u_bar`=ndarray[2]=[10.0, 0.0] |  | 1 |
| cell58:32 | `core.fields.Field.as_cost` | `weight`=60.0; `shaping`=<QuadraticExcess> |  | 1 |
| cell58:32 | `planning.spatial.track.ReferenceTrack.distance_field` | `body`=<BoundCollisionBody> |  | 1 |
| cell58:33 | `core.shaping.quadratic_excess` | `threshold`=0.05 |  | 1 |
| cell58:35 | `core.fields.Field.as_cost` | `weight`=200.0; `shaping`=<QuadraticHinge> |  | 1 |
| cell58:35 | `planning.spatial.track.ReferenceTrack.corridor_field` | `body`=<BoundCollisionBody> |  | 1 |
| cell58:36 | `core.shaping.quadratic_hinge` | `threshold`=0.0 |  | 1 |
| cell58:38 | `core.fields.Field.as_cost` | `weight`=400.0; `shaping`=<QuadraticHinge> |  | 1 |
| cell58:38 | `planning.spatial.scene.Scene.clearance_field` | `body`=<BoundCollisionBody> |  | 1 |
| cell58:39 | `core.shaping.quadratic_hinge` | `threshold`=0.3 |  | 1 |
| cell59:13 | `planning.problems.PlanningProblem` | `sys`=<UdeSRacecarDyn>; `x0`=ndarray[9]=[0.121885, -3.85, 0.0, 4.5, 0.0, 0.0, 90.0, 0.0, 10.0]; `cost`=<SumCost>; `horizon`=1.2; `X`=<BoxSet>; `U`=<BoxInputSet> | `penalize_failure`=False; `criterion`='expectation' | 1 |
| cell59:21 | `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | `problem`=<PlanningProblem>; `n_steps`=12; `transcription`='direct_collocation'; `backend`='jax'; `method`='slsqp'; `options`={'maxiter': 60, 'ftol': 1.0} | `use_hessian`=False | 1 |
| cell59:29 | `planning.trajectory_optimization.mpc.predictive.ModelPredictiveController` | `planner`=<TrajectoryOptimizationPlanner>; `delay`=True | `warm_start`=True; `verbose`=False | 1 |
| cell60:6 | `dynamics.catalog.vehicles.racecar.UdeSRacecarDyn` | `named_ports`=False | `wheel_angles`=False | 1 |
| cell60:13 | `SampledDiagramSystem.compute_trajectory` | `tf`=10.3; `dt`=0.002 | `backend`='numpy'; `record`='plant'; `show`=False; `verbose`=False | 1 |
| cell60:14 | `core.trajectory.Trajectory.resample` | `n_samples`=155 |  | 1 |
| cell60:15 | `planning.trajectory_optimization.mpc.viz.mpc_animation_overlays` | `rollout`=<Trajectory>; `mpc`=<ModelPredictiveController>; `loop`=<SampledDiagramSystem>; `scene`=<Scene>; `track`=<ReferenceTrack>; `traj`=<Trajectory> | `trail`=True; `scene_color`='tab:red' | 1 |
| cell60:21 | `planning.trajectory_optimization.mpc.viz.plant_run` | `rollout`=<Trajectory>; `loop`=<SampledDiagramSystem> |  | 1 |
| cell61:1 | `SampledDiagramSystem.animate` | `traj`=<Trajectory>; `renderer`='meshcat'; `speed`=2.0; `overlays`=[<TrackCorridorOverlay>, <SceneVisualizer>, <SceneHistory>] | `is_3d`=False; `show`=True | 1 |
| cell63:5 | `dynamics.catalog.aerial.rocket.Rocket` |  |  | 1 |
| cell63:26 | `planning.problems.PlanningProblem` | `sys`=<Rocket>; `cost`=<script LandingCost>; `horizon`=15.0; `x0`=<Gaussian>; `penalize_failure`=True; `failure_cost`=100.0; `X`=<BoxSet>; `U`=<BoxInputSet> | `criterion`='expectation' | 1 |
| cell63:30 | `core.distributions.Gaussian` | `mean`=[0.0, 20.0, 0.0, 0.0, 0.0, 0.0]; `std`=[10.0, 8.0, 0.3, 2.0, 2.0, 0.3] |  | 1 |
| cell63:36 | `learning.reinforcement_learning.planner.ReinforcementLearningPlanner` | `problem`=<PlanningProblem>; `dt`=0.05; `features`=<function <lambda> (script)>; `hidden`=(64, 64); `method`='ppo'; `n_rollouts`=64; `n_steps_per_update`=32; `gamma`=0.995; `log_std_init`=-1.0; `seed`=0; `method_numbers`={'batch_size': 256, 'learning_rate': 0.001} | `activation`='tanh'; `normalize`=True; `solver`='rk4'; `reward`='running' | 1 |
| cell63:50 | `learning.reinforcement_learning.planner.ReinforcementLearningPlanner.solve` | `n_timesteps`=4000000 | `verbose`=False | 1 |
| cell63:51 | `learning.reinforcement_learning.planner.ReinforcementLearningPlanner.plot_learning_curve` |  | `renderer`='matplotlib'; `show`=True | 1 |
| cell64:2 | `DiagramSystem.compute_trajectory` | `tf`=7.0; `dt`=0.01; `x0`=[6.0, 14.0, 0.0, 0.0, 0.0, 0.0] | `show`=False; `backend`='numpy'; `verbose`=False; `solver_warnings`='warn'; `record`='plant' | 1 |
| cell64:3 | `DiagramSystem.animate` | `camera`=ndarray[4, 4]:float64 | `is_3d`=False; `renderer`='matplotlib'; `show`=True | 1 |
| cell64:3 | `graphical.animation.primitives.camera_matrix` | `target`=(3.0, 7.0, 0.0); `scale`=8.0 |  | 1 |

Attributes and properties: `J.loop`, `arm.x0` (set), `best.z`, `car.camera_scale` (set), `car.params`, `car.skin` (set), `car.x0` (set), `cartpole.input_box`, `cartpole.inputs`, `model.input_box`, `model.n`, `model.params`, `model.state`, `model.state_box`, `pilot.controller`, `plant.input_box`, `plant.state_box`, `ppo.controller`, `rocket.input_box`, `rocket.inputs`, `rocket.params`, `rocket.state`, `rocket.state_box`.

Operators: `pid @ SimplePendulum()` (MatMult), `lqr(plant, Q=np.eye(2), R=np.eye(1), x_bar=up) @ plant` (MatMult), `ppo.controller @ plant` (MatMult), `mpc @ plant` (MatMult), `target >> impedance @ arm` (RShift), `impedance @ arm` (MatMult), `(racing_mpc % 0.1) @ car` (MatMult), `racing_mpc % 0.1` (Mod), `pilot.controller @ rocket` (MatMult).

Systems built: `SimplePendulum` (other, on `DynamicSystem`, script), `MLP` (block, library x6), `Error` (block, library x1), `TrajectorySource` (block, script, library x3), `UnitDelay` (block, library x1), `Impedance` (other, script), `NeuralPolicy` (other, library x4), `TaskImpedance` (other, script), `PID` (other, script), `StateFeedback` (other, library x1), `DiagramSystem` (other, library x14), `SampledDiagramSystem` (other, library x23), `SampledSystem` (other, library x12), `LinearizedSystem` (other, library x1), `Rocket` (plant, script), `UR5Manipulator` (plant, script), `CartPole` (plant, script), `Pendulum` (plant, script, library x28), `UdeSRacecarDyn` (plant, script, library x6), `LookupPolicy` (other, library x1), `ModelPredictiveController` (other, script, library x2), `PlanCommand` (other, library x2), `PlanMemory` (other, library x2), `PlanSolver` (other, library x2).

Classes the script defines on minilink bases: `SimplePendulum` (core.system.DynamicSystem), `SwingUpCost` (core.costs.CostFunction), `LandingCost` (core.costs.CostFunction).

Lines run per package: core 2793, planning 1774, core.compile.evaluators 896, dynamics.catalog.vehicles 766, analysis 730, planning.trajectory_optimization 625, planning.dynamic_programming 567, graphical.animation 502, control 483, learning.reinforcement_learning 461, core.compile 392, core.discrete 376, planning.search 367, graphical.catalog 357, dynamics.catalog.manipulators 345, graphical.animation.renderers 293, optimization.evaluators 293, dynamics.abstraction 264, planning.trajectory_optimization.mpc 262, dynamics.catalog.pendulum 260, optimization 258, graphical 257, planning.spatial 236, graphical.diagrams 223, graphical.signals 218, simulation 207, core.geometry 192, core.facades 185, blocks 162, graphical.common 160, dynamics.catalog.aerial 158, learning.reinforcement_learning.algorithms 157, graphical.figure_renderers 141, optimization.optimizers 132, simulation.solvers 63, graphical.control 43, graphical.phase_plane 24, minilink 13, catalog 4, dynamics 4, learning 4.

## 3. String option values across the set

Every string-valued argument the callee received at a call from a script, by parameter name:
written at the call site or left at its default, in the hard set or in the tutorials only.
The callables are named by class or function and method.

| Parameter | Value | Written, hard | Default, hard | Tutorials only (written / default) |
| --- | --- | --- | --- | --- |
| `a` | 'PD' |  |  | `Comparison.difference` /  |
| `activation` | 'tanh' |  | `ReinforcementLearningPlanner` |  / `MLP` |
| `b` | 'LQR' |  |  | `Comparison.difference` /  |
| `backend` | 'auto' |  | `PlanningProblem.compare`, `PlanningProblem.compile`, `PlanningProblem.evaluate` |  / `DynamicSimulation.rollout_batch` |
| `backend` | 'jax' | `PlanningProblem.evaluate`, `RealtimeSimulator`, `TrajectoryOptimizationPlanner` |  | `DiagramSystem.compile`, `DynamicSimulation.rollout_batch`, `MathematicalProgram`, `PlanningProblem.compile` +1 /  |
| `backend` | 'numpy' |  | `DynamicProgrammingPlanner`, `DynamicSimulation.compute_trajectory`, `StepSimulation.compute_trajectory`, `TrajectoryOptimizationPlanner` |  / `Simulator`, `StepSimulation.compute_rollout`, `SystemSimulation.compile` |
| `block` | 'plant' |  |  | `WiredDiagramMixin.of` /  |
| `cmap` | 'YlOrRd' |  |  | `Heatmap` /  |
| `cmap` | 'bwr' |  |  |  / `SystemPlotting.plot_control_law`, `SystemPlotting.plot_input_output_map` |
| `color` | '#1f77b4' |  |  | `Trace` /  |
| `color` | 'black' |  |  | `Contour` /  |
| `colorbar` | 'V' |  |  | `Heatmap` /  |
| `criterion` | 'expectation' |  | `PlanningProblem` |  |
| `dash` | 'solid' |  |  |  / `Contour`, `Trace` |
| `frame` | 'body' |  | `mount` |  |
| `hold` | 'linear' |  | `TrajectorySource` |  |
| `hold` | 'zoh' |  | `WhiteNoise` |  |
| `id` | 'energy' |  |  | `System.add_output_port` /  |
| `id` | 'u' | `System.add_input_port` |  |  |
| `interpolation` | 'linear' |  | `DynamicProgrammingPlanner` |  |
| `kind` | 'polyline' |  | `from_waypoints` |  |
| `label` | 'V = 1' |  |  | `Contour` /  |
| `label` | 'run' |  |  | `Trace` /  |
| `marker` | 'o' |  |  |  / `Trace` |
| `method` | 'adam' |  |  | `Optimizer`, `TrajectoryOptimizationPlanner` /  |
| `method` | 'auto' | `Optimizer` | `DynamicAnimation.animate_modal`, `LQRPlanner`, `LinearAnalysis.linearize`, `LinearAnalysis.transfer_function` +13 |  / `LinearPlotting.plot_nyquist`, `linearize`, `plot_pzmap` |
| `method` | 'gd' |  |  | `Optimizer` /  |
| `method` | 'jax' |  |  | `plot_bode` /  |
| `method` | 'l-bfgs' |  |  | `Optimizer` /  |
| `method` | 'linear' |  |  |  / `GridField` |
| `method` | 'lyapunov' |  | `region_of_attraction` |  |
| `method` | 'ppo' |  | `ReinforcementLearningPlanner` |  |
| `method` | 'slsqp' | `TrajectoryOptimizationPlanner` | `TrajectoryOptimizationPlanner` |  |
| `method` | 'table' |  | `DynamicProgrammingPlanner` |  |
| `mode` | 'all' |  | `DynamicAnimation.animate_modal` |  |
| `mode` | 'hold' |  | `PygameInput` |  |
| `mode` | 'lines' |  |  |  / `Trace` |
| `mode` | 'rate' | `PygameInput` |  |  |
| `name` | 'J' |  |  | `SampledSignals.signal` /  |
| `name` | 'plant:u' |  |  | `SampledSignals.signal` /  |
| `name` | 'x' |  |  |  / `Trajectory.at` |
| `nearest_method` | 'brute_force' |  | `RRTPlanner` |  |
| `of` | 'f' | `SystemAnalysis.jacobian` |  |  |
| `output_port_id` | 'y' | `WiredDiagramMixin.connect_new_output_port` |  |  |
| `path_style` | 'dense' |  |  |  / `RRTPlanner.plot_tree` |
| `plot_renderer` | 'matplotlib' |  | `RealtimeSimulator` |  |
| `plot_renderer` | 'plotly' | `DynamicAnimation.game` |  |  |
| `port` | 'u' |  | `Demux` |  |
| `port` | 'x_ref' |  |  | `Step` /  |
| `port` | 'y' |  | `TrajectorySource`, `WhiteNoise` |  / `Source`, `Step` |
| `ports` | 'error' |  | `PID` |  / `P`, `PD`, `PI` |
| `ports` | 'reference' | `PI` |  | `P` /  |
| `record` | 'plant' |  | `DynamicSimulation.compute_trajectory`, `StepSimulation.compute_trajectory` |  / `StepSimulation.compute_rollout` |
| `renderer` | 'matplotlib' |  | `Comparison.plot_nominal_trajectory`, `Comparison.plot_simulated_trajectory`, `DynamicAnimation.animate_modal`, `DynamicPlotting.plot_phase_plane` +14 |  / `Comparison.plot_control_law`, `Comparison.plot_cost_to_go`, `LinearPlotting.plot_nyquist`, `PlanningSolution.animate` +15 |
| `renderer` | 'meshcat' | `DynamicAnimation.game`, `RealtimeSimulator`, `SystemAnimation.animate` |  | `SampledDiagramSystem.animate` /  |
| `renderer` | 'plotly' |  |  | `SystemAnimation.animate`, `SystemPlotting.plot_trajectory`, `draw` /  |
| `renderer` | 'pygame' | `RealtimeSimulator` |  |  |
| `reward` | 'running' |  | `ReinforcementLearningPlanner` |  |
| `role` | 'plant' | `Trajectory.of` |  |  |
| `scene_color` | 'tab:red' |  | `mpc_animation_overlays` |  |
| `shading` | 'smooth' |  |  |  / `Heatmap` |
| `solver` | 'euler' |  | `DynamicProgrammingPlanner` | `DynamicSimulation.compute_trajectory` /  |
| `solver` | 'rk4' |  | `MPPIPlanner`, `PlanningProblem.compare`, `PlanningProblem.compile`, `PlanningProblem.evaluate` +1 | `Simulator` / `ContinuousEvaluator.rollout_batch`, `DynamicAnalysis.discretize`, `DynamicSimulation.rollout_batch`, `PlanningProblem.discretize` +1 |
| `solver_warnings` | 'warn' |  | `DynamicSimulation.compute_trajectory` |  / `Simulator` |
| `source_port_id` | 'speed' | `WiredDiagramMixin.connect` |  |  |
| `source_port_id` | 'u' | `WiredDiagramMixin.connect` |  |  |
| `source_port_id` | 'u[0]' | `WiredDiagramMixin.connect` |  |  |
| `source_port_id` | 'u[1]' | `WiredDiagramMixin.connect` |  |  |
| `source_port_id` | 'y' | `WiredDiagramMixin.connect`, `WiredDiagramMixin.connect_new_output_port` |  |  |
| `source_sys_id` | 'bias' |  |  | `WiredDiagramMixin.connect` /  |
| `source_sys_id` | 'car' | `WiredDiagramMixin.connect` |  |  |
| `source_sys_id` | 'commands' | `WiredDiagramMixin.connect` |  |  |
| `source_sys_id` | 'controller' | `WiredDiagramMixin.connect` |  |  |
| `source_sys_id` | 'inner' |  |  | `WiredDiagramMixin.connect` /  |
| `source_sys_id` | 'input' | `WiredDiagramMixin.connect` |  |  |
| `source_sys_id` | 'limit' | `WiredDiagramMixin.connect` |  |  |
| `source_sys_id` | 'outer' |  |  | `WiredDiagramMixin.connect` /  |
| `source_sys_id` | 'plant' | `WiredDiagramMixin.connect` |  | `WiredDiagramMixin.connect_new_output_port` /  |
| `source_sys_id` | 'pose' | `WiredDiagramMixin.connect_new_output_port` |  |  |
| `source_sys_id` | 'position' |  |  | `WiredDiagramMixin.connect` /  |
| `source_sys_id` | 'source' |  |  | `WiredDiagramMixin.connect` /  |
| `source_sys_id` | 'speed_loop' | `WiredDiagramMixin.connect` |  |  |
| `source_sys_id` | 'src' |  |  | `WiredDiagramMixin.connect` /  |
| `source_sys_id` | 'step' |  |  | `WiredDiagramMixin.connect` /  |
| `source_sys_id` | 'velocity' |  |  | `WiredDiagramMixin.connect` /  |
| `sync` | 'locked' |  | `DynamicAnimation.game`, `RealtimeSimulator` |  |
| `sys_id` | 'bias' |  |  | `DiagramSystem.add_subsystem` /  |
| `sys_id` | 'car' | `DiagramSystem.add_subsystem` |  |  |
| `sys_id` | 'commands' | `DiagramSystem.add_subsystem` |  |  |
| `sys_id` | 'controller' | `DiagramSystem.add_subsystem` |  |  |
| `sys_id` | 'gain' |  |  | `DiagramSystem.add_subsystem` /  |
| `sys_id` | 'inner' |  |  | `DiagramSystem.add_subsystem` /  |
| `sys_id` | 'limit' | `DiagramSystem.add_subsystem` |  |  |
| `sys_id` | 'lpf' |  |  | `DiagramSystem.add_subsystem` /  |
| `sys_id` | 'mux' |  |  | `DiagramSystem.add_subsystem` /  |
| `sys_id` | 'outer' |  |  | `DiagramSystem.add_subsystem` /  |
| `sys_id` | 'plant' | `DiagramSystem.add_subsystem` |  |  |
| `sys_id` | 'pose' | `DiagramSystem.add_subsystem` |  |  |
| `sys_id` | 'position' |  |  | `DiagramSystem.add_subsystem` /  |
| `sys_id` | 'sat' |  |  | `DiagramSystem.add_subsystem` /  |
| `sys_id` | 'source' |  |  | `DiagramSystem.add_subsystem` /  |
| `sys_id` | 'speed_loop' | `DiagramSystem.add_subsystem` |  |  |
| `sys_id` | 'src' |  |  | `DiagramSystem.add_subsystem` /  |
| `sys_id` | 'step' |  |  | `DiagramSystem.add_subsystem` /  |
| `sys_id` | 'sum' |  |  | `DiagramSystem.add_subsystem` /  |
| `sys_id` | 'velocity' |  |  | `DiagramSystem.add_subsystem` /  |
| `target_port_id` | 'P_cmd' | `WiredDiagramMixin.connect` |  |  |
| `target_port_id` | 'delta_cmd' | `WiredDiagramMixin.connect` |  |  |
| `target_port_id` | 'in0' |  |  | `WiredDiagramMixin.connect` /  |
| `target_port_id` | 'in1' |  |  | `WiredDiagramMixin.connect` /  |
| `target_port_id` | 'r' | `WiredDiagramMixin.connect` |  |  |
| `target_port_id` | 'u' | `WiredDiagramMixin.connect` |  |  |
| `target_port_id` | 'x' | `WiredDiagramMixin.connect` |  |  |
| `target_port_id` | 'y' | `WiredDiagramMixin.connect` |  |  |
| `target_sys_id` | 'car' | `WiredDiagramMixin.connect` |  |  |
| `target_sys_id` | 'commands' | `WiredDiagramMixin.connect` |  |  |
| `target_sys_id` | 'controller' | `WiredDiagramMixin.connect` |  |  |
| `target_sys_id` | 'gain' |  |  | `WiredDiagramMixin.connect` /  |
| `target_sys_id` | 'inner' |  |  | `WiredDiagramMixin.connect` /  |
| `target_sys_id` | 'limit' | `WiredDiagramMixin.connect` |  |  |
| `target_sys_id` | 'mux' |  |  | `WiredDiagramMixin.connect` /  |
| `target_sys_id` | 'outer' |  |  | `WiredDiagramMixin.connect` /  |
| `target_sys_id` | 'plant' | `WiredDiagramMixin.connect` |  |  |
| `target_sys_id` | 'pose' | `WiredDiagramMixin.connect` |  |  |
| `target_sys_id` | 'position' |  |  | `WiredDiagramMixin.connect` /  |
| `target_sys_id` | 'sat' |  |  | `WiredDiagramMixin.connect` /  |
| `target_sys_id` | 'speed_loop' | `WiredDiagramMixin.connect` |  |  |
| `target_sys_id` | 'sum' |  |  | `WiredDiagramMixin.connect` /  |
| `target_sys_id` | 'velocity' |  |  | `WiredDiagramMixin.connect` /  |
| `title` | '' |  |  |  / `FigureSpec` |
| `title` | 'a level set and a run' |  |  | `Panel` /  |
| `title` | 'nominal trajectory' |  | `Comparison.plot_nominal_trajectory` |  |
| `title` | 'simulation' |  | `Comparison.plot_simulated_trajectory` |  |
| `transcription` | 'direct_collocation' | `TrajectoryOptimizationPlanner` |  |  |
| `transcription` | 'single_shooting' |  |  | `TrajectoryOptimizationPlanner` /  |
| `window` | 'auto' |  | `PygameInput` |  |
| `wrt` | 'd' | `SystemAnalysis.jacobian` |  |  |
| `wrt` | 'params' | `SystemAnalysis.jacobian` |  |  |
| `wrt` | 'u' | `SystemAnalysis.jacobian` |  |  |
| `wrt` | 'x' | `SystemAnalysis.jacobian` |  |  |
| `x_axis` | 't' |  |  | `plot_sampled_futures` /  |
| `x_label` | 'θ' |  |  | `Panel` /  |
| `y_label` | 'ω' |  |  | `Panel` /  |
| `z_label` | '' |  |  |  / `Panel` |

## 4. Per library package

Statements are coverage.py's count. A module counts as executed when any of its lines ran,
import included; the per-module tables in the JSON also give functions run.

| Package | Modules | Statements | Lines run, hard | Lines run, all | Modules never executed, hard | Modules never executed, all |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `minilink` | 1 | 15 | 13 | 13 | 0 | 0 |
| `minilink.analysis` | 13 | 1270 | 973 | 1036 | 2 | 1 |
| `minilink.blocks` | 9 | 501 | 325 | 405 | 2 | 0 |
| `minilink.catalog` | 1 | 4 | 4 | 4 | 0 | 0 |
| `minilink.control` | 10 | 1356 | 561 | 622 | 3 | 3 |
| `minilink.core` | 23 | 4108 | 2880 | 3350 | 0 | 0 |
| `minilink.core.compile` | 3 | 481 | 395 | 400 | 1 | 1 |
| `minilink.core.compile.evaluators` | 9 | 1393 | 948 | 1080 | 1 | 1 |
| `minilink.core.discrete` | 5 | 548 | 381 | 412 | 1 | 1 |
| `minilink.core.facades` | 5 | 363 | 192 | 276 | 1 | 1 |
| `minilink.core.geometry` | 3 | 260 | 192 | 193 | 0 | 0 |
| `minilink.dynamics` | 1 | 4 | 4 | 4 | 0 | 0 |
| `minilink.dynamics.abstraction` | 5 | 553 | 307 | 328 | 1 | 1 |
| `minilink.dynamics.catalog` | 1 | 0 | 0 | 0 | 1 | 1 |
| `minilink.dynamics.catalog.aerial` | 4 | 614 | 157 | 217 | 0 | 0 |
| `minilink.dynamics.catalog.astro` | 2 | 97 | 0 | 0 | 2 | 2 |
| `minilink.dynamics.catalog.equations` | 3 | 135 | 0 | 54 | 3 | 0 |
| `minilink.dynamics.catalog.manipulators` | 3 | 854 | 345 | 345 | 0 | 0 |
| `minilink.dynamics.catalog.marine` | 2 | 161 | 0 | 0 | 2 | 2 |
| `minilink.dynamics.catalog.mass_spring_damper` | 2 | 220 | 0 | 73 | 2 | 0 |
| `minilink.dynamics.catalog.pendulum` | 4 | 581 | 294 | 302 | 0 | 0 |
| `minilink.dynamics.catalog.vehicles` | 12 | 1971 | 1263 | 1463 | 0 | 0 |
| `minilink.estimation` | 3 | 148 | 117 | 117 | 0 | 0 |
| `minilink.experimental` | 2 | 309 | 0 | 0 | 2 | 2 |
| `minilink.experimental.engines` | 4 | 420 | 0 | 0 | 4 | 4 |
| `minilink.experimental.symbolic` | 1 | 0 | 0 | 0 | 1 | 1 |
| `minilink.experimental.symbolic.mechanics` | 6 | 597 | 0 | 0 | 6 | 6 |
| `minilink.graphical` | 6 | 639 | 266 | 444 | 2 | 0 |
| `minilink.graphical.animation` | 8 | 692 | 546 | 575 | 1 | 0 |
| `minilink.graphical.animation.renderers` | 8 | 1735 | 681 | 1050 | 1 | 1 |
| `minilink.graphical.catalog` | 6 | 964 | 503 | 521 | 1 | 1 |
| `minilink.graphical.common` | 8 | 305 | 160 | 189 | 1 | 1 |
| `minilink.graphical.control` | 2 | 44 | 43 | 43 | 0 | 0 |
| `minilink.graphical.diagrams` | 4 | 338 | 293 | 297 | 0 | 0 |
| `minilink.graphical.figure_renderers` | 3 | 359 | 236 | 280 | 1 | 1 |
| `minilink.graphical.phase_plane` | 2 | 149 | 96 | 102 | 0 | 0 |
| `minilink.graphical.signals` | 5 | 460 | 260 | 295 | 1 | 0 |
| `minilink.interfaces` | 2 | 160 | 0 | 0 | 2 | 2 |
| `minilink.learning` | 1 | 4 | 4 | 4 | 0 | 0 |
| `minilink.learning.reinforcement_learning` | 6 | 779 | 461 | 468 | 0 | 0 |
| `minilink.learning.reinforcement_learning.algorithms` | 6 | 305 | 157 | 157 | 0 | 0 |
| `minilink.optimization` | 3 | 434 | 253 | 358 | 0 | 0 |
| `minilink.optimization.evaluators` | 5 | 369 | 294 | 311 | 1 | 1 |
| `minilink.optimization.optimizers` | 5 | 309 | 123 | 225 | 2 | 2 |
| `minilink.planning` | 13 | 2711 | 1840 | 2152 | 0 | 0 |
| `minilink.planning.dynamic_programming` | 9 | 1380 | 694 | 753 | 3 | 3 |
| `minilink.planning.search` | 11 | 964 | 277 | 393 | 6 | 5 |
| `minilink.planning.spatial` | 9 | 566 | 211 | 369 | 3 | 0 |
| `minilink.planning.trajectory_optimization` | 9 | 1385 | 809 | 1050 | 4 | 2 |
| `minilink.planning.trajectory_optimization.mpc` | 3 | 364 | 299 | 327 | 0 | 0 |
| `minilink.simulation` | 7 | 492 | 254 | 286 | 1 | 1 |
| `minilink.simulation.discrete` | 2 | 44 | 0 | 0 | 2 | 2 |
| `minilink.simulation.realtime` | 5 | 599 | 497 | 497 | 0 | 0 |
| `minilink.simulation.solvers` | 5 | 199 | 89 | 109 | 1 | 1 |
| **total** | **290** | **33712** | **18697** | **21949** | **68** | **50** |

### `minilink`

1 modules, 15 statements; lines run 13 by the hard set, 13 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `minilink` | 15 | 13 | 13 | 0 / 0 / 0 | 14 |

### `minilink.analysis`

13 modules, 1270 statements; lines run 973 by the hard set, 1036 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `analysis` | 4 | 4 | 4 | 0 / 0 / 0 | 5 |
| `analysis.derivatives` | 47 | 34 | 34 | 5 / 5 / 6 | 5 |
| `analysis.discretization` | 5 | 0 | 5 | 0 / 1 / 1 | 0 |
| `analysis.equilibria` | 24 | 18 | 18 | 3 / 3 / 3 | 1 |
| `analysis.frequency` | 176 | 126 | 151 | 18 / 23 / 26 | 1 |
| `analysis.linear` | 278 | 251 | 251 | 28 / 28 / 28 | 2 |
| `analysis.linearization` | 321 | 236 | 269 | 31 / 33 / 35 | 4 |
| `analysis.lyapunov` | 133 | 101 | 101 | 6 / 6 / 7 | 1 |
| `analysis.modal` | 37 | 33 | 33 | 3 / 3 / 4 | 2 |
| `analysis.riccati` | 45 | 44 | 44 | 7 / 7 / 7 | 4 |
| `analysis.sensitivity_functions` | 57 | 0 | 0 | 0 / 0 / 8 | 0 |
| `analysis.structural` | 60 | 47 | 47 | 5 / 5 / 6 | 4 |
| `analysis.time_response` | 83 | 79 | 79 | 7 / 7 / 7 | 1 |

Never executed by any script or tutorial: `analysis.sensitivity_functions`.

Executed by tutorials only: `analysis.discretization`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `analysis.frequency.margins` | pendulum_classical_control | basics_02_analyze_and_control | `sys`: <DiagramSystem> | `method`: 'auto' |
| `analysis.frequency.plot_bode` |  | advanced_05_differentiable | `margins`: False (t); `method`: 'jax' (t); `of`: ('y', 0) (t); `sys`: <SampledDiagramSystem> (t); `wrt`: ('r', 0) (t) | `renderer`: 'matplotlib' (t); `show`: True (t) |
| `analysis.frequency.plot_pzmap` |  | advanced_01_discrete_and_hybrid | `sys`: <LinearizedStepSystem> (t) | `method`: 'auto' (t); `renderer`: 'matplotlib' (t); `show`: True (t) |
| `analysis.linearization.linearize` |  | advanced_01_discrete_and_hybrid | `sys`: <SampledDiagramSystem> (t); `x_bar`: ndarray[4]=[0.0, 0.0, 0.0, 0.0] (t) | `method`: 'auto' (t) |
| `analysis.lyapunov.plot_region_of_attraction` | pendulum_classical_control | basics_02_analyze_and_control, showcase_minilink | `regions`: <EllipsoidSet>; `sys`: <DiagramSystem> | `basin`: False; `renderer`: 'matplotlib'; `show`: True |
| `analysis.lyapunov.region_of_attraction` | pendulum_classical_control | basics_02_analyze_and_control, showcase_minilink | `sys`: <DiagramSystem>; `x_bar`: ndarray[2]=[3.141593, 0.0] | `method`: 'lyapunov' |
| `analysis.structural.controllability` | cartpole_lqg, pendulum_classical_control |  | `sys`: <InvertedPendulum>, <NoisyCartPole>; `x_bar`: ndarray[2]=[3.141593, 0.0], ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`: 'auto' |
| `analysis.structural.observability` | cartpole_lqg, pendulum_classical_control |  | `sys`: <InvertedPendulum>, <NoisyCartPole>; `x_bar`: ndarray[2]=[3.141593, 0.0], ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`: 'auto' |

### `minilink.blocks`

9 modules, 501 statements; lines run 325 by the hard set, 405 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `blocks` | 4 | 4 | 4 | 0 / 0 / 0 | 11 |
| `blocks.basic` | 24 | 0 | 24 | 0 / 5 / 5 | 0 |
| `blocks.filters` | 17 | 0 | 13 | 0 / 1 / 1 | 0 |
| `blocks.neural` | 46 | 44 | 44 | 4 / 4 / 5 | 1 |
| `blocks.nonlinear` | 41 | 32 | 32 | 5 / 5 / 5 | 1 |
| `blocks.routing` | 84 | 56 | 76 | 8 / 12 / 12 | 11 |
| `blocks.sources` | 184 | 110 | 133 | 15 / 20 / 26 | 9 |
| `blocks.step` | 17 | 17 | 17 | 3 / 3 / 3 | 2 |
| `blocks.transfer_function` | 84 | 62 | 62 | 7 / 7 / 12 | 1 |

Executed by tutorials only: `blocks.basic`, `blocks.filters`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `blocks.basic.Integrator` |  | core_01_systems |  |  |
| `blocks.filters.LowPassFilter` |  | advanced_01_discrete_and_hybrid, basics_02_analyze_and_control | `cutoff_hz`: 0.5 (t), 3.0 (t) |  |
| `blocks.neural.MLP` |  | advanced_05_differentiable | `hidden`: (4) (t); `input_dim`: 2 (t); `output_dim`: 1 (t); `output_gain`: 0.1 (t) | `activation`: 'tanh' (t) |
| `blocks.nonlinear.Saturation` | pendulum_classical_control | basics_02_analyze_and_control | `lower`: -10.0, -0.5 (t); `upper`: 10.0, 0.5 (t) |  |
| `blocks.routing.Demux` | racecar_kinematic_mppi |  | `dims`: [1, 1] | `port`: 'u' |
| `blocks.routing.Gain` | racecar_kinematic_mppi | basics_02_analyze_and_control | `K`: ndarray[3, 9]:float64, 2.0 (t), ndarray[2, 4]=[[1.0, 0.0, 0.0, 0.0], [0.0, 1.0,... (t); `dim`: 1 (t) |  |
| `blocks.routing.Mux` |  | basics_02_analyze_and_control | `dims`: (1, 1) (t) |  |
| `blocks.routing.Sum` |  | basics_02_analyze_and_control | `signs`: (1.0, -1.0) (t) |  |
| `blocks.sources.NoiseSource.realize on WhiteNoise` |  | core_02_parameters | `key`: 42 (t) |  |
| `blocks.sources.Source` |  | basics_02_analyze_and_control | `dim`: 1 (t) | `port`: 'y' (t) |
| `blocks.sources.Step` |  | advanced_01_discrete_and_hybrid, advanced_03_mpc_and_mppi, basics_01_minilink, basics_02_analyze_and_control, core_01_systems | `final_value`: 1.0 (t), 2.0 (t), 4.0 (t), 5.0 (t), [0.5] (t), [1.0] (t) ...; `initial_value`: ndarray[1]=[0.0] (t), ndarray[2]=[0.0, 0.0] (t); `port`: 'x_ref' (t); `step_time`: 0.5 (t), 1.0 (t), 2.0 (t) | `port`: 'y' (t) |
| `blocks.sources.TrajectorySource` | cartpole_swingup_trajopt, robot_arm_impedance | showcase_minilink | `t`: [0.0, 1.0, 4.0, 5.0, 8.0, 9.0, 12.0, 13.0, ...], ndarray[41]:float64, [0.0, 0.5, 2.0, 2.5, 4.0, 4.5, 6.0, 6.5, ...] (t); `values`: ndarray[1, 41]:float64, ndarray[3, 9]:float64 | `hold`: 'linear'; `port`: 'y' |
| `blocks.sources.WhiteNoise` | cartpole_lqg | basics_02_analyze_and_control, core_02_parameters, core_05_problem | `dim`: 1, 4, 2 (t); `psd`: 0.0001, 0.01, 0.04 (t), 0.05 (t), 0.1 (t); `sample_period`: 0.01; `seed`: 1, 2, 0 (t) | `hold`: 'zoh'; `port`: 'y' |
| `blocks.transfer_function.TransferFunction` |  | basics_02_analyze_and_control | `denominator`: [1.0, 1.2, 4.0] (t); `numerator`: [4.0] (t) | `expose_state`: True (t) |

### `minilink.catalog`

1 modules, 4 statements; lines run 4 by the hard set, 4 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `catalog` | 4 | 4 | 4 | 0 / 0 / 0 | 14 |

### `minilink.control`

10 modules, 1356 statements; lines run 561 by the hard set, 622 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `control` | 4 | 4 | 4 | 0 / 0 / 0 | 10 |
| `control.design` | 160 | 98 | 98 | 6 / 6 / 14 | 4 |
| `control.geometric` | 216 | 0 | 0 | 0 / 0 / 14 | 0 |
| `control.impedance` | 86 | 22 | 55 | 1 / 5 / 8 | 2 |
| `control.modelbased` | 127 | 0 | 0 | 0 / 0 / 10 | 0 |
| `control.neural` | 125 | 85 | 86 | 9 / 9 / 13 | 1 |
| `control.robotic` | 201 | 98 | 98 | 8 / 8 / 18 | 2 |
| `control.siso` | 174 | 149 | 167 | 13 / 17 / 17 | 5 |
| `control.state` | 152 | 105 | 114 | 8 / 11 / 20 | 4 |
| `control.stochastic` | 111 | 0 | 0 | 0 / 0 / 17 | 0 |

Never executed by any script or tutorial: `control.geometric`, `control.modelbased`, `control.stochastic`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `control.design.lqg` | cartpole_lqg | basics_02_analyze_and_control | `Q`: ndarray[4, 4]:float64; `Q_n`: ndarray[4, 4]:float64; `R`: ndarray[1, 1]=[[0.1]], ndarray[1, 1]=[[1.0]] (t); `R_n`: ndarray[4, 4]:float64, ndarray[2, 2]=[[0.0001, 0.0], [0.0, 0.0001]] (t); `sys`: <NoisyCartPole>, <DiagramSystem> (t); `x_bar`: ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`: 'auto' |
| `control.design.lqr` | cartpole_lqg, pendulum_classical_control | basics_02_analyze_and_control, core_06_compile_and_evaluate, showcase_minilink | `Q`: ndarray[2, 2]=[[1.0, 0.0], [0.0, 0.01]], ndarray[4, 4]:float64, ndarray[2, 2]=[[1.0, 0.0], [0.0, 1.0]] (t), ndarray[2, 2]=[[10.0, 0.0], [0.0, 1.0]] (t); `R`: ndarray[1, 1]=[[0.01]], ndarray[1, 1]=[[0.1]], ndarray[1, 1]=[[1.0]] (t); `sys`: <InvertedPendulum>, <NoisyCartPole>, <CartPole> (t), <Pendulum> (t); `x_bar`: ndarray[2]=[3.141593, 0.0], ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`: 'auto' |
| `control.design.lqr_trajectory` | cartpole_swingup_trajopt, pendulum_compare_planner |  | `Q`: ndarray[2, 2]=[[10.0, 0.0], [0.0, 1.0]], ndarray[4, 4]:float64; `R`: ndarray[1, 1]=[[1.0]]; `sys`: <CartPole>, <Pendulum>; `trajectory`: <Trajectory> | `method`: 'auto' |
| `control.impedance.Impedance` |  | basics_01_minilink, basics_02_analyze_and_control, core_02_parameters, showcase_minilink | `Kd`: 1.0 (t), 10.0 (t), 2.0 (t); `Kp`: 1.0 (t), 20.0 (t), 50.0 (t) | `tracking_ref`: False (t) |
| `control.robotic.TaskImpedance` | game_ur5_setpoint, robot_arm_impedance | showcase_minilink | `Kd`: [20.0, 20.0, 20.0], [40.0, 40.0, 40.0]; `Kp`: [100.0, 100.0, 100.0], [200.0, 200.0, 200.0]; `gravity_comp`: True; `plant`: <UR5Manipulator>; `show_task_force`: True; `task_force_scale`: 0.05, 0.08 | `tracking_ref`: False |
| `control.siso.P` |  | advanced_01_discrete_and_hybrid, basics_02_analyze_and_control, core_01_systems | `Kp`: 1.0 (t), 20.0 (t), 4.0 (t), 5.0 (t); `ports`: 'reference' (t) | `ports`: 'error' (t) |
| `control.siso.PD` |  | advanced_05_differentiable, basics_02_analyze_and_control, basics_03_plan_and_sample | `Kd`: 2.0 (t), 4.0 (t); `Kp`: 12.0 (t), 20.0 (t); `tau`: 0.05 (t) | `ports`: 'error' (t) |
| `control.siso.PI` | racecar_kinematic_mppi | basics_02_analyze_and_control | `Ki`: 40.0, 10.0 (t); `Kp`: 40.0, 20.0 (t); `ports`: 'reference'; `u_max`: 80.0; `u_min`: -80.0 | `ports`: 'error' (t) |
| `control.siso.PID` | pendulum_classical_control, pendulum_pid_autotuning | advanced_01_discrete_and_hybrid, basics_01_minilink, basics_02_analyze_and_control, core_01_systems, core_06_compile_and_evaluate, core_07_program, core_09_plots_and_animations, showcase_minilink | `Kd`: 1.0, 20.0, 2.0 (t), 3.0 (t), 4.0 (t); `Ki`: 0.0, 10.0, 1.0 (t), 4.0 (t), 5.0 (t); `Kp`: 1.0, 10.0, 20.0 (t), 5.0 (t); `tau`: 0.2, 0.05 (t); `u_max`: 0.5 (t); `u_min`: -0.5 (t) | `ports`: 'error' |
| `control.state.StateFeedback` |  | advanced_04_reinforcement_learning | `K`: [[30.0, 8.0]] (t); `x_bar`: ndarray[2]=[3.141593, 0.0] (t) |  |
| `control.state.TimeVaryingFeedback.plot_gain_schedule on TimeVaryingFeedback` |  | basics_03_plan_and_sample |  | `renderer`: 'matplotlib' (t); `show`: True (t) |

### `minilink.core`

23 modules, 4108 statements; lines run 2880 by the hard set, 3350 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `core` | 4 | 4 | 4 | 0 / 0 / 0 | 14 |
| `core.assembly` | 256 | 214 | 223 | 24 / 24 / 26 | 14 |
| `core.backends` | 92 | 75 | 75 | 11 / 11 / 12 | 14 |
| `core.closed_loop` | 266 | 171 | 217 | 18 / 23 / 25 | 11 |
| `core.costs` | 381 | 261 | 330 | 34 / 51 / 71 | 9 |
| `core.diagram` | 109 | 64 | 65 | 9 / 9 / 10 | 14 |
| `core.distributions` | 225 | 151 | 189 | 13 / 26 / 35 | 14 |
| `core.exports` | 19 | 17 | 17 | 2 / 2 / 3 | 14 |
| `core.fields` | 510 | 274 | 398 | 32 / 52 / 82 | 9 |
| `core.inspect` | 157 | 57 | 102 | 6 / 12 / 17 | 14 |
| `core.kinematics` | 87 | 69 | 69 | 8 / 8 / 10 | 14 |
| `core.operators` | 107 | 49 | 90 | 6 / 10 / 10 | 3 |
| `core.options` | 11 | 10 | 10 | 2 / 2 / 2 | 14 |
| `core.params` | 450 | 408 | 412 | 77 / 79 / 81 | 14 |
| `core.reporting` | 20 | 14 | 14 | 2 / 2 / 3 | 14 |
| `core.roles` | 113 | 78 | 83 | 12 / 13 / 15 | 14 |
| `core.sets` | 308 | 183 | 216 | 24 / 35 / 66 | 14 |
| `core.shaping` | 64 | 36 | 43 | 4 / 7 / 16 | 9 |
| `core.signals` | 100 | 85 | 85 | 11 / 11 / 13 | 14 |
| `core.system` | 230 | 164 | 190 | 27 / 32 / 39 | 14 |
| `core.topology` | 61 | 55 | 55 | 5 / 5 / 5 | 14 |
| `core.trajectory` | 192 | 147 | 160 | 19 / 25 / 31 | 14 |
| `core.wiring` | 346 | 294 | 303 | 51 / 54 / 55 | 14 |

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `core.backends.array_module` |  | core_01_systems, core_04_costs | `values`: (ndarray[2]=[-3.1, 0.0]) (t), (ndarray[2]=[1.0, 0.0]) (t) |  |
| `core.closed_loop.closed_loop` | cartpole_lqg | advanced_01_discrete_and_hybrid, advanced_03_mpc_and_mppi, advanced_05_differentiable, basics_01_minilink, basics_02_analyze_and_control | `controller`: <StateFeedback>, <Impedance> (t), <MLP> (t), <ModelPredictiveController> (t), <P> (t), <PID> (t) ...; `disturbance`: <WhiteNoise>, True (t); `filter`: <SampledSystem> (t); `noise`: <WhiteNoise>; `observer`: <StateObserver>; `plant`: <NoisyCartPole>, <Pendulum> (t), <SingleMass> (t), <script MassSpringDamper> (t); `reference`: <Step> (t), False (t) | `disturbance`: False (t); `noise`: False (t); `reference`: True |
| `core.closed_loop.feedback` |  | basics_02_analyze_and_control | `sys`: <DiagramSystem> (t) |  |
| `core.costs.CostFunction.h` |  | core_04_costs | `x`: ndarray[2]=[0.5, 0.0] (t) |  |
| `core.costs.CostFunction.integrate` |  | core_04_costs | `traj`: <Trajectory> (t) |  |
| `core.costs.QuadraticCost.from_system on QuadraticCost` | cartpole_lqg, cartpole_swingup_trajopt, pendulum_compare_planner, pendulum_pid_autotuning, pendulum_value_iteration, racecar_dynamic_mpc, racecar_kinematic_mppi | advanced_02_optimal_control, advanced_03_mpc_and_mppi, advanced_05_differentiable, basics_03_plan_and_sample, core_02_parameters, core_04_costs, core_05_problem, core_06_compile_and_evaluate, core_07_program, core_08_planners, showcase_minilink | `Q`: ndarray[2, 2]=[[0.2, 0.0], [0.0, 0.0]], ndarray[2, 2]=[[1.0, 0.0], [0.0, 1.0]], ndarray[3, 3]=[[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]..., ndarray[4, 4]:float64, ndarray[9, 9]:float64, ndarray[2, 2]=[[1.0, 0.0], [0.0, 0.1]] (t) ...; `R`: ndarray[1, 1]=[[0.002]], ndarray[1, 1]=[[0.01]], ndarray[1, 1]=[[0.1]], ndarray[1, 1]=[[1.0]], ndarray[2, 2]=[[0.0005, 0.0], [0.0, 60.0]], ndarray[2, 2]=[[2.0, 0.0], [0.0, 1.0]] ...; `S`: ndarray[2, 2]=[[10.0, 0.0], [0.0, 10.0]], ndarray[9, 9]:float64, ndarray[2, 2]=[[100.0, 0.0], [0.0, 100.0]] (t), ndarray[2, 2]=[[5.0, 0.0], [0.0, 5.0]] (t), ndarray[8, 8]:fl... |  |
| `core.costs.QuadraticCost.g` |  | core_04_costs | `t`: 0.0 (t); `u`: ndarray[1]=[1.0] (t); `x`: ndarray[2]=[0.5, 0.0] (t) |  |
| `core.costs.QuadraticCost.g_max` |  | core_04_costs | `U`: <BoxSet> (t); `X`: <BoxSet> (t) |  |
| `core.costs.QuadraticCost.h` |  | core_04_costs | `t`: 5.0 (t); `x`: ndarray[2]=[0.5, 0.0] (t) |  |
| `core.costs.QuadraticCost.h_max` |  | core_04_costs | `X`: <BoxSet> (t) |  |
| `core.costs.SampledCost` |  | core_04_costs | `cost`: <QuadraticCost> (t); `dt`: 0.05 (t); `plant`: <Pendulum> (t) | `solver`: 'rk4' (t) |
| `core.costs.SampledCost.c` |  | core_04_costs | `k`: 0 (t); `u`: ndarray[1]=[1.0] (t); `x`: ndarray[2]=[0.5, 0.0] (t) |  |
| `core.costs.SampledCost.h` |  | core_04_costs | `k`: 0 (t); `x`: ndarray[2]=[0.5, 0.0] (t) |  |
| `core.costs.SampledCost.stage_at` |  | core_04_costs | `t_k`: 0.0 (t); `u`: ndarray[1]=[1.0] (t); `x`: ndarray[2]=[0.5, 0.0] (t) |  |
| `core.costs.SumCost.g` |  | core_04_costs | `u`: ndarray[1]=[1.0] (t); `x`: ndarray[2]=[2.5, 0.0] (t) |  |
| `core.costs.SumCost.of on SumCost` |  | core_04_costs | `named`: {'tracking': <QuadraticCost>, 'barrier': <Scale... (t) |  |
| `core.costs.TimeCost.from_system on TimeCost` |  | core_04_costs | `radius`: 0.05 (t); `sys`: <Pendulum> (t); `x_bar`: ndarray[2]=[3.141593, 0.0] (t) |  |
| `core.costs.TimeCost.g` |  | core_04_costs | `u`: ndarray[1]=[1.0] (t); `x`: ndarray[2]=[0.0, 0.0] (t), ndarray[2]=[3.141593, 0.0] (t) |  |
| `core.costs.TimeCost.g_max` |  | core_04_costs | `U`: <BoxSet> (t); `X`: <BoxSet> (t) |  |
| `core.diagram.DiagramSystem` | pendulum_classical_control, racecar_kinematic_mppi | basics_02_analyze_and_control, core_01_systems |  |  |
| `core.diagram.DiagramSystem.add_subsystem on DiagramSystem` | pendulum_classical_control, racecar_kinematic_mppi | basics_02_analyze_and_control, core_01_systems | `sys`: <Demux>, <Gain>, <InvertedPendulum>, <PI>, <Saturation>, <StateFeedback> ...; `sys_id`: 'car', 'commands', 'controller', 'limit', 'plant', 'pose' ... |  |
| `core.diagram.DiagramSystem.compile on DiagramSystem` |  | advanced_05_differentiable | `backend`: 'jax' (t) | `flatten`: False (t); `verbose`: False (t) |
| `core.distributions.Gaussian` | drone_learns_to_fly | advanced_04_reinforcement_learning, core_02_parameters, core_03_sets_fields_distributions, showcase_minilink | `mean`: ndarray[6]=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0, 0.0] (t), [0.0, 20.0, 0.0, 0.0, 0.0, 0.0] (t); `std`: [5.0, 5.0, 1.0, 1.0, 1.0, 0.2], [0.1, 0.2] (t), [0.1, 0.5] (t), [10.0, 8.0, 0.3, 2.0, 2.0, 0.3] (t) |  |
| `core.distributions.Gaussian.sample` |  | core_03_sets_fields_distributions | `key`: 0 (t) |  |
| `core.distributions.Particles` |  | core_03_sets_fields_distributions | `points`: ndarray[3, 2]=[[0.0, 0.0], [1.0, 1.0], [2.0, 0.0]] (t) |  |
| `core.distributions.Particles.sample` |  | core_03_sets_fields_distributions | `key`: 0 (t); `n`: 4 (t) |  |
| `core.distributions.Uniform` | pendulum_compare_planner | advanced_04_reinforcement_learning, core_02_parameters, core_03_sets_fields_distributions, core_05_problem, core_06_compile_and_evaluate, showcase_minilink | `lower`: [-0.2, -0.5], 0.8 (t), [-0.2, -0.2] (t), [-3.1415926536, -1.0] (t), [0.2, -0.2] (t), [0.8] (t); `upper`: [0.2, 0.5], 1.2 (t), [0.2, 0.2] (t), [0.6, 0.2] (t), [1.2] (t), [3.1415926536, 1.0] (t) |  |
| `core.fields.EllipsoidSet.bounding_box` |  | core_03_sets_fields_distributions |  |  |
| `core.fields.Field.__call__ on GridField, QuadraticField` |  | core_03_sets_fields_distributions, core_08_planners | `x`: ndarray[2]=[0.0, 0.0] (t), ndarray[2]=[0.5, 0.5] (t), ndarray[2]=[1.0, 2.0] (t), ndarray[2]=[3.141593, 0.0] (t) |  |
| `core.fields.Field.as_cost` | racecar_dynamic_mpc, racecar_kinematic_mppi | core_02_parameters, core_03_sets_fields_distributions, showcase_minilink | `shaping`: <QuadraticHinge>, <QuadraticExcess> (t); `weight`: 20.0, 40.0, 400.0, 2.0 (t), 200.0 (t), 3.0 (t) ... |  |
| `core.fields.Field.as_terminal_cost` |  | core_03_sets_fields_distributions | `weight`: 5.0 (t) |  |
| `core.fields.Field.gradient` |  | core_03_sets_fields_distributions | `x`: ndarray[2]=[1.0, 2.0] (t) |  |
| `core.fields.FieldCost.g` |  | core_03_sets_fields_distributions | `u`: ndarray[1]=[0.0] (t); `x`: ndarray[2]=[1.0, 2.0] (t) |  |
| `core.fields.FieldTerminalCost.h` |  | core_03_sets_fields_distributions | `x`: ndarray[2]=[1.0, 2.0] (t) |  |
| `core.fields.GridField` |  | core_03_sets_fields_distributions | `levels`: (ndarray[5]=[-1.0, -0.5, 0.0, 0.5, 1.0], ndarra... (t); `outside`: 10.0 (t); `values`: ndarray[5, 5]:float64 (t) | `method`: 'linear' (t) |
| `core.fields.GridField.gradient` |  | core_03_sets_fields_distributions | `x`: ndarray[2]=[0.25, 0.5] (t) |  |
| `core.fields.MarginField` |  | core_03_sets_fields_distributions | `set_`: <BoxSet> (t) |  |
| `core.fields.MarginField.value` |  | core_03_sets_fields_distributions | `x`: ndarray[2]=[1.0, 2.0] (t) |  |
| `core.fields.QuadraticField` |  | core_02_parameters, core_03_sets_fields_distributions | `P`: ndarray[2, 2]=[[1.0, 0.0], [0.0, 1.0]] (t), ndarray[2, 2]=[[2.0, 0.0], [0.0, 0.5]] (t); `center`: ndarray[2]=[0.0, 0.0] (t) |  |
| `core.fields.QuadraticField.as_set` |  | core_03_sets_fields_distributions | `lower`: 1.0 (t); `upper`: 1.0 (t), 4.0 (t) |  |
| `core.fields.QuadraticField.gradient` |  | core_03_sets_fields_distributions | `x`: ndarray[2]=[1.0, 2.0] (t) |  |
| `core.fields.QuadraticField.value` |  | core_02_parameters, core_03_sets_fields_distributions | `x`: ndarray[2]=[1.0, 0.0] (t), ndarray[2]=[1.0, 2.0] (t) |  |
| `core.sets.BallSet` | pendulum_compare_planner | advanced_02_optimal_control, advanced_03_mpc_and_mppi, core_03_sets_fields_distributions, core_05_problem, core_06_compile_and_evaluate, core_07_program, showcase_minilink | `center`: ndarray[2]=[3.141593, 0.0], [0.5, 0.0] (t), [3.1415926536, 0.0] (t), ndarray[2]=[0.0, 0.0] (t); `radius`: 0.3, 0.05 (t), 0.2 (t), 1.2 (t) |  |
| `core.sets.BallSet.bounding_box` |  | core_03_sets_fields_distributions |  |  |
| `core.sets.BallSet.margin` |  | core_03_sets_fields_distributions | `z`: ndarray[2]=[3.191593, 0.0] (t) |  |
| `core.sets.BoxInputSet` |  | core_03_sets_fields_distributions | `box`: <BoxSet> (t) |  |
| `core.sets.BoxInputSet.bounding_box` |  | core_03_sets_fields_distributions |  |  |
| `core.sets.BoxInputSet.margin` |  | core_03_sets_fields_distributions | `u`: ndarray[1]=[3.0] (t) |  |
| `core.sets.BoxInputSet.sample` |  | core_03_sets_fields_distributions | `key`: 0 (t); `n`: 3 (t) |  |
| `core.sets.BoxSet` |  | core_02_parameters, core_03_sets_fields_distributions, core_04_costs | `lower`: [-1.0, -1.0] (t), [-2.0, -3.0] (t), [-3.1415926536, -4.0] (t), [-5.0] (t); `upper`: [1.0, 1.0] (t), [2.0, 3.0] (t), [3.1415926536, 4.0] (t), [5.0] (t) |  |
| `core.sets.BoxSet.margin` |  | core_02_parameters, core_03_sets_fields_distributions | `z`: ndarray[2]=[1.0, 2.0] (t), ndarray[2]=[1.0, 5.0] (t), ndarray[2]=[1.5, 0.0] (t) |  |
| `core.sets.BoxSet.sample` |  | core_03_sets_fields_distributions | `key`: 0 (t); `n`: 2000 (t), 3 (t) |  |
| `core.sets.InputSet.contains` |  | core_03_sets_fields_distributions | `u`: ndarray[1]=[6.0] (t) |  |
| `core.sets.IntersectionSet.bounding_box` |  | core_03_sets_fields_distributions |  |  |
| `core.sets.IntersectionSet.margin` |  | core_03_sets_fields_distributions | `z`: ndarray[2]=[3.141593, 0.0] (t) |  |
| `core.sets.Set.as_cost` |  | core_03_sets_fields_distributions, core_04_costs | `weight`: 10.0 (t) |  |
| `core.sets.Set.contains` |  | core_03_sets_fields_distributions | `z`: ndarray[2]=[0.860556, -1.841706] (t), ndarray[2]=[1.0, 2.0] (t), ndarray[2]=[1.0, 5.0] (t), ndarray[2]=[1.5, 0.0] (t), ndarray[2]=[3.141593, 0.0] (t) |  |
| `core.sets.SingletonSet` | cartpole_swingup_trajopt | core_03_sets_fields_distributions, showcase_minilink | `point`: ndarray[4]=[0.0, 3.141593, 0.0, 0.0], [3.1415926536, 0.0] (t) |  |
| `core.sets.SingletonSet.margin` |  | core_03_sets_fields_distributions | `z`: ndarray[2]=[3.0, 0.1] (t) |  |
| `core.sets.SingletonSet.residual` |  | core_03_sets_fields_distributions | `z`: ndarray[2]=[3.0, 0.1] (t) |  |
| `core.shaping.quadratic_excess` |  | showcase_minilink | `threshold`: 0.05 (t) |  |
| `core.shaping.quadratic_hinge` | racecar_dynamic_mpc, racecar_kinematic_mppi | showcase_minilink | `threshold`: 0.2, 0.0 (t), 0.3 (t) |  |
| `core.system.DynamicSystem.__init__ on MassSpringDamper, SimplePendulum, SpringMass` |  | basics_01_minilink, core_01_systems, showcase_minilink | `input_dim`: 1 (t); `output_dim`: 1 (t); `state_dim`: 2 (t) | `expose_state`: False (t) |
| `core.system.System.add_input_port on DiagramSystem` | racecar_kinematic_mppi |  | `dim`: 2; `id`: 'u'; `nominal_value`: ndarray[2]=[3.0, 0.0] |  |
| `core.system.System.add_output_port on SpringMass` |  | core_01_systems | `dim`: 1 (t); `function`: <function SpringMass.energy (script)> (t); `id`: 'energy' (t); `labels`: ['mechanical energy'] (t); `units`: ['J'] (t) |  |
| `core.system.System.rename_ports on Integrator, MLP, P` |  | advanced_05_differentiable, core_01_systems | `names`: {'r': 'v_ref', 'y': 'v', 'u': 'F'} (t), {'r': 'x_ref', 'y': 'x', 'u': 'v_ref'} (t), {'u': 'F', 'y': 'v'} (t), {'u': 'v', 'y': 'x'} (t), {'u': 'x'} (t) |  |
| `core.trajectory.SampledSignals.signal` |  | core_01_systems, core_04_costs, core_05_problem | `name`: 'J' (t), 'plant:u' (t) |  |
| `core.trajectory.Trajectory.at` |  | core_01_systems | `t`: 2.5 (t) | `name`: 'x' (t) |
| `core.trajectory.Trajectory.of` | racecar_dynamic_mpc, racecar_kinematic_mppi | advanced_03_mpc_and_mppi, basics_02_analyze_and_control, core_01_systems, core_06_compile_and_evaluate | `role`: 'plant' |  |
| `core.trajectory.Trajectory.resample` |  | core_01_systems, showcase_minilink | `n_samples`: 155 (t), 21 (t) |  |
| `core.trajectory.Trajectory.with_cost` |  | core_04_costs | `cost`: <QuadraticCost> (t) |  |
| `core.wiring.WiredDiagramMixin.autowire on DiagramSystem` |  | core_01_systems | `strict`: True (t) |  |
| `core.wiring.WiredDiagramMixin.connect on DiagramSystem` | pendulum_classical_control, racecar_kinematic_mppi | basics_02_analyze_and_control, core_01_systems | `source_port_id`: 'speed', 'u', 'u[0]', 'u[1]', 'y'; `source_sys_id`: 'car', 'commands', 'controller', 'input', 'limit', 'plant' ...; `target_port_id`: 'P_cmd', 'delta_cmd', 'r', 'u', 'x', 'y' ...; `target_sys_id`: 'car', 'commands', 'controller', 'limit', 'plant', 'pose' ... |  |
| `core.wiring.WiredDiagramMixin.connect_new_output_port on DiagramSystem` | racecar_kinematic_mppi | core_01_systems | `output_port_id`: 'y'; `source_port_id`: 'y'; `source_sys_id`: 'pose', 'plant' (t) |  |
| `core.wiring.WiredDiagramMixin.expose on DiagramSystem` |  | core_01_systems | `names`: ('energy') (t) |  |
| `core.wiring.WiredDiagramMixin.of on DiagramSystem` |  | core_01_systems, showcase_minilink | `block`: 'plant' (t) |  |
| `core.wiring.WiredDiagramMixin.subsystem_id on DiagramSystem` |  | core_01_systems | `subsystem`: <script SpringMass> (t) |  |

### `minilink.core.compile`

3 modules, 481 statements; lines run 395 by the hard set, 400 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `core.compile` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `core.compile.compiler` | 208 | 142 | 146 | 11 / 11 / 12 | 14 |
| `core.compile.plan` | 273 | 253 | 254 | 18 / 18 / 21 | 14 |

Never executed by any script or tutorial: `core.compile`.

### `minilink.core.compile.evaluators`

9 modules, 1393 statements; lines run 948 by the hard set, 1080 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `core.compile.evaluators` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `core.compile.evaluators.base` | 252 | 155 | 201 | 21 / 29 / 37 | 14 |
| `core.compile.evaluators.compiled` | 76 | 76 | 76 | 13 / 13 / 13 | 14 |
| `core.compile.evaluators.diagram` | 183 | 165 | 170 | 21 / 22 / 23 | 14 |
| `core.compile.evaluators.discrete` | 446 | 256 | 321 | 26 / 38 / 55 | 14 |
| `core.compile.evaluators.dynamic` | 42 | 38 | 38 | 4 / 4 / 4 | 14 |
| `core.compile.evaluators.jacobian` | 219 | 128 | 141 | 17 / 18 / 23 | 14 |
| `core.compile.evaluators.static` | 25 | 12 | 12 | 0 / 0 / 2 | 14 |
| `core.compile.evaluators.stepping` | 150 | 118 | 121 | 17 / 17 / 20 | 14 |

Never executed by any script or tutorial: `core.compile.evaluators`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `core.compile.evaluators.base.ContinuousEvaluator.rollout_batch` |  | core_06_compile_and_evaluate | `dt`: 0.01 (t); `n_steps`: 100 (t); `params`: {'m': ndarray[3]=[0.5, 1.0, 2.0], 'l': 1.0, 'I'... (t); `x0s`: ndarray[3, 2]=[[0.1, 0.0], [0.2, 0.0], [0.3, 0.0]] (t) | `solver`: 'rk4' (t) |
| `core.compile.evaluators.compiled.CompiledCall.__call__ on CompiledCall` |  | advanced_05_differentiable, core_06_compile_and_evaluate | `args`: (ArrayImpl[3]:float64, None, 0.0, 0.01, {'contr... (t), (ndarray[2]=[0.4, 0.0], ndarray[100, 1]:float64... (t), (ndarray[2]=[0.4, 0.0], ndarray[1]=[0.0]) (t), (ndarray[2]=[0.4, 0.0], ndarray[1]=[0.0], 0.0) (t); `kwargs`: {'dt': 0.01} (t), {'n_steps': 400} (t), {} (t) |  |
| `core.compile.evaluators.discrete.DiscreteEvaluator.rollout on StepEvaluator` |  | core_06_compile_and_evaluate | `n_steps`: 100 (t); `x0`: ndarray[2]=[0.4, 0.0] (t) |  |
| `core.compile.evaluators.discrete.StepEvaluator.step on StepEvaluator` |  | core_06_compile_and_evaluate | `k`: 0 (t); `u`: ndarray[1]=[0.0] (t); `x`: ndarray[2]=[0.4, 0.0] (t) |  |
| `core.compile.evaluators.dynamic.DynamicEvaluator.f on DynamicEvaluator` |  | core_02_parameters | `u`: ndarray[1]=[0.0] (t); `x`: ndarray[2]=[0.5, 0.0] (t) |  |

### `minilink.core.discrete`

5 modules, 548 statements; lines run 381 by the hard set, 412 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `core.discrete` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `core.discrete.sampled_diagram` | 217 | 166 | 188 | 23 / 25 / 26 | 14 |
| `core.discrete.sampled_system` | 253 | 174 | 175 | 26 / 27 / 50 | 14 |
| `core.discrete.step_diagram` | 52 | 26 | 30 | 3 / 6 / 8 | 14 |
| `core.discrete.step_system` | 26 | 15 | 19 | 2 / 3 / 4 | 14 |

Never executed by any script or tutorial: `core.discrete`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `core.discrete.sampled_diagram.SampledDiagramSystem.animate on SampledDiagramSystem` | pendulum_pid_autotuning | advanced_03_mpc_and_mppi, showcase_minilink | `overlays`: [<SceneHistory>] (t), [<TrackCorridorOverlay>, <SceneVisualizer>, <Sc... (t); `renderer`: 'meshcat' (t); `speed`: 2.0 (t); `traj`: <Trajectory> | `is_3d`: False; `renderer`: 'matplotlib'; `show`: True |
| `core.discrete.sampled_system.SampledSystem.step on SampledSystem` |  | core_01_systems | `k`: 0 (t); `u`: ndarray[1]=[0.0] (t); `x`: ndarray[2]=[1.0, 0.0] (t) |  |
| `core.discrete.sampled_system.SampledSystem.update on SampledSystem` |  | core_01_systems | `t`: 0.0 (t); `u`: ndarray[1]=[0.0] (t); `x`: ndarray[2]=[1.0, 0.0] (t) |  |
| `core.discrete.step_system.StepSystem.__init__ on LowPass, MovingAverage` |  | advanced_01_discrete_and_hybrid, core_01_systems | `input_dim`: 1 (t); `output_dim`: 1 (t); `state_dim`: 1 (t) | `expose_state`: False (t) |

### `minilink.core.facades`

5 modules, 363 statements; lines run 192 by the hard set, 276 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `core.facades` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `core.facades.analysis` | 22 | 18 | 20 | 4 / 5 / 6 | 14 |
| `core.facades.animation` | 28 | 24 | 24 | 4 / 4 / 5 | 14 |
| `core.facades.plotting` | 78 | 45 | 61 | 7 / 13 / 16 | 14 |
| `core.facades.simulation` | 235 | 105 | 171 | 12 / 19 / 23 | 14 |

Never executed by any script or tutorial: `core.facades`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `core.facades.analysis.DynamicAnalysis.discretize on InvertedPendulum, SpringMass` |  | core_01_systems, core_06_compile_and_evaluate | `dt`: 0.01 (t), 0.05 (t) | `solver`: 'rk4' (t) |
| `core.facades.analysis.DynamicAnalysis.find_equilibrium on InvertedPendulum, Pendulum` | pendulum_classical_control | core_01_systems | `x_guess`: ndarray[2]=[3.141593, 0.0], ndarray[2]=[3.0, 0.0] (t) |  |
| `core.facades.analysis.LinearAnalysis.linearize on DiagramSystem, InvertedPendulum, NoisyCartPole, Pendulum` | cartpole_lqg, pendulum_classical_control | advanced_04_reinforcement_learning, basics_02_analyze_and_control, core_01_systems | `u_bar`: ndarray[1]=[0.0] (t); `x_bar`: ndarray[2]=[3.141593, 0.0], ndarray[4]=[0.0, 3.141593, 0.0, 0.0], ndarray[2]=[0.0, 0.0] (t) | `method`: 'auto' |
| `core.facades.analysis.LinearAnalysis.transfer_function on InvertedPendulum` | pendulum_classical_control |  | `x_bar`: ndarray[2]=[3.141593, 0.0] | `method`: 'auto' |
| `core.facades.analysis.SystemAnalysis.jacobian on NoisyCartPole, Pendulum` | cartpole_lqg, pendulum_pid_autotuning | core_01_systems, core_02_parameters | `of`: 'f'; `u_bar`: ndarray[1]=[0.0] (t); `wrt`: 'd', 'params', 'u', 'x'; `x_bar`: ndarray[4]=[0.0, 3.141593, 0.0, 0.0], ndarray[2]=[0.5, 0.0] (t), ndarray[2]=[3.141593, 0.0] (t) | `method`: 'auto' |
| `core.facades.animation.DynamicAnimation.animate_modal on InvertedPendulum, NoisyCartPole, Pendulum` | cartpole_lqg, pendulum_classical_control | basics_02_analyze_and_control | `x_bar`: ndarray[2]=[3.141593, 0.0] | `is_3d`: False; `method`: 'auto'; `mode`: 'all'; `renderer`: 'matplotlib'; `show`: True |
| `core.facades.animation.DynamicAnimation.game on OffRoadCar3D, UdeSRacecarDyn` | game_offroad, game_udes_racecar |  | `input`: <PygameInput>; `is_3d`: True; `joystick_axes`: [(1, 1.0), (0, -1.0)]; `plot`: ('loads', 'rollover'), ('slip', 'grip'); `plot_renderer`: 'plotly'; `renderer`: 'meshcat' | `sync`: 'locked'; `verbose`: False |
| `core.facades.animation.SystemAnimation.animate on BicycleDynRate, DiagramSystem, Pendulum, UdeSRacecarDyn` | cartpole_lqg, cartpole_swingup_trajopt, drone_learns_to_fly, pendulum_classical_control, pendulum_value_iteration, racecar_dynamic_mpc, racecar_kinematic_mppi, robot_arm_impedance | advanced_03_mpc_and_mppi, advanced_04_reinforcement_learning, basics_01_minilink, basics_02_analyze_and_control, basics_03_plan_and_sample, core_09_plots_and_animations, showcase_minilink | `camera`: ndarray[4, 4]:float64 (t); `is_3d`: True; `overlays`: [<TrackCorridorOverlay>, <SceneVisualizer>, <Sa..., [<TrackCorridorOverlay>, <SceneVisualizer>, <Sc...; `renderer`: 'meshcat', 'plotly' (t); `show`: False (t); `traj`: <Trajectory> | `is_3d`: False; `renderer`: 'matplotlib'; `show`: True |
| `core.facades.plotting.DynamicPlotting.plot_phase_plane on InvertedPendulum, Pendulum` | pendulum_classical_control | basics_01_minilink, core_01_systems, core_09_plots_and_animations | `ax`: <matplotlib.axes._axes.Axes> (t); `streamplot`: True (t); `traj`: <Trajectory> (t) | `renderer`: 'matplotlib'; `show`: True; `streamplot`: False |
| `core.facades.plotting.LinearPlotting.plot_bode on DiagramSystem, Pendulum, SampledDiagramSystem, TransferFunction` | pendulum_classical_control | advanced_01_discrete_and_hybrid, basics_02_analyze_and_control, showcase_minilink | `margins`: False (t); `x_bar`: ndarray[4]=[0.0, 0.0, 0.0, 0.0] (t) | `margins`: True; `method`: 'auto'; `renderer`: 'matplotlib'; `show`: True |
| `core.facades.plotting.LinearPlotting.plot_nyquist on DiagramSystem` |  | basics_02_analyze_and_control |  | `method`: 'auto' (t); `renderer`: 'matplotlib' (t); `show`: True (t) |
| `core.facades.plotting.LinearPlotting.plot_pzmap on DiagramSystem, LinearizedSystem, Pendulum, TransferFunction` | pendulum_classical_control | basics_02_analyze_and_control, core_09_plots_and_animations | `ax`: <matplotlib.axes._axes.Axes> (t) | `method`: 'auto'; `renderer`: 'matplotlib'; `show`: True |
| `core.facades.plotting.LinearPlotting.plot_root_locus on DiagramSystem, Pendulum` | pendulum_classical_control | basics_02_analyze_and_control, showcase_minilink | `x_bar`: ndarray[2]=[3.141593, 0.0] (t) | `method`: 'auto'; `renderer`: 'matplotlib'; `show`: True |
| `core.facades.plotting.LinearPlotting.plot_step_response on DiagramSystem, TransferFunction` | pendulum_classical_control | basics_02_analyze_and_control |  | `method`: 'auto'; `renderer`: 'matplotlib'; `show`: True |
| `core.facades.plotting.StepPlotting.plot_rollout on IterationSystem, MovingAverage` |  | core_01_systems, core_07_program | `traj`: <Trajectory> (t) | `renderer`: 'matplotlib' (t); `show`: True (t) |
| `core.facades.plotting.SystemPlotting.plot_control_law on NeuralPolicy` |  | advanced_04_reinforcement_learning | `u_axis`: 0 (t); `x_axis`: 0 (t); `y_axis`: 1 (t) | `cmap`: 'bwr' (t); `is_3d`: False (t); `renderer`: 'matplotlib' (t); `show`: True (t) |
| `core.facades.plotting.SystemPlotting.plot_cost on Pendulum` |  | core_04_costs | `cost`: <QuadraticCost> (t); `traj`: <Trajectory> (t) | `renderer`: 'matplotlib' (t); `show`: True (t) |
| `core.facades.plotting.SystemPlotting.plot_diagram on DiagramSystem, SampledDiagramSystem` | cartpole_lqg, cartpole_swingup_trajopt, game_ur5_setpoint, pendulum_classical_control, pendulum_pid_autotuning, pendulum_value_iteration, racecar_dynamic_mpc, racecar_kinematic_mppi, robot_arm_impedance | basics_01_minilink, basics_02_analyze_and_control, core_01_systems, core_09_plots_and_animations, showcase_minilink |  | `expand`: True; `show`: True |
| `core.facades.plotting.SystemPlotting.plot_input_output_map on Saturation` |  | basics_02_analyze_and_control | `bounds`: (-2.0, 2.0) (t) | `cmap`: 'bwr' (t); `is_3d`: False (t); `renderer`: 'matplotlib' (t); `show`: True (t) |
| `core.facades.plotting.SystemPlotting.plot_trajectory on BicycleDynRate, CartPole, DiagramSystem, MassSpringDamper, Pe...` | cartpole_lqg, cartpole_swingup_trajopt, drone_learns_to_fly, game_cartpole, game_ur5_setpoint, pendulum_classical_control, pendulum_value_iteration, racecar_dynamic_mpc, racecar_kinematic_mppi, robot_arm_impedance | advanced_01_discrete_and_hybrid, advanced_03_mpc_and_mppi, advanced_04_reinforcement_learning, basics_01_minilink, basics_02_analyze_and_control, basics_03_plan_and_sample, core_01_systems, core_06_compile_and_evaluate, core_07_program, core_08_planners, core_09_plots_and_animations, showcase_minilink | `renderer`: 'plotly' (t); `show`: False (t); `signals`: ((<TrajectorySource>, 'y'), (<UR5Manipulator>, ..., ('src:y', 'gain:y', 'sat:y', 'lpf:y', 'sum:y', ... (t), ('x') (t); `traj`: <Trajectory> | `renderer`: 'matplotlib'; `show`: True |
| `core.facades.simulation.DynamicSimulation.compute_trajectory on DiagramSystem, MassSpringDamper, Pendulum, SpringMass` | cartpole_lqg, cartpole_swingup_trajopt, drone_learns_to_fly, pendulum_classical_control, pendulum_value_iteration, robot_arm_impedance | advanced_04_reinforcement_learning, basics_01_minilink, basics_02_analyze_and_control, core_01_systems, core_04_costs, core_08_planners, core_09_plots_and_animations, showcase_minilink | `dt`: 0.01; `n_samples`: 260; `record`: ('plant:u', 'plant:energy') (t); `solver`: 'euler' (t); `tf`: 10.0, 17.0, 6.0, 8.0, 20.0 (t), 4.0 (t) ...; `u`: <function <lambda> (script)> (t); `verbose`: False (t); `x0`: [0.05, 0.0] (t), [2.0, 0.0] (t), [2.1415926536, 0.0] (t), [6.0, 14.0, 0.0, 0.0, 0.0, 0.0] (t), ndarray[2]=[0.0, 0.0] (t) | `backend`: 'numpy'; `record`: 'plant'; `show`: False; `solver_warnings`: 'warn'; `verbose`: False |
| `core.facades.simulation.DynamicSimulation.rollout_batch on DiagramSystem, Pendulum` |  | advanced_05_differentiable, showcase_minilink | `backend`: 'jax' (t); `dt`: 0.005 (t), 0.01 (t); `n_steps`: 400 (t); `params`: {'controller': {'Kp': ArrayImpl[1]:float64, 'Kd... (t); `tf`: 5.0 (t); `x0`: ArrayImpl[7, 3]:float64 (t), ndarray[1000, 2]:float64 (t) | `backend`: 'auto' (t); `solver`: 'rk4' (t) |
| `core.facades.simulation.StepSimulation.compute_rollout on IterationSystem, LowPass, MovingAverage, SampledDiagramSyst...` |  | advanced_01_discrete_and_hybrid, core_01_systems, core_07_program | `n_steps`: 15 (t), 20 (t), 200 (t), 300 (t), 5 (t); `u`: ndarray[1, 15]:float64 (t), ndarray[1]=[1.0] (t) | `backend`: 'numpy' (t); `record`: 'plant' (t); `show`: False (t); `verbose`: False (t) |
| `core.facades.simulation.StepSimulation.compute_trajectory on SampledDiagramSystem` | racecar_dynamic_mpc, racecar_kinematic_mppi | advanced_01_discrete_and_hybrid, advanced_03_mpc_and_mppi, basics_03_plan_and_sample, core_01_systems, showcase_minilink | `dt`: 0.002, 0.01, 0.05 (t); `tf`: 8.0, 10.3 (t), 3.0 (t), 4.0 (t), 5.0 (t), 6.0 (t) | `backend`: 'numpy'; `record`: 'plant'; `show`: False; `verbose`: False |
| `core.facades.simulation.SystemSimulation.compile on InvertedPendulum, Pendulum, SampledSystem` |  | core_02_parameters, core_06_compile_and_evaluate | `backend`: 'jax' (t) | `backend`: 'numpy' (t); `verbose`: False (t) |
| `core.facades.simulation.SystemSimulation.compute_cost on Pendulum` |  | core_04_costs | `cost`: <QuadraticCost> (t); `traj`: <Trajectory> (t) |  |

### `minilink.core.geometry`

3 modules, 260 statements; lines run 192 by the hard set, 193 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `core.geometry` | 3 | 3 | 3 | 0 / 0 / 0 | 2 |
| `core.geometry.paths` | 149 | 122 | 122 | 13 / 13 / 21 | 2 |
| `core.geometry.shapes` | 108 | 67 | 68 | 5 / 6 / 20 | 2 |

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `core.geometry.paths.circuit_waypoints` | racecar_dynamic_mpc, racecar_kinematic_mppi | showcase_minilink | `length`: 6.0, 12.0 (t); `radius`: 1.0, 2.0 (t); `width`: 4.0, 8.0 (t) |  |
| `core.geometry.paths.from_waypoints` | racecar_dynamic_mpc, racecar_kinematic_mppi | core_09_plots_and_animations, showcase_minilink | `waypoints`: ndarray[73, 2]:float64, [[0, 0], [5, 1], [10, 0]] (t), ndarray[146, 2]:float64 (t) | `closed`: False; `kind`: 'polyline' |
| `core.geometry.shapes.Sphere` | racecar_dynamic_mpc, racecar_kinematic_mppi | core_09_plots_and_animations, showcase_minilink | `center`: (0.0, 2.0), (2.0, 3.87) (t), (4.0, 0.3) (t); `radius`: 0.15, 0.25 (t), 0.4 (t) |  |

### `minilink.dynamics`

1 modules, 4 statements; lines run 4 by the hard set, 4 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `dynamics` | 4 | 4 | 4 | 0 / 0 / 0 | 14 |

### `minilink.dynamics.abstraction`

5 modules, 553 statements; lines run 307 by the hard set, 328 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `dynamics.abstraction` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `dynamics.abstraction.generalized_mechanical` | 109 | 19 | 19 | 0 / 0 / 16 | 1 |
| `dynamics.abstraction.manipulator` | 95 | 69 | 69 | 12 / 12 / 14 | 2 |
| `dynamics.abstraction.mechanical` | 94 | 66 | 66 | 8 / 8 / 14 | 14 |
| `dynamics.abstraction.state_space` | 255 | 153 | 174 | 23 / 27 / 48 | 4 |

Never executed by any script or tutorial: `dynamics.abstraction`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `dynamics.abstraction.manipulator.Manipulator.inverse_kinematics on UR5Manipulator` | game_ur5_setpoint, robot_arm_impedance | showcase_minilink | `p_d`: ndarray[3]=[-0.5, -0.0, 0.5], ndarray[3]=[-0.5, 0.0, 0.5]; `q_guess`: [0.0, -1.0, 1.2, -1.4, 0.0, 0.0], ndarray[6]=[0.0, -1.0, 1.2, -1.4, 0.0, 0.0] | `method`: 'auto' |
| `dynamics.abstraction.mechanical.MechanicalSystem.f on NormalizedDrone, Pendulum` | drone_learns_to_fly | advanced_04_reinforcement_learning, core_01_systems, core_02_parameters | `params`: {'mass': 1.0, 'inertia': 0.1, 'thruster_offset'..., {'I': LinearizeTracer[]:float32, 'd': Linearize... (t), {'m': 1.0, 'l': 2.0, 'I': 1.0, 'gravity': 9.81,... (t); `t`: BatchTracer[]:float64, 0.0 (t); `u`: BatchTracer[2]:float64, ArrayImpl[1]:float32 (t), ndarray[1]=[0.0] (t); `x`: BatchTracer[6]:float64, ArrayImpl[2]:float32 (t), ndarray[2]=[0.5, 0.0] (t) |  |
| `dynamics.abstraction.mechanical.MechanicalSystem.h on Pendulum` |  | core_01_systems | `t`: 0.0 (t); `u`: ndarray[1]=[0.0] (t); `x`: ndarray[2]=[0.5, 0.0] (t) |  |
| `dynamics.abstraction.mechanical.MechanicalSystem.q2x on UR5Manipulator` | game_ur5_setpoint, robot_arm_impedance | showcase_minilink | `q`: ndarray[6]=[-0.387975, -1.185002, 1.0188, 1.420...; `v`: ndarray[6]=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0] |  |
| `dynamics.abstraction.state_space.ConstantMatrices.A on LinearizedStepSystem, LinearizedSystem` | cartpole_lqg | advanced_01_discrete_and_hybrid, advanced_04_reinforcement_learning, basics_02_analyze_and_control, core_01_systems |  |  |
| `dynamics.abstraction.state_space.ConstantMatrices.B on LinearizedSystem` | cartpole_lqg | core_01_systems |  |  |

### `minilink.dynamics.catalog`

1 modules, 0 statements; lines run 0 by the hard set, 0 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `dynamics.catalog` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |

Never executed by any script or tutorial: `dynamics.catalog`.

### `minilink.dynamics.catalog.aerial`

4 modules, 614 statements; lines run 157 by the hard set, 217 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `dynamics.catalog.aerial` | 4 | 4 | 4 | 0 / 0 / 0 | 1 |
| `dynamics.catalog.aerial.drone` | 153 | 95 | 95 | 10 / 10 / 25 | 1 |
| `dynamics.catalog.aerial.plane` | 375 | 41 | 41 | 0 / 0 / 30 | 1 |
| `dynamics.catalog.aerial.rocket` | 82 | 17 | 77 | 0 / 10 / 10 | 1 |

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `dynamics.catalog.aerial.drone.Drone2D.__init__ on NormalizedDrone` | drone_learns_to_fly | advanced_04_reinforcement_learning |  |  |
| `dynamics.catalog.aerial.drone.Drone2D.get_dynamic_geometry on NormalizedDrone` | drone_learns_to_fly | advanced_04_reinforcement_learning | `params`: {'mass': 1.0, 'inertia': 0.1, 'thruster_offset'...; `t`: 0.0; `u`: ndarray[2]=[6.867, 2.943]; `x`: ndarray[6]=[-1.0, -2.0, 1.0, 0.0, 0.0, 0.0] |  |
| `dynamics.catalog.aerial.rocket.Rocket` |  | showcase_minilink |  |  |

### `minilink.dynamics.catalog.astro`

2 modules, 97 statements; lines run 0 by the hard set, 0 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `dynamics.catalog.astro` | 2 | 0 | 0 | 0 / 0 / 0 | 0 |
| `dynamics.catalog.astro.three_body` | 95 | 0 | 0 | 0 / 0 / 12 | 0 |

Never executed by any script or tutorial: `dynamics.catalog.astro`, `dynamics.catalog.astro.three_body`.

### `minilink.dynamics.catalog.equations`

3 modules, 135 statements; lines run 0 by the hard set, 54 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `dynamics.catalog.equations` | 3 | 0 | 3 | 0 / 0 / 0 | 0 |
| `dynamics.catalog.equations.integrators` | 80 | 0 | 39 | 0 / 4 / 12 | 0 |
| `dynamics.catalog.equations.oscillators` | 52 | 0 | 12 | 0 / 0 / 6 | 0 |

Executed by tutorials only: `dynamics.catalog.equations`, `dynamics.catalog.equations.integrators`, `dynamics.catalog.equations.oscillators`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `dynamics.catalog.equations.integrators.DoubleIntegrator` |  | basics_02_analyze_and_control |  |  |

### `minilink.dynamics.catalog.manipulators`

3 modules, 854 statements; lines run 345 by the hard set, 345 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `dynamics.catalog.manipulators` | 3 | 3 | 3 | 0 / 0 / 0 | 2 |
| `dynamics.catalog.manipulators.arms` | 523 | 71 | 71 | 0 / 0 / 57 | 2 |
| `dynamics.catalog.manipulators.ur5` | 328 | 271 | 271 | 16 / 16 / 23 | 2 |

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `dynamics.catalog.manipulators.ur5.UR5Manipulator` | game_ur5_setpoint, robot_arm_impedance | showcase_minilink |  |  |

### `minilink.dynamics.catalog.marine`

2 modules, 161 statements; lines run 0 by the hard set, 0 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `dynamics.catalog.marine` | 2 | 0 | 0 | 0 / 0 / 0 | 0 |
| `dynamics.catalog.marine.boat` | 159 | 0 | 0 | 0 / 0 / 15 | 0 |

Never executed by any script or tutorial: `dynamics.catalog.marine`, `dynamics.catalog.marine.boat`.

### `minilink.dynamics.catalog.mass_spring_damper`

2 modules, 220 statements; lines run 0 by the hard set, 73 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `dynamics.catalog.mass_spring_damper` | 2 | 0 | 2 | 0 / 0 / 0 | 0 |
| `dynamics.catalog.mass_spring_damper.linear` | 218 | 0 | 71 | 0 / 7 / 31 | 0 |

Executed by tutorials only: `dynamics.catalog.mass_spring_damper`, `dynamics.catalog.mass_spring_damper.linear`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `dynamics.catalog.mass_spring_damper.linear.SingleMass` |  | advanced_01_discrete_and_hybrid |  |  |

### `minilink.dynamics.catalog.pendulum`

4 modules, 581 statements; lines run 294 by the hard set, 302 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `dynamics.catalog.pendulum` | 4 | 4 | 4 | 0 / 0 / 0 | 7 |
| `dynamics.catalog.pendulum.cartpole` | 238 | 148 | 148 | 15 / 15 / 24 | 7 |
| `dynamics.catalog.pendulum.double_pendulum` | 136 | 22 | 22 | 0 / 0 / 14 | 7 |
| `dynamics.catalog.pendulum.pendulum` | 203 | 120 | 128 | 17 / 18 / 29 | 7 |

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `dynamics.catalog.pendulum.cartpole.CartPole` | cartpole_swingup_trajopt, game_cartpole | basics_02_analyze_and_control, showcase_minilink |  |  |
| `dynamics.catalog.pendulum.cartpole.NoisyCartPole` | cartpole_lqg |  |  |  |
| `dynamics.catalog.pendulum.pendulum.InvertedPendulum` | pendulum_classical_control | advanced_05_differentiable, basics_03_plan_and_sample, core_06_compile_and_evaluate, core_07_program |  |  |
| `dynamics.catalog.pendulum.pendulum.NoisyPendulum` |  | core_05_problem |  |  |
| `dynamics.catalog.pendulum.pendulum.Pendulum` | pendulum_compare_planner, pendulum_pid_autotuning, pendulum_value_iteration | advanced_01_discrete_and_hybrid, advanced_02_optimal_control, advanced_03_mpc_and_mppi, advanced_04_reinforcement_learning, advanced_05_differentiable, basics_01_minilink, basics_02_analyze_and_control, basics_03_plan_and_sample, core_01_systems, core_02_parameters, core_03_sets_fields_distributions, core_04_costs, core_05_problem, core_08_planners, core_09_plots_and_animations, showcase_minilink |  |  |
| `dynamics.catalog.pendulum.pendulum.Pendulum.get_dynamic_geometry on Pendulum` |  | core_01_systems | `t`: 0.0 (t); `u`: ndarray[1]=[0.0] (t); `x`: ndarray[2]=[0.5, 0.0] (t) |  |
| `dynamics.catalog.pendulum.pendulum.Pendulum.get_kinematic_geometry on Pendulum` |  | core_01_systems |  |  |
| `dynamics.catalog.pendulum.pendulum.Pendulum.tf on Pendulum` |  | core_01_systems | `t`: 0.0 (t); `u`: ndarray[1]=[0.0] (t); `x`: ndarray[2]=[0.5, 0.0] (t) |  |

### `minilink.dynamics.catalog.vehicles`

12 modules, 1971 statements; lines run 1263 by the hard set, 1463 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `dynamics.catalog.vehicles` | 10 | 10 | 10 | 0 / 0 / 0 | 4 |
| `dynamics.catalog.vehicles.car_presets_3d` | 26 | 17 | 17 | 1 / 1 / 2 | 4 |
| `dynamics.catalog.vehicles.drivetrain_bicycle` | 257 | 257 | 257 | 17 / 17 / 17 | 4 |
| `dynamics.catalog.vehicles.dynamic_bicycle` | 517 | 231 | 408 | 15 / 30 / 40 | 4 |
| `dynamics.catalog.vehicles.mountain_car` | 105 | 20 | 20 | 0 / 0 / 13 | 4 |
| `dynamics.catalog.vehicles.propulsion` | 117 | 21 | 21 | 0 / 0 / 13 | 4 |
| `dynamics.catalog.vehicles.racecar` | 87 | 68 | 68 | 6 / 6 / 7 | 4 |
| `dynamics.catalog.vehicles.steering` | 80 | 47 | 47 | 2 / 2 / 11 | 4 |
| `dynamics.catalog.vehicles.suspension` | 69 | 16 | 16 | 0 / 0 / 8 | 4 |
| `dynamics.catalog.vehicles.suspension_car` | 473 | 451 | 451 | 29 / 29 / 32 | 4 |
| `dynamics.catalog.vehicles.terrain` | 99 | 45 | 45 | 5 / 5 / 14 | 4 |
| `dynamics.catalog.vehicles.tires` | 131 | 80 | 103 | 11 / 15 / 20 | 4 |

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `dynamics.catalog.vehicles.car_presets_3d.OffRoadCar3D` | game_offroad |  | `terrain`: <Bumps>; `wheel_angles`: True | `named_ports`: False |
| `dynamics.catalog.vehicles.dynamic_bicycle.BicycleDynRate` |  | advanced_03_mpc_and_mppi |  | `named_ports`: False (t) |
| `dynamics.catalog.vehicles.racecar.UdeSRacecar` | racecar_kinematic_mppi |  |  |  |
| `dynamics.catalog.vehicles.racecar.UdeSRacecarDyn` | game_udes_racecar, racecar_dynamic_mpc, racecar_kinematic_mppi | showcase_minilink | `named_ports`: True, False (t); `wheel_angles`: True | `named_ports`: False; `wheel_angles`: False |
| `dynamics.catalog.vehicles.terrain.Bumps` | game_offroad |  |  |  |

### `minilink.estimation`

3 modules, 148 statements; lines run 117 by the hard set, 117 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `estimation` | 4 | 4 | 4 | 0 / 0 / 0 | 1 |
| `estimation.design` | 53 | 33 | 33 | 3 / 3 / 6 | 1 |
| `estimation.observer` | 91 | 80 | 80 | 10 / 10 / 11 | 1 |

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `estimation.design.kalman` | cartpole_lqg | basics_02_analyze_and_control | `Q_n`: ndarray[4, 4]:float64; `R_n`: ndarray[4, 4]:float64, ndarray[2, 2]=[[0.0001, 0.0], [0.0, 0.0001]] (t); `sys`: <NoisyCartPole>, <DiagramSystem> (t); `x_bar`: ndarray[4]=[0.0, 3.141593, 0.0, 0.0] | `method`: 'auto' |

### `minilink.experimental`

2 modules, 309 statements; lines run 0 by the hard set, 0 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `experimental` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `experimental.c_export` | 309 | 0 | 0 | 0 / 0 / 15 | 0 |

Never executed by any script or tutorial: `experimental`, `experimental.c_export`.

### `minilink.experimental.engines`

4 modules, 420 statements; lines run 0 by the hard set, 0 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `experimental.engines` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `experimental.engines.ancf_tire_jax` | 284 | 0 | 0 | 0 / 0 / 21 | 0 |
| `experimental.engines.contact_jax` | 83 | 0 | 0 | 0 / 0 / 9 | 0 |
| `experimental.engines.world` | 53 | 0 | 0 | 0 / 0 / 6 | 0 |

Never executed by any script or tutorial: `experimental.engines`, `experimental.engines.ancf_tire_jax`, `experimental.engines.contact_jax`, `experimental.engines.world`.

### `minilink.experimental.symbolic`

1 modules, 0 statements; lines run 0 by the hard set, 0 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `experimental.symbolic` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |

Never executed by any script or tutorial: `experimental.symbolic`.

### `minilink.experimental.symbolic.mechanics`

6 modules, 597 statements; lines run 0 by the hard set, 0 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `experimental.symbolic.mechanics` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `experimental.symbolic.mechanics.derivation` | 91 | 0 | 0 | 0 / 0 / 6 | 0 |
| `experimental.symbolic.mechanics.export` | 143 | 0 | 0 | 0 / 0 / 21 | 0 |
| `experimental.symbolic.mechanics.model` | 265 | 0 | 0 | 0 / 0 / 30 | 0 |
| `experimental.symbolic.mechanics.symbolic_system` | 67 | 0 | 0 | 0 / 0 / 11 | 0 |
| `experimental.symbolic.mechanics.utils` | 31 | 0 | 0 | 0 / 0 / 6 | 0 |

Never executed by any script or tutorial: `experimental.symbolic.mechanics`, `experimental.symbolic.mechanics.derivation`, `experimental.symbolic.mechanics.export`, `experimental.symbolic.mechanics.model`, `experimental.symbolic.mechanics.symbolic_system`, `experimental.symbolic.mechanics.utils`.

### `minilink.graphical`

6 modules, 639 statements; lines run 266 by the hard set, 444 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `graphical` | 4 | 4 | 4 | 0 / 0 / 0 | 14 |
| `graphical.colormaps` | 4 | 4 | 4 | 1 / 1 / 1 | 2 |
| `graphical.figure` | 145 | 128 | 136 | 5 / 7 / 8 | 14 |
| `graphical.live_plots` | 20 | 0 | 6 | 0 / 1 / 2 | 0 |
| `graphical.meshes` | 261 | 130 | 130 | 14 / 14 / 26 | 13 |
| `graphical.port_map` | 205 | 0 | 164 | 0 / 17 / 19 | 0 |

Executed by tutorials only: `graphical.live_plots`, `graphical.port_map`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `graphical.figure.Contour` |  | core_09_plots_and_animations | `color`: 'black' (t); `label`: 'V = 1' (t); `levels`: (1.0) (t); `x`: ndarray[41]:float64 (t); `y`: ndarray[41]:float64 (t); `z`: ndarray[41, 41]:float64 (t) | `dash`: 'solid' (t); `filled`: False (t) |
| `graphical.figure.FigureSpec` |  | core_09_plots_and_animations | `panels`: (<Panel>) (t) | `share_x`: False (t); `title`: '' (t) |
| `graphical.figure.Heatmap` |  | core_09_plots_and_animations | `cmap`: 'YlOrRd' (t); `colorbar`: 'V' (t); `x`: ndarray[41]:float64 (t); `y`: ndarray[41]:float64 (t); `z`: ndarray[41, 41]:float64 (t) | `shading`: 'smooth' (t) |
| `graphical.figure.Panel` |  | core_09_plots_and_animations | `layers`: (<Heatmap>, <Contour>, <Trace>) (t); `title`: 'a level set and a run' (t); `x_label`: 'θ' (t); `y_label`: 'ω' (t) | `equal_aspect`: False (t); `is_3d`: False (t); `legend`: True (t); `x_log`: False (t); `z_label`: '' (t) |
| `graphical.figure.Trace` |  | core_09_plots_and_animations | `color`: '#1f77b4' (t); `label`: 'run' (t); `x`: ndarray[10001]:float64 (t); `y`: ndarray[10001]:float64 (t) | `arrows`: False (t); `dash`: 'solid' (t); `fill`: False (t); `marker`: 'o' (t); `mode`: 'lines' (t) |
| `graphical.figure.draw` |  | core_09_plots_and_animations | `renderer`: 'plotly' (t); `spec`: <FigureSpec> (t) | `renderer`: 'matplotlib' (t); `show`: True (t) |

### `minilink.graphical.animation`

8 modules, 692 statements; lines run 546 by the hard set, 575 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `graphical.animation` | 6 | 6 | 6 | 1 / 1 / 1 | 14 |
| `graphical.animation.animator` | 134 | 115 | 116 | 13 / 13 / 15 | 13 |
| `graphical.animation.camera` | 39 | 34 | 37 | 2 / 2 / 2 | 13 |
| `graphical.animation.drawables` | 91 | 62 | 62 | 13 / 13 / 13 | 13 |
| `graphical.animation.grid_animations` | 21 | 17 | 17 | 1 / 1 / 2 | 1 |
| `graphical.animation.line_animations` | 40 | 0 | 25 | 0 / 2 / 5 | 0 |
| `graphical.animation.primitives` | 326 | 278 | 278 | 30 / 30 / 39 | 14 |
| `graphical.animation.visualization` | 35 | 34 | 34 | 6 / 6 / 6 | 13 |

Executed by tutorials only: `graphical.animation.line_animations`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `graphical.animation.primitives.camera_matrix` |  | showcase_minilink | `scale`: 3.6 (t), 8.0 (t); `target`: (-1.0, 0.75, 0.0) (t), (3.0, 7.0, 0.0) (t) |  |

### `minilink.graphical.animation.renderers`

8 modules, 1735 statements; lines run 681 by the hard set, 1050 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `graphical.animation.renderers` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `graphical.animation.renderers.matplotlib_frames` | 195 | 43 | 181 | 0 / 22 / 22 | 13 |
| `graphical.animation.renderers.matplotlib_renderer` | 323 | 46 | 137 | 1 / 12 / 21 | 13 |
| `graphical.animation.renderers.meshcat_renderer` | 675 | 356 | 480 | 36 / 49 / 62 | 13 |
| `graphical.animation.renderers.plotly_renderer` | 261 | 46 | 53 | 0 / 2 / 37 | 13 |
| `graphical.animation.renderers.pygame_renderer` | 211 | 144 | 144 | 13 / 13 / 13 | 13 |
| `graphical.animation.renderers.renderer` | 47 | 24 | 33 | 2 / 4 / 12 | 13 |
| `graphical.animation.renderers.timing` | 23 | 22 | 22 | 2 / 2 / 2 | 13 |

Never executed by any script or tutorial: `graphical.animation.renderers`.

### `minilink.graphical.catalog`

6 modules, 964 statements; lines run 503 by the hard set, 521 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `graphical.catalog` | 10 | 10 | 10 | 0 / 0 / 0 | 14 |
| `graphical.catalog.boat_skin` | 79 | 0 | 0 | 0 / 0 / 6 | 0 |
| `graphical.catalog.car_skins_3d` | 163 | 114 | 114 | 8 / 8 / 11 | 1 |
| `graphical.catalog.racecar_skin` | 441 | 276 | 276 | 26 / 26 / 39 | 3 |
| `graphical.catalog.shapes` | 124 | 40 | 40 | 2 / 2 / 7 | 14 |
| `graphical.catalog.skins` | 147 | 63 | 81 | 3 / 6 / 10 | 7 |

Never executed by any script or tutorial: `graphical.catalog.boat_skin`.

### `minilink.graphical.common`

8 modules, 305 statements; lines run 160 by the hard set, 189 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `graphical.common` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `graphical.common.animation_result` | 63 | 43 | 49 | 4 / 7 / 15 | 14 |
| `graphical.common.environment` | 86 | 34 | 34 | 5 / 5 / 13 | 14 |
| `graphical.common.labels` | 13 | 12 | 12 | 2 / 2 / 2 | 14 |
| `graphical.common.matplotlib_style` | 32 | 19 | 26 | 1 / 2 / 3 | 14 |
| `graphical.common.plot_result` | 59 | 27 | 43 | 1 / 6 / 13 | 14 |
| `graphical.common.plotly_style` | 8 | 8 | 8 | 0 / 0 / 0 | 13 |
| `graphical.common.show` | 44 | 17 | 17 | 2 / 2 / 7 | 14 |

Never executed by any script or tutorial: `graphical.common`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `graphical.common.animation_result.AnimationResult.save` |  | core_09_plots_and_animations | `file_name`: <pathlib._local.PosixPath> (t) |  |
| `graphical.common.plot_result.PlotResult.save` |  | core_09_plots_and_animations | `file_name`: <pathlib._local.PosixPath> (t) |  |
| `graphical.common.plot_result.PlotResult.show` |  | core_09_plots_and_animations |  |  |

### `minilink.graphical.control`

2 modules, 44 statements; lines run 43 by the hard set, 43 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `graphical.control` | 2 | 2 | 2 | 0 / 0 / 0 | 4 |
| `graphical.control.style` | 42 | 41 | 41 | 3 / 3 / 3 | 4 |

### `minilink.graphical.diagrams`

4 modules, 338 statements; lines run 293 by the hard set, 297 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `graphical.diagrams` | 4 | 4 | 4 | 0 / 0 / 0 | 9 |
| `graphical.diagrams.dot` | 140 | 111 | 111 | 13 / 13 / 17 | 9 |
| `graphical.diagrams.export` | 24 | 17 | 17 | 2 / 2 / 4 | 9 |
| `graphical.diagrams.topology` | 170 | 161 | 165 | 16 / 16 / 17 | 9 |

### `minilink.graphical.figure_renderers`

3 modules, 359 statements; lines run 236 by the hard set, 280 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `graphical.figure_renderers` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `graphical.figure_renderers.matplotlib` | 194 | 152 | 179 | 17 / 21 / 21 | 11 |
| `graphical.figure_renderers.plotly` | 165 | 84 | 101 | 9 / 13 / 19 | 2 |

Never executed by any script or tutorial: `graphical.figure_renderers`.

### `minilink.graphical.phase_plane`

2 modules, 149 statements; lines run 96 by the hard set, 102 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `graphical.phase_plane` | 2 | 2 | 2 | 0 / 0 / 0 | 9 |
| `graphical.phase_plane.phase_plane` | 147 | 94 | 100 | 12 / 13 / 15 | 9 |

### `minilink.graphical.signals`

5 modules, 460 statements; lines run 260 by the hard set, 295 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `graphical.signals` | 2 | 2 | 2 | 0 / 0 / 0 | 13 |
| `graphical.signals.matplotlib_backend` | 37 | 0 | 32 | 0 / 3 / 4 | 0 |
| `graphical.signals.plotly_backend` | 123 | 56 | 56 | 6 / 6 / 13 | 2 |
| `graphical.signals.signal_colors` | 38 | 37 | 37 | 5 / 5 / 5 | 13 |
| `graphical.signals.time_signals` | 260 | 165 | 168 | 17 / 17 / 22 | 13 |

Executed by tutorials only: `graphical.signals.matplotlib_backend`.

### `minilink.interfaces`

2 modules, 160 statements; lines run 0 by the hard set, 0 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `interfaces` | 4 | 0 | 0 | 0 / 0 / 0 | 0 |
| `interfaces.gymnasium` | 156 | 0 | 0 | 0 / 0 / 17 | 0 |

Never executed by any script or tutorial: `interfaces`, `interfaces.gymnasium`.

### `minilink.learning`

1 modules, 4 statements; lines run 4 by the hard set, 4 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `learning` | 4 | 4 | 4 | 0 / 0 / 0 | 1 |

### `minilink.learning.reinforcement_learning`

6 modules, 779 statements; lines run 461 by the hard set, 468 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `learning.reinforcement_learning` | 7 | 7 | 7 | 0 / 0 / 0 | 1 |
| `learning.reinforcement_learning.collect` | 102 | 76 | 76 | 11 / 11 / 16 | 1 |
| `learning.reinforcement_learning.critics` | 50 | 35 | 35 | 4 / 4 / 9 | 1 |
| `learning.reinforcement_learning.planner` | 277 | 191 | 198 | 19 / 21 / 29 | 1 |
| `learning.reinforcement_learning.policy` | 129 | 90 | 90 | 16 / 16 / 26 | 1 |
| `learning.reinforcement_learning.tabular` | 214 | 62 | 62 | 0 / 0 / 25 | 1 |

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `learning.reinforcement_learning.planner.ReinforcementLearningPlanner` | drone_learns_to_fly | advanced_04_reinforcement_learning, showcase_minilink | `dt`: 0.05; `features`: <function <lambda> (script)> (t), <function features (script)> (t); `gamma`: 0.99, 0.97 (t), 0.995 (t); `hidden`: (32, 32) (t), (64, 64) (t); `log_std_init`: -1.0 (t); `method`: 'ppo' (t); `method_numbers`: {'batch_size': 64}, {'batch_size': 256, 'learning_rate': 0.001} (t), {'batch_size': 256, 'learning_rate': 0.003} (t); `n_rollouts`: 1, 64 (t); `n_steps_per_update`: 2048, 32 (t); `normalize`: False; `problem`: <PlanningProblem>; `seed`: 0 (t) | `activation`: 'tanh'; `method`: 'ppo'; `normalize`: True (t); `reward`: 'running'; `solver`: 'rk4' |
| `learning.reinforcement_learning.planner.ReinforcementLearningPlanner.plot_learning_curve` | drone_learns_to_fly | advanced_04_reinforcement_learning, showcase_minilink |  | `renderer`: 'matplotlib'; `show`: True |
| `learning.reinforcement_learning.planner.ReinforcementLearningPlanner.solve` | drone_learns_to_fly | advanced_04_reinforcement_learning, showcase_minilink | `n_timesteps`: 600000, 120000 (t), 150000 (t), 4000000 (t) | `verbose`: False |

### `minilink.learning.reinforcement_learning.algorithms`

6 modules, 305 statements; lines run 157 by the hard set, 157 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `learning.reinforcement_learning.algorithms` | 6 | 6 | 6 | 0 / 0 / 0 | 1 |
| `learning.reinforcement_learning.algorithms.actor_critic` | 52 | 12 | 12 | 0 / 0 / 4 | 1 |
| `learning.reinforcement_learning.algorithms.base` | 34 | 33 | 33 | 4 / 4 / 6 | 1 |
| `learning.reinforcement_learning.algorithms.ppo` | 83 | 82 | 82 | 7 / 7 / 7 | 1 |
| `learning.reinforcement_learning.algorithms.reinforce` | 45 | 12 | 12 | 0 / 0 / 4 | 1 |
| `learning.reinforcement_learning.algorithms.sac` | 85 | 12 | 12 | 0 / 0 / 8 | 1 |

### `minilink.optimization`

3 modules, 434 statements; lines run 253 by the hard set, 358 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `optimization` | 4 | 4 | 4 | 0 / 0 / 0 | 6 |
| `optimization.mathematical_program` | 153 | 110 | 130 | 11 / 14 / 19 | 6 |
| `optimization.optimizer` | 277 | 139 | 224 | 17 / 36 / 43 | 4 |

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `optimization.mathematical_program.MathematicalProgram` |  | core_07_program | `J`: <function J (script)> (t), <function J_target (script)> (t); `backend`: 'jax' (t); `g`: <function g (script)> (t); `h`: <function h (script)> (t); `lower`: [0.0, 0.0] (t); `n_z`: 2 (t); `params`: {'z_bar': ndarray[2]=[1.0, -0.5]} (t); `upper`: [1.0, 1.0] (t) |  |
| `optimization.optimizer.Optimizer` | pendulum_pid_autotuning | advanced_03_mpc_and_mppi, advanced_05_differentiable, core_07_program, showcase_minilink | `method`: 'auto', 'adam' (t), 'gd' (t), 'l-bfgs' (t); `method_numbers`: {'learning_rate': 0.3} (t); `n_iterations`: 20 (t); `program`: <MathematicalProgram>; `z0`: ndarray[2]=[0.0, 0.0] (t), ndarray[2]=[0.5, 0.5] (t) | `method`: 'auto' (t); `use_hessian`: False |
| `optimization.optimizer.Optimizer.as_step_system` |  | core_07_program |  |  |
| `optimization.optimizer.Optimizer.solve` | pendulum_pid_autotuning | advanced_03_mpc_and_mppi, advanced_05_differentiable, core_07_program, showcase_minilink | `params`: {'z_bar': LinearizeTracer[2]:float64, 'method':... (t) | `verbose`: False |

### `minilink.optimization.evaluators`

5 modules, 369 statements; lines run 294 by the hard set, 311 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `optimization.evaluators` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `optimization.evaluators.compiler` | 14 | 13 | 13 | 2 / 2 / 2 | 4 |
| `optimization.evaluators.jax_evaluator` | 155 | 128 | 139 | 19 / 24 / 26 | 3 |
| `optimization.evaluators.numpy_evaluator` | 61 | 39 | 42 | 8 / 9 / 14 | 1 |
| `optimization.evaluators.program_evaluator` | 139 | 114 | 117 | 17 / 18 / 30 | 5 |

Never executed by any script or tutorial: `optimization.evaluators`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `optimization.evaluators.jax_evaluator.JaxMathematicalProgramEvaluator.grad_J` |  | core_07_program | `z`: ndarray[2]=[0.7, 0.3] (t) |  |
| `optimization.evaluators.jax_evaluator.JaxMathematicalProgramEvaluator.jac_h` |  | core_07_program | `z`: ndarray[2]=[0.7, 0.3] (t) |  |
| `optimization.evaluators.program_evaluator.MathematicalProgramEvaluator.constraint_violations` |  | core_07_program | `z`: ndarray[2]=[0.7, 0.3] (t) |  |
| `optimization.evaluators.program_evaluator.MathematicalProgramEvaluator.equality_residual` |  | core_07_program | `z`: ndarray[2]=[0.7, 0.3] (t) |  |
| `optimization.evaluators.program_evaluator.MathematicalProgramEvaluator.inequality_margin` |  | core_07_program | `z`: ndarray[2]=[0.7, 0.3] (t) |  |
| `optimization.evaluators.program_evaluator.MathematicalProgramEvaluator.objective` |  | core_07_program | `z`: ndarray[2]=[0.7, 0.3] (t) |  |

### `minilink.optimization.optimizers`

5 modules, 309 statements; lines run 123 by the hard set, 225 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `optimization.optimizers` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `optimization.optimizers.first_order` | 218 | 76 | 168 | 5 / 26 / 28 | 1 |
| `optimization.optimizers.ipopt` | 28 | 0 | 0 | 0 / 0 / 4 | 0 |
| `optimization.optimizers.optimizer_backend` | 25 | 24 | 25 | 2 / 2 / 3 | 5 |
| `optimization.optimizers.scipy_minimize` | 38 | 23 | 32 | 3 / 5 / 5 | 4 |

Never executed by any script or tutorial: `optimization.optimizers`, `optimization.optimizers.ipopt`.

### `minilink.planning`

13 modules, 2711 statements; lines run 1840 by the hard set, 2152 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `planning` | 4 | 4 | 4 | 0 / 0 / 0 | 8 |
| `planning.comparison` | 289 | 238 | 266 | 25 / 32 / 36 | 1 |
| `planning.environment` | 182 | 140 | 147 | 13 / 14 / 18 | 2 |
| `planning.evaluation` | 198 | 153 | 161 | 18 / 20 / 25 | 8 |
| `planning.evaluator` | 589 | 484 | 514 | 69 / 72 / 77 | 8 |
| `planning.initial_guess` | 55 | 52 | 52 | 6 / 6 / 6 | 4 |
| `planning.planner` | 119 | 80 | 80 | 15 / 15 / 24 | 6 |
| `planning.plotting` | 132 | 48 | 95 | 7 / 13 / 17 | 8 |
| `planning.policies` | 19 | 4 | 4 | 0 / 0 / 3 | 8 |
| `planning.problems` | 567 | 388 | 454 | 60 / 69 / 80 | 8 |
| `planning.results` | 93 | 62 | 81 | 10 / 16 / 19 | 8 |
| `planning.step_model` | 239 | 119 | 165 | 15 / 20 / 29 | 8 |
| `planning.step_problems` | 225 | 68 | 129 | 2 / 19 / 37 | 8 |

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `planning.comparison.Comparison.difference` |  | core_06_compile_and_evaluate | `a`: 'PD' (t); `b`: 'LQR' (t) |  |
| `planning.comparison.Comparison.plot_control_law` |  | advanced_02_optimal_control, core_08_planners |  | `renderer`: 'matplotlib' (t); `show`: True (t) |
| `planning.comparison.Comparison.plot_cost_to_go` |  | core_08_planners |  | `renderer`: 'matplotlib' (t); `show`: True (t) |
| `planning.comparison.Comparison.plot_nominal_trajectory` | pendulum_compare_planner | advanced_02_optimal_control |  | `renderer`: 'matplotlib'; `show`: True; `title`: 'nominal trajectory' |
| `planning.comparison.Comparison.plot_simulated_trajectory` | pendulum_compare_planner | advanced_02_optimal_control, basics_03_plan_and_sample, showcase_minilink |  | `renderer`: 'matplotlib'; `show`: True; `title`: 'simulation' |
| `planning.environment.RolloutEnvironment.describe` |  | advanced_04_reinforcement_learning |  |  |
| `planning.evaluation.Evaluation.cvar` |  | core_06_compile_and_evaluate | `alpha`: 0.1 (t) |  |
| `planning.evaluator.<unnamed function>` | pendulum_pid_autotuning | core_06_compile_and_evaluate, showcase_minilink | `args`: ({'controller': {'Kp': ndarray[1]=[1.0], 'Ki': ..., ({'controller': {'Kp': ndarray[1, 1]=[[1.0]], '... (t), ({'controller': {'Kp': ndarray[1]=[20.0], 'Ki':... (t) |  |
| `planning.evaluator.ProblemEvaluator.evaluate` | pendulum_pid_autotuning | advanced_03_mpc_and_mppi, advanced_05_differentiable, core_06_compile_and_evaluate, core_07_program, core_08_planners | `params`: {'controller': {'Kp': ndarray[1]=[0.023362], 'K..., {'controller': {'Kp': ndarray[1]=[1.0], 'Ki': n..., {'controller': {'Kp': ndarray[1]=[20.0], 'Ki': ... (t), {'controller': {'Kp': ndarray[1]=[9.789825], 'K... (t), {'controller': {'solve': {'x0': ndarray[2]=[1.0... (t) | `trajectories`: False |
| `planning.evaluator.ProblemEvaluator.program` | pendulum_pid_autotuning | advanced_03_mpc_and_mppi, advanced_05_differentiable, core_07_program, showcase_minilink | `bounds`: {'controller.Kp': (0.0, 50.0), 'controller.Kd':... (t), {'controller.solve.cost.R': (0.001, None)} (t), {'plant.l': (0.5, 1.5)} (t); `params`: {'controller': {'Kp': ndarray[1]=[1.0], 'Ki': n..., {'controller': {'Kp': ndarray[1, 1]=[[1.0]], 'K... (t), {'controller': {'solve': {'x0': ndarray[2]=[1.0... (t), {'controller': {'solve': {'x0': ndarray[2]=[1.0... (t); `wrt`: ['controller.Kp', 'controller.Ki', 'controller...., ['controller.Kp', 'controller.Kd'] (t), ['controller.solve.cost.Q', 'controller.solve.c... (t), ['plant.l', 'controller.Kp', 'controller.Kd'] (t), ['plant.plant.m', ... |  |
| `planning.evaluator.ProblemEvaluator.program.<locals>.unpack` | pendulum_pid_autotuning | advanced_03_mpc_and_mppi, core_07_program, showcase_minilink | `z`: ndarray[3]=[0.023362, 12.236086, 2.467156], ndarray[2]=[0.777875, 3.542029] (t), ndarray[2]=[9.789825, 2.166027] (t), ndarray[5]=[1.290728, 0.163663, 0.163663, 1.466... (t) |  |
| `planning.evaluator.ProblemEvaluator.realize` |  | showcase_minilink | `key`: 0 (t); `n_trials`: 20 (t) |  |
| `planning.evaluator.ProblemEvaluator.trajectory` | pendulum_pid_autotuning | advanced_03_mpc_and_mppi, core_06_compile_and_evaluate, core_07_program, core_08_planners, showcase_minilink | `params`: {'controller': {'Kp': ndarray[1]=[0.023362], 'K..., {'controller': {'Kp': ndarray[1]=[1.0], 'Ki': n..., {'controller': {'Kp': ndarray[1, 1]=[[0.777875]... (t), {'controller': {'Kp': ndarray[1]=[9.789825], 'K... (t), {'controller': {'solve': {'x0': ndarray[2]=[1.0... (t) |  |
| `planning.planner.Planner.plot_control_law` | pendulum_value_iteration |  | `trajectory`: <Trajectory> | `is_3d`: False; `renderer`: 'matplotlib'; `show`: True |
| `planning.planner.Planner.plot_trajectory` | cartpole_swingup_trajopt |  |  | `renderer`: 'matplotlib'; `show`: True |
| `planning.problems.PlanningProblem` | cartpole_lqg, cartpole_swingup_trajopt, drone_learns_to_fly, pendulum_compare_planner, pendulum_pid_autotuning, pendulum_value_iteration, racecar_dynamic_mpc, racecar_kinematic_mppi | advanced_02_optimal_control, advanced_03_mpc_and_mppi, advanced_04_reinforcement_learning, advanced_05_differentiable, basics_03_plan_and_sample, core_02_parameters, core_05_problem, core_06_compile_and_evaluate, core_07_program, core_08_planners, showcase_minilink | `U`: <BoxInputSet>; `X`: <BoxSet>; `Xf`: <BallSet>, <SingletonSet>, ndarray[2]=[3.141593, 0.0] (t); `cost`: <QuadraticCost>, <SumCost>, <script HoverCost>, <script LandingCost> (t), <script SwingUpCost> (t); `distributions`: {'plant': {'m': <Uniform>}} (t); `disturbances`: {'d': <WhiteNoise>, 'n': <WhiteNoise>}, {'d': <WhiteNoise>} (t); `failure_cost`: 100.0 (t); `horizon`: 1.0, 1.2, 4.0, 5.0, 8.0, inf ...; `penalize_failure`: True (t); `sys`: <CartPole>, <NoisyCartPole>, <Pendulum>, <UdeSRacecar>, <UdeSRacecarDyn>, <script NormalizedDrone> ...; `x0`: <Gaussian>, ndarray[2]=[0.0, 0.0], ndar... | `criterion`: 'expectation'; `penalize_failure`: False |
| `planning.problems.PlanningProblem.compare` | pendulum_compare_planner | advanced_02_optimal_control, basics_03_plan_and_sample, core_06_compile_and_evaluate, core_08_planners, showcase_minilink | `dt`: 0.01 (t), 0.05 (t); `entries`: {'LQR': <PlanningSolution>, 'VI': <PlanningSolu..., {'LQR': <PlanningSolution>, 'PD': <PD>} (t), {'LQR': <PlanningSolution>, 'VI': <PlanningSolu... (t), {'LQR': <PlanningSolution>, 'VI': <PlanningSolu... (t), {'LQR': <SampledSystem>, 'PD': <SampledSystem>,... (t), {'VI': <PlanningSolution>, 'LQR': <PlanningSolu... (t) ...; `episode_length`: 8.0 (t); `key`: 1 (t); `n_trials`: 100, 20 (t), 50 (t) | `backend`: 'auto'; `solver`: 'rk4' |
| `planning.problems.PlanningProblem.compile` | pendulum_pid_autotuning | advanced_03_mpc_and_mppi, advanced_05_differentiable, core_06_compile_and_evaluate, core_07_program, core_08_planners, showcase_minilink | `backend`: 'jax' (t); `controller`: <SampledDiagramSystem>, <Impedance> (t), <ModelPredictiveController> (t), <SampledSystem> (t); `substeps`: 1 | `backend`: 'auto'; `solver`: 'rk4' |
| `planning.problems.PlanningProblem.cost_bound` |  | core_05_problem |  |  |
| `planning.problems.PlanningProblem.discount_factor` |  | core_05_problem | `dt`: 0.05 (t) |  |
| `planning.problems.PlanningProblem.discretize` |  | core_05_problem | `dt`: 0.05 (t) | `solver`: 'rk4' (t) |
| `planning.problems.PlanningProblem.drawn_paths` |  | core_02_parameters, core_05_problem |  |  |
| `planning.problems.PlanningProblem.evaluate on PlanningProblem` | cartpole_lqg, drone_learns_to_fly | advanced_03_mpc_and_mppi, advanced_04_reinforcement_learning, basics_03_plan_and_sample, core_06_compile_and_evaluate | `backend`: 'jax'; `controller`: <DiagramSystem>, <NeuralPolicy>, <ModelPredictiveController> (t), <PlanningSolution> (t), <SampledSystem> (t), <StateFeedback> (t); `dt`: 0.01, 0.05; `episode_length`: 10.0; `key`: 1; `n_trials`: 100, 200 | `backend`: 'auto'; `solver`: 'rk4'; `trajectories`: False |
| `planning.problems.PlanningProblem.failure_cost_at` |  | core_05_problem |  |  |
| `planning.problems.PlanningProblem.goal_point` |  | core_05_problem |  |  |
| `planning.problems.PlanningProblem.horizon_kind` |  | core_05_problem |  |  |
| `planning.problems.PlanningProblem.nominal` |  | core_05_problem |  |  |
| `planning.problems.PlanningProblem.realize` |  | core_02_parameters, core_05_problem | `key`: 0 (t), None (t); `n_trials`: 3 (t) |  |
| `planning.problems.PlanningProblem.replace` | pendulum_compare_planner | advanced_02_optimal_control, core_05_problem, core_06_compile_and_evaluate, core_08_planners, showcase_minilink | `changes`: {'horizon': None}, {'x0': <Uniform>}, {'discount_rate': 0.2} (t), {'distributions': {'plant': {'m': <Uniform>}}} (t), {'horizon': 1.0} (t), {'horizon': 2.0, 'Xf': None} (t) ... |  |
| `planning.problems.PlanningProblem.sample_params` |  | core_05_problem | `key`: 0 (t) |  |
| `planning.problems.PlanningProblem.sample_x0` |  | advanced_04_reinforcement_learning, core_05_problem | `key`: 0 (t); `n`: 3 (t) |  |
| `planning.results.PlanningSolution.animate` |  | showcase_minilink | `camera`: ndarray[4, 4]:float64 (t) | `is_3d`: False (t); `renderer`: 'matplotlib' (t); `show`: True (t) |
| `planning.results.PlanningSolution.plot_cost_to_go` |  | showcase_minilink |  | `is_3d`: False (t); `renderer`: 'matplotlib' (t); `show`: True (t) |
| `planning.results.PlanningSolution.plot_trajectory` |  | basics_03_plan_and_sample, core_08_planners, showcase_minilink |  | `renderer`: 'matplotlib' (t); `show`: True (t) |
| `planning.step_problems.StepPlanningProblem.cost_bound` |  | core_05_problem |  |  |
| `planning.step_problems.StepPlanningProblem.rollout` |  | core_05_problem | `controller`: <function <lambda> (script)> (t) |  |
| `planning.step_problems.StepPlanningProblem.terminal` |  | core_05_problem | `x`: ndarray[2]=[3.141593, 0.0] (t) |  |
| `planning.step_problems.StepPlanningProblem.transition` |  | core_05_problem | `k`: 0 (t); `u`: ndarray[1]=[1.0] (t); `x`: ndarray[2]=[0.0, 0.0] (t) |  |

### `minilink.planning.dynamic_programming`

9 modules, 1380 statements; lines run 694 by the hard set, 753 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `planning.dynamic_programming` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `planning.dynamic_programming.approximation` | 95 | 0 | 0 | 0 / 0 / 15 | 0 |
| `planning.dynamic_programming.discretizer` | 318 | 175 | 175 | 24 / 24 / 40 | 3 |
| `planning.dynamic_programming.dp` | 372 | 220 | 253 | 17 / 22 / 30 | 3 |
| `planning.dynamic_programming.dp_jax` | 213 | 0 | 0 | 0 / 0 / 24 | 0 |
| `planning.dynamic_programming.lookup_policy` | 63 | 51 | 60 | 5 / 6 / 6 | 3 |
| `planning.dynamic_programming.lqr` | 137 | 95 | 109 | 7 / 9 / 12 | 1 |
| `planning.dynamic_programming.plotting` | 100 | 77 | 80 | 17 / 17 / 19 | 8 |
| `planning.dynamic_programming.progress` | 82 | 76 | 76 | 9 / 9 / 9 | 3 |

Never executed by any script or tutorial: `planning.dynamic_programming`, `planning.dynamic_programming.approximation`, `planning.dynamic_programming.dp_jax`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `planning.dynamic_programming.dp.DynamicProgrammingPlanner` | pendulum_compare_planner, pendulum_value_iteration | advanced_02_optimal_control, core_08_planners, showcase_minilink | `dt`: 0.05; `max_iterations`: 2000; `out_of_bound_cost`: 500.0; `problem`: <PlanningProblem>; `tol`: 0.1; `u_grid`: (21), (11) (t); `x_grid`: (101, 101), (201, 201), (81, 81) (t) | `backend`: 'numpy'; `clean_infeasible`: True; `interpolation`: 'linear'; `method`: 'table'; `solver`: 'euler' |
| `planning.dynamic_programming.dp.DynamicProgrammingPlanner.animate_control_law` | pendulum_value_iteration | core_08_planners |  | `renderer`: 'matplotlib'; `show`: True |
| `planning.dynamic_programming.dp.DynamicProgrammingPlanner.animate_cost_to_go` | pendulum_value_iteration | core_08_planners, showcase_minilink |  | `renderer`: 'matplotlib'; `show`: True |
| `planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | pendulum_value_iteration | advanced_02_optimal_control | `is_3d`: True; `jmax`: 100.0 (t) | `is_3d`: False (t); `renderer`: 'matplotlib'; `show`: True |
| `planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve` | pendulum_compare_planner, pendulum_value_iteration | advanced_02_optimal_control, core_08_planners, showcase_minilink | `record_history`: True; `verbose`: True | `record_history`: False; `verbose`: False |
| `planning.dynamic_programming.lqr.LQRPlanner` | pendulum_compare_planner | advanced_02_optimal_control, basics_03_plan_and_sample, core_08_planners | `problem`: <PlanningProblem> | `method`: 'auto' |
| `planning.dynamic_programming.lqr.LQRPlanner.solve` | pendulum_compare_planner | advanced_02_optimal_control, basics_03_plan_and_sample, core_08_planners |  | `verbose`: False |

### `minilink.planning.search`

11 modules, 964 statements; lines run 277 by the hard set, 393 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `planning.search` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `planning.search.dubins` | 62 | 0 | 0 | 0 / 0 / 3 | 0 |
| `planning.search.edge` | 11 | 11 | 11 | 1 / 1 / 1 | 1 |
| `planning.search.extenders` | 91 | 49 | 70 | 5 / 9 / 12 | 1 |
| `planning.search.live_plot` | 42 | 0 | 0 | 0 / 0 / 3 | 0 |
| `planning.search.metric` | 14 | 8 | 8 | 1 / 1 / 3 | 1 |
| `planning.search.plotting` | 145 | 0 | 90 | 0 / 11 / 20 | 0 |
| `planning.search.rrt` | 226 | 147 | 152 | 14 / 16 / 22 | 1 |
| `planning.search.rrt_star` | 195 | 0 | 0 | 0 / 0 / 13 | 0 |
| `planning.search.steering` | 89 | 0 | 0 | 0 / 0 / 8 | 0 |
| `planning.search.tree` | 89 | 62 | 62 | 5 / 5 / 9 | 1 |

Never executed by any script or tutorial: `planning.search`, `planning.search.dubins`, `planning.search.live_plot`, `planning.search.rrt_star`, `planning.search.steering`.

Executed by tutorials only: `planning.search.plotting`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `planning.search.extenders.KinodynamicExtender` | pendulum_compare_planner | advanced_02_optimal_control | `controls`: [ndarray[1]=[-5.0], ndarray[1]=[-2.0], ndarray[...; `horizon`: 0.3; `n_steps`: 6 |  |
| `planning.search.rrt.RRTPlanner` | pendulum_compare_planner | advanced_02_optimal_control, showcase_minilink | `extender`: <KinodynamicExtender>; `max_iterations`: 20000; `problem`: <PlanningProblem>; `seed`: 0 | `nearest_method`: 'brute_force'; `return_best_effort`: True |
| `planning.search.rrt.RRTPlanner.animate_search` |  | advanced_02_optimal_control | `x_axis`: 0 (t); `y_axis`: 1 (t) | `renderer`: 'matplotlib' (t); `show`: True (t) |
| `planning.search.rrt.RRTPlanner.plot_tree` |  | advanced_02_optimal_control, showcase_minilink | `x_axis`: 0 (t); `y_axis`: 1 (t) | `path_style`: 'dense' (t); `renderer`: 'matplotlib' (t); `show`: True (t) |
| `planning.search.rrt.RRTPlanner.solve` | pendulum_compare_planner | advanced_02_optimal_control, showcase_minilink |  | `verbose`: False |

### `minilink.planning.spatial`

9 modules, 566 statements; lines run 211 by the hard set, 369 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `planning.spatial` | 6 | 6 | 6 | 0 / 0 / 0 | 2 |
| `planning.spatial.collision` | 76 | 54 | 60 | 9 / 10 / 17 | 2 |
| `planning.spatial.grid` | 17 | 0 | 4 | 0 / 0 / 2 | 0 |
| `planning.spatial.overlays` | 31 | 30 | 30 | 6 / 6 / 6 | 2 |
| `planning.spatial.plotting` | 219 | 0 | 109 | 0 / 13 / 25 | 0 |
| `planning.spatial.scene` | 52 | 34 | 37 | 6 / 8 / 10 | 2 |
| `planning.spatial.state_fields` | 93 | 61 | 77 | 6 / 10 / 13 | 2 |
| `planning.spatial.track` | 38 | 26 | 30 | 5 / 7 / 8 | 2 |
| `planning.spatial.workspace_fields` | 34 | 0 | 16 | 0 / 0 / 5 | 0 |

Executed by tutorials only: `planning.spatial.grid`, `planning.spatial.plotting`, `planning.spatial.workspace_fields`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `planning.spatial.collision.car_outline` |  | showcase_minilink | `length`: 0.34 (t); `margin`: 0.02 (t); `width`: 0.2 (t) |  |
| `planning.spatial.collision.mount` | racecar_dynamic_mpc, racecar_kinematic_mppi | showcase_minilink | `geometry`: <Sphere>, (<Sphere>, <Sphere>, <Sphere>, <Sphere>, <Spher... (t); `on`: <UdeSRacecar>, <UdeSRacecarDyn> | `frame`: 'body' |
| `planning.spatial.collision.point_probe` | racecar_dynamic_mpc, racecar_kinematic_mppi | showcase_minilink |  |  |
| `planning.spatial.scene.Scene` | racecar_dynamic_mpc, racecar_kinematic_mppi | core_09_plots_and_animations, showcase_minilink | `obstacles`: [<Sphere>], [<Sphere>, <Sphere>] (t) |  |
| `planning.spatial.scene.Scene.clearance_field` | racecar_kinematic_mppi | showcase_minilink | `body`: <BoundCollisionBody> |  |
| `planning.spatial.scene.Scene.plot` |  | core_09_plots_and_animations | `show`: False (t) | `renderer`: 'matplotlib' (t); `show_clearance_contour`: False (t); `show_density`: True (t); `show_obstacles`: True (t) |
| `planning.spatial.track.ReferenceTrack` | racecar_dynamic_mpc, racecar_kinematic_mppi | core_09_plots_and_animations, showcase_minilink | `half_width`: 0.4, 0.6, 0.8 (t); `path`: <PolylinePath> |  |
| `planning.spatial.track.ReferenceTrack.corridor_field` | racecar_dynamic_mpc, racecar_kinematic_mppi | showcase_minilink | `body`: <BoundCollisionBody> |  |
| `planning.spatial.track.ReferenceTrack.distance_field` |  | showcase_minilink | `body`: <BoundCollisionBody> (t) |  |
| `planning.spatial.track.ReferenceTrack.plot` |  | core_09_plots_and_animations | `ax`: <matplotlib.axes._axes.Axes> (t) | `renderer`: 'matplotlib' (t); `show`: True (t); `show_waypoints`: True (t) |

### `minilink.planning.trajectory_optimization`

9 modules, 1385 statements; lines run 809 by the hard set, 1050 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `planning.trajectory_optimization` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `planning.trajectory_optimization.compiled` | 182 | 120 | 169 | 15 / 21 / 23 | 2 |
| `planning.trajectory_optimization.direct_collocation` | 230 | 184 | 184 | 31 / 31 / 39 | 4 |
| `planning.trajectory_optimization.live_plot` | 34 | 0 | 31 | 0 / 4 / 6 | 0 |
| `planning.trajectory_optimization.multiple_shooting` | 57 | 0 | 0 | 0 / 0 / 9 | 0 |
| `planning.trajectory_optimization.path_integral` | 297 | 252 | 253 | 24 / 24 / 31 | 1 |
| `planning.trajectory_optimization.planner` | 266 | 155 | 191 | 13 / 17 / 22 | 3 |
| `planning.trajectory_optimization.shooting` | 215 | 0 | 123 | 0 / 22 / 34 | 0 |
| `planning.trajectory_optimization.transcription` | 104 | 98 | 99 | 20 / 20 / 24 | 4 |

Never executed by any script or tutorial: `planning.trajectory_optimization`, `planning.trajectory_optimization.multiple_shooting`.

Executed by tutorials only: `planning.trajectory_optimization.live_plot`, `planning.trajectory_optimization.shooting`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `planning.trajectory_optimization.compiled.CompiledTrajectoryPlanner.command` |  | core_08_planners | `t`: 0.0 (t); `x`: ndarray[2]=[2.641593, 0.0] (t); `z`: ndarray[12]=[4.779207, 4.682116, 4.504844, 4.28... (t) |  |
| `planning.trajectory_optimization.compiled.CompiledTrajectoryPlanner.initial` |  | core_08_planners |  |  |
| `planning.trajectory_optimization.compiled.CompiledTrajectoryPlanner.predict_start` |  | core_08_planners | `delta`: 0.1 (t); `t`: 0.0 (t); `u`: ndarray[1]=[4.779207] (t); `x`: ndarray[2]=[2.641593, 0.0] (t) |  |
| `planning.trajectory_optimization.compiled.CompiledTrajectoryPlanner.shift` |  | core_08_planners | `t`: 0.1 (t); `z`: ndarray[12]=[4.779207, 4.682116, 4.504844, 4.28... (t) |  |
| `planning.trajectory_optimization.compiled.CompiledTrajectoryPlanner.solution` |  | core_08_planners | `status`: {'success': True, 'n_iterations': 30, 'J': 1.62... (t); `z`: ndarray[12]=[4.779207, 4.682116, 4.504844, 4.28... (t) |  |
| `planning.trajectory_optimization.compiled.CompiledTrajectoryPlanner.solve` |  | core_08_planners | `params`: {'x0': ndarray[2]=[2.641783, 0.003829], 't0': 0... (t); `z0`: ndarray[12]=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,... (t), ndarray[12]=[4.682116, 4.504844, 4.285784, 4.01... (t) |  |
| `planning.trajectory_optimization.path_integral.MPPIPlanner` | racecar_kinematic_mppi | advanced_03_mpc_and_mppi | `control_cost`: 1.0; `dt`: 0.1, 0.05 (t); `n_rollouts`: 2048, 512 (t); `noise`: ndarray[2]=[0.09, 0.0225], 9.0 (t); `problem`: <PlanningProblem>; `temperature`: 0.05, 0.1 (t) | `solver`: 'rk4' |
| `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | cartpole_swingup_trajopt, pendulum_compare_planner, racecar_dynamic_mpc | advanced_02_optimal_control, advanced_03_mpc_and_mppi, advanced_05_differentiable, basics_03_plan_and_sample, core_08_planners, showcase_minilink | `backend`: 'jax'; `method`: 'slsqp', 'adam' (t); `method_numbers`: {'learning_rate': 0.05} (t), {'learning_rate': 0.2} (t); `n_iterations`: 30 (t), 5 (t); `n_steps`: 12, 25, 40, 10 (t), 20 (t), 30 (t) ...; `options`: {'maxiter': 60, 'ftol': 0.3}, {'maxiter': 10, 'ftol': 1.0} (t), {'maxiter': 100} (t), {'maxiter': 60, 'ftol': 1.0} (t); `problem`: <PlanningProblem>; `transcription`: 'direct_collocation', 'single_shooting' (t) | `backend`: 'numpy'; `method`: 'slsqp'; `use_hessian`: False |
| `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.compile` |  | core_08_planners |  |  |
| `planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.solve` | cartpole_swingup_trajopt, pendulum_compare_planner | advanced_02_optimal_control, basics_03_plan_and_sample, core_08_planners, showcase_minilink | `live_plot`: True (t) | `live_plot`: False; `record_history`: False; `verbose`: False |

### `minilink.planning.trajectory_optimization.mpc`

3 modules, 364 statements; lines run 299 by the hard set, 327 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `planning.trajectory_optimization.mpc` | 3 | 3 | 3 | 0 / 0 / 0 | 2 |
| `planning.trajectory_optimization.mpc.predictive` | 186 | 159 | 167 | 19 / 19 / 21 | 2 |
| `planning.trajectory_optimization.mpc.viz` | 175 | 137 | 157 | 18 / 22 / 22 | 2 |

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `planning.trajectory_optimization.mpc.predictive.ModelPredictiveController` | racecar_dynamic_mpc, racecar_kinematic_mppi | advanced_03_mpc_and_mppi, advanced_05_differentiable, core_08_planners, showcase_minilink | `delay`: False, True (t); `inputs`: {'x0': 'y', 'cost.x_bar': 'r'} (t); `planner`: <MPPIPlanner>, <TrajectoryOptimizationPlanner> | `delay`: False (t); `verbose`: False; `warm_start`: True |
| `planning.trajectory_optimization.mpc.viz.mpc_animation_overlays` | racecar_dynamic_mpc, racecar_kinematic_mppi | advanced_03_mpc_and_mppi, showcase_minilink | `loop`: <SampledDiagramSystem>; `mpc`: <ModelPredictiveController>; `rollout`: <Trajectory>; `samples`: 32; `scene`: <Scene>; `track`: <ReferenceTrack>; `traj`: <Trajectory> (t) | `scene_color`: 'tab:red'; `trail`: True |
| `planning.trajectory_optimization.mpc.viz.plant_run` |  | showcase_minilink | `loop`: <SampledDiagramSystem> (t); `rollout`: <Trajectory> (t) |  |
| `planning.trajectory_optimization.mpc.viz.plot_sampled_futures` |  | advanced_03_mpc_and_mppi | `loop`: <SampledDiagramSystem> (t); `mpc`: <ModelPredictiveController> (t); `rollout`: <Trajectory> (t); `ticks`: (0, 20, 40) (t); `x_axis`: 't' (t); `y_axis`: 0 (t) | `renderer`: 'matplotlib' (t); `show`: True (t) |

### `minilink.simulation`

7 modules, 492 statements; lines run 254 by the hard set, 286 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `simulation` | 4 | 4 | 4 | 0 / 0 / 0 | 12 |
| `simulation.input_coercion` | 74 | 13 | 27 | 1 / 4 / 7 | 8 |
| `simulation.sim_reporting` | 72 | 38 | 38 | 2 / 2 / 4 | 12 |
| `simulation.simulator` | 171 | 136 | 150 | 14 / 18 / 19 | 8 |
| `simulation.solver_warnings` | 44 | 19 | 23 | 3 / 3 / 3 | 8 |
| `simulation.static_simulator` | 66 | 0 | 0 | 0 / 0 / 7 | 0 |
| `simulation.time_grid` | 61 | 44 | 44 | 6 / 6 / 6 | 8 |

Never executed by any script or tutorial: `simulation.static_simulator`.

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `simulation.simulator.Simulator` |  | core_01_systems | `dt`: 0.01 (t); `solver`: 'rk4' (t); `sys`: <Pendulum> (t); `tf`: 5.0 (t) | `backend`: 'numpy' (t); `solver_warnings`: 'warn' (t); `verbose`: False (t) |
| `simulation.simulator.Simulator.solve` |  | core_01_systems |  |  |

### `minilink.simulation.discrete`

2 modules, 44 statements; lines run 0 by the hard set, 0 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `simulation.discrete` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `simulation.discrete.clock_runner` | 44 | 0 | 0 | 0 / 0 / 4 | 0 |

Never executed by any script or tutorial: `simulation.discrete`, `simulation.discrete.clock_runner`.

### `minilink.simulation.realtime`

5 modules, 599 statements; lines run 497 by the hard set, 497 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `simulation.realtime` | 5 | 5 | 5 | 0 / 0 / 0 | 4 |
| `simulation.realtime.io` | 26 | 20 | 20 | 0 / 0 / 11 | 4 |
| `simulation.realtime.live_plot` | 120 | 94 | 94 | 9 / 9 / 11 | 4 |
| `simulation.realtime.pygame_input` | 202 | 166 | 166 | 9 / 9 / 9 | 4 |
| `simulation.realtime.simulator` | 246 | 212 | 212 | 11 / 11 / 16 | 4 |

Public calls into the package (a value marked (t) appears in the tutorials only):

| Callable | Hard scripts | Tutorials | Values written at the call sites | Option values left at default |
| --- | --- | --- | --- | --- |
| `simulation.realtime.pygame_input.PygameInput` | game_cartpole, game_offroad, game_ur5_setpoint |  | `joystick_axes`: [(1, 1.0), (0, -1.0)]; `key_axes`: [('right', 'left')], [('up', 'down'), ('left', 'right')], [('up', 'down'), ('right', 'left'), ('w', 's')]; `mode`: 'rate'; `rate`: 0.3 | `joystick`: True; `mode`: 'hold'; `window`: 'auto' |
| `simulation.realtime.simulator.RealtimeSimulator` | game_cartpole, game_ur5_setpoint |  | `backend`: 'jax'; `frame_dt`: 0.0333333333; `input`: <PygameInput>; `is_3d`: True; `renderer`: 'meshcat', 'pygame'; `sys`: <CartPole>, <DiagramSystem>; `verbose`: True | `is_3d`: False; `plot`: False; `plot_renderer`: 'matplotlib'; `sync`: 'locked'; `verbose`: False |
| `simulation.realtime.simulator.RealtimeSimulator.run` | game_cartpole, game_ur5_setpoint |  |  |  |

### `minilink.simulation.solvers`

5 modules, 199 statements; lines run 89 by the hard set, 109 with the tutorials.

| Module | Statements | Run, hard | Run, all | Functions run hard / all / total | Hard scripts |
| --- | ---: | ---: | ---: | --- | ---: |
| `simulation.solvers` | 0 | 0 | 0 | 0 / 0 / 0 | 0 |
| `simulation.solvers.euler_fixed` | 27 | 7 | 17 | 0 / 2 / 3 | 8 |
| `simulation.solvers.rk4_fixed` | 45 | 19 | 19 | 2 / 2 / 5 | 8 |
| `simulation.solvers.scipy_ivp` | 76 | 34 | 44 | 5 / 7 / 10 | 8 |
| `simulation.solvers.solver` | 51 | 29 | 29 | 4 / 4 / 7 | 8 |

Never executed by any script or tutorial: `simulation.solvers`.

## 5. Catalog plants, blocks and other systems built

Every System-family class instantiated during the runs, by the script or inside the library.

| Class | Role | Hard scripts | Tutorials |
| --- | --- | --- | --- |
| `dynamics.catalog.aerial.drone.Drone2D (script subclass)` | plant | drone_learns_to_fly | advanced_04_reinforcement_learning |
| `dynamics.catalog.aerial.rocket.Rocket` | plant |  | showcase_minilink |
| `dynamics.catalog.equations.integrators.DoubleIntegrator` | plant |  | basics_02_analyze_and_control |
| `dynamics.catalog.manipulators.ur5.UR5Manipulator` | plant | game_ur5_setpoint, robot_arm_impedance | showcase_minilink |
| `dynamics.catalog.mass_spring_damper.linear.SingleMass` | plant |  | advanced_01_discrete_and_hybrid |
| `dynamics.catalog.pendulum.cartpole.CartPole` | plant | cartpole_swingup_trajopt, game_cartpole | basics_02_analyze_and_control, showcase_minilink |
| `dynamics.catalog.pendulum.cartpole.NoisyCartPole` | plant | cartpole_lqg |  |
| `dynamics.catalog.pendulum.pendulum.InvertedPendulum` | plant | pendulum_classical_control | advanced_05_differentiable, basics_03_plan_and_sample, core_06_compile_and_evaluate, core_07_program |
| `dynamics.catalog.pendulum.pendulum.NoisyPendulum` | plant |  | core_05_problem |
| `dynamics.catalog.pendulum.pendulum.Pendulum` | plant | pendulum_compare_planner, pendulum_pid_autotuning, pendulum_value_iteration | advanced_01_discrete_and_hybrid, advanced_02_optimal_control, advanced_03_mpc_and_mppi, advanced_04_reinforcement_learning, advanced_05_differentiable, basics_01_minilink, basics_02_analyze_and_control, basics_03_plan_and_sample, core_01_systems, core_02_parameters, core_03_sets_fields_distributions, core_04_costs, core_05_problem, core_08_planners, core_09_plots_and_animations, showcase_minilink |
| `dynamics.catalog.vehicles.car_presets_3d.OffRoadCar3D` | plant | game_offroad |  |
| `dynamics.catalog.vehicles.dynamic_bicycle.BicycleDynRate` | plant |  | advanced_03_mpc_and_mppi |
| `dynamics.catalog.vehicles.racecar.UdeSRacecar` | plant | racecar_kinematic_mppi |  |
| `dynamics.catalog.vehicles.racecar.UdeSRacecarDyn` | plant | game_udes_racecar, racecar_dynamic_mpc, racecar_kinematic_mppi | showcase_minilink |
| `blocks.basic.Integrator` | block |  | core_01_systems |
| `blocks.filters.LowPassFilter` | block |  | advanced_01_discrete_and_hybrid, basics_02_analyze_and_control |
| `blocks.neural.MLP` | block | drone_learns_to_fly | advanced_04_reinforcement_learning, advanced_05_differentiable, showcase_minilink |
| `blocks.nonlinear.Saturation` | block | pendulum_classical_control | basics_02_analyze_and_control |
| `blocks.routing.Demux` | block | pendulum_pid_autotuning, racecar_kinematic_mppi | advanced_01_discrete_and_hybrid, advanced_05_differentiable, basics_02_analyze_and_control, basics_03_plan_and_sample, core_06_compile_and_evaluate, core_07_program |
| `blocks.routing.Error` | block | pendulum_classical_control, pendulum_pid_autotuning | advanced_01_discrete_and_hybrid, advanced_05_differentiable, basics_01_minilink, basics_02_analyze_and_control, basics_03_plan_and_sample, core_01_systems, core_06_compile_and_evaluate, core_07_program, showcase_minilink |
| `blocks.routing.Gain` | block | racecar_kinematic_mppi | basics_02_analyze_and_control |
| `blocks.routing.Mux` | block |  | basics_02_analyze_and_control |
| `blocks.routing.Sum` | block |  | advanced_05_differentiable, basics_02_analyze_and_control |
| `blocks.sources.Source` | block |  | basics_02_analyze_and_control |
| `blocks.sources.Step` | block |  | advanced_01_discrete_and_hybrid, advanced_03_mpc_and_mppi, basics_01_minilink, basics_02_analyze_and_control, core_01_systems |
| `blocks.sources.TrajectorySource` | block | cartpole_swingup_trajopt, pendulum_compare_planner, robot_arm_impedance | advanced_02_optimal_control, basics_03_plan_and_sample, core_08_planners, showcase_minilink |
| `blocks.sources.WhiteNoise` | block | cartpole_lqg | basics_02_analyze_and_control, core_02_parameters, core_05_problem |
| `blocks.step.UnitDelay` | block |  | advanced_03_mpc_and_mppi, showcase_minilink |
| `blocks.transfer_function.TransferFunction` | block | pendulum_classical_control | basics_02_analyze_and_control |
| `control.impedance.Impedance` | other |  | basics_01_minilink, basics_02_analyze_and_control, core_02_parameters, showcase_minilink |
| `control.neural.NeuralPolicy` | other | drone_learns_to_fly | advanced_04_reinforcement_learning, showcase_minilink |
| `control.robotic.TaskImpedance` | other | game_ur5_setpoint, robot_arm_impedance | showcase_minilink |
| `control.siso.P` | other |  | advanced_01_discrete_and_hybrid, basics_02_analyze_and_control, core_01_systems |
| `control.siso.PD` | other |  | advanced_05_differentiable, basics_02_analyze_and_control, basics_03_plan_and_sample |
| `control.siso.PI` | other | racecar_kinematic_mppi | basics_02_analyze_and_control |
| `control.siso.PID` | other | pendulum_classical_control, pendulum_pid_autotuning | advanced_01_discrete_and_hybrid, basics_01_minilink, basics_02_analyze_and_control, core_01_systems, core_06_compile_and_evaluate, core_07_program, core_09_plots_and_animations, showcase_minilink |
| `control.state.StateFeedback` | other | cartpole_lqg, pendulum_classical_control | advanced_04_reinforcement_learning, basics_02_analyze_and_control, core_06_compile_and_evaluate, core_08_planners, showcase_minilink |
| `control.state.TimeVaryingFeedback` | other | pendulum_compare_planner | advanced_02_optimal_control, basics_03_plan_and_sample |
| `control.state.TrajectoryFeedback` | other | cartpole_swingup_trajopt, pendulum_compare_planner |  |
| `core.diagram.DiagramSystem` | other | cartpole_lqg, cartpole_swingup_trajopt, drone_learns_to_fly, game_ur5_setpoint, pendulum_classical_control, pendulum_compare_planner, pendulum_value_iteration, racecar_kinematic_mppi, robot_arm_impedance | advanced_02_optimal_control, advanced_04_reinforcement_learning, advanced_05_differentiable, basics_01_minilink, basics_02_analyze_and_control, basics_03_plan_and_sample, core_01_systems, core_02_parameters, core_08_planners, core_09_plots_and_animations, showcase_minilink |
| `core.discrete.sampled_diagram.SampledDiagramSystem` | other | pendulum_pid_autotuning, racecar_dynamic_mpc, racecar_kinematic_mppi | advanced_01_discrete_and_hybrid, advanced_03_mpc_and_mppi, advanced_05_differentiable, basics_03_plan_and_sample, core_01_systems, core_06_compile_and_evaluate, core_07_program, core_08_planners, showcase_minilink |
| `core.discrete.sampled_system.SampledSystem` | other | pendulum_pid_autotuning, racecar_dynamic_mpc, racecar_kinematic_mppi | advanced_01_discrete_and_hybrid, advanced_03_mpc_and_mppi, advanced_05_differentiable, basics_03_plan_and_sample, core_01_systems, core_05_problem, core_06_compile_and_evaluate, core_07_program, core_08_planners, showcase_minilink |
| `core.discrete.step_diagram.StepDiagramSystem` | other |  | advanced_01_discrete_and_hybrid |
| `core.discrete.step_system.StepSystem (script subclass)` | other |  | advanced_01_discrete_and_hybrid, core_01_systems |
| `core.system.DynamicSystem (script subclass)` | other |  | basics_01_minilink, core_01_systems, showcase_minilink |
| `dynamics.abstraction.state_space.LinearizedStepSystem` | other |  | advanced_01_discrete_and_hybrid |
| `dynamics.abstraction.state_space.LinearizedSystem` | other | cartpole_lqg, pendulum_classical_control, pendulum_compare_planner | advanced_02_optimal_control, advanced_04_reinforcement_learning, basics_02_analyze_and_control, basics_03_plan_and_sample, core_01_systems, core_06_compile_and_evaluate, core_08_planners, showcase_minilink |
| `estimation.observer.StateObserver` | other | cartpole_lqg | basics_02_analyze_and_control |
| `optimization.optimizer.IterationSystem` | other |  | core_07_program |
| `planning.dynamic_programming.lookup_policy.LookupPolicy` | other | pendulum_compare_planner, pendulum_value_iteration | advanced_02_optimal_control, core_08_planners, showcase_minilink |
| `planning.trajectory_optimization.mpc.predictive.ModelPredictiveController` | other | racecar_dynamic_mpc, racecar_kinematic_mppi | advanced_03_mpc_and_mppi, advanced_05_differentiable, core_08_planners, showcase_minilink |
| `planning.trajectory_optimization.mpc.predictive.PlanCommand` | other | racecar_dynamic_mpc, racecar_kinematic_mppi | advanced_03_mpc_and_mppi, advanced_05_differentiable, core_08_planners, showcase_minilink |
| `planning.trajectory_optimization.mpc.predictive.PlanMemory` | other | racecar_dynamic_mpc, racecar_kinematic_mppi | advanced_03_mpc_and_mppi, advanced_05_differentiable, core_08_planners, showcase_minilink |
| `planning.trajectory_optimization.mpc.predictive.PlanSolver` | other | racecar_dynamic_mpc, racecar_kinematic_mppi | advanced_03_mpc_and_mppi, advanced_05_differentiable, core_08_planners, showcase_minilink |

