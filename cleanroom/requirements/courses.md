# Requirements inventory: the course notebooks

The 20 notebooks on the two course lists of the teaching repository (`courses/gro501.md`, `courses/gro860.md`), run headless against this worktree's minilink with tracing on. Facts only: what each notebook calls, with which options, what it builds and which library lines it executes. The same data for scripts is [courses.json](courses.json); the tools that produced it are in [courses_trace/](courses_trace/).

- teaching commit `3b7442e` (`origin/dev-alex`); minilink: this worktree, library last changed in `9ed73367`; Python 3.13.18; 4 cores, shared with one other agent; traced runs two at a time.
- Method: Each notebook's code cells written out as one script and executed cell by cell in one namespace from the notebook's folder (Agg backend, figures closed after each cell, MINILINK_HEADLESS=1, first error stops the run, 1200 s limit). Traced run: coverage.py line coverage over minilink/ and a sys.monitoring PY_START hook that records each call whose caller frame is the script and whose callee code is under minilink/ (bound arguments summarized; 'explicit' = the names the call site passes, read from the script's syntax tree; operators and callbacks have no explicit list). Plain run: the same, untraced, for the wall time. Static record: the syntax tree alone (names imported from minilink and what is assigned from them).
- python-control (imported by two GRO501 notebooks for their comparison part) was installed outside the shared environment for these runs only.

## The set at a glance

Wall times are one run each, two notebooks at a time, beside another agent's jobs on the same four cores: read them as orders of magnitude. No notebook came near the 20-minute limit.

| Course | Notebook | Mode | Ran to the end | Wall time, plain [s] | Traced [s] | Calls into minilink (sites) | minilink modules whose functions ran |
| --- | --- | --- | --- | --- | --- | --- | --- |
| GRO501 | `control/numpy_state_space.ipynb` | traced | completed | 1.8 | 2.12 | 17 | 31 |
| GRO501 | `control/cartpole_static_controller.ipynb` | traced | completed | 0.83 | 1.14 | 15 | 52 |
| GRO501 | `control/cartpole_dynamic_controller.ipynb` | traced | completed | 4.13 | 3.86 | 35 | 57 |
| GRO501 | `optimal_control/racecar_toward_mpc.ipynb` | traced | completed | 122.6 | 246.66 | 101 | 104 |
| GRO501 | `control/siso_transfer_function_analysis.ipynb` | traced | completed | 7.21 | 5.47 | 14 | 41 |
| GRO501 | `dynamics/ode_simulation.ipynb` | traced | completed | 0.76 | 0.86 | 23 | 50 |
| GRO860 | `reinforcement_learning/drone_ppo.ipynb` | traced | completed | 19.88 | 21.75 | 29 | 75 |
| GRO860 | `dynamic_programming/pendulum_value_iteration.ipynb` | traced | completed | 102.17 | 170.66 | 16 | 66 |
| GRO860 | `dynamic_programming/grid_world_dynamic_programming.ipynb` | traced | completed | 18.39 | 34.26 | 15 | 51 |
| GRO860 | `dynamic_programming/pendulum_value_iteration_vs_lqr.ipynb` | traced | completed | 85.03 | 146.74 | 25 | 75 |
| GRO860 | `optimal_control/cartpole_lqr.ipynb` | traced | completed | 30.56 | 122.1 | 48 | 83 |
| GRO860 | `dynamic_programming/double_integrator_minimum_time.ipynb` | traced | completed | 9.5 | 12.12 | 23 | 51 |
| GRO860 | `dynamic_programming/double_integrator_policy_evaluation.ipynb` | traced | completed | 7.4 | 9.77 | 30 | 53 |
| GRO860 | `machine_learning/sgd_line.ipynb` | traced | completed | 0.03 | 0.03 | 0 | 0 |
| GRO860 | `dynamic_programming/pendulum_cost_to_go_approximation.ipynb` | traced | completed | 65.64 | 106.28 | 30 | 40 |
| GRO860 | `reinforcement_learning/pendulum_value_iteration_vs_lqr_vs_rl.ipynb` | traced | completed | 74.79 | 115.98 | 39 | 90 |
| GRO860 | `reinforcement_learning/gymnasium_interface.ipynb` | traced | completed with failed cells | 14.81 | 15.44 | 27 | 70 |
| GRO860 | `reinforcement_learning/stablebaseline_bridge/particle_gymnasium_sb3.ipynb` | static (Stable-Baselines3 not installed) | not run | — | — | 16 (static) | — |
| GRO860 | `reinforcement_learning/stablebaseline_bridge/drone_ppo_sb3.ipynb` | static (Stable-Baselines3 not installed) | not run | — | — | 28 (static) | — |
| GRO860 | `reinforcement_learning/stablebaseline_bridge/pendulum_value_iteration_vs_lqr_vs_ppo_sb3.ipynb` | static (Stable-Baselines3 not installed) | not run | — | — | 16 (static) | — |

**Per package, in one table** (details in "Per library package" below): the function-body statements the 17 traced notebooks run, out of the package's, and how many of its modules have a function that ran.

| Package | Function-body statements run | Modules with a function run | Modules imported only | Modules never imported |
| --- | --- | --- | --- | --- |
| `minilink` | 0/0 | 0/1 | 0 | 0 |
| `minilink.analysis` | 635/1016 | 7/13 | 0 | 5 |
| `minilink.blocks` | 145/349 | 5/9 | 0 | 3 |
| `minilink.catalog` | 0/0 | 0/1 | 0 | 0 |
| `minilink.control` | 371/1107 | 4/10 | 0 | 5 |
| `minilink.core` | 1845/3130 | 22/27 | 0 | 3 |
| `minilink.core.compile` | 858/1466 | 9/11 | 1 | 1 |
| `minilink.core.discrete` | 227/405 | 4/4 | 0 | 0 |
| `minilink.core.facades` | 120/292 | 3/4 | 1 | 0 |
| `minilink.core.geometry` | 106/166 | 2/2 | 0 | 0 |
| `minilink.dynamics` | 0/0 | 0/3 | 0 | 2 |
| `minilink.dynamics.abstraction` | 121/434 | 2/4 | 1 | 1 |
| `minilink.dynamics.catalog` | 726/3769 | 11/32 | 9 | 7 |
| `minilink.estimation` | 62/106 | 2/3 | 0 | 0 |
| `minilink.experimental` | 0/1129 | 0/13 | 0 | 13 |
| `minilink.graphical` | 218/456 | 5/14 | 0 | 3 |
| `minilink.graphical.animation` | 371/2018 | 9/15 | 3 | 3 |
| `minilink.graphical.catalog` | 359/820 | 3/5 | 0 | 2 |
| `minilink.graphical.common` | 49/198 | 6/7 | 0 | 0 |
| `minilink.graphical.control` | 17/18 | 1/1 | 0 | 0 |
| `minilink.graphical.diagrams` | 186/231 | 3/3 | 0 | 0 |
| `minilink.graphical.figure_renderers` | 131/290 | 1/2 | 0 | 1 |
| `minilink.graphical.phase_plane` | 90/125 | 1/1 | 0 | 0 |
| `minilink.graphical.signals` | 154/366 | 2/4 | 0 | 2 |
| `minilink.interfaces` | 83/128 | 1/2 | 0 | 0 |
| `minilink.learning` | 0/0 | 0/2 | 0 | 0 |
| `minilink.learning.reinforcement_learning` | 346/793 | 6/11 | 4 | 0 |
| `minilink.optimization` | 106/301 | 2/5 | 0 | 2 |
| `minilink.optimization.evaluators` | 157/268 | 3/4 | 0 | 1 |
| `minilink.optimization.optimizers` | 58/238 | 3/4 | 0 | 1 |
| `minilink.planning` | 1077/2113 | 12/17 | 0 | 3 |
| `minilink.planning.dynamic_programming` | 537/1096 | 6/8 | 0 | 2 |
| `minilink.planning.search` | 0/760 | 0/10 | 0 | 10 |
| `minilink.planning.spatial` | 235/395 | 7/8 | 1 | 0 |
| `minilink.planning.trajectory_optimization` | 806/1386 | 7/11 | 0 | 3 |
| `minilink.simulation` | 173/402 | 4/10 | 1 | 4 |
| `minilink.simulation.discrete` | 0/35 | 0/1 | 0 | 1 |
| `minilink.simulation.realtime` | 0/500 | 0/4 | 0 | 4 |
| `minilink.simulation.solvers` | 69/159 | 4/4 | 0 | 0 |

## String options the set's calls took

Every argument of a string value at a call from a notebook into minilink, with whether the notebook passed it or the default supplied it, and the callee with the notebook. Port names and labels are included as they come.

| Parameter | Value | How | Callee (notebook) |
| --- | --- | --- | --- |
| `activation` | `tanh` | default | ReinforcementLearningPlanner (drone_ppo), ReinforcementLearningPlanner (gymnasium_interface), ReinforcementLearningPlanner (pendulum_value_iteration_vs_lqr_vs_rl) |
| `after` | `hold` | default | lqr_finite_horizon (cartpole_lqr) |
| `backend` | `auto` | default | PlanningProblem.compare (cartpole_lqr), PlanningProblem.compare (pendulum_value_iteration_vs_lqr), PlanningProblem.compare (pendulum_value_iteration_vs_lqr_vs_rl), PlanningProblem.evaluate (drone_ppo) |
| `backend` | `jax` | passed | TrajectoryOptimizationPlanner (cartpole_lqr), TrajectoryOptimizationPlanner (racecar_toward_mpc) |
| `backend` | `numpy` | default | DynamicProgrammingPlanner (double_integrator_minimum_time), DynamicProgrammingPlanner (double_integrator_policy_evaluation), DynamicProgrammingPlanner (grid_world_dynamic_programming), DynamicProgrammingPlanner (pendulum_cost_to_go_approximation), DynamicProgrammingPlanner (pendulum_value_iteration), DynamicProgrammingPlanner (pendulum_value_iteration_vs_lqr), DynamicProgrammingPlanner (pendulum_value_iteration_vs_lqr_vs_rl), DynamicSimulation.compute_trajectory (cartpole_dynamic_controller) … and 12 more |
| `backend` | `numpy` | passed | PlanningProblem.compare (pendulum_value_iteration_vs_lqr_vs_rl) |
| `cmap` | `YlOrRd` | default | StateSpaceGrid.plot_cost_to_go (double_integrator_minimum_time), StateSpaceGrid.plot_cost_to_go (double_integrator_policy_evaluation), StateSpaceGrid.plot_cost_to_go (pendulum_cost_to_go_approximation) |
| `cmap` | `bwr` | default | SystemPlotting.plot_control_law (double_integrator_policy_evaluation), SystemPlotting.plot_control_law (drone_ppo), SystemPlotting.plot_control_law (gymnasium_interface) |
| `cmap` | `turbo` | default | plot_cost_field (racecar_toward_mpc) |
| `color` | `black` | default | spring_between (ode_simulation) |
| `color` | `blue` | passed | Box (ode_simulation) |
| `color` | `red` | passed | Arrow (ode_simulation) |
| `criterion` | `expectation` | default | PlanningProblem (cartpole_lqr), PlanningProblem (double_integrator_minimum_time), PlanningProblem (double_integrator_policy_evaluation), PlanningProblem (drone_ppo), PlanningProblem (grid_world_dynamic_programming), PlanningProblem (gymnasium_interface), PlanningProblem (pendulum_cost_to_go_approximation), PlanningProblem (pendulum_value_iteration) … and 3 more |
| `dependencies` | `all` | passed | System.add_output_port (double_integrator_policy_evaluation), System.add_output_port (ode_simulation) |
| `frame` | `body` | default | mount (racecar_toward_mpc) |
| `hold` | `linear` | default | TrajectorySource (cartpole_lqr) |
| `hold` | `zoh` | default | WhiteNoise (cartpole_dynamic_controller) |
| `id` | `r` | passed | System.add_input_port (cartpole_dynamic_controller), System.add_input_port (cartpole_static_controller), System.add_input_port (ode_simulation), System.add_output_port (ode_simulation) |
| `id` | `u` | passed | System.add_input_port (racecar_toward_mpc), System.add_output_port (cartpole_dynamic_controller), System.add_output_port (cartpole_static_controller), System.add_output_port (double_integrator_policy_evaluation), System.add_output_port (ode_simulation) |
| `id` | `x` | passed | System.add_input_port (double_integrator_policy_evaluation) |
| `id` | `y` | passed | System.add_input_port (cartpole_dynamic_controller), System.add_input_port (cartpole_static_controller), System.add_input_port (ode_simulation) |
| `id` | `z` | passed | System.add_output_port (cartpole_dynamic_controller) |
| `interpolation` | `linear` | default | DynamicProgrammingPlanner (double_integrator_minimum_time), DynamicProgrammingPlanner (double_integrator_policy_evaluation), DynamicProgrammingPlanner (grid_world_dynamic_programming), DynamicProgrammingPlanner (pendulum_cost_to_go_approximation), DynamicProgrammingPlanner (pendulum_value_iteration), DynamicProgrammingPlanner (pendulum_value_iteration_vs_lqr), DynamicProgrammingPlanner (pendulum_value_iteration_vs_lqr_vs_rl) |
| `kind` | `polyline` | default | from_waypoints (racecar_toward_mpc) |
| `method` | `auto` | default | LQRPlanner (cartpole_lqr), LQRPlanner (pendulum_cost_to_go_approximation), LQRPlanner (pendulum_value_iteration_vs_lqr), LQRPlanner (pendulum_value_iteration_vs_lqr_vs_rl), LinearPlotting.plot_bode (siso_transfer_function_analysis), LinearPlotting.plot_pzmap (siso_transfer_function_analysis), LinearPlotting.plot_root_locus (siso_transfer_function_analysis), LinearPlotting.plot_step_response (siso_transfer_function_analysis) … and 12 more |
| `method` | `linear` | default | StateSpaceGrid.interpolate (double_integrator_minimum_time) |
| `method` | `ppo` | default | ReinforcementLearningPlanner (drone_ppo), ReinforcementLearningPlanner (gymnasium_interface) |
| `method` | `ppo` | passed | ReinforcementLearningPlanner (pendulum_value_iteration_vs_lqr_vs_rl) |
| `method` | `slsqp` | passed | TrajectoryOptimizationPlanner (cartpole_lqr), TrajectoryOptimizationPlanner (racecar_toward_mpc) |
| `method` | `table` | default | DynamicProgrammingPlanner (double_integrator_minimum_time), DynamicProgrammingPlanner (double_integrator_policy_evaluation), DynamicProgrammingPlanner (grid_world_dynamic_programming), DynamicProgrammingPlanner (pendulum_cost_to_go_approximation), DynamicProgrammingPlanner (pendulum_value_iteration), DynamicProgrammingPlanner (pendulum_value_iteration_vs_lqr), DynamicProgrammingPlanner (pendulum_value_iteration_vs_lqr_vs_rl) |
| `name` | `infinite` | default | Comparison.__getitem__ (cartpole_lqr) |
| `output_port_id` | `y` | passed | WiredDiagramMixin.connect_new_output_port (racecar_toward_mpc) |
| `port` | `u` | default | Demux (racecar_toward_mpc) |
| `port` | `y` | default | TrajectorySource (cartpole_lqr), WhiteNoise (cartpole_dynamic_controller) |
| `port` | `y` | passed | Demux (racecar_toward_mpc) |
| `ports` | `error` | default | PID (siso_transfer_function_analysis) |
| `ports` | `reference` | passed | PID (racecar_toward_mpc) |
| `precompute_backend` | `numpy` | default | StateSpaceGrid (double_integrator_policy_evaluation), StateSpaceGrid (pendulum_cost_to_go_approximation) |
| `record` | `plant` | default | DynamicSimulation.compute_trajectory (cartpole_dynamic_controller), DynamicSimulation.compute_trajectory (cartpole_lqr), DynamicSimulation.compute_trajectory (cartpole_static_controller), DynamicSimulation.compute_trajectory (double_integrator_minimum_time), DynamicSimulation.compute_trajectory (double_integrator_policy_evaluation), DynamicSimulation.compute_trajectory (drone_ppo), DynamicSimulation.compute_trajectory (grid_world_dynamic_programming), DynamicSimulation.compute_trajectory (gymnasium_interface) … and 5 more |
| `renderer` | `matplotlib` | default | Comparison.plot_control_law (cartpole_lqr), Comparison.plot_control_law (pendulum_value_iteration_vs_lqr), Comparison.plot_control_law (pendulum_value_iteration_vs_lqr_vs_rl), Comparison.plot_cost_to_go (cartpole_lqr), Comparison.plot_cost_to_go (pendulum_value_iteration_vs_lqr), Comparison.plot_cost_to_go (pendulum_value_iteration_vs_lqr_vs_rl), DynamicPlotting.plot_phase_plane (cartpole_static_controller), DynamicPlotting.plot_phase_plane (ode_simulation) … and 60 more |
| `renderer` | `meshcat` | passed | SampledDiagramSystem.animate (racecar_toward_mpc) |
| `reward` | `running` | default | ReinforcementLearningPlanner (drone_ppo), ReinforcementLearningPlanner (gymnasium_interface), ReinforcementLearningPlanner (pendulum_value_iteration_vs_lqr_vs_rl) |
| `role` | `plant/car` | passed | Trajectory.of (racecar_toward_mpc) |
| `scene_color` | `tab:red` | default | mpc_animation_overlays (racecar_toward_mpc) |
| `solver` | `euler` | default | DynamicProgrammingPlanner (double_integrator_minimum_time), DynamicProgrammingPlanner (double_integrator_policy_evaluation), DynamicProgrammingPlanner (grid_world_dynamic_programming), DynamicProgrammingPlanner (pendulum_cost_to_go_approximation), DynamicProgrammingPlanner (pendulum_value_iteration), DynamicProgrammingPlanner (pendulum_value_iteration_vs_lqr), DynamicProgrammingPlanner (pendulum_value_iteration_vs_lqr_vs_rl), StateSpaceGrid (double_integrator_policy_evaluation) … and 1 more |
| `solver` | `euler` | passed | DynamicSimulation.compute_trajectory (double_integrator_minimum_time), DynamicSimulation.compute_trajectory (double_integrator_policy_evaluation), DynamicSimulation.compute_trajectory (pendulum_value_iteration_vs_lqr), DynamicSimulation.compute_trajectory (pendulum_value_iteration_vs_lqr_vs_rl) |
| `solver` | `rk4` | default | MPPIPlanner (racecar_toward_mpc), PlanningProblem.compare (cartpole_lqr), PlanningProblem.compare (pendulum_value_iteration_vs_lqr), PlanningProblem.compare (pendulum_value_iteration_vs_lqr_vs_rl), PlanningProblem.evaluate (drone_ppo), ReinforcementLearningPlanner (drone_ppo), ReinforcementLearningPlanner (gymnasium_interface), ReinforcementLearningPlanner (pendulum_value_iteration_vs_lqr_vs_rl) … and 1 more |
| `solver_warnings` | `warn` | default | DynamicSimulation.compute_trajectory (cartpole_dynamic_controller), DynamicSimulation.compute_trajectory (cartpole_lqr), DynamicSimulation.compute_trajectory (cartpole_static_controller), DynamicSimulation.compute_trajectory (double_integrator_minimum_time), DynamicSimulation.compute_trajectory (double_integrator_policy_evaluation), DynamicSimulation.compute_trajectory (drone_ppo), DynamicSimulation.compute_trajectory (grid_world_dynamic_programming), DynamicSimulation.compute_trajectory (gymnasium_interface) … and 4 more |
| `source_port_id` | `speed` | passed | WiredDiagramMixin.connect (racecar_toward_mpc) |
| `source_port_id` | `u` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller), WiredDiagramMixin.connect (racecar_toward_mpc) |
| `source_port_id` | `u[0]` | passed | WiredDiagramMixin.connect (racecar_toward_mpc) |
| `source_port_id` | `u[1]` | passed | WiredDiagramMixin.connect (racecar_toward_mpc) |
| `source_port_id` | `y` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller), WiredDiagramMixin.connect (racecar_toward_mpc) |
| `source_port_id` | `y[0:3]` | passed | WiredDiagramMixin.connect_new_output_port (racecar_toward_mpc) |
| `source_sys_id` | `car` | passed | WiredDiagramMixin.connect (racecar_toward_mpc) |
| `source_sys_id` | `cmd` | passed | WiredDiagramMixin.connect (racecar_toward_mpc) |
| `source_sys_id` | `controller` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `source_sys_id` | `input` | passed | WiredDiagramMixin.connect (racecar_toward_mpc) |
| `source_sys_id` | `measurement_noise` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `source_sys_id` | `plant` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `source_sys_id` | `pose` | passed | WiredDiagramMixin.connect_new_output_port (racecar_toward_mpc) |
| `source_sys_id` | `process_noise` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `source_sys_id` | `speed` | passed | WiredDiagramMixin.connect (racecar_toward_mpc) |
| `style` | `-` | default | Arrow (ode_simulation) |
| `sys_id` | `car` | passed | DiagramSystem.add_subsystem (racecar_toward_mpc) |
| `sys_id` | `cmd` | passed | DiagramSystem.add_subsystem (racecar_toward_mpc) |
| `sys_id` | `controller` | passed | DiagramSystem.add_subsystem (cartpole_dynamic_controller) |
| `sys_id` | `measurement_noise` | passed | DiagramSystem.add_subsystem (cartpole_dynamic_controller) |
| `sys_id` | `plant` | passed | DiagramSystem.add_subsystem (cartpole_dynamic_controller) |
| `sys_id` | `pose` | passed | DiagramSystem.add_subsystem (racecar_toward_mpc) |
| `sys_id` | `process_noise` | passed | DiagramSystem.add_subsystem (cartpole_dynamic_controller) |
| `sys_id` | `speed` | passed | DiagramSystem.add_subsystem (racecar_toward_mpc) |
| `target_port_id` | `P_cmd` | passed | WiredDiagramMixin.connect (racecar_toward_mpc) |
| `target_port_id` | `d` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `target_port_id` | `delta_cmd` | passed | WiredDiagramMixin.connect (racecar_toward_mpc) |
| `target_port_id` | `n` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `target_port_id` | `r` | passed | WiredDiagramMixin.connect (racecar_toward_mpc) |
| `target_port_id` | `u` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller), WiredDiagramMixin.connect (racecar_toward_mpc) |
| `target_port_id` | `y` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller), WiredDiagramMixin.connect (racecar_toward_mpc) |
| `target_sys_id` | `car` | passed | WiredDiagramMixin.connect (racecar_toward_mpc) |
| `target_sys_id` | `cmd` | passed | WiredDiagramMixin.connect (racecar_toward_mpc) |
| `target_sys_id` | `controller` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `target_sys_id` | `plant` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `target_sys_id` | `pose` | passed | WiredDiagramMixin.connect (racecar_toward_mpc) |
| `target_sys_id` | `speed` | passed | WiredDiagramMixin.connect (racecar_toward_mpc) |
| `title` | `` | passed | ReferenceTrack.plot (racecar_toward_mpc), Scene.plot (racecar_toward_mpc) |
| `title` | `$g_{\mathrm{lane}} + g_{\mathrm{obs}}$` | passed | plot_cost_field (racecar_toward_mpc) |
| `title` | `Gaussian approx` | passed | StateSpaceGrid.plot_cost_to_go (pendulum_cost_to_go_approximation) |
| `title` | `J after 25 sweeps (horizon 1.25 s)` | passed | DynamicProgrammingPlanner.plot_cost_to_go (double_integrator_minimum_time) |
| `title` | `J after 250 sweeps (horizon 12.50 s)` | passed | DynamicProgrammingPlanner.plot_cost_to_go (double_integrator_minimum_time) |
| `title` | `J vs. J_hat` | passed | StateSpaceGrid.plot_cost_to_go (pendulum_cost_to_go_approximation) |
| `title` | `J_riccati` | passed | StateSpaceGrid.plot_cost_to_go (pendulum_cost_to_go_approximation) |
| `title` | `J_riccati vs. J_hat` | passed | StateSpaceGrid.plot_cost_to_go (pendulum_cost_to_go_approximation) |
| `title` | `Optimal time-to-go $J^*$` | passed | DynamicProgrammingPlanner.plot_cost_to_go (double_integrator_policy_evaluation) |
| `title` | `Quadratic approx` | passed | StateSpaceGrid.plot_cost_to_go (pendulum_cost_to_go_approximation) |
| `title` | `Time lost by the PD policy, $J^\pi - J^*$` | passed | StateSpaceGrid.plot_cost_to_go (double_integrator_policy_evaluation) |
| `title` | `Time-to-go of the PD policy` | passed | DynamicProgrammingPlanner.plot_cost_to_go (double_integrator_policy_evaluation) |
| `title` | `\|Bellman residual\| of $J^*$` | passed | StateSpaceGrid.plot_cost_to_go (double_integrator_minimum_time) |
| `transcription` | `direct_collocation` | passed | TrajectoryOptimizationPlanner (cartpole_lqr), TrajectoryOptimizationPlanner (racecar_toward_mpc) |

## Catalog plants, blocks and controllers built, across the set

A class counts when its `__init__` ran during the notebook, built by the script or inside the library; *by script* when the call came from the notebook's code.

**Catalog plants**

| Class | Notebooks (by script ✓) |
| --- | --- |
| `minilink.dynamics.catalog.aerial.drone.Drone2D (subclassed)` | drone_ppo ✓, gymnasium_interface ✓ |
| `minilink.dynamics.catalog.equations.integrators.DoubleIntegrator` | double_integrator_minimum_time ✓, double_integrator_policy_evaluation ✓ |
| `minilink.dynamics.catalog.mass_spring_damper.linear.SingleMass` | numpy_state_space ✓ |
| `minilink.dynamics.catalog.pendulum.cartpole.CartPole` | cartpole_static_controller ✓, cartpole_dynamic_controller ✓, cartpole_lqr ✓ |
| `minilink.dynamics.catalog.pendulum.cartpole.NoisyCartPole` | cartpole_dynamic_controller ✓ |
| `minilink.dynamics.catalog.pendulum.pendulum.InvertedPendulum` | pendulum_cost_to_go_approximation ✓, pendulum_value_iteration_vs_lqr_vs_rl ✓ |
| `minilink.dynamics.catalog.pendulum.pendulum.Pendulum` | pendulum_value_iteration ✓, grid_world_dynamic_programming ✓, pendulum_value_iteration_vs_lqr ✓, gymnasium_interface ✓ |
| `minilink.dynamics.catalog.vehicles.racecar.UdeSRacecar` | racecar_toward_mpc ✓ |
| `minilink.dynamics.catalog.vehicles.racecar.UdeSRacecarDyn` | racecar_toward_mpc ✓ |

**Blocks**

| Class | Notebooks (by script ✓) |
| --- | --- |
| `minilink.blocks.neural.MLP` | drone_ppo, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.blocks.routing.Demux` | racecar_toward_mpc ✓ |
| `minilink.blocks.routing.Error` | siso_transfer_function_analysis |
| `minilink.blocks.sources.TrajectorySource` | racecar_toward_mpc, cartpole_lqr ✓ |
| `minilink.blocks.sources.WhiteNoise` | cartpole_dynamic_controller ✓ |
| `minilink.blocks.transfer_function.TransferFunction` | numpy_state_space, siso_transfer_function_analysis ✓ |

**Controllers and observers**

| Class | Notebooks (by script ✓) |
| --- | --- |
| `minilink.control.neural.NeuralPolicy` | drone_ppo, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.control.siso.PID` | racecar_toward_mpc ✓, siso_transfer_function_analysis ✓ |
| `minilink.control.state.StateFeedback` | numpy_state_space, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.control.state.TimeVaryingFeedback` | cartpole_lqr |
| `minilink.control.state.TrajectoryFeedback` | cartpole_lqr |
| `minilink.estimation.observer.StateObserver` | numpy_state_space |

**Other systems (diagrams, policies, wrappers)**

| Class | Notebooks (by script ✓) |
| --- | --- |
| `minilink.core.diagram.DiagramSystem` | cartpole_static_controller, cartpole_dynamic_controller ✓, racecar_toward_mpc ✓, siso_transfer_function_analysis, ode_simulation, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.core.discrete.sampled_diagram.SampledDiagramSystem` | racecar_toward_mpc |
| `minilink.core.discrete.sampled_system.SampledSystem` | racecar_toward_mpc |
| `minilink.dynamics.abstraction.state_space.LinearizedSystem` | numpy_state_space, cartpole_dynamic_controller, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.planning.dynamic_programming.lookup_policy.LookupPolicy` | pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.planning.trajectory_optimization.mpc.predictive.ModelPredictiveController` | racecar_toward_mpc ✓ |
| `minilink.planning.trajectory_optimization.mpc.predictive.PlanCommand` | racecar_toward_mpc |
| `minilink.planning.trajectory_optimization.mpc.predictive.PlanMemory` | racecar_toward_mpc |
| `minilink.planning.trajectory_optimization.mpc.predictive.PlanSolver` | racecar_toward_mpc |

**Systems the notebooks write themselves**

| Class | Notebooks (by script ✓) |
| --- | --- |
| `CustomController (from `minilink.core.system.System`)` | cartpole_static_controller ✓ |
| `InputSignal (from `minilink.core.system.System`)` | ode_simulation ✓ |
| `LQG_Controller (from `minilink.core.system.DynamicSystem`)` | cartpole_dynamic_controller ✓ |
| `MyCustomController (from `minilink.core.system.System`)` | ode_simulation ✓ |
| `NonlinearMassSpringDamper (from `minilink.core.system.DynamicSystem`)` | ode_simulation ✓ |
| `NormalizedDrone2D (from `minilink.dynamics.catalog.aerial.drone.Drone2D`)` | drone_ppo ✓, gymnasium_interface ✓ |
| `PositioningPolicy (from `minilink.core.system.System`)` | double_integrator_policy_evaluation ✓ |
| `ReferenceSignal (from `minilink.core.system.System`)` | ode_simulation ✓ |

**Other minilink objects built** (not systems: costs, sets, planners, simulators, solver backends, transcriptions, optimizers, renderers, drawing primitives)

| Class | Notebooks |
| --- | --- |
| `minilink.core.compile.evaluators.compiled.CompiledCall` | racecar_toward_mpc, drone_ppo, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.core.compile.evaluators.compiled.CompiledMethod` | numpy_state_space, cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, siso_transfer_function_analysis, ode_simulation, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.core.compile.evaluators.diagram.DiagramEvaluator` | cartpole_static_controller, cartpole_dynamic_controller, siso_transfer_function_analysis, ode_simulation, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.core.compile.evaluators.discrete.SampledDiagramEvaluator` | racecar_toward_mpc |
| `minilink.core.compile.evaluators.dynamic.DynamicEvaluator` | numpy_state_space, cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, siso_transfer_function_analysis, drone_ppo, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.core.costs.QuadraticCost` | racecar_toward_mpc, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.core.costs.SampledCost` | racecar_toward_mpc, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.core.costs.SumCost` | racecar_toward_mpc |
| `minilink.core.costs.TimeCost` | double_integrator_minimum_time, double_integrator_policy_evaluation |
| `minilink.core.distributions.Gaussian` | drone_ppo, gymnasium_interface |
| `minilink.core.distributions.Uniform` | pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.core.fields.FieldCost` | racecar_toward_mpc |
| `minilink.core.fields.GridField` | pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.core.fields.QuadraticField` | pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.core.geometry.paths.PolylinePath` | racecar_toward_mpc |
| `minilink.core.geometry.shapes.Sphere` | racecar_toward_mpc |
| `minilink.core.geometry.shapes.Union` | racecar_toward_mpc |
| `minilink.core.params.DelegatedParams` | numpy_state_space, cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, siso_transfer_function_analysis, ode_simulation, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.core.params.ParamBranch` | racecar_toward_mpc, drone_ppo, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.core.params.ParamTree` | numpy_state_space, cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, siso_transfer_function_analysis, ode_simulation, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.core.sets.BoxInputSet` | racecar_toward_mpc, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.core.sets.BoxSet` | racecar_toward_mpc, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.core.sets.SingletonSet` | racecar_toward_mpc, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.core.shaping.QuadraticExcess` | racecar_toward_mpc |
| `minilink.core.shaping.QuadraticHinge` | racecar_toward_mpc |
| `minilink.core.signals.InputPort` | numpy_state_space, cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, siso_transfer_function_analysis, ode_simulation, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.core.signals.OutputPort` | numpy_state_space, cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, siso_transfer_function_analysis, ode_simulation, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.core.signals.VectorSignal` | numpy_state_space, cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, siso_transfer_function_analysis, ode_simulation, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.core.wiring.DiagramOutputPort` | cartpole_static_controller, racecar_toward_mpc, siso_transfer_function_analysis, ode_simulation, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.dynamics.catalog.vehicles.terrain.Terrain` | racecar_toward_mpc |
| `minilink.dynamics.catalog.vehicles.tires.BrushTire` | racecar_toward_mpc |
| `minilink.graphical.animation.animator.Animator` | cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, ode_simulation, drone_ppo, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.graphical.animation.drawables.SceneHistory` | racecar_toward_mpc |
| `minilink.graphical.animation.drawables.SceneVisualizer` | racecar_toward_mpc |
| `minilink.graphical.animation.primitives.Arrow` | cartpole_static_controller, cartpole_dynamic_controller, ode_simulation, drone_ppo, cartpole_lqr, gymnasium_interface |
| `minilink.graphical.animation.primitives.Box` | cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, ode_simulation, drone_ppo, cartpole_lqr, gymnasium_interface |
| `minilink.graphical.animation.primitives.Circle` | cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, siso_transfer_function_analysis, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.graphical.animation.primitives.CustomLine` | cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, siso_transfer_function_analysis, ode_simulation, drone_ppo, cartpole_lqr, gymnasium_interface |
| `minilink.graphical.animation.primitives.ExtrudedPolygon` | racecar_toward_mpc |
| `minilink.graphical.animation.primitives.HorizonPolyline` | racecar_toward_mpc |
| `minilink.graphical.animation.primitives.Point` | drone_ppo, gymnasium_interface |
| `minilink.graphical.animation.primitives.Rod` | cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.graphical.animation.primitives.TorqueArrow` | pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.graphical.animation.primitives.TrajectoryPolyline` | racecar_toward_mpc |
| `minilink.graphical.animation.renderers.matplotlib_renderer.MatplotlibRenderer` | cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, ode_simulation, drone_ppo, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.graphical.animation.renderers.meshcat_renderer.MeshcatRenderer` | racecar_toward_mpc |
| `minilink.graphical.common.animation_result.Clip` | cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, ode_simulation, drone_ppo, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.graphical.common.plot_result.NoAxes` | cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, siso_transfer_function_analysis, ode_simulation, drone_ppo, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.graphical.meshes.TriangleMesh` | racecar_toward_mpc |
| `minilink.interfaces.gymnasium.ProblemEnv` | gymnasium_interface |
| `minilink.interfaces.gymnasium.Sys2Gym` | gymnasium_interface |
| `minilink.learning.reinforcement_learning.algorithms.ppo.PPO` | drone_ppo, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.learning.reinforcement_learning.critics.ValueFunction` | drone_ppo, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.learning.reinforcement_learning.planner.ReinforcementLearningPlanner` | drone_ppo, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.learning.reinforcement_learning.policy.ExplorationPolicy` | drone_ppo, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.learning.reinforcement_learning.policy.GaussianHead` | drone_ppo, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.optimization.evaluators.jax_evaluator.JaxMathematicalProgramEvaluator` | racecar_toward_mpc, cartpole_lqr |
| `minilink.optimization.optimizer.Optimizer` | racecar_toward_mpc, cartpole_lqr |
| `minilink.optimization.optimizers.first_order.Adam` | drone_ppo, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.optimization.optimizers.scipy_minimize.ScipyMinimizeOptimizer` | racecar_toward_mpc, cartpole_lqr |
| `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid` | pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner` | pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.planning.dynamic_programming.lqr.LQRPlanner` | pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.planning.dynamic_programming.progress.SweepLog` | pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.planning.environment.RolloutEnvironment` | racecar_toward_mpc, drone_ppo, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.planning.evaluator.ProblemEvaluator` | drone_ppo, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.planning.problems.PlanningProblem` | racecar_toward_mpc, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.planning.spatial.collision.BoundCollisionBody` | racecar_toward_mpc |
| `minilink.planning.spatial.overlays.TrackCorridorOverlay` | racecar_toward_mpc |
| `minilink.planning.spatial.scene.Scene` | racecar_toward_mpc |
| `minilink.planning.spatial.state_fields.ClearanceField` | racecar_toward_mpc |
| `minilink.planning.spatial.state_fields.CorridorMarginField` | racecar_toward_mpc |
| `minilink.planning.spatial.state_fields.PathDistanceField` | racecar_toward_mpc |
| `minilink.planning.spatial.track.ReferenceTrack` | racecar_toward_mpc |
| `minilink.planning.step_model.StepModel` | racecar_toward_mpc, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.planning.trajectory_optimization.compiled.CompiledTrajectoryPlanner` | racecar_toward_mpc |
| `minilink.planning.trajectory_optimization.direct_collocation.DirectCollocationTranscription` | racecar_toward_mpc, cartpole_lqr |
| `minilink.planning.trajectory_optimization.mpc.viz.SampledFutures` | racecar_toward_mpc |
| `minilink.planning.trajectory_optimization.path_integral.CompiledMPPIPlanner` | racecar_toward_mpc |
| `minilink.planning.trajectory_optimization.path_integral.MPPIPlanner` | racecar_toward_mpc |
| `minilink.planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner` | racecar_toward_mpc, cartpole_lqr |
| `minilink.simulation.simulator.Simulator` | cartpole_static_controller, cartpole_dynamic_controller, ode_simulation, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface |
| `minilink.simulation.solvers.euler_fixed.EulerFixedStepSolverBackend` | pendulum_value_iteration_vs_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.simulation.solvers.rk4_fixed.RK4SolverBackend` | cartpole_dynamic_controller |
| `minilink.simulation.solvers.scipy_ivp.SciPySolverBackend` | cartpole_static_controller, ode_simulation, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, cartpole_lqr, gymnasium_interface |

Static notebooks (not run): the plants and blocks their code names are in their own sections below.

## Per library package

For each package: the public calls the set makes into it (callee as defined, the notebooks, the argument values passed explicitly, and the values the defaults took for option-like parameters), then its modules with the lines the whole set executes (union over the 17 traced notebooks), counted twice: the lines inside function bodies (what runs when the library is used) and all lines (import-time definitions included). A module whose functions never ran is listed as imported only, or never executed. The three static notebooks add no coverage.

### `minilink` — 0/0 function-body statements run by the set (13/15 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink` | 0/0 | 13/15 | (no functions) |

### `minilink.analysis` — 635/1016 function-body statements run by the set (808/1270 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `frequency.plot_pzmap` | numpy_state_space | sys: SingleMass | method: 'auto'; renderer: 'matplotlib'; show: true |
| `frequency.pzmap` | numpy_state_space | sys: SingleMass | method: 'auto' |
| `frequency.transfer_function` | numpy_state_space | sys: SingleMass | method: 'auto' |
| `linearization.linearize` | cartpole_dynamic_controller, cartpole_lqr | sys: CartPole; x_bar: 'array[0.0, 3.141593, 0.0, 0.0]'; u_bar: 'array[0.0]'; eps: 0.01 | method: 'auto' |
| `structural.controllability` | numpy_state_space | sys: SingleMass | method: 'auto' |
| `structural.observability` | numpy_state_space | sys: SingleMass | method: 'auto' |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.analysis` | 0/0 | 4/4 | (no functions) |
| `minilink.analysis.derivatives` | 23/32 | 34/47 | cartpole_dynamic_controller, cartpole_lqr, numpy_state_space, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, siso_transfer_function_analysis |
| `minilink.analysis.frequency` | 84/139 | 121/176 | numpy_state_space, siso_transfer_function_analysis |
| `minilink.analysis.linear` | 209/244 | 243/278 | numpy_state_space, siso_transfer_function_analysis |
| `minilink.analysis.linearization` | 184/268 | 233/321 | cartpole_dynamic_controller, cartpole_lqr, numpy_state_space, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, siso_transfer_function_analysis |
| `minilink.analysis.riccati` | 34/35 | 44/45 | cartpole_lqr, numpy_state_space, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.analysis.structural` | 38/39 | 50/60 | numpy_state_space, siso_transfer_function_analysis |
| `minilink.analysis.time_response` | 63/67 | 79/83 | siso_transfer_function_analysis |

Never executed by the set (not even imported): `minilink.analysis.discretization` (5 statements), `minilink.analysis.equilibria` (24 statements), `minilink.analysis.lyapunov` (133 statements), `minilink.analysis.modal` (37 statements), `minilink.analysis.sensitivity_functions` (57 statements).

### `minilink.blocks` — 145/349 function-body statements run by the set (253/501 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `routing.Demux.__init__` | racecar_toward_mpc | dims: [1, 1], [3, 8]; port: 'y' | — |
| `sources.TrajectorySource.__init__` | cartpole_lqr | t: 'array(41,)'; values: 'array(1, 41)' | hold: 'linear'; port: 'y' |
| `sources.WhiteNoise.__init__` | cartpole_dynamic_controller | dim: 1, 4; psd: 0.0001, 1e-05; seed: 1, 2 | hold: 'zoh'; port: 'y' |
| `transfer_function.TransferFunction.__init__` | siso_transfer_function_analysis | numerator: [1.0]; denominator: [10.0, 2.0, 10.0] | expose_state: true |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.blocks` | 0/0 | 4/4 | (no functions) |
| `minilink.blocks.neural` | 36/38 | 44/46 | drone_ppo, gymnasium_interface, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.blocks.routing` | 21/58 | 41/84 | racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.blocks.sources` | 61/139 | 106/184 | cartpole_dynamic_controller, cartpole_lqr, racecar_toward_mpc |
| `minilink.blocks.step` | 10/10 | 17/17 | racecar_toward_mpc |
| `minilink.blocks.transfer_function` | 17/55 | 41/84 | numpy_state_space, siso_transfer_function_analysis |

Never executed by the set (not even imported): `minilink.blocks.basic` (24 statements), `minilink.blocks.filters` (17 statements), `minilink.blocks.nonlinear` (41 statements).

### `minilink.catalog` — 0/0 function-body statements run by the set (4/4 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.catalog` | 0/0 | 4/4 | (no functions) |

### `minilink.control` — 371/1107 function-body statements run by the set (481/1356 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `design.lqr` | cartpole_lqr | sys: LinearizedSystem; Q: 'array(4, 4)'; R: 'array[[1.0]]' | method: 'auto' |
| `design.lqr_finite_horizon` | cartpole_lqr | sys: LinearizedSystem; Q: 'array(4, 4)'; R: 'array[[1.0]]'; S_f: 'array(4, 4)'; horizon: 10.0 | after: 'hold'; method: 'auto' |
| `design.lqr_gain` | numpy_state_space | A: 'array[[0.0, 1.0], [-4.0, -1.0]]'; B: 'array[[0.0], [1.0]]'; Q: 'array[[1.0, 0.0], [0.0, 1.0]]'; R: 'array[[0.1]]' | — |
| `design.lqr_trajectory` | cartpole_lqr | sys: CartPole; trajectory: Trajectory; Q: 'array(4, 4)'; R: 'array[[1.0]]' | method: 'auto' |
| `design.place` | numpy_state_space | sys: SingleMass; poles: 'array[-3.0, -3.5]' | method: 'auto' |
| `design.place_gain` | numpy_state_space | A: 'array[[0.0, 1.0], [-4.0, -1.0]]'; B: 'array[[0.0], [1.0]]'; poles: 'array[-3.0, -3.5]' | — |
| `siso.PID.__init__` | racecar_toward_mpc, siso_transfer_function_analysis | Kp: 40.0, 1.0; Ki: 20.0, 1.0; Kd: 5.0, 1.0; tau: 0.05, 0.01; ports: 'reference'; u_min: -80.0; u_max: 80.0 | e_int_min: '-inf'; e_int_max: 'inf' |
| `state.TimeVaryingFeedback.plot_gain_schedule` | cartpole_lqr | — | renderer: 'matplotlib'; show: true |
| `state.TrajectoryFeedback.plot_gain_schedule` | cartpole_lqr | — | renderer: 'matplotlib'; show: true |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.control` | 0/0 | 4/4 | (no functions) |
| `minilink.control.design` | 103/126 | 127/160 | cartpole_lqr, numpy_state_space |
| `minilink.control.neural` | 69/107 | 87/125 | drone_ppo, gymnasium_interface, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.control.siso` | 116/143 | 147/174 | racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.control.state` | 83/119 | 116/152 | cartpole_lqr, numpy_state_space, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |

Never executed by the set (not even imported): `minilink.control.geometric` (216 statements), `minilink.control.impedance` (86 statements), `minilink.control.modelbased` (127 statements), `minilink.control.robotic` (201 statements), `minilink.control.stochastic` (111 statements).

### `minilink.core` — 1845/3130 function-body statements run by the set (2805/4111 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `costs.CostFunction.__add__` | racecar_toward_mpc | — | other: FieldCost |
| `costs.QuadraticCost.from_system` | racecar_toward_mpc, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl | sys: UdeSRacecar, Pendulum, CartPole, InvertedPendulum; Q: 'array(3, 3)', 'array[[1.0, 0.0], [0.0, 1.0]]', 'array(4, 4)', 'array[[20.0, 0.0], [0.0, 2.0]]'; R: 'array[[2.0, 0.0], [0.0, 1.0]]', 'array[[1.0]]', 'array[[0.01]]', 'array[[2.0]]'; u_bar: 'array[3.5, 0.0]', 'array[2.0, 0.0]', 'array[0.0]'; S: 'array[[10.0, 0.0], [0.0, 10.0]]'; x_bar: 'array[-3.141593, 0.0]', 'array[0.0, 3.141593, 0.0, 0.0]', 'array[0.0, 0.0]' | — |
| `costs.TimeCost.from_system` | double_integrator_minimum_time, double_integrator_policy_evaluation | sys: DoubleIntegrator; radius: 0.1 | — |
| `costs.TimeCost.g` | double_integrator_minimum_time | x: 'array[-2.0, -2.0]', 'array[-2.0, -1.98]', 'array[-2.0, -1.96]', 'array[-2.0, -1.94]', 'array[-2.0, -1.92]', 'array[-2.0, -1.9]'; u: 'array[0.0]' | — |
| `diagram.DiagramSystem.__init__` | cartpole_dynamic_controller, racecar_toward_mpc | — | — |
| `diagram.DiagramSystem.add_subsystem` | cartpole_dynamic_controller, racecar_toward_mpc | sys: LQG_Controller, NoisyCartPole, WhiteNoise, Demux, PID, UdeSRacecarDyn; sys_id: 'controller', 'plant', 'process_noise', 'measurement_noise', 'cmd', 'speed', 'car', 'pose' | — |
| `distributions.Gaussian.__init__` | drone_ppo, gymnasium_interface | mean: 'array[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]'; std: [5.0, 5.0, 1.0, 1.0, 1.0, 0.2] | — |
| `distributions.Uniform.__init__` | pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface | lower: [-3.141592653589793, -6.0], [-3.141592653589793, -1.0]; upper: [3.141592653589793, 6.0], [3.141592653589793, 1.0] | — |
| `fields.Field.__call__` | cartpole_lqr, double_integrator_policy_evaluation | — | — |
| `fields.Field.as_cost` | racecar_toward_mpc | weight: 20.0, 40.0, 1.0; shaping: QuadraticHinge, QuadraticExcess | — |
| `params.held_params.<locals>.get` | racecar_toward_mpc | — | — |
| `params.own_params.<locals>.get` | numpy_state_space, drone_ppo, cartpole_lqr, double_integrator_policy_evaluation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface | — | — |
| `params.own_params.<locals>.set_` | double_integrator_policy_evaluation | — | — |
| `params.param_view.<locals>.read` | pendulum_cost_to_go_approximation | — | — |
| `sets.SingletonSet.__init__` | cartpole_lqr | point: 'array[0.0, 3.141593, 0.0, 0.0]' | — |
| `shaping.quadratic_excess` | racecar_toward_mpc | — | — |
| `shaping.quadratic_hinge` | racecar_toward_mpc | threshold: 0.2 | — |
| `signals.VectorSignal.box` | cartpole_lqr, pendulum_cost_to_go_approximation | — | — |
| `system.DynamicSystem.__init__` | cartpole_dynamic_controller, ode_simulation | state_dim: 4, 2; input_dim: 1; output_dim: 2 | expose_state: false |
| `system.System.__init__` | cartpole_static_controller, ode_simulation, double_integrator_policy_evaluation | — | expose_state: false |
| `system.System.__matmul__` | cartpole_static_controller, racecar_toward_mpc, siso_transfer_function_analysis, ode_simulation, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface | — | other: CartPole, UdeSRacecar, DiagramSystem, TransferFunction, NonlinearMassSpringDamper, NormalizedDrone2D, Pendulum, DoubleIntegrator, InvertedPendulum |
| `system.System.__rshift__` | siso_transfer_function_analysis, ode_simulation, cartpole_lqr | — | other: TransferFunction, NonlinearMassSpringDamper, DiagramSystem, CartPole |
| `system.System.add_input_port` | cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, ode_simulation, double_integrator_policy_evaluation | id: 'y', 'r', 'u', 'x'; dim: 4, 1, 2; nominal_value: 0.0 | — |
| `system.System.add_output_port` | cartpole_static_controller, cartpole_dynamic_controller, ode_simulation, double_integrator_policy_evaluation | id: 'u', 'z', 'r'; dim: 1, 4; function: ctl(), ctl(), compute_state(), signal(), ctl(), signal(), ctl(); dependencies: '["y"]', [], 'all' | — |
| `system.System.input_box` | racecar_toward_mpc, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface | — | — |
| `system.System.m` | racecar_toward_mpc | — | — |
| `system.System.ports` | cartpole_static_controller, cartpole_dynamic_controller | u: 'array[0.0, 0.0, 0.0, 0.0, 0.0]', 'array[0.0, 0.0, 0.0, 0.0, 0.5]', 'array[0.5, 2.5, 0.0, 0.0, 0.0]', 'array[0.5, 2.5, 1.1e-05, 9e-06, 0.0]', 'array[0.5, 2.5, 0.000217, 0.000181, 0.0]', 'array[0.5, 2.5, 0.000326, 0.000271, 0.0]', 'array[0.528451, 3.061936, -0.019216, 0.00667, 0.0]', 'array[0.528451, 3.061936, -0.020253, -0.009228, 0.0]', 'array[0.528446, 3.061857, -0.018518, -0.005793, 0.0]', 'array[0.444806, 3.043748, 0.00085, -0.002953, 0.0]', 'array[0.4448, 3.043735, 0.001257, -0.002141, 0.0]' | — |
| `trajectory.Trajectory.of` | racecar_toward_mpc | role: 'plant/car' | — |
| `wiring.WiredDiagramMixin.connect` | cartpole_dynamic_controller, racecar_toward_mpc | source_sys_id: 'controller', 'plant', 'process_noise', 'measurement_noise', 'input', 'cmd', 'car', 'speed'; source_port_id: 'u', 'y', 'u[0]', 'speed', 'u[1]'; target_sys_id: 'plant', 'controller', 'cmd', 'speed', 'car', 'pose'; target_port_id: 'u', 'y', 'd', 'n', 'r', 'P_cmd', 'delta_cmd' | — |
| `wiring.WiredDiagramMixin.connect_new_output_port` | racecar_toward_mpc | source_sys_id: 'pose'; source_port_id: 'y[0:3]'; output_port_id: 'y' | — |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.core` | 0/0 | 4/4 | (no functions) |
| `minilink.core.assembly` | 180/219 | 217/256 | cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.backends` | 44/61 | 75/92 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.closed_loop` | 102/226 | 142/266 | cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.costs` | 191/277 | 295/381 | cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.core.diagram` | 45/78 | 64/109 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.distributions` | 80/154 | 151/225 | cartpole_dynamic_controller, drone_ppo, gymnasium_interface, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.core.exports` | 13/15 | 17/19 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.fields` | 121/369 | 262/510 | cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, grid_world_dynamic_programming, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.core.geometry` | 0/0 | 3/3 | (no functions) |
| `minilink.core.inspect` | 23/139 | 41/157 | numpy_state_space |
| `minilink.core.kinematics` | 56/70 | 69/87 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, drone_ppo, gymnasium_interface, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.core.operators` | 33/91 | 49/107 | cartpole_lqr, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.options` | 7/8 | 10/11 | cartpole_dynamic_controller, cartpole_lqr, drone_ppo, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.core.params` | 315/382 | 383/450 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.reporting` | 8/14 | 14/20 | cartpole_lqr, racecar_toward_mpc |
| `minilink.core.roles` | 47/77 | 83/113 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.sets` | 64/205 | 167/308 | cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.core.shaping` | 16/37 | 43/64 | racecar_toward_mpc |
| `minilink.core.signals` | 65/79 | 86/100 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.system` | 101/165 | 161/230 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.topology` | 49/55 | 55/61 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.trajectory` | 96/140 | 148/192 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.wiring` | 189/269 | 266/346 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |

Never executed by the set (not even imported): `minilink.core.compile` (0 statements), `minilink.core.discrete` (0 statements), `minilink.core.facades` (0 statements).

### `minilink.core.compile` — 858/1466 function-body statements run by the set (1266/1874 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.core.compile.compiler` | 106/175 | 139/208 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.compile.evaluators.base` | 104/199 | 157/252 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.compile.evaluators.compiled` | 51/56 | 71/76 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.compile.evaluators.diagram` | 131/149 | 165/183 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, siso_transfer_function_analysis |
| `minilink.core.compile.evaluators.discrete` | 149/372 | 223/446 | racecar_toward_mpc |
| `minilink.core.compile.evaluators.dynamic` | 23/27 | 38/42 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, drone_ppo, gymnasium_interface, numpy_state_space, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.compile.evaluators.jacobian` | 80/200 | 99/219 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.compile.evaluators.stepping` | 90/127 | 113/150 | cartpole_dynamic_controller, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.core.compile.plan` | 124/148 | 249/273 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |

Imported by the set, no function of it run: `minilink.core.compile.evaluators.static` (13 body statements).

Never executed by the set (not even imported): `minilink.core.compile.evaluators` (0 statements).

### `minilink.core.discrete` — 227/405 function-body statements run by the set (370/548 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `sampled_diagram.SampledDiagramSystem.animate` | racecar_toward_mpc | overlays: '["<minilink.planning.spatial.overlays.TrackCorridorOverl...; is_3d: true; renderer: 'meshcat' | show: true |
| `step_diagram.StepDiagramSystem.__mod__` | racecar_toward_mpc | — | — |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.core.discrete.sampled_diagram` | 125/176 | 166/217 | racecar_toward_mpc |
| `minilink.core.discrete.sampled_system` | 87/177 | 163/253 | racecar_toward_mpc |
| `minilink.core.discrete.step_diagram` | 12/38 | 26/52 | racecar_toward_mpc |
| `minilink.core.discrete.step_system` | 3/14 | 15/26 | racecar_toward_mpc |

### `minilink.core.facades` — 120/292 function-body statements run by the set (191/363 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `animation.SystemAnimation.animate` | cartpole_static_controller, cartpole_dynamic_controller, ode_simulation, drone_ppo, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface | traj: Trajectory | is_3d: false; renderer: 'matplotlib'; show: true |
| `plotting.DynamicPlotting.plot_phase_plane` | cartpole_static_controller, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr | x_axis: 0, 1; y_axis: 2, 3; traj: Trajectory; u: [1.0] | streamplot: false; renderer: 'matplotlib'; show: true |
| `plotting.LinearPlotting.plot_bode` | siso_transfer_function_analysis | margins: false | method: 'auto'; renderer: 'matplotlib'; show: true |
| `plotting.LinearPlotting.plot_pzmap` | siso_transfer_function_analysis | show: false | method: 'auto'; renderer: 'matplotlib' |
| `plotting.LinearPlotting.plot_root_locus` | siso_transfer_function_analysis | show: false | method: 'auto'; renderer: 'matplotlib' |
| `plotting.LinearPlotting.plot_step_response` | siso_transfer_function_analysis | — | method: 'auto'; renderer: 'matplotlib'; show: true |
| `plotting.SystemPlotting.plot_control_law` | drone_ppo, double_integrator_policy_evaluation, gymnasium_interface | x_axis: 2; y_axis: 5; u_axis: 0, 1; bounds: '[[-2.0, 2.0], [-2.0, 2.0]]'; vmin: -1.0; vmax: 1.0 | is_3d: false; cmap: 'bwr'; renderer: 'matplotlib'; show: true |
| `plotting.SystemPlotting.plot_cost` | drone_ppo, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl | cost: HoverCost, CustomCostFunction, QuadraticCost; of: NormalizedDrone2D, Pendulum, InvertedPendulum; traj: Trajectory | renderer: 'matplotlib'; show: true |
| `plotting.SystemPlotting.plot_diagram` | cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, siso_transfer_function_analysis, ode_simulation, drone_ppo, pendulum_value_iteration, pendulum_value_iteration_vs_lqr_vs_rl | — | expand: true; show: true |
| `plotting.SystemPlotting.plot_trajectory` | cartpole_static_controller, cartpole_dynamic_controller, racecar_toward_mpc, ode_simulation, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface | signals: '["plant:x", "controller:u"]', '["plant:y"]', '["controller:z"]', set, '["speed", "grip"]', '["x", "u"]'; traj: Trajectory | renderer: 'matplotlib'; show: true |
| `simulation.DynamicSimulation.compute_trajectory` | cartpole_static_controller, cartpole_dynamic_controller, ode_simulation, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface | tf: 8, 10.0, 30.0, 5.0, 6.0, 15.0; dt: 0.01; verbose: false; u: <lambda(); n_samples: 2001, 201, 121, 301; solver: 'euler' | show: false; backend: 'numpy'; solver_warnings: 'warn'; record: 'plant' |
| `simulation.StepSimulation.compute_trajectory` | racecar_toward_mpc | tf: 10.0, 20.0; dt: 0.01, 0.002 | backend: 'numpy'; record: 'plant'; show: false; verbose: false |
| `simulation.SystemSimulation.compute_cost` | cartpole_lqr, double_integrator_policy_evaluation | cost: QuadraticCost, TimeCost; of: CartPole, DoubleIntegrator; traj: Trajectory | — |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.core.facades.animation` | 5/20 | 13/28 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, drone_ppo, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.core.facades.plotting` | 26/54 | 50/78 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.core.facades.simulation` | 89/206 | 118/235 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |

Imported by the set, no function of it run: `minilink.core.facades.analysis` (12 body statements).

### `minilink.core.geometry` — 106/166 function-body statements run by the set (190/257 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `paths.circuit_waypoints` | racecar_toward_mpc | length: 6.0; width: 4.0; radius: 1.0 | — |
| `paths.from_waypoints` | racecar_toward_mpc | waypoints: 'array(73, 2)' | kind: 'polyline'; closed: false |
| `shapes.Sphere.__init__` | racecar_toward_mpc | center: [0.0, 2.0], [-2.2, 2.3], [0.0, 1.8], [1.0, 2.0], [2.0, 2.2]; radius: 0.15, 0.3, 0.35 | — |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.core.geometry.paths` | 85/112 | 122/149 | racecar_toward_mpc |
| `minilink.core.geometry.shapes` | 21/54 | 68/108 | racecar_toward_mpc |

### `minilink.dynamics` — 0/0 function-body statements run by the set (4/4 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.dynamics` | 0/0 | 4/4 | (no functions) |

Never executed by the set (not even imported): `minilink.dynamics.abstraction` (0 statements), `minilink.dynamics.catalog` (0 statements).

### `minilink.dynamics.abstraction` — 121/434 function-body statements run by the set (223/553 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `mechanical.MechanicalSystem.f` | drone_ppo, gymnasium_interface | x: 'array[-5.0, -2.0, 0.1, 0.0, 0.0, 0.1]', 'array[-5.0, -2.0, 0.100002, -2e-05, -1e-06, 0.099996]', 'array[-5.0, -2.0, 0.100041, -0.000397, -2e-05, 0.099916]', 'array[-5.0, -2.0, 0.100061, -0.000596, -3e-05, 0.099874]', 'array[-5.000001, -2.0, 0.100162, -0.001591, -8e-05, 0.09..., 'array[2.971874, -0.83396]', 'array[1.145751, -0.892358]', 'array[1.101133, -1.079315]', 'array[0.860556, -0.460427]', 'array[0.837534, -0.702304]', 'array[0.802419, -0.94765]', 'array[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]'; u: 'array[4.905, 4.905]', 'array[4.92462, 4.88538]', 'array[-1.697269]', 'array[1.458815]', 'array[-3.569432]', 'array[-2.237121]', 'array[-2.525026]', 'array[-2.592753]', 'jax.Array(2,)', 'array[6.867, 2.943]'; t: 0.0, 2.029149922644894e-05, 0.00040582998452897887, 0.0006087449767934682, 0.0016233199381159155, 0.05, 0.1, 'jax.Array()', 7.953788344285679e-07, 1.590757668857136e-05; params: null, '{"mass": 1.0, "inertia": 0.1, "thruster_offset": 0.5, "g... | — |
| `state_space.ConstantMatrices.A` | cartpole_dynamic_controller, cartpole_lqr | — | — |
| `state_space.ConstantMatrices.B` | cartpole_dynamic_controller, cartpole_lqr | — | — |
| `state_space.ConstantMatrices.C` | cartpole_dynamic_controller | — | — |
| `state_space.ConstantMatrices.D` | cartpole_dynamic_controller | — | — |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.dynamics.abstraction.mechanical` | 49/77 | 66/94 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.dynamics.abstraction.state_space` | 72/189 | 138/255 | cartpole_dynamic_controller, cartpole_lqr, numpy_state_space, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, siso_transfer_function_analysis |

Imported by the set, no function of it run: `minilink.dynamics.abstraction.generalized_mechanical` (90 body statements).

Never executed by the set (not even imported): `minilink.dynamics.abstraction.manipulator` (95 statements).

### `minilink.dynamics.catalog` — 726/3769 function-body statements run by the set (1313/4633 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `aerial.drone.Drone2D.__init__` | drone_ppo, gymnasium_interface | — | — |
| `aerial.drone.Drone2D.get_dynamic_geometry` | drone_ppo, gymnasium_interface | x: 'array[-5.0, -2.0, 0.1, 0.0, 0.0, 0.1]', 'array[-5.000523, -2.000026, 0.103141, -0.032327, -0.0016..., 'array[-5.002112, -2.000108, 0.106065, -0.065598, -0.0033..., 'array[-5.004796, -2.000248, 0.108773, -0.099737, -0.0052..., 'array[-5.008603, -2.000448, 0.111265, -0.134665, -0.0071..., 'array[-5.013557, -2.000713, 0.113542, -0.170307, -0.0091..., 'array[-1.0, -2.0, 1.0, 0.0, 0.0, 0.0]', 'array[-1.003701, -2.00203, 0.991123, -0.246268, -0.13503..., 'array[-1.014808, -2.008014, 0.964857, -0.494992, -0.2616..., 'array[-1.033494, -2.017528, 0.923226, -0.752547, -0.3684..., 'array[-1.06, -2.029881, 0.869376, -1.01461, -0.450797, -..., 'array[-1.094347, -2.044312, 0.805972, -1.274237, -0.5068...; u: 'array[4.92462, 4.88538]', 'array[6.867, 2.943]', 'array[6.867, 3.419241]', 'array[6.867, 4.119484]', 'array[6.867, 4.7134]', 'array[6.867, 5.208202]'; t: 0.0, 0.0325, 0.065, 0.0975, 0.13, 0.1625, 0.03, 0.06, 0.09, 0.12, 0.15; params: null | — |
| `equations.integrators.DoubleIntegrator.__init__` | double_integrator_minimum_time, double_integrator_policy_evaluation | — | — |
| `mass_spring_damper.linear.SingleMass.A` | numpy_state_space | — | — |
| `mass_spring_damper.linear.SingleMass.B` | numpy_state_space | — | — |
| `mass_spring_damper.linear.SingleMass.C` | numpy_state_space | — | — |
| `mass_spring_damper.linear.SingleMass.D` | numpy_state_space | — | — |
| `mass_spring_damper.linear.SingleMass.__init__` | numpy_state_space | mass: 1.0; k: 4.0; b: 1.0 | — |
| `pendulum.cartpole.CartPole.__init__` | cartpole_static_controller, cartpole_dynamic_controller, cartpole_lqr | — | — |
| `pendulum.cartpole.NoisyCartPole.__init__` | cartpole_dynamic_controller | — | — |
| `pendulum.pendulum.InvertedPendulum.__init__` | pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl | — | — |
| `pendulum.pendulum.Pendulum.__init__` | pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, gymnasium_interface | — | — |
| `vehicles.racecar.UdeSRacecar.__init__` | racecar_toward_mpc | — | — |
| `vehicles.racecar.UdeSRacecarDyn.__init__` | racecar_toward_mpc | named_ports: true; wheel_angles: true | — |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.dynamics.catalog.aerial` | 0/0 | 4/4 | (no functions) |
| `minilink.dynamics.catalog.aerial.drone` | 59/112 | 95/153 | drone_ppo, gymnasium_interface |
| `minilink.dynamics.catalog.equations` | 0/0 | 3/3 | (no functions) |
| `minilink.dynamics.catalog.equations.integrators` | 19/53 | 39/80 | double_integrator_minimum_time, double_integrator_policy_evaluation |
| `minilink.dynamics.catalog.mass_spring_damper` | 0/0 | 2/2 | (no functions) |
| `minilink.dynamics.catalog.mass_spring_damper.linear` | 25/161 | 69/218 | numpy_state_space |
| `minilink.dynamics.catalog.pendulum` | 0/0 | 4/4 | (no functions) |
| `minilink.dynamics.catalog.pendulum.cartpole` | 111/190 | 148/238 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller |
| `minilink.dynamics.catalog.pendulum.pendulum` | 78/156 | 120/203 | grid_world_dynamic_programming, gymnasium_interface, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.dynamics.catalog.vehicles` | 0/0 | 10/10 | (no functions) |
| `minilink.dynamics.catalog.vehicles.drivetrain_bicycle` | 167/234 | 190/257 | racecar_toward_mpc |
| `minilink.dynamics.catalog.vehicles.dynamic_bicycle` | 141/449 | 202/517 | racecar_toward_mpc |
| `minilink.dynamics.catalog.vehicles.racecar` | 47/56 | 66/87 | racecar_toward_mpc |
| `minilink.dynamics.catalog.vehicles.steering` | 28/55 | 49/80 | racecar_toward_mpc |
| `minilink.dynamics.catalog.vehicles.terrain` | 6/76 | 29/99 | racecar_toward_mpc |
| `minilink.dynamics.catalog.vehicles.tires` | 45/100 | 76/131 | racecar_toward_mpc |

Imported by the set, no function of it run: `minilink.dynamics.catalog.aerial.plane` (322 body statements), `minilink.dynamics.catalog.aerial.rocket` (60 body statements), `minilink.dynamics.catalog.equations.oscillators` (36 body statements), `minilink.dynamics.catalog.pendulum.double_pendulum` (109 body statements), `minilink.dynamics.catalog.vehicles.car_presets_3d` (18 body statements), `minilink.dynamics.catalog.vehicles.mountain_car` (79 body statements), `minilink.dynamics.catalog.vehicles.propulsion` (90 body statements), `minilink.dynamics.catalog.vehicles.suspension` (48 body statements), `minilink.dynamics.catalog.vehicles.suspension_car` (423 body statements).

Never executed by the set (not even imported): `minilink.dynamics.catalog.astro` (2 statements), `minilink.dynamics.catalog.astro.three_body` (95 statements), `minilink.dynamics.catalog.manipulators` (3 statements), `minilink.dynamics.catalog.manipulators.arms` (523 statements), `minilink.dynamics.catalog.manipulators.ur5` (328 statements), `minilink.dynamics.catalog.marine` (2 statements), `minilink.dynamics.catalog.marine.boat` (159 statements).

### `minilink.estimation` — 62/106 function-body statements run by the set (100/148 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `design.kalman` | numpy_state_space | sys: SingleMass; Q_n: 'array[[0.1, 0.0], [0.0, 0.1]]'; R_n: 'array[[0.1]]' | method: 'auto' |
| `design.kalman_gain` | numpy_state_space | A: 'array[[0.0, 1.0], [-4.0, -1.0]]'; C: 'array[[1.0, 0.0]]'; Q_n: 'array[[0.1, 0.0], [0.0, 0.1]]'; R_n: 'array[[0.1]]' | — |
| `observer.StateObserver.__str__` | numpy_state_space | — | — |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.estimation` | 0/0 | 4/4 | (no functions) |
| `minilink.estimation.design` | 19/35 | 33/53 | numpy_state_space |
| `minilink.estimation.observer` | 43/71 | 63/91 | numpy_state_space |

### `minilink.experimental` — 0/1129 function-body statements run by the set (0/1326 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |

Never executed by the set (not even imported): `minilink.experimental` (0 statements), `minilink.experimental.c_export` (309 statements), `minilink.experimental.engines` (0 statements), `minilink.experimental.engines.ancf_tire_jax` (284 statements), `minilink.experimental.engines.contact_jax` (83 statements), `minilink.experimental.engines.world` (53 statements), `minilink.experimental.symbolic` (0 statements), `minilink.experimental.symbolic.mechanics` (0 statements), `minilink.experimental.symbolic.mechanics.derivation` (91 statements), `minilink.experimental.symbolic.mechanics.export` (143 statements), `minilink.experimental.symbolic.mechanics.model` (265 statements), `minilink.experimental.symbolic.mechanics.symbolic_system` (67 statements), `minilink.experimental.symbolic.mechanics.utils` (31 statements).

### `minilink.graphical` — 218/456 function-body statements run by the set (423/665 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.graphical` | 0/0 | 4/4 | (no functions) |
| `minilink.graphical.animation` | 4/4 | 6/6 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, drone_ppo, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.graphical.catalog` | 0/0 | 10/10 | (no functions) |
| `minilink.graphical.colormaps` | 3/3 | 4/4 | racecar_toward_mpc |
| `minilink.graphical.control` | 0/0 | 2/2 | (no functions) |
| `minilink.graphical.diagrams` | 0/0 | 4/4 | (no functions) |
| `minilink.graphical.figure` | 22/36 | 131/145 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.graphical.meshes` | 90/233 | 118/261 | racecar_toward_mpc |
| `minilink.graphical.phase_plane` | 0/0 | 2/2 | (no functions) |
| `minilink.graphical.port_map` | 99/164 | 140/205 | cartpole_lqr, double_integrator_policy_evaluation, drone_ppo, gymnasium_interface, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.graphical.signals` | 0/0 | 2/2 | (no functions) |

Never executed by the set (not even imported): `minilink.graphical.common` (0 statements), `minilink.graphical.figure_renderers` (0 statements), `minilink.graphical.live_plots` (20 statements).

### `minilink.graphical.animation` — 371/2018 function-body statements run by the set (760/2421 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `primitives.Arrow.__init__` | ode_simulation | base: [0.35, 0.0]; vector: [1.0, 0.0]; scale: 0.0; color: 'red' | style: '-' |
| `primitives.Box.__init__` | ode_simulation | length_x: 0.6; length_y: 0.6; length_z: 0.12; color: 'blue' | — |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.graphical.animation.animator` | 70/103 | 101/134 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, drone_ppo, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.graphical.animation.camera` | 28/33 | 34/39 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, drone_ppo, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.graphical.animation.drawables` | 40/69 | 62/91 | racecar_toward_mpc |
| `minilink.graphical.animation.primitives` | 181/271 | 236/326 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.graphical.animation.renderers.matplotlib_renderer` | 7/284 | 46/323 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, drone_ppo, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.graphical.animation.renderers.meshcat_renderer` | 7/590 | 92/675 | racecar_toward_mpc |
| `minilink.graphical.animation.renderers.renderer` | 2/26 | 23/47 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, drone_ppo, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.graphical.animation.renderers.timing` | 10/11 | 22/23 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, drone_ppo, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.graphical.animation.visualization` | 26/27 | 34/35 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, drone_ppo, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |

Imported by the set, no function of it run: `minilink.graphical.animation.renderers.matplotlib_frames` (152 body statements), `minilink.graphical.animation.renderers.plotly_renderer` (215 body statements), `minilink.graphical.animation.renderers.pygame_renderer` (190 body statements).

Never executed by the set (not even imported): `minilink.graphical.animation.grid_animations` (21 statements), `minilink.graphical.animation.line_animations` (40 statements), `minilink.graphical.animation.renderers` (0 statements).

### `minilink.graphical.catalog` — 359/820 function-body statements run by the set (464/954 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `shapes.spring_between` | ode_simulation | p0: [-2.0, 0.0]; p1: [-0.3, 0.0] | color: 'black' |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.graphical.catalog.racecar_skin` | 289/363 | 367/441 | racecar_toward_mpc |
| `minilink.graphical.catalog.shapes` | 52/110 | 66/124 | ode_simulation, racecar_toward_mpc |
| `minilink.graphical.catalog.skins` | 18/134 | 31/147 | racecar_toward_mpc |

Never executed by the set (not even imported): `minilink.graphical.catalog.boat_skin` (79 statements), `minilink.graphical.catalog.car_skins_3d` (163 statements).

### `minilink.graphical.common` — 49/198 function-body statements run by the set (156/305 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `plot_result.PlotResult.show` | racecar_toward_mpc, siso_transfer_function_analysis, pendulum_cost_to_go_approximation | — | — |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.graphical.common.animation_result` | 6/35 | 34/63 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, drone_ppo, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.graphical.common.environment` | 15/67 | 34/86 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.graphical.common.labels` | 10/11 | 12/13 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.graphical.common.matplotlib_style` | 5/18 | 19/32 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.graphical.common.plot_result` | 6/33 | 32/59 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, drone_ppo, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.graphical.common.plotly_style` | 0/0 | 8/8 | (no functions) |
| `minilink.graphical.common.show` | 7/34 | 17/44 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |

### `minilink.graphical.control` — 17/18 function-body statements run by the set (41/42 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.graphical.control.style` | 17/18 | 41/42 | numpy_state_space, siso_transfer_function_analysis |

### `minilink.graphical.diagrams` — 186/231 function-body statements run by the set (289/334 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.graphical.diagrams.dot` | 74/103 | 111/140 | cartpole_dynamic_controller, cartpole_static_controller, drone_ppo, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.graphical.diagrams.export` | 9/16 | 17/24 | cartpole_dynamic_controller, cartpole_static_controller, drone_ppo, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |
| `minilink.graphical.diagrams.topology` | 103/112 | 161/170 | cartpole_dynamic_controller, cartpole_static_controller, drone_ppo, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |

### `minilink.graphical.figure_renderers` — 131/290 function-body statements run by the set (163/359 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.graphical.figure_renderers.matplotlib` | 131/162 | 163/194 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, numpy_state_space, ode_simulation, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc, siso_transfer_function_analysis |

Never executed by the set (not even imported): `minilink.graphical.figure_renderers.plotly` (165 statements).

### `minilink.graphical.phase_plane` — 90/125 function-body statements run by the set (112/147 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.graphical.phase_plane.phase_plane` | 90/125 | 112/147 | cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |

### `minilink.graphical.signals` — 154/366 function-body statements run by the set (207/458 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.graphical.signals.signal_colors` | 19/20 | 37/38 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.graphical.signals.time_signals` | 135/225 | 170/260 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |

Never executed by the set (not even imported): `minilink.graphical.signals.matplotlib_backend` (37 statements), `minilink.graphical.signals.plotly_backend` (123 statements).

### `minilink.interfaces` — 83/128 function-body statements run by the set (115/160 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `gymnasium.ProblemEnv.reset` | gymnasium_interface | seed: 0 | — |
| `gymnasium.ProblemEnv.step` | gymnasium_interface | u: 'array[-2.237121105194092]', 'array[-2.5250260829925537]', 'array[-2.5927529335021973]', 'array[2.496756076812744]', 'array[3.3867599964141846]', 'array[-1.787405014038086]' | — |
| `gymnasium.Sys2Gym.__init__` | gymnasium_interface | sys: NormalizedDrone2D; cost: HoverCost; dt: 0.05; x0: Gaussian | solver: 'rk4' |
| `gymnasium.Sys2Gym.from_problem` | gymnasium_interface | problem: PlanningProblem; dt: 0.05 | — |
| `gymnasium.Sys2Gym.reset` | gymnasium_interface | seed: 0 | — |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.interfaces` | 0/0 | 4/4 | (no functions) |
| `minilink.interfaces.gymnasium` | 83/128 | 111/156 | gymnasium_interface |

### `minilink.learning` — 0/0 function-body statements run by the set (11/11 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.learning` | 0/0 | 4/4 | (no functions) |
| `minilink.learning.reinforcement_learning` | 0/0 | 7/7 | (no functions) |

### `minilink.learning.reinforcement_learning` — 346/793 function-body statements run by the set (630/1077 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `planner.ReinforcementLearningPlanner.__init__` | drone_ppo, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface | problem: PlanningProblem; dt: 0.05; normalize: false; n_rollouts: 1, 64; n_steps_per_update: 2048, 32; gamma: 0.99, 0.97; hidden: [64, 64]; method: 'ppo'; episode_length: 10.0 | activation: 'tanh'; solver: 'rk4'; reward: 'running' |
| `planner.ReinforcementLearningPlanner.plot_learning_curve` | pendulum_value_iteration_vs_lqr_vs_rl | — | renderer: 'matplotlib'; show: true |
| `planner.ReinforcementLearningPlanner.solve` | drone_ppo, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface | n_timesteps: 20000, 80000, 400000, 200000 | verbose: false |
| `planner.ReinforcementLearningRecord.__str__` | pendulum_value_iteration_vs_lqr_vs_rl | — | — |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.learning.reinforcement_learning.algorithms` | 0/0 | 6/6 | (no functions) |
| `minilink.learning.reinforcement_learning.algorithms.base` | 12/13 | 33/34 | drone_ppo, gymnasium_interface, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.learning.reinforcement_learning.algorithms.ppo` | 69/70 | 82/83 | drone_ppo, gymnasium_interface, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.learning.reinforcement_learning.collect` | 58/84 | 76/102 | drone_ppo, gymnasium_interface, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.learning.reinforcement_learning.critics` | 17/32 | 35/50 | drone_ppo, gymnasium_interface, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.learning.reinforcement_learning.planner` | 138/205 | 210/277 | drone_ppo, gymnasium_interface, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.learning.reinforcement_learning.policy` | 52/91 | 90/129 | drone_ppo, gymnasium_interface, pendulum_value_iteration_vs_lqr_vs_rl |

Imported by the set, no function of it run: `minilink.learning.reinforcement_learning.algorithms.actor_critic` (40 body statements), `minilink.learning.reinforcement_learning.algorithms.reinforce` (33 body statements), `minilink.learning.reinforcement_learning.algorithms.sac` (73 body statements), `minilink.learning.reinforcement_learning.tabular` (152 body statements).

### `minilink.optimization` — 106/301 function-body statements run by the set (229/434 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.optimization` | 0/0 | 4/4 | (no functions) |
| `minilink.optimization.mathematical_program` | 32/96 | 89/153 | cartpole_lqr, racecar_toward_mpc |
| `minilink.optimization.optimizer` | 74/205 | 136/277 | cartpole_lqr, racecar_toward_mpc |

Never executed by the set (not even imported): `minilink.optimization.evaluators` (0 statements), `minilink.optimization.optimizers` (0 statements).

### `minilink.optimization.evaluators` — 157/268 function-body statements run by the set (236/369 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.optimization.evaluators.compiler` | 6/9 | 11/14 | cartpole_lqr, racecar_toward_mpc |
| `minilink.optimization.evaluators.jax_evaluator` | 92/123 | 124/155 | cartpole_lqr, racecar_toward_mpc |
| `minilink.optimization.evaluators.program_evaluator` | 59/97 | 101/139 | cartpole_lqr, racecar_toward_mpc |

Never executed by the set (not even imported): `minilink.optimization.evaluators.numpy_evaluator` (61 statements).

### `minilink.optimization.optimizers` — 58/238 function-body statements run by the set (120/309 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.optimization.optimizers.first_order` | 36/178 | 76/218 | drone_ppo, gymnasium_interface, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.optimization.optimizers.optimizer_backend` | 9/13 | 21/25 | cartpole_lqr, racecar_toward_mpc |
| `minilink.optimization.optimizers.scipy_minimize` | 13/28 | 23/38 | cartpole_lqr, racecar_toward_mpc |

Never executed by the set (not even imported): `minilink.optimization.optimizers.ipopt` (28 statements).

### `minilink.planning` — 1077/2113 function-body statements run by the set (1681/2717 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `comparison.Comparison.__getitem__` | cartpole_lqr | — | name: 'infinite' |
| `comparison.Comparison.__str__` | pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_value_iteration_vs_lqr_vs_rl | — | — |
| `comparison.Comparison.plot_control_law` | pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_value_iteration_vs_lqr_vs_rl | x_axis: 1; y_axis: 3; bounds: '[[2.141592653589793, 4.141592653589793], [-3.0, 3.0]]' | renderer: 'matplotlib'; show: true |
| `comparison.Comparison.plot_cost_to_go` | pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_value_iteration_vs_lqr_vs_rl | jmax: 500.0, 2000.0; x_axis: 1; y_axis: 3; bounds: '[[2.141592653589793, 4.141592653589793], [-3.0, 3.0]]' | renderer: 'matplotlib'; show: true |
| `evaluation.Evaluation.__str__` | drone_ppo | — | — |
| `planner.Planner.animate` | racecar_toward_mpc | — | is_3d: false; renderer: 'matplotlib'; show: true |
| `planner.Planner.controller` | pendulum_value_iteration, grid_world_dynamic_programming, double_integrator_minimum_time | — | — |
| `planner.Planner.cost_to_go` | grid_world_dynamic_programming, double_integrator_minimum_time, double_integrator_policy_evaluation | x: 'array[0.0, 0.0]', 'array[-3.141593, 0.0]', 'array[1.2, 0.0]', 'array[0.5, 0.0]' | — |
| `planner.Planner.plot_control_law` | pendulum_value_iteration, grid_world_dynamic_programming, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_value_iteration_vs_lqr_vs_rl | trajectory: Trajectory | is_3d: false; renderer: 'matplotlib'; show: true |
| `planner.Planner.plot_trajectory` | racecar_toward_mpc, cartpole_lqr | — | renderer: 'matplotlib'; show: true |
| `problems.PlanningProblem.__init__` | racecar_toward_mpc, drone_ppo, pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl, gymnasium_interface | sys: UdeSRacecar, NormalizedDrone2D, Pendulum, CartPole, DoubleIntegrator, InvertedPendulum; x0: 'array[2.90085, 0.986992, 1.701249]', Gaussian, [0.5, 3.441592653589793, 0.0, 0.0], 'array[0.0, 0.0, 0.0, 0.0]', Uniform; cost: SumCost, HoverCost, CustomCostFunction, QuadraticCost, TimeCost, SwingUpCost; U: BoxInputSet; horizon: 1.0, 1.8, 'inf', 10.0, 4.0; X: BoxSet; Xf: SingletonSet; penalize_failure: true; failure_cost: 200.0 | criterion: 'expectation' |
| `problems.PlanningProblem.compare` | pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_value_iteration_vs_lqr_vs_rl | dt: 0.05; episode_length: 10.0; n_trials: 100; key: 1; backend: 'numpy' | solver: 'rk4' |
| `problems.PlanningProblem.evaluate` | drone_ppo | controller: NeuralPolicy; dt: 0.05; n_trials: 100; key: 1 | trajectories: false; solver: 'rk4'; backend: 'auto' |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.planning` | 0/0 | 4/4 | (no functions) |
| `minilink.planning.comparison` | 111/221 | 179/289 | cartpole_lqr, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.planning.environment` | 106/148 | 140/182 | drone_ppo, gymnasium_interface, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.planning.evaluation` | 79/144 | 133/198 | cartpole_lqr, drone_ppo, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.planning.evaluator` | 271/497 | 363/589 | cartpole_lqr, double_integrator_policy_evaluation, drone_ppo, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.planning.initial_guess` | 42/45 | 52/55 | cartpole_lqr, racecar_toward_mpc |
| `minilink.planning.planner` | 46/78 | 87/119 | cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.planning.plotting` | 69/108 | 93/132 | cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, grid_world_dynamic_programming, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.planning.policies` | 14/15 | 18/19 | double_integrator_policy_evaluation |
| `minilink.planning.problems` | 244/455 | 356/567 | cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.planning.results` | 18/49 | 62/93 | cartpole_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.planning.spatial` | 0/0 | 6/6 | (no functions) |
| `minilink.planning.step_model` | 72/191 | 120/239 | double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |
| `minilink.planning.step_problems` | 5/162 | 68/225 | double_integrator_minimum_time, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl, racecar_toward_mpc |

Never executed by the set (not even imported): `minilink.planning.dynamic_programming` (0 statements), `minilink.planning.search` (0 statements), `minilink.planning.trajectory_optimization` (0 statements).

### `minilink.planning.dynamic_programming` — 537/1096 function-body statements run by the set (758/1380 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `discretizer.StateSpaceGrid.__init__` | double_integrator_policy_evaluation, pendulum_cost_to_go_approximation | problem: PlanningProblem; x_grid: [201, 201], [20, 20]; u_grid: [3], [21]; dt: 0.05; precompute: false | solver: 'euler'; precompute_backend: 'numpy'; verbose: false |
| `discretizer.StateSpaceGrid.grid_from_array` | pendulum_cost_to_go_approximation | values: 'array(40401,)' | — |
| `discretizer.StateSpaceGrid.interpolate` | double_integrator_minimum_time | values: 'array(40401,)'; queries: 'array(121203, 2)' | method: 'linear' |
| `discretizer.StateSpaceGrid.plot_cost_to_go` | double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation | values: 'array(40401,)'; vmax: 0.05, 5.0; title: '\|Bellman residual\| of $J^*$', 'Time lost by the PD policy, $J^\\pi - J^*$', 'Gaussian approx', 'J vs. J_hat', 'Quadratic approx', 'J_riccati', 'J_riccati vs. J_hat'; vmin: 0.0; is_3d: true; show: false | cmap: 'YlOrRd'; renderer: 'matplotlib' |
| `discretizer.StateSpaceGrid.slice_2d` | pendulum_cost_to_go_approximation | grid_nd: 'array(201, 201)'; x_axis: 0; y_axis: 1 | — |
| `dp.DynamicProgrammingPlanner.__init__` | pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl | problem: PlanningProblem; x_grid: [201, 201], [101, 101]; u_grid: [21], [3]; dt: 0.05; tol: 0.1, 0.001; max_iterations: 2000, 1000; out_of_bound_cost: 500.0, 10.0, 20.0, 2000.0; gamma: 1.0; grid: StateSpaceGrid | solver: 'euler'; method: 'table'; backend: 'numpy'; interpolation: 'linear'; clean_infeasible: true |
| `dp.DynamicProgrammingPlanner.clean_infeasible_set` | pendulum_cost_to_go_approximation | — | — |
| `dp.DynamicProgrammingPlanner.evaluate_policy` | double_integrator_policy_evaluation | controller: PositioningPolicy | — |
| `dp.DynamicProgrammingPlanner.plot_cost_to_go` | pendulum_value_iteration, grid_world_dynamic_programming, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl | jmax: 500.0, 10.0, 20.0, 300, 2000.0; is_3d: true; title: 'J after 25 sweeps (horizon 1.25 s)', 'J after 250 sweeps (horizon 12.50 s)', 'Time-to-go of the PD policy', 'Optimal time-to-go $J^*$'; field: GridField | renderer: 'matplotlib'; show: true |
| `dp.DynamicProgrammingPlanner.solve` | pendulum_value_iteration, grid_world_dynamic_programming, pendulum_value_iteration_vs_lqr, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl | verbose: true; record_history: true | — |
| `dp.DynamicProgrammingPlanner.solve_steps` | double_integrator_minimum_time | n_steps: 25, 250; verbose: true | record_history: false |
| `lqr.LQRPlanner.__init__` | pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl | problem: PlanningProblem | method: 'auto' |
| `lqr.LQRPlanner.solve` | pendulum_value_iteration_vs_lqr, cartpole_lqr, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr_vs_rl | — | verbose: false |
| `lqr.RiccatiRecord.__str__` | pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl | — | — |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.planning.dynamic_programming.discretizer` | 126/250 | 185/318 | double_integrator_minimum_time, double_integrator_policy_evaluation, grid_world_dynamic_programming, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.planning.dynamic_programming.dp` | 206/302 | 276/372 | double_integrator_minimum_time, double_integrator_policy_evaluation, grid_world_dynamic_programming, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.planning.dynamic_programming.lookup_policy` | 39/51 | 51/63 | double_integrator_minimum_time, double_integrator_policy_evaluation, grid_world_dynamic_programming, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.planning.dynamic_programming.lqr` | 66/83 | 107/137 | cartpole_lqr, pendulum_cost_to_go_approximation, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.planning.dynamic_programming.plotting` | 33/75 | 58/100 | double_integrator_minimum_time, double_integrator_policy_evaluation, grid_world_dynamic_programming, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.planning.dynamic_programming.progress` | 67/68 | 81/82 | double_integrator_minimum_time, double_integrator_policy_evaluation, grid_world_dynamic_programming, pendulum_cost_to_go_approximation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |

Never executed by the set (not even imported): `minilink.planning.dynamic_programming.approximation` (95 statements), `minilink.planning.dynamic_programming.dp_jax` (213 statements).

### `minilink.planning.search` — 0/760 function-body statements run by the set (0/964 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |

Never executed by the set (not even imported): `minilink.planning.search.dubins` (62 statements), `minilink.planning.search.edge` (11 statements), `minilink.planning.search.extenders` (91 statements), `minilink.planning.search.live_plot` (42 statements), `minilink.planning.search.metric` (14 statements), `minilink.planning.search.plotting` (145 statements), `minilink.planning.search.rrt` (226 statements), `minilink.planning.search.rrt_star` (195 statements), `minilink.planning.search.steering` (89 statements), `minilink.planning.search.tree` (89 statements).

### `minilink.planning.spatial` — 235/395 function-body statements run by the set (400/560 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `collision.mount` | racecar_toward_mpc | geometry: Sphere; on: UdeSRacecar | frame: 'body' |
| `collision.point_probe` | racecar_toward_mpc | — | — |
| `plotting.plot_cost_field` | racecar_toward_mpc | costs: '["<minilink.core.fields.FieldCost>", "<minilink.core.fie...; bounds: '[[-4.5, 4.5], [-3.5, 3.5]]'; grid_shape: [120, 120]; state_dim: 3; u: 'array[0.0, 0.0]'; log_scale: true; title: '$g_{\\mathrm{lane}} + g_{\\mathrm{obs}}$'; show: false | cmap: 'turbo'; is_3d: false; renderer: 'matplotlib' |
| `scene.Scene.__init__` | racecar_toward_mpc | obstacles: '["<minilink.core.geometry.shapes.Sphere>", "<minilink.co... | — |
| `scene.Scene.clearance_field` | racecar_toward_mpc | body: BoundCollisionBody | — |
| `scene.Scene.plot` | racecar_toward_mpc | show_density: false; show: false; bounds: '[[-4.5, 4.5], [-3.5, 3.5]]'; title: ''; ax: Axes | show_obstacles: true; show_clearance_contour: false; renderer: 'matplotlib' |
| `track.ReferenceTrack.__init__` | racecar_toward_mpc | path: PolylinePath; half_width: 0.6 | — |
| `track.ReferenceTrack.corridor_field` | racecar_toward_mpc | body: BoundCollisionBody | — |
| `track.ReferenceTrack.distance_field` | racecar_toward_mpc | body: BoundCollisionBody | — |
| `track.ReferenceTrack.plot` | racecar_toward_mpc | ax: Axes; bounds: '[[-4.5, 4.5], [-3.5, 3.5]]'; title: '' | show_waypoints: true; renderer: 'matplotlib'; show: true |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.planning.spatial.collision` | 23/45 | 54/76 | racecar_toward_mpc |
| `minilink.planning.spatial.grid` | 9/13 | 13/17 | racecar_toward_mpc |
| `minilink.planning.spatial.overlays` | 18/19 | 30/31 | racecar_toward_mpc |
| `minilink.planning.spatial.plotting` | 104/180 | 143/219 | racecar_toward_mpc |
| `minilink.planning.spatial.scene` | 19/34 | 37/52 | racecar_toward_mpc |
| `minilink.planning.spatial.state_fields` | 49/65 | 77/93 | racecar_toward_mpc |
| `minilink.planning.spatial.track` | 13/21 | 30/38 | racecar_toward_mpc |

Imported by the set, no function of it run: `minilink.planning.spatial.workspace_fields` (18 body statements).

### `minilink.planning.trajectory_optimization` — 806/1386 function-body statements run by the set (1117/1749 with import-time lines)

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `mpc.predictive.ModelPredictiveController.__init__` | racecar_toward_mpc | planner: TrajectoryOptimizationPlanner, MPPIPlanner; delay: false; warm_start: true | verbose: false |
| `mpc.viz.mpc_animation_overlays` | racecar_toward_mpc | rollout: Trajectory; mpc: ModelPredictiveController; loop: SampledDiagramSystem; scene: Scene; track: ReferenceTrack; samples: 32; traj: Trajectory; trail: false | scene_color: 'tab:red' |
| `mpc.viz.plant_run` | racecar_toward_mpc | rollout: Trajectory; loop: SampledDiagramSystem | — |
| `path_integral.MPPIPlanner.__init__` | racecar_toward_mpc | problem: PlanningProblem; dt: 0.1; n_rollouts: 1024; temperature: 0.05; noise: 'array[0.25, 0.09]'; control_cost: 1.0 | solver: 'rk4' |
| `planner.TrajectoryOptimizationPlanner.__init__` | racecar_toward_mpc, cartpole_lqr | problem: PlanningProblem; transcription: 'direct_collocation'; n_steps: 10, 20, 40; method: 'slsqp'; backend: 'jax'; options: '{"maxiter": 100, "ftol": 0.001}', '{"maxiter": 40, "ftol": 0.05}' | use_hessian: false |
| `planner.TrajectoryOptimizationPlanner.solve` | racecar_toward_mpc, cartpole_lqr | verbose: true | live_plot: false; record_history: false |

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.planning.trajectory_optimization.compiled` | 80/142 | 120/182 | racecar_toward_mpc |
| `minilink.planning.trajectory_optimization.direct_collocation` | 112/195 | 147/230 | cartpole_lqr, racecar_toward_mpc |
| `minilink.planning.trajectory_optimization.mpc` | 0/0 | 3/3 | (no functions) |
| `minilink.planning.trajectory_optimization.mpc.predictive` | 122/149 | 159/186 | racecar_toward_mpc |
| `minilink.planning.trajectory_optimization.mpc.viz` | 106/141 | 140/175 | racecar_toward_mpc |
| `minilink.planning.trajectory_optimization.path_integral` | 193/238 | 252/297 | racecar_toward_mpc |
| `minilink.planning.trajectory_optimization.planner` | 141/200 | 207/266 | cartpole_lqr, racecar_toward_mpc |
| `minilink.planning.trajectory_optimization.transcription` | 52/67 | 89/104 | cartpole_lqr, racecar_toward_mpc |

Never executed by the set (not even imported): `minilink.planning.trajectory_optimization.live_plot` (34 statements), `minilink.planning.trajectory_optimization.multiple_shooting` (57 statements), `minilink.planning.trajectory_optimization.shooting` (215 statements).

### `minilink.simulation` — 173/402 function-body statements run by the set (245/497 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.simulation` | 0/0 | 4/4 | (no functions) |
| `minilink.simulation.input_coercion` | 19/66 | 27/74 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.simulation.simulator` | 105/132 | 144/171 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.simulation.solver_warnings` | 17/38 | 23/44 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.simulation.time_grid` | 32/52 | 41/61 | cartpole_dynamic_controller, cartpole_lqr, cartpole_static_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |

Imported by the set, no function of it run: `minilink.simulation.sim_reporting` (66 body statements).

Never executed by the set (not even imported): `minilink.simulation.discrete` (0 statements), `minilink.simulation.realtime` (5 statements), `minilink.simulation.solvers` (0 statements), `minilink.simulation.static_simulator` (66 statements).

### `minilink.simulation.discrete` — 0/35 function-body statements run by the set (0/44 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |

Never executed by the set (not even imported): `minilink.simulation.discrete.clock_runner` (44 statements).

### `minilink.simulation.realtime` — 0/500 function-body statements run by the set (0/594 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |

Never executed by the set (not even imported): `minilink.simulation.realtime.io` (26 statements), `minilink.simulation.realtime.live_plot` (120 statements), `minilink.simulation.realtime.pygame_input` (202 statements), `minilink.simulation.realtime.simulator` (246 statements).

### `minilink.simulation.solvers` — 69/159 function-body statements run by the set (109/199 with import-time lines)

| Module | Function-body lines run / statements | All lines run / statements | Notebooks that run its functions |
| --- | --- | --- | --- |
| `minilink.simulation.solvers.euler_fixed` | 10/20 | 17/27 | double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |
| `minilink.simulation.solvers.rk4_fixed` | 10/36 | 19/45 | cartpole_dynamic_controller |
| `minilink.simulation.solvers.scipy_ivp` | 33/65 | 44/76 | cartpole_lqr, cartpole_static_controller, drone_ppo, grid_world_dynamic_programming, gymnasium_interface, ode_simulation, pendulum_value_iteration |
| `minilink.simulation.solvers.solver` | 16/38 | 29/51 | cartpole_dynamic_controller, double_integrator_minimum_time, double_integrator_policy_evaluation, pendulum_value_iteration_vs_lqr, pendulum_value_iteration_vs_lqr_vs_rl |

## Per notebook

### `control/numpy_state_space.ipynb` (GRO501)

Ran to the end: **yes**. Wall time 1.8 s plain, 2.12 s traced; 32 code cells.

Imports: minilink.SingleMass, minilink.controllability, minilink.kalman, minilink.kalman_gain, minilink.lqr_gain, minilink.observability, minilink.place, minilink.place_gain, minilink.plot_pzmap, minilink.pzmap, minilink.transfer_function.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 202 | `minilink.dynamics.catalog.mass_spring_damper.linear.SingleMass.__init__` | SingleMass | 1 | mass=1.0, k=4.0, b=1.0 | `SingleMass(mass=1.0, k=4.0, b=1.0)` |
| 204 | `minilink.dynamics.catalog.mass_spring_damper.linear.SingleMass.A` | SingleMass | 1 | — | `plant.A()` |
| 204 | `minilink.dynamics.catalog.mass_spring_damper.linear.SingleMass.B` | SingleMass | 1 | — | `plant.B()` |
| 204 | `minilink.dynamics.catalog.mass_spring_damper.linear.SingleMass.C` | SingleMass | 1 | — | `plant.C()` |
| 204 | `minilink.dynamics.catalog.mass_spring_damper.linear.SingleMass.D` | SingleMass | 1 | — | `plant.D()` |
| 210 | `minilink.analysis.frequency.pzmap` |  | 1 | sys=SingleMass | `pzmap(plant)` |
| 215 | `minilink.analysis.structural.controllability` |  | 1 | sys=SingleMass | `controllability(plant)` |
| 219 | `minilink.analysis.structural.observability` |  | 1 | sys=SingleMass | `observability(plant)` |
| 223 | `minilink.analysis.frequency.transfer_function` |  | 1 | sys=SingleMass | `transfer_function(plant)` |
| 226 | `minilink.analysis.frequency.plot_pzmap` |  | 1 | sys=SingleMass | `plot_pzmap(plant)` |
| 230 | `minilink.control.design.place_gain` |  | 1 | A=array[[0.0, 1.0], [-4.0, -1.0]], B=array[[0.0], [1.0]], poles=array[-3.0, -3.5] | `place_gain(A, B, poles_desires)` |
| 238 | `minilink.control.design.place` |  | 1 | sys=SingleMass, poles=array[-3.0, -3.5] | `place(plant, poles_desires)` |
| 239 | `minilink.core.params.own_params.<locals>.get` | StateFeedback | 1 | (implicit) | |
| 244 | `minilink.control.design.lqr_gain` |  | 1 | A=array[[0.0, 1.0], [-4.0, -1.0]], B=array[[0.0], [1.0]], Q=array[[1.0, 0.0], [0.0, 1.0]], R=array[[0.1]] | `lqr_gain(A, B, Q, R)` |
| 254 | `minilink.estimation.design.kalman_gain` |  | 1 | A=array[[0.0, 1.0], [-4.0, -1.0]], C=array[[1.0, 0.0]], Q_n=array[[0.1, 0.0], [0.0, 0.1]], R_n=array[[0.1]] | `kalman_gain(A, C, Qn, Rn)` |
| 258 | `minilink.estimation.design.kalman` |  | 1 | sys=SingleMass, Q_n=array[[0.1, 0.0], [0.0, 0.1]], R_n=array[[0.1]] | `kalman(plant, Qn, Rn)` |
| 259 | `minilink.estimation.observer.StateObserver.__str__` | StateObserver | 1 | (operator) | |

Systems built: block: TransferFunction (library) ×1; controller or observer: StateFeedback (library) ×1, StateObserver (library) ×1; other system: LinearizedSystem (library) ×4; catalog plant: SingleMass ×1.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: DelegatedParams ×5, ParamTree ×40, InputPort ×14, OutputPort ×14, VectorSignal ×8; `core.compile`: CompiledMethod ×19, DynamicEvaluator ×32.

<details><summary>Modules whose functions ran: 31 (1123 function-body lines); imported only: 42</summary>

Function-body lines executed / function-body statements: `analysis.derivatives` 23/32, `analysis.frequency` 32/139, `analysis.linear` 53/244, `analysis.linearization` 178/268, `analysis.riccati` 7/35, `analysis.structural` 38/39, `blocks.transfer_function` 13/55, `control.design` 41/126, `control.state` 9/119, `core.backends` 34/61, `core.compile.compiler` 56/175, `core.compile.evaluators.base` 23/199, `core.compile.evaluators.compiled` 22/56, `core.compile.evaluators.dynamic` 23/27, `core.compile.evaluators.jacobian` 73/200, `core.exports` 13/15, `core.inspect` 23/139, `core.params` 85/382, `core.roles` 3/77, `core.signals` 45/79, `core.system` 57/165, `core.trajectory` 1/140, `dynamics.abstraction.state_space` 72/189, `dynamics.catalog.mass_spring_damper.linear` 25/161, `estimation.design` 19/35, `estimation.observer` 43/71, `graphical.common.environment` 13/67, `graphical.common.show` 7/34, `graphical.control.style` 10/18, `graphical.figure` 19/36, `graphical.figure_renderers.matplotlib` 63/162.

Imported only (no function ran): `minilink`, `analysis`, `blocks`, `catalog`, `control`, `core`, `core.assembly`, `core.compile.evaluators.diagram`, `core.compile.evaluators.discrete`, `core.compile.evaluators.static`, `core.compile.evaluators.stepping`, `core.compile.plan`, `core.costs`, `core.diagram`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.distributions`, `core.facades.analysis`, `core.facades.animation`, `core.facades.plotting`, `core.facades.simulation`, `core.fields`, `core.kinematics`, `core.options`, `core.sets`, `core.shaping`, `core.topology`, `core.wiring`, `dynamics`, `dynamics.catalog.mass_spring_damper`, `estimation`, `graphical`, `graphical.animation`, `graphical.animation.primitives`, `graphical.catalog`, `graphical.catalog.shapes`, `graphical.common.animation_result`, `graphical.common.matplotlib_style`, `graphical.common.plot_result`, `graphical.control`.

</details>

### `control/cartpole_static_controller.ipynb` (GRO501)

Ran to the end: **yes**. Wall time 0.83 s plain, 1.14 s traced; 10 code cells.

Imports: minilink.CartPole, minilink.System.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 17 | `minilink.dynamics.catalog.pendulum.cartpole.CartPole.__init__` | CartPole | 1 | — | `CartPole()` |
| 19 | `minilink.core.facades.plotting.DynamicPlotting.plot_phase_plane` | CartPole | 1 | x_axis=0, y_axis=2 | `sys.plot_phase_plane(x_axis=0, y_axis=2)` |
| 20 | `minilink.core.facades.plotting.DynamicPlotting.plot_phase_plane` | CartPole | 1 | x_axis=1, y_axis=3 | `sys.plot_phase_plane(x_axis=1, y_axis=3)` |
| 26 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | CartPole | 1 | tf=8 | `sys.compute_trajectory( tf = 8 )` |
| 29 | `minilink.core.facades.animation.SystemAnimation.animate` | CartPole | 1 | — | `sys.animate()` |
| 37 | `minilink.core.system.System.__init__` | CustomController | 1 | — | `super().__init__()` |
| 42 | `minilink.core.system.System.add_input_port` | CustomController | 1 | id='y', dim=4 | `self.add_input_port("y", dim=4)` |
| 43 | `minilink.core.system.System.add_input_port` | CustomController | 1 | id='r', dim=1, nominal_value=0.0 | `self.add_input_port("r", dim=1, nominal_value=0.0)` |
| 44 | `minilink.core.system.System.add_output_port` | CustomController | 1 | id='u', dim=1, function=ctl(), dependencies=["y"] | `self.add_output_port("u", dim=1, function=self.ctl, dependencies=("...` |
| 57 | `minilink.core.system.System.ports` | CustomController | 20844 | u=array(5,) (varies) | `self.ports(u, "y")` |
| 69 | `minilink.core.system.System.__matmul__` | CustomController | 1 | (operator) | |
| 71 | `minilink.core.facades.plotting.SystemPlotting.plot_diagram` | DiagramSystem | 1 | — | `cl_sys.plot_diagram()` |
| 76 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 1 | tf=10.0 | `cl_sys.compute_trajectory( tf = 10.0 )` |
| 78 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | — | `cl_sys.plot_trajectory()` |
| 81 | `minilink.core.facades.animation.SystemAnimation.animate` | DiagramSystem | 1 | — | `cl_sys.animate()` |

Systems built: script subclass: CustomController ← System ×0; other system: DiagramSystem (library) ×1; catalog plant: CartPole ×1.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: DelegatedParams ×3, ParamTree ×5, InputPort ×4, OutputPort ×3, VectorSignal ×6, DiagramOutputPort ×1; `core.compile`: CompiledMethod ×19, DiagramEvaluator ×1, DynamicEvaluator ×1; `graphical.animation`: Animator ×2, Arrow ×545, Box ×3, Circle ×12, CustomLine ×3, Rod ×3, MatplotlibRenderer ×2; `graphical.common`: Clip ×2, NoAxes ×1; `simulation`: Simulator ×2; `simulation.solvers`: SciPySolverBackend ×2.

Attributes set on minilink objects (static): `self.K`, `self.name`, `sys.x0[0]`, `sys.x0[1]`, `sys.x0`.

<details><summary>Modules whose functions ran: 52 (1790 function-body lines); imported only: 40</summary>

Function-body lines executed / function-body statements: `core.assembly` 40/219, `core.backends` 10/61, `core.closed_loop` 67/226, `core.compile.compiler` 84/175, `core.compile.evaluators.base` 28/199, `core.compile.evaluators.compiled` 22/56, `core.compile.evaluators.diagram` 52/149, `core.compile.evaluators.dynamic` 9/27, `core.compile.evaluators.jacobian` 10/200, `core.compile.plan` 59/148, `core.diagram` 32/78, `core.exports` 11/15, `core.facades.animation` 5/20, `core.facades.plotting` 13/54, `core.facades.simulation` 16/206, `core.kinematics` 17/70, `core.params` 84/382, `core.roles` 16/77, `core.signals` 45/79, `core.system` 69/165, `core.topology` 32/55, `core.trajectory` 38/140, `core.wiring` 168/269, `dynamics.abstraction.mechanical` 44/77, `dynamics.catalog.pendulum.cartpole` 94/190, `graphical.animation` 4/4, `graphical.animation.animator` 45/103, `graphical.animation.camera` 8/33, `graphical.animation.primitives` 70/271, `graphical.animation.renderers.matplotlib_renderer` 7/284, `graphical.animation.renderers.renderer` 2/26, `graphical.animation.renderers.timing` 10/11, `graphical.animation.visualization` 26/27, `graphical.common.animation_result` 6/35, `graphical.common.environment` 15/67, `graphical.common.labels` 10/11, `graphical.common.matplotlib_style` 5/18, `graphical.common.plot_result` 1/33, `graphical.common.show` 7/34, `graphical.diagrams.dot` 60/103, `graphical.diagrams.export` 9/16, `graphical.diagrams.topology` 45/112, `graphical.figure` 19/36, `graphical.figure_renderers.matplotlib` 68/162, `graphical.phase_plane.phase_plane` 70/125, `graphical.signals.signal_colors` 17/20, `graphical.signals.time_signals` 86/225, `simulation.input_coercion` 5/66, `simulation.simulator` 85/132, `simulation.solver_warnings` 9/38, `simulation.solvers.scipy_ivp` 23/65, `simulation.time_grid` 13/52.

Imported only (no function ran): `minilink`, `blocks`, `blocks.routing`, `catalog`, `core`, `core.compile.evaluators.discrete`, `core.compile.evaluators.static`, `core.compile.evaluators.stepping`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.distributions`, `core.facades.analysis`, `core.inspect`, `core.options`, `core.reporting`, `core.sets`, `dynamics`, `dynamics.catalog.pendulum`, `dynamics.catalog.pendulum.double_pendulum`, `dynamics.catalog.pendulum.pendulum`, `graphical`, `graphical.animation.drawables`, `graphical.animation.renderers.matplotlib_frames`, `graphical.animation.renderers.meshcat_renderer`, `graphical.animation.renderers.plotly_renderer`, `graphical.animation.renderers.pygame_renderer`, `graphical.catalog`, `graphical.catalog.shapes`, `graphical.common.plotly_style`, `graphical.diagrams`, `graphical.meshes`, `graphical.phase_plane`, `graphical.signals`, `simulation`, `simulation.sim_reporting`, `simulation.solvers.euler_fixed`, `simulation.solvers.rk4_fixed`, `simulation.solvers.solver`.

</details>

### `control/cartpole_dynamic_controller.ipynb` (GRO501)

Ran to the end: **yes**. Wall time 4.13 s plain, 3.86 s traced; 11 code cells.

Imports: minilink.CartPole, minilink.DiagramSystem, minilink.DynamicSystem, minilink.NoisyCartPole, minilink.WhiteNoise, minilink.linearize.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 18 | `minilink.dynamics.catalog.pendulum.cartpole.CartPole.__init__` | CartPole | 1 | — | `CartPole()` |
| 39 | `minilink.core.system.DynamicSystem.__init__` | LQG_Controller | 1 | state_dim=4 | `super().__init__(state_dim=4)` |
| 44 | `minilink.core.system.System.add_input_port` | LQG_Controller | 1 | id='y', dim=4 | `self.add_input_port("y", dim=4)` |
| 45 | `minilink.core.system.System.add_input_port` | LQG_Controller | 1 | id='r', dim=1, nominal_value=0.0 | `self.add_input_port("r", dim=1, nominal_value=0.0)` |
| 46 | `minilink.core.system.System.add_output_port` | LQG_Controller | 1 | id='u', dim=1, function=ctl(), dependencies=[] | `self.add_output_port("u", dim=1, function=self.ctl, dependencies=())` |
| 47 | `minilink.core.system.System.add_output_port` | LQG_Controller | 1 | id='z', dim=4, function=compute_state() | `self.add_output_port("z", dim=4, function=self.compute_state)` |
| 82 | `minilink.core.system.System.ports` | LQG_Controller | 4001 | u=array(5,) (varies) | `self.ports(u, "y")` |
| 103 | `minilink.dynamics.catalog.pendulum.cartpole.CartPole.__init__` | CartPole | 1 | — | `CartPole()` |
| 107 | `minilink.analysis.linearization.linearize` |  | 1 | sys=CartPole, x_bar=array[0.0, 3.141593, 0.0, 0.0], u_bar=array[0.0], eps=0.01 | `linearize(sys, x_bar, np.zeros(1), eps=0.01)` |
| 109 | `minilink.dynamics.abstraction.state_space.ConstantMatrices.A` | LinearizedSystem | 1 | — | `ss.A()` |
| 110 | `minilink.dynamics.abstraction.state_space.ConstantMatrices.B` | LinearizedSystem | 1 | — | `ss.B()` |
| 111 | `minilink.dynamics.abstraction.state_space.ConstantMatrices.C` | LinearizedSystem | 1 | — | `ss.C()` |
| 112 | `minilink.dynamics.abstraction.state_space.ConstantMatrices.D` | LinearizedSystem | 1 | — | `ss.D()` |
| 118 | `minilink.dynamics.abstraction.state_space.ConstantMatrices.A` | LinearizedSystem | 1 | — | `ss.A()` |
| 118 | `minilink.dynamics.abstraction.state_space.ConstantMatrices.B` | LinearizedSystem | 1 | — | `ss.B()` |
| 118 | `minilink.dynamics.abstraction.state_space.ConstantMatrices.C` | LinearizedSystem | 1 | — | `ss.C()` |
| 118 | `minilink.dynamics.abstraction.state_space.ConstantMatrices.D` | LinearizedSystem | 1 | — | `ss.D()` |
| 122 | `minilink.dynamics.catalog.pendulum.cartpole.NoisyCartPole.__init__` | NoisyCartPole | 1 | — | `NoisyCartPole()` |
| 126 | `minilink.blocks.sources.WhiteNoise.__init__` | WhiteNoise | 1 | dim=1, psd=0.0001, seed=1 | `WhiteNoise(1, psd=1e-4, seed=1)` |
| 128 | `minilink.blocks.sources.WhiteNoise.__init__` | WhiteNoise | 1 | dim=4, psd=1e-05, seed=2 | `WhiteNoise(4, psd=1e-5, seed=2)` |
| 130 | `minilink.core.diagram.DiagramSystem.__init__` | DiagramSystem | 1 | — | `DiagramSystem()` |
| 131 | `minilink.core.diagram.DiagramSystem.add_subsystem` | DiagramSystem | 1 | sys=LQG_Controller, sys_id='controller' | `cl_sys.add_subsystem(ctl, "controller")` |
| 132 | `minilink.core.diagram.DiagramSystem.add_subsystem` | DiagramSystem | 1 | sys=NoisyCartPole, sys_id='plant' | `cl_sys.add_subsystem(sys2, "plant")` |
| 133 | `minilink.core.diagram.DiagramSystem.add_subsystem` | DiagramSystem | 1 | sys=WhiteNoise, sys_id='process_noise' | `cl_sys.add_subsystem(process_noise, "process_noise")` |
| 134 | `minilink.core.diagram.DiagramSystem.add_subsystem` | DiagramSystem | 1 | sys=WhiteNoise, sys_id='measurement_noise' | `cl_sys.add_subsystem(measurement_noise, "measurement_noise")` |
| 136 | `minilink.core.wiring.WiredDiagramMixin.connect` | DiagramSystem | 1 | source_sys_id='controller', source_port_id='u', target_sys_id='plant', target_port_id='u' | `cl_sys.connect("controller", "u", "plant", "u")` |
| 137 | `minilink.core.wiring.WiredDiagramMixin.connect` | DiagramSystem | 1 | source_sys_id='plant', source_port_id='y', target_sys_id='controller', target_port_id='y' | `cl_sys.connect("plant", "y", "controller", "y")` |
| 138 | `minilink.core.wiring.WiredDiagramMixin.connect` | DiagramSystem | 1 | source_sys_id='process_noise', source_port_id='y', target_sys_id='plant', target_port_id='d' | `cl_sys.connect("process_noise", "y", "plant", "d")` |
| 139 | `minilink.core.wiring.WiredDiagramMixin.connect` | DiagramSystem | 1 | source_sys_id='measurement_noise', source_port_id='y', target_sys_id='plant', target_port_id='n' | `cl_sys.connect("measurement_noise", "y", "plant", "n")` |
| 141 | `minilink.core.facades.plotting.SystemPlotting.plot_diagram` | DiagramSystem | 1 | — | `cl_sys.plot_diagram()` |
| 143 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 1 | tf=10.0, dt=0.01 | `cl_sys.compute_trajectory(tf=10.0, dt=0.01)` |
| 145 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | signals=["plant:x", "controller:u"] | `cl_sys.plot_trajectory(signals=("plant:x", "controller:u"))` |
| 147 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | signals=["plant:y"] | `cl_sys.plot_trajectory(signals=("plant:y",))` |
| 149 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | signals=["controller:z"] | `cl_sys.plot_trajectory(signals=("controller:z",))` |
| 152 | `minilink.core.facades.animation.SystemAnimation.animate` | DiagramSystem | 1 | — | `cl_sys.animate()` |

Systems built: script subclass: LQG_Controller ← DynamicSystem ×0; block: WhiteNoise ×2; other system: DiagramSystem ×1, LinearizedSystem (library) ×1; catalog plant: CartPole ×2, NoisyCartPole ×1.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: DelegatedParams ×3, ParamTree ×16, InputPort ×9, OutputPort ×12, VectorSignal ×13; `core.compile`: CompiledMethod ×19, DiagramEvaluator ×1, DynamicEvaluator ×5; `graphical.animation`: Animator ×1, Arrow ×335, Box ×1, Circle ×4, CustomLine ×1, Rod ×1, MatplotlibRenderer ×1; `graphical.common`: Clip ×1, NoAxes ×1; `simulation`: Simulator ×1; `simulation.solvers`: RK4SolverBackend ×1.

Attributes set on minilink objects (static): `self.A`, `self.B`, `self.C`, `self.D`, `self.K`, `self.L`, `self.name`, `sys.inputs['u'].lower[0]`, `sys.inputs['u'].upper[0]`, `sys.x0[0]`, `sys.x0[1]`, `sys2.x0[0]`, `sys2.x0[1]`.

<details><summary>Modules whose functions ran: 57 (2081 function-body lines); imported only: 39</summary>

Function-body lines executed / function-body statements: `analysis.derivatives` 23/32, `analysis.linearization` 124/268, `blocks.sources` 45/139, `core.backends` 34/61, `core.compile.compiler` 91/175, `core.compile.evaluators.base` 58/199, `core.compile.evaluators.compiled` 22/56, `core.compile.evaluators.diagram` 57/149, `core.compile.evaluators.dynamic` 23/27, `core.compile.evaluators.jacobian` 75/200, `core.compile.evaluators.stepping` 36/127, `core.compile.plan` 56/148, `core.diagram` 32/78, `core.distributions` 38/154, `core.exports` 11/15, `core.facades.animation` 5/20, `core.facades.plotting` 8/54, `core.facades.simulation` 14/206, `core.kinematics` 17/70, `core.options` 1/8, `core.params` 102/382, `core.roles` 1/77, `core.signals` 45/79, `core.system` 67/165, `core.topology` 31/55, `core.trajectory` 39/140, `core.wiring` 147/269, `dynamics.abstraction.mechanical` 44/77, `dynamics.abstraction.state_space` 43/189, `dynamics.catalog.pendulum.cartpole` 111/190, `graphical.animation` 4/4, `graphical.animation.animator` 51/103, `graphical.animation.camera` 27/33, `graphical.animation.primitives` 92/271, `graphical.animation.renderers.matplotlib_renderer` 7/284, `graphical.animation.renderers.renderer` 2/26, `graphical.animation.renderers.timing` 10/11, `graphical.animation.visualization` 26/27, `graphical.common.animation_result` 6/35, `graphical.common.environment` 15/67, `graphical.common.labels` 5/11, `graphical.common.matplotlib_style` 5/18, `graphical.common.plot_result` 1/33, `graphical.common.show` 7/34, `graphical.diagrams.dot` 52/103, `graphical.diagrams.export` 9/16, `graphical.diagrams.topology` 40/112, `graphical.figure` 19/36, `graphical.figure_renderers.matplotlib` 58/162, `graphical.signals.signal_colors` 15/20, `graphical.signals.time_signals` 72/225, `simulation.input_coercion` 5/66, `simulation.simulator` 85/132, `simulation.solver_warnings` 16/38, `simulation.solvers.rk4_fixed` 10/36, `simulation.solvers.solver` 16/38, `simulation.time_grid` 26/52.

Imported only (no function ran): `minilink`, `analysis`, `blocks`, `blocks.routing`, `catalog`, `core`, `core.assembly`, `core.compile.evaluators.discrete`, `core.compile.evaluators.static`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.facades.analysis`, `core.inspect`, `core.reporting`, `core.sets`, `dynamics`, `dynamics.catalog.pendulum`, `dynamics.catalog.pendulum.double_pendulum`, `dynamics.catalog.pendulum.pendulum`, `graphical`, `graphical.animation.drawables`, `graphical.animation.renderers.matplotlib_frames`, `graphical.animation.renderers.meshcat_renderer`, `graphical.animation.renderers.plotly_renderer`, `graphical.animation.renderers.pygame_renderer`, `graphical.catalog`, `graphical.catalog.shapes`, `graphical.common.plotly_style`, `graphical.control`, `graphical.control.style`, `graphical.diagrams`, `graphical.meshes`, `graphical.signals`, `simulation`, `simulation.sim_reporting`, `simulation.solvers.euler_fixed`, `simulation.solvers.scipy_ivp`.

</details>

### `optimal_control/racecar_toward_mpc.ipynb` (GRO501)

Ran to the end: **yes**. Wall time 122.6 s plain, 246.66 s traced; 36 code cells.

Imports: minilink.Demux, minilink.DiagramSystem, minilink.PID, minilink.PlanningProblem, minilink.QuadraticCost, minilink.TrajectoryOptimizationPlanner, minilink.UdeSRacecar, minilink.UdeSRacecarDyn, minilink.control.ModelPredictiveController, minilink.graphical.catalog.racecar_skin.racecar_skin_2d, minilink.graphical.catalog.racecar_skin.racecar_skin_3d, minilink.planning.MPPIPlanner, minilink.planning.ReferenceTrack, minilink.planning.Scene, minilink.planning.Sphere, minilink.planning.circuit_waypoints, minilink.planning.from_waypoints, minilink.planning.mount, minilink.planning.point_probe, minilink.planning.quadratic_excess, minilink.planning.quadratic_hinge, minilink.planning.spatial.plotting.plot_cost_field, minilink.planning.trajectory_optimization.mpc.mpc_animation_overlays, minilink.planning.trajectory_optimization.mpc.plant_run.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 43 | `minilink.core.geometry.paths.circuit_waypoints` |  | 1 | length=6.0, width=4.0, radius=1.0 | `circuit_waypoints(length=6.0, width=4.0, radius=1.0)` |
| 44 | `minilink.core.geometry.paths.from_waypoints` |  | 1 | waypoints=array(73, 2) | `from_waypoints(path)` |
| 44 | `minilink.planning.spatial.track.ReferenceTrack.__init__` | ReferenceTrack | 1 | path=PolylinePath, half_width=0.6 | `ReferenceTrack(from_waypoints(path), half_width=0.6)` |
| 45 | `minilink.planning.spatial.scene.Scene.__init__` | Scene | 1 | obstacles=["<minilink.core.geometry.shapes.Sphere>", "<minilink.cor... | `Scene(     obstacles=[         Sphere((0.0, 2.0), 0.15),         Sp...` |
| 47 | `minilink.core.geometry.shapes.Sphere.__init__` | Sphere | 1 | center=[0.0, 2.0], radius=0.15 | `Sphere((0.0, 2.0), 0.15)` |
| 48 | `minilink.core.geometry.shapes.Sphere.__init__` | Sphere | 1 | center=[-2.2, 2.3], radius=0.3 | `Sphere((-2.2, 2.3), 0.30)` |
| 52 | `minilink.planning.spatial.scene.Scene.plot` | Scene | 1 | show=false, show_density=false | `scene.plot(show=False, show_density=False)` |
| 53 | `minilink.planning.spatial.track.ReferenceTrack.plot` | ReferenceTrack | 1 | ax=Axes | `track.plot(ax=scene_plot.axes)` |
| 54 | `minilink.graphical.common.plot_result.PlotResult.show` | PlotResult | 1 | — | `scene_plot.show()` |
| 56 | `minilink.dynamics.catalog.vehicles.racecar.UdeSRacecar.__init__` | UdeSRacecar | 1 | — | `UdeSRacecar()` |
| 70 | `minilink.planning.spatial.collision.mount` |  | 1 | geometry=Sphere, on=UdeSRacecar | `mount(point_probe(), on=car)` |
| 70 | `minilink.planning.spatial.collision.point_probe` |  | 1 | — | `point_probe()` |
| 71 | `minilink.core.costs.QuadraticCost.from_system` | QuadraticCost | 1 | sys=UdeSRacecar, Q=array(3, 3), R=array[[2.0, 0.0], [0.0, 1.0]], u_bar=array[3.5, 0.0] | `QuadraticCost.from_system(     car, Q=np.zeros((3, 3)), R=np.diag([...` |
| 74 | `minilink.core.fields.Field.as_cost` | CorridorMarginField | 1 | weight=20.0, shaping=QuadraticHinge | `track.corridor_field(probe).as_cost(weight=20.0, shaping=quadratic_...` |
| 74 | `minilink.core.shaping.quadratic_hinge` |  | 1 | — | `quadratic_hinge()` |
| 74 | `minilink.planning.spatial.track.ReferenceTrack.corridor_field` | ReferenceTrack | 1 | body=BoundCollisionBody | `track.corridor_field(probe)` |
| 75 | `minilink.core.fields.Field.as_cost` | ClearanceField | 1 | weight=40.0, shaping=QuadraticHinge | `scene.clearance_field(probe).as_cost(     weight=40.0, shaping=quad...` |
| 75 | `minilink.planning.spatial.scene.Scene.clearance_field` | Scene | 1 | body=BoundCollisionBody | `scene.clearance_field(probe)` |
| 76 | `minilink.core.shaping.quadratic_hinge` |  | 1 | threshold=0.2 | `quadratic_hinge(threshold=0.2)` |
| 79 | `minilink.core.fields.Field.as_cost` | PathDistanceField | 1 | weight=1.0, shaping=QuadraticExcess | `track.distance_field(probe).as_cost(weight=1.0, shaping=quadratic_e...` |
| 79 | `minilink.core.shaping.quadratic_excess` |  | 1 | — | `quadratic_excess()` |
| 79 | `minilink.planning.spatial.track.ReferenceTrack.distance_field` | ReferenceTrack | 1 | body=BoundCollisionBody | `track.distance_field(probe)` |
| 81 | `minilink.core.costs.CostFunction.__add__` | QuadraticCost | 3 | (operator) | |
| 91 | `minilink.planning.spatial.plotting.plot_cost_field` |  | 1 | costs=["<minilink.core.fields.FieldCost>", "<minilink.core.fiel..., bounds=[[-4.5, 4.5], [-3.5, 3.5]], state_dim=3, grid_shape=[120, 120], u=array[0.0, 0.0], log_scale=true, title='$g_{\\mathrm{lane}} + g_{\\mathrm{obs}}$', show=false | `plot_cost_field(     [corridor, obstacle],     bounds=bounds,     s...` |
| 96 | `minilink.core.system.System.m` | UdeSRacecar | 1 | (implicit) | |
| 101 | `minilink.planning.spatial.scene.Scene.plot` | Scene | 1 | ax=Axes, bounds=[[-4.5, 4.5], [-3.5, 3.5]], show_density=false, title='' | `scene.plot(ax=field_plot.axes, bounds=bounds, show_density=False, t...` |
| 102 | `minilink.planning.spatial.track.ReferenceTrack.plot` | ReferenceTrack | 1 | ax=Axes, bounds=[[-4.5, 4.5], [-3.5, 3.5]], title='' | `track.plot(ax=field_plot.axes, bounds=bounds, title="")` |
| 103 | `minilink.graphical.common.plot_result.PlotResult.show` | PlotResult | 1 | — | `field_plot.show()` |
| 105 | `minilink.core.system.System.input_box` | UdeSRacecar | 1 | (implicit) | |
| 105 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=UdeSRacecar, x0=array[2.90085, 0.986992, 1.701249], cost=SumCost, horizon=1.0, U=BoxInputSet | `PlanningProblem(sys=car, x0=x0, cost=cost, horizon=MPC_HORIZON, U=c...` |
| 108 | `minilink.planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.__init__` | TrajectoryOptimizationPlanner | 1 | problem=PlanningProblem, n_steps=10, transcription='direct_collocation', backend='jax', method='slsqp', options={"maxiter": 100, "ftol": 0.001} | `TrajectoryOptimizationPlanner(     problem,     n_steps=N_STEPS,   ...` |
| 117 | `minilink.planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.solve` | TrajectoryOptimizationPlanner | 1 | verbose=true | `planner.solve(verbose=True)` |
| 120 | `minilink.planning.planner.Planner.plot_trajectory` | TrajectoryOptimizationPlanner | 1 | — | `planner.plot_trajectory()` |
| 122 | `minilink.planning.planner.Planner.animate` | TrajectoryOptimizationPlanner | 1 | — | `planner.animate()` |
| 124 | `minilink.planning.trajectory_optimization.mpc.predictive.ModelPredictiveController.__init__` | ModelPredictiveController | 1 | planner=TrajectoryOptimizationPlanner, delay=false, warm_start=true | `ModelPredictiveController(planner, delay=False, warm_start=True)` |
| 125 | `minilink.core.discrete.step_diagram.StepDiagramSystem.__mod__` | ModelPredictiveController | 1 | (operator) | |
| 125 | `minilink.core.system.System.__matmul__` | ModelPredictiveController | 1 | (operator) | |
| 127 | `minilink.core.facades.plotting.SystemPlotting.plot_diagram` | SampledDiagramSystem | 1 | — | `diagram.plot_diagram()` |
| 129 | `minilink.core.facades.simulation.StepSimulation.compute_trajectory` | SampledDiagramSystem | 1 | tf=10.0, dt=0.01 | `diagram.compute_trajectory(tf=TF, dt=0.01)` |
| 130 | `minilink.planning.trajectory_optimization.mpc.viz.mpc_animation_overlays` |  | 1 | rollout=Trajectory, mpc=ModelPredictiveController, loop=SampledDiagramSystem, scene=Scene, track=ReferenceTrack | `mpc_animation_overlays(result, mpc, loop=diagram, scene=scene, trac...` |
| 132 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | SampledDiagramSystem | 1 | signals=set | `diagram.plot_trajectory(signals={'plant:u'})` |
| 135 | `minilink.core.discrete.sampled_diagram.SampledDiagramSystem.animate` | SampledDiagramSystem | 1 | overlays=["<minilink.planning.spatial.overlays.TrackCorridorOverla... | `diagram.animate(overlays=overlays)` |
| 139 | `minilink.core.discrete.sampled_diagram.SampledDiagramSystem.animate` | SampledDiagramSystem | 1 | overlays=["<minilink.planning.spatial.overlays.TrackCorridorOverla..., renderer='meshcat', is_3d=true | `diagram.animate(     overlays=overlays,     renderer="meshcat",    ...` |
| 158 | `minilink.planning.trajectory_optimization.path_integral.MPPIPlanner.__init__` | MPPIPlanner | 1 | problem=PlanningProblem, dt=0.1, n_rollouts=1024, temperature=0.05, noise=array[0.25, 0.09], control_cost=1.0 | `MPPIPlanner(     problem,     dt=MPC_DT,     n_rollouts=N_SAMPLES, ...` |
| 167 | `minilink.planning.trajectory_optimization.mpc.predictive.ModelPredictiveController.__init__` | ModelPredictiveController | 1 | planner=MPPIPlanner, delay=false | `ModelPredictiveController(planner_mppi, delay=False)` |
| 168 | `minilink.core.discrete.step_diagram.StepDiagramSystem.__mod__` | ModelPredictiveController | 1 | (operator) | |
| 168 | `minilink.core.system.System.__matmul__` | ModelPredictiveController | 1 | (operator) | |
| 170 | `minilink.core.facades.simulation.StepSimulation.compute_trajectory` | SampledDiagramSystem | 1 | tf=10.0, dt=0.01 | `loop_mppi.compute_trajectory(tf=TF, dt=0.01)` |
| 171 | `minilink.planning.trajectory_optimization.mpc.viz.mpc_animation_overlays` |  | 1 | rollout=Trajectory, mpc=ModelPredictiveController, loop=SampledDiagramSystem, scene=Scene, track=ReferenceTrack, samples=32 | `mpc_animation_overlays(     result_mppi, mpc_mppi, loop=loop_mppi, ...` |
| 175 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | SampledDiagramSystem | 1 | signals=set | `loop_mppi.plot_trajectory(signals={"plant:u"})` |
| 179 | `minilink.core.discrete.sampled_diagram.SampledDiagramSystem.animate` | SampledDiagramSystem | 1 | overlays=["<minilink.planning.spatial.overlays.TrackCorridorOverla... | `loop_mppi.animate(overlays=overlays_mppi)` |
| 181 | `minilink.planning.trajectory_optimization.mpc.viz.plant_run` |  | 1 | rollout=Trajectory, loop=SampledDiagramSystem | `plant_run(result, diagram)` |
| 182 | `minilink.planning.trajectory_optimization.mpc.viz.plant_run` |  | 1 | rollout=Trajectory, loop=SampledDiagramSystem | `plant_run(result_mppi, loop_mppi)` |
| 184 | `minilink.planning.spatial.scene.Scene.plot` | Scene | 1 | show=false, show_density=false | `scene.plot(show=False, show_density=False)` |
| 186 | `minilink.planning.spatial.track.ReferenceTrack.plot` | ReferenceTrack | 1 | ax=Axes, title='' | `track.plot(ax=ax, title="")` |
| 190 | `minilink.graphical.common.plot_result.PlotResult.show` | PlotResult | 1 | — | `laps.show()` |
| 200 | `minilink.planning.spatial.scene.Scene.__init__` | Scene | 1 | obstacles=["<minilink.core.geometry.shapes.Sphere>", "<minilink.cor... | `Scene(     obstacles=[         Sphere((0.0, 1.8), 0.15),         Sp...` |
| 202 | `minilink.core.geometry.shapes.Sphere.__init__` | Sphere | 1 | center=[0.0, 1.8], radius=0.15 | `Sphere((0.0, 1.8), 0.15)` |
| 203 | `minilink.core.geometry.shapes.Sphere.__init__` | Sphere | 1 | center=[1.0, 2.0], radius=0.15 | `Sphere((1.0, 2.0), 0.15)` |
| 204 | `minilink.core.geometry.shapes.Sphere.__init__` | Sphere | 1 | center=[2.0, 2.2], radius=0.15 | `Sphere((2.0, 2.2), 0.15)` |
| 205 | `minilink.core.geometry.shapes.Sphere.__init__` | Sphere | 1 | center=[-2.2, 2.3], radius=0.35 | `Sphere((-2.2, 2.3), 0.35)` |
| 209 | `minilink.dynamics.catalog.vehicles.racecar.UdeSRacecarDyn.__init__` | UdeSRacecarDyn | 1 | named_ports=true, wheel_angles=true | `UdeSRacecarDyn(named_ports=True, wheel_angles=True)` |
| 210 | `minilink.core.params.held_params.<locals>.get` | UdeSRacecarDyn | 1 | (implicit) | |
| 221 | `minilink.core.params.held_params.<locals>.get` | UdeSRacecarDyn | 1 | (implicit) | |
| 229 | `minilink.core.diagram.DiagramSystem.__init__` | DiagramSystem | 1 | — | `DiagramSystem()` |
| 230 | `minilink.blocks.routing.Demux.__init__` | Demux | 1 | dims=[1, 1] | `Demux((1, 1))` |
| 230 | `minilink.core.diagram.DiagramSystem.add_subsystem` | DiagramSystem | 1 | sys=Demux, sys_id='cmd' | `inner.add_subsystem(Demux((1, 1)), "cmd")` |
| 231 | `minilink.core.diagram.DiagramSystem.add_subsystem` | DiagramSystem | 1 | sys=PID, sys_id='speed' | `inner.add_subsystem(     PID(         Kp=KP,         Ki=KI,        ...` |
| 232 | `minilink.control.siso.PID.__init__` | PID | 1 | Kp=40.0, Ki=20.0, Kd=5.0, tau=0.05, ports='reference', u_min=-80.0, u_max=80.0 | `PID(         Kp=KP,         Ki=KI,         Kd=KD,         tau=TAU, ...` |
| 238 | `minilink.core.params.held_params.<locals>.get` | UdeSRacecarDyn | 1 | (implicit) | |
| 239 | `minilink.core.params.held_params.<locals>.get` | UdeSRacecarDyn | 1 | (implicit) | |
| 243 | `minilink.core.diagram.DiagramSystem.add_subsystem` | DiagramSystem | 1 | sys=UdeSRacecarDyn, sys_id='car' | `inner.add_subsystem(plant, "car")` |
| 244 | `minilink.blocks.routing.Demux.__init__` | Demux | 1 | dims=[3, 8], port='y' | `Demux((3, 8), port="y")` |
| 244 | `minilink.core.diagram.DiagramSystem.add_subsystem` | DiagramSystem | 1 | sys=Demux, sys_id='pose' | `inner.add_subsystem(Demux((3, 8), port="y"), "pose")` |
| 245 | `minilink.core.system.System.add_input_port` | DiagramSystem | 1 | id='u', dim=2 | `inner.add_input_port("u", dim=2)` |
| 246 | `minilink.core.wiring.WiredDiagramMixin.connect` | DiagramSystem | 1 | source_sys_id='input', source_port_id='u', target_sys_id='cmd', target_port_id='u' | `inner.connect("input", "u", "cmd", "u")` |
| 247 | `minilink.core.wiring.WiredDiagramMixin.connect` | DiagramSystem | 1 | source_sys_id='cmd', source_port_id='u[0]', target_sys_id='speed', target_port_id='r' | `inner.connect("cmd", "u[0]", "speed", "r")` |
| 248 | `minilink.core.wiring.WiredDiagramMixin.connect` | DiagramSystem | 1 | source_sys_id='car', source_port_id='speed', target_sys_id='speed', target_port_id='y' | `inner.connect("car", "speed", "speed", "y")` |
| 249 | `minilink.core.wiring.WiredDiagramMixin.connect` | DiagramSystem | 1 | source_sys_id='speed', source_port_id='u', target_sys_id='car', target_port_id='P_cmd' | `inner.connect("speed", "u", "car", "P_cmd")` |
| 250 | `minilink.core.wiring.WiredDiagramMixin.connect` | DiagramSystem | 1 | source_sys_id='cmd', source_port_id='u[1]', target_sys_id='car', target_port_id='delta_cmd' | `inner.connect("cmd", "u[1]", "car", "delta_cmd")` |
| 251 | `minilink.core.wiring.WiredDiagramMixin.connect` | DiagramSystem | 1 | source_sys_id='car', source_port_id='y', target_sys_id='pose', target_port_id='y' | `inner.connect("car", "y", "pose", "y")` |
| 252 | `minilink.core.wiring.WiredDiagramMixin.connect_new_output_port` | DiagramSystem | 1 | source_sys_id='pose', source_port_id='y[0:3]', output_port_id='y' | `inner.connect_new_output_port("pose", "y[0:3]", "y")` |
| 254 | `minilink.core.facades.plotting.SystemPlotting.plot_diagram` | DiagramSystem | 1 | — | `inner.plot_diagram()` |
| 256 | `minilink.core.costs.QuadraticCost.from_system` | QuadraticCost | 1 | sys=UdeSRacecar, Q=array(3, 3), R=array[[2.0, 0.0], [0.0, 1.0]], u_bar=array[2.0, 0.0] | `QuadraticCost.from_system(     car, Q=np.zeros((3, 3)), R=np.diag([...` |
| 259 | `minilink.core.fields.Field.as_cost` | ClearanceField | 1 | weight=40.0, shaping=QuadraticHinge | `scene_dyn.clearance_field(probe).as_cost(     weight=40.0, shaping=...` |
| 259 | `minilink.planning.spatial.scene.Scene.clearance_field` | Scene | 1 | body=BoundCollisionBody | `scene_dyn.clearance_field(probe)` |
| 260 | `minilink.core.shaping.quadratic_hinge` |  | 1 | threshold=0.2 | `quadratic_hinge(threshold=0.2)` |
| 262 | `minilink.core.costs.CostFunction.__add__` | QuadraticCost | 2 | (operator) | |
| 264 | `minilink.planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.__init__` | TrajectoryOptimizationPlanner | 1 | problem=PlanningProblem, n_steps=20, transcription='direct_collocation', backend='jax', method='slsqp', options={"maxiter": 40, "ftol": 0.05} | `TrajectoryOptimizationPlanner(     PlanningProblem(sys=car, x0=x0, ...` |
| 265 | `minilink.core.system.System.input_box` | UdeSRacecar | 1 | (implicit) | |
| 265 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=UdeSRacecar, x0=array[2.90085, 0.986992, 1.701249], cost=SumCost, horizon=1.8, U=BoxInputSet | `PlanningProblem(sys=car, x0=x0, cost=cost_dyn, horizon=MPC_HORIZON_...` |
| 272 | `minilink.planning.trajectory_optimization.mpc.predictive.ModelPredictiveController.__init__` | ModelPredictiveController | 1 | planner=TrajectoryOptimizationPlanner, delay=false | `ModelPredictiveController(planner_dyn, delay=False)` |
| 274 | `minilink.core.discrete.step_diagram.StepDiagramSystem.__mod__` | ModelPredictiveController | 1 | (operator) | |
| 274 | `minilink.core.system.System.__matmul__` | ModelPredictiveController | 1 | (operator) | |
| 276 | `minilink.core.facades.plotting.SystemPlotting.plot_diagram` | SampledDiagramSystem | 1 | — | `hybrid.plot_diagram()` |
| 278 | `minilink.core.facades.simulation.StepSimulation.compute_trajectory` | SampledDiagramSystem | 1 | tf=20.0, dt=0.002 | `hybrid.compute_trajectory(tf=TF_DYN, dt=0.002)` |
| 279 | `minilink.core.trajectory.Trajectory.of` | Trajectory | 1 | role='plant/car' | `result_dyn.of("plant/car")` |
| 280 | `minilink.planning.trajectory_optimization.mpc.viz.mpc_animation_overlays` |  | 1 | rollout=Trajectory, mpc=ModelPredictiveController, loop=SampledDiagramSystem, scene=Scene, track=ReferenceTrack, traj=Trajectory, trail=false | `mpc_animation_overlays(     result_dyn,     mpc_dyn,     loop=hybri...` |
| 290 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | UdeSRacecarDyn | 1 | traj=Trajectory, signals=["speed", "grip"] | `plant.plot_trajectory(car_run, signals=("speed", "grip"))` |
| 293 | `minilink.core.discrete.sampled_diagram.SampledDiagramSystem.animate` | SampledDiagramSystem | 1 | overlays=["<minilink.planning.spatial.overlays.TrackCorridorOverla... | `hybrid.animate(overlays=overlays_dyn)` |
| 297 | `minilink.core.discrete.sampled_diagram.SampledDiagramSystem.animate` | SampledDiagramSystem | 1 | overlays=["<minilink.planning.spatial.overlays.TrackCorridorOverla..., renderer='meshcat', is_3d=true | `hybrid.animate(     overlays=overlays_dyn,     renderer="meshcat", ...` |

Systems built: block: Demux ×2, TrajectorySource (library) ×1; controller or observer: PID ×1; other system: DiagramSystem ×1, SampledDiagramSystem (library) ×31, SampledSystem (library) ×12, ModelPredictiveController ×6, PlanCommand (library) ×3, PlanMemory (library) ×3, PlanSolver (library) ×3; catalog plant: UdeSRacecar ×1, UdeSRacecarDyn ×1.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: QuadraticCost ×2, SampledCost ×1, SumCost ×5, FieldCost ×4, DelegatedParams ×5, ParamBranch ×158940, ParamTree ×83904, BoxInputSet ×3, BoxSet ×10, SingletonSet ×12, QuadraticExcess ×1, QuadraticHinge ×3, InputPort ×39, OutputPort ×36, VectorSignal ×258, DiagramOutputPort ×82; `core.compile`: CompiledCall ×1, CompiledMethod ×19, SampledDiagramEvaluator ×14, DynamicEvaluator ×1; `core.geometry`: PolylinePath ×1, Sphere ×7, Union ×14443; `dynamics.catalog`: Terrain ×1, BrushTire ×2; `graphical`: TriangleMesh ×297; `graphical.animation`: Animator ×6, SceneHistory ×3, SceneVisualizer ×3, Box ×126, Circle ×44, CustomLine ×14764, ExtrudedPolygon ×27, HorizonPolyline ×3, Rod ×414, TrajectoryPolyline ×2, MatplotlibRenderer ×4, MeshcatRenderer ×2; `graphical.common`: Clip ×6, NoAxes ×3; `optimization`: Optimizer ×3; `optimization.evaluators`: JaxMathematicalProgramEvaluator ×3; `optimization.optimizers`: ScipyMinimizeOptimizer ×3; `planning`: RolloutEnvironment ×1, PlanningProblem ×2, StepModel ×1; `planning.spatial`: BoundCollisionBody ×1, TrackCorridorOverlay ×3, Scene ×2, ClearanceField ×2, CorridorMarginField ×1, PathDistanceField ×1, ReferenceTrack ×1; `planning.trajectory_optimization`: CompiledTrajectoryPlanner ×2, DirectCollocationTranscription ×2, SampledFutures ×1, CompiledMPPIPlanner ×1, MPPIPlanner ×1, TrajectoryOptimizationPlanner ×2.

Attributes set on minilink objects (static): `car.camera_follow_frame`, `car.camera_scale`, `car.inputs['u'].lower`, `car.inputs['u'].upper`, `car.skin`, `car.x0`, `plant.camera_follow_frame`, `plant.camera_scale`, `plant.params['terrain']['friction']`, `plant.skin`, `plant.x0`.

<details><summary>Modules whose functions ran: 104 (5788 function-body lines); imported only: 37</summary>

Function-body lines executed / function-body statements: `blocks.routing` 12/58, `blocks.sources` 13/139, `blocks.step` 10/10, `control.siso` 115/143, `core.assembly` 169/219, `core.backends` 39/61, `core.closed_loop` 69/226, `core.compile.compiler` 70/175, `core.compile.evaluators.base` 49/199, `core.compile.evaluators.compiled` 50/56, `core.compile.evaluators.discrete` 149/372, `core.compile.evaluators.dynamic` 21/27, `core.compile.evaluators.jacobian` 10/200, `core.compile.evaluators.stepping` 57/127, `core.compile.plan` 93/148, `core.costs` 128/277, `core.diagram` 29/78, `core.discrete.sampled_diagram` 125/176, `core.discrete.sampled_system` 87/177, `core.discrete.step_diagram` 12/38, `core.discrete.step_system` 3/14, `core.exports` 11/15, `core.facades.animation` 3/20, `core.facades.plotting` 8/54, `core.facades.simulation` 61/206, `core.fields` 23/369, `core.geometry.paths` 85/112, `core.geometry.shapes` 21/54, `core.kinematics` 56/70, `core.options` 7/8, `core.params` 310/382, `core.reporting` 8/14, `core.roles` 33/77, `core.sets` 38/205, `core.shaping` 16/37, `core.signals` 64/79, `core.system` 97/165, `core.topology` 49/55, `core.trajectory` 72/140, `core.wiring` 178/269, `dynamics.catalog.vehicles.drivetrain_bicycle` 167/234, `dynamics.catalog.vehicles.dynamic_bicycle` 141/449, `dynamics.catalog.vehicles.racecar` 47/56, `dynamics.catalog.vehicles.steering` 28/55, `dynamics.catalog.vehicles.terrain` 6/76, `dynamics.catalog.vehicles.tires` 45/100, `graphical.animation` 4/4, `graphical.animation.animator` 70/103, `graphical.animation.camera` 28/33, `graphical.animation.drawables` 40/69, `graphical.animation.primitives` 108/271, `graphical.animation.renderers.matplotlib_renderer` 7/284, `graphical.animation.renderers.meshcat_renderer` 7/590, `graphical.animation.renderers.renderer` 2/26, `graphical.animation.renderers.timing` 10/11, `graphical.animation.visualization` 25/27, `graphical.catalog.racecar_skin` 289/363, `graphical.catalog.shapes` 20/110, `graphical.catalog.skins` 18/134, `graphical.colormaps` 3/3, `graphical.common.animation_result` 6/35, `graphical.common.environment` 15/67, `graphical.common.labels` 5/11, `graphical.common.matplotlib_style` 5/18, `graphical.common.plot_result` 6/33, `graphical.common.show` 7/34, `graphical.diagrams.dot` 72/103, `graphical.diagrams.export` 9/16, `graphical.diagrams.topology` 103/112, `graphical.figure` 19/36, `graphical.figure_renderers.matplotlib` 110/162, `graphical.meshes` 90/233, `graphical.signals.signal_colors` 19/20, `graphical.signals.time_signals` 90/225, `optimization.evaluators.compiler` 6/9, `optimization.evaluators.jax_evaluator` 92/123, `optimization.evaluators.program_evaluator` 59/97, `optimization.mathematical_program` 32/96, `optimization.optimizer` 74/205, `optimization.optimizers.optimizer_backend` 9/13, `optimization.optimizers.scipy_minimize` 13/28, `planning.environment` 97/148, `planning.evaluator` 4/497, `planning.initial_guess` 19/45, `planning.planner` 34/78, `planning.plotting` 3/108, `planning.problems` 174/455, `planning.results` 8/49, `planning.spatial.collision` 22/45, `planning.spatial.grid` 9/13, `planning.spatial.overlays` 18/19, `planning.spatial.plotting` 104/180, `planning.spatial.scene` 19/34, `planning.spatial.state_fields` 49/65, `planning.spatial.track` 13/21, `planning.step_model` 55/191, `planning.step_problems` 4/162, `planning.trajectory_optimization.compiled` 80/142, `planning.trajectory_optimization.direct_collocation` 106/195, `planning.trajectory_optimization.mpc.predictive` 122/149, `planning.trajectory_optimization.mpc.viz` 106/141, `planning.trajectory_optimization.path_integral` 193/238, `planning.trajectory_optimization.planner` 141/200, `planning.trajectory_optimization.transcription` 52/67.

Imported only (no function ran): `minilink`, `blocks`, `catalog`, `control`, `core`, `core.compile.evaluators.diagram`, `core.compile.evaluators.static`, `core.distributions`, `core.facades.analysis`, `core.geometry`, `core.inspect`, `dynamics`, `dynamics.abstraction.mechanical`, `dynamics.catalog.vehicles`, `dynamics.catalog.vehicles.car_presets_3d`, `dynamics.catalog.vehicles.mountain_car`, `dynamics.catalog.vehicles.propulsion`, `dynamics.catalog.vehicles.suspension`, `dynamics.catalog.vehicles.suspension_car`, `graphical`, `graphical.animation.renderers.matplotlib_frames`, `graphical.animation.renderers.plotly_renderer`, `graphical.animation.renderers.pygame_renderer`, `graphical.catalog`, `graphical.common.plotly_style`, `graphical.diagrams`, `graphical.phase_plane`, `graphical.phase_plane.phase_plane`, `graphical.signals`, `optimization`, `planning`, `planning.dynamic_programming.plotting`, `planning.evaluation`, `planning.policies`, `planning.spatial`, `planning.spatial.workspace_fields`, `planning.trajectory_optimization.mpc`.

</details>

### `control/siso_transfer_function_analysis.ipynb` (GRO501)

Ran to the end: **yes**. Wall time 7.21 s plain, 5.47 s traced; 34 code cells.

Imports: minilink.PID, minilink.TransferFunction.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 128 | `minilink.blocks.transfer_function.TransferFunction.__init__` | TransferFunction | 1 | numerator=[1.0], denominator=[10.0, 2.0, 10.0] | `TransferFunction([1.0], [m, b, k])` |
| 130 | `minilink.core.facades.plotting.LinearPlotting.plot_step_response` | TransferFunction | 1 | — | `H.plot_step_response()` |
| 132 | `minilink.core.facades.plotting.LinearPlotting.plot_pzmap` | TransferFunction | 1 | — | `H.plot_pzmap()` |
| 134 | `minilink.core.facades.plotting.LinearPlotting.plot_bode` | TransferFunction | 1 | margins=false | `H.plot_bode(margins=False)` |
| 138 | `minilink.control.siso.PID.__init__` | PID | 1 | Kp=1.0, Ki=1.0, Kd=1.0, tau=0.01 | `PID(Kp=kp, Ki=ki, Kd=kd, tau=0.01)` |
| 139 | `minilink.core.system.System.__rshift__` | PID | 1 | (operator) | |
| 141 | `minilink.core.facades.plotting.LinearPlotting.plot_root_locus` | DiagramSystem | 1 | show=false | `L.plot_root_locus(show=False)` |
| 144 | `minilink.graphical.common.plot_result.PlotResult.show` | PlotResult | 1 | — | `locus.show()` |
| 146 | `minilink.core.facades.plotting.LinearPlotting.plot_bode` | DiagramSystem | 1 | — | `L.plot_bode()` |
| 148 | `minilink.core.system.System.__matmul__` | PID | 1 | (operator) | |
| 149 | `minilink.core.facades.plotting.SystemPlotting.plot_diagram` | DiagramSystem | 1 | — | `CL.plot_diagram()` |
| 151 | `minilink.core.facades.plotting.LinearPlotting.plot_step_response` | DiagramSystem | 1 | — | `CL.plot_step_response()` |
| 153 | `minilink.core.facades.plotting.LinearPlotting.plot_pzmap` | DiagramSystem | 1 | show=false | `CL.plot_pzmap(show=False)` |
| 156 | `minilink.graphical.common.plot_result.PlotResult.show` | PlotResult | 1 | — | `pzmap.show()` |

Systems built: block: Error (library) ×1, TransferFunction ×1; controller or observer: PID ×1; other system: DiagramSystem (library) ×2.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: DelegatedParams ×3, ParamTree ×34, InputPort ×6, OutputPort ×4, VectorSignal ×12, DiagramOutputPort ×2; `core.compile`: CompiledMethod ×19, DiagramEvaluator ×16, DynamicEvaluator ×12; `graphical.animation`: Circle ×2, CustomLine ×2; `graphical.common`: NoAxes ×1.

<details><summary>Modules whose functions ran: 41 (1856 function-body lines); imported only: 28</summary>

Function-body lines executed / function-body statements: `analysis.derivatives` 21/32, `analysis.frequency` 77/139, `analysis.linear` 208/244, `analysis.linearization` 69/268, `analysis.structural` 18/39, `analysis.time_response` 63/67, `blocks.routing` 9/58, `blocks.transfer_function` 17/55, `control.siso` 110/143, `core.assembly` 44/219, `core.backends` 34/61, `core.closed_loop` 76/226, `core.compile.compiler` 88/175, `core.compile.evaluators.base` 35/199, `core.compile.evaluators.compiled` 12/56, `core.compile.evaluators.diagram` 64/149, `core.compile.evaluators.dynamic` 23/27, `core.compile.evaluators.jacobian` 80/200, `core.compile.plan` 65/148, `core.diagram` 8/78, `core.exports` 13/15, `core.facades.plotting` 10/54, `core.operators` 32/91, `core.params` 100/382, `core.roles` 32/77, `core.signals` 45/79, `core.system` 61/165, `core.topology` 32/55, `core.trajectory` 1/140, `core.wiring` 92/269, `dynamics.abstraction.state_space` 45/189, `graphical.animation.primitives` 15/271, `graphical.common.environment` 14/67, `graphical.common.plot_result` 6/33, `graphical.common.show` 7/34, `graphical.control.style` 17/18, `graphical.diagrams.dot` 62/103, `graphical.diagrams.export` 9/16, `graphical.diagrams.topology` 45/112, `graphical.figure` 19/36, `graphical.figure_renderers.matplotlib` 78/162.

Imported only (no function ran): `minilink`, `analysis`, `blocks`, `catalog`, `control`, `core`, `core.compile.evaluators.discrete`, `core.compile.evaluators.static`, `core.compile.evaluators.stepping`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.distributions`, `core.facades.analysis`, `core.facades.animation`, `core.facades.simulation`, `core.inspect`, `core.kinematics`, `core.options`, `core.sets`, `dynamics`, `graphical`, `graphical.animation`, `graphical.common.animation_result`, `graphical.common.matplotlib_style`, `graphical.control`, `graphical.diagrams`.

</details>

### `dynamics/ode_simulation.ipynb` (GRO501)

Ran to the end: **yes**. Wall time 0.76 s plain, 0.86 s traced; 15 code cells.

Imports: minilink.DynamicSystem, minilink.System, minilink.graphical.catalog.Arrow, minilink.graphical.catalog.Box, minilink.graphical.catalog.ground_line, minilink.graphical.catalog.spring_between.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 121 | `minilink.core.system.DynamicSystem.__init__` | NonlinearMassSpringDamper | 1 | state_dim=2, input_dim=1, output_dim=2 | `super().__init__(             state_dim=2,            # dimension o...` |
| 150 | `minilink.core.system.System.__init__` | InputSignal | 1 | — | `super().__init__()` |
| 152 | `minilink.core.system.System.add_output_port` | InputSignal | 1 | id='u', function=signal() | `self.add_output_port("u", function=self.signal)` |
| 161 | `minilink.core.system.System.__rshift__` | InputSignal | 1 | (operator) | |
| 163 | `minilink.core.facades.plotting.SystemPlotting.plot_diagram` | DiagramSystem | 1 | — | `open_loop.plot_diagram()` |
| 165 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 1 | tf=30.0, verbose=false | `open_loop.compute_trajectory(tf=30.0, verbose=False)` |
| 167 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | — | `open_loop.plot_trajectory()` |
| 176 | `minilink.core.system.System.__init__` | MyCustomController | 1 | — | `super().__init__()` |
| 177 | `minilink.core.system.System.add_input_port` | MyCustomController | 1 | id='y', dim=2 | `self.add_input_port("y", dim=2)` |
| 178 | `minilink.core.system.System.add_input_port` | MyCustomController | 1 | id='r' | `self.add_input_port("r")` |
| 179 | `minilink.core.system.System.add_output_port` | MyCustomController | 1 | id='u', function=ctl(), dependencies='all' | `self.add_output_port("u", function=self.ctl, dependencies="all")` |
| 193 | `minilink.core.system.System.__init__` | ReferenceSignal | 1 | — | `super().__init__()` |
| 194 | `minilink.core.system.System.add_output_port` | ReferenceSignal | 1 | id='r', function=signal() | `self.add_output_port("r", function=self.signal)` |
| 208 | `minilink.core.system.System.__matmul__` | MyCustomController | 1 | (operator) | |
| 208 | `minilink.core.system.System.__rshift__` | ReferenceSignal | 1 | (operator) | |
| 210 | `minilink.core.facades.plotting.SystemPlotting.plot_diagram` | DiagramSystem | 1 | — | `closed_loop.plot_diagram()` |
| 212 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 1 | tf=10.0, verbose=false | `closed_loop.compute_trajectory(tf=10.0, verbose=False)` |
| 214 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | — | `closed_loop.plot_trajectory()` |
| 216 | `minilink.core.facades.plotting.DynamicPlotting.plot_phase_plane` | NonlinearMassSpringDamper | 1 | traj=Trajectory, u=[1.0] | `plant.plot_phase_plane(open_loop.traj, u=[1.0])` |
| 239 | `minilink.graphical.animation.primitives.Box.__init__` | Box | 1 | length_x=0.6, length_y=0.6, length_z=0.12, color='blue' | `Box(length_x=0.6, length_y=0.6, length_z=0.12, color="blue")` |
| 247 | `minilink.graphical.catalog.shapes.spring_between` |  | 305 | p0=[-2.0, 0.0], p1=[-0.3, 0.0] | `spring_between([-2.0, 0.0], [ x[0] - 0.3, 0.0])` |
| 252 | `minilink.graphical.animation.primitives.Arrow.__init__` | Arrow | 305 | base=[0.35, 0.0], vector=[1.0, 0.0], scale=0.0, color='red' | `Arrow(base=(0.35, 0.0), vector=(direction, 0.0), scale=0.3 * abs(fo...` |
| 262 | `minilink.core.facades.animation.SystemAnimation.animate` | DiagramSystem | 1 | — | `closed_loop.animate()` |

Systems built: script subclass: InputSignal ← System ×0, MyCustomController ← System ×0, NonlinearMassSpringDamper ← DynamicSystem ×0, ReferenceSignal ← System ×0; other system: DiagramSystem (library) ×3.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: DelegatedParams ×3, ParamTree ×8, InputPort ×4, OutputPort ×4, VectorSignal ×17, DiagramOutputPort ×3; `core.compile`: CompiledMethod ×19, DiagramEvaluator ×2; `graphical.animation`: Animator ×1, Arrow ×305, Box ×1, CustomLine ×305, MatplotlibRenderer ×1; `graphical.common`: Clip ×1, NoAxes ×2; `simulation`: Simulator ×2; `simulation.solvers`: SciPySolverBackend ×2.

Attributes set on minilink objects (static): `NonlinearMassSpringDamper.get_dynamic_geometry`, `NonlinearMassSpringDamper.get_kinematic_geometry`, `NonlinearMassSpringDamper.tf`, `closed_loop.camera_scale`, `self.id`.

<details><summary>Modules whose functions ran: 50 (1720 function-body lines); imported only: 37</summary>

Function-body lines executed / function-body statements: `core.assembly` 91/219, `core.backends` 10/61, `core.closed_loop` 67/226, `core.compile.compiler` 69/175, `core.compile.evaluators.base` 28/199, `core.compile.evaluators.compiled` 19/56, `core.compile.evaluators.diagram` 52/149, `core.compile.evaluators.jacobian` 8/200, `core.compile.plan` 59/148, `core.diagram` 32/78, `core.exports` 11/15, `core.facades.animation` 5/20, `core.facades.plotting` 12/54, `core.facades.simulation` 14/206, `core.operators` 31/91, `core.params` 71/382, `core.roles` 16/77, `core.signals` 54/79, `core.system` 55/165, `core.topology` 32/55, `core.trajectory` 38/140, `core.wiring` 168/269, `graphical.animation` 4/4, `graphical.animation.animator` 45/103, `graphical.animation.camera` 8/33, `graphical.animation.primitives` 63/271, `graphical.animation.renderers.matplotlib_renderer` 7/284, `graphical.animation.renderers.renderer` 2/26, `graphical.animation.renderers.timing` 10/11, `graphical.animation.visualization` 26/27, `graphical.catalog.shapes` 32/110, `graphical.common.animation_result` 6/35, `graphical.common.environment` 15/67, `graphical.common.labels` 7/11, `graphical.common.matplotlib_style` 5/18, `graphical.common.plot_result` 1/33, `graphical.common.show` 7/34, `graphical.diagrams.dot` 60/103, `graphical.diagrams.export` 9/16, `graphical.diagrams.topology` 44/112, `graphical.figure` 19/36, `graphical.figure_renderers.matplotlib` 80/162, `graphical.phase_plane.phase_plane` 88/125, `graphical.signals.signal_colors` 17/20, `graphical.signals.time_signals` 90/225, `simulation.input_coercion` 5/66, `simulation.simulator` 83/132, `simulation.solver_warnings` 9/38, `simulation.solvers.scipy_ivp` 23/65, `simulation.time_grid` 13/52.

Imported only (no function ran): `minilink`, `blocks`, `blocks.routing`, `catalog`, `core`, `core.compile.evaluators.discrete`, `core.compile.evaluators.dynamic`, `core.compile.evaluators.static`, `core.compile.evaluators.stepping`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.distributions`, `core.facades.analysis`, `core.inspect`, `core.kinematics`, `core.options`, `core.reporting`, `core.sets`, `graphical`, `graphical.animation.drawables`, `graphical.animation.renderers.matplotlib_frames`, `graphical.animation.renderers.meshcat_renderer`, `graphical.animation.renderers.plotly_renderer`, `graphical.animation.renderers.pygame_renderer`, `graphical.catalog`, `graphical.common.plotly_style`, `graphical.diagrams`, `graphical.meshes`, `graphical.phase_plane`, `graphical.signals`, `simulation`, `simulation.sim_reporting`, `simulation.solvers.euler_fixed`, `simulation.solvers.rk4_fixed`, `simulation.solvers.solver`.

</details>

### `reinforcement_learning/drone_ppo.ipynb` (GRO860)

Ran to the end: **yes**. Wall time 19.88 s plain, 21.75 s traced; 17 code cells.

Imports: minilink.CostFunction, minilink.Drone2D, minilink.Gaussian, minilink.PlanningProblem, minilink.ReinforcementLearningPlanner.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 23 | `minilink.dynamics.catalog.aerial.drone.Drone2D.__init__` | NormalizedDrone2D | 1 | — | `super().__init__()` |
| 26 | `minilink.core.params.own_params.<locals>.get` | NormalizedDrone2D | 1 | (implicit) | |
| 27 | `minilink.core.params.own_params.<locals>.get` | NormalizedDrone2D | 1 | (implicit) | |
| 34 | `minilink.core.params.own_params.<locals>.get` | NormalizedDrone2D | 2 | (implicit) | |
| 46 | `minilink.dynamics.abstraction.mechanical.MechanicalSystem.f` | NormalizedDrone2D | 612 | x=array(6,) (varies), u=array(2,) (varies), t∈{0.0, 2.029149922644894e-05, 0.00040582998452897887, 0.0006087449767934682, 0.0016233199381159155}, params∈{null, {"mass": 1.0, "inertia": 0.1, "thruster_offset": 0.5, "gr...} | `super().f(x, self.thrust(u), t, params)` |
| 50 | `minilink.dynamics.catalog.aerial.drone.Drone2D.get_dynamic_geometry` | NormalizedDrone2D | 490 | x=array(6,) (varies), u=array[4.92462, 4.88538], t∈{0.0, 0.0325, 0.065, 0.0975, 0.13, 0.1625}, params=null | `super().get_dynamic_geometry(x, self.thrust(u), t, params)` |
| 57 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | NormalizedDrone2D | 1 | u=<lambda(), tf=5.0, n_samples=2001 | `plant.compute_trajectory(     u=lambda t: np.array([0.01, -0.01]), ...` |
| 60 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | NormalizedDrone2D | 1 | traj=Trajectory | `plant.plot_trajectory(traj_open)` |
| 61 | `minilink.core.facades.animation.SystemAnimation.animate` | NormalizedDrone2D | 1 | traj=Trajectory | `plant.animate(traj_open)` |
| 80 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=NormalizedDrone2D, cost=HoverCost, horizon='inf', x0=Gaussian, U=BoxInputSet | `PlanningProblem(     plant,     cost=cost,     horizon=np.inf,     ...` |
| 84 | `minilink.core.distributions.Gaussian.__init__` | Gaussian | 1 | mean=array[0.0, 0.0, 0.0, 0.0, 0.0, 0.0], std=[5.0, 5.0, 1.0, 1.0, 1.0, 0.2] | `Gaussian(plant.x0, [5.0, 5.0, 1.0, 1.0, 1.0, 0.2])` |
| 84 | `minilink.core.system.System.input_box` | NormalizedDrone2D | 1 | (implicit) | |
| 87 | `minilink.learning.reinforcement_learning.planner.ReinforcementLearningPlanner.__init__` | ReinforcementLearningPlanner | 1 | problem=PlanningProblem, dt=0.05, normalize=false, n_rollouts=1, n_steps_per_update=2048, batch_size=64, gamma=0.99 | `ReinforcementLearningPlanner(     problem,     dt=0.05,  # note the...` |
| 98 | `minilink.core.facades.plotting.SystemPlotting.plot_control_law` | NeuralPolicy | 1 | x_axis=2, y_axis=5, u_axis=0 | `ppo_ctl.plot_control_law(x_axis=2, y_axis=5, u_axis=0)` |
| 99 | `minilink.core.facades.plotting.SystemPlotting.plot_control_law` | NeuralPolicy | 1 | x_axis=2, y_axis=5, u_axis=1 | `ppo_ctl.plot_control_law(x_axis=2, y_axis=5, u_axis=1)` |
| 102 | `minilink.learning.reinforcement_learning.planner.ReinforcementLearningPlanner.solve` | ReinforcementLearningPlanner | 1 | n_timesteps=20000 | `planner.solve(n_timesteps=training_timesteps)` |
| 104 | `minilink.core.facades.plotting.SystemPlotting.plot_control_law` | NeuralPolicy | 1 | x_axis=2, y_axis=5, u_axis=0 | `ppo_ctl.plot_control_law(x_axis=2, y_axis=5, u_axis=0)` |
| 105 | `minilink.core.facades.plotting.SystemPlotting.plot_control_law` | NeuralPolicy | 1 | x_axis=2, y_axis=5, u_axis=1 | `ppo_ctl.plot_control_law(x_axis=2, y_axis=5, u_axis=1)` |
| 107 | `minilink.learning.reinforcement_learning.planner.ReinforcementLearningPlanner.solve` | ReinforcementLearningPlanner | 1 | n_timesteps=80000 | `planner.solve(n_timesteps=80000)` |
| 109 | `minilink.core.facades.plotting.SystemPlotting.plot_control_law` | NeuralPolicy | 1 | x_axis=2, y_axis=5, u_axis=0 | `ppo_ctl.plot_control_law(x_axis=2, y_axis=5, u_axis=0)` |
| 110 | `minilink.core.facades.plotting.SystemPlotting.plot_control_law` | NeuralPolicy | 1 | x_axis=2, y_axis=5, u_axis=1 | `ppo_ctl.plot_control_law(x_axis=2, y_axis=5, u_axis=1)` |
| 114 | `minilink.core.system.System.__matmul__` | NeuralPolicy | 1 | (operator) | |
| 116 | `minilink.core.facades.plotting.SystemPlotting.plot_diagram` | DiagramSystem | 1 | — | `cl_sys.plot_diagram()` |
| 118 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 1 | tf=10.0, dt=0.01 | `cl_sys.compute_trajectory(tf=10.0, dt=0.01)` |
| 119 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | traj=Trajectory | `cl_sys.plot_trajectory(traj)` |
| 122 | `minilink.core.facades.plotting.SystemPlotting.plot_cost` | DiagramSystem | 1 | cost=HoverCost, of=NormalizedDrone2D | `cl_sys.plot_cost(cost, of=plant)` |
| 124 | `minilink.planning.problems.PlanningProblem.evaluate` | PlanningProblem | 1 | controller=NeuralPolicy, dt=0.05, n_trials=100, key=1 | `problem.evaluate(ppo_ctl, dt=0.05, n_trials=100, key=1)` |
| 125 | `minilink.planning.evaluation.Evaluation.__str__` | Evaluation | 1 | (operator) | |
| 127 | `minilink.core.facades.animation.SystemAnimation.animate` | DiagramSystem | 1 | traj=Trajectory | `cl_sys.animate(traj)` |

Systems built: script subclass: NormalizedDrone2D ← Drone2D ×0; block: MLP (library) ×2; controller or observer: NeuralPolicy (library) ×1; other system: DiagramSystem (library) ×2.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: SampledCost ×1, Gaussian ×1, DelegatedParams ×5, ParamBranch ×137, ParamTree ×77, BoxInputSet ×2, BoxSet ×9, SingletonSet ×1, InputPort ×4, OutputPort ×5, VectorSignal ×12, DiagramOutputPort ×2; `core.compile`: CompiledCall ×1, CompiledMethod ×19, DiagramEvaluator ×2, DynamicEvaluator ×1; `graphical.animation`: Animator ×2, Arrow ×980, Box ×4, CustomLine ×4, Point ×4, MatplotlibRenderer ×2; `graphical.common`: Clip ×2, NoAxes ×1; `learning.reinforcement_learning`: PPO ×1, ValueFunction ×1, ReinforcementLearningPlanner ×1, ExplorationPolicy ×1, GaussianHead ×1; `optimization.optimizers`: Adam ×1; `planning`: RolloutEnvironment ×1, ProblemEvaluator ×1, PlanningProblem ×1, StepModel ×1; `simulation`: Simulator ×2; `simulation.solvers`: SciPySolverBackend ×2.

Attributes set on minilink objects (static): `cl_sys.name`, `plant.x0`, `self.inputs['u'].lower`, `self.inputs['u'].units`, `self.inputs['u'].upper`, `self.params['inertia']`, `self.params['mass']`, `self.state.lower`, `self.state.upper`, `self.thrust2weight`, `self.weight`.

<details><summary>Modules whose functions ran: 75 (3482 function-body lines); imported only: 61</summary>

Function-body lines executed / function-body statements: `blocks.neural` 36/38, `control.neural` 67/107, `core.assembly` 45/219, `core.backends` 37/61, `core.closed_loop` 67/226, `core.compile.compiler` 87/175, `core.compile.evaluators.base` 57/199, `core.compile.evaluators.compiled` 45/56, `core.compile.evaluators.diagram` 110/149, `core.compile.evaluators.dynamic` 9/27, `core.compile.evaluators.jacobian` 10/200, `core.compile.evaluators.stepping` 46/127, `core.compile.plan` 59/148, `core.costs` 58/277, `core.diagram` 32/78, `core.distributions` 74/154, `core.exports` 11/15, `core.facades.animation` 3/20, `core.facades.plotting` 13/54, `core.facades.simulation` 25/206, `core.kinematics` 9/70, `core.options` 7/8, `core.params` 225/382, `core.roles` 24/77, `core.sets` 38/205, `core.signals` 46/79, `core.system` 78/165, `core.topology` 32/55, `core.trajectory` 56/140, `core.wiring` 172/269, `dynamics.abstraction.mechanical` 44/77, `dynamics.catalog.aerial.drone` 59/112, `graphical.animation` 4/4, `graphical.animation.animator` 45/103, `graphical.animation.camera` 9/33, `graphical.animation.primitives` 65/271, `graphical.animation.renderers.matplotlib_renderer` 7/284, `graphical.animation.renderers.renderer` 2/26, `graphical.animation.renderers.timing` 10/11, `graphical.animation.visualization` 26/27, `graphical.common.animation_result` 6/35, `graphical.common.environment` 15/67, `graphical.common.labels` 5/11, `graphical.common.matplotlib_style` 5/18, `graphical.common.plot_result` 1/33, `graphical.common.show` 7/34, `graphical.diagrams.dot` 59/103, `graphical.diagrams.export` 9/16, `graphical.diagrams.topology` 44/112, `graphical.figure` 19/36, `graphical.figure_renderers.matplotlib` 69/162, `graphical.phase_plane.phase_plane` 13/125, `graphical.port_map` 83/164, `graphical.signals.signal_colors` 19/20, `graphical.signals.time_signals` 93/225, `learning.reinforcement_learning.algorithms.base` 12/13, `learning.reinforcement_learning.algorithms.ppo` 69/70, `learning.reinforcement_learning.collect` 58/84, `learning.reinforcement_learning.critics` 17/32, `learning.reinforcement_learning.planner` 114/205, `learning.reinforcement_learning.policy` 52/91, `optimization.optimizers.first_order` 36/178, `planning.environment` 96/148, `planning.evaluation` 76/144, `planning.evaluator` 248/497, `planning.planner` 6/78, `planning.problems` 175/455, `planning.results` 1/49, `planning.step_model` 41/191, `planning.step_problems` 4/162, `simulation.input_coercion` 19/66, `simulation.simulator` 90/132, `simulation.solver_warnings` 9/38, `simulation.solvers.scipy_ivp` 33/65, `simulation.time_grid` 30/52.

Imported only (no function ran): `minilink`, `blocks`, `blocks.routing`, `blocks.sources`, `catalog`, `control`, `core`, `core.compile.evaluators.discrete`, `core.compile.evaluators.static`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.facades.analysis`, `core.fields`, `core.inspect`, `core.reporting`, `core.shaping`, `dynamics`, `dynamics.abstraction.generalized_mechanical`, `dynamics.catalog.aerial`, `dynamics.catalog.aerial.plane`, `dynamics.catalog.aerial.rocket`, `graphical`, `graphical.animation.drawables`, `graphical.animation.renderers.matplotlib_frames`, `graphical.animation.renderers.meshcat_renderer`, `graphical.animation.renderers.plotly_renderer`, `graphical.animation.renderers.pygame_renderer`, `graphical.catalog`, `graphical.catalog.shapes`, `graphical.catalog.skins`, `graphical.common.plotly_style`, `graphical.diagrams`, `graphical.meshes`, `graphical.phase_plane`, `graphical.signals`, `learning`, `learning.reinforcement_learning`, `learning.reinforcement_learning.algorithms`, `learning.reinforcement_learning.algorithms.actor_critic`, `learning.reinforcement_learning.algorithms.reinforce`, `learning.reinforcement_learning.algorithms.sac`, `learning.reinforcement_learning.tabular`, `optimization`, `optimization.evaluators.program_evaluator`, `optimization.mathematical_program`, `optimization.optimizers.optimizer_backend`, `planning`, `planning.dynamic_programming.discretizer`, `planning.dynamic_programming.dp`, `planning.dynamic_programming.lookup_policy`, `planning.dynamic_programming.plotting`, `planning.dynamic_programming.progress`, `planning.plotting`, `planning.policies`, `simulation`, `simulation.sim_reporting`, `simulation.solvers.euler_fixed`, `simulation.solvers.rk4_fixed`, `simulation.solvers.solver`.

</details>

### `dynamic_programming/pendulum_value_iteration.ipynb` (GRO860)

Ran to the end: **yes**. Wall time 102.17 s plain, 170.66 s traced; 15 code cells.

Imports: minilink.CostFunction, minilink.DynamicProgrammingPlanner, minilink.Pendulum, minilink.PlanningProblem, minilink.StateSpaceGrid.

Options offered in comments (not run): line 72 `DynamicProgrammingPlanner(backend="jax")`.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 19 | `minilink.dynamics.catalog.pendulum.pendulum.Pendulum.__init__` | Pendulum | 1 | — | `Pendulum()` |
| 62 | `minilink.core.system.System.input_box` | Pendulum | 1 | (implicit) | |
| 62 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=Pendulum, cost=CustomCostFunction, U=BoxInputSet | `PlanningProblem(plant, cost=cost, U=plant.input_box)` |
| 67 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.__init__` | DynamicProgrammingPlanner | 1 | problem=PlanningProblem, x_grid=[201, 201], u_grid=[21], dt=0.05, tol=0.1, max_iterations=2000, out_of_bound_cost=500.0 | `DynamicProgrammingPlanner(     problem,     x_grid=(201, 201),     ...` |
| 78 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve` | DynamicProgrammingPlanner | 1 | verbose=true, record_history=true | `planner.solve(verbose=True,record_history=True)` |
| 80 | `minilink.planning.planner.Planner.controller` | DynamicProgrammingPlanner | 1 | (implicit) | |
| 82 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | DynamicProgrammingPlanner | 1 | jmax=500.0 | `planner.plot_cost_to_go(jmax=inf)` |
| 83 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | DynamicProgrammingPlanner | 1 | jmax=500.0, is_3d=true | `planner.plot_cost_to_go(jmax=inf, is_3d=True)` |
| 84 | `minilink.planning.planner.Planner.plot_control_law` | DynamicProgrammingPlanner | 1 | — | `planner.plot_control_law()` |
| 90 | `minilink.core.system.System.__matmul__` | LookupPolicy | 1 | (operator) | |
| 91 | `minilink.core.facades.plotting.SystemPlotting.plot_diagram` | DiagramSystem | 1 | — | `diagram.plot_diagram()` |
| 96 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 1 | tf=10.0, dt=0.01 | `diagram.compute_trajectory(tf=tf, dt=0.01)` |
| 97 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | — | `diagram.plot_trajectory()` |
| 99 | `minilink.core.facades.animation.SystemAnimation.animate` | DiagramSystem | 1 | — | `diagram.animate()` |
| 101 | `minilink.core.facades.plotting.DynamicPlotting.plot_phase_plane` | DiagramSystem | 1 | — | `diagram.plot_phase_plane()` |
| 104 | `minilink.core.facades.plotting.SystemPlotting.plot_cost` | DiagramSystem | 1 | cost=CustomCostFunction, of=Pendulum | `diagram.plot_cost(cost, of=plant)` |

Systems built: other system: DiagramSystem (library) ×1, LookupPolicy (library) ×1; catalog plant: Pendulum ×1.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: SampledCost ×1, GridField ×1, DelegatedParams ×5, ParamTree ×40412, BoxInputSet ×2, BoxSet ×6, SingletonSet ×1, InputPort ×2, OutputPort ×3, VectorSignal ×6, DiagramOutputPort ×1; `core.compile`: CompiledMethod ×19, DiagramEvaluator ×1; `graphical.animation`: Animator ×1, Circle ×6, Rod ×2, TorqueArrow ×335, MatplotlibRenderer ×1; `graphical.common`: Clip ×1, NoAxes ×1; `planning`: PlanningProblem ×1, StepModel ×1; `planning.dynamic_programming`: StateSpaceGrid ×1, DynamicProgrammingPlanner ×1, SweepLog ×1; `simulation`: Simulator ×1; `simulation.solvers`: SciPySolverBackend ×1.

Attributes set on minilink objects (static): `cost.Q[0, 0]`, `cost.Q[1, 1]`, `cost.R[0, 0]`, `cost.x_target`, `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.state.lower`, `plant.state.upper`, `plant.x0`, `self.EPS`, `self.Q`, `self.R`, `self.ontarget_check`, `self.x_target`.

<details><summary>Modules whose functions ran: 66 (2616 function-body lines); imported only: 45</summary>

Function-body lines executed / function-body statements: `core.assembly` 39/219, `core.backends` 10/61, `core.closed_loop` 67/226, `core.compile.compiler` 68/175, `core.compile.evaluators.base` 28/199, `core.compile.evaluators.compiled` 19/56, `core.compile.evaluators.diagram` 52/149, `core.compile.evaluators.jacobian` 8/200, `core.compile.evaluators.stepping` 24/127, `core.compile.plan` 59/148, `core.costs` 45/277, `core.diagram` 45/78, `core.exports` 11/15, `core.facades.animation` 5/20, `core.facades.plotting` 16/54, `core.facades.simulation` 23/206, `core.fields` 45/369, `core.kinematics` 9/70, `core.params` 93/382, `core.roles` 16/77, `core.sets` 43/205, `core.signals` 39/79, `core.system` 63/165, `core.topology` 32/55, `core.trajectory` 54/140, `core.wiring` 171/269, `dynamics.abstraction.mechanical` 49/77, `dynamics.catalog.pendulum.pendulum` 72/156, `graphical.animation` 4/4, `graphical.animation.animator` 51/103, `graphical.animation.camera` 27/33, `graphical.animation.primitives` 72/271, `graphical.animation.renderers.matplotlib_renderer` 7/284, `graphical.animation.renderers.renderer` 2/26, `graphical.animation.renderers.timing` 10/11, `graphical.animation.visualization` 26/27, `graphical.common.animation_result` 6/35, `graphical.common.environment` 15/67, `graphical.common.labels` 10/11, `graphical.common.matplotlib_style` 5/18, `graphical.common.plot_result` 1/33, `graphical.common.show` 7/34, `graphical.diagrams.dot` 59/103, `graphical.diagrams.export` 9/16, `graphical.diagrams.topology` 44/112, `graphical.figure` 19/36, `graphical.figure_renderers.matplotlib` 98/162, `graphical.phase_plane.phase_plane` 78/125, `graphical.signals.signal_colors` 17/20, `graphical.signals.time_signals` 88/225, `planning.dynamic_programming.discretizer` 116/250, `planning.dynamic_programming.dp` 144/302, `planning.dynamic_programming.lookup_policy` 39/51, `planning.dynamic_programming.plotting` 31/75, `planning.dynamic_programming.progress` 59/68, `planning.planner` 14/78, `planning.plotting` 19/108, `planning.problems` 123/455, `planning.results` 11/49, `planning.step_model` 53/191, `planning.step_problems` 1/162, `simulation.input_coercion` 5/66, `simulation.simulator` 83/132, `simulation.solver_warnings` 9/38, `simulation.solvers.scipy_ivp` 23/65, `simulation.time_grid` 26/52.

Imported only (no function ran): `minilink`, `blocks`, `blocks.routing`, `blocks.sources`, `catalog`, `core`, `core.compile.evaluators.discrete`, `core.compile.evaluators.dynamic`, `core.compile.evaluators.static`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.distributions`, `core.facades.analysis`, `core.inspect`, `core.options`, `core.reporting`, `core.shaping`, `dynamics`, `dynamics.catalog.pendulum`, `dynamics.catalog.pendulum.cartpole`, `dynamics.catalog.pendulum.double_pendulum`, `graphical`, `graphical.animation.drawables`, `graphical.animation.renderers.matplotlib_frames`, `graphical.animation.renderers.meshcat_renderer`, `graphical.animation.renderers.plotly_renderer`, `graphical.animation.renderers.pygame_renderer`, `graphical.catalog`, `graphical.catalog.shapes`, `graphical.common.plotly_style`, `graphical.diagrams`, `graphical.meshes`, `graphical.phase_plane`, `graphical.signals`, `planning`, `planning.evaluation`, `planning.evaluator`, `planning.policies`, `simulation`, `simulation.sim_reporting`, `simulation.solvers.euler_fixed`, `simulation.solvers.rk4_fixed`, `simulation.solvers.solver`.

</details>

### `dynamic_programming/grid_world_dynamic_programming.ipynb` (GRO860)

Ran to the end: **yes**. Wall time 18.39 s plain, 34.26 s traced; 15 code cells.

Imports: minilink.DynamicProgrammingPlanner, minilink.Pendulum, minilink.PlanningProblem, minilink.QuadraticCost.

Options offered in comments (not run): line 212 `DynamicProgrammingPlanner(backend="loop")`; line 213 `DynamicProgrammingPlanner(backend="jax")`.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 188 | `minilink.dynamics.catalog.pendulum.pendulum.Pendulum.__init__` | Pendulum | 1 | — | `Pendulum()` |
| 198 | `minilink.core.costs.QuadraticCost.from_system` | QuadraticCost | 1 | sys=Pendulum, x_bar=array[-3.141593, 0.0], Q=array[[1.0, 0.0], [0.0, 1.0]], R=array[[1.0]], S=array[[10.0, 0.0], [0.0, 10.0]] | `QuadraticCost.from_system(     plant,     x_bar=UPRIGHT,     Q=np.e...` |
| 205 | `minilink.core.system.System.input_box` | Pendulum | 1 | (implicit) | |
| 205 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=Pendulum, cost=QuadraticCost, U=BoxInputSet | `PlanningProblem(plant, cost=cost, U=plant.input_box)` |
| 207 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.__init__` | DynamicProgrammingPlanner | 1 | problem=PlanningProblem, x_grid=[101, 101], u_grid=[21], dt=0.05, tol=0.1, max_iterations=2000, out_of_bound_cost=500.0 | `DynamicProgrammingPlanner(     problem,     x_grid=(101, 101),     ...` |
| 218 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve` | DynamicProgrammingPlanner | 1 | verbose=true | `planner.solve(verbose=True)` |
| 221 | `minilink.planning.planner.Planner.cost_to_go` | DynamicProgrammingPlanner | 1 | x=array[0.0, 0.0] | `planner.cost_to_go(plant.x0)` |
| 222 | `minilink.planning.planner.Planner.cost_to_go` | DynamicProgrammingPlanner | 1 | x=array[-3.141593, 0.0] | `planner.cost_to_go(UPRIGHT)` |
| 224 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | DynamicProgrammingPlanner | 1 | jmax=500.0 | `planner.plot_cost_to_go(jmax=INF)` |
| 225 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | DynamicProgrammingPlanner | 1 | jmax=500.0, is_3d=true | `planner.plot_cost_to_go(jmax=INF, is_3d=True)` |
| 226 | `minilink.planning.planner.Planner.plot_control_law` | DynamicProgrammingPlanner | 1 | — | `planner.plot_control_law()` |
| 228 | `minilink.planning.planner.Planner.controller` | DynamicProgrammingPlanner | 1 | (implicit) | |
| 229 | `minilink.core.system.System.__matmul__` | LookupPolicy | 1 | (operator) | |
| 230 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 1 | tf=10.0, verbose=false | `diagram.compute_trajectory(tf=10.0, verbose=False)` |
| 231 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | traj=Trajectory | `diagram.plot_trajectory(trajectory)` |

Systems built: other system: DiagramSystem (library) ×1, LookupPolicy (library) ×1; catalog plant: Pendulum ×1.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: QuadraticCost ×1, SampledCost ×1, GridField ×1, DelegatedParams ×5, ParamTree ×10212, BoxInputSet ×2, BoxSet ×6, SingletonSet ×1, InputPort ×2, OutputPort ×3, VectorSignal ×6, DiagramOutputPort ×1; `core.compile`: CompiledMethod ×19, DiagramEvaluator ×1; `graphical.animation`: Circle ×3, Rod ×1; `planning`: PlanningProblem ×1, StepModel ×1; `planning.dynamic_programming`: StateSpaceGrid ×1, DynamicProgrammingPlanner ×1, SweepLog ×1; `simulation`: Simulator ×1; `simulation.solvers`: SciPySolverBackend ×1.

Attributes set on minilink objects (static): `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.state.lower`, `plant.state.upper`, `plant.x0`.

<details><summary>Modules whose functions ran: 51 (2135 function-body lines); imported only: 43</summary>

Function-body lines executed / function-body statements: `core.assembly` 39/219, `core.backends` 10/61, `core.closed_loop` 67/226, `core.compile.compiler` 68/175, `core.compile.evaluators.base` 28/199, `core.compile.evaluators.compiled` 19/56, `core.compile.evaluators.diagram` 52/149, `core.compile.evaluators.jacobian` 8/200, `core.compile.evaluators.stepping` 24/127, `core.compile.plan` 59/148, `core.costs` 64/277, `core.diagram` 32/78, `core.exports` 11/15, `core.facades.plotting` 6/54, `core.facades.simulation` 14/206, `core.fields` 65/369, `core.params` 93/382, `core.roles` 16/77, `core.sets` 43/205, `core.signals` 39/79, `core.system` 60/165, `core.topology` 32/55, `core.trajectory` 38/140, `core.wiring` 140/269, `dynamics.abstraction.mechanical` 49/77, `dynamics.catalog.pendulum.pendulum` 61/156, `graphical.animation.primitives` 13/271, `graphical.common.environment` 15/67, `graphical.common.labels` 10/11, `graphical.common.matplotlib_style` 5/18, `graphical.common.show` 7/34, `graphical.figure` 19/36, `graphical.figure_renderers.matplotlib` 78/162, `graphical.signals.signal_colors` 17/20, `graphical.signals.time_signals` 86/225, `planning.dynamic_programming.discretizer` 116/250, `planning.dynamic_programming.dp` 144/302, `planning.dynamic_programming.lookup_policy` 39/51, `planning.dynamic_programming.plotting` 31/75, `planning.dynamic_programming.progress` 58/68, `planning.planner` 20/78, `planning.plotting` 19/108, `planning.problems` 123/455, `planning.results` 11/49, `planning.step_model` 53/191, `planning.step_problems` 1/162, `simulation.input_coercion` 5/66, `simulation.simulator` 83/132, `simulation.solver_warnings` 9/38, `simulation.solvers.scipy_ivp` 23/65, `simulation.time_grid` 13/52.

Imported only (no function ran): `minilink`, `blocks`, `blocks.routing`, `blocks.sources`, `catalog`, `core`, `core.compile.evaluators.discrete`, `core.compile.evaluators.dynamic`, `core.compile.evaluators.static`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.distributions`, `core.facades.analysis`, `core.facades.animation`, `core.inspect`, `core.kinematics`, `core.options`, `core.reporting`, `core.shaping`, `dynamics`, `dynamics.catalog.pendulum`, `dynamics.catalog.pendulum.cartpole`, `dynamics.catalog.pendulum.double_pendulum`, `graphical`, `graphical.animation`, `graphical.catalog`, `graphical.catalog.shapes`, `graphical.common.animation_result`, `graphical.common.plot_result`, `graphical.phase_plane`, `graphical.phase_plane.phase_plane`, `graphical.signals`, `planning`, `planning.evaluation`, `planning.evaluator`, `planning.policies`, `simulation`, `simulation.sim_reporting`, `simulation.solvers.euler_fixed`, `simulation.solvers.rk4_fixed`, `simulation.solvers.solver`.

</details>

### `dynamic_programming/pendulum_value_iteration_vs_lqr.ipynb` (GRO860)

Ran to the end: **yes**. Wall time 85.03 s plain, 146.74 s traced; 19 code cells.

Imports: minilink.DynamicProgrammingPlanner, minilink.LQRPlanner, minilink.Pendulum, minilink.PlanningProblem, minilink.QuadraticCost.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 30 | `minilink.dynamics.catalog.pendulum.pendulum.Pendulum.__init__` | Pendulum | 1 | — | `Pendulum()` |
| 39 | `minilink.core.costs.QuadraticCost.from_system` | QuadraticCost | 1 | sys=Pendulum, x_bar=array[-3.141593, 0.0], Q=array[[1.0, 0.0], [0.0, 1.0]], R=array[[1.0]] | `QuadraticCost.from_system(plant, x_bar=UPRIGHT, Q=Q, R=R)` |
| 41 | `minilink.core.system.System.input_box` | Pendulum | 1 | (implicit) | |
| 41 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=Pendulum, cost=QuadraticCost, U=BoxInputSet | `PlanningProblem(plant, cost=cost, U=plant.input_box)` |
| 43 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.__init__` | DynamicProgrammingPlanner | 1 | problem=PlanningProblem, x_grid=[201, 201], u_grid=[21], dt=0.05, tol=0.1, max_iterations=2000, out_of_bound_cost=500.0 | `DynamicProgrammingPlanner(     problem,     x_grid=X_GRID,     u_gr...` |
| 53 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve` | DynamicProgrammingPlanner | 1 | verbose=true | `planner.solve(verbose=True)` |
| 56 | `minilink.planning.dynamic_programming.lqr.LQRPlanner.__init__` | LQRPlanner | 1 | problem=PlanningProblem | `LQRPlanner(problem)` |
| 56 | `minilink.planning.dynamic_programming.lqr.LQRPlanner.solve` | LQRPlanner | 1 | — | `LQRPlanner(problem).solve()` |
| 58 | `minilink.planning.dynamic_programming.lqr.RiccatiRecord.__str__` | RiccatiRecord | 1 | (operator) | |
| 60 | `minilink.planning.problems.PlanningProblem.compare` | PlanningProblem | 1 | VI=PlanningSolution, LQR=PlanningSolution, dt=0.05, episode_length=10.0 | `problem.compare(VI=sol_vi, LQR=sol_lqr, dt=DT, episode_length=TF)` |
| 61 | `minilink.planning.comparison.Comparison.__str__` | Comparison | 1 | (operator) | |
| 63 | `minilink.planning.comparison.Comparison.plot_control_law` | Comparison | 1 | — | `race.plot_control_law()` |
| 65 | `minilink.planning.comparison.Comparison.plot_cost_to_go` | Comparison | 1 | jmax=500.0 | `race.plot_cost_to_go(jmax=INF)` |
| 70 | `minilink.core.system.System.__matmul__` | LookupPolicy | 1 | (operator) | |
| 72 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 1 | tf=10.0, n_samples=201, solver='euler' | `cl_vi.compute_trajectory(tf=TF, n_samples=n_samples, solver="euler")` |
| 74 | `minilink.core.system.System.__matmul__` | StateFeedback | 1 | (operator) | |
| 76 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 1 | tf=10.0, n_samples=201, solver='euler' | `cl_lqr.compute_trajectory(tf=TF, n_samples=n_samples, solver="euler")` |
| 78 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | traj=Trajectory | `cl_vi.plot_trajectory(traj_vi)` |
| 80 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | traj=Trajectory | `cl_lqr.plot_trajectory(traj_lqr)` |
| 82 | `minilink.core.facades.animation.SystemAnimation.animate` | DiagramSystem | 1 | traj=Trajectory | `cl_vi.animate(traj_vi)` |
| 84 | `minilink.core.facades.animation.SystemAnimation.animate` | DiagramSystem | 1 | traj=Trajectory | `cl_lqr.animate(traj_lqr)` |
| 86 | `minilink.core.facades.plotting.DynamicPlotting.plot_phase_plane` | Pendulum | 1 | traj=Trajectory | `plant.plot_phase_plane(traj_vi)` |
| 88 | `minilink.core.facades.plotting.DynamicPlotting.plot_phase_plane` | Pendulum | 1 | traj=Trajectory | `plant.plot_phase_plane(traj_lqr)` |
| 90 | `minilink.core.facades.plotting.SystemPlotting.plot_cost` | DiagramSystem | 1 | cost=QuadraticCost, of=Pendulum, traj=Trajectory | `cl_vi.plot_cost(cost, of=plant, traj=traj_vi)` |
| 92 | `minilink.core.facades.plotting.SystemPlotting.plot_cost` | DiagramSystem | 1 | cost=QuadraticCost, of=Pendulum, traj=Trajectory | `cl_lqr.plot_cost(cost, of=plant, traj=traj_lqr)` |

Systems built: controller or observer: StateFeedback (library) ×1; other system: DiagramSystem (library) ×4, LinearizedSystem (library) ×1, LookupPolicy (library) ×1; catalog plant: Pendulum ×1.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: QuadraticCost ×1, SampledCost ×1, GridField ×1, QuadraticField ×1, DelegatedParams ×5, ParamBranch ×251, ParamTree ×40533, BoxInputSet ×2, BoxSet ×10, SingletonSet ×1, InputPort ×8, OutputPort ×6, VectorSignal ×20, DiagramOutputPort ×4; `core.compile`: CompiledCall ×2, CompiledMethod ×19, DiagramEvaluator ×4, DynamicEvaluator ×5; `graphical.animation`: Animator ×2, Circle ×18, Rod ×6, TorqueArrow ×402, MatplotlibRenderer ×2; `graphical.common`: Clip ×2, NoAxes ×2; `planning`: ProblemEvaluator ×2, PlanningProblem ×1, StepModel ×1; `planning.dynamic_programming`: StateSpaceGrid ×1, DynamicProgrammingPlanner ×1, LQRPlanner ×1, SweepLog ×1; `simulation`: Simulator ×2; `simulation.solvers`: EulerFixedStepSolverBackend ×2.

Attributes set on minilink objects (static): `cl_lqr.name`, `cl_vi.name`, `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.state.lower`, `plant.state.upper`, `plant.x0`.

<details><summary>Modules whose functions ran: 75 (3805 function-body lines); imported only: 46</summary>

Function-body lines executed / function-body statements: `analysis.derivatives` 23/32, `analysis.linearization` 144/268, `analysis.riccati` 6/35, `control.state` 17/119, `core.assembly` 40/219, `core.backends` 34/61, `core.closed_loop` 69/226, `core.compile.compiler` 88/175, `core.compile.evaluators.base` 81/199, `core.compile.evaluators.compiled` 45/56, `core.compile.evaluators.diagram` 111/149, `core.compile.evaluators.dynamic` 23/27, `core.compile.evaluators.jacobian` 75/200, `core.compile.evaluators.stepping` 54/127, `core.compile.plan` 65/148, `core.costs` 78/277, `core.diagram` 32/78, `core.exports` 11/15, `core.facades.animation` 3/20, `core.facades.plotting` 14/54, `core.facades.simulation` 23/206, `core.fields` 91/369, `core.kinematics` 9/70, `core.options` 1/8, `core.params` 202/382, `core.roles` 24/77, `core.sets` 45/205, `core.signals` 46/79, `core.system` 78/165, `core.topology` 32/55, `core.trajectory` 69/140, `core.wiring` 175/269, `dynamics.abstraction.mechanical` 49/77, `dynamics.abstraction.state_space` 39/189, `dynamics.catalog.pendulum.pendulum` 72/156, `graphical.animation` 4/4, `graphical.animation.animator` 51/103, `graphical.animation.camera` 27/33, `graphical.animation.primitives` 72/271, `graphical.animation.renderers.matplotlib_renderer` 7/284, `graphical.animation.renderers.renderer` 2/26, `graphical.animation.renderers.timing` 10/11, `graphical.animation.visualization` 26/27, `graphical.common.animation_result` 6/35, `graphical.common.environment` 15/67, `graphical.common.labels` 10/11, `graphical.common.matplotlib_style` 5/18, `graphical.common.plot_result` 1/33, `graphical.common.show` 7/34, `graphical.figure` 22/36, `graphical.figure_renderers.matplotlib` 89/162, `graphical.phase_plane.phase_plane` 78/125, `graphical.port_map` 96/164, `graphical.signals.signal_colors` 17/20, `graphical.signals.time_signals` 88/225, `planning.comparison` 99/221, `planning.dynamic_programming.discretizer` 112/250, `planning.dynamic_programming.dp` 141/302, `planning.dynamic_programming.lookup_policy` 39/51, `planning.dynamic_programming.lqr` 54/83, `planning.dynamic_programming.progress` 58/68, `planning.evaluation` 69/144, `planning.evaluator` 239/497, `planning.planner` 10/78, `planning.plotting` 45/108, `planning.problems` 136/455, `planning.results` 7/49, `planning.step_model` 53/191, `planning.step_problems` 1/162, `simulation.input_coercion` 5/66, `simulation.simulator` 84/132, `simulation.solver_warnings` 9/38, `simulation.solvers.euler_fixed` 10/20, `simulation.solvers.solver` 16/38, `simulation.time_grid` 17/52.

Imported only (no function ran): `minilink`, `analysis`, `analysis.structural`, `blocks`, `blocks.routing`, `blocks.sources`, `catalog`, `control`, `control.design`, `core`, `core.compile.evaluators.discrete`, `core.compile.evaluators.static`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.distributions`, `core.facades.analysis`, `core.inspect`, `core.reporting`, `core.shaping`, `dynamics`, `dynamics.catalog.pendulum`, `dynamics.catalog.pendulum.cartpole`, `dynamics.catalog.pendulum.double_pendulum`, `graphical`, `graphical.animation.drawables`, `graphical.animation.renderers.matplotlib_frames`, `graphical.animation.renderers.meshcat_renderer`, `graphical.animation.renderers.plotly_renderer`, `graphical.animation.renderers.pygame_renderer`, `graphical.catalog`, `graphical.catalog.shapes`, `graphical.common.plotly_style`, `graphical.control`, `graphical.control.style`, `graphical.meshes`, `graphical.phase_plane`, `graphical.signals`, `planning`, `planning.dynamic_programming.plotting`, `planning.policies`, `simulation`, `simulation.sim_reporting`, `simulation.solvers.rk4_fixed`, `simulation.solvers.scipy_ivp`.

</details>

### `optimal_control/cartpole_lqr.ipynb` (GRO860)

Ran to the end: **yes**. Wall time 30.56 s plain, 122.1 s traced; 18 code cells.

Imports: minilink.CartPole, minilink.LQRPlanner, minilink.PlanningProblem, minilink.QuadraticCost, minilink.SingletonSet, minilink.TrajectoryOptimizationPlanner, minilink.TrajectorySource, minilink.control.lqr_gain_schedule, minilink.linearize, minilink.lqr, minilink.lqr_finite_horizon, minilink.lqr_trajectory.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 34 | `minilink.dynamics.catalog.pendulum.cartpole.CartPole.__init__` | CartPole | 1 | — | `CartPole()` |
| 36 | `minilink.analysis.linearization.linearize` |  | 1 | sys=CartPole, x_bar=array[0.0, 3.141593, 0.0, 0.0], u_bar=array[0.0] | `linearize(plant, x_bar=X_BAR, u_bar=U_BAR)` |
| 37 | `minilink.dynamics.abstraction.state_space.ConstantMatrices.A` | LinearizedSystem | 1 | — | `lti.A()` |
| 37 | `minilink.dynamics.abstraction.state_space.ConstantMatrices.B` | LinearizedSystem | 1 | — | `lti.B()` |
| 43 | `minilink.control.design.lqr` |  | 1 | sys=LinearizedSystem, Q=array(4, 4), R=array[[1.0]] | `lqr(lti, Q, R)` |
| 44 | `minilink.core.params.own_params.<locals>.get` | StateFeedback | 1 | (implicit) | |
| 51 | `minilink.dynamics.catalog.pendulum.cartpole.CartPole.__init__` | CartPole | 12 | — | `CartPole()` |
| 53 | `minilink.core.system.System.__matmul__` | StateFeedback | 12 | (operator) | |
| 54 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 12 | tf=10.0, verbose=false | `loop.compute_trajectory(tf=tf, verbose=False)` |
| 66 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 3 | traj=Trajectory, signals=["x", "u"] | `loop.plot_trajectory(traj, signals=("x", "u"))` |
| 68 | `minilink.core.facades.animation.SystemAnimation.animate` | DiagramSystem | 1 | traj=Trajectory | `loop.animate(traj)` |
| 72 | `minilink.control.design.lqr_finite_horizon` |  | 1 | sys=LinearizedSystem, Q=array(4, 4), R=array[[1.0]], S_f=array(4, 4), horizon=10.0 | `lqr_finite_horizon(lti, Q, R, S_F, TF)` |
| 73 | `minilink.control.state.TimeVaryingFeedback.plot_gain_schedule` | TimeVaryingFeedback | 1 | — | `ctl_fin.plot_gain_schedule()` |
| 77 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 3 | traj=Trajectory, signals=["x", "u"] | `loop.plot_trajectory(traj, signals=("x", "u"))` |
| 79 | `minilink.core.costs.QuadraticCost.from_system` | QuadraticCost | 1 | sys=CartPole, x_bar=array[0.0, 3.141593, 0.0, 0.0], u_bar=array[0.0], Q=array(4, 4), R=array[[1.0]] | `QuadraticCost.from_system(plant, x_bar=X_BAR, u_bar=U_BAR, Q=Q, R=R)` |
| 85 | `minilink.core.facades.simulation.SystemSimulation.compute_cost` | DiagramSystem | 3 | cost=QuadraticCost, of=CartPole, traj=Trajectory | `loop_inf.compute_cost(cost, of=plant_inf, traj=traj_inf)` |
| 86 | `minilink.core.facades.simulation.SystemSimulation.compute_cost` | DiagramSystem | 3 | cost=QuadraticCost, of=CartPole, traj=Trajectory | `loop_fin.compute_cost(cost, of=plant_fin, traj=traj_fin)` |
| 89 | `minilink.core.system.System.input_box` | CartPole | 1 | (implicit) | |
| 89 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=CartPole, x0=[0.5, 3.441592653589793, 0.0, 0.0], cost=QuadraticCost, horizon='inf', U=BoxInputSet | `PlanningProblem(plant, x0=X0_LIST[0], cost=cost, horizon=np.inf, U=...` |
| 90 | `minilink.core.system.System.input_box` | CartPole | 1 | (implicit) | |
| 90 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=CartPole, x0=[0.5, 3.441592653589793, 0.0, 0.0], cost=QuadraticCost, horizon=10.0, U=BoxInputSet | `PlanningProblem(plant, x0=X0_LIST[0], cost=cost, horizon=TF, U=plan...` |
| 92 | `minilink.planning.dynamic_programming.lqr.LQRPlanner.__init__` | LQRPlanner | 2 | problem=PlanningProblem | `LQRPlanner(infinite)` |
| 92 | `minilink.planning.dynamic_programming.lqr.LQRPlanner.solve` | LQRPlanner | 2 | — | `LQRPlanner(infinite).solve()` |
| 92 | `minilink.planning.problems.PlanningProblem.compare` | PlanningProblem | 1 | infinite=PlanningSolution, finite=PlanningSolution | `finite.compare(infinite=LQRPlanner(infinite).solve(), finite=LQRPla...` |
| 93 | `minilink.planning.comparison.Comparison.__str__` | Comparison | 1 | (operator) | |
| 95 | `minilink.planning.comparison.Comparison.plot_control_law` | Comparison | 1 | x_axis=1, y_axis=3, bounds=[[2.141592653589793, 4.141592653589793], [-3.0, 3.0]] | `race.plot_control_law(x_axis=1, y_axis=3, bounds=((np.pi - 1.0, np....` |
| 97 | `minilink.planning.comparison.Comparison.plot_cost_to_go` | Comparison | 1 | x_axis=1, y_axis=3, bounds=[[2.141592653589793, 4.141592653589793], [-3.0, 3.0]] | `race.plot_cost_to_go(x_axis=1, y_axis=3, bounds=((np.pi - 1.0, np.p...` |
| 99 | `minilink.core.fields.Field.__call__` | QuadraticField | 3 | (operator) | |
| 99 | `minilink.planning.comparison.Comparison.__getitem__` | Comparison | 3 | (operator) | |
| 104 | `minilink.dynamics.catalog.pendulum.cartpole.CartPole.__init__` | CartPole | 1 | — | `CartPole()` |
| 108 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=CartPole, horizon=4.0, x0=array[0.0, 0.0, 0.0, 0.0], Xf=SingletonSet, cost=QuadraticCost, X=BoxSet, U=BoxInputSet | `PlanningProblem(     plant,     horizon=4.0,     x0=X_START,     Xf...` |
| 112 | `minilink.core.sets.SingletonSet.__init__` | SingletonSet | 1 | point=array[0.0, 3.141593, 0.0, 0.0] | `SingletonSet(X_BAR)` |
| 113 | `minilink.core.costs.QuadraticCost.from_system` | QuadraticCost | 1 | sys=CartPole, Q=array(4, 4), R=array[[0.01]], x_bar=array[0.0, 3.141593, 0.0, 0.0] | `QuadraticCost.from_system(plant, Q=np.diag([1.0, 1.0, 0.0, 0.0]), R...` |
| 114 | `minilink.core.signals.VectorSignal.box` | VectorSignal | 1 | (implicit) | |
| 114 | `minilink.core.system.System.input_box` | CartPole | 1 | (implicit) | |
| 116 | `minilink.planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.__init__` | TrajectoryOptimizationPlanner | 1 | problem=PlanningProblem, n_steps=40, transcription='direct_collocation', backend='jax', method='slsqp' | `TrajectoryOptimizationPlanner(     swing_up, n_steps=40, transcript...` |
| 119 | `minilink.planning.trajectory_optimization.planner.TrajectoryOptimizationPlanner.solve` | TrajectoryOptimizationPlanner | 1 | — | `planner.solve()` |
| 120 | `minilink.planning.planner.Planner.plot_trajectory` | TrajectoryOptimizationPlanner | 1 | — | `planner.plot_trajectory()` |
| 122 | `minilink.control.design.lqr_trajectory` |  | 1 | sys=CartPole, trajectory=Trajectory, Q=array(4, 4), R=array[[1.0]] | `lqr_trajectory(plant, reference, Q, R)` |
| 123 | `minilink.control.state.TrajectoryFeedback.plot_gain_schedule` | TrajectoryFeedback | 1 | — | `ctl_traj.plot_gain_schedule()` |
| 127 | `minilink.blocks.sources.TrajectorySource.__init__` | TrajectorySource | 1 | t=array(41,), values=array(1, 41) | `TrajectorySource(reference.t, reference.u)` |
| 127 | `minilink.core.system.System.__rshift__` | TrajectorySource | 1 | (operator) | |
| 128 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 1 | tf=8.0, verbose=false | `replay.compute_trajectory(tf=8.0, verbose=False)` |
| 129 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | — | `replay.plot_trajectory()` |
| 132 | `minilink.core.system.System.__matmul__` | TrajectoryFeedback | 1 | (operator) | |
| 133 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 1 | tf=8.0, verbose=false | `loop.compute_trajectory(tf=8.0, verbose=False)` |
| 134 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | — | `loop.plot_trajectory()` |
| 135 | `minilink.core.facades.animation.SystemAnimation.animate` | DiagramSystem | 1 | — | `loop.animate()` |

Systems built: block: TrajectorySource ×2; controller or observer: StateFeedback (library) ×2, TimeVaryingFeedback (library) ×2, TrajectoryFeedback (library) ×1; other system: DiagramSystem (library) ×16, LinearizedSystem (library) ×3; catalog plant: CartPole ×14.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: QuadraticCost ×2, QuadraticField ×2, DelegatedParams ×5, ParamBranch ×384, ParamTree ×325, BoxInputSet ×3, BoxSet ×13, SingletonSet ×4, InputPort ×43, OutputPort ×41, VectorSignal ×88, DiagramOutputPort ×16; `core.compile`: CompiledCall ×3, CompiledMethod ×19, DiagramEvaluator ×16, DynamicEvaluator ×98; `graphical.animation`: Animator ×2, Arrow ×545, Box ×18, Circle ×72, CustomLine ×18, Rod ×18, MatplotlibRenderer ×2; `graphical.common`: Clip ×2, NoAxes ×2; `optimization`: Optimizer ×1; `optimization.evaluators`: JaxMathematicalProgramEvaluator ×1; `optimization.optimizers`: ScipyMinimizeOptimizer ×1; `planning`: ProblemEvaluator ×2, PlanningProblem ×3; `planning.dynamic_programming`: LQRPlanner ×2; `planning.trajectory_optimization`: DirectCollocationTranscription ×1, TrajectoryOptimizationPlanner ×1; `simulation`: Simulator ×14; `simulation.solvers`: SciPySolverBackend ×14.

Attributes set on minilink objects (static): `plant.inputs['u'].lower[0]`, `plant.inputs['u'].upper[0]`, `plant.x0`.

<details><summary>Modules whose functions ran: 83 (4076 function-body lines); imported only: 47</summary>

Function-body lines executed / function-body statements: `analysis.derivatives` 23/32, `analysis.linearization` 150/268, `analysis.riccati` 34/35, `blocks.sources` 21/139, `control.design` 72/126, `control.state` 83/119, `core.assembly` 45/219, `core.backends` 35/61, `core.closed_loop` 69/226, `core.compile.compiler` 89/175, `core.compile.evaluators.base` 67/199, `core.compile.evaluators.compiled` 46/56, `core.compile.evaluators.diagram` 110/149, `core.compile.evaluators.dynamic` 23/27, `core.compile.evaluators.jacobian` 75/200, `core.compile.evaluators.stepping` 34/127, `core.compile.plan` 65/148, `core.costs` 47/277, `core.diagram` 32/78, `core.exports` 11/15, `core.facades.animation` 5/20, `core.facades.plotting` 9/54, `core.facades.simulation` 29/206, `core.fields` 34/369, `core.kinematics` 17/70, `core.operators` 30/91, `core.options` 1/8, `core.params` 223/382, `core.reporting` 2/14, `core.roles` 24/77, `core.sets` 39/205, `core.signals` 46/79, `core.system` 85/165, `core.topology` 32/55, `core.trajectory` 95/140, `core.wiring` 176/269, `dynamics.abstraction.mechanical` 44/77, `dynamics.abstraction.state_space` 52/189, `dynamics.catalog.pendulum.cartpole` 94/190, `graphical.animation` 4/4, `graphical.animation.animator` 45/103, `graphical.animation.camera` 8/33, `graphical.animation.primitives` 69/271, `graphical.animation.renderers.matplotlib_renderer` 7/284, `graphical.animation.renderers.renderer` 2/26, `graphical.animation.renderers.timing` 10/11, `graphical.animation.visualization` 26/27, `graphical.common.animation_result` 6/35, `graphical.common.environment` 15/67, `graphical.common.labels` 10/11, `graphical.common.matplotlib_style` 5/18, `graphical.common.plot_result` 1/33, `graphical.common.show` 7/34, `graphical.figure` 22/36, `graphical.figure_renderers.matplotlib` 80/162, `graphical.phase_plane.phase_plane` 13/125, `graphical.port_map` 89/164, `graphical.signals.signal_colors` 19/20, `graphical.signals.time_signals` 93/225, `optimization.evaluators.compiler` 6/9, `optimization.evaluators.jax_evaluator` 85/123, `optimization.evaluators.program_evaluator` 56/97, `optimization.mathematical_program` 32/96, `optimization.optimizer` 66/205, `optimization.optimizers.optimizer_backend` 8/13, `optimization.optimizers.scipy_minimize` 13/28, `planning.comparison` 101/221, `planning.dynamic_programming.lqr` 60/83, `planning.evaluation` 70/144, `planning.evaluator` 237/497, `planning.initial_guess` 36/45, `planning.planner` 26/78, `planning.plotting` 43/108, `planning.problems` 144/455, `planning.results` 10/49, `planning.trajectory_optimization.direct_collocation` 111/195, `planning.trajectory_optimization.planner` 86/200, `planning.trajectory_optimization.transcription` 52/67, `simulation.input_coercion` 5/66, `simulation.simulator` 85/132, `simulation.solver_warnings` 9/38, `simulation.solvers.scipy_ivp` 23/65, `simulation.time_grid` 13/52.

Imported only (no function ran): `minilink`, `analysis`, `analysis.structural`, `blocks`, `blocks.routing`, `catalog`, `control`, `core`, `core.compile.evaluators.discrete`, `core.compile.evaluators.static`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.distributions`, `core.facades.analysis`, `core.inspect`, `core.shaping`, `dynamics`, `dynamics.catalog.pendulum`, `dynamics.catalog.pendulum.double_pendulum`, `dynamics.catalog.pendulum.pendulum`, `graphical`, `graphical.animation.drawables`, `graphical.animation.renderers.matplotlib_frames`, `graphical.animation.renderers.meshcat_renderer`, `graphical.animation.renderers.plotly_renderer`, `graphical.animation.renderers.pygame_renderer`, `graphical.catalog`, `graphical.catalog.shapes`, `graphical.common.plotly_style`, `graphical.control`, `graphical.control.style`, `graphical.meshes`, `graphical.phase_plane`, `graphical.signals`, `optimization`, `planning`, `planning.dynamic_programming.plotting`, `planning.policies`, `planning.step_model`, `planning.step_problems`, `simulation`, `simulation.sim_reporting`, `simulation.solvers.euler_fixed`, `simulation.solvers.rk4_fixed`, `simulation.solvers.solver`.

</details>

### `dynamic_programming/double_integrator_minimum_time.ipynb` (GRO860)

Ran to the end: **yes**. Wall time 9.5 s plain, 12.12 s traced; 9 code cells.

Imports: minilink.DoubleIntegrator, minilink.DynamicProgrammingPlanner, minilink.PlanningProblem, minilink.TimeCost.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 20 | `minilink.dynamics.catalog.equations.integrators.DoubleIntegrator.__init__` | DoubleIntegrator | 1 | — | `DoubleIntegrator()` |
| 27 | `minilink.core.costs.TimeCost.from_system` | TimeCost | 1 | sys=DoubleIntegrator, radius=0.1 | `TimeCost.from_system(plant, radius=EPS)` |
| 28 | `minilink.core.system.System.input_box` | DoubleIntegrator | 1 | (implicit) | |
| 28 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=DoubleIntegrator, cost=TimeCost, U=BoxInputSet | `PlanningProblem(plant, cost=cost, U=plant.input_box)` |
| 30 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.__init__` | DynamicProgrammingPlanner | 1 | problem=PlanningProblem, x_grid=[201, 201], u_grid=[3], dt=0.05, gamma=1.0, tol=0.001, max_iterations=1000, out_of_bound_cost=10.0 | `DynamicProgrammingPlanner(     problem,     x_grid=X_GRID,     u_gr...` |
| 40 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve` | DynamicProgrammingPlanner | 1 | verbose=true | `planner.solve(verbose=True)` |
| 42 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | DynamicProgrammingPlanner | 1 | jmax=10.0 | `planner.plot_cost_to_go(jmax=INF)` |
| 43 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | DynamicProgrammingPlanner | 1 | jmax=10.0, is_3d=true | `planner.plot_cost_to_go(jmax=INF, is_3d=True)` |
| 44 | `minilink.planning.planner.Planner.plot_control_law` | DynamicProgrammingPlanner | 1 | — | `planner.plot_control_law()` |
| 45 | `minilink.planning.planner.Planner.cost_to_go` | DynamicProgrammingPlanner | 1 | x=array[1.2, 0.0] | `planner.cost_to_go(X0)` |
| 48 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve_steps` | DynamicProgrammingPlanner | 2 | n_steps∈{25, 250}, verbose=true | `planner.solve_steps(n_sweeps, verbose=True)` |
| 49 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | DynamicProgrammingPlanner | 2 | jmax=10.0, title∈{'J after 25 sweeps (horizon 1.25 s)', 'J after 250 sweeps (horizon 12.50 s)'} | `planner.plot_cost_to_go(jmax=INF, title=f"J after {n_sweeps} sweeps...` |
| 50 | `minilink.planning.planner.Planner.plot_control_law` | DynamicProgrammingPlanner | 2 | — | `planner.plot_control_law()` |
| 52 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve` | DynamicProgrammingPlanner | 1 | verbose=true | `planner.solve(verbose=True)` |
| 53 | `minilink.planning.planner.Planner.controller` | DynamicProgrammingPlanner | 1 | (implicit) | |
| 54 | `minilink.core.system.System.__matmul__` | LookupPolicy | 1 | (operator) | |
| 56 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 1 | tf=6.0, n_samples=121, solver='euler' | `loop.compute_trajectory(tf=6.0, n_samples=int(6.0 / DT) + 1, solver...` |
| 57 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | traj=Trajectory | `loop.plot_trajectory(traj)` |
| 58 | `minilink.planning.planner.Planner.plot_control_law` | DynamicProgrammingPlanner | 1 | trajectory=Trajectory | `planner.plot_control_law(trajectory=traj)` |
| 62 | `minilink.planning.planner.Planner.cost_to_go` | DynamicProgrammingPlanner | 1 | x=array[1.2, 0.0] | `planner.cost_to_go(X0)` |
| 70 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.interpolate` | StateSpaceGrid | 1 | values=array(40401,), queries=array(121203, 2) | `grid.interpolate(J, x_next.reshape(-1, grid.n))` |
| 71 | `minilink.core.costs.TimeCost.g` | TimeCost | 40401 | x=array(2,) (varies), u=array[0.0] | `cost.g(x, np.zeros(1))` |
| 82 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.plot_cost_to_go` | StateSpaceGrid | 1 | values=array(40401,), vmax=0.05, title='\|Bellman residual\| of $J^*$' | `grid.plot_cost_to_go(np.abs(residual), vmax=DT, title="\|Bellman re...` |

Systems built: other system: DiagramSystem (library) ×1, LookupPolicy (library) ×4; catalog plant: DoubleIntegrator ×1.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: SampledCost ×1, TimeCost ×1, GridField ×4, DelegatedParams ×5, ParamTree ×161626, BoxInputSet ×5, BoxSet ×12, SingletonSet ×1, InputPort ×5, OutputPort ×6, VectorSignal ×9, DiagramOutputPort ×1; `core.compile`: CompiledMethod ×19, DiagramEvaluator ×1; `planning`: PlanningProblem ×1, StepModel ×1; `planning.dynamic_programming`: StateSpaceGrid ×1, DynamicProgrammingPlanner ×1, SweepLog ×4; `simulation`: Simulator ×1; `simulation.solvers`: EulerFixedStepSolverBackend ×1.

Attributes set on minilink objects (static): `Q[~grid.x_next_ok]`, `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.state.lower[:]`, `plant.state.upper[:]`, `plant.x0`.

<details><summary>Modules whose functions ran: 51 (2083 function-body lines); imported only: 39</summary>

Function-body lines executed / function-body statements: `core.assembly` 41/219, `core.backends` 10/61, `core.closed_loop` 67/226, `core.compile.compiler` 68/175, `core.compile.evaluators.base` 50/199, `core.compile.evaluators.compiled` 19/56, `core.compile.evaluators.diagram` 52/149, `core.compile.evaluators.jacobian` 8/200, `core.compile.evaluators.stepping` 38/127, `core.compile.plan` 59/148, `core.costs` 42/277, `core.diagram` 32/78, `core.exports` 11/15, `core.facades.plotting` 6/54, `core.facades.simulation` 14/206, `core.fields` 65/369, `core.params` 93/382, `core.roles` 16/77, `core.sets` 43/205, `core.signals` 39/79, `core.system` 56/165, `core.topology` 32/55, `core.trajectory` 38/140, `core.wiring` 140/269, `dynamics.catalog.equations.integrators` 19/53, `graphical.common.environment` 15/67, `graphical.common.labels` 10/11, `graphical.common.matplotlib_style` 5/18, `graphical.common.show` 7/34, `graphical.figure` 19/36, `graphical.figure_renderers.matplotlib` 90/162, `graphical.phase_plane.phase_plane` 1/125, `graphical.signals.signal_colors` 17/20, `graphical.signals.time_signals` 86/225, `planning.dynamic_programming.discretizer` 123/250, `planning.dynamic_programming.dp` 151/302, `planning.dynamic_programming.lookup_policy` 39/51, `planning.dynamic_programming.plotting` 33/75, `planning.dynamic_programming.progress` 63/68, `planning.planner` 20/78, `planning.plotting` 19/108, `planning.problems` 123/455, `planning.results` 11/49, `planning.step_model` 53/191, `planning.step_problems` 1/162, `simulation.input_coercion` 5/66, `simulation.simulator` 82/132, `simulation.solver_warnings` 9/38, `simulation.solvers.euler_fixed` 10/20, `simulation.solvers.solver` 16/38, `simulation.time_grid` 17/52.

Imported only (no function ran): `minilink`, `blocks`, `blocks.routing`, `blocks.sources`, `catalog`, `core`, `core.compile.evaluators.discrete`, `core.compile.evaluators.dynamic`, `core.compile.evaluators.static`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.distributions`, `core.facades.analysis`, `core.facades.animation`, `core.inspect`, `core.kinematics`, `core.options`, `core.reporting`, `core.shaping`, `dynamics`, `dynamics.catalog.equations`, `dynamics.catalog.equations.oscillators`, `graphical`, `graphical.animation`, `graphical.animation.primitives`, `graphical.common.animation_result`, `graphical.common.plot_result`, `graphical.phase_plane`, `graphical.signals`, `planning`, `planning.evaluation`, `planning.evaluator`, `planning.policies`, `simulation`, `simulation.sim_reporting`, `simulation.solvers.rk4_fixed`, `simulation.solvers.scipy_ivp`.

</details>

### `dynamic_programming/double_integrator_policy_evaluation.ipynb` (GRO860)

Ran to the end: **yes**. Wall time 7.4 s plain, 9.77 s traced; 8 code cells.

Imports: minilink.DoubleIntegrator, minilink.DynamicProgrammingPlanner, minilink.PlanningProblem, minilink.StateSpaceGrid, minilink.System, minilink.TimeCost.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 27 | `minilink.dynamics.catalog.equations.integrators.DoubleIntegrator.__init__` | DoubleIntegrator | 1 | — | `DoubleIntegrator()` |
| 34 | `minilink.core.costs.TimeCost.from_system` | TimeCost | 1 | sys=DoubleIntegrator, radius=0.1 | `TimeCost.from_system(plant, radius=EPS)` |
| 35 | `minilink.core.system.System.input_box` | DoubleIntegrator | 1 | (implicit) | |
| 35 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=DoubleIntegrator, cost=TimeCost, U=BoxInputSet | `PlanningProblem(plant, cost=cost, U=plant.input_box)` |
| 36 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.__init__` | StateSpaceGrid | 1 | problem=PlanningProblem, x_grid=[201, 201], u_grid=[3], dt=0.05 | `StateSpaceGrid(problem, x_grid=X_GRID, u_grid=U_GRID, dt=DT)` |
| 42 | `minilink.core.system.System.__init__` | PositioningPolicy | 1 | — | `super().__init__()` |
| 44 | `minilink.core.params.own_params.<locals>.set_` | PositioningPolicy | 1 | (implicit) | |
| 45 | `minilink.core.system.System.add_input_port` | PositioningPolicy | 1 | id='x', dim=2 | `self.add_input_port("x", dim=2)` |
| 46 | `minilink.core.system.System.add_output_port` | PositioningPolicy | 1 | id='u', dim=1, function=ctl(), dependencies='all' | `self.add_output_port("u", dim=1, function=self.ctl, dependencies="a...` |
| 49 | `minilink.core.params.own_params.<locals>.get` | PositioningPolicy | 50903 | (implicit) | |
| 58 | `minilink.core.facades.plotting.SystemPlotting.plot_control_law` | PositioningPolicy | 1 | bounds=[[-2.0, 2.0], [-2.0, 2.0]], vmin=-1.0, vmax=1.0 | `policy.plot_control_law(bounds=((-2.0, 2.0), (-2.0, 2.0)), vmin=-1....` |
| 60 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.__init__` | DynamicProgrammingPlanner | 1 | problem=PlanningProblem, grid=StateSpaceGrid, gamma=1.0, tol=0.001, max_iterations=2000, out_of_bound_cost=20.0 | `DynamicProgrammingPlanner(     problem, grid=grid, gamma=1.0, tol=1...` |
| 63 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.evaluate_policy` | DynamicProgrammingPlanner | 1 | controller=PositioningPolicy | `planner.evaluate_policy(policy)` |
| 65 | `minilink.core.fields.Field.__call__` | GridField | 1 | (operator) | |
| 66 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | DynamicProgrammingPlanner | 1 | field=GridField, jmax=20.0, title='Time-to-go of the PD policy' | `planner.plot_cost_to_go(field=J_pi, jmax=INF, title="Time-to-go of ...` |
| 67 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | DynamicProgrammingPlanner | 1 | field=GridField, jmax=20.0, is_3d=true, title='Time-to-go of the PD policy' | `planner.plot_cost_to_go(field=J_pi, jmax=INF, is_3d=True, title="Ti...` |
| 68 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | DynamicProgrammingPlanner | 1 | field=GridField, jmax=20.0, title='Time-to-go of the PD policy' | `planner.plot_cost_to_go(field=J_pi, jmax=INF, title="Time-to-go of ...` |
| 70 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve` | DynamicProgrammingPlanner | 1 | — | `planner.solve()` |
| 73 | `minilink.planning.planner.Planner.cost_to_go` | DynamicProgrammingPlanner | 1 | x=array[0.5, 0.0] | `planner.cost_to_go(X0)` |
| 74 | `minilink.core.fields.Field.__call__` | GridField | 1 | (operator) | |
| 75 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | DynamicProgrammingPlanner | 1 | jmax=20.0, title='Optimal time-to-go $J^*$' | `planner.plot_cost_to_go(jmax=INF, title="Optimal time-to-go $J^*$")` |
| 76 | `minilink.core.params.own_params.<locals>.get` | GridField | 1 | (implicit) | |
| 76 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.plot_cost_to_go` | StateSpaceGrid | 1 | values=array(40401,), vmin=0.0, vmax=5.0, title='Time lost by the PD policy, $J^\\pi - J^*$' | `grid.plot_cost_to_go(J_pi.params["values"].reshape(-1) - J_star, vm...` |
| 79 | `minilink.core.system.System.__matmul__` | PositioningPolicy | 1 | (operator) | |
| 81 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 1 | tf=15.0, n_samples=301, solver='euler' | `loop.compute_trajectory(tf=15.0, n_samples=int(15.0 / DT) + 1, solv...` |
| 82 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | traj=Trajectory | `loop.plot_trajectory(traj)` |
| 83 | `minilink.planning.planner.Planner.plot_control_law` | DynamicProgrammingPlanner | 1 | trajectory=Trajectory | `planner.plot_control_law(trajectory=traj)` |
| 94 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 4 | tf=15.0, n_samples=301, solver='euler', verbose=false | `loop.compute_trajectory(tf=15.0, n_samples=int(15.0 / DT) + 1, solv...` |
| 95 | `minilink.core.facades.simulation.SystemSimulation.compute_cost` | DiagramSystem | 4 | cost=TimeCost, of=DoubleIntegrator, traj=Trajectory | `loop.compute_cost(cost, of=plant, traj=traj)` |
| 96 | `minilink.core.fields.Field.__call__` | GridField | 4 | (operator) | |

Systems built: script subclass: PositioningPolicy ← System ×0; other system: DiagramSystem (library) ×1, LookupPolicy (library) ×1; catalog plant: DoubleIntegrator ×1.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: SampledCost ×1, TimeCost ×1, GridField ×2, DelegatedParams ×5, ParamTree ×80818, BoxInputSet ×2, BoxSet ×40407, SingletonSet ×1, InputPort ×3, OutputPort ×4, VectorSignal ×7, DiagramOutputPort ×1; `core.compile`: CompiledMethod ×19, DiagramEvaluator ×5; `planning`: PlanningProblem ×1, StepModel ×1; `planning.dynamic_programming`: StateSpaceGrid ×1, DynamicProgrammingPlanner ×1, SweepLog ×1; `simulation`: Simulator ×5; `simulation.solvers`: EulerFixedStepSolverBackend ×5.

Attributes set on minilink objects (static): `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.state.lower[:]`, `plant.state.upper[:]`, `plant.x0`, `self.name`, `self.params`.

<details><summary>Modules whose functions ran: 53 (2245 function-body lines); imported only: 38</summary>

Function-body lines executed / function-body statements: `core.assembly` 41/219, `core.backends` 10/61, `core.closed_loop` 67/226, `core.compile.compiler` 68/175, `core.compile.evaluators.base` 50/199, `core.compile.evaluators.compiled` 19/56, `core.compile.evaluators.diagram` 52/149, `core.compile.evaluators.jacobian` 8/200, `core.compile.evaluators.stepping` 38/127, `core.compile.plan` 59/148, `core.costs` 56/277, `core.diagram` 32/78, `core.exports` 11/15, `core.facades.plotting` 8/54, `core.facades.simulation` 27/206, `core.fields` 65/369, `core.params` 93/382, `core.roles` 21/77, `core.sets` 43/205, `core.signals` 39/79, `core.system` 62/165, `core.topology` 32/55, `core.trajectory` 45/140, `core.wiring` 146/269, `dynamics.catalog.equations.integrators` 19/53, `graphical.common.environment` 15/67, `graphical.common.labels` 10/11, `graphical.common.matplotlib_style` 5/18, `graphical.common.show` 7/34, `graphical.figure` 19/36, `graphical.figure_renderers.matplotlib` 90/162, `graphical.phase_plane.phase_plane` 14/125, `graphical.port_map` 91/164, `graphical.signals.signal_colors` 17/20, `graphical.signals.time_signals` 86/225, `planning.dynamic_programming.discretizer` 123/250, `planning.dynamic_programming.dp` 194/302, `planning.dynamic_programming.lookup_policy` 25/51, `planning.dynamic_programming.plotting` 33/75, `planning.dynamic_programming.progress` 24/68, `planning.evaluator` 3/497, `planning.planner` 19/78, `planning.plotting` 19/108, `planning.policies` 14/15, `planning.problems` 123/455, `planning.results` 11/49, `planning.step_model` 53/191, `simulation.input_coercion` 5/66, `simulation.simulator` 82/132, `simulation.solver_warnings` 9/38, `simulation.solvers.euler_fixed` 10/20, `simulation.solvers.solver` 16/38, `simulation.time_grid` 17/52.

Imported only (no function ran): `minilink`, `blocks`, `blocks.routing`, `blocks.sources`, `catalog`, `core`, `core.compile.evaluators.discrete`, `core.compile.evaluators.dynamic`, `core.compile.evaluators.static`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.distributions`, `core.facades.analysis`, `core.facades.animation`, `core.inspect`, `core.kinematics`, `core.options`, `core.reporting`, `core.shaping`, `dynamics`, `dynamics.catalog.equations`, `dynamics.catalog.equations.oscillators`, `graphical`, `graphical.animation`, `graphical.animation.primitives`, `graphical.common.animation_result`, `graphical.common.plot_result`, `graphical.phase_plane`, `graphical.signals`, `planning`, `planning.evaluation`, `planning.step_problems`, `simulation`, `simulation.sim_reporting`, `simulation.solvers.rk4_fixed`, `simulation.solvers.scipy_ivp`.

</details>

### `machine_learning/sgd_line.ipynb` (GRO860)

Ran to the end: **yes**. Wall time 0.03 s plain, 0.03 s traced; 8 code cells.

Imports: none from minilink.

<details><summary>Modules whose functions ran: 0 (0 function-body lines); imported only: 0</summary>

Function-body lines executed / function-body statements: .

Imported only (no function ran): none.

</details>

### `dynamic_programming/pendulum_cost_to_go_approximation.ipynb` (GRO860)

Ran to the end: **yes**. Wall time 65.64 s plain, 106.28 s traced; 14 code cells.

Imports: minilink.DynamicProgrammingPlanner, minilink.InvertedPendulum, minilink.LQRPlanner, minilink.PlanningProblem, minilink.QuadraticCost, minilink.StateSpaceGrid.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 21 | `minilink.dynamics.catalog.pendulum.pendulum.InvertedPendulum.__init__` | InvertedPendulum | 1 | — | `InvertedPendulum()` |
| 34 | `minilink.core.costs.QuadraticCost.from_system` | QuadraticCost | 1 | sys=InvertedPendulum, x_bar=array[0.0, 0.0] | `QuadraticCost.from_system(sys, x_bar=np.array([0.0, 0.0]))` |
| 41 | `minilink.core.signals.VectorSignal.box` | VectorSignal | 1 | (implicit) | |
| 41 | `minilink.core.system.System.input_box` | InvertedPendulum | 1 | (implicit) | |
| 41 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=InvertedPendulum, cost=QuadraticCost, X=BoxSet, penalize_failure=true, failure_cost=200.0, U=BoxInputSet | `PlanningProblem(sys, cost=qcf, X=sys.state.box, penalize_failure=Tr...` |
| 42 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.__init__` | StateSpaceGrid | 1 | problem=PlanningProblem, x_grid=[201, 201], u_grid=[21], dt=0.05 | `StateSpaceGrid(problem, x_grid=x_grid, u_grid=u_grid, dt=dt)` |
| 44 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.__init__` | DynamicProgrammingPlanner | 1 | problem=PlanningProblem, grid=StateSpaceGrid, tol=0.1 | `DynamicProgrammingPlanner(problem, grid=grid_sys, tol=0.1)` |
| 45 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve` | DynamicProgrammingPlanner | 1 | — | `dp.solve()` |
| 47 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.clean_infeasible_set` | DynamicProgrammingPlanner | 1 | — | `dp.clean_infeasible_set()` |
| 51 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | DynamicProgrammingPlanner | 1 | jmax=300 | `dp.plot_cost_to_go(jmax=max_j_to_plot)` |
| 53 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | DynamicProgrammingPlanner | 1 | jmax=300, is_3d=true | `dp.plot_cost_to_go(jmax=max_j_to_plot, is_3d=True)` |
| 216 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.__init__` | StateSpaceGrid | 1 | problem=PlanningProblem, x_grid=[20, 20], u_grid=[3], dt=0.05, precompute=false | `StateSpaceGrid(     problem, x_grid=(res, res), u_grid=(3,), dt=0.0...` |
| 227 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.plot_cost_to_go` | StateSpaceGrid | 1 | values=array(40401,), is_3d=true, title='Gaussian approx' | `grid_sys.plot_cost_to_go(J_hat, is_3d=True, title="Gaussian approx")` |
| 229 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.plot_cost_to_go` | StateSpaceGrid | 1 | values=array(40401,), is_3d=true, title='J vs. J_hat', show=false | `grid_sys.plot_cost_to_go(J, is_3d=True, title="J vs. J_hat", show=F...` |
| 231 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.grid_from_array` | StateSpaceGrid | 1 | values=array(40401,) | `grid_sys.grid_from_array(J_hat)` |
| 231 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.slice_2d` | StateSpaceGrid | 1 | grid_nd=array(201, 201), x_axis=0, y_axis=1 | `grid_sys.slice_2d(grid_sys.grid_from_array(J_hat), 0, 1)` |
| 234 | `minilink.graphical.common.plot_result.PlotResult.show` | PlotResult | 1 | — | `surface.show()` |
| 236 | `minilink.core.params.param_view.<locals>.read` | QuadraticCost | 1 | (implicit) | |
| 244 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.plot_cost_to_go` | StateSpaceGrid | 1 | values=array(40401,), is_3d=true, title='Quadratic approx' | `grid_sys.plot_cost_to_go(J_hat, is_3d=True, title="Quadratic approx")` |
| 246 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.plot_cost_to_go` | StateSpaceGrid | 1 | values=array(40401,), is_3d=true, title='J vs. J_hat', show=false | `grid_sys.plot_cost_to_go(J, is_3d=True, title="J vs. J_hat", show=F...` |
| 248 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.grid_from_array` | StateSpaceGrid | 1 | values=array(40401,) | `grid_sys.grid_from_array(J_hat)` |
| 248 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.slice_2d` | StateSpaceGrid | 1 | grid_nd=array(201, 201), x_axis=0, y_axis=1 | `grid_sys.slice_2d(grid_sys.grid_from_array(J_hat), 0, 1)` |
| 251 | `minilink.graphical.common.plot_result.PlotResult.show` | PlotResult | 1 | — | `surface.show()` |
| 253 | `minilink.planning.dynamic_programming.lqr.LQRPlanner.__init__` | LQRPlanner | 1 | problem=PlanningProblem | `LQRPlanner(problem)` |
| 253 | `minilink.planning.dynamic_programming.lqr.LQRPlanner.solve` | LQRPlanner | 1 | — | `LQRPlanner(problem).solve()` |
| 259 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.plot_cost_to_go` | StateSpaceGrid | 1 | values=array(40401,), is_3d=true, title='J_riccati' | `grid_sys.plot_cost_to_go(J_riccati, is_3d=True, title="J_riccati")` |
| 261 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.plot_cost_to_go` | StateSpaceGrid | 1 | values=array(40401,), is_3d=true, title='J_riccati vs. J_hat', show=false | `grid_sys.plot_cost_to_go(J, is_3d=True, title="J_riccati vs. J_hat"...` |
| 263 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.grid_from_array` | StateSpaceGrid | 1 | values=array(40401,) | `grid_sys.grid_from_array(J_riccati)` |
| 263 | `minilink.planning.dynamic_programming.discretizer.StateSpaceGrid.slice_2d` | StateSpaceGrid | 1 | grid_nd=array(201, 201), x_axis=0, y_axis=1 | `grid_sys.slice_2d(grid_sys.grid_from_array(J_riccati), 0, 1)` |
| 266 | `minilink.graphical.common.plot_result.PlotResult.show` | PlotResult | 1 | — | `surface.show()` |

Systems built: controller or observer: StateFeedback (library) ×1; other system: LinearizedSystem (library) ×1, LookupPolicy (library) ×1; catalog plant: InvertedPendulum ×1.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: QuadraticCost ×1, SampledCost ×2, GridField ×1, QuadraticField ×1, DelegatedParams ×5, ParamTree ×40418, BoxInputSet ×2, BoxSet ×5, SingletonSet ×1, InputPort ×6, OutputPort ×6, VectorSignal ×4; `core.compile`: CompiledMethod ×19, DynamicEvaluator ×5; `planning`: PlanningProblem ×1, StepModel ×2; `planning.dynamic_programming`: StateSpaceGrid ×2, DynamicProgrammingPlanner ×1, LQRPlanner ×1, SweepLog ×1.

Attributes set on minilink objects (static): `sys.inputs['u'].lower`, `sys.inputs['u'].upper`, `sys.state.lower`, `sys.state.upper`.

<details><summary>Modules whose functions ran: 40 (1639 function-body lines); imported only: 50</summary>

Function-body lines executed / function-body statements: `analysis.derivatives` 23/32, `analysis.linearization` 144/268, `analysis.riccati` 6/35, `control.state` 9/119, `core.backends` 34/61, `core.compile.compiler` 56/175, `core.compile.evaluators.base` 23/199, `core.compile.evaluators.compiled` 22/56, `core.compile.evaluators.dynamic` 23/27, `core.compile.evaluators.jacobian` 73/200, `core.compile.evaluators.stepping` 24/127, `core.costs` 64/277, `core.exports` 11/15, `core.fields` 33/369, `core.params` 94/382, `core.roles` 3/77, `core.sets` 45/205, `core.signals` 46/79, `core.system` 56/165, `core.trajectory` 1/140, `dynamics.abstraction.mechanical` 49/77, `dynamics.abstraction.state_space` 39/189, `dynamics.catalog.pendulum.pendulum` 42/156, `graphical.common.environment` 14/67, `graphical.common.labels` 9/11, `graphical.common.plot_result` 5/33, `graphical.common.show` 7/34, `graphical.figure` 19/36, `graphical.figure_renderers.matplotlib` 63/162, `planning.dynamic_programming.discretizer` 123/250, `planning.dynamic_programming.dp` 148/302, `planning.dynamic_programming.lookup_policy` 25/51, `planning.dynamic_programming.lqr` 48/83, `planning.dynamic_programming.plotting` 24/75, `planning.dynamic_programming.progress` 24/68, `planning.planner` 12/78, `planning.plotting` 12/108, `planning.problems` 122/455, `planning.results` 8/49, `planning.step_model` 56/191.

Imported only (no function ran): `minilink`, `analysis`, `analysis.structural`, `blocks`, `blocks.sources`, `catalog`, `control`, `control.design`, `core`, `core.assembly`, `core.compile.evaluators.diagram`, `core.compile.evaluators.discrete`, `core.compile.evaluators.static`, `core.compile.plan`, `core.diagram`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.distributions`, `core.facades.analysis`, `core.facades.animation`, `core.facades.plotting`, `core.facades.simulation`, `core.inspect`, `core.kinematics`, `core.options`, `core.shaping`, `core.topology`, `core.wiring`, `dynamics`, `dynamics.catalog.pendulum`, `dynamics.catalog.pendulum.cartpole`, `dynamics.catalog.pendulum.double_pendulum`, `graphical`, `graphical.animation`, `graphical.animation.primitives`, `graphical.catalog`, `graphical.catalog.shapes`, `graphical.common.animation_result`, `graphical.common.matplotlib_style`, `graphical.control`, `graphical.control.style`, `graphical.phase_plane`, `graphical.phase_plane.phase_plane`, `planning`, `planning.evaluation`, `planning.evaluator`, `planning.policies`, `planning.step_problems`.

</details>

### `reinforcement_learning/pendulum_value_iteration_vs_lqr_vs_rl.ipynb` (GRO860)

Ran to the end: **yes**. Wall time 74.79 s plain, 115.98 s traced; 22 code cells.

Imports: minilink.DynamicProgrammingPlanner, minilink.InvertedPendulum, minilink.LQRPlanner, minilink.PlanningProblem, minilink.QuadraticCost, minilink.ReinforcementLearningPlanner, minilink.Uniform.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 33 | `minilink.dynamics.catalog.pendulum.pendulum.InvertedPendulum.__init__` | InvertedPendulum | 1 | — | `InvertedPendulum()` |
| 36 | `minilink.core.params.own_params.<locals>.get` | InvertedPendulum | 1 | (implicit) | |
| 37 | `minilink.core.params.own_params.<locals>.get` | InvertedPendulum | 1 | (implicit) | |
| 38 | `minilink.core.params.own_params.<locals>.get` | InvertedPendulum | 1 | (implicit) | |
| 39 | `minilink.core.params.own_params.<locals>.get` | InvertedPendulum | 1 | (implicit) | |
| 40 | `minilink.core.params.own_params.<locals>.get` | InvertedPendulum | 1 | (implicit) | |
| 51 | `minilink.core.costs.QuadraticCost.from_system` | QuadraticCost | 1 | sys=InvertedPendulum, x_bar=array[0.0, 0.0], Q=array[[20.0, 0.0], [0.0, 2.0]], R=array[[2.0]] | `QuadraticCost.from_system(plant, x_bar=UPRIGHT, Q=Q, R=R)` |
| 53 | `minilink.core.system.System.input_box` | InvertedPendulum | 1 | (implicit) | |
| 53 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=InvertedPendulum, cost=QuadraticCost, U=BoxInputSet | `PlanningProblem(plant, cost=cost, U=plant.input_box)` |
| 55 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.__init__` | DynamicProgrammingPlanner | 1 | problem=PlanningProblem, x_grid=[201, 201], u_grid=[21], dt=0.05, tol=0.1, max_iterations=2000, out_of_bound_cost=2000.0 | `DynamicProgrammingPlanner(     problem,     x_grid=X_GRID,     u_gr...` |
| 65 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.solve` | DynamicProgrammingPlanner | 1 | verbose=true | `planner.solve(verbose=True)` |
| 68 | `minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.plot_cost_to_go` | DynamicProgrammingPlanner | 1 | jmax=2000.0 | `planner.plot_cost_to_go(jmax=INF)` |
| 70 | `minilink.planning.planner.Planner.plot_control_law` | DynamicProgrammingPlanner | 1 | — | `planner.plot_control_law()` |
| 72 | `minilink.planning.dynamic_programming.lqr.LQRPlanner.__init__` | LQRPlanner | 1 | problem=PlanningProblem | `LQRPlanner(problem)` |
| 72 | `minilink.planning.dynamic_programming.lqr.LQRPlanner.solve` | LQRPlanner | 1 | — | `LQRPlanner(problem).solve()` |
| 74 | `minilink.planning.dynamic_programming.lqr.RiccatiRecord.__str__` | RiccatiRecord | 1 | (operator) | |
| 76 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=InvertedPendulum, cost=QuadraticCost, horizon='inf', x0=Uniform, U=BoxInputSet | `PlanningProblem(     plant,     cost=cost,     horizon=np.inf,     ...` |
| 80 | `minilink.core.distributions.Uniform.__init__` | Uniform | 1 | lower=[-3.141592653589793, -6.0], upper=[3.141592653589793, 6.0] | `Uniform([-np.pi, -6.0], [+np.pi, +6.0])` |
| 80 | `minilink.core.system.System.input_box` | InvertedPendulum | 1 | (implicit) | |
| 83 | `minilink.learning.reinforcement_learning.planner.ReinforcementLearningPlanner.__init__` | ReinforcementLearningPlanner | 1 | problem=PlanningProblem, dt=0.05, episode_length=10.0, hidden=[64, 64], method='ppo', n_rollouts=64, n_steps_per_update=32, batch_size=256, learning_rate=0.003, gamma=0.97 | `ReinforcementLearningPlanner(     ppo_problem,     dt=DT,     episo...` |
| 96 | `minilink.learning.reinforcement_learning.planner.ReinforcementLearningPlanner.solve` | ReinforcementLearningPlanner | 1 | n_timesteps=400000 | `ppo.solve(n_timesteps=400_000)` |
| 97 | `minilink.learning.reinforcement_learning.planner.ReinforcementLearningRecord.__str__` | ReinforcementLearningRecord | 1 | (operator) | |
| 98 | `minilink.learning.reinforcement_learning.planner.ReinforcementLearningPlanner.plot_learning_curve` | ReinforcementLearningPlanner | 1 | — | `ppo.plot_learning_curve()` |
| 102 | `minilink.planning.problems.PlanningProblem.compare` | PlanningProblem | 1 | VI=PlanningSolution, LQR=PlanningSolution, PPO=PlanningSolution, dt=0.05, episode_length=10.0 | `problem.compare(VI=sol_vi, LQR=sol_lqr, PPO=sol_ppo, dt=DT, episode...` |
| 103 | `minilink.planning.comparison.Comparison.__str__` | Comparison | 1 | (operator) | |
| 105 | `minilink.planning.comparison.Comparison.plot_control_law` | Comparison | 1 | — | `race.plot_control_law()` |
| 107 | `minilink.planning.comparison.Comparison.plot_cost_to_go` | Comparison | 1 | jmax=2000.0 | `race.plot_cost_to_go(jmax=INF)` |
| 116 | `minilink.core.system.System.__matmul__` | LookupPolicy | 3 | (operator) | |
| 118 | `minilink.core.facades.plotting.SystemPlotting.plot_diagram` | DiagramSystem | 3 | — | `cl.plot_diagram()` |
| 119 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 3 | tf=10.0, n_samples=201, solver='euler' | `cl.compute_trajectory(tf=TF, n_samples=int(TF / DT) + 1, solver="eu...` |
| 120 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 3 | traj=Trajectory | `cl.plot_trajectory(traj)` |
| 125 | `minilink.core.facades.animation.SystemAnimation.animate` | DiagramSystem | 1 | traj=Trajectory | `cl_vi.animate(traj_vi)` |
| 127 | `minilink.core.facades.animation.SystemAnimation.animate` | DiagramSystem | 1 | traj=Trajectory | `cl_lqr.animate(traj_lqr)` |
| 129 | `minilink.core.facades.animation.SystemAnimation.animate` | DiagramSystem | 1 | traj=Trajectory | `cl_ppo.animate(traj_ppo)` |
| 132 | `minilink.core.facades.plotting.SystemPlotting.plot_cost` | DiagramSystem | 1 | cost=QuadraticCost, of=InvertedPendulum, traj=Trajectory | `cl_vi.plot_cost(cost, of=plant, traj=traj_vi)` |
| 133 | `minilink.core.facades.plotting.SystemPlotting.plot_cost` | DiagramSystem | 1 | cost=QuadraticCost, of=InvertedPendulum, traj=Trajectory | `cl_lqr.plot_cost(cost, of=plant, traj=traj_lqr)` |
| 134 | `minilink.core.facades.plotting.SystemPlotting.plot_cost` | DiagramSystem | 1 | cost=QuadraticCost, of=InvertedPendulum, traj=Trajectory | `cl_ppo.plot_cost(cost, of=plant, traj=traj_ppo)` |
| 136 | `minilink.planning.comparison.Comparison.__str__` | Comparison | 1 | (operator) | |
| 137 | `minilink.planning.problems.PlanningProblem.compare` | PlanningProblem | 1 | dt=0.05, n_trials=100, episode_length=10.0, backend='numpy', key=1 | `ppo_problem.compare(         **race.solutions,         dt=DT,      ...` |

Systems built: block: MLP (library) ×2; controller or observer: NeuralPolicy (library) ×1, StateFeedback (library) ×1; other system: DiagramSystem (library) ×9, LinearizedSystem (library) ×1, LookupPolicy (library) ×1; catalog plant: InvertedPendulum ×1.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: QuadraticCost ×1, SampledCost ×2, Uniform ×1, GridField ×1, QuadraticField ×1, DelegatedParams ×5, ParamBranch ×388, ParamTree ×44685, BoxInputSet ×4, BoxSet ×21, SingletonSet ×1, InputPort ×12, OutputPort ×9, VectorSignal ×43, DiagramOutputPort ×9; `core.compile`: CompiledCall ×3, CompiledMethod ×19, DiagramEvaluator ×9, DynamicEvaluator ×5; `graphical.animation`: Animator ×3, Circle ×36, Rod ×12, TorqueArrow ×603, MatplotlibRenderer ×3; `graphical.common`: Clip ×3, NoAxes ×6; `learning.reinforcement_learning`: PPO ×1, ValueFunction ×1, ReinforcementLearningPlanner ×1, ExplorationPolicy ×1, GaussianHead ×1; `optimization.optimizers`: Adam ×1; `planning`: RolloutEnvironment ×1, ProblemEvaluator ×6, PlanningProblem ×2, StepModel ×2; `planning.dynamic_programming`: StateSpaceGrid ×1, DynamicProgrammingPlanner ×1, LQRPlanner ×1, SweepLog ×1; `simulation`: Simulator ×3; `simulation.solvers`: EulerFixedStepSolverBackend ×3.

Attributes set on minilink objects (static): `cl.name`, `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.params['I']`, `plant.params['d']`, `plant.params['gravity']`, `plant.params['l']`, `plant.params['m']`, `plant.state.lower`, `plant.state.upper`, `plant.x0`.

<details><summary>Modules whose functions ran: 90 (4730 function-body lines); imported only: 56</summary>

Function-body lines executed / function-body statements: `analysis.derivatives` 23/32, `analysis.linearization` 144/268, `analysis.riccati` 6/35, `blocks.neural` 36/38, `control.neural` 68/107, `control.state` 17/119, `core.assembly` 40/219, `core.backends` 37/61, `core.closed_loop` 69/226, `core.compile.compiler` 88/175, `core.compile.evaluators.base` 89/199, `core.compile.evaluators.compiled` 45/56, `core.compile.evaluators.diagram` 111/149, `core.compile.evaluators.dynamic` 23/27, `core.compile.evaluators.jacobian` 75/200, `core.compile.evaluators.stepping` 67/127, `core.compile.plan` 65/148, `core.costs` 105/277, `core.diagram` 32/78, `core.distributions` 56/154, `core.exports` 11/15, `core.facades.animation` 3/20, `core.facades.plotting` 13/54, `core.facades.simulation` 23/206, `core.fields` 91/369, `core.kinematics` 9/70, `core.options` 1/8, `core.params` 226/382, `core.roles` 24/77, `core.sets` 63/205, `core.signals` 46/79, `core.system` 80/165, `core.topology` 32/55, `core.trajectory` 69/140, `core.wiring` 175/269, `dynamics.abstraction.mechanical` 49/77, `dynamics.abstraction.state_space` 39/189, `dynamics.catalog.pendulum.pendulum` 78/156, `graphical.animation` 4/4, `graphical.animation.animator` 51/103, `graphical.animation.camera` 27/33, `graphical.animation.primitives` 72/271, `graphical.animation.renderers.matplotlib_renderer` 7/284, `graphical.animation.renderers.renderer` 2/26, `graphical.animation.renderers.timing` 10/11, `graphical.animation.visualization` 26/27, `graphical.common.animation_result` 6/35, `graphical.common.environment` 15/67, `graphical.common.labels` 10/11, `graphical.common.matplotlib_style` 5/18, `graphical.common.plot_result` 1/33, `graphical.common.show` 7/34, `graphical.diagrams.dot` 60/103, `graphical.diagrams.export` 9/16, `graphical.diagrams.topology` 45/112, `graphical.figure` 22/36, `graphical.figure_renderers.matplotlib` 69/162, `graphical.phase_plane.phase_plane` 13/125, `graphical.port_map` 96/164, `graphical.signals.signal_colors` 17/20, `graphical.signals.time_signals` 89/225, `learning.reinforcement_learning.algorithms.base` 12/13, `learning.reinforcement_learning.algorithms.ppo` 69/70, `learning.reinforcement_learning.collect` 58/84, `learning.reinforcement_learning.critics` 17/32, `learning.reinforcement_learning.planner` 126/205, `learning.reinforcement_learning.policy` 52/91, `optimization.optimizers.first_order` 36/178, `planning.comparison` 109/221, `planning.dynamic_programming.discretizer` 116/250, `planning.dynamic_programming.dp` 144/302, `planning.dynamic_programming.lookup_policy` 39/51, `planning.dynamic_programming.lqr` 54/83, `planning.dynamic_programming.plotting` 24/75, `planning.dynamic_programming.progress` 58/68, `planning.environment` 96/148, `planning.evaluation` 74/144, `planning.evaluator` 261/497, `planning.planner` 13/78, `planning.plotting` 64/108, `planning.problems` 194/455, `planning.results` 13/49, `planning.step_model` 64/191, `planning.step_problems` 5/162, `simulation.input_coercion` 5/66, `simulation.simulator` 84/132, `simulation.solver_warnings` 9/38, `simulation.solvers.euler_fixed` 10/20, `simulation.solvers.solver` 16/38, `simulation.time_grid` 17/52.

Imported only (no function ran): `minilink`, `analysis`, `analysis.structural`, `blocks`, `blocks.routing`, `blocks.sources`, `catalog`, `control`, `control.design`, `core`, `core.compile.evaluators.discrete`, `core.compile.evaluators.static`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.facades.analysis`, `core.inspect`, `core.reporting`, `core.shaping`, `dynamics`, `dynamics.catalog.pendulum`, `dynamics.catalog.pendulum.cartpole`, `dynamics.catalog.pendulum.double_pendulum`, `graphical`, `graphical.animation.drawables`, `graphical.animation.renderers.matplotlib_frames`, `graphical.animation.renderers.meshcat_renderer`, `graphical.animation.renderers.plotly_renderer`, `graphical.animation.renderers.pygame_renderer`, `graphical.catalog`, `graphical.catalog.shapes`, `graphical.common.plotly_style`, `graphical.control`, `graphical.control.style`, `graphical.diagrams`, `graphical.meshes`, `graphical.phase_plane`, `graphical.signals`, `learning`, `learning.reinforcement_learning`, `learning.reinforcement_learning.algorithms`, `learning.reinforcement_learning.algorithms.actor_critic`, `learning.reinforcement_learning.algorithms.reinforce`, `learning.reinforcement_learning.algorithms.sac`, `learning.reinforcement_learning.tabular`, `optimization`, `optimization.evaluators.program_evaluator`, `optimization.mathematical_program`, `optimization.optimizers.optimizer_backend`, `planning`, `planning.policies`, `simulation`, `simulation.sim_reporting`, `simulation.solvers.rk4_fixed`, `simulation.solvers.scipy_ivp`.

</details>

### `reinforcement_learning/gymnasium_interface.ipynb` (GRO860)

Ran to the end: **yes, with failed cells**. Wall time 14.81 s plain, 15.44 s traced; 22 code cells.

Run with `--stub-sb3 --continue-on-error`: a stand-in `stable_baselines3` whose classes raise when built, every cell run. Cells that failed (not run here): cell 8 (SB3Unavailable: stable_baselines3 is not installed: cell not run); cell 9 (NameError: name 'nn' is not defined); cell 11 (NameError: name 'nn' is not defined); cell 12 (NameError: name 'nn' is not defined); cell 13 (NameError: name 'ppo_ctl' is not defined); cell 14 (NameError: name 'ppo_ctl' is not defined); cell 15 (NameError: name 'ppo_ctl' is not defined); cell 16 (NameError: name 'cl_sb3' is not defined); cell 17 (NameError: name 'cl_sb3' is not defined).

Imports: minilink.CostFunction, minilink.Drone2D, minilink.Gaussian, minilink.Pendulum, minilink.PlanningProblem, minilink.ReinforcementLearningPlanner, minilink.Uniform, minilink.interfaces.gymnasium.SB3Controller, minilink.interfaces.gymnasium.Sys2Gym.

| Line | Callee | Receiver | Calls | Passed explicitly | Call site |
| --- | --- | --- | --- | --- | --- |
| 32 | `minilink.dynamics.catalog.pendulum.pendulum.Pendulum.__init__` | Pendulum | 1 | — | `Pendulum()` |
| 49 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=Pendulum, cost=SwingUpCost, horizon='inf', x0=Uniform, U=BoxInputSet | `PlanningProblem(     plant,     cost=cost,     horizon=np.inf,     ...` |
| 53 | `minilink.core.distributions.Uniform.__init__` | Uniform | 1 | lower=[-3.141592653589793, -1.0], upper=[3.141592653589793, 1.0] | `Uniform([-np.pi, -1.0], [np.pi, 1.0])` |
| 53 | `minilink.core.system.System.input_box` | Pendulum | 1 | (implicit) | |
| 89 | `minilink.dynamics.abstraction.mechanical.MechanicalSystem.f` | Pendulum | 205 | x=array(2,) (varies), u=array(1,) (varies), t∈{0.0, 0.05, 0.1} | `plant.f(x, u, t)` |
| 123 | `minilink.interfaces.gymnasium.Sys2Gym.from_problem` | Sys2Gym | 1 | problem=PlanningProblem, dt=0.05, solver='euler', backend='numpy' | `Sys2Gym.from_problem(     problem, dt=DT, solver="euler", backend="...` |
| 129 | `minilink.interfaces.gymnasium.ProblemEnv.reset` | ProblemEnv | 1 | seed=0 | `gym_env.reset(seed=0)` |
| 135 | `minilink.interfaces.gymnasium.ProblemEnv.step` | ProblemEnv | 200 | u=array(1,) (varies) | `gym_env.step(gym_env.action_space.sample())` |
| 145 | `minilink.dynamics.catalog.aerial.drone.Drone2D.__init__` | NormalizedDrone2D | 1 | — | `super().__init__()` |
| 146 | `minilink.core.params.own_params.<locals>.get` | NormalizedDrone2D | 1 | (implicit) | |
| 147 | `minilink.core.params.own_params.<locals>.get` | NormalizedDrone2D | 1 | (implicit) | |
| 151 | `minilink.core.params.own_params.<locals>.get` | NormalizedDrone2D | 2 | (implicit) | |
| 160 | `minilink.dynamics.abstraction.mechanical.MechanicalSystem.f` | NormalizedDrone2D | 391 | x=array(6,) (varies), u=array(2,) (varies), t∈{0.0, jax.Array(), 7.953788344285679e-07, 1.590757668857136e-05}, params∈{null, {"mass": 1.0, "inertia": 0.1, "thruster_offset": 0.5, "gr...} | `super().f(x, self.thrust(u), t, params)` |
| 163 | `minilink.dynamics.catalog.aerial.drone.Drone2D.get_dynamic_geometry` | NormalizedDrone2D | 335 | x=array(6,) (varies), u=array(2,) (varies), t∈{0.0, 0.03, 0.06, 0.09, 0.12, 0.15}, params=null | `super().get_dynamic_geometry(x, self.thrust(u), t, params)` |
| 181 | `minilink.interfaces.gymnasium.Sys2Gym.__init__` | Sys2Gym | 1 | sys=NormalizedDrone2D, cost=HoverCost, dt=0.05, x0=Gaussian | `Sys2Gym(     drone, hover, dt=0.05, x0=Gaussian(drone.x0, [5.0, 5.0...` |
| 182 | `minilink.core.distributions.Gaussian.__init__` | Gaussian | 1 | mean=array[0.0, 0.0, 0.0, 0.0, 0.0, 0.0], std=[5.0, 5.0, 1.0, 1.0, 1.0, 0.2] | `Gaussian(drone.x0, [5.0, 5.0, 1.0, 1.0, 1.0, 0.2])` |
| 191 | `minilink.interfaces.gymnasium.Sys2Gym.reset` | Sys2Gym | 1 | seed=0 | `drone_env.reset(seed=0)` |
| 219 | `minilink.planning.problems.PlanningProblem.__init__` | PlanningProblem | 1 | sys=NormalizedDrone2D, cost=HoverCost, horizon='inf', x0=Gaussian, U=BoxInputSet | `PlanningProblem(     drone, cost=hover, horizon=np.inf,     x0=Gaus...` |
| 221 | `minilink.core.distributions.Gaussian.__init__` | Gaussian | 1 | mean=array[0.0, 0.0, 0.0, 0.0, 0.0, 0.0], std=[5.0, 5.0, 1.0, 1.0, 1.0, 0.2] | `Gaussian(np.zeros(6), [5.0, 5.0, 1.0, 1.0, 1.0, 0.2])` |
| 221 | `minilink.core.system.System.input_box` | NormalizedDrone2D | 1 | (implicit) | |
| 223 | `minilink.learning.reinforcement_learning.planner.ReinforcementLearningPlanner.__init__` | ReinforcementLearningPlanner | 1 | problem=PlanningProblem, dt=0.05 | `ReinforcementLearningPlanner(problem, dt=0.05)` |
| 223 | `minilink.learning.reinforcement_learning.planner.ReinforcementLearningPlanner.solve` | ReinforcementLearningPlanner | 1 | n_timesteps=200000 | `ReinforcementLearningPlanner(problem, dt=0.05).solve(n_timesteps=20...` |
| 224 | `minilink.core.system.System.__matmul__` | NeuralPolicy | 1 | (operator) | |
| 225 | `minilink.core.facades.simulation.DynamicSimulation.compute_trajectory` | DiagramSystem | 1 | tf=10.0, dt=0.01 | `cl.compute_trajectory(tf=10.0, dt=0.01)` |
| 227 | `minilink.core.facades.plotting.SystemPlotting.plot_control_law` | NeuralPolicy | 1 | x_axis=2, y_axis=5, u_axis=0 | `native_ctl.plot_control_law(x_axis=2, y_axis=5, u_axis=0)` |
| 229 | `minilink.core.facades.plotting.SystemPlotting.plot_trajectory` | DiagramSystem | 1 | traj=Trajectory | `cl.plot_trajectory(traj)` |
| 231 | `minilink.core.facades.animation.SystemAnimation.animate` | DiagramSystem | 1 | traj=Trajectory | `cl.animate(traj)` |

Systems built: script subclass: NormalizedDrone2D ← Drone2D ×0; block: MLP (library) ×2; controller or observer: NeuralPolicy (library) ×1; other system: DiagramSystem (library) ×1; catalog plant: Pendulum ×1.

Other minilink objects built (the machinery that ran: solvers, renderers, transcriptions, evaluators, ...): `core`: SampledCost ×1, Gaussian ×2, Uniform ×1, DelegatedParams ×5, ParamTree ×18, BoxInputSet ×6, BoxSet ×22, SingletonSet ×1, InputPort ×5, OutputPort ×7, VectorSignal ×9, DiagramOutputPort ×1; `core.compile`: CompiledMethod ×19, DiagramEvaluator ×1, DynamicEvaluator ×2; `graphical.animation`: Animator ×1, Arrow ×670, Box ×2, CustomLine ×2, Point ×2, MatplotlibRenderer ×1; `graphical.common`: Clip ×1; `interfaces`: ProblemEnv ×1, Sys2Gym ×1; `learning.reinforcement_learning`: PPO ×1, ValueFunction ×1, ReinforcementLearningPlanner ×1, ExplorationPolicy ×1, GaussianHead ×1; `optimization.optimizers`: Adam ×1; `planning`: RolloutEnvironment ×1, PlanningProblem ×2, StepModel ×1; `simulation`: Simulator ×1; `simulation.solvers`: SciPySolverBackend ×1.

Attributes set on minilink objects (static): `drone.x0`, `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.state.lower`, `plant.state.upper`, `self.inputs['u'].lower`, `self.inputs['u'].units`, `self.inputs['u'].upper`, `self.params['inertia']`, `self.params['mass']`, `self.state.lower`, `self.state.upper`, `self.thrust2weight`, `self.weight`.

<details><summary>Modules whose functions ran: 70 (2847 function-body lines); imported only: 68</summary>

Function-body lines executed / function-body statements: `blocks.neural` 36/38, `control.neural` 68/107, `core.assembly` 45/219, `core.backends` 37/61, `core.closed_loop` 67/226, `core.compile.compiler` 86/175, `core.compile.evaluators.base` 40/199, `core.compile.evaluators.compiled` 22/56, `core.compile.evaluators.diagram` 52/149, `core.compile.evaluators.dynamic` 21/27, `core.compile.evaluators.jacobian` 10/200, `core.compile.evaluators.stepping` 37/127, `core.compile.plan` 59/148, `core.costs` 44/277, `core.diagram` 32/78, `core.distributions` 69/154, `core.exports` 11/15, `core.facades.animation` 3/20, `core.facades.plotting` 8/54, `core.facades.simulation` 16/206, `core.kinematics` 9/70, `core.params` 106/382, `core.roles` 24/77, `core.sets` 53/205, `core.signals` 46/79, `core.system` 72/165, `core.topology` 32/55, `core.trajectory` 39/140, `core.wiring` 165/269, `dynamics.abstraction.mechanical` 49/77, `dynamics.catalog.aerial.drone` 59/112, `dynamics.catalog.pendulum.pendulum` 39/156, `graphical.animation` 4/4, `graphical.animation.animator` 45/103, `graphical.animation.camera` 9/33, `graphical.animation.primitives` 65/271, `graphical.animation.renderers.matplotlib_renderer` 7/284, `graphical.animation.renderers.renderer` 2/26, `graphical.animation.renderers.timing` 10/11, `graphical.animation.visualization` 26/27, `graphical.common.animation_result` 6/35, `graphical.common.environment` 15/67, `graphical.common.labels` 4/11, `graphical.common.matplotlib_style` 5/18, `graphical.common.show` 7/34, `graphical.figure` 19/36, `graphical.figure_renderers.matplotlib` 69/162, `graphical.phase_plane.phase_plane` 13/125, `graphical.port_map` 83/164, `graphical.signals.signal_colors` 16/20, `graphical.signals.time_signals` 85/225, `interfaces.gymnasium` 83/128, `learning.reinforcement_learning.algorithms.base` 12/13, `learning.reinforcement_learning.algorithms.ppo` 69/70, `learning.reinforcement_learning.collect` 58/84, `learning.reinforcement_learning.critics` 17/32, `learning.reinforcement_learning.planner` 125/205, `learning.reinforcement_learning.policy` 52/91, `optimization.optimizers.first_order` 36/178, `planning.environment` 96/148, `planning.planner` 6/78, `planning.problems` 155/455, `planning.results` 1/49, `planning.step_model` 41/191, `planning.step_problems` 4/162, `simulation.input_coercion` 5/66, `simulation.simulator` 83/132, `simulation.solver_warnings` 9/38, `simulation.solvers.scipy_ivp` 23/65, `simulation.time_grid` 26/52.

Imported only (no function ran): `minilink`, `blocks`, `blocks.routing`, `blocks.sources`, `catalog`, `control`, `core`, `core.compile.evaluators.discrete`, `core.compile.evaluators.static`, `core.discrete.sampled_diagram`, `core.discrete.sampled_system`, `core.discrete.step_diagram`, `core.discrete.step_system`, `core.facades.analysis`, `core.fields`, `core.inspect`, `core.options`, `core.reporting`, `core.shaping`, `dynamics`, `dynamics.abstraction.generalized_mechanical`, `dynamics.catalog.aerial`, `dynamics.catalog.aerial.plane`, `dynamics.catalog.aerial.rocket`, `dynamics.catalog.pendulum`, `dynamics.catalog.pendulum.cartpole`, `dynamics.catalog.pendulum.double_pendulum`, `graphical`, `graphical.animation.drawables`, `graphical.animation.renderers.matplotlib_frames`, `graphical.animation.renderers.meshcat_renderer`, `graphical.animation.renderers.plotly_renderer`, `graphical.animation.renderers.pygame_renderer`, `graphical.catalog`, `graphical.catalog.shapes`, `graphical.catalog.skins`, `graphical.common.plot_result`, `graphical.common.plotly_style`, `graphical.meshes`, `graphical.phase_plane`, `graphical.signals`, `interfaces`, `learning`, `learning.reinforcement_learning`, `learning.reinforcement_learning.algorithms`, `learning.reinforcement_learning.algorithms.actor_critic`, `learning.reinforcement_learning.algorithms.reinforce`, `learning.reinforcement_learning.algorithms.sac`, `learning.reinforcement_learning.tabular`, `optimization`, `optimization.evaluators.program_evaluator`, `optimization.mathematical_program`, `optimization.optimizers.optimizer_backend`, `planning`, `planning.dynamic_programming.discretizer`, `planning.dynamic_programming.dp`, `planning.dynamic_programming.lookup_policy`, `planning.dynamic_programming.plotting`, `planning.dynamic_programming.progress`, `planning.evaluation`, `planning.evaluator`, `planning.plotting`, `planning.policies`, `simulation`, `simulation.sim_reporting`, `simulation.solvers.euler_fixed`, `simulation.solvers.rk4_fixed`, `simulation.solvers.solver`.

</details>

### `reinforcement_learning/stablebaseline_bridge/particle_gymnasium_sb3.ipynb` (GRO860)

**static (Stable-Baselines3 not installed).** The minilink calls below are read from the code, not run.

Imports: minilink.DynamicSystem, minilink.PlanningProblem, minilink.QuadraticCost, minilink.ReinforcementLearningPlanner, minilink.Uniform, minilink.graphical.catalog.Circle, minilink.graphical.catalog.Line, minilink.graphical.catalog.Point, minilink.graphical.catalog.point_pose, minilink.interfaces.gymnasium.Sys2Gym.

| Line | Call (static) | Positional | Keywords |
| --- | --- | --- | --- |
| 389 | `super().__init__` | 0 | state_dim=4, input_dim=2, output_dim=4, expose_state=true |
| 389 | `super` | 0 |  |
| 399 | `Line` | 1 | color='gray' |
| 400 | `Point` | 1 | color='green', size=8 |
| 402 | `Circle` | 0 | radius=2.0, color='blue', fill=true |
| 409 | `point_pose` | 1 |  |
| 412 | `Particle` | 0 |  |
| 414 | `QuadraticCost.from_system` | 1 | x_bar='X_TARGET', Q='Q', R='R' |
| 416 | `PlanningProblem` | 1 | cost='cost', horizon='np.inf', X='plant.state.box', penalize_failure=true, failure_cost='PENALTY', x0='Uniform([0.0, 0.0, 0.0, 0.0], [SIZE, SIZE, 0.0, 0.0])', U='plant.input_box' |
| 422 | `Uniform` | 2 |  |
| 426 | `Sys2Gym.from_problem` | 1 | dt='DT', episode_length='T_EPISODE', solver='euler' |
| 430 | `ReinforcementLearningPlanner` | 1 | dt='DT', episode_length='T_EPISODE', gamma=0.99 |
| 431 | `rl.solve` | 0 | n_timesteps=500000 |
| 435 | `ctl.plot_control_law` | 0 |  |
| 439 | `closed_loop.compute_trajectory` | 0 | tf='T_EPISODE', dt='DT', verbose=false |
| 441 | `closed_loop.animate` | 1 |  |

Composition (static): line 438 `ctl @ plant`.

Attributes set on minilink objects (static): `plant.x0`, `self.inputs['u'].labels`, `self.inputs['u'].lower`, `self.inputs['u'].upper`, `self.name`, `self.skin`, `self.state.labels`, `self.state.lower`, `self.state.upper`.

### `reinforcement_learning/stablebaseline_bridge/drone_ppo_sb3.ipynb` (GRO860)

**static (Stable-Baselines3 not installed).** The minilink calls below are read from the code, not run.

Imports: minilink.CostFunction, minilink.Drone2D, minilink.Gaussian, minilink.interfaces.gymnasium.SB3Controller, minilink.interfaces.gymnasium.Sys2Gym.

| Line | Call (static) | Positional | Keywords |
| --- | --- | --- | --- |
| 19 | `super().__init__` | 0 |  |
| 19 | `super` | 0 |  |
| 42 | `super().f` | 4 |  |
| 42 | `self.thrust` | 1 |  |
| 42 | `super` | 0 |  |
| 46 | `super().get_dynamic_geometry` | 4 |  |
| 46 | `self.thrust` | 1 |  |
| 46 | `super` | 0 |  |
| 49 | `NormalizedDrone2D` | 0 |  |
| 53 | `plant.compute_trajectory` | 0 | u='lambda t: np.array([0.01, -0.01])', tf=5.0, n_samples=2001 |
| 56 | `plant.plot_trajectory` | 1 |  |
| 57 | `plant.animate` | 1 |  |
| 97 | `CustomCostFunction` | 0 |  |
| 102 | `Sys2Gym` | 2 | dt=0.05, x0='Gaussian(plant.x0, [5.0, 5.0, 1.0, 1.0, 1.0, 0.2])' |
| 103 | `Gaussian` | 2 |  |
| 109 | `SB3Controller` | 1 | sys='plant' |
| 111 | `ppo_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=0 |
| 112 | `ppo_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=1 |
| 117 | `ppo_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=0 |
| 118 | `ppo_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=1 |
| 122 | `ppo_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=0 |
| 123 | `ppo_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=1 |
| 129 | `cl_sys.plot_diagram` | 0 |  |
| 131 | `cl_sys.compute_trajectory` | 0 | tf=10.0, dt=0.01 |
| 132 | `cl_sys.plot_trajectory` | 1 |  |
| 135 | `cl_sys.plot_cost` | 1 | of='plant' |
| 136 | `cl_sys.compute_cost` | 1 | of='plant' |
| 138 | `cl_sys.animate` | 1 |  |

Composition (static): line 127 `ppo_ctl @ plant`.

Attributes set on minilink objects (static): `cl_sys.name`, `plant.x0`, `self.EPS`, `self.Q`, `self.R`, `self.inputs['u'].lower`, `self.inputs['u'].units`, `self.inputs['u'].upper`, `self.ontarget_check`, `self.params['inertia']`, `self.params['mass']`, `self.state.lower`, `self.state.upper`, `self.thrust2weight`, `self.weight`, `self.x_target`.

### `reinforcement_learning/stablebaseline_bridge/pendulum_value_iteration_vs_lqr_vs_ppo_sb3.ipynb` (GRO860)

**static (Stable-Baselines3 not installed).** The minilink calls below are read from the code, not run.

Imports: minilink.DiagramSystem, minilink.DynamicProgrammingPlanner, minilink.InvertedPendulum, minilink.PlanningProblem, minilink.QuadraticCost, minilink.StateSpaceGrid, minilink.Uniform, minilink.interfaces.gymnasium.SB3Controller, minilink.interfaces.gymnasium.Sys2Gym, minilink.lqr.

| Line | Call (static) | Positional | Keywords |
| --- | --- | --- | --- |
| 35 | `InvertedPendulum` | 0 |  |
| 55 | `QuadraticCost.from_system` | 1 | x_bar='UPRIGHT', Q='Q', R='R' |
| 65 | `PlanningProblem` | 1 | cost='cost', U='plant.input_box' |
| 67 | `DynamicProgrammingPlanner` | 1 | x_grid='X_GRID', u_grid='U_GRID', dt='DT', tol='TOL', max_iterations=2000, out_of_bound_cost='INF' |
| 78 | `planner.solve` | 0 | verbose=true |
| 81 | `planner.plot_cost_to_go` | 0 | jmax='INF' |
| 85 | `lqr` | 3 | x_bar='UPRIGHT' |
| 89 | `Sys2Gym` | 2 | dt='DT', episode_length='TF', x0='Uniform([-np.pi, -6.0], [+np.pi, +6.0])' |
| 90 | `Uniform` | 2 |  |
| 119 | `SB3Controller` | 1 |  |
| 126 | `grid.states.astype` | 1 |  |
| 128 | `planner.plot_control_law` | 0 |  |
| 129 | `grid.plot_cost_to_go` | 1 | vmin='-TORQUE', vmax='TORQUE', cmap='bwr', title='LQR control law' |
| 132 | `grid.plot_cost_to_go` | 1 | vmin='-TORQUE', vmax='TORQUE', cmap='bwr', title='PPO policy u[0]' |
| 141 | `diagram.plot_diagram` | 0 |  |
| 143 | `diagram.compute_trajectory` | 0 | tf='TF', n_samples='n_samples', solver='euler', record=["plant:u"] |

Attributes set on minilink objects (static): `cost.Q[0, 0]`, `cost.Q[1, 1]`, `cost.R[0, 0]`, `diagram.name`, `env.clipping_states`, `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.params['I']`, `plant.params['d']`, `plant.params['gravity']`, `plant.params['l']`, `plant.params['m']`, `plant.state.lower`, `plant.state.upper`, `plant.x0`.

