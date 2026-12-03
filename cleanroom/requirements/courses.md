# Requirements inventory: the course notebooks

The 20 notebooks on the two course lists of the teaching repository (`courses/gro501.md`, `courses/gro860.md`), run headless against this worktree's minilink with tracing on. Facts only: what each notebook calls, with which options, what it builds and which library lines it executes. The same data for scripts is [courses.json](courses.json); the tools that produced it are in [courses_trace/](courses_trace/).

- teaching commit `3b7442e` (`origin/dev-alex`); minilink: this worktree, library last changed in `9ed73367`; Python 3.13.18; 4 cores, shared with one other agent; traced runs two at a time.
- Method: Each notebook's code cells written out as one script and executed cell by cell in one namespace from the notebook's folder (Agg backend, figures closed after each cell, MINILINK_HEADLESS=1, first error stops the run, 1200 s limit). Traced run: coverage.py line coverage over minilink/ and a sys.monitoring PY_START hook that records each call whose caller frame is the script and whose callee code is under minilink/ (bound arguments summarized; 'explicit' = the names the call site passes, read from the script's syntax tree; operators and callbacks have no explicit list). Plain run: the same, untraced, for the wall time. Static record: the syntax tree alone (names imported from minilink and what is assigned from them).
- python-control (imported by two GRO501 notebooks for their comparison part) was installed outside the shared environment for these runs only.

## The set at a glance

| Course | Notebook | Mode | Ran to the end | Wall time, plain [s] | Traced [s] | Calls into minilink (sites) | minilink modules executed |
| --- | --- | --- | --- | --- | --- | --- | --- |
| GRO501 | `control/numpy_state_space.ipynb` | traced | completed | — | 2.12 | 17 | 73 |
| GRO501 | `control/cartpole_static_controller.ipynb` | traced | completed | — | 1.14 | 15 | 92 |
| GRO501 | `control/cartpole_dynamic_controller.ipynb` | traced | completed | — | 3.86 | 35 | 96 |
| GRO501 | `optimal_control/racecar_toward_mpc.ipynb` | traced | missing trace | — | — | 93 (static) | — |
| GRO501 | `control/siso_transfer_function_analysis.ipynb` | traced | completed | — | 5.47 | 14 | 69 |
| GRO501 | `dynamics/ode_simulation.ipynb` | traced | completed | — | 0.86 | 23 | 87 |
| GRO860 | `reinforcement_learning/drone_ppo.ipynb` | traced | missing trace | — | — | 30 (static) | — |
| GRO860 | `dynamic_programming/pendulum_value_iteration.ipynb` | traced | missing trace | — | — | 14 (static) | — |
| GRO860 | `dynamic_programming/grid_world_dynamic_programming.ipynb` | traced | missing trace | — | — | 12 (static) | — |
| GRO860 | `dynamic_programming/pendulum_value_iteration_vs_lqr.ipynb` | traced | missing trace | — | — | 20 (static) | — |
| GRO860 | `optimal_control/cartpole_lqr.ipynb` | traced | missing trace | — | — | 38 (static) | — |
| GRO860 | `dynamic_programming/double_integrator_minimum_time.ipynb` | traced | missing trace | — | — | 23 (static) | — |
| GRO860 | `dynamic_programming/double_integrator_policy_evaluation.ipynb` | traced | missing trace | — | — | 28 (static) | — |
| GRO860 | `machine_learning/sgd_line.ipynb` | traced | missing trace | — | — | 0 (static) | — |
| GRO860 | `dynamic_programming/pendulum_cost_to_go_approximation.ipynb` | traced | missing trace | — | — | 30 (static) | — |
| GRO860 | `reinforcement_learning/pendulum_value_iteration_vs_lqr_vs_rl.ipynb` | traced | missing trace | — | — | 21 (static) | — |
| GRO860 | `reinforcement_learning/gymnasium_interface.ipynb` | traced | missing trace | — | — | 38 (static) | — |
| GRO860 | `reinforcement_learning/stablebaseline_bridge/particle_gymnasium_sb3.ipynb` | static (Stable-Baselines3 not installed) | not run | — | — | 16 (static) | — |
| GRO860 | `reinforcement_learning/stablebaseline_bridge/drone_ppo_sb3.ipynb` | static (Stable-Baselines3 not installed) | not run | — | — | 28 (static) | — |
| GRO860 | `reinforcement_learning/stablebaseline_bridge/pendulum_value_iteration_vs_lqr_vs_ppo_sb3.ipynb` | static (Stable-Baselines3 not installed) | not run | — | — | 16 (static) | — |

## String options the set's calls took

Every argument of a string value at a call from a notebook into minilink, with whether the notebook passed it or the default supplied it, and the callee with the notebook. Port names and labels are included as they come.

| Parameter | Value | How | Callee (notebook) |
| --- | --- | --- | --- |
| `backend` | `numpy` | default | DynamicSimulation.compute_trajectory (cartpole_dynamic_controller), DynamicSimulation.compute_trajectory (cartpole_static_controller), DynamicSimulation.compute_trajectory (ode_simulation) |
| `color` | `black` | default | spring_between (ode_simulation) |
| `color` | `blue` | passed | Box (ode_simulation) |
| `color` | `red` | passed | Arrow (ode_simulation) |
| `dependencies` | `all` | passed | System.add_output_port (ode_simulation) |
| `e_int_max` | `inf` | default | PID (siso_transfer_function_analysis) |
| `e_int_min` | `-inf` | default | PID (siso_transfer_function_analysis) |
| `hold` | `zoh` | default | WhiteNoise (cartpole_dynamic_controller) |
| `id` | `r` | passed | System.add_input_port (cartpole_dynamic_controller), System.add_input_port (cartpole_static_controller), System.add_input_port (ode_simulation), System.add_output_port (ode_simulation) |
| `id` | `u` | passed | System.add_output_port (cartpole_dynamic_controller), System.add_output_port (cartpole_static_controller), System.add_output_port (ode_simulation) |
| `id` | `y` | passed | System.add_input_port (cartpole_dynamic_controller), System.add_input_port (cartpole_static_controller), System.add_input_port (ode_simulation) |
| `id` | `z` | passed | System.add_output_port (cartpole_dynamic_controller) |
| `method` | `auto` | default | LinearPlotting.plot_bode (siso_transfer_function_analysis), LinearPlotting.plot_pzmap (siso_transfer_function_analysis), LinearPlotting.plot_root_locus (siso_transfer_function_analysis), LinearPlotting.plot_step_response (siso_transfer_function_analysis), controllability (numpy_state_space), kalman (numpy_state_space), linearize (cartpole_dynamic_controller), observability (numpy_state_space) … and 4 more |
| `port` | `y` | default | WhiteNoise (cartpole_dynamic_controller) |
| `ports` | `error` | default | PID (siso_transfer_function_analysis) |
| `record` | `plant` | default | DynamicSimulation.compute_trajectory (cartpole_dynamic_controller), DynamicSimulation.compute_trajectory (cartpole_static_controller), DynamicSimulation.compute_trajectory (ode_simulation) |
| `renderer` | `matplotlib` | default | DynamicPlotting.plot_phase_plane (cartpole_static_controller), DynamicPlotting.plot_phase_plane (ode_simulation), LinearPlotting.plot_bode (siso_transfer_function_analysis), LinearPlotting.plot_pzmap (siso_transfer_function_analysis), LinearPlotting.plot_root_locus (siso_transfer_function_analysis), LinearPlotting.plot_step_response (siso_transfer_function_analysis), SystemAnimation.animate (cartpole_dynamic_controller), SystemAnimation.animate (cartpole_static_controller) … and 5 more |
| `solver_warnings` | `warn` | default | DynamicSimulation.compute_trajectory (cartpole_dynamic_controller), DynamicSimulation.compute_trajectory (cartpole_static_controller), DynamicSimulation.compute_trajectory (ode_simulation) |
| `source_port_id` | `u` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `source_port_id` | `y` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `source_sys_id` | `controller` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `source_sys_id` | `measurement_noise` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `source_sys_id` | `plant` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `source_sys_id` | `process_noise` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `style` | `-` | default | Arrow (ode_simulation) |
| `sys_id` | `controller` | passed | DiagramSystem.add_subsystem (cartpole_dynamic_controller) |
| `sys_id` | `measurement_noise` | passed | DiagramSystem.add_subsystem (cartpole_dynamic_controller) |
| `sys_id` | `plant` | passed | DiagramSystem.add_subsystem (cartpole_dynamic_controller) |
| `sys_id` | `process_noise` | passed | DiagramSystem.add_subsystem (cartpole_dynamic_controller) |
| `target_port_id` | `d` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `target_port_id` | `n` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `target_port_id` | `u` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `target_port_id` | `y` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `target_sys_id` | `controller` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `target_sys_id` | `plant` | passed | WiredDiagramMixin.connect (cartpole_dynamic_controller) |
| `u_max` | `inf` | default | PID (siso_transfer_function_analysis) |
| `u_min` | `-inf` | default | PID (siso_transfer_function_analysis) |

## Catalog plants, blocks and controllers built, across the set

A class counts when its `__init__` ran during the notebook, built by the script or inside the library; *by script* when the call came from the notebook's code.

**Catalog plants**

| Class | Notebooks (by script ✓) |
| --- | --- |
| `minilink.dynamics.catalog.mass_spring_damper.linear.SingleMass` | numpy_state_space ✓ |
| `minilink.dynamics.catalog.pendulum.cartpole.CartPole` | cartpole_static_controller ✓, cartpole_dynamic_controller ✓ |
| `minilink.dynamics.catalog.pendulum.cartpole.NoisyCartPole` | cartpole_dynamic_controller ✓ |

**Blocks**

| Class | Notebooks (by script ✓) |
| --- | --- |
| `minilink.blocks.routing.Error` | siso_transfer_function_analysis |
| `minilink.blocks.sources.WhiteNoise` | cartpole_dynamic_controller ✓ |
| `minilink.blocks.transfer_function.TransferFunction` | numpy_state_space, siso_transfer_function_analysis ✓ |

**Controllers and observers**

| Class | Notebooks (by script ✓) |
| --- | --- |
| `minilink.control.siso.PID` | siso_transfer_function_analysis ✓ |
| `minilink.control.state.StateFeedback` | numpy_state_space |
| `minilink.estimation.observer.StateObserver` | numpy_state_space |

**Other systems (diagrams, policies, wrappers)**

| Class | Notebooks (by script ✓) |
| --- | --- |
| `minilink.core.diagram.DiagramSystem` | cartpole_static_controller, cartpole_dynamic_controller ✓, siso_transfer_function_analysis, ode_simulation |
| `minilink.dynamics.abstraction.state_space.LinearizedSystem` | numpy_state_space, cartpole_dynamic_controller |

**Systems the notebooks write themselves**

| Class | Notebooks (by script ✓) |
| --- | --- |
| `CustomController (from `minilink.core.system.System`)` | cartpole_static_controller ✓ |
| `InputSignal (from `minilink.core.system.System`)` | ode_simulation ✓ |
| `LQG_Controller (from `minilink.core.system.DynamicSystem`)` | cartpole_dynamic_controller ✓ |
| `MyCustomController (from `minilink.core.system.System`)` | ode_simulation ✓ |
| `NonlinearMassSpringDamper (from `minilink.core.system.DynamicSystem`)` | ode_simulation ✓ |
| `ReferenceSignal (from `minilink.core.system.System`)` | ode_simulation ✓ |

Static notebooks (not run): the plants and blocks their code names are in their own sections below.

## Per notebook

### `control/numpy_state_space.ipynb` (GRO501)

Ran to the end: **yes**. Wall time None s plain, 2.12 s traced; 32 code cells.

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

<details><summary>Modules executed: 73 (3408 lines)</summary>

`minilink` 13/15, `analysis` 4/4, `analysis.derivatives` 34/47, `analysis.frequency` 69/176, `analysis.linear` 87/278, `analysis.linearization` 229/321, `analysis.riccati` 17/45, `analysis.structural` 50/60, `blocks` 4/4, `blocks.transfer_function` 37/84, `catalog` 4/4, `control` 4/4, `control.design` 65/160, `control.state` 42/152, `core` 4/4, `core.assembly` 37/256, `core.backends` 65/92, `core.compile.compiler` 89/208, `core.compile.evaluators.base` 76/252, `core.compile.evaluators.compiled` 42/76, `core.compile.evaluators.diagram` 34/183, `core.compile.evaluators.discrete` 74/446, `core.compile.evaluators.dynamic` 38/42, `core.compile.evaluators.jacobian` 92/219, `core.compile.evaluators.static` 12/25, `core.compile.evaluators.stepping` 23/150, `core.compile.plan` 125/273, `core.costs` 104/381, `core.diagram` 19/109, `core.discrete.sampled_diagram` 41/217, `core.discrete.sampled_system` 76/253, `core.discrete.step_diagram` 14/52, `core.discrete.step_system` 12/26, `core.distributions` 71/225, `core.exports` 17/19, `core.facades.analysis` 10/22, `core.facades.animation` 8/28, `core.facades.plotting` 24/78, `core.facades.simulation` 29/235, `core.fields` 141/510, `core.inspect` 41/157, `core.kinematics` 13/87, `core.options` 3/11, `core.params` 153/450, `core.roles` 39/113, `core.sets` 103/308, `core.shaping` 27/64, `core.signals` 66/100, `core.system` 117/230, `core.topology` 6/61, `core.trajectory` 53/192, `core.wiring` 77/346, `dynamics` 4/4, `dynamics.abstraction.state_space` 138/255, `dynamics.catalog.mass_spring_damper` 2/2, `dynamics.catalog.mass_spring_damper.linear` 69/218, `estimation` 4/4, `estimation.design` 33/53, `estimation.observer` 63/91, `graphical` 4/4, `graphical.animation` 2/6, `graphical.animation.primitives` 55/326, `graphical.catalog` 10/10, `graphical.catalog.shapes` 14/124, `graphical.common.animation_result` 28/63, `graphical.common.environment` 32/86, `graphical.common.matplotlib_style` 14/32, `graphical.common.plot_result` 26/59, `graphical.common.show` 17/44, `graphical.control` 2/2, `graphical.control.style` 34/42, `graphical.figure` 128/145, `graphical.figure_renderers.matplotlib` 95/194

</details>

### `control/cartpole_static_controller.ipynb` (GRO501)

Ran to the end: **yes**. Wall time None s plain, 1.14 s traced; 10 code cells.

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

Attributes set on minilink objects (static): `self.K`, `self.name`, `sys.x0[0]`, `sys.x0[1]`, `sys.x0`.

<details><summary>Modules executed: 92 (4244 lines)</summary>

`minilink` 13/15, `blocks` 4/4, `blocks.routing` 20/84, `catalog` 4/4, `core` 4/4, `core.assembly` 77/256, `core.backends` 41/92, `core.closed_loop` 108/266, `core.compile.compiler` 117/208, `core.compile.evaluators.base` 81/252, `core.compile.evaluators.compiled` 42/76, `core.compile.evaluators.diagram` 86/183, `core.compile.evaluators.discrete` 74/446, `core.compile.evaluators.dynamic` 24/42, `core.compile.evaluators.jacobian` 29/219, `core.compile.evaluators.static` 12/25, `core.compile.evaluators.stepping` 23/150, `core.compile.plan` 184/273, `core.diagram` 51/109, `core.discrete.sampled_diagram` 41/217, `core.discrete.sampled_system` 76/253, `core.discrete.step_diagram` 14/52, `core.discrete.step_system` 12/26, `core.distributions` 71/225, `core.exports` 15/19, `core.facades.analysis` 10/22, `core.facades.animation` 13/28, `core.facades.plotting` 37/78, `core.facades.simulation` 45/235, `core.inspect` 18/157, `core.kinematics` 30/87, `core.options` 3/11, `core.params` 152/450, `core.reporting` 6/20, `core.roles` 53/113, `core.sets` 103/308, `core.signals` 66/100, `core.system` 129/230, `core.topology` 38/61, `core.trajectory` 90/192, `core.wiring` 245/346, `dynamics` 4/4, `dynamics.abstraction.mechanical` 61/94, `dynamics.catalog.pendulum` 4/4, `dynamics.catalog.pendulum.cartpole` 131/238, `dynamics.catalog.pendulum.double_pendulum` 22/136, `dynamics.catalog.pendulum.pendulum` 42/203, `graphical` 4/4, `graphical.animation` 6/6, `graphical.animation.animator` 76/134, `graphical.animation.camera` 14/39, `graphical.animation.drawables` 22/91, `graphical.animation.primitives` 125/326, `graphical.animation.renderers.matplotlib_frames` 43/195, `graphical.animation.renderers.matplotlib_renderer` 46/323, `graphical.animation.renderers.meshcat_renderer` 85/675, `graphical.animation.renderers.plotly_renderer` 46/261, `graphical.animation.renderers.pygame_renderer` 21/211, `graphical.animation.renderers.renderer` 23/47, `graphical.animation.renderers.timing` 22/23, `graphical.animation.visualization` 34/35, `graphical.catalog` 10/10, `graphical.catalog.shapes` 14/124, `graphical.common.animation_result` 34/63, `graphical.common.environment` 34/86, `graphical.common.labels` 12/13, `graphical.common.matplotlib_style` 19/32, `graphical.common.plot_result` 27/59, `graphical.common.plotly_style` 8/8, `graphical.common.show` 17/44, `graphical.diagrams` 4/4, `graphical.diagrams.dot` 97/140, `graphical.diagrams.export` 17/24, `graphical.diagrams.topology` 103/170, `graphical.figure` 128/145, `graphical.figure_renderers.matplotlib` 100/194, `graphical.meshes` 28/261, `graphical.phase_plane` 2/2, `graphical.phase_plane.phase_plane` 92/147, `graphical.signals` 2/2, `graphical.signals.signal_colors` 35/38, `graphical.signals.time_signals` 121/260, `simulation` 4/4, `simulation.input_coercion` 13/74, `simulation.sim_reporting` 6/72, `simulation.simulator` 125/171, `simulation.solver_warnings` 15/44, `simulation.solvers.euler_fixed` 7/27, `simulation.solvers.rk4_fixed` 9/45, `simulation.solvers.scipy_ivp` 34/76, `simulation.solvers.solver` 13/51, `simulation.time_grid` 22/61

</details>

### `control/cartpole_dynamic_controller.ipynb` (GRO501)

Ran to the end: **yes**. Wall time None s plain, 3.86 s traced; 11 code cells.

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

Attributes set on minilink objects (static): `self.A`, `self.B`, `self.C`, `self.D`, `self.K`, `self.L`, `self.name`, `sys.inputs['u'].lower[0]`, `sys.inputs['u'].upper[0]`, `sys.x0[0]`, `sys.x0[1]`, `sys2.x0[0]`, `sys2.x0[1]`.

<details><summary>Modules executed: 96 (4669 lines)</summary>

`minilink` 13/15, `analysis` 4/4, `analysis.derivatives` 34/47, `analysis.linearization` 173/321, `blocks` 4/4, `blocks.routing` 20/84, `blocks.sources` 90/184, `catalog` 4/4, `core` 4/4, `core.assembly` 37/256, `core.backends` 65/92, `core.compile.compiler` 124/208, `core.compile.evaluators.base` 111/252, `core.compile.evaluators.compiled` 42/76, `core.compile.evaluators.diagram` 91/183, `core.compile.evaluators.discrete` 74/446, `core.compile.evaluators.dynamic` 38/42, `core.compile.evaluators.jacobian` 94/219, `core.compile.evaluators.static` 12/25, `core.compile.evaluators.stepping` 59/150, `core.compile.plan` 181/273, `core.diagram` 51/109, `core.discrete.sampled_diagram` 41/217, `core.discrete.sampled_system` 76/253, `core.discrete.step_diagram` 14/52, `core.discrete.step_system` 12/26, `core.distributions` 109/225, `core.exports` 15/19, `core.facades.analysis` 10/22, `core.facades.animation` 13/28, `core.facades.plotting` 32/78, `core.facades.simulation` 43/235, `core.inspect` 18/157, `core.kinematics` 30/87, `core.options` 4/11, `core.params` 170/450, `core.reporting` 6/20, `core.roles` 37/113, `core.sets` 103/308, `core.signals` 66/100, `core.system` 127/230, `core.topology` 37/61, `core.trajectory` 91/192, `core.wiring` 224/346, `dynamics` 4/4, `dynamics.abstraction.mechanical` 61/94, `dynamics.abstraction.state_space` 109/255, `dynamics.catalog.pendulum` 4/4, `dynamics.catalog.pendulum.cartpole` 148/238, `dynamics.catalog.pendulum.double_pendulum` 22/136, `dynamics.catalog.pendulum.pendulum` 42/203, `graphical` 4/4, `graphical.animation` 6/6, `graphical.animation.animator` 82/134, `graphical.animation.camera` 33/39, `graphical.animation.drawables` 22/91, `graphical.animation.primitives` 147/326, `graphical.animation.renderers.matplotlib_frames` 43/195, `graphical.animation.renderers.matplotlib_renderer` 46/323, `graphical.animation.renderers.meshcat_renderer` 85/675, `graphical.animation.renderers.plotly_renderer` 46/261, `graphical.animation.renderers.pygame_renderer` 21/211, `graphical.animation.renderers.renderer` 23/47, `graphical.animation.renderers.timing` 22/23, `graphical.animation.visualization` 34/35, `graphical.catalog` 10/10, `graphical.catalog.shapes` 14/124, `graphical.common.animation_result` 34/63, `graphical.common.environment` 34/86, `graphical.common.labels` 7/13, `graphical.common.matplotlib_style` 19/32, `graphical.common.plot_result` 27/59, `graphical.common.plotly_style` 8/8, `graphical.common.show` 17/44, `graphical.control` 2/2, `graphical.control.style` 24/42, `graphical.diagrams` 4/4, `graphical.diagrams.dot` 89/140, `graphical.diagrams.export` 17/24, `graphical.diagrams.topology` 98/170, `graphical.figure` 128/145, `graphical.figure_renderers.matplotlib` 90/194, `graphical.meshes` 28/261, `graphical.signals` 2/2, `graphical.signals.signal_colors` 33/38, `graphical.signals.time_signals` 107/260, `simulation` 4/4, `simulation.input_coercion` 13/74, `simulation.sim_reporting` 6/72, `simulation.simulator` 124/171, `simulation.solver_warnings` 22/44, `simulation.solvers.euler_fixed` 7/27, `simulation.solvers.rk4_fixed` 19/45, `simulation.solvers.scipy_ivp` 11/76, `simulation.solvers.solver` 29/51, `simulation.time_grid` 35/61

</details>

### `optimal_control/racecar_toward_mpc.ipynb` (GRO501)

**No trace yet.**

Imports: minilink.Demux, minilink.DiagramSystem, minilink.PID, minilink.PlanningProblem, minilink.QuadraticCost, minilink.TrajectoryOptimizationPlanner, minilink.UdeSRacecar, minilink.UdeSRacecarDyn, minilink.control.ModelPredictiveController, minilink.graphical.catalog.racecar_skin.racecar_skin_2d, minilink.graphical.catalog.racecar_skin.racecar_skin_3d, minilink.planning.MPPIPlanner, minilink.planning.ReferenceTrack, minilink.planning.Scene, minilink.planning.Sphere, minilink.planning.circuit_waypoints, minilink.planning.from_waypoints, minilink.planning.mount, minilink.planning.point_probe, minilink.planning.quadratic_excess, minilink.planning.quadratic_hinge, minilink.planning.spatial.plotting.plot_cost_field, minilink.planning.trajectory_optimization.mpc.mpc_animation_overlays, minilink.planning.trajectory_optimization.mpc.plant_run.

| Line | Call (static) | Positional | Keywords |
| --- | --- | --- | --- |
| 43 | `circuit_waypoints` | 0 | length=6.0, width=4.0, radius=1.0 |
| 44 | `ReferenceTrack` | 1 | half_width=0.6 |
| 44 | `from_waypoints` | 1 |  |
| 45 | `Scene` | 0 | obstacles='[\n        Sphere((0.0, 2.0), 0.15),\n        Sphere((-2... |
| 47 | `Sphere` | 2 |  |
| 48 | `Sphere` | 2 |  |
| 52 | `scene.plot` | 0 | show=false, show_density=false |
| 53 | `track.plot` | 0 | ax='scene_plot.axes' |
| 54 | `scene_plot.show` | 0 |  |
| 56 | `UdeSRacecar` | 0 |  |
| 70 | `mount` | 1 | on='car' |
| 70 | `point_probe` | 0 |  |
| 71 | `QuadraticCost.from_system` | 1 | Q='np.zeros((3, 3))', R='np.diag([2.0, 1.0])', u_bar='np.array([V_REF, 0.0])' |
| 74 | `track.corridor_field(probe).as_cost` | 0 | weight=20.0, shaping='quadratic_hinge()' |
| 74 | `track.corridor_field` | 1 |  |
| 74 | `quadratic_hinge` | 0 |  |
| 75 | `scene.clearance_field(probe).as_cost` | 0 | weight=40.0, shaping='quadratic_hinge(threshold=0.2)' |
| 75 | `scene.clearance_field` | 1 |  |
| 76 | `quadratic_hinge` | 0 | threshold=0.2 |
| 79 | `track.distance_field(probe).as_cost` | 0 | weight=1.0, shaping='quadratic_excess()' |
| 79 | `track.distance_field` | 1 |  |
| 79 | `quadratic_excess` | 0 |  |
| 88 | `path[:, 0].min` | 0 |  |
| 88 | `path[:, 0].max` | 0 |  |
| 89 | `path[:, 1].min` | 0 |  |
| 89 | `path[:, 1].max` | 0 |  |
| 91 | `plot_cost_field` | 1 | bounds='bounds', state_dim='car.n', grid_shape=[120, 120], u='np.zeros(car.m)', log_scale=true, title='$g_{\\mathrm{lane}} + g_{\\mathrm{obs}}$', show=false |
| 101 | `scene.plot` | 0 | ax='field_plot.axes', bounds='bounds', show_density=false, title='' |
| 102 | `track.plot` | 0 | ax='field_plot.axes', bounds='bounds', title='' |
| 103 | `field_plot.show` | 0 |  |
| 105 | `PlanningProblem` | 0 | sys='car', x0='x0', cost='cost', horizon='MPC_HORIZON', U='car.input_box' |
| 108 | `TrajectoryOptimizationPlanner` | 1 | n_steps='N_STEPS', transcription='direct_collocation', backend='jax', method='slsqp', options={"maxiter": 100, "ftol": 0.001} |
| 117 | `planner.solve` | 0 | verbose=true |
| 120 | `planner.plot_trajectory` | 0 |  |
| 122 | `planner.animate` | 0 |  |
| 124 | `ModelPredictiveController` | 1 | delay=false, warm_start=true |
| 127 | `diagram.plot_diagram` | 0 |  |
| 129 | `diagram.compute_trajectory` | 0 | tf='TF', dt=0.01 |
| 130 | `mpc_animation_overlays` | 2 | loop='diagram', scene='scene', track='track' |
| 132 | `diagram.plot_trajectory` | 0 | signals="{'plant:u'}" |
| 135 | `diagram.animate` | 0 | overlays='overlays' |
| 139 | `diagram.animate` | 0 | overlays='overlays', renderer='meshcat', is_3d=true |
| 158 | `MPPIPlanner` | 1 | dt='MPC_DT', n_rollouts='N_SAMPLES', temperature='TEMPERATURE', noise='np.square(NOISE_STD)', control_cost=1.0 |
| 167 | `ModelPredictiveController` | 1 | delay=false |
| 170 | `loop_mppi.compute_trajectory` | 0 | tf='TF', dt=0.01 |
| 171 | `mpc_animation_overlays` | 2 | loop='loop_mppi', scene='scene', track='track', samples=32 |
| 175 | `loop_mppi.plot_trajectory` | 0 | signals="{'plant:u'}" |
| 179 | `loop_mppi.animate` | 0 | overlays='overlays_mppi' |
| 181 | `plant_run` | 2 |  |
| 182 | `plant_run` | 2 |  |
| 184 | `scene.plot` | 0 | show=false, show_density=false |
| 186 | `track.plot` | 0 | ax='ax', title='' |
| 187 | `ax.plot` | 2 | color='tab:green', label='SLSQP (§8)' |
| 188 | `ax.plot` | 2 | color='tab:purple', label='MPPI' |
| 189 | `ax.legend` | 0 |  |
| 190 | `laps.show` | 0 |  |
| 200 | `Scene` | 0 | obstacles='[\n        Sphere((0.0, 1.8), 0.15),\n        Sphere((1.... |
| 202 | `Sphere` | 2 |  |
| 203 | `Sphere` | 2 |  |
| 204 | `Sphere` | 2 |  |
| 205 | `Sphere` | 2 |  |
| 209 | `UdeSRacecarDyn` | 0 | named_ports=true, wheel_angles=true |
| 229 | `DiagramSystem` | 0 |  |
| 230 | `inner.add_subsystem` | 2 |  |
| 230 | `Demux` | 1 |  |
| 231 | `inner.add_subsystem` | 2 |  |
| 232 | `PID` | 0 | Kp='KP', Ki='KI', Kd='KD', tau='TAU', ports='reference', u_min='-plant.params["P_max"]', u_max='plant.params["P_max"]' |
| 243 | `inner.add_subsystem` | 2 |  |
| 244 | `inner.add_subsystem` | 2 |  |
| 244 | `Demux` | 1 | port='y' |
| 245 | `inner.add_input_port` | 1 | dim=2 |
| 246 | `inner.connect` | 4 |  |
| 247 | `inner.connect` | 4 |  |
| 248 | `inner.connect` | 4 |  |
| 249 | `inner.connect` | 4 |  |
| 250 | `inner.connect` | 4 |  |
| 251 | `inner.connect` | 4 |  |
| 252 | `inner.connect_new_output_port` | 3 |  |
| 254 | `inner.plot_diagram` | 0 |  |
| 256 | `QuadraticCost.from_system` | 1 | Q='np.zeros((3, 3))', R='np.diag([2.0, 1.0])', u_bar='np.array([V_REF_DYN, 0.0])' |
| 259 | `scene_dyn.clearance_field(probe).as_cost` | 0 | weight=40.0, shaping='quadratic_hinge(threshold=0.2)' |
| 259 | `scene_dyn.clearance_field` | 1 |  |
| 260 | `quadratic_hinge` | 0 | threshold=0.2 |
| 264 | `TrajectoryOptimizationPlanner` | 1 | n_steps=20, transcription='direct_collocation', backend='jax', method='slsqp', options={"maxiter": 40, "ftol": 0.05} |
| 265 | `PlanningProblem` | 0 | sys='car', x0='x0', cost='cost_dyn', horizon='MPC_HORIZON_DYN', U='car.input_box' |
| 272 | `ModelPredictiveController` | 1 | delay=false |
| 276 | `hybrid.plot_diagram` | 0 |  |
| 278 | `hybrid.compute_trajectory` | 0 | tf='TF_DYN', dt=0.002 |
| 279 | `result_dyn.of` | 1 |  |
| 280 | `mpc_animation_overlays` | 2 | loop='hybrid', scene='scene_dyn', track='track', traj='car_run', trail=false |
| 290 | `plant.plot_trajectory` | 1 | signals=["speed", "grip"] |
| 293 | `hybrid.animate` | 0 | overlays='overlays_dyn' |
| 297 | `hybrid.animate` | 0 | overlays='overlays_dyn', renderer='meshcat', is_3d=true |

Composition (static): line 81 `quad + centering + corridor + obstacle`; line 81 `quad + centering + corridor`; line 81 `quad + centering`; line 125 `mpc % MPC_DT @ car`; line 168 `mpc_mppi % MPC_DT @ car`; line 262 `quad_dyn + corridor + obstacle_dyn`; line 262 `quad_dyn + corridor`; line 274 `mpc_dyn % MPC_DT_DYN @ inner`.

Attributes set on minilink objects (static): `car.camera_follow_frame`, `car.camera_scale`, `car.inputs['u'].lower`, `car.inputs['u'].upper`, `car.skin`, `car.x0`, `plant.camera_follow_frame`, `plant.camera_scale`, `plant.params['terrain']['friction']`, `plant.skin`, `plant.x0`.

### `control/siso_transfer_function_analysis.ipynb` (GRO501)

Ran to the end: **yes**. Wall time None s plain, 5.47 s traced; 34 code cells.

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

<details><summary>Modules executed: 69 (3927 lines)</summary>

`minilink` 13/15, `analysis` 4/4, `analysis.derivatives` 32/47, `analysis.frequency` 114/176, `analysis.linear` 243/278, `analysis.linearization` 120/321, `analysis.structural` 30/60, `analysis.time_response` 79/83, `blocks` 4/4, `blocks.routing` 29/84, `blocks.transfer_function` 41/84, `catalog` 4/4, `control` 4/4, `control.siso` 141/174, `core` 4/4, `core.assembly` 81/256, `core.backends` 65/92, `core.closed_loop` 117/266, `core.compile.compiler` 121/208, `core.compile.evaluators.base` 88/252, `core.compile.evaluators.compiled` 32/76, `core.compile.evaluators.diagram` 98/183, `core.compile.evaluators.discrete` 74/446, `core.compile.evaluators.dynamic` 38/42, `core.compile.evaluators.jacobian` 99/219, `core.compile.evaluators.static` 12/25, `core.compile.evaluators.stepping` 23/150, `core.compile.plan` 190/273, `core.diagram` 27/109, `core.discrete.sampled_diagram` 41/217, `core.discrete.sampled_system` 76/253, `core.discrete.step_diagram` 14/52, `core.discrete.step_system` 12/26, `core.distributions` 71/225, `core.exports` 17/19, `core.facades.analysis` 10/22, `core.facades.animation` 8/28, `core.facades.plotting` 34/78, `core.facades.simulation` 29/235, `core.inspect` 18/157, `core.kinematics` 13/87, `core.operators` 48/107, `core.options` 3/11, `core.params` 168/450, `core.roles` 69/113, `core.sets` 103/308, `core.signals` 66/100, `core.system` 121/230, `core.topology` 38/61, `core.trajectory` 53/192, `core.wiring` 169/346, `dynamics` 4/4, `dynamics.abstraction.state_space` 111/255, `graphical` 4/4, `graphical.animation` 2/6, `graphical.animation.primitives` 70/326, `graphical.common.animation_result` 28/63, `graphical.common.environment` 33/86, `graphical.common.matplotlib_style` 14/32, `graphical.common.plot_result` 32/59, `graphical.common.show` 17/44, `graphical.control` 2/2, `graphical.control.style` 41/42, `graphical.diagrams` 4/4, `graphical.diagrams.dot` 99/140, `graphical.diagrams.export` 17/24, `graphical.diagrams.topology` 103/170, `graphical.figure` 128/145, `graphical.figure_renderers.matplotlib` 110/194

</details>

### `dynamics/ode_simulation.ipynb` (GRO501)

Ran to the end: **yes**. Wall time None s plain, 0.86 s traced; 15 code cells.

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

Attributes set on minilink objects (static): `NonlinearMassSpringDamper.get_dynamic_geometry`, `NonlinearMassSpringDamper.get_kinematic_geometry`, `NonlinearMassSpringDamper.tf`, `closed_loop.camera_scale`, `self.id`.

<details><summary>Modules executed: 87 (4064 lines)</summary>

`minilink` 13/15, `blocks` 4/4, `blocks.routing` 20/84, `catalog` 4/4, `core` 4/4, `core.assembly` 128/256, `core.backends` 41/92, `core.closed_loop` 108/266, `core.compile.compiler` 102/208, `core.compile.evaluators.base` 81/252, `core.compile.evaluators.compiled` 39/76, `core.compile.evaluators.diagram` 86/183, `core.compile.evaluators.discrete` 74/446, `core.compile.evaluators.dynamic` 15/42, `core.compile.evaluators.jacobian` 27/219, `core.compile.evaluators.static` 12/25, `core.compile.evaluators.stepping` 23/150, `core.compile.plan` 184/273, `core.diagram` 51/109, `core.discrete.sampled_diagram` 41/217, `core.discrete.sampled_system` 76/253, `core.discrete.step_diagram` 14/52, `core.discrete.step_system` 12/26, `core.distributions` 71/225, `core.exports` 15/19, `core.facades.analysis` 10/22, `core.facades.animation` 13/28, `core.facades.plotting` 36/78, `core.facades.simulation` 43/235, `core.inspect` 18/157, `core.kinematics` 13/87, `core.operators` 47/107, `core.options` 3/11, `core.params` 139/450, `core.reporting` 6/20, `core.roles` 53/113, `core.sets` 103/308, `core.signals` 75/100, `core.system` 115/230, `core.topology` 38/61, `core.trajectory` 90/192, `core.wiring` 245/346, `graphical` 4/4, `graphical.animation` 6/6, `graphical.animation.animator` 76/134, `graphical.animation.camera` 14/39, `graphical.animation.drawables` 22/91, `graphical.animation.primitives` 118/326, `graphical.animation.renderers.matplotlib_frames` 43/195, `graphical.animation.renderers.matplotlib_renderer` 46/323, `graphical.animation.renderers.meshcat_renderer` 85/675, `graphical.animation.renderers.plotly_renderer` 46/261, `graphical.animation.renderers.pygame_renderer` 21/211, `graphical.animation.renderers.renderer` 23/47, `graphical.animation.renderers.timing` 22/23, `graphical.animation.visualization` 34/35, `graphical.catalog` 10/10, `graphical.catalog.shapes` 46/124, `graphical.common.animation_result` 34/63, `graphical.common.environment` 34/86, `graphical.common.labels` 9/13, `graphical.common.matplotlib_style` 19/32, `graphical.common.plot_result` 27/59, `graphical.common.plotly_style` 8/8, `graphical.common.show` 17/44, `graphical.diagrams` 4/4, `graphical.diagrams.dot` 97/140, `graphical.diagrams.export` 17/24, `graphical.diagrams.topology` 102/170, `graphical.figure` 128/145, `graphical.figure_renderers.matplotlib` 112/194, `graphical.meshes` 28/261, `graphical.phase_plane` 2/2, `graphical.phase_plane.phase_plane` 110/147, `graphical.signals` 2/2, `graphical.signals.signal_colors` 35/38, `graphical.signals.time_signals` 125/260, `simulation` 4/4, `simulation.input_coercion` 13/74, `simulation.sim_reporting` 6/72, `simulation.simulator` 123/171, `simulation.solver_warnings` 15/44, `simulation.solvers.euler_fixed` 7/27, `simulation.solvers.rk4_fixed` 9/45, `simulation.solvers.scipy_ivp` 34/76, `simulation.solvers.solver` 13/51, `simulation.time_grid` 22/61

</details>

### `reinforcement_learning/drone_ppo.ipynb` (GRO860)

**No trace yet.**

Imports: minilink.CostFunction, minilink.Drone2D, minilink.Gaussian, minilink.PlanningProblem, minilink.ReinforcementLearningPlanner.

| Line | Call (static) | Positional | Keywords |
| --- | --- | --- | --- |
| 23 | `super().__init__` | 0 |  |
| 23 | `super` | 0 |  |
| 46 | `super().f` | 4 |  |
| 46 | `self.thrust` | 1 |  |
| 46 | `super` | 0 |  |
| 50 | `super().get_dynamic_geometry` | 4 |  |
| 50 | `self.thrust` | 1 |  |
| 50 | `super` | 0 |  |
| 53 | `NormalizedDrone2D` | 0 |  |
| 57 | `plant.compute_trajectory` | 0 | u='lambda t: np.array([0.01, -0.01])', tf=5.0, n_samples=2001 |
| 60 | `plant.plot_trajectory` | 1 |  |
| 61 | `plant.animate` | 1 |  |
| 75 | `HoverCost` | 0 |  |
| 80 | `PlanningProblem` | 1 | cost='cost', horizon='np.inf', x0='Gaussian(plant.x0, [5.0, 5.0, 1.0, 1.0, 1.0, 0.2])', U='plant.input_box' |
| 84 | `Gaussian` | 2 |  |
| 87 | `ReinforcementLearningPlanner` | 1 | dt=0.05, normalize=false, n_rollouts=1, n_steps_per_update=2048, batch_size=64, gamma=0.99 |
| 98 | `ppo_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=0 |
| 99 | `ppo_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=1 |
| 102 | `planner.solve` | 0 | n_timesteps='training_timesteps' |
| 104 | `ppo_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=0 |
| 105 | `ppo_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=1 |
| 107 | `planner.solve` | 0 | n_timesteps=80000 |
| 109 | `ppo_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=0 |
| 110 | `ppo_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=1 |
| 116 | `cl_sys.plot_diagram` | 0 |  |
| 118 | `cl_sys.compute_trajectory` | 0 | tf=10.0, dt=0.01 |
| 119 | `cl_sys.plot_trajectory` | 1 |  |
| 122 | `cl_sys.plot_cost` | 1 | of='plant' |
| 124 | `problem.evaluate` | 1 | dt=0.05, n_trials=100, key=1 |
| 127 | `cl_sys.animate` | 1 |  |

Composition (static): line 114 `ppo_ctl @ plant`.

Attributes set on minilink objects (static): `cl_sys.name`, `plant.x0`, `self.inputs['u'].lower`, `self.inputs['u'].units`, `self.inputs['u'].upper`, `self.params['inertia']`, `self.params['mass']`, `self.state.lower`, `self.state.upper`, `self.thrust2weight`, `self.weight`.

### `dynamic_programming/pendulum_value_iteration.ipynb` (GRO860)

**No trace yet.**

Imports: minilink.CostFunction, minilink.DynamicProgrammingPlanner, minilink.Pendulum, minilink.PlanningProblem, minilink.StateSpaceGrid.

Options offered in comments (not run): line 72 `DynamicProgrammingPlanner(backend="jax")`.

| Line | Call (static) | Positional | Keywords |
| --- | --- | --- | --- |
| 19 | `Pendulum` | 0 |  |
| 55 | `CustomCostFunction` | 0 |  |
| 62 | `PlanningProblem` | 1 | cost='cost', U='plant.input_box' |
| 67 | `DynamicProgrammingPlanner` | 1 | x_grid=[201, 201], u_grid=[21], dt='dt', tol=0.1, max_iterations=2000, out_of_bound_cost='inf' |
| 78 | `planner.solve` | 0 | verbose=true, record_history=true |
| 82 | `planner.plot_cost_to_go` | 0 | jmax='inf' |
| 83 | `planner.plot_cost_to_go` | 0 | jmax='inf', is_3d=true |
| 84 | `planner.plot_control_law` | 0 |  |
| 91 | `diagram.plot_diagram` | 0 |  |
| 96 | `diagram.compute_trajectory` | 0 | tf='tf', dt=0.01 |
| 97 | `diagram.plot_trajectory` | 0 |  |
| 99 | `diagram.animate` | 0 |  |
| 101 | `diagram.plot_phase_plane` | 0 |  |
| 104 | `diagram.plot_cost` | 1 | of='plant' |

Composition (static): line 90 `vi_ctl @ plant`.

Attributes set on minilink objects (static): `cost.Q[0, 0]`, `cost.Q[1, 1]`, `cost.R[0, 0]`, `cost.x_target`, `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.state.lower`, `plant.state.upper`, `plant.x0`, `self.EPS`, `self.Q`, `self.R`, `self.ontarget_check`, `self.x_target`.

### `dynamic_programming/grid_world_dynamic_programming.ipynb` (GRO860)

**No trace yet.**

Imports: minilink.DynamicProgrammingPlanner, minilink.Pendulum, minilink.PlanningProblem, minilink.QuadraticCost.

Options offered in comments (not run): line 212 `DynamicProgrammingPlanner(backend="loop")`; line 213 `DynamicProgrammingPlanner(backend="jax")`.

| Line | Call (static) | Positional | Keywords |
| --- | --- | --- | --- |
| 188 | `Pendulum` | 0 |  |
| 198 | `QuadraticCost.from_system` | 1 | x_bar='UPRIGHT', Q='np.eye(2)', R='np.array([[1.0]])', S='np.diag([10.0, 10.0])' |
| 205 | `PlanningProblem` | 1 | cost='cost', U='plant.input_box' |
| 207 | `DynamicProgrammingPlanner` | 1 | x_grid=[101, 101], u_grid=[21], dt=0.05, tol=0.1, max_iterations=2000, out_of_bound_cost='INF' |
| 218 | `planner.solve` | 0 | verbose=true |
| 221 | `planner.cost_to_go` | 1 |  |
| 222 | `planner.cost_to_go` | 1 |  |
| 224 | `planner.plot_cost_to_go` | 0 | jmax='INF' |
| 225 | `planner.plot_cost_to_go` | 0 | jmax='INF', is_3d=true |
| 226 | `planner.plot_control_law` | 0 |  |
| 230 | `diagram.compute_trajectory` | 0 | tf=10.0, verbose=false |
| 231 | `diagram.plot_trajectory` | 1 |  |

Composition (static): line 229 `controller @ plant`.

Attributes set on minilink objects (static): `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.state.lower`, `plant.state.upper`, `plant.x0`.

### `dynamic_programming/pendulum_value_iteration_vs_lqr.ipynb` (GRO860)

**No trace yet.**

Imports: minilink.DynamicProgrammingPlanner, minilink.LQRPlanner, minilink.Pendulum, minilink.PlanningProblem, minilink.QuadraticCost.

| Line | Call (static) | Positional | Keywords |
| --- | --- | --- | --- |
| 30 | `Pendulum` | 0 |  |
| 39 | `QuadraticCost.from_system` | 1 | x_bar='UPRIGHT', Q='Q', R='R' |
| 41 | `PlanningProblem` | 1 | cost='cost', U='plant.input_box' |
| 43 | `DynamicProgrammingPlanner` | 1 | x_grid='X_GRID', u_grid='U_GRID', dt='DT', tol='TOL', max_iterations=2000, out_of_bound_cost='INF' |
| 53 | `planner.solve` | 0 | verbose=true |
| 56 | `LQRPlanner(problem).solve` | 0 |  |
| 56 | `LQRPlanner` | 1 |  |
| 60 | `problem.compare` | 0 | VI='sol_vi', LQR='sol_lqr', dt='DT', episode_length='TF' |
| 63 | `race.plot_control_law` | 0 |  |
| 65 | `race.plot_cost_to_go` | 0 | jmax='INF' |
| 72 | `cl_vi.compute_trajectory` | 0 | tf='TF', n_samples='n_samples', solver='euler' |
| 76 | `cl_lqr.compute_trajectory` | 0 | tf='TF', n_samples='n_samples', solver='euler' |
| 78 | `cl_vi.plot_trajectory` | 1 |  |
| 80 | `cl_lqr.plot_trajectory` | 1 |  |
| 82 | `cl_vi.animate` | 1 |  |
| 84 | `cl_lqr.animate` | 1 |  |
| 86 | `plant.plot_phase_plane` | 1 |  |
| 88 | `plant.plot_phase_plane` | 1 |  |
| 90 | `cl_vi.plot_cost` | 1 | of='plant', traj='traj_vi' |
| 92 | `cl_lqr.plot_cost` | 1 | of='plant', traj='traj_lqr' |

Composition (static): line 70 `vi_ctl @ plant`; line 74 `lqr_ctl @ plant`.

Attributes set on minilink objects (static): `cl_lqr.name`, `cl_vi.name`, `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.state.lower`, `plant.state.upper`, `plant.x0`.

### `optimal_control/cartpole_lqr.ipynb` (GRO860)

**No trace yet.**

Imports: minilink.CartPole, minilink.LQRPlanner, minilink.PlanningProblem, minilink.QuadraticCost, minilink.SingletonSet, minilink.TrajectoryOptimizationPlanner, minilink.TrajectorySource, minilink.control.lqr_gain_schedule, minilink.linearize, minilink.lqr, minilink.lqr_finite_horizon, minilink.lqr_trajectory.

| Line | Call (static) | Positional | Keywords |
| --- | --- | --- | --- |
| 34 | `CartPole` | 0 |  |
| 36 | `linearize` | 1 | x_bar='X_BAR', u_bar='U_BAR' |
| 37 | `lti.A` | 0 |  |
| 37 | `lti.B` | 0 |  |
| 43 | `lqr` | 3 |  |
| 51 | `CartPole` | 0 |  |
| 54 | `loop.compute_trajectory` | 0 | tf='tf', verbose=false |
| 66 | `loop.plot_trajectory` | 1 | signals=["x", "u"] |
| 68 | `loop.animate` | 1 |  |
| 72 | `lqr_finite_horizon` | 5 |  |
| 73 | `ctl_fin.plot_gain_schedule` | 0 |  |
| 77 | `loop.plot_trajectory` | 1 | signals=["x", "u"] |
| 79 | `QuadraticCost.from_system` | 1 | x_bar='X_BAR', u_bar='U_BAR', Q='Q', R='R' |
| 89 | `PlanningProblem` | 1 | x0='X0_LIST[0]', cost='cost', horizon='np.inf', U='plant.input_box' |
| 90 | `PlanningProblem` | 1 | x0='X0_LIST[0]', cost='cost', horizon='TF', U='plant.input_box' |
| 92 | `finite.compare` | 0 | infinite='LQRPlanner(infinite).solve()', finite='LQRPlanner(finite).solve()' |
| 92 | `LQRPlanner(infinite).solve` | 0 |  |
| 92 | `LQRPlanner(finite).solve` | 0 |  |
| 92 | `LQRPlanner` | 1 |  |
| 92 | `LQRPlanner` | 1 |  |
| 95 | `race.plot_control_law` | 0 | x_axis=1, y_axis=3, bounds='((np.pi - 1.0, np.pi + 1.0), (-3.0, 3.0))' |
| 97 | `race.plot_cost_to_go` | 0 | x_axis=1, y_axis=3, bounds='((np.pi - 1.0, np.pi + 1.0), (-3.0, 3.0))' |
| 99 | `race['infinite'].cost_to_go` | 1 |  |
| 104 | `CartPole` | 0 |  |
| 108 | `PlanningProblem` | 1 | horizon=4.0, x0='X_START', Xf='SingletonSet(X_BAR)', cost='QuadraticCost.from_system(plant, Q=np.diag([1.0, 1.0, 0...., X='plant.state.box', U='plant.input_box' |
| 112 | `SingletonSet` | 1 |  |
| 113 | `QuadraticCost.from_system` | 1 | Q='np.diag([1.0, 1.0, 0.0, 0.0])', R='np.diag([0.01])', x_bar='X_BAR' |
| 116 | `TrajectoryOptimizationPlanner` | 1 | n_steps=40, transcription='direct_collocation', backend='jax', method='OPTIMIZER' |
| 119 | `planner.solve` | 0 |  |
| 120 | `planner.plot_trajectory` | 0 |  |
| 122 | `lqr_trajectory` | 4 |  |
| 123 | `ctl_traj.plot_gain_schedule` | 0 |  |
| 127 | `TrajectorySource` | 2 |  |
| 128 | `replay.compute_trajectory` | 0 | tf=8.0, verbose=false |
| 129 | `replay.plot_trajectory` | 0 |  |
| 133 | `loop.compute_trajectory` | 0 | tf=8.0, verbose=false |
| 134 | `loop.plot_trajectory` | 0 |  |
| 135 | `loop.animate` | 0 |  |

Composition (static): line 127 `TrajectorySource(reference.t, reference.u) >> plant`; line 132 `ctl_traj @ plant`.

Attributes set on minilink objects (static): `plant.inputs['u'].lower[0]`, `plant.inputs['u'].upper[0]`, `plant.x0`.

### `dynamic_programming/double_integrator_minimum_time.ipynb` (GRO860)

**No trace yet.**

Imports: minilink.DoubleIntegrator, minilink.DynamicProgrammingPlanner, minilink.PlanningProblem, minilink.TimeCost.

| Line | Call (static) | Positional | Keywords |
| --- | --- | --- | --- |
| 20 | `DoubleIntegrator` | 0 |  |
| 27 | `TimeCost.from_system` | 1 | radius='EPS' |
| 28 | `PlanningProblem` | 1 | cost='cost', U='plant.input_box' |
| 30 | `DynamicProgrammingPlanner` | 1 | x_grid='X_GRID', u_grid='U_GRID', dt='DT', gamma=1.0, tol=0.001, max_iterations=1000, out_of_bound_cost='INF' |
| 40 | `planner.solve` | 0 | verbose=true |
| 42 | `planner.plot_cost_to_go` | 0 | jmax='INF' |
| 43 | `planner.plot_cost_to_go` | 0 | jmax='INF', is_3d=true |
| 44 | `planner.plot_control_law` | 0 |  |
| 45 | `planner.cost_to_go` | 1 |  |
| 48 | `planner.solve_steps` | 1 | verbose=true |
| 49 | `planner.plot_cost_to_go` | 0 | jmax='INF', title='f"J after {n_sweeps} sweeps (horizon {n_sweeps * DT:.2f}... |
| 50 | `planner.plot_control_law` | 0 |  |
| 52 | `planner.solve` | 0 | verbose=true |
| 56 | `loop.compute_trajectory` | 0 | tf=6.0, n_samples='int(6.0 / DT) + 1', solver='euler' |
| 57 | `loop.plot_trajectory` | 1 |  |
| 58 | `planner.plot_control_law` | 0 | trajectory='traj' |
| 62 | `planner.cost_to_go` | 1 |  |
| 70 | `grid.interpolate(J, x_next.reshape(-1, grid.n)).reshape` | 1 |  |
| 70 | `grid.interpolate` | 2 |  |
| 70 | `x_next.reshape` | 2 |  |
| 71 | `cost.g` | 2 |  |
| 74 | `Q.min` | 0 | axis=1 |
| 82 | `grid.plot_cost_to_go` | 1 | vmax='DT', title='\|Bellman residual\| of $J^*$' |

Composition (static): line 54 `controller @ plant`.

Attributes set on minilink objects (static): `Q[~grid.x_next_ok]`, `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.state.lower[:]`, `plant.state.upper[:]`, `plant.x0`.

### `dynamic_programming/double_integrator_policy_evaluation.ipynb` (GRO860)

**No trace yet.**

Imports: minilink.DoubleIntegrator, minilink.DynamicProgrammingPlanner, minilink.PlanningProblem, minilink.StateSpaceGrid, minilink.System, minilink.TimeCost.

| Line | Call (static) | Positional | Keywords |
| --- | --- | --- | --- |
| 27 | `DoubleIntegrator` | 0 |  |
| 34 | `TimeCost.from_system` | 1 | radius='EPS' |
| 35 | `PlanningProblem` | 1 | cost='cost', U='plant.input_box' |
| 36 | `StateSpaceGrid` | 1 | x_grid='X_GRID', u_grid='U_GRID', dt='DT' |
| 42 | `super().__init__` | 0 |  |
| 42 | `super` | 0 |  |
| 45 | `self.add_input_port` | 1 | dim=2 |
| 46 | `self.add_output_port` | 1 | dim=1, function='self.ctl', dependencies='all' |
| 57 | `PositioningPolicy` | 0 |  |
| 58 | `policy.plot_control_law` | 0 | bounds=[[-2.0, 2.0], [-2.0, 2.0]], vmin=-1.0, vmax=1.0 |
| 60 | `DynamicProgrammingPlanner` | 1 | grid='grid', gamma=1.0, tol=0.001, max_iterations=2000, out_of_bound_cost='INF' |
| 63 | `planner.evaluate_policy` | 1 |  |
| 65 | `J_pi` | 1 |  |
| 66 | `planner.plot_cost_to_go` | 0 | field='J_pi', jmax='INF', title='Time-to-go of the PD policy' |
| 67 | `planner.plot_cost_to_go` | 0 | field='J_pi', jmax='INF', is_3d=true, title='Time-to-go of the PD policy' |
| 68 | `planner.plot_cost_to_go` | 0 | field='J_pi', jmax='INF', title='Time-to-go of the PD policy' |
| 70 | `planner.solve` | 0 |  |
| 73 | `planner.cost_to_go` | 1 |  |
| 74 | `J_pi` | 1 |  |
| 75 | `planner.plot_cost_to_go` | 0 | jmax='INF', title='Optimal time-to-go $J^*$' |
| 76 | `grid.plot_cost_to_go` | 1 | vmin=0.0, vmax=5.0, title='Time lost by the PD policy, $J^\\pi - J^*$' |
| 76 | `J_pi.params['values'].reshape` | 1 |  |
| 81 | `loop.compute_trajectory` | 0 | tf=15.0, n_samples='int(15.0 / DT) + 1', solver='euler' |
| 82 | `loop.plot_trajectory` | 1 |  |
| 83 | `planner.plot_control_law` | 0 | trajectory='traj' |
| 94 | `loop.compute_trajectory` | 0 | tf=15.0, n_samples='int(15.0 / DT) + 1', solver='euler', verbose=false |
| 95 | `loop.compute_cost` | 1 | of='plant', traj='traj' |
| 96 | `J_pi` | 1 |  |

Composition (static): line 79 `policy @ plant`.

Attributes set on minilink objects (static): `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.state.lower[:]`, `plant.state.upper[:]`, `plant.x0`, `self.name`, `self.params`.

### `machine_learning/sgd_line.ipynb` (GRO860)

**No trace yet.**

Imports: none from minilink.

### `dynamic_programming/pendulum_cost_to_go_approximation.ipynb` (GRO860)

**No trace yet.**

Imports: minilink.DynamicProgrammingPlanner, minilink.InvertedPendulum, minilink.LQRPlanner, minilink.PlanningProblem, minilink.QuadraticCost, minilink.StateSpaceGrid.

| Line | Call (static) | Positional | Keywords |
| --- | --- | --- | --- |
| 21 | `InvertedPendulum` | 0 |  |
| 34 | `QuadraticCost.from_system` | 1 | x_bar='np.array([0.0, 0.0])' |
| 41 | `PlanningProblem` | 1 | cost='qcf', X='sys.state.box', penalize_failure=true, failure_cost='INF', U='sys.input_box' |
| 42 | `StateSpaceGrid` | 1 | x_grid='x_grid', u_grid='u_grid', dt='dt' |
| 44 | `DynamicProgrammingPlanner` | 1 | grid='grid_sys', tol=0.1 |
| 45 | `dp.solve` | 0 |  |
| 47 | `dp.clean_infeasible_set` | 0 |  |
| 51 | `dp.plot_cost_to_go` | 0 | jmax='max_j_to_plot' |
| 53 | `dp.plot_cost_to_go` | 0 | jmax='max_j_to_plot', is_3d=true |
| 216 | `StateSpaceGrid` | 1 | x_grid='(res, res)', u_grid=[3], dt=0.05, precompute=false |
| 227 | `grid_sys.plot_cost_to_go` | 1 | is_3d=true, title='Gaussian approx' |
| 229 | `grid_sys.plot_cost_to_go` | 1 | is_3d=true, title='J vs. J_hat', show=false |
| 231 | `grid_sys.slice_2d` | 3 |  |
| 231 | `grid_sys.grid_from_array` | 1 |  |
| 233 | `ax.plot_wireframe` | 3 |  |
| 234 | `surface.show` | 0 |  |
| 244 | `grid_sys.plot_cost_to_go` | 1 | is_3d=true, title='Quadratic approx' |
| 246 | `grid_sys.plot_cost_to_go` | 1 | is_3d=true, title='J vs. J_hat', show=false |
| 248 | `grid_sys.slice_2d` | 3 |  |
| 248 | `grid_sys.grid_from_array` | 1 |  |
| 250 | `ax.plot_wireframe` | 3 |  |
| 251 | `surface.show` | 0 |  |
| 253 | `LQRPlanner(problem).solve` | 0 |  |
| 253 | `LQRPlanner` | 1 |  |
| 259 | `grid_sys.plot_cost_to_go` | 1 | is_3d=true, title='J_riccati' |
| 261 | `grid_sys.plot_cost_to_go` | 1 | is_3d=true, title='J_riccati vs. J_hat', show=false |
| 263 | `grid_sys.slice_2d` | 3 |  |
| 263 | `grid_sys.grid_from_array` | 1 |  |
| 265 | `ax.plot_wireframe` | 3 |  |
| 266 | `surface.show` | 0 |  |

Attributes set on minilink objects (static): `sys.inputs['u'].lower`, `sys.inputs['u'].upper`, `sys.state.lower`, `sys.state.upper`.

### `reinforcement_learning/pendulum_value_iteration_vs_lqr_vs_rl.ipynb` (GRO860)

**No trace yet.**

Imports: minilink.DynamicProgrammingPlanner, minilink.InvertedPendulum, minilink.LQRPlanner, minilink.PlanningProblem, minilink.QuadraticCost, minilink.ReinforcementLearningPlanner, minilink.Uniform.

| Line | Call (static) | Positional | Keywords |
| --- | --- | --- | --- |
| 33 | `InvertedPendulum` | 0 |  |
| 51 | `QuadraticCost.from_system` | 1 | x_bar='UPRIGHT', Q='Q', R='R' |
| 53 | `PlanningProblem` | 1 | cost='cost', U='plant.input_box' |
| 55 | `DynamicProgrammingPlanner` | 1 | x_grid='X_GRID', u_grid='U_GRID', dt='DT', tol='TOL', max_iterations=2000, out_of_bound_cost='INF' |
| 65 | `planner.solve` | 0 | verbose=true |
| 68 | `planner.plot_cost_to_go` | 0 | jmax='INF' |
| 70 | `planner.plot_control_law` | 0 |  |
| 72 | `LQRPlanner(problem).solve` | 0 |  |
| 72 | `LQRPlanner` | 1 |  |
| 76 | `PlanningProblem` | 1 | cost='cost', horizon='np.inf', x0='Uniform([-np.pi, -6.0], [+np.pi, +6.0])', U='plant.input_box' |
| 80 | `Uniform` | 2 |  |
| 83 | `ReinforcementLearningPlanner` | 1 | dt='DT', episode_length='TF', hidden=[64, 64], method='ppo', n_rollouts=64, n_steps_per_update=32, batch_size=256, learning_rate=0.003, gamma=0.97 |
| 96 | `ppo.solve` | 0 | n_timesteps=400000 |
| 98 | `ppo.plot_learning_curve` | 0 |  |
| 102 | `problem.compare` | 0 | VI='sol_vi', LQR='sol_lqr', PPO='sol_ppo', dt='DT', episode_length='TF' |
| 105 | `race.plot_control_law` | 0 |  |
| 107 | `race.plot_cost_to_go` | 0 | jmax='INF' |
| 118 | `cl.plot_diagram` | 0 |  |
| 119 | `cl.compute_trajectory` | 0 | tf='TF', n_samples='int(TF / DT) + 1', solver='euler' |
| 120 | `cl.plot_trajectory` | 1 |  |
| 137 | `ppo_problem.compare` | 0 | dt='DT', n_trials=100, episode_length='TF', backend='numpy', key=1 |

Attributes set on minilink objects (static): `cl.name`, `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.params['I']`, `plant.params['d']`, `plant.params['gravity']`, `plant.params['l']`, `plant.params['m']`, `plant.state.lower`, `plant.state.upper`, `plant.x0`.

### `reinforcement_learning/gymnasium_interface.ipynb` (GRO860)

**No trace yet.**

Imports: minilink.CostFunction, minilink.Drone2D, minilink.Gaussian, minilink.Pendulum, minilink.PlanningProblem, minilink.ReinforcementLearningPlanner, minilink.Uniform, minilink.interfaces.gymnasium.SB3Controller, minilink.interfaces.gymnasium.Sys2Gym.

| Line | Call (static) | Positional | Keywords |
| --- | --- | --- | --- |
| 32 | `Pendulum` | 0 |  |
| 48 | `SwingUpCost` | 0 |  |
| 49 | `PlanningProblem` | 1 | cost='cost', horizon='np.inf', x0='Uniform([-np.pi, -1.0], [np.pi, 1.0])', U='plant.input_box' |
| 53 | `Uniform` | 2 |  |
| 89 | `plant.f` | 3 |  |
| 92 | `cost.g` | 3 |  |
| 123 | `Sys2Gym.from_problem` | 1 | dt='DT', solver='euler', backend='numpy' |
| 129 | `gym_env.reset` | 0 | seed=0 |
| 135 | `gym_env.step` | 1 |  |
| 135 | `gym_env.action_space.sample` | 0 |  |
| 145 | `super().__init__` | 0 |  |
| 145 | `super` | 0 |  |
| 160 | `super().f` | 4 |  |
| 160 | `self.thrust` | 1 |  |
| 160 | `super` | 0 |  |
| 163 | `super().get_dynamic_geometry` | 4 |  |
| 163 | `self.thrust` | 1 |  |
| 163 | `super` | 0 |  |
| 178 | `NormalizedDrone2D` | 0 |  |
| 180 | `HoverCost` | 0 |  |
| 181 | `Sys2Gym` | 2 | dt=0.05, x0='Gaussian(drone.x0, [5.0, 5.0, 1.0, 1.0, 1.0, 0.2])' |
| 182 | `Gaussian` | 2 |  |
| 191 | `drone_env.reset` | 0 | seed=0 |
| 198 | `drone_env.step` | 1 |  |
| 204 | `SB3Controller` | 1 | sys='drone' |
| 206 | `ppo_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=0 |
| 208 | `ppo_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=1 |
| 212 | `cl_sb3.compute_trajectory` | 0 | tf=10.0, dt=0.01 |
| 214 | `cl_sb3.plot_trajectory` | 1 |  |
| 216 | `cl_sb3.animate` | 1 |  |
| 219 | `PlanningProblem` | 1 | cost='hover', horizon='np.inf', x0='Gaussian(np.zeros(6), [5.0, 5.0, 1.0, 1.0, 1.0, 0.2])', U='drone.input_box' |
| 221 | `Gaussian` | 2 |  |
| 223 | `ReinforcementLearningPlanner(problem, dt=0.05).solve` | 0 | n_timesteps=200000 |
| 223 | `ReinforcementLearningPlanner` | 1 | dt=0.05 |
| 225 | `cl.compute_trajectory` | 0 | tf=10.0, dt=0.01 |
| 227 | `native_ctl.plot_control_law` | 0 | x_axis=2, y_axis=5, u_axis=0 |
| 229 | `cl.plot_trajectory` | 1 |  |
| 231 | `cl.animate` | 1 |  |

Composition (static): line 211 `ppo_ctl @ drone`; line 224 `native_ctl @ drone`.

Attributes set on minilink objects (static): `drone.x0`, `plant.inputs['u'].lower`, `plant.inputs['u'].upper`, `plant.state.lower`, `plant.state.upper`, `self.inputs['u'].lower`, `self.inputs['u'].units`, `self.inputs['u'].upper`, `self.params['inertia']`, `self.params['mass']`, `self.state.lower`, `self.state.upper`, `self.thrust2weight`, `self.weight`.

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

## Per library package

For each package: the public calls the set makes into it (callee as defined, the notebooks, the argument values passed explicitly, and the values the defaults took for option-like parameters), then its modules with the lines the whole set executes (union over the 17 traced notebooks) and the modules it never executes. The three static notebooks add no coverage.

### `minilink` — 13/15 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink` | 13/15 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |

### `minilink.analysis` — 779/1270 statements executed by the set

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `frequency.plot_pzmap` | numpy_state_space | sys: SingleMass | method: 'auto'; renderer: 'matplotlib'; show: true |
| `frequency.pzmap` | numpy_state_space | sys: SingleMass | method: 'auto' |
| `frequency.transfer_function` | numpy_state_space | sys: SingleMass | method: 'auto' |
| `linearization.linearize` | cartpole_dynamic_controller | sys: CartPole; x_bar: 'array[0.0, 3.141593, 0.0, 0.0]'; u_bar: 'array[0.0]'; eps: 0.01 | method: 'auto' |
| `structural.controllability` | numpy_state_space | sys: SingleMass | method: 'auto' |
| `structural.observability` | numpy_state_space | sys: SingleMass | method: 'auto' |

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.analysis` | 4/4 | cartpole_dynamic_controller, numpy_state_space, siso_transfer_function_analysis |
| `minilink.analysis.derivatives` | 34/47 | cartpole_dynamic_controller, numpy_state_space, siso_transfer_function_analysis |
| `minilink.analysis.frequency` | 121/176 | numpy_state_space, siso_transfer_function_analysis |
| `minilink.analysis.linear` | 243/278 | numpy_state_space, siso_transfer_function_analysis |
| `minilink.analysis.linearization` | 231/321 | cartpole_dynamic_controller, numpy_state_space, siso_transfer_function_analysis |
| `minilink.analysis.riccati` | 17/45 | numpy_state_space |
| `minilink.analysis.structural` | 50/60 | numpy_state_space, siso_transfer_function_analysis |
| `minilink.analysis.time_response` | 79/83 | siso_transfer_function_analysis |

Never executed by the set: `minilink.analysis.discretization`, `minilink.analysis.equilibria`, `minilink.analysis.lyapunov`, `minilink.analysis.modal`, `minilink.analysis.sensitivity_functions`.

### `minilink.blocks` — 164/501 statements executed by the set

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `sources.WhiteNoise.__init__` | cartpole_dynamic_controller | dim: 1, 4; psd: 0.0001, 1e-05; seed: 1, 2 | hold: 'zoh'; port: 'y' |
| `transfer_function.TransferFunction.__init__` | siso_transfer_function_analysis | numerator: [1.0]; denominator: [10.0, 2.0, 10.0] | expose_state: true |

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.blocks` | 4/4 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.blocks.routing` | 29/84 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation, siso_transfer_function_analysis |
| `minilink.blocks.sources` | 90/184 | cartpole_dynamic_controller |
| `minilink.blocks.transfer_function` | 41/84 | numpy_state_space, siso_transfer_function_analysis |

Never executed by the set: `minilink.blocks.basic`, `minilink.blocks.filters`, `minilink.blocks.neural`, `minilink.blocks.nonlinear`, `minilink.blocks.step`.

### `minilink.catalog` — 4/4 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.catalog` | 4/4 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |

### `minilink.control` — 252/1356 statements executed by the set

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `design.lqr_gain` | numpy_state_space | A: 'array[[0.0, 1.0], [-4.0, -1.0]]'; B: 'array[[0.0], [1.0]]'; Q: 'array[[1.0, 0.0], [0.0, 1.0]]'; R: 'array[[0.1]]' | — |
| `design.place` | numpy_state_space | sys: SingleMass; poles: 'array[-3.0, -3.5]' | method: 'auto' |
| `design.place_gain` | numpy_state_space | A: 'array[[0.0, 1.0], [-4.0, -1.0]]'; B: 'array[[0.0], [1.0]]'; poles: 'array[-3.0, -3.5]' | — |
| `siso.PID.__init__` | siso_transfer_function_analysis | Kp: 1.0; Ki: 1.0; Kd: 1.0; tau: 0.01 | ports: 'error'; u_min: '-inf'; u_max: 'inf'; e_int_min: '-inf'; e_int_max: 'inf' |

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.control` | 4/4 | numpy_state_space, siso_transfer_function_analysis |
| `minilink.control.design` | 65/160 | numpy_state_space |
| `minilink.control.siso` | 141/174 | siso_transfer_function_analysis |
| `minilink.control.state` | 42/152 | numpy_state_space |

Never executed by the set: `minilink.control.geometric`, `minilink.control.impedance`, `minilink.control.modelbased`, `minilink.control.neural`, `minilink.control.robotic`, `minilink.control.stochastic`.

### `minilink.core` — 1845/4111 statements executed by the set

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `diagram.DiagramSystem.__init__` | cartpole_dynamic_controller | — | — |
| `diagram.DiagramSystem.add_subsystem` | cartpole_dynamic_controller | sys: LQG_Controller, NoisyCartPole, WhiteNoise; sys_id: 'controller', 'plant', 'process_noise', 'measurement_noise' | — |
| `params.own_params.<locals>.get` | numpy_state_space | — | — |
| `system.DynamicSystem.__init__` | cartpole_dynamic_controller, ode_simulation | state_dim: 4, 2; input_dim: 1; output_dim: 2 | expose_state: false |
| `system.System.__init__` | cartpole_static_controller, ode_simulation | — | expose_state: false |
| `system.System.__matmul__` | cartpole_static_controller, siso_transfer_function_analysis, ode_simulation | — | other: CartPole, TransferFunction, NonlinearMassSpringDamper |
| `system.System.__rshift__` | siso_transfer_function_analysis, ode_simulation | — | other: TransferFunction, NonlinearMassSpringDamper, DiagramSystem |
| `system.System.add_input_port` | cartpole_static_controller, cartpole_dynamic_controller, ode_simulation | id: 'y', 'r'; dim: 4, 1, 2; nominal_value: 0.0 | — |
| `system.System.add_output_port` | cartpole_static_controller, cartpole_dynamic_controller, ode_simulation | id: 'u', 'z', 'r'; dim: 1, 4; function: ctl(), ctl(), compute_state(), signal(), ctl(), signal(); dependencies: '["y"]', [], 'all' | — |
| `system.System.ports` | cartpole_static_controller, cartpole_dynamic_controller | u: 'array[0.0, 0.0, 0.0, 0.0, 0.0]', 'array[0.0, 0.0, 0.0, 0.0, 0.5]', 'array[0.5, 2.5, 0.0, 0.0, 0.0]', 'array[0.5, 2.5, 1.1e-05, 9e-06, 0.0]', 'array[0.5, 2.5, 0.000217, 0.000181, 0.0]', 'array[0.5, 2.5, 0.000326, 0.000271, 0.0]', 'array[0.528451, 3.061936, -0.019216, 0.00667, 0.0]', 'array[0.528451, 3.061936, -0.020253, -0.009228, 0.0]', 'array[0.528446, 3.061857, -0.018518, -0.005793, 0.0]', 'array[0.444806, 3.043748, 0.00085, -0.002953, 0.0]', 'array[0.4448, 3.043735, 0.001257, -0.002141, 0.0]' | — |
| `wiring.WiredDiagramMixin.connect` | cartpole_dynamic_controller | source_sys_id: 'controller', 'plant', 'process_noise', 'measurement_noise'; source_port_id: 'u', 'y'; target_sys_id: 'plant', 'controller'; target_port_id: 'u', 'y', 'd', 'n' | — |

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.core` | 4/4 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.assembly` | 131/256 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.backends` | 65/92 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.closed_loop` | 135/266 | cartpole_static_controller, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.costs` | 104/381 | numpy_state_space |
| `minilink.core.diagram` | 51/109 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.distributions` | 109/225 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.exports` | 17/19 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.fields` | 141/510 | numpy_state_space |
| `minilink.core.inspect` | 41/157 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.kinematics` | 30/87 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.operators` | 49/107 | ode_simulation, siso_transfer_function_analysis |
| `minilink.core.options` | 4/11 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.params` | 170/450 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.reporting` | 6/20 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.core.roles` | 71/113 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.sets` | 103/308 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.shaping` | 27/64 | numpy_state_space |
| `minilink.core.signals` | 75/100 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.system` | 134/230 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.topology` | 38/61 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.trajectory` | 91/192 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.wiring` | 249/346 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |

Never executed by the set: `minilink.core.compile`, `minilink.core.discrete`, `minilink.core.facades`, `minilink.core.geometry`.

### `minilink.core.compile` — 900/1874 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.core.compile.compiler` | 128/208 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.compile.evaluators.base` | 125/252 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.compile.evaluators.compiled` | 42/76 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.compile.evaluators.diagram` | 133/183 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.compile.evaluators.discrete` | 74/446 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.compile.evaluators.dynamic` | 38/42 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.compile.evaluators.jacobian` | 99/219 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.compile.evaluators.static` | 12/25 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.compile.evaluators.stepping` | 59/150 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.compile.plan` | 190/273 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |

Never executed by the set: `minilink.core.compile.evaluators`.

### `minilink.core.discrete` — 143/548 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.core.discrete.sampled_diagram` | 41/217 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.discrete.sampled_system` | 76/253 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.discrete.step_diagram` | 14/52 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.discrete.step_system` | 12/26 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |

### `minilink.core.facades` — 113/363 statements executed by the set

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `animation.SystemAnimation.animate` | cartpole_static_controller, cartpole_dynamic_controller, ode_simulation | — | is_3d: false; renderer: 'matplotlib'; show: true |
| `plotting.DynamicPlotting.plot_phase_plane` | cartpole_static_controller, ode_simulation | x_axis: 0, 1; y_axis: 2, 3; traj: Trajectory; u: [1.0] | streamplot: false; renderer: 'matplotlib'; show: true |
| `plotting.LinearPlotting.plot_bode` | siso_transfer_function_analysis | margins: false | method: 'auto'; renderer: 'matplotlib'; show: true |
| `plotting.LinearPlotting.plot_pzmap` | siso_transfer_function_analysis | show: false | method: 'auto'; renderer: 'matplotlib' |
| `plotting.LinearPlotting.plot_root_locus` | siso_transfer_function_analysis | show: false | method: 'auto'; renderer: 'matplotlib' |
| `plotting.LinearPlotting.plot_step_response` | siso_transfer_function_analysis | — | method: 'auto'; renderer: 'matplotlib'; show: true |
| `plotting.SystemPlotting.plot_diagram` | cartpole_static_controller, cartpole_dynamic_controller, siso_transfer_function_analysis, ode_simulation | — | expand: true; show: true |
| `plotting.SystemPlotting.plot_trajectory` | cartpole_static_controller, cartpole_dynamic_controller, ode_simulation | signals: '["plant:x", "controller:u"]', '["plant:y"]', '["controller:z"]' | renderer: 'matplotlib'; show: true |
| `simulation.DynamicSimulation.compute_trajectory` | cartpole_static_controller, cartpole_dynamic_controller, ode_simulation | tf: 8, 10.0, 30.0; dt: 0.01; verbose: false | show: false; backend: 'numpy'; solver_warnings: 'warn'; record: 'plant' |

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.core.facades.analysis` | 10/22 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.facades.animation` | 13/28 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.facades.plotting` | 45/78 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.core.facades.simulation` | 45/235 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |

### `minilink.core.geometry` — 0/257 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.core.geometry.paths`, `minilink.core.geometry.shapes`.

### `minilink.dynamics` — 4/4 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.dynamics` | 4/4 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, siso_transfer_function_analysis |

Never executed by the set: `minilink.dynamics.abstraction`, `minilink.dynamics.catalog`.

### `minilink.dynamics.abstraction` — 199/553 statements executed by the set

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `state_space.ConstantMatrices.A` | cartpole_dynamic_controller | — | — |
| `state_space.ConstantMatrices.B` | cartpole_dynamic_controller | — | — |
| `state_space.ConstantMatrices.C` | cartpole_dynamic_controller | — | — |
| `state_space.ConstantMatrices.D` | cartpole_dynamic_controller | — | — |

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.dynamics.abstraction.mechanical` | 61/94 | cartpole_dynamic_controller, cartpole_static_controller |
| `minilink.dynamics.abstraction.state_space` | 138/255 | cartpole_dynamic_controller, numpy_state_space, siso_transfer_function_analysis |

Never executed by the set: `minilink.dynamics.abstraction.generalized_mechanical`, `minilink.dynamics.abstraction.manipulator`.

### `minilink.dynamics.catalog` — 287/4633 statements executed by the set

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `mass_spring_damper.linear.SingleMass.A` | numpy_state_space | — | — |
| `mass_spring_damper.linear.SingleMass.B` | numpy_state_space | — | — |
| `mass_spring_damper.linear.SingleMass.C` | numpy_state_space | — | — |
| `mass_spring_damper.linear.SingleMass.D` | numpy_state_space | — | — |
| `mass_spring_damper.linear.SingleMass.__init__` | numpy_state_space | mass: 1.0; k: 4.0; b: 1.0 | — |
| `pendulum.cartpole.CartPole.__init__` | cartpole_static_controller, cartpole_dynamic_controller | — | — |
| `pendulum.cartpole.NoisyCartPole.__init__` | cartpole_dynamic_controller | — | — |

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.dynamics.catalog.mass_spring_damper` | 2/2 | numpy_state_space |
| `minilink.dynamics.catalog.mass_spring_damper.linear` | 69/218 | numpy_state_space |
| `minilink.dynamics.catalog.pendulum` | 4/4 | cartpole_dynamic_controller, cartpole_static_controller |
| `minilink.dynamics.catalog.pendulum.cartpole` | 148/238 | cartpole_dynamic_controller, cartpole_static_controller |
| `minilink.dynamics.catalog.pendulum.double_pendulum` | 22/136 | cartpole_dynamic_controller, cartpole_static_controller |
| `minilink.dynamics.catalog.pendulum.pendulum` | 42/203 | cartpole_dynamic_controller, cartpole_static_controller |

Never executed by the set: `minilink.dynamics.catalog.aerial`, `minilink.dynamics.catalog.aerial.drone`, `minilink.dynamics.catalog.aerial.plane`, `minilink.dynamics.catalog.aerial.rocket`, `minilink.dynamics.catalog.astro`, `minilink.dynamics.catalog.astro.three_body`, `minilink.dynamics.catalog.equations`, `minilink.dynamics.catalog.equations.integrators`, `minilink.dynamics.catalog.equations.oscillators`, `minilink.dynamics.catalog.manipulators`, `minilink.dynamics.catalog.manipulators.arms`, `minilink.dynamics.catalog.manipulators.ur5`, `minilink.dynamics.catalog.marine`, `minilink.dynamics.catalog.marine.boat`, `minilink.dynamics.catalog.vehicles`, `minilink.dynamics.catalog.vehicles.car_presets_3d`, `minilink.dynamics.catalog.vehicles.drivetrain_bicycle`, `minilink.dynamics.catalog.vehicles.dynamic_bicycle`, `minilink.dynamics.catalog.vehicles.mountain_car`, `minilink.dynamics.catalog.vehicles.propulsion`, `minilink.dynamics.catalog.vehicles.racecar`, `minilink.dynamics.catalog.vehicles.steering`, `minilink.dynamics.catalog.vehicles.suspension`, `minilink.dynamics.catalog.vehicles.suspension_car`, `minilink.dynamics.catalog.vehicles.terrain`, `minilink.dynamics.catalog.vehicles.tires`.

### `minilink.estimation` — 100/148 statements executed by the set

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `design.kalman` | numpy_state_space | sys: SingleMass; Q_n: 'array[[0.1, 0.0], [0.0, 0.1]]'; R_n: 'array[[0.1]]' | method: 'auto' |
| `design.kalman_gain` | numpy_state_space | A: 'array[[0.0, 1.0], [-4.0, -1.0]]'; C: 'array[[1.0, 0.0]]'; Q_n: 'array[[0.1, 0.0], [0.0, 0.1]]'; R_n: 'array[[0.1]]' | — |
| `observer.StateObserver.__str__` | numpy_state_space | — | — |

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.estimation` | 4/4 | numpy_state_space |
| `minilink.estimation.design` | 33/53 | numpy_state_space |
| `minilink.estimation.observer` | 63/91 | numpy_state_space |

### `minilink.experimental` — 0/1326 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.experimental`, `minilink.experimental.c_export`, `minilink.experimental.engines`, `minilink.experimental.engines.ancf_tire_jax`, `minilink.experimental.engines.contact_jax`, `minilink.experimental.engines.world`, `minilink.experimental.symbolic`, `minilink.experimental.symbolic.mechanics`, `minilink.experimental.symbolic.mechanics.derivation`, `minilink.experimental.symbolic.mechanics.export`, `minilink.experimental.symbolic.mechanics.model`, `minilink.experimental.symbolic.mechanics.symbolic_system`, `minilink.experimental.symbolic.mechanics.utils`.

### `minilink.graphical` — 186/665 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.graphical` | 4/4 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.graphical.animation` | 6/6 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.graphical.catalog` | 10/10 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation |
| `minilink.graphical.control` | 2/2 | cartpole_dynamic_controller, numpy_state_space, siso_transfer_function_analysis |
| `minilink.graphical.diagrams` | 4/4 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation, siso_transfer_function_analysis |
| `minilink.graphical.figure` | 128/145 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.graphical.meshes` | 28/261 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.graphical.phase_plane` | 2/2 | cartpole_static_controller, ode_simulation |
| `minilink.graphical.signals` | 2/2 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |

Never executed by the set: `minilink.graphical.colormaps`, `minilink.graphical.common`, `minilink.graphical.figure_renderers`, `minilink.graphical.live_plots`, `minilink.graphical.port_map`.

### `minilink.graphical.animation` — 604/2421 statements executed by the set

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `primitives.Arrow.__init__` | ode_simulation | base: [0.35, 0.0]; vector: [1.0, 0.0]; scale: 0.0; color: 'red' | style: '-' |
| `primitives.Box.__init__` | ode_simulation | length_x: 0.6; length_y: 0.6; length_z: 0.12; color: 'blue' | — |

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.graphical.animation.animator` | 82/134 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.graphical.animation.camera` | 33/39 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.graphical.animation.drawables` | 22/91 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.graphical.animation.primitives` | 147/326 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.graphical.animation.renderers.matplotlib_frames` | 43/195 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.graphical.animation.renderers.matplotlib_renderer` | 46/323 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.graphical.animation.renderers.meshcat_renderer` | 85/675 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.graphical.animation.renderers.plotly_renderer` | 46/261 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.graphical.animation.renderers.pygame_renderer` | 21/211 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.graphical.animation.renderers.renderer` | 23/47 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.graphical.animation.renderers.timing` | 22/23 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.graphical.animation.visualization` | 34/35 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |

Never executed by the set: `minilink.graphical.animation.grid_animations`, `minilink.graphical.animation.line_animations`, `minilink.graphical.animation.renderers`.

### `minilink.graphical.catalog` — 46/954 statements executed by the set

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `shapes.spring_between` | ode_simulation | p0: [-2.0, 0.0]; p1: [-0.3, 0.0] | color: 'black' |

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.graphical.catalog.shapes` | 46/124 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation |

Never executed by the set: `minilink.graphical.catalog.boat_skin`, `minilink.graphical.catalog.car_skins_3d`, `minilink.graphical.catalog.racecar_skin`, `minilink.graphical.catalog.skins`.

### `minilink.graphical.common` — 156/305 statements executed by the set

| Callee | Notebooks | Passed explicitly | Defaults taken (options) |
| --- | --- | --- | --- |
| `plot_result.PlotResult.show` | siso_transfer_function_analysis | — | — |

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.graphical.common.animation_result` | 34/63 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.graphical.common.environment` | 34/86 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.graphical.common.labels` | 12/13 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.graphical.common.matplotlib_style` | 19/32 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.graphical.common.plot_result` | 32/59 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |
| `minilink.graphical.common.plotly_style` | 8/8 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.graphical.common.show` | 17/44 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |

### `minilink.graphical.control` — 41/42 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.graphical.control.style` | 41/42 | cartpole_dynamic_controller, numpy_state_space, siso_transfer_function_analysis |

### `minilink.graphical.diagrams` — 219/334 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.graphical.diagrams.dot` | 99/140 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation, siso_transfer_function_analysis |
| `minilink.graphical.diagrams.export` | 17/24 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation, siso_transfer_function_analysis |
| `minilink.graphical.diagrams.topology` | 103/170 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation, siso_transfer_function_analysis |

### `minilink.graphical.figure_renderers` — 122/359 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.graphical.figure_renderers.matplotlib` | 122/194 | cartpole_dynamic_controller, cartpole_static_controller, numpy_state_space, ode_simulation, siso_transfer_function_analysis |

Never executed by the set: `minilink.graphical.figure_renderers.plotly`.

### `minilink.graphical.phase_plane` — 112/147 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.graphical.phase_plane.phase_plane` | 112/147 | cartpole_static_controller, ode_simulation |

### `minilink.graphical.signals` — 163/458 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.graphical.signals.signal_colors` | 35/38 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.graphical.signals.time_signals` | 128/260 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |

Never executed by the set: `minilink.graphical.signals.matplotlib_backend`, `minilink.graphical.signals.plotly_backend`.

### `minilink.interfaces` — 0/160 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.interfaces`, `minilink.interfaces.gymnasium`.

### `minilink.learning` — 0/11 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.learning`, `minilink.learning.reinforcement_learning`.

### `minilink.learning.reinforcement_learning` — 0/1077 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.learning.reinforcement_learning.algorithms`, `minilink.learning.reinforcement_learning.algorithms.actor_critic`, `minilink.learning.reinforcement_learning.algorithms.base`, `minilink.learning.reinforcement_learning.algorithms.ppo`, `minilink.learning.reinforcement_learning.algorithms.reinforce`, `minilink.learning.reinforcement_learning.algorithms.sac`, `minilink.learning.reinforcement_learning.collect`, `minilink.learning.reinforcement_learning.critics`, `minilink.learning.reinforcement_learning.planner`, `minilink.learning.reinforcement_learning.policy`, `minilink.learning.reinforcement_learning.tabular`.

### `minilink.optimization` — 0/434 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.optimization`, `minilink.optimization.evaluators`, `minilink.optimization.mathematical_program`, `minilink.optimization.optimizer`, `minilink.optimization.optimizers`.

### `minilink.optimization.evaluators` — 0/369 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.optimization.evaluators.compiler`, `minilink.optimization.evaluators.jax_evaluator`, `minilink.optimization.evaluators.numpy_evaluator`, `minilink.optimization.evaluators.program_evaluator`.

### `minilink.optimization.optimizers` — 0/309 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.optimization.optimizers.first_order`, `minilink.optimization.optimizers.ipopt`, `minilink.optimization.optimizers.optimizer_backend`, `minilink.optimization.optimizers.scipy_minimize`.

### `minilink.planning` — 0/2717 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.planning`, `minilink.planning.comparison`, `minilink.planning.dynamic_programming`, `minilink.planning.environment`, `minilink.planning.evaluation`, `minilink.planning.evaluator`, `minilink.planning.initial_guess`, `minilink.planning.planner`, `minilink.planning.plotting`, `minilink.planning.policies`, `minilink.planning.problems`, `minilink.planning.results`, `minilink.planning.search`, `minilink.planning.spatial`, `minilink.planning.step_model`, `minilink.planning.step_problems`, `minilink.planning.trajectory_optimization`.

### `minilink.planning.dynamic_programming` — 0/1380 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.planning.dynamic_programming.approximation`, `minilink.planning.dynamic_programming.discretizer`, `minilink.planning.dynamic_programming.dp`, `minilink.planning.dynamic_programming.dp_jax`, `minilink.planning.dynamic_programming.lookup_policy`, `minilink.planning.dynamic_programming.lqr`, `minilink.planning.dynamic_programming.plotting`, `minilink.planning.dynamic_programming.progress`.

### `minilink.planning.search` — 0/964 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.planning.search.dubins`, `minilink.planning.search.edge`, `minilink.planning.search.extenders`, `minilink.planning.search.live_plot`, `minilink.planning.search.metric`, `minilink.planning.search.plotting`, `minilink.planning.search.rrt`, `minilink.planning.search.rrt_star`, `minilink.planning.search.steering`, `minilink.planning.search.tree`.

### `minilink.planning.spatial` — 0/560 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.planning.spatial.collision`, `minilink.planning.spatial.grid`, `minilink.planning.spatial.overlays`, `minilink.planning.spatial.plotting`, `minilink.planning.spatial.scene`, `minilink.planning.spatial.state_fields`, `minilink.planning.spatial.track`, `minilink.planning.spatial.workspace_fields`.

### `minilink.planning.trajectory_optimization` — 0/1749 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.planning.trajectory_optimization.compiled`, `minilink.planning.trajectory_optimization.direct_collocation`, `minilink.planning.trajectory_optimization.live_plot`, `minilink.planning.trajectory_optimization.mpc`, `minilink.planning.trajectory_optimization.mpc.predictive`, `minilink.planning.trajectory_optimization.mpc.viz`, `minilink.planning.trajectory_optimization.multiple_shooting`, `minilink.planning.trajectory_optimization.path_integral`, `minilink.planning.trajectory_optimization.planner`, `minilink.planning.trajectory_optimization.shooting`, `minilink.planning.trajectory_optimization.transcription`.

### `minilink.simulation` — 218/497 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.simulation` | 4/4 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.simulation.input_coercion` | 13/74 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.simulation.sim_reporting` | 6/72 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.simulation.simulator` | 135/171 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.simulation.solver_warnings` | 23/44 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.simulation.time_grid` | 37/61 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |

Never executed by the set: `minilink.simulation.discrete`, `minilink.simulation.realtime`, `minilink.simulation.solvers`, `minilink.simulation.static_simulator`.

### `minilink.simulation.discrete` — 0/44 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.simulation.discrete.clock_runner`.

### `minilink.simulation.realtime` — 0/594 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |

Never executed by the set: `minilink.simulation.realtime.io`, `minilink.simulation.realtime.live_plot`, `minilink.simulation.realtime.pygame_input`, `minilink.simulation.realtime.simulator`.

### `minilink.simulation.solvers` — 89/199 statements executed by the set

| Module | Executed / statements | Notebooks that execute it |
| --- | --- | --- |
| `minilink.simulation.solvers.euler_fixed` | 7/27 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.simulation.solvers.rk4_fixed` | 19/45 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.simulation.solvers.scipy_ivp` | 34/76 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |
| `minilink.simulation.solvers.solver` | 29/51 | cartpole_dynamic_controller, cartpole_static_controller, ode_simulation |

