# Teaching repository reorganization

The plan for `alx87grd/teaching`: its folders, its file names, the names inside its code and
its code and comment style, and the minilink rules both repositories share; settled with the
maintainer one decision at a time (2026-12-03), and applied in one pass on `dev-alex` in both
repositories, uncommitted (§6).

## 1. Two layers, one home each

| Layer | Covers | Home |
| --- | --- | --- |
| **How a demo reads**, shared by both repositories | flat code, knobs and numbers, title comments, docstring, `print`, figures, imports, the names in the code | minilink `docs/dev/RULES.md` §6 (with 4.2 for imports), the one copy |
| **How the teaching repository is laid out** | folders, file names, notebook title and badge, frozen copies | teaching `STYLE.md`, which opens by linking RULES §6 for the code inside each file |

- **RULES is the text.** A conflict between RULES and a teaching practice is settled in RULES:
  a newer ruling of the maintainer amends RULES in the same change. Teaching never keeps a rule
  of its own that contradicts it.
- **minilink's flagship demos keep their gallery names** (`drone_learns_to_fly_with_PPO.py`):
  the file-name grammar (§3) is teaching's layout layer, not a shared rule.
- **The teaching README stays minimal:** a flat folder table in reading order, the courses, the
  branches, the checks, and one line pointing to `STYLE.md`. Its "Notebook names" section moves
  into `STYLE.md`.

## 2. Folders

One layer of folders, each a textbook chapter, of two kinds:

- **A method chapter** (`mpc/`, `reinforcement_learning/`) holds a method on any plant; a file
  goes where its main idea is, not its plant (a racecar MPC is in `mpc/`).
- **A domain chapter** (`robotics/`, `vehicles/`) holds a domain's models and the control that
  exists for it (impedance, path tracking, a vehicle's guidance cascade).
- **A chapter may start with one file when more of it is planned** (`identification/`;
  `estimation/` with its first file whose subject is the estimate). A course is a list
  (`courses/<name>.md`), never a folder. A folder splits when its files stop sorting into
  readable groups by name; `robotics/` and `reinforcement_learning/` stay whole.

| Folder | Files | Holds |
| --- | --- | --- |
| `python/` | 3 | NumPy, Matplotlib and JAX basics |
| `dynamics/` | 3 | modelling and simulation |
| `discrete_time/` | 5 | step diagrams, sampled and multi-rate loops |
| `classical_control/` | 5 | transfer functions, frequency response, sensitivity, PID |
| `state_space_control/` | 7 | state feedback, pole placement, LQR, observers, LQG |
| `nonlinear_control/` | 4 | computed torque, sliding mode; adaptive control and the phase plane to come |
| `robotics/` | 7 | manipulator kinematics, impedance; the serial chain to come |
| `vehicles/` | 7 | vehicle models, guidance and path tracking; tire slip to come |
| `optimization/` | 4 | the optimizer, least squares, stochastic gradient descent |
| `auto_tuning/` | 3 | gains and weights tuned by the gradient of a closed-loop cost |
| `identification/` | 1 | a model's parameters fitted to data; recursive least squares to come |
| `trajectory_optimization/` | 3 | single shooting, collocation, a planned trajectory tracked |
| `mpc/` | 8 | MPC and MPPI |
| `dynamic_programming/` | 8 | Bellman, value iteration, policy evaluation, cost-to-go approximation |
| `motion_planning/` | 3 | RRT; graph search to come |
| `reinforcement_learning/` | 10 | Gymnasium, PPO, comparisons with DP and LQR |

## 3. File names

- **`<plant>[_<task>]_<method>[_<variant>]`, explicit,** for notebooks and scripts alike: the
  plant is a noun, the class's own when there is one (`holonomic_robot_` for
  `HolonomicMobileRobot`); the task when the same plant and method would collide or the task is
  the subject (`racecar_cone_avoidance_mppi`, `double_integrator_minimum_time_value_iteration`).
- **A file whose lesson is a concept is named by the concept** (`transfer_function_analysis`,
  `pole_placement_lqr_observers`): swapping two names must surprise a reader.
- **A comparison chains `_vs_`, a progression chains `_to_`,** in the order of the lesson
  (`pendulum_value_iteration_vs_lqr`, `racecar_lqr_to_mpc`).
- **`_sb3` marks the Stable-Baselines3 version of a file of the same name.**
- **The folder carries the topic:** the name does not repeat it.
- **A script and a notebook telling the same story share the name.**
- **A copy of a minilink demo may live here, frozen for a course,** under the demo's name:
  teaching's links stay stable for a term while minilink's demos change. It changes when a
  course needs it, never to follow minilink. A teaching file that is not a copy never takes a
  minilink demo's name.

The 81 files, by folder, each with its path today:

**`python/`** (3)

| File | Today |
| --- | --- |
| `jax_basics.ipynb` | (unchanged) |
| `matplotlib_basics.ipynb` | (unchanged) |
| `numpy_basics.ipynb` | (unchanged) |

**`dynamics/`** (3)

| File | Today |
| --- | --- |
| `lorenz_attractor.py` | (unchanged) |
| `ode_simulation.ipynb` | (unchanged) |
| `three_body.py` | (unchanged) |

**`discrete_time/`** (5)

| File | Today |
| --- | --- |
| `accumulator.py` | `discrete_time/step_custom_plant.py` |
| `accumulator_unity_feedback.py` | `discrete_time/step_unity_feedback.py` |
| `fibonacci.py` | `discrete_time/step_fibonacci.py` |
| `integrator_multi_rate.py` | `hybrid_systems/hybrid_multi_rate.py` |
| `unit_delay_series.py` | `discrete_time/step_cascade_zoh.py` |

**`classical_control/`** (5)

| File | Today |
| --- | --- |
| `double_integrator_pid_anti_windup.py` | `control/pid_anti_windup.py` |
| `frequency_response.ipynb` | `control/frequency_response.ipynb` |
| `pendulum_pid_family.py` | `control/classical_family.py` |
| `sensitivity_functions.ipynb` | `control/sensitivity_functions.ipynb` |
| `transfer_function_analysis.ipynb` | `control/siso_transfer_function_analysis.ipynb` |

**`state_space_control/`** (7)

| File | Today |
| --- | --- |
| `cartpole_dynamic_controller.ipynb` | `control/cartpole_dynamic_controller.ipynb` |
| `cartpole_lqg.py` | `control/lqg_cartpole.py` |
| `cartpole_lqr.ipynb` | `optimal_control/cartpole_lqr.ipynb` |
| `cartpole_static_controller.ipynb` | `control/cartpole_static_controller.ipynb` |
| `numpy_linear_systems.ipynb` | `control/numpy_state_space.ipynb` |
| `pendulum_lqg_monte_carlo.py` | `control/lqg_monte_carlo.py` |
| `pole_placement_lqr_observers.ipynb` | `control/state_space_design.ipynb` |

**`nonlinear_control/`** (4)

| File | Today |
| --- | --- |
| `pendulum_computed_torque.py` | `non_linear/computed_torque_pendulum.py` |
| `pendulum_sliding_mode.py` | `non_linear/sliding_mode_pendulum.py` |
| `pendulum_sliding_mode_sampled.py` | `non_linear/sliding_mode_pendulum_clock.py` |
| `two_link_computed_torque.py` | `robotic/computed_torque_two_link.py` |

**`robotics/`** (7)

| File | Today |
| --- | --- |
| `five_link_task_kinematic_nullspace.py` | `robotic/kinematic_nullspace_five_link.py` |
| `one_link_arm_custom_class.py` | `robotic/custom_one_link_arm.py` |
| `two_link_joint_impedance.py` | `robotic/joint_impedance_two_link.py` |
| `two_link_task_impedance.py` | `robotic/task_impedance_two_link.py` |
| `two_link_task_kinematic.py` | `robotic/kinematic_two_link.py` |
| `ur5_joint_impedance.py` | `robotic/joint_impedance_ur5.py` |
| `ur5_task_impedance.py` | `robotic/task_impedance_ur5.py` |

**`vehicles/`** (7)

| File | Today |
| --- | --- |
| `boat_parking_cascade.py` | `control/boat_parking_cascade.py` |
| `formula_car_3d.py` | `driving/formula_car_3d.py` |
| `offroad_car_3d.py` | `driving/offroad_car_3d.py` |
| `racecar_line_of_sight.py` | `driving/los_racecar.py` |
| `racecar_pure_pursuit.py` | `driving/pure_pursuit_racecar.py` |
| `racecar_pure_pursuit_vs_stanley_vs_line_of_sight.py` | `driving/path_tracking_racecar_compare.py` |
| `racecar_stanley.py` | `driving/stanley_racecar.py` |

**`optimization/`** (4)

| File | Today |
| --- | --- |
| `least_squares_vs_sgd.ipynb` | `machine_learning/least_squares_sgd.ipynb` |
| `line_sgd.ipynb` | `machine_learning/sgd_line.ipynb` |
| `nonconvex_iterates.py` | `optimization/optim_plot.py` |
| `quadratic_program.py` | `optimization/optim_basic.py` |

**`auto_tuning/`** (3)

| File | Today |
| --- | --- |
| `pendulum_mpc_autotuning.py` | `auto_tuning/mpc_autotuning.py` — copy of a minilink demo |
| `pendulum_pid_autotuning_jax_rollout.py` | `auto_tuning/pid_autotuning_animation.py` |
| `pendulum_pid_autotuning_optimizer.py` | `auto_tuning/pid_autotuning_origram.py` |

**`identification/`** (1)

| File | Today |
| --- | --- |
| `pendulum_identification.py` | `system_identification/pendulum_sys_id.py` |

**`trajectory_optimization/`** (3)

| File | Today |
| --- | --- |
| `cartpole_collocation.py` | `trajectory_optimization/trajopt_cartpole_collocation_jax.py` |
| `cartpole_single_shooting.ipynb` | `optimal_control/cartpole_rollout_gradients.ipynb` |
| `cartpole_trajectory_lqr.py` | `control/trajectory_lqr_cartpole.py` |

**`mpc/`** (8)

| File | Today |
| --- | --- |
| `bicycle_mpc_dual_rate.py` | `mpc/mpc_dual_rate.py` |
| `boat_parking_mpc.py` | (unchanged) |
| `pendulum_mppi.py` | `mpc/mppi_pendulum.py` |
| `racecar_cone_avoidance_mppi.py` | `mpc/mppi_bicycle.py` |
| `racecar_dynamic_mpc.py` | (unchanged) — copy of a minilink demo |
| `racecar_kinematic_mpc.py` | (unchanged) |
| `racecar_kinematic_mppi.py` | (unchanged) — copy of a minilink demo |
| `racecar_lqr_to_mpc.ipynb` | `optimal_control/racecar_toward_mpc.ipynb` |

**`dynamic_programming/`** (8)

| File | Today |
| --- | --- |
| `cartpole_value_iteration.py` | (unchanged) |
| `double_integrator_minimum_time_value_iteration.ipynb` | `dynamic_programming/double_integrator_minimum_time.ipynb` |
| `double_integrator_minimum_time_value_iteration.py` | `dynamic_programming/double_integrator_minimum_time.py` |
| `double_integrator_policy_evaluation.ipynb` | (unchanged) |
| `grid_world_value_iteration.ipynb` | `dynamic_programming/grid_world_dynamic_programming.ipynb` |
| `pendulum_cost_to_go_approximation.ipynb` | (unchanged) |
| `pendulum_value_iteration.ipynb` | (unchanged) |
| `pendulum_value_iteration_vs_lqr.ipynb` | (unchanged) |

**`motion_planning/`** (3)

| File | Today |
| --- | --- |
| `holonomic_robot_rrt_star_live.py` | `rrt/rrt_star_live.py` |
| `holonomic_robot_rrt_vs_rrt_star.py` | `rrt/rrt_holonomic_obstacles.py` |
| `pendulum_rrt.py` | `rrt/rrt_pendulum_swingup.py` |

**`reinforcement_learning/`** (10)

| File | Today |
| --- | --- |
| `boat_parking_ppo.py` | (unchanged) |
| `cartpole_ppo.py` | `reinforcement_learning/cartpole_swing_up_rl.py` |
| `drone_ppo.ipynb` | (unchanged) |
| `drone_ppo.py` | `reinforcement_learning/drone_learn_to_fly_rl.py` |
| `gymnasium_interface.ipynb` | (unchanged) |
| `particle_gymnasium_environment.ipynb` | `reinforcement_learning/particle_gymnasium_sb3.ipynb` |
| `pendulum_ppo.py` | `reinforcement_learning/pendulum_swing_up_rl.py` |
| `pendulum_value_iteration_vs_lqr_vs_ppo.ipynb` | `reinforcement_learning/pendulum_value_iteration_vs_lqr_vs_rl.ipynb` |
| `pendulum_value_iteration_vs_lqr_vs_ppo_sb3.ipynb` | (unchanged) |
| `rocket_ppo.py` | `reinforcement_learning/rocket_landing_rl.py` |

## 4. Names in the code (shared: RULES 6.17)

| Object | Name |
| --- | --- |
| A system with a loop closed around it, from the script's first line | `plant` |
| A system only simulated or analyzed | its domain noun: `pendulum`, `car`, `arm`, `lorenz` (library functions keep `sys` as their generic parameter) |
| The system a controller or planner is designed on, when it differs from the plant | `model` |
| The controller; several, by method | `ctl`; `mpc`, `pid`, `stanley` |
| A system with its feedback closed, with or without a source in front, built with `@` or by hand; a loop nested in another | `closed_loop`; `inner_loop` |
| An assembly with no feedback loop | `diagram` |
| A nominal planned trajectory; a simulated run | `plan`; `traj` |
| The problem; the planner; a planner's answer | `problem`; `planner`; `sol` or `solution` |
| The cost; the compiled cost | `cost`; `J` (any cost, one meaning per script) |
| `problem.evaluate(...)`; `problem.compare(...)` | `evaluation`; `comparison` |

- **Several of one role: the role first, then what differs, never a number:** `pid_anti_windup`
  and `pid_saturated`, `closed_loop_anti_windup`, `sol_rrt` and `sol_rrt_star`, `ctl_speed`
  and `ctl_heading`.
- **`_loop` is reserved for a system whose feedback is closed;** a controller is never `…_loop`.
- **One object keeps one name for the whole script.**
- **The `closed_loop` function is called through its module** (`control.closed_loop(...)`), so
  the variable `closed_loop` never shadows it.

## 5. How a demo reads (shared: RULES §6 and 4.2)

What RULES already says and both repositories follow: a one-line title docstring (5.23); at
most three knobs in capitals on top, every other number named in lowercase just before its
object (6.16); a unit or a short label beside a value, never a copied number (AGENTS "Demo
comments"); no comment that copies the code (5.22); flat code (6.10); rare `print` (6.13); one
figure per notebook cell (6.14); every teaching script stands alone, so each opens in Colab by
itself.

The amendments the rulings make:

| Rule | Today | Amended |
| --- | --- | --- |
| RULES 6.16 and AGENTS "Demo comments": a section's title comment | names the object and, where it has one, its equation | names the object, and adds its equation in symbols only when the call below hides the math (`# Value iteration: J(x) = min_u [ g dt + J(x + f dt) ]`); never when the code writes the math out or the method's name says it (`# LQR`, not `# LQR: u = -K x`), never a number. The equation comments on math lines inside a model's `f` or a cost's `g` (5.22) are unchanged |
| RULES 6.16: banners | (not mentioned) | guidance, not a rule: banners (`####` / `### Title` / `####`) frame a demo's sections when each runs past about five to ten lines; short sections keep a title comment |
| RULES 6.17: names | `sys`, `plant`, `controller`, `observer`, `inner_loop`, `closed_loop`, `diagram`; runs `result`, `traj`; example `closed_loop = (mpc % dt) @ car` | the table of §4, and the example `closed_loop = (mpc % dt) @ plant` |
| RULES 6.10: definitions | the model or cost it is about, and a step the text teaches by hand | the same words, with the examples a controller to write and the script's own planning model (normalized inputs, bounds set for its problem) |
| RULES 4.2: imports | root prelude or band facades; where no facade exists yet, the shortest import that works | unchanged; teaching's "deep allowed" is read as 4.2's escape, each deep import a library gap |

Teaching only (`STYLE.md`): a notebook's first cell is a level-1 title, "Subject — what it
does", then the Colab badge, in every notebook.

## 6. Applying it

One pass on `dev-alex` in both repositories, left uncommitted for the maintainer's review.

**minilink:**

1. RULES 6.10, 6.16, 6.17 and AGENTS "Demo comments" amended as §5 says.
2. The flagship demos brought to §4: `controller` → `ctl` in the four that assign it
   (`pendulum_classical_control.py`, `drone_learns_to_fly_with_PPO.py`,
   `cartpole_swingup_trajopt.py`, `robot_arm_impedance.py`); a looped system named `plant`; the
   seeded outputs compared before and after.
3. [repository-structure.md](repository-structure.md) §1 records the ruled tree; the TODO row on
   the teaching repository's folders and names closes.

**teaching:**

1. Run every script once and save what each prints: the baseline.
2. Move and rename with `git mv`; delete the emptied folders.
3. Update the course lists, `tests/notebooks.json` and `tests/scripts.json`, the moved
   notebooks' Colab badges; write `STYLE.md` (§§1–3 and the notebook line of §5, linking RULES
   for the rest); trim the README to its flat folder table and one line pointing to `STYLE.md`.
4. Bring each script to §§4–5, one folder at a time: lint, run its scripts, compare their output
   with the baseline. A rename or a restyle changes no printed number.
5. Bring the notebooks' first cells to §5, then run the course jobs.

**Knobs:** every teaching script holds at most three knobs in capitals; the other numbers are
lowercase, under the title comment of the section they set. The one exception is
`auto_tuning/pendulum_mpc_autotuning.py`, a frozen copy of a minilink demo, which changes only
when a course needs it. `motion_planning/holonomic_robot_rrt_vs_rrt_star.py` keeps its
lowercase settings at the top, read by its functions.
