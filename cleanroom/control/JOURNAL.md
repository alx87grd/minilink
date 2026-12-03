# Control and analysis clean room: journal

## Done
- Worktree set up at /home/user/cleanroom-wt/control.

## Next
- Prototype in cleanroom/control/prototype/ (analysis, design, laws) and run_requirements.py on four scripts: pendulum_classical_control, cartpole_lqg, GRO501 numpy_state_space + siso_transfer_function_analysis, GRO860 cartpole_lqr (with cartpole_swingup_trajopt's lqr_trajectory).

## Decisions taken during the run
- design.md written and pushed (before opening minilink/control or minilink/analysis).
- Read PLAN, CONSTITUTION, RULES, context.md, both inventories (area calls extracted), the area's hard scripts (pendulum_classical_control, cartpole_lqg, cartpole_swingup_trajopt, pendulum_compare_planner, pendulum_pid_autotuning, robot_arm_impedance, game_ur5_setpoint, racecar_kinematic_mppi), the course notebooks (numpy_state_space, siso_transfer_function_analysis, cartpole_lqr, cartpole_dynamic_controller) and neighbours (frequency_response, sensitivity_functions, state_space_design), tutorials basics/02, advanced/01, advanced/05.
- Estimation (minilink/estimation/) belongs to no area of the run; lqg needs kalman, so the design names the dual verbs and the prototype reuses today's StateObserver and kalman_gain rather than redesigning estimation.
- To write the prototype blocks, read outside-area classes they plug into: System/DynamicSystem constructor and ports (core/system.py), ErrorDriven (core/roles.py), LinearizedSystem (dynamics/abstraction/state_space.py), TransferFunction (blocks/), StateObserver (estimation/). Allowed: not the area's code.
