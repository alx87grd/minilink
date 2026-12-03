# Control and analysis clean room: journal

## Done
- Worktree set up at /home/user/cleanroom-wt/control.

## Next
- Steps 4 to 6 done: every module of the area read; usage.py counts each public name and option by tier; the report is returned in report_markdown (the harness saves it as report.md). If this journal is found again with no report.md beside it, rebuild the report from design.md section 6, results.json and the usage table.
- (previous next line, kept for history:) - Prototype in cleanroom/control/prototype/ (analysis, design, laws) and run_requirements.py on four scripts: pendulum_classical_control, cartpole_lqg, GRO501 numpy_state_space + siso_transfer_function_analysis, GRO860 cartpole_lqr (with cartpole_swingup_trajopt's lqr_trajectory).

- Prototype written (prototype/: linearization, analysis, plots, design, laws) and run_requirements.py; three of four requirements pass on it: pendulum_classical_control, cartpole_lqg (the LQG Monte Carlo objective byte-identical), gro501_state_space_and_siso.

- gro860_cartpole_lqr run: infinite and finite-horizon LQR and their costs agree to 1e-10; the LQR along the swing-up plan differs (K(0) by 58 %, final state 6e-4). Cause found in today's code: today freezes A, B on each interval at its left sample and steps the Riccati equation exactly (Hamiltonian transition); the prototype interpolates A, B linearly and integrates with solve_ivp. Two discretizations of one equation on a 0.1 s plan grid.
- The prototype is slower (pendulum 14 s vs 6 s, gro860 30 s vs 4 s): its jacobian compiles the system twice per call; today's caches the compiled evaluator (compiler.compile_auto).
- count_lines.py: code lines = non-blank, non-comment, non-docstring.

- Prototype revised after reading today's derivatives and Riccati code and the cartpole_lqr notebook text: jacobian reads the core evaluator's derivative (with sys.realize(None)); the Riccati sweep is the exact Hamiltonian step, A, B frozen at the left sample (today's rule). All five requirements now pass, every number byte-identical or within 1e-13 except the sampled region level (1.2 %, tol 10 %); pendulum_pid_autotuning added (df/dp, J and dJ/d gains identical).
- Riccati grid check: K(0) along the 41-sample plan: left freeze [1.05,-2.22,2.02,-0.74], converged (x100 finer) [0.94,-1.04,1.79,-0.81], mean-of-ends freeze [0.91,-0.83,1.74,-0.88], first prototype (interpolated A, solve_ivp) [0.92,-0.93,1.76,-0.84]. Design.md section 6 records it.

- Findings outside the prototype: the RL planner's GaussianHead / SquashedGaussianHead duplicate control/stochastic.py's GaussianPolicy (no library caller of the latter); JointImpedance is Impedance plus gravity; TimeVaryingFeedback is TrajectoryFeedback with a constant reference; the four sensitivity functions repeat one loop computation; analysis/linearization.py imports graphics for channel labels; ROADMAP §4.3 (GMC714, term from January 9) freezes the robotic law names.

## Decisions taken during the run
- Kept today's left-sample freeze in the prototype so the numbers match; the mean-of-ends freeze is reported as a maintainer decision, not applied.
- Added a fifth requirement (pendulum_pid_autotuning) beyond the "two to four": it is the only hard script that differentiates through a control law (jax.grad on the PID gains) and costs two seconds.
- The runner compares the area's numbers, with the script's own calls in function form on both sides (today's facades `minilink.analysis`, `minilink.control`; the prototype's functions). The System shortcuts (`sys.linearize`, `H.plot_bode`) are the core's facades; the same function is called underneath.
- `jacobian(wrt="u")` means the whole stacked input (today's meaning, read from its output shape), and a design or a controllability verb reads the command port's columns only; found by the controllability matrix of NoisyCartPole.
- The root-locus comparison reads both sides at the asked gains: today's verb returns more rows than the gains asked (its own refinement), so rows are matched by gain.
- design.md written and pushed (before opening minilink/control or minilink/analysis).
- Read PLAN, CONSTITUTION, RULES, context.md, both inventories (area calls extracted), the area's hard scripts (pendulum_classical_control, cartpole_lqg, cartpole_swingup_trajopt, pendulum_compare_planner, pendulum_pid_autotuning, robot_arm_impedance, game_ur5_setpoint, racecar_kinematic_mppi), the course notebooks (numpy_state_space, siso_transfer_function_analysis, cartpole_lqr, cartpole_dynamic_controller) and neighbours (frequency_response, sensitivity_functions, state_space_design), tutorials basics/02, advanced/01, advanced/05.
- Estimation (minilink/estimation/) belongs to no area of the run; lqg needs kalman, so the design names the dual verbs and the prototype reuses today's StateObserver and kalman_gain rather than redesigning estimation.
- To write the prototype blocks, read outside-area classes they plug into: System/DynamicSystem constructor and ports (core/system.py), ErrorDriven (core/roles.py), LinearizedSystem (dynamics/abstraction/state_space.py), TransferFunction (blocks/), StateObserver (estimation/). Allowed: not the area's code.
