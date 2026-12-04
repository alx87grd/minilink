<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Stage C3: graphics on the integrated prototype, and the full sweep

## In plain words

**What was done.** Graphics went onto the integrated prototype: round 1's drawing package with round 2's amendments, 1,079 code lines. Then every script in scope ran on both sides, today's `dev-alex` and the prototype, seeded, and their numbers and pictures were compared:
- the 15 example scripts;
- the 19 distinct course notebooks;
- the 18 tutorials;
- jaxnet's 6 demos and its 146 tests;
- the workbench prototypes.

**What came out:**
- **Graphics holds up.** With only the graphics swapped in, so that every number is today's, the prototype redraws 2,609 of the 2,615 plot items today draws and 56 of 60 drawing calls, across the 34 examples and course notebooks (measured).
  - What differs is small and named: the opening frame of the dynamic-programming sweep animations, one surface colour range, and the node count of nested diagrams.
  - Meshcat live frames send 11 commands instead of 98, and 2.1 kB instead of 20 kB (measured).
- **The examples and the courses run.** All 15 examples and all 16 course notebooks that run today run on the whole prototype. Every number that moves traces to a named cause: a round-2 pick, a defect fix from stage C2, or a decision already put to you.
- **One real defect, not fixed.** When a whole diagram is discretized, the prototype integrates each block alone over the period, with its inputs held. The couplings inside the diagram are frozen for 0.1 s at a time.
  - jaxnet's towed trawl (`femnet_tow`) then drifts off its steady tow (0.073 m/s in 1 s; its test allows 0.001), and the cable pull goes wrong by up to 2.1 MN.
  - This is a defect in how stage C1 flattens a discretized diagram. The pick does not require it. The fix is named below.
- **One pick with a real cost.** The prototype does not keep the held MPC command in the loop's state (stage C1's pick). Drawing a sampled MPC loop therefore re-solves the MPC at every frame.
  - The workbench supervisor run does not finish in 2,400 s (today: 538 s). `racecar_mu_mpc` takes 699 s (today: 120 s).
  - Alternatives: record the clocked outputs in the trajectory and draw from them, or keep the hold in the state as today.
- **The tutorials and jaxnet's tests fail only for named reasons.** 9 of 18 tutorials and 137 of 146 jaxnet tests pass. Every failure but one is a named pick, a round-2 piece not built, or the defect above. One jaxnet test (the door loop of `getting_started`) fails for a reason I could not trace.

**How each number is known.**
- M = measured: I ran it.
- R = recounted with check-1's counter (`cleanroom/check-1/count.py`).
- E = estimate.

Wall times in the table are single runs with two jobs in parallel on a 4-core machine. They are indicative only; stage D should alternate and repeat them.

## 1. Graphics on the prototype

### What was built

`cleanroom/integrated/integrated/graphics/`: 16 files, 1,079 code lines (R).
- **Round 1's drawing package** (709 + 233 code lines in round 1).
- **Round 2's amendments:**
  - the seven shapes;
  - the helpers `rod` (a cylinder along −y), `ground_line`, `torque_arc` with its chevron, `arrow` with today's barbs, `spring_between`, `point_pose`, `extruded`.
  - These answer stage A2's finding (b): round 1's arrow had half-width barbs and its torque arc had no chevron.
- **Meshcat:** one pose per frame, live frames on today's pipelined window.
- **Rendering and the camera:** a constant `camera=`; `render` as a one-sample `animate`.
- **The diagram:** port tables in the diagram drawing.
- **The verbs:** `activate.GRAPHICS` puts them on the facade classes, so unchanged scripts draw through them. The live session draws into the integrated view.

### Not built

| Piece | Status | Estimated size (E) |
| --- | --- | --- |
| Three-layer line description (`renderer="plotly"` on the line plots) | Today's figure path is used, counted per call | +≈200 |
| Layered matplotlib frames | Not built | 237 |
| Live plot | Not built | ≈120 |
| Meshcat's flipbook page reuse | Not built | — |
| The DP sweep's colour scale | Not built | — |
| The 15 plot modules round 1 draws with matplotlib directly | Still on today's figure description | — |

- The catalog skins still return today's primitives; `bridge.py` (40 lines) converts them at draw time. Stage A2 mapped all 775 drawing objects onto the shapes, so the skins themselves are unchanged.
- With the pieces above, graphics comes to about 1,680 (E), close to round 2's middle-point estimate of ≈1,750. This leaves out the skins (1,800 today, R) and the unported plot modules.

### Checks

| Check | Today | Prototype | How |
| --- | --- | --- | --- |
| Plot items redrawn, 34 examples and course notebooks, graphics only | 2,615 | 2,609 | M, `cases_graphics.tsv` |
| Drawing calls matched, same runs | 60 | 56 | M |
| pygame cart-pole live frame | 0.81–1.01 ms | 1.51–1.55 ms | M, two runs a side, one other job running |
| Meshcat racecar live frame | 2.28–3.03 ms | 0.68–0.93 ms | M, same runs |
| Meshcat commands / kB a frame | 98 / 20.03 | 11 / 2.13 | M |

- **The 6 plot items that differ:**
  - the dynamic-programming sweep animations' opening frame, in 5 cases (the failure-cost colour scale is not built);
  - one surface colour range.
- **The 4 calls that differ:** nested diagrams are drawn with their boundary nodes (for example 10 nodes against 5 in `racecar_dynamic_mpc`). This is the look choice round 2 left to you.
- **Both live frames are far under a 33 ms budget.**

## 2. The sweep

**How it ran:**
- Tolerance: |gap| ≤ 1e-6 · max|today| + 1e-9. Printed numbers are compared with wall-clock lines dropped.
- Seeds: as each script sets them; run_case seeds `random` and NumPy.
- Live games run with no renderer and no pilot, to tf = 2 s, on both sides.
- Teaching, workbench and jaxnet are read from exports of their newest branches. Teaching comes from origin/dev-alex e5dbe80, because the local checkout is one commit behind.

**The columns of the table:**
- "Pictures, graphics only": today's library with only the integrated graphics. This is graphics' own verdict.
- "Pictures, whole prototype": these items move wherever the numbers move.
- "—": not run in that mode.

### Totals (M)

| Group | Scripts | Run today | Run on the prototype | Numbers same / within / differ |
| --- | ---: | ---: | ---: | --- |
| Examples | 15 | 15 | 15 | 111 / 16 / 14 |
| Course notebooks | 19 | 16 | 16 | 303 / 19 / 17 |
| Tutorials (soft) | 18 | 18 | 9 | 187 / 13 / 7 |
| jaxnet demos | 6 | 6 | 6 | 47 / 5 / 5 |
| jaxnet tests | 146 | 146 pass | 137 pass | — |
| Workbench prototypes | 8 | 6 | 4 | 70 / 9 / 16 |

Notes on the counts:
- **The brief's "14 examples and 20 notebooks"** are 15 scripts (the four games count separately) and 19 distinct notebook links (stage A1's finding (g)).
- **The 3 course notebooks that fail** fail on both sides: no `stable_baselines3`, no `torch`, an exercise stub.
- **Workbench's course scripts** (gmc714, gro203, gro211, 6 files) import no minilink (grep, M), so they are not run.
- **jaxnet's four notebooks** are covered by its tests.

### The table

| Script | Today | Prototype | Wall today / prototype [s] | Numbers: same / within / differ | Pictures, graphics only | Pictures, whole prototype | What moved or failed, and the pick |
| --- | --- | --- | --- | --- | --- | --- | --- |
| examples_cartpole_lqg | ok | ok | 7.29 / 14.01 | 18 / 1 / 0 | 14/14, calls 3/3 | 14/14, calls 3/3 |  |
| examples_cartpole_swingup_trajopt | ok | ok | 12.58 / 63.84 | 8 / 0 / 4 | 15/15, calls 4/4 | 2/15, calls 3/4 | moved: defect 1 fixed (179 iterations, feasible, J 9.97 against 12.20; C2) |
| examples_drone_learns_to_fly_with_PPO | ok | ok | 46.86 / 120.99 | 5 / 0 / 0 | 614/614, calls 3/3 | 614/614, calls 3/3 | printed: two numbers at 8e-16 |
| examples_game_mode_game_cartpole | ok | ok | 2.97 / 1.06 | 4 / 1 / 1 | 5/5 | 3/5 | moved: the live physics step (C1 pick: RK4 at the frame, 2.4e-6 from a fine reference against today's 3.8e-5) |
| examples_game_mode_game_offroad | ok | ok | 10.15 / 3.65 | 4 / 1 / 1 | 0/0 | 0/0 | moved: the live physics step (C1 pick; today's step is calibrated per machine) |
| examples_game_mode_game_udes_racecar | ok | ok | 5.04 / 1.67 | 2 / 1 / 0 | 0/0 | 0/0 |  |
| examples_game_mode_game_ur5_setpoint | ok | ok | 42.4 / 12.66 | 4 / 2 / 0 | 18/18, calls 1/1 | 18/18, calls 1/1 | printed: today's verbose panel not ported |
| examples_pendulum_classical_control | ok | ok | 6.92 / 4.45 | 12 / 4 / 0 | 24/24, calls 5/5 | 24/24, calls 5/5 | printed: the model's printout loses "x (2)" (expose_state goes) |
| examples_pendulum_compare_planner | ok | ok | 34.23 / 74.07 | 3 / 0 / 0 | 1521/1521 | 4/1521 | moved: defect 2 (TrajOpt scored closed loop) and defect 9 (RRT's path cost is ∫g dt); C2 |
| examples_pendulum_mpc_autotuning | ok | ok | 16.73 / 27.06 | 4 / 0 / 0 | 6/6, calls 1/1 | 0/6, calls 0/1 | moved: Adam's ε form (a decision, C2); 6 extra numbers |
| examples_pendulum_pid_autotuning | ok | ok | 5.22 / 9.1 | 5 / 0 / 0 | 0/0, calls 2/2 | 0/0, calls 1/2 | printed: e_int_min/e_int_max dropped (a decision, C2); gains identical |
| examples_pendulum_value_iteration | ok | ok | 35.97 / 27.9 | 8 / 0 / 0 | 12/13, calls 2/2 | 8/13, calls 2/2 | printed: the VI engine's progress lines; J* identical |
| examples_racecar_dynamic_mpc | ok | ok | 21.43 / 64.73 | 13 / 3 / 4 | 11/11, calls 1/2 | 0/11, calls 1/2 | moved: SLSQP's sensitivity to a 1e-14 change of its guess (C2); lap 27.8 against 28.6 m |
| examples_racecar_kinematic_mppi | ok | ok | 27.95 / 25.15 | 8 / 3 / 4 | 11/11, calls 1/2 | 0/11, calls 1/2 | adapted (control_cost= becomes alpha=, defect 8); lap arc 23.174 against 23.143 |
| examples_robot_arm_impedance | ok | ok | 20.52 / 28.05 | 13 / 0 / 0 | 6/6, calls 2/2 | 6/6, calls 2/2 |  |
| jaxnet_femnet_dynamic | ok | ok | 10.65 / 8.68 | 15 / 2 / 0 | — | 2/2, calls 1/1 | two drawing commands fewer per clip (1,304 against 1,310): the first object's pose, not traced |
| jaxnet_femnet_static | ok | ok | 9.27 / 10.77 | 2 / 0 / 0 | — | 0/0, calls 1/1 |  |
| jaxnet_femnet_tow | ok | ok | 13.25 / 31.63 | 10 / 0 / 5 | — | 0/3, calls 2/2 | DEFECT, not fixed: discretize(diagram) integrates each block alone with its input held over the period (C1's flattening); the tow pull is off by up to 2.1e6 N |
| jaxnet_minirig | ok | ok | 4.68 / 7.29 | 8 / 1 / 0 | — | 7/7, calls 1/2 |  |
| jaxnet_trawl | ok | ok | 20.17 / 33.12 | 5 / 0 / 0 | — | 7/7, calls 1/2 |  |
| jaxnet_trawl_game | ok | ok | 24.14 / 44.48 | 7 / 2 / 0 | — | 15/15 |  |
| teaching_classical_control_transfer_function_analysis | ok | ok | 4.08 / 1.27 | 13 / 0 / 0 | 40/40, calls 1/1 | 40/40, calls 1/1 |  |
| teaching_dynamic_programming_double_integrator_minimum_time_value_iteration | ok | ok | 9.05 / 5.52 | 12 / 0 / 1 | 22/23 | 14/23 | moved: defect 6 (VI edge cells), residual 0.47 to 0.0006 (C2) |
| teaching_dynamic_programming_double_integrator_policy_evaluation | ok | ok | 6.3 / 8.31 | 11 / 0 / 1 | 18/19 | 16/19 | moved: defect 6 (VI edge cells; C2) |
| teaching_dynamic_programming_grid_world_value_iteration | ok | ok | 15.71 / 10.19 | 21 / 0 / 0 | 10/11 | 8/11 |  |
| teaching_dynamic_programming_pendulum_cost_to_go_approximation | ok | ok | 57.34 / 75.23 | 12 / 0 / 3 | 8/9 | 6/9 | moved: VI on float64 and edge cells (C2), J 4e-3 |
| teaching_dynamic_programming_pendulum_value_iteration | ok | ok | 69.73 / 33.83 | 6 / 0 / 0 | 13/14, calls 2/2 | 10/14, calls 2/2 |  |
| teaching_dynamic_programming_pendulum_value_iteration_vs_lqr | ok | ok | 69.41 / 38.62 | 22 / 0 / 0 | 26/26, calls 2/2 | 25/26, calls 2/2 |  |
| teaching_dynamics_ode_simulation | ok | ok | 0.56 / 0.82 | 13 / 0 / 0 | 14/14, calls 3/3 | 14/14, calls 3/3 |  |
| teaching_mpc_racecar_lqr_to_mpc | ok | ok | 53.69 / 305.26 | 30 / 15 / 5 | 34/34, calls 7/9 | 29/34, calls 6/9 | adapted (alpha=); moved: the MPPI lap; slower: the drawing re-solves the MPC at every frame (C1 pick: the held command is not in the state) |
| teaching_optimization_line_sgd | ok | ok | 0.02 / 0.04 | 13 / 0 / 0 | 4/4 | 4/4 |  |
| teaching_reinforcement_learning_drone_ppo | ok | ok | 12.01 / 17.3 | 13 / 0 / 0 | 30/30, calls 3/3 | 30/30, calls 3/3 |  |
| teaching_reinforcement_learning_gymnasium_interface | failed | failed | 0.02 / 0.05 | 0 / 0 / 0 | 0/0 | 0/0 | environment: no stable_baselines3 (both sides) |
| teaching_reinforcement_learning_particle_gymnasium_environment | failed | failed | 0.16 / 0.27 | 10 / 0 / 0 | 0/0 | 0/0 | an exercise stub (both sides) |
| teaching_reinforcement_learning_pendulum_value_iteration_vs_lqr_vs_ppo | ok | ok | 64.66 / 103.38 | 33 / 0 / 0 | 30/30, calls 6/6 | 27/30, calls 6/6 |  |
| teaching_reinforcement_learning_pendulum_value_iteration_vs_lqr_vs_ppo_sb3 | failed | failed | 31.89 / 23.98 | 10 / 0 / 0 | 2/2 | 1/2 | environment: no torch (both sides) |
| teaching_state_space_control_cartpole_dynamic_controller | ok | ok | 2.42 / 1.99 | 5 / 1 / 0 | 13/13, calls 2/2 | 8/13, calls 2/2 | moved: eps=0.01 means finite differences (round 2 eps rule (b)), 7.9e-7 |
| teaching_state_space_control_cartpole_lqr | ok | ok | 18.53 / 59.51 | 27 / 3 / 7 | 79/79, calls 2/2 | 50/79, calls 2/2 | moved: defect 1 (the swing-up reference; C2); TimeVaryingFeedback's r port gone (a decision) |
| teaching_state_space_control_cartpole_static_controller | ok | ok | 0.64 / 0.85 | 6 / 0 / 0 | 7/7, calls 3/3 | 7/7, calls 3/3 |  |
| teaching_state_space_control_numpy_linear_systems | ok | ok | 1.39 / 0.23 | 46 / 0 / 0 | 2/2 | 2/2 |  |
| tutorials_advanced_01_discrete_and_hybrid | ok | failed | 3.97 / 0.01 | 12 / 0 / 0 | — | 0/9 | core pick: SampledSystem's kind goes (round 2 core 3a) |
| tutorials_advanced_02_optimal_control | ok | failed | 35.12 / 17.09 | 1 / 0 / 0 | — | 13/31 | not built: RRT's search animation (round 2 keeps it as a callback) |
| tutorials_advanced_03_mpc_and_mppi | ok | failed | 53.38 / 256.23 | 9 / 8 / 2 | — | 4/122, calls 1/2 | not built: MPPI's sampled-futures plot; the MPPI run moves (C2's MPPI) |
| tutorials_advanced_04_reinforcement_learning | ok | ok | 30.6 / 45.36 | 13 / 0 / 0 | — | 13/13, calls 1/1 | printed: wall-clock times only |
| tutorials_advanced_05_differentiable | ok | failed | 20.49 / 0.45 | 3 / 0 / 0 | — | 0/9 | core pick: Compiled.rollout is keyword-only (round 2 core) |
| tutorials_basics_01_minilink | ok | ok | 3.06 / 3.25 | 15 / 0 / 0 | — | 26/26, calls 4/5 |  |
| tutorials_basics_02_analyze_and_control | ok | ok | 9.22 / 13.19 | 42 / 2 / 0 | — | 62/62, calls 4/4 |  |
| tutorials_basics_03_plan_and_sample | ok | ok | 5.93 / 8.67 | 6 / 1 / 0 | — | 20/22, calls 1/1 |  |
| tutorials_core_01_systems | ok | failed | 4.15 / 1.73 | 19 / 0 / 0 | — | 7/27, calls 0/3 | simulation pick: Simulator.solver_mode goes |
| tutorials_core_02_parameters | ok | ok | 1.93 / 1.77 | 5 / 0 / 0 | — | 0/0 |  |
| tutorials_core_03_sets_fields_distributions | ok | ok | 0.27 / 0.14 | 8 / 0 / 0 | — | 0/0 |  |
| tutorials_core_04_costs | ok | ok | 0.99 / 1.06 | 17 / 0 / 0 | — | 2/2 |  |
| tutorials_core_05_problem | ok | ok | 0.21 / 0.02 | 8 / 0 / 0 | — | 0/0 |  |
| tutorials_core_06_compile_and_evaluate | ok | failed | 7.31 / 50.38 | 5 / 0 / 1 | — | 5/5 | core pick: Compiled.rollout is keyword-only |
| tutorials_core_07_program | ok | failed | 4.29 / 5.4 | 0 / 0 / 0 | — | 5/7 | trajopt pick: the program-evaluator layer goes (opt.program_evaluator; round 2 trajopt 8) |
| tutorials_core_08_planners | ok | ok | 12.4 / 14.28 | 9 / 2 / 3 | — | 21/32 | moved: the MPC's z at 3e-6 relative (SLSQP's tolerance on the integrated transcription), not traced |
| tutorials_core_09_plots_and_animations | ok | failed | 10.07 / 0.2 | 5 / 0 / 1 | — | 3/22, calls 0/5 | graphics pick 1: FigureSpec dropped (the .spec cells) |
| tutorials_showcase_minilink | ok | failed | 577.82 / 3.05 | 10 / 0 / 0 | — | 14/280, calls 3/14 | not built: the trajectory optimization live plot as a callback (round 2 trajopt 9) |
| workbench_prototypes_dynamic_supervisor_dynamic_supervisor | failed | failed | 386.1 / 132.48 | 30 / 2 / 9 | — | 40/119, calls 1/8 | core pick detail: mpc % dt is a view that hides a diagram's attributes (driver.subsystems['mpc'].pv); today fails later on cyipopt |
| workbench_prototypes_dynamic_supervisor_evaluate | ok | ok | 5.32 / 10.78 | 5 / 2 / 1 | — | 11/13, calls 1/2 | the plant's input at the last sample is held, not read at the final state (5.4 at one sample) |
| workbench_prototypes_dynamic_supervisor_simulate | ok | timeout | 538.4 / > 2,400 | — | — | — | slower beyond the timeout: the drawing re-solves the MPC at every frame (C1 pick; py-spy: 73 % of a 7.5 min window) |
| workbench_prototypes_dynamic_supervisor_simulate_friction | ok | failed | 42.5 / 0.92 | 0 / 0 / 0 | — | 0/18, calls 0/2 | not built: multi-rate loops (round 2 core 3b) |
| workbench_prototypes_dynamic_supervisor_tune | failed | failed | 4.48 / 0.8 | 0 / 0 / 0 | — | 0/0 | environment: no cyipopt (both sides); the judge's rows fixed on the way |
| workbench_prototypes_friction_friction_estimation | ok | ok | 31.62 / 46.44 | 12 / 0 / 0 | — | 15/15, calls 0/1 |  |
| workbench_prototypes_friction_racecar_friction_estimation | ok | ok | 14.78 / 4.59 | 3 / 1 / 1 | — | 0/0, calls 0/2 | moved: the live physics step (C1 pick) |
| workbench_prototypes_friction_racecar_mu_mpc | ok | ok | 119.62 / 698.94 | 20 / 4 / 5 | — | 0/26, calls 1/2 | slower: the drawing re-solves the MPC (C1 pick); the run moves 0.3 % (SLSQP, as racecar_dynamic_mpc) |

### jaxnet's tests (M)

- **Today:** 146 of 146 pass (1,703 s, one worker).
- **Prototype, on the final code:** 137 of 146 pass (956 s, two workers).

| Failing tests | Count | Cause |
| --- | ---: | --- |
| `test_flying` and the three of `minirig_design` | 4 | They call `Compiled.rollout` positionally: the keyword-only pick |
| `minirig_analysis` | 2 | They step one named input with `compute_trajectory(port=)`, which the integrated simulator refuses |
| `test_solvers` | 1 | It builds `SampledSystem(kind=)`: the pick |
| `femnet_tow` steady tow | 1 | The defect of §3 |
| `getting_started` door loop | 1 | On the prototype the loop's run holds one sample; the controller's force (5,000 N) does reach the net. The cause is not traced |

The first run had two more failures, both fixed this stage: `trawl_analysis` (`plot_pzmap(minimal=)` missing) and `trawl_game` (a nested box's outputs not recorded).

## 3. Findings against the picks, and defects

### Defects found and fixed in the prototype (M)

Each is a defect of the prototype, not a change of pick (BORROWED.md §6.1.1).
- **JAX traced every substep.** RK4 substeps under JAX were unrolled, in compile and in the sampled flow step. jaxnet's `femnet_tow` traced 400 copies of the net's rates and did not finish in 900 s. As one `fori_loop` it runs in 30.7 s against today's 13.2 s.
- **The input sequence was read in the wrong layout.** `compute_rollout(u=)` read a sequence as (N, m), where today takes (m, N), the layout of `traj.u`. Under JAX the out-of-range row index was clamped silently: a wrong run with no error.
- **The plant step was too fine.** A sampled loop's plant step took a stateless block's default 1 ms time constant: 40,001 samples instead of 401 in tutorial `basics/03`. It now comes from the integrated blocks' own time constants.
- **The judge recorded too little.** Its trajectory recorded only the plant input. It now records every block output; the workbench supervisor reads `v_ref` from it.
- **A program without `params`** has functions of z alone, as today's tutorial `core/07` writes them.
- **Recorded signals** name a nested box's own outputs (`rig:y`).
- **`plot_pzmap`** takes `minimal=` and `radius=`.
- **A sampled view of a leaf block** reads the block's attributes.
- **A `SampledSystem`** shows its source's look and camera hints, and its tick time is in seconds.
- **`reconstruct_internal_signals`** evaluates the diagram once per sample.

### Defects found and not fixed

1. **A discretized diagram freezes its internal couplings.** `discretize(diagram)` gives every block the view's clock. A clocked block that does not tick is then integrated alone over the period, with its input held at the period's start.
   - Effect on `femnet_tow` (0.1 s period, 100 RK4 substeps): the boat drifts 0.073 m/s in 1 s, and the pull is off by up to 2.1e6 N (M).
   - The fix: a sampled view of a continuous box flattens to flowing leaves, integrated jointly with the view's own substeps.
   - It lives in stage C1's flattening, so I recorded it rather than rewrite the flattening.
2. **The `getting_started` door loop runs to one sample** on the prototype. Cause not traced.
3. **The judge holds the plant input at the last sample** instead of reading it at the final state: 5.4 at one sample in workbench `evaluate`.

### Picks the sweep counts against, with their alternatives

- **The held command is not in the loop's state (stage C1).** Drawing a sampled MPC loop re-solves the MPC twice a frame: once for the poses, once for the geometry.
  - py-spy on the workbench supervisor: 73 % of a 7.5-minute window is spent in `animate` → the MPC's SLSQP solve (M).
  - The simulation itself takes a few minutes; the run does not finish in 2,400 s (today: 538 s).
  - `racecar_mu_mpc`: 699 s against 120 s. GRO501 `racecar_lqr_to_mpc`: 305 s against 54 s. Single runs, two jobs in parallel.
  - Alternatives: (a) record the clocked outputs in the trajectory and draw from them; (b) keep the hold in the state, as today. Stage C2 found the same cost.
- **`Compiled.rollout` is keyword-only (round 2 core).** 6 callers fail: tutorials `core/06` and `advanced/05`, jaxnet `test_flying` and the three `minirig_design` tests. Alternative: keep the positional form.
- **`SampledSystem(kind=)` goes (round 2 core 3a).** 2 callers: tutorial `advanced/01`, jaxnet `test_solvers`.
- **`compute_trajectory(port=)` goes.** 2 jaxnet tests (`minirig_analysis`). Alternative: keep `port=`.
- **`mpc % dt` is a view that hides the clocked diagram's own attributes.** Workbench `dynamic_supervisor.ipynb` reads `driver.subsystems["mpc"].pv`. Alternative: a step diagram on a clock stays the diagram, as today's `%` does.

### Other cases

- **Picks not built that fail tutorials:** the RRT search animation, MPPI's sampled-futures plot, the trajectory-optimization live plot, `Simulator.solver_mode`, `opt.program_evaluator`, `FigureSpec`. Each is a round-2 decision already listed.
- **Workbench `simulate_friction`** needs multi-rate loops, which are not built.

## 4. What stays borrowed, and why

BORROWED.md §8 has the full list. In short:
- **The wiring layer** (1,689 code lines, R): no round-1 prototype carries the surface round 2 restores. It is the largest debt.
- **Kept by the picks:** the port model, the mechanical base, the mathematical objects, `params.py`, the blocks and the catalog.
- **Kept by the picks, or a merge not built:** the planner base; the problems and step problems; the MPC block; RRT\*; RL; the analysis and design verbs; estimation; interfaces. The step-problem merge and one Gaussian policy are not built.
- **Graphics:**
  - the primitives and skins, converted at draw time; their rewrite onto the shapes is mapped, not done;
  - the overlay classes;
  - the pipelined window;
  - the mesh loaders;
  - today's figure description for 15 plot modules;
  - the Plotly paths, because the three-layer line description is not built;
  - the live plot, which is not built.

## 5. Lines (R, `cleanroom/round3/integrate-sweep/lines.txt`)

- **The whole integrated package:** 5,016 code lines in 42 files.
  - core 1,410
  - simulation 334
  - judge 283
  - activation 224
  - planning 1,342
  - optimization 136
  - control 208
  - graphics 1,079
- **Today's `graphical/`:** 9,106 including the skins. The two plotting and animation facades: 581.

## 6. What I could not verify

- **Speed:** every wall time is a single run with two jobs in parallel; stage D should alternate and repeat them.
- **The door loop:** a second diagnostic run timed out.
- **The 3e-6 relative gap** in the MPC's z in tutorial `core/08`.
- **`femnet_dynamic`'s Meshcat clip:** 6 commands fewer, and a different first pose.
- **Graphics-only mode** was not run on the tutorials, jaxnet or workbench.
- **Runs with JAX blocked.**
- **GMC714's labs** (pyro).
- **Edits during runs:** some prototype edits landed while a run had already imported the modules (logged in the journal). Every table row comes from the last pass on the final code, except `racecar_mu_mpc` (rerun on the final code separately) and `simulate` (timed out before the last edits; those edits do not touch its path).

The scripts, runs, tables and journal are in `cleanroom/round3/integrate-sweep/`. The prototype and BORROWED.md are in `cleanroom/integrated/`. Branch `claude/cleanroom-run`, last commit e57f6316a.

