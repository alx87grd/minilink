<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Round 3, stage D2: speed and size

## 1. Summary

**Bottom line.** Taken together, the integrated prototype is about as fast as today's dev-alex.
- With JAX, the 26 non-game examples and course notebooks take 1,032 s against 814 s today (1.27x).
- With JAX absent, the 16 non-game cases that run take 306 s against 477 s (0.64x).
- Import time is the same within noise.
- A wheel built from the prototype's files would be 16 to 24 % smaller (estimate).

**Where the time goes.** A few scripts carry the whole slowdown, and each traces to a cause:

| Cause | What it costs | What it is |
| --- | --- | --- |
| 1. The JAX `f` boundary | 13x a call | prototype defect, about 5 lines |
| 2. The derivative verbs recompile at every operating point | cartpole_lqr 2.5x, swing-up 3x, lqg 1.27x | prototype defect, a cached compile |
| 3. The judge recompiles for every Monte Carlo trial | drone example 2.1x | prototype defect |
| 4. The value-iteration law does not trace on JAX | compare_planner 1.75x | prototype defect |
| 5. The notebook player is built without the layered frames round 2 kept | player 3.2x, GIF 1.8x | not built (BORROWED §6.3) |
| 6. The held MPC command is kept out of the loop's state, so drawing re-solves the MPC every frame | lqr_to_mpc 4.2x | **a pick that fails** |
| 7. The live game's step ignores the frame's time budget | UR5 1.8 budgets a frame on JAX, 92 on NumPy | **a pick that fails** |

**What is faster.**
- Value iteration: 2 to 2.6x faster, in every DP notebook, with JAX or without.
- The linear-analysis notebooks: 2 to 10x faster.
- The racecar MPPI example: 1.5x faster.
- The UR5 game's start-up: 52.9 s → 14.4 s.

**Not a cost: the swing-up's extra iterations.** Today stops at 100 iterations, infeasible. The prototype runs 179 iterations to a feasible plan, at the same cost per iteration.

## 2. How it was measured

All numbers in this section are measured.

**Machine.** 4 cores (Intel Xeon @ 2.10 GHz), 15 GB. Python 3.13.18, NumPy 2.5.3, SciPy 1.18.1, JAX 0.12.1, matplotlib 3.11.2.

**The two sides.**
- Today: the worktree's `minilink/`, dev-alex at 0f911b89d.
- Integrated: `cleanroom/integrated/` as stages C1 to C3 left it, activated with `integrated.activate.install()`.

**Alternation and repetition.**
- Every comparison runs the two sides back to back in fresh processes.
- The order is swapped at each repetition: A B, B A, A B, ...
- Each table states its number of repetitions.
- Every run is headless.

**Cores.**
- The wall sweeps were pinned to cores 0 and 1 (`taskset`). The benches and profiles ran on cores 2 and 3, at the same time.
- Absolute times are therefore two-core times. Ratios are fair, because both sides of a pair ran under the same load.
- A first, unpinned sweep was discarded. Development runs beside it had moved single cases by 2 to 4x (the swing-up took 53 s against C3's 12.6 s).

**Cold and warm.**
- **Cold:** the first call of a path in a fresh process. The compile, the JAX trace and XLA's compilation are included; the imports and the set-up are not.
- **Warm:** the median of the repeats that follow, in the same process.

**Whole scripts.**
- Each runs through stage C3's `run_case.py`: seeded and headless.
- A live session runs with no renderer and no pilot, to `tf = 2 s`.
- Its `wall_s` is the script's own time. The harness set-up and the fingerprint are left out.

**Verdicts.**
- "Slower" or "faster" means the two sides' min–max ranges do not overlap.
- "Within noise" means they do.
- A borderline line was repeated 5 more times before being called.

**What was run.**
- Benches and walls: 31 cases × 3 repetitions × 2 sides with JAX, and 19 × 3 × 2 without. JAX absent means stage D1's `blocked_finder`: no JAX module loads, checked in every run's module list.
- Benches: 15 hot paths × 3 to 5 processes a side, and 3 of them again with JAX absent.
- Repeats of the borderline lines.
- Profiles and probes.
- Import time: 9 processes a side.
- The wheel.

## 3. The hot paths

Each bench is one fresh process per repetition. Times are in seconds; the medians are in bold. The `f` rows time 300 calls; the per-call times are given after the table. All numbers are measured.

| Hot path (the case it stands for) | n | Cold today | Cold integrated | Ratio | Warm today | Warm integrated | Ratio | Verdict (warm) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `f` NumPy, cart-pole LQR loop | 5 | **0.0077** | **0.0102** | 1.32 | **0.0075** | **0.0099** | 1.32 | slower |
| `f` JAX, same loop | 5 | **0.229** | **0.280** | 1.22 | **0.0049** | **0.0628** | **12.8** | slower |
| `compute_trajectory(tf=10)`, NumPy (every example) | 5 | **0.097** | **0.179** | 1.85 | **0.090** | **0.157** | 1.75 | slower |
| jitted rollout, 400 RK4 steps (judge, MPC) | 5 | **0.53** | **0.64** | 1.20 | **0.0034** | **0.0037** | 1.09 | within noise |
| `jax.grad` through it (pid_autotuning) | 5 | **0.95** | **1.17** | 1.23 | **0.0034** | **0.0035** | 1.03 | within noise |
| Judge Monte Carlo, 200 trials × 800 steps (cartpole_lqg) | 5 | **3.35** | **4.01** | 1.20 (slower) | **3.23** | **2.72** | 0.84 | faster |
| MPPI solve, 2,048 futures (kinematic_mppi) | 5 | **2.83** | **2.21** | 0.78 (faster) | **0.091** | **0.089** | 0.98 | within noise |
| PPO iteration, 2,048 steps (drone) | 3 | **4.82** | **4.81** | 1.00 | **0.112** | **0.115** | 1.03 | within noise |
| MPC solve, compiled face (dynamic_mpc) | 3 | **2.95** | **2.69** | 0.91 | **0.017** | **0.016** | 0.97 | within noise |
| MPC sampled loop, 1 s, 10 ticks | 3 + 5 | **4.04** | **4.00** | 0.99 | **3.48** | **3.93** | 1.13 | slower (repeated) |
| Swing-up trajectory optimization (swingup_trajopt) | 3 | **3.72** | **6.05** | 1.63 | **3.70** | **6.02** | 1.63 | slower: 100 against 179 iterations |
| Value iteration, (101, 101) × 21, NumPy | 3 | **12.2** | **6.3** | 0.51 | **11.9** | **5.9** | 0.50 | faster |
| Value iteration, same, JAX | 3 | **11.7** | **6.1** | 0.52 | **9.0** | **6.2** | 0.68 | faster |
| Notebook player, 10 s cart-pole | 3 | **9.2** | **29.0** | 3.15 | **9.0** | **28.9** | **3.22** | slower |
| GIF, same run | 3 | **22.2** | **31.6** | 1.42 | **17.8** | **32.1** | 1.80 | slower |

**Per call.** NumPy `f`: 25 µs today against 33 µs integrated. JAX `f`: 16 µs against 209 µs.

**Checks on the numbers.**
- Every bench returns a number of its run, and both sides return the same one, except two intended differences:
  - MPPI's J: the `alpha` reading, defect 8 of round 2;
  - the swing-up's J: 12.198 today, infeasible; 9.973 integrated, feasible (defect 1).
- The VI cost-to-go agrees to 3e-13.

**With JAX absent** (3 processes a side, measured):

| Hot path | Warm today [s] | Warm integrated [s] | Ratio |
| --- | ---: | ---: | ---: |
| `f`, NumPy | 0.0071 | 0.0092 | 1.30 (within noise) |
| `compute_trajectory` | 0.078 | 0.164 | 2.09 (slower) |
| Value iteration | 11.8 | 6.6 | 0.56 (faster) |

## 4. The examples and course notebooks

These are the scripts' own wall times: the median of 3 alternated runs, min–max in brackets (measured; `walls.tsv`). The two MPPI callers run their `alpha=` copy on the prototype.

| Case | Today [s] | Integrated [s] | Ratio | Verdict | Cause (§5) |
| --- | ---: | ---: | ---: | --- | --- |
| racecar_lqr_to_mpc (GRO860) | 81.3 (79.8–83.7) | 341 (327–344) | **4.20** | slower | 6 |
| cartpole_swingup_trajopt | 9.6 (9.2–9.6) | 29.2 (29.0–29.9) | **3.05** | slower | 2, and the iterations |
| cartpole_lqr (GRO501) | 18.2 (18.2–18.6) | 45.2 (43.0–45.5) | **2.48** | slower | 2, and the iterations |
| drone_learns_to_fly_with_PPO | 55.2 (54.3–59.4) | 117 (117–120) | **2.13** | slower | 3 |
| pendulum_compare_planner | 43.1 (42.7–43.4) | 75.3 (69.2–76.9) | **1.75** | slower | 4 |
| cartpole_lqg | 9.7 (9.4–10.3) | 12.3 (11.9–12.9) | 1.27 | slower; 5 repeats: 1.26 | 2, and the judge's cold compile |
| double_integrator_policy_evaluation | 8.4 (8.3–8.6) | 9.6 (8.9–9.8) | 1.14 | 5 repeats: 0.98, within noise | — |
| teaching drone_ppo | 17.8 | 19.5 | 1.10 | within noise | |
| ode_simulation | 0.77 | 0.85 | 1.10 | within noise | |
| robot_arm_impedance | 28.6 | 29.8 | 1.04 | within noise | |
| pendulum_value_iteration_vs_lqr_vs_ppo | 94.8 | 97.5 | 1.03 | within noise | |
| pendulum_mpc_autotuning | 27.3 | 28.1 | 1.03 | within noise | |
| pendulum_pid_autotuning | 8.1 | 8.0 | 1.00 | within noise | |
| line_sgd | 0.03 | 0.03 | 1.00 | within noise | |
| cartpole_static_controller | 0.94 | 0.81 | 0.86 | within noise | |
| racecar_dynamic_mpc | 13.2 (13.2–13.7) | 12.0 (11.9–12.2) | 0.91 | faster | |
| pendulum_cost_to_go_approximation | 78.7 | 57.3 | 0.73 | faster | the VI engine |
| racecar_kinematic_mppi | 36.0 | 23.3 | 0.65 | faster | MPPI's cold compile, and the VI-free spine |
| pendulum_value_iteration (example) | 48.2 | 28.4 | 0.59 | faster | the VI engine |
| pendulum_classical_control | 8.1 | 4.5 | 0.55 | faster | the linear class |
| cartpole_dynamic_controller | 3.7 | 2.0 | 0.54 | faster | the linear class |
| double_integrator_minimum_time_value_iteration | 11.6 | 5.8 | 0.50 | faster | the VI engine |
| grid_world_value_iteration | 22.1 | 10.2 | 0.46 | faster | the VI engine |
| pendulum_value_iteration_vs_lqr | 92.2 | 38.6 | 0.42 | faster | the VI engine |
| pendulum_value_iteration (GRO860) | 88.4 | 33.6 | 0.38 | faster | the VI engine |
| transfer_function_analysis | 5.85 | 1.08 | 0.18 | faster | the linear class |
| numpy_linear_systems | 2.06 | 0.21 | 0.10 | faster | the linear class, and no scipy.signal import |
| game_ur5_setpoint | 52.9 | 14.4 | 0.27 | faster start-up; the game itself see 7 | today's calibration: 48 s of XLA compile |
| game_cartpole, game_offroad, game_udes_racecar | 3.1, 13.0, 6.1 | 1.1, 5.3, 1.7 | — | not comparable | today sleeps out each frame headless; the prototype does not |

**With JAX absent** (19 cases, 3 runs; measured; `walls_nojax.tsv`):

| Case | Today [s] | Integrated [s] | Ratio | Verdict |
| --- | ---: | ---: | ---: | --- |
| Value-iteration cases | — | — | 0.41 to 0.54 | faster, as with JAX |
| numpy_linear_systems | — | — | 0.29 | faster |
| transfer_function_analysis | — | — | 0.61 | faster |
| compare_planner | 65.2 | 66.6 | 1.02 | within noise: today runs on NumPy too |
| pendulum_classical_control | 7.3 | 8.9 | 1.21 | slower; 5 repeats: 1.24 |
| cartpole_dynamic_controller | — | — | 1.14 | 5 repeats: 1.30, ranges overlap |
| ode_simulation | — | — | 1.14 | 5 repeats: 0.89, within noise |
| policy_evaluation | — | — | 1.05 | 5 repeats: 1.15, ranges overlap |
| **game_ur5_setpoint** | 3.1 | **160** | **52** | slower |
| **game_offroad** | 2.1 | **18.9** | **9.0** | slower |

The small JAX-absent slowdowns are consistent with NumPy `f` being 1.3x slower and `compute_trajectory` 2.1x slower; this is an inference, not profiled. The two game rows are cause 7.

## 5. Each slowdown, traced

Every cause below was found by a profile or a probe, one run a side, in `profiles/` and the `probe_*` files. Fix sizes are estimates.

### 1. The JAX boundary converts eagerly (prototype defect)

**Measured.**
- `Compiled.canonical` calls `jnp.asarray` on `x`, `u` and `t` before the jitted call: three eager device puts. They take 90 % of the call, 205–317 µs against today's 17–21 µs.
- `probe_boundary.py` converts on the host instead (`np.asarray(·, float64)`, the same shapes; a traced value is left to JAX). The call then takes 22–44 µs, with one trace over 8 mixed-type calls, and `f` stays identical.

**What it touches.** Every host-side `f` call on JAX.

**Fix (estimate).** About 5 lines. The canonical boundary of round 2 core 1 stands; only its conversion moves.

### 2. The derivative verbs recompile at every operating point (prototype defect)

**Measured.**
- `activate.jacobian_on_the_compile`, which stands for round 2's "every derivative from the one compile's `jacobian`", calls `compile_system(sys)` on each call. Each call then pays an XLA compile.
- Its cost per derivative and in total:

| Where | Calls | Today | Integrated |
| --- | ---: | ---: | ---: |
| cartpole_lqr, `lqr_trajectory` | 102 | 0.05 s each, 4.7 s | 0.29 s each, 30 s |
| Swing-up example | 82 | — | 24.4 s of 35.8 s |
| cartpole_lqg | 28 | 4.0 s | 6.2 s |

**Fix (estimate).** Cache the compile per system: it already caches its jitted functions. Under 10 lines.

### 3. The judge recompiles its rollout for every trial (prototype defect)

**Measured.**
- The rollout's jit key holds `id(rate)`. `ProblemEvaluator.run` builds `rate` as a fresh closure at every run.
- So `problem.compare`, which builds each trial's trajectory, compiles once per trial: 380 XLA compiles, 108 s, in the drone example. Today's batched path takes 9.4 s.
- Each executable stays cached, held through its closure: memory grows with the number of trials.

**Fix (estimate).** Build `rate` once per judge, with ρ, t₀ and the cost's tree passed as arguments. About 10 lines.

### 4. The VI law does not trace (prototype defect)

**Measured.**
- `integrated/planning/value_iteration.py:459` (`ctl`) calls `np.asarray` on a field's value. Tracing it fails with `TracerArrayConversionError` (probe_compare_trace.py).
- `comparison.score_entries` then puts all five laws on NumPy: 1,020 Python-loop rollouts, 107 s, against today's batched JAX, 15 s.
- With JAX absent, both sides run on NumPy and compare_planner ties: 65 against 67 s.

**Fix (estimate).** Write `ctl` with the array module. A few lines.

### 5. The player redraws every frame (not built)

**Measured** (probe_player.py, two alternated runs each, the second beside a profile):

| | Player | GIF |
| --- | ---: | ---: |
| Today | 9.0–9.2 s | 15.9–16.1 s |
| Integrated | 27.5–29.1 s | 31.8–32.0 s |
| Integrated at 100 dpi | 23.4–24.0 s | 29.1–30.0 s |

- Both sides draw 900 × 675 frames (150 dpi), so the dpi is not the cause.
- Drawing the 305 frames in full costs 21–23 s on either side. Today's layered frames draw the background once.
- Round 2 graphics item 5 kept the layered frames for this measured reason. BORROWED.md §6.3 lists them as not built.
- The integrated GIF is smaller: 735 against 1,101 kB.

**Verdict.** Not a pick failure. Building the 237 kept lines should bring the player back to today's time; this is an estimate, untested.

### 6. Drawing a sampled MPC loop re-solves the MPC at every frame (a pick that fails)

**Measured.** racecar_lqr_to_mpc takes 81 s today against 341 s on the prototype (4.2x, 3 runs). C2 and C3 traced the cause: the held command is not in the loop's state, so the drawing re-solves the MPC at each frame. C3's py-spy found 73 % of a window there, and counted 4,973 solves against 600.

**Not repeated here.** C3's single-run racecar_dynamic_mpc slowdown (21 against 65 s) does not reproduce: 13.2 against 12.0 s, 3 alternated runs, the prototype faster.

**Alternatives (C2's).**
- (a) Record the clocked outputs in the trajectory, and let the drawing read them.
- (b) Keep the hold in the state, as today.

### 7. The live step ignores the frame budget (a pick that fails)

**Measured** (probe_live_frame.py, the physics alone, a median of 20 frames; the frame budget is 33 ms):

| Game | Side | Backend | Steps per frame | Physics per frame | Share of the budget |
| --- | --- | --- | ---: | ---: | ---: |
| UR5 | today | JAX | 10 | 5.6 ms | 0.17 |
| UR5 | integrated | JAX | 334 | 60 ms | **1.8** |
| UR5 | today | NumPy | 1 | 7.4 ms | 0.22 |
| UR5 | integrated | NumPy | 334 | 3,072 ms | **92** |
| Off-road | today | JAX | 10 | 1.6 ms | 0.05 |
| Off-road | integrated | JAX | 74 | 4.2 ms | 0.13 |
| Off-road | today | NumPy | 2 | 6.2 ms | 0.19 |
| Off-road | integrated | NumPy | 74 | 317 ms | **9.5** |
| Cart-pole | both | both | 1–2 | ≤ 0.6 ms | < 0.02 |

**What it means.**
- The prototype's step is `Δt = 0.1 τ_min` whatever the budget (`automatic_step_of`).
- On JAX, the UR5 game runs at about half real time.
- With JAX absent, the UR5 game runs about 90 times slower than real time, and the off-road game about 10 times slower.
- Today calibrates the inner step to the budget. It accepts a coarse step (one step a frame for the UR5 on NumPy); whether that coarse step stays accurate was not measured here.
- This touches the constitution's invariant "everything that runs on JAX also runs with JAX blocked": the games run, but they cannot be played.

**Alternative.** Keep the accuracy step as the default, and cap it by today's budget calibration, warning when the accurate step does not fit.

### Not a defect: the swing-up's iterations

**Measured** (profiles/trajopt_jax.*): the solve is SLSQP's own QP routine on both sides, 11–12 ms a call. Today makes 204 calls and the prototype 362, for 100 against 179 iterations. Per iteration this is 37 ms against 34 ms.

**Composition of the swing-up's wall time.** About 2.3 s of the 19.6 s difference is the iterations (defect 1 fixed: today stops infeasible); the rest is cause 2.

### Small residues

| Line | Measured | Cause |
| --- | --- | --- |
| `f`, NumPy | 1.32x slower | the profile shows the generic per-node `evaluate` and `leaf_input` dispatch, against today's prepared buffers |
| `compute_trajectory`, NumPy | 1.75x slower; 2.09x with JAX absent | the same dispatch (inference) |
| MPC loop, warm | 1.13x slower, 8 runs | by elimination the NumPy plant stepping, because the solves cost the same; not profiled |
| Judge, cold | +0.66 s | the trace check and its run, both compiled |

Round 2 put today's NumPy speed as the prototype's budget, so these lines are still to recover.

## 6. Import time and wheel size

**Import time** (9 fresh processes a side, alternated, measured; `import_time.json`). `import minilink` alone is lazy and loads no submodule, so two statements were timed:

| Statement | Today [s] | Integrated, through the activation [s] |
| --- | ---: | ---: |
| Every public name, JAX present | 0.787 (0.674–0.887) | 0.755 (0.730–0.836) |
| Every public name, JAX absent | 0.812 | 0.779 |
| A script's first line, `from minilink import CartPole, PlanningProblem, QuadraticCost, lqr` | 0.675 | 0.758 |

- Neither side loads JAX on import.
- The activation imports today's borrowed modules as well, so it bounds a prototype package from above.
- From `-X importtime`, the modules the prototype replaces take 0.016–0.020 s of their own, and the integrated modules 0.007 s. A package built from the prototype comes to about 0.80 s against 0.81 s (estimate). Import time does not move.

**Wheel** (`wheel_size.sh`; hatchling 1.33, `pyproject.toml` as it is):

| Tree | Wheel | `.py` files | Compressed `.py` | Unpacked `.py` | How known |
| --- | ---: | ---: | ---: | ---: | --- |
| Today | 1,083,684 B | 280 | 855 kB | 2.92 MB | measured |
| C1 and C2's replaced modules removed, the integrated spine, planners, optimization and control added | 908,910 B | 240 | — | — | estimate: built, does not import |
| Also `graphical/` down to the skins, meshes, primitives and colour maps, the integrated graphics added | 826,849 B | 215 | — | — | estimate: built, does not import |

In today's wheel, the 7 STL meshes are 164 kB compressed.

## 7. What could not be verified

- **Speed beyond the hard requirements.** jaxnet, workbench and the tutorials were not timed. C3's single runs, such as femnet_tow at 30.7 s against 13.2 s, remain unrepeated.
- **The fixes for causes 1 to 4.** Only cause 1's fix was probed. The others are estimates from the profiles; no fixed prototype was run.
- **The MPC loop's 1.13x.** Not profiled; the cause given is by elimination.
- **Drawing speed in live sessions.** Pygame and Meshcat frame times are C3's (two runs a side), not repeated here.
- **The MPC's first solve.** Its wall time depends on the thread count: unpinned on four cores, today's first SLSQP solve took 33 s and gave J 89.47; pinned to two cores, 2.7 s and J 82.6. This is the sensitivity to rounding C2 found. The MPC benches are therefore two-core numbers.
- **Measurement noise.** The probe_player second repetition, and the five repeats of the JAX-present borderline lines, ran beside profiles on the other core pair. Those ranges are wider.
- **The sweep harness.** `walls.sh` had a global `case` variable, so in repetitions 1 and 3 the integrated MPPI callers ran the unadapted script. The bug was fixed and both cases rerun three times (`walls_adapted.tsv`). `walls_raw.tsv` keeps the sweep as it ran.

No math was written in this stage, so the textbook check against `dp.py` does not apply.

## 8. For the consolidated proposal

1. **Speed is not a reason to reject the integrated design.** Taken together it is about even with today: 1.27x slower with JAX, 0.64x without (measured). Every slowdown above 1.3x traces to one of the seven causes above, and five of them are defects that take a few lines each (estimate).
2. **Two picks fail a speed test**, and each has an alternative:
   - **The held MPC command out of the state** (C1). Alternative: record the clocked outputs, or keep the hold in the state.
   - **The live step at `0.1 τ_min` whatever the budget** (C1). Alternative: today's budget calibration as a cap, with a warning.
3. **The layered matplotlib frames** must be built, as round 2 kept them. Without them the notebook player is 3.2x slower and the GIF 1.8x (measured).
4. **Risk register entries.** Each slowdown cause gets a test that would catch it:
   - a boundary micro-benchmark (`f` per call on JAX);
   - a trace count in `lqr_trajectory`;
   - a compile count in `problem.compare`;
   - a `jax.eval_shape` of every controller the planners return;
   - a frame-budget check in the live session.

