<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Stage C2: the planners, trajectory optimization and control on the integrated spine

**What this stage did.** Stage C1 joined the round-2 core, simulator and judge into one prototype, `cleanroom/integrated/`. On that spine I swapped in, at the same time:
- trajectory optimization and the optimizer;
- the other planners: value iteration, the LQR planner, RRT and MPPI;
- the control laws that round 2 reshaped.

Then I ran every example and every course notebook unchanged, seeded, against today's `dev-alex`.

**What it found:**
- Everything that runs today also runs on the prototype: 31 of 31 cases.
- Of the 480 numbers compared, 449 are identical or within 1e-6. Every number that moved has a traced cause, each with a script and its output.
- No round-2 pick failed a hard requirement.
- Three picks have a measured cost:
  - MPPI's rename breaks both of its callers, by design;
  - merging `TimeVaryingFeedback` into the one `TrajectoryFeedback` drops a reference port;
  - the spine keeps the held command out of the loop's state, so drawing an MPC loop re-solves the MPC at every frame. One GRO501 notebook takes 181 s against 70 s because of it.

Marks used below: **M** measured (I ran it, and I say how), **R** recounted with check-1's counter (`cleanroom/check-1/count.py`), **E** estimate.

## 1. In plain words

- **The pieces fit.** The round-1 planner, trajectory-optimization and control prototypes now run on the one compile, inside the integrated simulator and judge, with no use of today's compile (the harness's trap recorded none, M). These are the examples that exercise them:
  - the four racecar and pendulum MPC examples (trajectory optimization and MPPI inside the borrowed MPC block);
  - the comparison of four planners;
  - the PID tuning through `jax.grad`;
  - all GRO860 dynamic-programming notebooks;
  - GRO860 `cartpole_lqr`;
  - GRO501 `racecar_toward_mpc`.
- **Numbers that should not move did not.** Some numbers came out identical by construction:
  - The PID tuning's gradient and optimum are identical: J* = 0.147099, the same gains.
  - The LQG Monte Carlo, the GRO501 control notebooks and the PPO notebooks are identical.
  - The value-iteration notebooks print identical J* values.

  Where a number moved, I checked that it moved for the stated reason:
  - The racecar MPC's program matches today's to 7.1e-15 at its guess. Its laps differ only because SLSQP with a loose tolerance amplifies a 1e-14 change; today's own code does the same.
  - The MPC tuning differs only by where Adam puts its ε. With today's form patched in, the integrated J and ∇J equal today's bit for bit.
- **Stage C2 shortened the integrated code but also fixed spine defects.** The C2 files are 1,674 code lines, standing for about 6,600 of today's (R, with ≈380 E). Along the way I found and fixed four defects in the C1 spine:
  - the MPC solved three times a tick;
  - a block's input or a recorded signal evaluated the whole diagram;
  - nested boxes could not be read by path;
  - the judge's tuning program had lost its constraint rows.

  I also found one defect in the planners the earlier attempt had written: value iteration's JAX engine ran in float32.

## 2. What was built

**The integrated modules.** Each is swapped in by name (`activate.NAMES`): every loaded minilink module's binding of today's class now points at the integrated one.

| Integrated module | Replaces | Round-2 amendments in it | Code lines (R) | Today's (R) |
| --- | --- | --- | ---: | ---: |
| `planning/value_iteration.py` | `DynamicProgrammingPlanner`, `StateSpaceGrid` | one backup read three ways: table, per-node loop, matrix-free JAX (planners 1); the finite-horizon law (planners 2); defect 6's edge fixes | 452 | 1,480 |
| `planning/lqr_planner.py` | `LQRPlanner` | its knobs dropped (planners 7) | 64 | 217 |
| `planning/rrt.py` | `RRTPlanner`, `KinodynamicExtender` | RK4 edges; the record reports ∫g dt beside the duration (defect 9 (b)) | 176 | 477 |
| `planning/path_integral.py` | `MPPIPlanner` | `alpha=` with today's numbers, `control_cost=` refused (defect 8 (a)); a face the MPC block reads | 228 | 396 |
| `planning/mpc_viz.py` | `mpc.viz` | the overlays on the one compile | 90 | 281 |
| `planning/trajopt.py` | `TrajectoryOptimizationPlanner` (planner, compiled face, three transcriptions) | each transcription once on `xp` (trajopt 3); multiple shooting at the middle point (trajopt 2); the compiled face as its own object (trajopt 1); `params` / `solve(params=)` / `guess=` with no rebuild (trajopt 7); SLSQP capped at 500 iterations by default (defect 1) | 349 | 1,835 |
| `optimization/program.py` | `Optimizer`, `MathematicalProgram`, `OptimizationResult` | `slsqp`, `l-bfgs`, `ipopt`, `gd`, `adam`, `auto`, `n_iterations`, `callback=`; no `trust-constr`, no `use_hessian`, no evaluator layer (trajopt 8) | 131 | 1,544 |
| `control/laws.py` | `PI`, `PD`, `PID` | three classes, each with its own equations (control 11); no `y_filt0`; `e_int_min`/`e_int_max` dropped | 105 | ≈200 of 248 (E) |
| `control/feedback.py` | `TrajectoryFeedback`, `TimeVaryingFeedback`, `lqr_finite_horizon`, `lqr_trajectory` | one class with an optional gain past the end (control 4); the Riccati sweep along a path holds A and B at the interval's mean (defect 7) | 79 | ≈180 of 423 (E) |
| **Stage C2, all** | | | **1,674** | **≈6,600** |

The whole integrated package (C1 + C2) is 3,856 code lines (R, `lines.txt`).

**Changes to the spine (C1's code), each needed by a C2 case:**
- **One evaluation a tick.** `clocked_run` evaluated the tick's instant twice, and the overlay's `input_of` a third time.
  - The MPC solved 241 times in the racecar run, against today's 80. It now solves 81 times (M, `count_solves.out`).
  - The numbers are unchanged, byte-identical (M).
- **Only what is read.** Three evaluations now cover only the outputs upstream of what they need:
  - `input_of`, which reads a block's input;
  - a recorded signal;
  - each RK4 stage of the flow, which reads only the flowing leaves' inputs.

  Racecar MPC: 9.9 s against 12.3 s before the change (single runs, M). Numbers are byte-identical (M).
- **Nested boxes by path.** `Compiled.boxes` reads a nested diagram's input, state and outputs:
  - the MPC overlays need it (`input_of("controller")`);
  - so does a recorded `plant:u` when the plant is a diagram;
  - test check `nested_box_input`: `[3.0]` as wired; today's evaluator has no `input_of`.
- **`outputs["x"]` for old pages.** Four vehicle pages write labels on `outputs["x"]` after `expose_state=True`. That entry now reads the state's signal, which is not a port.
- **The judge's constraint rows.** C1's tuning program had dropped today's feasibility and reachability rows, so `"auto"` picked L-BFGS where today picks SLSQP. The rows are restored.

**Decisions taken during the run** (also in `JOURNAL.md`):
- **Default guess.** Trajectory optimization keeps today's default guess (`default_initial_trajectory`, borrowed). Round 1's straight line is not a round-2 pick, and keeping today's guess isolates the other changes.
- **Equality-row order.** The equality rows follow today's order (defects state by state, then x₀). The order is arbitrary, and matching it isolates the other changes.
- **Adam.** It keeps round 1's Algorithm-1 form, m̂ / (√v̂ + ε). Today's efficient form is the maintainer's alternative (§4).
- **The PID family.** It keeps today's derivative on the measurement (no kick on a reference step in the reference form) and its solver hint (the automatic step reads the fastest pole).
- **Analysis verbs stay today's.** Bode, margins, root locus and the rest already take their derivatives from the one compile (C1's patches). Unchanged scripts reach them through keywords and facades that round 1's prototype lacks (`minimal=`, `renderer=`, `margins=`, `PlotResult`). Round 2 also keeps `poles`, `minimal=` and the sensitivity functions there.
- **The MPC block stays today's** (`predictive.py`). Round 2 confirms its architecture, and it reads the integrated face unchanged.
- **The two MPPI callers run as adapted copies** (`adapted/`, `control_cost=1.0` becomes `alpha=1.0`). The originals fail by design: a silent flip under the same name is excluded.

## 3. The sweep

All 34 cases (15 examples, 19 course notebooks), one run a side, two jobs in parallel. Results are in `comparison.txt` and `comparison.tsv`, with the tolerance |gap| ≤ 1e-6·max|today| + 1e-9 (M).

| | Count |
| --- | ---: |
| Run on dev-alex | 31 |
| Run on the integrated prototype | 31 |
| Fail on both sides for the environment (no `stable_baselines3`, no `torch`, an exercise stub) | 3 |
| Numbers identical | 414 |
| Within tolerance | 35 |
| Differ | 29 |
| Shape changed | 2 |

**Identical, with the printed lines too:**
- `cartpole_lqg`, including the 200-run Monte Carlo;
- `pendulum_pid_autotuning`: the gradient, the tuned gains and J* = 0.147099 are the same. Two printed things change: the parameter dict has no `e_int_*` keys, and the result prints in a shorter form;
- `numpy_state_space`, `siso_transfer_function_analysis`, `cartpole_static_controller`;
- `drone_ppo`, the PPO drone flagship (printed numbers within 8e-16);
- `robot_arm_impedance`, `ode_simulation`, `sgd_line`;
- `pendulum_value_iteration`, `grid_world`, `pendulum_value_iteration_vs_lqr` and `pendulum_value_iteration_vs_lqr_vs_rl`.

### Every moved number, with its cause

**Defect 1, the swing-up's iteration cap (pick (a): 500).**
- Moves: `cartpole_swingup_trajopt` and GRO860 `cartpole_lqr`'s reference, and everything downstream of the plan.
- Evidence (M, `swingup_record.out`):
  - today: 100 iterations, infeasible (largest defect 0.0016), J = 12.198;
  - integrated: 179 iterations, feasible (|h| 3.4e-8), J = 9.9735.
- This reproduces round 2's 179 iterations.

**Defect 2, the open-loop plan scored on its own step.**
- Moves: `pendulum_compare_planner`, TrajOpt's simulated J from 41.22 to 42.18. Round 1 predicted 42.20.

**Defect 6, value iteration at the edge of the feasible set.**
- Moves: `double_integrator_minimum_time`'s residual, `policy_evaluation`'s J* at edge cells (0.0495 relative), `pendulum_cost_to_go_approximation`'s J (0.0043).
- Evidence (M): the minimum-time Bellman residual on the feasible set falls from 0.4728 to 0.0006. The printed J*(x₀) and arrival times are identical.

**Defect 7, the Riccati hold.**
- `riccati_hold.py` compares the two hold rules on today's code alone, on one plan, against the same sweep resampled 100 times finer. Largest gap to the converged gains over the plan's knots (M):

  | Resampling | Left sample | Interval mean |
  | --- | ---: | ---: |
  | ×1 | 0.637 | 0.0113 |
  | ×4 | 0.162 | 7.1e-4 |
  | ×20 | 0.033 | 2.7e-5 |

- The mean rule converges at second order. K(0) moves from (−1.03, 1.08) to (−1.22, 1.14); the converged value is (−1.215, 1.140).
- `test_c2.py` gives the same numbers on both sides for one shared plan.

**Defect 8, MPPI's `alpha`.**
- Moves: `racecar_kinematic_mppi` and GRO501 `racecar_toward_mpc`'s MPPI lap.
- Cause: the prototype draws its noise in another order. The integrated lap is round 1's prototype lap exactly (M):
  - arc length 23.174, against round 1's 23.1736;
  - end state (−2.033, 1.971, 9.994).
- Today's arc length is 23.143. Round 1 showed both lie inside today's own seed-to-seed spread.

**Defect 9, RRT's path cost.**
- Evidence (M, `test_c2`): today's `path_cost` is 3.6, the path's duration. The integrated record reports ∫g dt = 114.9 and the duration, 3.3.
- In `pendulum_compare_planner`, the integrated RRT reaches the goal at seed 0 (planned cost 47.94), where today's misses (51.82). It is a different tree: RK4 edges, a plain nearest search.

**SLSQP's own sensitivity, not the transcription.**
- Moves: `racecar_dynamic_mpc` (laps 28.6 m today, 27.8 m integrated, M) and `racecar_toward_mpc`'s SLSQP lap command (0.0344).
- Evidence (M, `first_solve.out`): the integrated program's J, ∇J, h and ∂h/∂z at the guess equal today's to 7.1e-15.
- Today's own first solve moves from J = 89.47 to 82.57 when its guess is perturbed by 1e-14 (M, `sensitivity.out`). The example asks for `ftol = 0.3`.

**Adam's ε placement.**
- Moves: `pendulum_mpc_autotuning`. Tuned J goes from 0.7604 to 0.7434, and the tuned Q and R differ.
- Today's Adam steps η√(1−β₂ᵏ)/(1−β₁ᵏ)·m / (√v + ε). The prototype steps η·m̂ / (√v̂ + ε), Kingma and Ba's Algorithm 1.
- With today's form patched into the integrated optimizer, J and ∇J of the tuning program at its start equal today's bit for bit: J = 1.8122749758177663 (M, `adam_eps.out` against `adam_and_tuning.out`).
- So the whole loop is identical: the integrated MPC, the face, single shooting and the judge.

**The one `TrajectoryFeedback`.**
- Moves: GRO860 `cartpole_lqr`'s `loop_fin.traj.u` and `traj_fin.u`.
- They change shape from 4 rows to 0, because `TimeVaryingFeedback`'s reference port `r` is gone.
- The law is the same: `traj_fin.x` matches to 2e-14, and `test_c2.finite_horizon_tail` gives identical commands inside and past the horizon, both with `after="hold"` and with `"stationary"`.

**The live games:** C1's physics-step pick, unchanged.

## 4. Findings against the picks, and for the next stages

1. **Drawing a sampled loop re-runs its controllers (against C1's pick).**
   - Today keeps each held command in the loop's state. The integrated spine holds it only inside a tick.
   - So reading the loop at an arbitrary (x, t), which the animator does at every frame, re-solves the MPC.
   - GRO501 `racecar_toward_mpc`: 181 s against today's 70 s (single runs). Its animations make 4,973 MPC solves against 600 (M, profile).
   - The runs themselves are not slower per solve: 16.5 ms against 25 ms (M).
   - Alternatives:
     - (a) record each clocked output in the trajectory and let the drawing read the run, a graphics-side change for C3;
     - (b) keep the hold in the state, as today.

   I recommend (a): it keeps the spine's smaller state, and the graphics prototype rewrites this path anyway.
2. **Adam's form (yours).**
   - Algorithm 1, the textbook form, is what round 1 wrote.
   - Today's efficient form reproduces every number of today's tuning.
   - The difference is 1e-6 in one plan (M, `adam_face.out`), amplified to 2 % in the tuned J by the outer search.
3. **The `r` port of the finite-horizon law.**
   - The one-class merge drops `TimeVaryingFeedback`'s reference port.
   - No hard-set script wires it, but a loop built with it has 4 fewer free inputs.
   - If the port is wanted, the merged class needs an optional reference input (≈6 lines, E).
4. **The integral limits.** `e_int_min` and `e_int_max` are dropped, as round 2 recommended. The tuning example's printed parameter dict changes; its numbers do not (M).
5. **A stale comment in `examples/pendulum_mpc_autotuning.py`.** It says the tuning is "solved by the class default (L-BFGS)". On today's `dev-alex`, `"auto"` picks SLSQP: the problem declares `U`, so the program has a feasibility row. Today's printed result carries SLSQP's message.
6. **A defect in today's library.** Single shooting on NumPy stops at its guess on the pendulum:
   - "Inequality constraints incompatible", 1 iteration, J = 3.046, where JAX finds 2.949 (M, `shooting_numpy_today.out`);
   - a `nan` warning from SciPy's finite differences suggests infinite margin rows. That cause is not verified;
   - the integrated transcription solves it: J = 2.94891 on NumPy and JAX alike.
7. **The four vehicle pages** write `outputs["x"].labels` after `expose_state=True`. This is the copy of the state's labels that stage A2 counted. The spine tolerates it, but the catalog clean-up should delete those 8 lines.
8. **The racecar MPC is chaotic in its solver.** Comparisons of `racecar_dynamic_mpc` across libraries should use lap metrics, not trajectories.

## 5. The amendment tests (`test_c2.py`, both sides, `test_c2_compare.txt`; M)

| Check | Today | Integrated |
| --- | --- | --- |
| Finite-horizon value iteration (double integrator, T = 1 s, 51 stages): J₀ at three states, J at 0.9 s, the stage laws | 0.463904 / 0.455025 / 0.260456; 0.275; −1.6, −1.0, −0.4 | the same, all stage tables within 4.5e-13 |
| Engines, 20 sweeps on a 41×41 pendulum: loop, JAX against table | loop 0, JAX 4.4e-9; loop 25.4 s | loop 3.5e-10, JAX 1.3e-7 (after the float64 fix; 2.31 before); loop 8.1 s |
| Trajopt, 3 transcriptions × NumPy/JAX | collocation J 2.944993; multiple and single shooting on JAX 2.948914; single shooting on NumPy fails (3.046) | collocation 2.944993; multiple and single shooting 2.948914 on both backends; \|J_ms − J_ss\| = 4.2e-7 |
| Face at a new start, no rebuild | J 0.795812; same 9 names | identical |
| Finite-horizon tail, hold and stationary | the law past T | identical commands |
| PI, PD, PID, error and reference form, closed loop | end states | equal to ≈1e-15; the parameter keys lose `e_int_*` |
| MPPI | `control_cost=1.0` accepted | refused with a message; `alpha=1.0` runs |

## 6. The textbook check

I read the new equation paths next to `planning/dynamic_programming/dp.py`:
- the PID family's `f` and `ctl`;
- the collocation, shooting and RK4 rows and the objective;
- the schedule law and the Riccati sweep;
- value iteration's backup.

The PID laws now follow RULES 5.3's three beats, one parameter per line. The change was re-checked byte-identical on two cases.

Two nits remain in `trajopt.py`: `self.plant.f` and `self.problem.Xf` are read inside the program's lambdas.

## 7. What I could not verify

- **Other users:** the tutorials, jaxnet's demos and tests, and the workbench prototypes. Stage C3's sweep covers them.
- **JAX blocked:** runs with JAX blocked.
- **Graphics:** only that the calls ran headless.
- **Speed:** every wall time above is a single run at two jobs in parallel. Some are slower:
  - swing-up 29.9 s against 12.2 s (179 against 100 iterations);
  - PPO drone 85 s against 50 s;
  - `compare_planner` 54 s against 35 s.

  Others are faster:
  - value-iteration notebooks at about half;
  - the UR5 game 8.5 s against 39 s.

  Stage D should alternate and take medians.
- **Not built in C2** (BORROWED.md §5 and §7):
  - RRT* and the live drawing;
  - the step-problem merge;
  - one Gaussian;
  - the RL cut, which is a deletion;
  - the planner base without its rebuild machinery;
  - `criterion=`;
  - the trajectory-optimization live plot as a callback;
  - round 1's analysis prototype.
- **Estimates:** the ≈380 lines of today's control code replaced is an estimate, not a recount of the replaced functions.

## 8. Where everything is

All on `claude/cleanroom-run`:

**The prototype**
- `cleanroom/integrated/integrated/`: `planning/`, `optimization/`, `control/`, plus the spine edits in `core/compile.py`, `core/system.py`, `simulation/simulator.py`, `judge.py` and `activate.py`.
- `cleanroom/integrated/BORROWED.md`: what is still borrowed, rewritten for stage C2.

**Stage C2's folder, `cleanroom/round3/integrate-planners/`**
- Harness: `run_case.py`, `sweep.sh`, `compare_runs.py`, the case lists, `adapted/`.
- Results: `comparison.txt` and `comparison.tsv`, `lines.txt`.
- Scripts, each with its output:
  - `test_c2.py`, with `test_c2_today.json`, `test_c2_integrated.json` and `test_c2_compare.txt`;
  - `riccati_hold.py`;
  - `swingup_record.py`;
  - `first_solve.py`;
  - `sensitivity.py`;
  - `adam_face.py`;
  - `adam_eps.py`;
  - `mpc_tuning_program.py`;
  - `shooting_numpy_today.py`;
  - `count_solves.py`.
- `JOURNAL.md`.

**Runs**
- `runs/integrated/*.json` is committed; the trajectories (`*.npz`) are kept out of git.
- `sweep.sh` regenerates both sides.
