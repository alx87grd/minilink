<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

**What's on the branch, under `/home/user/cleanroom-wt/trajopt/cleanroom/trajopt/`:** `design.md` (pushed before I opened the area's code), `prototype/` (problem, judge, solution, trajopt, program), `run_requirements.py` with `results/*.json`, the line counter `count_lines.py`, the usage counter `usage.py` with `results/usage.txt`, and `JOURNAL.md`.

## 1. In plain words
- **The area's maths is right, and the prototype matches today's numbers wherever both run the same scheme.**
  - PID autotuning: the score and gradient are identical to the last digit (J = 1.3277286321380617); the tuned gains agree within 4·10⁻¹⁵.
  - Cart-pole swing-up, once converged: J = 9.973474 vs 9.973487.
  - Planner comparison: LQR, value iteration and the tracked plan score identically, both nominal (47.0769, 38.7622, 38.0207) and on today's 100 random starts.
  - Trajectory optimization on NumPy: the plan's cost is the same, 38.2962.
  - Racecar MPC: 27.3 m driven vs 28.6 m, mean speed 3.38 vs 3.54 m/s. This one compares two different loops, so it shows the planner's interface is enough, not identical numbers.
- **Size:** today's area is 7,665 code lines (12,836 physical); the prototype is 735 (1,076). With the missing pieces added (printouts, the four comparison plots, the step views other planners read, parameter laws, validation), the minimum version is about 1,840 code lines.
- **Most of today's size comes from layers built in order, not from features:**
  - Every transcription is written twice, once as a NumPy loop and once as a JAX `vmap`. That is about 570 lines; one body written on `xp` serves both.
  - There are two ways to solve a plan: `solve()` re-transcribes and recompiles on every call, and a separate `CompiledTrajectoryPlanner` (244 lines) serves the MPC.
  - "The problem on a clock" has three classes (`StepPlanningProblem`, `StepModel`, `RolloutEnvironment`, 884 lines). Only a tutorial builds `StepPlanningProblem` directly.
  - There is a program-evaluator layer of 430 lines in three classes between the program and the solvers.
  - The planner can rebuild itself from an edited parameter tree (`solve(params=)`); no hard requirement uses it.
- **Options nobody uses anywhere** (examples, courses, tutorials, teaching, workbench): `criterion=`, `X0=` as a keyword, `multiple_shooting`, `use_hessian`, `"trust-constr"`, `record_history` on trajectory optimization, the adaptive solver in the scorer, and `StepPlanningProblem(...)` built by hand.
- **Two problems with today's behaviour, independent of any cut:**
  - **The flagship swing-up never converges.** `examples/cartpole_swingup_trajopt.py`, and `cartpole_lqr` when it falls back to SLSQP, end with `success: False`. SLSQP stops at its default 100 iterations with a 1.6·10⁻³ defect. With `maxiter=500` it converges in 179 iterations.
  - **Open-loop plans are scored on a too-coarse step.** The scorer integrates a trajectory-optimization plan on the plan's own knot spacing (0.2 s in `pendulum_compare_planner`). That gives 41.22, while 0.05, 0.01 and 0.002 s all give 42.20.
- **I recommend the middle point, about 2,440 code lines.** It is the minimum version plus single shooting, parameter laws, `live_plot` and the optimizer as a step system.

## 2. Where the first design was wrong
I revised two choices after reading today's code; both are in the journal.
- **Cost integration.** `design.md` summed the stage costs on the samples. Today integrates the cost alongside the state with the plant's own solver (the core's `rollout_with_cost`), which is better. With that change the prototype became identical to today. The first design was up to 4 % off on continuous loops.
- **Default step.** I had defaulted to 0.01 s. The simulator's automatic step (0.1 τ_min) is the better default.
- **What still differs:**
  - **Open-loop entries:** today scores a trajectory-optimization plan on its knot spacing, and reads a held RRT plan at the middle of each period.
  - **The RRT entry:** today's midpoint read is the right choice. Reading the held plan inside the solver's stages hits the switching instant, which costs the prototype 3 % on RRT.
  - **Random draws:** today draws one named stream per consumer and the prototype draws once, so I compared the Monte Carlo rows on today's draws.

## 3. Proposed shape
- **Problem:** `PlanningProblem(sys, *, x0, cost, horizon, X, U, Xf, t0, discount_rate, failure_cost, disturbances, distributions)`. `problem.discretize(dt)` returns the step model.
- **One judge, unchanged at the surface:** `evaluate`, `compare`, and `compile` giving `J(p)` with `J.program(wrt)`.
- **The planner is its own pure interface:** `initial(p)`, `solve_z(p, z0)`, `command(z, t)`, `shift(z, t)`, `solution(z, p, status)`. `solve()` is just `solution(*solve_z(p, initial(p)))`.
- **Each transcription is written once on `xp`.**
- **The program has no evaluator layer:** its derivatives are built once when the optimizer binds it. The methods are `slsqp`, `l-bfgs`, `ipopt`, `gd`, `adam` and `auto`.

## 4. Spectrum (code lines: today → minimum / middle / light trim; ≈ marks estimates)
| Module | Today | Minimum | Middle | Light trim |
| --- | ---: | ---: | ---: | ---: |
| Problem | 846 | ≈200 (83 measured) | ≈320 | ≈700 |
| Step views | 884 | ≈300 | ≈450 | ≈650 |
| Judge | 1,649 | ≈580 (250 measured) | ≈650 | ≈1,200 |
| Solution and planner base | 785 | ≈280 | ≈330 | ≈700 |
| Trajectory optimization | 2,031 | ≈270 (200 measured) | ≈400 (237 measured, both transcriptions) | ≈1,300 |
| Program and optimizer | 1,544 | ≈210 (130 measured) | ≈290 | ≈1,000 |
| **Total** | **7,665** | **≈1,840** | **≈2,440** | **≈5,550** |

What each point breaks:
- **Minimum version:**
  - Tutorials 05–08 (`X0`, `criterion`, parameter laws, `cvar`, the program evaluator, `gd`/`adam`).
  - The single-shooting tutorials, teaching `mpc_autotuning`, and the showcase's `live_plot`.
  - Workbench's `pv.` calls and `solve(params=, guess=)`.
  - A one-word edit (`penalize_failure`) in two DP notebooks.
- **Middle:** tutorial 05's `X0`, `criterion` and `StepPlanningProblem` cells, tutorial 08's interface table (`pv.` becomes `planner.`), the same workbench calls, and the same one-word edit.
- **Light trim:** nothing a requirement runs.

## 5. Decisions for you, with my pick
1. **The planner's MPC interface: fold `compile()` and its separate object into the planner's own methods.** I'd fold it. It breaks tutorial 08's table and workbench's `pv.` calls, which become a rename.
2. **Which transcriptions to keep: collocation plus single shooting, and drop multiple shooting.** Single shooting is the textbook contrast to collocation and the only one a fixed-count gradient solve can run; multiple shooting has no user.
3. **Write each transcription once on `xp`.** This is internal with no public change, and the largest single saving (about 570 lines).
4. **Merge `penalize_failure` into `failure_cost`.** `failure_cost=None` means no charge. Both course users already pass both keywords together.
5. **Drop `criterion=` and `X0=`.** Nobody writes either; the evaluation still reports mean, spread, worst and CVaR.
6. **Drop `StepPlanningProblem`; `discretize` returns the step model.** Whether the RL environment merges into the step model is shared with the other planners' review.
7. **Drop the planner rebuild (`solve(params=)`, `planner.params`, `solution.params`).** Workbench's supervisor switches to `solve_z`.
8. **The step an open-loop plan is scored on.** I'd use the solution's own step capped by the automatic step, which fixes the 2.3 % low score above.
9. **Optimizer methods.** Drop `"trust-constr"` and `use_hessian`; replace `program_evaluator` with two functions on the program.
10. **Keep `as_step_system` and `live_plot`** (48 lines each). The first is the roadmap's "convergence as stability", the second the showcase's picture.
11. **Fix the unconverged flagship by raising the planner's SLSQP default to 500 iterations.** This costs 2.5 s here and makes the canonical problems succeed with the default optimizer, as ROADMAP §4.1 asks.

## 6. Not verified
- **Not run through the prototype:** `cartpole_lqg` (disturbances), the drone scripts, the DP notebooks, the two course notebooks as notebooks, and single shooting with Adam.
- **Ipopt:** `cyipopt` is not installed here, so that path is written but never run.
- **Today's MPC block on the prototype's interface:** I drove it with a hand-written receding loop instead. All 80 prototype solves stopped above the 10⁻⁶ feasibility tolerance at the script's `maxiter=60, ftol=0.3`; I didn't measure today's for the same run.
- **The ≈ figures** are estimates from measured pieces on both sides.
