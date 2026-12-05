<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Round 2, the other planners: why each piece exists

**Batch:** cleanroom/SYNTHESIS.md §5.4, "The other planners", all seven items:
1. the value-iteration engines;
2. the finite-horizon law;
3. `approximation.py`;
4. search;
5. reinforcement learning;
6. the MPC block;
7. the LQR planner's knobs.

Round-1 area: `cleanroom/planners/`.

**Files**, on `claude/cleanroom-run` under `cleanroom/round2/planners/`:
- `JOURNAL.md`;
- the test scripts `vi_engines.py`, `vi_cartpole.py`, `vi_min_time.py`, `finite_horizon.py`, `rrt_nearest.py`;
- their outputs in `results/`.

All runs were headless, with `PYTHONPATH` set to the worktree. The machine has 4 cores and 15 GB, and other agents may have been running. Each timing is one cold process per line, with the sides alternated where two lines are shown.

**Sources read:**
- minilink history: commits, deleted plan docs read from history, DESIGN, ROADMAP, TODO, KNOWN_ISSUES;
- teaching and workbench at `dev-alex` (their checkouts sit on a branch whose HEAD equals `origin/dev-alex`), and jaxnet;
- the GRO860 notes (`dp-notes`) and the robotics notes;
- the maintainer's website;
- pyro `dev-alex` (`planning/dynamicprogramming.py`, `discretizer.py`, `randomtree.py`, `control/lqr.py`, `control/reinforcementlearning.py`, the examples, `examples/projects/ugv/`) and `docs/plans/pyro-port-remaining.md`.

I wrote no library mathematics. The extension in `finite_horizon.py` is the prototype's own backup with every stage kept. I read it beside `planning/dynamic_programming/dp.py`: the equations are the same, `Q = where(ok, G + γ P J, INF)`, `J = min Q`, `π = argmin Q`.

## 1. Summary

**Seven proposals: 3 confirmed, 3 amended, 1 rejected.**
- **Confirmed:**
  - delete `approximation.py`;
  - keep the MPC block's architecture;
  - drop the LQR planner's knobs.
- **Amended:**
  - the engine ladder: keep three engines, each smaller;
  - search: the middle point, but the live drawing stays;
  - RL: PPO plus the options; the fates of tabular learning and SAC are tied to a pending demo and to the website's claim.
- **Rejected:** dropping the finite-horizon law per stage.

**Where round 1 missed a real reason, one line each:**
- **The finite-horizon law** answers rulings `PP-D2`, `PP-D5` and `PP-D14` (2026-11-06). It fixes a defect, "value iteration ignores a finite horizon" (the improvement scan's planning#1, the `S63` row), and it is the GRO860 notes' first algorithm (`dp_exact` returns `π_0 … π_{N−1}`). On the prototype the defect returns: J(x0) is 0.580 against 0.464 finite and 0.431 for LQR.
- **The loop engine** is GRO860 `grid_world`'s exercise 2 and ROADMAP's "deliberate ladder", and it is pyro's reference engine. DESIGN calls it "the double loop written for teaching". Check-2 had already flagged the first two.
- **The JAX engine's matrix-free sweep** is what makes the maintainer's own 4-D cart-pole demo fit. He wrote it on 2026-09-21 and kept it on 2026-11-18. JAX takes 9 s to build and 6.4 GB; the prototype's stored `P` extrapolates to about 35 min and about 14 GB.
- **The live search plot** is pyro's default behaviour (`dyna_plot = True`). The middle point breaks teaching's `rrt_star_live.py`, which the maintainer kept on 2026-12-02. Round 1 said that point breaks nothing.
- **SAC** is named on the maintainer's minilink page ("Reinforcement Learning (PPO / SAC)"), and a TODO row (`S50`) exists to change it.
- **Tabular learning** has an open TODO request, awaiting the maintainer: a tabular Q-learning demo beside value iteration, for GRO860's RL row. A ruling (`PP-D11`, 2026-11-06) shapes its `Q` as a `GridField`.

**Where round 1 was right, and the history makes it firmer:**
- **`approximation.py`:** its only user was deleted by the maintainer the day after it was built, and he replaced it the same day with a notebook that writes its own classes.
- **REINFORCE and actor-critic:** built for a ladder notebook the maintainer deleted the next day.
- **The k-d tree:** built for "modest speedups", which were never kept. It is 2.6 times slower on the kept script, and its benchmark was removed by the 2026-11-07 ruling.
- **Dubins:** only pyro's side project ever used it.
- **The LQR knobs:** all born at once on 2026-09-17, mirroring `lqr()`, and never passed since.

## 2. The table

| Proposal | Origin | Reason it was built | Users beyond the hard set | Classification | Test | Revised verdict | Revised lines (code lines) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1a. Drop the per-node loop engine | `7e52312a7` 2026-06-24 ("three interchangeable backends: loop, numpy, jax"; DESIGN: "`loop` (per-node Python, pyro's reference)"); `ac2bd5570` 2026-11-08 split `method=` from `backend=` | Pyro parity (pyro's `DynamicProgramming` loop beside `…WithLookUpTable`); the engine students compare with | GRO860 `grid_world` cell 21 ("Three engines share that workflow") and exercise 2 ("Switch the engine"); ROADMAP "deliberate ladder"; tests use it as the reference | real reason | `vi_engines.py`: 26.5 s a sweep against 14 ms for the table engine (1 900 times slower) on 101×101×21, the contrast the exercise asks students to observe | **rejected**: keep, written as the prototype's backup per node | +≈20 on the prototype (est.); today ≈75 |
| 1b. Drop the JAX engine | `7e52312a7` 2026-06-24 ("Full pyro DP parity + JAX speedup"); `dp_speed` regression gate `450875cd0` 2026-09-18 | Speed; large grids | teaching `cartpole_value_iteration.py` (4-D, by the maintainer, kept 2026-11-18), `double_integrator_minimum_time.py`; the `grid_world` and `pendulum_value_iteration` comments | mixed: the 2-D speed reason is gone; the 4-D memory and build reason is real | 2-D: solve 2.7–3.1 s (prototype) against 3.0 s (JAX). Min-time grid: 11.0 s against 6.4 s, builds 83 s against 113 s. 4-D: prototype 361 s and 2.75 GB at 424 k nodes (extrapolated about 35 min and about 14 GB at 2.5 M), JAX 9 s and 6.4 GB | **amended**: keep a JAX engine cut to the matrix-free arrival read and the `vmap` table build | ≈110 (est.) against today's ≈584 physical for `dp_jax.py` plus the JAX build |
| 2. Drop the finite-horizon law per stage | `S63` / scan planning#1 (2026-09-23): "Let a finite problem.tf pick the finite-horizon recursion"; plans-as-policies `PP-D2`, `PP-D5`, `PP-D14` (2026-11-06); built in `7176dd52e` 2026-11-07 | A defect (finite problems solved as infinite), a ruling, the textbook's first algorithm | showcase cell 22; `test_finite_horizon.py` (VI ≈ LQR on the finite double integrator); dp-notes `dp_exact`; pyro kept `J_list`/`pi_list` over `final_time` | real reason | `finite_horizon.py`: the prototype's `solve()` ignores T (0.580 against 0.464 and LQR 0.431); `solve_steps(N)` applies stage 0 at every t (−1.6 where the law per stage gives −0.4 at t = 0.95); a 24-line extension equals today's stages to 4.5e-13, π equal on 100 % of feasible nodes | **rejected** | +24 measured (+≈10 for the horizon dispatch and `J(x, t)`, est.) against today's ≈130 physical |
| 3. Delete `approximation.py` | `d4cf33a8c` 2026-09-15 (for `cost_to_go_function_approximation.ipynb`) | One course notebook | none: the notebook was deleted by the maintainer in `83f63696f` 2026-09-16 and replaced the same day by `pendulum_cost_to_go_approximation` (`092fa779d`), which writes its own classes; only tests and the root exports | accretion | none needed: no caller anywhere | **confirmed**; re-point TODO's approximate dynamic programming row (`C5`) to "`LinearApproximator` as a field" | −≈110 (199 physical) |
| 4. Search at the middle point | `rrt-search.md` 2026-06-23 (pyro "grew three drifting RRTs welded to the dynamics"); RRT\*, live plot, k-d tree `7e52312a7`, `a723e2bb0` 2026-06-24 | Pyro's RRT (live tree, `sys.steer`/`distance`); pyro's UGV project (Dubins + RRT\*, Jan 2026); "modest speedups" | `rrt_star_live.py` (`LiveSearchPlot`), `rrt_holonomic_obstacles.py` (RRT\*, steering, `plot_tree`), `rrt_pendulum_swingup.py` (`plot_tree`, `animate_search`); robotics notes `planif_geo.tex` (RRT, RRT\* sections) | mixed: live plot real; Dubins, k-d tree, `metric.py`, `edge.py` accretion | `rrt_nearest.py`: k-d tree 67.6 s against brute force 25.6 s, 3 000 iterations, and it grows a different tree (2 255 against 1 292 nodes) | **amended**: the middle point plus a small live-drawing callback | middle ≈ +25 code for the live callback (est.) |
| 5. RL: PPO only, `method=` kept | PPO and SAC `245eabb1f` 2026-09-10; tabular, REINFORCE, actor-critic `cdef123a8` 2026-09-15 ("the course's foundational algorithms", for `from_value_iteration_to_ppo.ipynb`); ladder notebooks deleted by the maintainer `83f63696f` 2026-09-16 | A ladder notebook; the on/off-policy pair | website: "PPO / SAC"; TODO `S50` (SAC actor step), the tabular Q-learning demo request, `PP-D11`; dp-notes chapters (ε-greedy, Q-learning, SARSA, Monte-Carlo, REINFORCE, actor-critic, PPO; no SAC, no UCB) | mixed | none run (no caller to reproduce); the usage counts and history decide | **amended**: PPO with `features=` and `log_std_init=`; REINFORCE, actor-critic and UCB deleted; tabular kept only on a yes to the pending demo; SAC put to the maintainer with the website line | hard ≈380 (est., unchanged); +≈250 tabular (est.) and +≈260 SAC (est.) if kept |
| 6. Keep the MPC block, cut non-traceable helpers | `7a46d8a8b` 2026-10-28 (MPC on the face, `PlanFollower`, `x_ref`); `PP-D7` (dual-rate loop) | The face contract; tuning; dual rate | teaching `mpc_autotuning.py`, `mpc_dual_rate.py`, `mppi_pendulum.py`; workbench supervisor (`x_ref`), friction (overlays, `plant_run`); no pyro MPC | real reason for the kept parts; accretion for the two public helpers with test-only callers | none needed: the verdict keeps the architecture the trajectory-optimization case ran byte-identical | **confirmed**; `mpc_plans_from_rollout` and `mpc_sampled_futures` become private | as round 1's middle (≈270) |
| 7. Drop `LQRPlanner`'s `n_samples`, `t`, `method`, `eps`, `x_bar`/`u_bar` | All in the first `LQRPlanner`, `ad1dd34a7` 2026-09-17, copying `lqr()`'s signature; `x_bar`, `u_bar`, `t` became its params numbers in `62be382d9` 2026-11-04 | A mirror of `control.lqr`, and filling the params contract | `test_planner_params.py` (`x_bar`), `test_lqr_planner.py` (`n_samples=201`); no script, notebook, workbench or jaxnet call | accretion | none needed: no caller; discounting (`PP-D16`) and `K∞` (`PP-D14`) stay, as round 1 says | **confirmed**; derive the schedule's samples from `dt` | as round 1 (≈105 middle) |

## 3. Per proposal

### 1. The value-iteration engines

**What it is.** `DynamicProgrammingPlanner` sweeps the Bellman backup three ways:
- `method="loop"`: a per-node Python double loop;
- the table engine on NumPy (the default);
- the table engine on JAX: a jitted `lax.while_loop` with `map_coordinates`, on tables built with `vmap`.

Round 1 picked one NumPy engine, the prototype's sparse-`P` backup.

**History.**
- `7e52312a7` (2026-06-24, the maintainer) added the three backends. Its DESIGN text reads: "`loop` (per-node Python, pyro's reference), `numpy` …, and `jax`". Its ROADMAP text reads: "Full pyro DP feature parity + JAX speedup".
- Pyro had exactly the first two: `DynamicProgramming.compute_backward_step` (the double loop) and `DynamicProgrammingWithLookUpTable` (the vectorized table). Every pyro example uses the table engine; the loop engine appears only commented out in pyro's GRO860 `dp_mass_min_time_policy_evaluation.py`. That is the same situation as minilink's `grid_world` comment today.
- On 2026-09-18, `b0d84ae63` moved JAX to `dp_jax.py` "so dp.py reads like the textbook", and `450875cd0` added the `dp_speed` regression gate.
- On 2026-11-08, `ac2bd5570` split `method=` (`"table"` or `"loop"`) from `backend=` (`"numpy"` or `"jax"`). That split broke the course notebook's comment `backend="loop"`, which `test_dynamic_programming.py` now asserts is refused ("Unknown backend 'loop'").
- ROADMAP §5 still says: "A deliberate ladder of implementations (the DP planner's three backends) is not duplication."

**What the course does with it.** `grid_world_dynamic_programming.ipynb` (GRO860, a hard requirement):
- Cell 21: "Three engines share that workflow: `backend="loop"` is the double loop you wrote; `"numpy"` … evaluates the same Q table in one vectorized pass; `"jax"` compiles it."
- Exercise 2: "Switch the engine. Uncomment `backend="loop"` on a *coarse* grid and watch it crawl through the same double loop as `exact_dp` … only the clock changes."

The notes' `exer/dp.tex` asks students to compare operation counts and the 4-D case.

**The measurements:**

| Case | Today, NumPy table | Today, JAX | Prototype (sparse `P`) | Today, loop |
| --- | --- | --- | --- | --- |
| Pendulum 101×101×21, 1 136 sweeps (`vi-engines.txt`) | build 11.3–13.1 s, solve 15.9–16.9 s | build 13.0–13.8 s, solve 3.0–3.1 s | build 6.7–8.8 s, solve 2.7–3.1 s | 26.5 s per sweep |
| Teaching's minimum-time grid, 201×201×101, 126 sweeps (`min-time.txt`) | — | build 113 s (a NumPy loop: `backend="jax"` keeps `precompute_backend="numpy"`), solve 6.4 s, 0.76 GB | build 83 s, solve 11.0 s, 1.45 GB | — |
| 4-D cart-pole 11×21×11×21 (`cartpole.txt`) | build 12.6 s, 0.94 s per sweep | build 2.5 s, 0.046 s per sweep | build 43 s, 0.010 s per sweep | — |
| 4-D cart-pole 21×31×21×31 | — | — | build 361 s, 2.75 GB, `P` 33.9 M non-zeros | — |
| Teaching's 4-D grid, 31×51×31×51 (2.5 M nodes) | — | build 9.2 s, 0.84 s per sweep, 6.4 GB | not run; extrapolated: build about 35 min, `P` 200 M non-zeros, peak about 14 GB | — |

On the pendulum and the minimum-time grid, J(x0) is the same to every printed digit on every engine.

**What the numbers decide:**
- *The loop engine.* Its reason is real but pedagogical: the 1 900× slowdown is the lesson of exercise 2, and it is the library's bridge from the student's `exact_dp` to the grid. It is also pyro's reference engine, and the reference the tests check the table engine against.
- *The JAX engine, on 2-D grids.* The speed reason is gone. The prototype's sparse `P` solves the pendulum as fast as JAX. On the minimum-time grid, JAX solves 1.7 times faster, but the prototype finishes sooner overall (94 s against 119 s) because the build dominates.
- *The JAX engine, on 4-D grids.* The reason is real and measured. The stored `P` grows as nodes × actions × 2⁴. The prototype's Python build costs about 160 µs per pair, against seconds for the `vmap` build. Teaching's 4-D grid would take about 35 min and about 14 GB on the prototype (so its commented 51⁴ grid cannot fit), against 9 s and 6.4 GB on today's matrix-free JAX engine. The `grid_world` notebook's own cell 32 teaches this memory wall.

**The simpler shape.**
- Write the backup once, `Q = where(ok, G + γ J_next, INF)`, with two readers of `J_next = J(x⁺)`:
  - the stored sparse `P @ J` (the prototype);
  - matrix-free `map_coordinates` on JAX, with tables built by `vmap` when the plant traces.
- The loop engine is the same backup with the node and action loops written out, about 20 code lines.
- Estimated: about 110 code lines for the JAX part, against today's 449 physical lines of `dp_jax.py` plus about 135 for the JAX table build.

**Revised verdict: amended.**
- Keep three engines, each smaller.
- Fix the notebook's keyword (`method="loop"`) between terms. It is a live course defect that KNOWN_ISSUES still does not list.
- Pyro changes this verdict: the loop engine carries pyro's reference engine.

### 2. The finite-horizon value-iteration law

**What it is.** On a problem with a finite horizon `T`:
- `solve()` runs exactly `N = T/dt` sweeps and keeps every stage;
- the controller is a `LookupPolicy` that holds stage `i` on `[t_i, t_{i+1})`;
- the cost-to-go is `J(x, t)`.

Round 1 called it a tutorial-only feature and dropped it, saying "`solve_steps(N)` carries the finite-horizon recursion".

**History:**
- The improvement scan (`f4e29dca6`, 2026-09-23) logged planning#1 as a *trap*: "When `problem.tf` is finite, `solve()` should run `round(tf / grid.dt)` backward sweeps … or at least warn once." TODO `S63` added: "Done when LQR and DP agree on the finite-horizon double integrator."
- The plans-as-policies session (rulings of 2026-11-06, from the deleted plan doc at `36a829fc6`) gave five rulings:
  - `PP-D2`: "Value iteration supports both horizons, chosen by the problem."
  - `PP-D5`: "`LookupPolicy` takes a schedule."
  - `PP-D13`: "The problem decides the mode … one rule, LQR's."
  - `PP-D14`: past the horizon, the stationary law (stage 0 for value iteration).
  - `PP-D17`: the GRO860 notebooks keep `solve_steps(N)`; their wording ("the time-varying law is `solve()` on `horizon = N dt`") is to be revisited when the course is next taught.
- The plan doc's §2 names the defect: three student-facing examples posed a finite horizon, and "value iteration ignores it and returns the converged stationary law".
- The feature landed in `7176dd52e` on 2026-11-07, with `test_finite_horizon.py`, including "value iteration and LQR agree on the finite double integrator".

**Course and predecessor:**
- The GRO860 notes' first algorithm, `dp_exact` (`dp.tex` l. 592), outputs "π* = {π*_0, …, π*_{N−1}}". The notes add: "Dans un problème à horizon fini, la décision optimale dépend … du nombre d'étapes restantes" (in a finite-horizon problem, the optimal decision depends on how many steps remain).
- `grid_world` teaches the same idea: the policy at (2,2) flips with the horizon.
- Pyro's `DynamicProgramming(final_time=…)` kept `J_list`/`pi_list` per step, but its `LookUpTableController` took one table. Minilink closes that gap.

**Test** (`finite_horizon.py`; double integrator, T = 1 s, dt = 0.02, 41×41×41):

| | J at x = [0.5, 0], t = 0 | J at t = 0.9 s | u at [1, 0.5], t = 0.95 s |
| --- | --- | --- | --- |
| Today, finite | 0.463904 | 0.275000 | −0.4 |
| LQR, finite | 0.431238 | 0.274917 | — |
| Prototype `solve()` | 0.580127 (167 sweeps to tol; horizon ignored) | — | — |
| Prototype `solve_steps(50)` | equals today's J_0 | — | −1.6 (stage 0 at every t) |
| Extension, 24 code lines | 0.463904 | 0.275000 | −0.4 |

- Today's stage tables and the extension's agree to 4.5e-13; π is equal on every feasible node of every stage.
- The prototype brings the S63 defect back.
- The extension shows the real reason can be met in about 24 code lines (`finite_sweep` plus a staged lookup), plus a horizon dispatch and `J(x, t)` through `GridField`'s existing `t` (about 10 lines, est.). Today's version is about 130 physical lines.

**Revised verdict: rejected.** Keep the law per stage, in the simpler shape. Pyro supports this verdict (its `final_time` history), but the decisive source is the ruling and the defect.

### 3. `approximation.py`

**History:**
- Built on 2026-09-15 (`d4cf33a8c`) for `cost_to_go_function_approximation.ipynb`: "quadratic and radial bases fitted to value iteration … fitted online".
- On 2026-09-16, the maintainer's `83f63696f` deleted that notebook ("Drop the algorithm-ladder demos/notebooks").
- The same day, `092fa779d` ("new notebooks") added `pendulum_cost_to_go_approximation.ipynb`. It defines its own `LinearFunctionApproximator` and `MultipleGaussianFunctionApproximator`: the student writes the features. It is the notebook the notes link (`exer/approx.tex`).
- Pyro has no approximation module.
- Users today: tests and the root list. TODO §1.13 already names `LinearApproximator`, `QuadraticFeatures` and `RadialBasisFeatures` as root-list candidates "with no example use".

**Classification:** accretion. The use was removed by the maintainer's own hand.

**Revised verdict: confirmed delete.** Re-point TODO's approximate dynamic programming row (`C5`, "on `dynamic_programming/approximation.py`") to `LinearApproximator` as a field (the field-object row `A1`). The design does not need the file.

### 4. Search (`planning/search/`)

**History:**
- `rrt-search.md` (2026-06-23, read at `e3c2dbb12`): "pyro grew three drifting RRTs, each welded to the dynamics object (`sys.isavalidstate`, `sys.steer`, `sys.distance`)". The steering functions and the metric are where pyro's `sys.steer` and `sys.distance` moved. Dubins was in scope for a car-parking demo; that demo was removed on 2026-09-16 (`506067d6f`), and the port doc marks parking "Drop".
- Pyro's own RRT (`randomtree.py`):
  - kinodynamic only;
  - draws its tree live by default (`dyna_plot = True`);
  - caps the nearest search with a `max_distance_compute` hack, beside the comment "TODO: … Implement efficient nearest search?".
- Pyro's `examples/projects/ugv/` (the maintainer, January 2026) holds a UGV planner with `DubinsPath` and an `RRTStar` class. That is the origin of minilink's Dubins and RRT\* (both 2026-06-24, `7e52312a7`).
- The k-d tree (`a723e2bb0`) was justified only as "Modest speedups on low-D obstacle scenes are expected". Its benchmark and demo were removed by the maintainer's 2026-11-07 ruling (`47eb3c3ab`: "the studies … go").

**Users:**
- `rrt_star_live.py` (drafted 2026-11-12, kept by the maintainer in the 2026-12-02 sort): `RRTStarPlanner`, `SteeringExtender(StraightLineSteering)`, and `LiveSearchPlot(every=15, pause=0.001, after_goal_only=True, ax=ax)`.
- `rrt_holonomic_obstacles.py`: RRT\*, steering, `plot_tree(path_style="waypoints")`.
- `rrt_pendulum_swingup.py`: `plot_tree`, `animate_search`.
- The robotics notes' `vehicle/planif_geo.tex` has stub sections "RRT" and "RRT\*", so geometric RRT\* has a planned home there.
- Dubins is used nowhere: not in minilink, teaching, workbench, jaxnet or either set of notes.

**Test** (`rrt_nearest.py`, the script's own problem, 3 000 iterations): brute force 25.6 s; k-d tree 67.6 s, which also grew a different tree (2 255 against 1 292 nodes). On the kept script the k-d tree is slower, not faster.

**Revised verdict: amended middle.**
- Keep RRT, RRT\*, the kinodynamic and straight-line extenders, `plot_tree` and `animate_search`.
- Keep a live search drawing. Round 1's middle drops the `LiveSearchPlot` class and breaks `rrt_star_live.py`, although round 1 said that point breaks nothing; live drawing is also pyro's default.
  - Simpler shape: one callback hook plus a callback factory of about 25 to 40 lines in `plotting.py`, in place of the 132-line class.
- Drop Dubins, the k-d tree, `metric.py` and `edge.py`, all confirmed as accretion.
- Dubins returns as one steering function if the UGV project moves to minilink.
- Pyro changes the live-plot verdict and explains Dubins and RRT\*.
- The RRT\* `path_cost` question stays with §5.1 decision 9 (check-2: rewiring on the problem's cost removes the "path shortens" lesson).

### 5. Reinforcement learning

**History:**
- The RL planner came in `245eabb1f` (2026-09-10) with "PPO (on-policy) and SAC (off-policy) as one-file update rules".
- `cdef123a8` (2026-09-15) added "the course's foundational algorithms": REINFORCE, actor-critic, and `TabularLearningPlanner` with Q-learning, SARSA, Monte-Carlo control, ε-greedy and UCB. They were built for `from_value_iteration_to_ppo.ipynb`, "the algorithm ladder of a reinforcement-learning course", whose cells ran all of them and SAC.
- The next day the maintainer's `83f63696f` deleted that notebook and `policy_gradient_to_ppo.ipynb` ("Drop the algorithm-ladder demos/notebooks"). Since then every call site anywhere passes `method="ppo"`.

**What pulls the other way:**
- The GRO860 notes teach ε-greedy, Q-learning, SARSA, Monte-Carlo (`explore.tex`, `rl.tex`), REINFORCE (`policy.tex`) and one-step actor-critic plus PPO (`actorcritic.tex`). They do not teach SAC (`rl_avance.tex` is a stub) or UCB. No notes chapter links a notebook that runs the library's tabular learning, REINFORCE or actor-critic.
- The maintainer's minilink page says "Reinforcement Learning (PPO / SAC)".
- TODO has three related rows:
  - the SAC actor step (`S50`), which presumes SAC exists;
  - a tabular Q-learning demo beside value iteration, converging toward the DP cost-to-go (GRO860's RL row), a student-facing request awaiting the maintainer's pass over the demos;
  - `PP-D11`: a `Q` table is a `GridField` over `(x, u)`.
- Pyro offered only a Stable-Baselines3 wrapper, so no native method carries over a pyro capability.
- Planner options: `features=` (6 files), `hidden=` (7) and `log_std_init=` (3) are used, as check-2 found. `actor=`, `activation=`, `training_zone=`, `reward=`, `solver=`, `substeps=` and `n_envs=` are passed by no RL call.

**Revised verdict: amended.**
- PPO with `features=`, `hidden=` and `log_std_init=`.
- `method=` keeps one value, pending the cross-area one-value rule.
- Delete REINFORCE and actor-critic (accretion: the maintainer removed their notebook) and UCB (in neither the notes nor any call).
- Tabular: keep Q-learning, SARSA, Monte-Carlo and ε-greedy (about 250 code lines, est.) only if the maintainer says yes to the pending demo; otherwise delete, and its `PP-D11` row builds the table as a field.
- SAC (about 430 physical lines): put to the maintainer beside his website line. Keep it if the page keeps "PPO / SAC"; otherwise delete it and edit the page and `S50`.

### 6. The MPC block

**History:**
- `7a46d8a8b` (2026-10-28) built the MPC on the planner's compiled face, with `PlanFollower` ("applies a received plan at a faster rate") and the `x_ref`/`u_ref` outputs.
- `PP-D7` (2026-11-06): "replanning at a slow rate is the dual-rate loop".
- The TODO row on the faces is done when "LQR and value iteration close in the dual-rate loop".
- Pyro had no MPC; the port doc reads "Minilink extra; no pyro MPC module".

**Users:**
- teaching: `mpc_autotuning.py` (traced and tuned), `mpc_dual_rate.py` (`PlanFollower`, `reference_pad`), `mppi_pendulum.py` (`plot_sampled_futures`), and seven scripts using `mpc_animation_overlays`;
- workbench: the supervisor (`x_ref`) and `racecar_mu_mpc.py` (overlays, `plant_run`);
- `mpc_plans_from_rollout` and `mpc_sampled_futures` are called only by `test_mpc.py` and `test_mppi.py`: they are internal steps of the overlays, exposed publicly.

**Revised verdict: confirmed.**
- Keep the architecture, traceability, `x_ref`/`u_ref`, `PlanFollower`, `inputs=`, `plot_sampled_futures` and the overlays (`traj=` included).
- Make the two test-only helpers private.
- The overlays' owner (graphics' decision 7) remains a cross-area decision.

### 7. The LQR planner's knobs

**History:**
- The first `LQRPlanner` (`ad1dd34a7`, 2026-09-17) already took `x_bar`, `u_bar`, `dt`, `n_steps` (later `n_samples`), `t`, `method` and `eps`: a copy of `control.lqr(sys, Q, R, x_bar, u_bar, t, method, eps)`.
- `62be382d9` (2026-11-04) made `x_bar`, `u_bar` and `t` its "method" numbers in `planner.params`. Only `test_planner_params.py` reads `x_bar`.
- Pyro's `synthesize_lqr_controller(ss, cf, xbar, ubar)` had the operating-point overrides on the array-level function. Minilink keeps that at `lqr(sys, …, x_bar=, u_bar=)` in control, so the planner's copy is the second way.
- `n_samples` is set only by `test_lqr_planner.py` (201).

**Classification:** accretion (an option nobody passes, a second way beside `lqr()`).

**Revised verdict: confirmed.**
- Discounting (`PP-D16`) and `K∞` past the horizon (`PP-D14`) stay.
- Simpler shape for the schedule: sample `K(t)` on the solution's `dt` (`round(T/dt) + 1` points) instead of a separate `n_samples`.
- `test_planner_params.py` takes another LQR number, or the LQR case loses its "method" check.

## 4. What I could not verify

- **The prototype on teaching's full 4-D grid** (31×51×31×51) was not run. Its build time (about 35 min) and peak memory (about 14 GB) are extrapolated linearly from two grids (53 k and 424 k nodes), to protect the shared machine's memory.
- **No line count is measured** except the 24-line finite-horizon extension. The trimmed JAX engine (about 110), the loop engine (about 20), the live-search callback (about 25 to 40), tabular (about 250) and SAC (about 260) are estimates.
- **Timings are one cold process per line**, alternated only on the pendulum grid (two runs a side), not medians of N. The machine may have had another agent running.
- **The k-d tree run grew a different tree** from brute force. I did not establish why (tie-breaking or the near-set radius), so its per-node cost (30 against 20 ms) is the fairer comparison.
- **Not run:** the RL algorithms and the SB3 notebooks; the tuned MPC on the prototype; the GRO860 notebooks themselves.
- **The website's "PPO / SAC" line** is read as framing; I cannot tell whether the maintainer means it as a commitment.
- **The robotics notes' RRT\* section** is a stub; whether it will cite minilink is unknown.

