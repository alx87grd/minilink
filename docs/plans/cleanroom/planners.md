<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# The other planners: clean-room report

**Area:** value iteration and LQR (`planning/dynamic_programming/`), search (`planning/search/`), MPPI (`trajectory_optimization/path_integral.py`), the MPC block (`trajectory_optimization/mpc/`) and `minilink/learning/`. `planning/environment.py` belongs to a neighbouring area, but MPPI and RL both step through it, so it is questioned here too.
**Files on `claude/cleanroom-run`, folder `cleanroom/planners/`:**
- `design.md`: written before any of the area's code was opened.
- `prototype/`: about 1 400 lines.
- `run_requirements.py`: eight seeded cases, each run on today's code and on the prototype.
- `results/`: the numbers.
- `count_lines.py`, `vi_time.py`: the line counter and the value-iteration timer.
- `JOURNAL.md`: what was done and the decisions taken along the way.

## 1. Summary

- **Most of today's code is not needed by the requirements.** The area has 10 666 lines today (6 079 code lines). A prototype of 1 386 lines (982 code lines) replaced the area's own classes on the path of each hard-requirement script it ran, and produced today's numbers on each:
  - value iteration and LQR to rounding;
  - RRT reaching the goal;
  - MPPI's lap inside today's own seed-to-seed spread;
  - the trajectory-optimization MPC lap equal to every digit.
- **One idea held up.** The MPC is a three-block step diagram (solve, memory, command). Today's code already has that shape, so the prototype only confirms it.
- **The extra code is mostly material no requirement reaches.** Neither the examples nor the course notebooks run any of it:
  - two of the three value-iteration engines (the per-node loop and JAX);
  - the approximation module, which is never executed;
  - RRT\*, Dubins, steering, the k-d tree and the live plot;
  - REINFORCE, actor-critic, SAC and all of tabular learning;
  - the option and rebuild layers on every planner.

  The rest is machinery for rebuilding a planner at another parameter tree (`build_kwargs`, `rebuilt_on`, `given_numbers`), progress bars (188 lines), three paths for drawing the same cost-to-go, and a 464-line rollout environment that MPPI uses only to step `x + f dt`.
- **The prototype is faster at value iteration.** It builds each successor's interpolation weights once, as a sparse matrix `P`, so a sweep is `J ← min_u [G_u + γ P_u J]`. That is the textbook form of a Markov decision problem. Measured on this machine (4 cores, one other agent running), two alternated cold runs a side, same 1 136 sweeps:
  - solve: 2.0–2.9 s against today's 12.3–13.3 s;
  - build: 4.4–4.7 s against 6.6–6.9 s.
- **Five findings touch the textbook mathematics.** Each is the maintainer's decision (section 6):
  1. Value iteration charges an inadmissible step the failure cost *plus* `γ J(x⁺)`, instead of the failure cost as a terminal event.
  2. Its cleanup uses an absolute tolerance of 1.0 below the failure cost (10 % of the double integrator's cap) and resets the cleaned nodes' policy to the nominal input.
  3. Policy evaluation is not capped: `J^π` reaches 21.3 over a cap of 20.
  4. RRT's `path_cost` is the path's duration, not the problem's cost.
  5. MPPI's `control_cost` is the α of Williams et al.: 1.0, as the example passes it, turns the information term *off*.

## 2. What the requirements need

The hard set touches the area in five places. I re-checked the inventories against the scripts and notebooks themselves.

| Method | Hard callers | What they actually use |
| --- | --- | --- |
| Value iteration | 2 examples, 7 GRO860 notebooks | The NumPy table engine only; every problem is infinite-horizon. `solve(verbose, record_history)`, `solve_steps(n)`, `evaluate_policy`, `clean_infeasible_set`, the plots and two animations, `StateSpaceGrid` (its tables, `interpolate`, `precompute=False`). `backend="jax"` and `backend="loop"` appear only in comments, and `backend="loop"` is a keyword today's API refuses (the engine is `method="loop"`). |
| LQR as a planner | compare example; `cartpole_lqr` (infinite and finite horizon), 3 more GRO860 notebooks | `LQRPlanner(problem).solve()`, `record.K/P`, `controller`, `cost_to_go`. |
| RRT | `pendulum_compare_planner.py` | `RRTPlanner(problem, extender=KinodynamicExtender(controls, horizon, n_steps), seed, max_iterations)`. The tutorials add `plot_tree` and `animate_search`. |
| MPC and MPPI | `racecar_dynamic_mpc.py`, `racecar_kinematic_mppi.py`, GRO501 `racecar_toward_mpc` | `ModelPredictiveController(planner, delay, warm_start)`, `(mpc % dt) @ plant`, `MPPIPlanner(problem, dt, n_rollouts, temperature, noise, control_cost)`, `mpc_animation_overlays(..., samples, traj=)`, `plant_run`. The tutorials add `inputs=`, a compiled loop traced on JAX (`problem.compile(mpc % dt, backend="jax")`), parameter tuning with `wrt="controller.solve.cost.Q"`, and `plot_sampled_futures`. |
| RL | `drone_learns_to_fly.py`; GRO860 `drone_ppo`, `pendulum_value_iteration_vs_lqr_vs_rl`, `gymnasium_interface` | `ReinforcementLearningPlanner(..., method="ppo")`. Every caller anywhere (course, teaching, tutorials, workbench) uses PPO. |

**Outside the hard set:**
- *Teaching scripts not on a course list:*
  - `rrt_star_live.py` and `rrt_holonomic_obstacles.py` use RRT\*, the steering extender and the live plot;
  - `mpc_dual_rate.py` uses `PlanFollower`;
  - `cartpole_value_iteration.py` uses the JAX value-iteration engine on a 4-D grid.
- *Workbench:* uses MPPI, the MPC block and its overlays (`dynamic_supervisor`).
- *No code cell anywhere* (examples, course, tutorials, teaching, workbench) calls: tabular learning, REINFORCE, actor-critic, SAC, `LinearApproximator` or the feature classes, Dubins, `lqr_matrices`, `ExplorationPolicy`, `gae`, `returns_to_go`.
- *The inventory's traces* confirm `dp_jax.py`, `approximation.py` and `rrt_star.py` run 0 lines across the examples and tutorials.

**The direction (ROADMAP §5.5, TODO §4) plans:**
- compiled faces for RL and RRT;
- MPPI's stochastic branch;
- the RL follow-ups: the SAC actor step, policy iteration on the grid, deep Q-learning, approximate DP;
- tabular RL's `Q` as a `GridField` and `LinearApproximator` as a field.

These are "do not design out, do not build". The roadmap also says "a deliberate ladder of implementations (the DP planner's three backends) is not duplication". That is the maintainer's stated position, so section 6 puts it to him as a decision rather than assuming it.

## 3. The proposed shape

One file per method. The method's loop is written out in the body of `solve`, in RULES 5.3's three beats, and the planner hands out one controller block. No registry, no backend switch, no shared engine.

```python
planner = <Method>Planner(problem, <structure and numbers>)
solution = planner.solve(<workflow>)
closed_loop = solution.controller @ plant      # controller >> plant for a plan
```

- **Value iteration (`value_iteration.py`, 524 lines).**
  - `StateSpaceGrid` is the discretized problem: nodes, actions, the successors `x + f dt`, the stage costs `g dt`, the transition matrix `P` and `interpolate`. It stays public because two course notebooks read its tables.
  - `DynamicProgrammingPlanner` holds the backup `Q = where(ok, G + γ P J, failure)`, `J = min Q`, `π = argmin Q`, plus `solve`, `solve_steps(n)` and `evaluate_policy`.
  - `LookupPolicy` is the greedy input read between nodes.
  - One engine.
- **LQR (`lqr_planner.py`, 102 lines).** An adapter over the control area's `lqr`, `lqr_finite_horizon` and `care`: linearize at the cost's `(x̄, ū)`, hand out the control block, cost-to-go `QuadraticField`. No Riccati algebra of its own.
- **RRT (`rrt.py`, 239 lines).**
  - LaValle's sample / nearest / extend / add / goal loop in the body of `solve`.
  - The tree is three parallel lists.
  - `KinodynamicExtender` integrates motion primitives.
  - The plan is a held `TrajectorySource`, plus `plot_tree`.
- **MPPI (`path_integral.py`, 292 lines).** One `vmap` of a `lax.scan` (RK4 on `f` and `g`), the path-integral update in four commented lines, and the compiled face `initial / solve / shift / command / samples`.
- **MPC (`mpc.py`, 229 lines, overlays included).**
  - A `StepDiagramSystem` of a static solve, a `UnitDelay` memory and a static command, plus an optional second delay.
  - It closed today's MPPI-face prototype and today's trajectory optimization alike.

**RL was not prototyped** (see "Decisions taken during the run"). The design is one PPO planner in pure JAX. The `method=` keyword stays with one value, so SAC lands later as one more file and key. I estimate it at about 600 lines, against today's 2 931 plus the 464-line environment.

## 4. The prototype against today: the numbers

Each case runs on today's code and on the prototype, seeded, in separate processes. Results are in `results/`.

| Case | Tolerance stated | Today | Prototype | Verdict |
| --- | --- | --- | --- | --- |
| `pendulum_value_iteration.py` | same scheme: J to 1e-9 relative, sweeps equal, π equal on feasible nodes | 163 sweeps, J(x0) 83.81933036313809 | 163 sweeps, J(x0) 83.81933036313808; J max difference 7e-16 relative; π equal on all 26 784 feasible nodes | pass |
| `pendulum_compare_planner.py`: LQR, VI | K, P, table to 1e-9; simulated J to 1e-3 | K [20.117, 9.511], VI 1 136 sweeps; simulated J: LQR 47.0769, VI 38.7622 | K and P identical; VI table to 1e-15; LQR 47.0787 (4e-5 off: the solution carries no `dt=0.01`); VI identical | pass |
| same script: RRT | reaches Xf; nominal J within 25 % | goal reached after 286 extensions; plan's nominal J 51.82 (misses Xf at T = 5 s: the path is 5.4 s long) | goal reached after 3 579 iterations; nominal J 49.77, reaches Xf | pass (4 %) |
| `double_integrator_minimum_time` (GRO860) | J\*(x0), sweeps, Bellman residual to 1e-9 | 2.127493859873624, 100 sweeps, residual 6.2068145e-4 | 2.127493859873625, 100 sweeps, residual equal to 1e-14 | pass; 288 edge nodes differ (6) |
| `double_integrator_policy_evaluation` (GRO860) | J^π and J\* on feasible nodes to 1e-9 | J^π(x0) 7.787091387132993 | identical on every feasible node | pass; edge nodes differ (6) |
| `pendulum_cost_to_go_approximation` (GRO860) | table, least-squares weights, Riccati P | w₀ 35.75100 | w₀ 35.75092 (2e-6), P exact; 14 edge nodes differ | pass at 1e-5, not 1e-9 (edge nodes) |
| `racecar_kinematic_mppi.py` | another random stream: within 10 % | arc 23.143 m, corridor 0.168 m, clearance 0.205 m | arc 23.174, corridor 0.174, clearance 0.156 | arc and corridor pass; clearance inside today's seed spread (below) |
| `racecar_dynamic_mpc.py` (today's trajectory optimization in the prototype MPC block) | same scheme: to 1e-6 | arc 28.63520780247162 | identical, end state equal to every digit | pass |

**MPPI's seed spread**, four seeds a side:

| | arc length | corridor margin | clearance |
| --- | --- | --- | --- |
| Today | 23.13–23.17 m | 0.106–0.183 m | 0.083–0.272 m |
| Prototype | 23.10–23.17 m | 0.132–0.174 m | 0.054–0.189 m |

Both laps are clean on every seed. A 10 % bar on a minimum taken over a sampled lap was the wrong bar: two seeds of today's own code differ by more than that.

**Not run:** `grid_world_dynamic_programming`, `pendulum_value_iteration` (notebook), `pendulum_value_iteration_vs_lqr`, `cartpole_lqr`, `racecar_toward_mpc`, `drone_learns_to_fly` and the three RL notebooks.

**Prototype fixes the runs forced:**
- **`LookupPolicy` clipped to the action box.** Rounding put `u` at 5 + 1.8e-15, and the judge marked the run infeasible.
- **The MPC overlays read one plan per tick.** They used to roll out 800 samples eagerly: 416 s, now 6 s.
- **MPPI's information term** had to adopt today's α convention (decision 5).

Textbook check: the prototype's backups were read beside `planning/dynamic_programming/dp.py`, the reference. They are the same equations, except at the edge of the feasible set (decisions 1–3).

## 5. What today's code has that the prototype lacks, and the spectrum per module

**How lines are counted:** "all lines / code lines", by `count_lines.py`. Code lines exclude blank lines, comment lines and docstrings. "Measured" means a counted file. "Est." means my estimate, from function sizes in today's code.

**How the shapes are scored:** 1 to 5 on four criteria, in this order:
- **S**: simplicity;
- **R**: readability;
- **M**: modularity;
- **V**: the verb interface.

### 5.1 Value iteration: `dp.py`, `discretizer.py`, `lookup_policy.py`, `plotting.py`, `progress.py`, `dp_jax.py`, `approximation.py`

Today: 3 340 / 1 950 lines. Prototype: 524 / 374, measured.

**What the prototype lacks, and what needs it:**

| Feature | Lines today | Needed by |
| --- | --- | --- |
| The per-node loop engine (`backward_step_loop`, `method=`) | about 75 | nothing; `grid_world` comments it out with a wrong keyword, and writes its own loop as the lesson |
| JAX engine (`dp_jax.py`), JAX table build | 449 + about 135 | teaching `cartpole_value_iteration.py` (4-D, not on a course list) |
| Finite horizon, a law per stage (`stage_schedule`, the stage memory check, staged `LookupPolicy`) | about 130 | a tutorial only (dp.py lines 215–223) |
| `interpolation=` (nearest, cubic, quintic) | about 25 | nothing (linear only) |
| `solver="rk4"` | about 5 | nothing |
| Callable `out_of_bound_cost(x_next, t)` | about 30 | nothing |
| `gamma` as the planner's own rate (`tool_rate_of`, `grid_on_rate`) | about 40 | the notebooks pass `gamma=1.0`; the prototype takes gamma as the backup's factor |
| A step problem's grid | about 15 | nothing in the hard set |
| Rebuild at a tree (`solve(params=)`, `build_kwargs`, `rebuilt_on`, `given`) | about 60 | the planner base's contract (neighbour); no caller of this area found |
| Progress bars with ETA (`progress.py`) | 188 | `verbose=True` (the prototype prints one line per sweep) |
| Three cost-to-go plot paths | about 170 | one call shape |
| `save` / `load` of a grid | about 20 | nothing |
| `approximation.py` | 199 | nothing (the notebook writes its own classes); TODO §4 plans `LinearApproximator` as a field |

**Spectrum:**

| Point | Lines | Lost | Breaks | S / R / M / V |
| --- | --- | --- | --- | --- |
| Hard cut (prototype) | 524, measured | all of the table above | teaching `cartpole_value_iteration.py` (JAX); the tutorial's finite-horizon cell | 5 / 5 / 5 / 5 |
| Middle | about 1 000, est. (hard + JAX engine trimmed to its sweep + finite-horizon stage law + `rk4`) | loop engine, spline interpolation, callable penalty, `approximation.py`, progress bars | nothing in the hard set, teaching or tutorials | 4 / 4 / 4 / 5 |
| Light trim | about 2 900, est. (every feature kept; progress folded into one sweep line; the three plot paths into one) | nothing | nothing | 2 / 3 / 3 / 4 |

**What it is for.** Value iteration is the heart of GRO860's "Programmation dynamique" and "Algorithmes de planification" chapters. They teach:
- the Bellman backup on a grid;
- the receding n-step law (`solve_steps`);
- policy evaluation;
- the cost of the grid.

None of them teaches an engine ladder. The double loop is written by the student in `grid_world`, so it lives in the notebook. The JAX engine serves a 4-D grid that no course solves. The finite-horizon stage law is the textbook's first form of DP, but `solve_steps(N)` already runs those N backward sweeps from `h`; only the time-varying lookup is extra.

### 5.2 LQR as a planner: `lqr.py`

Today: 409 / 217 lines. Prototype: 102 / 69.

**What the prototype lacks:**
- `x_bar` / `u_bar` overrides;
- `dt` (the solution's scoring step, which moves E[J] by 4e-5);
- `n_samples`, `t`, `method`, `eps`;
- discounted LQR on `A − (ρ/2) I`;
- the command-port block of `R` for plants with disturbance ports;
- `U_ignored` in the record;
- the stationary gain after a finite horizon;
- the public `lqr_matrices` (0 callers anywhere);
- a `__main__` demo.

**Spectrum:**

| Point | Lines | Lost | S / R / M / V |
| --- | --- | --- | --- |
| Hard cut | 102, measured | everything in the list above | 5 / 5 / 5 / 5 |
| Middle | about 160, est. | adds back discounting (the textbook transform, about 5 lines), the command-port block, `K∞` past the horizon | 5 / 5 / 5 / 5 |
| Light trim | about 330, est. | drops `lqr_matrices` and the demo, keeps the rest | 3 / 4 / 4 / 4 |

**What it is for.** LQR is DP solved in closed form, and the courses compare it with value iteration on one problem. The Riccati algebra is already the control area's. The planner's only job is the problem → matrices adapter.

### 5.3 Search: `planning/search/`

Today: 2 371 / 1 397 lines across 10 files. Prototype: 239 / 167.

**What the prototype lacks, and what needs it:**

| Feature | Lines today | Needed by |
| --- | --- | --- |
| RRT\* with rewiring (`rrt_star.py`, `Tree.near/rewire`) | 484 + about 30 | teaching `rrt_star_live.py`, `rrt_holonomic_obstacles.py` (not on a course list) |
| Steering extender (straight line) | 192 | the same two scripts |
| Dubins steering | 115 | nothing anywhere |
| Live search plot and callbacks | 132 + about 40 | `rrt_star_live.py` |
| `animate_search`, the richer `plot_tree` (`plotting.py`) | 400 | tutorials (`animate_search`, `plot_tree`) |
| k-d tree nearest, `nearest_method` | about 30 | nothing (default brute force) |
| `metric=` (`metric.py`), `edge.py`, `edge_resolution`, `max_sample_attempts`, `return_best_effort` | about 120 | nothing |
| RK4 edges (the prototype uses Euler) | about 10 | better open-loop replays; the prototype's replay drifts (simulated J 69.1 against its nominal 49.8) |

**Spectrum:**

| Point | Lines | Lost | Breaks | S / R / M / V |
| --- | --- | --- | --- | --- |
| Hard cut | 239 + about 30 for `animate_search`, est. | RRT\*, steering, Dubins, live plot, k-d tree, metric | the two teaching RRT scripts | 5 / 5 / 5 / 5 |
| Middle | about 750, est. | adds RRT\* and straight-line steering (the textbook contrast RRT vs RRT\*) and a callback hook; loses Dubins, k-d tree, metric module, edge class | nothing | 4 / 4 / 4 / 5 |
| Light trim | about 1 900, est. | drops Dubins (0 callers); folds `edge.py` and `metric.py` | nothing | 3 / 3 / 3 / 4 |

**What it is for.** RRT appears in the hard set only as one of four planners in the fair comparison: the roadmap's "one problem, one judge". The geometric-RRT chapter (RRT\*, steering) lives in teaching scripts outside the course lists. TODO §6 already lists "`planning/search/` cut to what the two RRT demos use", not yet ruled.

### 5.4 MPPI: `path_integral.py`

Today: 666 / 396 lines. Prototype: 292 / 214.

**What the prototype lacks:**
- a full covariance `Σ`, and a default noise taken from the box;
- the discount;
- the exit rule and failure cost, through `RolloutEnvironment`;
- sub-tick random keys;
- fan samples chosen by weight with `top_k`;
- `predict_start` (delay compensation);
- `pack(guess)`, and checked parameter trees;
- the record's `S_weighted` and `exit_rate`;
- a solve that traces end to end under `problem.compile(...)`: the prototype pulls `U` to the host.

**Spectrum:**

| Point | Lines | Lost | Breaks | S / R / M / V |
| --- | --- | --- | --- | --- |
| Hard cut | 292, measured | everything in the list above | tutorials that trace an MPPI loop | 5 / 5 / 4 / 5 |
| Middle | about 400, est. | adds back traceability, the exit rule and failure cost written in the rollout itself (no environment), full `Σ` | nothing found | 4 / 5 / 5 / 5 |
| Light trim | about 600, est. | keeps everything; drops only the `RolloutEnvironment` dependency | nothing | 3 / 3 / 3 / 4 |

**What it is for.**
- GRO501's "sampling planner in the same MPC block";
- workbench's driver;
- the planned stochastic branch, which is a design constraint: the rollout should take a noise draw.

The environment layer is a layer built in the wrong order here: MPPI reads `reward` and negates it back to a cost (`c = -reward`).

### 5.5 The MPC block and its overlays: `mpc/predictive.py`, `mpc/viz.py`

Today: 948 / 511 lines. Prototype: 229 / 158, the block and the overlays together.

**The same architecture.** Today's code is already the three-block step diagram the clean design arrived at. Section 4 shows the prototype reproducing the trajectory-optimization lap exactly.

**What the prototype lacks:**
- traceability (`xp.where`; params on the solve block, so `wrt="controller.solve.cost.Q"` tunes the MPC);
- `x_ref` / `u_ref` outputs for planners whose plan carries states;
- `PlanFollower` (dual rate);
- the verbose line with MPPI's numbers;
- `plot_sampled_futures`, `mpc_plans_from_rollout`, `mpc_sampled_futures`;
- the overlay options: `traj=`, which GRO501 passes and the prototype's signature does not take; `block=`; colours; `reference_pad`.

**Spectrum:**

| Point | Lines | Lost | Breaks | S / R / M / V |
| --- | --- | --- | --- | --- |
| Hard cut | 229 + `traj=`, measured | the list above, except `traj=` | the tutorials' traced or tuned MPC; `mpc_dual_rate.py`; `plot_sampled_futures` | 5 / 5 / 5 / 5 |
| Middle | about 420, est. | adds back traceability, `x_ref`/`u_ref`, `PlanFollower` (20 lines), `plot_sampled_futures` | nothing | 4 / 4 / 5 / 5 |
| Light trim | about 800, est. | keeps everything; the overlays move to graphics; drops the path-search helpers | nothing | 3 / 3 / 4 / 4 |

**What it is for.** The traced MPC is the research lane's "differentiable MPC tuning" (tutorials `core_07`, `advanced_03`, `advanced_05`). It is the one feature beyond the hard set I would keep.

### 5.6 Reinforcement learning: `minilink/learning/` (and `planning/environment.py`)

Today: 2 931 / 1 608 lines, plus 464 / 254 for the environment. Not prototyped; the comparison is from reading the code.

**What each piece is for:**

| Piece | Lines | Needed by |
| --- | --- | --- |
| PPO (`ppo.py`), `Algorithm` base, GAE rollout (`collect.py` minus `ReplayBuffer`), `GaussianHead`, `ExplorationPolicy`, `ValueFunction`, `CriticField`, the planner | about 1 500 | the hard set (every caller is PPO) |
| SAC, `SquashedGaussianHead`, `QFunction`, `ReplayBuffer` | about 430 | nothing; planned (TODO §4: the SAC actor step) |
| REINFORCE, actor-critic | 246 | nothing (the "Acteur-critique" chapter uses PPO) |
| Tabular: Q-learning, SARSA, Monte-Carlo control, ε-greedy, UCB, the planner | 601 | nothing; planned (tabular `Q` as a `GridField`) |
| Planner options: `actor=`, `features=`, `activation=`, `training_zone=`, `reward=`, `solver=`, `substeps=`, `log_std_init=` | about 150 in the planner | tutorials use `features=`, `log_std_init=`, `seed=` |
| `RolloutEnvironment` | 464 | MPPI's step and RL's episodes; `describe()` in a tutorial |

**Spectrum:**

| Point | Lines | Lost | Breaks | S / R / M / V |
| --- | --- | --- | --- | --- |
| Hard cut | about 600, est.: PPO, actor, critic, GAE, vmapped episodes stepped on the problem directly | SAC, REINFORCE, actor-critic, tabular, the environment layer | nothing found (`gymnasium_interface`'s native cells to be re-run) | 5 / 4 / 4 / 5 |
| Middle | about 1 000, est.: hard cut + REINFORCE (the textbook's first policy gradient) + the options the tutorials pass | as above, less REINFORCE | nothing | 4 / 4 / 4 / 5 |
| Light trim | about 2 900, est.: everything; the environment folded into the step model | nothing | nothing | 2 / 3 / 3 / 4 |

### 5.7 Area totals (environment excluded)

| | Today | Hard cut | Middle | Light trim |
| --- | --- | --- | --- | --- |
| Lines | 10 666, measured | about 2 000 (1 386 measured + RL est.) | about 3 700, est. | about 9 000, est. |

## 6. Decisions for the maintainer

Each decision is shown with its context, the evidence and my pick. They are meant to be taken one at a time.

**1. How value iteration charges a step that leaves the feasible set.**
- *Today:* `Q = INF + γ J(x⁺)` when `x⁺` lands on the grid but outside `X` (`dp.py`, `backward_step_table`).
- *Prototype:* `Q = INF`, failure as an absorbing terminal event, as in the textbook's stopping problem.
- *Measured effect:* only on the edge of the feasible set. Tables are identical on every node feasible on both sides; 288 of 40 401 nodes differ on the double integrator.
- **Pick: terminal.** It is the textbook, and it makes `J ≤ INF` hold by construction.

**2. The cleanup of infeasible nodes.**
- *Today:* nodes with `J > INF − 1.0` are pinned to INF, and their π is set to the nominal input. That is an absolute tolerance: 0.2 % of a cap of 500, but 10 % of a cap of 10.
- *Prototype:* a relative tolerance (0.2 %), keeping the argmin policy.
- **Pick: relative tolerance.** Keep the nominal-input pin only if the control-law plot needs it.

**3. Capping policy evaluation.**
- *Today:* `J^π` is not capped (it reaches 21.3 over a cap of 20), while `J*` is.
- **Pick: cap both alike**, so `J^π − J*` (the notebook's plot) is not distorted at the edge.

**4. What RRT's `path_cost` measures.**
- *Today:* the duration of the path (seconds; the record prints 5.4).
- *Prototype:* `∫ g dt` on the problem's cost (prints 50.1).
- *What changes:* the record's number. RRT\* would then rewire on the problem's cost.
- **Pick: the problem's cost.** It is "one problem, one judge".

**5. MPPI's `control_cost`.**
- *Today:* it is Williams et al.'s α in `λ(1 − α) Σ uᵀΣ⁻¹ε`, so `control_cost=1.0` (the example) turns the term *off*.
- *Evidence:* the prototype first read it as a weight, and the car crawled (arc 10.1 m instead of 23.1 m).
- *Options:*
  - rename it `alpha`, keeping today's numbers;
  - or keep `control_cost` as the weight `1 − α`, so 1 charges the term; the example and the course notebook then pass 0.0.
- **Pick: the weight reading.** A cost named "cost" whose 1 means "off" reads backwards.

**6. The value-iteration engine ladder.**
- *Your stated position:* "a deliberate ladder, not duplication".
- *Evidence:* the loop engine has no caller; its only mentions are commented out with the wrong keyword. The JAX engine serves one 4-D teaching script off the course lists. Together they are about 660 lines.
- **Pick: one NumPy engine in the library.** The double loop stays the student's, in the notebook. The JAX engine stays only if the 4-D cart-pole becomes course material.

**7. The finite-horizon value-iteration law per stage.**
- About 130 lines; used by a tutorial only.
- **Pick: drop it.** `solve_steps(N)` carries the finite-horizon recursion.

**8. `approximation.py`.**
- Never run; the approximation notebook writes its own classes.
- **Pick: delete it now**, and build `LinearApproximator` as a field when that planned row (TODO §4) lands.

**9. `planning/search/`.**
- **Pick: the middle point.** Keep RRT, RRT\*, the kinodynamic and straight-line extenders and one callback hook. Drop Dubins, the k-d tree, `metric.py`, `edge.py` and the live-plot class.

**10. RL methods.**
- **Pick: PPO only, with `method=` kept**, so SAC arrives as one file and one key. Tabular learning is deleted until its planned `GridField` row.
- I would keep REINFORCE only if the course's actor-critic chapter is meant to run it.

**11. MPPI and `RolloutEnvironment`.**
- **Pick: MPPI rolls out on the problem directly**, writing the exit rule and the failure cost in its own scan. The environment stays RL's, or merges into the step model; that is the neighbouring area's call.

**12. The MPC block.**
- **Pick: keep today's architecture.** Hard-cut its non-traceable helpers, and keep traceability, `x_ref`/`u_ref` and `PlanFollower`.

**13. LQRPlanner's knobs.**
- **Pick:** drop `n_samples`, `t`, `method`, `eps` and the `x_bar`/`u_bar` overrides, since the cost owns the operating point. The judge owns `dt` (`problem.evaluate(dt=)`). Keep discounting and `K∞` past the horizon.

## 7. What I could not verify

- **RL was not prototyped**, so its hard-cut line count is an estimate. `drone_learns_to_fly` is in the runner but was not run on the prototype side.
- **Notebooks not run on the prototype:** `grid_world_dynamic_programming`, `pendulum_value_iteration`, `pendulum_value_iteration_vs_lqr`, `cartpole_lqr`, `racecar_toward_mpc` and the RL notebooks.
- **The overlays' `traj=` keyword** (passed by GRO501) is missing from the prototype's signature.
- **Traced or tuned MPC** (`problem.compile`, `program(wrt=...)`) was not tried on the prototype. It would fail there, because the solve pulls `U` to the host.
- **The middle and light-trim line counts** are estimates from function sizes, not prototypes.
- **The finite-horizon value-iteration path:** the inventory shows it run by the tutorial set, but I did not identify which tutorial reaches it.
- **Callers of `solve(params=)`:** tutorials do call it, but I did not separate calls on this area's planners from calls on trajectory optimization or the `Optimizer`.

## Decisions taken during the run

- **No PPO prototype.** Value iteration, the four-planner comparison and MPPI in the MPC already cover the two to four most demanding scripts, within the run's time budget.
- **RRT judged on reaching Xf and the plan's nominal J.** Two random searches cannot be compared on an open-loop replay, which depends on the edge integrator.
- **MPPI judged against today's own seed spread.** A 10 % bar on a minimum over a sampled lap was not a fair bar.
- **The prototype adopted today's α convention**, to measure the scheme rather than the naming.
- **Added the `racecar_dynamic_mpc` case**, to test the MPC block with a second planner face.
