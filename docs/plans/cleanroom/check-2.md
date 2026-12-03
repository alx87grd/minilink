<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Adversarial check of the planners, control and graphics reviews

**What it is:** the overnight clean-room run's check of three area reviews:
- **the other planners:** value iteration and LQR, search (RRT), MPPI, the MPC block, reinforcement learning;
- **control and analysis;**
- **graphics.**

For each area I:
- reran its requirement scripts;
- recounted its lines on both sides with one method;
- searched everything each proposed drop could break;
- judged each proposal against PLAN.md §2 (the constitution first, lines last), in both directions.

**Where the evidence is:** on `claude/cleanroom-run`, under `cleanroom/check-2/`:
- `count.py` (check-1's counter, unchanged) and `count_defs.py` (code lines per function);
- `search_drops.py` and `search_drops.txt`: the regex drop search over examples, tutorials, all of teaching, all of workbench, ROADMAP and TODO;
- `call_keywords.py` and `call_keywords.txt`: an AST search of calls and the keywords they pass, which also catches multi-line calls;
- `mppi_seeds.py`: MPPI at seeds 1 to 7;
- `riccati_freeze.py`: control decision 3;
- `reruns/`: every rerun's output, the line recounts, and the comparison with the committed results;
- `JOURNAL.md`.

Nothing outside `cleanroom/check-2/` was edited. I wrote no library math. I did read the planners prototype's value-iteration backup next to `planning/dynamic_programming/dp.py`, the reference: it is the same backup, `Q = G + γ J(x⁺)`, `J = min Q`. Only the edge of the feasible set differs, which is the planners' decisions 1 to 3.

**Verdicts:** each claim is **confirmed**, **refuted** (with the evidence) or **unverified** (with why).

## 1. In plain words

- **The numbers hold.** All three prototypes reproduce their claimed results.
  - **Planners:** all seven cases give the same numbers to every digit. The greedy law is equal on all 26 784 nodes that are feasible on both sides; I checked this from the saved tables.
  - **Control:** `results.json` is identical to the committed file once wall times are dropped. That is 55 rows, none failing.
  - **Graphics:** all five per-script JSON files are identical to the committed ones once times are dropped.
  - **Timings:**
    - value iteration: today solves in 12.6 to 13.8 s, the prototype in 2.0 to 2.5 s;
    - the notebook player: today is 3.0 to 3.5 times faster than the prototype (claimed 2.8 to 2.9).
  - **Today's-code findings, all reproduced:**
    - `J^π` reaches 21.34 over a cap of 20 on 6 131 nodes;
    - the failure step is charged `INF + γ J(x⁺)`;
    - the cleanup tolerance is an absolute 1.0;
    - RRT's `path_cost` is the path's duration;
    - MPPI's `control_cost` is Williams et al.'s α;
    - control's Riccati gains along the swing-up plan: holding the left sample is 1.20 away from the converged gain, holding the mean of the two ends is 0.23 away. The converged gain does not depend on how the plan is interpolated between samples.
- **One sampled claim fails at more seeds.** The planners report says MPPI's clearance lies "inside today's own seed-to-seed spread". On eight seeds a side, the prototype's least obstacle clearance falls below today's lowest (0.083 m) on two seeds: 0.054 and 0.028. Its mean is 0.146 against today's 0.178. All 16 laps stay clean.
- **The line counts hold, with small drifts:**
  - the planners' MPC prototype is now 162 code lines, not 158; it grew after it was counted;
  - control's 724 measured lines leave out its 72-line `__init__.py` (796 with it);
  - graphics' prototype is 709 code lines, not 705;
  - one graphics sub-number is off: `signals/` is 629 code lines, not 611; the 655 total is right.
- **Five proposals collide with something the reviewer did not cite.** Each needs the maintainer's eye before anyone builds on it:
  1. **Graphics: drop the plot description layer and Plotly on static plots and animations (decisions 1 and 2).** The maintainer ruled on 2026-11-24 that Plotly stays, all three pieces: the figure renderer, the animation renderer and the live signal plot (TODO's "Plotly on a hand-built figure" row; `consolidation.md`). The report does not mention the ruling.
  2. **Planners: one value-iteration engine (decision 6).** The report says no course teaches an engine ladder. The GRO860 course notebook `grid_world_dynamic_programming` does: its text says "Three engines share that workflow", and its exercise 2 is "Switch the engine". ROADMAP §5.5 also names "the DP planner's three backends" a deliberate ladder. The exercise's keyword is wrong today (`backend="loop"`, which the planner refuses). That is a live defect in a course notebook, and KNOWN_ISSUES does not list it.
  3. **Planners: MPPI's `control_cost` read as a weight (decision 5).** The GRO860 course notebook `racecar_toward_mpc` writes `control_cost=1.0,  # 1: no extra input-change term in S`, and its MPPI equations have no such term. The teaching script `mppi_bicycle.py` names the value `ALPHA`. Five call sites pass 1.0. Flipping the meaning under the same name turns the term on, silently, in any call site left unedited; the report measured the car crawling at 10.1 m instead of 23.1 m. A rename fails loudly instead.
  4. **Planners: RRT's cost becomes the problem's cost (decision 4).** The two RRT\* teaching scripts pose problems with no cost (`PlanningProblem(sys, x0, X, U)`), and their lesson is "the path shortens". Rewiring on the problem's cost leaves RRT\* nothing to shorten. That undoes the RRT vs RRT\* contrast the report's own middle point keeps (decision 9).
  5. **Control: the hard cut drops `lqr_gain_schedule` as a public name.** The course notebook `cartpole_lqr` imports it in its first code cell, so the whole notebook fails at import. The report lists it as unused, not as a break.
- **Missed breaks.** The drop lists miss live teaching and research code:
  - **Planners:**
    - teaching `auto_tuning/mpc_autotuning.py` traces and tunes the MPC;
    - teaching `double_integrator_minimum_time.py` also runs value iteration on JAX;
    - teaching `rrt_pendulum_swingup.py` and `rrt_holonomic_obstacles.py` call `plot_tree` / `animate_search`;
    - teaching `mppi_pendulum.py` calls `plot_sampled_futures`;
    - three teaching RL scripts pass `features=` (one also `log_std_init=`);
    - workbench's `dynamic_supervisor` wires the MPC's `x_ref` port.
  - **Graphics:** the course notebook `ode_simulation` imports `ground_line`, which the prototype's helpers do not provide.
- **Kept only because a pattern exists today.**
  - Control keeps `controllability_matrix` and `observability_matrix` (no caller anywhere) as "array twins", but drops `linearize_matrices` on the same evidence. TODO's root-list row already lists the four `*_gain` twins as having no example use.
  - Planners keep `method=` with one accepted value for a future SAC, while graphics proposes removing a keyword with one accepted value. The run needs one rule for this.

## 2. Method

**Reruns.**
- Headless, with `PYTHONPATH` set to my worktree. At most two jobs at a time, on the 4-core cloud machine shared with one other agent.
- Planners ran in place: its tables go to the scratchpad through `PLANNERS_OUT`.
- Control and graphics write into their own folders, so I ran copies from the scratchpad. The graphics copy's `ROOT` points at my worktree.
- Comparisons are with the committed JSON, wall times dropped (`reruns/compare-committed.txt`).

**MPPI seeds.** `mppi_seeds.py` imports the planners runner unchanged and adds `seed=N` to the example's `MPPIPlanner(...)` before it runs, for N = 1 to 7. Seed 0 is the runner's default run.

**Line counts.** `count.py`, check-1's counter unchanged:
- **code:** the lines that hold a token other than a comment, a newline or an indent, minus the lines of the docstring of the module and of each class and function;
- **strip:** non-blank lines that are not comments and not docstrings (the planners and control method).

The two methods agree on every set counted here.

**Drop search.**
- `search_drops.py` (check-1's, with this check's patterns) searches by regex. Places:
  - the hard set: examples, and the 20 course notebooks split out from the rest of teaching;
  - the tutorials;
  - the rest of teaching;
  - workbench;
  - ROADMAP and TODO.
- `call_keywords.py` parses every `.py` file and notebook code cell, and lists calls by name with the keywords they pass. Every hit a judgement rests on was then read by hand. Several regex hits are false: python-control's `sys.poles()` and `ct.pzmap(plot=True)` in `numpy_state_space`; a `path_cost` local in workbench; the trajectory optimizer's `callback=`.

## 3. The other planners

### 3.1 Numbers

| Claim | Rerun | Verdict |
| --- | --- | --- |
| `pendulum_value_iteration`: 163 sweeps, J(x0) 83.81933036313809 / …808, J to 7e-16 relative, π equal on 26 784 feasible nodes | identical; J max 3.41e-13 absolute (6.8e-16 relative); π differs on 0 of 26 784 feasible nodes (read from the saved tables) | confirmed |
| Compare planner: K [20.117, 9.511], value iteration 1 136 sweeps, LQR 47.0769 / 47.0787, value-iteration table to 1e-15 | identical; LQR 3.9e-5 relative | confirmed |
| RRT: today 286 extensions, nominal J 51.82, misses Xf; prototype 3 579 iterations, nominal J 49.77, reaches Xf | identical | confirmed. The prototype ran about 12 times more iterations to get there. |
| Double integrator (minimum time): J\* 2.127493859873624 / …625, 100 sweeps, residual equal, 288 edge nodes differ | identical | confirmed |
| Policy evaluation: equal on every feasible node | identical (J^π differs on 6 142 edge nodes) | confirmed |
| Cost-to-go approximation: w₀ 35.75100 / 35.75092, P exact, 14 edge nodes | identical | confirmed |
| `racecar_dynamic_mpc` in the prototype MPC block: equal to every digit | identical | confirmed |
| MPPI, seed 0: arc 23.143 / 23.174, corridor 0.168 / 0.174, clearance 0.205 / 0.156 | identical | confirmed |
| MPPI seed spread, seeds 0–3 | seeds 1–3 identical to the report's table | confirmed |
| "The clearance lies inside today's own seed spread" | eight seeds (table below) | **refuted** |
| Value iteration: solve 2.0–2.9 s vs 12.3–13.3 s; build 4.4–4.7 vs 6.6–6.9 | solve 2.03 / 2.48 s vs 13.81 / 12.60 s; build 4.87 / 4.63 vs 7.56 / 6.79 (two alternated cold runs a side) | confirmed |
| `J^π` reaches 21.3 over a cap of 20 | 21.34 on 6 131 nodes; the notebook names the cap "cap for the plots" | confirmed |

**MPPI on eight seeds** (`reruns/mppi-seeds.txt`), least obstacle clearance in metres:

| Seed | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | Mean |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Today | 0.205 | 0.083 | 0.272 | 0.230 | 0.199 | 0.192 | 0.116 | 0.125 | 0.178 |
| Prototype | 0.156 | 0.169 | 0.189 | 0.054 | 0.028 | 0.223 | 0.219 | 0.128 | 0.146 |

- The arc lengths agree to 0.3 % on every seed. The corridor margins overlap: today 0.105 to 0.186, the prototype 0.091 to 0.179.
- The prototype also lacks today's exit rule and failure cost (the report's §5.4). Whether that is the cause is **unverified**.
- The report's summary says "a 464-line rollout environment that MPPI uses only to step `x + f dt`". Its own §5.4 lists the exit rule and failure cost among what MPPI takes from that environment. The summary overstates.

### 3.2 Lines

| Set | Claimed (all / code) | Recount (all / code) | Verdict |
| --- | --- | --- | --- |
| Area today, environment excluded | 10 666 / 6 079 | 10 666 / 6 079 | confirmed |
| Value-iteration files (7) | 3 340 / 1 950 | 3 340 / 1 950 | confirmed |
| `lqr.py`, search, MPPI, MPC, learning, environment | 409/217, 2 371/1 397, 666/396, 948/511, 2 931/1 608, 464/254 | the same | confirmed |
| `dp_jax` 449, `progress` 188, `approximation` 199, `rrt_star` 484, `steering` 192, `dubins` 115, search `live_plot` 132, search `plotting` 400, `tabular` 601, REINFORCE + actor-critic 246 | the same | | confirmed |
| Prototype | 1 386 / 982 | 1 393 / 986 | drift: `mpc.py` is now 236 / 162, changed after `lines.txt` was counted |
| Middle and light-trim totals | estimates | — | unverified (estimates by function size) |

### 3.3 What the drops break

| Drop | The report's "needed by" | Found | Verdict |
| --- | --- | --- | --- |
| The per-node loop engine | nothing; the course comments it out with a wrong keyword | Course `grid_world_dynamic_programming`: cell 21 teaches "Three engines share that workflow…"; exercise 2 is "Switch the engine". ROADMAP §5.5: the DP planner's three backends are "a deliberate ladder … not duplication". | **refuted** as a necessity judgement. The code caller is broken today (`backend="loop"` is refused); the course teaching is not. |
| JAX engine | teaching `cartpole_value_iteration.py` | also teaching `double_integrator_minimum_time.py` (`backend="jax"`), and course comments in `pendulum_value_iteration` and the `grid_world` exercise | **incomplete** |
| The prototype's stored transition matrix as a replacement for the JAX engine | — | The 4-D cart-pole grid has 31×51×31×51 nodes × 5 actions × 16 weights: about 2×10⁸ entries, roughly 2.4 GB. Today's JAX engine runs that script with `precompute=False`. | **unverified** (arithmetic only). The speed-up is measured on 2-D grids only. |
| Finite-horizon stage law | "a tutorial", not identified | `tutorials/showcase_minilink.ipynb`, cell 22: value iteration on `swing_up`, which has `horizon=6.0` | confirmed, caller identified |
| `interpolation=`, `solver="rk4"`, grid save/load, `lqr_matrices`, `LQRPlanner` knobs, k-d tree, `metric=`/`edge_resolution`/…, MPPI `discount`/`top_k`/`predict_start`, `RolloutEnvironment`, `ExplorationPolicy`/`gae`/`returns_to_go` | nothing | no call anywhere; only API tables in tutorial `core_08` and plan-doc mentions | confirmed |
| `approximation.py` | nothing; TODO §4 plans `LinearApproximator` as a field | No caller. TODO §4 also has "Approximate dynamic programming **on `dynamic_programming/approximation.py`** (fitted value iteration); design first". | confirmed as unused. The necessity judgement omits a planned row built on this very file. |
| RRT\*, straight-line steering, live search plot | `rrt_star_live.py`, `rrt_holonomic_obstacles.py` | the same, plus `teaching/tests/run_scripts.py`, and an open TODO row ("RRT\* tracks goal nodes incrementally") | confirmed; add the TODO row |
| Dubins | nothing | nothing; TODO's convergence list already proposes the cut | confirmed |
| `animate_search`, the richer `plot_tree` | tutorials | also teaching `rrt_pendulum_swingup.py` and `rrt_holonomic_obstacles.py` | **incomplete** |
| Traced or tuned MPC | tutorials `core_07`, `advanced_03`, `advanced_05` | also teaching `auto_tuning/mpc_autotuning.py` (`problem.compile(mpc % DT)`, `wrt=["controller.solve.cost.Q", …]`) | **incomplete** |
| `x_ref` / `u_ref` ports | planners whose plan carries states | workbench `prototypes/dynamic_supervisor/supervisor/drivers.py`: `diagram.connect("mpc", "x_ref", …)`; teaching `mpc_dual_rate.py` | **incomplete**: a research use |
| `PlanFollower`, `reference_pad` | `mpc_dual_rate.py` | the same, plus workbench `log/2026/11-10` entries (`reference_pad`) | confirmed |
| `plot_sampled_futures` | tutorials | also teaching `mpc/mppi_pendulum.py` | **incomplete** |
| SAC, REINFORCE, actor-critic, tabular learning | no code caller | No code caller. Tutorial `advanced_04`'s text advertises `method="sac"`; `core_08` lists `TabularLearningPlanner` in its table. Both need an edit. | confirmed |
| RL planner options | hard cut: "breaks nothing found" | `features=` in teaching `cartpole_swing_up_rl.py`, `pendulum_swing_up_rl.py` and `rocket_landing_rl.py` (the last also `log_std_init=`), and in tutorials `advanced_04` and `showcase` | **incomplete**: if the hard cut drops the options, these break; the middle point restores them |
| GMC714 | not named | ROADMAP §4.3, week 7: `RRTPlanner` and trajectory optimization on a cart-pole, the name frozen for the term | RRT is kept at every point; the "what it is for" paragraph should name the course |

### 3.4 The decisions, checked

1. **The failure step as a terminal event.** Confirmed in the code: `G` holds `INF` on inadmissible pairs, and `Q = G + γ J_arrival` (`dp.py`, `backward_step_table`). The pick is the textbook's stopping problem. The cost: the edge cells of the cost-to-go heatmaps in seven course notebooks change (288 nodes on the double integrator). A student sees that, so it belongs in the decision.
2. **A relative cleanup tolerance.** Confirmed: `clean_infeasible_set(tol=1.0)` with `J > INF − tol`; the double integrator's cap is 10.
3. **Cap policy evaluation.** Confirmed. The notebook's own comment calls `INF` the plot cap.
4. **RRT's `path_cost` on the problem's cost.** The fact is confirmed: the kinodynamic edge cost is the duration `T`; the steering edge cost is the steering length. **The pick needs a second look** because of RRT\* (section 1, collision 4). Option: report `∫ g dt` in the record where the problem has a cost, and keep path length as RRT\*'s rewiring criterion. Decide it together with decision 9.
5. **MPPI's `control_cost`.** The fact is confirmed: the docstring reads "α: 0 charges the information term, 1 turns it off". **The pick needs a second look**:
   - the course notebook's comment and its stated cost assume α = 1;
   - five call sites pass 1.0: the example, the course notebook, two teaching scripts, and workbench's driver.

   Whichever reading the maintainer takes, the name should change (`alpha`, or a new name for a weight), so that old calls fail loudly rather than flip.
6. **One engine.** The pick may stand, but its evidence is incomplete: the course text and exercise, a second JAX teaching script, and the 4-D memory cost. Put it to the maintainer against ROADMAP §5.5 explicitly.
7. **Drop the finite-horizon law per stage.** The caller is the `showcase` tutorial (cell 22). The course `double_integrator_minimum_time` already calls `solve_steps(N)` "the finite-horizon recursion of exact dynamic programming", which supports the pick.
8. **Delete `approximation.py`.** The pick is defensible under "do not build", but the decision must show TODO's approximate dynamic programming row, which names this file.
9. **Search at the middle point.** Holds. GMC714's RRT is kept.
10. **PPO only, `method=` kept.** Seven call sites pass `method="ppo"`, so keeping the keyword avoids breaking them. But it is a keyword with one accepted value, kept for a planned feature; graphics' decision 1 argues the opposite for `renderer=`. The run needs one rule.
11. **MPPI rolls out on the problem directly.** Unverified, with one caution: the prototype that lacks the exit rule is the one whose clearance is lower on eight seeds.
12. **Keep the MPC architecture.** Confirmed: the lap is identical. The report says why the clean design arrived at today's shape. Keep `inputs=` (workbench's two prototypes and two tutorials pass it; the prototype has it).
13. **Drop the `LQRPlanner` knobs.** Confirmed: no call passes any of them.

### 3.5 Against the bar

- **Value iteration as `J ← min_u [G_u + γ P_u J]`.** It is the textbook form of a Markov decision problem, and the backup reads as the equation. The cost: the student's double loop in `grid_world` interpolates `J(x + f dt)` per successor, and the prototype hides that interpolation in a matrix build. One sentence in the notebook bridges it. No objection.
- **The MPC overlays.** The planners prototype's overlays import `HorizonPolyline`, `TrajectoryPolyline` and `SceneHistory`, the three names graphics' decision 7 removes. The two prototypes cannot both land as written. See §6.

## 4. Control and analysis

### 4.1 Numbers

| Claim | Rerun | Verdict |
| --- | --- | --- |
| Five requirement scripts: today's numbers byte-identical or within 1e-13 | 55 rows, all within tolerance. Worst per script: `cartpole_lqg` 0, PID autotuning 0, GRO860 `cartpole_lqr` 9.3e-15, GRO501 4.3e-14 (claimed 2e-15), `pendulum_classical_control` 3.4e-13 on the margins (claimed 1e-13) | confirmed; two stated bounds too tight by factors of 20 and 3, far inside tolerance |
| Region-of-attraction level 1.2 % (tolerance 10 %) | 1.24e-2 | confirmed |
| `results.json` | identical to the committed file, times dropped | confirmed |
| Decision 3: K(0) left [1.05, −2.22, 2.02, −0.74], mean of ends [0.91, −0.83, 1.74, −0.88], converged [0.94, −1.04, 1.79, −0.81]; about five times closer | the same three vectors. Distance to converged: 1.204 (left) against 0.234 (mean). With the plan's states on a cubic spline instead of linear: 1.201 against 0.236 (`reruns/riccati-freeze.txt`) | confirmed; the reference is robust to the interpolant |
| The first prototype was 2 to 7 times slower until it read the core's Jacobian | `JOURNAL.md` (14 s vs 6 s, 30 s vs 4 s) | unverified (history; not rerun) |

### 4.2 Lines

| Set | Claimed | Recount (code) | Verdict |
| --- | --- | --- | --- |
| `control` + `analysis` today | 4 217 | 4 217 | confirmed |
| Per-module counts (linearization 552, one-channel 1 041, structural 85, region 230, modal 83, sensitivity 139, design + Riccati 276, state 198, PID 248, robot 610, path tracking 311, neural 182, stochastic 136) | the same, per file | | confirmed |
| Prototype 724 | 796 with `__init__.py` (72 lines of re-exports), 724 without | | confirmed; the exclusion is not stated |
| Per-module hard cuts measured: linearization 116, structural 18, region 61, design 84, state feedback 56, PID ≈150, one-channel ≈225 | 105 + `find_equilibrium` 11 = 116; 9 + 9; 25 + 29 + 7; 84; 19 + 37; 148; ≈225 (`count_defs.py`) | | confirmed |
| Middle 1 900, light trim 3 860, hard cut 1 075 | estimates | — | unverified |

### 4.3 What the drops break

| Drop | The report's "needed by" | Found | Verdict |
| --- | --- | --- | --- |
| The linearization knobs on the analysis verbs | tutorial `advanced_05` | `plot_bode(..., method="jax")` in `advanced_05`; outside the hard set, `examples/triage`; no course notebook | confirmed |
| `eps=` on `linearize` | kept | course `cartpole_dynamic_controller` passes `linearize(..., eps=0.01)`; the prototype's `linearize` keeps `eps` | confirmed; the opposite of core reviewer A's decision 13 (check-1) |
| The z-domain | tutorial `advanced_01` only | the same (`plot_pzmap(model)`, `loop_20hz.plot_bode`, `linearize(sampled_loop)`); ROADMAP §3 lists it, §4.2 says "no z-domain analysis family" | confirmed |
| `minimal=`, `linearize_matrices`, `modal_analysis`, the `poles` verb, `method="simulation"`, `basin=`, `TimeVaryingFeedback`, `K_after`, `after=` (in a call), `GaussianPolicy`, `NeuralPolicy`'s display options, `e_int_*`, `y_filt0` | no user | No call anywhere. The `sys.poles()` hit in `numpy_state_space` is python-control's. `basin=` is the subject of a TODO performance row (40 401 simulations), not a planned feature. | confirmed |
| `lqr_gain_schedule` as a public name (hard cut) | "imported in `cartpole_lqr` but never called" | it is imported in the course notebook's **first code cell**: removing the name fails the whole notebook at import | **refuted**: a hard-set break the report does not list |
| Sensitivity functions (hard cut) | teaching `sensitivity_functions`, ROADMAP §4.2 green | the same | confirmed |
| `OutputReference` (hard cut) | teaching `state_space_design`, ROADMAP §4.2 green | the same | confirmed |
| `IntegralImpedance` (middle) | two teaching scripts | `auto_tuning/pid_autotuning_origram.py`, `pid_autotuning_animation.py`; its signature was set by the maintainer's ruling 9 (ROADMAP v0.4, "the impedance laws take the PID family's signature") | confirmed; the decision should cite the recent ruling |
| `Impedance` | tutorials `basics_01`, `basics_02` | also tutorials `core_02` and `showcase`, teaching `classical_family.py` and `pendulum_sys_id.py`, workbench's first hello-world | incomplete (kept in the middle point) |
| The GMC714 laws (hard cut) | ROADMAP §4.3 | 8 teaching scripts, 2 examples, the `showcase` tutorial | confirmed; "not recommended" holds |
| Path-tracking laws (hard cut: drop) | teaching `driving/`, workbench | the same, plus the maintainer's ruling 10 (ROADMAP §5.4, "the path-tracking laws take the plant") and a v0.5 item ("the path-tracking laws on a `Track`") | the hard-cut point designs out planned work; the report's pick (keep) is right |
| The analysis plots' `title=`, `renderer=`, `ax=` | teaching `frequency_response`, `sensitivity_functions`; tutorial `core_09` | the same | confirmed |

### 4.4 Against the bar, and in the other direction

- **Decision 1 (linearize first).** It keeps the verbs on a `System` and the student's one-line call. It moves the research knobs onto `linearize`. No objection under §2. The line savings (100 + 60) are **unverified** estimates.
- **The z-domain and CONSTITUTION §5.3.** The report says the z branch "goes against CONSTITUTION §5.3". That is a misreading: §5.3 protects `f`, `DiagramSystem`, flow `compile()` and the `Simulator`, not analysis tools. §4.1 ("one set of tools for every System") argues *for* analysing a sampled loop. The pick (keep it, carried once) does not depend on the citation; the reasoning should drop it.
- **Decision 6 (`JointImpedance` into `Impedance`).** PLAN §2 rejects merging "two things a student learns as two". GMC714 week 4 lists `Impedance`, `TaskImpedance` and `JointImpedance` side by side. Merging trades a name for a build option (gravity from a plant). The report defers the merge until after the term; the maintainer should also see that the merge is a §2 question, not only a timing one.
- **Decision 12 (four PID classes).** Splitting today's flagged class into four (`has_integrator`/`has_filter` branch six times in each of `f` and `ctl`) is the direction §2 asks for. Confirmed in the code.
- **Decision 14 (Ackermann for one input).** It keeps two code paths with identical numbers "because the formula is the textbook's". This is source readability (§1.3) against a single path (§5.6), and the report states it. Note that the GRO501 notebook teaches `scipy.signal.place_poles`, not Ackermann.
- **Kept because a pattern exists.** `controllability_matrix` / `observability_matrix` are kept as array twins (decision 15) with no caller anywhere, while `linearize_matrices` is dropped on the same evidence. TODO's root-list row lists "the four `*_gain` verbs" among names with no example use. The twins argument needs the maintainer, not a default.
- **Decision 13 and graphics' shape.** Control wants math modules to import no graphics. Graphics' verbs "compute, then draw" with arrays. The two fit only if each `plot_*` verb sits in a plotting module apart from the math module it plots. See §6.

## 5. Graphics

### 5.1 Numbers

| Claim | Rerun | Verdict |
| --- | --- | --- |
| Five scripts: frames, extents, Meshcat final poses, diagram nodes and edges | all five JSON files identical to the committed ones, times dropped | confirmed |
| "Every data line, image and contour matches today's to 1e-9" (summary) | true of every item compared automatically. The 3-D cost-to-go surface matched 0/1 and was checked by eye. Today draws one more line on the step response and two more items on the control law. The body says this; the summary does not. | confirmed, with the summary overstated |
| Meshcat 98 → 11.2 commands and 20.0 → 2.2 kB per frame | 98.0 / 11.2, 20.03 / 2.17 | confirmed |
| Clip 5.75 MB today, 8.27 MB prototype ("page reuse worth 30 %") | 5.751 / 8.273 | the sizes are confirmed; the attribution to page reuse is unverified (the report says so) |
| Notebook player 2.8–2.9 times faster today; GIF 1.6–1.7 times | player 3.79 vs 13.27 s and 7.22 vs 21.40 s (3.0 to 3.5 times); GIF 8.43 vs 13.04 s and 15.58 vs 25.41 s (1.55 to 1.63 times); sizes identical (`reruns/players.txt`) | confirmed (noise on a shared machine) |
| Fifteen modules elsewhere build figure descriptions | 14 by `FigureSpec` / `Panel(` / the figure import | confirmed within one |
| Drawing code outside `graphical/`: 2 559 lines in 11 modules | — | unverified (no stated method for what counts) |

### 5.2 Lines

| Set | Claimed (code) | Recount | Verdict |
| --- | --- | --- | --- |
| `graphical/` without the catalog | 7 306 | 9 240 − 1 934 = 7 306 | confirmed |
| Description and renderers 825, records 456, phase plane 259, port map 437, diagrams 550, animation core 1 108, matplotlib 579 + 237, Meshcat 947, Plotly 633, pygame 292, meshes 328 | the same | | confirmed |
| Signals 655 = `signals/` 611 + live plots 26 | `signals/` is 629 (611 without its `__init__`); 629 + 26 = 655 | | the total is confirmed; the sub-number is off |
| Prototype 705 | 709 (the graphics counter also says 709) | | drift of 4 |
| Hard cut ≈1 350, middle ≈1 750, light trim ≈6 500 | estimates | — | unverified |

### 5.3 What the drops break

| Drop | The report's "needed by" | Found | Verdict |
| --- | --- | --- | --- |
| The figure description and Plotly on static plots | tutorials `core_09`, `basics_01`; two teaching notebooks only if switched | the same. But both teaching notebooks pass `renderer=RENDERER`: if the keyword leaves the static verbs (the report's suggestion), they fail even on `"matplotlib"`. The maintainer ruled on 2026-11-24 that Plotly stays. | **the ruling is uncited**; breaks incomplete for the keyword |
| The Plotly animation renderer | `core_09`; workbench commented only | workbench: commented `animate(renderer="plotly")` lines only; the same ruling | confirmed; ruling uncited |
| 3-D matplotlib scene animation | nothing anywhere | every `animate`/`game(is_3d=True)` passes `renderer="meshcat"`; workbench's `is_3d=True` calls are its own `plot_cost_field` | confirmed |
| `HorizonPolyline`, `TrajectoryPolyline`, `SceneHistory` | `mpc/viz.py`; archived workbench | also workbench `log/2026/11-19_mpc_path`, and the **planners prototype's** overlays | confirmed; cross-area (§6) |
| `Rod`, `Plane`, `ExtrudedPolygon`, `TorqueArrow`, `CustomLine` | catalog pages; archived workbench | workbench `log/2026/11-11_pathtracking_E26` (5 files) imports them | confirmed (archived log) |
| Course names kept: `Box`, `Arrow`, `spring_between`, `Line`, `Point`, `Circle`, `point_pose` | — | course `ode_simulation` also imports **`ground_line`**; the prototype's helpers have no such name | **missed**: a course import break unless the helper stays |
| `camera=` | showcase tutorial | the same (twice); `core_01`'s API table | confirmed |
| `sys.render` | nothing in the hard set | `core_01`'s API table only; the course's `env.render()` is Gymnasium's | confirmed |
| `plot_input_output_map` | one tutorial | `basics_02` (code), `core_01` (table) | confirmed |
| The diagram topology layer | tests only | no caller outside tests | confirmed |
| Plotly live plot (kept) | two games, workbench friction | the same | confirmed |

### 5.4 Against the bar, and in the other direction

- **Decisions 1 and 2 against the ruling.** Dropping the description layer is defensible on CONSTITUTION §4.7. The report shows the hard set never draws a static plot with Plotly. But the maintainer has already ruled that all three Plotly pieces stay. The report must present 1 and 2 as reopening that ruling, with the measured use: two games' live plot, two tutorials, and commented lines.
- **Decision 3 (Plotly live plot kept).** Its only stated reason ("a browser plot avoids a third windowing loop") is unmeasured. The report says so.
- **Decision 7 (one mechanism for geometry that changes over time).** It is a modularity gain. It cannot land without the planners' overlays changing too.
- **Kept with a measured reason:** the layered matplotlib frames (3 to 3.5 times on the player, my rerun).
- **New shape that says why:** `Figure` record, `View` classes. These sit under the infrastructure exemption (CONSTITUTION §6).

## 6. Across the three areas

1. **The MPC overlays.** The planners prototype's `mpc_animation_overlays` imports `HorizonPolyline`, `TrajectoryPolyline` and `SceneHistory`, which graphics' decision 7 removes. The planners' light trim moves the overlays to graphics. The synthesis should give the overlays one owner and one mechanism: an overlay's `get_dynamic_geometry(t)` returning plain lines.
2. **One Gaussian policy.** Control's decision 7 finds `control/stochastic.py`'s `GaussianPolicy` (no library caller; "the seeded stochastic policy" of v0.3, ROADMAP §1) duplicating the RL planner's `GaussianHead` and `SquashedGaussianHead`. The planners report keeps `GaussianHead` in its PPO core and does not mention the duplication. One owner is needed.
3. **Keywords with one accepted value.** Planners keeps `method=` (seven callers, one value, SAC planned). Graphics would drop `renderer=` from static verbs (one value left). One rule, decided once.
4. **Where plotting code lives.** Control: the math modules import no graphics, and figure descriptions move to graphics. Graphics: graphics takes arrays and reaches back into no system, and the verbs compute then draw. These are compatible only if every `plot_*` sits in a plotting module next to, not inside, the math module.

## 7. What I could not verify

- **The middle and light-trim line counts in all three reports.** They are estimates from function sizes; nothing to rerun.
- **Notebooks not run on the prototypes,** as each report states: the planners' RL notebooks and `racecar_toward_mpc`; control's robot and RL scripts; graphics' `game_offroad`, `game_ur5_setpoint`, `robot_arm_impedance`, `racecar_kinematic_mppi`, and every notebook, Colab or window show path.
- **The memory estimate for the prototype's transition matrix on the 4-D cart-pole grid.** It is arithmetic, not a run.
- **Why the prototype's MPPI clearance is lower.** The missing exit rule and failure cost is a guess.
- **Graphics' "2 559 lines in 11 modules" outside the area.** There is no stated method for what counts.
- **The usage counts are text searches.** Every judgement above that rests on a count was read at the call site.
- **Timings are single machines and few runs**, with another agent beside. They are direction, not speed claims.

## 8. Decisions taken during the run

- **One line counter for all three areas:** check-1's `count.py`, unchanged. Its "strip" column agrees with the planners' and control's counters on every set here.
- **Reruns from copies.** Control and graphics write into their own folders, so I ran copies from the scratchpad and compared JSON with times dropped. The areas' committed results are untouched.
- **MPPI judged on eight seeds a side, not four,** because the claim is about a spread.
- **The Riccati reference on two interpolants of the plan,** linear and cubic, to see whether "converged" depends on how the plan is filled in between samples. It does not.
- **An AST search of calls beside the regex search,** because a regex misses multi-line calls. `call_keywords.txt` backs every keyword claim above.

