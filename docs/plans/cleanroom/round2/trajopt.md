<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Round 2: the planning problem and trajectory optimization, why each piece exists

**What it covers:** the nine proposals of SYNTHESIS §5.4, "The planning problem and trajectory optimization" (round-1 area: trajopt), at each point of round 1's spectrum (hard cut, middle, light trim).

**Sources weighed:**
- the history of each piece (commits, deleted plan and review docs recovered from git, the rulings);
- what uses each piece: tutorials, all of teaching (`dev-alex`), workbench (`dev-alex`), jaxnet (`dev`), tests, benchmarks;
- the class notes;
- pyro (`dev-alex`, read only);
- the maintainer's website.

**The tests are in `cleanroom/round2/trajopt/`** on `claude/cleanroom-run`:
- `test_multiple_shooting.py` and `.txt`;
- `test_failure_switch.py` and `.txt`;
- `JOURNAL.md`.

No library mathematics was written. The test scripts' RK4 step was read beside `dp.py` and the textbook. They are test code, not library code.

## 1. Summary

**Counts:** 3 confirmed, 5 amended, 1 rejected.

| Verdict | Proposals |
| --- | --- |
| Confirmed | 3 (write each transcription once on `xp`), 8 (the optimizer methods, with two additions), 9 (keep `as_step_system` and `live_plot`) |
| Amended | 1 (the planner's MPC interface), 2 (multiple shooting), 5 (`criterion=` and `X0=`), 6 (`StepPlanningProblem`), 7 (the planner rebuild) |
| Rejected | 4 (merge `penalize_failure` into `failure_cost`) |

**Where round 1 missed a real reason, one line each:**
- **The planner's MPC interface (1).** `planner.compile()`, which gives the planner's pure functions as a separate object (the compiled face), is ruling R148, the architecture of record since 2026-10-28. It mirrors `sys.compile()` and `problem.compile()`, and the MPC reads it for two planners. The bulk is in what the face holds, not in its being a separate object.
- **Multiple shooting (2).** ROADMAP §4.1 and §3 name it, and the robotics notes define it ("Tir multiple"). On the prototype it costs about 30 code lines and matches today to 8.3·10⁻⁷.
- **The failure keywords (4).** The two keywords are the maintainer's own amendment of 2026-10-29. Teaching's `boat_parking_ppo.py` passes `failure_cost` alone, and its printed report would change silently under the merge. Neither round 1 nor check-1 listed this file.
- **`StepPlanningProblem` (6).** R141 made it a sibling class so that natively discrete problems have a home ("a chess game, a cost of the index, no `dt`"). A test trains the RL planner on a native grid world, and a v0.5 row reads the step problem's equations.
- **The planner rebuild (7).** `planner.params`, `solve(params=)` and `solution.params` are ruled by R148 and R170, by the one-parameters rulings of 2026-11-05 (ruling 5 for `solution.params`, ruling 6 for complete trees) and by CONSTITUTION §6. Round 1's own prototype keeps `solve(params=)`.
- **`guess=` (7).** Round 1 dropped it for a raw `z0`. Workbench's supervisor uses it; pyro carried it (`set_initial_trajectory_guest` fed by an RRT path); the robotics notes teach "an RRT solution as the initial guess for direct collocation".

**Also new since round 1:**
- `examples/pendulum_mpc_autotuning.py` was added on 2026-12-03 (`955263b72`) and is now a hard requirement. It passes `transcription="single_shooting"`, `method="adam"` and `n_iterations`, so the hard cut must keep single shooting and the native Adam method.
- The website's minilink page names "direct collocation & shooting". `material.html` links the rollout-gradient notebook.
- `callback=` on `Optimizer.solve` is missing from the prototype. Three teaching scripts use it, and the program `live_plot` that proposal 9 keeps plugs into it.

**What pyro changes:**
- It supports the split failure cost: pyro's dynamic programming always charged `cf.INF` when a step left the sets, with "TODO add option to customize this". The tools' stand-in charge is older than the judge.
- It supports keeping `guess=` and `live_plot`, whose predecessors are `set_initial_trajectory_guest` and `dynamic_plot`. Pyro's GRO860 script `lqr_cartpole_traj.py` calls `init_dynamic_plot`.
- It supports fixing the unconverged default (SYNTHESIS §5.1, decision 1): pyro's `maxiter` default was also 100, and its examples raise it to 500 or 200.
- It has only trapezoidal collocation, with no shooting, so it says nothing on proposals 2 and 3.

**Revised totals (code lines; "≈" marks an estimate):**

| Point | Round 1 (synthesis) | Revised |
| --- | ---: | ---: |
| Hard cut | ≈ 1,880 | ≈ 1,960 (single shooting and native Adam kept for the new example) |
| Middle | ≈ 2,480 | ≈ 2,640 |
| Light trim | ≈ 5,820 | ≈ 5,820 (unchanged; it keeps everything) |

## 2. The table

| # | Proposal | Origin | Reason it was built | Users beyond the hard requirements | Class | Test | Revised verdict | Revised lines |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | Fold `compile()` and `CompiledTrajectoryPlanner` into the planner's methods | `6820389bf` (2026-10-28); **R148** (preliminary 2026-10-27, made the architecture of record by R166 on 2026-10-28); `planner-and-mpc.md`; the study of 2026-10-27 | A planner is a description, and `compile()` gives its pure face, as `sys.compile()` and `problem.compile()` do. A tool snapshots at build (one-parameters rule 6). One MPC drives trajectory optimization and MPPI. | MPC block; MPPI's face; tutorials `core/02`, `core/08`; workbench supervisor (`mpc.pv.planner`); benchmarks `f_mpc_parity`, `e4_trajopt_parity` | mixed: the face is ruled; its 244 lines carry extras (`predict_start`, `start_sensitivity`, `rows`, `merged`, `problem_at`, …) | none needed: the ruling and the callers decide; the bodies are the same either way | **amended:** keep `planner.compile()` → a small face object; trim it to what the MPC and the callers read; do not fold | face 244 → ≈ 110 (round 1's fold ≈ 80; +30) |
| 2 | Drop `multiple_shooting` | `0a4fc40ea` (2026-04-28, the maintainer: "shooting pipeline proto done", with demos); ROADMAP §4.1, §3; `consolidation.md` "keep" | A transcription the roadmap names for GRO860; defined in the robotics notes | none in code | real reason (roadmap, notes), no code user | `test_multiple_shooting.py`: J 19.557344 against today's 19.557328 (8.3·10⁻⁷ relative), both `success`, 74 against 50 iterations | **amended:** keep it at the middle as one defect function on the one-body collocation; the hard cut may drop it only as a ROADMAP §4.1 amendment | today 110 → ≈ 30 |
| 3 | Write each transcription once on `xp` | April 2026 prototypes: the JAX path added beside the NumPy one ("narrower than the NumPy transcription"), `cf5831fc1` | Order of building | — | accretion; the two bodies have drifted (`consolidation.md`: NumPy shooting adds always-infinite bound rows that JAX skips) | none needed: round 1's prototype ran both backends (plan cost 38.2962 on NumPy; cart-pole on JAX) | **confirmed** | saving ≈ 250–370 (check-1) |
| 4 | Merge `penalize_failure` into `failure_cost` | pyro's DP `cf.INF`; `exit_cost` (2026-09); R172 (one switch, `infeasible_cost`); **the maintainer's amendment of 2026-10-29** (two keywords, judge's charge off by default); `0c5cb02ee` | The tools always need a finite stand-in for an infinite failure cost; whether the judge's reported score adds it is a separate, default-off choice | GRO860 `pendulum_cost_to_go_approximation`, `particle_gymnasium_sb3`; teaching `rocket_landing_rl.py`, **`boat_parking_ppo.py` (`failure_cost` alone)**; `showcase`; tutorials 05, 06 | real reason | `test_failure_switch.py`: on a case shaped like `boat_parking_ppo`, the judge's mean J moves 16.68 → 27.93 (23 % of runs fail) | **rejected** as stated | keep (≈ 10) |
| 5a | Drop `criterion=` | `245eabb1f` (2026-09-10, `StochasticPlanningProblem`); R143 moved it onto `PlanningProblem` | A risk-sensitive objective (expectation, worst case, CVaR) for a stochastic problem | none in code; a planned TODO row (S72, MPPI's stochastic branch) reads `problem.criterion`; the later `RobustPlanningProblem` row | mixed: unused today, planned | none needed | **amended:** drop at the hard cut; keep at the middle (≈ 25 lines), or move it to `J.program(…, criterion=)` if S72 takes its own | +25 at the middle |
| 5b | Drop `X0=` | **R177** (2026-10-29, `0aff7c41d`) | It fixed a defect (two homes for the start, out of sync) and kept the start constraint as a set, independent of the evaluation start | tests only (`test_planning`, `test_mpc` refusal); tutorial 05's table | mixed: the defect is real, the region dial unused | none needed: the prototype has one home (`x0`), so the defect cannot return | **confirmed**, presented as reopening R177. Drop design.md's "the start constraint is the support of the law": a Gaussian's support is the whole space, and the prototype plans from the mean | as round 1 |
| 6 | Drop `StepPlanningProblem`; `discretize` returns the step model | **R141** (2026-10-27): sibling classes mirroring the system kinds, for natively discrete problems; `6b56be108`, `0fcc69edc` | The step world as a sibling algebra (CONSTITUTION invariant 1) | tutorials 01, 04, 05, 06, 08; tests (`test_an_rl_planner_trains_on_a_native_grid_world_through_its_step_model`, `test_step_problems`); TODO v0.5 "the Gymnasium view on the step problem's equations"; GRO860 teaches dynamic programming in discrete time | mixed: the native problem is ruled; three classes for "a problem on a clock" (884 lines) is accretion | none run (see §4) | **amended:** one class named `StepPlanningProblem`, the step model folded in, two constructors (native, and `problem.discretize(dt)`); the environment decided with §5.3 rule 5 | problem and model 630 → ≈ 340 (round 1 ≈ 300, +40) |
| 7 | Drop the rebuild (`solve(params=)`, `planner.params`, `solution.params`) | R148; R170 (one tree per planner: `"method"`, `"seed"`); `62be382d9` (2026-11-04); one-parameters rulings of 2026-11-05 (1, 5, 6); CONSTITUTION §6 | Every tool takes `params=None` or the complete tree; every number a plan depends on is a leaf | workbench supervisor (`planner.solve(params=…, guess=…)`); tutorials 02, 07, 08; the host planners' rebuild: tests only | mixed: the verb shape is ruled; the host-planner rebuild machinery (`build_kwargs`, `rebuilt_on`, `given_numbers`, `laws_kept`, "given, never derived") serves no caller | none needed: round 1's own prototype keeps trajectory optimization's `params` and `solve(params=)` | **amended:** keep `planner.params`, `solve(params=)` on every planner and `solution.params`. A host planner solves at `p` as the same class on a copy of the problem (≈ 10 lines in the base). Drop the method and seed leaves of host planners only if R170 is reopened. Keep `guess=` (a `Trajectory` or a solution) on trajectory optimization | ≈ +27 over round 1 |
| 8 | Optimizer methods: drop `"trust-constr"`, `use_hessian`, `program_evaluator` | the maintainer's April prototypes (`82d9d1c2a`; `e2f4a9863`'s `"scipy_trust"`); `bb314769d` ("new Math Program") | A second-order SciPy method fed the objective Hessian by JAX; a derivative layer | `benchmarks/trajopt.py`, `benchmarks/optimization.py`; tutorial `core/07` (`program_evaluator`) | accretion; `use_hessian` gives Ipopt the objective's Hessian where the Lagrangian's is due (TODO: "Ipopt given the Lagrangian Hessian, not the objective's alone") | none needed | **confirmed.** Keep `gd`, `adam` (R149) and `l-bfgs` at every point; keep `callback=` on `Optimizer.solve` | +5 (`callback=`) |
| 9 | Keep `as_step_system` and `live_plot` | R149 (`ef698c634`, 2026-10-28); the trajectory-optimization live plot from the April prototype (`demo_trajopt_live_plot.py`); pyro's `dynamic_plot` | Convergence read as a step system; watching a solve | teaching `trajopt_cartpole_collocation_jax.py`, `showcase` (`solve(live_plot=True)`); teaching `pid_autotuning_animation.py`, `pid_autotuning_origram.py` (the program `live_plot`) | real reason | none needed | **confirmed.** A simpler shape: the trajectory-optimization live plot as a callback of the program live plot (one live plot) | as round 1 (≈ −30 if merged, estimated) |

## 3. One section per proposal

### 3.1 The planner's MPC interface: fold `compile()` into the planner (amended)

**What the history says.** R148 (recovered from `docs/reviews/2026-10-27-core-vision-decisions.md`, deleted in `573acfffb`) reads:

> "a planner is a description, and `planner.compile()` gives its pure face, as `sys.compile()` gives `ev.step` / `ev.rollout` and `problem.compile(dt=)` gives `transition`".

It was reached over several rounds: the maintainer's cases (an adaptive MPC fed estimated mass and friction, RRT and value iteration as replanners, a future discrete-time planner) and an independent reviewer. Then "the maintainer asked for the clean end state, built from scratch". R166 made it the architecture of record. The implementing commit (`6820389bf`) states the purity target: "`pv.solution(pv.solve())` reproduces `planner.solve()` number for number … `jax.vmap` over starts". The one-parameters model (rule 6) adds: "A tool snapshots at build; `tool.params` is what `params=None` runs on".

**What folding costs:**
- The fold breaks the ruled parallel with `sys.compile()` and `problem.compile()`, both of which round 1's own core and judge keep.
- It puts five non-textbook names (`solve_z`, `initial`, `shift`, `command`, `solution`) in every planner's `help()`, beside the verb `solve`.
- The prototype's methods read `self.problem.params` live, so a pure method then depends on mutable state, which the snapshot exists to avoid.

**What is accretion is the face's size.** `compiled.py` is 244 code lines with members only the MPC's delay compensation or the internals read: `predict_start`, `start_sensitivity`, `planned_trajectory`, `merged`, `optimizer_at`, `rows`, `problem_at`.

**Use outside tests:** `pv.solve` 11 times, `params` 5, `initial` 5, `n_z` 4, `solution`, `shift` and `command` 3 each, `predicts` and `predict_start` 2 each, and `prediction`, `pack` and `planned_trajectory` once each (tutorials 02 and 08, benchmarks, workbench).

**The simpler shape:** keep `planner.compile()` returning a small class with `n_z`, `params` (a snapshot), `initial`, `solve`, `shift`, `command`, `prediction`, `solution` and `pack`. That is about 110 lines against round 1's 80 for the fold. The saving round 1 counted comes from the trim, not from the fold.

**Pyro:** it has no counterpart.

### 3.2 Multiple shooting (amended: keep at the middle, about 30 lines)

**The sources:**
- **History:** the maintainer wrote it himself on 2026-04-28, with NumPy and JAX demos (`0a4fc40ea`).
- **ROADMAP §4.1 (the GRO860 checklist):** names `direct_collocation`, `multiple_shooting`, `single_shooting`.
- **ROADMAP §3:** credits "collocation, shooting, multiple shooting".
- **`consolidation.md` §6.4:** "keep: a leaf the roadmap names for GRO860".
- **The robotics notes** (`notes-robotique-udes/src/vehicle/planif_dyn.tex`): define single shooting, direct transcription, direct collocation (Hermite–Simpson) and multiple shooting.
- **dp-notes `trajectoire.tex`:** plans a section "Méthodes par gradient : tir et collocation".

**The test** (`test_multiple_shooting.py`). Multiple shooting is collocation's knots and objective with the defect `x_{k+1} − RK4(x_k, u_k, u_{k+1})`. Overriding one method of the prototype gives:

```
     today    19.55732818     True         50      3.84
 prototype    19.55734444     True         74      3.65
relative J difference: 8.313877469325882e-07
```

This is the cart-pole swing-up with 40 knots, JAX and SLSQP at `maxiter=500`. The override is about 30 code lines, against 110 today.

**A note for the maintainer.** The notes define multiple shooting with `m < n` segments over a finer input. minilink's is the case `m = n`: one RK4 step per knot interval, which is direct transcription with an RK4 defect. Name or document the difference if the course uses the notes' definition.

**At the hard cut:** dropping it is a ROADMAP §4.1 amendment, as check-1 said.

**Pyro:** it had collocation only, so it changes nothing here.

### 3.3 Write each transcription once on `xp` (confirmed)

**Why there are two bodies:** the order of building. The NumPy path came first. A JAX path "still narrower than the NumPy transcription" was added beside it in April 2026 (DESIGN at `0a4fc40ea`).

**The two bodies have drifted.** `consolidation.md` records it: "the NumPy shooting path adds bound rows that are always infinite on an unconstrained problem, the JAX path skips them". That drift is a defect the second body causes.

**The saving:** about 250 to 370 lines (check-1).

**Pyro:** pyro also kept two paths (`is_vectorized` and a loop), the same accretion in miniature.

### 3.4 Merge `penalize_failure` into `failure_cost` (rejected as stated)

**The history:**

| When | What |
| --- | --- |
| pyro | Its dynamic programming charged `cf.INF` (a cost-function attribute, 1e3) when a step left the sets: "TODO add option to customize this". |
| 2026-09 (`245eabb1f`) | minilink's first form: `exit_cost`. |
| R172 (2026-10-29) | Kept one switch, `infeasible_cost` (`True` meaning the bound, a number meaning that number). |
| 2026-10-29, the same day | The maintainer amended it (recorded in the run log of `d0eabf3fe` as "the amendments of the session"): "`penalize_failure: bool` (default off) and `failure_cost: float \| None` (`None`: the cost bound) replace `infeasible_cost`; `cost_bound` is always computed". |

The docstring today: "Value iteration and the learners always charge a failure this cost". The judge charges it only under `penalize_failure=True`.

**The case round 1 missed.** Teaching's `boat_parking_ppo.py` writes `PlanningProblem(..., failure_cost=INFEASIBLE_COST)` with no switch. Its PPO trains with a charge of 50, and `problem.evaluate(...)` prints the plain cost.

**The test** (`test_failure_switch.py`). On a pendulum with a law that leaves the box in 23 % of runs, the same line under the merged reading moves the judge's mean J from 16.68 to 27.93. Under round 1's merge, the teaching script's printed report would change with no error.

**The verdict.** Keep both keywords: about 10 lines, the maintainer's amendment, one teaching script. If one keyword is still wanted, it needs a new name so that old calls fail loudly, as check-2 asked for MPPI's `control_cost`. The alternative is R173's principle ("a tool may plan or train on a modified copy and says so"): the tools' stand-in becomes tool-internal, and `boat_parking_ppo` passes 50 to its planner. Either is the maintainer's decision.

**Pyro:** it supports the split. The tools' stand-in existed before any judge did.

### 3.5 Drop `criterion=` and `X0=` (amended for `criterion`, confirmed for `X0`)

**`criterion=`**
- It came with the stochastic problem (2026-09-10) and moved onto `PlanningProblem` by R143.
- No code passes it.
- The planned row for MPPI's stochastic branch reads `problem.criterion` (`"worst_case"` gives a CVaR over plant draws, S72). The later `RobustPlanningProblem` row pairs with it.
- The textbook places a risk-sensitive objective in the problem statement.
- **Verdict:** keep it at the middle (about 25 lines). At the hard cut, drop it, or put the reduction on `J.program(…, criterion=)` if S72 takes its own.

**`X0=`**
- R177 (2026-10-29, `0aff7c41d`) fixed a real defect: the start had two homes in the tree, and `problem.x_start = v` left them out of sync.
- It kept a start-constraint set independent of the evaluation law. Its use case: draw starts from a Gaussian while planners constrain the start to a box, i.e. trajectory optimization choosing its start in a region.
- Only tests use a region `X0`, and the MPC refuses one.
- The prototype keeps one home (`x0`), so the defect does not return.
- **Verdict:** confirmed, presented as reopening R177. Correct design.md: a law's support is not a usable start constraint (a Gaussian's is the whole space), and the prototype plans from the mean, which is what today's warning advises.

**Pyro:** it had neither keyword (`x_start` and `x_goal` attributes only).

### 3.6 Drop `StepPlanningProblem` (amended: one class, two constructors)

**The ruling.** R141 (2026-10-27): "The maintainer asked for one global picture that holds when a problem is natively discrete (a chess game, a cost of the index, no `dt`), as systems already have three kinds". It also says: "Why not one class: the step world is a sibling algebra (CONSTITUTION invariant 1)".

**What relies on the native case:**
- a test trains the RL planner on a native grid world through the step model;
- `test_step_problems` builds native problems;
- the v0.5 row "the Gymnasium view on the step problem's equations" reads the step problem's `transition`, failure rule and cost bound;
- GRO860 teaches dynamic programming in discrete time. The `grid_world` notebook does it by hand today; a native problem is where that work would land in the library.

**What is accretion.** "A problem on a clock" has three classes:

| Class | Code lines |
| --- | ---: |
| `StepPlanningProblem` | 334 |
| `StepModel` | 296 |
| `RolloutEnvironment` | 254 |

**The simpler shape that meets the ruling:**
- one class named `StepPlanningProblem` that is the step model;
- a native constructor on a `StepSystem` with a `StepCost`;
- `problem.discretize(dt)` returning the same class.

That is round 1's "`discretize` returns the step model" with the ruled name and a native constructor, about +40 lines (estimated). The environment is decided with SYNTHESIS §5.3, rule 5.

**Pyro:** its `discretizer.GridDynamicSystem` served dynamic programming only; it had no native step problem.

### 3.7 Drop the planner rebuild (amended: keep the verb shape, drop the machinery)

**The rulings:**
- **R148:** `planner.params` and `planner.solve(params=None, *, guess=None, …)`, "every number a plan depends on is a leaf, so it can be rebound, differentiated or swept".
- **R170:** one tree per planner, with `"method"` and `"seed"`.
- **The one-parameters rulings of 2026-11-05.** Ruling 1: `Planner.at` goes, and the problem at other numbers becomes "a private helper". Ruling 5: `PlanningSolution.params` records the tree. Ruling 6: complete trees.
- **CONSTITUTION §6:** "an explicit `params=...` override (the full nested tree, or `None` for the snapshot)".

**Round 1 overstates.** Its prototype keeps trajectory optimization's `params` and `solve(params=)`.

**What has no caller:** the host planners' rebuild, `62be382d9` (value iteration, tabular learning, LQR, RRT, RRT\*):
- `build_kwargs` and `rebuilt_on` on each planner;
- `given_numbers`, `laws_kept`;
- the "given, never derived" contract.

**The simpler shape:** a host planner's `solve(params=p)` solves the same class on a copy of the problem at `p`, about 10 lines in the base. The method leaves of host planners stay only while R170 stands.

**`guess=`.** Round 1 replaces it with a raw `z0`. The case is real:
- workbench's supervisor calls `planner.solve(params=numbers, guess=first)`;
- pyro's example `undercartpole_with_rrt_and_direct_colocation.py` calls `set_initial_trajectory_guest(rrt.traj)`;
- the robotics notes say "Cette solution peut ensuite servir d'estimation initiale … (comme la collocation directe)", with a Colab demo.

Keep `guess=` taking a `Trajectory` or a solution, resampled onto the knots (about 15 lines).

### 3.8 Optimizer methods (confirmed, with two additions)

**`"trust-constr"` and `use_hessian`:**
- They came from the maintainer's April prototypes: a JAX objective Hessian for SciPy's trust-region method, and the `"scipy_trust"` backend of `e2f4a9863`.
- Their only users are the benchmarks.
- Today `use_hessian` hands the objective's Hessian to Ipopt as its Hessian. TODO records that as a defect ("Ipopt given the Lagrangian Hessian, not the objective's alone").
- Dropping them designs nothing out; the TODO row carries the second-order future.

**`program_evaluator`:** a layer (430 lines across five files) whose one outside user is tutorial `core/07`. Replace it with two functions, as proposed.

**The two additions:**
1. **Keep `gd`, `adam` and `n_iterations` at every point.** This resolves check-1's inconsistency. They are R149's fixed-count solve, and they are now a hard requirement through `examples/pendulum_mpc_autotuning.py`. Other users: teaching `mpc_autotuning.py` and `pid_autotuning_origram.py`, workbench's supervisor drivers (`n_iterations=6`), tutorials 03, 05, 07 and 08. Keep `l-bfgs` too: jaxnet's `minirig_design` and teaching's `pendulum_sys_id`.
2. **Keep `callback=` on `Optimizer.solve`.** The prototype lacks it. Teaching's `pendulum_sys_id.py`, `optimization/optim_plot.py` and `pid_autotuning_origram.py` (through `live_plot`) pass it; pyro had `display_callback`.

### 3.9 Keep `as_step_system` and `live_plot` (confirmed)

**`as_step_system`:** R149's "iterates as a `Trajectory`" (`ef698c634`), and TODO's native-optimizer row.

**`live_plot`:**
- The trajectory-optimization version (`solve(live_plot=True)`, 48 lines) descends from the maintainer's April demo and from pyro's `dynamic_plot`, which pyro's GRO860 script `lqr_cartpole_traj.py` calls.
- Users: teaching `trajopt_cartpole_collocation_jax.py` and the `showcase`.
- There is a second live plot: the program `live_plot` in `planning/plotting.py`, used by two teaching auto-tuning scripts.
- **The simpler shape:** the trajectory-optimization one becomes that program live plot passed as a callback, so one live plot instead of two (about −30, estimated).

### 3.10 Cross-cutting notes for the synthesis

- **The hard cut moves.** `examples/pendulum_mpc_autotuning.py` (added 2026-12-03) needs single shooting, `adam` and `n_iterations` through the MPC block. Round 1's hard cut (collocation only) breaks it. Single shooting is about 37 lines in the prototype (middle 237, against 200 measured). Native descent is already in the prototype's `program.py`. Revised hard cut ≈ 1,960.
- **The website.** `projects/minilink.html` presents "Trajectory Optimization (direct collocation & shooting)", and `material.html` links "Trajectory optimization via rollout gradients" (single shooting by gradient). Single shooting is part of the maintainer's public framing.
- **The unconverged default.** Pyro's `maxiter` default was also 100, and its trajectory-optimization examples set `maxiter = 500` or `200`. This backs SYNTHESIS §5.1, decision 1.

## 4. What I could not verify

- **The Ipopt Hessian defect** is read from TODO and the code (`ipopt.py` passes `hess_J`); `cyipopt` is not installed here.
- **`boat_parking_ppo.py` was not run** (PPO training). Its lines were read, and the effect was shown on a small case of the same shape.
- **Not prototyped:** the trimmed compiled face, the merged `StepPlanningProblem` with a native constructor, a host planner's 10-line `solve(params=)`, and `guess=` on the prototype. Their line figures are estimates.
- **The MPC block** was not driven on a trimmed face.
- **Multiple shooting** was tested on one problem (the cart-pole swing-up, JAX) and not on NumPy.
- **The open-loop replays** of both multiple-shooting plans drift alike (x(T) ≈ [−0.023, 8.93, 0.04, 1.0], pendulum falling). That is the expected open-loop instability, not a comparison of plans.
- **The other repositories' branches.** Teaching and workbench are checked out on `claude/*` branches. Teaching's contains `dev-alex` with no extra commits; workbench was read in place without the same comparison. No branch was switched.
- **History.** R148, R141 and R177 were read from deleted review and plan docs recovered from git. The amendment of the failure keywords is quoted from the run log of `d0eabf3fe`, not from a ruling record of its own.

