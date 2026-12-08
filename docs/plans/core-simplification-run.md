# The core simplification: plan of the overnight run

The maintainer ruled the core simplification one module at a time on 2026-12-07, after the
independent first pass ([core-simplification-review.md](core-simplification-review.md)) and
the clean-room proposal ([cleanroom/](cleanroom/README.md)). Three independent reviews of this
plan followed (one as the maintainer would read it, one for consistency, one for further
simplification); their fixes are written in below and eight more rulings settled what they
raised. This document is the run's brief: the rules, each ruling with what changes and what
stays, the order, the gates and when to stop. Its own steps are numbered `CS-0` to `CS-13`,
one per decision.

The aim is the one the maintainer set: **simplify what grew layer by layer by accident; keep
every pattern chosen for a reason** (a teaching split, a backend split, a taste). Nothing here
rewrites the core from scratch.

## 1. The rules of the run (CS-0)

- **Scope:** internal restructures, plus only the public changes listed in §4. Any other public
  name, default or behaviour that would move is a stop (§6).
- **The conservative choice:** between two options the rulings did not discuss, the run takes
  the one that changes less existing code, and logs it in the morning checklist (§8).
- **Numbers:** a restructure is byte-identical against the seeded baselines (AGENTS.md,
  "Behavior-preserving refactor runs"). Where a step says so, `rtol 1e-6` is the bar instead.
  Only the defect fixes (CS-1) and the intended fixes named in a step move a number, each with
  its own test and its before and after listed in the commit.
- **Speed:** no long algorithm gets slower than `dev` (§7, the A/B check).
- **Every caller keeps working:** every minilink example and demo, every teaching demo, script
  and notebook, and every workbench demo works on the finished branches, with the callers of a
  renamed or removed name updated by the run. A break mid-run is fine; a break left at the end
  is a failure of the run.
- **No shim:** a removed name is removed, with its CHANGELOG entry; no deprecation alias.
- **One branch, one commit per step** (a step may take several commits when it says so), one
  pull request at the end, never merged by the run.
- **The other repositories:** teaching and workbench edits go on a branch of the same name,
  `core-simplification`, cut from their `dev`, never merged by the run. Workbench is private:
  its details stay in its own commits and in the chat, never in minilink or teaching. jaxnet
  is not reachable from the run; it is listed as unchecked in §8.
- **Sub-agents:** never more than two at a time.
- **Every run is headless** (`MINILINK_HEADLESS=1`); a live game runs with a short `tf`.
- **Math:** every step that touches an equation reads its diff next to
  `planning/dynamic_programming/dp.py` (RULES §5) and says so in its commit report.

## 2. The rulings

Each ruling lists what changes, what stays, and its numbers bar.

### CS-1: today's defects first

One commit per defect, each with the test that reproduces it on the base. The baselines are
re-pinned in a commit of their own after the defects land.

| # | Defect | Fix |
| --- | --- | --- |
| 1 | The swing-up stops infeasible at 100 iterations | `maxiter: 500` in the SLSQP preset only (100 is SciPy's own SLSQP default; L-BFGS and trust-constr keep their larger caps) |
| 2 | An open-loop plan is scored on its knot spacing | `problem.evaluate` replays a solution at `min(solution.dt, automatic step)`, for every solution that carries a `dt` (trajectory optimization's knots, value iteration's step); the pendulum comparison's J moves 41.22 → 42.18 |
| 3 | `linearize(eps=)` is ignored under JAX | A given `eps` means central differences; `eps` defaults to `None` (exact under JAX, central differences at `1e-6` otherwise) in all 28 signatures of the 11 library files; the Jacobian cache key accepts `None` |
| 5 | The automatic RK4 on JAX breaks the backend-agreement gate | The automatic pick no longer switches to RK4 on JAX |
| 6 | Value iteration at the edge of the feasible set | (i) the table and JAX backups are masked, `Q = where(admissible, G + γ J(x⁺), G)`, as the reference loop does (the loop is untouched); (ii) `clean_infeasible_set(tol=)` keeps its name, its default becomes relative, `1e-6·INF`, and flagged nodes keep the nominal action; (iii) `evaluate_policy` gets the same mask. Textbook check against `dp.py` |
| 7 | The Riccati sweep holds `A(t)` at the left sample | The sweep reads the interval mean `(A[k−1] + A[k]) / 2`, and the same for `B` (textbook check) |
| 8 | MPPI's `control_cost` means "off" at 1 | Renamed `alpha`, today's numbers, the tree key `params["method"]["alpha"]`; the old name raises a `TypeError` that names `alpha`. Callers: `examples/racecar_kinematic_mppi.py`, tutorial `core/08`'s table, the teaching scripts and notebook (teaching branch), the workbench caller (workbench branch) |
| 9 | RRT's `path_cost` is a duration | RRT and RRT* keep growing and rewiring on edge length; `record.path_cost` becomes `record.path_length`, and a new `record.cost` holds the problem's `∫ g dt` along the found path (`NaN` with no path or no running cost) |
| 10 | The grid-world notebook passes `backend="loop"` | The teaching notebook passes `method="loop"` (teaching branch); a KNOWN_ISSUES entry until then |
| 11 | `minimal=True` crashes on large models | Falls back to the raw realization with its own warning; the reproducer is a synthetic model |
| — | `BallSet.margin`, `Sphere.sdf` and `Box.sdf` have NaN gradients (at the centre; inside the box everywhere): JAX trajectory optimization with a ball `X` fails at its first iteration from the zero guess | One safe-norm helper (a double `where`) that the three use; one test per shape |

Defects 4 and 12 (the live game) are part of CS-7.

### CS-2: compile

- **Changes:**
  - One plan builder walks nested diagrams by path.
  - Two evaluators replace the nine: a flow evaluator (leaf, static, diagram) and a step
    evaluator (step, step diagram, sampled). There is one compile function.
  - The 16 internal reach-in methods are replaced by the small surface: `f`, `h`, `step`,
    `outputs`, `signals`, `jacobian`, `params`, `rollout(record=, running_cost=)`,
    `rollout_batch`, and a read-only layout (the state and output slices by path, the plant's
    path, each block's divisor) with the host runner's plant hook. Thin forwarders keep the old
    reach-ins alive until CS-7, CS-10 and CS-12 land, then leave; the commit carries a table of
    every forwarder caller and the step that moves it.
  - `substeps` and `solver` are compile arguments on a sampled loop and call arguments on the
    flow evaluator; the flow plan carries no clock fields.
  - `rollout(running_cost=g)` returns `C`, the cumulative `∫ g dt` per sample, with `C_0 = 0`.
  - `compile(flatten=)` is removed.
- **Stays:**
  - the interpreted `DiagramSystem.f`, the reference the compile is checked against;
  - `flatten_diagram` as a standalone tool, and `remap_params_nested_to_flat` beside it (the
    documented way to pass a nested params tree to a flattened diagram, DESIGN §5);
  - the frozen form, `@compiled`, the probes, the wire Jacobians, the hold slots;
  - **no cache:** a convenience call (`loop.step`, `loop.h`) compiles each time and sees every
    edit (DESIGN: "Minilink keeps no cache"); speed comes from a held `loop.compile()`.
- **Bar:** byte-identical.

### CS-3: clocks, sampled systems and the plant

- **Changes:**
  - The plant wrapper (`kind="plant"`) and its rebuild helpers (`with_plant_steps`,
    `replace_plant`, `plant_steps_of`) are removed, and `diagram_on_clock` loses its plant
    re-wrap (it stays: it is how `box % dt` works). The loop finds its one plant by type and
    integrates it with the compile's, or the run verb's, `substeps` and `solver`.
  - Law and model become types under the `SampledSystem` base, which is shared and not built
    directly:
    - `DigitalSystem` is `block % dt`: a law on the computer's clock.
    - `DiscretizedSystem` is `plant.discretize(dt, solver=, substeps=)`: a model of physics,
      refinable, with `with_steps` on it.
    - `NativeSampledSystem` stays, as a subclass of `DigitalSystem` (a law written directly in
      discrete time).
    - Both new types are exported in `minilink.core`.
  - The `kind=` keyword, `.kind` and `is_plant` are removed; `isinstance` reads the type, and
    `is_integrated` is `isinstance(s, DiscretizedSystem) and s.solver != "exact"`.
  - The library's three direct `SampledSystem(...)` calls (`analysis/discretization.py`,
    `core/system.py`, `planning/step_problems.py`) build the type they mean; `closed_loop`'s
    plant-wrap branch leaves.
  - **CONSTITUTION §6**, the maintainer's wording: "`sys % Δ` puts a block on the computer's
    clock: its numbers are `discretize(sys, Δ, solver="euler")`'s; its type says it is a law
    (`DigitalSystem`), not a model of physics (`DiscretizedSystem`)."
  - The tutorials `core/01` and `advanced/01` are edited to match.
- **Stays:** hold slots, multi-rate, `"exact"`, the joint `discretize(diagram)`, every grammar
  rule (DESIGN §3), no cache (CS-2).
- **Bar:** byte-identical.

### CS-4: parameters

- **Changes:**
  - One tree walker replaces five, and the overlapping path helpers are merged.
  - The problem's `parts_view` and `nominal_plant_params` fold into its held tree.
- **Stays:** the whole contract of DESIGN §4: `ParamTree`, the own, held and delegated
  descriptors, assignment routing, the checks, the canonical tree and its digest; and
  `problem.sample_params` and `drawn_paths` as methods (tutorials `core/02` and `core/05` use
  them).
- **Bar:** byte-identical, no public change.

### CS-5: wiring

- **Changes:** these are removed:
  - `resolve_standard_feedback` and `StandardFeedbackWiring` (only tests use them), with the
    stale DESIGN line that names them;
  - `closed_loop`'s plant-wrap branch (with CS-3);
  - whatever CS-2's single plan makes redundant.
- **Stays:** the wiring layer, `closed_loop`, `remap_params_nested_to_flat`.
- **Bar:** byte-identical, no public change.

### CS-6: the system facades

- **Changes:** `StepSimulation`'s run logic (`compute_rollout`, `compute_trajectory`, about
  200 lines) moves into the simulation package, on CS-2's surface. The facade branches for the
  plant wrapper leave with CS-3.
- **Stays:** the topic mixins, the explicit facade signatures (notebook help), the five linear
  classes including `LTISystem`, and `expose_state`.
- **Bar:** byte-identical, no public change.

### CS-7: simulation

- **Changes:**
  - One `u(t)` normaliser and one function per solver preset replace three solver classes with
    three entry points each. The solver's counters (`nfev`, …) are returned to the verbose
    panel instead of stored on `last_debug`; a failed SciPy solve still raises with SciPy's
    message.
  - The unread `last_traj`, `last_solve_time_s` and `last_solve_ivp_solution` are dropped.
  - `solver_warnings=` is removed from `Simulator` and `compute_trajectory`; the warnings stay
    on, and Python's warning filters silence them or turn them into errors. The tests use
    `pytest`'s filter; tutorial `core/01`'s signature table is edited.
  - `game(max_steps=)` is removed; `tf=` stops a run.
  - CS-6's run logic lands here, and CS-2's forwarders for the clock runner end.
  - A headless live run (`renderer=None`) skips the step calibration and takes the accurate
    automatic step, so it is deterministic. The `"locked"` docstring says "reproducible on one
    machine".
  - Defect 12, own commit and test: in `"hold"` mode the input sweeps from the port's nominal
    value to its bounds, `u = u₀ + d (u_max − u₀)` for `d > 0` and `u = u₀ + |d| (u_min − u₀)`
    for `d < 0`; a key is the full deflection, a released key or a centred stick gives `u₀`.
    The plane demo's comment ("release cuts power") is edited: release gives the trim thrust.
- **Stays:**
  - the presets `euler`, `rk4`, `scipy` and the automatic rule;
  - `port=`;
  - the discontinuity warnings;
  - `sync="locked"` and `"realtime"`;
  - the live calibration of the step when drawing;
  - `StaticSimulator` as its own class and root export (a static block through the same
    verb: a sine into a controller).
- **Bar:** byte-identical offline.

### CS-8: the optimizer

- **Changes:**
  - The three evaluator classes merge into one compiled program with the same face: every
    method read today (`objective`, `grad_J`, `hess_J`, `jac_h`, `jac_g`, `scipy_bounds`,
    `has_*`, `bind`, `merged`, `call`, `equality_residual`, `constraint_violations`, `n_h`,
    `warm`, …). `optimizer.program_evaluator` becomes `optimizer.compiled`; tutorial
    `core/07` and the benchmarks are edited.
  - One method table (method → adapter class, default settings) replaces `PRESETS`, `METHODS`
    and the `adapter_of` chain. The one-line helpers fold into `Optimizer`.
  - `FirstOrderOptimizer` keeps one loop (`lax.scan` for a fixed count, a host loop to
    tolerance) instead of four methods.
  - One Adam update serves programs and RL. RL keeps its `eps=1e-5` default, and its import
    path `minilink.optimization.optimizers.first_order.Adam` keeps working.
- **Stays:**
  - the adapter contract `OptimizerBackend` and its three subclasses (the extension point for
    any external solver);
  - every method, `trust-constr` and `use_hessian` included;
  - `options=`, `callback=`, `n_iterations`, the user's derivatives;
  - the params tree with `"method"` and the complete-tree rule;
  - `as_step_system`.
- **The invariant:** a fixed-count native solve reads only its arguments (no bound state, no
  host conversion), so it traces under `jit`, `vmap` and `grad`, inside a closed loop with MPC.
- **Bar:** byte-identical. These five tests are a stop condition:
  - the fixed-count pure scan with a gradient;
  - the zero-delay MPC traced on a native planner;
  - the closed loop with MPC tuned by gradient;
  - no tracer reuse;
  - Adam's finite gradient.

  The parameter probe of the ruling (host and pure routes, `jit`, `vmap`, `grad` through a
  method number) is added as a test.

### CS-9: trajectory optimization

- **Changes:**
  - Each transcription is written once on `xp`, with the parameter tree on both backends. The
    NumPy program carries `(z, p)`, so the compiled face never rebuilds.
  - `solve(params=)` transcribes once and binds the tree on the host, so `callback`,
    `live_plot` and the record stay. `optimizer_at` leaves; `problem_at` stays for the
    read-backs.
  - There is one defect function per transcription and one `constraints_of` for every set and
    role. It reads `optimizer.compiled`.
  - The per-sample running cost is the one of `costs.py` (`per_sample`), not a copy.
- **Stays:**
  - all three transcriptions. Single shooting is the only unconstrained program, so it carries
    the differentiable MPC. DP-Notes defines all three.
  - the sets `X`, `U` (a box), `X0`, `Xf`; `t0`; the discount;
  - `callback`, `live_plot`, `record_history`, the record and its feasibility checks;
  - the compiled face.
- **Bar:**
  - JAX byte-identical.
  - NumPy collocation within `rtol 1e-6`.
  - NumPy single shooting moves to JAX's answer: it is the intended fix, with its test, and
    its KNOWN_ISSUES entry is deleted.
- **New tests:**
  - NumPy equals JAX for each transcription;
  - multiple shooting equals single shooting (to `1e-5` relative) on a free-end problem;
  - the three converge to one cost as `N` doubles, with the gap bounded.

### CS-10: the problem and the judge

- **Changes:**
  - `step_evaluation` is scored by `score_run`, so there is one judge. A flag says the running
    cost already holds the terminal `γᴺ h`. If that is not byte-identical, the bar is
    `rtol 1e-12` and the step says so.
  - The failure-charge resolvers fold into one `failure_charge(problem, horizon)` and one
    `cost_bound`.
  - The compiled faces route `planner.solve(params=)` through themselves.
  - The evaluator's loop helpers shrink with CS-2, CS-3 and CS-7.
- **Stays:**
  - the derived failure-cost default (a failure costs more than any finite run);
  - `planner.solve(params=)` on every planner, with `planner_at` as the host planners' route
    (DESIGN §4, `solution.params` replays);
  - the three problem layers, `ProblemEvaluator`, `criterion=`.
- **Bar:** byte-identical, no public change (defect 2 lands in CS-1).

### CS-11: value iteration

- **Changes:**
  - One `pair_table(fn, grid, xp)` builds the stage-cost, terminal and successor tables. On JAX
    it is a chunked `vmap`; on NumPy it keeps the per-pair loop, so it stays byte-exact.
  - One table backup on `xp`, masked as CS-1's defect 6 fixed it:
    `Q = where(admissible, G + γ J(x⁺), G)`.
  - Two JAX drivers (a `while` to tolerance, a `scan` for a fixed count) replace four.
  - One out-of-bound branch.
  - The stage cost keeps one form, `stage_cost_law`: the `_at(x, u, t)` twins and the grid's
    unused `stage_cost` leave (internal names, no caller in tests or examples).
- **Stays:** `backward_step_loop` untouched (RULES §5's reference), and every option
  (`method=`, `backend=`, `precompute`, `interpolation`, `keep_stages`, `verbose`,
  `record_history`, a callable `out_of_bound_cost`).
- **Bar:** byte-identical.

### CS-12: the other planners

- **Changes:**
  - `LQRPlanner` uses `control.lqr_gain` instead of its own copy (byte-identical).
  - RRT refuses a state-dependent input set with a clear `TypeError`, as trajectory
    optimization does. This needs a test, after the `AttributeError` is reproduced first.
- **Stays:** MPPI, the two compiled faces, the MPC block, RRT and RRT*, the Gymnasium bridge
  as is.
- **Bar:** byte-identical.

### CS-13: pedagogical scope

- **Changes:** none, apart from three new tests: `FieldTerminalCost`, `ConcatenatedFeatures`,
  `Dubins` (each untested today).
- **Stays:** everything: the RL algorithms (SAC included), tabular learning, `approximation.py`,
  Dubins, the fields, the set and cost algebra.

### The review pass: exact duplicates

Byte-identical, internal names only:
- `IntersectionSet` and `IntersectionInputSet` share a small mixin (`of`, `param_parts`, `dim`,
  `bounding_box`); both classes stay.
- `costs.unique_term_id` is `assembly.unique_id`; `distributions.require_one_counter_draw` is
  `sets.require_one_sample`; the `solver_info` property pair is written once.
- The display triple (`__str__`, `__repr__`, `_repr_pretty_`) copied in eight base classes
  becomes one mixin.

## 3. The order

The steps depend on each other in this order. A step that stops (§6) takes its dependents
with it; the others go on. Every finished step is pushed at once.

1. **Baselines, on `dev`:**
   - the seeded accuracy capture (§7), run twice and compared with `cmp`;
   - the A/B speed check of `dev` against itself, which measures the noise;
   - the full `pytest -n auto`, the minilink demos and examples, the teaching notebooks and
     scripts, the workbench demos: what already fails on `dev` is recorded, and is not the
     run's.
2. **CS-1:** the defects, then the re-pinned baselines.
3. **CS-4:** parameters (the others read its walker).
4. **CS-2:** compile, with its forwarders.
5. **CS-3:** sampled systems and the plant. CS-5's plant-wrap branch goes with it.
6. **CS-5:** wiring. Then the mid-run gates (§7).
7. **CS-6 and CS-7:** facades and simulation. CS-2's simulation forwarders leave.
8. **CS-8:** the optimizer.
9. **CS-9:** trajectory optimization.
10. **CS-10:** the judge. CS-2's remaining forwarders leave.
11. **CS-11:** value iteration.
12. **CS-12, then CS-13.**
13. **The callers in the other repositories:** the teaching and workbench branches updated for
    every renamed or removed name.
14. **Docs:**
    - DESIGN for every changed contract (the compile, the sampled types, the optimizer);
    - CONSTITUTION §6 (with CS-3);
    - CHANGELOG (§4);
    - KNOWN_ISSUES (the entries fixed);
    - TODO: the rows of §5, and the landed rows removed.
15. **Review:** a review pass (with its exact duplicates, §2), then two independent reviewers
    run together (one for correctness, one for architecture against CONSTITUTION and RULES),
    then the final gates (§7) and the pull request.

## 4. The public changes (CHANGELOG)

| Old | New | Step |
| --- | --- | --- |
| SLSQP's `maxiter` 100 | 500 (the SLSQP preset only) | CS-1 |
| a given `eps` ignored under JAX; `eps` default a number | a given `eps` means central differences; default `None` | CS-1 |
| MPPI `control_cost=`, `params["method"]["control_cost"]` | `alpha=`, `params["method"]["alpha"]` (the old name raises) | CS-1 |
| `clean_infeasible_set(tol=1.0)`, an absolute margin | `tol=1e-6`, relative to `INF`; flagged nodes keep the nominal action | CS-1 |
| `problem.evaluate(solution)` on the solution's step | on `min(solution.dt, automatic step)` | CS-1 |
| RRT `record.path_cost` | `record.path_length`; `record.cost` is the problem's `∫ g dt` | CS-1 |
| `compile(flatten=)` | `flatten_diagram(...)`, then `compile()` | CS-2 |
| `SampledSystem(source, dt, kind=...)` | `DigitalSystem` (`block % dt`), `DiscretizedSystem` (`plant.discretize(dt)`) | CS-3 |
| `kind=`, `.kind`, `is_plant` on sampled systems | `isinstance` on the two types | CS-3 |
| `NativeSampledSystem` | a subclass of `DigitalSystem` | CS-3 |
| `with_plant_steps`, `replace_plant`, `plant_steps_of` | the run verb's `substeps=`, `solver=` | CS-3 |
| `resolve_standard_feedback`, `StandardFeedbackWiring` | removed (no caller) | CS-5 |
| `solver_warnings=` | removed; the warnings stay on (Python's warning filters) | CS-7 |
| `game(max_steps=)` | `game(tf=)` | CS-7 |
| `Simulator.last_traj`, `last_solve_time_s`, `last_solve_ivp_solution`, `last_debug` | removed; the verbose panel prints the counters | CS-7 |
| `"hold"` mode: a released key or a centred stick commands 0 | the port's nominal value; the stick sweeps from it to the bounds | CS-7 |
| `optimizer.program_evaluator` | `optimizer.compiled` | CS-8 |

Fixed, with no change of API:
- the swing-up's feasibility;
- the automatic RK4 on JAX;
- value iteration's edge cells;
- the Riccati `A(t)`;
- `minimal=True`;
- NumPy single shooting;
- the NaN gradients of the ball, the sphere and the box on JAX;
- RRT's refusal;
- the deterministic headless live run.

## 5. The rows the run adds to TODO

- **A user's own optimizer adapter:** `Optimizer(method=)` accepts an `OptimizerBackend`
  instance.
- **[ask]** Drop the empty `"method": {}` from a host solver's tree?
- **[ask]** Rename `NativeSampledSystem`, now a subclass of `DigitalSystem`?
- **Vectorized NumPy value-iteration tables:** about 2 to 2.6 times faster in four DP
  notebooks, with a check that the policy is unchanged on every DP notebook problem.
- **The stochastic backup:** an expectation over a disturbance in value iteration (the notes
  teach it).
- **One episode rule:** `Sys2Gym` as the stateful face of `RolloutEnvironment`, with
  `ProblemEnv` and `termination_is_reached` removed, and MPPI's own discounted episode scan
  folded in. It waits for teaching's decision on the Stable-Baselines3 notebooks. Note: today
  `ProblemEnv` ignores parameter laws, disturbances and input-set failures.
- **The discounted cost in one home:** `∫ e^{−ρ(t−t₀)} g dt + e^{−ρT} h` on samples is written
  three times (`CostFunction.integrate` with `Trajectory.with_cost`, the transcription's
  `trajectory_cost`, `score_run`'s terminal term), with two trapezoid forms; the rate closure
  twice. Agrees to `rtol 1e-6`, not to the bit.
- **`StepModel(problem, dt)` as `StepModel(discretize_problem(problem, dt))`:** one branch;
  first decide whether `discretize_problem` accepts the disturbance sources the RL environment
  uses.
- **[ask]** One mechanical base class: `MechanicalSystem` as a subclass of
  `GeneralizedMechanicalSystem` (six identical methods, about −130 lines); the course notes'
  `H(q)` against `M(q)`.
- **[ask]** One rule for how `dt` meets a horizon: four rules today (`steps_of` refuses a `dt`
  that does not divide, `dt_grid` shortens the last step, `batch_time_grid` rounds and can take
  a longer step than asked, against DESIGN's ceiling, the transcription takes `N`).
- **One field-figure path in the planning plots:** `cost_to_go_panel` and `cost_to_go_surface`
  against the DP plots, and `plot_control_law` defined three times.
- **One Gaussian log-density and entropy** for `GaussianPolicy`, `GaussianHead` and
  `SquashedGaussianHead` (the squash jitter differs, so RL curves move).

## 6. When the run stops a step

A step stops, is left unlanded and is logged, and the run goes on with the steps that do not
depend on it, when:

- a byte-identical step moves a number, or an `rtol` step moves beyond its bar;
- one of CS-8's five tracing tests fails, or a closed-loop gradient moves;
- the A/B check finds it slower than `dev` beyond the stop rule (§7) and it cannot be fixed in
  the step;
- a public name, default or behaviour outside §4 would change;
- a change to CONSTITUTION beyond the wording in CS-3 would be needed;
- a ruling reads two ways and the reading would change a public name.

A red test on `dev` is recorded and does not stop the run. Every other open choice takes the
conservative option (§1) and goes in the morning checklist (§8) and the pull request.

## 7. The gates

**Accuracy: the seeded capture.** Before the first edit, a script captures, with fixed seeds
and without timing fields, every long algorithm the run touches:
- simulation on NumPy and JAX, and `rollout_batch`;
- MPC traced in a JAX closed loop, and MPC on the host with NumPy;
- MPPI;
- the three transcriptions on NumPy and on JAX;
- value iteration: the NumPy table, JAX, and the loop;
- LQR and the time-varying LQR;
- RRT and RRT*;
- `problem.evaluate` on a block, a loop and a planner's answer;
- PPO and SAC: a short seeded training with a fixed number of updates, its final weights and
  return;
- the optimizer's methods, native and SciPy.

JAX captures run with x64 on, in two separate processes. After every step the capture is
byte-identical (`cmp`), except the numbers a ruling moves, each listed.

**Speed: the A/B check against `dev`.** The same algorithms, timed on a `dev` checkout and on
the branch, alternating the two, median of 7, warm (a compiled call) and cold (the first call,
JAX compilation included). The noise is measured first, `dev` against itself. **Stop rule:**
more than 5 % slower warm, or 10 % slower cold, confirmed on a repeat. The check runs after
each heavy step (CS-2, CS-3, CS-7, CS-8, CS-9, CS-11) and on the finished branch. Both scripts
are committed under `benchmarks/manual/`.

**After each commit:** ruff, the touched modules' tests, `test_vocabulary.py`, the accuracy
capture (`cmp`), and the touched demos and notebooks.

**Mid-run, after CS-5:** the full `pytest -n auto` and the regression gates with the CI flags.

**On the finished branch:**
- the full `pytest -n auto`, and the demo-check bridge on its own;
- the slow tests;
- the regression gates, full local;
- every minilink demo and example, and the notebook checks;
- the teaching branch: its notebooks and scripts;
- the workbench branch: its demos;
- the A/B speed check and the accuracy capture.

## 8. Decisions taken during the run: the morning checklist

### 8.1 Decisions that wait for the maintainer

Each one was left on the conservative side; the branch works either way.

1. **The judge's replay step** (defect 2, reverted). Scoring a plan on the finer of its own step
   and the automatic one makes a plant that declares no time constant score on 1e-4 s: an RRT
   path on the holonomic robot went from 0.034 s to 15 s to score, for J 94.195 → 93.897. On the
   pendulum swing-up it does what it should (J 439.7 → 393.7). Options: (a) the ruling as is;
   (b) the finer step only when the loop declares a finite time constant; (c) the plan's step,
   as on `dev`. Recommended: (b). No TODO row tracks it yet.
2. **A non-finite step run's margins.** Scoring a step run through `score_run` keeps every
   finite run byte-identical; a diverging run's margins move (feasibility −inf → 3.0,
   reachability −inf → 1.0), because `score_run` takes them on zeros. Not applied; the patch is
   kept by the run.
3. **Multiple shooting's row order on NumPy.** One order on both backends deletes a
   backend branch (RULES 5.2) but moves NumPy plans by up to 5e-5 relative (J by 8e-11, the
   same 23 iterations). Not applied.
4. **The flow plan's walk by path.** Walking nested flow diagrams by path, as the step plan
   does, renames the internal signal keys (`box:out` → `box/inner:port`) that linearization,
   `record=`, the live plot and the wire Jacobians read. Not done.
5. **RRT and a state-dependent input set.** The ruled `TypeError` does not reproduce: RRT
   checks `u ∈ U(x)` on purpose and two tests build it on such a set. Which failure was meant?
   The root-only result's `ValueError` (KNOWN_ISSUES) may be it.
6. **RRT's record field** is `J`, the path's full cost on the problem (terminal cost included),
   as every planner's `J`; the ruling said `cost`, the running cost alone.
7. **One rollout on both evaluators**: `rollout(..., record=, running_cost=, dense=)`; the step
   evaluator has four entry points today (`rollout`, `rollout_dense`, `cost_rollout`,
   `rollout_with_cost`) in another argument order.
8. **`pair_table`** (seven parameters, a callback whose arity depends on `nodes=`) replaces
   dp.py's explicit node and pair loops: split it into a node table and a pair table, or let
   the NumPy path show its loop again.
9. **Smaller names and scope:** `costs.stage_cost_at` kept (public: `c()` and tutorial core/04
   use it); `RealtimeSimulator(max_steps=)` and `.last_traj` kept (only `game()` and
   `Simulator` were ruled); the intersections' identical `__init__` not merged;
   `compile_program_evaluator` could fold into the class; `DigitalSystem` still displays as
   `Discretized(...)`; a plant on a finer base clock than its own is now accepted (was refused).
10. **The review pass's proposals** (each changes a public name or behaviour):
    - remove `StepEvaluator.rollout_with_cost` (its one caller passes `signals=True`; call
      `cost_rollout` directly);
    - the default `record="plant"` finds the plant by the id `"plant"` (the simulation facade,
      `FlowEvaluator.layout.plant`), the step plan by its type: a hand-built loop with its plant
      under another id records nothing by default;
    - one `{substeps, solver}` builder for the planning evaluator and the step runs (they
      disagree on `"rk4"`);
    - `_USER_SOLVER_MODES`, imported by planning and a test, as a public `SOLVER_PRESETS`;
    - remove `MathematicalProgramEvaluator.call` (no caller) and keep `vector` alone of the
      three decision-vector methods;
    - the shooting read-back on the program's own rollout (about −50 lines; NumPy bits may move);
    - `reconstruct_result(params=)` and `decision_bounds(boxes_only=False)`, unused options;
    - `transcribe(dynamics=)` is `f(x, u, t, plant)`, `reconstruct_result(dynamics=)` is
      `(x, u, t)`: one keyword, two meanings;
    - one loop-or-scan helper in core for the three (`iterate`, the transcription's `scan` and
      `knot_map`, the first-order loop);
    - `assembly.unique_id`, an alias of `costs.unique_term_id`.
11. **The graphics package** was outside the run. An independent read-only review first, then
    rulings, then its own run?

### 8.2 Choices taken during the run

- The defects' numbers moved as ruled; the seeded capture was re-pinned after them, and every
  later step is byte-identical to that pin, except where a line below says so.
- Value iteration's cleanup at the relative tolerance flags fewer nodes on a discounted
  problem (a node leaving after one step costs g + γ INF, just under INF): 60 → 41 on the
  double integrator. Pass `tol` to flag them.
- JAX value iteration and the loop agree at the edge of the feasible set to 3e-11 relative,
  not to the bit; the test uses `rtol=1e-9`.
- `linearize(method="jax", eps=...)` still differentiates exactly; only `"auto"` switches to
  central differences when `eps` is given.
- MPPI's old keyword raises a `TypeError` that names `alpha=`.
- The step evaluator keeps `rollout_with_cost`: a sampled loop's score needs each tick's signal
  buffer from the cost run's own pass. The flow evaluator's is removed.
- `failure_charge` replaces two helpers; `failure_cost_and_bound` stays (tests call it).
- The NumPy compiled program reads the program's defaults as given (the cast made the
  pendulum's `f` about 25 % slower per call). NumPy collocation lowers only true boxes to the
  decision bounds, as JAX does.
- NumPy single shooting is fixed: on the power-limited cart, J 8.0 at a solver failure after
  1 iteration → 4.9103 in 21, as on JAX.
- The guarded norm of the ball, sphere and box gives `linalg.norm`'s value to the last bit
  (the independent review found one bit's difference steering a NumPy collocation solve).
- `compile()` refuses `substeps=` and `solver=` outside a sampled diagram, as the old compile
  did.
- The Bellman backup is written in the body of the table step and of the JAX backup
  (RULES 5.3).
- The parameter helpers take a few µs more on small trees (one walker builds a list).
- The optimizer step ran beside the compile step (disjoint packages).
- `ipopt` is not installable in the cloud container; its capture cases are skipped.

### 8.3 Logged for later (no public change)

The independent architecture review's fixes that keep names but are larger than a review
pass: one loop-or-scan helper for the three (`iterate`, the transcription's `scan`, the
first-order loop); the program evaluator's three decision-vector helpers and its unused
`call`; the shooting read-back's two extra RK4 rollouts; the Euler and RK4 preset bodies; the
two builders of a sampled loop's `{substeps, solver}`; dp_jax's one-line forwarders; the
underscore names in touched code; another tool named as a reason in dp.py's older docstrings.
Pre-existing defects the correctness review found, the same on `dev`: a discretized plant's
`compute_trajectory(dt=)` shape error; JAX single shooting returning JAX arrays; value
iteration on a time-varying plant differing between NumPy and JAX; a continuous loop's
`record="all"` missing the plant's input; a JAX cost of shape (1,) reported as not traceable.

### 8.4 Verification

The seeded capture, at the final tip, against the pin taken after the defect fixes: twelve
cases identical; trajectory optimization and the planner comparison moved by the guarded norm's
return to `linalg.norm`'s bits (the commit before it reproduces the pin exactly). The costs move
by at most 5.5e-8 relative (single shooting), 8e-11 (multiple shooting); the largest relative
moves are on gradient entries near zero at the optimum. The final capture is the new pin.

- Lint, the full pytest and the demo-check bridge with the slow demos: pass.
- The slow tests: pass but the cart-pole swing-up flagship demo, past its 120 s under four
  parallel workers; it passes in the bridge run.
- The regression gates: every accuracy row passes. The speed rows miss the macOS baseline ×4
  on this cloud machine, the same rows on `dev` and the branch; alternated on the same
  machine, the two are within noise.
- The notebook checks and the demos: pass but `showcase_minilink` and
  `racecar_dynamic_mpc`, past their limits under load; alone, both pass on both sides
  (`racecar_dynamic_mpc` prints the same).
- The teaching branch: its notebooks as on `dev`; its scripts pass, four past their limit under
  load, three of them passing alone with the same answers as `dev`, the fourth past its limit
  on `dev` too.
- The workbench branch: checked and updated; its details are in its own commits.
- The full pytest on the final tip: pass (two workers; four workers lost the container twice).
- The speed check against `dev`, the two sides alternated on one cloud machine (four cores),
  each case's median over 5 to 9 rounds; the limits are 5 % warm and 10 % cold:
  - same speed: simulation, linearize, the traced MPC, MPPI, the racecar MPC, the optimizer,
    value iteration (444 → 447 s cold, 443 → 439 s warm), PPO, SAC;
  - **slower, confirmed on a repeat** (a stop of §7, not yet profiled):
    - NumPy trajectory optimization, the same iterations on both sides (17 and 23): direct
      collocation 0.481 → 0.509 s (+6 %), multiple shooting 1.913 → 2.125 s (+11 %), warm,
      median of 9 solves; the suspect is the program the two backends share running its
      JAX forms (the loop in place of `scan`, the `where` guards) on NumPy;
    - the sampled loops' first call: 0.43 → 0.55 s (+28 %); repeated calls the same;
    - the linear design's repeated calls: 1.41 → 1.51 s (+7 %);
  - the full trajectory-optimization case takes 15.6 → 23.9 s (+53 %): most of it is more
    work, the branch converging where `dev` stops (JAX collocation and multiple shooting
    infeasible after one iteration, single shooting at SLSQP's 100-iteration cap; 242 → 468
    iterations in all), the rest the slowdown above.
- The branch waits on these three slowdowns before its pull request: profile each, then fix
  or take them to the maintainer.
