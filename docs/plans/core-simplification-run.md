# The core simplification: plan of the overnight run

The maintainer ruled the core simplification one module at a time on 2026-12-07, after the
independent first pass ([core-simplification-review.md](core-simplification-review.md)) and
the clean-room proposal ([cleanroom/](cleanroom/README.md)). This document is the run's brief:
the rules, each ruling with what changes and what stays, the order, the gates and when to stop.
Its own steps are numbered `CS-0` to `CS-13`, one per decision.

The aim is the one the maintainer set: **simplify what grew layer by layer by accident; keep
every pattern chosen for a reason** (a teaching split, a backend split, a taste). Nothing here
rewrites the core from scratch.

## 1. The rules of the run (CS-0)

- **Scope:** internal restructures, plus only the public changes listed in §4. Any other public
  name, default or behaviour that would move is a stop (§6).
- **Numbers:** a restructure is byte-identical against the seeded baselines (AGENTS.md,
  "Behavior-preserving refactor runs"). Where a step says so, `rtol 1e-6` is the bar instead.
  Only the defect fixes (CS-1) and the intended fixes named in a step move a number, each with
  its own test.
- **No shim:** a removed name is removed, with its CHANGELOG entry; no deprecation alias.
- **One branch, one commit per step** (a step may take several commits when it says so), one
  pull request at the end, never merged by the run. Teaching edits go on a teaching branch of
  the same name.
- **jaxnet and workbench are not edited.** A break the run finds there is reported in the
  chat, never written in this repository.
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
| 1 | The swing-up stops infeasible at 100 iterations | Default `maxiter=500` for every caller |
| 2 | An open-loop plan is scored on its knot spacing | Scored on the problem's grid |
| 3 | `linearize(eps=)` is ignored under JAX | A given `eps` means central differences; `eps` defaults to `None` in all 28 signatures |
| 5 | The automatic RK4 on JAX breaks the backend-agreement gate | The automatic pick no longer switches to RK4 on JAX |
| 6 | Value iteration at the edge of the feasible set | The three fixes (textbook check against `dp.py`) |
| 7 | The Riccati sweep holds `A(t)` at the left sample | The sweep reads `A(t)` on the interval (textbook check) |
| 8 | MPPI's `control_cost` means "off" at 1 | Renamed `alpha`, today's numbers; the old name raises |
| 9 | RRT's `path_cost` is a duration | The path's cost |
| 10 | The GRO860 grid-world passes `backend="loop"` | The teaching notebook passes `method="loop"` (teaching branch) |
| 11 | `minimal=True` crashes on large models | Falls back to the raw realization with the existing warning |
| — | `BallSet.margin` has a NaN Jacobian at the centre: JAX trajectory optimization with a ball `X` fails at its first iteration from the zero guess | A norm whose gradient is 0 at the centre |

Defects 4 and 12 (the live game) are part of CS-7.

### CS-2: compile

- **Changes:**
  - One plan builder walks nested diagrams by path.
  - Two evaluators replace the nine: a flow evaluator (leaf, static, diagram) and a step
    evaluator (step, step diagram, sampled). There is one compile function.
  - The 16 internal reach-in methods are replaced by the small surface: `f`, `h`, `step`,
    `outputs`, `signals`, `jacobian`, `params`, `rollout(record=, running_cost=)` and
    `rollout_batch`. Thin forwarders keep the old reach-ins alive until CS-7, CS-10 and CS-12
    land, then leave.
  - `rollout(running_cost=g)` returns `C`, the cumulative `∫ g dt` per sample, with `C_0 = 0`.
  - `compile(flatten=)` is removed.
- **Stays:**
  - the interpreted `DiagramSystem.f`, the reference the compile is checked against;
  - `flatten_diagram` as a standalone tool;
  - the frozen form, `@compiled`, the probes, the wire Jacobians, the hold slots.
- **Bar:** byte-identical.

### CS-3: clocks, sampled systems and the plant

- **Changes:**
  - The plant wrapper (`kind="plant"`) and its rebuild helpers (`with_plant_steps`,
    `replace_plant`, `plant_steps_of`, and `diagram_on_clock` as the plant re-wrap) are removed.
    The loop finds its one plant by type and integrates it with the compile's, or the run
    verb's, `substeps` and `solver`.
  - `SampledDiagramSystem` caches its compile, cleared on rewiring, instead of compiling per
    `step` or `h` call.
  - Law and model become types under the `SampledSystem` base:
    - `DigitalSystem` is `block % dt`, and is also subclassed to write a law directly in
      discrete time. It replaces `NativeSampledSystem`, whose role is kept.
    - `DiscretizedSystem` is `plant.discretize(dt, solver=, substeps=)`, refinable, with
      `with_steps` on it.
  - The `kind=` keyword and `.kind` are removed; `isinstance` reads the type.
  - The tutorials `core/01` and `advanced/01` are edited to match.
- **Stays:** hold slots, multi-rate, `"exact"`, the joint `discretize(diagram)`, every grammar
  rule (DESIGN §3).
- **Bar:** byte-identical.

### CS-4: parameters

- **Changes:**
  - One tree walker replaces five, and the overlapping path helpers are merged.
  - The problem's `parts_view`, `sample_params`, `nominal_plant_params` and `drawn_paths` fold
    into its held tree.
- **Stays:** the whole contract of DESIGN §4: `ParamTree`, the own, held and delegated
  descriptors, assignment routing, the checks, the canonical tree and its digest.
- **Bar:** byte-identical, no public change.

### CS-5: wiring

- **Changes:** these are removed:
  - `resolve_standard_feedback` and `StandardFeedbackWiring` (only tests use them);
  - `remap_params_nested_to_flat` (it served `compile(flatten=)`);
  - `closed_loop`'s plant-wrap branch (with CS-3);
  - whatever CS-2's single plan makes redundant.
- **Stays:** the wiring layer and `closed_loop`.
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
    panel instead of stored on `last_debug`.
  - The unread `last_traj`, `last_solve_time_s` and `last_solve_ivp_solution` are dropped.
  - `solver_warnings=` is removed; the warnings stay on.
  - `game(max_steps=)` is removed; `tf=` stops a run.
  - CS-6's run logic lands here, and CS-2's forwarders for the clock runner end.
  - A headless live run (`renderer=None`) skips the step calibration and takes the accurate
    automatic step, so it is deterministic. The `"locked"` docstring says "reproducible on one
    machine".
  - Defect 12: in `"hold"` mode, a released key returns to the port's nominal value (own
    commit, own test).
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
  - The three evaluator classes merge into one compiled program with the same face
    (`objective`, `grad_J`, `hess_J`, `jac_h`, `jac_g`, `scipy_bounds`, `has_*`, `bind`,
    `merged`, `call`). `optimizer.program_evaluator` becomes `optimizer.compiled`.
  - One method table (method → adapter class, default settings) replaces `PRESETS`, `METHODS`
    and the `adapter_of` chain. The one-line helpers fold into `Optimizer`.
  - `FirstOrderOptimizer` keeps one loop (`lax.scan` for a fixed count, a host loop to
    tolerance) instead of four methods.
  - One Adam update serves programs and RL. RL keeps its `eps=1e-5` default, and
    `minilink.optimization.Adam` stays importable.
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
    NumPy program carries `(z, p)`, so the compiled face never rebuilds: `optimizer_at` and
    `problem_at` leave.
  - There is one defect function per transcription and one `constraints_of` for every set and
    role. It reads `optimizer.compiled`.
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
  - multiple shooting equals single shooting (to `1e-6` relative) on a free-end problem;
  - the three converge to one cost as `N` doubles.

### CS-10: the problem and the judge

- **Changes:**
  - `step_evaluation` is scored by `score_run`, so there is one judge. A flag says the running
    cost already holds the terminal `γᴺ h`.
  - The failure-charge resolvers fold into one `failure_charge(problem, horizon)` and one
    `cost_bound`.
  - The compiled faces route `planner.solve(params=)` through themselves.
  - The evaluator's loop helpers shrink with CS-2, CS-3 and CS-7.
- **Stays:**
  - the derived failure-cost default (a failure costs more than any finite run);
  - `planner.solve(params=)` on every planner, with `planner_at` as the host planners' route
    (DESIGN §4, `solution.params` replays);
  - the three problem layers, `ProblemEvaluator`, `criterion=`.
- **Bar:** byte-identical, no public change.

### CS-11: value iteration

- **Changes:**
  - One `pair_table(fn, grid, xp)` builds the stage-cost, terminal and successor tables. On JAX
    it is a chunked `vmap`; on NumPy it keeps the per-pair loop, so it stays byte-exact.
  - One table backup `Q = G + γ J(x⁺)` on `xp`.
  - Two JAX drivers (a `while` to tolerance, a `scan` for a fixed count) replace four.
  - One out-of-bound branch.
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

## 3. The order

The steps depend on each other in this order. A step that stops (§6) takes its dependents
with it; the others go on.

1. **Baselines.** Seeded captures of every branch the run touches, written to the scratchpad,
   run twice and compared with `cmp`.
2. **CS-1:** the defects, then the re-pinned baselines.
3. **CS-4:** parameters (the others read its walker).
4. **CS-2:** compile, with its forwarders.
5. **CS-3:** sampled systems and the plant. CS-5's plant-wrap branch goes with it.
6. **CS-5:** wiring.
7. **CS-6 and CS-7:** facades and simulation. CS-2's simulation forwarders leave.
8. **CS-8:** the optimizer.
9. **CS-9:** trajectory optimization.
10. **CS-10:** the judge. CS-2's remaining forwarders leave.
11. **CS-11:** value iteration.
12. **CS-12, then CS-13.**
13. **Docs:**
    - DESIGN for every changed contract (the compile, the sampled types, the optimizer);
    - CHANGELOG (§4);
    - KNOWN_ISSUES (the entries fixed);
    - TODO: the rows of §5, and the landed rows removed;
    - the teaching branch's edits.
14. **Review:** a review pass, then two independent reviewers (one for correctness, one for
    architecture against CONSTITUTION and RULES), then the final gates (§7) and the pull
    request.

## 4. The public changes (CHANGELOG)

| Old | New | Step |
| --- | --- | --- |
| optimizer `maxiter` default 100 | 500 | CS-1 |
| a given `eps` ignored under JAX; `eps` default a number | a given `eps` means central differences; default `None` | CS-1 |
| MPPI `control_cost=` | `alpha=` (the old name raises) | CS-1 |
| `compile(flatten=)` | `flatten_diagram(...)`, then `compile()` | CS-2 |
| `kind=`, `.kind` on sampled systems | the types `DigitalSystem`, `DiscretizedSystem` (`isinstance`) | CS-3 |
| `NativeSampledSystem` | a subclass of `DigitalSystem` | CS-3 |
| `with_plant_steps`, `replace_plant`, `plant_steps_of` | the run verb's `substeps=`, `solver=` | CS-3 |
| `resolve_standard_feedback`, `StandardFeedbackWiring`, `remap_params_nested_to_flat` | removed (no caller) | CS-5 |
| `solver_warnings=` | removed; the warnings stay on | CS-7 |
| `game(max_steps=)` | `game(tf=)` | CS-7 |
| `Simulator.last_traj`, `last_solve_time_s`, `last_solve_ivp_solution`, `last_debug` | removed; the verbose panel prints the counters | CS-7 |
| a released key in `"hold"` mode commands 0 | the port's nominal value | CS-7 |
| `optimizer.program_evaluator` | `optimizer.compiled` | CS-8 |

Fixed, with no change of API:
- the swing-up's feasibility;
- the open-loop score;
- the automatic RK4 on JAX;
- value iteration's edge cells;
- the Riccati `A(t)`;
- RRT's path cost;
- `minimal=True`;
- NumPy single shooting;
- the ball constraint on JAX;
- RRT's refusal;
- the deterministic headless live run.

## 5. The rows the run adds to TODO

- **A user's own optimizer adapter:** `Optimizer(method=)` accepts an `OptimizerBackend`
  instance.
- **[ask]** Drop the empty `"method": {}` from a host solver's tree?
- **Vectorized NumPy value-iteration tables:** about 2 to 2.6 times faster in four DP
  notebooks, with a check that the policy is unchanged on every DP notebook problem.
- **The stochastic backup:** an expectation over a disturbance in value iteration (the notes
  teach it).
- **One episode rule:** `Sys2Gym` as the stateful face of `RolloutEnvironment`, with
  `ProblemEnv` and `termination_is_reached` removed. It waits for teaching's decision on the
  Stable-Baselines3 notebooks at the end of the GRO860 term. Note: today `ProblemEnv` ignores
  parameter laws, disturbances and input-set failures.

## 6. When the run stops a step

A step stops, is left unlanded and is logged, and the run goes on with the steps that do not
depend on it, when:

- a byte-identical step moves a number, or an `rtol 1e-6` step moves beyond it;
- one of CS-8's five tracing tests fails, or a closed-loop gradient moves;
- the run is slower than `dev` beyond noise (alternated, repeated) and cannot be fixed in the
  step;
- a public name, default or behaviour outside §4 would change;
- a change to CONSTITUTION would be needed;
- a ruling reads two ways and the reading would change a public name.

Every other open choice takes the recommended option and is logged in §8 and the pull request.

## 7. The gates

- **After each commit:** ruff, the touched modules' tests, `test_vocabulary.py`, the baselines
  against their capture (`cmp`), and the touched demos and notebooks.
- **On the finished branch:**
  - the full `pytest -n auto`;
  - the demo-check bridge on its own;
  - the regression gates, full local;
  - the notebook checks in minilink and on the teaching branch;
  - the slow tests;
  - a speed comparison against `dev` on the compile, `Simulator`, trajectory optimization, MPC
    and value iteration (machine, median of N, warm).

## 8. Decisions taken during the run

(Filled in by the run.)
