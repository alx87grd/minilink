<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# The clean-room review, round 2: synthesis

**What this is:** the second round of the clean-room review, gathered into one document. Round 1 (cleanroom/SYNTHESIS.md) proposed what to drop, merge or simplify in each area of minilink, judged against a strict set of requirements: the examples and the two course lists. Round 2 asked, for each proposal, why the piece was built. It then asked whether the proposal is better because the piece is accretion, or worse because round 1 missed a real reason. Seven investigators each covered one batch (core in two parts, the cross-cutting rules with simulation, trajectory optimization, the other planners, control, graphics). This document draws their seven reports together.

**Where it sits:** between the clean-room review and the decisions (TODO §1.12). Nothing in the library changed.

**Files:** on `claude/cleanroom-run`, in `cleanroom/round2/`:
- the seven batches, each with its scripts and outputs: `core-1/`, `core-2/`, `rules-sim/`, `trajopt/`, `planners/`, `control/`, `graphics/`;
- this synthesis, in `synthesis/`:
  - `totals_r2.py` and `totals_r2.txt`: the revised totals, each delta named with its source;
  - `JOURNAL.md`.

**Sources weighed:**
- the seven batch reports;
- round 1's synthesis and its two checks;
- pyro (`dev-alex`, read only). I checked by grep each pyro fact a batch verdict rests on (§6).
- One disagreement between two batches, I checked against the git record myself (§5.3, rule 6).

I wrote no library mathematics, so the textbook check against `dp.py` does not apply. The planners batch read its finite-horizon extension beside `dp.py`.

---

## 1. In plain words

### 1.1 The count

| Batch | Proposals | Confirmed | Amended | Rejected |
| --- | ---: | ---: | ---: | ---: |
| Core, items 1 to 5 (compile, reference, sampled loop, parameters, running cost) | 5 | 2 | 3 | 0 |
| Core, items 6 to 11 (linear, facades, ports, operators, mechanical, blocks) | 11 | 4 | 7 | 0 |
| Cross-cutting rules and simulation | 17 | 8 | 9 | 0 |
| Planning problem and trajectory optimization | 9 | 3 | 5 | 1 |
| Other planners | 7 | 3 | 3 | 1 |
| Control and analysis | 14 | 5 | 6 | 3 |
| Graphics | 11 | 7 | 4 | 0 |
| **All** | **74** | **32** | **37** | **5** |

What the three verdicts mean:
- **Confirmed:** round 1's proposal stands, sometimes with a corrected reason.
- **Amended:** the direction stands, but a piece round 1 dropped comes back, usually smaller than today's.
- **Rejected:** today's piece stays.

The five rejections:
- dropping the finite-horizon value-iteration law;
- merging `penalize_failure` into `failure_cost`;
- dropping `minimal=`;
- merging `JointImpedance` into `Impedance`;
- dropping `IntegralImpedance`.

### 1.2 What it says about round 1

- **The direction holds.** Every layer round 1 named as a layer is confirmed as one:
  - the nine evaluator classes, the frozen compiled form and its large-leaf branch, `flatten=`, `kind=`, `NativeSampledSystem`;
  - the solver classes, `solver_warnings=`, the `last_*` records;
  - the second transcription body, `trust-constr` and `use_hessian`, the program-evaluator layer;
  - `approximation.py`, REINFORCE, actor-critic and UCB, Dubins, the k-d tree, the LQR planner's knobs;
  - the region of attraction's simulation method and `basin=`, `NeuralPolicy`'s display options, `modal_analysis`, `linearize_matrices`;
  - the Plotly animation renderer, the 3-D matplotlib animation, the diagram exporter interface, the MPC overlay classes.

  Round 2 found round 1 too timid in two places:
  - the stiff SciPy preset: keep `scipy` only;
  - `port=`: drop it at the middle point too.
- **Round 1 missed about 45 real reasons, and they fall into six families:**
  1. **Research use it never searched.** jaxnet appears in 17 of them: its rigid bodies on `GeneralizedMechanicalSystem`, its hand-wired sampled loop, `discretize(substeps=)`, `minimal=False`, the Meshcat pipelining, `Rod`, `render`, `renderer=None` on the live session, `l-bfgs`. Workbench appears in several more.
  2. **Rulings recorded only in deleted review or plan docs.** The shared-parameters rulings (2026-11-29), R141 (the step problem), R142 (the running cost), R147 (the host clock runner), R148 and R170 (the planner's parameters and compiled face), R63 (two impedance classes), R3 (the array twins), PP-D2/D5/D14 (the finite-horizon law), the maintainer's failure-keyword amendment (2026-10-29).
  3. **Defects the hard set never meets.** A Python `9.0` against a `np.float64` forced a 4 to 5 s retrace. A shared part gave `jax.grad` half its derivative. Value iteration ignored a finite horizon. SciPy's pole placement refuses a repeated pole with one input. The minimal realization crashes on large models.
  4. **The maintainer's own commits of 2026-12-03, after round 1's prototypes ran.** `examples/pendulum_mpc_autotuning.py` (single shooting, `adam`, `n_iterations`). The `poles` call in the drone flagship.
  5. **What the courses teach beyond the notebooks.**
     - The GRO501 guide's disturbance and noise specifications.
     - The robotics notes' body-frame form, two impedance laws and multiple shooting.
     - The GRO860 notes' `dp_exact`, and GRO860's `grid_world` engine exercise.
     - GRO501's own worked example with a double pole.
  6. **Pyro capabilities a course still runs on.** `JointPID` in GMC714's pendulum demo, the live RRT drawing, `show(q)`.
- **What the amendments put back is small, and often simpler than today's code.** Some examples:
  - the shared-part invariant in about 140 lines instead of `params.py`'s 510;
  - `GeneralizedMechanicalSystem` as a 13-line child class instead of 115 lines;
  - the finite-horizon law in about 34 lines instead of 130;
  - the planner's compiled face in about 110 lines instead of 244;
  - the JAX value-iteration engine in about 110 lines instead of about 580.

  Round 2 rarely says "keep today's code". It mostly says "keep the reason, in a smaller shape".

### 1.3 The lines

At the middle point the library moves from round 1's about **23,970 to 25,520** code lines to about **26,100 to 26,700**. That falls inside round 1's own range for "the middle, also keeping what a ruling or the roadmap names" (25,400 to 27,400).

- About 830 of the rise, at the low end only, is round 1's own decision 11 (keep reviewer B's blocks and math objects), which round 1's range had not applied to reviewer A's figures.
- The hard cut moves from about 20,100 to 21,200 to about **20,500 to 21,550**.
- The light trim does not move.

§4 has the table.

### 1.4 Where pyro changes a verdict

Pyro turns four verdicts into "keep":
- the value-iteration loop engine (pyro's reference engine);
- `IntegralImpedance` (pyro's `JointPID`, which GMC714 still runs);
- the live RRT drawing (pyro's default, `dyna_plot = True`);
- `sys.render` (pyro's `show(q)`).

It strengthens five more:
- `GeneralizedMechanicalSystem` (pyro's `rigidbody.py`);
- `guess=` (pyro seeds collocation with an RRT path);
- the trajectory-optimization `live_plot` (pyro's `dynamic_plot`);
- the split failure cost (pyro's `cf.INF`, "TODO add option to customize this");
- the swing-up's `maxiter` fix (pyro's default was also 100, and its examples raise it).

It explains three drops as inherited defaults or lineage, not needs:
- the released key returning to 0 (pyro's `sys2game`);
- the linear model in deviations (pyro's `linearize`, the source of the 6.27 rad defect);
- Dubins (pyro's UGV side project).

---

## 2. The table

Columns:
- **Origin:** a commit, a date, a ruling or a plan doc.
- **Users beyond the hard set:** T = teaching, W = workbench, J = jaxnet, tut = tutorials.
- **Class:** acc = accretion, real = a real reason, mixed = both.
- **Lines:** code lines; "≈" marks an estimate.

### Core

| Proposal | Origin | Reason it was built | Users beyond the hard set | Class | Test | Revised verdict | Lines |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1. One compiled evaluator | evaluator fold 2026-10-24; "Compile once" 2026-10-28 (`compile-once.md`) | one body per backend; no retrace on a number's type; frozen and parametric forms | J (`compile`, `rollout` under `grad`); T 3 scripts; W 2; tut 05, 06, 08 | mixed | `test_compile_forms.py`: today 2 traces in 7 calls; bare `jax.jit` 6; behind a 10-line boundary 1; frozen form gains nothing (18.8 µs both) | **confirmed, amended:** add the canonical boundary and a device snapshot; NumPy speed in budget; drop the frozen form and the large-leaf branch | ≈450–560 (round 1: 420–520) |
| 1b. Rollout families, 25 methods | `rollout_batch` 2026-11-24 | DESIGN parameters rule 4 (a tree of runs) | planning, MPPI, trajectory optimization, J | real / acc | none needed | confirmed: one `rollout`, `vmap` over one run axis | in 1 |
| 2. Interpreted reference evaluation | 2026-06 diagram tier; `flatten_diagram` 2026-10-25 | RULES 1.5 parity oracle; silently the run path of every nested diagram | every hand-nested diagram (J's rig and loops) | acc | `test_nested_reference.py`: a 1 s RK4 run makes 400 interpreted calls; NumPy 2.3× slower | **confirmed (a), corrected:** drop; compile walks nested diagrams by path; `flatten=` goes; reword RULES 1.5 | −≈320 |
| 3a. Plant integrated in the tick, no `kind="plant"` | loop grammar 624dde7fb, 2026-10-29 | split three meanings of one class | J `test_solvers.py` (hand-wired loop; the FEM net is the clocked block) | real reason, met by accretion | `test_jaxnet_sampled.py`: core A without a wrapper matches to 2.1e-14; today refuses the bare plant; core B cannot express it | **confirmed, amended:** a general hand-wired sampled diagram (core A), not core B's `@`-only class | as round 1 |
| 3b. Multi-rate | 6bb633faf, 2026-10-28 | two teaching scripts | tut advanced 01, W log | real | none needed | confirmed | in 3a |
| 3c. `kind=` | 624dde7fb | three meanings | J test | acc | as 3a | confirmed drop | −10 |
| 3d. `discretize(substeps=)` | SM-2, 2026-10-23 | a model integrated finely, recorded at its period | J `femnet_tow`, `getting_started` | real | read: core A Euler-steps any clocked continuous block | **amended:** keep `substeps`; a clocked block steps by its own solver | +5–10 |
| 3e. Exact hold | SM-2 | matrix-exponential step | GRO860 notes' candidate exercise; estimation plan (discrete Kalman) | mixed | none needed | **amended:** do not design out; a 15-line `(A_d, B_d)` function | ≈15–26 |
| 3f. `NativeSampledSystem` | 2026-10-28; orphaned 2026-10-29; signature ruled 2026-11-11 | the delayed MPC law | none | acc | none needed | confirmed drop (yours: you ruled its signature) | −72 |
| 4a. Parameter descriptors | shared-parameters series 2026-11-29; ruling 2026-12-01 | assignment writes in place | J `NetStep` expects sharing and gets a copy; W one file | acc if the ruling is reversed | read | **amended:** plain attributes, sharing by building on one dict; reverses the 2026-12-01 ruling (yours) | −75 |
| 4b. Shared part held once | the same series; DESIGN parameters rule 2 | three defects: an edit at one path, half a gradient, a family on one block | planning problem; W's MPC "seven friction ports" | **real** | `test_shared_part.py` on core A: ẍ = −3 (−4 due), grad −1/−1 (−2), family wrong; a 30-line boundary restores them | **amended:** keep the invariant (pytree registration, split-tree refusal, path helpers) | ≈130–150 (today 510) |
| 4c. Path helpers | the same series | name a number by path | `J.program(wrt=…)`, W 4 files | real | none needed | confirmed in core | in 4b |
| 5. Running cost integration | c3ffd6731; core-vision decision R142, 2026-10-27 | one J for judge, value iteration and learners, one plant evaluation a step | judge, value iteration, RL | mixed | `test_running_cost.py`: caller side matches to 6.5e-16 but costs 2,000 extra signal passes | **amended:** one `rate=` hook on core's rollout; six functions go | ≈15–25 in core |
| 6. Linear systems as one class | pyro `statespace.py`; ruling 11 (cc8a0b9e2); Q1 697446cf8 | the 6.27 rad defect | T `frequency_response`, `cartpole_lqr`; 2 tut; J `linearize` | mixed | `test_linear_one_class.py`: point-ignoring `f` ends at 6.13 rad; merged base and ruling-11 subclass byte-identical | **amended:** one `StateSpaceSystem` base plus `LinearizedSystem` subclass; drop `LTISystem`, `ConstantMatrices`, `OperatingPoint` | ≈270 (today 361) |
| 7. Facades | 322726530, 50bc746a3 | a verb only where it applies | `TestFacadeMixinMRO`; every `help()` | mixed | none needed | **amended:** one section of delegations per kind, on `System`, `DynamicSystem`, `StepSystem`; no mixins | ≈240 (today 1,082) |
| 8a. `expose_state` | a0108445c | keep a filter's `x` out of `@`'s roles | T 2, tut 1, W log | acc | none needed | confirmed drop, with a warning (§5.3, rule 1) | −≈40 |
| 8b. Default output dependencies | `add_output_port` default | an output reads nothing unless declared | 28 plant ports (T, W) | mixed | `count_output_dependencies.py`: 28 of 29 undeclared ports are on plants | **amended:** default by the system's kind, not the port's name | ±0 |
| 9i. Merge rule | a0108445c | `pid @ (sat >> plant)` keeps roles | one test; read by `traj.of("plant")`, camera, observer | mixed | `test_merge_rule_plant_box.py`: the prototype loses the role `plant` | **amended:** merge on the controller side; the plant side keeps `plant` | ±0 |
| 9ii. `closed_loop` `Sum` insertion, `True` inputs | 99dfd70f0, 2026-10-10 | load and noise sensitivity on a plant with no `d`, `n` | T `sensitivity_functions`; GRO501 guide specifications | **real** | `test_loop_disturbance_noise.py`: today `d→y = PS`, `n→y = −T` to 1.9e-15; prototype `KeyError` | **amended:** keep `sum_into` and the edge inputs | +≈30 |
| 9iii. Wider `y` | 9fcbf3729 | `PID @ pendulum` reads θ | T `frequency_response` teaches the `Demux` | real | none needed | confirmed as B, with a visible `Demux`; A's refusal rejected | +≈10 |
| 9iv. `Demux` or slicing | 46297c6f1 | a block the student sees | as 9iii | real | none needed | confirmed: `Demux` | ±0 |
| 9v. `autowire`, `expose` | ec283821c | wire by name | T, W, tut; the library's `lqg` box | real / convenience | none needed | confirmed at middle; hard cut rejected | ≈145 |
| 10. `GeneralizedMechanicalSystem` | pyro `rigidbody.py`; 63a36f597 | body-frame `q̇ = N(q) v` | **J** `RigidBody`, `Boat`, `Door`, `Gate`, `Aquarius`; T three boat scripts; robotics notes | **real** | `test_mechanical_child.py`: a 13-line child byte-identical on 5 bodies | **amended:** a child of `MechanicalSystem`; (b) rejected | ≈30 (today 115) |
| 11. Blocks and math objects | various (see §3) | see §3 | `Step` T 13, tut 5; `OutputField` W 3; field verbs all called | mostly real | none needed | **(a) confirmed, amended:** four field adapters as four types sharing a body; one shaping class per shape, one name | ≈1,550 |

### Cross-cutting rules and simulation

| Proposal | Origin | Reason it was built | Users beyond the hard set | Class | Test | Revised verdict | Lines |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Sim 1. Solver classes | 2026-04 backend plan | backend benchmark matrix | tests | acc | none needed | confirmed drop | −338 |
| Sim 2. SciPy presets | 2026-04 | benchmark matrix and truth | `test_suspension_car`, benchmarks | mixed | `test_presets.py`: the energy test passes on `scipy` and `rk4` | **amended to `scipy` only**; round 1's `scipy_stiff` rejected | −≈15 |
| Sim 3. `solver_warnings=` | b9f86f812 | the verbose panel | tests | acc | none needed | confirmed drop | as round 1 |
| Sim 4. `last_*` records | 2026-04; RULES 2.4 (bf8b21095) | callers kept working | benchmark reads `last_debug` | mixed | read | **amended:** drop three; keep `last_debug` (RULES 2.4 names it) | +≈10 |
| Sim 5. `StaticSimulator` | d09bde6c5 | static leaves lost `f` | tests | acc | `test_static_leaf.py`: the prototype records nothing; a 6-line fold matches today | **amended:** the no-state branch records every output | +6 |
| Sim 6. Host clock runner | 038c3c2e0; R147; `sampled-path.md` §8.3 | R147's cross-check; the "execution shell" | tests; the planned v0.5 realtime runner | mixed | `test_host_tick_seam.py`: a stand-in device through `next_from_signals(advance=)` matches (gap 0.0) | **amended:** the 59 lines may move; the per-tick seam stays in core; retiring the public cross-check reverses R147 (yours) | −59 library, +15 core |
| Sim 7. `u(t)` at RK4's stages | 732d4d9ab ruling | the textbook RK4 | tut 01 | real | none needed | confirmed keep | as round 1 |
| Sim 8. A constant `u`: one solve | 732d4d9ab | none of its own | `test_suspension_car` | acc | `test_constant_u.py`: 2.60 → 0.01 s; 48 → 0.04 s, inside tolerance | confirmed | as round 1 |
| Sim 9. `port=` | 2026-04 sketch | a general input mode | none | acc | none needed | confirmed; the middle drops it too | −≈15 |
| Sim 10. Live options | a556cf96b | pyro's game semantics; test bounds | **J** `headless.py` (`renderer=None`, `input=None`, `tf=`), `trawl_game` (`sim_dt=`) | mixed | read | **amended:** the drops stand; those four keywords stay at every point | +≈10 hard cut |
| Sim 11. Released key | pyro `sys2game` (`u[j] = 0.0`) | "natural for forces" | `Plane3D.__main__` | acc | `test_released_key.py`: today the plane falls 20 → 0.40 m; nominal holds 20.01 m | confirmed, stronger | 0 |
| Rule 1. One-value keyword | — | — | `renderer=` (3 values), `method=` (planned), `is_3d=` (4 examples, GRO501 C5.5, J ×5, W) | mixed | read | **amended:** the rule in §5.3 | 0 |
| Rule 2. Plotting code location | control, graphics reports | — | courses call `plot_*` methods; pyro had them on the system | real (verbs) / acc (imports) | none needed | confirmed in form: a method delegating to a plotting module | 0 |
| Rule 3. MPC overlays | 3d3f49d96, a1bb7344f | MPC trails | `mpc/viz.py` | acc | none needed | confirmed | as graphics |
| Rule 4. One Gaussian policy | 245eabb1f (heads), 1ef76f0c2 (block) | the v0.3 seeded stochastic policy; an unfinished merge | tests; DESIGN's RL contract | real | none needed | **amended:** one implementation; the block stays | ≈−80 |
| Rule 5. Rollout environment | 245eabb1f; R108, R171 | one owner of an episode's meaning | MPPI, RL, tabular | mixed | `test_mppi_exit_rule.py`: the exit rule cannot act on the racecar problem | **amended:** the meaning lives in the step model | per §5.3 |
| Rule 6. Names with no caller | 6a0a7cd6d (R3); d4cf33a8c | ruled twins; course gains | GRO501 `numpy_state_space` imports `lqr_gain`, `place_gain`, `kalman_gain` | mixed | search; record checked | **amended:** count courses and research first; gains stay at the root; the R3 twins are a ruling | control ≈−20 or 0 |

### The planning problem and trajectory optimization

| Proposal | Origin | Reason it was built | Users beyond the hard set | Class | Test | Revised verdict | Lines |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1. Fold `planner.compile()` | 6820389bf; R148, made the record by R166 | a planner's pure face, as `sys.compile()` | MPC; tut 02, 08; W supervisor; benchmarks | mixed | none needed | **amended:** keep the face as a separate object, trimmed | ≈110 (today 244) |
| 2. Multiple shooting | 0a4fc40ea, the maintainer, 2026-04-28 | ROADMAP §4.1, §3; robotics notes | none in code | real (roadmap, notes) | `test_multiple_shooting.py`: J matches to 8.3e-7 | **amended:** keep at middle (≈30) | ≈30 (today 110) |
| 3. One body on `xp` | April prototypes | build order | — | acc | ran on both backends in round 1 | confirmed | −250–370 |
| 4. Merge the failure keywords | pyro `cf.INF`; R172; the maintainer's amendment 2026-10-29 | the tools' finite stand-in versus the judge's report | T `boat_parking_ppo.py` (`failure_cost` alone); GRO860 2; T 1; tut 2; showcase | **real** | `test_failure_switch.py`: the judge's mean J moves 16.68 → 27.93 silently | **rejected** | keep ≈10 |
| 5a. `criterion=` | 245eabb1f; R143 | risk-sensitive objective | planned MPPI stochastic row; robust problem row | mixed | none needed | **amended:** keep at middle | +25 |
| 5b. `X0=` | R177 (0aff7c41d) | fixed two homes for the start | tests only | mixed | none needed | confirmed drop, as reopening R177 | as round 1 |
| 6. `StepPlanningProblem` | R141 | native discrete problems | tut 01, 04, 05, 06, 08; tests; v0.5 Gymnasium row | mixed | none run | **amended:** one class that is the step model, two constructors | ≈340 (today 630) |
| 7. Planner rebuild | R148, R170, 2026-11-05 rulings, CONSTITUTION §6 | every number a leaf | W supervisor; tut 02, 07, 08 | mixed | none needed | **amended:** keep `params`, `solve(params=)`, `solution.params`, `guess=`; drop the rebuild machinery | +≈27 |
| 8. Optimizer methods | April prototypes | second order; derivative layer | benchmarks; tut 07 | acc | none needed | confirmed; keep `gd`, `adam`, `n_iterations`, `l-bfgs` everywhere and `callback=` | +5 |
| 9. `as_step_system`, `live_plot` | R149; April demo; pyro `dynamic_plot` | convergence as stability; watching a solve | T 2 + showcase; T 2 auto-tuning | real | none needed | confirmed; one live plot (a callback) | ≈−30 |

### The other planners

| Proposal | Origin | Reason it was built | Users beyond the hard set | Class | Test | Revised verdict | Lines |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1a. Loop engine | 7e52312a7 ("pyro's reference") | pyro parity; the engine students compare | GRO860 `grid_world` exercise 2; ROADMAP "deliberate ladder" | real | `vi_engines.py`: 26.5 s a sweep against 14 ms | **rejected drop:** keep, written as the backup per node | ≈20 |
| 1b. JAX engine | 7e52312a7; `dp_speed` gate | speed; large grids | T 4-D cart-pole (the maintainer, kept 2026-11-18); T minimum time | mixed | 4-D: JAX 9 s and 6.4 GB; prototype extrapolated about 35 min and about 14 GB | **amended:** keep, cut to matrix-free read and `vmap` build | ≈110 (today ≈584 physical) |
| 2. Finite-horizon law | S63; PP-D2, D5, D14 | defect: finite T ignored; `dp_exact` | showcase; tests; GRO860 notes | **real** | `finite_horizon.py`: prototype 0.580 against 0.464 (LQR 0.431); a 24-line extension matches to 4.5e-13 | **rejected drop** | ≈34 (today ≈130 physical) |
| 3. `approximation.py` | d4cf33a8c | one notebook, deleted the next day | none | acc | none needed | confirmed delete | −≈110 |
| 4. Search, middle | `rrt-search.md`; pyro UGV | pyro's RRT, live tree | T `rrt_star_live.py` (kept 2026-12-02), 2 more; robotics notes | mixed | `rrt_nearest.py`: k-d tree 67.6 s against 25.6 s | **amended:** middle plus a live-drawing callback | +≈25–40 |
| 5. RL | 245eabb1f; cdef123a8 | ladder notebook (deleted) | website "PPO / SAC"; S50; tabular demo request; PP-D11 | mixed | none | **amended:** PPO plus options; REINFORCE, actor-critic, UCB go; tabular and SAC put to you | +250 / +260 if kept |
| 6. MPC block | 7a46d8a8b; PP-D7 | face contract; dual rate | T 3 + 7 overlays; W 2 | real | none needed | confirmed; two test-only helpers private | ≈270 |
| 7. LQR planner knobs | ad1dd34a7 | a mirror of `lqr()` | tests | acc | none needed | confirmed | ≈105 |

### Control and analysis

| Proposal | Origin | Reason it was built | Users beyond the hard set | Class | Test | Revised verdict | Lines |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1. Linearize first | 10fabe4b0 | uniform signature | tut `advanced_05` | acc | none needed | confirmed | ≈−160 |
| 2. z-domain | dropped 2026-10-17; R122, R175 | convergence is stability; digital PID poles | tut `advanced_01`; TODO §4; research | real (root locus and step in z: acc) | none needed | **amended:** keep, carried once; root locus and step in z go at middle | −≈30 |
| 3. `minimal=` | 752c9305d | the way out of cancellation | **J** `minirig_analysis`, `trawl_analysis` | **real** | `test_minimal_jaxnet.py`: today's default crashes (`LinAlgError`); `minimal=False` gives 276 poles; prototype loses half | **rejected drop;** fix the crash too | +≈10 |
| 4. One `TrajectoryFeedback` | 2026-09-15 | finite-horizon notebook; gain past the end | GRO860 `cartpole_lqr`; `LQRPlanner` | mixed | `test_one_trajectory_feedback.py`: 31.3 off past the horizon without the end gain | **amended:** one class with an optional gain past the end | +8 |
| 5. Merge `JointImpedance` | R63, 2026-10-23 | two laws, two classes | T 2; robotics notes; pyro `JointPD`/`EndEffectorPD` | **real** | none needed | **rejected** | +≈35 |
| 6. `IntegralImpedance` | 2026-06; 2026-10-15 rulings; ruling 9 | rate-measured PID | T 2 auto-tuning; pyro `JointPID` (GMC714 demo); planned robot PID | **real** | none needed | **rejected drop** | +62 |
| 7. `NeuralPolicy` options | 51c1379ac; 245eabb1f | UR5 showcase (removed) | `squash` set by SAC | acc / tied | none needed | **amended:** drop the display options; `squash` follows SAC | as round 1 |
| 8. Region of attraction extras | cf28ca49d, the maintainer | quadratic V's cost | none (demo folded 2026-11-25) | acc | none needed | confirmed; the TODO row and KNOWN_ISSUES entry go | as round 1 |
| 9. Sensitivity functions | c7ecb57b5 | GRO501 specifications | T notebook; planned `M_s`, `M_t` | real | none needed | confirmed | ≈50 |
| 10. Path-tracking laws | 6ec49761d, ruling 10 | racecar, vehicle control | T `driving/`, W; robotics notes' chapter; GMC714 week 1 | real | none needed | confirmed | as round 1 |
| 11. PID family | pyro one class; R1, R6 | one law per block | — | acc (flags) / real (four laws) | none needed | **amended:** four classes backed by R1, R6; `e_int_min`/`e_int_max` are yours | as round 1 |
| 12. Ackermann | fb2277811 | **defect:** SciPy refuses a repeated pole with one input | GRO501 worked exercise (−10, −10); T text; quiz | **real** | `test_place_repeated.py`: today K = [30, 96]; prototype `ValueError` | confirmed, real reason; keep at the hard cut | +15 hard cut |
| 13. Names with no user | ececd4b82 (`poles`); pyro modes | replace `eigvals(lin.A())` | **drone flagship since 2026-12-03** | real (`poles`), acc (others) | `test_drone_analysis.py`: prototype has no `poles`, and its `linearize` fails on the loop | **amended:** keep `poles`; drop `modal_analysis`, `linearize_matrices`; fix the prototype | +15 |
| 14. `lqr_gain_schedule` | d4cf33a8c | course cell | GRO860 `cartpole_lqr` imports it | real | none needed | **amended:** importable at every point | +5 |

### Graphics

| Proposal | Origin | Reason it was built | Users beyond the hard set | Class | Test | Revised verdict | Lines |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1. `FigureSpec`, Plotly static | 2026-05 (the maintainer); 5e3db71e7; f93f30ac0; ruling 2026-11-24 | hover in Colab | T `frequency_response` (14 calls), `sensitivity_functions` (4); J `minirig_analysis`; tut 2 | mixed | read at call sites | **amended:** keep `renderer="plotly"` on the line plots through a three-layer line description; fields on matplotlib | +≈200 over the middle |
| 2. Plotly animation | df0eb4458 | browser animation | tut 2; W commented | acc | none needed | confirmed drop (reopens the ruling's scope) | −633 |
| 3. Plotly live plot | d2d72efb6 | measured frame budget | 2 games, W | real | `test_live_plot.py`: 140 ms against 1.3 ms | confirmed, reason corrected | ≈120 |
| 4. Meshcat one pose per frame | 0f36c9107, dfd87742d | 98 round trips a frame | **J** trawl rig (524 frames) | mixed | `test_meshcat_live.py`: rig unpipelined 131 ms, today 66, pipelined 54 | **amended:** one pose per frame and keep pipelining; drop hand packing | +45 / −25 |
| 5. Layered frames | 2026-11-24 | measured speed | README and website GIFs | real | round 1 and check-2 | confirmed | 237 |
| 6. 3-D matplotlib | cbca510d2 (pyro port) | pyro's 3-D views | catalog `cartpole.py` main | mixed | `test_3d_matplotlib.py`: today's default view looks straight down | confirmed drop; catalog main to Meshcat | −≈130 |
| 7. One time-varying mechanism | 3d3f49d96, a1bb7344f | MPC horizon | W log | acc | none needed | confirmed | as round 1 |
| 8. Seven shapes | 2026-03 on | per-renderer classes | **J** `Rod` ×4 modules, `ExtrudedPolygon`; course `ode_simulation` | mixed | read: the bridge loses `Rod`'s radius | **amended:** add `Rod`, `ExtrudedPolygon` helpers | +≈10 |
| 9. Diagram look | 97caf6a23; ea2bfdb6e; ac451c7a6 | look; Mermaid backend (deleted) | J nested diagrams | real / acc | `test_nested_diagram.py`: 41 against 46 nodes | confirmed middle; dropping rerouting is a look choice (yours) | ≈160 |
| 10. `camera=` | 2026 | an explicit view | J ×5, `make_assets.py` ×4, showcase | real | prototype ignores it | confirmed; the callable form can go | 2 |
| 11. `sys.render` | 2b38196b8 (pyro `show`) | draw a state with no run | **J** `femnet_static`, `getting_started`, `headless.py` | real, simpler shape exists | `test_render_one_frame.py`: one-sample `animate` sends the same 1,111 commands | **amended:** keep as a facade over `animate`; `Animator.render_frame` goes | +5 |

---

## 3. Where round 1 missed a real reason

Each case below gives two lines of history, then what is kept. They are numbered so that §5 can point to them.

### Core

1. **The compiled forms' boundary.**
   - *History:* the compile-once audit (2026-10-28, `compile-once.md`) found a Python `9.0`, a `np.float64(9.0)` or an `int` each forced a 4 to 5 s retrace; `CompiledCall` was built to stop it. Core B's bare `jax.jit` retraces 6 times in 7 calls.
   - *Kept:* a ten-line canonical boundary (dtype and shape of each leaf, `t` as float64) and the snapshot put on the device once. The frozen form and large-leaf branch still go: they buy nothing measurable (18.8 µs both).
2. **The interpreted reference is a run path, not a test helper** (a correction; the drop stands).
   - *History:* the plan builds `StateOperation(f_func=sys.f)` per subsystem, so with the default `flatten=False` every nested diagram runs interpreted: 400 calls on a 1 s RK4 run, 2.3 times slower on NumPy.
   - *Kept:* nothing of it. The compile must walk nested diagrams by path, and `DiagramSystem.f` calls the compile.
3. **The hand-wired sampled loop.**
   - *History:* jaxnet builds a sampled diagram with `add_subsystem`/`connect`, where the clocked block is an implicit FEM net (`NetStep`) with its own port names. Today refuses a bare plant there, and core B's `@`-only class cannot express it.
   - *Kept:* core A's general wiring.
4. **`discretize(…, substeps=)`.**
   - *History:* jaxnet's `femnet_tow` and getting-started notebook run `discretize(rig, 0.1, solver="rk4", substeps=100)`: a 1 ms net recorded every 0.1 s (jaxnet 7407a03).
   - *Kept:* `substeps`, and a clocked continuous block stepped by its own solver (core A Euler-steps it).
5. **The exact hold.**
   - *History:* no caller, but the GRO860 notes list "discrétiser exactement (bloqueur d'ordre zéro) … comparer à Euler" as a candidate exercise, and the estimation plan builds the discrete Kalman filter on it.
   - *Kept:* a 15-line `(A_d, B_d)` function, or today's 26-line branch.
6. **The shared part held once.**
   - *History:* the shared-parameters series (2026-11-29, three designs compared) fixed three defects: an edit at one path, `jax.grad` returning half the derivative, a family moving one block. All three return on core A (ẍ = −3 for −4; grad −1/−1 for −2).
   - *Kept:* the pytree registration, a split-tree refusal and the path helpers, about 130 to 150 lines against 510.
7. **The running cost in one pass.**
   - *History:* the core-vision decision on the stage cost (2026-10-27) asks one J for judge, value iteration and learners, with one plant evaluation a step. The caller-side augmentation matches to 6.5e-16 but costs 2,000 extra signal passes on 500 RK4 steps.
   - *Kept:* one `rate=` hook on core's rollout.
8. **The linear class carries ruling 11.**
   - *History:* pyro's `linearize` returned a model in the deviations, and minilink carried that shape over until ruling 11 (2026-11-10) fixed the 6.27 rad defect. The point-ignoring prototype ends at 6.13 rad.
   - *Kept:* a `LinearizedSystem` subclass of the one base.
9. **The facades per kind.**
   - *History:* 322726530 (2026-07-09) put each verb only on the kinds it applies to; `TestFacadeMixinMRO` pins that a `Gain` has no `plot_phase_plane`.
   - *Kept:* the visibility, as one section per kind's class, with no mixins.
10. **The default output dependencies.**
    - *History:* 28 of the 29 ports that leave `dependencies` to its default are extra plant outputs. A default by port name would make them feedthroughs and report algebraic loops.
    - *Kept:* a default by the system's kind.
11. **The merge rule's plant role.**
    - *History:* a0108445c nests a plant box so `pid @ (sat >> plant)` keeps the role `plant`, which `traj.of`, the camera and the observer read. Core B's merge loses it.
    - *Kept:* the plant side keeps `plant`.
12. **`closed_loop`'s `Sum` insertion and `True` inputs.**
    - *History:* 99dfd70f0 built them with the sensitivity notebook. The GRO501 guide asks students to simulate their law under a force disturbance and a speed-measurement noise. The prototype raises `KeyError`.
    - *Kept:* `sum_into` and the edge inputs, about 30 lines.
13. **The first-channel rule with a visible `Demux`.**
    - *History:* 9fcbf3729 departed from pyro's refusal on purpose; teaching's `frequency_response` teaches the `Demux` that picks θ.
    - *Kept:* the rule, stated in `@`'s docstring. Core A's refusal is rejected.
14. **`GeneralizedMechanicalSystem`.**
    - *History:* pyro's `rigidbody.py`, ported 2026-05-11. jaxnet builds every rigid body on it, teaching has three boat-parking scripts (2026-12-03), and the robotics notes teach the body-frame form.
    - *Kept:* a 13-line child of `MechanicalSystem`, byte-identical on five bodies.
15. **Shaping classes and the four field adapters.**
    - *History:* "every number a parameter" (d0eabf3fe) makes the threshold a leaf the class holds. The four adapters are four textbook entries of a problem (X, U(x), g, h), all called.
    - *Kept:* one class per shape and one name; four types sharing one body.

### Simulation and the rules

16. **The host clock runner's seam.**
    - *History:* R147 makes `compute_trajectory(solver="scipy")` on a sampled loop the cross-check. `sampled-path.md` §8.3 names the host runner "the execution shell" for the v0.5 realtime and hardware-in-the-loop work, and neither core prototype keeps its seam.
    - *Kept:* a per-tick host entry with a pluggable plant advance, about 15 lines in core.
17. **The live session's headless keywords.**
    - *History:* jaxnet's `tests/headless.py` drives every live demo with `renderer=None, input=None, tf=`, and `trawl_game` passes `sim_dt=`.
    - *Kept:* all four, at every point.
18. **`Simulator.last_debug`.**
    - *History:* RULES 2.4 (2026-11-04) names it as an allowed diagnostic; `benchmarks/simulation.py` reads it for `nfev` and `njev`.
    - *Kept:* `last_debug` (about 10 lines), the other three records dropped.
19. **`GaussianPolicy`.**
    - *History:* 1ef76f0c2 (2026-10-28) built the v0.3 "seeded stochastic policy" and planned to move the RL heads onto it; the move never happened.
    - *Kept:* the block, with one implementation of the Gaussian's numbers.
20. **The three course gains at the root.**
    - *History:* GRO501's `numpy_state_space` (C5.1) imports `lqr_gain`, `place_gain` and `kalman_gain` from the root; TODO's root-list row counted only `examples/`.
    - *Kept:* the three at the root.
21. **The array twins.**
    - *History:* the twins are ruling R3 of 2026-10-15, recorded in 3eaac7f63 ("the matrices go to a named twin, as `lqr` / `lqr_gain`"). I checked this, because the rules batch read the commit message as symmetry.
    - *Kept:* the twins, unless you reverse R3.

### The planning problem and trajectory optimization

22. **The planner's compiled face.**
    - *History:* R148 (made the record by R166, 2026-10-28): "`planner.compile()` gives its pure face, as `sys.compile()` gives `ev.step`". Folding it puts five non-textbook names on every planner and makes pure methods read live state.
    - *Kept:* a separate face, trimmed from 244 to about 110 lines.
23. **Multiple shooting.**
    - *History:* the maintainer wrote it on 2026-04-28. ROADMAP §4.1 and §3 name it, and the robotics notes define it.
    - *Kept:* about 30 lines on the one collocation body (J within 8.3e-7).
24. **The two failure keywords.**
    - *History:* your amendment of 2026-10-29 split the tools' stand-in charge from the judge's report. Teaching's `boat_parking_ppo.py` passes `failure_cost` alone, and its report would move 16.68 → 27.93 silently under the merge.
    - *Kept:* both.
25. **`StepPlanningProblem`.**
    - *History:* R141 (2026-10-27) gave natively discrete problems a home ("a chess game, a cost of the index, no `dt`"). A test trains RL on a native grid world, and a v0.5 row reads the step problem's equations.
    - *Kept:* one class, two constructors.
26. **The planner's `params` verb shape.**
    - *History:* R148, R170, the one-parameters rulings of 2026-11-05 and CONSTITUTION §6. Round 1's own prototype keeps `solve(params=)`.
    - *Kept:* `planner.params`, `solve(params=)`, `solution.params`. The rebuild machinery is dropped.
27. **`guess=`.**
    - *History:* workbench's supervisor uses it. Pyro seeds collocation with an RRT path (`set_initial_trajectory_guest(rrt.traj)`), and the robotics notes teach the same.
    - *Kept:* `guess=` taking a `Trajectory` or a solution.
28. **`callback=` on `Optimizer.solve`.**
    - *History:* three teaching scripts pass it, and the program `live_plot` plugs into it; pyro had `display_callback`.
    - *Kept:* `callback=`, about 5 lines.
29. **Single shooting and native Adam at the hard cut.**
    - *History:* `examples/pendulum_mpc_autotuning.py` (955263b72, 2026-12-03) is now a hard requirement and uses both.
    - *Kept:* both, at every point.
30. **`criterion=`.**
    - *History:* the planned MPPI stochastic-branch row reads `problem.criterion`.
    - *Kept:* at the middle (or moved to `J.program`).

### The other planners

31. **The finite-horizon law.**
    - *History:* the improvement scan's trap (finite `tf` ignored), then PP-D2, D5 and D14 (2026-11-06); `dp_exact` is the GRO860 notes' first algorithm. The prototype gives 0.580 where the law gives 0.464 and LQR 0.431.
    - *Kept:* a 24-line extension plus about 10 lines of dispatch.
32. **The loop engine.**
    - *History:* "pyro's reference" engine (7e52312a7). GRO860 `grid_world`'s exercise 2 ("Switch the engine") and ROADMAP's "deliberate ladder" use it.
    - *Kept:* about 20 lines.
33. **The JAX engine's matrix-free read.**
    - *History:* the maintainer's 4-D cart-pole (written 2026-09-21, kept 2026-11-18) takes 9 s and 6.4 GB on JAX. The prototype's stored `P` extrapolates to about 35 min and 14 GB.
    - *Kept:* about 110 lines.
34. **The live search drawing.**
    - *History:* pyro draws its tree live by default (`dyna_plot = True`); `rrt_star_live.py` was kept by the maintainer on 2026-12-02.
    - *Kept:* a callback of about 25 to 40 lines in place of the 132-line class.
35. **SAC and tabular learning** (open, not settled).
    - *History:* the website's minilink page says "PPO / SAC", and TODO's SAC actor-step row presumes SAC. A tabular Q-learning demo is requested and awaits your pass, and PP-D11 shapes its table.
    - *Kept:* both put to you.

### Control

36. **`minimal=`.**
    - *History:* jaxnet's two analysis notebooks pass `minimal=False` ("the map keeps every mode"), and today's default crashes on the 276-state rig.
    - *Kept:* the keyword, with a fix for the crash.
37. **`JointImpedance` as its own class.**
    - *History:* R63 (2026-10-23) deleted exactly the merged form; GMC714 week 4 and the robotics notes teach the two laws apart.
    - *Kept:* both classes.
38. **`IntegralImpedance`.**
    - *History:* pyro's `JointPID`, which GMC714's pendulum demo still runs. Its signature is ruling 9, and the ledger calls it "one family".
    - *Kept:* 62 lines.
39. **Ackermann's formula.**
    - *History:* fb2277811 wrote it because SciPy refuses a pole repeated with one input. The prototype refuses GRO501's own critically damped exercise (−10, −10; K = [30, 96]).
    - *Kept:* at every point.
40. **`poles`.**
    - *History:* the maintainer put `poles(closed_loop, x_bar=hover)` into the drone flagship on 2026-12-03.
    - *Kept:* at every point. Also fix the prototype's `linearize` on a loop with no inputs.
41. **The gain past the end of a `TrajectoryFeedback`.**
    - *History:* `LQRPlanner` always sets `K_after`, and `after="stationary"` needs it (31.3 apart without it).
    - *Kept:* about 8 lines on the merged class.
42. **`squash`, `e_int_min`/`e_int_max`, `lqr_gain_schedule`, the z-domain:** each has a recorded reason.
    - *History:* `squash` is set by SAC. The integrator limits are in R1's grammar. `lqr_gain_schedule` is imported by GRO860's `cartpole_lqr`. The z-domain was revived by R122 and R175.
    - *Kept:* each goes with its owner's decision.

### Graphics

43. **Plotly on the line plots.**
    - *History:* the maintainer wrote "or "plotly" (hover; the one to use in Colab)" on 2026-09-07. GRO501's neighbouring notebooks `frequency_response` and `sensitivity_functions` teach it, and jaxnet copies the switch.
    - *Kept:* Plotly on the line plots, about +200 over the middle instead of round 1's +1,000 to 1,450.
44. **Meshcat pipelining.**
    - *History:* jaxnet draws its net as one rod per frame (524 frames); one pose per frame does not cut its messages. Without the pipelining the prototype is 131 ms a frame against today's 66.
    - *Kept:* the pipelined window (48 lines).
45. **`Rod`, `ExtrudedPolygon` and `sys.render`.**
    - *History:* jaxnet imports both shapes in five modules and draws equilibria with `render`; pyro's `show(q)` was the same verb.
    - *Kept:* two helper names and a thin `render` facade.

Also corrected without changing the verdict:
- the Plotly live plot's reason is a measured frame budget (140 ms against 1.3 ms), not "a third windowing loop";
- `camera=` has jaxnet and `make_assets.py` users.

---

## 4. The lines

Code lines, from `cleanroom/round2/synthesis/totals_r2.py`, with round 1's figures beside them. Every figure outside a prototype is an estimate.

| Area | Hard cut, round 1 | Hard cut, round 2 | Middle, round 1 | Middle, round 2 | Light trim |
| --- | ---: | ---: | ---: | ---: | ---: |
| Core | ≈ 2,070 – 3,170 | ≈ 2,290 – 3,340 | ≈ 2,950 – 4,500 | ≈ 4,330 – 4,890 | ≈ 7,000 – 8,000 (unchanged) |
| Simulation | ≈ 430 | ≈ 445 | ≈ 680 | ≈ 665 | ≈ 1,400 |
| Planning problem, trajectory optimization | ≈ 1,880 | ≈ 1,960 | ≈ 2,480 | ≈ 2,640 | ≈ 5,820 |
| Other planners | ≈ 1,390 | ≈ 1,415 | ≈ 2,380 | ≈ 2,580 (+250 tabular, +260 SAC if kept) | ≈ 5,370 |
| Control and analysis | ≈ 1,150 | ≈ 1,200 | ≈ 1,900 | ≈ 2,060 | ≈ 3,860 |
| Graphics | ≈ 1,350 | ≈ 1,350 | ≈ 1,750 | ≈ 2,010 | ≈ 6,500 |
| **Six areas** | ≈ 8,270 – 9,370 | **≈ 8,660 – 9,710** | ≈ 12,130 – 13,680 | **≈ 14,290 – 14,850** | ≈ 29,950 – 30,950 |
| **Library** (+11,843 outside) | ≈ 20,110 – 21,210 | **≈ 20,500 – 21,560** | ≈ 23,970 – 25,520 | **≈ 26,130 – 26,690** | ≈ 41,790 – 42,790 |

**What moves:**
- **Core, every point:**
  - the canonical boundary (+30);
  - the host seam (+15);
  - the `rate=` hook (+20);
  - `substeps` (+8);
  - the shared-part invariant (+100 to +150).
- **Core, middle:** the low end also takes reviewer B's blocks and math objects (round 1's decision 11 pick, which round 2 confirms; about +780 against A's own figures) and B's linear and mechanical figure. Then, on both ends:
  - the ruling-11 subclass (+70);
  - the mechanical child class (+30);
  - the per-kind facades (+20);
  - the `closed_loop` `Sum` insertion and visible `Demux` (+40);
  - the exact hold (+20);
  - the shared field-adapter body (+50).
- **Simulation:**
  - `scipy` only (−15) and `port=` dropped (−15) at the middle;
  - `last_debug` (+10) and the static branch records (+6);
  - the live keywords (+10) at the hard cut.
- **Trajectory optimization:**
  - hard cut: +80 (single shooting, native Adam);
  - middle: +160 (the face, multiple shooting, `criterion=`, the step problem, the verb shape and `guess=`, `callback=`, the failure keywords).
- **Planners:**
  - hard cut: the loop engine (+20), because a GRO860 course exercise uses it, and a loud refusal of a finite horizon (+5);
  - middle: the JAX engine (+110), the finite-horizon law (+34), the live-search callback (+32).
- **Control:** the control batch's own figures (`poles`, Ackermann, `IntegralImpedance`, `JointImpedance`, `minimal=`, the end gain; the root locus and step in z out).
- **Graphics, middle:** Plotly line plots (+200), pipelining (+45), `Rod` and `ExtrudedPolygon` (+10), `render` (+5).

**One booking to settle.** Round 1's trajectory-optimization middle kept today's evaluator plumbing for the running cost. Round 2 books the running cost once, in core's `rate=` hook, so the trajectory-optimization middle may fall by that plumbing. Its size was not measured, and the table does not subtract it.

---

## 5. The decisions as they now stand, in order

The order is round 1's:
1. today's defects (each moves a number, none needs a cut);
2. the core, because every area is rewritten on it;
3. the rules that cut across areas;
4. area by area.

Each decision gives its context, the options with their cost, and the pick. A number in parentheses, (§3, n), points to the history behind a decision.

### 5.1 Today's defects

1. **The swing-up does not converge at `maxiter=100`.**
   - Options: (a) default 500 (179 iterations, about 2 s); (b) leave it.
   - **Pick (a).** Pyro's default was also 100, and its examples raise it to 500 or 200.
2. **An open-loop plan is scored on its knot spacing** (2.3 % low).
   - Options: (a) the solution's step, capped by the automatic step; (b) today.
   - **Pick (a).**
3. **`linearize(eps=)` is ignored under JAX.** The GRO501 notebook `cartpole_dynamic_controller` passes `eps=0.01`.
   - Options: (a) refuse `eps` (breaks the notebook); (b) a given `eps` means finite differences; (c) a warning; (d) document today's behaviour.
   - **Pick (b)** (check-1).
4. **The live game's physics step depends on the machine.**
   - Options: (a) the automatic step, warning when a frame runs late; (b) today.
   - **Pick (a).** jaxnet's `trawl_game` passes `sim_dt=` and does not move.
5. **The automatic RK4 on JAX breaks gate 2.** **Pick:** drop it (a compliance fix). jaxnet always names `solver="rk4"`.
6. **Value iteration at the edge of the feasible set.** **Pick:** all three fixes (failure as a terminal `INF`, a relative cleanup tolerance, the cap on policy evaluation). Seven GRO860 heatmaps change at their edge cells.
7. **Where `A(t)` is held in the Riccati sweep.**
   - Options: (a) the interval's mean; (b) today.
   - **Pick (a).** The gains printed in two GRO860 notebooks change.
8. **MPPI's `control_cost` means "off" at 1.**
   - Options: (a) rename it `alpha` with today's numbers; (b) a weight under the same name; (c) a weight under a new name.
   - **Pick (a) or (c).** A silent flip under the same name is excluded.
9. **RRT's `path_cost` is a duration.**
   - Options: (a) the problem's cost everywhere; (b) report `∫ g dt` in the record, and keep path length as RRT\*'s rewiring criterion.
   - **Pick (b).** It keeps the RRT\* lesson ("the path shortens"), which round 2 keeps with the live search.
10. **GRO860 `grid_world`'s exercise passes `backend="loop"`, which the planner refuses.**
    - Round 2 keeps the loop engine, so the fix is the notebook's keyword (`method="loop"`), between terms.
    - Add the KNOWN_ISSUES entry now; it is still missing.
11. **New: `minimal=True` crashes on large models** (`LinAlgError` on jaxnet's 276-state rig: `minreal` forms `Aⁿ⁻¹B`).
    - Options: (a) a reduction that never forms `Aⁿ⁻¹B` (staircase); (b) fall back to the raw realization with the existing warning; (c) leave it.
    - **Pick (b) now:** a few lines, and no small-model number moves. (a) is for later, if wanted.
12. **New: `Plane3D`'s own game falls when the player lets go** (20 m → 0.40 m in 5 s), because a released key commands 0, not the trim thrust. Fixed by the simulation decision on the released key (§5.4).
13. **Documents to correct:**
    - In minilink (agent-managed):
      - `pyro-port-remaining.md` §5 still says "the z tier is not planned";
      - minilink's multiple shooting is the case `m = n` of the notes' definition; say so in its docstring and DESIGN.
    - Yours (teaching and notes):
      - teaching's `numpy_state_space` says SciPy's `place_poles` implements Ackermann (wrong);
      - dp-notes link `minilink/control/lqr.py`, a path that no longer exists.

### 5.2 The core

1. **One compiled evaluator for every kind of system.**
   - Context: today 2,438 lines (nine evaluator classes over three plans, per-method jitting, a frozen form). Every other area's prototype leans on the small surface.
   - Options: (a) one `Compiled` class and one rollout; (b) the split kept, two classes (≈1,500); (c) today.
   - Cost of (a):
     - the consumers are rewritten: planning, MPPI, trajectory optimization, the SciPy solver, three teaching scripts, two workbench files, tutorials 05, 06, 08;
     - jaxnet's `compute_internal_signals_dict` and `rollout(…, params)` under `grad`.
   - **Pick (a), amended.** The class keeps:
     - the canonical boundary and the device snapshot (§3, 1);
     - one `rollout` with `vmap` over one run axis;
     - the per-tick host seam (§3, 16);
     - the `rate=` hook (§3, 7);
     - today's NumPy speed (in-place buffers) as its budget;
     - gate 1's shape check, feedthrough probe and `super().__init__()` guard at every point.

     The frozen form and the large-leaf branch go. About 450 to 560 lines.
2. **The interpreted reference evaluation.**
   - Context: it is the run path of every nested diagram (§3, 2).
   - Options: (a) drop it, the compile walks nested diagrams by path, and `flatten=` goes; (b) keep it test-only, which moves a run path into the tests.
   - **Pick (a).**
     - `DiagramSystem.f` calls the compile, so a diagram stays a leaf to any tool.
     - RULES 1.5 is reworded to "parity against hand-written `f`s of known diagrams". That is a RULES change, so it is yours.
3. **The sampled loop.**
   - **Pick:**
     - multi-rate (b);
     - a general hand-wired sampled diagram (core A's shape, §3, 3);
     - the plant integrated inside the tick, with no wrapper and no `kind=`;
     - `discretize` keeps `solver=` and `substeps=`, and a clocked continuous block steps by its own solver (§3, 4);
     - the exact hold as a 15-line `(A_d, B_d)` function (§3, 5).
   - `NativeSampledSystem` goes (72 lines, no caller). You ruled its signature on 2026-11-11, so the drop is yours to confirm.
   - jaxnet's hand-wired test then needs no `kind="plant"`.
4. **Parameters.** Two decisions.
   - (i) **The shared part held once** (§3, 6).
     - Options: keep the invariant; or plain dicts with no invariant, which brings the three defects back.
     - **Pick: keep it**, as the pytree registration, a split-tree refusal and the path helpers (`lookup`, `with_leaf`, `checked`): about 140 lines against 510.
   - (ii) **The descriptors.**
     - Context: your ruling of 2026-12-01 says "an assignment declares numbers, never structure", so `obj.params = {...}` writes into the dict already held. That is about 75 lines of descriptors.
     - Options:
       - (a) reverse it to "an assignment rebinds; two objects share by being built on one dict or by an item write". jaxnet's `NetStep` (`self.params = net.params`, documented as "the net's own") then gets what it promises. One workbench file that reassigns `car.params` must be checked.
       - (b) keep the ruling and the descriptors.
     - **Pick (a).** It reverses your ruling, so it is your decision.
5. **Where the running cost is integrated.**
   - Context: the ruled math `c_k = ∫ e^{−ρτ} g dτ` is integrated beside the state in one pass (§3, 7). Today it is six functions in four modules.
   - Options:
     - (a) a block of the loop (core A): on the diagram and in `traj.of`;
     - (b) one `rate=` hook on core's rollout, continuous and sampled (≈15–25 lines; core B's own prototype has `cost_rate=`);
     - (c) the caller's side, which costs an extra signal pass per RK4 stage.
   - **Pick (b)**, booked once in core. (a) if you want the cost visible on the diagram.
6. **The linear systems.**
   - Options:
     - (a) one class with a stored point, as reviewer A wrote it: it brings back the 6.27 rad defect;
     - (b) one `StateSpaceSystem` base reading `params`, plus `LinearizedSystem` as ruling 11's subclass with `deviation_model()`; the step pair the same, with no period;
     - (c) today's five classes and two mixins.
   - **Pick (b)** (§3, 8), about 270 lines.
   - `LTISystem`, `ConstantMatrices` and `OperatingPoint` go. `LTISystem` is named in one teaching notebook and one tutorial.
7. **The facades.**
   - Options:
     - (a) one section of two-line delegations per kind (on `System`, `DynamicSystem`, `StepSystem`), keywords written out;
     - (b) every verb on `System`, refusing at its tool: verbs appear on kinds where they fail;
     - (c) thinned mixins.
   - **Pick (a)** (§3, 9). The sampled runner moves to `simulation/`.
8. **Ports.**
   - `expose_state` goes; the state is always readable as `x`, and DESIGN states the implicit port.
     - Callers: two teaching files, tutorial `core/01`, frozen workbench logs.
     - How it goes follows rule 1 (§5.3): a deprecation warning for one release, not silent acceptance.
   - Output dependencies default by the system's kind: `()` for a system with a state, `"all"` for a stateless block, plus the compile check (§3, 10).
9. **The operators and the loop.**
   - (i) **Merge rule:** merge on the controller side; the plant side keeps the role `plant` (§3, 11).
   - (ii) **`closed_loop` and `feedback`:** keep `feedback(L)`, `filter=`, the reference source, **and** the `Sum` insertion with `True` edge inputs (§3, 12).
   - (iii) **A wider `y`:** keep the first-channel rule with a visible `Demux`, and state it in `@`'s docstring. The refusal is rejected (§3, 13).
   - (iv) **`Demux`** rather than slicing in `connect`.
   - (v) **`autowire` and `expose`:** keep at the middle. The hard cut breaks a teaching script, workbench, a tutorial and the library's `lqg` box.
10. **`GeneralizedMechanicalSystem`.**
    - Options:
      - (a) an `N(q)` hook in `MechanicalSystem`: it writes `q̇ = N(q) v` on every pendulum page;
      - (b) drop it with `Boat2D` and `Plane3D`: it breaks jaxnet and three teaching scripts;
      - (c) a child class (the open TODO row).
    - **Pick (c)** (§3, 14), about 30 lines, `H` the one mass-matrix name.
    - jaxnet renames `def M` to `def H` in two files, and the boat scripts read `x2q`, unless the child keeps `M` and `x2qv` as aliases. That choice is yours.
11. **Blocks and math objects.**
    - **Pick (a):** reviewer B's middle, every standard block kept (`Step` in 13 teaching files, 5 tutorials). The hard cut is rejected.
    - Amended twice (§3, 15):
      - the four field adapters stay four types sharing one body (−≈40);
      - shaping keeps one class per shape, with one public name each.
    - `OutputField` and `IntersectionInputSet` stay. Merging the two intersection classes waits on merging `Set.margin` with `InputSet.margin`.
    - `SampledCost` and `StepCost` go with the step problem (§5.4).

### 5.3 The rules that cut across areas

1. **A keyword with one accepted value.**
   - **Pick, as the rule:**
     - keep a checked keyword where a second value exists, is ruled, or is planned in ROADMAP or TODO;
     - a keyword whose effect is gone leaves together with its callers, in one change between terms;
     - a keyword is never accepted silently.
   - Applications:
     - `renderer=` on the line plots keeps matplotlib, Plotly and `None`;
     - `method=` on the RL planner keeps `"ppo"`, with SAC open (§5.4);
     - `is_3d=` loses its effect once the 3-D matplotlib animation goes. Then either remove it with its callers between terms (4 examples, GRO501's `racecar_toward_mpc`, teaching, jaxnet ×5, workbench), or keep the 3-D matplotlib animation. Remove.
   - This rule overrides core-2's "accept `expose_state` silently for a release": a warning instead.
2. **Where plotting code lives.**
   - **Pick:** the verb stays a method on the object (courses call `planner.plot_cost_to_go`; pyro had the plots on the system class).
   - Its body is a delegation to a plotting module beside the math module, and math modules import graphics only lazily (RULES 5.27).
3. **The MPC overlays.** **Pick:** graphics' mechanism (`get_dynamic_geometry` returning plain lines), owned by graphics. About ten lines of logic survive.
4. **One Gaussian policy.**
   - **Pick:** one implementation of the Gaussian's numbers (`sample`, `log_prob`, `entropy` on `μ` and `log σ`).
   - `GaussianPolicy` stays as the v0.3 block, and the RL heads read the same numbers (§3, 19). About −80 lines.
5. **The rollout environment and the step problem.**
   - **Pick:** an episode's meaning lives in one place, the step model:
     - one `StepPlanningProblem` class with a native constructor and `problem.discretize(dt)`;
     - the exit rule and the failure charge written as costs;
     - the RL collector negates once.
   - The reward class and MPPI's double negation go.
   - Round 1's caution about MPPI's clearance does not bear on this: the racecar problem's `X` is the whole space. The clearance gap's cause is still unknown.
6. **Public names with no caller.**
   - **Pick, as the rule:** count the course notebooks, teaching, workbench and jaxnet before calling a name unused. A twin a course imports stays where it imports it; a ruled twin is the ruling's.
   - Applications:
     - `lqr_gain`, `place_gain` and `kalman_gain` stay at the root (§3, 20);
     - `controllability_matrix` and `observability_matrix` stay under R3 (§3, 21; checked against 3eaac7f63). Dropping them reverses R3 and saves about 20 lines; that is yours;
     - `luenberger_gain` belongs to the same arrays tier the 2026-10-15 record keeps, so it goes with that decision;
     - `linearize_matrices` and `modal_analysis` go;
     - `poles` stays.

### 5.4 Area by area

#### Simulation

1. **Solver classes:** remove them.
2. **SciPy presets:** `scipy` only.
   - Round 1's `scipy` plus `scipy_stiff` is rejected: no course teaches stiffness, and jaxnet handles its stiff net in the model.
   - `test_suspension_car` moves to `scipy` (it passes, with energy drift 1.1e-14).
   - The benchmark's truth becomes `rk4` at a fine `dt`, or its own `solve_ivp`.
3. **`solver_warnings=`:** drop it; give the warnings their own category.
4. **The `last_*` records:** drop `last_traj`, `last_solve_time_s` and `last_solve_ivp_solution`.
   - For `last_debug`, keep it (RULES 2.4 names it), or have the benchmark count `f` calls. **Pick:** keep.
5. **`StaticSimulator`:** fold it in as the no-state branch, which records every boundary output by default.
6. **The host clock runner.**
   - Options:
     - (a) keep the public cross-check `compute_trajectory(solver="scipy")` on a sampled loop (59 lines);
     - (b) move the 59 lines to the tests, which reverses R147's cross-check clause.
   - Either way, the seam stays in core (§3, 16).
   - **Pick (b).** The v0.5 runner is written fresh on the seam. Reversing R147 is yours.
7. **`u(t)` at RK4's stages:** keep.
8. **A constant `u`:** one solve (260 to 1,200 times faster, within tolerance).
9. **`port=`:** drop it at the middle too.
10. **Live options:**
    - drop `sync="realtime"`, `max_steps` and the base classes;
    - keep `renderer=None`, `input=None`, `tf=`, `sim_dt=`, `camera_axes` and a duck-typed `output=` at every point (§3, 17).
11. **A released key returns to the port's nominal value.** The plane demo's comment ("release cuts power") changes with it.

#### The planning problem and trajectory optimization

1. **The planner's compiled face.**
   - Options: (a) fold it into the planner's methods (five non-textbook names on every planner); (b) keep `planner.compile()` returning a small face object.
   - **Pick (b)** (§3, 22), trimmed to `n_z`, `params`, `initial`, `solve`, `shift`, `command`, `prediction`, `solution`, `pack`: about 110 lines.
2. **Transcriptions:** collocation and single shooting at every point (§3, 29).
   - Multiple shooting stays at the middle, about 30 lines (§3, 23).
   - Dropping it at the hard cut is a ROADMAP §4.1 amendment.
3. **Each transcription once on `xp`:** yes.
4. **The failure keywords.**
   - Options:
     - (a) keep both (≈10 lines);
     - (b) one keyword under a new name, so old calls fail loudly;
     - (c) R173's principle: the stand-in becomes tool-internal, and `boat_parking_ppo` passes its 50 to the planner.
   - **Pick (a)** (§3, 24).
5. **`criterion=`:** keep at the middle (or move it to `J.program`) (§3, 30).
   - **`X0=`:** drop. That reopens R177, whose defect cannot return with one home for the start; the prototype plans from the mean.
6. **The step problem:** one `StepPlanningProblem` class that is the step model, with two constructors (§3, 25). Decided with rule 5.
7. **The planner's parameters.**
   - Keep `planner.params`, `solve(params=)` on every planner, and `solution.params` (§3, 26).
   - A host planner solves at `p` as the same class on a copy of the problem (≈10 lines).
   - Drop `build_kwargs`, `rebuilt_on`, `given_numbers`, `laws_kept`.
   - The host planners' method and seed leaves stay while R170 stands.
   - Keep `guess=`, taking a `Trajectory` or a solution (§3, 27).
8. **Optimizer methods:**
   - drop `"trust-constr"`, `use_hessian` and `program_evaluator` (two functions instead);
   - keep `slsqp`, `l-bfgs`, `ipopt`, `gd`, `adam`, `n_iterations` and `callback=` at every point (§3, 28).
9. **`as_step_system` and `live_plot`:** keep. One live plot: trajectory optimization's becomes the program live plot passed as a callback.

#### The other planners

1. **Value-iteration engines.**
   - Options:
     - (a) one NumPy engine;
     - (b) NumPy plus JAX;
     - (c) three engines, each smaller.
   - **Pick (c)** (§3, 32 and 33):
     - one backup, `Q = where(ok, G + γ J_next, INF)`, with two readers of `J_next`: the stored sparse `P` on NumPy, and matrix-free `map_coordinates` on JAX with a `vmap` table build;
     - the loop engine as the same backup written out.
   - Round 1's §2.2 estimate (+400) becomes +130.
2. **The finite-horizon law:** keep it, in the 24-line shape plus its dispatch (§3, 31).
3. **`approximation.py`:** delete it. Re-point TODO's approximate dynamic programming row to `LinearApproximator` as a field.
4. **Search:**
   - keep RRT, RRT\*, the two extenders, `plot_tree`, `animate_search`, and a live-drawing callback (§3, 34);
   - drop Dubins, the k-d tree (2.6 times slower on the kept script), `metric.py` and `edge.py`.
   - `rrt_star_live.py` keeps working if the callback factory keeps the name `LiveSearchPlot`; otherwise it is a teaching edit (yours).
5. **Reinforcement learning:**
   - PPO with `features=`, `hidden=` and `log_std_init=`;
   - delete REINFORCE, actor-critic and UCB, and the options no call passes (`actor=`, `activation=`, `training_zone=`, `reward=`, `solver=`, `substeps=`, `n_envs=`).
   - **Two questions for you:**
     - **Tabular:** keep Q-learning, SARSA, Monte-Carlo and ε-greedy (≈250 lines) only on a yes to the pending GRO860 tabular demo.
     - **SAC** (≈260 lines): keep it if the website keeps "PPO / SAC"; otherwise delete it and edit the page and TODO's SAC row.
   - `squash` follows SAC.
6. **The MPC block:** keep its architecture. `mpc_plans_from_rollout` and `mpc_sampled_futures` become private.
7. **The LQR planner's knobs:** drop them. Sample `K(t)` on the solution's `dt`.

#### Control and analysis

1. **Linearize first, then analyse:** yes. DESIGN's "one calling pattern" row changes.
2. **The z-domain:** keep it, carried once. The root locus and step response in z go at the middle. Drop round 1's CONSTITUTION §5.3 citation.
3. **`minimal=`:** keep it (§3, 36), and fix the crash (§5.1, 11).
4. **One `TrajectoryFeedback`,** with an optional gain past the end (§3, 41).
5. **`JointImpedance` and `Impedance`:** two classes (§3, 37). Their shared error rule already exists.
6. **`IntegralImpedance`:** keep it (§3, 38).
7. **`NeuralPolicy`:** drop the set-point and target display options.
8. **The region of attraction:** drop `method="simulation"`, `basin=` and several regions. Their TODO row and KNOWN_ISSUES entry leave with them.
9. **Sensitivity functions:** four names on one loop computation.
10. **Path-tracking laws:** keep them outside the bare hard cut.
11. **The PID family:** four classes, each with its own equations (R1, R6).
    - `y_filt0` goes.
    - Dropping `e_int_min`/`e_int_max` contradicts R1's grammar; it is yours. Recommendation: drop them, since R5 makes the command clamp the anti-windup.
12. **Ackermann:** keep it at every point (§3, 39).
13. **`poles`:** keep it (§3, 40). Drop `modal_analysis` and `linearize_matrices`. The new design's `linearize` must handle a loop with no inputs.
14. **`lqr_gain_schedule`:** importable at every point, as the constant-dynamics case of the one sweep.

#### Graphics

1. **Static plots.**
   - Options:
     - (a) matplotlib only: breaks the interactive cells of two GRO501-neighbouring notebooks and jaxnet's switch;
     - (b) keep `renderer="plotly"` on the line plots (the four linear plots, Nyquist, `plot_trajectory`) through a three-layer line description (`Trace`, `RefLine`, `Note`), with field plots drawing matplotlib directly;
     - (c) today's seven-layer `FigureSpec`.
   - **Pick (b)** (§3, 43): about +200 over the middle.
2. **The Plotly animation renderer:** drop it (−633). This reopens the scope of your 2026-11-24 ruling, whose stated reason is the live plot.
3. **The Plotly live plot:** keep it, on the measured frame budget.
4. **Meshcat:** one pose per frame, and keep the pipelined window (§3, 44). Drop the hand packing.
5. **Layered matplotlib frames:** keep them.
6. **3-D matplotlib animation:** drop it. The catalog `cartpole.py` main moves to `renderer="meshcat"`, and pyro's open 3-D port rows target Meshcat. `is_3d=` follows rule 1.
7. **One mechanism for geometry that changes over time:** yes.
8. **Shapes:** seven shapes, plus helper names `Rod` (a `Cylinder` in 3-D), `ExtrudedPolygon` (a `Mesh`), `Arrow`, `point_pose`, `ground_line` and `spring_between` (§3, 45). Decide it with the v0.9 glyph/solid rename.
9. **The diagram:**
   - keep the port tables;
   - drop the exporter interface;
   - dropping the rerouting into nested diagrams (≈100 lines) undoes your own 2026-10-02 change, for 5 nodes in 41. That is a look choice, yours.
10. **`camera=`:** keep the constant form; the callable form goes.
11. **`sys.render`:** keep it as a facade over a one-sample `animate`; `Animator.render_frame` goes.

### 5.5 What has to land together (updated)

- **The single compiled class**, with:
  - its seam for the host runner;
  - its `rate=` hook;
  - simulation's fixed-step branch;
  - the judge, MPPI, trajectory optimization and the SciPy solver;
  - every evaluator-method caller.
- **The running cost:** one decision across core, the judge and trajectory optimization, booked once in core.
- **The step problem, the rollout environment, MPPI's rollout and RL's episodes:** one decision.
- **The MPC overlays:** graphics and the MPC block.
- **The Riccati sweep:** control's design verbs, the LQR planner and `lqr_gain_schedule`.
- **The SAC question:** SAC, `squash` and `method=`'s values.
- **Course edits between terms, in the same change as the cut:**
  - `grid_world`'s engine keyword;
  - MPPI's renamed `control_cost`;
  - `is_3d=` if it goes;
  - `LTISystem`'s name if it goes.
- **The GMC714 names stay frozen** through its term.
- **jaxnet** is never edited by this work, but the cut changes what it calls:
  - `def M` to `def H` (unless aliased);
  - `compute_internal_signals_dict`;
  - `rollout(…, params)`;
  - `kind="plant"` no longer needed;
  - `NetStep`'s sharing (decision 4(ii)).

  Its `dev` pins minilink `dev`, so it moves when `dev` moves.

---

## 6. Pyro, read for each proposal's history

Read only, branch `dev-alex`. I checked each fact below by grep; the batches read the modules in full.

| minilink piece | In pyro | Effect on the verdict |
| --- | --- | --- |
| `GeneralizedMechanicalSystem` | `dynamic/rigidbody.py:18`, sibling of `MechanicalSystem`, base of `Boat2D` and `DynamicBicycle` (through `RigidBody2D`) | supports keeping it (child class) |
| `IntegralImpedance` | `control/robotcontrollers.py:390` `JointPID`, used by `examples/courses/udes_gmc714/demo_simple_pendulum_multiple_controller_options.py` (P, PD, PID) and asimov | **changes it to keep** |
| Value-iteration loop engine | `planning/dynamicprogramming.py` `compute_backward_step` (the double loop) beside the look-up-table engine | **changes it to keep** |
| Failure charge | `Q[a] = self.cf.INF  # TODO add option to customize this` | supports the split keywords |
| Finite horizon | `DynamicProgramming(final_time=…)` kept per-step tables; one-table `LookUpTableController` | supports the law per stage |
| Live RRT | `randomtree.py:71` `dyna_plot = True`; `max_distance_compute` cap and TODO for nearest search | **changes the live drawing to keep**; the k-d tree's need is real, but it measures slower |
| Dubins, RRT\* | `examples/projects/ugv/ugv_dubins.py` only | drop stands |
| `guess=` | `set_initial_trajectory_guest(rrt.traj)` in two demos | supports keeping it |
| `live_plot` | `trajectoryoptimisation.py` `dynamic_plot` | supports keeping it |
| `maxiter` | default 100 (`trajectoryoptimisation.py:47`); `drone.py` sets 200 | supports the §5.1 fix |
| `sys.render` | `show(q)`, `show3(q)` on systems and controllers | **changes it to keep** (as a facade) |
| Released key | `tools/sys2game.py`: `u[j] = 0.0` on release | confirms an inherited default |
| `sync="realtime"` | `sys2game`'s wall-clock `dt` | drop stands |
| 3-D matplotlib | `analysis/graphical.py` `Animator(is_3d)` | drop stands; Meshcat carries it |
| Linear model in deviations | `statespace.py:188` `linearize` | explains the 6.27 rad defect; ruling 11 stands |
| PID | `control/linear.py` one PID with optional gains; `ValueError("Expected r and y with shape …")` | four classes are R1/R6; the visible `Demux` departs from pyro on purpose |
| `closed_loop` | `controller.py` `t2r` reference only | no lineage for the `Sum` insertion; its reason is GRO501's |
| Solver classes | `analysis/simulation.py` one `if/elif` | supports the drop |
| Modes | `statespace.py` `compute_eigen_modes` | carried by `animate_modal` and `poles`; `modal_analysis` drop stands |
| MPC, z-domain, Plotly, multiple shooting, RL methods | absent (RL: a Stable-Baselines3 wrapper only) | no pyro reason either way |

---

## 7. What remains unverified

- **Line figures are estimates**, except the prototypes and a few measured pieces:
  - the mechanical child class (13 lines);
  - the finite-horizon extension (24);
  - `IntegralImpedance` (62), `JointImpedance` (55), `poles` (15);
  - the clock runner (59), the static fold (6).

  The core middle in particular rests on round 1's reviewer estimates for blocks and math objects, which neither reviewer prototyped.
- **Not prototyped, so their size and behaviour are designs only:**
  - the trimmed planner face;
  - the merged step problem with a native constructor;
  - a host planner's 10-line `solve(params=)`;
  - `guess=` on the prototype;
  - the per-kind facade sections;
  - the plant-side merge rule;
  - the amended Plotly line-plot shape;
  - the trimmed JAX value-iteration engine;
  - the live-search callback;
  - tabular learning and SAC.
- **Read, not run:**
  - jaxnet's towed trawl on core A (the Euler-stepping of a clocked block is read from the code);
  - core B on jaxnet's loops;
  - `boat_parking_ppo.py`;
  - the RL scripts and the Stable-Baselines3 notebooks;
  - the GRO860 notebooks themselves;
  - Ipopt (`cyipopt` not installed);
  - jaxnet's own tests under the mechanical child class (`Aquarius` not built).
- **Extrapolated:** the prototype on teaching's full 4-D value-iteration grid (about 35 min and about 14 GB), from two smaller grids. The trawl notebook's `minimal=True` crash is inferred from the 276-state rig's cause.
- **Unknown:**
  - why the prototype's MPPI clearance is lower (only the exit rule is ruled out);
  - why the k-d tree grew a different tree;
  - whether the website's "PPO / SAC" is a commitment;
  - whether the v0.5 realtime runner will call `next_from_signals(advance=)` itself.
- **Speed:** one machine (4 shared cores), mostly single runs or medians of 7 to 40, often with another agent running.
  - Meshcat ran without a browser.
  - The live plot ran on Agg, not the maintainer's window.
  - The large ratios (constant input, Meshcat on the rig, the 4-D build, the live plot) are far outside noise; the small ones are direction only.
- **Branches:** teaching and workbench were read through `origin/dev-alex` or a checkout containing it; one batch notes 15 files that differ in teaching's local branch. GMC714's own lab notebooks and GRO501's staff notebooks (an older API) were not runnable.
- **History:** several rulings (R141, R148, R142, R147, R177, the failure-keyword amendment) were read from deleted review and plan docs recovered from git, and the amendment from a run log rather than a ruling record. I checked one disputed ruling myself (R3, 3eaac7f63); the others rest on the batches' reads.
- **The synthesis itself:** I did not re-run any batch test. The figures and test results are the batches'; the line totals are this synthesis's arithmetic over them (`totals_r2.py`).

