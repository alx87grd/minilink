<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Round 2: the rules that cut across areas, and simulation

**What this is:** the second round's look at the clean-room review's proposals in two parts of the synthesis:
- the six rules that cut across areas (`cleanroom/SYNTHESIS.md` §5.3);
- the eleven simulation decisions (§5.4, "Simulation").

For each proposal I asked:
- why the piece was built: the commit that built it, the plan doc of the time, the ruling;
- who uses it beyond the hard requirements: teaching, workbench, jaxnet, tests, benchmarks, and pyro (the predecessor);
- whether the reason is real or the piece is an accretion.

Where the reason is real, a script tests the case against the round-1 prototype or against today's code.

**Where it sits:** an input to the round-2 synthesis. Nothing in the library changed.

**Files:**
- the scripts and their outputs are in `cleanroom/round2/rules-sim/` on `claude/cleanroom-run`, with `JOURNAL.md`;
- last commit `17d921de1`.

No library mathematics was written, so the textbook check against `dp.py` does not apply.

## 1. Summary

**Seventeen proposals:**

| Verdict | Count | Which |
| --- | ---: | --- |
| Confirmed | 8 | simulation 1, 3, 7, 8, 9 and 11; rules 2 and 3 |
| Amended | 9 | simulation 2, 4, 5, 6 and 10; rules 1, 4, 5 and 6 |
| Rejected | 0 | — |

For the SciPy presets (simulation 2), round 1's pick (keep `scipy` and `scipy_stiff`) is rejected, and check-1's "`scipy` only" is confirmed.

**Where round 1 missed a real reason**, one line each:

1. **The host clock runner** (simulation 6). It is the first user of a seam in today's evaluator: `port_signals` followed by `next_from_signals(advance=)`, which ticks the loop's pure blocks on the host and lets the caller advance the plant.
   - That seam is what the planned realtime runner on the pure blocks needs (v0.5: game mode and hardware in the loop on the sampled loop's blocks, TODO §4). The 2026-10 design called it "the execution shell".
   - Neither core prototype keeps the seam.
   - Its public form, `compute_trajectory(solver="scipy")` on a sampled loop, is ruling R147's cross-check (DESIGN states it).
2. **`renderer=None`, `input=None` and `tf=` on `RealtimeSimulator`** (simulation 10). jaxnet's `tests/headless.py` drives every live demo through exactly these, so they stay at every point, the hard cut included.
3. **`Simulator.last_debug`** (simulation 4). RULES 2.4 names it as an allowed diagnostic, and `benchmarks/simulation.py` reads it for its `nfev` and `njev` columns.
4. **`GaussianPolicy`** (rule 4). It is the "seeded stochastic policy" block of v0.3: a pure block that vmaps over seeds and can be scored on draws. The commit that built it planned to move the RL heads onto it, and that move was never done. One implementation is right; dropping the block is not.
5. **The `*_gain` array verbs** (rule 6). The GRO501 course notebook `control/numpy_state_space` (C5.1) imports `lqr_gain`, `place_gain` and `kalman_gain` from the root. TODO's root-list row lists "the four `*_gain` verbs" as having no example use; removing them from the root would break a hard-set notebook at import.

**New evidence that strengthens a confirmation:**
- **The released key** (simulation 11). The catalog plane's own game (`Plane3D.__main__`, nominal input = trim thrust) falls from 20 m to 0.4 m in 5 s when the player lets go, because today a released key commands 0. Under the nominal-value rule it holds 20.01 m.
- **A constant input** (simulation 8). One adaptive solve takes 0.01 s instead of 2.60 s on the pendulum, and 0.04 s instead of 48 s on the 3-D car, within the solver's tolerance.
- **The rollout environment's exit rule** (rule 5). It cannot be the cause of the MPPI clearance gap that round 1 guessed at: the racecar MPPI problem gives no `X` (the state set is the whole space), and both sides clip the samples to `U`.

## 2. The table

| Proposal | Origin | Reason it was built | Users beyond the hard set | Class | Test | Revised verdict | Revised lines |
|---|---|---|---|---|---|---|---|
| S1. Remove the solver classes | `2584f7d5a`/`1139e25f0`, 2026-04-14/15, plan `docs/simulator_backend_refactor.md` ("backend-pluggable integration layer") | a benchmark matrix of backends; built six months before core's one step body (`c63ef4918`, 2026-10-23), which they now only wrap | tests only; pyro had one `if/elif` | accretion | none needed: `rk4_fixed.py` calls core's `step_body` (read) | confirmed | as round 1 (−338) |
| S2. SciPy presets | `1139e25f0`, 2026-04-15; `scipy_lsoda` 2026-04-24 benchmark | the solver × backend speed benchmark; `scipy_ultra` as the benchmark's truth | `test_suspension_car` (`scipy_max`); `benchmarks/simulation.py`, `core_perf`, `integration_check` (`scipy_ultra` truth); jaxnet handles its stiff net in the model (fixed-step `rk4`), not with Radau | mixed (a measurement reason, met more simply) | `test_presets.py`: the car's energy test passes on `scipy` (drift 1.1e-14) and `rk4` (1.7e-15); `scipy_max` is not needed | **amended:** (a) `scipy` only; the benchmark's truth becomes `rk4` at a fine `dt` or its own `solve_ivp` | middle −≈15 against round 1 (the stiff row and its Jacobian go) |
| S3. Drop `solver_warnings=` | `0e46022f2`, 2026-07-09 | let the verbose panel carry the notes instead of a warning | tests; tutorial `core/01` (text) | accretion | none needed | confirmed | as round 1 |
| S4. Drop the `last_*` records | the April plan (keep `scipy_last_solution` "so existing callers keep working"); RULES 2.4 ruling 2026-11-04 (`0430ce1f6`) | `last_traj` and `last_solve_time_s` predate the rule and were "held for its own pass"; `last_debug` is a diagnostic RULES 2.4 allows | the benchmark reads `last_debug` (`nfev`, `njev`) | mixed | none needed (read) | **amended:** drop `last_traj`, `last_solve_time_s`, `last_solve_ivp_solution`; keep `last_debug`, or have the benchmark count `f` calls itself | +≈10 against round 1 if kept |
| S5. Fold `StaticSimulator` | `d131a8929`, 2026-07-08 (static leaves lost `f` in the typed split) | the simulator needed an `f` | tests only; `Step` alone is run nowhere outside tests | accretion | `test_static_leaf.py`: the prototype's branch records nothing by default and fails with `record=` on today's evaluator; a 6-line fold reproduces today's signals exactly | **amended:** the no-state branch records every boundary output by default | +≈6 |
| S6. Host clock runner to the tests | `fac54fe2d`, 2026-10-28; R147 (2026-10-27); `sampled-path.md` §8.3, O2 | the cross-check of the dense scan (R147); in the design, the host execution shell (realtime, hardware in the loop, host-only blocks) | tests (4 calls); the planned v0.5 runner | mixed | `test_host_tick_seam.py`: a device standing in for the plant through `next_from_signals(advance=)` gives the compiled run at the ticks (gap 0.0) | **amended:** move the 59 lines, but the seam is a "do not design out" for the core cut; retiring the public `solver="scipy"` cross-check reverses R147's clause and is the maintainer's | library −59 as round 1; core keeps ≈15 for the seam |
| S7. `u(t)` read at RK4's stages | `8bac2be06` (SM-7), `2c04d56ac` "one input rule on every solver", 2026-11-05 | a ruling: a function of time is read where the method evaluates `f` | tutorial `01` | real reason | none needed (keep) | confirmed (keep) | as round 1 |
| S8. A constant `u`: one solve | `2c04d56ac` (a constant coerced to samples, held) | none of its own: it rides the samples path | `test_suspension_car` (`u=np.zeros(2)`) | accretion | `test_constant_u.py`: pendulum 2.60 → 0.01 s, gap 5.7e-5; 3-D car 48 → 0.04 s, gap 1.1e-4 (inside `rtol = 1e-4`) | confirmed | as round 1 |
| S9. `port=` | the April "ExternalInputMode" sketch; `input_port_id` 2026-05-11, renamed `7ed8a407f` 2026-11-10 | a general input mode, never asked for | none anywhere (disturbances are wired with sources) | accretion | none needed | confirmed, and the middle drops it too (round 1 kept it) | middle −≈15 |
| S10. Live options | `c6c4baf08`, 2026-07-25 (with an agent), "the live-session orchestrator" | `sync="realtime"` is pyro's game semantics (wall-clock `dt`); `max_steps` bounds the tests; the input/output base classes for "cosimulation adapters" | tests (`max_steps` in ≈15 tests); jaxnet `trawl_game` (`sim_dt=5e-4`, `verbose=True`, `mode="rate"`) and `tests/headless.py` (`renderer=None`, `input=None`, `tf`); workbench uses neither `sync` nor `max_steps` | mixed | none needed (read; check-1 searched `sync`) | **amended:** drops as round 1; `renderer=None`, `input=None`, `tf=` and `sim_dt=` stay at every point, the hard cut included | hard cut +≈10 |
| S11. Released key → nominal value | `c6c4baf08`, carried over from pyro's `sys2game` (`u[j] = 0.0`) | "natural for forces and torques" | `Plane3D.__main__` (trim thrust nominal); jaxnet overrides nominal values for its headless sessions | accretion (an inherited default) | `test_released_key.py`: today's plane falls 20 → 0.40 m in 5 s; the prototype's holds 20.01 m | confirmed, stronger; the plane demo's comment ("release cuts power") changes with it | 0 |
| R1. A keyword with one value | — | — | `renderer=`: matplotlib, plotly, `None` (Plotly ruled to stay, 2026-11-24); `method=`: four values today, and the GRO860 notes teach REINFORCE and actor-critic; `is_3d=` on `animate`/`game`: 4 examples, GRO501 `racecar_toward_mpc` (C5.5), teaching, jaxnet ×5, workbench | mixed | none needed (read) | **amended:** the question narrows to `is_3d=`; the rule: keep a checked keyword where a second value exists, is ruled or is planned; a keyword whose effect is gone leaves together with its callers, in one change, never silently accepted | 0 |
| R2. Where plotting code lives | the control and graphics reports | — | courses call `planner.plot_cost_to_go`, `sys.plot_trajectory`; pyro had them on the system class | real reason for the verbs, accretion in the imports | none needed | confirmed, amended in form: the verb stays a method whose body delegates; math modules import graphics only lazily (RULES 5.27) | 0 |
| R3. The MPC overlays | `f2e17be93` 2026-06-17, `7df0d26da` 2026-06-29 | MPC demo trails | `mpc/viz.py`; workbench logs only (frozen) | accretion | none needed: the classes already bake into `CustomLine` inside `get_dynamic_geometry` | confirmed | as graphics' report |
| R4. One Gaussian policy | `41124ece8` 2026-09-10 (heads), `5b1cc7265` 2026-10-28 (block) | the block: the v0.3 "seeded stochastic policy" (pure, vmaps over seeds, pathwise gradients); the heads were to move onto it | tests; DESIGN's RL contract draws "the draw `GaussianPolicy(..., seed=)` makes" | real reason (an unfinished merge) | none needed (read) | **amended:** one implementation whose numbers both read; the block stays as the v0.3 object, not the heads' form alone | ≈ −80 instead of ≈ −136 |
| R5. The rollout environment | `41124ece8`; R108 (`383d7db91`), R171 (`0a79f9de7`) | one owner of an episode's meaning: the failure rule, the failure charge and the terminal cost, shared with the judge | MPPI, RL, the tabular learners | mixed | `test_mppi_exit_rule.py`: the racecar problem's `X` is the whole space and `U` is clipped on both sides, so the exit rule cannot act there | **amended:** the meaning stays in one place, the step model that `discretize` returns, written as costs; the reward class and MPPI's sign flip go; round 1's caution does not bear on the decision | as the trajectory-optimization and planners batches set |
| R6. Names with no caller | `c71d26150` 2026-10-15 (the structural twins "as `lqr_gain` is `lqr`'s"); `45d148d5f` 2026-09-15 (the gains for the course notebooks); `1158710aa` 2026-06-15 (`linearize_matrices`) | symmetry, for the structural twins | `lqr_gain`, `place_gain`, `kalman_gain`: GRO501 `numpy_state_space`, from the root; `controllability_matrix`, `observability_matrix`, `linearize_matrices`, `luenberger_gain`: none anywhere | mixed | none needed (search) | **amended:** count course notebooks and research before calling a name unused; the three course gains stay at the root; the twins added for symmetry and `linearize_matrices` go (internal helpers where a verb reads them) | control ≈ −20 |

## 3. One section per proposal

### Simulation

**S1. The solver classes.**
- **Where they came from:** the April 2026 plan `docs/simulator_backend_refactor.md`, read from `1139e25f0`. It aimed at "a backend-pluggable integration layer", with "a `SolverBackend` ABC for concrete solver implementations" and seams for "future batch simulation and interactive stepping".
- **Why they are now a layer:** six months later, core's one step body landed. Its commit (`c63ef4918`, SM-1) wrote "the RK4 and Euler formulas written once", and `rk4_fixed.py` now only calls `step_body` and `rollout_on_grid`.
- **pyro:** `pyro/analysis/simulation.py` was one `Simulator` with an `if/elif` over `solve_ivt`, `euler` and `odeint`.
- **The only extension the classes promise:** a user's own integrator. No one has written one, and check-1 notes that the v0.9 Diffrax solve needs a pure `f`, not a class.
- **Classification:** an accretion of build order. **Confirmed.**

**S2. The SciPy presets.**
- **Where they came from:** the same April plan's "unified integrator selection" (`scipy`, `scipy_stiff`, `scipy_max`, `scipy_ultra`), with `scipy_lsoda` added on 2026-04-24 for the benchmark matrix.
- **Who uses them**, which round 1 counted as "tests and benchmarks" and check-1 as "no code use":
  - the benchmark's accuracy truth is `scipy_ultra`;
  - its solver matrix lists all five;
  - `test_suspension_car` integrates the free-spinning car with `scipy_max` and checks energy and momentum to 1e-5.
- **The test:** `test_presets.py` reruns that check on `scipy`, `scipy_stiff`, `scipy_max` and `rk4`. All four pass: energy drift 1.1e-14, 1.0e-14, 1.3e-14 and 1.7e-15. Wall time is 46, 141, 82 and 4.3 s; the adaptive times are inflated by S8's restarts.
- **No course teaches stiffness.** The GRO501, GRO860 and robotics notes have no stiff or implicit integration.
- **The research user** with the stiffest model, jaxnet's finite-element net, keeps its stiffness in the model (its "overdamped" and "implicit" net solvers) and integrates with `solver="rk4"` at an explicit `dt`.
- **pyro** passed `**solver_args` through to `solve_ivp`; no script used it.
- **Verdict:** the benchmark's truth is a real measurement need, met more simply by `rk4` at a fine `dt` or the benchmark's own `solve_ivp` on `ev.f`. **Amended to (a), `scipy` only.** The benchmark and the test change with it.

**S3. `solver_warnings=`.**
- Built in `0e46022f2` with the verbose panels: under `verbose=True` the notes go into the panel instead of a warning.
- `verbose` now defaults to `False`, and nothing passes the keyword outside tests.
- A warning category of its own serves Python's filters.
- **Confirmed.**

**S4. The `last_*` records.**
- **The ruling** of 2026-11-04 (`0430ce1f6`) wrote RULES 2.4. Engines keep no run state, and "the Simulator is held for its own pass". RULES 2.4 itself lists `Simulator.last_debug` among "diagnostics of the machinery that no tool reads".
- **Who reads `last_debug`:** `benchmarks/simulation.py` (`sim.last_debug`, lines 513 and 545), for its `nfev` and `njev` columns.
- Round 1 cited RULES 2.4 to drop all four records, but the rule exempts this one.
- **Amended:**
  - drop `last_traj`, `last_solve_time_s` and `last_solve_ivp_solution`, as the ruling foresaw;
  - for `last_debug`, either keep it (about 10 lines, ruled) or have the benchmark count `f` evaluations with a wrapped `f`. That choice is the maintainer's.

**S5. `StaticSimulator`.**
- **Why it exists:** born of the typed split (`d131a8929`: "route static leaves through StaticEvaluator/StaticSimulator") when static leaves lost `f`.
- **The fold holds**, but the prototype's no-state branch is not enough. `test_static_leaf.py` shows three things:
  - today's run records the boundary output `y` (shape (1, 201));
  - the prototype's branch records nothing by default;
  - with `record=("y",)` it fails on today's static evaluator (`record_layout` missing), so it leans on core's single compiled class.
- **The simpler shape that keeps today's result:** six lines that evaluate `ev.outputs` at each sample. Its record equals today's.
- **Amended:** the no-state branch records every boundary output by default. The public name `StaticSimulator` goes (TODO's root-list row already lists it).

**S6. The host clock runner.**
- **Its ruling:** R147 (`docs/reviews/2026-10-27-core-vision-decisions.md`) ruled "the cross-check: `compute_trajectory(solver="scipy")` is the clock runner with an adaptive plant between the held inputs". DESIGN §3 states it.
- **Its design role:** the design it came from (`sampled-path.md` §8.3, `c612b7224`, "one model, two runners") gives the host runner a second role: "the orchestrator stays as the execution shell (O2): realtime and game mode, hardware in the loop, host-only blocks". ROADMAP §5.4 still names the workstream "The sampled loop: a step diagram, two runners".
- **The planned work:** TODO §4's v0.5 row asks for "the realtime runner on the pure blocks: game mode and hardware in the loop … pacing the ticks on the wall clock and reading the keyboard or the device between them".
- **The seam:** the runner already rides it, `ev.port_signals` then `ev.next_from_signals(..., advance=)`. `test_host_tick_seam.py` plugs a stand-in device as the plant's `advance` on the multi-rate test loop. 100 ticks on the host equal the compiled run, with a gap of 0.0, the integrator being exact under a held input.
- **Neither core prototype keeps this seam.** core-a's `advance` is a scan body; core-b has `Hosted`/`HostedClock`, not a per-tick plant hook.
- **Amended:**
  - the 59 lines may move to the tests, since the v0.5 runner will be written fresh in `simulation/realtime/`;
  - the per-tick host entry with a pluggable plant advance is a constraint on the core cut (≈15 lines in the one compiled class);
  - removing `compute_trajectory(solver="scipy")` on a sampled loop reverses R147's cross-check clause, so it goes to the maintainer as that.

**S7. `u(t)` read at RK4's stages.** The 2026-11-05 ruling "one input rule on every solver" (`2c04d56ac`): "a function of time is read where the method evaluates `f`, the stage times of RK4". **Confirmed** (keep).

**S8. A constant `u` under the adaptive solver.**
- `2c04d56ac` coerced a constant to samples held over each period, so the adaptive solver restarts at every one of 10,001 samples. No reason of its own.
- **The test,** `test_constant_u.py`, today against the prototype, one run each, this machine:

  | Case | Today | Prototype | Largest relative gap |
  |---|---:|---:|---:|
  | Pendulum, `u = 0.5` | 2.60 s | 0.01 s | 5.7e-5 |
  | 3-D car, `u = 0` | 48.05 s | 0.04 s | 1.1e-4 |

  Both gaps are within RK45's `rtol = 1e-4`.
- **Confirmed.** The 3-D car test is the user that gains: 48 s becomes 0.04 s.

**S9. `port=`.**
- An April "ExternalInputMode" sketch. It became `input_port_id` (2026-05-11), renamed `port=` in `7ed8a407f` (2026-11-10, a naming sweep).
- No call anywhere, in any repository; a disturbance is wired as a source block in the diagram.
- pyro had no port concept.
- **Confirmed for removal.** The middle should drop it too; round 1's middle kept it only because it exists (check-1).

**S10. The live options.**
- **Where they came from:** all were born in `c6c4baf08` (2026-07-25), which replaced `Animator.game`. The pyro port doc of that commit marks pyro's `sys2game` as **Drop**: "own realtime tool, not a port".
- **`sync="realtime"`** is pyro's own game semantics: `dt = clock.tick(60)/1000`, one step per frame. No minilink, teaching, workbench or jaxnet user remains.
- **`max_steps`** bounds about fifteen unit tests; `tf` does the same.
- **The base classes** were for "cosimulation adapters" (ROADMAP of the time); the duck-typed `output=` keeps that door.
- **What round 1 missed:**
  - jaxnet's `tests/headless.py` runs every live demo through `RealtimeSimulator(sys, renderer=None, input=None, tf=…)`, and round 1's hard cut loses `renderer=None`;
  - `trawl_game` passes `sim_dt=5e-4` with `frame_dt=0.1`, so the automatic-step decision (§5.1 item 4) does not move it.
- **Amended:** the drops stand; `renderer=None`, `input=None`, `tf=` and `sim_dt=` stay at every point.
- **A note for v0.5:** hardware in the loop with a simulated plant may want simulated time to follow wall time, which is what `sync="realtime"` did. Dropping it now does not design that out; it is about 10 lines when needed.

**S11. What a released key returns to.**
- **Origin:** today's 0 is pyro's `sys2game` default (`u[j] = 0.0` on release), carried into `PygameInput`'s first commit ("natural for forces and torques").
- **The case round 1 called hypothetical exists in the catalog:** `Plane3D.__main__` sets the nominal input to trim thrust and plays in `mode="hold"`.
- **The test,** `test_released_key.py`, polls both pilots with no key held and flies 5 s from trim:

  | Pilot | Command with every key released | Altitude after 5 s (from 20.00 m) |
  |---|---|---:|
  | Today | `u = [0, 0, 0, 0]` | 0.40 m |
  | Prototype | `u = [198.1, 0, 0, 0]` (trim) | 20.01 m |

  The rule also makes the pilot agree with `input=None`, which already holds the nominal input.
- **Confirmed.** The plane's comment "release cuts power (hold mode → 0)" changes with it.

**Also in passing:** the automatic RK4 on JAX (§5.1 item 5) is confirmed by ROADMAP §4.1 gate 2. jaxnet always names `solver="rk4"`, so it does not move.

### The rules that cut across areas

**R1. A keyword with one accepted value.** The question is smaller than stated:
- **`renderer=`** on the static plots keeps three values under the 2026-11-24 ruling: matplotlib, plotly, and `None`, the description alone (`plotting-simplification.md`).
- **`method=`** on the RL planner has four values today. The GRO860 notes (`dp-notes`: `policy.tex`, `actorcritic.tex`, a REINFORCE solution) teach REINFORCE and actor-critic on the way to PPO, so whether it shrinks to one value is the planners batch's call.
- **`is_3d=` on `animate`/`game` is the real case.** It changes only the flat renderers (`Animator`: "`is_3d` gives the flat renderers 3-D"); Meshcat ignores it.
  - If the 3-D matplotlib animation goes, it has no effect at all.
  - It is passed by 4 examples, the GRO501 course notebook `racecar_toward_mpc` (C5.5, `animate(renderer="meshcat", is_3d=True)`), teaching, jaxnet in 5 places, and workbench.
- **The rule I propose:**
  - keep a checked keyword where a second value exists, is ruled, or is planned in ROADMAP or TODO;
  - a keyword whose effect is gone leaves only together with its callers, in one change between terms;
  - never accept a keyword silently: the `eps` no-op was called a defect for the same reason.
- **Amended.**

**R2. Where plotting code lives.**
- The direction holds: math modules do not import graphics at the top.
  - `linearization.py`'s only use is a subtitle helper (`style.channel_subtitle`).
  - The others import lazily or under type checking.
- The verbs stay methods on the object: courses write `planner.plot_cost_to_go(...)`, and pyro had its plots on the system class. A method's body is a one-line delegation to a plotting module beside the math, under RULES 5.27's lazy-import comment.
- **Confirmed,** in that form.

**R3. The MPC overlays.**
- `HorizonPolyline`, `TrajectoryPolyline` and `SceneHistory` (June 2026, the MPC demo) are rebuilt every frame and already "baked into a `CustomLine`" inside `get_dynamic_geometry`. They are a layer between the overlay and plain lines.
- Users: `mpc/viz.py` and frozen workbench logs. pyro had no equivalent.
- What must survive is about ten lines of logic: the latest plan with `t_solve ≤ t`, and the executed trail.
- **Confirmed:** graphics' mechanism, owned by graphics.

**R4. One Gaussian policy.**
- **The heads came first:** `41124ece8` (2026-09-10) added the RL planner's Gaussian heads.
- **The block came second, with a plan:** `5b1cc7265` (2026-10-28) added `GaussianPolicy` as "a pure block that holds each draw over its period, draws the same on NumPy and JAX, vmaps over seeds and gives pathwise gradients". The same commit said "the RL heads move onto it at join 1, after the one score". The heads never moved; DESIGN now only pins that they draw the same at a `CounterKey`.
- **It is a named pillar:** ROADMAP §5.4's table lists it as workstream 4 of v0.3, "The seeded stochastic policy".
- **Amended:** one implementation, yes, as an unfinished merge rather than an accretion.
  - The Gaussian's numbers (`sample`, `log_prob`, `entropy` on `μ` and `log σ`) live in one place.
  - The block reads them, and the RL heads read them.
  - The block stays as the v0.3 object: a stochastic law closed on a plant and scored on draws.
  - Saves about 80 lines instead of about 136.

**R5. The rollout environment.**
- **The real reason:** one owner of what an episode means, ruled twice.
  - R108 (`383d7db91`): "shared by the RL collectors, the tabular learners and the path-integral planner: it belongs to planning".
  - R171 (`0a79f9de7`): the RL reward, the failure charge, one cost-bound formula.
  - What it owns: the failure rule (`X` at `x_{k+1}`, `U` at `u_k`, non-finite), the failure charge and the terminal cost, consistent with the judge.
- **The accretion:** a reward class that MPPI reads with `reward="stage"` and negates back into a cost, beside a step model that already owns the transition.
- **The test:** `test_mppi_exit_rule.py` builds the racecar MPPI problem. `X` is a box from −∞ to ∞, and both today and the prototype clip the samples to `U`, so on this problem a failure can only be a non-finite state.
- **What that means for round 1's caution:** the prototype's lower clearance has another cause, and the caution does not bear on this decision.
- **Amended:**
  - the episode's meaning stays in one place, the step model that `problem.discretize(dt)` returns, with the exit rule and failure charge written as costs;
  - the RL collector negates once;
  - the separate class and MPPI's double negation go.

**R6. Public names with no caller.**
- **The structural twins:** `controllability_matrix` and `observability_matrix` came in `c71d26150` with the message "the arrays twins, as `lqr_gain` is `lqr`'s". That is symmetry, not a need.
  - Nothing calls them anywhere. The GRO501 notebook builds `ctrb(A, B)` by hand in part 1, then calls `controllability(plant)`.
  - `linearize_matrices` (`1158710aa`) and `luenberger_gain` have no caller either.
- **The gain twins have a hard-set user:** `numpy_state_space` (GRO501 C5.1) imports `lqr_gain`, `place_gain` and `kalman_gain` from the root, in its minilink part ("the gains are computed on matrices, as in parts 1 and 2"). They were built for the course notebooks (`45d148d5f`).
- **What check-2 missed:** it took TODO's root-list row ("the four `*_gain` verbs" with "no example use") at its word. "Example" there means `examples/`; the course notebooks import from the root.
- **The rule I propose:** before calling a name unused, count the course notebooks, teaching, workbench and jaxnet. A twin a course calls stays where the course imports it. A twin added for symmetry goes, kept as an internal helper where a verb reads it.
- **Amended.**

## 4. What I could not verify

- **The live sessions with a real window or gamepad.** The released-key test reads the pilot under SDL's dummy driver, where no key can be held, and flies the plane offline; no live session was played.
- **The cause of the prototype's lower MPPI clearance.** Only the exit rule is ruled out.
- **Speed figures are one run each** on this shared 4-core machine, not a median of N. The constant-input gaps (260 to 1,200 times) are far outside noise; the presets test's wall times are indicative only.
- **The v0.5 realtime runner's needs** are read from TODO §4 and `sampled-path.md` §8.3; whether it will call `next_from_signals(advance=)` itself is a design not yet written.
- **The GRO860 REINFORCE and actor-critic chapters** were found by search, not read in full. Whether `method=` keeps those values is the planners batch's question.
- **Line deltas** in the "revised lines" column are estimates, except the 59 lines of the clock runner and the 6-line fold.

