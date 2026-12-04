<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# The clean-room review: the consolidated proposal (revised by the completeness critic)

**What this is:** the document the maintainer decides from. It draws together three rounds of a clean-room review of minilink:
- **round 1:** each area designed from scratch against the examples and the two course lists, and proved with a prototype;
- **round 2:** each proposal checked against its history and its wider use;
- **round 3:** the gaps covered, every claim re-run on today's `dev-alex`, the prototypes joined into one package, then stress-tested, timed and read blind.

**Where it sits:** the last stage of round 3 (docs/plans/cleanroom-round3.md, stage F), before the decisions (TODO §1.12, ROADMAP §5.4).
- Stage F1 wrote the proposal.
- Stage F2, the completeness critic, checked it against the plan, the stage outputs, the rulings and the read-only sources.
- The text below is F1's document, corrected where F2 found evidence. Each correction carries **(F2)**.
- The last section, "What the critic found", lists each finding, how it was checked, and whether it was fixed or stays open.
- Nothing in the library has changed.

**How each number is known:**
- **M**, measured: a stage ran it; the stage and script are named.
- **R**, recounted: counted with check-1's counter, `cleanroom/check-1/count.py`, which counts code lines (no blanks, comments or docstrings), or counted with `grep` where that is stated.
- **E**, estimate.
- **A**, arithmetic over the others.

**Stages cited**, all under `cleanroom/round3/<stage>/` on `claude/cleanroom-run`:
- A1, the workspace scene, estimation, the Gymnasium bridge and the C export (`gaps-spatial`);
- A2, the catalog (`gaps-catalog`);
- B1, the numbers (`verify-numbers`);
- B2, the reasons (`verify-reasons`);
- C1, the spine (`integrate-spine`);
- C2, the planners on the spine (`integrate-planners`);
- C3, graphics and the full sweep (`integrate-sweep`);
- D1, the invariants (`stress-invariants`);
- D2, speed (`stress-speed`);
- E, the blind readability review (`readability`);
- F1 (`final`);
- F2 (`critic`).

**The textbook check:** neither F stage wrote library mathematics. Stage E read the prototype's equation paths beside `planning/dynamic_programming/dp.py`.

**The files of the F stages:**
- `cleanroom/round3/final/`: `totals_r3.py` and `totals_r3.txt`, `integrated_lines.txt`, `JOURNAL.md`.
- `cleanroom/round3/critic/` (F2):
  - `bench_frozen_rollout.py` and `.json`: the frozen form on a rollout;
  - `shared_params_rerun.txt`: D1's 68 failures re-run;
  - `JOURNAL.md`.

---

## 1. In plain words

**The recommendation: the middle point, in every area.**
- What it keeps:
  - everything the examples, the course notebooks and the course checklists (ROADMAP §4.1 to §4.3) use;
  - everything the research (jaxnet, workbench) leans on;
  - whatever a recorded ruling or a defect the rounds reproduced justifies.
- What it removes: the layers that exist only because of the order the library was built in. Among them are nine evaluator classes, the solver classes, a program-evaluator layer, a figure-description layer, four copies of one field class and an interpreted second evaluation.
- Size: the library goes from **49,086 code lines (R; F2 recounted)** to about **24,700 to 27,600 (E)**, written in the library's own style (88 columns and RULES §5's form). That is 50 to 56 % of today.
  - **(F2)** The upper end now includes the parameter descriptors, which the critic's revision keeps (≈75 lines, E).
  - **(F2)** It does not include the frozen compiled form, which the revision also keeps; that form's own size is unmeasured.

**The pieces fit: proved by running.**
- Stage C built `cleanroom/integrated/`: the round-2 picks joined into one package. Scripts run on it unchanged, with today's minilink only for the parts no prototype covers (`cleanroom/integrated/BORROWED.md`).
- On it (M, C3):
  - all 15 example scripts run;
  - all 16 course notebooks that run today run. The other 3 fail on both sides: no `stable_baselines3`, no `torch`, and an exercise stub;
  - 6 of 6 jaxnet demos run, and 137 of 146 jaxnet tests pass;
  - 9 of 18 tutorials run.
- Every number that moved has a named cause, **(F2)** except three that are not traced (§8): the 3e-6 gap in the MPC's `z`, femnet_dynamic's 6 fewer Meshcat commands, and jaxnet's door loop.

**The constitution holds, with the prototype's own defects** (M, D1).
- On the prototype as on today:
  - 76 objects are Systems;
  - every plant's equation paths are pure;
  - a diagram's `f` equals the hand-written equation, nested diagrams included;
  - every one of 832 float parameters has `jax.grad` equal to a central difference;
  - `vmap` equals a loop;
  - the same 19 of 34 scripts run with JAX absent.
- **(F2)** D1's invariant file passes 20 of 20 checks today and 16 of 20 on the prototype (`test_invariants.*.json`).
- The prototype has **ten defects of its own**, and five of them break an invariant (D1 items 1, 4, 5, 6 and 10).
  - Nine have an estimated fix of 1 to 10 lines.
  - **(F2)** The joint integration of `discretize(diagram)` (item 4) is not sized.
  - None reverses a pick (§7).

**Speed is about even outside the live games** (M, D2: three alternated runs, two pinned cores).
- With JAX, the prototype is 1.27 times slower in total over the non-game cases.
- With JAX absent, over the 19 cases that run, it is 0.64 (faster) on the non-game cases.
- **(F2)** With JAX absent, the live games are much slower on the prototype: the UR5 game 52 times and the off-road car 9 times (cause 7 below). `pendulum_classical_control` is 1.24 times slower (5 repeats).
- **(F2)** Seven causes explain the case slowdowns over 1.3x:
  - four are prototype defects of a few lines each (causes 1 to 4);
  - one is an unbuilt round-2 piece, the layered frames (cause 5);
  - two are picks that fail and that round 3 overturns (causes 6 and 7, §5).
- **(F2)** Two hot-path slowdowns have no measured cause yet: NumPy `f` is 1.32x slower, and `simulate` is 1.75x slower (2.09x with JAX absent).
- **(F2)** Value iteration in the dynamic-programming notebooks:
  - four notebooks are 2 to 2.6 times faster;
  - `pendulum_cost_to_go_approximation` is 1.37 times faster;
  - `double_integrator_policy_evaluation` is within noise (0.98 over 5 repeats).
- The linear-analysis notebooks are 1.8 to 10 times faster with JAX.

**The designs read better; the draft's form reads worse** (E, blind).
- The prototype wins on simplicity and on visible math: the PID family, `Simulator.solve` (26 against 91 physical lines; **(F2)** 20 against 53 code lines, R), RRT's loop, the figures.
- It loses on form: packed bindings, equations on `return`, uncommented lazy imports, lines up to 204 columns.
- Formatted at 88 columns, the integrated package grows from 5,035 to 6,944 lines (R). Every prototype figure is restated that way below.

**What round 3 changed in round 2's picks (F2: recounted from §5.0):**
- **Overturned eight:**
  - the parameter assignment;
  - the held MPC command;
  - the mass-matrix name;
  - `port=`;
  - `criterion=`;
  - `last_debug`;
  - `Compiled.rollout`'s signature;
  - where `kalman` lives.
- **Amended seven:**
  - the live game's step;
  - the `eps` rule;
  - the reference port on the merged trajectory feedback;
  - one defect function per transcription;
  - three reclassified as yours: the frozen compiled form, the Plotly animation and `lqr_gain_schedule`.
- **Added nine decisions:**
  - the wiring layer;
  - Adam's form;
  - the reference port;
  - the four unreviewed areas: the workspace scene, the Gymnasium bridge, `check_env`, the C export;
  - the catalog's support rule;
  - the catalog's looks.
- **(F2) Revised three of F1's recommendations on new evidence:**
  - keep the frozen compiled form (§5.2.2);
  - keep the parameter descriptors (§5.2.5);
  - remove `expose_state` with no warning period (§5.2.9).
- **Confirmed the rest by test or by re-read:** 73 of 84 round-2 reasons as written; the other 11 amended, none refuted (B2).

**What stays open:**
- **(F2)** at least 21 pieces were never built, so they are designs only (§8);
- the wiring layer's rewrite is unmeasured;
- about 28 decisions are yours (§5.5).

---

## 2. The recommended library, area by area

Every verb a student writes stays word for word: `compute_trajectory`, `linearize`, `lqr`, `solve`, `plot_*`, `animate`, `game`, `evaluate`, `compare`. So do the operators `>>`, `@`, `+` and `%`, and the plant's page (`f`, `h`, ports, `params`). What changes is underneath, plus a short list of public names (§5).

### 2.1 Core: modelling, wiring, compile, the sampled loop, parameters

**The shape** (built in C1, extended in C2 and C3):

| Module | What it is |
| --- | --- |
| `system.py` | The page; one section of verb delegations per kind (`System`, `DynamicSystem`, `StepSystem`). |
| `diagram.py` | Read off one compile. |
| `compile.py` | One `Compiled` class: `f`, `h`, `output`, `signal`, `step`, `rollout` with a `rate=` hook, `jacobian`. Nested diagrams are walked by path. |
| `sampled.py` | `%`, `discretize(solver=, substeps=)`, `exact_hold`. |
| `linear.py` | `StateSpaceSystem` plus `LinearizedSystem` (ruling 11: the matrices stay methods `A(t, params)`, as KNOWN_ISSUES records). |

**The public surface:**
- **Stays:**
  - the state, readable as `x`;
  - `closed_loop` with its `Sum` insertion and `True` edge inputs, `feedback`, `filter=`, `observer=`;
  - `expose`, `autowire`, `Demux`;
  - `discretize`, `exact_hold`;
  - `GeneralizedMechanicalSystem` as a child of `MechanicalSystem`;
  - every standard block and every mathematical object;
  - **(F2)** the frozen compiled form and the parameter descriptors (§5.2.2, §5.2.5; each is your call).
- **Goes:**
  - the nine evaluator classes;
  - the interpreted reference evaluation, and with it `flatten=`;
  - `kind=` and `NativeSampledSystem`;
  - `expose_state`: **(F2)** removed with its callers in one sweep, with no warning period (the no-shim ruling, §5.2.9);
  - the facade mixins;
  - `LTISystem`, `ConstantMatrices`, `OperatingPoint`.

**Evidence:**

| Claim | Evidence | Mark |
| --- | --- | --- |
| One compile runs everything in the hard set, the tutorials and jaxnet | The C sweeps; the harness's trap saw no use of today's compile | M |
| A nested diagram, read by path, equals the flat compile | gap 0 (C1 `test_spine.py`) | M |
| The plant integrated inside the tick equals a hand loop | gap 0.0 (C1) | M |
| `discretize(substeps=)` and the exact hold agree | 3.9e-15 (C1) | M |
| The shared part is held once | ẍ = −4, gradient −2, the family exact (C1, D1) | M |
| The linear class | byte-identical on every linear notebook; 1.8 to 10 times faster with JAX (C1, D2) | M |
| The `Sum` insertion with `True` inputs is a hard requirement | the drone flagship calls `closed_loop(ctl, plant, reference=False, disturbance=True)` (examples/drone_learns_to_fly_with_PPO.py:153; also tutorial advanced/05) | read |

**What round 3 adds to the core** (each fix E unless marked):

| Fix | Source | Size | Section |
| --- | --- | --- | --- |
| The boundary converts on the host and casts every parameter leaf | D1 #2, #3; D2 cause 1 | ≈15 lines; 200 µs → 22–44 µs a call (D2 probe, M) | §7 |
| The compile is cached per system for the derivative verbs | D2 cause 2 | <10 lines | §7 |
| The judge's cost-rate closure is built once | D2 cause 3 | ≈10 lines | §7 |
| `discretize(diagram)` integrates the flowing leaves jointly | C3; D1 #4 | not sized | §7 |
| A tick law in a flow diagram is refused | D1 #6 | ≈5 lines | §7 |
| `step` on a continuous system returns `x⁺` | D1 #7 | 1 line | §7 |
| A split given at a traced alias path is refused | D1 #1 | ≈5 lines | §7 |
| The held command goes back into the loop's step state | §5.2.4 | — | §5.2.4 |

**Not built, so unproven:**
- multi-rate loops (the prototype refuses them; D1 3c);
- the per-tick host seam;
- the plant-side merge rule;
- the mechanical child class;
- **(F2)** the parameter decision of §5.2.5 in either form: the prototype rebinds, which is round 2's pick (a), now rejected.

**The largest open item: the wiring layer.**
- No round-1 prototype carries the surface round 2 restored, so the integrated diagram runs on today's 1,689-line wiring layer (R, C1).
- The prototype replaces only how a diagram is evaluated.
- Rewriting the layer to round 2's assumed ≈300 lines is unmeasured (§5.2.10).

### 2.2 Simulation

**The shape:**
- `Simulator.solve` reads top to bottom: `u(t)`, then one of three branches (no state, `solve_ivp`, fixed step on core's rollout), then a `Trajectory`.
- `scipy` is the only SciPy preset; there are no solver classes.
- The live session has five named blocks.

**Stays:**
- `rk4` and `euler`;
- the live keywords `renderer=None`, `input=None`, `tf=`, `sim_dt=`, `camera_axes` and a duck-typed `output=`;
- `u(t)` at RK4's stages;
- `port=` (overturned, §5.4.1).

**Goes:**
- the solver classes, `solver_warnings=`, `sync=`, `max_steps`;
- `last_traj`, `last_solve_time_s`, `last_solve_ivp_solution`, and `last_debug` (overturned, §5.4.1; **(F2)** RULES 2.4 cites `Simulator.last_debug` as its example and is reworded with it);
- `StaticSimulator`, folded in as the no-state branch (DESIGN names it four times).

**Evidence:**
- The integrated `Simulator` runs the hard set (C1 to C3, M).
- In the blind review, `Simulator.solve` wins strongly: 26 against 91 physical lines, 20 against 53 code lines (R, F2).
- The live session's physics: 2.4e-6 against today's 3.8e-5 from a fine RK4 reference (C1, M).

**Amended (§5.4.1):** the live step is the accurate automatic step, capped by the frame budget when a session draws.
- Uncapped, the UR5 game takes 1.8 frame budgets per frame on JAX and 92 on NumPy (D2, M).

### 2.3 The planning problem, the judge, trajectory optimization, the optimizer

**The shape:**
- The judge: `evaluate`, `compare`, and `J(p)` with `J.program(wrt)`. The running cost is integrated by core's `rate=` hook.
- Each transcription is written once on `xp`; collocation, single shooting and multiple shooting are kept (ROADMAP §4.1 names all three).
- The planner keeps its compiled face as a separate object (R148).
- The program has no evaluator layer.
- Optimizer methods: `slsqp`, `l-bfgs`, `ipopt`, `gd`, `adam`, `auto`, plus `n_iterations` and `callback=`.

**Stays:**
- `params`, `solve(params=)`, `solution.params`, `guess=`;
- `penalize_failure` and `failure_cost`;
- `as_step_system`;
- one live plot, passed as a callback;
- the step problem, as one class with two constructors (§2.5).

**Goes:**
- `trust-constr` (**(F2)** DESIGN and RULES 2.7's table list it; both are edited with it);
- `use_hessian`, `program_evaluator`;
- the rebuild machinery;
- `X0=` (reopens R177; DESIGN names it eight times);
- `criterion=` (overturned, §5.4.2).

**Evidence:**

| Claim | Result | Mark |
| --- | --- | --- |
| The integrated trajectory optimization fixes the swing-up | 179 iterations, feasible, J = 9.9735, against today's infeasible 12.198 (C2) | M |
| Multiple shooting agrees with single shooting | \|J_ms − J_ss\| = 4.2e-7 (C2 `test_c2.py`) | M |
| Single shooting solves on NumPy, where today's stops at its guess | J = 3.046 today, against 2.94891 on both backends (C2). **(F2)** This is KNOWN_ISSUES' entry "A NumPy single-shooting plan reports success on incompatible constraints", already planned (TODO §1.1) | M |
| The PID tuning's gradient and optimum are identical | J* = 0.147099 (C2) | M |
| The LQG Monte Carlo is identical | 8.852016318887085 (A1, D2) | M |

**Readability findings, each a fix inside the pick (E):**
- One defect function per transcription, not one `equalities` behind a string switch.
- The judge's run returns a `Trajectory`, not tuples of two lengths.
- The rollout's jit cache moves out of the rollout (also D2's cause 3).

**Not built:**
- the step-problem merge;
- the live plot as a callback;
- the planner base without its rebuild machinery.

### 2.4 The other planners

**The shape:**
- **Value iteration:** one backup, `Q = where(ok, G + γ J_next, INF)`, read three ways: table, loop and matrix-free JAX. It includes the finite-horizon law and the three edge-of-the-feasible-set fixes.
- **The LQR planner:** an adapter over control's Riccati functions.
- **RRT:** LaValle's loop in `solve`.
- **MPPI:** `alpha=` with today's numbers.
- **The MPC block:** today's architecture.
- **Reinforcement learning:** PPO with `features=`, `hidden=` and `log_std_init=`.

**Stays:**
- RRT*, the two extenders, `plot_tree`, `animate_search` and a live-drawing callback;
- `plot_cost_to_go`, **(F2)** including its `is_3d=True` surface (a second value; rule 1 keeps it, §5.3.1).

**Goes:**
- `approximation.py`;
- Dubins, the k-d tree, `metric.py`, `edge.py` (TODO's convergence [ask] proposes the same cut of `planning/search/`);
- REINFORCE, actor-critic, UCB and the unused RL options: **(F2)** ROADMAP §4.1 names them on the GRO860 checklist, so this is your amendment (§5.5);
- the LQR planner's knobs;
- tabular learning and SAC, unless you keep them (§5.5; ROADMAP §4.1 also names both).

**Evidence:**
- The value-iteration notebooks print identical J* values. **(F2)** Four are 2 to 2.6 times faster, one is 1.37 times faster, one is within noise (D2, M).
- The finite-horizon law equals today's at every tested time, and its stage tables agree to 4.5e-13 (C2, D1; M).
- MPPI's lap is round 1's prototype lap exactly (23.174); round 1 showed it lies within today's seed spread (C2 cites round 1; not re-run in round 3).
- RRT reports ∫g dt beside the duration (C2, M).

**Fixes inside the pick:**
- The finite-horizon cost-to-go reads stage 0 at every time (D1 #8, ≈10 lines, E).
- The value-iteration law does not trace on JAX (D2 cause 4; a few lines).
- RRT needs a box `U` (D1 #9, ≈5 lines).
- The backup's form follows `dp.py`. A restyle with the design unchanged gives bit-identical `J` and `π`, and grows from 21 to 37 lines (E's restyle: R and M).
- `LQRPlanner.solve` builds its controller from the `K` it shows (E).

**Not built:**
- RRT* and its callback on the integrated RRT;
- the RL cut (a deletion);
- one Gaussian policy (§2.5).

### 2.5 Episodes: the step problem, the rollout environment, MPPI and RL, and the Gymnasium bridge

**Round 2's rule 5, extended by A1:** an episode's meaning lives in one place, the step model:
- one `StepPlanningProblem`, with a native constructor and `problem.discretize(dt)`;
- the exit rule and the failure charge written as costs;
- one implementation of the Gaussian's numbers, under `GaussianPolicy` and the RL heads.

**The Gymnasium bridge** (A1) becomes one class, `Sys2Gym`, written as the stateful face of the RL environment's `reset` and `step`. It keeps:
- `Sys2Gym(sys, cost, …)` as a problem's constructor;
- `from_problem`;
- `render_mode`;
- the two clipping attributes;
- `SB3Controller`.

`ProblemEnv` and the `termination_is_reached` hook go (TODO K8-4 lists `ProblemEnv` as a removal candidate).

**(F2) A dependency the proposal missed:**
- TODO's convergence [ask] moves `Sys2Gym` and `SB3Controller` to the experimental tier once the SB3 notebooks retire (S49).
- Teaching's newest TODO (branch `claude/intelligent-dijkstra-ypsvy8`, 2026-12-04, not yet on `dev-alex`) retires the two SB3 notebooks at the end of the GRO860 term, and then decides `gymnasium_interface` and `particle_gymnasium_environment`.
- The bridge's rewrite should therefore wait on that decision. If the SB3 notebooks retire, `SB3Controller` loses its last two callers.
- ROADMAP §4.1 still says "`Sys2Gym` + SB3 stay as the external bridge".

**Evidence (A1, M):**
- On four problems, today's `from_problem` and the face on the RL environment's step agree exactly (maximum reward gap 0.0).
- The three GRO860 environments reproduce step for step.

**Cost:**
- The drone environment moves from JAX to NumPy: −246.68970174166395 becomes −246.68970174166392 (M).
- A problem with parameter laws would start to be randomized; no course Gym problem has one.

**Not built:** the merge itself.

### 2.6 Control and analysis

**Stays:**
- linearize first, then analyse;
- the z-domain carried once;
- `minimal=`, with a fallback on large models (§5.1; not built);
- one `TrajectoryFeedback`, with an optional gain past the end and an optional reference port (§5.4.4);
- `Impedance`, `TaskImpedance`, `JointImpedance` and `IntegralImpedance`;
- **(F2)** `ComputedTorque`, `SlidingMode` and `TaskKinematicNullspace` (round 1 kept them at the middle; ROADMAP §4.3 freezes them for GMC714);
- the four sensitivity names, the path-tracking laws, Ackermann and `poles`;
- `P`, `PI`, `PD`, `PID` as separate classes;
- `lqr_gain`, `place_gain`, `kalman_gain` at the root.

**Goes:**
- `modal_analysis`, `linearize_matrices`;
- the region of attraction's simulation method and `basin=`;
- `NeuralPolicy`'s display options;
- the root locus and step response in z;
- `y_filt0`;
- `e_int_min` and `e_int_max` (yours; **(F2)** RULES 2.7's table cites `e_int_min`).

**Evidence:**
- The PID family wins strongly in the blind review (E). Its closed loops are equal to ≈1e-15 (C2, M).
- The Riccati sweep holds A and B at the interval's mean and converges at second order: 0.0113 against 0.637 at ×1 resampling (C2, M).
- The `eps` rule: a given `eps` means finite differences.
  - C1 found the rule needs the verbs' own default `eps=1e-6` to become `None`; otherwise every design silently becomes finite differences.
  - **(F2)** That default appears in 28 signatures across 11 files (R, grep): control and estimation design, linearization, structural, derivatives, modal, the facades and the compiled `jacobian`.

**Not built:**
- the analysis verbs from round 1's prototype;
- `minimal=`'s fallback;
- the reference port.

### 2.7 Estimation (A1)

**Stays as it is:**
- the observer block;
- `kalman`, `luenberger`, `kalman_gain`, `lqg`;
- `method=` and `eps=`, passed through.

**Overturned:** `kalman` stays in `estimation/`, against round 1's control prototype.

**Evidence (A1, M):**
- `cartpole_lqg`, GRO501 C5.1 and the drift off an equilibrium are byte-identical on a 135-line rewrite.
- The GRO860 notes' discrete Kalman filter fits a step system with no core change: 8.3e-17 against the notes' recursion.

**Recommendation:** do not build the discrete filter until its chapter exists (≈30 lines, E).

### 2.8 Graphics

**The shape** (built in C3: 1,082 lines as written, 1,708 at 88 columns; R, F2 recounted). Three pieces that never import each other:
- figures drawn directly with matplotlib, with one `Figure` record;
- scenes: seven shapes plus helpers, one `View` per library, and Meshcat with one pose per frame on the pipelined window;
- the diagram, with Graphviz port tables.

**Stays:**
- `renderer="plotly"` on the line plots, through a three-layer line description;
- the Plotly live plot;
- the layered matplotlib frames, which must be built;
- Meshcat pipelining;
- the seven shapes with `Rod`, `ExtrudedPolygon`, `arrow`, `torque_arc`, `point_pose`, `ground_line`, `spring_between`;
- `camera=` in its constant form, and `sys.render`;
- **(F2)** `plot_cost_to_go(is_3d=True)` and the other 3-D surfaces.

**Goes:**
- the seven-layer `FigureSpec`;
- the Plotly animation renderer (yours: it reverses the 2026-11-24 ruling, §5.5);
- the 3-D matplotlib animation;
- **(F2)** `animate(is_3d=)`, but not the surfaces' `is_3d=`. The animation callers to edit:
  - GRO501 C5.5 (2 calls; on Meshcat, where the keyword has no effect);
  - teaching `robotics/ur5_joint_impedance.py`;
  - jaxnet: 7 calls in 5 files (R, git grep);
  - RULES 2.7's naming table, which cites `is_3d`;
- the diagram exporter interface;
- the MPC overlay classes;
- the callable `camera=`;
- `Animator.render_frame`.

**Evidence:**

| Claim | Result | Mark |
| --- | --- | --- |
| Graphics alone (today's library with only the new graphics) redraws today's pictures | 2,609 of 2,615 plot items, 56 of 60 calls, across the 34 cases (C3 graphics mode) | M |
| Meshcat sends far less | 11 against 98 commands; 2.1 against 20 kB a frame (C3) | M |
| The seven shapes cover the catalog | 775 drawing objects of 57 looks convert, extents kept (A2) | M |
| Round 1's `arrow` and `torque_arc` needed fixing | fixed in C3 (A2's finding) | M |
| Without the layered frames, playback is slower | notebook player 3.2x, GIF 1.8x (D2) | M |

**Not built:**
- the three-layer line description;
- the layered frames and the live plot;
- Meshcat's page reuse;
- the dynamic-programming sweep's colour scale;
- 15 plot modules still on today's figure description;
- the skins rewritten onto the shapes (mapped only).

### 2.9 The workspace scene (A1): tracks, scenes, clearance and corridor fields

**The shape:**
- The math moves to `core/geometry/`; the plots and `TrackCorridorOverlay` move to `graphical/`. This is the planned geometry move (A3, v0.5), done in the same change.
- One `ProbeField(Field)` replaces four field classes. Each verb writes its equation, `c(x) = minᵢ(clearance(pᵢ) − rᵢ)`, where it is called.
- `mount` returns a plain `Body`; there is no `CollisionBody` abstract class.

**Stays:**
- every verb: `scene.clearance_field`, `track.corridor_field`, `track.distance_field`, `scene.cost_field`, `.as_set()`, `.as_cost()`;
- `point_probe`, `disc`, `car_outline`, multi-frame `mount`;
- `GaussianField`;
- the scene, track and 2-D cost-raster plots, the clearance contour and the density heatmap;
- `TrackCorridorOverlay`. TODO's row calling it a "dead module" is wrong: it has hard callers.

**Goes:**
- `CollisionBody`, `ClearanceField`, `CostDensityField`, `PathDistanceField`, `CorridorMarginField`: importable today, but no caller names them;
- the scene plot's `body=`/`states=` overlay (tests only);
- the 3-D cost surface of the workspace plot (frozen workbench log only).

**Evidence (A1, M):**
- 16 of 16 fields byte-identical, plus 12 of 12 jitted gradients.
- DESIGN's parameter path is unchanged; the shared-plant gradient matches (dc/da = −0.11409).
- One MPPI solve and one SLSQP solve of the racecar problem give identical plans.

### 2.10 The catalog: plants and skins (A2)

**The recommendation: the middle.** Keep the 36 plant classes that a script, a course gate or the research uses (51 today, R).

| Family | Keep | Leave the supported set (to `experimental/catalog/`, per K8-3) |
| --- | --- | --- |
| Pendulums | `Pendulum`, `InvertedPendulum`, `CartPole`, `NoisyCartPole`, `NoisyPendulum` | `DoublePendulum`, `Acrobot` (equal at input `[0, u]`, M; two benchmark scenarios re-pinned), `RotatingCartPole`, `UnderactuatedRotatingCartPole`, `TwoIndependentPendulums` |
| Mass-spring-damper | `SingleMass` | the floating chains (parameter twins, M); `TwoMass`/`ThreeMass` are yours |
| Equation level | `DoubleIntegrator`, `Lorenz` | `TripleIntegrator`, `VanDerPol` |
| Three bodies | `ThreeBody` (teaching) | — |
| Contact | — | `BouncingSpheres`, to the benchmarks |
| Manipulators | `UR5Manipulator`, `TwoLinkManipulator`, `ThreeLinkManipulator` (the GMC714 gate), `FiveLink`, `KinematicManipulator` (its arm in `__init__`) | `OneLinkManipulator` |
| Aerial | `Drone2D`, `Rocket` | `Plane3D` and its skin, the three drone variants; `Plane2D` is yours |
| Marine | `Boat2D`, with the current as a parameter | — |
| Vehicles | the whole car ladder, the racecar presets **(F2: kept as thin preset classes, ruled 2026-11-11)**, the 3-D car, the tires, the terrain | `MountainCar`, `TerrainBlock`, `Slope`; `QuarterCar` is yours |
| Skins | what the kept plants draw with | `plane_skin_3d`, `plane_airframe_3d`, `car_skin_3d` |

**Inside the kept pages:**
- the 72 copied label lines go (R);
- the near-duplicate car sensor methods merge on the base's hook (≈60 to 75 lines, E);
- the mass-spring-damper chains build `C` and `D` on `xp`;
- **(F2)** the twins merged are the floating chains and the current boat. `UdeSRacecar` stays its own thin class beside `KinematicBicycle`, by the 2026-11-11 ruling.

**The textbook form:** 78 % of the 288 equation paths pass every mechanical RULES §5 check (M). Only 39 % of a page's lines are equations (M).

**A rule to fix first:** the catalog clean-up's support rule (K8-3, ruled 2026-11-07) counts only kept demos, course notebooks and the tutorial.
- As written, it would move the GMC714 gate's `TwoLinkManipulator`, `ThreeLinkManipulator` and `LongitudinalTorqueCar` to the experimental tier.
- The course checklists (ROADMAP §4.2 and §4.3) must count.
- **(F2)** The GRO501 staff notebooks (`gro501-guide/staff/proceduraux/procedural3.ipynb`) name `TripleIntegrator`. They already use names gone today (`ProportionalController`, `DynamicController`), so they count only if you revive them.

### 2.11 The C export (A1)

**Recommendation:** move `experimental/c_export/` (433 lines R, outside the wheel) and its demos to workbench `prototypes/`.
- Nothing in the hard set, the courses or the research calls it.
- It exports `f` only, not the output `u` or a discrete step (A1, M on 9 systems).
- **(F2)** The move removes `c_export`'s flagship-smoke exception and its `check_wheel` rows (TODO K9). It does **not** remove `experimental/`: the 2026-11-07 ruling (TODO K8-3, ROADMAP §5.4) makes `minilink/experimental/catalog/` the home of the unsupported plants, out of the wheel. Removing the tier would need you to rule that those plants are deleted instead.

---

## 3. The lines at each point of the spectrum

### 3.1 How to read the figures

- **Today:** 49,086 code lines (R; B1, F2 recounted), 48,653 of them in the wheel.
- **Round 2's area figures are estimates built on prototype counts as written.** Formatted at 88 columns, each round-1 prototype grows by its own factor (R, E's `prototype_lines_formatted.txt`):

  | Area | Factor at 88 columns |
  | --- | --- |
  | Core | 1.18 (reviewer A) / 1.12 (reviewer B) |
  | Simulation | 1.02 |
  | Trajectory optimization | 1.32 |
  | Planners | 1.00 |
  | Control | 1.00 |
  | Graphics | 1.50 |

  A RULES §5 pass adds 5 to 10 % beyond the formatter. That is an estimate from one restyled function.
- **Each range runs:**
  - from the round-2 figure as written, with the wiring rewritten (low end);
  - to the figure at 88 columns, styled, with today's wiring layer kept (high end).

  The arithmetic is in `totals_r3.py`. The format factor is applied to the whole area estimate, so the upper ends may overstate (E).
- **(F2)** The critic's revision keeps the descriptors (≈+75, E) and the frozen form (size unmeasured, not in the table).

### 3.2 Per area

| Area | Today (R) | Hard cut | Middle | Light trim |
| --- | ---: | ---: | ---: | ---: |
| Core | 11,219 | ≈ 2,290 – 4,110 | ≈ 4,330 – 6,020 (+≈75 descriptors, F2) | ≈ 7,000 – 8,000 |
| Simulation | 2,072 | ≈ 445 – 500 | ≈ 665 – 750 | ≈ 1,400 |
| Planning problem, judge, trajectory optimization, optimizer | 7,665 | ≈ 1,960 – 2,840 | ≈ 2,640 – 3,830 | ≈ 5,820 |
| Other planners | 6,079 | ≈ 1,415 – 1,560 | ≈ 2,575 – 2,835 (+250 tabular, +260 SAC if kept) | ≈ 5,370 |
| Control and analysis | 4,217 | ≈ 1,200 – 1,320 | ≈ 2,060 – 2,270 | ≈ 3,860 |
| Graphics machinery | 7,306 | ≈ 1,350 – 2,230 | ≈ 2,010 – 3,310 | ≈ 6,500 |
| *Wiring layer, if today's is kept* | in core | 0 – +1,389 (R) | 0 – +1,389 (R) | in light |
| *Round-3 fixes* | — | ≈ +100 | ≈ +100 | — |
| Catalog plants and skins | 8,258 | ≈ 4,150 – 4,250 (4,393 kept, M) | ≈ 5,800 – 6,000 (6,240 kept, M) | ≈ 7,600 – 7,900 |
| Workspace scene | 999 | ≈ 245 | ≈ 325 | ≈ 840 |
| Estimation | 206 | ≈ 110 | 135 (M) | ≈ 190 |
| Gymnasium bridge | 221 | ≈ 90 | ≈ 100 | 151 (M) |
| C export (outside the wheel) | 433 | 0 | 0 (to the workbench) | 433 |
| Package `__init__` files | 411 | 411 (held) | 411 (held) | 411 (held) |

### 3.3 The library

| Point | Library as written, wiring rewritten (A) | Library in house form, either wiring (A) | Share of today | What it breaks |
| --- | ---: | ---: | ---: | --- |
| Today | 49,086 (R) | 49,086 | 100 % | — |
| Light trim | — | ≈ 39,600 – 40,900 | 81 – 83 % | nothing |
| **Middle (recommended)** | ≈ 21,200 – 22,000 | **≈ 24,700 – 27,600** (F2: +≈75 descriptors; frozen form unmeasured) | **50 – 56 %** | §4: tests and benchmarks pinned to removed names; the named course edits; nine jaxnet tests before the fixes in §5 (two clear with the overturns); the tutorials rewritten to fit |
| Hard cut | ≈ 13,800 – 14,900 | ≈ 16,000 – 19,200 | 33 – 39 % | as the middle, plus the GMC714 gate's plants, 16 teaching scripts, 3 tutorials, `car_outline`, `disc`, and jaxnet's rigid bodies at the core's hard cut |

**Against round 2.** B1 restated round 2's middle on today's tree as 24,813 to 25,373, with the outside areas held at 10,528. Round 3 shrinks the outside row by about 3,600 to 3,750 lines (A1, A2), and the format factor and the wiring layer add about 3,500 to 4,150 back.

**One measured anchor:**
- The integrated package at 88 columns, without its activation module and graphics, is 4,896 code lines (R; F2 re-added F1's per-area counts).
- It stands for about 13,000 lines of today's code: 38 % (A).

**The wheel** (D2): a wheel built from the prototype's files is 16 to 24 % smaller (826 to 909 kB, E for the constructed trees, against 1,084 kB measured for today's). Import time does not move: 0.80 against 0.81 s (E, from measured parts).

---

## 4. What changes for each course notebook and research user

The source is the C3 sweep: the whole prototype against today's `dev-alex`, seeded, with tolerance |gap| ≤ 1e-6·max|today| + 1e-9 (M). The course lists were read on teaching `origin/dev-alex` (e5dbe80).

**(F2)** Teaching has one newer unmerged branch, `claude/intelligent-dijkstra-ypsvy8` (dfd3d3a, 2026-12-04, a TODO only), read by F2.

### 4.1 GRO501 (6 notebooks)

| Notebook | What changes | Cause |
| --- | --- | --- |
| C5.1 `numpy_linear_systems` | nothing; 46 saved numbers and 167 printed numbers identical; 10x faster with JAX | linear class (D2) |
| C5.3 `cartpole_static_controller` | nothing | — |
| C5.4 `cartpole_dynamic_controller` | `eps=0.01` now means finite differences: `A[2,1]` reads 0.98092 instead of 0.981; the trajectory moves 7.9e-7 | defect 3, pick (b) |
| C5.5 `racecar_lqr_to_mpc` | **edits:** MPPI's `control_cost=1.0` becomes `alpha=1.0`; **(F2)** `animate(..., is_3d=True)` loses the keyword (2 calls; on Meshcat). The MPPI lap moves (23.174 against 23.143); the SLSQP lap command moves 0.0344. 4.2x slower on the prototype until the held command returns to the state (§5.2.4) | defect 8; rule 1; §5.2.4 |
| `transfer_function_analysis` | nothing; 5x faster with JAX | linear class |
| `ode_simulation` | nothing | — |

### 4.2 GRO860 (13 notebooks)

| Notebook | What changes | Cause |
| --- | --- | --- |
| `drone_ppo` | nothing | — |
| `pendulum_value_iteration` | J* identical; 2.6x faster; the sweep animation's opening frame (colour scale not built). `plot_cost_to_go(is_3d=True)` stays (F2) | value-iteration engine |
| `grid_world_value_iteration` | J identical; **an edit:** exercise 2's `backend="loop"` becomes `method="loop"` (3 calls, F2 grep); the KNOWN_ISSUES entry now (still missing, F2 checked) | defect 10 |
| `pendulum_value_iteration_vs_lqr` | identical; 2.4x faster | — |
| `cartpole_lqr` | the swing-up reference converges (179 iterations, J 9.97 against an infeasible 12.20); the printed Riccati gains change; `loop_fin.traj.u` loses `TimeVaryingFeedback`'s reference port unless kept; it imports `lqr_gain_schedule` and never calls it | defects 1, 7; §5.4.4; §5.5 |
| `double_integrator_minimum_time` | edge cells: residual 0.47 → 0.0006; J* and arrival times as printed by C2 | defect 6 |
| `double_integrator_policy_evaluation` | edge cells: J* moves 0.0495 relative at the edge; speed within noise (F2) | defect 6 |
| `line_sgd` | nothing | — |
| `pendulum_cost_to_go_approximation` | J moves 0.0043 (float64 value iteration and edge cells) | C2 fix, defect 6 |
| `pendulum_value_iteration_vs_lqr_vs_ppo` | identical | — |
| `gymnasium_interface` | not run (no `stable_baselines3`). The environments are step-identical (A1); the drone's return moves in the last digit once the bridge sits on the RL environment; `check_env`'s observation space (§5.6). Its future is your call after the SB3 retirement (§2.5) | §2.5 |
| `particle_gymnasium_environment` | exercise stub; environment identical (A1). **(F2) an edit:** its custom system passes `expose_state=True` (one line) | §5.2.9 |
| `pendulum_value_iteration_vs_lqr_vs_ppo_sb3` | not run (no `torch`); environment identical; teaching's TODO retires it at the end of the term | §2.5 |

**(F2)** On edge cells:
- Round 2 counted seven heatmaps that change at edge cells. Round 3 did not re-count them.
- C3's sweep shows numbers moving in three DP notebooks: `double_integrator_minimum_time`, `double_integrator_policy_evaluation` and `pendulum_cost_to_go_approximation`.

### 4.3 GMC714 (winter term, moving from pyro)

**No change:** the whole ROADMAP §4.3 checklist stays on the teaching surface through the term. **(F2: completed from ROADMAP §4.3.)**
- plants: `KinematicBicycle`, `TwoLinkManipulator`, `ThreeLinkManipulator`, `UR5Manipulator`, `LongitudinalTorqueCar`, `DynamicBicycle`, `Pendulum`, `CartPole`;
- laws: `Impedance`, `TaskImpedance`, `JointImpedance`, `IntegralImpedance`, `ComputedTorque`, `SlidingMode`, task-space position control with a nullspace posture (`TaskKinematicNullspace`);
- tools and verbs: `sys.plot_phase_plane`, `linearize`, `TrajectoryOptimizationPlanner`, `RRTPlanner`, `QuadraticCost`, `DynamicSystem` (for the adaptive law), `Manipulator`.

The catalog support rule must count this gate (§2.10).

**(F2) What was read:**
- the eight GMC714 homework PDFs in the website repository (`pdf/GMC714_Devoir1` to `Devoir8`);
- pyro's two GMC714 scripts (`examples/courses/udes_gmc714/`).

The homework matches ROADMAP §4.3 week by week: computed torque, sliding surface and adaptive control in homework 5; trajectory optimization of a pendulum with `Q`, `R`, the torque limit, `n` and `dt`, then RRT on a cart-pole, in homework 8. The lab code itself sits in Google Drive Colab links, which cannot be reached here.

### 4.4 The examples (15 scripts)

All run (C3, M). The numbers that move:
- `cartpole_swingup_trajopt`: defect 1.
- `pendulum_compare_planner`: defects 2 and 9; TrajOpt's simulated J moves 41.22 → 42.18, and RRT reaches its goal at seed 0.
- `racecar_dynamic_mpc`: SLSQP's sensitivity; laps 28.6 → 27.8 m.
- `racecar_kinematic_mppi`: **an edit**, `control_cost=` to `alpha=`.
- `pendulum_mpc_autotuning`: Adam's form; tuned J 0.7604 → 0.7434 (§5.4.3).
- `pendulum_pid_autotuning`: the printed parameter dict loses `e_int_*`; the gains are identical.
- `pendulum_classical_control`: the model printout loses `x (2)` (`expose_state`).
- The four games: the live step (§5.4.1).

### 4.5 Tutorials (soft: rewritten to fit the library)

9 of 18 run on the prototype (C3, M). The 9 failures:
- `advanced/01`: `kind=`;
- `core/06` and `advanced/05`: keyword-only `rollout`, which round 3 overturns, so these return;
- `core/01`: `Simulator.solver_mode`;
- `core/07`: `program_evaluator`, and its `pid.params = program.unpack(z)[...]` line under option (c) of §5.2.5 (unaffected under the revised pick (b));
- `core/09`: `FigureSpec`;
- `advanced/02`, `advanced/03`, `showcase_minilink`: the RRT animation, the MPPI futures plot and the live plot, all unbuilt.

**(F2)** Two more tutorials need text edits:
- `core/02` explains `diagram.params = tree` (an edit only under (c));
- `core/08`'s signature table lists `control_cost=`.

### 4.6 jaxnet (research; never edited by this work; its `dev` pins minilink `dev`)

**On the prototype today** (C3, M): 6 of 6 demos run, and 137 of 146 tests pass. The nine failures:

| Tests | Count | Cause | What clears it |
| --- | ---: | --- | --- |
| `test_flying`, three `minirig_design` | 4 | positional `rollout` | the overturn in §5.2.1 |
| `minirig_analysis` | 2 | `compute_trajectory(port=)` (`demos/minirig_analysis.ipynb` passes it twice; F2 confirmed) | the overturn in §5.4.1 |
| `test_solvers` | 1 | `SampledSystem(kind="plant")` (`tests/test_solvers.py:231`) | jaxnet drops `kind="plant"` |
| `femnet_tow` | 1 | the `discretize(diagram)` defect: the tow drifts 0.073 m/s, and the pull is off by up to 2.1 MN | the fix in §7 |
| `getting_started` door loop | 1 | not traced | open (§7) |

**What else changes for jaxnet:**
- `NetStep`'s `self.params = net.params` (inside `__init__`) shares the net's dict as documented, under either form of §5.2.5.
- **(F2)** `tests/test_params.py:85` and `:89` assign `block.params = …` after construction and restore it afterwards. They keep working under the revised pick (b); under (c) they fail.
- `M` stays, so there is no rename of `def M` to `def H` (§5.2.11).
- `compute_internal_signals_dict` is kept for borrowed importers.
- `minimal=False` stays. The default would no longer crash once the fallback is built (not built, F2).
- `Rod`, `ExtrudedPolygon` and `render` stay, as do `renderer=None`, `input=None`, `tf=` and `sim_dt=`.
- **(F2)** `is_3d=True`: 7 calls in 5 files change if `animate(is_3d=)` goes (round 2 said 5).
- `femnet_tow` took 30.7 against 13.2 s (a single run, not repeated).

### 4.7 Workbench (research)

| Prototype | What changes |
| --- | --- |
| `dynamic_supervisor` | reads `driver.subsystems["mpc"].pv` through `mpc % dt`, so the clocked view must forward attribute reads (§5.2.3). `simulate` did not finish on the prototype (>2,400 s against 538 s) until the held command returns to the state. `evaluate`: the judge holds the input at the last sample, a defect to fix (§7). `tune` needs `cyipopt` (both sides). **(F2) an edit:** `supervisor/drivers.py:730` passes MPPI's `control_cost=1.0`. Path helpers (4 files), `guess=`, `params`, `corridor_field(...).as_set()` and `TrackCorridorOverlay` all stay. |
| `dynamic_supervisor/simulate_friction` | needs multi-rate loops: not built (§8) |
| `friction` | `racecar_mu_mpc`: 699 against 120 s until the held command is fixed. `racecar_friction_estimation`: the live step moves its run. `car_outline`, `UdeSRacecarDyn` and the car's sensor ports stay. |
| `models.py:228` | `car.params = …` after construction: unchanged under the revised pick (b); **an edit** under (c) |
| `estimation.py` | `autowire` stays at the middle |
| new | receives the C export (§2.11) |

### 4.8 Teaching beyond the course lists

At the middle point, nothing teaching uses leaves, except:
- `motion_planning/holonomic_robot_rrt_star_live.py` keeps working only if the live-search callback keeps the name `LiveSearchPlot`;
- **(F2: names corrected after teaching's style pass)** `discrete_time/integrator_multi_rate.py` and `mpc/bicycle_mpc_dual_rate.py` need multi-rate loops (not built);
- **(F2)** scripts and topic notebooks that need edits:
  - `discrete_time/fibonacci.py` (`expose_state`);
  - `mpc/racecar_cone_avoidance_mppi.py` and `mpc/racecar_kinematic_mppi.py` (`control_cost=`);
  - `classical_control/frequency_response.ipynb` (`LTISystem`);
  - `robotics/ur5_joint_impedance.py` (`animate(is_3d=)`);
  - `trajectory_optimization/cartpole_trajectory_lqr.py` (defect 7's gains);
- **(F2)** no teaching script uses `TwoMass` or `ThreeMass` (grep of teaching `origin/dev-alex`, the examples and workbench; A2 agrees). F1's "three scripts" is withdrawn.

**Teaching documents to correct (yours):**
- `numpy_linear_systems` says SciPy's `place_poles` implements Ackermann;
- the dp-notes link `minilink/control/lqr.py`.

**(F2) GRO501's staff notebooks** (`gro501-guide/staff/`, the procedurals and two solutions) name `LTISystem` in four notebooks and `TripleIntegrator` in one. They also use names that no longer exist today (`ProportionalController`, `Controller`, `DynamicController`, `StateFeedbackController`), so they are already out of date. Whether they are revived is your call.

---

## 5. The decisions, in order

**The order:**
1. Today's defects: each moves a number, and none needs a cut.
2. The core, as one change, because every area is rewritten on its surface.
3. The rules that cut across areas.
4. The areas.
5. The unreviewed areas and the catalog.

### 5.0 Where round 3 confirmed or overturned round 2

| Round-2 pick | Round 3 | Evidence |
| --- | --- | --- |
| Core 4(ii): plain attributes, an assignment rebinds | **overturned:** F1 picked (c), refuse a whole-tree assignment; **F2 revises to (b), keep the descriptors** | B2 `test_assignment_ruling.py` (the stale holder, M); D1 #5 (stale compile, M); F2: (c) contradicts DESIGN's read-back idiom and jaxnet's test (read) |
| The sampled loop drops the held command from its state | **overturned:** keep the hold in the step state | C2, C3, D2: 4,973 MPC solves against 600; 4.2x (M) |
| Defect 4 (a): the automatic live step | **amended:** capped by the frame budget when drawing | D2: UR5 92 budgets on NumPy (M) |
| Core 10: `H` as the one mass-matrix name | **overturned:** keep `M` on the child, `H` on the parent | B2; F2 read vehiclemodeling.tex:273–296 (H(q) in configuration space, M_b in the body frame) |
| Sim 9: drop `port=` at the middle | **overturned:** keep | jaxnet `minirig_analysis.ipynb` passes `port=` twice (read); C3: 2 tests fail without it (M) |
| Trajopt 5a: keep `criterion=` at the middle | **overturned:** drop | B2: no caller (read) |
| Sim 4: keep `last_debug` | **overturned:** drop | B2: RULES 2.4 allows it but does not ask for it (read) |
| Core 1: `rollout` keyword-only | **overturned:** keep today's positional order | C3: 6 callers (M) |
| Round 1's control prototype: `kalman` in `control/` | **overturned:** stays in `estimation/` | A1 (M, read) |
| Core 1: drop the frozen form | **amended, yours; F2 recommends keeping it** | B1: 10.4–11.6 against 12.1–14.0 µs per call (M); F2: 1.19x and 1.24x per 1000-step rollout (M); B2: your explicit ask (read); DESIGN records its reason |
| Graphics 2: drop the Plotly animation | **amended, yours:** it reverses the 2026-11-24 ruling | B2 (read) |
| Defect 3 (b): a given `eps` means finite differences | **amended:** the verbs' own `eps` default becomes `None` (28 signatures, F2 R) | C1 (M) |
| Control 4: one `TrajectoryFeedback` | **amended:** an optional reference port (≈6 lines) | C2 (M) |
| Trajopt 3: one body per transcription on `xp` | **amended:** one defect function per transcription | E (blind) |
| Rule 6: `lqr_gain_schedule` importable | **amended, yours** | B2 (read) |
| Rule 1 (F2): `expose_state` with a warning for one release | **amended by F2:** no warning; removed with its callers in one sweep | the no-shim ruling (QUESTIONS "Toward v1.0", 2026-10-27 and 2026-11-03; ROADMAP §5) |
| Core 9v: `autowire` at the middle | **confirmed, reason corrected:** a convenience with three users | B2 |
| Core 1, 2, 3a, 3d, 3e, 4b, 5, 6, 7, 8, 9ii | **confirmed by test** | C1 to D1 (M) |
| Defects 1, 2, 3, 5, 6, 7, 8, 9 | **confirmed:** today fails each; the prototype passes | D1, C2 (M) |
| Planners 1, 2; trajopt 1, 2, 7, 8; control 11, 12 | **confirmed by test** | C2 (M) |
| Graphics 4, 8 | **confirmed by test** | C3, A2 (M) |
| Rule 5: the episode in the step model | **confirmed and extended:** the Gymnasium bridge joins it | A1 (M) |

### 5.1 Today's defects (on today's code, first)

**(F2)** How each defect is known:
- **reproduced as a test that fails on today** (D1 `test_defects.py`): 1, 3, 5, 7, 8 and 11;
- **measured on the C sweeps:** 2, 6 and 9;
- **measured by C1 and D1:** 4;
- **read in the notebook:** 10;
- **reproduced on the prototype, which borrows today's pilot** (D1): 12.

1. **The swing-up stops infeasible at 100 iterations.**
   - Pick: 500 iterations by default. It converges in 179 (M).
   - The GRO860 `cartpole_lqr` reference changes.
2. **An open-loop plan is scored on its knot spacing.**
   - Pick: the solution's step, capped by the automatic step (41.22 → 42.18, M).
3. **`linearize(eps=)` is ignored under JAX.**
   - Pick: a given `eps` means finite differences, **and** every verb's own `eps=1e-6` default becomes `None`.
   - **(F2)** That default sits in 28 signatures in 11 files (R, grep).
   - One GRO501 notebook moves 7.9e-7.
4. **The live game's physics step depends on the machine.**
   - Pick, amended: the automatic accurate step, capped by today's budget calibration only when a session draws live, with a warning naming the step used.
   - Headless runs (`renderer=None`) are deterministic.
5. **The automatic RK4 on JAX breaks ROADMAP §4.1's gate 2.**
   - Pick: drop it. Measured: 5.3e-4 apart, then 0.
6. **Value iteration at the edge of the feasible set.**
   - Pick: all three fixes. The minimum-time residual falls 0.47 → 0.0006 (M).
   - Round 2 counted seven GRO860 heatmaps changing at edge cells (not re-counted; C3 shows three notebooks moving).
7. **The Riccati sweep holds `A(t)` at the left sample.**
   - Pick: the interval's mean; it converges at second order.
   - **(F2)** One GRO860 notebook (`cartpole_lqr`) and one teaching script (`cartpole_trajectory_lqr.py`) print different gains.
8. **MPPI's `control_cost` means "off" at 1.**
   - Pick: rename it `alpha`, with today's numbers. The old name is refused loudly.
   - **(F2)** The callers are five call sites in three repositories, plus tutorial core/08's table:
     - `examples/racecar_kinematic_mppi.py`;
     - GRO501 C5.5;
     - teaching `racecar_cone_avoidance_mppi.py` and `racecar_kinematic_mppi.py`;
     - workbench `drivers.py:730`.
   - Only C5.5 waits for the end of a term.
9. **RRT's `path_cost` is a duration.**
   - Pick: report ∫g dt in the record, and keep path length as RRT*'s rewiring criterion.
10. **GRO860 `grid_world` passes `backend="loop"`.**
    - Pick: the notebook edit between terms, and the KNOWN_ISSUES entry now (still missing).
11. **`minimal=True` crashes on large models.**
    - Pick: fall back to the raw realization with the existing warning.
    - Not built: both sides crash on 276 states (M).
12. **The released key commands 0, not the trim.**
    - Pick: return to the port's nominal value. Not built.
13. **Found in round 3:**
    - **(F2)** single shooting on NumPy stops at its guess (C2: J 3.046 against 2.949, M). This is not new: KNOWN_ISSUES records it, with its fix row in TODO §1.1. The integrated transcription fixes it;
    - `ProblemEnv.step`'s docstring misstates the failure charge (A1);
    - the C export's demo comment restates a gain it no longer has (A1);
    - `examples/pendulum_mpc_autotuning.py` says the class default is L-BFGS, but `"auto"` picks SLSQP (C2).

**Dependencies.** Each defect stands alone, except:
- defect 3 lands with its 28 defaults;
- defect 8 lands with its five call sites, C5.5 between terms;
- defect 10 lands between terms.

### 5.2 The core: one change, with everything that reads it

These land together: the compile, its rollout and `rate=` hook, simulation's fixed-step branch, the judge, MPPI, trajectory optimization, the SciPy solver and every evaluator-method caller.

1. **One `Compiled` class** (confirmed).
   - It keeps:
     - the canonical boundary, which casts every parameter leaf and converts on the host;
     - the device snapshot;
     - one `rollout` with `vmap`, in today's positional order;
     - the `rate=` hook, built once per judge;
     - gate 1's checks;
     - a compile cached per system for the derivative verbs;
     - today's NumPy speed as the budget.
   - That budget is not met yet: `f` is 1.32x slower and `simulate` 1.75x (2.09x with JAX absent) (D2, M). **(F2)** No cause is measured for either; this is a recovery task.
   - **(F2)** KNOWN_ISSUES' three compiled-evaluator entries (`jacobian` reads live numbers, float32 rates, `t` as a Python float in a gradient) were not checked on the prototype. The rewrite should close or keep each one explicitly.
2. **The frozen compiled form** (amended: yours; **F2 revises the pick**).
   - Context: you asked for "frozen parameters, or parameters as arguments … each as fast as if hard-coded" (`compile-once.md`). DESIGN §4 records the reason it earns its keep: "with the tree as an argument a 1000-step rollout is 13 % slower on a PID loop, 23 % on a three-link arm and 42 % on the racecar".
   - Measured:
     - B1, one `f` call: frozen 10.4–11.6 µs against 12.1–14.0 µs for the device snapshot (about 15 %);
     - **(F2)** one 1000-step JAX rollout on today's library, the parametric form against the frozen form: PID @ Pendulum 1.19x, three-link arm 0.98x, `UdeSRacecarDyn` 1.24x. These are seven alternated rounds of five warm calls in one process on two cores (`critic/bench_frozen_rollout.py`). DESIGN's 42 % does not reproduce; about 20 % on two of three loops does.
   - Options:
     - (a) drop it and its large-leaf branch (size not measured);
     - (b) keep it.
   - **Pick (F2): (b).** F1's reason, "2 µs on a call that costs tens", does not hold: the call costs 12–14 µs, and the rollouts that MPC, MPPI and trajectory optimization run lose about 20 %. Revisit if its own line count proves large.
3. **The sampled loop** (confirmed, with three round-3 conditions).
   - Confirmed:
     - a general hand-wired sampled diagram;
     - the plant integrated inside the tick (gap 0);
     - `discretize(solver=, substeps=)`;
     - the exact hold;
     - `NativeSampledSystem` and `kind=` gone.
   - Conditions:
     - `discretize(diagram)` integrates the flowing leaves jointly (D1 #4: 0.716 off without it);
     - a tick law is refused in a flow diagram (D1 #6);
     - the clocked view `mpc % dt` forwards attribute reads to its source.
   - **Multi-rate is unproven:** it is not built, and it must pass D1's check 3c before the cut lands.
4. **The held command in the loop's state** (overturns C1's pick).
   - Measured:
     - GRO501 C5.5: 341 against 81 s (4.2x) and 4,973 against 600 MPC solves;
     - workbench `simulate` does not finish in 2,400 s;
     - `racecar_mu_mpc`: 699 against 120 s.
   - Options:
     - (a) record each clocked output in the trajectory: this fixes the drawing only;
     - (b) keep the hold in the step state: the textbook sampled-data state `(x_p, u_k)`.
   - **Pick: (b).**
5. **Parameters.**
   - **(i) The shared part held once** (confirmed).
     - Add the refusal of a split at a traced alias path (D1 #1).
     - **Sub-decision (yours):** does the tree show the part at every path that names it (today's behaviour; about 15 of the 92 shared-parameter tests pin this, E) or once?
     - **Pick: at every path, held once.**
   - **(ii) The descriptors** (overturned; **F2 revises the pick**).
     - Context: your ruling of 2026-12-01 (fb00f1a6c) gives the reason: "Adopting the given dict would leave every holder of the replaced dict stale". B2 reproduced it.
     - Options:
       - (a) rebind (round 2): the stale holder returns, and with it D1 #5's stale compile;
       - (b) keep the descriptors and the ruling (≈75 lines, E);
       - (c) refuse a whole-tree assignment after construction.
     - **(F2)** What (c) costs, which F1 understated:
       - it is unbuilt;
       - it contradicts DESIGN §4's rules 3 and 5 (a leaf's assignment "declares it anew"; "a composite's assignment … checks it");
       - it removes the documented read-back idiom `pid.params = tuned["controller"]`, written in DESIGN (about line 1648), `planning/evaluator.py:351`, the `problems.py:739` docstring and tutorials core/02 and core/07;
       - it breaks jaxnet `tests/test_params.py:85` and `:89` and workbench `models.py:228`;
       - it needs the library's own routing (`problems.py:338–351`, `params.py:637`, `wiring.py:129`, `costs.py:406, 591`) rewritten;
       - how an object tells "inside `__init__`" from "after" is not designed.
     - **Pick (F2): (b)**, today's tested contract. (c) stays the option if you want the descriptors gone, with the cost above.
     - The 68 of 92 shared-parameter tests that fail on the prototype were re-run by F2 (M, the same 68). They must be traced before step 2 either way.
6. **The running cost:** one `rate=` hook (confirmed).
7. **Linear systems:** one `StateSpaceSystem` plus `LinearizedSystem` (confirmed).
   - `LTISystem` goes. It is named in one teaching notebook (`frequency_response`, not on a course list) and one tutorial (core/01). **(F2)** It is also named in four GRO501 staff notebooks (§4.8).
8. **Facades:** one section per kind (confirmed; its basis is `TestFacadeMixinMRO`, not a ruling).
9. **Ports** (confirmed):
   - `expose_state` goes. **(F2)** It is removed with its callers in one sweep, with no warning period:
     - the reason: your answers of 2026-10-27 and 2026-11-03 decline a deprecation shim ("no alias or shim ever");
     - the callers: `particle_gymnasium_environment` (GRO860, between terms), teaching `fibonacci.py`, and the four vehicle pages' 8 lines of `outputs["x"].labels`;
     - after the sweep, an unknown keyword is refused by Python itself.
   - Output dependencies default by the system's kind.
10. **The wiring layer** (new).
    - Options:
      - (a) keep today's layer, evaluated by the one compile;
      - (b) rewrite it first;
      - (c) (a) now, then (b) as its own behaviour-preserving step.
    - **Pick: (c).** Up to +1,389 lines until the rewrite lands (R).
11. **`GeneralizedMechanicalSystem`:** a child class (confirmed); **keep `M`** (overturned).
12. **Blocks and math objects:** reviewer B's middle (confirmed).
13. **Operators** (confirmed): the `Sum` insertion with `True` inputs; the first-channel rule with a visible `Demux`; `autowire` and `expose` at the middle.

**Depends on:** §5.1's defects first. **Lands together:** items 1 to 9 and 13. Items 10 (b) and 11 can follow.

### 5.3 The rules that cut across areas (confirmed unless noted)

1. **A keyword with one value:** keep it if a second value exists, is ruled or is planned; remove it with its callers between terms; never accept a keyword silently.
   - `renderer=` keeps three values.
   - **(F2)** `is_3d=` keeps its second value on the 3-D surfaces (`plot_cost_to_go`: 12 calls in 5 GRO860 notebooks, plus the workspace cost plot). It goes only from `animate`.
   - `expose_state` is removed, without a warning (§5.2.9).
   - **(F2)** RULES 2.4 and 2.7 cite `last_debug`, `trust-constr`, `is_3d` and `e_int_min` as examples, and are reworded with each drop.
2. **Plotting code location:** the verb stays a method; its body delegates to a plotting module.
3. **The MPC overlays:** graphics' mechanism.
4. **One Gaussian policy:** one implementation of the numbers. Not built.
5. **The episode's meaning in the step model**, with the Gymnasium bridge on it (§2.5).
   - **(F2)** It depends on the SB3 retirement decision (TODO's convergence [ask], S49, and teaching's TODO).
6. **Names with no caller: count everything first.**
   - `criterion=` and `last_debug` are conveniences and go.
   - `lqr_gain_schedule` is yours.

### 5.4 Area decisions with a round-3 change

1. **Simulation.**
   - Keep `port=`.
   - Drop `last_debug`.
   - Cap the live step by the frame budget when drawing.
   - The rest as round 2, with the R147 cross-check moved to the tests (yours).
2. **Trajectory optimization:** drop `criterion=`; one defect function per transcription.
3. **Adam's form** (new, yours).
   - The prototype steps Algorithm 1, η·m̂/(√v̂ + ε); today steps the efficient form.
   - They differ only in where ε sits. The tuned J of `pendulum_mpc_autotuning` moves 2 % (0.7604 → 0.7434), and with today's form patched in the run is bit-identical (C2, M).
   - **Pick: (a).** **(F2)** No course note writes Adam (grep of dp-notes, the robotics notes and the GRO501 notes), so "the form the course would write" means Algorithm 1 of the paper, not a note.
4. **Control:** an optional reference port on the merged `TrajectoryFeedback` (≈6 lines, E). **(F2)** `ComputedTorque`, `SlidingMode` and `TaskKinematicNullspace` stay (GMC714).
5. **Planners:** as round 2. Tabular learning (≈250) and SAC (≈260) are yours.

### 5.5 Decisions that are yours only

- **Rulings reversed or amended:**
  - the frozen form (§5.2.2; F2 recommends keeping it);
  - parameters 4(ii) (F2 recommends (b), which keeps your ruling as it stands);
  - the Plotly animation (reverses 2026-11-24);
  - R147's public cross-check;
  - R3's twins, if you want them gone;
  - RULES 1.5's rewording ("parity against hand-written `f`s of known diagrams", which follows from dropping the interpreted reference);
  - `X0=` (reopens R177);
  - **(F2)** the experimental tier: keep it for the unsupported plants (K8-3, 2026-11-07), or rule that they are deleted;
  - **(F2)** ROADMAP §4.1's RL row (GRO860's checklist names `TabularLearningPlanner`, `UCB`, REINFORCE, actor-critic and SAC): amend it if they go.
- **Names leaving:**
  - `NativeSampledSystem` (you ruled its signature);
  - `LTISystem`;
  - `lqr_gain_schedule`, between terms;
  - the four spatial field classes and `CollisionBody`;
  - `e_int_min`/`e_int_max`;
  - `animate(is_3d=)` (F2: the surfaces keep `is_3d`).
- **Looks:**
  - the diagram's rerouting into nested boxes;
  - the catalog's looks moved off the plant pages into skin functions.
- **Catalog membership:** `Plane2D`, `QuarterCar`, `TwoMass`/`ThreeMass` (F2: no script uses the last two).
- **Learning:** tabular learning and SAC.
- **Adam's form.**
- **(F2) The Gymnasium bridge and `SB3Controller`:** rewrite them, or move them to the experimental tier when the SB3 notebooks retire (TODO's convergence [ask]).

### 5.6 The unreviewed areas and the catalog (new)

| Decision | Pick | Depends on |
| --- | --- | --- |
| The workspace scene: one `ProbeField` behind the four verbs, no collision-body class, landed **with** the geometry move | yes | graphics' figure pick; the Plotly ruling |
| TODO's "dead module" row | correct it to "moves with the geometry move" | — |
| Estimation stays its own band, `kalman` in it | keep | — |
| The discrete Kalman filter | wait for the GRO860 chapter | — |
| The Gymnasium bridge: one class on the RL environment's step | yes, **after** the SB3 retirement decision (F2) | rule 5; TODO's convergence [ask] |
| `check_env` on a start law wider than the state box | the observation space is the whole space; the box stays the training zone | yours (student-facing) |
| The C export | move to the workbench; **`experimental/` stays for the unsupported plants (F2)** | K8-3 |
| The catalog support rule counts the course checklists | yes | before any catalog cut |
| The catalog at the middle (36 classes), twins merged (not the racecar presets: ruled 2026-11-11), car sensors merged on the base | yes | the support rule |
| `BouncingSpheres` to the benchmarks | yes | — |

---

## 6. The migration order, and how each step is held

**How every step is held:**
- **The seeded baseline** (AGENTS.md's refactor protocol): capture, run twice, `cmp`; after the step, the bar is byte-identical except for the numbers §4 names, each with its own test.
- **The round-3 harness gives the baseline for the whole hard set:** C3's `run_case.py` and `compare_runs.py`.
  - **(F2)** C3's runs of today are committed as JSON and `.npz` under `cleanroom/round3/integrate-sweep/runs/today/` (66 cases; 267 `.npz` files on the branch).
  - C1's and C2's runs keep their JSON only.
- **The tests D1 wrote become the invariant gate:** `test_invariants.py` (today 20/20, the prototype 16/20), `test_grad.py`, `test_batches.py`, `test_defects.py`.
  - **(F2)** D1's pytest logs are git-ignored, so the list of the 68 shared-parameter failures is kept in `critic/shared_params_rerun.txt`.

| Step | What lands | Held by |
| --- | --- | --- |
| 0 | §5.1's defects, one commit each, on today's code; the KNOWN_ISSUES entry; the course edits queued for between terms | `test_defects.py`; the C sweep shows only the named numbers moving |
| 1 | §5.2 items 1 to 9 and 13, with the round-3 fixes built in and multi-rate built; the frozen form kept (F2) | the C sweep; `test_invariants.py` 20/20, `test_grad.py` 832 leaves, `test_batches.py`; D1's check 3c; jaxnet's 146 tests; D2's `time_boundary.py`, `time_retrace.py`, `count_solves.py`, `probe_live_frame.py`; **(F2)** `bench_frozen_rollout.py` |
| 2 | Parameters (§5.2.5) | `tests/unittest/test_shared_parameters.py` (92); B2's `test_assignment_ruling.py`; D1's spring family; **(F2)** jaxnet `tests/test_params.py` |
| 3 | Linear class, facades, ports, operators; the mechanical child | `test_diagrams.py`, `test_feedback_composition.py`; round 2's `test_linear_one_class.py`, `test_mechanical_child.py`, `test_merge_rule_plant_box.py`, `test_loop_disturbance_noise.py` |
| 4 | Simulation and the live session | C1's `measure_live.py`; round 2's `test_static_leaf.py`, `test_constant_u.py`, `test_presets.py`, `test_host_tick_seam.py`; jaxnet `tests/headless.py` |
| 5 | Episodes, after the SB3 decision (F2) | A1's `test_gym.py`; round 2's `test_mppi_exit_rule.py`; the GRO860 RL notebooks |
| 6 | Trajectory optimization, the optimizer (with a NumPy path for `gd`/`adam`), the planners, control (GMC714's laws kept, F2) | C2's `test_c2.py`, `riccati_hold.py`, `swingup_record.py`, `adam_eps.py`; round 2's `test_multiple_shooting.py`, `finite_horizon.py`, `vi_engines.py`; E's `check_restyled.py`; D1's NumPy-copies sweep |
| 7 | Graphics; the workspace scene with the geometry move | C3's `cases_graphics.tsv`; D2's `probe_player.py`; A2's `test_shapes.py`, `test_pendulum_looks.py`; A1's `test_spatial.py`, `check_track_edges.py` |
| 8 | The catalog clean-up (unsupported plants to `experimental/catalog/`, F2), estimation, the C export's move | A2's `test_twins.py`, `test_shapes.py`; A1's `test_estimation.py`, `test_c_export.py` |
| 9 | The wiring rewrite, on its own | `test_diagrams.py`, `test_feedback_composition.py`; the step-1 baselines |

**Timing:**
- A notebook on an active course's list is not edited during its term.
- The GMC714 names, the whole ROADMAP §4.3 list, stay frozen through the winter term (F2).
- jaxnet and workbench `dev` move when minilink `dev` moves.
- Every step ends with ruff, the targeted tests and the textbook check against `dp.py`.

---

## 7. The risk register

| # | What could still go wrong | How it would show | The test that catches it |
| --- | --- | --- | --- |
| 1 | The wiring rewrite grows back or changes behaviour | Line counts; wiring or roles differ | `test_diagrams.py`, `test_feedback_composition.py`, `test_merge_rule_plant_box.py`; a recount at 88 |
| 2 | Multi-rate is harder than planned | `integrator_multi_rate.py`, `bicycle_mpc_dual_rate.py`, workbench `simulate_friction` fail | D1 check 3c |
| 3 | A family or gradient over a shared number is silently half-applied under JAX | ẍ = −2, −2, −2; gradient (−2, 0) | D1 `test_batches.py` |
| 4 | Retraces; the 200 µs boundary | 16 traces in 9 runs; `f` 13x slower on JAX | D1 `time_retrace.py`, D2 `time_boundary.py` (target: 14–21 µs, one trace) |
| 5 | `discretize(diagram)` freezes internal couplings | jaxnet's tow drifts; 0.716 off | D1's check; jaxnet `femnet_tow` |
| 6 | The held command leaves the state again | MPC solves per frame | C2 `count_solves.py`; D2 walls |
| 7 | The live step exceeds the frame budget | UR5 92 budgets on NumPy | D2 `probe_live_frame.py` |
| 8 | NumPy speed stays 1.3–2.1x behind, with no cause known (F2) | Every NumPy example slower | D2's benches, alternated |
| 9 | The derivative verbs or the judge recompile | `cartpole_lqr` 2.5x; drone 2.1x | trace and compile counts (D2 §8) |
| 10 | A planner's controller does not trace | NumPy fallback (1.75x) | `jax.eval_shape` of every controller |
| 11 | JAX absent: `gd`/`adam` import JAX | `pendulum_mpc_autotuning` stops | D1's `run_blocked.sh` |
| 12 | jaxnet's door loop runs one sample | `getting_started` fails | jaxnet `tests/test_getting_started.py` |
| 13 | The judge holds the plant input at the last sample | workbench `evaluate` 5.4 | workbench `evaluate` against today |
| 14 | The finite-horizon cost-to-go reads stage 0 | 0.4639 instead of 0.275 | D1 `probe_finite_horizon_law.py` |
| 15 | RRT and trajectory optimization refuse a non-box `U` | `AttributeError` | D1's level-set check |
| 16 | The prototype's line counts flatter it | Figures 38 % low | Count after `ruff format --line-length 88` |
| 17 | SLSQP's chaos is read as a regression | `racecar_dynamic_mpc` differs | Compare lap metrics (C2 `sensitivity.out`) |
| 18 | The layered frames are not rebuilt | Player 3.2x, GIF 1.8x | D2 `probe_player.py` |
| 19 | The unbuilt merges move RL numbers | GRO860 returns change | A1 `test_gym.py`; C3's PPO cases |
| 20 | About 12 of the prototype's 68 shared-parameter failures are untraced (F2: the 68 reproduced) | A planner ignores an edited set number | `test_shared_parameters.py`, traced before step 2 |
| 21 | The GMC714 labs need a name the gate list misses | A lab fails in winter | ROADMAP §4.3 run as a smoke; **(F2)** the homework PDFs read; the Colab notebooks unreadable here |
| 22 | Teaching's newer work is not on `origin/dev-alex` | A notebook breaks unseen | Re-read teaching's newest branches before each step (F2: one TODO-only branch today) |
| 23 | The 3e-6 MPC `z` gap and femnet's Meshcat first pose hide a defect | Small unexplained differences | C3's cases, traced before step 1 closes |
| 24 (F2) | Dropping the frozen form slows rollouts | MPC, MPPI and trajectory optimization about 20 % slower | `critic/bench_frozen_rollout.py`, alternated |
| 25 (F2) | A parameter decision of form (c) breaks the documented read-back idiom | `pid.params = tuned[...]` refused; jaxnet `test_params.py` fails | jaxnet tests; tutorials core/02, core/07 |
| 26 (F2) | A drop silently contradicts a checklist row (ROADMAP §4.1 RL, §4.3 GMC714) | A course gate turns red | `test_teaching_surface.py` pinning both lists |

---

## 8. What remains open

**Unbuilt pieces (F2: at least 21; designs only):**
- multi-rate;
- the per-tick host seam;
- the step-problem merge with a native constructor;
- one Gaussian;
- the RL cut;
- RRT* and the live-search callback on the integrated RRT;
- the trajectory-optimization live plot as a callback;
- the three-layer Plotly line description;
- the layered frames;
- the Plotly live plot;
- Meshcat's page reuse;
- the DP sweep's colour scale;
- the 15 plot modules moved off today's figure description;
- the plant-side merge rule;
- the mechanical child class;
- `minimal=`'s fallback;
- the released key's nominal value;
- the skins rewritten onto the shapes;
- the planner base without its rebuild machinery;
- the analysis verbs from round 1's prototype;
- the parameter decision of §5.2.5 in either form (b) or (c);
- the wiring rewrite;
- the R147 cross-check moved to the tests.

**Unmeasured:**
- the wiring rewrite's size;
- the style pass beyond one function (5 to 10 %, E);
- **(F2)** the frozen form's own line count (now kept);
- the descriptors' ≈75 lines (E);
- every middle and light-trim figure outside the prototypes;
- the spatial plots (≈150, E);
- the catalog's drawing saving beyond two pendulum pages;
- **(F2)** the cause of NumPy `f` at 1.32x and `simulate` at 1.75x.

**Not run:**
- the course notebooks that need `stable_baselines3` or `torch`;
- PPO training on the bridge;
- workbench `dynamic_supervisor` end to end on the prototype;
- **(F2)** the GMC714 lab notebooks (Google Drive; the homework PDFs were read);
- speed on any machine but one 4-core cloud machine;
- Meshcat in a browser;
- the tutorials in graphics-only mode;
- **(F2)** the KNOWN_ISSUES compiled-evaluator entries on the prototype.

**Not traced:**
- jaxnet's door loop;
- the 3e-6 MPC gap;
- femnet_dynamic's 6 fewer Meshcat commands;
- MPPI's lower clearance on two seeds (B1: 0.054 and 0.028 m against today's lowest 0.083);
- why the k-d tree grows a different tree.

**Questions only you can answer** (§5.5), plus:
- whether the website's "Reinforcement Learning (PPO / SAC)" is a commitment (`projects/minilink.html:167`, still there at 1ef3ea9);
- whether the robotics notes' plane chapter will use `Plane2D`;
- whether a course will use an n-mass chain.

---

## 9. Corrections carried into this document

| Correction | Where it was stated | What it should say | How known |
| --- | --- | --- | --- |
| Library totals | rounds 1 and 2 | 1,315 lines lower | B1, F2 (R) |
| `approximation.py` saving | round 2 | −101 lines | B1 (R) |
| `LiveSearchPlot` | round 2 | 59 code lines | B1 (R) |
| The finite-horizon extension | round 2 | 23 lines | B1 (R) |
| Round 2's own sums | round 2 §1.3 | 780; 21,557 | B1 (A) |
| The frozen form | round 2 | about 15 % faster per call (B1); **about 20 % per rollout on two of three loops (F2)** | B1, F2 (M) |
| The interpreted reference's cost | round 2 | 1.6–1.7x | B1 (M) |
| Course labels in D2's table | D2 | `cartpole_lqr` is GRO860; `racecar_lqr_to_mpc` is GRO501 C5.5 | F1 (read) |
| Course count | the brief | 19 distinct notebooks | F1 (read) |
| `port=` | round 2, B2 | jaxnet calls it | F1, F2 (read) |
| The integrated package size | C3 (5,016) | 5,035 | F1, F2 (R) |
| Catalog counts | TODO | 51 plants; 72 label copies | A2 (R) |
| The spatial overlays | TODO | not a dead module | A1 (read) |
| `expose_state`'s warning | round 2, F1 | no warning; the no-shim ruling | F2 (read) |
| `is_3d=` | round 2, F1 | goes from `animate` only; the surfaces keep it | F2 (read, R) |
| `control_cost=` callers | F1 ("two") | five call sites in three repositories | F2 (R) |
| `eps` defaults | F1 ("six verbs") | 28 signatures in 11 files | F2 (R) |
| `TwoMass`/`ThreeMass` users | F1 ("three scripts") | none | F2 (R), A2 |
| Defect 7's notebooks | F1 ("two GRO860") | one GRO860 notebook and one script | F2 (R) |
| Single shooting on NumPy | F1 ("new") | already in KNOWN_ISSUES | F2 (read) |
| DP speed-ups | F1 ("every DP notebook 2–2.6x") | four at 2–2.6x, one at 1.37x, one within noise | D2 (M), F2 (read) |
| jaxnet `is_3d` | round 2 ("×5") | 7 calls in 5 files | F2 (R) |
| Teaching script names | F1 | `integrator_multi_rate.py`, `bicycle_mpc_dual_rate.py`, `holonomic_robot_rrt_star_live.py` | F2 (read) |
| `experimental/` | F1 ("the move removes it") | it stays for the unsupported plants (K8-3) | F2 (read) |

---

## What the critic found

Each finding gives what was checked and how, and whether it is **fixed** in the text above or stays **open**. "Read" means F2 read the source; M, R and E as above.

### Rulings contradicted

1. **`expose_state` "with a warning for one release"** contradicts the no-shim ruling. Your answers of 2026-10-27 and 2026-11-03 (QUESTIONS "Toward v1.0"; ROADMAP §5, "no alias, every call site and notebook in the same…") decline a `DeprecationWarning` shim. Read. **Fixed** (§5.2.9, §5.3.1): removal with its callers in one sweep.
2. **Parameters, pick (c)** contradicts DESIGN §4 rules 3 and 5 and the documented read-back idiom `pid.params = tuned["controller"]`:
   - where the idiom is written: DESIGN about line 1648, `planning/evaluator.py:351`, the `planning/problems.py:739` docstring, tutorials core/02 and core/07;
   - what it breaks: jaxnet `tests/test_params.py:85, 89` and workbench `models.py:228`;
   - what it forces: the library's own post-construction routing (problems.py, params.py, wiring.py, costs.py) rewritten;
   - it is unbuilt;
   - checked by read and grep across minilink, teaching, workbench and jaxnet.
   **Fixed:** the pick is revised to (b), with (c) listed with its full cost.
3. **The frozen compiled form.** DESIGN §4 records its reason (13 %, 23 % and 42 % on rollouts), which F1 did not cite; F1's reason ("2 µs on a call that costs tens") understated the cost. F2 measured on today's library (`critic/bench_frozen_rollout.py`, M): 1.19x, 0.98x and 1.24x. **Fixed:** the pick is revised to (b), and its line count is listed as unmeasured.
4. **`experimental/` removed with the C export** contradicts the 2026-11-07 ruling (TODO K8-3; ROADMAP §5.4) that the unsupported plants move to `minilink/experimental/catalog/`. Read. **Fixed** (§2.11, §5.6, §5.5).
5. **ROADMAP §4.1's GRO860 RL row** names `TabularLearningPlanner` (with `UCB`), REINFORCE, actor-critic and SAC, which the middle drops or puts to you. Round 2 flagged the §4.1 amendment only for multiple shooting. Read. **Fixed:** added to §5.5.
6. **The racecar presets.** "Twins merged" could merge `UdeSRacecar` into `KinematicBicycle`, against the 2026-11-11 ruling that keeps the thin preset classes (TODO K8). Read. **Fixed** (§2.10).
7. **`Sys2Gym` and `SB3Controller`.**
   - TODO's convergence [ask] moves them to the experimental tier when the SB3 notebooks retire (S49).
   - Teaching's newest TODO (branch `claude/intelligent-dijkstra-ypsvy8`, 2026-12-04) schedules that retirement.
   - ROADMAP §4.1 still keeps them as the external bridge.
   - Read. **Fixed** as a dependency (§2.5, §5.3.5, §5.6). The choice stays **open** (yours).
8. **RULES examples.** RULES 2.4 and 2.7 cite `Simulator.last_debug`, `trust-constr`, `is_3d` and `e_int_min`, so each drop rewords RULES. Read. **Fixed** (§5.3.1).

### Requirements not covered

9. **GMC714's checklist** (ROADMAP §4.3) names `ComputedTorque`, `SlidingMode`, nullspace task control, `Manipulator`, `plot_phase_plane`, `RRTPlanner`, `TrajectoryOptimizationPlanner`, `QuadraticCost`, `linearize` and `DynamicSystem`. F1 listed only plants and four impedance laws, and §2.6 did not say that computed torque and sliding mode stay. Read; round 1's control report keeps them. **Fixed** (§2.6, §4.3, §5.4.4).
10. **`is_3d=` scope.**
    - `plot_cost_to_go(is_3d=True)` draws a 3-D surface (today's `planning/dynamic_programming/plotting.py`, and the prototype's `value_iteration.py` keeps it).
    - It is used 12 times in 5 GRO860 notebooks and one script.
    - Dropping "`is_3d=` with its callers" would have broken them unlisted; rule 1 keeps a keyword with a second value.
    - Checked by read and grep. **Fixed** (§2.8, §5.3.1, §4.1, §4.2).
11. **`expose_state` in a GRO860 course notebook** (`particle_gymnasium_environment`) and in teaching `fibonacci.py`: missing from §4. Grep. **Fixed.**
12. **`control_cost=` callers**: five call sites in three repositories, plus tutorial core/08's table. F1 said two. Grep. **Fixed** (§5.1.8, §4.7, §4.8).

### Figures marked wrongly or claims overstated

13. **`eps` defaults:** 28 signatures in 11 files, not "six verbs". Grep, R. **Fixed.**
14. **§5.1 "each reproduced as a test (D1 `test_defects.py`)"**: the file covers defects 1, 3, 5, 7, 8 and 11 only; I read its keys. **Fixed:** the source of each defect is stated.
15. **Defect 13, single shooting on NumPy**, is not new: KNOWN_ISSUES records it, with its fix row in TODO §1.1. Read. **Fixed.**
16. **"Value iteration 2 to 2.6 times faster in every DP notebook"**: D2's tables give four at 2–2.6x, `pendulum_cost_to_go_approximation` at 1.37x and `double_integrator_policy_evaluation` within noise. Read. **Fixed.**
17. **"JAX absent, 0.64 (faster)"** holds for the non-game cases only. Without JAX the UR5 game is 52x slower and the off-road car 9x, and `pendulum_classical_control` is 1.24x slower over 5 repeats (D2 `walls_nojax.tsv`, `walls_repeat_nojax.tsv`). **Fixed** (§1).
18. **"Seven causes explain every slowdown over 1.3x; five are prototype defects."**
    - D2's cause 5 is an unbuilt round-2 piece, not a defect.
    - NumPy `f` at 1.32x and `simulate` at 1.75x/2.09x have no measured cause.
    - Read. **Fixed** (§1, §5.2.1); the cause stays **open**.
19. **"Every number that moved has a named cause"** contradicts §8's three untraced items. **Fixed.**
20. **"Overturned or amended nine"**: §5.0 holds eight overturned and seven amended. Recounted. **Fixed.**
21. **"Twelve round-2 picks were never built"**: §8 itself names more, and pieces stated as unbuilt elsewhere were missing from it (the planner base, round 1's analysis verbs, Meshcat page reuse, the colour scale, the 15 plot modules, the R147 move, the parameter decision). Recounted: at least 21. **Fixed** (§8).
22. **"The constitution holds"**: D1's invariant file passes 20/20 today and 16/20 on the prototype (`test_invariants.*.json`, read). **Fixed** (§1).
23. **"Each fix of 1 to 10 lines"** conflicts with "not sized" for the joint integration of `discretize(diagram)`. **Fixed.**
24. **`Simulator.solve` "26 against 91 lines (E)"**: these are physical lines, a recount (code lines 20 against 53, F2, R). **Fixed.**
25. **C5.1 "167 printed lines"**: C3's table counts 167 printed numbers. **Fixed.**
26. **"Seven GRO860 heatmaps change"**: round 2's count, not re-run; C3 shows three DP notebooks moving. **Fixed** (marked).
27. **Defect 7, "two GRO860 notebooks"**: one GRO860 notebook (`cartpole_lqr`) and one teaching script use `lqr_trajectory` (grep). **Fixed.**
28. **`TwoMass`/`ThreeMass` "three scripts"**: no user in teaching, the examples or workbench (grep; A2 agrees). **Fixed.**
29. **jaxnet `is_3d` "×5"**: 7 calls in 5 files (git grep). **Fixed.**
30. **Teaching file names** predate the style pass: `integrator_multi_rate.py`, `bicycle_mpc_dual_rate.py`, `holonomic_robot_rrt_star_live.py`. Read. **Fixed.**
31. **"The default no longer crashes" (jaxnet `minimal=`)** is stated as fact, but the fallback is unbuilt. **Fixed.**
32. **"The `.npz` trajectories are regenerated by each stage's `sweep.sh`"**: C3's are committed (267 `.npz` files on the branch). **Fixed.**
33. **Risk 20, "today's 68 failures"**: the 68 fail on the prototype. Re-run by F2 (M): 68 of 92. The logs are git-ignored; the list is saved in `critic/shared_params_rerun.txt`. **Fixed.**
34. **"The form the course would write" (Adam)**: no course note writes Adam (grep of dp-notes, the robotics notes and the GRO501 notes). **Fixed** (worded as the paper's Algorithm 1). The pick stays yours.
35. **RULES 1.5's rewording** was listed without its context. **Fixed** (§5.5).

### Sources not read by the proposal

36. **The GMC714 homework PDFs** in the website repository (8 files) and **pyro's GMC714 scripts** (2). F2 read them; they match ROADMAP §4.3. **Fixed** in part. The lab notebooks are Google Drive Colab links and stay **open**.
37. **Teaching's newest branch** (`claude/intelligent-dijkstra-ypsvy8`, a TODO: GMC714's names, the SB3 retirement, the `solve_steps` wording, labs). Read. **Fixed** (§2.5, §4).
38. **GRO501's staff notebooks** (`gro501-guide/staff`). They name `LTISystem` (4) and `TripleIntegrator` (1), and already use names gone today. Read by a script over their imports. **Fixed** (noted, §2.10, §4.8, §5.2.7). Whether they count is **open** (yours).
39. **KNOWN_ISSUES' compiled-evaluator entries** were never checked against the prototype. **Open** (§5.2.1, §8).
40. **The robotics notes on `H` and `M`**: F2 confirmed H(q) in configuration space (line 273) and M_b in the body frame (line 285). **Confirmed.**

### Claims re-checked and found as stated

41. **The recounts:** today 49,086, the wheel 48,653, experimental 433; the integrated package 5,035 (graphics 1,082, core 1,413, simulation 347); the anchor 4,896 (R). **Confirmed.**
42. **jaxnet:** `port=` twice in `minirig_analysis.ipynb`, `kind="plant"` in `tests/test_solvers.py:231`, and the positional `rollout` in `test_flying.py:93`. Read. **Confirmed.**
43. **Course lists:** GRO501 6, GRO860 13. The grid_world `backend="loop"` calls are on teaching `origin/dev-alex`, and the KNOWN_ISSUES entry is still missing. Read. **Confirmed.**

### Not verified by the critic

44. **Open:**
    - the wiring rewrite's size;
    - the style-pass factor;
    - every unbuilt piece's behaviour;
    - the frozen form's line count;
    - speed on another machine;
    - every stage figure not named above, taken as the stage reported it.
    - The frozen-rollout bench is one process on one machine (7 × 5 alternated warm calls). DESIGN's 42 % for the racecar did not reproduce: F2 measured 24 % on `UdeSRacecarDyn` with 34 leaves, against DESIGN's 29.

