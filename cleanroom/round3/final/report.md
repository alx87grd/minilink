<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# The clean-room review: the consolidated proposal

**What this is:** the document the maintainer decides from. It draws together three rounds of a clean-room review of minilink:
- **round 1:** each area designed from scratch against the examples and the two course lists, and proved with a prototype;
- **round 2:** each proposal checked against its history and its wider use;
- **round 3:** the gaps covered, every claim re-run on today's `dev-alex`, the prototypes joined into one package, then stress-tested, timed, and read blind.

For each area the document gives:
- the recommended library and the evidence for it;
- its size at three points;
- what changes for each course notebook and research user;
- the decisions in order, the migration and its safeguards;
- the risks;
- what stays open.

**Where it sits:** the last stage of round 3 (docs/plans/cleanroom-round3.md, stage F), before the decisions (TODO §1.12, ROADMAP §5.4). A completeness critic (F2) reads this next. Nothing in the library has changed.

**How each number is known:**
- **M**, measured: a stage ran it; the stage and script are named.
- **R**, recounted: counted with check-1's counter, `cleanroom/check-1/count.py`, which counts code lines (no blanks, comments or docstrings).
- **E**, estimate.
- **A**, arithmetic over the others.

**Stages cited:**
- A1: the workspace scene, estimation, the Gymnasium bridge and the C export.
- A2: the catalog plants and skins.
- B1: the numbers re-run.
- B2: round 2's reasons re-read.
- C1: the integrated spine.
- C2: the planners, trajectory optimization and control on that spine.
- C3: graphics, and the full sweep.
- D1: the invariants and the numerics.
- D2: speed and size.
- E: the blind readability review.

All are under `cleanroom/round3/<stage>/` on `claude/cleanroom-run`.

**The textbook check:** this stage wrote no library mathematics. Stage E read the prototype's equation paths beside `planning/dynamic_programming/dp.py`; its findings are in §2 and §5.

**The files of this stage**, in `cleanroom/round3/final/`:
- `totals_r3.py` and `totals_r3.txt`: every line figure in §3, with its source;
- `integrated_lines.txt`: the integrated package counted as written and at 88 columns;
- `JOURNAL.md`.

---

## 1. In plain words

**The recommendation: the middle point, in every area.**
- What it keeps:
  - everything the examples, the course notebooks and the course checklists use;
  - everything the research (jaxnet, workbench) leans on;
  - whatever a recorded ruling or a defect the rounds reproduced justifies.
- What it removes: the layers that exist only because of the order the library was built in, such as nine evaluator classes, solver classes, a program-evaluator layer, a figure-description layer, four copies of one field class, and an interpreted second evaluation.
- Size: the library goes from **49,086 code lines (R)** to about **24,700 to 27,500 (E)**, written in the library's own style (88 columns and RULES §5's form). That is 50 to 56 % of today.

**The pieces fit: proved by running.**
- Stage C built `cleanroom/integrated/`: the round-2 picks joined into one package. Scripts run on it unchanged, with today's minilink only for the parts no prototype covers (`cleanroom/integrated/BORROWED.md`).
- On it (M, C3):
  - all 15 example scripts run;
  - all 16 course notebooks that run today run. The other 3 fail on both sides: no `stable_baselines3`, no `torch`, an exercise stub;
  - 6 of 6 jaxnet demos run, and 137 of 146 jaxnet tests pass;
  - 9 of 18 tutorials run.
- Every number that moved has a named cause: a round-2 pick, a defect fix, or a decision put to you.

**The constitution holds** (M, D1).
- On the prototype as on today:
  - 76 objects are Systems;
  - every plant's equation paths are pure;
  - a diagram's `f` equals the hand-written equation, nested included;
  - every one of 832 float parameters has `jax.grad` equal to a central difference;
  - `vmap` equals a loop;
  - the same 19 of 34 scripts run with JAX absent.
- The prototype has **ten defects of its own**; five break an invariant. Each has a fix of 1 to 10 lines (E), and none reverses a pick (§7).

**Speed is about even** (M, D2: three alternated runs, two pinned cores).
- With JAX, the prototype is 1.27 times slower in total. With JAX absent, it is 0.64 (faster).
- Seven causes explain every slowdown over 1.3x:
  - five are prototype defects of a few lines each;
  - two are picks that fail, and round 3 overturns them (§5).
- Value iteration is 2 to 2.6 times faster in every dynamic-programming notebook. The linear-analysis notebooks are 2 to 10 times faster.

**The designs read better; the draft's form reads worse** (E, blind).
- The prototype wins on simplicity and visible math: the PID family, a 26-line `Simulator.solve`, RRT's loop, the figures.
- It loses on form: packed bindings, equations on `return`, uncommented lazy imports, lines up to 204 columns.
- Formatted at 88 columns, the integrated package grows from 5,035 to 6,944 lines (R). Every prototype figure is restated that way below.

**What round 3 changed in round 2's picks:**
- **Overturned or amended nine:**
  - the parameter assignment;
  - the held MPC command;
  - the live game's step;
  - the mass-matrix name;
  - `port=`;
  - `criterion=` and `last_debug`;
  - `Compiled.rollout`'s signature;
  - where `kalman` lives.
- **Reclassified two drops as yours:** each reverses an explicit ask or ruling of yours. They are the frozen compiled form and the Plotly animation.
- **Added nine decisions:**
  - the wiring layer;
  - Adam's form;
  - a reference port on the merged trajectory feedback;
  - the four unreviewed areas: the workspace scene, the Gymnasium bridge, `check_env`, the C export;
  - the catalog's support rule;
  - the catalog's looks.
- **Confirmed the rest by test or by re-read:** 73 of 84 round-2 reasons as written; the other 11 amended, none refuted (B2).

**What stays open:**
- twelve round-2 picks were never built, so they are designs only (§8);
- the wiring layer's rewrite is unmeasured;
- about 25 decisions are yours (§5).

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
| `linear.py` | `StateSpaceSystem` plus `LinearizedSystem` (ruling 11). |

**The public surface:**
- **Stays** (verbs, operators, ports, `params`):
  - the state is readable as `x`;
  - `closed_loop` with its `Sum` insertion and `True` edge inputs, `feedback`, `filter=`, `observer=`;
  - `expose`, `autowire`, `Demux`;
  - `discretize`, `exact_hold`;
  - `GeneralizedMechanicalSystem` as a child of `MechanicalSystem`;
  - every standard block and every mathematical object.
- **Goes:**
  - the nine evaluator classes;
  - the frozen compiled form and its large-leaf branch (yours, §5.2.2);
  - the interpreted reference evaluation, and with it `flatten=`;
  - `kind=`, `NativeSampledSystem`;
  - `expose_state` (a warning for one release);
  - the facade mixins;
  - `LTISystem`, `ConstantMatrices`, `OperatingPoint`;
  - the parameter descriptors (§5.2.5).

**Evidence:**

| Claim | Evidence | Mark |
| --- | --- | --- |
| One compile runs everything in the hard set, the tutorials and jaxnet | The C sweeps; the harness's trap saw no use of today's compile | M |
| A nested diagram, read by path, equals the flat compile | gap 0 (C1 `test_spine.py`) | M |
| The plant integrated inside the tick equals a hand loop | gap 0.0 (C1) | M |
| `discretize(substeps=)` and the exact hold agree | 3.9e-15 (C1) | M |
| The shared part: held once | ẍ = −4, gradient −2, family exact (C1, D1) | M |
| The linear class | byte-identical on every linear notebook; 2 to 10 times faster (C1, D2) | M |
| The `Sum` insertion with `True` inputs is a hard requirement | the drone flagship calls `closed_loop(ctl, plant, reference=False, disturbance=True)` (B2) | read |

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
| The held command goes back in the loop's step state | §5.2.4 | — | §5.2.4 |

**Not built, so unproven:**
- multi-rate loops, which are refused today (D1 3c);
- the per-tick host seam;
- the plant-side merge rule;
- the mechanical child class.

**The largest open item: the wiring layer.** No round-1 prototype carries the surface round 2 restored, so the integrated diagram runs on today's 1,689-line wiring layer (R, C1). It replaces only how a diagram is evaluated. Rewriting the layer to round 2's assumed ≈300 lines is unmeasured (§5.2.10).

### 2.2 Simulation

**The shape:**
- `Simulator.solve` reads top to bottom: `u(t)`, then one of three branches (no state, `solve_ivp`, fixed step on core's rollout), then a `Trajectory`.
- `scipy` is the only SciPy preset; there are no solver classes.
- The live session has five named blocks.

**Stays:**
- `rk4` and `euler`;
- the live keywords `renderer=None`, `input=None`, `tf=`, `sim_dt=`, `camera_axes`, a duck-typed `output=`;
- `u(t)` at RK4's stages;
- `port=` (overturned, §5.4.1).

**Goes:**
- the solver classes, `solver_warnings=`, `sync=`, `max_steps`;
- `last_traj`, `last_solve_time_s`, `last_solve_ivp_solution`, and `last_debug` (overturned, §5.4.1);
- `StaticSimulator`, folded in as the no-state branch.

**Evidence:**
- The integrated `Simulator` runs the hard set (C1 to C3, M).
- In the blind review, `Simulator.solve` wins strongly: 26 against 91 lines (E).
- The live session's physics: 2.4e-6 against today's 3.8e-5 from a fine RK4 reference (C1, M).

**Amended (§5.4.1):**
- The live step: the accurate automatic step, capped by the frame budget when a session draws.
- Uncapped, the UR5 game takes 1.8 frame budgets per frame on JAX and 92 on NumPy (D2, M).

### 2.3 The planning problem, the judge, trajectory optimization, the optimizer

**The shape:**
- The judge: `evaluate`, `compare`, and `J(p)` with `J.program(wrt)`. The running cost is integrated by core's `rate=` hook.
- Each transcription is written once on `xp`; collocation, single shooting and multiple shooting are kept.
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
- `trust-constr`, `use_hessian`, `program_evaluator`;
- the rebuild machinery;
- `X0=`;
- `criterion=` (overturned, §5.4.2).

**Evidence:**

| Claim | Result | Mark |
| --- | --- | --- |
| The integrated trajectory optimization fixes the swing-up | 179 iterations, feasible, J = 9.9735, against today's infeasible 12.198 (C2) | M |
| Multiple shooting agrees with single shooting | \|J_ms − J_ss\| = 4.2e-7 (C2) | M |
| Single shooting now solves on NumPy, where today's stops at its guess | J = 3.046 today, against 2.94891 on both backends (C2) | M |
| The PID tuning's gradient and optimum are identical | J* = 0.147099 (C2) | M |
| The LQG Monte Carlo is identical | 8.852016318887085 (C1) | M |

**Readability findings, each a fix inside the pick (E):**
- One defect function per transcription, not one `equalities` behind a string switch: round 1's bar rejects merging two methods a student learns as two.
- The judge's run returns a `Trajectory`, not tuples of two lengths.
- The rollout's jit cache moves out of the rollout. That is also D2's cause 3.

**Not built:**
- the step-problem merge;
- the live plot as a callback;
- `criterion=` (now dropped);
- the planner base without its rebuild machinery.

### 2.4 The other planners

**The shape:**
- **Value iteration:** one backup `Q = where(ok, G + γ J_next, INF)`, read three ways: table, loop, and matrix-free JAX. It includes the finite-horizon law and the three edge-of-the-feasible-set fixes.
- **The LQR planner:** an adapter over control's Riccati functions.
- **RRT:** LaValle's loop in `solve`.
- **MPPI:** `alpha=` with today's numbers.
- **The MPC block:** today's architecture.
- **Reinforcement learning:** PPO with `features=`, `hidden=` and `log_std_init=`.

**Stays:**
- RRT*, the two extenders, `plot_tree`, `animate_search`, and a live-drawing callback;
- `plot_cost_to_go`.

**Goes:**
- `approximation.py`;
- Dubins, the k-d tree, `metric.py`, `edge.py`;
- REINFORCE, actor-critic, UCB, and the unused RL options;
- the LQR planner's knobs;
- tabular learning and SAC, unless you keep them (§5.5).

**Evidence:**
- The value-iteration notebooks print identical J* values and run 2 to 2.6 times faster (C2, D2; M).
- The finite-horizon law equals today's at every tested time, and its stage tables agree to 4.5e-13 (C2, D1; M).
- MPPI's lap is round 1's prototype lap exactly (23.174), and lies within today's own seed spread (C2, M).
- RRT reports ∫g dt beside the duration (C2, M).

**Fixes inside the pick:**
- The finite-horizon cost-to-go reads stage 0 at every time (D1 #8, ≈10 lines E).
- The value-iteration law does not trace on JAX (D2 cause 4; a few lines).
- RRT needs a box `U` (D1 #9, ≈5 lines).
- The backup's form follows `dp.py`. A restyle with the design unchanged gives bit-identical `J` and `π`, and grows from 21 to 37 lines (E, M).
- `LQRPlanner.solve` builds its controller from the `K` it shows (E).

**Not built:**
- RRT* and its callback on the integrated RRT;
- the RL cut (a deletion);
- one Gaussian policy (§2.5).

### 2.5 Episodes: the step problem, the rollout environment, MPPI and RL, and the Gymnasium bridge

**Round 2's rule 5, extended by A1:** an episode's meaning lives in one place, the step model:
- one `StepPlanningProblem` with a native constructor and `problem.discretize(dt)`;
- the exit rule and the failure charge written as costs;
- one implementation of the Gaussian's numbers under `GaussianPolicy` and the RL heads.

**The Gymnasium bridge** (A1) becomes one class, `Sys2Gym`, written as the stateful face of the RL environment's `reset`/`step`. It keeps:
- `Sys2Gym(sys, cost, …)` as a problem's constructor;
- `from_problem`;
- `render_mode`;
- the two clipping attributes;
- `SB3Controller`.

`ProblemEnv` and the `termination_is_reached` hook go.

**Evidence (A1, M):**
- On four problems, today's `from_problem` and the face on the RL environment's step agree exactly: maximum reward gap 0.0. That meets TODO's row for the Gymnasium view.
- The three GRO860 environments reproduce step for step.

**Cost:**
- The drone environment moves from JAX to NumPy: −246.68970174166395 becomes −246.68970174166392 (M).
- A problem with parameter laws would start to be randomized; no course Gym problem has one.

**Not built:** the merge itself. Rounds 2 and 3 tested only its parts.

### 2.6 Control and analysis

**Stays:**
- linearize first, then analyse;
- the z-domain carried once;
- `minimal=`, with a fallback on large models (§5.1);
- one `TrajectoryFeedback`, with an optional gain past the end and an optional reference port (§5.4.4);
- `Impedance`, `TaskImpedance`, `JointImpedance` and `IntegralImpedance`;
- the four sensitivity names, the path-tracking laws, Ackermann, `poles`;
- `P`, `PI`, `PD`, `PID` as separate classes;
- `lqr_gain`, `place_gain`, `kalman_gain` at the root.

**Goes:**
- `modal_analysis`, `linearize_matrices`;
- the region of attraction's simulation method and `basin=`;
- `NeuralPolicy`'s display options;
- the root locus and step response in z;
- `y_filt0`; `e_int_min`/`e_int_max` (yours).

**Evidence:**
- The PID family: in the blind review it wins strongly, and its closed loops are equal to ≈1e-15 (E, C2).
- The Riccati sweep holds A and B at the interval's mean, converging at second order: 0.0113 against 0.637 at ×1 resampling (C2, M).
- The `eps` rule: a given `eps` means finite differences. **C1 found it needs the analysis and design verbs' own default `eps=1e-6` to become `None`.** Otherwise every design silently becomes finite differences (§5.1).

**Not built:**
- the analysis verbs from round 1's prototype;
- `minimal=`'s fallback;
- the reference port.

### 2.7 Estimation (A1)

**Stays as it is:**
- the observer block;
- `kalman`, `luenberger`, `kalman_gain`, `lqg`;
- `method=` and `eps=` passed through.

**Overturned:** `kalman` stays in `estimation/`, against round 1's control prototype, which put it in `control/`. Estimation mirrors control as its dual (the 2026-10-13 plan), and the move would drop GRO501's `eps` path.

**Evidence (A1, M):**
- `cartpole_lqg`, GRO501 C5.1 and the drift off an equilibrium are byte-identical on a 135-line rewrite.
- The GRO860 notes' discrete Kalman filter fits a step system with no core change: 8.3e-17 against the notes' recursion.

**Recommendation:** do not build the discrete filter until its chapter exists (≈30 lines, E).

### 2.8 Graphics

**The shape** (built in C3: 1,082 lines as written, 1,708 at 88; R). Three pieces that never import each other:
- figures drawn directly with matplotlib, one `Figure` record;
- scenes: seven shapes plus helpers, one `View` per library, Meshcat one pose per frame on the pipelined window;
- the diagram, with Graphviz port tables.

**Stays:**
- `renderer="plotly"` on the line plots, through a three-layer line description;
- the Plotly live plot;
- the layered matplotlib frames, which must be built;
- Meshcat pipelining;
- the seven shapes with `Rod`, `ExtrudedPolygon`, `arrow`, `torque_arc`, `point_pose`, `ground_line`, `spring_between`;
- `camera=` (constant form) and `sys.render`.

**Goes:**
- the seven-layer `FigureSpec`;
- the Plotly animation renderer (yours: it reverses the 2026-11-24 ruling, §5.6);
- the 3-D matplotlib animation, and `is_3d=` with its callers;
- the diagram exporter interface;
- the MPC overlay classes;
- the callable `camera=`;
- `Animator.render_frame`.

**Evidence:**

| Claim | Result | Mark |
| --- | --- | --- |
| Graphics alone redraws today's pictures | 2,609 of 2,615 plot items, 56 of 60 calls, across the 34 cases (C3) | M |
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
- the scene, track and 2-D cost-raster plots, the clearance contour, the density heatmap;
- `TrackCorridorOverlay`. TODO D2's "dead module" claim is wrong: the overlay has hard callers.

**Goes:**
- `CollisionBody`, `ClearanceField`, `CostDensityField`, `PathDistanceField`, `CorridorMarginField`: importable today, but no caller names them;
- the scene plot's `body=`/`states=` overlay (tests only);
- the 3-D cost surface (frozen workbench log only).

**Evidence (A1, M):**
- 16 of 16 fields byte-identical, plus 12 of 12 jitted gradients.
- DESIGN's parameter path is unchanged; the shared-plant gradient matches (dc/da = −0.11409).
- One MPPI solve and one SLSQP solve of the racecar problem give identical plans.

### 2.10 The catalog: plants and skins (A2)

**The recommendation: the middle.** Keep the 36 plant classes that a script, a course gate or the research uses.

| Family | Keep | Leave the supported set |
| --- | --- | --- |
| Pendulums | `Pendulum`, `InvertedPendulum`, `CartPole`, `NoisyCartPole`, `NoisyPendulum` | `DoublePendulum`, `Acrobot` (equal at input `[0, u]`, M; two benchmark scenarios re-pinned), `RotatingCartPole`, `UnderactuatedRotatingCartPole`, `TwoIndependentPendulums` |
| Mass-spring-damper | `SingleMass` | the floating chains, which are parameter twins (M); `TwoMass`/`ThreeMass` are yours |
| Equation level | `DoubleIntegrator`, `Lorenz` | `TripleIntegrator`, `VanDerPol` |
| Three bodies | `ThreeBody` (teaching) | — |
| Contact | — | `BouncingSpheres`, to the benchmarks |
| Manipulators | `UR5`, `TwoLink`, `ThreeLink` (the GMC714 gate), `FiveLink`, `KinematicManipulator` (its arm in `__init__`) | `OneLinkManipulator` |
| Aerial | `Drone2D`, `Rocket` | `Plane3D` and its skin, the three drone variants; `Plane2D` is yours |
| Marine | `Boat2D`, with the current as a parameter | — |
| Vehicles | the whole car ladder, the racecar presets, the 3-D car, the tires (`MagicFormula` and `Linear` included), the terrain | `MountainCar`, `TerrainBlock`, `Slope`; `QuarterCar` is yours |
| Skins | what the kept plants draw with | `plane_skin_3d`, `plane_airframe_3d`, `car_skin_3d` |

**Inside the kept pages:**
- the 72 copied label lines go (R);
- the near-duplicate car sensor methods merge on the base's hook (≈60 to 75 lines, E);
- the mass-spring-damper chains build `C` and `D` on `xp`.

**The textbook form:** 78 % of the 288 equation paths pass every mechanical RULES §5 check (M). The hand-read pages follow the six blocks. Only 39 % of a page's lines are equations; the rest are construction, drawing, sensors and hints (M).

**A rule to fix first:** the catalog clean-up's support rule (2026-11-07) counts only demos, course notebooks and the tutorial. As written, it would move the GMC714 gate's `TwoLink`, `ThreeLink` and `LongitudinalTorqueCar` to the experimental tier. The course checklists (ROADMAP §4.2 and §4.3) must count.

### 2.11 The C export (A1)

**Recommendation:** move `experimental/c_export/` (433 lines R, outside the wheel) and its demos to workbench `prototypes/`.
- Nothing in the hard set, the courses or the research calls it.
- It exports `f` only, not the output `u` or a discrete step, so it cannot yet do what its plausible use (a law on a microcontroller) needs (A1, M on 9 systems).
- The move removes `experimental/` and its wheel exclusion, the `check_wheel` rows, and the flagship smoke's gate exception.

---

## 3. The lines at each point of the spectrum

### 3.1 How to read the figures

- **Today:** 49,086 code lines (R, B1), 48,653 in the wheel. B1 found every library total in rounds 1 and 2 was 1,315 too high: `experimental/` lost 1,271 lines in the 2026-12-03 sort.
- **Round 2's area figures are estimates built on prototype counts as written.** Stage E found the prototypes are not at the library's width. Formatted at 88 columns, each round-1 prototype grows by its own factor (R, E's `prototype_lines_formatted.txt`):

  | Area | Factor at 88 columns |
  | --- | --- |
  | Core | 1.18 (reviewer A) / 1.12 (reviewer B) |
  | Simulation | 1.02 |
  | Trajectory optimization | 1.32 |
  | Planners | 1.00 |
  | Control | 1.00 |
  | Graphics | 1.50 |

  A RULES §5 pass adds 5 to 10 % beyond the formatter. That is an estimate from one restyled function.
- **Each range below therefore runs:**
  - from the round-2 figure as written, with the wiring rewritten (low end);
  - to the figure at 88 columns, styled, with today's wiring layer kept (high end).

  Arithmetic: `totals_r3.py`. The format factor is applied to the whole area estimate, not only its prototyped part, so the upper ends may overstate (E).
- **The outside row is no longer held constant.** A1 and A2 give each point.

### 3.2 Per area

| Area | Today (R) | Hard cut | Middle | Light trim |
| --- | ---: | ---: | ---: | ---: |
| Core | 11,219 | ≈ 2,290 – 4,110 | ≈ 4,330 – 6,020 | ≈ 7,000 – 8,000 |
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

| Point | Library, as written, wiring rewritten (A) | Library, house form, either wiring (A) | Share of today | What it breaks |
| --- | ---: | ---: | ---: | --- |
| Today | 49,086 (R) | 49,086 | 100 % | — |
| Light trim | — | ≈ 39,600 – 40,900 | 81 – 83 % | nothing |
| **Middle (recommended)** | ≈ 21,200 – 21,900 | **≈ 24,700 – 27,500** | **50 – 56 %** | §4: tests and benchmarks pinned to removed names; the named course edits; nine jaxnet tests before the fixes in §5; nine tutorials (rewritten to fit) |
| Hard cut | ≈ 13,800 – 14,900 | ≈ 16,000 – 19,200 | 33 – 39 % | as the middle, plus the GMC714 gate's plants, 16 teaching scripts, 3 tutorials, `car_outline` (`showcase_minilink`, workbench `friction`), `disc` (teaching RRT), jaxnet's rigid bodies at the core's hard cut |

**Against round 2.** B1 restated round 2's middle on today's tree as 24,813 to 25,373, with the outside held at 10,528. Round 3 moves it two ways:
- the outside row shrinks by about 3,600 to 3,750 lines (A1, A2);
- the format factor and the wiring layer add about 3,500 to 4,150 back.

The middle lands in about the same place, but each part of it is now known in the library's own form.

**One measured anchor:**
- The integrated package at 88 columns, without its activation module and graphics, is 4,896 code lines (R, `integrated_lines.txt`).
- It stands for about 13,000 lines of today's code: core 3,998, simulation 1,563, judge 840 (C1, R), and the planners, trajectory optimization and control laws at ≈6,600 (C2, R with ≈380 E).
- That is 38 %, close to the middle's share of the six areas.

**The wheel** (D2, E): a wheel built from the prototype's files is 16 to 24 % smaller (826 to 909 kB against 1,084 kB, M for today's). Import time does not move: 0.80 against 0.81 s (E from M parts).

---

## 4. What changes for each course notebook and research user

The source is the C3 sweep: whole prototype against today's `dev-alex`, seeded, tolerance |gap| ≤ 1e-6·max|today| + 1e-9 (M). The course lists were read on teaching `origin/dev-alex` (e5dbe80).

### 4.1 GRO501 (6 notebooks)

| Notebook | What changes | Cause |
| --- | --- | --- |
| C5.1 `numpy_linear_systems` | nothing; 46 numbers and 167 printed lines identical; 10x faster | linear class (D2) |
| C5.3 `cartpole_static_controller` | nothing | — |
| C5.4 `cartpole_dynamic_controller` | `eps=0.01` now means finite differences: `A[2,1]` reads 0.98092 instead of 0.981; the trajectory moves 7.9e-7 | defect 3, pick (b) |
| C5.5 `racecar_lqr_to_mpc` | **an edit:** MPPI's `control_cost=1.0` becomes `alpha=1.0` (a loud refusal otherwise). The MPPI lap moves inside today's seed spread (23.174 against 23.143); the SLSQP lap command moves 0.0344 (SLSQP's sensitivity, C2). If `is_3d=` goes, its call changes too. Spatial verbs unchanged. 4.2x slower on the prototype until the held command returns to the state (§5.2.4) | defect 8; rule 1; §5.2.4 |
| `transfer_function_analysis` | nothing; 5x faster | linear class |
| `ode_simulation` | nothing | — |

### 4.2 GRO860 (13 notebooks)

| Notebook | What changes | Cause |
| --- | --- | --- |
| `drone_ppo` | nothing | — |
| `pendulum_value_iteration` | J* identical; 2.6x faster; the sweep animation's opening frame (colour scale not built) | value-iteration engine |
| `grid_world_value_iteration` | J identical; **an edit:** exercise 2's `backend="loop"` becomes `method="loop"`; KNOWN_ISSUES entry now | defect 10 |
| `pendulum_value_iteration_vs_lqr` | identical; 2.4x faster | — |
| `cartpole_lqr` | the swing-up reference converges (179 iterations, J 9.97 against an infeasible 12.20); the printed Riccati gains change, K(0) moving to the converged value; `loop_fin.traj.u` loses `TimeVaryingFeedback`'s reference port unless kept; imports `lqr_gain_schedule` and never calls it | defects 1, 7; §5.4.4; §5.5 |
| `double_integrator_minimum_time` | edge cells: residual 0.47 → 0.0006; printed J* and arrival times identical | defect 6 |
| `double_integrator_policy_evaluation` | edge cells: J* moves 0.0495 relative at the edge | defect 6 |
| `line_sgd` | nothing | — |
| `pendulum_cost_to_go_approximation` | J moves 0.0043 (float64 value iteration and edge cells) | C2 fix, defect 6 |
| `pendulum_value_iteration_vs_lqr_vs_ppo` | identical | — |
| `gymnasium_interface` | not run (no `stable_baselines3`). The environments are step-identical (A1); the drone's return moves in the last digit once the bridge sits on the RL environment; `check_env`'s observation space (§5.8) | §2.5 |
| `particle_gymnasium_environment` | exercise stub; environment identical (A1) | — |
| `pendulum_value_iteration_vs_lqr_vs_ppo_sb3` | not run (no `torch`); environment identical; `env.clipping_states = False` keeps working at the middle | §2.5 |

### 4.3 GMC714 (winter term, moving from pyro)

No change: the names on the ROADMAP §4.3 checklist stay through the term:
- plants: `KinematicBicycle`, `TwoLink`, `ThreeLink`, `UR5`, `LongitudinalTorqueCar`, `DynamicBicycle`, `Pendulum`, `CartPole`;
- laws: `Impedance`, `TaskImpedance`, `JointImpedance`, `IntegralImpedance`.

The catalog support rule must count this gate (§2.10). The labs themselves were not read: they run on pyro, outside these repositories.

### 4.4 The examples (15 scripts)

All run (C3, M). The numbers that move:
- `cartpole_swingup_trajopt`: defect 1.
- `pendulum_compare_planner`: defects 2 and 9. TrajOpt's simulated J moves 41.22 → 42.18; RRT reaches its goal at seed 0.
- `racecar_dynamic_mpc`: SLSQP sensitivity; laps 28.6 → 27.8 m.
- `racecar_kinematic_mppi`: **an edit**, `control_cost=` to `alpha=`.
- `pendulum_mpc_autotuning`: Adam's form; tuned J 0.7604 → 0.7434 (§5.4.3).
- `pendulum_pid_autotuning`: the printed parameter dict loses `e_int_*`; the gains are identical.
- `pendulum_classical_control`: the model printout loses `x (2)` (`expose_state`).
- The four games: the live step (§5.4.1).

### 4.5 Tutorials (soft: rewritten to fit the library)

9 of 18 run on the prototype (C3, M). The 9 failures, each for a named reason:
- `advanced/01`: `kind=`;
- `core/06` and `advanced/05`: keyword-only `rollout`, which round 3 overturns, so these return;
- `core/01`: `Simulator.solver_mode`;
- `core/07`: `program_evaluator`, and under §5.2.5 its `pid.params = …` line;
- `core/09`: `FigureSpec`;
- `advanced/02`, `advanced/03`, `showcase_minilink`: unbuilt RRT animation, MPPI futures plot, live plot.

### 4.6 jaxnet (research; never edited by this work; its `dev` pins minilink `dev`)

**Today on the prototype** (C3, M): 6 of 6 demos run, 137 of 146 tests pass. The nine failures:

| Tests | Count | Cause | What clears it |
| --- | ---: | --- | --- |
| `test_flying`, three `minirig_design` | 4 | positional `rollout` | the overturn in §5.2.1 |
| `minirig_analysis` | 2 | `compute_trajectory(port=)` | the overturn in §5.4.1 |
| `test_solvers` | 1 | `SampledSystem(kind=)` | jaxnet drops `kind="plant"`, which the hand-wired loop no longer needs |
| `femnet_tow` | 1 | `discretize(diagram)` defect: the tow drifts 0.073 m/s; pull off by up to 2.1 MN | the fix in §7 |
| `getting_started` door loop | 1 | not traced | open (§7) |

**What else changes for jaxnet:**
- `NetStep`'s `self.params = net.params` (inside `__init__`) shares the net's dict as documented, under §5.2.5.
- `M` stays, so there is no `def M` → `def H` rename (§5.2.11).
- `compute_internal_signals_dict` is kept for borrowed importers.
- `minimal=False` stays, and the default no longer crashes (§5.1).
- `Rod`, `ExtrudedPolygon` and `render` stay; `renderer=None`, `input=None`, `tf=` and `sim_dt=` stay.
- `is_3d=` ×5 changes if it goes.
- `femnet_tow` took 30.7 against 13.2 s (single run, unrepeated).

### 4.7 Workbench (research)

| Prototype | What changes |
| --- | --- |
| `dynamic_supervisor` | reads `driver.subsystems["mpc"].pv` through `mpc % dt`: the clocked view must forward attribute reads (§5.2.3). `simulate` did not finish on the prototype (>2,400 s against 538 s) until the held command returns to the state. `evaluate`: the judge holds the input at the last sample, a defect to fix (§7). `tune` needs `cyipopt` (both sides). Path helpers (4 files), `guess=`, `params`, `corridor_field(...).as_set()` and `TrackCorridorOverlay` all stay. |
| `dynamic_supervisor/simulate_friction` | needs multi-rate loops: not built (§8) |
| `friction` | `racecar_mu_mpc`: 699 against 120 s until the held command is fixed. `racecar_friction_estimation`: the live step moves its run. `car_outline`, `UdeSRacecarDyn`, the car's sensor ports stay. |
| `models.py:228` | `car.params = …` after construction: **an edit** under §5.2.5 (an item write) |
| `estimation.py` | `autowire` stays at the middle |
| new | receives the C export (§2.11) |

### 4.8 Teaching beyond the course lists

At the middle point, nothing teaching uses leaves, except:
- `rrt_star_live` keeps working only if the live-search callback keeps the name `LiveSearchPlot`;
- `hybrid_multi_rate.py` and `mpc_dual_rate.py` need multi-rate (not built);
- three scripts lose `TwoMass`/`ThreeMass`, if you drop them.

Teaching documents to correct (yours):
- `numpy_linear_systems` says SciPy's `place_poles` implements Ackermann;
- the dp-notes link `minilink/control/lqr.py`.

---

## 5. The decisions, in order

**The order:**
1. Today's defects: each moves a number, and none needs a cut.
2. The core, as one change, because every area is rewritten on its surface.
3. The rules that cut across areas.
4. The areas.
5. The unreviewed areas and the catalog.

**What each round-3 status means:**
- **Confirmed:** a round-3 test or re-read supports the round-2 pick.
- **Amended:** the pick stands with a change.
- **Overturned:** round 3 recommends otherwise.
- **New:** no round decided it.

### 5.0 Where round 3 confirmed or overturned round 2

| Round-2 pick | Round 3 | Evidence |
| --- | --- | --- |
| Core 4(ii): plain attributes, an assignment rebinds | **overturned:** refuse a whole-tree assignment after construction | B2 `test_assignment_ruling.py` (the stale holder, M); D1 #5 (stale compile, M) |
| The sampled loop drops the held command from its state (C1's reading of core 3a) | **overturned:** keep the hold in the step state | C2, C3, D2: 4,973 MPC solves against 600; 4.2x (M) |
| Defect 4 (a): the automatic live step | **amended:** capped by the frame budget when drawing | D2: UR5 92 budgets on NumPy (M) |
| Core 10: `H` the one mass-matrix name | **overturned:** keep `M` | B2: the robotics notes write `M_b`, reserve `H` (read) |
| Sim 9: drop `port=` at the middle | **overturned:** keep | jaxnet `minirig_analysis.ipynb` passes `port=` twice (read by this stage); C3: 2 tests fail without it (M) |
| Trajopt 5a: keep `criterion=` at the middle | **overturned:** drop; the planned row adds it | B2: no caller (read) |
| Sim 4: keep `last_debug` | **overturned:** drop; the benchmark counts `f` calls | B2: RULES 2.4 allows it but does not ask for it (read) |
| Core 1: `rollout` keyword-only (prototype detail) | **overturned:** keep today's positional order | C3: 6 callers (M) |
| Round 1's control prototype: `kalman` in `control/` | **overturned:** stays in `estimation/` | A1 (M, read) |
| Core 1: drop the frozen form | **amended, yours:** a real reason on each side | B1: frozen 10.4–11.6 against 12.1–14.0 µs (M); B2: your explicit ask (read) |
| Graphics 2: drop the Plotly animation | **amended, yours:** it reverses the 2026-11-24 ruling | B2 (read) |
| Defect 3 (b): a given `eps` means finite differences | **amended:** the verbs' own `eps` default becomes `None` | C1 (M) |
| Control 4: one `TrajectoryFeedback` | **amended:** optional reference port (≈6 lines) | C2 (M) |
| Trajopt 3: one body per transcription on `xp` | **amended:** one defect function per transcription | E (blind) |
| Rule 6: `lqr_gain_schedule` importable | **amended, yours:** a convenience; remove the unused import between terms, or keep the name | B2 (read) |
| Core 9v: `autowire` at the middle | **confirmed, reason corrected:** a convenience with three users | B2 |
| Core 1, 2, 3a, 3d, 3e, 4b, 5, 6, 7, 8, 9ii | **confirmed by test** | C1 to D1 (M) |
| Defects 1, 2, 3, 5, 6, 7, 8, 9 | **confirmed:** today fails each; the prototype passes | D1, C2 (M) |
| Planners 1, 2; trajopt 1, 2, 7, 8; control 11, 12 | **confirmed by test** | C2 (M) |
| Graphics 4, 8 | **confirmed by test** | C3, A2 (M) |
| Rule 5: the episode in the step model | **confirmed and extended:** the Gymnasium bridge joins it | A1 (M) |

### 5.1 Today's defects (on today's code, first)

Each is a small fix on today's library. Each was reproduced as a test that fails on today (D1 `test_defects.py`, M) unless noted.

1. **The swing-up stops infeasible at 100 iterations.** Pick: 500 by default. It converges in 179 (M); the GRO860 `cartpole_lqr` reference changes.
2. **An open-loop plan is scored on its knot spacing.** Pick: the solution's step, capped by the automatic step (41.22 → 42.18, M).
3. **`linearize(eps=)` is ignored under JAX.** Pick: a given `eps` means finite differences, **and** every analysis and design verb's own default becomes `None` (C1). Without the second half, every design silently changes. One GRO501 notebook moves 7.9e-7.
4. **The live game's physics step depends on the machine.**
   - Pick, amended: the automatic accurate step, capped by today's budget calibration only when a session draws live, with a warning naming the step used.
   - Headless runs (`renderer=None`) are deterministic (§5.4.1).
5. **The automatic RK4 on JAX breaks ROADMAP §4.1's gate 2.** Pick: drop it. Measured: 5.3e-4 apart, then 0.
6. **Value iteration at the edge of the feasible set.** Pick: all three fixes. The minimum-time residual falls 0.47 → 0.0006; seven GRO860 heatmaps change at edge cells.
7. **The Riccati sweep holds `A(t)` at the left sample.** Pick: the interval's mean. It converges at second order; two GRO860 notebooks' printed gains change.
8. **MPPI's `control_cost` means "off" at 1.** Pick: rename it `alpha` with today's numbers. Two callers are edited between terms; the old name is refused loudly.
9. **RRT's `path_cost` is a duration.** Pick: report ∫g dt in the record, and keep path length as RRT*'s rewiring criterion.
10. **GRO860 `grid_world` passes `backend="loop"`.** Pick: the notebook edit between terms; the KNOWN_ISSUES entry now.
11. **`minimal=True` crashes on large models.** Pick: fall back to the raw realization with the existing warning. Not built: both sides crash on 276 states (M).
12. **The released key commands 0, not the trim.** Pick: return to the port's nominal value. Not built.
13. **New, from round 3:**
    - single shooting on NumPy stops at its guess (C2: J 3.046 against 2.949, M). The integrated transcription fixes it; on today's code, it waits for the cut;
    - `ProblemEnv.step`'s docstring misstates the failure charge (A1);
    - the C export's demo comment restates a gain it no longer has (A1);
    - `examples/pendulum_mpc_autotuning.py` says the class default is L-BFGS, but `"auto"` picks SLSQP (C2).

**Dependencies.** Each defect stands alone, except:
- 3 lands with its six verbs' defaults;
- 8 and 10 land with their course edits, between terms.

### 5.2 The core: one change, with everything that reads it

These land together, as round 2's §5.5 said: the compile, its rollout and `rate=` hook, simulation's fixed-step branch, the judge, MPPI, trajectory optimization, the SciPy solver, and every evaluator-method caller.

1. **One `Compiled` class** (confirmed).
   - Keeps:
     - the canonical boundary, which **casts every parameter leaf** and converts on the host (D1 #2, #3; D2 cause 1);
     - the device snapshot;
     - one `rollout` with `vmap`, in **today's positional order** (overturned);
     - the `rate=` hook, built once per judge (D2 cause 3);
     - gate 1's checks;
     - a compile cached per system for the derivative verbs (D2 cause 2);
     - today's NumPy speed as the budget.
   - That budget is not met yet: `f` is 1.32x slower and `compute_trajectory` 1.75x (2.09x with JAX absent) (D2, M). It is a recovery task, not a pick question.
   - Cost: the consumers are rewritten (round 2's list). jaxnet's 4 positional callers keep working.
2. **The frozen compiled form** (amended: yours).
   - Context: you asked for "frozen parameters, or parameters as arguments … each as fast as if hard-coded" (`compile-once.md`).
   - B1 measured the frozen form at 10.4–11.6 µs against 12.1–14.0 µs for the device snapshot: about 2 µs, or 15 %, per call.
   - Options:
     - (a) drop it and its large-leaf branch (size not measured);
     - (b) keep it.
   - **Pick: (a).** The gain is 2 µs on a call that costs tens; it reverses part of your ask.
3. **The sampled loop** (confirmed, with three round-3 conditions).
   - Confirmed: a general hand-wired sampled diagram; the plant integrated inside the tick (gap 0); `discretize(solver=, substeps=)`; the exact hold, which the discrete Kalman filter needed (A1); `NativeSampledSystem` and `kind=` gone.
   - Conditions:
     - `discretize(diagram)` integrates the flowing leaves jointly (C3, D1 #4: 0.716 off without it);
     - a tick law is refused in a flow diagram (D1 #6);
     - the clocked view `mpc % dt` forwards attribute reads to its source (C3: workbench's `.pv`).
   - **Multi-rate stays a pick but is unproven:** not built. Today matches the hand-written multi-rate loop exactly (D1 3c). It must be built and pass that test before the cut lands.
4. **The held command in the loop's state** (overturned C1's pick).
   - Context: a sampled loop holds each clocked block's last output, `u_k`, between ticks: the zero-order hold's memory.
     - Today keeps it in the loop's step state.
     - The integrated spine keeps it only inside a tick, so any reader of the loop at an arbitrary `(x, t)` re-runs the controllers. The animator does this at every frame.
   - Measured:
     - GRO501 C5.5: 341 against 81 s (4.2x, 3 runs, D2) and 4,973 against 600 MPC solves (C2);
     - workbench `simulate` does not finish in 2,400 s (C3);
     - `racecar_mu_mpc`: 699 against 120 s.
   - Options:
     - (a) record each clocked output in the trajectory and draw from it (C2's recommendation): fixes the drawing only;
     - (b) keep the hold in the step state, as today: the textbook sampled-data state `(x_p, u_k)`, which fixes every reader.
   - **Pick: (b).** It is the textbook's discrete state and fixes every reader at once; the cost is m entries of state per clocked block.
5. **Parameters.**
   - **(i) The shared part held once** (confirmed).
     - Add the refusal of a split at a traced alias path. Today refuses it; the prototype silently gives ẍ = −2, −2, −2 for a family of 1, 3, 5, and a gradient of (−2, 0) (D1 #1, M).
     - **Sub-decision (yours):** does the tree show the part at every path that names it (today; about 15 of today's 92 shared-parameter tests pin this) or once (the prototype; a student naming the second path gets a `KeyError`)?
     - **Pick: at every path, held once.** A path read off the diagram must resolve.
   - **(ii) The descriptors** (overturned).
     - Context: your ruling of 2026-12-01 gives the reason, "Adopting the given dict would leave every holder of the replaced dict stale". B2 reproduced it: with a plain rebinding attribute, the law sharing the spring stays at k = 1 (M).
     - Options:
       - (a) rebind (round 2): jaxnet's `NetStep` gets what it promises, but the stale holder returns, and D1 #5's stale compile with it;
       - (b) keep the descriptors and the ruling (≈75 lines);
       - (c) refuse a whole-tree assignment after construction. Inside `__init__` it binds (so `NetStep` shares the net's dict); afterwards, edits go by item or by `solve(params=)`.
     - **Pick: (c).** It admits neither silence and needs no descriptors.
     - Cost: workbench `models.py:228` and tutorial `core/07` each change one line.
     - A rare case either way: every other assignment found is in `__init__` (B2, grep).
6. **The running cost:** one `rate=` hook (confirmed). The Monte Carlo and the PID gradient are identical (C1, M).
7. **Linear systems:** one `StateSpaceSystem` plus `LinearizedSystem` (confirmed).
   - `LTISystem` goes; it is named in one teaching notebook and one tutorial, edited between terms.
8. **Facades:** one section per kind (confirmed). Cite `TestFacadeMixinMRO` as the basis, not a ruling (B2).
9. **Ports** (confirmed):
   - `expose_state` goes with a warning for one release. The four vehicle pages' 8 lines of `outputs["x"].labels` go with it (C2, A2).
   - Output dependencies default by the system's kind.
10. **The wiring layer** (new).
    - Context: the amended diagram surface lives in today's 1,689-line layer: `closed_loop`'s `Sum` insertion, `observer=`, `filter=`, `expose`, `autowire`, nested boundary outputs, and the connection table graphics reads. The integrated compile runs on it unchanged. Round 2's middle assumed ≈300 lines.
    - Options:
      - (a) keep today's layer, evaluated by the one compile (measured working);
      - (b) rewrite it to the prototypes' shape first (unmeasured size and behaviour);
      - (c) (a) now, then (b) as its own behaviour-preserving step, held by `test_diagrams.py` and `test_feedback_composition.py`.
    - **Pick: (c).** The compile does not wait on the rewrite, and the rewrite gets its own baseline. Up to +1,389 lines until it lands (R).
    - The plant-side merge rule (round 2 core 9i) lands in the rewrite. Not built yet.
11. **`GeneralizedMechanicalSystem`:** a child class (confirmed); **keep `M`** (overturned).
    - The robotics notes write `M_b ν̇ + …` and reserve `H(q) = Jᵀ M_b J` for the generalized-coordinate form.
    - jaxnet needs no rename. The notes' `N(q)` supports today's `N` (B2).
12. **Blocks and math objects:** reviewer B's middle (confirmed, run borrowed in every sweep).
13. **Operators** (confirmed):
    - the `Sum` insertion with `True` inputs (now a hard requirement);
    - the first-channel rule with a visible `Demux`;
    - `autowire` and `expose` at the middle (`autowire` a convenience with 3 users).

**Depends on:** 5.1's defects first, for clean comparisons. **Lands together:** items 1 to 9 and 13. 10 (b) and 11 can follow.

### 5.3 The rules that cut across areas (confirmed unless noted)

1. **A keyword with one value:**
   - keep it if a second value exists, is ruled or is planned;
   - remove it with its callers between terms;
   - never accept a keyword silently.
   - Applications: `renderer=` keeps three values; `is_3d=` goes with the 3-D matplotlib animation; `expose_state` warns.
2. **Plotting code location:** the verb stays a method; its body delegates to a plotting module; math modules import graphics lazily.
3. **The MPC overlays:** graphics' mechanism.
4. **One Gaussian policy:** one implementation of the numbers. Not built.
5. **The episode's meaning in the step model**, with the Gymnasium bridge on it (§2.5).
   - Lands with: the step problem, the rollout environment, MPPI's rollout, RL's episodes, and the Gymnasium bridge.
   - Cost: the GRO860 Gym notebooks' numbers move once, in the last digit.
6. **Names with no caller: count everything first.**
   - Applications: the three gains stay at the root; the R3 twins are the ruling's; `poles` stays; `modal_analysis` and `linearize_matrices` go.
   - Amended by round 3: `criterion=` and `last_debug` are conveniences and go. `lqr_gain_schedule` is yours: its only use is an import never called.

### 5.4 Area decisions with a round-3 change

1. **Simulation.**
   - Keep `port=`: overturned; jaxnet calls it.
   - Drop `last_debug`: overturned. Size: ≈10 lines either way.
   - The live step capped by the frame budget: amended. Cost: a heavy plant on a slow machine runs coarser when drawn live, with a warning; headless runs are unchanged.
   - The rest as round 2: `scipy` only; solver classes and `solver_warnings=` out; the no-state branch; the host seam kept in core (not built); the R147 cross-check moved to the tests (yours).
2. **Trajectory optimization:** drop `criterion=` (overturned). One defect function per transcription (amended). The rest as round 2.
3. **Adam's form** (new, yours).
   - Context:
     - the prototype steps Algorithm 1 of the textbook, η·m̂ / (√v̂ + ε);
     - today steps the efficient form, η√(1−β₂ᵏ)/(1−β₁ᵏ)·m / (√v + ε).
     - They differ only in where ε sits: 1e-6 in one plan, amplified by the outer search to 2 % in the tuned J of `pendulum_mpc_autotuning` (0.7604 → 0.7434).
     - With today's form patched in, the integrated tuning is bit-identical to today's (C2, M).
   - Options: (a) Algorithm 1; (b) today's form.
   - **Pick: (a).** It is the form the course would write. Cost: the example's tuned numbers move once.
4. **Control:** add an optional reference port on the merged `TrajectoryFeedback` (≈6 lines E; amended). The rest as round 2, with the reasons corrected by B2:
   - `JointImpedance` stands on R63 and the GMC714 names;
   - the region-of-attraction drops stand;
   - `e_int_*` is yours; the recommendation is to drop it.
5. **Planners:** as round 2. B1 restated the reasons:
   - the 4-D value-iteration extrapolation is about 20 min, not 35;
   - the memory reason holds.

   Tabular learning (≈250) and SAC (≈260) are yours.

### 5.5 Decisions that are yours only (each reverses a ruling, removes a name, or is a look)

- **Rulings reversed:**
  - the frozen form (§5.2.2);
  - parameters 4(ii) (c), which retires the descriptors your ruling relied on, while keeping its reason;
  - the Plotly animation (reverses 2026-11-24; the matplotlib player and Meshcat both play in Colab);
  - R147's public cross-check;
  - R3's twins, if you want them gone;
  - RULES 1.5's rewording;
  - `X0=` (reopens R177).
- **Names leaving:**
  - `NativeSampledSystem` (you ruled its signature);
  - `LTISystem`;
  - `lqr_gain_schedule`, between terms;
  - the four spatial field classes and `CollisionBody`;
  - `e_int_min`/`e_int_max`.
- **Looks:**
  - the diagram's rerouting into nested boxes (5 nodes in 41);
  - the catalog's looks moved off the plant pages into skin functions (CONSTITUTION §2 allows shapes on a system; moving them is a choice, not a fix).
- **Catalog membership:** `Plane2D`, `QuarterCar`, `TwoMass`/`ThreeMass`.
- **Learning:** tabular and SAC.
- **Adam's form.**

### 5.6 The unreviewed areas and the catalog (new)

| Decision | Pick | Depends on |
| --- | --- | --- |
| The workspace scene: one `ProbeField` behind the four verbs, no collision-body class, landed **with** the geometry move | yes | graphics' figure pick; the Plotly ruling (for the plots) |
| TODO D2's "dead module" row | correct it to "moves with the geometry move" | — |
| Estimation stays its own band, `kalman` in it | keep | — |
| The discrete Kalman filter | wait for the GRO860 chapter | — |
| The Gymnasium bridge: one class on the RL environment's step | yes | rule 5 (§5.3) |
| `check_env` on a start law wider than the state box (the drone: seed 456) | the observation space is the whole space; the box stays the training zone. No printed number moves | yours (student-facing) |
| The C export | move to the workbench | — |
| The catalog support rule counts the course checklists (ROADMAP §4.2, §4.3) | yes | before any catalog cut |
| The catalog at the middle (36 classes), twins merged, car sensors merged on the base | yes | the support rule |
| `BouncingSpheres` to the benchmarks | yes | — |

---

## 6. The migration order, and how each step is held

**How every step is held:**
- **The seeded baseline** (AGENTS.md's refactor protocol):
  - before a step, capture every touched path to JSON in the scratchpad, run it twice, and `cmp` the two files;
  - after the step, the bar is byte-identical, except for the numbers this proposal names as moving (§4), each with its own test.
- **The round-3 harness gives the baseline for the whole hard set:** C3's `run_case.py` and `compare_runs.py`. Today's runs are kept as one JSON per case under `cleanroom/round3/integrate-*/runs/today/`. The `.npz` trajectories are regenerated by each stage's `sweep.sh`.
- **The tests D1 wrote become the invariant gate** (`cleanroom/round3/stress-invariants/`): `test_invariants.py`, `test_grad.py`, `test_batches.py` and `test_defects.py`, each run on both sides.

| Step | What lands | Held by |
| --- | --- | --- |
| 0 | §5.1's defects, one commit each, on today's code; the KNOWN_ISSUES entry; the course edits queued for between terms | `test_defects.py`: each case FAIL → PASS on today; the C sweep shows only the named numbers moving |
| 1 | §5.2 items 1 to 9 and 13: the compile and every reader, with the round-3 fixes built in (boundary, compile cache, rate closure, held command, joint `discretize`, tick-law refusal, `step` → `x⁺`, split refusal under trace) and multi-rate built | the C sweep (31 cases: identical or a named cause); `test_invariants.py` 20/20, `test_grad.py` 832 leaves, `test_batches.py`; D1's multi-rate check 3c; jaxnet's 146 tests (today 146/146; the target is the same, with `kind="plant"` the one jaxnet edit); D2's `time_boundary.py` and `time_retrace.py` (≤ today's traces), `count_solves.py` (one solve a tick), `probe_live_frame.py` |
| 2 | Parameters (§5.2.5) | `tests/unittest/test_shared_parameters.py` (92 tests; the ≈15 representation tests follow your sub-decision); B2's `test_assignment_ruling.py`; D1's spring family under `vmap` and `grad` |
| 3 | Linear class, facades, ports, operators; the mechanical child | `test_diagrams.py`, `test_feedback_composition.py`; round 2's `test_linear_one_class.py` (6.27 rad), `test_mechanical_child.py` (5 bodies), `test_merge_rule_plant_box.py`, `test_loop_disturbance_noise.py` |
| 4 | Simulation and the live session | C1's `measure_live.py` (against RK4); round 2's `test_static_leaf.py`, `test_constant_u.py`, `test_presets.py`, `test_host_tick_seam.py`; jaxnet `tests/headless.py` |
| 5 | Episodes: the step problem, the rollout environment, MPPI, RL cut, one Gaussian, the Gymnasium bridge | A1's `test_gym.py` (reward gap 0.0 on four problems); round 2's `test_mppi_exit_rule.py`; the GRO860 RL notebooks (numbers move once, last digit) |
| 6 | Trajectory optimization, the optimizer (with a NumPy path for `gd`/`adam`, D1 #10), the planners, control | C2's `test_c2.py`, `riccati_hold.py`, `swingup_record.py`, `adam_eps.py`; round 2's `test_multiple_shooting.py`, `finite_horizon.py`, `vi_engines.py`; E's `restyled/check_restyled.py` (backup bit-identical); D1's numpy-copies sweep (`gd`/`adam` without JAX) |
| 7 | Graphics (layered frames, three-layer line description, live plot, skins onto the shapes); the workspace scene with the geometry move | C3's `cases_graphics.tsv` (2,609/2,615 items); D2's `probe_player.py` (player within today's 9 s); A2's `test_shapes.py`, `test_pendulum_looks.py`; A1's `test_spatial.py`, `check_track_edges.py` |
| 8 | The catalog clean-up, estimation, the C export's move | A2's `test_twins.py`, `test_shapes.py`; A1's `test_estimation.py`, `test_c_export.py` (in the workbench) |
| 9 | The wiring rewrite (§5.2.10 (b)), on its own | `test_diagrams.py`, `test_feedback_composition.py`; the step-1 baselines, byte-identical |

**Timing:**
- A notebook on an active course's list is not edited during its term. The course edits of §4 land between terms, in the same change as their cut.
- The GMC714 names stay frozen through the winter term.
- jaxnet and workbench `dev` move when minilink `dev` moves.
- Every step ends with ruff, the targeted tests and the textbook check against `dp.py`. The long gates (full `pytest`, the regression gates, the notebook sweep) run once, on the finished branch.

---

## 7. The risk register

| # | What could still go wrong | How it would show | The test that catches it |
| --- | --- | --- | --- |
| 1 | The wiring rewrite grows back toward today's size, or changes behaviour | Line counts; a diagram's wiring or roles differ | `test_diagrams.py`, `test_feedback_composition.py`, round 2's `test_merge_rule_plant_box.py`; recount at 88 columns |
| 2 | Multi-rate is harder on the one compile than planned | Teaching's `hybrid_multi_rate.py`, `mpc_dual_rate.py` and workbench `simulate_friction` fail | D1 check 3c (today: gap 0 to the hand-written loop) |
| 3 | A family or gradient over a shared number is silently half-applied under JAX | ẍ = −2, −2, −2; gradient (−2, 0) | D1 `test_batches.py`, the spring family and two-dict `grad` (must refuse) |
| 4 | Retraces on a student's number types; the 200 µs boundary | Rollout recompiles (16 traces in 9 runs); `f` 13x slower on JAX | D1 `time_retrace.py`, D2 `time_boundary.py` and `probe_boundary.py` (target: today's 14–21 µs, one trace) |
| 5 | `discretize(diagram)` freezes internal couplings | jaxnet's tow drifts; a pendulum loop ends 0.716 off | D1's `discretize(loop, substeps=100)` check on three paths; jaxnet `femnet_tow` test |
| 6 | The held command leaves the state again | MPC solves per frame; GRO501 C5.5 at 4x | C2 `count_solves.py`; D2's wall time on `racecar_lqr_to_mpc` |
| 7 | The live step exceeds the frame budget | Games unplayable on NumPy (UR5 92 budgets) | D2 `probe_live_frame.py`: physics ≤ 1 budget a frame |
| 8 | NumPy speed stays 1.3–2.1x behind today | Every NumPy example slower | D2's `f` and `compute_trajectory` benches, alternated, against today |
| 9 | The derivative verbs or the judge recompile per call or per trial | `cartpole_lqr` 2.5x; drone example 2.1x and memory growing | A trace count in `lqr_trajectory`; a compile count in `problem.compare` (D2 §8) |
| 10 | A planner's controller does not trace | Comparisons fall back to NumPy loops (1.75x) | `jax.eval_shape` of every controller the planners return (D2 §8) |
| 11 | JAX absent: `gd`/`adam` import JAX | `pendulum_mpc_autotuning` with JAX blocked stops | D1's `run_blocked.sh` and numpy-copies sweep |
| 12 | jaxnet's door loop runs one sample | `getting_started` test fails | jaxnet `tests/test_getting_started.py`; the cause is untraced |
| 13 | The judge holds the plant input at the last sample | Workbench `evaluate` reads 5.4 at one sample | Workbench `evaluate` against today |
| 14 | The finite-horizon cost-to-go reads stage 0 | `J(x, 0.9)` = 0.4639 instead of 0.275 | D1 `probe_finite_horizon_law.py` |
| 15 | RRT and trajectory optimization refuse a non-box `U` | `AttributeError` on a power-limited problem | D1's level-set `U` check; today's `test_shared_parameters.py` cases |
| 16 | The prototype's line counts flatter it | Figures 38 % low against the formatted library | Count after `ruff format --line-length 88` (E's `prototype_lines_formatted.txt`) |
| 17 | SLSQP's chaos is read as a regression | `racecar_dynamic_mpc` trajectories differ | Compare lap metrics, not trajectories (C2 `sensitivity.out`) |
| 18 | The layered frames are not rebuilt | Notebook player 3.2x, GIF 1.8x | D2 `probe_player.py` |
| 19 | The unbuilt merges (step problem, one Gaussian, RL cut) move RL numbers more than the last digit | GRO860 Gym and PPO notebooks print different returns | A1 `test_gym.py` (gap 0.0); C3's PPO cases (identical today) |
| 20 | About 12 of today's 68 shared-parameter failures on the prototype are untraced (a problem's set numbers in the planner's tree; a stochastic planner's limits) | A planner ignores an edited set number | `tests/unittest/test_shared_parameters.py`, those cases traced before step 2 |
| 21 | The GMC714 labs need a name the gate list misses | A lab fails in the winter term | The ROADMAP §4.3 checklist, run as a smoke before the term |
| 22 | Teaching's local work not on `origin/dev-alex` | A notebook the reports never saw breaks | Re-read teaching's newest branch before each step |
| 23 | The 3e-6 MPC `z` gap (tutorial `core/08`) and femnet's Meshcat first pose hide a defect | Small unexplained differences | C3's cases, traced before step 1 closes |

---

## 8. What remains open

**Unbuilt round-2 picks** (designs only; each a risk above):
- multi-rate;
- the per-tick host seam;
- the step-problem merge with a native constructor, one Gaussian, the RL cut;
- RRT* and the live-search callback on the integrated RRT;
- the trajectory-optimization live plot as a callback;
- the three-layer Plotly line description;
- the layered frames and the live plot;
- the plant-side merge rule;
- the mechanical child class;
- `minimal=`'s fallback;
- the released key's nominal value;
- the skins rewritten onto the shapes;
- the wiring rewrite.

**Unmeasured:**
- the wiring rewrite's size;
- the style pass beyond one function (5 to 10 %, E);
- the frozen form's own line count;
- every middle and light-trim figure outside the prototypes (estimates; their arithmetic checked by B1);
- the spatial plots (≈150, E);
- the catalog's drawing saving beyond two pendulum pages.

**Not run:**
- the course notebooks that need `stable_baselines3` or `torch` (environments compared step by step instead);
- PPO training on the bridge;
- workbench `dynamic_supervisor` end to end on the prototype, which times out until the held command is fixed;
- the GMC714 labs (pyro);
- speed on any machine but one 4-core cloud machine;
- Meshcat in a browser;
- the tutorials in graphics-only mode.

**Not traced:**
- jaxnet's door loop;
- the 3e-6 MPC gap;
- MPPI's lower clearance on two seeds (B1: 0.054 and 0.028 m against today's lowest 0.083);
- why the k-d tree grows a different tree.

**Questions only you can answer** (§5.5), plus:
- whether the website's "PPO / SAC" is a commitment;
- whether the robotics notes' plane chapter will use `Plane2D`;
- whether a course will use an n-mass chain.

---

## 9. Corrections carried into this document

| Correction | Where it was stated | What it should say | How known |
| --- | --- | --- | --- |
| Library totals | rounds 1 and 2 | 1,315 lines lower | B1, R |
| `approximation.py` saving | round 2 | −101 lines, not −≈110 | B1, R |
| `LiveSearchPlot` | round 2 | 59 code lines, not 132 | B1, R |
| The finite-horizon extension | round 2 | 23 lines, not 24 | B1, R |
| Round 2's own sums | round 2 §1.3 | the low-end rise is 780, not 830; the hard cut's high end is 21,557 | B1, A |
| The frozen form | round 2 | about 15 % faster, not "the same" | B1, M |
| The interpreted reference's cost | round 2 | 1.6–1.7x, not 2.3x | B1, M |
| Course labels in D2's table | D2 | `cartpole_lqr` is GRO860; `racecar_lqr_to_mpc` is GRO501 C5.5 | this stage, read on teaching `origin/dev-alex` |
| Course count | the brief ("20 notebooks") | 19 distinct notebooks: GRO501 6, GRO860 13 | this stage, read |
| `port=` | round 2, B2 ("no caller") | jaxnet calls it | this stage, read on jaxnet `dev` |
| The integrated package size | C3 (5,016) | 5,035 after the last edits | this stage, R |
| Catalog counts | TODO | 51 plants, not 50; 72 label copies, not 56 | A2, R |
| The spatial overlays | TODO D2 | not a dead module | A1, read |

---

## Files

On `claude/cleanroom-run`:
- this stage: `cleanroom/round3/final/` (`totals_r3.py`, `totals_r3.txt`, `integrated_lines.txt`, `JOURNAL.md`);
- the integrated prototype: `cleanroom/integrated/` (`BORROWED.md` lists what is still today's);
- the stages: `cleanroom/round3/{gaps-spatial, gaps-catalog, verify-numbers, verify-reasons, integrate-spine, integrate-planners, integrate-sweep, stress-invariants, stress-speed, readability}/`.

