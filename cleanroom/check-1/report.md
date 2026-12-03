<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Adversarial check of the core, simulation and trajectory-optimization reviews

**What it is:** the overnight clean-room run's check of wave 2 (the two independent core reviewers, A and B) and wave 3 (simulation; the planning problem and trajectory optimization). For each area I:
- reran its requirement scripts;
- recounted its lines on both sides with one method;
- searched everything each proposed drop could break;
- judged each proposal against PLAN.md §2 (the constitution first, lines last) in both directions.

**Where the evidence is:** on `claude/cleanroom-run`, under `cleanroom/check-1/`:
- `count.py`, the one line counter;
- `search_drops.py` and `search_drops.txt`, the drop search over examples, tutorials, all of teaching, all of workbench, ROADMAP and TODO;
- `reruns/`, the four reruns, with trajopt's JSON;
- `JOURNAL.md`.

Nothing outside `cleanroom/check-1/` was edited. I wrote no library math, so the textbook check against `dp.py` does not apply to this check.

**Verdicts:** each claim is **confirmed**, **refuted** (with the evidence) or **unverified** (with why).

## 1. In plain words

- **The numbers hold.**
  - All four prototypes reproduce their claimed results on a rerun.
  - Core A: 34 rows, identical to its committed output except one wall time.
  - Core B: 21 of 21 pass, 18 of them at exactly 0.
  - Simulation: the comparison printout is byte-identical to `results.txt`.
  - Trajectory optimization: the JSON is identical to `results/*.json` except wall times.
  - I reproduced the three findings about today's code that each depend on one measurement:
    - the swing-up example does not converge (179 iterations at `maxiter=500`);
    - an open-loop plan is scored on too coarse a step (41.22 against 42.20);
    - the off-road game's step is too coarse (0.263 against an RK4 reference).
- **The line counts hold, with two exceptions, both in trajectory optimization:**
  - the prototype is now 771 code lines, not 735, because `judge.py` grew after it was counted;
  - its "trajectory optimization" row says 2 031 where the files sum to 1 957; the 7 665 total is right.
  - The simulation report's per-module rows for the hard cut and the middle are not additive, because the engine row already holds the input, grid and warning code.
- **Five proposals collide with the plan of record or a recorded ruling.** Each needs the maintainer's eye before anyone builds on it:
  1. **Core A's `LinearSystem`.** The prototype's `f = A x + B u` ignores the operating point it stores. The maintainer's ruling on linear models (ROADMAP, "the linear models", ruling 11) removed exactly that shape. Under it, `lqr(lin) @ lin` settled the pendulum at 6.27 rad. Core B's pick does not state the ruling's semantics either.
  2. **Core A's decision 13** (refuse `eps` in `linearize` unless finite differences are asked for). It breaks the GRO501 course notebook `cartpole_dynamic_controller`, which calls `linearize(sys, x_bar, np.zeros(1), eps=0.01)`. The report does not list that break.
  3. **Trajectory optimization's decision 2** (drop `multiple_shooting`). ROADMAP §4.1, the GRO860 checklist, names `multiple_shooting` as surface of the trajectory-optimization topic. "No user" is a usage count, not a judgement against the direction.
  4. **The core hard cuts drop the compile-time probes and the forgotten-`super().__init__()` guard.** ROADMAP §4.1 gate 1 requires both. They belong in every point of the spectrum, not only the middle.
  5. **Trajectory optimization's decision 4** (merge `penalize_failure` into `failure_cost`). It edits the keywords of two GRO860 course notebooks, `pendulum_cost_to_go_approximation` and `particle_gymnasium_sb3`. The report calls them "two DP notebooks"; only one is DP. It is allowed in v0.4 only with the notebook edits in the same change, and between terms.
- **Missed breaks.** The drop lists miss live teaching code:
  - `autowire(strict=True)` in `robotic/kinematic_nullspace_five_link.py`, missed by both core reviewers;
  - `Trajectory.resample` in three `driving/` scripts (missed by core B's hard cut) and in workbench's friction prototype;
  - `expose_state=True` in `discrete_time/step_fibonacci.py` (missed by core A).
  - Core B's "workbench `at`: 5 files" counts `PolylinePath.at`, not `Trajectory.at`.
- **Kept only because it exists today:**
  - simulation keeps `port=` (no caller anywhere) and the `scipy_stiff` preset (no caller anywhere; kept as "a contrast a course can teach");
  - trajectory optimization's middle keeps today's evaluator plumbing for the running cost, while both core reviewers move it out of core.
- **One finding backs a proposal more strongly than its reviewer knew.** Simulation decision 7 (drop the automatic RK4 on JAX for grids of 10 000 points or more) is required by ROADMAP §4.1 gate 2: "never selects a solver from the point count". Today's `RK4_AUTO_MIN_TIME_POINTS = 10_000` breaks that gate on JAX.

## 2. Method

- **Reruns.**
  - Headless (`MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy`), with `PYTHONPATH` set to my worktree, at most two jobs at a time, on the 4-core cloud machine shared with one other agent.
  - Two scripts write into their own folders (core A's `numbers.json`, trajectory optimization's `results/`), so I ran copies from my scratchpad. Core B and simulation ran in place; simulation wrote to the scratchpad through `SIM_OUT`.
  - Core B's script needs `PYTHONPATH=$PWD:$PWD/cleanroom/core-b/prototype`, as its docstring says. Its report links `run_requirements.out`, which is not on the branch; my rerun is in `reruns/core-b.txt`.
- **Line counts (`count.py`):**
  - physical lines = `len(source.splitlines())`;
  - code lines = lines carrying any token other than a comment, newline or indent, minus the docstring lines of each module, class and function (core A's method).
  - I also computed the strip method core B and simulation used (not blank, not starting with `#`, not a docstring line). It gives the same total on every set counted here, so the four reports' different counters are comparable.
- **Drop search (`search_drops.py`):**
  - a ripgrep pattern per drop over `examples/`, `tutorials/`, all of `/home/user/teaching` (the 20 course notebooks listed separately), all of `/home/user/workbench`, ROADMAP and TODO;
  - a second pass that counts code cells only in notebooks, so an API table in a tutorial's text is not a "use";
  - every hit quoted below was read in context.

## 3. Core reviewer A

### 3.1 Numbers

| Claim | Rerun | Verdict |
| --- | --- | --- |
| Five scripts on the prototype, bit-identical where the same scheme runs (`pendulum_classical_control`, `cartpole_dynamic_controller`, `pendulum_pid_autotuning`, `racecar_kinematic_mppi`, `ode_simulation`) | All 34 rows give the same verdict and the same max_abs/max_rel as `run_requirements_output.txt`. Only the racecar wall-time row moved (today 8.79 s, prototype 9.30 s; claimed 7.51 and 8.82). | confirmed |
| Racecar speed, one run each: today 7.5 s, prototype 8.8 s | 8.8 s against 9.3 s here; one run each, not a fair comparison, as the report itself says | confirmed as stated, not a speed result |
| JAX gradient warm: 3.5 ms today, 3.0 ms prototype | not rerun | unverified (no committed script times it) |
| ~4 400 lines in functions nothing runs (1 803 tutorial-only, 2 587 never run) | `never_run.py` rerun gives a byte-identical `never_run.txt` (1 803, 2 587). These are physical lines of functions, against the area's 20 524 physical; course notebooks read but not run (SB3) count as not running. | confirmed, with that caveat |
| Defect: `linearize(eps=0.01)` ignores `eps` under JAX | `linearize(CartPole, eps=0.01).A()` equals the call at `eps=1e-6` exactly, and is 5.8e-4 from `method="fd", eps=0.01`. `derivatives.jacobian` documents `"auto"` as "exact under JAX", so it is documented behaviour that makes a course notebook's keyword a silent no-op. The notebook's A matrix also differs between the Basic tier (finite differences at 0.01) and a JAX install (exact) by 2.7e-5 relative. | confirmed (the behaviour); "defect" is a fair word for a silent no-op |
| Defect: `PID @ plant` with a wider `y` silently feeds `y[0]` | `PID(Kp=1) @ CartPole()` builds `controller, plant, demux, error` with no warning. The rule is written in `feedback`'s `of=` docstring ("a scalar input against a vector output takes component 0 through a visible `Demux`") but not in `@`'s. Core B calls the same behaviour a convention to document (§5). | confirmed as behaviour; "silent" is half true (no warning, but a visible block) |

### 3.2 Line counts

| Set | Report | Recount | Verdict |
| --- | --- | --- | --- |
| Area today (`core/`, `blocks/`, `dynamics/abstraction/`) | 20 524 / 11 219 | 20 524 / 11 219 | confirmed |
| Prototype without and with the `adopt.py` harness | 1 312 / 882 and 1 441 / 969 | same | confirmed |
| Groups C 2 438, D 716, F pages 720, F blocks 625, G 2 480 | by file sums | same | confirmed |
| Light trim ~13 400 / 7 000, middle ~4 600 / 2 950, hard cut ~3 100 / 2 000 | estimates | not measurable | unverified (only groups A–F are partly measured) |

### 3.3 Drops: what they break, and whether the necessity judgement holds

| Proposal | What the search finds | Verdict on necessity |
| --- | --- | --- |
| 1. One compiled evaluation path; the interpreted reference dropped | No script, tutorial, teaching or workbench caller; tests only. RULES 1.5 asks for a compile-versus-reference parity guard; core B keeps the reference test-only for that reason. | holds; RULES 1.5 must be reworded or the reference moved to tests |
| 2. One diagram class, the step and sampled names as thin subclasses | `StepSystem`/`StepDiagramSystem` are used by 7 tutorials and 5 teaching scripts (`discrete_time/`, `hybrid_systems/`); the names are kept | holds |
| 3. Parameters as plain dicts; the two-place plant sharing removed | `held_params`/`member_keys`/`with_leaf` appear in 4 workbench files (`dynamic_supervisor`: the notebook, `minilink_proto/fields.py`, `sets.py`, `supervisor/drivers.py`). The report says "workbench's deep imports break". TODO §4 plans to delete `minilink_proto` once it imports minilink's own. | holds; the workbench break is real and is research code, not a requirement |
| 4. Drop `expose_state` (state always readable as `x`) | Code use in the GRO860 course notebook `particle_gymnasium_sb3` (read, not run) **and in `teaching/discrete_time/step_fibonacci.py`**, which the report misses; text in `tutorials/core/01_systems`; workbench's `11-18_car_trajopt` ladder (3 files). Accepting the keyword silently for a release keeps all of them running. | holds; the teaching script must be added to the list |
| 8. Seven linear classes become one `LinearSystem` with an optional operating point | No course notebook imports the lattice names; `teaching/control/frequency_response.ipynb` and two tutorials name them. **The prototype's `f`/`h` compute `A x + B u` and ignore the stored `x_bar`.** That is the deviation model the maintainer's ruling 11 replaced with `ẋ = f(x̄, ū) + A (x − x̄) + B (u − ū)` in the plant's own coordinates (ROADMAP, "the linear models"). The five scripts pass because none closes a loop on a linearization. | **refuted as designed**: the class must carry ruling 11's semantics (own coordinates, the drift `f(x̄, ū)`, `deviation_model()`), or the 6.27 rad defect comes back |
| 9. `GeneralizedMechanicalSystem` folded into `MechanicalSystem` as an `N(q)` hook | Only `Boat2D` and `Plane3D` use it. Workbench's boat files are 2024 entries that predate minilink (no minilink import). TODO §1 has an open maintainer row ("the mechanical hierarchy … reviewed") whose proposal makes it a *child* of `MechanicalSystem`. | holds on usage; the decision belongs with that open TODO row, so present it there |
| 11. Drop `NativeSampledSystem` and the exact hold | No caller anywhere; tests only. ROADMAP records a ruling of 2026-11-11 (Q6) that shaped its signature. | holds; the shape was ruled recently, so it is the maintainer's |
| 13. Refuse `eps` in `linearize` unless `method="fd"` | **Breaks the GRO501 course notebook `cartpole_dynamic_controller`** (`linearize(sys, x_bar, np.zeros(1), eps=0.01)`), the only `eps` caller besides `tutorials/core/01`. The report lists no break for this decision, and it also contradicts core A's own design §5 ("no `method=` on `jacobian` beyond `"auto"`"). | **refuted as stated**. Gentler options that keep the notebook running: `eps` given means finite differences, or a warning. |
| Group G hard-cut drops (`SampledCost`/`StepCost`, `CallableSet`, `OutputField`, `Particles`, barrier shapings) | `StepCost`/`SampledCost`: `tutorials/core/04` (code), 05, 08. `Particles`/`CallableSet`/`OutputField`: `tutorials/core/03` (code); workbench `dynamic_supervisor` (`OutputField`). Barrier shapings: `quadratic_hinge`/`quadratic_excess` are in two examples and the course notebook `racecar_toward_mpc`, so they stay; `inverse_barrier`/`occupancy` are workbench only. | holds; the report's own caveat applies (group G not prototyped) |

### 3.4 Against the bar

- **Decision 7, "each verb one line on one base class".** Core A's design §7 names the risk: a one-line verb with `**options` hides the tool's keywords from `help()`. That is an options bag on the verb interface (RULES 2.5, which TODO §6 cites for `SimulationOptions`). Core B's version spells out the keywords in two-line delegations; prefer it. **Flagged: verb interface.**
- **Decision 6, "the running cost as a block of the loop".**
  - It is textbook (an augmented state `ż = g(x, u)`) and reproduced today's cost bit for bit.
  - It also turns a cost, one of CONSTITUTION §2's mathematical objects, into a `System` that would appear in the judge's diagrams and recorded signals.
  - Core B keeps the cost off the diagram, integrated beside the plant on the judge's side.
  - **Flagged as a maintainer choice:** what a student sees on `plot_diagram` and `traj.of(...)`.
- **Decision 4, "the state always readable as `x`".** It makes an implicit pseudo-port of every state. Both reviewers converge on it (core B's design §5: "no `expose_state=` flag"). It is readable, but undocumented magic until DESIGN states it.

### 3.5 Kept only because it exists?

- Core A justifies keeping multi-rate and today's noise generator by use: two teaching scripts and a workbench log for multi-rate, the seeded course numbers for the noise. The noise argument is a real constraint, not inertia.
- The mechanical page is kept with a reason (the textbook form).
- No piece is kept without a reason.

## 4. Core reviewer B

### 4.1 Numbers

| Claim | Rerun | Verdict |
| --- | --- | --- |
| 21 checks on five scripts, 18 bit for bit, the other three within 4·10⁻¹⁴ | 21 of 21 PASS; non-zero: LQG loop 3.4e-14, PID gradient 2.2e-16, notebook loop 2.0e-14 | confirmed |
| Racecar 8.3 s today, 15.2 s prototype; LQG 1.4 s against 1.8 s | racecar 9.8 s against 18.1 s here (one run each); the ratio holds | confirmed (slower prototype, for the stated reason: recording outside the compiled run) |

### 4.2 Line counts

| Set | Report | Recount | Verdict |
| --- | --- | --- | --- |
| Spine today | 7 736 | wiring 1 843 + page 2 739 + compile 2 438 + step 716 = 7 736 | confirmed |
| Page | 1 418 | `system` 329 + `signals` 180 + `params` 510 + `inspect` 189 + `reporting` 20 + `exports` 27 + `options` 13 + `__init__` 47 + `backends` 103 | confirmed |
| Facades, trajectory, linear (361/100/144/115), blocks, math objects | 1 082, 239, 720, 625, 2 138 | same | confirmed |
| Prototype spine | 838 | `system` 159 + `diagram` 211 + `compile` 284 + `step` 127 + `trajectory` 27 + `linear` 30 = 838. The package is 1 571 / 1 039 in all; the rest is `blocks.py` 59 (area code, left out of the "spine"), `hosted.py` 64, `simulate.py` 56 and `__init__` 22. | confirmed; note that 59 lines of blocks the prototype built are not in the 838 |
| Totals: hard cut ~3 100, middle ~4 500, light trim ~8 000 | estimates | — | unverified |

### 4.3 Drops

| Proposal | What the search finds | Verdict |
| --- | --- | --- |
| §5.A hard cut drops `ParamTree` and the path helpers | Workbench: 4 files, not 2. Middle (the pick) keeps the helpers. | holds |
| §5.B hard cut drops `autowire`, `expose`, `closed_loop` options and `feedback()` | Missed: **`teaching/robotic/kinematic_nullspace_five_link.py` (`autowire(strict=True)`)**. `closed_loop(reference=…)` is in one teaching notebook, `control/state_space_design.ipynb` (2 code cells), not "two control/ scripts"; `sensitivity_functions` only mentions it in prose. `feedback(` is in `control/frequency_response.ipynb` and `control/pid_anti_windup.py`, plus `tutorials/basics/02`. | the break list is incomplete; the middle keeps all of these, so the pick holds |
| §5.C the compile cut to one class | Today's internals are called from outside: `.compile(backend=…)` with evaluator methods in `teaching/auto_tuning/pid_autotuning_animation.py`, `optimal_control/cartpole_rollout_gradients.ipynb`, `system_identification/pendulum_sys_id.py`, workbench (`neural_controller_jax`, `mpc_path`), and tutorials 05/06/08. The report says the planning areas get rewritten; it does not list these teaching scripts. | holds on design; the cost is understated by those files |
| §5.C and §5.A hard cuts drop the compile probes (shape check, feedthrough probe) and the `super().__init__` guard | **ROADMAP §4.1 gate 1:** "Wrong-shape `f`/`h`/port computes fail at `compile()` on both backends; a forgotten `super().__init__()` gives a named error". | **refuted for the hard cut**: these must sit in every point, not only the middle |
| §5.D hard cut drops multi-rate | `teaching/hybrid_systems/hybrid_multi_rate.py`, `teaching/mpc/mpc_dual_rate.py`, `tutorials/advanced/01`, workbench `11-11_pathtracking_E26` (3 files). The middle keeps it. | holds |
| §5.E hard cut drops `render`, `get_diagram`, `plot_input_output_map` | `plot_input_output_map`: `tutorials/basics/02` (code). `render(` in `particle_gymnasium_sb3` is Gymnasium's `env.render()`, not a minilink verb. Workbench hits are 2024–2025 entries that predate minilink. TODO lists these verbs as "decided before V3". | holds |
| §5.F hard cut drops `resample`, `at`, `save`/`load` | Missed: **`Trajectory.resample` in `teaching/driving/{pure_pursuit,stanley,los}_racecar.py` (live code) and workbench `prototypes/friction/racecar_mu_mpc.py`**. The "workbench `at`: 5 files" are `path.at(s)` on geometry paths, not `Trajectory.at`. `save`: `tutorials/core/09` (4 code cells). | the break list is wrong in both directions; the middle keeps `resample` |
| §5.G hard cut: `StateSpace` with constant matrices | The prototype's `StateSpace` is not a `System` (no `f`); the pick (b), one `StateSpaceSystem` reading `params`, does not say whether `f` is in the plant's coordinates (ruling 11). | unverified as designed; same caution as core A |
| §5.H hard cut drops `Step` and seven other blocks | `Step(` in 11 teaching files and 5 tutorials, as the report says. | confirmed, and the report already calls the middle "the honest floor" |

### 4.4 Against the bar, and inertia

- **Decision 7.7, one merge rule for the operators.** It changes the ids inside `(C >> G) @ P`. I found no course notebook that reads such ids with `traj.of`, so the report's "low stakes" holds. Unverified on `plot_diagram` figures in notebooks.
- **Decision 7.9, keep `Demux` instead of slicing in `connect`.** Justified by what the student sees on the diagram. Not inertia.
- **Where it lands on today's answer, it says why:** the mechanical bases (the textbook form), the port model, the noise generator (NumPy/JAX identity). This meets PLAN §2's last paragraph.
- **Process note:** core B's journal records that it wrote `report.md` with a shell heredoc after the harness refused report files. The other agents did not work around the refusal.

## 5. The two core reviewers side by side

| Question | Reviewer A | Reviewer B | Where they stand |
| --- | --- | --- | --- |
| Area total, code lines (hard / middle / light) | 2 000 / 2 950 / 7 000 | 3 100 / 4 500 / 8 000 | **disagree by about 1 500 at the middle.** The gap is in blocks (A 290, B 520), linear and mechanical (A 240, B 450) and the math objects (A 1 000 with the trajectory and backends; B 1 500 plus the trajectory at 120). Both are estimates outside the prototyped spine. |
| How a diagram is evaluated | one compiled path; the reference dropped | one compiled `Compiled` class; the reference kept test-only while RULES 1.5 reads as it does | converge on one path; differ on the parity oracle |
| Diagram classes | one class, the step and sampled names as thin subclasses | `DiagramSystem` plus `SampledDiagramSystem` (computer @ plant), `StepSystem` separate | close; A is one notch flatter |
| Sampled loop | a step map over Δ with RK4 substeps; multi-rate kept | the same (7.2 b): each block fires on its multiple of a base tick | converge |
| Parameters | plain dicts; path helpers not kept (workbench breaks) | plain dicts; `lookup`/`with_leaf`/`checked` kept in core (7.3 b) | **disagree** on the helpers |
| `expose_state` and output dependencies | dropped; a law's `y` defaults to `"all"`, a plant's to `()`, with one compile check | the same in the design (§5), not raised as a decision | converge (A frames it as a decision, B does not) |
| Running cost | a block of the loop (`RunningCost` integrator) | on the caller's side, beside the plant, about ten lines; none in core | **disagree** on where it shows; both remove it from core's evaluators |
| Facades | one line per verb on one base class (`**options`) | two-line delegations with the keywords written out | converge on dropping the mixins; B's form keeps `help()` readable |
| Linear systems | one `LinearSystem(A, B, C, D, x̄, ū)`, params-held; **the prototype's `f` ignores `x̄`** | one `StateSpaceSystem` reading `params` plus a discrete twin; the prototype is a matrices-only object | converge on one class; **neither states ruling 11's semantics** |
| `GeneralizedMechanicalSystem` | folded into `MechanicalSystem` as an `N(q)` hook | goes with `Boat2D`/`Plane3D`'s fate | differ; the open TODO row proposes a third shape (a child class) |
| `linearize(eps=)` | refused unless finite differences are asked for (breaks a course notebook) | no decision; the prototype has no `eps` | neither keeps the GRO501 notebook's call working by design |
| `PID @` a wider `y` | a defect | a convention to keep and document in `@`'s docstring | **disagree** on the framing; same behaviour |
| `closed_loop` / `feedback` options | keeps `reference=` (design §5) | keeps `feedback(L)` and `filter=`, drops the `Sum` insertion and the boolean switches | close; B is explicit about `feedback` as GRO501's `T = L/(1+L)` |

## 6. Simulation

### 6.1 Numbers

| Claim | Rerun | Verdict |
| --- | --- | --- |
| Byte-identical on `cartpole_lqg`, `robot_arm_impedance`, `double_integrator_minimum_time`, `drone_ppo` (2 runs), `formula_car_3d` | identical; the comparison section matches `results.txt` byte for byte | confirmed |
| Live games: cart-pole 3.6e-5, racecar 1.4e-15, UR5 2.5e-13, off-road 0.26 | same values | confirmed |
| Off-road: against RK4 at `dt = 1e-4`, today is off by 0.26 and the prototype by 2.6e-13 | No committed script; I reproduced it from the captured runs (same `x0`, u = 0 headless): today 0.2633, prototype 2.60e-13 at dt 1e-4, the same at 5e-5. Today's step is chosen by timing frames on the wall clock (`_calibrate_sim_dt`, cap `DEFAULT_SIM_STEPS_PER_FRAME = 10`). | confirmed |
| Frame cost at the automatic step (off-road 2.8 ms, UR5 13 ms, …) | not rerun | unverified (one shared machine; the report says so) |

### 6.2 Line counts

- **Today, 2 072 / 3 433:** confirmed. Every per-file number in the report's table matches, and so do the groups: the live game mode 845 (344 + 294 + 163 + 26 + 18) and the solver classes 338 (88 + 120 + 69 + 61).
- **Prototype, 416 / 677:** confirmed (`simulator.py` 205, `realtime.py` 211).
- **The spectrum rows are not additive.**
  - The hard-cut rows sum to 478 against "~430"; the middle rows to 740 against "~680".
  - The cause: the 205-line engine row already holds `input_of`, `time_grid_of`, `check_solver_on_loop` and `print_run`, which rows 5.2 and 5.3 count again.
  - The totals agree with the prototype; the rows do not.
  - The hard cut is said to lose `port=`, but the prototype has it (`port_input_of`).

### 6.3 Drops

| Proposal | What the search finds | Verdict |
| --- | --- | --- |
| 1. Solver classes removed | no caller outside tests; the Diffrax solve planned for v0.9 needs a pure `f`, not the class hierarchy | holds |
| 2. Presets: `scipy` + `scipy_stiff` | No code use of any extra preset anywhere; only the API table in `tutorials/core/01` (text). ROADMAP §3 mentions `scipy_stiff`. Keeping it on "a contrast a course can teach" is speculative: no course, tutorial code or teaching file teaches it. | **kept only because it exists**; the maintainer's call. (a) `scipy` only is the clean-room answer. |
| 3. `solver_warnings=` | text in `tutorials/core/01` only | holds |
| 4. `last_*` records | none outside tests; TODO already flags `last_traj` under RULES 2.4 | holds, and it matches TODO |
| 5. `StaticSimulator` folded | no caller; TODO lists it among names to settle | holds |
| 6. Host clock runner to tests | none | holds |
| 7. Drop automatic RK4 on JAX | none; and **ROADMAP §4.1 gate 2 ("never selects a solver from the point count") requires it** | holds, more strongly than argued |
| Middle keeps `port=` | **no caller anywhere** (code cells in tutorials and teaching: none; the `port=` hits are `Demux(…, port=)` and `Step(port=)`) | **kept only because it exists** |
| 10. The live step is the automatic step | the evidence is reproduced (§6.1) | holds; the cost (a slow laptop on NumPy may run late) is stated |
| 11. Live options: drop `sync=`, `max_steps`, the `RealtimeInput`/`RealtimeOutput` ABCs; keep `camera_axes`, `renderer=None`, a duck-typed `output=` | `sync=`/`max_steps` appear only in workbench `log/2026/11-11_pathtracking_E26` and a 2024 log, both outside minilink's realtime API on inspection. `camera_axes`/`joystick_axes` appear in two games and workbench's two prototypes; kept. | holds |
| 12. A released key returns to the nominal input | every hard-set game has a nominal input of 0 | holds; a behaviour change, correctly flagged |

### 6.4 Against the bar

- **No proposal trades a verb or couples modules.** `compute_trajectory`, `game` and `Simulator.solve` keep their signatures.
- **The engine's fixed-step branch stands on core's `ev.rollout`.** Core B's one-class compile must therefore keep a `rollout` (it does, at +60 estimated). The two reviews depend on each other here, and the synthesis has to say so.

## 7. The planning problem and trajectory optimization

### 7.1 Numbers

| Claim | Rerun | Verdict |
| --- | --- | --- |
| PID autotuning: J = 1.3277286321380617 and the gradient identical; tuned gains within 4·10⁻¹⁵ | J identical; gains differ by 4.0e-15 at most | confirmed |
| Swing-up converged: J 9.973474 (prototype) against 9.973487 (today) | the same | confirmed |
| The flagship swing-up never converges: `success False` at 100 iterations, defect 1.6e-3; 179 iterations at `maxiter=500` | Today's planner directly: 100 iterations, `success False`, J 12.198, max defect 1.58e-3; with `maxiter=500`: `success True`, **179 iterations**, J 9.973487, 6.4 s against 4.5 s (+1.9 s here; the report says +2.5 s) | confirmed |
| Open-loop plans scored on the knot spacing: 41.22, while 0.05, 0.01 and 0.002 s give 42.20 | `problem.evaluate(sol, dt=…)` on today's code: None and 0.2 → 41.2213; 0.05 → 42.1973; 0.01 → 42.2003; 0.002 → 42.2003 | confirmed (0.05 is 42.197, not 42.20) |
| LQR, value iteration and the tracked plan score identically, nominal and on today's 100 draws | LQR and VI: identical. **Tracked plan: 38.020677 against 38.020735 nominal, 38.084607 against 38.084660 on today's draws** (1.5e-6 relative, just outside the script's own 1e-6 tolerance) | **refuted for the tracked plan** (close, not identical); confirmed for LQR and VI |
| Trajectory optimization on NumPy: plan cost 38.2962 both | the same | confirmed |
| Racecar MPC: 27.3 m against 28.6 m, 3.38 against 3.54 m/s; "shows the planner's interface is enough" | The same numbers. But the same table shows the prototype's state cost on the 0.1 s ticks at 181.7 against 152.1 (19 % worse), and all 80 of its solves flagged infeasible; the report omits the cost row. The run shows the interface *runs*; it does not show it performs alike. | **partly refuted**: the evidence is weaker than stated |

### 7.2 Line counts

| Set | Report | Recount | Verdict |
| --- | --- | --- | --- |
| Area today | 7 665 / 12 836 | 7 665 / 12 837 | confirmed |
| Problem 846; step views 884; judge 1 649; solution and planner base 785; program and optimizer 1 544 | by file | the same (step views = `step_problems` 334 + `step_model` 296 + `environment` 254; judge = `evaluator` 840 + `evaluation` 274 + `comparison` 511 + `policies` 24; base = `planner` 261 + `results` 237 + `plotting` 287) | confirmed |
| Trajectory optimization 2 031 | — | `trajectory_optimization/` without `mpc/` and `path_integral.py`, plus `initial_guess.py`: **1 957**. Only 1 957 makes the rows sum to the 7 665 total. | **refuted** (a 74-line slip in one row) |
| Prototype 735 / 1 076 | — | **771 / 1 122**: `judge.py` is 286, not 250; the "cost beside the state" revision landed after the count | **refuted** (stale) |
| "Each transcription written twice … about 570 lines" (decision 3, "the largest single saving") | — | Duplication confirmed by structure (`transcribe` and `transcribe_jax`, `objective` and `J`, `add_*_constraints` and the `*_margins` closures). The NumPy-path methods total 369 code lines, the JAX-path 245, over the three transcriptions. Writing one body saves at most the smaller side, about 250 to 370. | **partly refuted**: the saving is overstated |
| Spectrum 1 840 / 2 440 / 5 550 | estimates; the rows add up | — | unverified |

### 7.3 Drops

| Proposal | What the search finds | Verdict |
| --- | --- | --- |
| "Options nobody uses anywhere": `criterion=`, `X0=`, `multiple_shooting`, `use_hessian`, `"trust-constr"`, `StepPlanningProblem(...)` by hand | No code use in examples, course notebooks, teaching or workbench; tutorials 05/07/08 name them only in API tables (text). The report contradicts itself: "only a tutorial builds `StepPlanningProblem` directly" against "nobody builds it by hand". It is built through `problem.discretize(...)` in code cells of `tutorials/core/01`, `05` and `06`. | the usage claim is confirmed |
| 2. Drop `multiple_shooting` | **ROADMAP §4.1 (the GRO860 checklist, maintainer-owned) lists `multiple_shooting` beside `direct_collocation` and `single_shooting`; ROADMAP §3 credits "collocation, shooting, multiple shooting".** The plan of record names it as course surface. | **necessity judgement refuted against the direction**: dropping it is a ROADMAP §4 amendment, the maintainer's |
| 4. Merge `penalize_failure` into `failure_cost` | Code use: two GRO860 course notebooks (`pendulum_cost_to_go_approximation`, DP; `particle_gymnasium_sb3`, RL with SB3, read not run), `teaching/reinforcement_learning/rocket_landing_rl.py`, `tutorials/core/05`, `06` and `showcase_minilink`. The report says "a one-word edit in two DP notebooks". | holds on design; the break list is wrong. It is a GRO860 keyword change, so it needs the notebooks in the same change, between terms (ROADMAP §1 v0.4 and §4.1 gate 7). |
| 1. Fold `compile()` and the `pv.` face into the planner | Tutorial 08 (`pv.` in 3 code cells, `.compile(` in 1); workbench: 5 files (`dynamic_supervisor.ipynb`, `11-19_mpc_path` ×2, `11-11_pathtracking_E26` ×2). The report counts the workbench files but names only the supervisor. The MPC block (the planners' area) reads this face, so the change crosses areas. | holds; a cross-area change |
| 7. Drop the planner rebuild (`solve(params=)`, `planner.params`, `solution.params`) | Code cells: `tutorials/core/07` (2) and `08` (1). `tutorials/core/01`'s hit is `Simulator.solve(params=)`, which simulation keeps. Workbench: `dynamic_supervisor.ipynb`. | holds |
| 9. Drop `"trust-constr"` and `use_hessian`; replace `program_evaluator` | text in tutorials 07/08 only; `program_evaluator` in `tutorials/core/07` code. TODO §6's "Ipopt with the Lagrangian Hessian" is the future of `use_hessian`, so dropping it does not design that out. | holds |
| Minimum version: the methods kept | The proposed shape keeps `slsqp`, `l-bfgs`, `ipopt`, `gd`, `adam`, `auto`, yet the minimum's break list cites "`gd`/`adam`" in tutorials 05–08. `gd`/`adam` code use: `teaching/auto_tuning/mpc_autotuning.py` and `pid_autotuning_origram.py`, workbench `11-11_neural_controller_jax` (2 files), tutorials 03/05/07/08. | unverified: the report is inconsistent on whether the minimum keeps them |
| 10. Keep `as_step_system` and `live_plot` | `as_step_system`: `tutorials/core/07`, and TODO's native-optimizer row. `live_plot`: 3 teaching scripts and 3 tutorials. | holds, with the reason from the direction |
| 11. Raise the SLSQP default to 500 iterations | reproduced (§7.1) | holds |

### 7.4 Against the bar, and inertia

- **Decision 8 (score an open-loop plan on the solution's step capped by the automatic step).** The numbers back it: a 2.3 % low score today.
- **The judge's running cost.** After reading the code, the trajectory-optimization reviewer adopted today's `rollout_with_cost`, the cost integrated beside the state in core's evaluators. It says why (the better quadrature; byte-identical after the change), so this is not inertia.
- **But it collides with both core reviewers,** who remove the running cost from core. If they win, the judge carries the augmentation itself: about ten lines on its side, per core B. Those lines are counted as removed in core and missing in trajectory optimization's 580-line judge. **The synthesis should book them once.**
- **The pure planner face** (`initial`, `solve_z`, `command`, `shift`, `solution`, with `solve()` composed from them) keeps the `solve` verb.
  - `solve_z` is not a textbook word.
  - It adds five public methods to every trajectory-optimization planner, where today's `compile()` hides an eleven-member face behind one call.
  - It is fewer objects and more names on the planner. **Flagged as the maintainer's choice on the verb interface.**

## 8. What this check could not verify

- **Speed claims.** I compared speeds on one run each on a shared machine; none of the four areas' speed numbers is a median of N, and I did not make one.
- **Estimates.** None of the middle or light-trim figures in the four reports can be checked against code that does not exist. I checked only that their rows add up.
- **Not run by the reviewers' scripts, so not checked here either:**
  - the SB3 course notebooks (read, not run);
  - Ipopt (`cyipopt` not installed);
  - gamepad input;
  - a visible window.
- **The core math objects (group G, §5.I–J).** Neither core reviewer prototyped them. My search covers who uses them, not whether the proposed shapes work.

## 9. For the synthesis, in order

1. **Linear models.** Whichever single linear class wins carries ruling 11's own-coordinate model; core A's prototype does not.
2. **Spectrum floors.** Gate 1's compile checks (§4.1) and the course notebook's `linearize(…, eps=0.01)` sit in every point of the spectrum.
3. **`multiple_shooting`.** It is in ROADMAP §4.1; dropping it is a roadmap decision, not a cleanup.
4. **The running cost.** Decide once where it lives (core, the judge, or a loop block), and book its lines once.
5. **Break lists.** Correct them:
   - `autowire` in `teaching/robotic/kinematic_nullspace_five_link.py`;
   - `resample` in three `teaching/driving/` scripts;
   - `expose_state` in `teaching/discrete_time/step_fibonacci.py`;
   - `penalize_failure` in one DP and one SB3 course notebook, a teaching RL script and three tutorials;
   - core B's workbench `at` count, which is `PolylinePath.at`.
6. **Inertia.** Simulation's `port=` and `scipy_stiff` have no caller; they are kept only because they exist.
7. **Recounted lines.** Trajectory optimization: prototype 771 / 1 122, the trajectory-optimization row 1 957, and the one-body saving about 250 to 370 rather than 570.
