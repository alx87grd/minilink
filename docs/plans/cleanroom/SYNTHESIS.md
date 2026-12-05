<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# The clean-room review: synthesis

**What this is:** the overnight clean-room review, gathered into one document. The run asked how each area of minilink would be built from scratch so that the examples and the two course lists (GRO501, GRO860) still work. Each answer was proven with a prototype, then compared with today's code. Six areas were reviewed, the core by two independent reviewers, and two adversarial checks reran and recounted everything.

**Where it sits:** an input to the consolidation and the core cut (TODO §1.12, ROADMAP §5.4). Nothing in the library changed during the run.

**Sources:** on `claude/cleanroom-run`, under `cleanroom/`:
- [PLAN.md](https://github.com/alx87grd/minilink/blob/claude/cleanroom-run/cleanroom/PLAN.md), `requirements/`;
- the area reports in `core-a/`, `core-b/`, `simulation/`, `trajopt/`, `planners/`, `control/` and `graphics/`;
- the two checks, in `check-1/` and `check-2/`.

**Files of this synthesis:**
- `synthesis/library_lines.txt`: today's counts;
- `synthesis/totals.py`: the totals per point, with every correction it applies stated in its docstring;
- `synthesis/JOURNAL.md`.

**How lines are counted:** code lines throughout, with check-1's counter (`check-1/count.py`). A code line is not blank, not a comment and not part of a docstring. The checks showed that every reviewer's counter gives the same totals. "≈" marks an estimate.

I wrote no library mathematics, so the textbook check against `dp.py` does not apply here. Check-2 read the planners prototype's value-iteration backup beside `dp.py`.

---

## 1. In plain words

**How big the library is.**
- minilink is **50,401 code lines** today (84,663 physical lines, 290 files).
- The six areas the run reviewed hold **38,558**.
- The other 11,843 lines were outside the run and are held constant at every point below:
  - the catalog plants: 6,369;
  - the catalog skins: 1,934;
  - `planning/spatial`: 999;
  - `experimental/`: 1,704;
  - `interfaces/`, `estimation/` and the package `__init__` files: 837.

**How big it would be at each point.**

| Point | Six areas | Library | Six areas, share of today |
| --- | ---: | ---: | ---: |
| Today | 38,558 | 50,401 | 100 % |
| Light trim: today's features, duplication and layering removed | ≈ 29,900 – 30,900 | ≈ 41,800 – 42,800 | 78 – 80 % |
| Middle: the reviewers' recommended point | ≈ 12,100 – 13,700 | ≈ 24,000 – 25,500 | 31 – 35 % |
| Middle, also keeping what a ruling or the roadmap names (§2.2) | ≈ 13,500 – 15,500 | ≈ 25,400 – 27,400 | 35 – 40 % |
| Hard cut: only what the hard requirements need | ≈ 8,300 – 9,400 | ≈ 20,100 – 21,200 | 21 – 24 % |

Each range comes from the two core reviewers: reviewer A gives the low end, reviewer B the high end.

**The prototypes hold up.**
- Every prototype reproduced today's numbers on the scripts it ran, and both checks reran every one of them. Results were byte-identical wherever the same scheme ran.
- There are four exceptions, each explained in §6:
  - MPPI's obstacle clearance on eight seeds;
  - trajectory optimization's racecar MPC;
  - a sampled region-of-attraction level, off by 1.2 %;
  - the tracked plan's score, off by 1.5·10⁻⁶ relative.

**Most of the extra code is layering, not features.** The same pattern shows up in every area: a piece that exists because of the order things were built in.
- **A second way to do the same thing.** Examples:
  - an interpreted diagram evaluation beside the compiled one;
  - a NumPy loop and a JAX `vmap` for every transcription;
  - three value-iteration engines;
  - two Plotly paths for signals;
  - two classes for one law (time-varying vs trajectory feedback, `Impedance` vs `JointImpedance`, `GaussianPolicy` vs the RL planner's Gaussian heads).
- **A layer between two others.** Examples:
  - nine evaluator classes over three execution plans;
  - a program-evaluator layer between the program and the solvers;
  - a figure description drawn by two libraries;
  - a diagram topology exporter with one backend;
  - a rollout environment that MPPI reads as a reward and negates back into a cost.
- **An option added for one case.** Examples:
  - `solver_warnings=`, four extra SciPy presets, `criterion=`, `X0=`, `use_hessian`;
  - `interpolation=` and a callable failure cost on value iteration;
  - display options on `NeuralPolicy`;
  - `method="simulation"` and `basin=` on the region of attraction.
- **Records that only feed other records.** Examples:
  - the simulator's `last_*` fields;
  - the planner rebuild trio (`build_kwargs`, `rebuilt_on`, `given_numbers`);
  - the parameter tree's descriptors, which keep a dict's identity because diagrams held on to their subsystems' dicts.

**Today's code has defects that need no cut to fix.** Each moves a number a student or a judge sees. They are listed first among the decisions (§5.1):
- the flagship swing-up never converges at the default 100 SLSQP iterations;
- an open-loop plan is scored on too coarse a step (2.3 % low);
- `linearize(eps=0.01)` is silently ignored under JAX, which affects a GRO501 notebook;
- the live game's physics depend on the machine's speed (0.26 error on the off-road car);
- the automatic RK4 on JAX breaks ROADMAP §4.1 gate 2;
- value iteration's edge of the feasible set: three issues;
- the Riccati sweep along a plan is five times further from the converged gain than it needs to be;
- MPPI's `control_cost` means "off" at 1;
- RRT's `path_cost` is a duration, not the problem's cost;
- the GRO860 `grid_world` exercise passes a keyword the planner refuses (`backend="loop"`).

**Where the reviewers' picks collide with something already decided.** The checks found ten proposals that collide with a recorded ruling, the roadmap, or a course notebook the reviewer did not cite:
1. Plotly stays, by the ruling of 2026-11-24. Graphics proposes dropping it.
2. The roadmap calls the DP engine ladder deliberate, and a GRO860 notebook teaches it.
3. `multiple_shooting` is listed in ROADMAP §4.1.
4. Linear models follow ruling 11. Core A's prototype ignores the operating point it stores.
5. `linearize(eps=)` is passed by a GRO501 notebook.
6. Gate 1's compile checks are dropped by both core hard cuts.
7. `penalize_failure` is passed by two GRO860 notebooks.
8. `lqr_gain_schedule` is imported by GRO860's `cartpole_lqr`.
9. MPPI's `control_cost` would silently flip meaning under the same name.
10. RRT\*'s lesson ("the path shortens") is lost if it rewires on the problem's cost.

None of these blocks the direction. Each has to be put to the maintainer as what it is.

**What the reviewers recommend:**
- the middle point everywhere;
- the core's single compiled evaluator as the first architectural decision, because the simulation, trajectory-optimization and planner prototypes all lean on its small surface.

---

## 2. Lines today and at each point

### 2.1 Per area (code lines)

| Area | Today | Hard cut | Middle | Light trim |
| --- | ---: | ---: | ---: | ---: |
| Core: modelling, wiring, compile, blocks, math objects | 11,219 | ≈ 2,070 (A) – 3,170 (B) | ≈ 2,950 (A) – 4,500 (B) | ≈ 7,000 (A) – 8,000 (B) |
| Simulation | 2,072 | ≈ 430 (416 measured) | ≈ 680 (+59 moved to tests) | ≈ 1,400 |
| Planning problem, judge, trajectory optimization, optimizer | 7,665 | ≈ 1,880 | ≈ 2,480 | ≈ 5,820 |
| Other planners: DP, LQR planner, search, MPPI, MPC, learning | 6,079 | ≈ 1,390 | ≈ 2,380 | ≈ 5,370 |
| Control and analysis | 4,217 | ≈ 1,150 (796 measured) | ≈ 1,900 | ≈ 3,860 |
| Graphics machinery (skins apart) | 7,306 | ≈ 1,350 (709 measured) | ≈ 1,750 | ≈ 6,500 |
| **Six areas** | **38,558** | **≈ 8,270 – 9,370** | **≈ 12,130 – 13,680** | **≈ 29,950 – 30,950** |
| Outside the run (held constant) | 11,843 | 11,843 | 11,843 | 11,843 |
| **Library** | **50,401** | **≈ 20,110 – 21,210** | **≈ 23,970 – 25,520** | **≈ 41,790 – 42,790** |

**Where the area numbers come from.** Corrections are applied only where a check measured them.

- **Core.** Reviewer A's figures and reviewer B's are both shown; they differ by about 1,500 lines at the middle (§4). Both hard cuts are raised by about 70 lines. Check-1 showed that ROADMAP §4.1 gate 1 needs two things at every point:
  - the compile-time shape check and the feedthrough probe;
  - the named error for a forgotten `super().__init__()`.

  Only the prototyped spine is measured: A 882, B 838. The math objects (sets, costs, fields, distributions) were prototyped by neither reviewer.
- **Simulation.** As reported; the totals agree with the prototype. Check-1 found that the per-module rows of the hard cut and the middle are not additive: the engine row already holds the input, grid and warning code.
- **Trajectory optimization.** The minimum and the middle are raised by 36 lines, because the prototype is 771 lines, not 735 (`judge.py` grew after it was counted). The light trim is raised by about 270 lines: check-1 measured the "one body on `xp`" saving at about 250 to 370 lines, not 570. The report's trajectory-optimization row reads 2,031 where the files sum to 1,957; the 7,665 total is right.
- **Other planners.** The planners report gives its spectrum in physical lines; this synthesis converts it to code lines, module by module:

  | Module | Hard | Middle | Light |
  | --- | ---: | ---: | ---: |
  | value iteration | 374 (measured) | 650 | 1,690 |
  | LQR planner | 69 (measured) | 105 | 175 |
  | search | 190 | 470 | 1,120 |
  | MPPI | 214 (measured) | 280 | 360 |
  | MPC | 167 | 270 | 430 |
  | learning | 380 | 600 | 1,590 |

  Learning (RL) was not prototyped, so its three numbers are the reviewer's estimates, converted. The rows other than the measured ones are synthesis estimates.
- **Control.** The hard cut is raised by 72 lines, because the 724 measured lines leave out the prototype's `__init__.py` (check-2).
- **Graphics.** As reported. The catalog skins (1,934 lines) would be rewritten onto the seven shapes at about the same size, so they stay in the "outside" row.

### 2.2 The middle under today's rulings and roadmap

The reviewers' middle drops three things that a recorded ruling or the roadmap names. Keeping them would add, by this synthesis's estimate (no reviewer measured these):

| Kept | Why it is named | Added to the middle |
| --- | --- | ---: |
| Plotly: the figure description and its two renderers (825 today), and the Plotly animation renderer (633 today), trimmed | the maintainer's ruling of 2026-11-24, "Plotly stays" (TODO, "Plotly on a hand-built figure") | ≈ 1,000 – 1,450 |
| The value-iteration loop and JAX engines (about 660 physical lines) | ROADMAP §5.5, "a deliberate ladder"; GRO860 `grid_world_dynamic_programming`, "Three engines share that workflow", exercise 2 | ≈ 400 |
| `multiple_shooting` | ROADMAP §4.1 (the GRO860 checklist), ROADMAP §3 | not estimated (the reviewer gave no size) |

With these kept, the library's middle is about **25,400 to 27,400** lines.

### 2.3 Gaps in coverage

- **`planning/spatial/` (999 lines) belongs to no area of the plan.** It holds the tracks, scenes and clearance and corridor fields that `racecar_toward_mpc` and the racecar MPC examples use. It is held constant above, but it is unreviewed.
- **Held constant and unreviewed as well:** `estimation/` (observers, 206 lines), `interfaces/gymnasium.py` (221), and `experimental/` (1,704).

---

## 3. The proposed shape, area by area

**At every point:**
- the verbs a student writes stay word for word: `compute_trajectory`, `linearize`, `lqr`, `solve`, `plot_*`, `animate`, `game`, `evaluate`, `compare`;
- the operators `>>`, `@`, `+` and `%` stay;
- the plant's page stays (`f`, `h`, ports, `params`).

What changes is underneath.

**Core.** Four short modules for the spine:
- `system.py`: `Port`, `System`, `DynamicSystem`, `StepSystem`, one section of verb delegations;
- `diagram.py`: `DiagramSystem`, the operators as three functions, `closed_loop`, `Error`;
- `compile.py`: one `Compiled` class (`f`, `h`, `output`, `signals`, `params`, layout) for a leaf or a diagram of any depth, plus `jacobian`;
- `step.py`: the one-step map, `%`, the sampled loop integrating its plant by RK4 substeps, and one rollout for NumPy loops and JAX `scan`.

Parameters are plain dicts. One linear class carries ruling 11's model in the plant's own coordinates. The mechanical base is today's, line for line: both reviewers landed on it. The noise generator is today's too, so the seeded course numbers do not move.

**Simulation.**
- `Simulator.solve` reads top to bottom: the input `u(t)`, then one of three branches (no state, adaptive `solve_ivp`, fixed step on core's rollout), then a `Trajectory`.
- There are no solver classes: one table configures SciPy.
- Each choice follows one rule: Euler on a loop declared discontinuous, RK4 when a block holds a signal, adaptive otherwise.
- Warnings are plain Python warnings, and the engine keeps no run state.
- The live session is five named blocks (read the pilot, advance the plant at its automatic step, draw, keep time, record). The pilot is a duck type.

**The planning problem and trajectory optimization.**
- `PlanningProblem` is unchanged at the surface, and `problem.discretize(dt)` returns the step model.
- One judge: `evaluate`, `compare`, and `compile` giving `J(p)` with `J.program(wrt)`.
- Each transcription is written once on `xp`.
- The planner's receding-horizon face is its own methods (`initial`, `solve_z`, `command`, `shift`, `solution`); `solve()` is composed from them.
- The program binds its derivatives once, with no evaluator layer. Optimizer methods: `slsqp`, `l-bfgs`, `ipopt`, `gd`, `adam`, `auto`.

**The other planners.** One file per method. The method's loop is written in the body of `solve`, and the planner hands out one controller block.
- **Value iteration:** the backup `J ← min_u [G_u + γ P_u J]` with the interpolation built once as a sparse matrix. It is 5 to 6 times faster in solve time, measured and confirmed.
- **LQR planner:** an adapter over control's Riccati functions.
- **RRT:** LaValle's loop in `solve`.
- **MPPI:** one `vmap` of a `scan`, and the path-integral update in four lines.
- **MPC:** today's three-block step diagram, kept as it is. The clean design arrived at it independently.
- **Reinforcement learning:** one PPO planner in pure JAX, with `method=` kept.

**Control and analysis.**
- Linearize first, then analyse: every analysis verb reads `verb(sys, x_bar, u_bar, *, of, wrt, <its numbers>)`, and the linearization's knobs live on `linearize` only.
- The Jacobian is the core's.
- One Riccati sweep with the exact Hamiltonian step, shared with the LQR planner.
- One class per law a student learns: `P`, `PI`, `PD`, `PID` separately; `TrajectoryFeedback` covering the time-varying regulator.
- The math modules import no graphics.

**Graphics.** Three pieces that never import each other:
- **Figures:** one function per kind of picture, drawing matplotlib directly from arrays and returning one `Figure` record;
- **Scenes:** seven data shapes, one mechanism for geometry that changes over time (an overlay's `get_dynamic_geometry`), and one `View` per drawing library;
- **Diagrams:** walked straight into Graphviz.

Two of today's layers are kept on measured grounds:
- the layered matplotlib frames make the notebook player 3.0 to 3.5 times faster (check-2's rerun);
- Meshcat's page reuse makes a clip about 30 % smaller.

Meshcat sends one pose per frame instead of one per shape: 98 to 11 commands, and 20.0 to 2.2 kB per frame.

---

## 4. The two core reviewers

**They converge on:**
- one compiled evaluation path;
- a sampled loop that integrates its plant inside each tick, with multi-rate kept;
- parameters as plain dicts;
- dropping `expose_state`, the state being always readable as `x`;
- dropping the facade mixins;
- one class for the linear systems;
- removing the running cost from core's evaluators;
- keeping today's mechanical base, noise generator and port model.

**They differ on these points:**

| Question | Reviewer A | Reviewer B | What the checks add |
| --- | --- | --- | --- |
| Size at the middle | ≈ 2,950 | ≈ 4,500 | Estimates outside the spine. The gap is in blocks (A 290, B 520), linear and mechanical (240 vs 450) and the math objects (1,000 vs 1,500). B keeps every standard block, `Step` included: B calls it "the honest floor", since `Step` is the first block of 11 teaching files. |
| The interpreted reference evaluation | dropped | kept test-only while RULES 1.5 asks for compile-versus-reference parity | A RULES question as much as a code one. |
| Parameter path helpers (`lookup`, `with_leaf`, `checked`) | not kept; workbench breaks | kept in core | Workbench uses them in 4 files, not 2. |
| Where the running cost lives | a block of the loop (an augmented state `ż = g`), visible on `plot_diagram` and in `traj.of` | on the caller's side, about ten lines | The trajectory-optimization reviewer keeps it in core's evaluators, for the better quadrature, byte-identical. Decide once and book the lines once. |
| Facade form | one line per verb with `**options` | two-line delegations with the keywords written out | A's form hides the keywords from `help()` (RULES 2.5); prefer B's. |
| Linear class | `LinearSystem(A, B, C, D, x̄, ū)`; **the prototype's `f` ignores `x̄`** | `StateSpaceSystem` reading `params`, plus a discrete twin | Neither states ruling 11's own-coordinate model. A's prototype reintroduces the 6.27 rad defect that ruling 11 fixed. |
| `GeneralizedMechanicalSystem` | folded into `MechanicalSystem` as an `N(q)` hook | goes with `Boat2D` and `Plane3D` | An open TODO row proposes a third shape, a child class. |
| `linearize(eps=)` | refused unless finite differences are asked for | no decision; the prototype has no `eps` | Refusing breaks the GRO501 notebook `cartpole_dynamic_controller`. |
| `PID @` a plant with a wider `y` | a defect | a convention, to document in `@`'s docstring | Same behaviour: a visible `Demux`, no warning. |
| `closed_loop` and `feedback` | keeps `reference=` | keeps `feedback(L)` and `filter=`; drops the `Sum` insertion and the port switches | Close. B names `feedback` as GRO501's `T = L/(1+L)`. |
| Diagram classes | one class; the step and sampled names as thin subclasses | `DiagramSystem`, `SampledDiagramSystem`, and `StepSystem` separate | Close; A is one notch flatter. |

**One dependency the synthesis must carry:** simulation's fixed-step branch runs on core's `rollout`. The single compiled class therefore keeps a `rollout`; B's hard cut does, at about +60 lines.

---

## 5. The decisions, in the order to take them

**The order:**
1. Today's defects first: each moves a number, none needs a cut, and every later comparison is cleaner once they are fixed.
2. Then the core, because every other area is rewritten on its surface.
3. Then the rules that cut across areas, so that each area's decisions apply one rule.
4. Then each area, in its reviewer's order.

**Format:** each decision gives the context, the options with what each costs, and the reviewer's pick, with the check's word where one applies. Where reviewers disagree, both picks are given.

### 5.1 Today's behaviour (fixes, no cut needed)

1. **The flagship swing-up does not converge.**
   - Context: `examples/cartpole_swingup_trajopt.py`, and `cartpole_lqr` when it falls back to SLSQP, end with `success: False`. SLSQP stops at 100 iterations with a 1.6·10⁻³ defect.
   - Options:
     - (a) raise the planner's default to `maxiter=500`. It converges in 179 iterations, at a cost of about 2 s here.
     - (b) leave it.
   - Pick: (a). ROADMAP §4.1 asks that the canonical problems succeed with the default optimizer. Check-1 reproduced the numbers.

2. **The step an open-loop plan is scored on.**
   - Context: the judge integrates a trajectory-optimization plan on the plan's own knot spacing. That gives 41.22, while 0.05 to 0.002 s give 42.20, so the plan is scored 2.3 % low (`pendulum_compare_planner`).
   - Options:
     - (a) the solution's step, capped by the automatic step;
     - (b) the knot spacing, as today.
   - Pick: (a). Confirmed by check-1.

3. **`linearize(eps=)` is silently ignored under JAX.**
   - Context: the GRO501 notebook `cartpole_dynamic_controller` passes `eps=0.01`. On a JAX install it gets the exact Jacobian; on the Basic tier it gets differences at 0.01. The two `A` matrices differ by 2.7·10⁻⁵ relative.
   - Options:
     - (a) refuse `eps` unless `method="fd"`: core A's pick. It breaks the notebook.
     - (b) a given `eps` means finite differences: check-1's gentler option. The notebook keeps running and gets what it asks for.
     - (c) a warning.
     - (d) today's behaviour, documented.
   - Picks: core A (a); control's prototype keeps `eps` as today. Check-1 refutes (a) as stated and offers (b) or (c).

4. **The live game's physics step.**
   - Context: today times a probe frame and caps at 10 steps per frame. The physics then depend on the machine: the off-road car runs at 3.3 ms steps where its automatic step is 0.45 ms.
   - Options:
     - (a) the automatic step, with a warning when a frame runs late. Error against an RK4 reference: 2.6·10⁻¹³ instead of 0.26. Every game fits its 33 ms frame here, the UR5 taking 13 ms. Cost: a slow laptop on NumPy may run late.
     - (b) today's rule.
   - Pick: (a). Confirmed by check-1.

5. **The automatic RK4 on JAX for grids of 10,000 points or more.**
   - Context: ROADMAP §4.1 gate 2 says the simulator "never selects a solver from the point count", and today's threshold breaks it.
   - Pick: drop it. Check-1: the gate requires it, so this is less a choice than a compliance fix.

6. **Value iteration at the edge of the feasible set.** Three linked fixes, read beside `dp.py`:
   - **(i) A step that leaves the set is charged `INF + γ J(x⁺)`.** Option: charge `INF` as a terminal event, the textbook's stopping problem.
   - **(ii) The cleanup uses an absolute tolerance of 1.0 below the cap**, which is 10 % of the double integrator's cap of 10, and resets those nodes' policy to the nominal input. Option: a relative tolerance, keeping the argmin policy.
   - **(iii) Policy evaluation is not capped**: `J^π` reaches 21.34 over a cap of 20, on 6,131 nodes. Option: cap it like `J*`.
   - Cost: the edge cells of the cost-to-go heatmaps in seven GRO860 notebooks change: 288 of 40,401 nodes on the double integrator, 14 on the approximation notebook. The interior is identical.
   - Pick: all three. Confirmed by check-2.

7. **Where `A(t)` is held in the Riccati sweep along a plan.**
   - Context: today holds each interval's first sample. On GRO860's 41-sample swing-up plan, `K(0)` lands 1.20 from the converged gain.
   - Options:
     - (a) the mean of the interval's two ends: 0.23 from the converged gain, with the same exact step, so the notebook's text stays true;
     - (b) today's rule.
   - Cost of (a): the gains printed in `cartpole_lqr` and `cartpole_swingup_trajopt` change, and the tracking loop's final state moves by 6·10⁻⁴.
   - Pick: (a). Check-2 confirmed it, and found the converged reference does not depend on the interpolant.

8. **MPPI's `control_cost`.**
   - Context: today it is Williams et al.'s α in `λ(1 − α) Σ uᵀΣ⁻¹ε`, so 1.0 turns the term off. Five call sites pass 1.0: the example, the GRO860 `racecar_toward_mpc`, two teaching scripts, and workbench's driver. The course notebook's comment and equations assume the term is off. Read as a weight, it makes the car crawl: 10.1 m instead of 23.1 m.
   - Options:
     - (a) rename it `alpha`, keeping today's numbers;
     - (b) read it as the weight `1 − α` under the same name, with the callers passing 0.0;
     - (c) a weight under a new name.
   - Picks: planners (b). Check-2: (b) flips silently at any unedited call, so whichever reading is chosen, change the name so that old calls fail loudly, which means (a) or (c).

9. **What RRT's `path_cost` measures.**
   - Context: today it is the path's duration, which the record prints as 5.4. The problem's cost would print 50.1.
   - Options:
     - (a) the problem's cost everywhere: one problem, one judge.
     - (b) report `∫ g dt` in the record wherever the problem has a cost, and keep path length as RRT\*'s rewiring criterion.
   - Picks: planners (a). Check-2: the two RRT\* teaching scripts pose problems with no cost, and their lesson is "the path shortens", so (a) undoes the RRT vs RRT\* contrast the middle keeps. Take this together with the search decision (§5.4, other planners, decision 4).

### 5.2 The core's architecture

Every other area's prototype assumes the outcome of these.

1. **One compiled evaluator for every kind of system.**
   - Options:
     - (a) one `Compiled` class and a rollout/scan helper: about 420 to 520 lines;
     - (b) keep the plan/evaluator split, with the nine classes merged into two: about 1,500;
     - (c) today: 2,438.
   - Cost of (a): every consumer of the evaluator is rewritten on the small surface:
     - the planning evaluator, MPPI, trajectory optimization and the SciPy solver, which reach about 25 evaluator methods;
     - teaching scripts that call evaluator methods: `pid_autotuning_animation.py`, `cartpole_rollout_gradients.ipynb`, `pendulum_sys_id.py`;
     - workbench (`neural_controller_jax`, `mpc_path`);
     - tutorials 05, 06 and 08.
   - The compile-time shape check, the feedthrough probe and the `super().__init__()` guard stay at every point (ROADMAP §4.1 gate 1).
   - Picks: (a), both reviewers.

2. **The interpreted reference evaluation.**
   - Options:
     - (a) drop it, and test the compile against hand-written `f`s;
     - (b) keep it, test-only.
   - Picks: A (a); B (b) while RULES 1.5 reads as it does. It is a RULES wording decision.

3. **The sampled loop.** The plant is integrated by substeps inside each tick, instead of being wrapped as a `SampledSystem(kind="plant")`.
   - Options:
     - (a) one clock only;
     - (b) each block fires on its own multiple of a base tick, which keeps multi-rate for two teaching scripts, `tutorials/advanced/01` and a workbench log;
     - (c) today.
   - Also, both picked by A: drop `kind=`, the matrix-exponential hold and `NativeSampledSystem`. None has a caller outside tests, but `NativeSampledSystem`'s signature was ruled on 2026-11-11.
   - Picks: (b), both reviewers.

4. **Parameters as plain dicts.**
   - Options:
     - (a) plain dicts, with the path helpers moved out of core: workbench's 4 files break;
     - (b) plain dicts, with `lookup`, `with_leaf` and `checked` kept in core;
     - (c) today's `ParamTree` and descriptors.
   - Picks: A (a); B (b). Check-1: B's helpers also serve `J.program(["controller.Kp"])`.

5. **Where the running cost is integrated.**
   - Options:
     - (a) a block of the loop. It is textbook, reproduced today's cost bit for bit, and shows on `plot_diagram` and in `traj.of`.
     - (b) on the judge's side, beside the plant, about ten lines.
     - (c) today: in core's evaluators across six functions. The trajectory-optimization reviewer adopted it.
   - Picks: A (a); B (b); trajectory optimization (c). Check-1: decide once, and book the lines once. Today they are counted as removed from core and missing from the judge.

6. **The linear systems as one class.**
   - Options:
     - (a) one class with the operating point stored: A;
     - (b) one `StateSpaceSystem` reading `params`, plus a discrete twin: B;
     - (c) today's five classes and two mixins.
   - Under (a) or (b), whichever class wins must carry ruling 11's model, `ẋ = f(x̄, ū) + A (x − x̄) + B (u − ū)` in the plant's own coordinates, with `deviation_model()`. A's prototype does not, and `lqr(lin) @ lin` would again settle the pendulum at 6.27 rad.
   - Cost: the names `LTISystem` and `LinearizedSystem` go. No course notebook imports them; teaching's `frequency_response.ipynb` and two tutorials name them.
   - Picks: one class, both reviewers.

7. **The facades.** Every verb becomes one section of delegations on `System`, instead of eight mixins, and the sampled runner moves to `simulation/`.
   - Options:
     - (a) two-line delegations with the keywords written out: B;
     - (b) one line with `**options`: A;
     - (c) thinned mixins.
   - Pick: (a). Check-1 flags (b) as an options bag on the verb interface. No public name changes.

8. **The state always readable as `x`, and dropping `expose_state`.** Output dependencies default to "all" for a law and none for a plant's `y`, with one compile check.
   - Cost: the keyword is accepted silently for a release. Callers: `particle_gymnasium_sb3` (GRO860, read not run), `teaching/discrete_time/step_fibonacci.py` (missed by A), and workbench's car trajectory-optimization ladder.
   - DESIGN must state the implicit `x` port.
   - Picks: both converge; A frames it as a decision.

9. **The operators and the loop.**
   - **(i) Merge rule.** Every operator merges what an operator built and nests what the user wired. This changes the ids inside `(C >> G) @ P`; no course notebook reads them. Pick: B, yes.
   - **(ii) `closed_loop` and `feedback`.** Keep sources on the plant's ports, a reference source, `feedback(L)` and `filter=`. Drop the `Sum` insertion and the boolean port switches. Pick: B.
   - **(iii) An error-driven law on a plant with a wider `y`.** Either document "reads the first channels" in `@`'s docstring (B), or refuse and ask for a port rename (A calls today's behaviour a defect).
   - **(iv) `Demux` or slicing in `connect`.** Pick: B, keep `Demux`, which the student sees on the diagram.
   - **(v) `autowire`, `expose`.** The middle keeps them. A hard cut breaks `teaching/robotic/kinematic_nullspace_five_link.py` (`autowire(strict=True)`), which both reviewers missed.

10. **`GeneralizedMechanicalSystem`.**
    - Options:
      - (a) an `N(q)` hook in `MechanicalSystem`: A;
      - (b) it goes with `Boat2D` and `Plane3D`: B;
      - (c) a child class, as the open TODO row on the mechanical hierarchy proposes.
    - Check-1: present it there; usage alone, two catalog plants, does not settle it.

11. **The blocks and the math objects** (sets, costs, fields).
    - Options:
      - (a) B's middle: every standard block kept, the field's four export adapters made one, shaping as functions only, one intersection class;
      - (b) the hard cut, which drops `Step`, `SampledCost` and `StepCost`, `CallableSet`, `OutputField` and `Particles`, breaking tutorials `core/03` and `core/04`, 11 teaching files (`Step`) and workbench.
    - Not prototyped by either reviewer.
    - Pick: (a).

### 5.3 Rules that cut across areas

Take each rule once, then apply it everywhere.

1. **A keyword with one accepted value.**
   - Context: two areas pull opposite ways.
     - The planners reviewer keeps `method="ppo"`: seven callers, with SAC planned.
     - Graphics would drop `renderer=` from the static verbs, leaving matplotlib only. But teaching's `frequency_response` and `sensitivity_functions` pass `renderer=RENDERER`, so they would break even on `"matplotlib"`.
     - `animate(is_3d=)` and `game(is_3d=)` raise the same question.
   - Options:
     - (a) keep a checked keyword where a second value is planned or ruled;
     - (b) drop it whenever only one value is left.
   - Check-2: the run needs one rule.

2. **Where plotting code lives.**
   - Context: control wants math modules that import no graphics; `linearization.py` imports graphics today. Graphics wants verbs that compute, then draw from arrays, never reaching into a system.
   - The two fit only if each `plot_*` sits in a plotting module next to, not inside, the math module it plots.
   - Pick: control and graphics agree on the direction; this rule makes it one.

3. **The MPC animation overlays: one owner, one mechanism.**
   - Context: graphics removes `HorizonPolyline`, `TrajectoryPolyline` and `SceneHistory`, so that an overlay's `get_dynamic_geometry(t)` returns plain lines. The planners prototype's overlays import those three names, so the two prototypes cannot both land as written.
   - Pick: graphics' mechanism, and the overlays move to graphics, as the planners' light trim already suggests.

4. **One Gaussian policy.**
   - Context: `control/stochastic.py` (136 lines, tests only; the "seeded stochastic policy" of v0.3) and the RL planner's `GaussianHead` and `SquashedGaussianHead` implement the same law twice.
   - Pick (control): one implementation, in the form the RL planner reads. The planners report does not mention the duplication.

5. **The rollout environment** (`planning/environment.py`, 254 lines).
   - Context: the planners reviewer would roll MPPI out on the problem directly, with the exit rule and failure cost written in its own scan, and leave the environment to RL or merge it into the step model. The trajectory-optimization reviewer drops `StepPlanningProblem` and lets `discretize` return the step model.
   - Caution: the prototype without the exit rule is the one whose MPPI clearance is lower on eight seeds. The cause is unverified.
   - Decide together: MPPI's rollout, RL's episodes, and whether the environment merges into the step model.

6. **Public names with no caller anywhere.**
   - Context: control keeps `controllability_matrix` and `observability_matrix` as "array twins" but drops `linearize_matrices` on the same evidence. TODO's root-list row already lists the four `*_gain` verbs as having no example use.
   - Check-2: one rule, decided by the maintainer, not a default.

### 5.4 Area by area

#### Simulation

1. **Solver classes** (`SolverBackend` and three subclasses, 338 lines).
   - Options: (a) remove them, so the engine calls core's step function and `solve_ivp` directly; (b) keep them as an extension point.
   - Pick: (a).
2. **SciPy presets.**
   - Options: (a) `scipy` only; (b) `scipy` and `scipy_stiff`; (c) all five.
   - Pick: (b), as "a contrast a course can teach". Check-1: no course, tutorial or teaching file uses `scipy_stiff`, so it is kept only because it exists. (a) is the clean-room answer.
3. **`solver_warnings=`.** Pick: drop it, and give the warnings their own category for Python's filters.
4. **The `last_*` records.** Pick: drop them (RULES 2.4; TODO already flags `last_traj`).
5. **`StaticSimulator`.** Pick: fold it into `Simulator` as the no-state branch.
6. **The host clock runner.** Pick: move it to the tests, its only users.
7. **`u(t)` read at RK4's stages.** Pick: keep it, as the textbook RK4 (about 15 lines).
8. **A constant `u` under the adaptive solver.** Pick: one solve, instead of about 10,000 restarts.
9. **`port=`.** The middle keeps it. Check-1: no caller anywhere, so it is kept only because it exists.
10. **Live options.**
    - Pick: keep `camera_axes`, `renderer=None` and a duck-typed `output=`, the last for the v0.5 hardware-in-the-loop runner.
    - Drop `sync="realtime"`, `max_steps` and the `RealtimeInput` / `RealtimeOutput` base classes.
11. **What a released key returns to.**
    - Options: (a) the port's nominal value; (b) 0, as today.
    - Pick: (a). No hard-set game moves.

#### The planning problem and trajectory optimization

1. **Fold `compile()` and its separate object into the planner's own methods.**
   - Cost: tutorial 08's table changes, and workbench's `pv.` calls (5 files) become renames. The MPC block, which belongs to the planners area, reads this face.
   - Check-1: this adds five public methods to every planner, and `solve_z` is not a textbook word. It is a verb-interface choice.
   - Pick: fold.
2. **Transcriptions.**
   - Options: (a) collocation and single shooting, dropping `multiple_shooting`; (b) all three.
   - Pick: (a). Check-1: ROADMAP §4.1 names `multiple_shooting` as GRO860 surface, so dropping it is a roadmap amendment, not a cleanup.
3. **Write each transcription once on `xp`.** Internal only. Pick: yes. Check-1: the saving is about 250 to 370 lines, not 570.
4. **Merge `penalize_failure` into `failure_cost`.**
   - Cost: the keyword is edited in two GRO860 notebooks (`pendulum_cost_to_go_approximation`, `particle_gymnasium_sb3`), `teaching/reinforcement_learning/rocket_landing_rl.py`, tutorials 05 and 06, and `showcase`.
   - Allowed in v0.4 only with the notebooks in the same change, between terms (ROADMAP §1, §4.1 gate 7).
   - Pick: merge.
5. **Drop `criterion=` and `X0=`.** No user. Pick: drop.
6. **Drop `StepPlanningProblem`; `discretize` returns the step model.** It is built through `discretize` in tutorials 01, 05 and 06. Pick: drop, decided with the rollout environment (§5.3, rule 5).
7. **Drop the planner rebuild** (`solve(params=)`, `planner.params`, `solution.params`).
   - Cost: tutorials 07 and 08, and workbench's supervisor.
   - Pick: drop.
8. **Optimizer methods.**
   - Pick: drop `"trust-constr"` and `use_hessian`, and replace `program_evaluator` with two functions. TODO's Ipopt row carries the future of the Hessian.
   - Check-1: the report is inconsistent on whether the minimum keeps `gd` and `adam`, which `mpc_autotuning.py`, `pid_autotuning_origram.py`, workbench and tutorials use.
9. **Keep `as_step_system` and `live_plot`** (48 lines each). Pick: keep, for the roadmap's "convergence as stability" and the showcase.

#### The other planners

1. **The value-iteration engine ladder.**
   - Options:
     - (a) one NumPy engine; the double loop stays the student's, in the notebook.
     - (b) keep the JAX engine.
     - (c) keep all three.
   - Evidence against (a), from check-2:
     - ROADMAP §5.5 calls the three backends a deliberate ladder;
     - GRO860's `grid_world` teaches "three engines" and makes "Switch the engine" its exercise 2;
     - the JAX engine also serves teaching's `double_integrator_minimum_time.py`;
     - the prototype's stored transition matrix would need about 2.4 GB on the 4-D cart-pole grid, which today's JAX engine runs without it.
   - Either way, the exercise's keyword is wrong today (`backend="loop"` is refused), and KNOWN_ISSUES does not list it.
   - Pick: planners (a). Put it to the maintainer explicitly against ROADMAP §5.5.
2. **The finite-horizon law per stage** (about 130 lines).
   - Its one caller is the `showcase` tutorial, cell 22. GRO860 already calls `solve_steps(N)` "the finite-horizon recursion".
   - Pick: drop.
3. **`approximation.py`** (199 lines, never run).
   - Pick: delete, and build `LinearApproximator` as a field when that row lands.
   - Check-2: TODO's "approximate dynamic programming on `dynamic_programming/approximation.py`" row names this file, so the decision must show it.
4. **Search.**
   - Options:
     - hard cut: RRT only, which breaks the two RRT\* teaching scripts;
     - middle: RRT, RRT\*, the kinodynamic and straight-line extenders, one callback hook, dropping Dubins, the k-d tree, `metric.py`, `edge.py` and the live-plot class;
     - light trim.
   - RRT itself stays at every point: GMC714 week 7 and the GRO860 comparison use it.
   - Pick: the middle. Take it with the `path_cost` decision (§5.1, decision 9).
5. **Reinforcement learning.**
   - Pick: PPO only, with `method=` kept. Tabular learning, SAC, REINFORCE and actor-critic are deleted until their planned rows. REINFORCE stays only if the actor-critic chapter is to run it.
   - Cost: tutorial `advanced_04` advertises `method="sac"`, and `core_08` lists `TabularLearningPlanner`; both need an edit.
   - Check-2: the planner options `features=` and `log_std_init=` are used by three teaching RL scripts and two tutorials, so the middle must keep them.
6. **The MPC block.**
   - Pick: keep today's architecture, with traceability (tuning `wrt="controller.solve.cost.Q"`), `x_ref` / `u_ref`, `PlanFollower` and `inputs=`. Cut its non-traceable helpers.
   - Check-2 found more users: teaching's `mpc_autotuning.py` (a traced, tuned MPC), workbench's supervisor wiring `x_ref`, and teaching's `mppi_pendulum.py` (`plot_sampled_futures`).
7. **The LQR planner's knobs.** Pick: drop `n_samples`, `t`, `method`, `eps` and the `x_bar` / `u_bar` overrides, none of which any call passes. Keep discounting and the stationary gain past the horizon.

#### Control and analysis

1. **Linearize first, then analyse.**
   - `plot_bode(sys, x_bar, u_bar, *, of, wrt, w, margins, title, renderer, show, ax)`, with `t`, `params`, `method` and `eps` living on `linearize` only.
   - Cost: tutorial `advanced_05` writes `plot_bode(linearize(loop, method="jax"), …)`.
   - Pick: yes.
2. **The z-domain.**
   - Pick: keep it, carried once: the channel returns its frequency variable instead of threading `period` through ten functions. Only tutorial `advanced_01` uses it.
   - Check-2: the report's citation of CONSTITUTION §5.3 is a misreading. §4.1 argues for analysing a sampled loop, so the reasoning should drop the citation.
3. **`minimal=`.** Pick: drop the keyword, and keep the one-time warning naming the hidden mode.
4. **One `TrajectoryFeedback`.** The name `TimeVaryingFeedback` goes, and `after=` is kept on `lqr_finite_horizon`. Pick: yes.
5. **`JointImpedance` into `Impedance`.**
   - The names are frozen for GMC714's term.
   - Pick: merge after the term.
   - Check-2: it is also a question of "two things a student learns as two" (PLAN §2), since GMC714 week 4 lists them side by side.
6. **`IntegralImpedance`.** The middle drops it, which breaks two teaching auto-tuning scripts. Its signature was set by ruling 9, so the decision should cite that ruling.
7. **`NeuralPolicy`'s unused display options** (about 50 lines). Pick: drop.
8. **The region of attraction's `method="simulation"`, `basin=` and several regions.** No user. Pick: drop.
9. **Sensitivity functions.** Pick: keep the four names on one loop computation, about 50 lines instead of 139. The teaching notebook and ROADMAP §4.2 rely on them.
10. **Path-tracking laws.** Pick: keep them outside the hard cut, for teaching's `driving/`, workbench, ruling 10 and the v0.5 "laws on a `Track`".
11. **The PID family.** Pick: four classes, each its own equations, plus derivative on the measurement, labels and `solver_info`.
12. **`place`.** Pick: keep Ackermann's formula for one input, since it is the textbook's and the numbers are identical. Check-2: GRO501 teaches `scipy.signal.place_poles`, not Ackermann.
13. **Public names with no user.** Pick: drop `linearize_matrices`, `modal_analysis` and the `poles` verb. See §5.3, rule 6, for the twins.
14. **`lqr_gain_schedule`.**
    - The hard cut drops it as a public name.
    - Check-2: GRO860's `cartpole_lqr` imports it in its first code cell, so the whole notebook would fail at import. It must stay importable at every point.

#### Graphics

1. **The figure description (`FigureSpec`) and Plotly on static plots.**
   - Options:
     - (a) drop both;
     - (b) drop the description, and keep `plot_trajectory(renderer="plotly")` for hover in Colab;
     - (c) keep both.
   - Cost of (a) and (b): this reopens the maintainer's ruling of 2026-11-24, "Plotly stays". The measured use is two tutorials (`core_09`, `basics_01`) and two teaching notebooks, the latter only if switched.
   - Pick: (a). Check-2: present it as reopening the ruling.
2. **The Plotly animation renderer** (633 lines). Its only user is `core_09`; workbench has only commented-out calls. Pick: drop. The same ruling applies.
3. **Plotly for the games' live signal plot.**
   - Pick: keep it, as the live plot's second library.
   - Its stated reason, that it avoids a third windowing loop, is unmeasured.
4. **Meshcat sends one pose per frame.** 98 to 11 commands per frame; internal only. Pick: yes.
5. **The layered matplotlib frames** (237 lines). They make the player 3.0 to 3.5 times faster. Pick: keep, at every point.
6. **The 3-D matplotlib scene animation.** No user anywhere. Pick: drop. Whether `is_3d=` stays is §5.3, rule 1.
7. **One mechanism for geometry that changes over time.** See §5.3, rule 3. Pick: yes.
8. **Seven shapes instead of twelve primitives.**
   - Decide it together with the glyph/solid renaming planned for the v0.9 freeze.
   - Keep `Arrow`, `point_pose` and, by check-2's finding, `ground_line`. The GRO501 notebook `ode_simulation` imports all three, and the prototype's helpers have no `ground_line`.
9. **The diagram's look.** Pick: the middle. Keep the HTML port tables, and drop the wire rerouting into nested diagrams and the one-backend exporter interface.
10. **`camera=` on `animate`.** Pick: keep it (two lines).
11. **`sys.render`.** Pick: drop it; a one-frame `animate` covers it.

---

## 6. What the checks refuted, what is unverified, and what is partial

### 6.1 Refuted or corrected

**The numbers:**
- **MPPI's clearance "inside today's seed spread"** (planners). On eight seeds a side, the prototype's least clearance falls below today's lowest (0.083 m) on two seeds, at 0.054 and 0.028. Its mean is 0.146 m against 0.178. All 16 laps stay clean, and the arc lengths agree to 0.3 %.
- **"The tracked plan scores identically"** (trajectory optimization). It scores 38.020677 against 38.020735, which is 1.5·10⁻⁶ relative, just outside the script's own 10⁻⁶. LQR and value iteration are identical.
- **"The racecar MPC shows the planner's interface is enough"** (trajectory optimization). The same table shows the prototype's state cost 19 % worse (181.7 against 152.1), and all 80 of its solves flagged infeasible. The run shows the interface runs, not that it performs alike.
- **Summaries overstated:**
  - graphics' "every item to 1e-9": the 3-D surface was checked by eye, and today draws extra items on two plots;
  - planners' "MPPI uses the environment only to step `x + f dt`": it also takes the exit rule and failure cost from it;
  - control's stated bounds: 1e-13 and 2e-15 are actually 3.4e-13 and 4.3e-14, still far inside tolerance.

**Line counts:**
- the trajectory-optimization prototype is 771 lines, not 735;
- its trajectory-optimization row is 1,957, not 2,031;
- the one-body saving is about 250 to 370 lines, not 570;
- the planners' MPC prototype is 162 lines, not 158;
- the graphics prototype is 709, not 705, and `signals/` is 629, not 611;
- control's 724 leaves out a 72-line `__init__`;
- simulation's per-module rows are not additive.

**Necessity judgements against the direction:**
- core A's linear class, against ruling 11;
- core A's refusal of `eps`, which breaks a GRO501 notebook;
- the compile probes in the core hard cuts, against gate 1;
- `multiple_shooting`, against ROADMAP §4.1;
- the single value-iteration engine, against ROADMAP §5.5 and the `grid_world` notebook;
- MPPI's weight reading, a silent flip;
- RRT's cost, which undoes the RRT\* lesson;
- graphics' Plotly decisions, against the 2026-11-24 ruling;
- `lqr_gain_schedule`'s removal, which breaks `cartpole_lqr` at import.

**Kept only because it exists:**
- simulation's `port=` and `scipy_stiff`;
- control's `controllability_matrix` and `observability_matrix`.

### 6.2 Breaks missing from the reviewers' lists

- **Core:**
  - `autowire(strict=True)` in `teaching/robotic/kinematic_nullspace_five_link.py`;
  - `Trajectory.resample` in `teaching/driving/{pure_pursuit,stanley,los}_racecar.py` and workbench's friction MPC;
  - `expose_state` in `teaching/discrete_time/step_fibonacci.py`;
  - the evaluator-method callers among the teaching scripts (§5.2, decision 1);
  - core B's "workbench `at`: 5 files", which are `PolylinePath.at`, not `Trajectory.at`.
- **Trajectory optimization:** `penalize_failure` in one DP and one SB3 GRO860 notebook, a teaching RL script and three tutorials.
- **Other planners:**
  - the traced MPC in teaching's `mpc_autotuning.py`;
  - the JAX engine in teaching's `double_integrator_minimum_time.py`;
  - `plot_tree` and `animate_search` in two teaching RRT scripts;
  - `plot_sampled_futures` in `mppi_pendulum.py`;
  - `features=` and `log_std_init=` in three teaching RL scripts;
  - `x_ref` in workbench's supervisor.
- **Control:** `lqr_gain_schedule` in `cartpole_lqr`; `Impedance`'s other users (tutorials `core_02` and `showcase`, two teaching scripts, workbench).
- **Graphics:** `ground_line` in `ode_simulation`; `renderer=RENDERER` in two teaching notebooks.

### 6.3 Not verified

- **Every middle and light-trim figure is an estimate, as are most hard-cut totals.** The measured parts are the prototypes:
  - core spines: A 882, B 838;
  - simulation: 416;
  - trajectory optimization: 771;
  - other planners: 986;
  - control: 796;
  - graphics: 709.

  The checks verified only that the rows add up.
- **Speed.** No area's speed claim is a median of N on a quiet machine. Two exceptions were alternated runs:
  - value iteration, two cold runs a side;
  - the graphics player, median of 3.

  The core B prototype is about twice as slow on the racecar loop, because it records outside the compiled run. The first control prototype was 2 to 7 times slower until it read the core's Jacobian. Both are explained, but neither is remeasured on a fixed design.
- **Not run on any prototype:**
  - the Stable-Baselines3 notebooks (read, not run);
  - Ipopt (`cyipopt` not installed);
  - any gamepad, visible window, notebook kernel or Colab show path;
  - `game_offroad`, `game_ur5_setpoint`, `robot_arm_impedance` and `racecar_kinematic_mppi` through the graphics prototype;
  - the RL scripts and `racecar_toward_mpc` through the planners prototype;
  - `cartpole_lqg` and the drone scripts through the trajectory-optimization prototype;
  - the tutorials.
- **The 4-D value-iteration memory cost** (about 2.4 GB) is arithmetic only.
- **Why the prototype's MPPI clearance is lower** is unknown. The missing exit rule is a guess.
- **Graphics' "2,559 lines of drawing code outside `graphical/`"** has no stated counting method.

### 6.4 Partial

**No area stopped partial;** every reviewer and both checks returned complete reports. These pieces were designed but not prototyped, so their numbers are estimates:
- **Learning:** the whole RL area, about 600 physical lines estimated.
- **Core:** the math objects (sets, costs, fields, distributions, about 2,138 lines today), prototyped by neither reviewer, and step diagrams in the compile.
- **Control:** the robot laws, `NeuralPolicy`, the z-domain, the sensitivity functions and `OutputReference`.
- **Graphics:** the live signal plot (matplotlib and Plotly), Meshcat's follow camera and orbit, and its page reuse.

**Reviewed by no area:** `planning/spatial/` (999 lines), `estimation/`, `interfaces/` and `experimental/`.

**A process note.** Core reviewer B wrote its report file with a shell heredoc after the harness refused report files; check-1 records it. The other agents returned their reports for the orchestrator to save.

---

## 7. What has to land together

Several decisions only work as a set. These are the dependencies the morning's decisions have to respect.

- **The single compiled evaluator** comes with all of its consumers:
  - simulation's fixed-step branch, which needs core's `rollout`;
  - the judge (`evaluate`, `compare`, `J(p)`);
  - MPPI's rollout;
  - trajectory optimization's transcriptions;
  - the SciPy solver;
  - the teaching, tutorial and workbench files that call evaluator methods.
- **The running cost** is one decision across core, the judge and trajectory optimization.
- **The rollout environment** is one decision across MPPI, RL and the step model (`discretize`).
- **The MPC overlays** are one decision across graphics and the MPC block.
- **The Riccati sweep** is shared by control's design verbs and the LQR planner. `lqr_gain_schedule` stays importable throughout.
- **The GRO860 notebooks' keyword edits** land in the same change as the cut and between terms: `penalize_failure`, MPPI's renamed `control_cost`, and `grid_world`'s engine keyword. The GMC714 names stay frozen through its term.

