<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Round 3, stage A1: the four areas no round reviewed

**What this is:** the clean-room method of rounds 1 and 2, applied to the four areas no round had reviewed:
- the workspace scene (`minilink/planning/spatial/`: tracks, scenes, clearance and corridor fields);
- state estimation (`minilink/estimation/`);
- the Gymnasium bridge (`minilink/interfaces/`);
- the C export (`minilink/experimental/c_export/`).

For each area: the requirements and wider use, a design from scratch, a prototype where it pays, the current code and its history, a spectrum of cuts, and a verdict.

**Where it sits:** stage A of the third round (docs/plans/cleanroom-round3.md), before the re-verification and the integration. Nothing in the library changed.

**How numbers are marked:**
- *measured*: I ran it, and the script is named;
- *recounted*: counted again with a stated counter;
- *estimate*: my judgement.

Lines are code lines from round 1's counter (`cleanroom/check-1/count.py`). A prototype is counted after `ruff format --line-length 88`, the library's width. As written, the prototypes use longer lines, which would flatter them.

**Textbook check:** I read the prototypes' equation lines beside `planning/dynamic_programming/dp.py`. Each equation is a named line with its formula as a comment, as in dp.py. The observer's equations are today's, line for line. Two places read worse than today and are not proposed as written:
- the prototype unpacks several matrices on one line;
- today's `design.py` reads one matrix per line.

---

## In plain words

| Area | Today | Hard cut | Middle (recommended) | Light trim |
| --- | ---: | ---: | ---: | ---: |
| Workspace scene | 999 *measured* | ≈ 245 | ≈ 325 | ≈ 840 |
| Estimation | 206 *measured* | ≈ 110 | 135 *measured* | ≈ 190 |
| Gymnasium bridge | 221 *measured* | ≈ 90 | ≈ 100 | 151 *measured* |
| C export (repo-only) | 433 *measured* | 0 | 0 (moved to the workbench) | 433 |
| **Four areas** | **1,859** | **≈ 445** | **≈ 560** | **≈ 1,615** |
| In the wheel (C export excluded) | 1,426 | ≈ 445 | ≈ 560 | ≈ 1,180 |

- **These areas were held constant in rounds 1 and 2, at old figures.** Round 1 counted `experimental/` at 1,704 lines. Today it is 433 (*recounted*): the demo sort of 2026-12-03 moved the rest to the workbench and the teaching repository.
- **Most of what these areas do is needed by the hard set:**
  - the GRO501 course notebook `racecar_lqr_to_mpc` (C5.5) and both racecar examples build on the workspace scene;
  - `examples/cartpole_lqg.py` and GRO501 C5.1 build on estimation;
  - three GRO860 notebooks build on the Gymnasium bridge.

  Only the C export has no user.
- **The prototypes reproduce today's numbers to the byte** on every case I ran (§2 to §4). Nothing moved.
- **Where the extra code is:**
  - four copies of one field class (the clearance, the corridor margin, the path distance and the terrain density);
  - a base class for collision bodies that only the tests subclass;
  - plots that recompute the corridor edges the overlay computes, and outline each shape class the animation also outlines;
  - two separate implementations of an RL episode's rules: `Sys2Gym`, and the RL planner's `RolloutEnvironment`.
- **What stays almost as it is:**
  - estimation is already near its from-scratch shape;
  - the main finding there is to keep `kalman` in the estimation band, against round 1's control prototype, which moved it into `control/`.
- **The direction holds.** The GRO860 notes plan a discrete Kalman filter (prediction and correction, in their own notation `Σ_w`, `Σ_v`). It fits a step system with no change to the core: I built it, it matches the notes' recursion, and it closes a sampled loop in minilink.

---

## 1. Sources and method

**Branches read:**
- minilink: this worktree (dev-alex merged into `claude/cleanroom-run`).
- teaching: read through git at `origin/dev-alex` (`e5dbe80`, 2026-12-03), the newest. Its checked-out branch and local `dev-alex` are older.
- workbench: `dev-alex` (`f6d494a`).
- jaxnet: `dev`.
- pyro: `dev-alex`.

No branch was switched.

**Usage counts:** `usage.py` writes `usage.txt`.
- Tiers: hard, tutorial, tests, library, teaching, workbench, the workbench log (counted only), jaxnet.
- The hard tier is the examples, the games, and the 19 distinct notebooks the two course lists link to today (the plan says 20).
- A name counts once per file. Short words (`disc`, `observer`, `substeps`, `is_3d`) match unrelated text, and their counts are noisy. I checked each call site below by reading it.

**Rulings and history read:**
- `docs/plans/geometry-module.md` (the planned workspace-geometry move, A3, v0.5);
- `docs/plans/estimation-and-state-feedback.md` (decided 2026-10-13);
- TODO's Gymnasium row and its Stable-Baselines3 row;
- ROADMAP's research lane and its C export row;
- DESIGN's spatial section and its two dependency exceptions;
- the commits named in each section.

**Class notes and the maintainer's site:**
- GRO860's `lqg.tex` (the discrete Kalman filter, to be written) and `exer/outils.tex` (it links the Gymnasium notebooks and `interfaces/gymnasium.py`);
- the GRO501 guide (a Kalman filter in the problématique; controllers written by hand on an Arduino);
- the GRO501 notes (observers, Kalman);
- the site's `material.html` and its GRO860 page (the Gymnasium notebooks are linked to students).

---

## 2. The workspace scene (`planning/spatial/`, 999 lines)

### 2.1 What needs it

**The hard set:**
- `examples/racecar_kinematic_mppi.py`: a track, a scene, `mount(point_probe(), on=model)`, `corridor_field` and `clearance_field` as costs, and the MPC overlays;
- `examples/racecar_dynamic_mpc.py`: the corridor cost, and the scene drawn only;
- GRO501 C5.5 `racecar_lqr_to_mpc`:
  - those calls plus `distance_field`;
  - `scene.plot(show_density=False, bounds=, ax=, title=)` and `track.plot(ax=)`;
  - `plot_cost_field(costs, bounds, state_dim, grid_shape, u, log_scale, title)`;
  - the overlays in matplotlib and Meshcat.

**The wider use:**
- **Tutorials:** `showcase_minilink` uses `car_outline` and `distance_field`; tutorial 09 uses the plots.
- **Teaching:**
  - the racecar MPC and MPPI scripts;
  - the path-tracking scripts;
  - the RRT scripts, which use `disc`, `show_clearance_contour`, and a terrain `GaussianField` in `holonomic_robot_rrt_vs_rrt_star`.
- **Workbench:**
  - `dynamic_supervisor` builds its safe sets from `corridor_field(...).as_set()` and `clearance_field(...).as_set()`, and draws `TrackCorridorOverlay` and `scene.as_visualizer()`;
  - `friction/racecar_mu_mpc` uses `car_outline`.
- **Docs:** `docs/make_assets.py`.
- **jaxnet:** none.

**Used by the tests alone** (`usage.txt`):
- subclassing `CollisionBody`;
- the scene plot's `body=` and `states=` overlay;
- the four field class names.

The 3-D cost surface (`plot_cost_field(is_3d=True)`) appears only in the frozen workbench log.

**The direction:**
- the workspace-geometry move (A3, v0.5) puts the track, the scene, the probes, `mount` and the fields in `core/geometry/`, and the plots and the overlay in `graphical/`;
- the path-tracking laws are to take a `Track`;
- a planned CBF safety filter reads a clearance `Field`.

The constitution lists "a clearance `d(x)`" among its `Field`s.

### 2.2 The design from scratch

Two domains, as the textbook draws them.

- **On the workspace `p`:**
  - the track's distance `d(p)` and margin `w − d(p)`;
  - the scene's clearance `min_k sdf_k(p)` and density `Σ_j ρ_j(p)`.
- **On the state `x`:** a body's probes `pᵢ(x) = T_frame(x) cᵢ` with radii `rᵢ`, placed by the plant's own `tf`.

A field of the state reads one workspace query at each probe and keeps the probe that decides:

```
clearance  c(x) = minᵢ (clearance(pᵢ) − rᵢ)
corridor   m(x) = minᵢ (w − d(pᵢ) − rᵢ)
distance   e(x) = minᵢ (d(pᵢ) − rᵢ)
terrain    ρ(x) = maxᵢ density(pᵢ)
```

How the pieces are shaped:
- **The verbs stay word for word:** `scene.clearance_field(body)`, `track.corridor_field(body)`, `track.distance_field(body)`, `scene.cost_field(body)`. Each writes its equation in one line where it is called.
- **One class, `ProbeField(Field)`,** carries the probes and the parameter tree for all four.
- **The tree keeps today's shape,** `{"scene" | "track": …, "system": …}`. So DESIGN's path `problem.params["X"]["FieldSet"]["field"]["scene"]["obstacles"]["Sphere"]["center"]` is unchanged, and so is the shared-plant rule of 497ebc10c.
- **`mount` returns a plain `Body`:** the system and its `(frame, spheres)` pairs. It refuses a non-sphere part when it is built, rather than at the first query.
- **There is no abstract collision-body class.**
- **The plots and the corridor overlay belong to graphics.** The corridor edges `c(s) ± w n(s)` are computed once, and each shape's outline once, shared with the animation.

### 2.3 The prototype and its test (measured)

The prototype is `prototype/spatial.py`, 154 code lines. It holds the track, the scene with its densities, `disc`, `point_probe`, `car_outline`, multi-frame `mount`, `Body` and `ProbeField`.

`test_spatial.py` compares it with today; the output is in `test_spatial.out`.

| Case | Result |
| --- | --- |
| Four fields × four bodies (point, disc, car outline, two frames of the two-link arm), 200 seeded states, NumPy | 16 of 16 byte-identical |
| The same, jitted and vmapped, with `jax.grad` in `x`, 50 states | 12 of 12, values and gradients byte-identical |
| The problem's tree (`X = box & clearance.as_set()`, `cost = q + corridor.as_cost()`) | the same keys; DESIGN's path reads `[0.0, 2.0]` on both; `"system"` is the plant's own dict |
| The shared plant (497ebc10c): the outline on `axle_front`, an edit of the front length `a`, and the gradient through the field's tree | both 0.04667 → 0.05354; dc/da = −0.11409 on both |
| `racecar_kinematic_mppi`'s problem with `distance_field` added: one MPPI solve | plan byte-identical (2.6 s today, 2.8 s prototype; one cold run each, not a speed claim) |
| The same cost: one SLSQP solve on JAX | plan byte-identical |

### 2.4 Today's code, piece by piece

| Piece | Lines | History | What needs it | Verdict |
| --- | ---: | --- | --- | --- |
| `state_fields.py`: four field classes | 106 | 1b8a7b391 (2026-06-23, "spatial scene tools"); moved under core `Field` (aecb1a91a, 2026-10-28); `"system"` in the tree (497ebc10c, 2026-11-29, a gradient at the plant's numbers never reached the clearance) | the verbs; the classes are never named by a caller | **accretion in form, real in content:** four bodies differ by one term and one `min`/`max`. One class with the term written at the verb keeps the 2026-11-29 reason (tested). |
| `collision.py`: `CollisionBody` ABC, `BoundCollisionBody`, `iter_probes`, `collision_spheres` | 108 | RobotBody, then CollisionBody (2196c3dd2, 2026-06-29); `bind`, then `mount` (6c9081383, R134) | `mount` and the three probe makers: hard. The ABC's self-placing body: tests only | **mixed:** keep `mount`, `point_probe`, `disc`, `car_outline` and multi-frame mounting. Drop the ABC and its two-method protocol. |
| `track.py`, `scene.py` | 175 | 1b8a7b391; values hold their numbers (90fff372f, 09bf4b711) | hard | **real.** The from-scratch shape is today's, minus the field classes. |
| `workspace_fields.py`: `WorkspaceField`, `GaussianField` | 35 | 1b8a7b391; `324dfbc88` | teaching's RRT* comparison (terrain cost); tests; DESIGN names soft terrain | **middle keeps it** (≈ 20); hard cut drops it. TODO D3's export row stays the maintainer's. |
| `plotting.py` | 456 | 06d5314ab (2026-07-01, cost raster "for MPC tuning"); the plotting run of 2026-11-18 (f326328c0, a261eb1c7) | scene, track and the 2-D cost raster: hard (GRO501 C5.5). Clearance contour: teaching RRT. Body overlay: tests. 3-D surface: workbench log | **mixed.** Duplication measured: the track figure recomputes the overlay's edges (`check_track_edges.py`: identical arrays). Each shape class is outlined here and again in `drawables.scene_as_visualizer`. |
| `overlays.py`: `TrackCorridorOverlay` | 59 | 7df0d26da (2026-06-29) | `mpc_animation_overlays`: both racecar examples, GRO501 C5.5; workbench `dynamic_supervisor` | **real.** It moves to graphics. TODO D2's "dead module" premise is refuted: the module has hard callers. |
| `grid.py`: `sample_grid`, `pad_bounds` | 24 | 166d29753 | plotting internals | belongs with the plots |
| `__init__.py` | 36 | dae2eba96 (path names out, 2026-11-07, "one home per name") | facade | it shrinks with the class names |

### 2.5 The spectrum

- **Hard cut, ≈ 245 (estimate):**
  - What stays: track, scene (obstacles), `mount(point_probe())` on one frame, one probe field behind three verbs; the scene, track and 2-D cost-raster plots; the overlay in graphics.
  - What is lost: `car_outline` (breaks `showcase_minilink`, workbench `friction`, `make_assets`), `disc` (teaching RRT), terrain densities, the clearance contour, multi-frame mounting.
  - Math ≈ 125: the measured 154, less the densities, the outline and multi-frame. Plots ≈ 120.
- **Middle, ≈ 325 (estimate), recommended:**
  - What stays: the prototype as measured (154), `GaussianField` (≈ 20), and plots ≈ 150, with the clearance contour, the density heatmap, and box and inflated outlines.
  - What is lost:
    - the scene plot's `body=`/`states=` overlay (tests only);
    - the 3-D cost surface (workbench log only);
    - `CollisionBody` subclassing (tests only);
    - the four class names (no caller).
- **Light trim, ≈ 840 (estimate):** today's features, with the four field classes made one (about −70), the ABC folded (about −25), the edges computed once (about −15), and the shape outlines shared with graphics (about −40).

**Scores at the middle:**
- **Simplicity:** one field class instead of four, no ABC.
- **Readability:** each field's equation sits at its verb. The `ProbeField` body reads "one term per probe, then the deciding probe". The one less-textbook element is the per-verb lambda. Writing it as a named method on the scene and the track would cost about 10 lines.
- **Modularity:** once the overlay and the scene's drawing live in graphics, DESIGN's two dependency exceptions disappear: MPC importing `planning.spatial.overlays`, and graphics importing `planning.spatial.Scene`.
- **Verb interface:** unchanged.

### 2.6 Verdict

**Amended direction: the middle, landed as the A3 move itself.** Move the math to `core/geometry/` and the plots and overlay to `graphical/` in the same change that makes the four field classes one and drops the ABC. Doing it in two passes would touch every call site twice. Every public call in the hard set and the wider use keeps its spelling. The names that leave (`CollisionBody`, `ClearanceField`, `CostDensityField`, `PathDistanceField`, `CorridorMarginField`) are importable today, so removing them is the maintainer's call.

---

## 3. Estimation (`estimation/`, 206 lines)

### 3.1 What needs it

**The hard set:**
- `examples/cartpole_lqg.py`: `kalman`, `lqg`, `closed_loop(observer=)`, and the 200-trial Monte Carlo;
- GRO501 C5.1 `numpy_linear_systems`: `kalman_gain`, `kalman`, and printing the observer.

**The wider use:**
- teaching's `pole_placement_lqr_observers` (`luenberger`, `kalman`, `lqg`), `cartpole_lqg.py`, `pendulum_lqg_monte_carlo.py`;
- tutorials `basics/02` and `core/01`;
- workbench's `dynamic_supervisor` and `friction` (their own estimation code, which matches `observer` as a word only).

**The class notes:**
- the GRO501 guide asks for a Kalman filter and its validation in simulation;
- the GRO860 notes' LQG chapter plans the **discrete** filter, with prediction, correction, `Σ_w`, `Σ_v`, and "avoid Q and R" (they are the LQR weights).

pyro had `StateObserver` with `kalman` as a classmethod. The 2026-10-13 estimation plan keeps the name and moves the design to a verb.

### 3.2 From scratch, and why it lands on today's shape

The textbook objects are four:
- the observer block `dx̂ = dx̄ + A (x̂ − x̄) + B (u − ū) + L (y − ŷ)`;
- the two gains on arrays, duals of `place_gain` and `lqr_gain`;
- the two designs on a model or a plant.

That is today's layout. Piece by piece:
- **The operating point and the drift `dx̄`:** a real reason. Ruling 11 and bafb61503: without the drift the observer did not copy its own model off an equilibrium. Reproduced: `[0, −4.905]` on both.
- **The step-model refusal:** a real reason. Ruling Q4 of 2026-11-11 (6b529e736).
- **The `measured=True` refusal:** a real reason. e435459a3: a plant without `y` used to get an observer for a sensor it does not have.
- **`method=` and `eps=` passed through:** a real reason. Round 1's collision #5 is GRO501's `linearize(eps=)`.
- **The smallest-time-constant hint:** a real reason. The automatic-step rule, R180.

### 3.3 The prototype and its test (measured)

The prototype is `prototype/estimation.py`: 135 lines, plus 31 for the discrete filter's slot. The test is `test_estimation.py`.

| Case | Result |
| --- | --- |
| `cartpole_lqg`: L, poles, hat labels, print, the noisy closed loop over 8 s | all byte-identical |
| `cartpole_lqg`: the LQG Monte Carlo, 200 trials, JAX, `lqg` building each observer | mean cost 8.852016318887085 on both |
| GRO501 C5.1: `kalman_gain`, the printed `kalman` observer, `luenberger` on `SingleMass` | byte-identical |
| Drift off an equilibrium (bafb61503) | `dx̂ = [0, −4.905]` = the model's `f` on both |
| Duality `kalman_gain(A, C) = lqr_gain(Aᵀ, Cᵀ)ᵀ` | 0.0 |
| The discrete filter, the GRO860 notes' equations: gain against the notes' recursion iterated | 8.3e-17 |
| The block against prediction and correction by hand, 200 noisy steps | 0.0 |
| Its step under `jax.jit` | 0.0 |
| `StepDiagramSystem{filter, gain} % dt @ LTISystem` against the same loop by hand | 1.4e-13 |

The 71 lines saved (206 → 135) are nearly all the facade, the `__main__` demo and merged refusal messages. They are not design.

### 3.4 The spectrum

- **Hard cut, ≈ 110 (estimate):** the observer, `kalman` and `kalman_gain`. Lost: `luenberger` (breaks teaching's `pole_placement_lqr_observers` and the Luenberger/Kalman contrast the GRO501 notes teach) and `luenberger_gain`.
- **Middle, 135 (measured), recommended:** today's surface, with the refusal messages compacted. `luenberger_gain` follows round 2's decision on the arrays tier.
- **Light trim, ≈ 190 (estimate):** today's code with its messages.

### 3.5 Verdict

**Confirmed, keep the band:**
- **Keep `kalman` and `luenberger` in `estimation/`.** Round 1's control prototype put `kalman` in `control/design.py`, without `method`/`eps`. That reverses the decided layout, in which estimation mirrors control as its dual (the 2026-10-13 plan), and it drops GRO501's `eps` path. The integrated prototype should import `kalman` from estimation, as the control prototype already does for `StateObserver` and `kalman_gain`.
- **Do not build the discrete filter now.** Its slot holds (measured). When the GRO860 chapter is written, it is about 30 lines.

---

## 4. The Gymnasium bridge (`interfaces/`, 221 lines)

### 4.1 What needs it

**The hard set (GRO860):**
- `gymnasium_interface`:
  - `Sys2Gym.from_problem(problem, dt, solver="euler", backend="numpy")`;
  - `Sys2Gym(drone, hover, dt, x0=Gaussian(...))`;
  - `SB3Controller(nn, sys=drone)`.
- `particle_gymnasium_environment`: `from_problem(problem, dt, episode_length, solver="euler")` on a problem with `X`, `penalize_failure` and `failure_cost`.
- `pendulum_value_iteration_vs_lqr_vs_ppo_sb3`: `Sys2Gym(plant, cost, dt, episode_length, x0=Uniform)`, `env.clipping_states = False`, `SB3Controller(nn)`.

**Beyond the hard set:**
- the GRO860 notes link `interfaces/gymnasium.py` itself (outils.tex), and the maintainer's site links both Gymnasium notebooks;
- `render_mode` and the `termination_is_reached` hook appear only in the frozen workbench log;
- no workbench or jaxnet use.

**The direction:** TODO's row asks for "the Gymnasium view on the step problem's equations … done when one policy's return from `Sys2Gym` and from the RL environment agree". Round 2's pick 5 puts an episode's meaning in one place.

### 4.2 History

- e3e2eb949, 2026-08-28: the bridge, so the course labs can replace pyro (a port of pyro's `sys2gym.py`).
- 3a1a335b0: steps on the compiled plant.
- ec4ab013d: `from_problem`.
- e659e6217: `to_gymnasium` deleted; `ProblemEnv` kept internal.
- 80c3c2784: on the step model.
- b07236d44: the start law.
- 0a79f9de7: the reward.
- 2e0069c7d, 2026-11-24: the look re-read at each reset (the maintainer's ruling).

### 4.3 From scratch

- **One environment:** the problem's step at `dt` with the action held, `r = −g dt`. Leaving `X` is a failure, charged as the RL environment charges it. A finite horizon ends with `h`. Leaving the state box or passing the episode's length is a truncation.
- **`Sys2Gym(sys, cost, x0=law)`** is that environment on `PlanningProblem(sys, cost=cost, x0=law)`.
- **The best shape:** written as the stateful face of the RL environment's pure `reset`/`step`, so the episode's rules have one owner.

### 4.4 The prototypes and their test (measured)

`prototype/gym.py` holds two versions:
- one class, 151 lines, on today's compiled step;
- `Sys2GymOnRollout`, about 49 lines, on `RolloutEnvironment`.

The test is `test_gym.py`: three seeded episodes under seeded random actions. Every observation, reward and end flag is compared to the byte.

| Case | Result |
| --- | --- |
| GRO860 swing-up, `from_problem`, Euler, NumPy | identical (603 steps) |
| GRO860 drone, `Sys2Gym(sys, cost, x0=Gaussian)`, automatic backend (JAX) | identical |
| GRO860 inverted pendulum, `Sys2Gym(plant, cost, episode_length, x0=Uniform)` | identical |
| Failure branch (`X`, `penalize_failure`, `failure_cost`) and finite horizon with `h` | identical |
| Today's two paths: `Sys2Gym(sys, cost)` against `from_problem(PlanningProblem(sys, cost))` | identical: today's two classes are one environment in every hard-set case |
| `SB3Controller`, with and without `sys` | ports, bounds, labels, output identical |
| **Today's `from_problem` against the face on the RL environment's step**, four problems (infinite; failure with a number; failure at the cost bound; finite with `h`) | identical: max reward gap 0.0. TODO's row is met by this shape |

### 4.5 The spectrum

- **Hard cut, ≈ 90 (estimate):** the face on the RL environment (about 49) and `SB3Controller` (about 38). Lost: `render_mode="human"`, the `termination_is_reached` hook, `clipping_*`. Note that `clipping_states` is set (to its default) by a hard notebook.
- **Middle, ≈ 100 (estimate), recommended:**
  - What stays: the hard cut, plus `Sys2Gym(sys, cost, …)` as the constructor of a problem, `render_mode` (the 2026-11-24 ruling) and the two clipping attributes.
  - What is lost: `ProblemEnv` (internal), and the hook from pyro's lineage (workbench log only).
- **Light trim, 151 (measured):** the one-class prototype, keeping today's compiled step.

**Cost of the middle:**
- The drone environment runs on JAX today. A face on the NumPy RL environment would move its numbers in the last digits. Measured: the same drone episodes return −246.68970174166395 on JAX and −246.68970174166392 on NumPy. TODO's row already plans "moves the GRO860 notebooks' numbers once".
- The RL environment also draws parameter laws and disturbances, which today's bridge ignores. A problem with laws would start being randomized in Gym. No course Gym problem has laws.

### 4.6 Verdict

**Middle: one class, written on the RL environment's step.** This is the same decision as round 2's pick 5: one owner of an episode's meaning. It should land with it.

---

## 5. The C export (`experimental/c_export/`, 433 lines, repo-only)

### 5.1 What needs it

**Callers:** none outside its two demos. No course, tutorial, teaching file, workbench project or jaxnet file calls it (`usage.txt`). Its flagship smoke is the one gate exception to the experimental tier, in the JAX regression job.

**History:**
- 1647afeaf, 2026-07-11: the prototype;
- aca71c7f2: the ctypes round trip and the controller demos;
- cf1c0d4e6: moved under `experimental/`.

**The roadmap:** "research, TRL 1 … keep isolated; repo-only". The experimental tier is "the staging area for what may leave into its own project at v1.0".

**The courses:** GRO501 has students program their laws on an Arduino, but its guide says the digital implementation is "difference equations + Arduino/Python", written by hand. pyro had no counterpart.

### 5.2 What it does (measured, `test_c_export.py`)

| Controller | Result |
| --- | --- |
| `P` (demo), `PID` with anti-windup (demo), saturated `PI` (racecar inner loop), the LQR `StateFeedback`, the Kalman `StateObserver` | exported, compiled with `cc`, match JAX in float32 (worst relative error 1e-6) |
| `MLP` (tutorial), `NeuralPolicy` (drone PPO) | refused: `tanh` |
| `Pendulum`, `CartPole` (`f` of a plant) | refused: `lu` (the mass-matrix solve) |
| Any dynamic law | exports `f`, the state's derivative, only. Not the output `u`, and not a discrete step: an Arduino needs both |

The transpiler unrolls every matrix product element by element. The Kalman observer for the cart-pole is 116 lines of C.

### 5.3 The spectrum and verdict

- **Hard cut / middle, 0 lines in minilink:** move the package and its demos to the workbench (`prototypes/`). This also drops:
  - `minilink/experimental/` and its wheel exclusion;
  - the `check_wheel` and packaging rows;
  - the flagship smoke's gate exception.
- **Light trim, 433:** keep it as is. It costs the wheel nothing.

**Recommendation:** move it to the workbench. Nothing in the hard set, the courses or the research uses it, and it does not yet do what its plausible use, a controller on a microcontroller, needs. A real need is better served by a fresh design on the step model: `x_{k+1}` and `u_k` exported together.

---

## 6. Findings that need no cut

1. **`check_env` fails on a GRO860 notebook's environment, today and in the prototype.** Measured, `test_gym.py` case 2: the drone's start law `Gaussian(0, [5, 5, 1, 1, 1, 0.2])` draws a state outside the state box `±10`, so the observation at reset (seed 456) is outside the observation space. The notebook does not call `check_env` on that environment, and Stable-Baselines3 does not check, so the run goes on. Two options:
   - the observation space is the whole space (the box stays the training zone, which truncates);
   - the start law is clipped to the box.

   Either changes what students see, so this is the maintainer's call.
2. **TODO D2 calls `planning/spatial/overlays.py` a dead module.** It is not. `mpc_animation_overlays` reaches it from both racecar examples and GRO501 C5.5, and workbench's `dynamic_supervisor` imports `TrackCorridorOverlay`. It moves with A3; it is not deleted.
3. **A stale demo comment:** `minilink/experimental/c_export/proportional.py` says "u = 4 (0 − 1) = −4", but `Kp = 8.7` and the run prints −8.7. This is the comment kind AGENTS.md forbids: it restates a number the code holds.
4. **A misleading docstring in `ProblemEnv.step`:** it says the failure charge is "as the evaluation scores the run". The bridge charges a failure always, as the RL environment does under the 2026-10-29 amendment. The judge charges only with `penalize_failure`.

---

## 7. Decisions for the maintainer, in order

1. **The workspace scene: one probe field behind the four verbs, and no collision-body ABC, landed together with the A3 move.**
   - Context: A3 already moves every file. Doing this in a second pass touches every call site twice.
   - What it changes: four importable class names and `CollisionBody` leave. No call in the hard set, the tutorials, teaching or the workbench names them.
   - Evidence: every number in §2.3 is byte-identical.
   - **Pick:** yes.
2. **Spatial plots: the corridor edges and each shape's outline computed once, in graphics.** The scene plot's `body=`/`states=` overlay and the 3-D cost surface go at the middle point.
   - Dependency: graphics' pick on the figure description, and the Plotly ruling.
   - **Pick:** yes.
3. **TODO D2's "dead module" row:** correct it to "moves with A3". **Pick:** correct it.
4. **Estimation stays its own band, with `kalman` in it.** This rejects round 1's control prototype's move. `method=`/`eps=` stay. **Pick:** keep.
5. **The discrete Kalman filter:** do not build now; the slot holds. **Pick:** wait for the GRO860 chapter.
6. **The Gymnasium bridge: one class, written on the RL environment's step.** `ProblemEnv` and the `termination_is_reached` hook go.
   - Dependency: round 2's pick 5 (the step model owns an episode's meaning).
   - Cost: the drone notebook's numbers move in the last digit.
   - **Pick:** yes, together with pick 5.
7. **The observation space of a Gym environment with an unbounded start law** (§6.1). **Pick:** the whole space, the box kept as the training zone. That does not change any number the notebooks print.
8. **The C export:** move it to the workbench (middle), or keep it (light). **Pick:** move.

---

## 8. What I could not verify

- **The spatial plots were not prototyped.** Their lines (≈ 120 hard, ≈ 150 middle) are estimates, and they depend on graphics' pick.
- **The course notebooks were not run end to end.** I rebuilt their calls:
  - for GRO501 C5.5, I ran one MPPI and one SLSQP solve on its cost shape (corridor, clearance, distance), not the notebook's full lap with its inner PID loop and second scene;
  - the Gym notebooks' environments were compared step by step, but no PPO training was run. Identical environments under identical seeds should train identically, but I did not run it.
- **Workbench's `dynamic_supervisor` was not run.** Its `.as_set()` path is covered only through identical field values and the tree test.
- **The C export was tested on 9 systems**, not the whole catalog.
- **Teaching was read at `origin/dev-alex`.** If the maintainer's local `dev-alex` holds unpushed work, it was not seen.

## Files

All under `cleanroom/round3/gaps-spatial/` on `claude/cleanroom-run`:
- `JOURNAL.md`;
- `usage.py` and `usage.txt`;
- `prototype/spatial.py`, `prototype/estimation.py`, `prototype/gym.py`;
- `test_spatial.py`, `test_estimation.py`, `test_gym.py`, `test_c_export.py` and `check_track_edges.py`, each with its `.out`/`.json`.

