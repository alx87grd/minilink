# Minilink workboard

Every open step to v1.0, by release, in order. Each row carries a **bold plain title**, then its
id in parentheses. The id is an anchor, not a vocabulary: prose leads with the title. Each step
is sized at roughly one agent-hour to one agent-day and ends with a "done when" gate.
**[ask]** (or **[maintainer]**) marks a row that waits for the maintainer's go, pick or
review before an agent starts; the row holds its options. List them with
`grep -n "\[ask\|\[maintainer\]" docs/plans/TODO.md`. Unmarked rows are agent-managed, and the
internal choices an agent meets in one are taken as the maintainer would and logged in the
run's record. Landed rows leave this file; their history is git. The pieces live elsewhere:
- **Why each release exists, and what it is done when:** [ROADMAP §3](../dev/ROADMAP.md#3-releases).
- **The open design questions:** [QUESTIONS.md](../dev/QUESTIONS.md).
- **Pyro parity:** [pyro-port-remaining.md](pyro-port-remaining.md).
- `scan: band#n` cites the 2026-09-22 improvement scan, which is in git history before
  2026-10-17.

| Section | Release |
| --- | --- |
| [§1](#1-v04--the-new-vocabulary-released-then-the-simplified-core) | v0.4: `0.4.0`, shipped; `0.4.1`, the simplified core |
| [§2](#2-v04--the-clean-up-lane) | v0.4 — the clean-up lane |
| [§3](#3-standing-work--textbook-code-minimal-demos-consolidation-the-plotting-lane) | Standing work |
| [§4](#4-features-on-the-core) | Features on the core, after v0.4.1, in the order the maintainer picks |
| [§5](#5-v09-freeze-candidate-and-v10) | v0.9 freeze candidate and v1.0 |
| [§6](#6-ideas) | Ideas: one line each, no row yet |

---

## 1. v0.4 — the new vocabulary released, then the simplified core

**The plan** (the maintainer, 2026-12-04). Two releases, in this order:

1. **`0.4.0`: shipped** (tagged and on PyPI, 2026-12-05): `dev` as it was, the new vocabulary
   (PR #139 and the API settlement since `0.3.0`). The teaching repository, the workbench and
   jaxnet pin it on their `main`, and the course notes and pages link to the teaching
   repository.
2. **`0.4.1`: the simplified core** (its number is decided once the cut is known: `0.5.0` if it
   removes enough public names, the maintainer, 2026-12-04). The maintainer's pass over the features (§1.12), the core
   cut it decides and the clean-up lane (§2), with the tests rebuilt on the result. Its
   contract: every name the kept examples, the tutorials and the teaching notebooks use keeps
   its name and behaviour, and what they show is unchanged (RULES 7.7); a name nothing kept uses may go,
   listed in the CHANGELOG under "Removed". The rows that change a name or a number wait for
   it: the root list (§1.13), the path-tracking laws taking the plant and the mechanical
   names (S32, §2), the catalog's import layers (K8), the pendulum's point-mass default
   (§1.10). The small rows of §1.1, §1.2, §1.7, §1.11 and §1.14 run beside the pass. **No feature
   is deleted before the pass**, and every removal candidate on this board waits for it.

**The clean-up is paused** (the maintainer, 2026-12-15). The core's remaining structure
(§1.14), the clean-up lane (§2) and the simplification of the tests and the benchmarks wait,
each until he reopens it; their rows stay as they are. Features (§4) land on `dev` now, the
"Large diagrams" group first, without waiting for `0.4.1`.

**How the work flows.**
- **Status:** `0.4.0` shipped (2026-12-05), `0.3.0` before it (2026-10-30); §1.1 to §1.10 are
  the v0.3 core's leftovers, by workstream, §1.11 to §1.14 the clean surface's own rows.
- **Where the work lands:** feature branches, merged into `dev` on the maintainer's go.
- **Reaching `main`:** `dev` reaches `main` at each release (§1.10), on the maintainer's go.

**The gates**:
- **A restructure** agrees to `rtol 1e-6`, and a pure move or rename stays identical.
- **An intended number change** runs the same problem and cost before and after, with the
  relative differences in the step's report.
- **A rename or keyword change** lands with all its callers, with no alias.
- **A step that restructures a computation** records a seeded baseline first (AGENTS' recipe,
  a scratch script and its JSON, run twice and `cmp`'d), and its math is read next to
  `planning/dynamic_programming/dp.py`.
- **Re-pinning:** an intended change re-pins the regression baselines it moves
  (`benchmarks/baselines/`) in its own commit, with its closeness report, so CI stays green;
  the student-facing numbers (notebook outputs, course figures) are re-pinned together at the
  merge to `main`.

**Each workstream's main rows landed in v0.3**; the rows below are what is left, each small.

### 1.1 Every object pure, every number a parameter

- [ ] **Later nouns, each with its first consumer** (A5):
  - parameter-dictionary support on sets and distributions (one flatten rule, with
    identification or the robust problem);
  - `UnionSet` via `|`, when reachability or multi-goal work needs it;
  - `PlanningProblem.hamiltonian()`, only if the course teaches Pontryagin;
  - the double-integrator homework's two verbs, entry time into a set and the Bellman residual
    (scan: examples#10).
- [ ] **The MPC's "no plan yet" flag** **[ask — core]**: the warm start tells "no plan yet"
  from a plan by the memory equal to the default guess, which a plan at rest also is, so a
  linearization at rest takes the cold branch (KNOWN_ISSUES). Options: a one-number flag in
  the memory's state, set by the first solve; or a default guess no plan can equal (NaN). Done
  when `tests/unittest/test_differentiable_loops.py` linearizes at the zero state.
- [ ] **A failed host solve reported as failed**: a record's `success` means the returned plan
  satisfies the program's constraints to `feasibility_tol`, never the solver's own flag
  (DESIGN §6): a host solver that stops on an error at an infeasible point reads failed, and
  one that stops at a feasible point reads success with its flag and message beside it
  (`optimizer_success`, `message`). Done when a test pins both stops on a constructed program,
  on NumPy and JAX, for every transcription.
- [ ] **The array module read from the parameters too**: `Sine.h` and
  `QuadraticField.matrix_at` pick `xp` from `t` alone, so `jax.grad` in `omega`, `phase` or a
  schedule's time grid fails when `t` is a Python float; done when the every-leaf gradient
  check of [test-suite-review.md](test-suite-review.md) (G3) passes on both (KNOWN_ISSUES).
- [ ] **Sets as costs, the lowerings, the metrics as constraints** (the path to the cost's last
  open step):
  - the robust-tuning and identification demos run on the export;
  - the metric objective and the margin-floor example wait for S73, a §4 row.

### 1.2 The step algebra first-class

- [ ] **One owner per rule, its public item** (S65) **[ask]**: one empty-cache rule across the
  `compute_*` facades: `plot_rollout()` with no rollout raises, because
  `compute_rollout(n_steps)` has no default length to compute one with. Done when it is ruled
  and built, or dropped. Its other item, the Monte Carlo defaults of `evaluate` and the
  planners' evidence, is closed: scoring a solution is an explicit second step,
  `problem.evaluate(solution)`, with no defaults of its own.

### 1.3 The draws

No open row: the contract is DESIGN §4 ("Randomness": the convention, the three periods,
the Kalman bridge, the solver hint) and §6 (the problem's laws and sources, `realize`,
`evaluate` on the draws); the discrete Kalman filter is an estimation follow-up (v0.9).

### 1.4 The seeded stochastic policy

No open row: the contract is DESIGN §3 (`GaussianPolicy`, `control/stochastic.py`, and the RL
heads on it).

### 1.5 The sampled loop: a step diagram, two runners

No open row: the contract is DESIGN §3 and §5. The realtime runner on the pure blocks is a §4 row.

### 1.6 One score

No open row: the contract is DESIGN §4 (the tree of several runs) and §6 (the judge as pure
functions of one tree, the problem's verbs, the program's read-back, scoring as a second
step). What the work left out on purpose is in §6, "Ideas".

### 1.7 The parametric program; the stochastic program its seed case

Design: [native-optimizers.md](native-optimizers.md) §7.

- [ ] **The friction-aware MPC example from a port** (S76's rest): an MPC that plans with the
  latest friction estimate of a port, on the MPC's `inputs=` bindings,
  `ModelPredictiveController(planner, inputs={"x0": "y", "plant.mu": "mu_hat"})`. Done when the
  example runs as a demo and its plan follows a moved `mu_hat` without a recompile.

### 1.8 The native proof of concept: the planner's pure face and an MPC on it

Design: [native-optimizers.md](native-optimizers.md); the face is DESIGN §6, the MPC's contract
DESIGN §4. Better solvers are §4's; MPPI runs on the face (its rest is S72).

The faces of LQR and value iteration and the MPC reading the state are a feature of §4
("Plans as policies").

### 1.9 Fields

No open row: the contract is DESIGN §4, "Fields". The rest of the field object
(`CallableField`, `LinearApproximator`, tabular RL's `Q`) is a row of §4.

### 1.10 Hardening and the release

- [ ] **`claude/cleanroom-run` stays as it is and is never merged** (the maintainer,
  2026-12-04): a read-only prototype and the ideas for the simplified core, deleted once
  that work is done, which brings a clone back to about 22 MiB. Nothing of it is merged or
  cherry-picked into another branch; a report `dev` should keep is copied as a plain file.
- [ ] **`BouncingSpheres`' floor [ask]:** with the default `k_contact = 1000` N/m, 70 of the 120
  spheres sink deeper than their radius (0.45 m for a 0.35 m sphere), under a floor drawn
  invisible; the comment says "a stiff floor". Options: a stiffer floor or lower drops (the
  benchmark's numbers move), or the comment corrected.
- [ ] **Smaller findings of the `0.4.0` review, not fixed:** `Boat2D`'s own `__main__` drives
  sway at 5000 N against its ±1000 N box; `experimental/c_export/pid.py` and `proportional.py`
  run their demo on import (no `__main__` guard); a port name with `<` is not escaped in a
  diagram's label (`graphical/diagrams/dot.py`).
- [ ] **The 0.4.1 release**, the simplified core (§1's plan):
  - `Pendulum`'s default inertia `I = 0`, the textbook point mass (`ω = √(g/l)`, 3.13 rad/s for
    `m = l = 1`; today `I = 1` gives 2.21), with the re-pin and not before (the maintainer's
    ruling 6b of 2026-11-10); the scalar inertia keeps the letter `I`;
  - the student-facing numbers re-pinned once (notebook outputs, course figures, the pipeline
    figures of `docs/pipeline_figures.py`, the README's table; the regression baselines moved
    with each change, §1's gates);
  - its CHANGELOG entry ("Removed": each name the cut drops; the pendulum's number);
  - the checks of a release, all green on the commit that is merged: CI on the pull request,
    the nightly, the regression gates' "full local" row, the docs build, jaxnet's tests on
    minilink `dev`; then the PR, the tag (the version comes from it, and pushing a tag `0.*`
    is the PyPI publish, which cannot be replaced), and the teaching repository, the workbench
    and jaxnet re-pinned (`python tests/set_minilink.py 0.4.1` in teaching).

### 1.11 The core API proposals

The contracts are DESIGN §4 to §6 and RULES 2.7. Left:

- [ ] **The parameters model's last follow-up** (the model's contract: DESIGN §4,
  "Parameters"): the problem's reads go through its held tree, and `sample_params` and
  `drawn_paths` stay methods; left, `parts_view` (the top-level copy a caller that sets
  entries reads) and `nominal_plant_params` (beside `plant_means`, which serves the plant's
  laws at their means) folded into the held tree, no number moved. Done when it has landed or
  been dropped.

### 1.12 The minimal surface

**Nothing is removed before the maintainer's own pass.** The next step of v0.4 is the
maintainer going through the demos and the features and deciding which stay. Until then no
feature, demo or public name is deleted: every removal candidate on this board (the catalog and
experimental moves of §2, the consolidation picks of §3, the cuts of §6) waits for that pass.
Ruled already: the value-iteration animations (`animate_cost_to_go`, `animate_control_law`)
stay, the maintainer uses them in class.

The inputs of the pass, none of them a decision, listed in [the plans index](README.md):
[consolidation.md](consolidation.md) (one recommendation per area of the repository, the
candidates behind the kept surface, the test layers' options), the four independent reviews of
the surface, the internals, the API and the tests. The order and the size orientations are [consolidation.md](consolidation.md) §1's.

- [ ] **The maintainer's pass over the demos and features, then the tests' clean slate**
  (MS-D1) **[maintainer]**: the demos are sorted (`examples/` holds the kept set, the rest went
  to `teaching`, `workbench` or deletion; the top-level `experimental/` folder is gone). The
  core is then cut one decision of his at a time, by
  what no kept example and no course notebook uses, with the tests still in place; once the
  demos are what he wants, the test infrastructure is rebuilt around the kept library (the
  layers' details, MS-D2a–e, decided then). Agents update the demo checks (the
  flagship list, the allowlists) after each of his changes. Decided with the kept set:
  - a demo of tabular Q-learning on the pendulum grid beside value iteration, converging toward
    the DP cost-to-go (GRO860's RL row) **[ask — student-facing]**;
  - the cart-pole RL demo's budget **[ask]** (the teaching repository's `reinforcement_learning/cartpole_ppo.py`): the
    training reward is `−g·dt`; measured
    2026-11-07 (PPO, 3 M steps, `dt = 0.05`, seeds 0–7, the demo's own
    `evaluate(n_trials=100, key=1)` and its 10 s run from hanging; success = upright
    `cos θ < −0.95` and `|cart| < 5 m` over the last 2 s): **1 seed of 8** swings up and
    balances (seed 2, `J = 1.23 ± 0.84`); the other seven swing up once and spin (eval `J` 21 to
    1756, median about 32), and the training's final episode cost (1.17–1.85) does not tell them
    apart. Options: a larger budget, another reward or exploration setting, or the demo shown as
    one seed's result. Also seen: `evaluate` reports every seed feasible and reached at
    `J ≈ 1756` (seed 5), to check against its `X` (`|θ| ≤ 20`);
  - the supported plants (K8-3), in §2, drawn after it.

  Done when the kept demo set and the new suite replace the old ones.

### 1.13 The root exports and the tutorials' quirks

- [ ] **The root list regenerated from the kept demos** **[ask]** (the maintainer's ruling 21
  of 2026-11-11, with K8-1, §2): at the end of v0.4, after the maintainer's pass over the demos
  (§1.12), the agent drafts the root list from what the kept demos and the course notebooks
  import, for the maintainer's review; a name that leaves the root stays on its band facade.
  Today's candidates, with no example use or half a pair: `LinearApproximator`,
  `QuadraticFeatures`, `RadialBasisFeatures`, `StaticSimulator`, the four `*_gain` verbs,
  `BoxInputSet`; `lqr_gain` without `lqr_gain_schedule`. Nothing changes before the pass. Done
  when the maintainer has reviewed the list and `test_teaching_surface.py` pins it.
- [ ] **A single capital in a demo: a textbook symbol or a knob** **[ask]**:
  `test_demo_knobs.py` counts a module-level `J` as a knob, so
  `examples/pendulum_mpc_autotuning.py` keeps `pe` for the compiled loop. Options: exempt single
  capitals (`J`, `Q`, `K`), or keep `pe` there (the tutorials and the showcase already write
  `J`). Done when the test and the demo agree with the ruling.
- [ ] **The RRT demo's run length** **[ask]**: `motion_planning/holonomic_robot_rrt_vs_rrt_star.py`
  (teaching repository) computes `episode_length` from the longer plan to score both plans on
  a problem with no horizon, and its table shows the RRT* plan, simulated, missing the goal its
  nominal trajectory reaches. Options: give the demo's problem a horizon, or a named knob. Done
  when the table scores both plans on one stated horizon.

### 1.14 What the core simplification left

Internal rows and questions the core simplification found and did not take on; each moves no
public name unless its row says so.

- [ ] **The empty `"method": {}` of a host solver's tree** **[ask]**: a host method (SciPy,
  Ipopt) keeps its numbers out of `params`, so its tree carries an empty `"method": {}`
  (DESIGN §6). Options: drop the key for a host method (a tool that reads
  `params["method"]` then checks for it), or keep it (every planner's tree one shape). Done
  when ruled, DESIGN §6 and the tree tests following.
- [ ] **The name of `NativeSampledSystem`** **[ask — public names]**: a law written directly
  in discrete time, a subclass of `DigitalSystem`. Options: keep the name, or one that reads as
  a kind of `DigitalSystem`, with its callers and a CHANGELOG line. Done when ruled.
- [ ] **Vectorized NumPy value-iteration tables**: on NumPy, the loops of `dp.py` and
  `discretizer.py` fill the cost and successor tables pair by pair; one vectorized call over the pairs measured about 2 to 2.6
  times faster on four DP notebooks. Done when the NumPy tables are built vectorized, the
  policy is unchanged on every DP notebook problem (a check over them), and the speed-up is
  measured on the value-iteration gate.
- [ ] **The discounted cost in one home**: `∫ e^{−ρ(t−t₀)} g dt + e^{−ρT} h` on samples is
  written three times (`CostFunction.integrate` with `Trajectory.with_cost`, the
  transcription's `trajectory_cost`, `evaluation_row`'s terminal term), with two trapezoid forms,
  and the rate closure twice. They agree to `rtol 1e-6`, not to the bit. Done when one function
  serves the three, the moved numbers re-pinned with their closeness report.
- [ ] **`StepModel(problem, dt)` as `StepModel(discretize_problem(problem, dt))`**: one branch
  for the step model instead of two. First decide whether `discretize_problem` accepts the
  disturbance sources the RL environment uses (it refuses them today). Done when the step
  model has one constructor path and the RL, value-iteration and step-problem demos are
  unchanged, a moved number explained (RULES 7.7).
- [ ] **One rule for how `dt` meets a horizon** **[ask — core]**: three rules for a step that
  does not divide its duration. On `T = 1.0`, `dt = 0.3`: the sampled loops, the automatic
  step and the real-time simulation round up and shrink the step (`n = ⌈T/dt⌉`, four steps of
  0.25, `steps_per_period`); the simulator's grid keeps `dt` and shortens the last step (0.3,
  0.3, 0.3, 0.1, `dt_grid`); `batch_time_grid` rounds to nearest and takes three steps of
  0.333, longer than asked; the planning judge refuses (`steps_of`). Measured on every
  example, tutorial and course notebook and script that run headless (62 files make such a
  call): none passes a `dt` that fails to divide its duration under the last three rules, so
  the choice changes no demo. Options: round up everywhere a step is numerical, and keep the
  refusal where `dt` is a controller's period (recommended: a step never exceeds the one asked,
  the grid stays uniform and ends on `tf`, and one helper serves all); shorten the last step
  everywhere; refuse everywhere. Done when ruled and one helper serves them.
- [ ] **Every catalog plant states its time constant**, from its linearization at the
  nominal point by a closed formula: 23 state none and are simulated on
  the 1 ms default step (`Acrobot`, `DoublePendulum`, the rotating cart-poles, the
  manipulators, `MountainCar`, `QuarterCar`, `VanDerPol`, the boats, drones, rocket, planes
  and the longitudinal cars), as are the 8 integrators and kinematic models, which have
  none to state. At 1 ms against 0.1 ms over 2 s, 27 of these 31 end within 1e-6; the two
  planes differ by 0.3 to 0.7 % and are not converged at 0.1 ms either;
  `LongitudinalTorqueCar` is in KNOWN_ISSUES. Done when each plant with a mode states it,
  a plain number written in its constructor (DESIGN, the solver hints), with its automatic
  step before and after.
- [ ] **`LongitudinalTorqueCar` near standstill** (KNOWN_ISSUES, Simulation; agent lane):
  its wheel-slip mode is far faster than any fixed step near zero speed. Done when the
  plant states a time constant or a slip floor that a fixed step resolves, with a
  convergence test over three steps.
- [ ] **The graphics package's consolidation** **[ask]**:
  [graphical-simplification.md](graphical-simplification.md) ranks what can go with no demo
  feature lost, the code with no caller first, and lists the questions that wait for the
  maintainer (its section 6). A figure has no seeded capture: the bar is the visual
  checklist. Done when the questions are answered and the steps the answers keep have landed.
- [ ] **The core's remaining structure** **[ask — core]** (paused, §1's plan):
  [core-simplification-assessment.md](core-simplification-assessment.md) names three
  structures worth simplifying (the sampled problem's layers, the walks of a diagram, the
  orchestrators that run a system over time) and where to stop. Done when the maintainer
  picks which to take on, each then a row of its own.
- [ ] **A set that is not a box, as bounds on `U`** **[ask]**: shooting bounds the input by
  any set's `bounding_box()`; collocation bounds only a true box and leaves another set to
  its constraint rows. Options: both bound only a true box (the constraint rows carry the
  rest), or both take the bounding box. Done when ruled and the two transcriptions agree,
  with a test on an ellipsoidal `U`.
- [ ] **The two sample periods still derived at each read**: a source block's and the
  stochastic controller's `sample_period` hint are properties over `solver_info`, where
  every other hint is a plain number written in the constructor. Done when both are plain
  numbers and RULES 5.6 names the hints as the stated exception to "derived, not cached"
  (**[ask]**: the rule's wording).
- [ ] **One Gaussian log-density and entropy** for `GaussianPolicy`, `GaussianHead` and
  `SquashedGaussianHead`: three copies today, with different jitters in the squash, so the RL
  curves move. Done when one function serves the three and the RL baselines are re-pinned
  with their closeness report.

---

## 2. v0.4 — the clean-up lane

Not on the core's path; it runs beside it. The course material stays on `main` until the new core is ready.

**Wave K — convergence.** The goal: a smaller library that is easier to read and keep — fewer
names, fewer demos, prototypes labelled as such. It extends D2 and runs before D1.3, so the
demo sweep touches fewer files. **Nothing leaves without the maintainer's ruling** (RULES 7.1),
and nothing leaves before his pass over the demos and features (§1.12), which is what "one demo
per feature" became: the moves and removals below are drafted for his review, not applied.

- [ ] **The catalog clean-up** (K8): two import layers and support by test.
  - **The car part** (K8-0; design: [vehicle-models.md](vehicle-models.md)) is built: one car
    ladder on a tire and a terrain module, `KinematicBicycle`, `DynamicBicycle` and
    `UdeSRacecarDyn` on the root, the 3-D `SuspensionCar3D` with its two presets. Left of it:
    **[ask]** the maintainer's review of the choices the agent took while building
    (vehicle-models.md §8: the presets' names and numbers, the suspension part, the locked
    axle, no downforce, the read-only projects' one-keyword edits; the design questions are in
    QUESTIONS.md); and, after the maintainer's pass over the demos, the tire and slip switch
    (three moves, each measured against the regression gates: vehicle-models.md §2) and the
    UdeS Racecar on the 3-D car (§3 there).
  - **K8-1** the root prelude trimmed to the course set (the course plants, 16, no cap; all 51
    catalog plants are on the root today; the lane rule in DESIGN §2).
  - **K8-2** `minilink.catalog` the one flat index of every supported plant, each passing the
    both-backends contract test, with a docs entry.
  - **K8-3** the unsupported plants moved to `minilink/experimental/catalog/` with their skins
    and demos, their tests and docs entries removed, out of the
    wheel (ruled 2026-11-07, by rule after the maintainer's pass: a plant stays supported if a
    kept demo, a course notebook or the tutorial uses it, the rest move, the list put to him
    for review; 24 of 50 were used by their tests alone at the last count, before the demo sort).
  - **K8-4** twins merged and the helpers nothing kept uses removed, each the maintainer's
    pick at his pass (candidates: `graphical/animation/camera.py`, `ProblemEnv` /
    `Sys2Gym.from_problem` in `interfaces/gymnasium.py`; the pygame renderer stays, the real-time
    default).
  - **K8-6** the README's catalog line by domain and the API site's plant page.

  Done when the root prelude lists exactly the course plants, `minilink.catalog` lists only
  tested plants, no two supported plants differ by parameters alone (except the UdeS Racecar's
  thin preset classes, ruled 2026-11-11: vehicle-models.md), and `test_teaching_surface.py`
  pins both lists.
- [ ] **The kinematic car family declares its time constant** (v0.4): `KinematicBicycle` and
  `UdeSRacecar` (`dynamics/catalog/vehicles/steering.py`, `racecar.py`) get default input
  bounds and declare `τ = L / (v_max tan δ_max)`, so their loops leave the 1 ms default (1000
  substeps a 0.1 s MPC period today). Done when the car family's automatic step reads its
  declared `τ` and the moved numbers sit in a ledger.
- [ ] **The experimental tier, untested** (K9): what is left of it is
  `minilink/experimental/c_export/`, off the merge gate. Left: the
  unsupported plants' test rows, which leave with K8-3. Done when CI's gate imports nothing
  under `minilink/experimental/` but `c_export`'s flagship smoke (the JAX regression job), and
  `pip wheel` ships nothing under it.
- [ ] **The path-tracking laws take the plant** (v0.4; the maintainer's ruling 10 of
  2026-11-10; `control/geometric.py`): `PurePursuit(plant, path, *, lookahead=…)` and its
  siblings (`Stanley`, `LineOfSight`) read the wheelbase, the steering limit, the measurement
  size and the pose and heading states from the plant, so `PurePursuit(car, path) @ car` closes
  on every catalog car. Today they default to the UdeS racecar (`wheelbase=0.34`,
  `state_dim=9`) and close with `@` on no catalog car. Done when every path-tracking law closes
  on each of the three cars with `@` in a test.

- [ ] **The mechanical hierarchy and the car models' base, reviewed** **[maintainer]**
  (with the maintainer's pass over the demos, §1.12, or later), then **one mechanical
  family** (S32) **[ask — core]** rebuilt on the ruling. The review: which mechanical class is
  the child of which (`MechanicalSystem`, `GeneralizedMechanicalSystem`, the manipulators, the
  body-frame vehicles), where the car family sits (`DynamicBicycle` and its children, the
  racecar, `BicycleDynRate`), the one mass-matrix name, and the base's other names the
  maintainer's ruling 8 of 2026-11-10 left to this review: the Coriolis term `C(q, v)` on the
  two bases and the body-frame plants against `C(q, dq)` on the other plants, and
  `actuators=`, a count. The proposal on the table:
  `GeneralizedMechanicalSystem` a child of `MechanicalSystem` beside `Manipulator`; `H` the one
  mass-matrix name (`M` renamed in the class, the boat, the plane, `DynamicBicycle.M` read by
  the racecar and `BicycleDynRate`, and the workbench's car ladder); `qv2x` /
  `x2qv` aligned; the model-based controllers accepting every mechanical plant; `DynamicBicycle`
  on the generalized child (scan: dynamics#5), although its named ports and its subclasses'
  extra states do not fit `[q; v]` (the reviewers' recommendation: the rename only; the car
  models' rework left `DynamicBicycle` on its own base). Already ruled: computed torque on a body-frame plant is
  `v̇_des = Kp N(q)⁻¹ (q_d − q) + Kd (v_d − v)`, a non-square `N` refused; a model-based law
  refuses an underactuated plant at construction. Done when the maintainer rules, the boat and
  the plane pass the catalog contract test as children of `MechanicalSystem`, `ComputedTorque`
  runs on a fully actuated body-frame test body in a test, and no class names the mass matrix
  `M`. Also measured by the core simplification: the reverse, `MechanicalSystem` a subclass
  of `GeneralizedMechanicalSystem`, shares six identical methods (about −130 lines); the course
  notes write `H(q)`, the generalized base `M(q)`.

---

## 3. Standing work — textbook code, minimal demos, consolidation, the plotting lane

Work that runs across the releases, behaviour-preserving where it touches code. Its core rows
(A5, S65) are in §1.

- [ ] **Naming, the rest** (A4) (any time, agent): one colour keyword, `jmax`, across DP,
  tabular RL, the policy evaluation and `Comparison` (`jmax` on the DP plots, `vmax` on the
  grid's and the animations' today), with the clipping it implies (scan: planning#3,
  examples#5); the operators' named forms exported together (scan: core#9).

### Wave B — automation by convention


**Order:** P10's remaining steps (AC-5 and AC-6, in the plotting lane), then the P4
follow-ups.

- [ ] **Automation by convention** (P10):
  standard port names drive the wiring, three reserved names (`plant`, `controller`,
  `observer`) are the roles every tool reads, and the cost is scored on the plant. Left, in the
  plotting lane, on the plotting contract (DESIGN §7):
  - **AC-5, the plots' rules:** `signals="plant"`, `"controller"` or `"observer"` selects
    every port of that block, as `"plant:y"` selects one; the default auto mode shows every
    port of the plant and the controller, each wire once (the reference, the error, `d` and
    `n` come in through their inputs); signal names take paths (`plant/plant:y`), and a block
    inside a box is found by object too; labels and units are copied onto edge ports, colours
    follow roles; with no roles the plain default, a leaf keeping `("x", "u")`;
    `compute_trajectory(show=True)` and the planning and comparison plots use the same
    default. Open while building: how the auto mode drops duplicate wires, and whether a
    many-output plant (the racecar) needs a name filter.
  - **AC-6, the animation's rules:** resolved when animating; the camera comes from the one
    drawable block anywhere in the tree, else the drawable block inside `plant`, else an
    auto-fit view, and `scene_grid` and the follow frame from the same block; a compensator
    draws no skin inside a loop; the camera copied at composition time and `camera_priority`
    (never read) go.

  Done when `controller @ plant`, the same loop wired by hand with the role names, and
  `closed_loop` with sources give the same plots and camera, and a census of the loops (ids,
  edge ports with labels and units, roles) is byte-identical apart from the intended change.

  Related: S70 turns P10's refusals into `WiringError`. Also, later: `sensitivity(T)` reading
  the roles of one loop diagram instead of `plant=, controller=`.
- [ ] **follow-ups** (P4) (design: [estimation-and-state-feedback.md](estimation-and-state-feedback.md)):
  named input ports on the state-space base so observers and sensitivity blocks share one
  `f` (scan: analysis#13); the review of the `observer` role against the real blocks when
  the EKF lands (what else a filter gives, a covariance or an innovation; how plots compare
  the estimate with the plant's state; how Monte Carlo starts x̂0).

### Wave D — textbook code, minimal demos, consolidation

**Order:** the S69 follow-up now; the T rows' leftovers as picked; D1.1, D1.2, then D1.3
file by file; D2, D3, S67 and S68 as picked.

**T — the textbook pass.** Its style sheet is RULES §5 and §7.8; the recipe and the reference
are AGENTS'. The row below holds what the pass left, behaviour, backend or API items:

- [ ] **dynamics catalog** (T3): `manipulators/arms.py` (`from_manipulator` sets `_kin_arm`,
  `name`, `camera_scale` and `camera_target` on the instance from outside `__init__`;
  `link_lengths` probes with `hasattr`), `mass_spring_damper/linear.py` (`C` / `D`
  on `np`, so they do not trace — a JAX-safety fix; extend the both-backends test),
  `aerial/plane.py` (the 60-line pygame `__main__`, a demo in disguise, RULES 5.18).
  Also: `Manipulator` kinematics defaults (`forward_kinematics`, `J`) return zeros
  instead of raising, with `link_lengths` the base contract (scan: dynamics#7).

**D1 — demos to the rule** (RULES 6.1 / 6.10 / 6.11). The demo rows apply to the demos the
maintainer's pass keeps (§1.12), and to the tutorial notebooks.

- [ ] **Native reporting the demos hand-roll** (D1.1) (agent lane, plotting): an `Optimizer`
  convergence plot (`nonconvex_iterates.py`); two planners' trees or solutions side by side
  (`holonomic_robot_rrt_vs_rrt_star.py`); a `compute_rollout_batch` family plot;
  a 3-D phase plot (`lorenz_attractor.py`). Each one `plot_*` on the plotting contract
  (`renderer=`, `show=`, `ax=`, a `PlotResult`) or a `__str__`, with a test; DESIGN §7 lists
  them.
  Also: `print(controller)` shows the gains (scan: control#10);
  several trajectories on one phase plane and two fields on one grid surface (scan:
  examples#6). Also, planned with the evaluation record and not built: the
  `Evaluation` record's `plot_cost` / `plot_trajectories`, `Comparison.plot_cost`, and the
  per-trial `keys` for a replay.
- [ ] **The flatness ratchet** (D1.2) in `test_teaching_imports.py`: no top-level `def` or
  utility class in `examples/`, no notebook cell mixing an API
  call with matplotlib code; today's offenders allowlisted, the list shrinking with D1.3.
  Also: teaching code stops rebinding `sys` (scan: examples#7); one owner for the
  teaching-facade list the two teaching tests share (scan: tests-ci#7).
- [ ] **The sweep** (D1.3), one file per step, maintainer reviews each diff **[ask per file]**:
  the showcase (`tutorials/showcase_minilink.ipynb`, awaiting review), then the
  non-clean demos the pass keeps, then the tutorial notebooks. Done when the D1.2 allowlist is
  empty and the notebook checks pass.
  Also: the facade gaps the import allowlist records closed
  (`tests/unittest/teaching_import_allowlist.txt`; scan: examples#13).
- [ ] **The planning demos on the solution verbs** (D1.4) **[ask]**: the planning demos the
  pass keeps run on `problem.compare(...)` and the solution's plots (as
  `examples/pendulum_compare_planner.py` does), their hand-rolled comparisons replaced by `solution.plot_*` and `problem.compare(...)`.

**D2 — consolidation picks.** Nothing is removed without the maintainer's pick, and the picks
wait for his pass over the demos and features (§1.12):

- [ ] Where a plot function lives (the analysis and control modules, `graphical/`, planning's
  plotting modules, the RL planner): write the placement rule in DESIGN §7 first, then move
  `graphical/port_map.py` next to `control/` if agreed.
- [ ] The DESIGN research-lane trim (scan: docs-gov#10).
- [ ] The three catalog rows the dynamics scan names (scan: dynamics#13).
- [ ] One `ctl` for the model-based laws; `LookupPolicy` beside the other laws
  (scan: control#8, control#13).

**D3 — hardening rows** (research lane, small):

- [ ] RRT checks `X.contains(sample)` and the goal region without the time: a time-varying `X` or
  `Xf` is read at `t = 0` (`rrt.py`, `rrt_star.py`); the tree nodes need a time (the sum of the
  edge durations) and the checks pass it.
- [ ] `CostDensityField` / `WorkspaceField` export decision (with A3).
- [ ] **S43** Constructor-derived `camera_scale` hints (boat, steering, propulsion, plane,
  arms, rotating cart-poles) → auto-fit or params-derived; raw ground `CustomLine`s in catalog
  skins → `ground_line()`. Also: a renderer capability table with honest fallbacks (scan:
  graphics#7); the physics owns the drawn lengths (scan: dynamics#9).
- [ ] A tree search whose result is the root alone (the start already in the goal set, or a
  search that adds no edge) hands out an input with no channel
  (`Tree.extract_trajectory`'s `u` of shape `(0, 1)`), so `problem.evaluate(solution)` raises a
  `ValueError`: the root-only path holds the plant's nominal input (KNOWN_ISSUES, "A tree search that never
  leaves its root cannot be scored").
- [ ] **The basin plot on NumPy** (KNOWN_ISSUES, Tooling; agent lane): without JAX,
  `plot_region_of_attraction(..., basin=True)` runs 40 401 simulations state by state, about
  ten minutes. A coarser plane on NumPy, or one vectorized NumPy rollout over the plane. Its
  test draws a 15 × 15 plane meanwhile.
- [ ] **The plant's input in a continuous loop's record** (KNOWN_ISSUES, Simulation; agent
  lane): `record="all"` on `controller @ plant` keeps no `plant:u`, and
  `traj.of("plant").u` is empty, unlike the sampled loop. Done when the continuous run records
  the plant's input as the sampled one does, with a test on both.
- [ ] **Value iteration on JAX at each stage's time** (KNOWN_ISSUES, Planning; agent lane): the
  JAX engine builds its transition tables once at the final time, so a plant whose `f` reads
  `t` gives another cost-to-go than NumPy. Done when a time-varying plant's tables are built at
  each stage's time on JAX (or the JAX engine refuses it), with a NumPy-versus-JAX test on a
  forced pendulum.
- [ ] **Value iteration's nearest node on JAX** (KNOWN_ISSUES, Planning; agent lane): with
  `interpolation="nearest"` the JAX engine rounds an arrival halfway between two nodes
  away from zero, the NumPy grid to the even index. Done when both read the same node, with
  a NumPy-versus-JAX test on a grid that has such arrivals.
- [ ] **A recorded tick rollout of zero steps** (agent lane): `StepDiagramEvaluator.rollout`
  with `running_cost=`, `record=` and `n_steps=0` raises on NumPy and returns records of
  shape `(0, r)` on JAX, where its docstring says `(N + 1, r)`. No tool asks for zero
  steps. Done when both backends return `(1, r)` or both refuse.
- [ ] **The retired nouns in the evaluation files' docstrings** (agent lane): the functions
  renamed to `trajectory` and `evaluation` keep "run" and "score" in their docstrings and
  locals (`core/diagram.py`, `core/discrete/sampled_diagram.py`, `planning/results.py`,
  `comparison.py`, `evaluation.py`, `evaluator.py`, `core/facades/simulation.py`,
  `core/params.py`), and RULES 2.7's own rows use them. `test_vocabulary.py` locks nine old
  names, not the two words. Done when those texts read trajectory, trial and evaluation,
  and the lock is one check on the two words with an allowlist that only shrinks.
- [ ] **A hand-wired loop on a discretized plant** (KNOWN_ISSUES, Planning; agent lane):
  `problem.evaluate` refuses a `SampledDiagramSystem` around `discretize(plant, dt)` and
  advises `solver='rk4'`, which the plant already uses. Done when such a loop is scored (its
  stage cost carried by the discretized plant), or the message names what to change, with a
  test.
- [ ] **A cost's shape checked before its trace** (KNOWN_ISSUES, Planning; agent lane): a
  `g` returning shape `(1,)` is reported on JAX as "not JAX-traceable" and on NumPy by NumPy's
  scalar-conversion error. Done when both backends refuse a non-scalar `g` or `h` with a
  message naming the shape, with a test.
- [ ] RRT* tracks goal nodes incrementally; the transcriptions lower the state set
  member-wise (scan: planning#6, planning#12).
- [ ] **Third-round notes from the 2026-09-23 fix reviews** (small, or design questions;
  details in the 2026-09-22 improvement suggestions §2.4, in git history): the sampled `@` copy of a one-block
  plant diagram drops a diagram-level function output port; an explicit `backend='jax'` on a
  NumPy-only set or cost raises a raw trace error; a raising params setter can leave a diagram
  half-updated;
  assigning into `q.labels[i]` in place no longer sticks; the gravity hook's signature is
  read on every call; the collocation demo's SLSQP fallback is not run in CI (its manifest
  entry still requires Ipopt).

**S67–S69 — one plot vocabulary, contracts as tests, students' laptops**:

- [ ] **One plot vocabulary** (S67) (scan: graphics#0, graphics#4, graphics#5, graphics#6,
  graphics#8, graphics#9, analysis#9, analysis#10): the keywords, the records
  and the show step are the plotting contract's (DESIGN §7). Left: the renderers silent (RULES
  4.6: `animation/renderers/meshcat_renderer.py` still prints in Colab and on a static frame);
  a warning when the phase plane falls back on its ±10 window
  (`phase_plane/phase_plane.py`). Done when both have a test.
- [ ] **Plotly on a hand-built figure** (agent lane, plotting;
  `graphical/figure_renderers/plotly.py`; from the plotting contract's review): matplotlib
  is the reference and Plotly draws as closely as it can (DESIGN §7); Plotly stays (the
  maintainer, 2026-11-24), so these are open: on a `FigureSpec` assembled by hand the colour
  bars of a multi-panel grid overlap, `share_x` does not hold across columns, a 3-D panel
  ignores its limits, and a `Note` in a 3-D panel is not drawn.
- [ ] **The plot builders written twice** (agent lane, plotting; behaviour-preserving, a
  seeded figure baseline first): the heatmap panel and the 3-D surface of a cost-to-go are
  built in `planning/plotting.py` (`cost_to_go_panel`, `cost_to_go_surface`) and again in
  `planning/dynamic_programming/plotting.py` (`field_figure`, `value_surface_figure`);
  `plot_field` there has one caller and re-lists its thirteen keywords; and the function
  `plot_control_law` is defined three times (`planning/plotting.py`, the DP plotting module,
  `graphical/port_map.py`). One builder, and the pass-through inlined.
- [ ] **One closing sentence on every plot's docstring** (agent lane, plotting): `draw`'s
  docstring states `renderer`, `show`, `ax` and `.save(file_name)` once, and the plots that
  explain them point to it; the student's main verbs (`plot_trajectory`, `plot_bode`, the
  other facades) say nothing of them. Done when each public `plot_*` closes on the same
  sentence pointing to `draw`.
- [ ] **The Plotly live signal plot and the one show step** (agent lane, plotting;
  `minilink/graphical/signals/plotly_backend.py`): it decides where it shows on its own
  (`open_plotly_signal_plot`, its local page), outside `resolve_show`. Done when it shows
  through the resolver, or DESIGN §7 names it as a live session's exception, with its row in
  `test_show.py`.
- [ ] **A dot in a saved figure's name** (agent lane, plotting;
  `graphical/common/plot_result.py`): `PlotResult.save("name_0.5")` reads `.5` as the format
  and is refused. Done when a suffix that is no known format is part of the name (a `.png`
  written), with a test.
- [ ] **Unshown matplotlib figures stay open in a script** (agent lane, plotting): each
  `plot_*(show=False)` leaves its figure in pyplot's registry (two calls, two open figures),
  and the record has no close step. Done when the record releases its figure (a close step, or
  closed once saved), stated with DESIGN §7's show rules, and a long script raises no "too many
  figures" warning.
- [ ] **Contracts as tests** (S68) (RULES 6.12; scan: tests-ci#3, tests-ci#5, tests-ci#9,
  tests-ci#10, tests-ci#11, tests-ci#14, docs-gov#1, docs-gov#2, examples#8, control#11,
  planning#10, dynamics#11): the TODO rows and the plan docs agree, and no plan doc numbers
  its steps with a bare workboard-style id (scan: docs-gov#3); the CI regression flags agree
  across `test.yml`, `tests/run/_common.py` and the tests/README Agent table (scan:
  tests-ci#4); the subprocess demo-check tests behind a marker; wall-clock claims out of
  unit tests; unit tests stop importing
  `benchmarks/systems`; one both-backends test
  over every control law, the catalog with perturbed `params`, and the `params.sets`
  scoring parity.
- [ ] **follow-up** (S69): the `laptops` job (Windows and macOS legs, `test.yml`) runs on pull
  requests into `main`, on demand and nightly; confirm one green run of it.

---

## 4. Features on the core

Features built on the finished core, not intertwined with it. None carries a release: each
lands when the maintainer picks it (§1's plan: features land now, the clean-up paused); the rows are independent and run in any order. A row that reads a core
pillar names it.

- [ ] **The realtime runner on the pure blocks**: game mode and hardware in
  the loop re-based on the sampled loop's blocks (`update`, the port functions, `step`), pacing the
  ticks on the wall clock and reading the keyboard or the device between them; the step diagram its
  test oracle at the ticks; the GRO501 game demos re-pinned once. Reads core §5. Done when every
  realtime demo runs the same blocks the judge scores and matches the scan at the ticks.

- [ ] **Identification and experiment design** (C4) (its design states which fitting route it takes and
  flags it for the behavior-cloning decision): identification is the cost's program export
  (`J.program(wrt=["plant.…"])` and the `Optimizer`) with a data-mismatch cost (`identification/fitting.py` on `rollout_batch`; physical params and NN
  weights are one verb), its first data consumer; experiment-design
  helpers (the PRBS / chirp inputs would live in `blocks/sources.py`).
  Also: the simulated `Trajectory` logs `dx` and `y`, so an equation-error fit has its data
  (scan: analysis#14).
- [ ] **LQGPlanner** **[ask — planner API]**: `LQGPlanner(problem)` on a
  `PlanningProblem` stochastic by its parts, with a `QuadraticCost` and noise source blocks
  on `d` / `n`, beside
  `LQRPlanner`: the controller is the `lqg` box, the record holds `K`, `L`, both Riccati matrices
  and the poles, the cost-to-go the certainty-equivalent form; `Q_n = B_w W B_wᵀ`,
  `R_n = D_v V D_vᵀ` from `linearize_matrices(sys, wrt="d")` / `wrt="n"` and the blocks'
  `psd`. Design: [estimation-and-state-feedback.md](estimation-and-state-feedback.md) §5.

- [ ] **Plans as policies: the faces and the MPC protocol** (`PP-7` to `PP-9`; ruled,
  design [plans-as-policies.md](plans-as-policies.md), the contracts of its first two changes
  DESIGN §4 "Fields" and §6): additive, no name breaks. Done when the MPC and the
  follower read the state for a feedback face (`pv.feedback`), the open-loop loops
  byte-identical (`bicycle_mpc_dual_rate.py`, `test_mpc.py`, `test_v03_core.py`, the MPC parity
  benchmark); `pv.solution(pv.solve(p)[0])` equals `planner.solve()` on the fields of the plan's
  §6 for LQR and value iteration, both modes, NumPy and JAX; `test_no_recompile.py` covers the
  two faces; LQR and value iteration close in the dual-rate loop (and the MPC loop where `z` fits
  a tick); DESIGN §6 carries the contract and the plan doc is deleted.
- [ ] **The rest of the field object** **[ask — core]** (A1): tabular RL's `Q` as a
  `GridField` over
  the joint levels of `(x, u)`, with `min_over_u()` the `J` field and `greedy()` the
  `LookupPolicy` (ruled 2026-11-06, [plans-as-policies.md](plans-as-policies.md) §7), and
  tabular RL's `cost_to_go` on it; `CallableField` (RL critics); `LinearApproximator`
  as a field; `lqr_finite_horizon`
  handing out `QuadraticField(x̄, S, t)` beside its controller (scan: planning#4). Done when
  the DP
  baselines `cmp` and `test_planning_solution.py`, `test_rl_tabular.py` and
  `test_rl_planner.py` pass.

- [ ] **The workbench's prototype on minilink's own input sets** (workbench side, not from a
  minilink session): `InputSet.__and__` and `IntersectionInputSet` are in `dev` (DESIGN §4,
  "Sets"), with `OutputField`, `least_margins`, `resample` and every bicycle's `x` port, so
  the workbench's copy of them can be deleted and the
  prototype import minilink instead (`least_margins`, `OutputField`, `resample`,
  `from_waypoints`, `&` on its input sets, `DrivetrainBicycle`). Done when the prototype imports
  minilink and its local copy is gone.

**Large diagrams.** What a large hybrid loop wired by port name asks of the library: blocks
on several clocks, signals as wide as a map, a controller that reads what other blocks
compute. The wiring itself needs nothing new (`autowire().expose(...)`, `diagram.of(path)`
and `SumCost.of(name=...)` cover it); these rows are what is missing. Order: the two
agent-managed rows that touch no public name first (the MPC's one walk, the wide-output
warning); then the block's drawing; the rows marked **[ask]** each after its ruling, the
parameter port before the path-tracking laws take the plant (§2), which reads it.

- [ ] **A parameter read from a port** (ruled 2026-12-15: a wrapping block) (in review, branch `dev-perception`):
  `block.param_ports({leaf: port})` returns a view of the block that reads those leaves of
  its `params` from input ports, the source untouched, as `block % dt` returns a view on a
  clock; it is the MPC's `inputs=` made general. A static source gives a static view, a
  source with a flow a dynamic one. Three limits in its docstring: a number read at
  construction does not follow its port; the equations carry no term in the port's rate;
  a planner's model takes its varying numbers through the MPC's `inputs=`. Done when a
  path-tracking law reads its path from a port without a subclass, and a test compares it
  with the law built on that path.
- [ ] **A steady motion of a plant** (ruled 2026-12-15: a tool of `analysis`, no method on
  the blocks yet) (in review, branch `dev-perception`): `find_steady_motion(sys, x_guess, u_guess, zero=, free=)` beside
  `find_equilibrium`, returning `(x, u)`: the rates named in `zero` vanish, the states and
  inputs named in `free` are solved for, the rest held at the guesses. `find_equilibrium`
  asks `f = 0` on every state, so a car cruising or an aircraft in level flight, whose
  position keeps moving, has no answer there. Done when a test finds the drivetrain
  bicycle's cruise at a speed, and the fixed point of a pendulum comes out of the same
  call.
- [ ] **A loop closed on blocks with named ports** **[ask — core]**: the open question
  "`controller @ plant` on blocks with named ports" in [QUESTIONS.md](../dev/QUESTIONS.md).
  Ruled out (2026-12-15): `@` matching every port by name. To investigate:
  `closed_loop(controller, plant, ...)` with the signals to wire named. Done when its
  options are written, one is ruled, and a test closes a two-input plant under a clock.
- [ ] **A constant source with its value** (go, 2026-12-15; in review, branch
  `dev-perception`): `Source(value=0.9, port="r")`, the size read from the value; the size
  stays the first argument (`Source(2)`, zeros), so no call changes.
- [ ] **A tabulated signed distance as a shape** (go, 2026-12-15; a new public name,
  `GridShape`) (in review, branch `dev-perception`): a `Shape` whose `sdf` reads a table of distances at cell centres bilinearly,
  its table, corner and cell size numbers in `params`, so a map, a costmap or a learned
  distance is an obstacle a `Scene` takes and a plan's cost differentiates. In
  `core/geometry/shapes.py`, world-aligned (no rotation until a use asks for one). Options:
  the value outside the table a parameter (free space by default), or the edge's value held.
  Done when a disc's table matches the disc's own distance within a cell and its gradient
  traces under JAX. Taken: the value outside the table is a parameter, free space by
  default. Left: its drawing (`plot_scene` and the scene's overlay refuse a shape they do
  not know).
- [ ] **A block's own drawing over a sampled loop's run** (in review, branch `dev-perception`): a sampled loop animates its plant
  only, so any other block with a `get_dynamic_geometry` needs an overlay written by hand
  that rebuilds the block's input along the run. One overlay for any block of a loop
  (`graphical/`); the MPC's plan and fan overlays are the same pattern and
  could be written on it. Built as `BlockOverlay(block, t, u, x=None)`, on the signals the
  caller names: a sampled loop's run records outputs and the plant's input, not another
  block's input, so the block is not found by its path. The input found through the loop's
  wiring is the sampled loop's own `animate` (in review, branch
  `dev-perception`), which draws every block that draws from what the run holds, no
  controller evaluated. Left: a drawing block with states of its own (a run names the plant's
  state slice alone), and a static block's unrecorded output, which is not computed again. Done when a static block's drawing follows the run in an
  animation test, headless.
- [ ] **A block found by its id in a nested diagram** (ruled 2026-12-15; in review, branch
  `dev-perception`): `diagram.of("mpc")` takes an id alone when one block inside carries it,
  refused with the paths when several do; a path crosses a diagram on a clock. Left: the
  same for a run (`traj.of("mpc")`) and for a recorded signal's name.
- [ ] **The MPC binds its leaves in one walk** (in review, branch `dev-perception`): `bound_tree` calls `with_leaf` once per bound
  leaf, each a rebuild of the whole tree: about seven rebuilds per tick and 13 % of an MPPI
  loop's wall time (cProfile, warm, one run, an Apple laptop). One walk that replaces every
  bound leaf. No public change. Done when the MPC and MPPI baselines `cmp` and the share is
  measured again.
- [ ] **`expose(..., autowire=True)`** (ruled 2026-12-15: the warning stays; in review,
  branch `dev-perception`): `expose` is
  called "once the box is wired", and `autowire` warns about every input it leaves open,
  which are the ones `expose` then puts on the edge, so a group built right always warns.
  `expose(..., autowire=True)` wires by name first and warns only on an input neither wired
  nor exposed; `autowire()` alone keeps its warning. Done when a group built in that one call
  is silent, and a misspelt port still warns.
- [ ] **A warning when a clocked block holds a wide output** (in review, branch `dev-perception`): a block on a clock slower than
  the loop's base tick holds its outputs as state, so a wide one (a map, an image) is
  carried and recorded at every sample, gigabytes over a run, without a word. Warn once at
  compile above a size, naming the block and the remedy
  (no clock of its own: a static block is read at its reader's ticks).
- [ ] **Overlay lines at the scene's scale** (go, 2026-12-15; in review, branch
  `dev-perception`): Meshcat draws a line as a ribbon of 1.6 cm per unit of `linewidth`, a
  hairline on a scene tens of metres wide. One factor, `line_scale=`, on every line of the
  MPC's overlays, the corridor and the sampled futures; `horizon_linewidth=` stays.
- [ ] **A page on building a large diagram** **[maintainer]** (a new page under `docs/`):
  blocks with named ports, `autowire().expose(...)`, `diagram.of(path)`, named cost terms
  (`SumCost.of(rocks=...)`) so a leaf's path survives a reordering, binding a plan's leaves
  to ports, what a run records.

**Workspace geometry.** Design: [geometry-module.md](geometry-module.md). Baselines first, as
each plan states.

- [ ] **Workspace geometry** (A3) **[ask — core]**: the rest of geometry-module.md's steps
  (`core/geometry/` holds the shapes and the paths, and the path-tracking laws read a path).
  Left: the track, the scene, the probes, `mount`, the spatial fields, the
  overlays under `graphical/` with lazy methods on `Scene` / `Track`; `planning.spatial`
  deleted in the same change as its call sites; the path-tracking laws take a `Track` once it
  moves. Done when the two UdeS racecar demos and the RRT forest demo
  use the catalog, `control` imports geometry with no planning import, and the suite is
  green. Glyph rename stays S30.
  Also: `Shape` unions flatten like `IntersectionSet` and `SumCost` (scan: core#6);
  the path-tracking laws size their measurement from the vehicle, not `state_dim=9` (scan: control#9);
  retarget `planning/trajectory_optimization/mpc/viz.py`'s `TrackCorridorOverlay` import in the change that deletes
  `planning.spatial.overlays` (scan: control#12).

**On the spine.**

- [ ] **The path-integral planner (MPPI), the rest** (S72) (contract: DESIGN §4, "Path integral
  control"; `planning/trajectory_optimization/path_integral.py`). Rest: MP-3 the stochastic
  branch: each control sample scored over
  `M = n_plant_samples` plant draws (the tree's laws and the sources' seeds, by path from one
  key; the start stays the bound `x0`), its score the mean of the `M` for `"expectation"`
  or their CVaR for `"worst_case"` (`problem.criterion`), one `vmap` over the `K × M` axis;
  `M = 1` by default, the docstring stating its bias (the softmin rewards a lucky plant
  draw as much as a good input); a deterministic problem ignores `M`, byte-identical. Today a
  stochastic problem plans on its nominal with the deterministic planner's warning; the fan of an offline solve as
  `solution.plot_samples()`, on the plotting contract (the closed loop's fans exist:
  `mpc_sampled_futures`, `mpc_animation_overlays(samples=)`, `plot_sampled_futures`); MP-6
  (the `loop` backend, DESIGN §6) with V3.
- [ ] **RL follow-ups** (C5):
  - [ ] **SAC actor step** (S50) **[ask]**: pre-update critic (today, kept for bit-identity) or
    updated critic (SB3, CleanRL). One line in `algorithms/sac.py`; re-measure
    `pendulum_ppo.py` if changed.
  - [ ] **Policy iteration on the grid** (S51) (course ch. 12) as a `DynamicProgrammingPlanner`
    mode or sibling. **[ask — planner API]**
  - [ ] **Deep Q-learning** (S52) (course ch. 17): a discrete-action head over the grid's input
    levels, `QFunction` with replay and a target network. Research lane first.
  - [ ] **Approximate dynamic programming** on `dynamic_programming/approximation.py` (fitted
    value iteration); design first, it touches the planner API. **[ask]**
- [ ] **A user's own optimizer adapter**: `Optimizer(method=)` accepts an `OptimizerBackend`
  instance beside the names of the method table, so an external solver plugs in without
  editing the table. Done when a test solves a program through an adapter the test defines.
- [ ] **The stochastic backup in value iteration**: an expectation over a disturbance,
  `J(x) = min_u E_w[c(x, u, w) + γ J(x⁺(x, u, w))]`, as the course notes teach. Done when the
  loop engine, the reference, writes it first, the table engines agree with it, and a
  zero-variance law gives the deterministic backup.
- [ ] **One episode rule** **[ask]**: `Sys2Gym` the stateful face of `RolloutEnvironment`,
  `ProblemEnv` and `termination_is_reached` removed, and MPPI's own discounted episode scan
  folded in. Waits for the teaching repository's decision on its Stable-Baselines3 notebooks.
  Today `ProblemEnv` ignores parameter laws, disturbances and input-set failures. Done when
  the RL environment, the Gym bridge and MPPI read one episode rule, a policy's return
  agreeing across them (with the row below).
- [ ] **The Gymnasium view on the step problem's equations** (from the v0.3 run): `Sys2Gym`
  steps the step problem's own equations (`transition`, its failure rule and cost bound) in
  place of its own compiled step, its reward the RL environment's. Moves the GRO860 Gymnasium notebooks' numbers
  once **[ask — student-facing]**. Done when one policy's return from `Sys2Gym` and from the RL
  environment agree.
- [ ] **General serial chain** (C6) **[ask — core]**: one mechanism description (DH table or
  URDF: geometry, inertia, topology) feeding RNEA / ABA beyond the UR5, the shared serial-chain
  stack, ABA on the other RNEA arms, the symbolic path reading the same description; the GMC714
  arm topic's modelling rung. Design first (the July 2026 articulated-mechanism draft is in git
  history; it is re-planned here, no separate `KinematicModel` delegate: its one mechanism description is the robot's home for its
  frames, feeding the dynamics, the kinematics and the drawing's poses, a preliminary
  choice). Useful to GMC714, not required: the labs need no second arm description
  (`ThreeLinkManipulator` and the UR5 cover them). Done when a second arm runs on the shared
  stack with the catalog both-backends test. The symbolic path starts from the symbolic mechanics
  package archived in the workbench, moved onto the shared description.
- **The former wave G rows** (moved from v0.3; none is needed by GMC714):
  - [ ] **Pyro parity** (C1) — [pyro-port-remaining.md](pyro-port-remaining.md), re-audited
    2026-12-04. The library side is decided: every missing piece is a row of this section
    (S77, S78, S79, S80, S81) or a recorded non-goal. Porting examples is teaching work, not a
    minilink task (the maintainer, 2026-12-04): the leftover GMC714 refresh is the doc's §6.
    What is left here: the pyro → minilink migration guide in README from the doc's library
    table **[ask]** for the README.
  - [ ] **Polynomial trajectory generation** (S77), ruled 2026-12-04 (option A): one function
    in `planning/trajectory_generation.py`, `polynomial_trajectory(start, end, tf, *, order,
    minimize, waypoints=None, t_waypoints=None)`, every axis a row, returning a `Trajectory`
    whose signals are the derivatives up to the highest asked (position to snap); the
    polynomial `p` minimizes `pᵀ Q p` (the integral of the squared `minimize`-th derivative)
    subject to the boundary and waypoint-continuity conditions `A p = b`, solved as one KKT
    linear system. It ports pyro's `SingleAxisPolynomialTrajectoryGenerator` and
    `MultiPointSingleAxisPolynomialTrajectoryGenerator` (`pyro/planning/trajectorygeneration.py`)
    as one function; the flat map (output to `x`, `u`) stays in the caller, written by hand. Not
    a planner, not a method on the catalog plants. With it, on the maintainer's request, a
    differential-flatness notebook in the teaching repository (`trajectory_optimization/`):
    min-snap on the drone's position, its angle and thrusts from the flat map, the thrusts
    checked by an open-loop run and an LQR-tracked one. Done when the function passes its unit
    tests on both backends (a rest-to-rest min-jerk quintic against its closed form, a waypoint
    case continuous to the minimized order) and the notebook runs in the teaching repository's
    CI.
  - [ ] **The plan's acceleration in model-based tracking** (S78): `ComputedTorque` and
    `SlidingMode` tracking a plan set `q̈_d = 0`, where the textbook law (the robotics notes,
    arm control II) feeds it forward, `q̈ = q̈_d + K_p e + K_d ė`. Direction ruled 2026-12-04:
    the reference carries `q̈_d`. The details (the port, the default, the three teaching
    pendulum scripts that feed `[q_d; q̇_d]`) are decided when it is built. Unblocks 7 pyro
    examples ([pyro-port-remaining.md](pyro-port-remaining.md) §1).
  - [ ] **Dynamic programming honours the terminal set** (S79): `DynamicProgrammingPlanner`
    ignores `problem.Xf`, the terminal constraint `x(tf) ∈ Xf`. Direction ruled 2026-12-04: the
    planner reads it as the terminal cost `J_N(x) = 0` on `Xf`, `+∞` off it, so a problem with a
    zero cost and a target set gives the backward reachable set (pyro's `Reachability` cost,
    with no new name). The details are decided when it is built. Done when the pendulum
    reachability demo (pyro's `pendulum_reachability.py`) runs on it.
  - [ ] **The constant-speed kinematic car** (S80), ruled 2026-12-04: a catalog plant beside
    `KinematicBicycle`, state `[x, y, θ]`, the steering its one input, the speed a parameter
    (from the workbench copy). The GMC714
    lateral-control lab writes its law on a single-input plant. Done when the GMC714
    lateral scripts of the workbench run on it.
  - [ ] **The plane's lift curve** (S81), ruled 2026-12-04: `Plane2D.plot_lift_curve()`, the
    lift coefficient `C_l(α)` against the angle of attack from the plant's own `Cl`, on the one
    plotting contract. The details are decided when it is built. Done when pyro's
    `plane_cobra.py`, ported, shows the stall with it.
  - [ ] **Modelling ladder** (C2): manipulators + the four-rung vehicle ladder as a
    tutorial lesson (not a GMC714 lab); robotic PID wrappers (`JointPD`, `EndEffectorPD` twins).
    Also: one constructor contract for the robotic laws (scan: control#6).
  - [ ] **Blocks** (C3): `Ramp` / `Chirp` / `Delay` / `Switch` (scan: graphics#11).
  - [ ] **Catalog hygiene** (S64) **[ask — catalog]** (scan: dynamics#0, dynamics#1,
    dynamics#2, dynamics#3, dynamics#4, dynamics#6, dynamics#8): output ports that are
    the state or a slice of it read labels and units from the state (the 56 copy lines go);
    one port layout across the bicycle rungs; one owner for the wheelbase; the hidden `0.01`
    damping in `Drone2D.d` and `Rocket.d` named; `VanDerPol` with a real input or none;
    constructor hygiene in the pendulum and mass-spring-damper families. With it, the
    parameter keys by the maintainer's ruling 6a (2026-11-10, judgment, not a hard rule): a
    single textbook letter where it is clear in context (`m`, `l`, `k`, `d`), capitals for
    matrices only, a word when one letter is not enough (`CdA`) or clashes with a core name
    (`gravity`, `g` being the running cost), one spelling per quantity across the catalog, and
    the constructor keyword writes the same key. Today mass is `"mass"` on 14 plants and `"m"`
    on 2; damping `b`, `d`, `damping`, `damping_coef`; drag `cda`, `cdA`, `CdA`.
- [ ] **Traceable linear analysis** (S73) **[idea to review — ask — core]**, proposed by the
  maintainer, not scheduled: `poles`, `frequency_response` and `margins` in
  `analysis/linear.py` through the array module, so the sensitivity of closed-loop poles,
  damping ratios, Bode magnitude and phase, and gain and phase margins to any plant or
  controller param is `jax.grad` of the existing verbs on `jacobian("f", "params")`. The
  math lines stay the textbook ones (`C (jωI − A)⁻¹ B + D` as one batched solve instead of
  the Python loop; eigenvalues through `xp.linalg.eigvals`, whose derivative is the classical
  `vᴴ (∂A/∂p) u / (vᴴ u)` sensitivity). Brent's method on the crossovers becomes a fixed number
  of Newton steps from the grid bracket, so the crossover frequency carries the
  implicit-function derivative. Zeros stay NumPy (a generalized eigenproblem JAX lacks; the
  companion-matrix route for `D = 0` is a later step); root-locus branch matching stays NumPy
  (a plotting concern); the root locus generalizes to any parameter (`root_locus(wrt="m")`).
  Documented non-differentiable spots: repeated poles, the switch of the minimum margin
  between crossovers; JAX's nonsymmetric eigensolver is CPU-only. Recommendation from an
  architectural review: alongside crossover `margins`, expose the maximum
  sensitivity peaks $M_s = \max_\omega |S(j\omega)|$ and $M_t = \max_\omega |T(j\omega)|$
  (and their smooth `logsumexp` surrogates over $\omega$) as traceable metrics on
  `sensitivity` / `complementary_sensitivity`, providing a smooth, crossover-free robustness
  bound for NLP gain tuning. Independent of the cost's program export (needs
  only the jacobian), self-contained for a cloud agent. Done when `jax.grad` of the phase
  margin and of each closed-loop pole of `PID() @ Pendulum()` with respect to a gain and to
  the mass matches a central difference, and the NumPy callers see no change.
- [ ] **Native solvers beyond the proof of concept** **[ask — core]** (the proof of concept is
  the fixed-`K` native solver, `n_iterations=K`): native solvers as pure laws
  beside the wrapped ones, program categories, fully traced JAX solves (NS-2's tolerance form,
  NS-3 implicit differentiation, NS-4 least squares, NS-6 the augmented Lagrangian, NS-7 the
  stochastic category); long term, convergence analysed as stability (NS-5's lesson on
  `optimizer.as_step_system()`) — [native-optimizers.md](native-optimizers.md) (its shape a
  choice; §4).

---

## 5. v0.9 freeze candidate and v1.0

[ROADMAP §3](../dev/ROADMAP.md#3-releases): v1.0 is a stable API, frozen under the deprecation policy. The foundation rows are design conversations before code.

**Order:** the foundations (S27, S44, S30, V3) before the trust contract; the v1.0 rows last.

### v0.9 — what could still break a name

- [ ] **Where the projects live, and the examples tree** (K5) **[ask — student-facing]**
  The target tree is agreed (repository-structure.md §4.1, 2026-11-26): `tutorials/` at the
  top level, `examples/` the showcase plus `game_mode/`, `benchmarks/` split into
  `automatic/` and `manual/`. No `advanced/` folder: the examples outside the showcase go to the
  teaching repository as notebooks (ruled 2026-11-26). The holding folder `triage/` is emptied (§4.3
  there): `examples/` holds the kept set and `tutorials/` the 18 notebooks. Open: the
  notebooks that remain (§4.4 there). The course material is ruled and moved (§1 there:
  the `alx87grd/teaching` repository, by topic, one list per course). Done when the tree is
  in place and the open points are ruled.
- [ ] **The teaching repository's checks, the rest** (has the go; branch `dev-alex` there).
  The notebook runner follows the Gymnasium and Stable-Baselines3 notebooks of
  `reinforcement_learning/`, and `tests/run_scripts.py` runs every script
  headless in CI (48 pass on minilink `dev-alex`, the long ones marked in `tests/scripts.json`).
  Left: the Colab badges of the three moved notebooks, which name their old path on `main` and
  move when the folder does; the linter, which the repository does not configure and CI does
  not run (most of what it reports is in notebook cells, the maintainer's). No file is renamed
  or moved (the row below).
- [ ] **S27** Diffrax as an optional JAX solver backend, beside the step model's integrators,
  only if a benchmark asks for it, an optional extra (`solver="diffrax"`), never required (a choice)
  (`core/compile/evaluators/stepping.py`).
- [ ] **S44** A single posed-geometry hook so "two functions" (`f` + drawing) is literal;
  today `tf` + skin. Designed with C6's mechanism description, so a robot's drawing reads the
  same frames.
- [ ] **S30** Rename the graphical `Sphere` / `Box` glyphs to `SphereGlyph` / `BoxGlyph`, so no
  two importable public types share a name with the geometry solids. **[ask — public
  names]**
- [ ] **The frozen surface** (V3) **[ask — public names]**: list the names the v1.0 freeze
  covers, drawn from one rule (a choice): a name joins the freeze
  when it has its teaching demo, its test, and has gone through one release unchanged. `StepSystem`, `StepDiagramSystem`, `UnitDelay` (blocks facade), `ModelPredictiveController`
  (control facade) and the spatial names A3 moves to `core/geometry/` (provisional teaching
  names, DESIGN §2) join it or move behind a visibly provisional name. Done when the
  teaching-surface registry (`tests/unittest/test_teaching_surface.py`) marks each name
  frozen or provisional and the API site shows the mark. With it, the v0.9 name pass: the
  compiled-model classes renamed `Compiled…` (deferred by v0.3's names sweep).

### v0.9 — the trust contract

- [ ] **Deprecation policy** (V4) **[ask]** (open: the shim below was not adopted; no alias meanwhile). The proposal was: from v1.0, a teaching-surface removal or rename
  ships one minor release as a `DeprecationWarning` shim (RULES "no deprecated aliases" is
  amended for v1.0 on). A snapshot of the export list is a test; changing it fails until the
  snapshot and the CHANGELOG line move together. Done when RULES, DESIGN §2 and the
  snapshot test agree.
  The pending renames landed before the freeze (the vocabulary sweeps, 2026-11-04); the policy is for
  the names changed after v1.0, and is open (QUESTIONS).
- [ ] **`CHANGELOG.md`** (V5): the file exists, one entry per release, written with the change
  it describes; no back-fill before `0.4.0`.
  Done when `publish.yml` refuses a tag without its CHANGELOG heading.
- [ ] **The pinned Colab cell** (V6) **[ask — student-facing]**: README leads with
  `pip install minilink` and recommends conda from `environment.yml` for Graphviz and Ipopt, one `full` extra beside it (one install story). What remains: the Colab setup cell
  clones a pinned release (`git clone --depth 1 -b vX.Y`, the notebooks' relative
  imports of the examples tree keep working) instead of `git clone main`;
  `COLAB_CLONE` in `tests/unittest/test_repo_contract.py` follows.
  The form of the pin is [repository-structure.md](repository-structure.md) §3; the teaching
  repository sets its own with its `tests/set_minilink.py`.
  Done when every notebook carries the pinned cell and runs in Colab.
- [ ] **`MinilinkError` family** (S70): `WiringError(ValueError)`,
  `ShapeError(ValueError)`, `SolverError(RuntimeError)`, subclassing what is raised today (no caller breaks);
  the wiring-time checks and P10's refusals raise them. Done when the wiring and compile
  paths of `core/` raise only the family.

### v0.9 — estimation and the first plants

- [ ] **Estimation follow-ups** after P4, each in the slot
  [estimation-and-state-feedback.md](estimation-and-state-feedback.md) §6 names: the
  finite-horizon filter (`kalman_finite_horizon` → a time-varying observer, the dual of
  `lqr_finite_horizon`, the forward sweep on the dual pair with `riccati_step`); the
  linearized Kalman filter along a trajectory (`trajectory_kalman` → `TrajectoryObserver`,
  the dual of `lqr_trajectory`); the extended Kalman filter (`ExtendedKalmanFilter(model, Q_n,
  R_n, x0, P0)`, `P` a state, Jacobians taken on the model's `f`, `h` inside its own `f`);
  the sampled filters (unscented, discrete Kalman, particle) on the sampled loop; the
  `EstimationProblem` / `EstimationSolution` and the `*Estimator` tools (§5 of the plan);
  online parameter estimators (recursive least squares, gradient laws) under a role of their
  own. Each revisits the observer conventions of
  the P4 row (§3).
- [ ] **The classic first plants** (S71): DC motor, tank / thermal first-order-plus-delay
  process, ball and beam, differential drive, 3-D quadrotor, each with `tf`, a skin and the
  catalog both-backends contract test; LQI beside the `N` matrix. Done when each has a
  one-line demo.
- C4 (identification, experiment design) is a §4 row, as the cost's program export with
  a data cost.

### v0.9 — the reference site

- [ ] **The docs site as a guide** (V7): myst-nb (or nbsphinx) renders `tutorials/`
  from stored outputs; a plant gallery (one image per catalog plant from
  `docs/make_assets.py`); a concept page (System, composition, tools as verbs). Done when
  the Sphinx `-W` build on `docs.yml` publishes all three.

### v1.0 — a stable API

- [ ] **Textbook-validation suite** (V8): `tests/unittest/test_textbook_examples.py`, worked
  examples from Dorf & Bishop, Ogata, Franklin–Powell asserted numerically (margins, step
  specifications, root locus, LQR and Kalman gains), each citing its example number. Done when the README links it as the correctness evidence.
- [ ] **The public face** (V10) **[ask]**: the README opens on a teaching quickstart; TRL,
  lanes, wave and step ids leave README; `CONTRIBUTING.md`, issue
  templates, a code of conduct (the governance docs live under `docs/dev/`).
- [ ] **V2** Zenodo archive and a citable DOI (`CITATION.cff`), now (the maintainer links
  the repository on Zenodo once; each release then gets a DOI); the JOSS entry and the RULES 6.9
  carve-out for its state-of-the-field section, decided after v1.0.
- [ ] **Realtime architectural review** **[ask — core]**: `RealtimeSimulator` and the pygame
  I/O (`simulation/realtime/simulator.py`, `io.py`, each marked `TODO: User Architectural
  Review`) reviewed before the freeze; the band joins the V3 surface or stays provisional.
  Done when both markers are gone.

### After v1.0 — 1.x features, additive

- [ ] **S36** iLQR planner from parts (`jacfwd` of `ev.f`; idea, research lane).
- [ ] **Behavior-cloning pipeline** **[ask]**: a game mode on `RealtimeSimulator` that records
  human demonstrations (keyboard or joystick driving the plant live) as trajectory datasets; a
  planner that fits a policy to them (imitation beside the RL planner, `NeuralPolicy`
  as its output); the cloned controller closed on the plant and compared against the
  demonstrator. Its first scenes are realtime games written for it (pyro's are not ported).
  How fitting enters the API is decided here (a choice): the
  program export with a data-mismatch cost (a dataset as `Trajectory`s, no new verb), or a `fit`
  verb beside `solve` with a dataset noun. Why it is a choice: the differentiable path is built
  on a rollout cost, and behavior cloning's loss (like equation-error identification's) is
  supervised on recorded states, with no rollout; the dataset is a batch of `Trajectory`s with
  padding masks (the scoring kernel's alive mask almost provides it), recorded at the step
  model's rate with its input hold, and logging `y` (real demonstrations observe outputs).
  Identification (C4) flags its route for it. A first demo free of hardware: distil MPC or MPPI
  into a neural policy, a library controller as the teacher (a pointer).

---

## 6. Ideas

One line each; open a plan doc only when a design needs a writeup.

- **Automatic scaling in trajectory optimization**: an option of the transcription that scales each state and input to order one (from the bounds, the nominal values or the guess) before the solver sees it, and scales the plan back. A plant whose input is in watts beside one in radians is otherwise rescaled by hand, in a subclass with scaled units and a gain on each side of the controller.
- **The MPC's command on the plant's named input ports** (maybe): `ModelPredictiveController` gives one stacked `u`, so a plant with several named inputs needs a `Demux` after it. The MPC could carry one output per input port of the plan's model, as the plant names them.

- **The value-iteration speed gate times the cost table and the sweeps apart**: its one solve line holds both, and the table is three quarters of a NumPy solve (0.33 s of 0.44 s on the gate's grid), so a slowdown of the sweeps alone hides in it.
- **H∞ synthesis** (optional; the maintainer, 2026-12-04): the γ-iteration on the two Riccati equations `X∞`, `Y∞` of a generalized plant, beside LQR and LQG.
- **Left out of the scoring layer on purpose** (2026-12-01), each with no first user yet:
  - a planner over parameters, `Planner(problem, controller, wrt=).solve()` returning the
    tuned controller as a `PlanningSolution`, so it enters `problem.compare`: a later feature
    on `problem.program` and `program.unpack`;
  - the transcriptions' read-back on the same field (`program.unpack(z)` a `Trajectory`), a
    consolidation of `transcription.unpack(z, problem)`;
  - the tuning program parametric in the draws (`J(z, p)`, solved again on new draws with no
    rebuild);
  - a sweep crossed with draws (one run axis today: `jax.vmap` over the swept leaf, or a grid);
  - a step problem with disturbance sources (`problem.discretize(dt)` refuses them);
  - the seeds chosen by two routes (the judge's from an integer key on the host, the RL
    collection's from a JAX key inside its compiled loop), to look at when the RL work is
    touched;
  - a held `J()` at the compile's own tree computes the run-axis layout at each call (about
    0.1 ms on a 1.4 ms call, a cloud machine, 2026-12-02): the layout is a constant of the
    compile and could be taken once.

- **A saved parameter tree read back**, when a first use needs one: a tree read from a file
  holds a shared part as several dicts, which every tool refuses, and `ParamTree` stays
  internal. The reader writes the saved numbers into the tool's own tree and refuses a file
  whose paths to one number disagree. `pickle` keeps a tree whole meanwhile.
- **[ask]** From the 2026-10-20 convergence analysis, not ruled; each is a removal or a move,
  so each waits for the maintainer's pass over the demos and features (§1.12): the
  racecar 3-D skin, `meshes.py` and `assets/` to the racecar plant folder (a
  teaching notebook imports it by path); `Sys2Gym` / `SB3Controller` to the experimental tier
  when the teaching repository retires its SB3 notebooks; `planning/search/`'s `dubins.py`, `steering.py`,
  `live_plot.py` and `plotting.py` cut to what the two RRT demos use; the facade verbs no
  pillar needs (`get_diagram`, `plot_input_output_map`, `render`) decided before V3.
- **The demo set's balance**, for the maintainer's pass over `examples/`: five of the
  eleven demos run on the pendulum (two of them gradient tuning, PID and MPC, much alike);
  move some to other plants (the MPC tuning on the cart-pole or the racecar), and add one
  demo that builds a custom system and wires its own diagram from blocks. A first MPC tuning
  on the racecar (the MPPI temperature, removed 2026-11-06) met an expensive evaluation (about
  76 s of JAX MPPI solve for 8 iterations), a constrained solver that stopped on incompatible
  constraints, and a tuned score worse than the start: a gradient through the loop on a
  trajectory-optimization MPC is the route that works.
- A `ClippedCost`, when a saturating cost is needed (planned with the cost).
- Event-triggered replanning as an option of the MPC's tick.
- A `library=` keyword on the `Optimizer`, beside `method=` and `backend=`, if one method ever
  has two implementations on one array module.
- A tutorial on gradient descent and the `Optimizer`, once the generic optimizer and the
  mathematical-program system are extended; until then the closing PID example teaches it.
- **A plant that owns its noise ports, as a real example**: a disturbance the loop cannot
  add (unmatched, `B_w ≠ B`: a push on the cart-pole's tip, a lateral wind on `Drone2D`) and noise
  on some sensors only, with a demo and its LQG twin test. When it lands, `NoisyPendulum` and
  `NoisyCartPole` are revisited: one becomes that example, the other folds into
  `closed_loop(disturbance=, noise=)` (the tutorial cells and GRO501 `cartpole_dynamic_controller`
  migrate). **[ask — student-facing]**
- Order reduction by neglecting fast modes (out of v0.2 by decision): keep the slow modes and
  the DC gain, a band function in `analysis/modal.py`. Separately, swap the guide's §9.13
  realization into `TestMinreal` and its §1.4.2 parking model into `TestPolePlacement` once
  the matrices are in hand (stand-ins today).
- Automatic reward scaling for the RL planner (`reward_scale="auto"` = `1 / (g_max dt)`): raw
  costs throttle PPO through the joint gradient clip; the scaled planner reaches LQR on every
  seed tested — [rl-reward-scaling.md](rl-reward-scaling.md) (RS-1–RS-4; whether it is the default,
  which moves every RL demo's numbers once, is the maintainer's call) **[ask — planner API]**.
- The CBF safety filter ([cbf-safety-filter.md](cbf-safety-filter.md)): research lane until a
  course asks; after the minimal `Field` and the workspace geometry (A3).
- The automatic `d` / `n` plant wrapper of P10, deferred until someone needs it
  (`closed_loop`'s `disturbance=` and `noise=` add summing junctions today, so the cost sees
  `u + d` as the plant's command, a known limit).
- Vehicle view ports (`pose` / `bodyvel` on `DynamicBicycle` for impedance / PID).
- **[ask]** A curve speed scaler, from a workbench project:
  its LOS law caps the reference speed by the heading change ahead along the path (the weighted sum of
  `|Δψ|` over a look-ahead window, mapped to a speed limit through lookup tables). Source:
  PR #99, `minilink/control/guidance_los_coupled.py` (`compute_curve_demand_norm`,
  `speed_limit_from_curve_demand`). Weigh the tables against the one-parameter textbook cap
  `v ≤ sqrt(a_y_max / κ)` on the sharpest curvature ahead.
- `SimulationOptions`, one record for the `Simulator` solver presets (DESIGN §5), weighed
  against RULES 2.5 (no option bags) before it is built.
- A sample stride on the fixed-step solvers (`compute_trajectory(..., substeps=k)`: `k` RK4
  steps per stored sample, the scan keeping only the samples): a stiff model stepped at
  0.5 ms over 40 s stores 80k states today, which is what pushed jaxnet to keep its own
  rollout beside `Simulator`.
- Cross-fidelity `lift` / `project` maps on the car ladder (a July 2026 draft, in git history).
- `RobustPlanningProblem` (set-bounded uncertainty, minimax criterion) only when a minimax
  consumer exists; the path-integral planner's `"worst_case"` branch (CVaR over plant draws,
  S72) would be that consumer; the two decisions go together.
- Diffusion policy (research lane only, JAX-only, after behavior cloning): a sampled
  controller with memory (the observation history, the current action chunk) and a seeded
  draw, replanning slower than it acts: the MPPI shape on the sampled loop; trained by the
  fitting route behavior cloning chose, with a denoising loss. Scope line: minilink owns the
  loop, the data path, the training bridge and the evaluation; an external JAX network library
  owns the architecture (no deep-learning library grows here).
- `MjxPlant` (`interfaces/mjx.py`) and `torch` / `flax` model wrappers in `interfaces/`;
  Pacejka tire; stochastic forcing; ROS2 / FMI; sparse long-horizon trajopt; RRT-Connect.
- Ipopt given the Lagrangian Hessian, not the objective's alone (scan: planning#13);
  `method="auto"` picking Ipopt when installed (scan: examples#11).
- Colored noise, as a demo and its twin test: white noise of intensity `W` through the
  shaping filter `τ ż = −z + w`, its state started from `N(0, W / 2τ)` so it is stationary
  from `t = 0`, the twin test checking the variance `W / 2τ` (`W = 2 τ σ²`); with it
  `LowPassFilter(tau=)`, the filter parameterized by its time constant beside `cutoff_hz`.
- A 3-D still of any animation: `save_frame(t)` on the meshcat renderer writes the static
  HTML of one frame. The headless screenshot side exists: `docs/asset_export.py::html_to_gif`
  seeks an exported page frame by frame, so a still is one `seek` and one screenshot. With it,
  two camera notes for S43: the default meshcat eye sits low so the viewer's grid reads as
  horizon lines, and an overlay (a track corridor) drives the auto-fit camera, so a follow
  camera cannot zoom on the car; overlays should opt out of the fit as the ground lines
  already do.
- Declined (do not re-propose): scalar / list signal bounds and a coercing `x0`; scalar `Q` /
  `R` / `S` in `QuadraticCost.from_system`.
