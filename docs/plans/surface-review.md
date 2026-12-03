# Reducing the surface of minilink: an independent review

**What it is:** the report of an independent reviewer (2026-12-03), asked how to reduce the
surface of the library now that the demos are cut to the kept set. It was briefed with the
code and the rules, not with an agent's conclusions. Its yardstick: the 10 examples, the 4
games and the 18 tutorials are the core to keep; the experimental tier is assumed to leave
for the workbench; the teaching repository is a second signal of real use.  
**What it is not:** a decision. Every removal of a public name below is the maintainer's;
nothing here has been applied.  
**Where it sits:** an input of the maintainer's pass and of the core cut (TODO §1.12, ROADMAP
§5.4), beside [consolidation.md](consolidation.md), the earlier inventory it cross-checks in
its last section.

Read-only review of minilink at commit `12c176f5` (`dev-alex`, clean tree). No test suite was
run. Every number below was measured in that session; the section "How it was measured" says
how.

## 1. Summary

1. **About 7,800 library lines can go with low risk, and about 1,500 more on a decision of yours: 84,700 lines become roughly 75,000 to 77,000.** The 55,000 to 60,000 orientation is not reachable by dropping features. The rest would have to come from shrinking code that is in use (validators, plot verbs, skins, printed panels), which usage data cannot justify.
2. **The biggest win is the experimental tier with what serves only it (3,100 lines), then the catalog plants nobody runs (2,750 lines, 22 names on the root).** 29 of the 50 catalog plants are used by no kept example, no tutorial and no file of the teaching repository.
3. **The kept set runs 65 % of the library's statements, and the core is healthy** (`core` 80 %, `planning` 68 %, `optimization` 80 %). What is not run sits in leaves: plants, control laws the teaching repository uses, and three of the four reinforcement-learning algorithms.
4. **The root prelude can drop from 163 names to about 113 without touching a kept example, a tutorial or a teaching file.** 50 root names have no user outside the library and the tests.
5. **Tests: about 5,200 of 47,100 lines go directly** (3,200 that check words and conventions, 430 of the experimental tier, about 1,500 tied to the cuts); the 12,000 to 15,000 target needs the planned rebuild. **Benchmarks: about 1,500 of 6,200 lines go directly.**

## How it was measured

- **Name usage (static).** `benchmarks/public_names.py` already resolves every facade name to the files that import it or reach it by attribute. The reviewer reused its resolver unchanged, added `minilink.graphical` to the facades, split its columns (kept examples, tutorials, `examples/triage`, experimental, library, tests, benchmarks) and scanned the teaching repository as one more column. Result: 278 public objects on 15 facades.
- **Line coverage (dynamic).** The 10 examples, the 4 games and the 18 tutorials were each run under `coverage` 7.18 with the script's name as context. The runs were headless (`MINILINK_HEADLESS=1`, `MPLBACKEND=Agg`, SDL dummy drivers, the repository's Meshcat no-browser stub), on a 4-core cloud machine with JAX on CPU. All 10 examples exited 0, all 18 notebooks ran with no failed cell, and each game ran 45 s with no keyboard input before being stopped. The library has 33,723 executable statements in 291 files.
- **Teaching repository:** static only. 73 of its 80 scripts and notebooks import minilink; 20 notebooks are cited by `courses/gro501.md` and `courses/gro860.md`.
- **Keyword arguments (static).** For every public callable and public method, each keyword parameter was matched against the keywords passed at call sites of that name. Positional passing is not seen, and two methods that share a name share their counts.

## 2. The library by package

"Run by the kept set" is the share of executable statements that at least one of the 32 kept runs executed. "Tutorials alone" is the share only tutorials reached; it will fall when the 18 tutorials become 6 to 8.

| Package | Lines | Files | Statements | Run by the kept set | By examples and games | By tutorials alone | Lines in files never imported |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `planning` | 19,637 | 54 | 7,370 | 68 % | 56 % | 12 % | 1,739 |
| `core` | 17,989 | 48 | 7,153 | 80 % | 70 % | 8 % | 18 |
| `graphical` | 14,088 | 52 | 5,685 | 67 % | 54 % | 13 % | 243 |
| `dynamics` | 11,444 | 39 | 5,190 | 54 % | 46 % | 6 % | 621 |
| `analysis` | 3,956 | 13 | 1,270 | 81 % | 76 % | 2 % | 261 |
| `control` | 3,588 | 10 | 1,356 | 46 % | 41 % | 3 % | 1,150 |
| `simulation` | 3,433 | 19 | 1,334 | 67 % | 63 % | 4 % | 271 |
| `learning` | 2,931 | 13 | 1,088 | 58 % | 57 % | 1 % | 0 |
| `optimization` | 2,695 | 13 | 1,112 | 80 % | 60 % | 20 % | 109 |
| `experimental` | 2,485 | 13 | 1,326 | 0 % | 0 % | 0 % | 2,485 |
| `blocks` | 1,234 | 9 | 501 | 81 % | 65 % | 9 % | 0 |
| `interfaces` | 456 | 2 | 160 | 0 % | 0 % | 0 % | 456 |
| `estimation` | 375 | 3 | 148 | 79 % | 79 % | 0 % | 0 |
| root and `catalog` | 376 | 3 | 30 | 77 % | 77 % | 0 % | 0 |
| **All** | **84,687** | **291** | **33,723** | **65 %** | **55 %** | **9 %** | **7,353** |

Three facts frame everything else:

- **What the lines are made of** (library without `minilink/experimental`, 82,202 lines): code 47,421, docstrings 13,292, blank 15,851, comments 5,638. The 55,000 to 60,000 orientation asks for about a quarter of all lines, while everything a usage measure can find is about a tenth.
- **By function and method:** 1,157 of 3,690 were never entered by a kept run, 17,283 source lines. For 9,097 of those lines the teaching repository does not contain the function's name, or its class's, as a word either. That is a floor: refusals, the other backend and paths the headless run skips are in it.
- **The 18 files never imported by a kept run** (outside the experimental tier), largest first:
  - `control/geometric.py` 619, `planning/search/rrt_star.py` 484, `planning/dynamic_programming/dp_jax.py` 449, `interfaces/gymnasium.py` 427;
  - `dynamics/catalog/marine/boat.py` 360, `control/modelbased.py` 272, `analysis/sensitivity_functions.py` 261, `control/stochastic.py` 259;
  - `dynamics/catalog/astro/three_body.py` 243, `graphical/catalog/boat_skin.py` 240, `planning/dynamic_programming/approximation.py` 199, `planning/search/steering.py` 192;
  - `planning/trajectory_optimization/multiple_shooting.py` 165, `simulation/static_simulator.py` 164, `planning/search/live_plot.py` 132, `planning/search/dubins.py` 115, `optimization/optimizers/ipopt.py` 107, `simulation/discrete/clock_runner.py` 105.
  - Eight of them are in real use in the teaching repository (section 4); the other ten are in the recommendations.

**Public names, by where they are used** (278 objects; a name counts once, at its best use):

| Facade | Names | Kept example or tutorial | Teaching repository only | Library only | Tests only |
| --- | ---: | ---: | ---: | ---: | ---: |
| root `minilink` | 163 | 75 | 38 | 43 | 7 |
| `catalog` | 50 | 14 | 7 | 29 | 0 |
| `planning` | 40 | 20 | 6 | 8 | 6 |
| `core` | 39 | 22 | 3 | 12 | 2 |
| `control` | 36 | 13 | 17 | 3 | 2 (plus 1 used by the experimental tier only) |
| `analysis` | 32 | 14 | 11 | 4 | 3 |
| `graphical.catalog` | 32 | 2 | 9 | 21 | 0 |
| `blocks` | 18 | 13 | 4 | 1 | 0 |
| `graphical` | 12 | 6 | 0 | 6 | 0 |
| `dynamics` | 8 | 0 | 1 | 7 | 0 |
| `estimation` | 5 | 1 | 2 | 1 | 1 |
| `learning` | 4 | 1 | 0 | 3 | 0 |
| `optimization`, `simulation` | 6 | 4 | 0 | 2 | 0 |
| `interfaces` | 2 | 0 | 2 | 0 | 0 |
| **All objects** | **278** | **105** | **62** | **96** | **14** |

For the catalog, "library only" means only the catalog's own export tables name the plant. Of the 62 names only the teaching repository uses, 20 are used by a course-cited notebook.

## 3. Recommendations, ranked by lines saved per unit of risk

### 3.1 The experimental tier, and what in the kept library serves only it

- **What and where.** `minilink/experimental/` (2,485 lines, 13 files), the top-level `experimental/` (1,673 lines), `tests/experimental/` (432 lines), `benchmarks/systems/engine.py` (46 lines), `tests/interfaces/test_c_harness.c` (28 lines).
- **In the kept library, serving only that tier:**
  - `Boat2D` and `Boat2DWithCurrent` (`dynamics/catalog/marine/boat.py`, 360 lines) and `graphical/catalog/boat_skin.py` (240 lines). Their only users are the three scripts of `experimental/boat/` and the tests, so the boat has to travel with those scripts.
  - `angle_features` (`control/neural.py`, 26 lines): one experimental script and one test.
  - `sympy` in the `full` extra of `pyproject.toml` and in `environment.yml`: no file of the kept library imports it.
  - The wheel-exclusion guards that exist because the tier is in the tree (`tests/demo_checks/check_wheel.py`, `tests/unittest/test_packaging.py`, the two exclusion lines of `pyproject.toml`).
  - The public keyword `compile(flatten=True)`: passed by `experimental/compile/diagram_flatten.py` and two test files, by nothing else, and refused on a step diagram. The function `flatten_diagram` itself is used by the sampled plan and stays.
- **Evidence.** 0 % of the tier's 1,326 statements run; no kept file and no teaching file imports it.
- **Lost.** Nothing on the kept surface.
- **Lines.** Library 3,111 (2,485 + 600 + 26); tests about 640 (432, plus 204 lines of test functions on `flatten=`); benchmarks 46.
- **Risk low, confidence high.** It removes public names (two plants, one skin, one helper, one keyword). Those are the maintainer's to decide, but all follow from a decision already taken.

### 3.2 Catalog plants that nothing runs

All 50 catalog plants are on the root prelude. 29 have no user in the kept examples, the tutorials or the teaching repository. Set aside: the base classes of plants in use (`KinematicBicycle`, `DynamicBicycle`, `DrivetrainBicycle`, `SuspensionCar3D`) and the ones a course checklist of ROADMAP §4 names (`ThreeLinkManipulator`, `LongitudinalTorqueCar`). These remain:

| Plant | Where | Lines |
| --- | --- | ---: |
| `Plane2D`, `Plane3D`, with `plane_skin_3d`, `plane_airframe_3d`, `segment_pose_2d` | `dynamics/catalog/aerial/plane.py`, `graphical/catalog/skins.py`, `shapes.py` | 837 + 176 |
| `GeneralizedMechanicalSystem` (its only subclasses are the plane and the boat) | `dynamics/abstraction/generalized_mechanical.py` | 231 |
| `TwoMass`, `ThreeMass`, the three `Floating…Mass` | `mass_spring_damper/linear.py` | 304 |
| `MountainCar` | `vehicles/mountain_car.py` | 214 |
| `RotatingCartPole`, `UnderactuatedRotatingCartPole` | `pendulum/cartpole.py` | 197 |
| `Drone2DWithSideThruster`, `SpeedControlledDrone2D`, `ConstantSpeedHelicopterTunnel` | `aerial/drone.py` | 155 |
| `QuarterCar` | `vehicles/suspension.py` | 153 |
| `OneLinkManipulator` | `manipulators/arms.py` | 141 |
| `TwoIndependentPendulums` | `pendulum/pendulum.py` | 115 |
| `TripleIntegrator`, `Acrobot`, `MagicFormulaTire`, `Slope`, `TerrainBlock` | several | 231 |
| **Total** | | **2,754** |

- **Evidence.** Static count: zero importing files outside the catalog's export tables, the tests and `tests/demo_checks/catalog_check_registry.py`. Coverage agrees: `plane.py` 11 % of statements (import only), `mountain_car.py` 19 %, `suspension.py` 23 %, `generalized_mechanical.py` 17 %.
- **Optional, same kind.** `DoublePendulum` (the rest of `double_pendulum.py`, 279 lines). Its only users are two benchmark scenarios; removing it means re-pinning those goldens on another plant, so it ranks lower.
- **Lost.** Classic plants a student might look for (mountain car, acrobot, quarter car). The constitution's 80/20 rule answers this: leave them until a real use asks.
- **Lines.** Library 2,754 (3,033 with the double pendulum). Tests: about 450 lines of test functions name them (164 in `test_dynamics_catalog.py`, 124 in `test_mechanical_robotics.py`), plus their rows in `catalog_check_registry.py`.
- **Risk low** for each (leaves, nothing depends on them). **Confidence high** on the usage, **medium** on whether a course plans one of them. It removes 22 public names: the maintainer's decision.
- **Named by a course checklist, used by no file yet.** `ThreeLinkManipulator` (294 lines), `LongitudinalTorqueCar` and `LongitudinalSlipCar` (`propulsion.py`, 262 lines). Not recommended for removal, but nothing exercises them outside tests.

### 3.3 Tests that check words and conventions

- **What.** Eleven files, 3,234 lines:
  - `test_vocabulary.py` 1,091, `textbook_style.py` 506 and `test_textbook_style.py` 21;
  - `test_teaching_surface.py` 475, `test_repo_contract.py` 399, `test_public_imports.py` 267;
  - `test_last_answer.py` 175, `test_teaching_imports.py` 131, `test_demo_knobs.py` 98, `test_packaging.py` 58, `test_public_names.py` 13.
- **Evidence.** Selected by their own module docstrings: a grep or an AST walk over names and files, no number computed. ROADMAP §5.4 already says these can go first; this list is 225 lines longer than its count. They were not audited test by test.
- **Lost.** The automatic refusal of a retired word or a deep import. RULES and review hold them, which is the roadmap's own rule for which tests stay.
- **Risk low, confidence medium-high. Internal.**

### 3.4 Benchmarks outside the gate

- **What.**
  - `benchmarks/manual/` (313 lines, human-run studies).
  - `host_profiles.py` and its two JSON files (153 lines, "context only, not a gate" in the README).
  - `public_names.py` (327 lines, an inventory tool), with the 13-line test that holds it.
  - The two parity scenarios `scenarios/e4_trajopt_parity.py` and `f_mpc_parity.py` (642 lines): trajectory goldens, which are tests more than benchmarks.
  - `systems/engine.py` (46 lines, experimental).
- **Lines.** About 1,480 of 6,198. The remaining 4,700 are the four gated suites and their helpers (`trajopt.py` 819, `simulation.py` 792, `optimization.py` 415). Reaching 1,000 to 2,000 means rewriting those helpers, which was not assessed.
- **Lost.** The two parity suites are in CI today (`--suite all`). Dropping them drops the MPC and parametric-trajectory goldens unless a few of their checks move to pytest.
- **Risk low** for the first three, **medium** for the parity suites. **Internal.**

### 3.5 The run-me blocks inside library modules

- **What.** 37 library files end with `if __name__ == "__main__":`, 472 lines in all, about 410 outside the files removed above. They are in every catalog module, six analysis modules, five blocks modules, `core/system.py`, `core/diagram.py`, `control/design.py` and `optimization/optimizer.py`.
- **Evidence.** AST count. Each is a small demo (`sys = Boat2D(); sys.compute_trajectory(...); sys.animate()`). The examples and tutorials now hold that role, and no check runs these blocks.
- **Lost.** The maintainer's own quick "run this file" habit, if he uses it. That makes it his call even though no public name moves.
- **Risk low, confidence high. Internal.**

### 3.6 Features only the tests run, with no course claim

| Feature | Where | Lines | Users outside tests |
| --- | --- | ---: | --- |
| Gaussian policies (`GaussianPolicy`, `SquashedGaussianPolicy`) | `control/stochastic.py` | 259 | none; the learners sample through their own `policy.py` |
| Linear approximators (`LinearApproximator`, `QuadraticFeatures`, `RadialBasisFeatures`, all three on the root) | `planning/dynamic_programming/approximation.py` | 199 | none; the teaching notebook `pendulum_cost_to_go_approximation.ipynb` does not import them |
| Dubins steering | `planning/search/dubins.py`, `DubinsSteering` in `steering.py` | about 195 | none |
| Mesh tools: `load_collada`, `collada_mesh`, `split_by_radius`, `refine`, `simplify` | `graphical/meshes.py` | about 225 | none, tests included, for the first three |
| Racecar-skin extras: `track_scene`, `track_lines`, `hatch_lines`, `outline_xy`, `floor_tiles`, `painted_line`, `frame_axes_skin` | `graphical/catalog/racecar_skin.py` | about 250 | none; never entered by a kept run |
| The host clock runner | `simulation/discrete/clock_runner.py` | 105 | reached only by `solver="scipy"` on a sampled loop, which only tests pass |
| RRT*'s `animate_convergence` | `planning/search/plotting.py`, `rrt_star.py` | 79 | none |
| Small core objects: `CallableSet`, `OutputField`, `least_margins`, `inverse_barrier`, `occupancy` | `core/sets.py`, `fields.py`, `shaping.py`, `planning/evaluation.py` | about 180 | none |
| **Total** | | **about 1,490** | |

- **Evidence.** Static count of zero callers in the kept set, the teaching repository and the library. All are in files never imported, or functions never entered, by the kept runs.
- **Lost.** The stochastic-policy block as a textbook object, and Dubins paths for a future car planner, are the two with teaching value. Both come back in a day when a demo asks.
- **Lines.** Library about 1,490; tests about 430 (86 Gaussian, 39 approximators, 76 Dubins, 227 on the clock path).
- **Risk low to medium, confidence high on usage.** It removes about 15 public names: the maintainer's decision. `CallableSet` deserves a second look: a set built from a user's function is a natural student object even if no one uses it today.

### 3.7 The root prelude

- **What.** `minilink/__init__.py` exports 163 names. 75 are used by a kept example or tutorial, 38 more only by the teaching repository, 50 by neither.
- **Among the 50:**
  - 29 catalog plants (section 3.2 and the base classes) and the three approximators;
  - `TabularLearningPlanner`, `LookupPolicy`, `Evaluation`, `PlanningSolution` (returned, never constructed), `StaticSimulator`;
  - `LTISystem`, `LinearizedSystem`, `MechanicalSystem`, `StateObserver`, `TimeVaryingFeedback`, `TrajectoryFeedback`, `NeuralPolicy`, `Error`;
  - `discretize`, `luenberger_gain`, `nyquist`, `poles`, `modal_analysis` (the last three are reached as methods such as `sys.plot_nyquist()`, not as root functions).
- **Lines.** None to speak of. The gain is the first screen a student reads: 163 names become 113. They become 75 if the root is the kept set only and the teaching repository imports the rest from its band (`from minilink.control import PurePursuit`).
- **Risk low** (a band import still works), but every teaching file that uses a moved name changes in the same commit. **Public names: the maintainer's decision;** ROADMAP already plans it.

### 3.8 Features a course checklist names and nothing runs

- **Tabular learners** (`learning/reinforcement_learning/tabular.py`, 601 lines; `TabularLearningPlanner` on the root, `EpsilonGreedy`, `UCB`). No kept example and no teaching file uses them; tutorial 08 names the planner in a table without running it; coverage is 29 % (import only). 451 lines of test functions name it.
- **Three of the four learning algorithms.** `sac.py` (202 lines), `reinforce.py` (117), `actor_critic.py` (129). No kept run and no teaching file selects them: every call passes `method="ppo"`, and the one `SAC` in teaching is Stable-Baselines3's. None was entered by a kept run.
- **Multiple shooting** (`multiple_shooting.py`, 165 lines): never imported by a kept run, no teaching use.
- **The reviewer's view.** REINFORCE and actor-critic are 246 lines that read like chapters of the notes. The textbook rule argues for keeping them, and one tutorial cell each would exercise them. The tabular learners and SAC (803 lines, about 560 test lines) are where "leave the rest until a real use asks" applies most: the grid-world course notebook does dynamic programming, not tabular learning.
- **Risk medium** (ROADMAP §4.1 lists them as GRO860 surface). **Confidence high on usage, low on the teaching plans.** Public names: the maintainer's decision.

### 3.9 One transcription path for NumPy and JAX

- **What.** `direct_collocation.py` (636 lines), `shooting.py` (543) and `multiple_shooting.py` (165) each build the program twice. By method, the NumPy side (`transcribe`, the `add_…_constraints`, `objective`, `dynamics_residual`, `rollout_loop`) is about 430 lines; the JAX side (`transcribe_jax`, `jax_objective_and_defects`, `jax_constraints`) is about 330.
- **Evidence.** In the kept runs the NumPy shooting path was never entered (`add_path_constraints`, `add_terminal_constraints`, `objective`, `rollout_loop`).
- **Why it fits the constitution.** "One equation path for NumPy and JAX" (§6). NumPy must keep working (invariant 5), so the gain is one body on `xp`, not a dropped backend.
- **Lines.** About 300. **Risk medium:** numbers can move, so a seeded baseline comes first. **Confidence medium:** the two halves were measured; the merge was not written. **Internal.**

### 3.10 Keyword arguments nobody passes

- **Evidence.** There are 1,617 keyword parameters on the public callables and methods. 374 (23 %) are passed by name by a kept or teaching file; 473 more only by the library forwarding them; 200 only by tests; 566 by nothing at all.
- **Not candidates.** About 340 of the 566 are the uniform calling pattern (`params`, `t`, `x_bar`, `u_bar`, `eps`, `method`, `ax`, `figsize`, `title`), which is a contract.
- **Candidates.** 226 specific keywords are passed by nothing, and 142 only by tests. The clearest:
  - `NeuralPolicy(show_setpoint=, setpoint_plant=, setpoint_radius=, task_target=, task_target_radius=)`: drawing options on a control law.
  - `racecar_skin_3d` and `racecar_skin_2d` (`palette=`, `equipment=`, `scene=`, `heading_arrow=`, `wheel_radius=`).
  - `Impedance` and `IntegralImpedance` label and unit overrides (`u_labels=`, `u_units=`, `y_labels=`, `y_units=`), and `TaskImpedance(gravity=)`.
  - `RRTPlanner` and `RRTStarPlanner` (`edge_resolution=`, `max_sample_attempts=`, `metric=`, `nearest_method=`, `return_best_effort=`, `radius_constant=`, `rewire_eta=`).
  - `compute_trajectory(solver_warnings=, port=)`, `game(frame_dt=, sync=, output=)`, `ReinforcementLearningPlanner(activation=, reward=, training_zone=)`, `TrajectoryOptimizationPlanner(feasibility_tol=, use_hessian=)`.
- **Lines.** An estimate, 300 to 500. The gain is fewer options on each signature.
- **Risk medium.** Each is a public keyword. Plant parameters such as `m=` and `b=` look unused only because demos keep the defaults, and must be left alone. **The maintainer's decision,** best taken per signature during the planned review of each module.

### 3.11 Re-measure after the tutorials shrink

- **Evidence.** 9 % of all statements (about 3,000) are executed by tutorials alone, and 10 % by a single script. The roadmap takes the tutorials from 18 to 6 to 8.
- **Kept alive by tutorials alone today:**
  - `graphical/port_map.py` (651 lines): 80 % of its statements, four tutorials; `plot_input_output_map` has two calls in all.
  - `planning/spatial/plotting.py` (624 lines): half of it, one tutorial.
  - `planning/search/plotting.py` (400 lines): 62 %; `animate_search` has two calls.
  - `planning/trajectory_optimization/shooting.py` (57 %), `graphical/animation/renderers/matplotlib_frames.py` (71 %), `core/operators.py` (38 %).
- **Recommendation.** No cut now. When a tutorial is deleted, rerun the coverage measure with contexts (about 25 minutes on a 4-core machine) and treat what falls to zero as the next list. `plot_control_law` on a block is not a candidate: 48 calls across kept and teaching.

### 3.12 Where the remaining lines are (shrinking code in use)

These are not usage findings, so sizes are given, not savings.

- **Validators.** 348 functions named `require_…`, `check_…`, `validate_…` or `coerce_…`, 3,146 lines. 55 of them (448 lines) were never entered by a kept run, and 20 names are defined in two files. RULES 1.5 says to be hard where the identity is and soften elsewhere.
- **Printed panels and text formatters.** 104 definitions, 1,003 lines, 353 of them never entered. `compute_trajectory(verbose=True)` is passed by no kept or teaching file, while planners' `verbose=True` is passed 13 times in teaching. So `simulation/sim_reporting.py` (173 lines) is the first to read.
- **Plot and animation verbs.** 70 public `plot_…` and `animate_…` definitions, 3,042 lines in the verbs alone; five plotting files in `planning` total 2,463 lines. Calls across kept and teaching are concentrated: `plot_trajectory` 152, `animate` 118, `plot_diagram` 71, `plot_control_law` 48, `plot_cost_to_go` 39, then 16 or fewer each.
- **Skins.** `graphical/catalog/` is 2,969 lines; `racecar_skin.py` alone is 1,330, more than the plants it draws.

## 4. Looked at, and recommended to keep

- **Path-tracking laws** (`control/geometric.py`, 619 lines): four teaching scripts in `driving/` use all four laws. Keep; move the four names off the root.
- **Computed torque and sliding mode** (`control/modelbased.py`, 272): four teaching scripts.
- **Sensitivity functions** (261) and the frequency and time-response functions: the teaching notebooks `sensitivity_functions`, `frequency_response`, `siso_transfer_function_analysis`.
- **Gymnasium and SB3 bridge** (`interfaces/gymnasium.py`, 427): four teaching notebooks, two cited by GRO860.
- **RRT\*** (484) with `SteeringExtender` and `LiveSearchPlot`: two teaching scripts in `rrt/`.
- **Value iteration on JAX** (`dp_jax.py`, 449): `cartpole_value_iteration.py` and `double_integrator_minimum_time.py` in teaching select it.
- **The loop form of value iteration** (`backward_step_loop`, 62 lines, never run): the textbook reference `dp.py` is read for.
- **Region of attraction** (`analysis/lyapunov.py`, 409) and **modal analysis** (198): each is reached by `examples/pendulum_classical_control.py` and by tutorials; no teaching use yet.
- **`ThreeBody`, `Lorenz`, `FormulaCar3D`, `HolonomicMobileRobot`, the two-link and five-link arms, `KinematicManipulator`:** one to four teaching scripts each.
- **The step and sampled world** (`core/discrete/`, `step_problems.py`, `step_model.py`, about 2,500 lines): a constitution invariant, run by 4 examples and 6 tutorials.
- **`Comparison` and `compare`** (777 lines, 92 % run): one example and five tutorials.
- **The MPC pictures** (`mpc/viz.py`, 497 lines, 90 % run): both racecar examples and six teaching scripts use `mpc_animation_overlays`.
- **The Ipopt backend** (107) and the first-order optimizers (496): `method="adam"` six times in tutorials, Ipopt once in teaching.
- **The four animation renderers:** Meshcat has 7 kept selections and 15 in teaching, pygame serves the four games, Matplotlib is the default.
- **Plotly** (1,478 lines in four files): stays by the maintainer's ruling of 2026-11-24. For the record, the measured use is two games (`plot_renderer="plotly"`), four tutorial lines and three teaching files. Of the three pieces, the animation renderer (741 lines) has the least use: two tutorial lines.
- **The value-iteration animations:** ruled, not reviewed as candidates.
- **The static simulator** (164): the path `compute_trajectory` takes on a static block. Off the root, not out of the library.

## 5. Where it differs from consolidation.md, and what was not verified

**Differences.** The tables of [consolidation.md](consolidation.md) were drawn before the demo cut and without the teaching column.

- **Path-tracking laws:** it proposes the research repository; the teaching repository uses them in four scripts. Keep them and only move the names off the root.
- **Three-body:** it proposes the scratchpad; the teaching repository's `dynamics/three_body.py` uses it.
- **The planes:** it asks whether "learning to fly" uses the plane. Measured: the kept example and the teaching notebooks all use `Drone2D`, and nothing uses either plane. Both can go.
- **Small catalog leaves** (mass-spring chains, mountain car, quarter car, the extra pendulums and drones): it keeps them as cheap leaves. Each also costs a root name, two test files and a catalog-check row; with 29 of 50 plants unused the reviewer would cut them.
- **Linear approximators:** it keeps them for GRO860 week 8 while noting the notebook builds its own. No file imports them; remove them until the notebook does.
- **Region of attraction and modal analysis:** it reports 0 % use. They are now reached by a kept example and by tutorials.
- **Value iteration on JAX:** it says nothing kept uses it and asks for a demo. Two teaching scripts use it, so it needs no new demo to justify itself.
- **Tabular learners and SAC:** it says keep. It is the maintainer's call, but its own "trust" criterion applies: nothing but tests runs them.
- **Agreement on the sum.** It lands near 73,000 lines from moves and says the target needs a cleaning pass; this review lands at 75,000 to 77,000 from removals and says the same. Its coverage figure was 61 % for a larger set; this one is 65 % for the kept set, because the tutorials now touch nearly every feature once.

**Not verified.**

- The course notes and guides themselves. Only ROADMAP §4 and the teaching repository's `courses/*.md` were read, so a plant a course needs but no file uses yet may be on the list.
- The private workbench repository and `examples/triage/` were not weighed as users.
- Teaching files were not executed, and Stable-Baselines3 was not installed.
- Headless runs skip display paths. The Plotly animation builder and parts of the Meshcat and pygame renderers read as not run although tutorials and games call them. The games had no keyboard input.
- A statement not run is not a statement to remove: refusals and the other backend are in the 35 %.
- The duplicate-code claims of consolidation.md §8.1 other than the transcriptions, and its 490 lines of leftovers. Only `resolve_standard_feedback` was confirmed, which is tests-only.
- Which benchmark helpers the gated suites still need. The test line estimates count whole test functions naming a feature and miss parametrized tables.
- No test or regression gate was run, so nothing here says the listed code works or fails.
