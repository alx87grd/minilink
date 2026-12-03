# The test suite, and the shape of a smaller one: an independent review

**What it is:** the report of an independent reviewer (2026-12-03), asked what the unit tests
protect today, where they repeat each other, what they miss, and what a rebuilt suite would
look like. It was briefed with the code and the rules, not with an agent's conclusions, and
told that the eleven convention files named in [surface-review.md](surface-review.md) are
already counted there.  
**What it is not:** a decision. No test was edited, added or removed.  
**Where it sits:** an input of the test rebuild that follows the core cut (TODO §1.12,
ROADMAP §5.4), beside [surface-review.md](surface-review.md),
[internal-consolidation-review.md](internal-consolidation-review.md) and
[api-user-eye-review.md](api-user-eye-review.md).

## 1. Summary

- **What the suite is today.** Outside the eleven convention files of the first review, `tests/unittest/` holds 41,642 lines in 59 files: 2,190 test functions, which pytest expands to about 3,060 cases.
- **About half of it checks a number.** Roughly 50 % of the test functions check a number (a textbook value, an agreement between two routes, or NumPy against JAX). About 21 % check behaviour or structure, 16 % drawing code, 10 % refusal messages and 4 % printed text.
- **28 % of the lines are not tests.** 11,500 lines are imports, plants defined inside test files and problem builders. There are 100 test-local system classes, 264 `PlanningProblem(...)` constructions in 34 files, and one pytest fixture in the whole suite.
- **Most tests re-run lines another test already runs.** 258 of the 3,265 cases reach 95 % of the line coverage the full suite reaches, in 294 of 1,588 CPU-seconds. 22 of 68 files reach the same 95 %.
- **Realistic size of a rebuilt suite: 13,000 to 16,000 lines on today's library.** That is the upper edge of the roadmap's 12,000 to 15,000. About 12,000 is reachable only after the library cut removes features (tabular learners, the unused plants, Dubins) and if the graphics tests drop to under 1,000 lines.

The four moves that get there:

1. **One contract per kind of object, parametrized over the catalog.** `tests/unittest/test_contract.py` already does this in 377 lines for 121 objects. Extending it replaces about 150 per-family repeats of the same contracts.
2. **One set of shared plants and problems, and a `backend` fixture.** This removes most of the 11,500 setup lines and the 19 per-backend twin classes.
3. **Graphics, refusals and printed text reduced to tables.** Today they are about 640 test functions and 7,700 lines of test bodies; a rebuilt version is about 1,600 lines.
4. **Numbers held by the example runner.** The ten examples only have to "not throw" today; none of their results is checked.

## 2. How it was measured and classified

- **Static measure.** An AST walk over every test file gave lines, test functions, lines inside test bodies, counts of assertions, `raises`, parametrizations and imports.
- **One run.** `pytest tests/unittest -n 4` with `MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy`, JUnit timing and `--cov=minilink --cov-context=test`, on a cloud machine.
  - Result: 3,255 passed, 10 skipped (9 need Ipopt), 2,276 subtests passed, 8 min 06 s wall on 4 cores.
  - The demo-check bridge was deselected, and the 11 tests marked slow were not run.
  - Times are under coverage tracing, so they are inflated; the ranking holds, the absolute values do not.
- **Coverage overlap.** For each of the 32,397 library statements outside the experimental tier, which test files and which test cases ran it were recorded, then a greedy smallest cover computed.
- **Classification, by both reading and heuristics.**
  - 80 randomly drawn tests (seed 7) were read in full and labelled by hand.
  - A rule-based classifier labelled all 2,190 functions; it agrees with the hand labels on 57 of 80 (71 %).
  - The disagreements are mostly behaviour against number, in both directions (7 and 6), so the totals are better than the per-test labels.
  - Treat every share below as ±10 points.
  - The split of the number tests into "textbook value" and "two routes agree" comes from the hand sample only (18 and 21 of 80).

## 3. The suite today

Times are CPU-seconds under coverage. "One-file statements" counts library statements that only one test file runs, summed over the group's files.

| Group (files) | Lines | Setup share | Functions / cases | Time | Mostly protects | One-file statements |
| --- | ---: | ---: | ---: | ---: | --- | ---: |
| Core: system, diagram, compile, parameters (16) | 9,247 | 33 % | 499 / 971 | 189 s | behaviour 35 %, numbers 29 %, refusals 14 %, parity 12 % | 506 |
| Planning: problem, scoring, planners (14) | 11,134 | 25 % | 483 / 524 | 691 s | numbers 44 %, behaviour 20 %, parity 16 %, refusals 10 %, plots 7 % | 1,591 |
| Analysis, classical and state-space control, estimation (6) | 4,475 | 26 % | 282 / 315 | 85 s | numbers 63 %, refusals 14 % | 371 |
| Graphics and plots (8) | 4,356 | 28 % | 269 / 408 | 44 s | drawing internals | 1,662 |
| Catalog plants (8) | 3,728 | 26 % | 208 / 373 | 310 s | numbers 57 %, behaviour 21 %, parity 14 % | 705 |
| Simulation and random draws (2) | 2,361 | 19 % | 124 / 134 | 26 s | numbers 47 %, behaviour 27 % | 619 |
| Step and sampled systems (4) | 2,128 | 36 % | 123 / 132 | 13 s | numbers 50 %, behaviour 20 %, refusals 17 % | 145 |
| Learning and the Gymnasium bridge (4) | 1,852 | 23 % | 74 / 79 | 181 s | numbers 36 %, parity 28 % | 405 |
| Core math objects: costs, sets, fields, geometry, optimizer (5) | 1,689 | 23 % | 103 / 114 | 10 s | numbers 51 %, behaviour 22 % | 254 |
| Harness (3) | 672 | 35 % | 25 / 14 | 0 s | runner wiring | 1 |
| Words and conventions, first review (11) | 3,242 | 70 % | 72 / 201 | 39 s | (given) | 5 |

Breakdown by kind, for the 2,190 functions outside the convention files (30,150 lines of test bodies):

| Kind | Functions | Body lines |
| --- | ---: | ---: |
| A number against a textbook value or an analytic solution | about 400 (18 %) | about 5,600 |
| A mathematical invariant: two routes agree, purity, determinism, a physical bound | about 460 (21 %) | about 6,600 |
| NumPy against JAX, or a gradient against a difference | 234 (11 %) | 4,526 |
| Behaviour or API: ports, defaults, wiring, types, solver chosen | 456 (21 %) | 5,790 |
| Drawing and plots | 343 (16 %) | 4,537 |
| A refusal or a warning, and nothing else | 212 (10 %) | 1,997 |
| Printed text and display names | 86 (4 %) | 1,130 |

Three kinds cut across those rows:

- **Internal mechanism:** 96 functions (1,564 lines) reach into a private name, a call counter or a patch. Example: `block.calls == {"step": 1, "h": 2}` in `test_compile.py`.
- **Regression pins:** 22 functions carry regression wording.
- **End-to-end solves:** 38 functions solve a problem and check it reaches its goal, which is what an example does.

**Time.** Six files take 55 % of the time: `test_suspension_car.py` (215 s, one test alone 92 s), `test_rl_planner.py`, `test_planning_solution.py`, `test_dynamic_programming.py`, `test_engine.py`, `test_mppi.py`.

## 4. Findings

### Redundancy

**R1. The suite re-executes the same lines many times.**
- Of the 23,432 statements run inside a test, 27 % are run by one file, 35 % by two to four, and 38 % by five or more (9 % by twenty or more).
- Eight files reach 80 % of the coverage; 739 cases reach all of it, so 77 % of the cases execute no line that another case does not.
- Some files run thousands of statements and almost none of their own:

| File | Statements run | Run by this file only |
| --- | ---: | ---: |
| `test_v03_core.py` | 6,246 | 3 |
| `test_contract.py` | 5,458 | 3 |
| `test_params_model.py` | 3,956 | 3 |
| `test_no_recompile.py` | 3,740 | 0 |
| `test_planner_params.py` | 4,515 | 21 |

- Execution is not assertion, so this bounds the redundancy; it does not prove it.

**R2. The same contract is re-asserted family by family**, although `test_contract.py` already holds it for every public system, cost, set, field, shape and law. Outside that file, by test name:

| Contract | Tests | Lines | Files |
| --- | ---: | ---: | ---: |
| NumPy and JAX agree on one object | 57 | 940 | 31 |
| The object reads the params it is given | 21 | 333 | 15 |
| A gradient exists or is finite | 19 | 278 | 16 |
| The same seed gives the same result | 17 | 295 | 10 |
| The figure draws on Plotly | 27 | 377 | 10 |

`test_tires.py` is typical: `test_numpy_and_jax_agree`, `test_a_tire_owns_its_numbers_and_reads_the_tree_it_is_given` and `test_gradients_are_finite_at_zero_slip` are the contract file's three tests written again for one family.

**R3. Per-backend twin classes instead of a fixture.** There are 19 classes such as `TestDiagramEvaluatorNumPy` / `TestDiagramEvaluatorOutputsJax`, `TestCompileStatic` / `TestCompileStaticJax` and `TestStaticSimulator` / `TestStaticSimulatorJax`, nine of them in `test_compile.py`. Only 15 files parametrize on a backend.

**R4. Setups are copy-pasted.**
- Among the 100 test-local plants: four `MassSystem(MechanicalSystem)`, three `DoubleIntegrator(DynamicSystem)`, and integrators under seven names, although the catalog has `DoubleIntegrator` and `Integrator`.
- 30 files have their own `make_…` or `…_problem` builders; `test_planning.py` has nine.
- The costly tools are rebuilt everywhere: `DynamicProgrammingPlanner(` 86 times in 15 files, `TrajectoryOptimizationPlanner(` 66 times in 15 files, `.compile(` 253 times in 37 files.

**R5. Refusals are checked message by message.**
- 535 `raises` or `warns` assertions, 411 of them matching the message text, against 688 `raise` statements in the library.
- Under the roadmap's rule, a refusal earns a test only where its absence gives a wrong number silently.
- The good model is `test_a_set_refuses_a_member_of_the_wrong_size` in `test_contract.py` ("a member of the wrong size is refused, never broadcast into other numbers").

**R6. The graphics tests check renderer internals.** `test_graphics.py` (2,611 lines, 151 tests) tests the Meshcat strip mesh (`self.assertGreaterEqual(len(vertices), 8)`), flipbook pages, and that a layered HTML player equals the full one. That is robustness of machinery, and it is where a third of the one-file statements sit (1,149).

**R7. More files of the first review's kind, not on its list.**
- `test_plot_contract.py` (184 lines): by its own docstring, "an AST walk over the library" on keyword names.
- `test_benchmark_helpers.py` (391 lines): "only guard the repo-root `benchmarks/` package against import and API drift".
- About 1,100 lines of printed-text tests spread in other files, for example `self.assertIn("Pendulum, n=2", text)`.

### Gaps

**G1. No example result is checked.**
- `tests/demo_checks/run_flagship_demos.py` checks the exit code only. `cartpole_swingup_trajopt.py` could stop reaching upright and pass.
- The regression gates hold goldens for other scenarios (double-pendulum simulation, cart-pole and pendulum trajectory optimization, the MPC loops), not for the examples.

**G2. Eight of the ten examples are listed as needing JAX** in `tests/demo_checks/flagship_manifest.json`, so the Basic-tier job runs two. Invariant 5 (JAX is not a prerequisite) is held by unit tests only.

**G3. Gradient correctness has no catalog-wide check, and the existing one misses a real defect.**
- `test_jax_agrees_and_a_float_leaf_has_a_gradient` checks only that the gradient through the first float leaf is finite.
- The reviewer ran the same table with every float leaf against a central difference. It flagged seven cases.
- Five are artifacts of the probe: round-off on tiny gradients, the kink of a singleton's margin, and a noise period that is piecewise constant by design.
- Two are real, reproduced in isolation: a `jax.grad` in `Sine`'s `omega` or `phase`, or in a scheduled `QuadraticField`'s time grid, raises `TracerArrayConversionError` when `t` is a Python float.
  - `Sine.h` picks `xp = array_module(t)` (`minilink/blocks/sources.py`, line 122).
  - `QuadraticField.matrix_at` does `xp.asarray(params["t"])` (`minilink/core/fields.py`, line 471).
  - With `t` a JAX array both work.
  - It is recorded in [KNOWN_ISSUES.md](../dev/KNOWN_ISSUES.md).

**G4. Compositional closure is tested as wiring, not as an equation.**
- `test_feedback_composition.py` (698 lines) and `test_diagrams.py` (1,074 lines) mostly assert connection tables and names (`loop.connections["plant"]["u"] == ("controller", "y")`).
- No table says "for each operator, the composite's `f` is this hand-written equation, on both backends".
- `minilink/core/operators.py` is run by 16 test files and imported by none.

**G5. The mechanical plants have no shared physics contract.** No test checks, for every catalog plant, that the mass matrix is symmetric positive definite or that `f` solves the manipulator equation. Energy appears in three plant-specific tests only.

**G6. The simulator's accuracy is not compared with a closed-form solution in pytest.** `test_simulation.py` (1,773 lines) has no `np.exp`, and 29 assertions on which solver mode was picked. The accuracy is held by the regression gate alone (double pendulum against a tight-tolerance run).

**G7. Modules covered only incidentally:**
- `core/compile/evaluators/jacobian.py` (run by 55 test files, named by none);
- `simulation/solvers/scipy_ivp.py` (28 files);
- `optimization/evaluators/program_evaluator.py` (21 files, 60 %);
- `simulation/input_coercion.py` (33 files).

## 5. The proposed design

### Layers

| Layer | What belongs in it | Lines | Comes from |
| --- | --- | ---: | --- |
| Shared fixtures | The catalog plants at fixed points, four reference problems (double-integrator regulation, pendulum swing-up, a grid world, an obstacle scene), a `backend` fixture | 400 | The 100 local plants and 30 builder sets |
| Object contracts, parametrized over the catalog | One file per kind: systems, composites, step and sampled systems, sets / fields / costs / laws, planners, plot verbs | 1,800 | `test_contract.py` and `test_catalog_backends.py` as they are, plus the repeats of R2 and R3 |
| Textbook worked numbers, one file per chapter | Linear analysis; control design; simulation against closed forms; the optimizer; trajectory optimization; dynamic programming; search; MPC and MPPI; learning; plant physics; path tracking | 6,500 | The number tests of `test_control_analysis.py`, `test_derivatives.py`, `test_dynamic_programming.py`, `test_mpc.py`, `test_planning.py`, `test_dynamics_catalog.py`, `test_geometric_control.py`; the six small files kept whole (section 6) |
| Scoring, parameters and draws | The score formula, the draws, one tree of parameters | 2,500 | `test_engine.py`, `test_shared_parameters.py`, `test_params_model.py`, `test_planning_stochastic.py`, `test_random.py`, condensed |
| Refusals | One table per package: the call, the error type, one key word; only refusals whose absence gives a wrong number | 700 | The 535 assertions of R5 |
| Graphics | The numbers of the primitives and skins; one "every plot verb on every renderer returns its record" table | 900 | `test_graphics.py`, `test_figure.py`, `test_control_plots.py`, `test_racecar_skin.py` |
| Harness | The bridge to the runners | 300 | `test_demo_check_runners.py` |
| **Total** | | **about 13,100** | |

Outside pytest, unchanged except one addition: the example and tutorial runners, the regression gates, and a few expected numbers per example in the manifest. The runner would read them from the script's final variables, so nothing is added to the example and RULES 6.2 holds.

### Simply deleted

- The renderer-internals tests (about 3,400 lines).
- The printed-text tests (about 1,100).
- The internal-mechanism tests (about 1,500).
- The twin classes.
- `test_v03_core.py` as a file. Its acceptance scripts are what examples and tutorials are for; three or four of its numbers move to the chapter files.
- `test_benchmark_helpers.py` and `test_plot_contract.py`, with the convention files.

### Sketches

All three were run against the checkout and pass.

**A mechanical contract for the 20 catalog plants that are mechanical systems** (60 checks, 0.2 s):

```python
MECHANICAL = [n for n in catalog.__all__
              if issubclass(getattr(catalog, n), MechanicalSystem)]

@pytest.mark.parametrize("name", MECHANICAL)
def test_f_is_the_manipulator_equation_solved_for_the_acceleration(name):
    # H(q) ddq + C(q, dq) dq + d + g = B(q) u, with x = [q, dq]
    plant = getattr(catalog, name)()
    x, u = point(plant)                      # x0 and u_nominal, perturbed, seeded
    q, dq = plant.x2q(x)

    ddq = plant.f(x, u)[plant.dof :]
    residual = (plant.H(q) @ ddq + plant.C(q, dq) @ dq + plant.d(q, dq, u)
                + plant.g(q) - plant.generalized_force(q, dq, u))

    np.testing.assert_allclose(residual, 0.0, atol=1e-9)

@pytest.mark.parametrize("name", MECHANICAL)
def test_the_mass_matrix_is_symmetric_positive_definite(name):
    plant = getattr(catalog, name)()
    H = plant.H(plant.x2q(point(plant)[0])[0])

    np.testing.assert_allclose(H, H.T, atol=1e-12)
    assert np.linalg.eigvalsh(H).min() > 0.0
```

**Closure as an equation, on both backends:**

```python
def feedback():      # u = K (r - x):  dx = f(x, K (r - x))
    plant = Pendulum()
    return StateFeedback(K) @ plant, lambda x, r: plant.f(x, K @ (r - x))

def series():        # dx = f(x, 3 u)
    plant = Pendulum()
    return Gain(np.array([[3.0]])) >> plant, lambda x, u: plant.f(x, 3.0 * u)

@pytest.mark.parametrize("backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)])
@pytest.mark.parametrize("name", CASES)
def test_a_composite_is_the_continuous_system_of_its_equation(name, backend):
    diagram, equation = CASES[name]()
    X, U = rng.standard_normal(diagram.n), rng.standard_normal(diagram.m)

    ev = diagram.compile(backend=backend, verbose=False)

    np.testing.assert_allclose(diagram.f(X, U), equation(X, U), atol=1e-12)
    np.testing.assert_allclose(np.asarray(ev.f(X, U, 0.0)), equation(X, U), atol=1e-12)

def test_a_tool_valid_for_a_leaf_reads_the_closed_loop():
    plant = Pendulum()                       # the loop linearizes to A - B K
    A, B = linearize(plant).A(), linearize(plant).B()
    np.testing.assert_allclose(linearize(StateFeedback(K) @ plant).A(), A - B @ K, atol=1e-6)
```

**Every planner held to the one problem whose answer is in the textbook.** Measured against J* = √3/4 = 0.43301: LQR 0.43301, value iteration 0.43550, collocation 0.43339.

```python
J_star = x0 @ solve_continuous_are(A, B, Q, R) @ x0    # double integrator, x0 = [0.5, 0]

PLANNERS = {   # the planner, the horizon it plans on, the tolerance its discretization owes
    "lqr": (lambda p: LQRPlanner(p), None, 1e-3),
    "value_iteration": (lambda p: DynamicProgrammingPlanner(
        p, x_grid=(41, 41), u_grid=(41,), dt=0.05, max_iterations=2000, tol=1e-6), None, 0.10),
    "collocation": (lambda p: TrajectoryOptimizationPlanner(
        p, n_steps=40, transcription="direct_collocation", backend="numpy"), 8.0, 0.02),
}

@pytest.mark.parametrize("name", PLANNERS)
def test_a_planner_reaches_the_riccati_cost_with_the_controller_it_hands_out(name):
    build, horizon, rtol = PLANNERS[name]
    problem = regulation(horizon)

    solution = build(problem).solve()
    J = problem.evaluate(solution, episode_length=8.0).J

    assert isinstance(solution.controller, System)
    assert float(np.mean(J)) == pytest.approx(J_star, rel=rtol)
```

### Order of work

1. **Before the cut (additive, about 500 lines).**
   - Delete the convention files, as already planned.
   - Add the three contract files above and the every-leaf gradient check, with its written exceptions.
   - Add the expected numbers to the example manifest.
   - These are the tests that survive the cut unchanged: being parametrized over the catalog, they shrink by themselves when a plant leaves.
2. **During the cut: keep every current test.**
   - When a feature goes, its tests go in the same commit.
   - The safety net is the seeded numeric baseline of each example (AGENTS.md's refactor protocol) and the per-test coverage map.
   - One 8-minute run tells which tests exercise a module being cut, so the narrow run is exact.
3. **After the cut: rebuild package by package**, in the order core, simulation, analysis and control, planning, learning, catalog, graphics. For each package:
   - write the new files;
   - check that the package's statement coverage under the new files is not below the old one, apart from a written list of dropped lines;
   - flip a sign in five or ten of the package's equations and confirm the new files fail;
   - only then delete the old files.
   - One pull request per package.

## 6. What the reviewer recommends keeping exactly as it is

- **`test_contract.py` and `test_catalog_backends.py`.** They are the new shape already: 430 cases in 500 lines.
- **`test_engine.py`.** Nearly every test is a formula: the score is the integral plus the terminal cost, the gradient matches a central difference, the same key draws the same trials on both backends. It is the model for the scoring layer. Its ten slowest tests could share one compiled loop.
- **`test_tires.py`, `test_racecar_tires.py`, `test_terrain.py`, `test_geometric_control.py`, `test_finite_horizon.py`, `test_lqr_planner.py`, `test_analysis_riccati.py`.** Short, parametrized, each test a law in symbols (`ψ_ref = ψ_p − arctan(e / Δ)`).
- **The physics of `test_suspension_car.py` and `test_racecar_plant.py`** (energy, momentum, friction ellipse). The 92-second test should be marked slow or shortened.
- **The regression gates, the example and notebook runners, the catalog check and the flagship graphics check.** They are the end-to-end layer and cost little.

## 7. What was not verified

- **Run times without coverage tracing, and the Basic tier without JAX.** One run only, with JAX and tracing on.
- **Tests not run:** the 11 slow tests, the nine Ipopt tests, and the demo-check bridge.
- **Overlap between what the examples and tutorials execute and what the tests execute.** The first review's figure was relied on (the kept set runs 65 % of statements); the examples were not rerun under coverage.
- **Whether a redundant test (by lines) is redundant by assertion.** Line coverage cannot tell, and no mutation testing was run. The 77 % figure is an upper bound on what can go.
- **The per-test labels.** The classification error is about ±10 points per kind.
- **The line estimates of section 5.** They are design estimates. A bottom-up count of what can be removed gives 17,000 to 19,000 before feature cuts, which is why the range is 13,000 to 16,000 and not the roadmap's lower figure.
- **The two tracing failures of G3** were reproduced only through direct `h` and `g` calls, not through a compiled evaluator. There `t` is a JAX array and they are expected to pass.
- **The teaching repository and the experimental tier** were not looked at.
