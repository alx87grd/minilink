# The tests: the consolidation plan

**What it is:** the plan for a smaller and stronger test suite, built package by package in
several pull requests. First written on 2026-12-15 and planned again on 2026-12-28 against
`dev-alex` (`64c0dcec`). The maintainer leaves the details of the test code to the agent
(2026-12-27); section 7 separates his rulings from the agent's choices.  
**What it is not:** a record of work done. The benchmarks and the three levels of checks are
built, and described in [`benchmarks/README.md`](../../benchmarks/README.md) and
[`tests/README.md`](../../tests/README.md).  
**Inputs:** the independent review of the suite, [test-suite-review.md](test-suite-review.md);
the usage measurement, [consolidation.md](consolidation.md) §13; the measurements of section 1.

## 1. Where things stand

Measured on a cloud machine (4 cores, Python 3.13, JAX 0.12.2), one run of `tests/unittest` and
`tests/math` without the slow tests and the demo-check bridge.

| | 2026-12-15 | 2026-12-28 |
| --- | ---: | ---: |
| Test files (`test_*.py`) | 77 | 89 |
| Their lines | 45 075 | 48 218 |
| Cases run | | 3 528 passed, 28 skipped |
| Time | | 13 min 19 s on 4 workers, 2 584 s of test time |

- **The suite grows by about 260 lines a day.** The features merged since (imitation learning,
  serial arms, live simulation, system identification, scaled solves) brought seven files.
- **Few cases take most of the time.** 281 cases over 2 s take 81 % of it. The slowest five take
  14 %: a spinning car body (168 s), value iteration on JAX against NumPy (87 s), the cart-pole
  under SLSQP (52 s), a grid memory mode (32 s), the fit of a car's grip (30 s).
- **Most tests reach no line of their own.** 1 768 of the 2 304 test functions run no library
  statement that another test does not also run. 560 functions, 7 000 lines of test bodies,
  reach 99 % of the statements the suite reaches.
- **Reaching a line is not checking it.** One sign or factor was changed in 18 equations, one
  at a time, and the tests that run the line were run. Five changes were noticed by no test:

  | Equation | Change | Tests that run the line |
  | --- | --- | ---: |
  | the joint PD law, `τ = Kp e + Kd ė` (`control/robotic.py`) | the damping's sign | 9 |
  | the inverse of a pose, `−Rᵀp` (`core/kinematics.py`) | the translation's sign | 5 |
  | the PID's anti-windup command, in `f` (`control/siso.py`) | the derivative term's sign | 128 |
  | the RRT* radius, `(1 + 1/d)^(1/d)` (`planning/search/rrt_star.py`) | the constant | 13 |
  | the variance of a fitted parameter (`system_identification/fitting.py`) | the factor of ρ inverted | 12 |

  The equations are right today; nothing would say so if one were broken. The PID's own command
  is a separate line, and tests guard it.
- **What was planned and is done:** the features ruled out left the library with their tests
  (2026-12-15), and `tests/math/` holds its first five files.
- **What the review found and is fixed:** `Sine` and the scheduled fields differentiate in every
  number (its gap G3); the simulator is checked against closed forms (G6).

## 2. What changes from the plan of 2026-12-15

| | 2026-12-15 | Now | Why |
| --- | --- | --- | --- |
| The work | one overnight run, one pull request | eight steps, a pull request each | `dev-alex` moves every day, and 48 000 lines changed at once cannot be reviewed |
| The base | `dev` | `dev-alex` | it holds the newest features and their tests |
| The first gain | after the rebuild | the slow cases, in the first step | 281 cases hold 81 % of the time |
| The proof | coverage, then five to ten changed equations per package | changed equations first, coverage second | five of 18 changes went unnoticed on lines the tests do run |
| The folders | five | four: the refusals and the plots join `contract/` | a refusal and a plot's record are part of an object's contract |
| The size | 13 000 to 15 000 lines | about 18 000, an orientation and not a gate | the features added since, and the review's own count from the bottom up (17 000 to 19 000) |
| The feature pass | the older rows made the tests wait for it and for the core cut | no wait | the features ruled out are gone and the rest of the cut is paused; a test of what a user observes survives a refactor, and is a better net for it than today's |

## 3. The target

| Folder | The question it answers | Lines, about |
| --- | --- | ---: |
| `tests/contract/` | does every public object build, wire, run on both backends, differentiate, refuse what would give a wrong number, and draw? One file per kind of object, over the catalog | 4 000 |
| `tests/math/` | is the number right against a closed form or a textbook value? One file per chapter | 9 500 |
| `tests/core/` | the machinery every tool stands on: the parameter tree, the draws, the score, compile, the sampled loop | 3 500 |
| `tests/repo/` | the repository's own rules (section 5) and the check scripts' tests | 1 000 |

`tests/conftest.py` holds the shared plants, four reference problems and the `backend` fixture.
The demo, notebook and catalog runners (`tests/demo_checks/`), the levels (`tests/run/`) and the
benchmarks stay as they are, apart from the paths they name.

**Done when** `tests/unittest/` is gone, every changed equation of section 4 is noticed by a
test, and the test time is under 900 s on the machine of section 1, a third of today's.

**How a test is written:**

- It checks what a user can observe: a number, a shape, a refusal, a figure's record.
- A statement is checked in one place. "NumPy and JAX agree" is one parametrized test over the
  objects, not one per family.
- A backend is a parameter; a plant is defined in a test file only when it is the subject.
- A number says where it comes from: a closed form in the test, or a textbook page.
- A refusal is checked by its error type and one key word.
- A case takes under 2 s, or shares a compiled function, or is marked `slow`.

## 4. The steps

Each step is one pull request into `dev-alex`, from a branch cut that day.

| Step | What it does | Lines today |
| --- | --- | ---: |
| 1. The base and the time | the four folders and shared fixtures; the contracts over the whole catalog that the review sketched (a composite is its equation, `f` solves the manipulator equation, the mass matrix is symmetric positive definite, every planner reaches the Riccati cost); a test for each of the five equations of section 1; the ten slowest cases shortened or marked `slow` | |
| 2. The repository's rules | section 5 | 3 700 |
| 3. Graphics and plots | renderer internals and printed text go; one table of "every plot on every renderer returns its record" | 4 300 |
| 4. Catalog plants | the repeats of the catalog contracts go; each family keeps its physics | 4 300 |
| 5. Analysis, control, estimation, identification | one chapter each in `math/` | 4 900 |
| 6. Core, simulation, draws, sampled loops | the twin classes for the two backends merge; `test_v03_core.py` goes, its numbers moved to `math/` | 17 600 |
| 7. Planning, scoring, MPC | the solved problems shared between files; the longest step in time | 11 000 |
| 8. Learning, then the close | PPO, imitation; `tests/unittest/` and this plan are deleted | 2 000 |

Steps 6 and 7 may take two pull requests each. Steps 1 and 2 come first; the others can change
order, so that a package another branch is changing waits.

**How a package is done:**

1. **Equations.** List the package's equations, at least ten, and change a sign or a factor in
   each, one at a time. Note which changes today's tests notice.
2. **New files.** Move the good tests, merge the duplicates, write what is missing.
3. **Check.** Every change of point 1 is noticed by the new files alone, and the package's
   statement coverage is not lower, apart from a written list of dropped lines.
4. **Delete** the old files in the same pull request, whose text gives the lines, the time, the
   changed equations and the dropped lines, before and after.

**Kept, and moved into their folder as they are:** `test_contract.py`,
`test_catalog_backends.py`, `test_engine.py`, the short files that state a law in symbols
(`test_tires.py`, `test_racecar_tires.py`, `test_terrain.py`, `test_geometric_control.py`,
`test_finite_horizon.py`, `test_lqr_planner.py`, `test_analysis_riccati.py`), and the physics of
the suspension car and the racecar, with shorter simulations.

**Tests of new features meanwhile** go to `tests/contract/` or `tests/math/` from step 1 on, so
`tests/unittest/` only shrinks.

**The agent stops and asks when** a check needs a change of behaviour under `minilink/`, or when a
public feature would lose its last test. A defect a new test finds is recorded in
[KNOWN_ISSUES.md](../dev/KNOWN_ISSUES.md) and fixed in its own change.

## 5. The repository's own rules, reduced

Ruled by the maintainer (2026-12-15). A rule stays when breaking it is invisible in a diff; a
name pinned in a list is dropped, since the diff already shows the change.

| Rule | Fate |
| --- | --- |
| Doc links resolve | stays |
| Packaging: the wheel ships the library, not the experimental folder | stays |
| Every public name has a test | stays |
| No leading-underscore pseudo-privacy | stays |
| Public prose names no other tool | stays |
| The textbook style check | stays, as a lint outside pytest (a pre-commit hook and a step of the `fast` level) |
| The teaching surface, pinned name by name | reduced: the list is generated from the facades; the test holds only that every import of the examples and tutorials resolves |
| The vocabulary lists | most dropped; kept, the few cases that guard the spelling of a public keyword |
| The tutorials' import allowlist | stays |
| The demos' knob count (RULES 6.16) | stays, as it is |

The checks this table does not name (the CI jobs match the levels, a missing extra skips only its
own tests, only the shortcuts read the last answer, every plot takes the same keywords) are cheap
and stay. The files AGENTS, RULES and DESIGN cite are updated in the step that moves them.

## 6. What the measurement does not say

- The time and the coverage come from one run each, with the slow and Ipopt tests left out.
- The 18 equations were picked by hand across the packages. They show that gaps exist, not how
  many there are; point 1 of each package's work measures that.
- The line counts of section 3 are estimates.

## 7. Who decided what

**The maintainer:** the repository's rules (section 5), the benchmarks before the tests
(2026-12-15), and the details of the test code left to the agent (2026-12-27).

**The agent, under that delegation:** the steps and their order, the four folders, the size and
time orientations, the changed equations as the main proof, and `dev-alex` as the base. Also no
wait for the core cut: the orientation of 2026-11-12 ([consolidation.md](consolidation.md) §1)
put the tests after it, and the maintainer reopened them on 2026-12-15 while the cut is paused.
