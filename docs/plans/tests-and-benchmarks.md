# The tests: a small core first, then the trim

**What it is:** how the test suite gets smaller and stronger. Ruled by the maintainer
(2026-12-27), after two independent reviews: the missing checks are written first, the slow
tests are shortened, the low-value ones are cut, and the other old tests go only when their
module is simplified. The details of the test code are the agent's.  
**What it is not:** a rebuild. `tests/unittest/` stays, and shrinks module by module.  
**Beside it:** the levels and the commands, [`tests/README.md`](../../tests/README.md); the
benchmarks, [`benchmarks/README.md`](../../benchmarks/README.md); the usage of each feature,
[consolidation.md](consolidation.md) §13; the first review, [test-suite-review.md](test-suite-review.md).

## 1. What was measured

On a cloud machine (4 cores, Python 3.13, JAX 0.12.2), 2026-12-28, on `dev-alex` (`64c0dcec`).

- **The size:** 89 test files and 48 218 lines.
- **The time is in few cases:** 281 cases over 2 s take 81 % of it.
- **Most tests overlap:** 1 768 of the 2 304 test functions run no library statement that
  another test does not also run.
- **A line that runs is not a line that is checked.** 993 signs were flipped in the equations of
  the library, one at a time, and the old tests that run the line were run, up to 15 s of them
  per flip: 622 flips were noticed. With the core of section 2, 846 are; in the catalog's plants,
  404 of 449, against 265. The rest are mostly drawings, guards and symmetric terms; section 5
  names the ones that change a number.

| | Before | With the core and the first trim |
| --- | ---: | ---: |
| Cases | 3 528 | 3 496 |
| Test time | 2 584 s | 1 768 s |
| On 4 workers | 13 min 19 s | 7 min 35 s |

Six of the slowest cases moved to the `slow` tests of the nightly run; the others that weighed
most are shorter.

## 2. The core

`tests/math/` holds the numbers: each value is worked out in the test, from a closed form, a
textbook or the geometry of the body, and never from the library.

| File | What it checks |
| --- | --- |
| `test_plant_physics.py` | the catalog plants against Newton's law or d'Alembert's principle, at one general point; the tires, the sensors of the cars, the pushed block |
| `test_law_equations.py` | the control laws, the observer, the affine models, the sampled cost |
| `test_learning_targets.py` | the losses and the targets of PPO and SAC, the densities of the policies |
| `test_compile.py`, `test_simulation.py`, `test_optimization.py`, `test_trajectory_optimization.py`, `test_mpc.py` | the engines, against closed forms and convergence orders |

Two defects came out of it: the rotating cart-pole missed the centrifugal terms of its pole,
and the plane at rest did not linearize on JAX.

## 3. How a test is written

- **The expected value is worked out in the test.** "NumPy and JAX agree" never stands alone on
  an equation: both would be wrong together.
- **At a general point:** every state, rate and input nonzero, no two parameters equal, so that
  each term counts.
- **A new plant or law is a row** of the tables of section 2, not a file.
- **A new test shows what it catches:** change a sign in the equation, see the test fail.
- **A case takes under 2 s,** or shares a compiled function; over 15 s it is marked `slow`.
- **A refusal** is checked by its error type and one key word.

## 4. How an old test leaves

1. Its module is being simplified, or it is one of the cuts of section 5.
2. If it checks a number, change the equation it guards and see another test fail. If none
   does, write the missing row first.
3. Delete it in the same pull request as the change of its module, with the lines and the time
   before and after in the description.

**The agent stops and asks when** a check needs a change of a public behaviour, or when a public
feature would lose its last test.

## 5. What is left

| Work | When |
| --- | --- |
| The renderers' internals and the printed text: one table of "every plot returns its record on every renderer" | the next trim |
| The tests of options no consumer reaches ([consolidation.md](consolidation.md) §13.7) | with their module |
| The twin NumPy and JAX classes, merged on the `backend` fixture | with their module |
| The code of `README.md` and the kept examples run with their results checked, not only without an error | before the freeze of the API |
| The equations a sign flip still passes: the step-size hints of the cars, the start time in a plan's time-varying constraints, the grid distance's edges, the RRT* radius constant, the variance factor of a fitted parameter | with their module |

## 6. The repository's own rules

Ruled by the maintainer (2026-12-15). A rule stays when breaking it is invisible in a diff; a
name pinned in a list is dropped, since the diff already shows the change.

| Rule | State |
| --- | --- |
| Doc links, packaging, every public name has a test, no leading underscore, no other tool named, the tutorials' import allowlist, the demos' knob count | stay |
| The vocabulary lists | cut: the retired words and the placement of helpers left; the arguments passed by position, the named values and the shortcuts' keywords stay |
| The textbook style check | stays, to become a lint outside pytest |
| The teaching surface, pinned name by name | to reduce: the list generated from the facades |
