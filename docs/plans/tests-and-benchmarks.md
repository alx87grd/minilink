# The tests: what was cut, and what can still go

**What it is:** the design of the test suite and the choices that wait for the maintainer.
The details of the test code are the agent's (the maintainer, 2026-12-27 and 2026-12-28).  
**What it is not:** how to write or start a test. That is
[`tests/README.md`](../../tests/README.md); the benchmarks are
[`benchmarks/README.md`](../../benchmarks/README.md)'s.

## 1. The design

- **One folder per package.** A change in `minilink/control` is checked by
  `pytest tests/control`; the whole suite is for a change of the core and before a push.
- **Chosen by what each test notices.** The library was broken 2,390 times on purpose, one
  line at a time: a sign flipped, a refusal removed, a condition reversed, an argument
  dropped. A test stayed when it noticed a break that the others did not. `tests/breaks.py`
  does the same on any module, so a later test is judged the same way.
- **The equations are checked against values worked out in the test,** never against the
  other backend alone.
- **Two nets hold what is not written yet:** every public object on both backends, and one
  linear-quadratic problem with a known optimum for every planner.

Measured on a cloud machine (4 cores, Python 3.13, JAX 0.12.2), 2026-12-28:

| | Before | After |
| --- | ---: | ---: |
| Test functions | 2,489 | 724 |
| Lines of the tests | 50,100 | 19,500 |
| `pytest -n 4`, first run | 4 min 30 s | 1 min 50 s |
| `pytest -n 4`, later runs | 4 min 30 s | 45 s |

The stress test: 112 other breaks, never used in the choice, each run against both suites.
The old one noticed 67 and the new one 58. Nine of the ten that only the old suite saw have
their test again; the tenth is a refusal in the drawing code.

## 2. What was deleted, and is no longer checked

The rules themselves stay in RULES and are read in review.

| Check | Why it went |
| --- | --- |
| The names of other tools in README, the showcase and the docs page | a wording preference |
| The vocabulary lists: the words of RULES 2.7, the arguments passed by position | a wording preference |
| The number of settings at the top of a demo, with its allowlist | a layout preference |
| The imports a tutorial may use, with their allowlist | a layout preference |
| The order of the keywords of the plots, the shape of the analysis functions' signatures | a layout preference |
| Which code reads the last answer of a planner; who probes for Ipopt; the list of the JAX-only modules | a scan of the source, not of a result |
| The size of the README's GIFs, the figure builder of the README | seen when the README is read |
| Every public name appears in a test | true of a name that is only imported |
| The text of messages, prints and legends; the inner steps of the renderers | an error is checked by its type and one key word |
| Most tests of the test tools and of the benchmark tool itself | the tools fail in plain sight |

## 3. What could still go **[ask]**

| Check | What it gives | What it costs |
| --- | --- | --- |
| The textbook style scan (`tests/repo/textbook_style.py`) | stops a pseudo-private method or a flat matrix from entering the library | 500 lines and an allowlist |
| Every exported name has a docstring and a page in the docs | the API site stays complete | a new name needs both the same day |
| The benchmark harness's own tests | the speed gate cannot pass by mistake | 150 lines |
| Python 3.10, 3.11 and 3.13, Windows and macOS on a pull request into `main` | students' laptops | machine time only |

## 4. What no test notices yet

`python -m tests.breaks <module>` lists them for any module. The known ones that change a
number: the step-size hints of the cars, the edges of the grid distance, the RRT* radius
constant, the variance factor of a fitted parameter. Each is a row to add when its module is
next changed.
