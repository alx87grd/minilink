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
| Test functions | 2,489 | 749 |
| Lines of the tests | 50,100 | 19,300 |
| `pytest -n 4`, first run | 6 min 02 s | 3 min 41 s |
| `pytest -n 4`, later runs (JAX keeps what it compiled) | 6 min 02 s | 1 min 02 s |

Three stress tests, on breaks that played no part in the choice:

- **112 more breaks of one line,** each run against both suites: the old one noticed 67 and
  the new one 58. Nine of the ten that only the old suite saw have their test again; the
  tenth is a refusal in the drawing code.
- **52 bugs written by hand** by an independent reviewer (a wrong discount, a stale cache, a
  plan shifted twice, a planner that reports a success it does not have): 28 passed the new
  suite, and 16 of them passed the old one too. Each has its test now, and the tests of its
  own package notice each of the 52.
- **51 more, by another reviewer, on the finished suite:** 29 that change a result passed it,
  and 19 of them passed the old one too. Each has its test now. One more shows in no result:
  a phase off by a full turn, folded afterwards.

## 2. What was deleted, and is no longer checked

The rules themselves stay in RULES and are read in review. Four of these checks were ruled to
stay on 2026-12-15: no other tool named in public prose, the knobs of a demo, the imports of a
tutorial, a test for every public name. The maintainer's ruling of 2026-12-28, that a remark
on wording or style is not a test, replaces that one.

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
| The text of messages, prints and legends (every public object still has to print); the inner steps of the renderers | an error is checked by its type and one key word |
| How a drawing looks: line opacity, dashes, palettes, widths, legend keys | seen at a glance; every plant, primitive and plot layer still has to draw on each renderer |
| Most tests of the test tools and of the benchmark tool itself | the tools fail in plain sight |

## 3. What could still go **[ask]**

| Check | What it gives | What it costs | Recommendation |
| --- | --- | --- | --- |
| The textbook style scan (`tests/repo/textbook_style.py`) | stops a pseudo-private method or a flat matrix from entering the library | 500 lines and an allowlist | keep: it corrects the agents |
| Every exported name has a docstring and a page in the docs | the API site stays complete | a new name needs both the same day | keep |
| The click-to-run scripts of `tests/run/` | the checks without a terminal | about 250 lines | drop the ones the maintainer does not click |
| Python 3.10, 3.11 and 3.13, Windows and macOS on a pull request into `main` | the students' laptops | machine time only | keep |

## 4. What no test notices yet

`python -m tests.breaks <module>` lists them for any module. The known ones that change a
number: the step-size hints of the cars, the edges of the grid distance, the RRT* radius
constant, the variance factor of a fitted parameter. Each is a row to add when its module is
next changed.
