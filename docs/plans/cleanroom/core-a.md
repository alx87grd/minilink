<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

**The core review in plain words (reviewer A)**
- **What was proven:** I rebuilt the modelling-and-compile part from scratch. It covers leaves, diagrams, the `>>`, `@`, `+` and `%` operators, the clock, the compiler and the mechanical and linear pages. It also includes the four blocks the scripts build. It comes to 1 312 physical / 882 code lines (1 441 / 969 with the 129-line harness) and carries five requirement scripts:
  - `pendulum_classical_control` and `racecar_kinematic_mppi` (two examples);
  - `cartpole_dynamic_controller` and `ode_simulation` (two GRO501 notebooks);
  - `pendulum_pid_autotuning`.

  Every number is bit-identical wherever the same scheme runs; the few exceptions stay within the stated tolerances.
- **Today's area is 20 524 / 11 219 lines.** Only about 4 400 of those sit in functions nothing in either inventory runs (1 803 tutorial-only, 2 587 never run). The rest of the size is layering:
  - two ways to evaluate a diagram (an interpreted one and the compiled one);
  - nine evaluator classes over three execution plans;
  - three diagram classes sharing a 592-line wiring mixin;
  - an assembly layer between the operators and `connect`;
  - a roles registry that reads a block's role from its port names;
  - `ParamTree`, a 960-line module mostly there so a planning problem can hold the same plant at two places;
  - the running cost computed beside the state in six functions across four modules;
  - thirteen facade mixins;
  - the sampled runner living inside the core's facades.
- **Line counts by group, today, physical / code (in `count_groups.txt`):**

  | Group | Today |
  | --- | --- |
  | A. Leaves and ports | 1 128 / 509 |
  | B. Diagrams, wiring and parameters | 4 308 / 2 353 |
  | C. Compile | 3 996 / 2 438 |
  | D. The clock | 1 388 / 716 |
  | E. Facades and printing | 2 323 / 1 378 |
  | F. Mechanical and linear pages | 1 301 / 720 |
  | F. Blocks | 1 234 / 625 |
  | G. Textbook objects (costs, sets, fields and the rest) | 4 846 / 2 480 |

- **The spectrum for the whole area, physical / code:**

  | Point | Lines | Share of today |
  | --- | --- | --- |
  | Light trim | about 13 400 / 7 000 | 65 % |
  | Middle (my pick) | about 4 600 / 2 950 | 22 % |
  | Hard cut | about 3 100 / 2 000 | 15 % |

  The middle per group: A 300 / 170, B 650 / 400, C 700 / 480, D 200 / 120, E 400 / 250, mechanical and linear pages 400 / 240, blocks 500 / 290, G 1 450 / 1 000. The middle keeps every verb (`compute_trajectory`, `linearize`, the `plot_*` family) word for word. It keeps every hard requirement and every core tutorial. Under the middle:
  - one SB3 course notebook passes `expose_state=True` and loses that keyword;
  - workbench's deep imports into the core break;
  - the boat and plane plants are rewritten onto one mechanical page.

  Groups A to F are partly measured on the prototype; group G is an estimate only, because I did not rebuild the textbook objects.
- **Thirteen decisions for you, with my pick on each:**
  1. Keep only the compiled way of evaluating a diagram.
  2. Keep one diagram class, with the step and sampled names as thin subclasses.
  3. Make parameters plain dicts, and remove the two-place plant sharing where the planning problem creates it.
  4. Drop `expose_state` (the state is always readable as `x`), accepting the keyword silently for one release.
  5. Default output dependencies to "all" for a law and none for a plant's `y`, with one check at compile that names a wrong declaration.
  6. Make the running cost a block of the loop. On the autotuning script this gave today's cost bit for bit.
  7. Make each verb one line on one base class, and move the sampled runner to `simulation/`.
  8. Replace the seven linear classes with one `LinearSystem` with an optional operating point, plus its step version.
  9. Fold `GeneralizedMechanicalSystem` into `MechanicalSystem` as an `N(q)` hook.
  10. Keep multi-rate sampling.
  11. Drop `NativeSampledSystem` and the exact hold.
  12. Keep today's noise generator, so the seeded course numbers do not move.
  13. Refuse `eps` in `linearize` unless finite differences are asked for.
- **Two defects found:**
  - `linearize(eps=0.01)` ignores `eps` under JAX. The GRO501 cart-pole notebook gets the exact Jacobian, not central differences.
  - `PID @ plant` on a plant with a wider `y` silently feeds the PID only the first entries of `y`.
- **Not verified:**
  - the textbook objects (group G); the closed loop with an observer; `problem.evaluate` with 200 trials; `Manipulator`; the games; the tutorials (none of these ran on the prototype);
  - workbench under the proposed shape;
  - speed: the racecar run is one run each (today 7.5 s, prototype 8.8 s), which is not a fair comparison. The JAX gradient, warm, median of 5, was 3.5 ms today against 3.0 ms on the prototype.

Everything behind this is in `/home/user/cleanroom-wt/core-a/cleanroom/core-a/`: `design.md`, `prototype/`, `run_requirements.py` with `run_requirements_output.txt` and `numbers.json`, and the counting scripts with their output (`count_lines.py`, `count_groups.py` and `.txt`, `never_run.py` and `.txt`, `usage.py`). `JOURNAL.md` there records the refusal, and the last push is 6d95c6ed.
