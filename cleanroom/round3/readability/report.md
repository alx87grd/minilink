<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Stage E: a blind readability review of the integrated prototype

## In short

I compared 25 pairs of the same equation path: today's code in `minilink/` and the proposal's (22 from `cleanroom/integrated/`, 3 from round-1 prototypes where the integrated package has no counterpart). Each pair's two bodies were copied unlabeled. I scored each pair and chose the side I would teach from before opening the key.

- **Result (measured, my scores):** the proposal wins 9 pairs, today wins 11, and 5 are ties. On the 22 integrated pairs alone: proposal 7, today 10, ties 5.
- **Where the proposal wins, it wins by design:**
  - the PID family with no optional-state flags (strong);
  - a 26-line `Simulator.solve` against 91 lines (strong);
  - the RRT loop written as sample, nearest, extend, add, goal;
  - the trajectory cost written out as its running and terminal terms;
  - plain axis calls instead of a figure-description layer;
  - linearization with A, B, C, D as four named Jacobian lines.
- **Where it loses, it is mostly form, not design:**
  - several bindings packed on one line;
  - equations on the `return` line;
  - backend dispatch and a jit cache written inline;
  - lazy imports with no reason given;
  - lines up to 204 columns;
  - fewer comments.

  The value-iteration backup loses most clearly against `dp.py`. Rewritten in RULES §5's six blocks with its design unchanged, it gives the same `J` and `π` to the bit and grows from 21 to 37 code lines (measured).
- **Line counts:** today's library is formatted at 88 columns; the prototype is not. Formatted at 88, the integrated package grows from 5,035 to 6,944 code lines (+38 %, recounted). Every prototype line figure in rounds 1 to 3 should be restated this way before it is set against today's code.

The criterion totals (today against proposal, 25 pairs, 1 to 5 each) show the split:

| Criterion | Today | Proposal |
| --- | ---: | ---: |
| RULES §5 form (six blocks, one binding a line, no equation on `return`, 5.22 comments, no textbook step in a helper) | 93 | 78 |
| CONSTITUTION §1.2 (the equation visible in the textbook's symbols) | 85 | 99 |
| Likeness to `dp.py` (commented algorithm blocks) | 95 | 86 |
| §1.3 simplicity | 77 | 101 |

The proposal shows more of the math and less machinery. Today writes what it shows in the house form. The bar asks for both.

## 1. Method

1. **Choosing the pairs, by name only** (`pairs_spec.py`). The brief's list: a plant's `f`, a mechanical page, the control laws (PID, LQR), the linearization, the simulator's step, a transcription's defect, value iteration's backup, MPPI's update, a planner's loop and a figure function. I added the neighbours that make each comparison fair (the PI class, the trajectory feedback, the judge's run, the compiled rollout, policy evaluation).
   - The integrated package borrows today's catalog plants and has no mechanical page, LQR design or linearize of its own. For those I used:
     - round 1's core-A `MechanicalSystem.f` (`cleanroom/core-a/prototype/abstraction.py`);
     - round 1's control `lqr` and `linearize` (`cleanroom/control/prototype/`). Stage C2 says the integrated control is to adopt these.
   - No impedance law exists on the proposal side, so impedance is not paired.
2. **The order rule, fixed before any body was read** (written in `extract_pairs.py`'s docstring): each side's text gets a SHA-256 hash, and the side whose hex digest sorts first is shown as A. The bodies are in `pairs/NN_name/A.txt` and `B.txt`; the key is in `sealed/key.json`.
3. **Scoring** (`scores.json`, committed in dc3a8d67e before the key was opened): each body scored 1 to 5 on the four criteria above, a verdict (the side I would teach from, and how strongly), and a one-line reason.
4. **Reveal** (`reveal.py` → `reveal.tsv`). Only after it did I read the round reports' own readability verdicts.
5. **Non-blind checks after the reveal:**
   - a mechanical count of the RULES §5 faults on both whole sides (`audit_form.py`);
   - both sides recounted at 88 columns;
   - one restyle to test whether a loss is style or design (`restyled/`).

**Limits of the blinding:**
- I chose the pairs by function name, so where the names differ (`backup_of`, `passes_of`, `equalities`, `flow_step`, `draw_bode`) I knew which side was which.
- I read `dp.py` before scoring, as the brief requires, so today's side of pairs 18 to 20 was recognizable.
- The prototype's long lines betray it.
- Ruff printed two fragments (pairs 04 and 05) before I scored.
- There was one scorer and no second reader. The verdicts are one reviewer's judgement, with the reason for each written down.

## 2. The pairs, revealed

"Proposal" is the integrated prototype unless marked "round 1". Each verdict names the side I would teach from.

| # | Equation path | Proposal's source | Winner | Why (short) |
| --- | --- | --- | --- | --- |
| 01 | linear `f` | `core/linear.py` | tie | identical text |
| 02 | linearized `f` | `core/linear.py` | tie | identical text |
| 03 | discrete linear step | `core/linear.py` | tie | identical text |
| 04 | mechanical `f` | round 1 core-A | proposal, slight | the whole page in one `f` in q, q̇, q̈; today splits it into `forward_dynamics` + `f` and writes v for q̇ (today's split is the better library shape) |
| 05 | PID `f` | `control/laws.py` | proposal, strong | two rate lines; today hides τ ṁ = m − m_f in a helper (5.3 forbids it) and builds the law across optional-state `if`s |
| 06 | PID `ctl` | `control/laws.py` | proposal, strong | the law and its limits in one commented line; today rebinds the block's input `u` to the command |
| 07 | PI class | `control/laws.py` | proposal, moderate | today's PI is a flag subclass of PID with no equation on its page |
| 08 | trajectory feedback `ctl` | `control/feedback.py` | today, slight | the proposal writes `u − x_d` with `u` the state, uncommented, and puts an `xp.where` for `K_after` in the gain line |
| 09 | `lqr` design | round 1 control | today, slight | today names `A`, `B` before `K = lqr_gain(...)`; round 1 folds them, with `atleast_2d`, into the call |
| 10 | `lqr_trajectory` | `control/feedback.py` | today, moderate | today writes the Riccati ODE in the comment and loops plainly; the proposal uses comprehensions and puts the equation in the docstring. The proposal's interval mean is the better numerics |
| 11 | `LQRPlanner.solve` | `planning/lqr_planner.py` | today, slight | the proposal builds the controller with `lqr()`, then computes `P` and `K` again beside it: the math it shows is not the controller's source |
| 12 | `linearize` | round 1 control | proposal, moderate | A, B, C, D as four named Jacobian lines; today hides them in `linearize_matrices` |
| 13 | the RK4 step | `core/sampled.py:flow_step` | today, slight | the proposal returns equations, dispatches on `type(x).__module__`, imports jax lazily with no comment, and names the period `h` and the substep `dt` |
| 14 | `Simulator.solve` | `simulation/simulator.py` | proposal, strong | input, run, record, return in 26 lines against 91 |
| 15 | compiled rollout | `core/compile.py` | today, moderate | the proposal caches jits inline (keyed on `id(rate)`), imports jax twice with no comment, and branches on kind inside the step |
| 16 | collocation defect | `planning/trajopt.py:equalities` | today, moderate | the proposal crams the defect into one line with reshape and transpose, and puts two transcriptions and the boundary rows behind a string switch. Today has the right beats, but its defect equation sits in a helper |
| 17 | trajopt objective | `planning/trajopt.py` | proposal, moderate | the Bolza cost written out as running and terminal terms; today hands it to a helper |
| 18 | VI backup | `planning/value_iteration.py:backup_of` | today, strong | `dp.py` is the reference form; the proposal is a closure factory over three engines with packed bindings and an uncommented double loop |
| 19 | VI sweep | `value_iteration.py:sweep` | tie | the proposal shows the algorithm in 35 lines but leaves its clean-up line uncommented; `dp.py` is fully commented, but half its 107 lines are engine plumbing |
| 20 | policy evaluation | `value_iteration.py` | tie | the proposal shows x + f dt and g dt but packs them into comprehensions; today reads as blocks around a helper |
| 21 | MPPI update | `planning/path_integral.py:passes_of` | today, slight | today labels sample, score, weigh, update; the proposal reads `self.` fields in math lines and leaves `eps = V − U` unexplained |
| 22 | RRT loop | `planning/rrt.py` | proposal, moderate | sample, nearest, extend, add, goal as blocks (RULES 5.26); today hides them in methods. The proposal indexes edges as anonymous tuples |
| 23 | judge run | `judge.py` | today, slight | the proposal packs four bindings on one line and returns tuples of two different lengths |
| 24 | Bode figure | `graphics/linear.py:draw_bode` | proposal, moderate | plain axis calls against today's figure-description layer of panels, layers, traces and nested tuples of reference lines |
| 25 | `plot_bode` verb | `graphics/verbs.py` | today, moderate | the proposal keeps a borrowed-renderer fallback in a three-line call, a one-letter module alias with no reason, and lines past 100 columns |

The scores per criterion and the full reasons are in `scores.json`; the joined table is `reveal.tsv`.

## 3. What the losses are: style or design

**Fixed by a style pass, design unchanged:** 08, 10, 13, 18, 21, 25.
- 18, the clearest loss, was rewritten as a test (`restyled/value_iteration_backup.py`):
  - one `backup_of` that picks the engine, plus `backward_step_table` and `backward_step_loop`, each in the six blocks with its equation comment, the transition-matrix design kept;
  - `J` and `π` are bit-identical to the integrated planner on the table engine (61 × 61 grid) and on the loop engine (21 × 21 grid), after 300 sweeps (`restyled/check_restyled.out`, measured);
  - the function goes from 21 to 37 code lines (+76 % on that function, recounted). I would score the restyle 5/5/5/4, level with `dp.py`.
- 10 keeps its better numerics (A and B held at each interval's mean) in today's layout.
- 25's fallback goes once the renderers are built.

**The losses that are design, findings against the proposal:**
1. **One `equalities` for every transcription (16).** Collocation and multiple shooting are taught as two methods; a string switch merges them. The bar of `cleanroom-run.md` §2 rejects this ("merges two things a student learns as two"). The alternative is one defect function per transcription, as today, with the defect written inline (not in today's `trapezoidal_defect` helper).
2. **`LQRPlanner.solve` delegates to `lqr()` and recomputes beside it (11).** The planner should build `StateFeedback(K, …)` from the `K` it shows. It also drops today's discount handling, which is a separate question of scope.
3. **The compiled rollout's inline jit cache (15).** It is keyed on `id(rate)` and rebuilt per run. That is also stage D2's cause 3 (380 compiles in the drone example). One helper that caches the compiled run fixes both.
4. **The judge's run returns tuples of two different lengths (23).** The constitution asks a tool to return the object: today returns a `Trajectory`.

**What today loses by design** (the proposal's case stands):
- the PID family's optional-state flags, with the filter and anti-windup equations in helpers (05–07);
- the Jacobians hidden in `linearize_matrices` (12);
- the solver-backend classes behind `Simulator.solve` (14);
- the objective in a helper (17);
- RRT's steps hidden in methods (22);
- the figure-description layer (24).

## 4. The form count, non-blind (`audit_form.py`)

Mechanical faults per 100 code lines (check-1's counter). Today's side is the set of modules the integrated package replaces (BORROWED.md); the proposal is the integrated package without the activation (measured).

| | Today (21,179 lines) | Proposal as written (4,811) | Proposal formatted at 88 (6,604) |
| --- | ---: | ---: | ---: |
| lines over 88 columns | 3.8 | 15.5 | 5.6 |
| packed bindings (`a, b = x, y`) | 0.3 | 1.2 | 0.9 |
| equation or array on `return` | 0.8 | 2.1 | 1.5 |
| lazy import with no comment (5.27) | 0.1 | 1.5 | 1.1 |
| function of five or more statements with no docstring | 0.4 | 1.5 | 1.1 |
| comment lines | 10.4 | 7.2 | 5.2 |

Per area (`audit_form.txt`), the proposal's control and simulation are closest to today's form; trajopt, the judge and core are furthest.

## 5. The line width: every prototype count needs restating

Today's library is formatted at 88 columns (`ruff format --check`: 284 files already formatted; `pyproject.toml` line-length 88). The integrated package is not: 807 physical lines run past 88, and the longest is 204. Recounted after `ruff format --line-length 88` on a copy (`prototype_lines_formatted.txt`):

| Prototype | Code lines as written | At 88 columns |
| --- | ---: | ---: |
| integrated package (whole) | 5,035 | 6,944 |
| round 1 core-A | 969 | 1,147 |
| round 1 core-B | 1,039 | 1,162 |
| round 1 simulation | 416 | 426 |
| round 1 trajopt | 771 | 1,016 |
| round 1 planners | 986 | 986 |
| round 1 control | 796 | 796 |
| round 1 graphics | 978 | 1,466 |

Stage B1's counts reproduce the "as written" column. Set against today's code, those counts favour the prototypes by up to 50 % (graphics). Beyond the formatter, a style pass to RULES §5 adds about 5–10 % (estimate, from the restyle in §3 and the loss list). That puts the integrated package at about 7,300–7,600 code lines (estimate) for what it covers.

## 6. Against the round reports' own readability verdicts (read after the reveal)

| Round claim | This review |
| --- | --- |
| Planners, value iteration hard cut "R 5", "read beside dp.py" | Contradicted for the backup: same equations, form far below `dp.py` (pair 18). The sweep and policy evaluation tie |
| Control, "each law reads as its equation" | Confirmed for PID and PI (05–07). Not for `lqr_trajectory` or `TrajectoryFeedback` (08, 10) |
| Simulation, "readability much better" | Confirmed (14, strong) |
| Graphics, readability 4 against today's 2, "no description layer" | Confirmed for the figure (24). Not for the `plot_bode` verb in its integrated form (25) |
| Core-B, "the compile reads as block-diagram algebra" | Not borne out by `Compiled.rollout` (15) |

## 7. What this means for the proposal

- The designs hold up on readability. Every loss of the proposal has a fix that keeps its design (§3). The four design findings are small changes inside a pick, not reversals of one.
- The proposal is a draft below the house form. Before its line counts are set against today's, it should be formatted at 88 and given the six-blocks pass. Stage F should state the size in that form (§5), or mark it as as-written.
- `dp.py` remains the reference. The integrated value iteration should take its backup's form from it (as `restyled/` does), not the reverse.

## 8. Not verified

- A second blind reader: the scores are one reviewer's.
- The size of the style pass on the whole package: only one function was restyled, so the 5–10 % is an estimate.
- Catalog plants: neither the integrated package nor any round rewrote a plant's `f` (the gaps-catalog prototype rewrote only the looks), so none could be paired.
- An impedance law: none exists on the proposal side.
- Readability of the tutorials, jaxnet or workbench code on the prototype: not reviewed.

Textbook check: this stage changed no library math. The restyled backup was read beside `dp.py`'s `backward_step_table` and matches its six blocks.

## Files (on `claude/cleanroom-run`, `cleanroom/round3/readability/`)

- `pairs_spec.py`, `extract_pairs.py`, `pairs/`, `sealed/key.json`: the pairs and the sealed key.
- `scores.json` (committed blind in dc3a8d67e), `reveal.py`, `reveal.tsv`.
- `audit_form.py`, `audit_form.txt`, `audit_form_formatted.txt`, `prototype_lines_formatted.txt`.
- `restyled/value_iteration_backup.py`, `restyled/check_restyled.py`, `restyled/check_restyled.out`.
- `JOURNAL.md`.

