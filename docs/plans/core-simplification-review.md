# The core simplification: an independent first pass

**What it is:** a second, independent review of what to simplify in the core, written as a
first pass in the maintainer's place (2026-12-07). It reads the clean-room review's final
proposal (`cleanroom/FINAL.md` on the branch `claude/cleanroom-run`) against the code, the
course notes and the research use, and says for each piece whether its weight is an accident
of the order things were built in, or a pattern kept for a reason.  
**Where it sits:** an input of the maintainer's pass over the features and of the core cut
([TODO.md](TODO.md) §1.12), beside [consolidation.md](consolidation.md) and the clean-room
reports. It decides nothing.  
**The frame** (the maintainer, 2026-12-07): the catalog is not the target, a good catalog
costs little to keep. The concern is the core, which grew large and complex. Simplify what
grew layer by layer; keep what was decided for a reason (a clearer teaching split, a
preference, a backend split that is future-proof).

## 1. How it was done

- **The proposal:** the clean-room's final document (three rounds and the completeness
  critic's corrections), its blind readability review, and [consolidation.md](consolidation.md).
- **The use:** the GRO860 notes, the robotics notes, the teaching repository's course lists
  and notebooks (95 files on its newest branch), the website, and the research code.
- **The code:** two reviewers read today's library (`dev`, `0.4.0`) and the integrated
  prototype (`cleanroom/integrated/` on the clean-room branch) side by side, one on the spine
  (system, diagram, wiring, compile, the sampled loop, parameters, facades, simulation,
  blocks), one on the task and solver side (the mathematical objects, the planning problem,
  the judge, the planners, the optimizer, learning). Neither was shown the clean-room's
  reports or conclusions.

**Limits:**
- the reviewers' line estimates are rough (raw lines, not the clean-room's code-line counter);
- the spine reviewer could not run the prototype (no SciPy or JAX on its side), so the
  prototype's speed and number claims are the clean-room's own; the planning reviewer ran one
  value-iteration case on both sides;
- the checkouts were shallow, so "why it was built" comes from the docs and the code, not from
  commit messages;
- graphics, control and analysis were not reviewed independently;
- the GRO501 notes and the research repositories outside this session were not read.

## 2. The big picture

**Do not adopt the prototype as a rewrite; use it as a list of about ten targeted refactors on
today's code.** It is right about where the accidental layers are, and wrong about how small
the result can be.

- **"7.6k lines replace the core" does not hold.** The prototype's spine (about 2.7k lines)
  stands on about 9k lines of today's code it imports unchanged: the whole wiring layer, the
  parameter trees, the blocks. On the planning side it replaces about 12k of 29k lines and
  borrows the rest (the mathematical objects, the three problem layers, the score record, the
  planner base, the MPC block, all of learning).
- **It drops things that are taught or used in research:** multi-rate loops, the held command
  as state, non-box sets in collocation, the textbook loop of value iteration, most of the
  messages a student reads on a mistake.
- **Its own blind readability review scored today ahead:** 11 pairs to 9, 5 ties. The
  prototype shows more of the math with less machinery; today's code is in the house form
  (RULES §5).
- **A realistic size:** the spine from about 19k to 12–13k lines, the planning side from about
  29k to 20–22k, with no feature lost. That is roughly 15k of the library's 83k lines. The
  clean-room's "50 to 56 % of today" needs cuts this pass would not make.

**What the material says the core must serve:**
- **Teaching** leans on a narrow path: plant → problem → planner → `ctrl @ plant` → plot.
  `compute_trajectory` appears in 71 of 95 teaching files, `PlanningProblem` in 38, an explicit
  `DiagramSystem` in 13, `MathematicalProgram` in 3.
- **Research** leans on the other end: large wired diagrams with named ports, parameters as
  data, gradients and the compiled path, sampled multi-rate loops, sets and fields as
  constraints and costs, estimation in the loop.
- The layers to remove are the ones neither side asked for, which grew between the two.

## 3. What to simplify, and what to keep

"Proposal" is the clean-room's final pick. Line figures are raw lines, about.

### 3.1 Simplify: the weight is an accident

| Piece | Proposal | Verdict | Why |
| --- | --- | --- | --- |
| **Nine evaluator classes, three plan records, three compile functions** (`core/compile/`) | One `Compiled` class, one plan that walks nested diagrams by path | **Simplify as proposed** | `compile_step_diagram` is documented as "the step twin" of `compile_diagram`; the same signal sweep is written in `evaluators/diagram.py` and twice in `evaluators/discrete.py`. A static block is a diagram with no state, a leaf a diagram of one block. About 4,000 → 1,600 |
| **The interpreted `DiagramSystem.f` beside the compiled one, and `flatten=`** | Drop both | **Simplify as proposed**, with the compile's cache made explicit | Three answers to "what is a nested diagram": the flow plan calls a nested diagram's interpreted `f` as an opaque block, `flatten=True` fixes it but renames the parameter keys, the step compile refuses it and the sampled compile always flattens. A PID loop on the cart-pole nested one level, on NumPy: interpreted 65 µs, compiled 90 µs, compiled flat 46 µs (median of 5 × 2000 calls, one cloud machine). Nothing in the examples, the tutorials or teaching passes `flatten=` |
| **Four rollouts** (`rollout`, `rollout_dense`, `rollout_with_cost`, `rollout_batch`) and three "one period of the plant" | One `rollout(record=, rate=)` | **Simplify**, the batch form kept | The same preamble repeated in seven places; three files use the batch form |
| **`SampledSystem(kind=)`, the plant wrapper, `NativeSampledSystem`** | Drop; the plant is integrated inside the tick | **Simplify as proposed** | A string mode that changes behaviour (the build rule of CONSTITUTION §6 forbids one in `params`; this is the same pattern in a constructor), with `with_steps`, `replace_plant`, `with_plant_steps` and `stepped_view` behind it. No kept file passes `kind="plant"`. The sampled diagram also compiles inside `step` and `h`: 637 µs a call against 115 µs compiled once |
| **Each transcription written twice** (`transcribe` and `transcribe_jax` in `direct_collocation.py` and `shooting.py`) | Once, on `xp` | **Simplify as proposed**, with what it dropped restored (below) | The clearest win. The proposal's collocation defect is one commented line, `x_{k+1} − x_k − (h/2)(f_k + f_{k+1}) = 0`. About 2,800 → 900–1,000 |
| **Three layers between a program and SciPy** (`Optimizer` → backend adapters → program evaluators; three loops for one first-order law) | One module | **Simplify, less far** | Keep a user's own `grad_J` and `jac_g` (a teaching script passes them), a callback and a tolerance on the native methods, and the program as a step system (the planned "convergence as stability"). About 2,700 → 500–600 |
| **`planner.solve(params=)` by rebuilding the planner** (`planner_at`, `problem_with`, `rebuilt_on` in six planners) | Drop | **Simplify as proposed** | A second way beside the compiled face's `solve(params=)`, which is what the tutorials use; only tests call the first |
| **The judge's formula written twice** (`score_run` in `evaluation.py`; `step_evaluation` in `step_model.py`) | Not covered: the proposal borrows both | **Simplify** | The duplication that matters most for "one judge": finite, margins, failed, reached and the failure charge are derived twice, once traceable and once in a Python loop. The step model's rollout returns a `Trajectory` with its running cost, and `score_run` scores it |
| **The failure price's derived default** (about nine functions in four files) | Not covered | **Simplify, on the maintainer's ruling** | Every caller found passes the number (`failure_cost=`, `out_of_bound_cost=`); requiring it deletes the default's machinery. It changes a public default |
| **The episode rule in three places** (`RolloutEnvironment.step`, `Sys2Gym.step`, `ProblemEnv.step`) | One, on the step model | **Simplify**, after the Stable-Baselines3 notebooks' retirement is decided | Reward, failure charge and terminal cost are written three times, and `Sys2Gym` clips and truncates differently |
| **Solver classes with three entry points each** (`integrate`, `integrate_forced`, `integrate_input`) | Functions, one `u(t)` | **Simplify**, the small tables kept (below) | `Simulator.solve` branches three ways to pick one; one input normaliser removes two |
| **Logic inside the facades** (about 100 lines of real work in the step simulation's `compute_trajectory`) | Verbs inline on `System`, one section per kind | **Simplify differently** | CONSTITUTION §4.3 says a facade delegates. Move the logic to the simulation package first; grouping by topic or inline is the maintainer's taste |
| **Dead helpers** | — | **Simplify** | `resolve_standard_feedback`, `StandardFeedbackWiring`, `remap_params_nested_to_flat`: tests only |

### 3.2 Keep: the weight has a reason

| Piece | Proposal | Verdict | The reason |
| --- | --- | --- | --- |
| **The held command in the loop's state** | Dropped in round 1, restored in round 3 | **Keep** | The textbook sampled-data state `(x_p, u_k)`: a hold is memory, and in the state it keeps the tick a pure map. Without it an MPC loop was re-solved at every drawn frame (4,973 solves against 600, the clean-room's measure) |
| **Multi-rate loops** | Not built | **Keep** | Tutorial `advanced/01` teaches them, two teaching scripts run them, the research needs them |
| **NumPy and JAX on one equation path** | Kept | **Keep** | The two-audience guarantee (CONSTITUTION §3). Most teaching runs NumPy; the research and the planners run JAX |
| **The parameter tree with a shared part held once** | Plain attributes in round 2, reverted by the critic | **Keep the contract** | The ruling of 2026-12-01: a car that is the plant and a constraint's system is one dict at both paths, so an edit or a gradient acts once. Its inside may be over-built (about 400 lines guard assignment); one question settles it: must a whole-tree assignment preserve sharing, or is an item write enough? |
| **The wiring layer and `closed_loop`** | Keep now, rewrite later to about 300 lines | **Keep, no rewrite** | `closed_loop` reads top to bottom like the textbook loop and is used in 14 kept files. The prototype could not replace the layer, and the rewrite's size was never measured. Trim the dead helpers and the flatten support, about 400 lines |
| **Value iteration's textbook loop and the step model under the grid** | Tables always precomputed, Euler on `sys.f` directly | **Keep** | `dp.py` is the reference of RULES §5, and the proposal's loop reads precomputed tables where today's writes `f` and `g` inside the two `for`s. The GRO860 notes teach stochastic and minimax problems, which the step model carries. Merge only the table builders written twice |
| **One step model under value iteration, RL and the judge** | Borrowed | **Keep** | The stage cost `∫₀^dt e^{−ρτ} g dτ` being the same number in all three is the fair comparison. The class may fold into the step problem; the one `transition` stays |
| **Compile-time checks with messages** (shapes, declared inputs, the parameter tree, the not-traceable error) | Mostly dropped | **Keep** | What a student reads on a wrong shape or key. The prototype reshapes blindly and falls back to NumPy on any exception |
| **The judge's held-plan rule and its refusals** | Dropped | **Keep those that guard a silent wrong number** | The prototype's check that a tuned leaf is not a drawn one has an empty body |
| **The frozen compiled form** | Drop, then keep | **Keep** | The maintainer's ask, and about 20 % on the rollouts that MPC, MPPI and trajectory optimization run (the critic's measure) |
| **The MPC as pure blocks on the compiled face** | Borrowed | **Keep** | Purity is what lets a gradient pass through an MPC loop |
| **The counter-based sampler and the field's conversions to a set and a cost** | Borrowed | **Keep** | The sampler keeps noise blocks pure and identical on both backends; the conversions carry the planned safety filter and terminal sets |
| **Solver presets, `port=`, the discontinuity warnings** | Presets and warnings dropped | **Keep** | Small tables, each with a user |
| **MPPI on the rollout environment** | Its own RK4 rollout | **Keep** | The planned stochastic branch needs the environment's sources and failure rule |
| **Non-box `X` and `U`, `X0`, set parameters and time in collocation** | Dropped | **Keep** | Lost features, restored inside the single-source transcription |
| **Tabular Q-learning, SARSA, Monte Carlo, REINFORCE, actor-critic** | Drop | **Keep** | No notebook uses them yet, but the GRO860 notes teach each, and their to-do plans companion notebooks. SAC is the maintainer's call |
| **The `StepSystem` family** | Kept | **Keep** | No notebook imports it, but GRO860 is written in `x_{k+1} = f_k(x_k, u_k, w_k)`, and it is invariant 1 |
| **The catalog** | 51 → 36 plants | **Not a target** | The maintainer's frame |

### 3.3 Left for later

| Piece | Why |
| --- | --- |
| **Graphics** | Not the core; the one plotting contract and the Plotly ruling are recent and deliberate; not reviewed here |
| **Control and analysis** | The proposal's PID family and `linearize` read better in its blind review; not reviewed here |
| **The tests** | Rebuilt after the cut, as planned ([consolidation.md](consolidation.md) §9) |

## 4. Where this pass differs from the clean-room

- **Value iteration and the judge.** The proposal treats their bulk as accretion; part of it is
  fixed defects and the discrete-problem contract.
- **The size target.** Each refactor is judged on whether the code reads better, not on
  reaching a line count.
- **The wiring layer.** No rewrite.
- **Reinforcement learning.** The small textbook methods stay, for the notes.
- **Agreed:** the defects the clean-room reproduced on today's code (the swing-up stopping
  infeasible at 100 iterations, `linearize(eps=)` ignored under JAX, value iteration at the
  edge of the feasible set, the Riccati sweep holding `A(t)` at the left sample) are fixed
  first, on today's code.

## 5. A suggested order

Each step is behaviour-preserving against seeded baselines (AGENTS.md's recipe); the
clean-room branch holds runs of today for the examples and the course notebooks.

1. The reproduced defects, one commit each.
2. One compile; the interpreted path and `flatten=` leave.
3. The sampled layer without the wrapper, the hold in the state and multi-rate kept.
4. Each transcription once; the optimizer in one module.
5. One scoring formula; the planner's rebuild machinery leaves.
6. Simulation's solvers as functions; the facades' logic moved out.

## 6. Two observations from the course notes

Not recommendations; each reverses nothing by itself.

- The GRO860 notes write the terminal cost `g_N` or `g_f`, never `h` (there `h` is the
  observation), and the discount `α`. Minilink writes `h` and `gamma`.
- The grid's value iteration has no expectation over a disturbance; the notes teach stochastic
  dynamic programming, on paper only.
