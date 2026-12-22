# Is the core as simple as it should get?

An assessment, not a plan of work: it says where the core is at its right size and where a
structural simplification is worth doing. It compares three views of the same features: the
`0.4.0` release, the clean-room prototype, and the tree after the core simplification. Two
independent readers formed their own view from the three trees, one module by module and one
by following user calls across modules; this document is where they agree, where they differ,
and what was checked afterwards.

## The verdict

**Mixed: both explanations are true, in different places.**

- **The arithmetic is at its right size.** One RK4, one "plant over one period", one automatic
  step rule and one verdict formula are each written once and called from everywhere. The
  model page, the ports, the parameter contract, the mathematical objects, the wiring grammar
  and the facades should stop here.
- **The layers above the arithmetic are not.** The same period of the same plant is reached
  through three to six wrappers depending on which tool asks. Three structures carry most of
  it: the sampled problem, the walk of a diagram, and the orchestrators that run a system over
  time.
- **The prototype's halving was never on offer.** It was short because it dropped features the
  tutorials and the course notebooks use, borrowed about 9,000 lines of the release unchanged
  (the wiring, the parameters, the mathematical objects), and deleted the messages a student
  reads. On NumPy it was also 1.3 to 1.6 times slower on the loops measured.
- **The simplification pass was too conservative exactly where the prototype was right.** It
  kept every public method and every internal output identical, so it renamed where it should
  have merged. The areas the prototype rebuilt barely moved (table below).
- **What is left is real but bounded:** roughly 10 to 15 % of the compile chain, the sampled
  systems, the simulators and the planning spine, some 3,000 to 4,000 lines, with fewer
  concepts as the main gain. These figures come from reading the code, not from a merge.

Both readers are confident about where the duplication is, and less so about its size.

## The numbers

Physical lines of Python, for orientation; none is a target.

| Area | Release `0.4.0` | Prototype | After the pass | Verdict |
| --- | --- | --- | --- | --- |
| The library | 82,693 | (partial) | 81,261 | |
| `core/` | 17,989 | | 17,580 | |
| Model page and ports | 1,128 | 464 | 1,126 | stop |
| Parameter tree (`core/params.py`) | 960 | borrowed | 959 | stop on the contract |
| Mathematical objects | 3,549 | borrowed | 3,438 | stop |
| Wiring, operators, assembly | 3,348 | borrowed | 3,295 | stop |
| Compile chain (`core/compile/`) | 3,996 | 1,004 | 3,920 | rebuild the inside |
| Step and sampled systems (`core/discrete/`) | 1,388 | 201 | 1,430 | simplify with it |
| Facades | 1,861 | inline | 1,609 | stop |
| Simulators (`simulation/`) | 3,433 | 325 | 3,481 | simplify, modestly |
| Planning spine (problem, step model, judge, results) | 5,367 | judge 417, rest borrowed | 5,373 | simplify |

What a single call crosses, counted as distinct library functions entered (a tracer restricted
to the library, imports warmed first):

| Call | Release | After the pass | Prototype |
| --- | --- | --- | --- |
| `plant.compute_trajectory(tf=1)` | 83 | 81 | 66 |
| `(controller @ plant).compute_trajectory(tf=1)` | 124 | 122 | 87 |
| `((controller % dt) @ plant).compute_trajectory(tf=1)` | 211 | 233 | 85 |
| `problem.evaluate(controller % dt)` | | 349 | |
| An MPC in a sampled loop | | 374 | |
| Value iteration, `planner.solve()` | | 98 | |
| `loop.compute_cost(cost)` | | 14 | |

The pass moved nothing a call crosses. Value iteration and `compute_cost` are short and
shallow and read like the notes: they are the model of what the others could be.

## Where a structural simplification is worth it

Ranked by what a reader of the code gains.

### 1. The sampled problem is five objects deep

`PlanningProblem` → `StepPlanningProblem` (which holds two more `PlanningProblem`s) →
`StepModel` → `SampledCost` (a cost that holds the plant, the step and the solver) →
`RolloutEnvironment`. Each layer arrived with a tool: the grid needed a transition at a point,
reinforcement learning an episode, MPPI the episode's failure rule, the tutorial a discrete
problem.

- **Same mathematics:** every layer ends in the plant and `∫ g` over one period; `dt`, the
  solver and the substeps are stored in four of the five. Only the episode rule (reward,
  terminated, truncated) is reinforcement learning's own.
- **A symptom a user can hit** (checked): `problem.evaluate(PID(...))` runs, and
  `problem.discretize(0.05).evaluate(PID(...))` is refused. There are two judges with two
  reaches.
- **The simpler form:** one object for "the problem at `dt`", the one `problem.discretize(dt)`
  returns, owns the transition, the terminal cost and the rollout. The grid, MPPI,
  reinforcement learning and the judge read it; the environment keeps only the episode rule.
- **Gain:** two concepts fewer for a reader of DESIGN, an estimated 500 to 800 of about 2,500
  lines, and one judge.
- **Risk:** medium. Value iteration, MPPI and PPO numbers pass through here and the
  reinforcement-learning path is compiled, so speed and seeded numbers need a capture first.
  What tutorial `core/05` calls (`discretize`, `transition`, `terminal`, `rollout`,
  `cost_bound`) stays. No example, tutorial or course file names `StepPlanningProblem` or
  `StepModel`.
- **Size of the job:** three to five days.

### 2. A diagram is walked four ways

The interpreted `DiagramSystem.f`, the interpreted `StepDiagramSystem.step`, the compiled flow
sweep (written twice, a NumPy in-place form and a generic form) and the compiled step sweep,
with two plan records beside them. A sampled diagram's `step` answers a fifth way, by
compiling at each call.

- **Mostly the same mathematics:** gather each block's input, compute its outputs in order. A
  step block returns `x⁺` where a flow block returns `ẋ`, and the step sweep carries the
  multi-rate divisor and the hold; that part is real.
- **The simpler form:** one plan record whose operations carry an optional clock, and one
  sweep that the two evaluator families share. The two families stay as classes, as ruled:
  `t` against `k`, a rate against a map.
- **Gain:** an estimated 400 to 700 lines of the compile chain and the interpreted helpers,
  and one answer to "what is a diagram's `f`".
- **Risk:** low for the demos, since it is internal. Numbers can move at rounding level where
  a planner traces a diagram plant through the interpreted path.
- **Size of the job:** two to three days. The two readers differ here: one calls it a rebuild
  of the compile chain's inside on the flat-buffer technique the release already uses, the
  other a shared sweep under the existing classes. The second is the smaller step and does not
  close the door on the first.

### 3. Six orchestrators run a system over time

`Simulator`, `StaticSimulator`, the step simulations, the host clock runner, the planning
judge's own `simulate`, and the real-time simulator: about 3,000 lines around 275 lines of
stepping arithmetic.

- **Decided more than once:** the time grid (four builders, with three different rules for a
  step that does not divide the duration), the adaptive integration (three call sites of the
  SciPy integrator, each with its options), the coercion of the input sequence, and what is
  recorded.
- **Same mathematics** between the simulator, the step simulations and the judge: the
  evaluator's rollout on a grid, plus a record. The real-time session is different (wall
  clock, frame budget) and stays.
- **Gain:** modest, an estimated 300 to 500 lines, and the judge stops being a second
  simulator.
- **Risk:** medium. The judge must stay traceable; the grids differ in ways a user sees.

### 4. Smaller, and contained

- **Three layers from a program to SciPy** (`Optimizer`, the program evaluator, a backend
  class), and two faces of one trajectory-optimization planner. Same mathematics throughout;
  contained in one package.
- **The cost integrated beside the state** is written in three places, and **the episode
  rule** in three.

### Not next: the parameter tree

About 40 tree-building functions in 30 files re-assemble the parameter tree at each layer; one
`evaluate` builds a `ParamTree` 62 times and an MPC run crosses 53 functions of
`core/params.py`. It is the widest tax and pure bookkeeping, but it is also the riskiest to
touch: the prototype tried the cheap version (a plain dictionary), failed 68 of 92
shared-parameter tests, and its own critic reverted it. The contract stays; its inside waits
until the structures above are done.

## What looks redundant and should stay

- **The two evaluator families**, as classes.
- **The transcriptions' own cost quadrature and defects**: different mathematics from a
  rollout.
- **Value iteration's written-out tables** and `dp.py`: the reference.
- **The real-time simulator**: a different clock.
- **The guards**: 357 `require_`, `check_` and `warn_` functions, about 5 % of the lines and
  10 to 15 % of the functions in every trace. They are the messages a student reads, and part
  of the prototype's shortness was deleting them.
- **The facades**: one hop each.
- **The step-system algebra**: little used by name, but it is a contract invariant and the
  course's own notation.

## What the prototype got right, and wrong

- **Right:** one sweep for every kind of diagram, and one `rollout(record=, rate=)` that
  serves the simulator, the tick simulation and the judge. The release already has the second
  (`rollout(running_cost=, record=)` on both evaluator families); the first is item 2 above.
  Both are reachable from today's code.
- **Wrong, for this library:** it has no multi-rate loops (tutorial `advanced/01` and two
  course scripts use them), no held command as state, no single stage cost shared by value
  iteration, reinforcement learning and the judge, no disturbance sources or failure rule in
  MPPI, and no non-box sets in collocation. Its planners are short because they share
  nothing: MPPI has its own RK4, value iteration its own Euler.

## Did "keep every public method identical" hold the pass back?

Yes, and it explains the pass's small gain, not the whole gap to the prototype.

- The run's rules were byte-identical outputs and, between two options, the one that changes
  less code. Each ruling carried a list of what stays, which froze the structures above.
- The four rollouts per evaluator family were kept, though only three tutorials call a batch
  rollout and no example or course file calls any. `StepModel` and `RolloutEnvironment` are
  named by no demo and survived.
- Where the pass was free to restructure, it did: the transcriptions were unified and the
  solver classes became functions (574 to 372 lines).
- One brake was a matter of taste and is sound: merged evaluators with a switch were split
  back into a class per kind. The saving was in the shared sweep underneath, which the split
  did not need to give back.

## A cheap finding on the way

A diagram's default simulation spends about 98 % of its time recording. Measured on a PID
closed on a pendulum, one second, NumPy, median of five warm calls: 92.6 ms with the default
record, 1.7 ms with `record=None`, 0.7 ms for the pendulum alone. The simulation integrates,
then sweeps every block again at the default 10,001 samples to recover the plant's input. The
release does the same, so this is not a regression. It is a speed fix, not a simplification:
read the input off the integration, or record on a coarser default.

## If one thing is done next

Collapse the sampled-problem stack into one object for "the problem at `dt`" (item 1). It is
where the layering is deepest, where two judges disagree on what they accept, and where the
saving is concepts and not only lines. The shared sweep (item 2) is the natural second.

The bar for either is the one the rules now state: the demos, the examples, the tutorials and
the course notebooks keep doing what they do, to solver tolerance; NumPy speed is not worse;
multi-rate loops are proved first on the course scripts that use them.

## What was not checked

- The savings are estimates from reading; no merge was prototyped.
- The planners, control, learning, the catalog and the graphics were not read for this
  assessment (the graphics have their own plan).
- How often users nest one diagram inside another was not measured.
