# The layer between a problem and its score: a proposal to review

**Status: ruled (§0); to build.** It follows the maintainer's second-opinion request of
2026-11-24 on the README pass and its public methods
([problem-verbs-and-batch.md](problem-verbs-and-batch.md)). The maintainer's diagnosis: the
compiled object `J = problem.compile(controller)` is the wrong shape, not the wrong name. It
is an orchestrator, a function, a factory of results and a tuning workshop at once. This
document redesigns that layer from scratch, with every current capability kept and no name
protected. The open decisions are at the end (`PC-1` to `PC-6`); the document is deleted when
they are ruled and the contracts move into DESIGN.

## 0. Rulings, and the second design round (2026-12-01)

The maintainer took the full route: the layer mirrors the two layers a `System` and a planner
have, verbs on the noun that return records and a compiled form of pure functions of the
tree. A second pair of independent designers (one from the workflows down, one from the pure
functions up, neither shown this document) agreed on a smaller split than §2: no new class,
the compiled object keeps its call `J(p)`, and it gives back what was never its own.

**Ruled:**

- **The program is a verb of the problem** (`PC-2`): `problem.program(controller, wrt, ...)`
  builds the compiled form, realizes the draws and returns the `MathematicalProgram`, over the
  lowering `J.program(wrt, ...)`, as `problem.evaluate` is over `J.evaluate`. It supersedes
  ruling 7 of [problem-verbs-and-batch.md](problem-verbs-and-batch.md).
- **The program reads its own `z` back** (`PC-1`): one optional field on
  `MathematicalProgram`, `unpack`, a pure function of `z` beside `J(z)`, `h(z)` and `g(z)`,
  set where the program is lowered (`None` on a hand-written program). A tuning program's
  `program.unpack(best.z)` is the run's tree at `z`. `pack` and `unpack` leave the compiled
  object; the start is `program.z0`. Weighed and not taken: the pair
  `program, unpack = problem.program(...)` (the program untouched, every call site
  destructuring), `problem.unpack(controller, wrt, z)` (the paths given twice, a swapped
  order silent), a planner over parameters (it hides the map and covers a tuned controller
  only; a possible later feature on this field), a tree as the optimizer's variable, free
  tree functions.

- **The draws are data at the compiled layer** (`PC-4`): a tree in which some leaves carry
  one more leading dimension than the compiled value holds one value per run along that axis,
  every such leaf and the starts of one length, read member by member (the rule of
  `ev.rollout_batch`). `J.evaluate(p)` and `J(p)` take such a tree, `J.trajectory(p)` one
  run; `J.realize(key, n)` returns it and is public; `problem.compile` loses `n_trials` and
  `key`, and the `Batched` record goes. The user-facing verbs keep `n_trials` and `key`
  (`problem.evaluate`, `problem.compare`, `problem.program`): they realize the tree and call
  the function. Weighed and not taken: every verb strict on a one-run tree with `key` and
  `n_trials` as call arguments (no sweep through the judge, the draws never shown).

- **`J` answers the tree it is given.** A one-run tree on a problem with laws is one run at
  those numbers and its cost, as `ev.rollout` runs what it is given; the guard stays on the
  user-facing verb (`problem.evaluate` on a stochastic problem without `n_trials` is
  refused). Weighed and not taken: refusing a one-run tree when the problem has laws
  (`J(p)` and `J.trajectory(p)` would disagree on one tree).

- **A block's entry in the run's tree is that block's own `params`.** The starts of the
  stateful blocks other than the plant leave their blocks' entries for one entry of their
  own, by block id (`tree["block_x0"]["controller"]`; the name is open), as the plant's
  start already sits outside the plant's entry, at `tree["x0"]`, the problem's. So
  `pid.params = program.unpack(best.z)["controller"]` writes the controller's numbers and
  nothing else (today a PID receives a stray `x0` key; reproduced 2026-12-01), and the
  refusal of a block parameter named `x0` goes. A block's start stays a leaf: tuned,
  differentiated, drawn. Weighed and not taken: the read-back stripping the starts (the tree
  out no longer the tree in), the starts out of the tree (a start no longer a leaf), one
  `x0` entry holding every start (`x0` an array on the problem and a dict on the judge).

- **The live plot is a function of the planning plots,** `live_plot(J, program, *, signals,
  every, pause, renderer)`, the callback an `Optimizer` solve takes: the paths and the
  read-back are the program's, the run the compiled object's, which no longer imports
  graphics. A move, not a removal; whether the feature stays is decided with the demos that
  use it. Weighed and not taken: a verb on the problem (a fifth verb for two demos), the
  three lines written in each demo (a public method removed before the maintainer's pass).

- **Scoring is an explicit second step: `solve(evaluate=True)` goes.** A planner solves;
  `problem.evaluate(solution)` scores, the one door to the judge. The option, its `n_trials`
  on every planner's `solve`, the helper behind it (`planner_evidence`) and the solution's
  `evaluation` field leave. Three things land with the removal:
  - *the solution carries its step*, so `problem.evaluate(solution)` with no `dt` runs on the
    step the planner's evidence ran on (the grid's, the LQR's, an open-loop plan's own knots)
    and gives the score `solve(evaluate=True)` gave;
  - *a step problem gets its `evaluate` verb*, the model's rollouts that only the option
    reached (`step_evaluation`);
  - *the constitution's definition of `PlanningSolution`* loses the score, in the same change
    as the code (the maintainer's wording): "… and the evidence for them (the method's
    cost-to-go as a `Field`, its record)."
  It supersedes the Monte Carlo defaults ask (TODO S65, its first point): one door, one set.
  Nothing in the library read the stored score but the solution's printout, and
  `problem.compare` scored every solution again.

- **The names** (`PC-6`): the class `ProblemEvaluator` and its instance `J`, kept;
  `J.trajectory(p)` for one run, kept; `J.realize(key, n_trials)` and
  `problem.realize(key, n_trials)` (the bare `n` goes: every count is `n_<thing>`);
  `subsystem_x0` for the entry of the other subsystems' starts; `solution.dt` for the
  solution's step; `program.unpack(z)`; `live_plot(J, program, ...)`;
  `step_problem.evaluate(controller, n_trials=, key=)`.

**The layer as ruled:**

| Object | Holds |
| --- | --- |
| `PlanningProblem` | the laws, and the verbs `evaluate`, `compare`, `program`, `compile`, `realize` |
| `StepPlanningProblem` | its own `evaluate` |
| `ProblemEvaluator`, `J` | pure functions of one tree: `J(p)`, `J.evaluate(p)`, `J.trajectory(p)`, `J.realize(key, n_trials)`, the lowering `J.program(wrt, bounds, params=)`; no draws held |
| `MathematicalProgram` | the program, its start `z0`, its read-back `unpack` |
| `PlanningSolution` | loses `evaluation`, carries its step `dt` |
| `Evaluation`, `Comparison`, `Trajectory` | the records, unchanged |

`PC-3` (a bundle, not a callable) is not taken: with the draws as data `J(p)` is a pure
function. §2 below is the first proposal, kept for its workflows and its alternatives; where
it differs from this section, this section holds.

**The steps, one commit each, on a seeded baseline** (AGENTS, "Behavior-preserving refactor
runs"; the baseline holds the judge on both backends, deterministic and with a law, a noise
source, a sampled loop, a held plan, the program's `J` and rows, the gradient, and each
planner's `solve(evaluate=True)` score, which `problem.evaluate(solution)` must reproduce):

1. The run's tree: `subsystem_x0`. No number moves.
2. The draws as data: `J.realize` public, one tree argument on `J`'s functions, `compile`
   without `n_trials` and `key`, `Batched` deleted; the user-facing verbs realize and call.
   The scores of a given key byte-identical.
3. `realize(key, n_trials)` on the problem, the step problem and `J`.
4. `program.unpack`; `pack` and `unpack` off `J`; `problem.program`.
5. `live_plot(J, program, ...)`.
6. `solution.dt`; `step_problem.evaluate`; `solve(evaluate=True)`, its `n_trials`,
   `planner_evidence` and `solution.evaluation` removed; the constitution's sentence; the
   two KNOWN_ISSUES entries the option caused.
7. Beside them, the two shared-parameter rulings (TODO A6.15, A6.17).
8. The docs: DESIGN §4 and §6, RULES 2.7, the tutorials and demos that call the moved names;
   README §4 is the maintainer's, its diff shown before the push.

The run stops and asks when a step that should keep the numbers moves one, and before any
change to README prose. Then a review pass, two independent reviewers, and the gates on the
finished branch. `alx87grd/teaching` calls the moved names and follows on its own branch.

## 1. The workflows, with no design attached

Every workflow reads one map at a different point: problem × candidate × parameters → runs →
scores → one number.

| What the user wants | The mathematics |
| --- | --- |
| Score one controller, deterministic | `J(p)` |
| Score it over uncertainty | a criterion over `J(p, wᵢ)`, `wᵢ` drawn |
| Compare several candidates fairly | the same `wᵢ` for each |
| See the runs (plot, animate) | `p, w → Trajectory` |
| A function to differentiate or batch | `p ↦ J(p)`, `∇ₚJ` |
| Tune gains, co-design the plant, recover cost weights | `min_z J(p(z))`, `z` a subset of the tree's leaves |
| Identify a model from data | `min_z ‖x(·; p(z)) − data‖`, on the run, not the cost |
| Sweep a parameter, sensitivity | `J(p, wᵢ)`, `wᵢ` on a grid |
| A robust or risk-averse score | another reduction (worst case, CVaR) over the same rows |
| Score inside a training loop | the same compiled map, new controller numbers at each update |
| Judge on another problem than the one planned on | the candidate is an argument, not a part of the judge |
| Sampled controllers, open-loop plans, hand-built loops | the same map; only how the loop is closed differs |

**The objects that appear:** the task (the problem); the candidate (a controller, a solution,
a held plan); the closed loop, itself a `System`; the parameter tree `p`; a selection of its
leaves (the decision vector `z` and its map back to the tree); the draws `w`; a run and a
batch of runs; the per-run scores and their statistics; the objective as a function; the
program, the optimizer and its result.

**The verbs:** close the loop, compile, draw, run, score, evaluate (run, score, reduce),
compare, differentiate, pack and unpack, minimize, sweep.

The compiled object of today holds six of those objects: the loop, the tree, the draws, the
selection map, the function and the factory of reports. Counted across the library, the
examples and the tests, it is read as `.evaluate` 86 times, `.params` 68, `.program` 30,
`.trajectory` 28, `.unpack` 22 and `.loop` 18: the closed loop, a plain `System`, is fetched
out of the evaluator because nothing else hands it out.

## 2. The proposal: the problem gets the two layers a `System` has

| | Student layer: verbs on the noun | Research layer: `compile` gives pure functions |
| --- | --- | --- |
| `System` (today) | `plant.compute_trajectory()` | `ev = plant.compile()` → `ev.f`, `ev.h`, `ev.rollout` |
| `PlanningProblem` (proposed) | `problem.evaluate(c)`, `problem.compare(...)`, `problem.program(c, wrt)` | `cp = problem.compile(c)` → `cp.rollout`, `cp.evaluate`, `cp.objective` |

A compiled form is a set of pure functions of the parameter tree. It is never itself a
function, a report or a workshop.

### 2.1 The objects, one job each

| Object | Its one job | Change from today |
| --- | --- | --- |
| `PlanningProblem` | the task and the judge's verbs | gains `closed_loop`, `score`, `program` |
| Candidate | a controller block, a solution, or a held plan | none |
| Parameter tree | every number of the run, one dict | `problem.params` plus one branch per loop block |
| Compiled problem | three pure functions of the tree | loses the call, the program, pack and unpack, the live plot, the held draws |
| `Evaluation`, `Trajectory`, `Comparison` | records | none |
| `MathematicalProgram` | the program, and the map from `z` back to the tree | gains `variables`, `unpack`, `pack` |

Two facts of the code make this smaller than it reads: `problem.params` already is the task's
tree (plant, cost, sets, `x0`, `t0`, discount rate), and `problem.realize(key, n)` already
returns that tree with the drawn leaves batched; `MathematicalProgram` already stores the
tuned paths (`metadata["wrt"]`) and already takes a parameter tree it is solved again on.

### 2.2 The research layer

```python
cp = problem.compile(controller, dt=None, *, solver="rk4", substeps=None,
                     backend="auto", episode_length=None)

cp.params                    # the run's tree, a copy: problem.params + {"controller": ...}
cp.realize(n_trials, key=0)  # the same tree, the drawn leaves batched, n_trials deep
cp.rollout(p)                # p → Trajectory, the running cost integrated with the state
cp.evaluate(p)               # p → Evaluation: one row per member of p
cp.objective(p)              # p → one number, the problem's criterion over the rows
cp.loop, cp.dt, cp.horizon, cp.backend      # the layout, read-only
```

One rule replaces `key` and `n_trials` on this layer: **the tree passed is what runs.** A
plain tree is one run; a tree with batched leaves is one run per member. No draw is hidden,
so the two meanings of `key=None` (QUESTIONS, item 7 of the core notebooks' list) disappear.

### 2.3 The student layer

```python
problem.closed_loop(controller)                       # the System the judge runs
problem.evaluate(controller, n_trials=20, key=0)      # Evaluation
problem.compare(PID=pid, VI=vi, n_trials=20)          # Comparison, the same draws for all
problem.score(traj)                                   # Evaluation of a run already in hand
problem.program(controller, wrt, bounds=None, n_trials=20)    # MathematicalProgram
```

- `n_trials=N, key=k` means exactly `params=cp.realize(N, key=k)`. Each verb also takes
  `params=`; both given is refused.
- Where a controller is accepted, a held `cp` is accepted too, so research code compiles once.

### 2.4 The draws are a batched tree

The idea the maintainer asked to keep in mind (2026-11-24, not ruled): three levels of one
fact. The problem says **what is random** (a law where a number goes,
`distributions={"plant": {"m": Uniform(0.8, 1.2)}}`); `n_trials` says **how many**; `realize`
gives **the numbers themselves**, as the full tree with the drawn leaves batched.

- A sweep is the same thing made by hand: `p["plant"]["m"] = np.linspace(0.5, 2.0, 100)`.
- Two candidates scored on the same tree share their draws by construction, not by a matching
  key.
- A batched leaf is recognised by its shape, one more leading axis than the nominal leaf, the
  rule `rollout_batch(params=)` already follows; a printed tree says it (`plant.m: 20 draws`).
- A leaf is not both drawn and tuned: refused, as a random seed already is.

### 2.5 The workflows

```python
# Score one controller
print(problem.evaluate(pid))

# Monte Carlo, with the runs
report = problem.evaluate(pid, n_trials=200, trajectories=True)

# Compare on the same draws
table = uncertain.compare(VI=vi, RRT=rrt, MPC=mpc, n_trials=20)

# Tune two gains
program = task.program(pid, ["controller.Kp", "controller.Kd"], bounds=bounds, n_trials=20)
best = Optimizer(program).solve()
tuned = program.unpack(best.z)             # the whole tree at the optimum
pid.params = tuned["controller"]           # the tuned controller
print(task.evaluate(pid, n_trials=20))

# The function and its gradient
cp = task.compile(pid, backend="jax")
P = cp.realize(n_trials=20)
jax.grad(cp.objective)(P)["controller"]["Kp"]

# Sweep a plant parameter, one batched call
p = cp.params
p["plant"]["m"] = np.linspace(0.5, 2.0, 100)
cp.evaluate(p).J                           # one cost per mass

# Identify a model from a recorded run
loss = lambda p: ((cp.rollout(p).x - data.x) ** 2).sum()
```

### 2.6 Where today's class goes

| Today on the compiled object | Lands |
| --- | --- |
| closing the loop, compiling, the grid | `problem.compile`, unchanged |
| `n_trials=`, `key=` held at compile | gone; `cp.realize` returns a tree |
| `J(p)` | `cp.objective(p)` |
| `J.evaluate`, `J.trajectory` | `cp.evaluate(p)`, `cp.rollout(p)` |
| `J.program` | `problem.program(candidate, wrt, ...)` |
| `J.pack`, `J.unpack` | `program.pack`, `program.unpack` |
| `J.live_plot` | a plotting callback built from `(cp, program)` |
| `J.loop` | `problem.closed_loop(c)`, or `cp.loop` |

### 2.7 What it costs

- **A core object changes.** `MathematicalProgram` gains three members (`PC-1`).
- **`jax.grad(J)(J.params)` is lost** for `jax.grad(cp.objective)(P)`; the exception RULES 2.7
  records for the compiled `J` leaves with it. A user who wants the letter writes
  `J = cp.objective`.
- **Three rulings of [problem-verbs-and-batch.md](problem-verbs-and-batch.md) are
  superseded** if this is taken: the compiled object named `J` and callable (ruling 6, with
  its `n_trials` and `key` held at compile), and `problem.program` removed (ruling 7; its
  reason, that the answer could only be read back through `J`, falls once the program decodes
  its own `z`). The others stand: one route per scoring verb, comparing is scoring,
  `compile` keeps its name and its meaning, the batch rollout.
- **A student verb compiles at each call** unless it is handed a `cp`. Not measured.
- **Call sites move:** about 86 `.evaluate`, 30 `.program` and 22 `.unpack` across the
  library, the examples and the tests, and the teaching notebooks. Mechanical, but wide.

### 2.8 Not designed here

- The exact keys where the run's tree and `problem.params` differ today (the start set, `t0`,
  the free inputs, a stateful block's `x0`).
- What `objective` means on a hand-made sweep (the criterion over the members, or refused in
  favour of `.J`).
- The integer seeds of random blocks, which sit in the tree and ask `jax.grad` for
  `allow_int=True`.
- The class's name and its instance's name in the docs.

## 3. The alternatives explored

Two independent designers were briefed with the code and the constraints, one under a
function-first lens and one noun-first, without the agent's opinion; a third design was the
agent's. All three made the same five moves, which the proposal keeps: the draws become data;
the compiled thing shrinks to pure functions; the map from `z` to the tree leaves the
evaluator; the closed loop becomes a public `System`; `problem.evaluate` and
`problem.compare` stay the student's verbs.

**The function and nothing else.** `J = problem.compile(c)` stays callable, with the draws a
second argument, `J(p, W)`, and `pack` / `unpack` free functions of the tree. It keeps the
spelling `jax.grad(J)`; it stays one object with a tuning method beside the call, and the
user carries the paths and the base tree to read an answer back. The proposal takes its
draws-as-data and folds `W` into the tree.

**The judge as a block diagram.** The problem wires its cost onto the closed loop as a block
(`dJ/dt = e^{−ρ(t − t0)} g`, output `J = c + e^{−ρ(t − t0)} h`), so the scored loop is an
ordinary `System` and no problem-level compile exists. A throwaway prototype on the pendulum
(an impedance law, a quadratic cost with a terminal term, 5 s at `dt = 0.01`) reproduced the
library exactly:

| Check | Scored loop | Library |
| --- | --- | --- |
| Deterministic score | 22.1428065571 | 22.1428065571 |
| Gradient with respect to `Kp`, `Kd`, the plant's `m`, the cost's `Q` and `R` | equal to every printed digit | |
| Expected cost, 20 draws of the mass, one `rollout_batch` on a batched `m` | 21.6580827255 | 21.6580827255 |
| One warm `J(p)` on JAX | 1.15 ms | 1.00 ms |

(Timing: a macOS laptop, median of 30, the two sides alternated twice; the prototype not
optimized.) Dropped all the same:

- only the running cost is a differential equation. The feasibility margin is a minimum over
  the run, which has no rate; the terminal terms, the failure cost and the criterion are
  functions of a finished run. One line of the score became a block and the others still
  needed a function;
- a sampled loop takes one continuous block, the plant, and refuses the cost block; a plant
  carrying its own cost state runs (the score within 1.5e-6 of the library's), under a block
  named `plant` with one state more;
- the start becomes the stacked `[plant; cost]` state, and the score is read from an output
  port at the last sample.

What it confirmed and the proposal uses: the cost's weights sit in the same tree as the gains
with no merging code, and a batched tree runs through the existing batch path. Not tested:
held plans, the set margins, the failure cost, criteria other than the mean, adaptive solvers,
disturbances.

## 4. The open decisions

Each waits for the maintainer; none is taken. They are put one at a time, in this order.

**`PC-1`, where the map from `z` to the tree lives.**
- *On the program:* `tuned = program.unpack(best.z)`. Changes `MathematicalProgram`, a core
  object; the user never repeats the list of paths.
- *Free functions:* `tuned = unpack(best.z, gains, cp.params)`. The program untouched; the
  user carries the paths and the base tree, and `problem.program` has less reason to exist.
- The two independent designers split on this one.
- **Recommendation:** on the program: it is the object that says what `z` means, and it
  already stores the paths.

**`PC-2`, `problem.program(candidate, wrt, ...)` comes back.** It supersedes ruling 7 of the
README pass. With `PC-1` on the program, tuning needs no compiled object in student code.
**Recommendation:** yes, with `PC-1`.

**`PC-3`, the compiled form is a bundle, not a callable.** `cp.objective(p)` in place of
`J(p)`; ruling 6 and the exception in RULES 2.7 leave. **Recommendation:** yes: one role, the
shape `plant.compile()` already has.

**`PC-4`, the draws as a batched tree** (§2.4): `n_trials=N` means `params=cp.realize(N)`, and
the pure layer takes the tree only. Kept in mind by the maintainer, not ruled.
**Recommendation:** yes.

**`PC-5`, the closed loop and the score as verbs of the problem:** `problem.closed_loop(c)`
and `problem.score(traj)`, the second the existing `evaluate_trajectory`.
**Recommendation:** yes to both.

**`PC-6`, the names:** the class (`ProblemEvaluator` today), its instance in the docs (`cp`
here), `rollout` or `trajectory` for one run, `realize`'s signature (`(key=None, n=1)` today).
No recommendation before the shape is ruled.
