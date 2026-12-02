# The layer between a problem and its score

**Status: ruled by the maintainer on 2026-12-01; built, in review on
`claude/nice-lovelace-3kd8py`** (§10, the run record and the decisions taken). The workboard
row is TODO §1.6. This document is what a session needed to build it: the layer as ruled (§2), each ruling with
what was weighed (§3), how batches and draws work (§4), the steps (§5), the baseline and the
gates (§6), the facts measured (§7), and what is left out on purpose (§8). It is deleted when
the work lands; the contracts move into DESIGN §4 and §6.

It supersedes two rulings of [problem-verbs-and-batch.md](problem-verbs-and-batch.md): the
`n_trials` and `key` held at the compile (its ruling 6; `J` and its call stand) and the removal
of `problem.program` (its ruling 7).

## 1. What was wrong

A `System` and a planner each have two layers: verbs on the noun that return a record
(`plant.compute_trajectory()`, `planner.solve()`), and a compiled form that is only pure
functions of the parameter tree (`ev = plant.compile()`: `ev.f`, `ev.rollout`;
`pv = planner.compile()`: `pv.solve(p, z0)`, `pv.command`). The problem's compiled form,
`J = problem.compile(controller)` (`ProblemEvaluator`, `planning/evaluator.py`), was the odd
one: a function, a factory of reports, a builder of tuning programs, the map from the
optimizer's vector to the tree, a plotting helper, and the holder of the random draws
(`n_trials`, `key`). The symptoms, each reproduced (§7):

- `J.params["controller"]["Kp"] = 50.0` does nothing, silently: each read of `J.params` is a
  copy. (Not fixed by this work; a user writes `p = J.params` first.)
- `key=None` is the nominal run on `J.trajectory` and "the compile's key" on `J.evaluate`.
- Two `realize` verbs: the problem's returns one tree, the evaluator's
  `(x0s, Batched(tree, axes))`.
- A hand-made sweep is refused by the judge and accepted by `ev.rollout_batch`.
- Reading a tuned answer back needs `J` and the paths again (`J.unpack(best.z, wrt)`), though
  the program stores the paths (`program.metadata["wrt"]`) and the start (`program.z0`).
- A tuned entry written back to a controller with a state leaves a stray `x0` key on it.
- `solve(evaluate=True)` is a second door to the judge with its own defaults (`n_trials=50`,
  NumPy), read by nothing in the library but the solution's printout.

## 2. The layer as ruled

| Object | Holds |
| --- | --- |
| `PlanningProblem` | the laws, and the verbs `evaluate`, `compare`, `program`, `compile`, `realize` |
| `StepPlanningProblem` | its own `evaluate` |
| `ProblemEvaluator`, the instance `J` | pure functions of one tree: `J(p)`, `J.evaluate(p)`, `J.trajectory(p)`, `J.realize(key, n_trials)`, the lowering `J.program(wrt, bounds, params=)`; `J.params`, `J.loop`; no draws held |
| `MathematicalProgram` | the program, its start `z0`, its read-back `unpack` |
| `PlanningSolution` | loses `evaluation`, carries its step `dt` |
| `Evaluation`, `Comparison`, `Trajectory` | the records, unchanged |

Each verb of the problem builds the compiled form, realizes the draws, calls one pure function
and returns a core object:

| Verb on the problem | Pure function underneath | Returns |
| --- | --- | --- |
| `problem.evaluate(c, n_trials=, key=)` | `J.evaluate(J.realize(key, n_trials))` | `Evaluation` |
| `problem.compare(A=a, B=b, n_trials=, key=)` | the same, per entry, one key | `Comparison` |
| `problem.program(c, wrt, bounds=, n_trials=, key=)` | `J.program(wrt, bounds, params=J.realize(key, n_trials))` | `MathematicalProgram` |

```python
# The user-facing layer: no compiled object
print(task.evaluate(pid, n_trials=20))
table = uncertain.compare(VI=vi, RRT=rrt, MPC=mpc, n_trials=20)

gains = ["controller.Kp", "controller.Kd"]
program = task.program(pid, gains, bounds=bounds, n_trials=20)
best = Optimizer(program).solve()
pid.params = program.unpack(best.z)["controller"]      # the tuned controller
print(task.evaluate(pid, n_trials=20))

solution = planner.solve()
print(task.evaluate(solution))                          # scoring, the second step

# The compiled layer: pure functions of one tree
J = task.compile(pid, backend="jax")                    # structure and numbers only
p = J.params                                            # the nominal tree, a copy
runs = J.realize(key=0, n_trials=20)                    # the same tree, the drawn leaves 20 deep

J(p)                                                    # the cost of the one run at p
J(runs)                                                 # the criterion over the 20 runs
J.evaluate(runs, trajectories=True)                     # the rows, and the runs
jax.grad(J)(runs)                                       # its gradient

p["plant"]["m"] = np.linspace(0.5, 2.0, 50)             # a sweep, written by hand
J.evaluate(p).J                                         # 50 costs, one call

program = J.program(gains, bounds=bounds, params=runs)  # the same program, from held draws
best = Optimizer(program).solve(callback=live_plot(J, program, every=5))
J.trajectory(program.unpack(best.z))                    # the tuned loop's run
```

## 3. The rulings

Each is the maintainer's, of 2026-12-01. Two independent designers (one from the workflows
down, one from the pure functions up, neither shown the first proposal) agreed on the base:
no new class, `J` keeps its call, the draws become data.

1. **The program is a verb of the problem.** `problem.program(controller, wrt, bounds=None, *,
   n_trials=None, key=0, dt=None, solver=, substeps=, backend=, episode_length=)` builds `J`,
   realizes the draws and returns `J.program(wrt, bounds, params=draws)`. Tuning is on the
   teaching surface (the README's fourth section, the PID-tuning demos), so its program is
   reached as the score is. `J.program` stays, the lowering at a given tree.
2. **The program reads its own `z` back.** `MathematicalProgram` gains one optional field,
   `unpack`, a pure function of `z` beside `J(z)`, `h(z)` and `g(z)`, set where the program is
   lowered and `None` on a hand-written program (a call on `None` gives a clear message). A
   tuning program's `program.unpack(z)` is the run's whole tree at `z`, a `ParamTree`, the
   nominal one (no leading run axis), so an entry assigns to its object and the tree runs in
   `J.trajectory`. `pack` and `unpack` leave `J`; the start is `program.z0`.
   *Weighed and not taken:* the pair `program, unpack = problem.program(...)` (the program
   untouched, every call site destructuring, the two pieces travelling apart);
   `problem.unpack(controller, wrt, z)` (the paths given twice, a swapped order silent, the
   base tree read from the objects at the call); `J.unpack` as today (the user-facing layer
   then holds `J`); free tree functions (the parameter module stays closed); a small record
   with `.program` and `.unpack` (a class for two members); a tree as the optimizer's variable
   (the solver boundary redesigned); a planner over parameters (§8).
3. **The draws are data at the compiled layer.** A tree in which some leaves carry one more
   leading dimension than the compiled value holds one value per run (§4). `J.evaluate(p)` and
   `J(p)` take such a tree; `J.trajectory(p)` takes one run and refuses a tree of several,
   naming `J.evaluate(p, trajectories=True)`. `J.realize(key, n_trials)` returns the tree and
   is public. `problem.compile` loses `n_trials` and `key`. The `Batched` record goes
   (`core/params.py`), with `batch_axes`, `axes_like`, `take_trial`, `index_tree`,
   `tree_signature`, `draws_of`, `trials_of` (`planning/evaluator.py`) and `trial_of`
   (`planning/planner.py`); the two helpers of the system's evaluator (`params_batch_axes`,
   the member slicing, `core/compile/evaluators/base.py`) serve both. The user-facing verbs
   keep `n_trials` and `key`.
   *Weighed and not taken:* every verb of `J` strict on a one-run tree with `key` and
   `n_trials` as call arguments (no sweep through the judge, the draws never shown).
4. **`J` answers the tree it is given.** A one-run tree on a problem with laws is one run at
   those numbers and its cost, as `ev.rollout` runs what it is given. The guard stays on the
   user-facing verb: `problem.evaluate` on a stochastic problem without `n_trials` is refused.
   *Weighed and not taken:* refusing a one-run tree when the problem has laws (`J(p)` and
   `J.trajectory(p)` would disagree on one tree). The hazard accepted: `jax.grad(J)(J.params)`
   on an uncertain problem is the gradient of the nominal run; the README's example shows
   `runs = J.realize(...)` on the line before.
5. **A subsystem's entry in the run's tree is that subsystem's own `params`.** The starts of
   the stateful subsystems other than the plant leave their entries for one entry of their
   own, by id, `tree["subsystem_x0"]["controller"]`, as the plant's start already sits outside
   the plant's entry (`tree["x0"]`, the problem's). `pid.params = tuned["controller"]` then
   writes the controller's numbers and nothing else, and the refusal of a parameter named
   `x0` (`require_no_x0_key`) goes. A subsystem's start stays a leaf: tuned, differentiated,
   drawn. The free inputs (`tree["r"]`) and a sampled loop's `hold_x0` stay where they are.
   *Weighed and not taken:* the read-back stripping the starts (the tree out no longer the
   tree in); the starts out of the tree (a start no longer a leaf; one test differentiates an
   observer's start); one `x0` entry holding every start (`x0` an array on the problem and a
   dict on the judge).
6. **The live plot is a function of the planning plots,** `live_plot(J, program, *, signals,
   every, pause, renderer)`, the callback an `Optimizer` solve takes. The paths and the
   read-back are the program's, the run `J`'s, which no longer imports graphics. A move, not a
   removal: whether the feature stays is decided with the demos that use it.
7. **Scoring is an explicit second step: `solve(evaluate=True)` goes.** A planner solves;
   `problem.evaluate(solution)` scores, the one door to the judge. The option, its `n_trials`
   on every planner's `solve`, `planner_evidence` and the solution's `evaluation` field leave.
   Three things land with the removal:
   - *the solution carries its step,* `solution.dt` (the grid's for value iteration and
     tabular learning, the environment's for deep learning, the LQR's, an open-loop plan's own
     knots; `None` when the planner has none), and `problem.evaluate(solution)` and
     `problem.compare` read it when no `dt` is given, so the explicit score is the one the
     option gave;
   - *a step problem gets its `evaluate` verb,* the model's rollouts that only the option
     reached (`step_evaluation`, `planning/planner.py`);
   - *the constitution's definition of `PlanningSolution`* loses the score, in the same change
     as the code (the maintainer's wording): "… and the evidence for them (the method's
     cost-to-go as a `Field`, its record)."
   It supersedes the Monte Carlo defaults ask (the first point of TODO S65).
8. **The names.** `ProblemEvaluator` and its instance `J`, kept; `J.trajectory(p)`, kept;
   `realize(key, n_trials)` on the problem, the step problem and `J` (the bare `n` goes);
   `subsystem_x0`; `solution.dt`; `program.unpack(z)`; `live_plot(J, program, ...)`;
   `step_problem.evaluate(controller, n_trials=, key=)`.

Not taken from the first proposal: a bundle in place of the call (`cp.objective(p)`). With the
draws as data `J(p)` is a pure function, and `jax.grad(J)(runs)` reads as the mathematics.

## 4. Batches and draws: two systems, one bridge

**The batch system.** A tree is the numbers of one run, every leaf in its compiled shape. A
leaf with one more leading dimension holds one value per run. There is one run axis: every
such leaf and the starts have the same length and are read member by member, as `zip` does;
nothing is broadcast or crossed. All combinations are a grid the caller builds
(`np.meshgrid`, `ravel`) and reshapes. A list and an array behave alike. Today one verb takes
such a tree, `ev.rollout_batch`, and one returns it, `problem.realize`; every other verb
refuses it by the shape check (`params['plant']['m'] has shape (), got (3,)`). This work adds
`J.evaluate` and `J(p)` to the verbs that take it.

**The stochastic system.** One class, `PlanningProblem`, stochastic by its parts
(`is_stochastic` is read off them). Randomness enters in three places, each set at
construction:

- a law on the start, `x0=Gaussian(...)` (`problem.x0` then reads the law's mean);
- a law on a parameter, `distributions={"plant": {"m": Uniform([0.8], [1.2])}}`, a sparse
  tree of the shape of `problem.params`, which holds numbers only (a law written into
  `params` is refused; a law at a path the tree lacks is refused at construction and by
  `replace`, an item write of one at the next draw);
- a noise signal, a source block on a port, `disturbances={"d": WhiteNoise(...)}`, pure and
  deterministic given the `seed` in its `params` (`seed=None` the mean signal). There is no
  second noise mechanism: `GaussianPolicy` draws its own `ε(t)` from its seed by the same
  cipher, and a planner's own sampling (MPPI's rollouts, RRT's points, a learner's batches) is
  the method's, from the planner's `seed`, never part of the model.

**The bridge.** `problem.realize(key, n_trials)` turns the laws into one tree of the batch
system: the start `(n_trials, n)`, each law's leaf `(n_trials, *shape)`, each random source's
seed `(n_trials,)`, every other leaf shared. Each drawn number has its own stream, named by
its path, so adding a law leaves the other draws unchanged, and one key gives the same draws
on NumPy and JAX. `realize(None)` is every law at its mean; `problem.nominal()` is that as a
problem. `J.realize` is the same verb on the run's tree: it also draws the seeds of the
loop's own random blocks, which only the closed loop knows
(`child_seed(key, "trial i")`, `trial_seeds`).

**What moves in the judge.** Today its `realize` returns the starts beside the tree and marks
the drawn leaves in a second tree (`Batched.axes`). After: one tree, the start in it, the
drawn leaves told by their shape against the compiled tree (`J.merged` admits one more
leading dimension; the jitted forms are keyed by the layout, as `batched_rollout`'s are). A
seed sits in the judge's tree as a float and is cast inside the run (`integer_seeds`), so a
drawn seed is a float leaf `(n_trials,)` and `jax.grad` needs no `allow_int`.

Points to settle in the build, each small:
- the failure cost and the cost bound read the cost's numbers (`failure_cost_and_bound`): a
  cost leaf with a run axis takes the compile's bound, as a traced one does today, or is
  refused;
- a leaf named in `wrt` that carries a run axis is refused (it replaces `require_undrawn`);
- the tuning program runs on the tree it is given, the draws fixed in it; the two branches of
  today's `program` (`freeze` or not) become one;
- every drawn leaf and the starts share one leading size, checked before the `vmap` so NumPy
  and JAX give minilink's message (today JAX gives its own, §8).

## 5. The steps

One feature branch from `dev-alex`, one commit per step, never merged by the agent. After each
step: ruff and format, the touched test files, `tests/unittest/test_vocabulary.py`, the
baseline again and `cmp` (§6). The math touched is read next to
`planning/dynamic_programming/dp.py`.

1. **The run's tree: `subsystem_x0`.** `ProblemEvaluator.tree_of_objects` and `loop_start`
   (`planning/evaluator.py`); `require_no_x0_key` goes; `stateful_subsystems_of` names the
   entry's keys. Callers: three lines of `tests/unittest/test_engine.py` read
   `["controller"]["x0"]` and `["observer"]["x0"]`; no `wrt`, bound or MPC binding names such
   a path in the library, the examples, the tests or the workbench. Done when no number of the
   baseline moves and a test pins `pid.params = tree["controller"]` on a PID.
2. **The draws as data.** `J.realize(key, n_trials)` returns one tree; `evaluate`, `__call__`,
   `trajectory` and `program` take the tree only; `ProblemEvaluator.__init__` and
   `problem.compile` lose `n_trials` and `key`; `problem.evaluate` and
   `comparison.score_entries` realize and call; `Batched` and its helpers go. Call sites
   (counted by one designer, to recount): 4 `compile(..., n_trials=)`, 11
   `.program(..., key= / n_trials=)`, 2 `.trajectory(key=)`, 4 `J(..., key= / n_trials=)`.
   Done when the scores of a given key are byte-identical on both backends, a hand-made sweep
   runs in one call on both, and `test_no_recompile.py` shows one jitted form per layout.
3. **`realize(key, n_trials)`.** On `PlanningProblem`, `StepPlanningProblem` and `J`. About
   60 calls; the positional ones stand, 12 write `n=`. Done when `test_vocabulary.py` refuses
   the bare `n` on `realize`.
4. **`program.unpack` and `problem.program`.** The field on `MathematicalProgram`
   (`optimization/mathematical_program.py`, its docstring and display); set in the tuning
   program's builder, whose body and guards (`declared_rows`, `box_of`, `require_bounds_in_wrt`,
   `warn_if_infinite`) may move to an internal module; `J.pack` and `J.unpack` go;
   `problem.program` added. Call sites: 46 `.program`, 22 `.unpack`, 11 `.pack`. Done when the
   tuned tree of the baseline's program is byte-identical read through the field, and the
   tuning notebooks (`core/05_problem`, `core/07_program`, `advanced/03_mpc_and_mppi`,
   `advanced/05_differentiable`, the showcase) pass the smoke check.
5. **`live_plot(J, program, ...)`.** In `planning/plotting.py`, on
   `LiveTrajectoryPlotCallback`; `J.live_plot` goes. Callers: `pid_autotuning_native.py`,
   `pid_autotuning_jax.py`, one test, one row of the tutorial `core/06_compile_and_evaluate`.
6. **Scoring as a second step.** `PlanningSolution.dt` set by each planner from the step its
   evidence ran on; `problem.evaluate(solution)` and `compare` read it when `dt` is omitted;
   `StepPlanningProblem.evaluate` on `step_evaluation`; then `evaluate=` and `n_trials=` off
   the `solve` of the seven planners (`dynamic_programming/dp.py`, `lqr.py`, `search/rrt.py`,
   `trajectory_optimization/planner.py`, `path_integral.py`, `learning/.../tabular.py`,
   `learning/.../planner.py`), `planner_evidence` and `solution.evaluation` removed, the
   solution's printout without its score; CONSTITUTION §2's sentence; the two KNOWN_ISSUES
   entries the option caused; `test_last_answer.py`. Callers of the option: 10 lines in the
   library, 28 in the tests, 7 in `triage/` (three tutorial notebooks, one demo), none in
   `examples/` or the workbench. Done when `problem.evaluate(planner.solve())` reproduces each
   planner's baseline `solve(evaluate=True)` score byte for byte, and
   `step_problem.evaluate(...)` the step ones.
7. **Beside them, the two shared-parameter rulings** (TODO §1.1): `planner.params` a copy on
   every problem; the whole path in every parameter refusal.
8. **The docs.** DESIGN §4 (rules 4 and 6: the verbs that take a tree with a run axis; the
   run's tree) and §6 (the problem's verbs, `J`, the program's read-back, the solution's
   fields); RULES 2.4 (the solution's account) and 2.7; ROADMAP §2's breaking changes;
   `tests/README.md` if a runner moves; the tutorials and demos that call the moved names.
   README §4 is the maintainer's: its diff is shown before the push. This document and
   [problem-verbs-and-batch.md](problem-verbs-and-batch.md) are deleted.

**The run stops and asks** when a step that should keep the numbers moves one; when the speed
of a held `J` call is slower than the base beyond noise and cannot be fixed; before any change
to README prose; on a CONSTITUTION change other than the ruled sentence. Every other open
choice takes the option this document names and is logged below.

**After the steps:** a review pass against CONSTITUTION and RULES, two independent reviewers
(correctness, architecture) briefed with the code and these rulings, then the gates.
`alx87grd/teaching` and `alx87grd/workbench` call the moved names (`J.program`, `J.unpack`,
`solve(evaluate=True)`, `compile(n_trials=)`) and follow on a branch of the same name.

## 6. The baseline and the gates

**The seeded baseline,** captured before step 1 to JSON in the scratchpad, run twice and
`cmp`'d, timings left out:

- the judge on NumPy and JAX: a deterministic problem; a law on a parameter and on the start;
  a noise source on a port; a loop with its own random block; a sampled controller
  (`pid % dt`); a held open-loop plan; a hand-built loop; `J`, the rows, the feasibility and
  reachability margins, the runs' last states;
- the gradient `jax.grad(J)` at the nominal tree and over draws;
- a tuning program: `J(z0)`, the rows `g(z0)`, `grad_J(z0)`, the tuned tree at a fixed `z`;
- a comparison of two controllers on one key (the paired rows);
- each planner's `solve(evaluate=True)`: the stored `J`, `mean`, the rates (value iteration,
  LQR, RRT, trajectory optimization, MPPI, the tabular learner; the deep learner with a tiny
  budget), on a continuous and on a step problem;
- the shared-parameter cart of `tests/unittest/test_shared_parameters.py`
  (`cart_evaluator`): the same numbers, at `plant.k` and at `U.field.k`.

Byte-identical is the bar for every step. The speed check: a held `J()` and `J(runs)` on JAX,
warm, alternated with the base in its own worktree, nine times, the median of each side's
medians (a single run on a cloud machine moves 20%).

**The gates on the finished branch:** `ruff check . && ruff format --check .`; the full
`pytest -n auto`; the demo-check bridge on its own; the regression gates with the CI flags
(the evaluator, trajectory optimization and value iteration are touched); the notebook smoke
check on every touched notebook; every run headless (`MINILINK_HEADLESS=1`). A failure is
judged against the base: the same test on `dev-alex` before the run.

## 7. Facts measured

On a cloud machine, 2026-12-01, the pendulum with an `Impedance` law, 5 s at `dt = 0.01`,
warm, the median of 3 to 7 runs, unless said.

| Fact | Value |
| --- | --- |
| A held `J()`, one run | 0.16 ms on JAX, 154 ms on NumPy |
| `problem.evaluate(c)`, one run (it compiles at each call) | 445 ms on JAX, 164 ms on NumPy |
| `problem.evaluate(c, n_trials=20)` | 0.5 s on JAX, 2.6 s on NumPy |
| A held `J()`, 20 draws, JAX | 0.45 ms |
| `problem.compile` alone | 5 ms on JAX (the trace is at the first call), 0.4 ms on NumPy |
| `J()` before and after `J.params["controller"]["Kp"] = 50.0` | 4.1296 both times |
| `problem.realize(0, 3)` on a law on the mass and the start | `x0: (3, 2)`, `plant.m: (3,)`, the rest shared; the same key twice, the same masses |
| `ev.rollout_batch` with the mass and the length of 3 values | 3 runs, member `i` on `(m[i], l[i])`; lengths 3 and 4 refused; 3 values and 1 start refused |
| The judge given a mass of 3 values | refused: `params['plant']['m'] has shape (), got (3,)` |
| `pid.params = J.unpack(z, wrt)["controller"]` on a `PID` | accepted, a stray `x0` key left on the controller; clean on `Impedance` |
| The run's tree against the problem's, PID on the pendulum | `controller`, `demux`, `error` and the free input `r` beside the problem's roles |
| Reads of the compiled object across the library, examples, triage, tests | `.params` 107, `.evaluate` 94, `.program` 46, `.trajectory` 28, `.unpack` 22, `.loop` 18, `.pack` 11 |
| `solve(evaluate=True)` | 10 lines in the library, 28 in the tests, 7 in `triage/`, none in `examples/` or the workbench |
| A sweep through the judge (one designer's run) | refused today; `jax.vmap(J)` over the leaf works |

Not measured: the lines the work removes (the designers estimate 150 to 250 in the
evaluator); the score's change when `problem.evaluate(solution)` runs without the planner's
step (the reason the solution carries it).

## 8. Left out on purpose

- **A planner over parameters** (direct policy search: `Planner(problem, controller,
  wrt=).solve()` returning the tuned controller as a `PlanningSolution`, so it enters
  `problem.compare` beside every method). It hides the map from `z`; it does not home it, and
  it covers a tuned controller only (a plant number or a cost weight returns no controller).
  A possible later feature on `problem.program` and `program.unpack`, its `solve` the four
  user-facing lines of §2.
- **The transcriptions on `program.unpack`** (`program.unpack(z)` a `Trajectory`): the same
  shape, a later consolidation of `transcription.unpack(z, problem)`.
- **The tuning program parametric in the draws** (`J(z, p)` with `program.params` the draws,
  solved again on new draws with no rebuild): good mathematics with no first user; the
  optimizer's tree checks have not met a run axis.
- **The read-only `J.params`.** The silent edit of a copy stays; the docstring leads with
  `p = J.params`.
- **`problem.evaluate` compiling at each call,** the no-cache rule (DESIGN §4, rule 6): on
  JAX `"auto"` is the slower choice for one deterministic run; a held `J` is the fast route.
- **A sweep crossed with draws:** one run axis; `jax.vmap` over the swept leaf, or a grid.
- **JAX's own message on unequal run-axis lengths** in `ev.rollout_batch` (NumPy gives
  minilink's): a check before the `vmap`, with step 2 for the judge, a hardening row for the
  system's evaluator.
- **Seeds chosen by two routes:** the judge's from an integer key on the host, the RL
  collection's from a JAX key inside its compiled loop (`planning/environment.py`,
  `learning/reinforcement_learning/collect.py`); both write the block's `seed` leaf. To look
  at when the RL work is touched.
- **A step problem with disturbance sources:** `problem.discretize(dt)` refuses them; a gap of
  the step sibling, not of this layer.
- **A batch of runs as one `Trajectory`:** QUESTIONS.

## 9. The alternatives explored before the ruling

**The judge as a block diagram.** The problem wires its cost onto the closed loop as a block
(`dJ/dt = e^{−ρ(t − t0)} g`, output `J = c + e^{−ρ(t − t0)} h`), so the scored loop is an
ordinary `System` and no problem-level compile exists. A throwaway prototype on the pendulum
(an impedance law, a quadratic cost with a terminal term, 5 s at `dt = 0.01`) reproduced the
library: the deterministic score 22.1428065571 on both sides, the gradient with respect to
`Kp`, `Kd`, the plant's `m`, the cost's `Q` and `R` equal to every printed digit, the expected
cost over 20 draws of the mass 21.6580827255 on both, one warm `J(p)` on JAX 1.15 ms against
1.00 ms (a macOS laptop, median of 30, alternated twice). Dropped: only the running cost is a
differential equation (the feasibility margin is a minimum over the run, the terminal terms,
the failure cost and the criterion functions of a finished run); a sampled loop takes one
continuous block; the start becomes the stacked `[plant; cost]` state.

**The function and nothing else:** `J(p, W)` with the draws a second argument and free
`pack` and `unpack`. The ruling keeps its draws-as-data and folds `W` into the tree.

**A bundle of functions in place of the call** (`cp.rollout`, `cp.evaluate`, `cp.objective`):
the first proposal; not taken (§3).

## 10. Run record

To resume: `git fetch --all --prune`, `git status -sb`, `git log --oneline` on the working
branch (one commit per step), then this table.

| Step | State |
| --- | --- |
| The baseline | captured on `5e22e22b` (67 cases, run twice, `cmp`'d) |
| 1 The run's tree | done: no number moved; the tuned tree's start is under `subsystem_x0` |
| 2 The draws as data | done: byte-identical on both backends; a sweep is one call; one jitted form per layout |
| 3 `realize(key, n_trials)` | done: the three `realize` verbs, pinned in `test_vocabulary.py` |
| 4 `program.unpack`, `problem.program` | done: the baseline's tuned tree byte-identical through the field; the tuning notebooks and demos pass |
| 5 `live_plot` | done: `minilink.planning.live_plot(J, program, ...)`; the judge imports no graphics |
| 6 Scoring as a second step | done: `problem.evaluate(planner.solve())` reproduces every planner's baseline score byte for byte, the step problems' too |
| 7 The two shared-parameter rulings | done: `planner.params` a copy on every problem; the partial and the complete checks share one set of path-naming refusals |
| 8 The docs | done; the README's fourth section updated on the maintainer's go (2026-12-02), with a docs sweep of the whole repository against the code |

**Decisions taken during the run:**

- The run works on `claude/nice-lovelace-3kd8py`, cut from `dev` (the same commit as
  `dev-alex`, `5e22e22b`), the branch the cloud session may push.
- The baseline leaves RRT* out: its solve on the pendulum swing-up never leaves the root and
  cannot be scored (KNOWN_ISSUES).
- `J.realize(key=0, n_trials=None)`: the key's default is the user-facing verbs' (`0`).
- A draw of a number the run does not read (a law on the start's own box, `X0.upper`) stays
  out of the run's tree: it reaches the run through the drawn starts only.
- A cost number with a run axis (a swept weight) takes the compile's failure cost and cost
  bound, as a traced one does (the plan's first option of §4).
- A run axis of length one on a leaf of the same size as its compiled value reads as the one
  run (`canonical_tree` gives it its compiled shape): the same number either way.
- The judge indexes a run with its own one-line helper (`member_of`), since the system
  evaluator's `member_params` leaves a leaf with a `None` compiled value (a seed at its mean)
  unindexed; the axes rule (`batch_axes_of`) is the one both share.
- `J.program` refuses a `wrt` leaf that carries a run axis; the refusal by the problem's laws
  (`require_undrawn`) returns with `problem.program` in step 4.
- `MathematicalProgram.unpack` on a program with no read-back is a function that refuses with
  what to do instead (the field cannot be `None` and give a clear message when called).
- `J.realize` tiles a point start to `(n_trials, n)`, as `problem.realize` does, so the start
  of a tree of draws is not tuned as it comes; a start tuned over draws is the tree with its
  one start written back (`runs["x0"] = J.params["x0"]`).
- The tuning demos keep the compiled loop they hold (`J.program(wrt, params=start)`) and read
  the answer through `program.unpack(best.z)`; whether a demo moves to `problem.program` is
  the maintainer's pass over the demos. Two of the kept examples change by one call each:
  `pendulum_pid_autotuning.py` (the read-back) and `cartpole_lqg.py` (the draws).
- The explicit score equals the option's on the option's own backend and episode length:
  value iteration and the tabular learner scored on `"auto"`, the deep learner on JAX, the
  others on NumPy, and the two learners over their environment's `episode_length`. The
  solution carries the step only; `problem.evaluate(solution)` takes `backend=` and
  `episode_length=` as for any controller.
- `step_evaluation` and `episode_ticks_of` sit in `planning/step_model.py`, beside the model
  they read; `StepPlanningProblem.evaluate(controller, n_trials=, key=, episode_length=)`
  refuses a stochastic problem without `n_trials`, as the continuous verb does.
- A tree search whose path is one sample has no step: its `solution.dt` is `None`.
- The workboard row "A random plant's planning tree" closed with the option: both scores it
  compares are the judge's, which draws the plant's noise per trial from its key. A test pins
  it (`test_planner_params.py`); the row and its KNOWN_ISSUES entry are gone.
- The two plan docs stay until the merge into `dev` (AGENTS, "After a merge into `dev`"):
  this one holds the run record a reviewer reads, and a workboard row still points at
  `problem-verbs-and-batch.md`. The contracts are in DESIGN §4 and §6.
- The showcase notebook's fourth section changed with its code (two lines of code and the
  sentence that introduces them), since CI runs it; the README's fourth section holds the
  same code and is left as it was, its diff shown to the maintainer.

**Rulings taken on the architecture reviewer's proposals** (the maintainer, 2026-12-02):
- The compiled judge reads a solution's own step: `problem.compile(solution)` runs on
  `solution.dt` when no `dt` is given, so `evaluate`, `compare`, `program` and `compile`
  agree (it supersedes the per-verb reading of ruling 7).
- `J.realize(key, n_trials)` has no defaults (it supersedes the `key=0` taken during the
  run).
- One member-slicing rule on both backends: a leaf compiled as `None` (a seed at its mean)
  is a scalar, so a family of seeds over it runs one per member in `ev.rollout_batch` on
  NumPy as on JAX; the judge's own helper is gone and `member_params` serves the system
  evaluator, the judge and the step problem.

**Fixes from the correctness reviewer** (each reproduced, each pinned by a test):
- `program.unpack(z)` handed out the program's own arrays: an edit of the tree read back
  reached the next read and the objective. It returns a tree of its own at each call.
- `J.realize` keeps a point start shared (it supersedes the tiling logged above): the start
  is then tuned over the draws of a noisy loop, as before the run.
- `J.realize(None, n_trials)` draws nothing on a loop with a random block too: every seed
  `None`, the mean signal, as `problem.realize(None)`.
- A cost number with a run axis on a problem that charges a failure is refused (the plan's
  second option of §4; it supersedes the compile's bound logged above): a sweep gave other
  numbers than the runs one at a time.
- The RRT demo (`rrt_holonomic_obstacles.py`, in the teaching repository) compares its two plans on one
  step, the RRT path's, and a run rounded up to it: with each solution read on its own step,
  the run length it computes divided neither. Its table is unchanged. Its run length is
  still the workboard's open ask.

