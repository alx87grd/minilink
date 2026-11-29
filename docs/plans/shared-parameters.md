# One home for a shared number

The workboard row: **One home for each shared number** (A6, TODO §1.1), v0.4. Steps SP-1 to
SP-6 below. Ruled by the maintainer on 2026-11-29, after four rounds of independent reviews
(§8).

## 1. The problem

A part can be held by two holders of one tree: a car that is the plant and also the system of
an `OutputField` limit; a track that a path-following law, a cost and a state set all read. On
the live objects this is right: the part's `params` is one dict, held by reference (DESIGN §4,
"Parameters", rule 2), so a write in place lands everywhere.

Every tool, though, works on a tree of values with one path per holder. The cart below has
three paths to one number `k`: `plant.k`, `cost.FieldCost.field.k`, `U.field.k`. The sharing
is lost wherever a tree is copied path by path:

- `float_leaves` (`core/params.py`), at the evaluator's build (`planning/evaluator.py`), so
  `J.params` is already three separate copies;
- `with_leaf`, which copies only along the edited path (`core/params.py`);
- the per-role and per-block copies (`trajectory_optimization/path_integral.py`,
  `core/compile/plan.py`, `core/compile/evaluators/base.py`), and the MPC's `bound_tree`
  (`mpc/predictive.py`);
- the JAX pytree: a dict held twice flattens to two leaves, and `jax.grad` splits the
  derivative between them (2.0 and 10.0 for 12.0).

An edit at one path then reaches one copy, and nothing says so.

### Measured

minilink `dev-alex` (d3dd44b5), a cloud machine, JAX on CPU; every number reproduced by at
least two reviewers.

A cart `m ẍ = u` with the output `P = k u ẋ`; the cost `‖x − x̄‖²_Q + R u² + P` and the input set
`P ≤ 5`, both on `OutputField(cart, "power", "P")`; a step input of 3, 1 s, `dt = 0.01`. The
absolute `J` depends on `Q`, `R` and `x̄`; the change and the margins do not.

| Run | J | Input-set margin |
| --- | --- | --- |
| Defaults, `k = 1` | 18.95 | −4.0 |
| `with_leaf(p, "plant.k", 3.0)` | 18.95 | −4.0: the edit ignored |
| `k = 3` at all three paths | 27.95 | −22.0 |

- `J.program(wrt=["plant.k"])` has the gradient `[0.]`; the true derivative is 4.5.
- `problem_with` and the planner face's `problem_at` route each role in turn into the shared
  dict, so the last one written wins: a `with_leaf` edit at `plant.k` on a deep copy of
  `problem.params` comes back as `k = 1`. A tree edited by item after
  `copy.deepcopy(planner.params)` keeps the sharing, so DESIGN rule 4's recipe works on a
  trajectory-optimization planner; `J.params`, `sim.params` and the MPPI's tree are already
  split, and their deep copy is too.
- A law on `plant.k` draws the plant and leaves the limit at `k = 1`, in `J`, in
  `problem.realize`, in the step problem, the step model, `step_evaluation` and the RL
  environment.
- An MPC port bound at `plant.k` reaches the plant only.

On the workbench's rally scene (the kinematic car, six `OutputField` limits on the ground
friction), an edit of the friction at the plant leaves the margin at 0.514 instead of 0.381,
its derivative is 0.0 instead of 6.605, and the MPC needs seven ports for one estimate.

A scan of the 209 scripts in `examples/`, `triage/` and the workbench, and of the tests, found
parts held twice in the workbench's dynamic supervisor, the test at `test_planning.py:2544` and
six triage demos (a track shared by cost terms, by a cost and `X`, by a law); none names a path
through a second holder, and no test asserts a value this change moves.

## 2. The rule

**A part two holders of a tree hold is read at its first path: under the plant when the plant
holds it, else in the order cost, sets, then the loop's other blocks. Its other paths follow
it.**

- **An edit lands at every path.** A tool's tree holds a shared part once, as the live tree
  does, so an item edit of its deep copy (DESIGN rule 4's recipe) lands at every path:
  `p["plant"]["k"] = 3.0` and `p["U"]["field"]["k"] = 3.0` are one write.
- **One entry, one name.** A path that becomes one entry of something (`wrt`, `bounds`, a law,
  an MPC port) names the first path; another path of the part is refused:
  `'U.field.k' is 'plant.k': the field holds the plant's numbers. Name 'plant.k', or build the
  field on copy.deepcopy(plant) to give it its own.`
- **The first path wins.** Before the equations run, a tool copies the first path into the
  others. A tree whose copies disagree is not refused: the first path's value is the one read.

What does not change:
- every tree keeps its shape, its key order and its printout;
- the fields, sets and costs, their math `V(x, u, t; p)` on their own subtree;
- `OutputField` holding its system's dict;
- `planner.params`, live as DESIGN rule 4 says;
- one leaf per MPC port;
- a system's own equations (`f`, `h`, `linearize(sys, params=)`) read the tree as given: the
  tie is a tool's, at its entry.

A part that should differ is a copy: `OutputField(copy.deepcopy(car), …)`, as the MPC's model
and the model-based laws already are. Two distinct objects share a number by sharing the part
that holds it (`car.terrain`, a path); an array is not a part, and tying two leaves of
unrelated parts is not part of the design.

**Out of scope: the `Simulator` and the compiled diagram.** No real diagram outside a planning
problem holds one part in two blocks. Its per-block copies (`core/compile/plan.py`,
`core/compile/evaluators/base.py`) become one deep copy of the whole tree, so an item edit of a
deep copy reaches every block; `with_leaf(sim.params, …)` on a diagram that shares a part stays
a known issue (KNOWN_ISSUES).

## 3. How it works

Internal functions in `core/params.py`, no new public name:

- **`shared_paths(view)`** returns `{other: first}`: each non-empty dict met a second time,
  by identity, mapped to its first path, the view walked in the rule's order (the plant, the
  cost, the sets, the loop's other blocks). It reads the live view, before any copy has lost
  the sharing. The walk order fixes the table only; the tree's keys keep their order.
- **`tied(tree, shared)`** returns the tree the equations read: each other path replaced by
  its first path's subtree, the same objects, in the order `shared_paths` met them (a shared
  part inside a shared part comes out right).
- **`require_first(path, shared)`** refuses a path through another holder, with §2's message.
- **`float_leaves`** gains an identity memo, so `J.params` and its deep copy hold the shared
  dict once, as the live tree does.

`with_leaf` stays as it is: an internal edit along one path, used where a tool writes a value
at a path it chose (`unpack` at the `wrt` paths, the MPC's `bound_tree`, the draws, a trial's
values, the Jacobian's probes). Those paths are first paths, and the tie copies them into the
others, so `with_leaf` needs to know nothing of the sharing.

A tool reads the table once at build and ties on every call:

```python
self.shared_params = shared_paths(view)                           # at build
merged = tied(checked(params, self.defaults), self.shared_params)  # on each call
```

Two rules fix where the tie runs:

1. **Tie last.** After every draw and after `z` is written into the tree, inside the traced
   and vmapped function: at the rollout, the score, the trajectory, the failure bound. JAX
   then sums the derivative over every use at the first path, and the batch axes are those of
   the tied tree. A tree tied earlier and then edited by path splits again.
2. **One table per tool, relative to its root.** An MPC's tree held inside a loop's tree
   (`controller.solve`) has its own first paths, so its limits read the model's numbers, not
   the true plant's.

The tie copies a tree into itself; it is not a merge (DESIGN rule 4). It compares nothing, so
DESIGN rule 6 ("nothing compares trees per call") holds.

## 4. In user code

The code a student writes without knowing of the share is right:

```python
p = copy.deepcopy(J.params)
p["plant"]["k"] = 3.0
J(p)                                                    # the cost and the limit follow
program = J.program(wrt=["plant.k"])                    # one entry of z, every use summed
jax.grad(J)(J.params)["plant"]["k"]                     # 4.5: every use, at the first path
mpc = ModelPredictiveController(
    planner, inputs={"x0": "x0", "plant.terrain.friction": "friction"}
)
problem = PlanningProblem(car, ..., distributions={"plant": {"m": Uniform([0.9], [1.1])}})

J.program(wrt=["U.field.k"])     # 'U.field.k' is 'plant.k': ... Name 'plant.k', ...
```

What a student meets:
- in `jax.grad(J)(J.params)` the other paths read 0: the derivative is summed at the first;
- a tree rebuilt by `jax.tree_util.tree_map`, an optimizer step or a JSON round trip has lost
  the sharing, and so has a tree edited with the internal `with_leaf`; an edit at another path
  of such a tree is not read (the first path wins);
  an optimizer that moves every leaf (decoupled weight decay) moves the other paths for
  nothing.

The DESIGN text (rule 2):

> A part two holders of a tree hold (a car that is the plant and a limit's system; a track a
> law and a cost both read) is read at its first path: under the plant when the plant holds
> it, else in the order cost, sets, then the loop's other blocks. Its other paths follow it: an
> item edit of a deep copy of the tree lands at every path, and a tool copies the first path
> into the others before its equations run. `wrt`, a law and an MPC port name the first path. `jax.grad` gives the part's
> derivative at its first path and 0 at the others. A part that should differ is a copy:
> `OutputField(copy.deepcopy(car), …)`.

Rule 3 gains: which part a holder holds is structure, the constructor's; rule 4 gains: the
tie is not a merge.

## 5. Each tool

| Tool | Change |
| --- | --- |
| The compiled problem `J` (`planning/evaluator.py`) | the table at build; the tie at the equations' entry; `wrt`, `bounds` and the laws through `require_first` |
| The problem's draws (`problems.py`: `realize`, `with_law_draws`, `sample_params`) | draw at the first path, then tie |
| The step problem (`step_problems.py`: the setter, `realize`, `sample_params`) | as the problem: the draw at the first path, the tie before routing |
| The step judge (`planner.py`: `step_evaluation`, `trial_of`) | the margins read `params["X"]`, `params["U"]`, `params["Xf"]` of the trial's tied tree (today they read no params) |
| The step model's design point (`step_model.py`), read by value iteration, tabular RL and the RL model | the law's mean written at the first path, then tied |
| The RL environment (`environment.py`: `episode_tree`, `step`) | the table over the plant, the cost, `X` and `U` at build; each episode's tree tied, the sets read from it |
| The design-point plant (`direct_collocation.py`, `shooting.py`, `nominal_plant_params`) | the table from the live tree first, the law's mean written at the first path, then tied |
| The planner face (`trajectory_optimization/compiled.py`) | `solve`, `initial`, `solution`, `problem_at` tie before the parts read the tree |
| `MPPIPlanner` (`trajectory_optimization/path_integral.py`) | the table from the live tree before its per-role copies; then as the planner face |
| `ModelPredictiveController` (`mpc/predictive.py`) | a binding at the first path; `bound_tree` writes it and the solve ties; a binding at another path raises |
| `planner.solve(params=)`, `problem_with`, the problem's setter (`planner.py`, `problems.py`) | the tie before routing, so the last role written no longer undoes the plant |
| `Simulator`, the compiled diagram and evaluators (`core/compile/plan.py`, `evaluators/base.py`) | out of scope (§2): one deep copy of the whole tree in place of the per-block copies |

## 6. Steps and tests

- **SP-1, the pieces**: `shared_paths`, `tied`, `require_first`, the memo in `float_leaves`.
- **SP-2, the compiled problem and the draws**: the tie in `J`, the refusals, the problem's and
  the step problem's draws.
- **SP-3, the planners and the step tools**: the planner face, the MPPI, the design-point
  plant, the step model, the step judge, the RL environment, `planner.solve(params=)`,
  `problem_with` and the setters.
- **SP-4, the MPC**: a binding at the first path, a refusal at another.
- **SP-5, the whole-tree copy** in the compiled diagram and evaluators; the KNOWN_ISSUES entry.
- **SP-6, DESIGN**: rules 2, 3 and 4 as §4 says; rule 6 unchanged. The workbench's dynamic
  supervisor then binds one friction port at `plant.terrain.friction`.

The tests, each in the step that makes it pass:

1. `shared_paths` finds each other path and its first on a hand-built graph (a nested share,
   an empty dict, a share inside a share), in the rule's order; `tied` puts the first path's
   subtree at every other path, in that order; a jitted call runs.
2. An item edit at any path of a shared part in `copy.deepcopy(J.params)` and in
   `copy.deepcopy(planner.params)` lands at every path; a `with_leaf` edit at another path is
   overwritten by the first path.
3. The cart: an item edit at `plant.k` or at `U.field.k` gives 27.95 and −22.0.
4. `jax.grad(J)(J.params)` at the first path equals a central difference (4.5 on the cart) and
   reads 0 at the other paths; `J.program(wrt=["plant.k"])` has one entry of `z`.
5. `wrt`, `bounds`, a law and an MPC binding at another path raise with §2's message.
6. `planner.solve(params=)` and `problem.params = tree` keep a `with_leaf` edit at the plant
   made on `copy.deepcopy(problem.params)` (today they give `k = 1`).
7. A law on a plant leaf moves the limit's margin across trials; `problem.realize` and
   `sample_params` draw the limit's copy too.
8. A field on a system that is not the plant has no other path; a deep copy of the plant (an
   MPC's model, mismatched on purpose) has its own first path.
9. `test_no_recompile` passes; `J.params`' key order and `tree_digest` are unchanged for a
   problem with no shared part, and a deep copy keeps the digest; the seeded baselines of
   problems with no shared part stay byte-identical.
10. An MPC loop whose model has `k = 2` and whose plant has `k = 1`: the MPC's limits read 2.0.
11. A law on `plant.m`: `J.program(wrt=["plant.k"])` matches a central difference, and the
    batched result has one axis of trials.
12. A law at another path (`distributions={"U": {"field": {"k": law}}}`) is refused.
13. A stochastic planner: the limits read the law's mean, and an MPC port at `plant.k` reaches
    them.
14. A path follower and a cost on one track: the track's first path is under the cost in `J`,
    `planner.params` and the MPC; `wrt` at `controller.path` is refused.
15. A law on `plant.k` moves the step problem's draws, the step model's design point,
    `step_evaluation`'s margin and the RL environment's reward.
16. A tree rebuilt by `tree_map` with only another path edited reads the first path's value
    (the documented rule).
17. A diagram of two blocks on one part: an item edit of `copy.deepcopy(sim.params)` reaches
    both blocks.

## 7. Costs and risks

- **The tree shows every copy**: the rally problem keeps its 105 leaves; the other paths are
  inert in a gradient (0) and in a tree that lost its sharing (the first path wins).
- **One silent case is accepted**: an edit at another path of a tree that has lost its
  sharing (`tree_map`, an optimizer step, a JSON round trip, `host_tree`, the internal
  `with_leaf`) is not read. DESIGN says the first path wins; `copy.deepcopy` never loses the
  sharing.
- **The first path follows the holders' order**: the plant is always first for what it
  holds; reordering cost terms can still move the first path of a part the plant does not
  hold. Every refusal names it.
- **Read once, at build**: a part replaced after the build (a new dict assigned) needs a new
  build, as any other change of a tool's numbers (rule 6).
- **Speed**: the tie takes 1.3 µs per call for two other paths (best of 5 × 2000, host); under
  `jit` it runs at trace time only. `J(p)` on the cart, warm, median of 30: 16.6 ms against
  16.5 ms on NumPy; 0.24–0.38 ms on both sides on JAX. No comparison runs per call.
- **Size**: two prototypes passed the cart, the MPC loop, the stochastic gradient, the law at
  another path, the draws, the shared track and the jit checks in about 90 lines; the step
  tools and the RL environment add about 30.

**The collision bodies**, ruled into this change: a workspace field (`ClearanceField`,
`CostDensityField`, `PathDistanceField`, `CorridorMarginField`) holds its body's system's
numbers at `"system"` beside the scene's or the track's, and its probes read them, so a body
mounted on the plant is another path of the plant and its `tf` follows the plant's numbers
(an edit, a law, a port, a gradient).

## 8. Why this design

Four rounds of independent reviews, fourteen reviewers in all, each reproducing §1.

| Design | Verdict |
| --- | --- |
| **The tie at entry, the first path wins** (this plan) | No new name, today's trees and printouts, no per-call comparison. Reached independently by three reviewers; stress-tested by three more (a build from this text that tried to break it, a sweep of every site that copies a tree, a scan of the real code) |
| The tie with a value check on every call | Blind under `jit`, `grad` and `vmap` (an edit at another path silently dropped), a comparison on the MPC's real-time path against DESIGN rule 6, and float32, NaN and per-tool defaults to get right |
| A `Link(home)` marker at each repeat | Correct once amended, but about half its parts served the marker itself: a pytree node, deep-copy and digest special cases, every generic tree function taught it, and a rule that a marker never nests (nested in the MPC's block, it read the true plant's 1.0 for the model's 2.0) |
| The repeats pruned, a table beside the tree | Correct, but two shapes of one tree, and a bare `KeyError` at a pruned path |
| The copies kept as one Python object only | Silent under JAX and after `tree_map` or an optimizer step; needs this tie anyway |
| One variable wired to a list of paths | Silent for `with_leaf`, `problem_with` and a traced edit; the student types every path (`U.FieldInputSet_3.field.system.terrain.friction`); the same law at two paths draws twice |
| A guard only, no mechanism | Safe, but the MPC on one estimate and a law on a shared number become impossible |

The rulings: the tie at entry; the first path in the order plant, cost, sets, other blocks,
for the table only; an item edit of a deep copy lands at every path, and `with_leaf` stays an
internal edit along one path; `wrt`, laws and ports name the first path; no value check, the
first path wins; `planner.params` live; the `Simulator` out of scope; the words "first path"
and "other paths". They supersede the 2026-11-28 rulings (the `Link` marker, `planner.params`
a value tree, `J`'s root reordered), the first 2026-11-29 ruling that refused an edit at another path, and the later one that made
`with_leaf` keep the sharing (`with_leaf` is internal, and every path it writes is a first
path).

## 9. Decisions taken during the run

The automatic run that built SP-1 to SP-6 settled these details itself, each the simplest
option the plan allows:

- **The walk.** `FIRST_ROLES = ("plant", "cost", "X", "U", "X0", "Xf")`, then the tree's
  other entries in their order; inside a part, its own key order. An empty dict is no part.
- **The refusal's words** when the first path is deeper than a role: "the numbers at
  'cost.FieldCost.field.track.path'", and "build the path on a copy.deepcopy of its part".
- **`float_leaves`** memoizes non-empty dicts only; `J`'s table is read from `J.defaults`,
  which keeps the live view's identities.
- **Where `J` ties**: in `score` (inside `vmap`, after the draws and `z`), in `trajectory`
  before the run, and in `failure_cost_and_bound` for a tree at other numbers; `run` itself
  reads the tree it is given.
- **The draws**: a deterministic problem's `realize` returns its live view, already one dict;
  a stochastic one ties after the sources' seeds. `sample_params`' sparse draws copy each drawn
  first path to its other paths, in `law_draws`, one owner for both problem kinds.
- **The setter** ties, on both problem kinds; `problem_with`, `planner.solve(params=)`,
  `problem_at` and `nominal()` reach the tie through it, with no tie of their own.
- **The design point**: one helper, `at_design_point(tree, plant)` in `problems.py`, for the
  JAX transcriptions' `program_params`, MPPI's tree and the step model's;
  `nominal_plant_params` is unchanged. MPPI builds its tree from the live parts and copies it
  once.
- **The faces** tie in `merged`; `solution` binds the merged tree. The trajectory face reads
  its table from `planner.params` with the plant live (`live_shared_paths`): the
  transcriptions' tree holds the design-point plant as a new dict and every other role live,
  so `planner.params` stays live (DESIGN rule 4) on a stochastic problem too. MPPI's tree is a
  copy whole, so its face reads the table from its defaults; its `x0` stays the problem's
  array.
- **The step judge** reads `Xf`'s margin on the trial's tree too.
- **The environment** holds the tied nominal tree (the model's, `X`'s and `U`'s); the unused
  `set_params` attribute left with the sets' reads.
- **Value iteration** keeps reading its sets live (`dp.py`, the reference, untouched); the
  step model's tree holds the plant and the cost only.
- **The compiled diagram**: a sink's numbers are copied with a memo of the compiled copies,
  the originals held during the copy (a diagram's tree is assembled at each read).
- **The trajectory programs** read one tree, `tied_program_params` (`transcription.py`):
  `program_params` with each shared part at its first path, the plant at its design point.
  The NumPy program's cost and margins, the JAX program's default tree and the plan's cost
  signals read it, so with a law on a shared plant number the limits are planned at the
  law's mean on both backends (the rebuild path on JAX had read its limits at the plant's own
  value too). A problem with no shared part keeps its tree as it is.
- **The tests** live in one file, `tests/unittest/test_shared_parameters.py`.
- **The collision bodies** (§7): `CollisionBody.system` names the system that places a body
  (`None` for a body that places its own parts, whose field then holds `{}` at `"system"`);
  a mounted body exposes the system it is mounted on. The racecar's link frames
  (`graphical/catalog/racecar_skin.py`: `origin`, `ackermann_angles`) take their backend from
  the wheel radius and the wheelbase too, so its `tf` traces in its numbers.
- **The review**: two independent reviewers. Applied: `planner.params` kept live on a
  stochastic problem (the transcriptions had tied it, so an edit of `U` or a cost weight there
  was lost); MPPI's `x0`; a one-use tree helper inlined; one binding per line in the step
  judge; DESIGN names `bounds` beside `wrt`; the Simulator entry's Fix line.
- **The maintainer's rulings on the review's open points**: the tools' table is the attribute
  `shared_params`, documented in DESIGN rule 2; `FIRST_ROLES` stays in `core/params.py`, its
  comment pointing to DESIGN rule 2 as the order's one home; `law_draws` keeps its own loop;
  the compiled diagram's sink copy from the compile snapshot is a follow-up (its TODO row
  beside A6); the workbench supervisor is unchanged (its MPC can take one friction input at
  `plant.terrain.friction`).
