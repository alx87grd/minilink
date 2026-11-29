# One home for a shared number

A part held in two places (a car that is the plant and the system of a field on it, a track
that a law, a cost and a state set read) has one dict of numbers on the live objects, but
several paths in every tree a tool works on. A path edit reaches one of them; the others keep
the old value, silently. This doc is the design that fixes it, as the maintainer ruled it on
2026-11-29 after three rounds of independent reviews (§7). Its steps are SP-1 to SP-6; the workboard row is
**One home for each shared number** (A6, TODO §1.1).

## 1. The defect

### Where it sits

DESIGN §4, "Parameters", rule 2: a composite holds its parts' dicts by reference, so a number
has one home and a write in place lands everywhere. A part held by two composites (a field's
system that is also the problem's plant) makes the live parameters a graph: one dict, two
parents. Every tool turns that graph into a value, and a value is a tree:

- `float_leaves` (`core/params.py`), at the evaluator's build (`planning/evaluator.py`);
- `with_leaf`, the functional path edit (`core/params.py`);
- the per-role copies of the planners and the compiled diagram (`planning/trajectory_optimization/path_integral.py`,
  `core/compile/plan.py`);
- the JAX pytree, one leaf per path.

Each splits the shared dict into copies, and nothing in the value says the copies are one
number. `OutputField` is the first part that holds another system's numbers
(`delegated_params`, `core/fields.py`), so it is where the defect shows first; the track's
path, shared by a law, a distance cost and a state set, has it too.

### What a user hits

Measured on minilink `dev-alex` (d3dd44b5), a cloud machine, JAX on CPU, one run each; the
three reviewers' scripts reproduce every number.

A minimal cart: `m ẍ = u`, an output `P = k u ẋ`, the cost `‖x − x̄‖²_Q + R u² + P` and the
input set `P ≤ 5`, both on `OutputField(cart, "power", "P")`; a step input of 3, 1 s,
`dt = 0.01`. The compiled problem `J` has three paths to `k`: `plant.k`,
`cost.FieldCost.field.k`, `U.field.k`.

| Run | J | Feasibility margin |
| --- | --- | --- |
| Defaults, `k = 1` | 18.95 | −4.0 |
| `with_leaf(P, "plant.k", 3.0)` | 18.95 | −4.0, the edit ignored |
| `k = 3` on all three paths | 27.95 | −22.0 |

- `J.program(wrt=["plant.k"]).grad_J(z0)` is `[0.]`; the true derivative is 4.5.
- `problem_with(problem, tree)`, the route of `planner.solve(params=…)` and of
  `problem.params = tree`, writes each role in turn into the shared dict, so the last role
  written wins: a tree edited by `with_leaf` at `plant.k` has the plant edit undone by the
  field's stale copy. A tree edited after `copy.deepcopy` keeps the sharing (the copy's memo),
  so DESIGN rule 4's recipe works today; the defect is in `with_leaf`, `float_leaves`, the MPC's
  `bound_tree` and the tools' per-role copies.
- A law drawn on `plant.k` leaves the field's margin at −4.0.

The workbench's dynamic supervisor on its rally scene (the kinematic car, a 10 s horizon, six
limits as `OutputField` sets and costs) has six paths to the ground friction in `J` and seven
in its MPC's planner:

| Run | Feasibility margin |
| --- | --- |
| Defaults, friction 1.0 | 0.514 |
| Friction 0.5 on `plant.terrain.friction` | 0.514, the edit ignored |
| Friction 0.5 on all six paths | 0.381 |

The derivative of the input-set margin in the friction is 0.0 at the plant path and 6.605
once the copies follow it. The MPC refuses one port bound to several leaves
(`require_unique_ports`), so a supervisor has to bind seven ports and wire one estimate into
each.

## 2. The design, as ruled

**Tie at entry.** Every tree keeps its shape: each path a part is held at stays in the tree,
as today. A tool reads, once at build, which paths hold the same dict; the first of them is
the **home**, the others its **repeats**. Before the equations run, the tool copies the home
into every repeat. A path a user names goes to the home; a repeat is refused, the message
naming the home.

| Ruling | Choice | Rejected |
| --- | --- | --- |
| How a tool knows a share | A table `{repeat: home}` read from the live view at build, by identity, kept beside the tool's defaults; the tree keeps every path | A `Link(home)` marker in the tree (a new object every generic tree function must know, a digest and a deep-copy special case, a rule that a marker never nests); the repeats pruned from the tree (two shapes of one tree, a bare `KeyError` at a repeat); the copies kept as one Python object only (JAX flattens them to separate leaves: `jax.grad` gave 2.0 and 10.0 for 12.0, and `tree_map` or an optimizer step split them); one variable wired to a list of paths (the user types every machine path, and `with_leaf`, `problem_with` and the draws stay wrong) |
| An edit at a repeat | Refused, the message naming the home (`'U.field.k' is a number held twice: write it at its home 'plant.k'`) | Accepted and carried to every copy, two different values raising: friendlier, more logic, and a traced value at a repeat still has to raise |
| Which path is the home | The first in the tree's order, the problem's roles first (`plant`, the cost, the sets, in the problem's order), then the loop's other blocks: a number has the same home in `J`, the planner and the MPC | The loop's blocks first, as `J` builds its tree today: a track a path follower holds by reference would have its home at `controller.path` in `J` and under `cost` in the planner |
| What `planner.params` returns | The live tree, as DESIGN rule 4 says: the `copy.deepcopy` recipe keeps the sharing, and the tie makes `with_leaf` right too | A value tree, as every tool's (ruled on 2026-11-28 for the `Link` design, superseded) |

What does not change: the fields, sets and costs, their math `V(x, u, t; p)` on their own
tree, `OutputField` holding its system's dict, the one leaf per MPC port, the printed tree.
Two distinct objects share a number by sharing the part that holds it (a terrain, a tire, a
path); a tie between leaves of unrelated parts is not part of the design.

### The pieces (`core/params.py`, internal)

- **`shared_paths(view)`**: `{repeat: home}`, each non-empty dict met a second time, by
  identity, mapped to its first path. It reads the live view, before any copy:
  `float_leaves`, `with_leaf` and the per-role copies have already lost the sharing.
- **`tied(tree, shared)`**: the tree the equations read, each repeat replaced by its home's
  subtree, the same objects. It runs inside the traced function, after every draw and every
  overlay of `z`, so JAX sums the derivative over every use at the home; a tree tied earlier
  and then edited by path splits again.
- **`require_home(path, shared)`**: refuses a path through a repeat, naming the home. The paths
  a user names: `wrt`, `bounds`, the laws of `problem.distributions`, an MPC binding.
- **The check of a tree a user hands back** (`checked`, the problem's setter, `problem_with`): a
  repeat whose value differs from both its default and its home is refused, naming the home.
  A repeat left at its default follows the home through the tie.
- **`float_leaves`** keeps an identity memo, so `J.params` and its deep copy keep the sharing
  as the live tree does.

### Each tool

A tool reads the table once, at build, and ties on each call:
`self.shared = shared_paths(view)`; `merged = tied(checked(params, self.defaults), self.shared)`.
A tool's table is relative to its own root, so an MPC's tree held inside a loop's tree has its
own homes (`controller.solve.plant`), and its limits read the model's numbers, not the true
plant's.

| Tool | Under the design |
| --- | --- |
| The compiled problem `J` (`planning/evaluator.py`) | its root built with the problem's roles first; `shared` at build; the run, the score, the trajectory and `failure_cost_and_bound` tie, after the draws and the overlay of `z`; `program(wrt=…)`, `bounds` and the laws through `require_home` |
| The problem's draws (`problems.py`: `realize`, `with_law_draws`, `sample_params`) | draw at the home and tie; each consumer (`step_evaluation`, the RL environment's episode tree) reads the tied tree |
| The transcriptions' design-point plant (`direct_collocation.py`, `shooting.py`, `nominal_plant_params`) | the table read from the live tree first, the law's mean written at the home, then tied, so the limits read the mean too |
| The planner face (`planning/trajectory_optimization/compiled.py`) | `solve`, `initial`, `solution`, `problem_at` tie before the parts read it |
| `MPPIPlanner` (`planning/trajectory_optimization/path_integral.py`) | the table read from the live tree before its per-role copies; the same as the planner face |
| `ModelPredictiveController` (`mpc/predictive.py`) | binds the home; `bound_tree` writes it and the solve ties, so every limit reads the port; a binding at a repeat raises with the home named |
| `planner.solve(params=…)`, `problem_with`, the problem's setter (`planning/planner.py`, `problems.py`) | check the tree handed back, then tie before routing, so the last role written no longer undoes the plant |
| `Simulator` and the compiled diagram (`core/compile/plan.py`) | one deep copy of the whole tree in place of the per-block copies, so the sharing survives; the tie where a path edit enters |
| The Jacobian evaluator (`core/compile/evaluators/jacobian.py`) | sensitivities at the home, the tie summing them; with its first case |

### In user code

The code a student writes without knowing of the share is right:

```python
J(with_leaf(J.params, "plant.k", 3.0))                     # the cost and the limit follow
program = J.program(wrt=["plant.k"])                        # one entry of z, every use summed
mpc = ModelPredictiveController(
    planner, inputs={"x0": "x0", "plant.terrain.friction": "friction"}
)
problem = PlanningProblem(car, ..., distributions={"plant": {"m": Uniform([0.9], [1.1])}})

with_leaf(J.params, "U.field.k", 3.0)   # refused when J reads it: write it at 'plant.k'
```

What a student learns, in DESIGN rule 2: a part held twice is one number, written at its first
path; the other paths follow it. In `jax.grad(J)(J.params)` the repeats read 0, the derivative
summed at the home.

## 3. Steps

- **SP-1, the pieces**: `shared_paths`, `tied`, `require_home`, the check of a tree handed
  back, the memo in `float_leaves`; unit tests on a hand-built graph (a nested share, an empty
  dict, a share inside a share).
- **SP-2, the compiled problem**: `J`'s root with the problem's roles first, the tie at the
  equations' entry, the problem's draws and `sample_params`, the refusals; the cart's table
  above as a test.
- **SP-3, the planners**: the planner face, the MPPI, the transcriptions' design-point plant,
  `planner.solve(params=)`, `problem_with` and the problem's setter.
- **SP-4, the MPC**: a binding at the home, a refusal at a repeat.
- **SP-5, the simulator and the compiled diagram**: one deep copy of the whole tree.
- **SP-6, DESIGN**: rule 2 gains "a part held twice is one number, written at its first path,
  the problem's roles first; the other paths follow it, and a path a user names through a
  repeat is refused". Rule 4 is unchanged. The workbench's dynamic supervisor then binds one
  friction port at `plant.terrain.friction`.

## 4. Tests

1. `shared_paths` finds each repeat and its home on a hand-built graph; `tied` puts the home's
   subtree at every repeat; a deep copy keeps the table's meaning; a jitted call runs.
2. A path through a repeat (`with_leaf` then a tool's read, `wrt`, `bounds`, a law, an MPC
   binding) raises and names the home.
3. The cart: an edit at `plant.k` moves `J` and the margin to the all-paths values
   (27.95, −22.0).
4. `jax.grad` at the home equals a central difference (4.5 on the cart); `z` has one entry; the
   repeats read 0 in `jax.grad(J)(J.params)`.
5. An MPC binding the home changes the plan's field constraint; a binding at a repeat raises.
6. `problem.params = tree` and `planner.solve(params=…)` keep a plant edit made with `with_leaf`.
7. A law on a plant leaf moves the field's margins across trials; `problem.realize` and
   `sample_params` draw the field's copy too.
8. A field on a system that is not the plant keeps its own numbers, with no repeat; a deep copy
   of the plant (an MPC's model on purpose mismatched) is a second home.
9. `test_no_recompile` passes, a deep copy of the tree has the same `tree_digest`, and the
   seeded baselines of problems with no shared part stay byte-identical.
10. `J` of an MPC loop whose model's number differs from the plant's (`k = 2` against `k = 1`):
    the MPC's limits read the model's 2.0.
11. A stochastic problem (a law on `plant.m`): `J.program(wrt=["plant.k"])` has the gradient of a
    central difference, every copy reads the overlaid `k`, and the vmapped result has one axis
    of trials.
12. A law at a repeat (`distributions={"U": {"field": {"k": law}}}`) is refused, naming the home.
13. A stochastic planner's design-point plant: the limits read the law's mean, and an MPC
    binding at `plant.k` reaches them.
14. A path follower holding a track a cost also reads: the track's home is the same path in
    `J`, `planner.params` and the MPC's tree; an edit at `controller.path` is refused.

## 5. Risks

- **The home moves with the key order**: with the problem's roles first, the plant is the home
  of any part it holds; reordering the cost terms can still move a home that is not the
  plant's. Every refusal names the home.
- **A repeat edit is refused late**: `with_leaf` at a repeat succeeds, and the tool that reads
  the tree raises. `with_leaf` knows no tool's table.
- **The tree still shows every copy**: the rally problem keeps its 105 leaves; the repeats are
  inert in a gradient (0) and in a hand-written tree (overwritten by the tie unless edited,
  then refused).
- **The live tree is read once, at build**: a part replaced after the build (a new dict
  assigned) is a new build's business, as any other edit of a tool's numbers (rule 6).
- **Cost**: the tie takes 1.3 µs per call on the host for two repeats (best of 5 × 2000); under
  `jit` it runs at trace time only. `J(p)` on the cart, warm, median of 30: 16.6 ms against
  16.5 ms today on NumPy, 0.24–0.38 ms on both sides on JAX.

## 6. Open detail

- **The collision bodies**: `mount` reads the plant's `tf` with no `params`
  (`planning/spatial/collision.py`), so the plant's numbers are constants there, with no
  gradient. Holding `{"system": on.params}` would put them in the same mechanism. In this
  change or the next: the maintainer's pick.

## 7. How the design was chosen

Three rounds of independent reviews, each reproducing §1's numbers.

- **First round** (three reviewers): a `Link(home)` marker at each repeat of a value tree.
- **Second round** (a blind design, a correctness hunt, an architecture review): the `Link`
  kept, with its holes found and fixed: a linked tree nested in the MPC's solve block resolved
  against the loop's root (the MPC's limits read the true plant's 1.0 for its model's 2.0); a
  resolve in `realize` zeroed the stochastic gradient; a law at a link path dropped the home's
  other numbers; `problem.realize`, `sample_params` and the design-point plant made fresh dicts;
  a `Link` digested by its `id`.
- **Third round** (five reviewers on the simplest designs: the repeats pruned, the copies kept
  as one object, one variable wired to several paths, a complexity audit, a blind smallest
  fix): about half the `Link` design's parts came from the marker itself. Three reviewers
  reached the tie at entry independently; prototyped on the cart, the MPC loop, the stochastic
  gradient, the draws and the shared track, it passed every case with no silent one, in about
  85 lines in four files and no new name. Pointers alone split under JAX and under `tree_map`;
  the wiring left `with_leaf`, `problem_with` and a traced edit silently wrong and made the
  student type paths such as `U.FieldInputSet_3.field.system.terrain.friction`.

Every finding of the second round holds for the tie at entry and is folded into §2 to §4: the
tie after the draws and the overlay, the refusal of a law at a repeat, the draws and the
design-point plant at the home, the problem's roles first. The nested-tree hole has no
counterpart: a tool's table is relative to its own root.
