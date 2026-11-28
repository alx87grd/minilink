# One home for a shared number

A part held in two places (a car that is the plant and the system of a field on it, a track
that a law, a cost and a state set read) has one dict of numbers on the live objects, but
several paths in every tree a tool works on. A path edit reaches one of them; the others keep
the old value, silently. This doc is the design that fixes it, as the maintainer ruled it on
2026-11-28 after three independent reviews, amended the same day after a second round of three
independent reviews (§7). Its steps are SP-1 to SP-6; the workboard row is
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

**A value tree names each number once.** The first path to a shared dict, in the tree's own
order, is its home; every later path holds `Link(home=…)`. The live objects keep sharing by
reference, so a write in place still lands everywhere.

| Ruling | Choice | Rejected |
| --- | --- | --- |
| How a value tree marks a repeat | A `Link(home)` in the tree, at the repeated path | The repeat pruned, with a table of links beside the tree: the tree would no longer say where a field reads its numbers |
| Which path is the home | The first in the tree's order | The shallowest path; a fixed order of roles (the generic helper would know role names) |
| What `planner.params` returns | The linked value tree, as every tool's `params`: one tree form for every tool, so `with_leaf`, `wrt` and a port take the same path everywhere. A public change of DESIGN rule 4: `planner.params` is no longer live; an edit of the problem goes to its parts | The live tree: the `copy.deepcopy` recipe keeps working, but `planner.params` is the one tree unlike every tool's, and `with_leaf` on it stays wrong unless it learns the sharing |
| The order of a tool's root | The problem's roles first (`plant`, the cost, the sets, in the problem's order), then the loop's other blocks: a number shared by a law and the problem has the same home in `J`, the planner and the MPC | The loop's blocks first, as `J` builds its tree: a track a path follower holds by reference has its home at `controller.path` in `J`, under `cost` in the planner |
| `Link` a public name | Internal to `core/params.py`; DESIGN rule 2 describes it and a tree's printout shows it (`Link('plant')`) | Exported from `minilink.core`: a public name for an object no user builds |

What does not change: the fields, sets and costs, their math `V(x, u, t; p)` on their own
tree, `OutputField` holding its system's dict, the one leaf per MPC port. Two distinct objects
share a number by sharing the part that holds it (a terrain, a tire, a path); a tie between
leaves of unrelated parts is not part of the design.

**A `Link` lives only in a tool's root value.** No object's `params` ever holds one: a tree a
block keeps (the MPC's solve block, `mpc/predictive.py:177`) stays resolved, its dicts shared by
reference, and only the snapshot a tool makes of its own root creates links. A link's home is a
path from that root, so a linked tree nested in another tool's tree would resolve against the
wrong root (the MPC's limits would read the true plant, not its model).

### The pieces (`core/params.py`)

- **`Link(home)`**: a frozen dataclass naming the home path, registered as a JAX pytree node
  with no children, so a traced tree carries it as structure; `__deepcopy__` returns itself,
  and `leaf_bytes` (`tree_digest`) hashes it by its home, not its `id`, so a copied tree keeps
  its digest and the frozen form (`core/compile/evaluators/base.py:98`). Internal to
  `params.py`.
- **`snapshot(view)`**: the value tree of a live view: its leaves as floats (what
  `float_leaves` does), and each non-empty dict met a second time, by identity, a `Link` to its
  first path. It reads the live view, before any copy: a copy, `float_leaves` or a path edit
  has already lost the sharing.
- **`resolved(tree)`**: the tree the equations read, each `Link` replaced by its home's
  subtree, the same objects. One value then stands at every path that reads it, and JAX sums
  its derivative over every use. It runs at the entry of the equations only (the rollout,
  the score, the trajectory, the failure bound), after every draw and every overlay of `z`:
  a tree resolved earlier and then edited by path splits again.
- **`lookup`, `with_leaf`, and every path a user names**: refuse to pass through a `Link`, the
  message naming the home (`"U.field" is a link to "plant": edit "plant.k"`). The paths a user
  names: `wrt`, `bounds`, the laws of `problem.distributions`, an MPC binding.
- **The checks** (`checked`, `require_complete`, `merge_known`): a `Link` stands where the
  reference has the same `Link`; a number or a dict where the reference holds a `Link` is
  refused with the home named (`np.shape(Link)` is `()`, so a float would otherwise pass).
  `flatten` and `flat_leaves` never yield a `Link` as a leaf; `host_tree` and `numbers_key`
  carry it as structure.
- **`route_tree`** and the problem's setter skip a `Link`: the shared dict is routed once, at
  its home. The setter snapshots the incoming tree too, so a live tree (`problem.nominal()`,
  `problem.params = edited(problem.params, …)`) passes: a dict at a link path is accepted when
  it is the same object as its home's dict in that tree.

### Each tool

A tool snapshots once, at build (DESIGN rule 6), and resolves on each call:
`self.defaults = snapshot(view)`; `merged = resolved(checked(params, self.defaults))`.

| Tool | Under the design |
| --- | --- |
| The compiled problem `J` (`planning/evaluator.py`) | its root built with the problem's roles first; `params`, `pack`, `unpack`, `bounds`, `realize` and `program(wrt=…)` on the linked tree; the run, the score, the trajectory and `failure_cost_and_bound` resolve, after the draws and the overlay of `z`; the trial axes tree is built from the resolved tree, so a copy of a drawn home carries its axis |
| The problem's draws (`problems.py`: `realize`, `with_law_draws`, `sample_params`, `nominal_plant_params`) | draw on `snapshot(parts_view())` and return the linked tree; each consumer (`step_evaluation`, the RL environment) resolves |
| The transcriptions' design-point plant (`direct_collocation.py`, `shooting.py`, `program_params`) | snapshot the live tree first, then write the law's means at the home, so the limits read the mean too; the same for every planner and for `nominal()` |
| The planner face (`planning/trajectory_optimization/compiled.py`) | `defaults` the linked tree; `solve`, `initial`, `solution`, `problem_at` resolve before the parts read it |
| `ModelPredictiveController` (`mpc/predictive.py`) | binds the home; `bound_tree` writes it and the solve resolves, so every limit reads the port; a binding at a link path raises with the home named; the solve block's own `params` is the resolved tree, never a linked one |
| `MPPIPlanner` (`planning/trajectory_optimization/path_integral.py`) | the same as the planner face; the nominal plant substitution takes the links from the live tree first |
| `planner.params`, `planner.solve(params=…)`, `problem_with` (`planning/planner.py`) | the linked tree; the recipe is one `with_leaf` at the home |
| `Simulator` and the compiled diagram (`core/compile/plan.py`) | one snapshot of the whole loop; a loop with no shared part has no link and runs as today |
| The Jacobian evaluator (`core/compile/evaluators/jacobian.py`) | sensitivities by home path, summed over every use |
| `flatten`, `canonical_tree`, `tree_digest`, and `host_tree` (`planning/planner.py`) | carry a `Link` as structure, never as a leaf; `tree_digest` hashes it by its home |

### In user code

```python
# An MPC on the estimated ground: one leaf, one port
mpc = ModelPredictiveController(
    planner, inputs={"x0": "x0", "plant.terrain.friction": "friction"}
)

# The ground identified or tuned: one entry of z, its gradient over every use
program = J.program(wrt=["plant.terrain.friction"])

# The limits, as today
phi_r = OutputField(car, "grip", "phi_r").as_input_set(upper=0.9)
```

A one-off solve:

```python
p = with_leaf(planner.params, "plant.terrain.friction", 0.5)
planner.solve(params=p)
```

## 3. Steps

- **SP-1, the pieces**: `Link`, `snapshot`, `resolved`, the refusals in `lookup` and
  `with_leaf`, the checks, `route_tree`; unit tests on a hand-built graph (a nested share, an
  empty dict, a share inside a share).
- **SP-2, the compiled problem**: `J`'s root with the problem's roles first; `J` and `realize`
  on the linked tree, the resolve at the equations' entry; the problem's draws and
  `sample_params`; the refusal of a law at a link path; the cart's table above as a test.
- **SP-3, the planners**: the planner face, the MPPI, the transcriptions' design-point plant,
  `planner.params`, `problem_with` and the problem's setter.
- **SP-4, the MPC**: a binding at the home, a refusal at a link path, the solve block's tree
  resolved.
- **SP-5, the simulator and the compiled diagram**: one snapshot of the loop.
- **SP-6, DESIGN**: rule 2 gains "a value tree names each number once, at its first path; a
  repeat is a `Link` to it"; rule 4's planner `params` becomes the linked tree, the in-place
  write going to the problem's parts, named as a change of public behaviour. The workbench's
  dynamic supervisor then binds one friction port at `plant.terrain.friction`.

## 4. Tests

1. `snapshot` puts a `Link` at the repeated path; `resolved` gives back the same subtree;
   `deepcopy` keeps the `Link`; a jitted call over a linked tree runs.
2. `lookup` and `with_leaf` through a link raise and name the home.
3. The cart: an edit at `plant.k` moves `J` and the margin to the all-paths values
   (27.95, −22.0).
4. `jax.grad` at the home equals a central difference (4.5 on the cart) and the sum of the
   per-copy derivatives today; `z` has one entry.
5. An MPC binding the home changes the plan's field constraint; a binding at a link raises.
6. `problem.params = tree` and `planner.solve(params=…)` keep a plant edit.
7. A law on a plant leaf moves the field's margins across trials.
8. A field on a system that is not the plant keeps its own entry, with no link; a deep copy of
   the plant (an MPC's model on purpose mismatched) is a second home.
9. `test_no_recompile` passes, a deep copy of a linked tree has the same `tree_digest`, and
   the seeded baselines of problems with no shared part stay byte-identical.
10. `J` of an MPC loop whose model's number differs from the plant's (`k = 2` against `k = 1`):
    the MPC's limits read the model's 2.0, and no `Link` is in any block's `params`.
11. A stochastic problem (a law on `plant.m`): `J.program(wrt=["plant.k"])` has the gradient of a
    central difference, every copy reads the overlaid `k`, and the vmapped result has one axis
    of trials.
12. A law at a link path (`distributions={"U": {"field": {"k": law}}}`) is refused, naming the
    home; `problem.realize` and `sample_params` with a law on `plant.k` draw the field's copy
    too.
13. A stochastic planner's design-point plant: the limits read the law's mean, and an MPC
    binding at `plant.k` reaches them.
14. A path follower holding a track a cost also reads: the track's home is the same path in
    `J`, `planner.params` and the MPC's tree.

## 5. Risks

- **The home moves with the key order**: with the problem's roles first, the plant is the
  home of any part it holds; reordering the cost terms can still move a home that is not the
  plant's. Every refusal at a link names the home.
- **The live tree is read once, at build**: a part replaced after the build (a new dict
  assigned) is a new snapshot's business, as any other edit of a tool's numbers (rule 6).
- **Cost**: `resolved` takes 8 to 14 µs per call on the host for seven links (two reviewers'
  measurements, 1000 calls each); under `jit` it runs at trace time only. The rally problem's
  tree goes from 105 leaves to 42.

## 6. Open detail

- **The collision bodies**: `mount` reads the plant's `tf` with no `params`
  (`planning/spatial/collision.py`), so the plant's numbers are constants there, with no
  gradient. Holding `{"system": on.params}` would put them in the same mechanism. In this
  change or the next: the maintainer's pick.

## 7. Amendments

The second round of reviews (one blind design, one correctness hunt, one architecture review)
kept the design: no alternative beat it (a declared tie table costs every student a path list;
a field that reads the problem's tree breaks the one signature; a dedupe at the solver only
leaves `with_leaf` and the laws wrong). Its findings, each reproduced, are folded into §2 to §4
above:

- a `Link` only in a tool's root value, never in an object's `params` (the MPC loop read the
  true plant's 1.0 for its model's 2.0);
- the resolve at the equations' entry, after the draws and the overlay (resolved in `realize`,
  the stochastic gradient was 0.0 for 4.5, and a home's copy lost its trial axis);
- the refusal of a law at a link path (`merge_tree` replaced the `Link` with `{"k": draws}`,
  silently);
- `problem.realize`, `sample_params` and the transcriptions' design-point plant on the linked
  tree (each made a new dict, its limits at the old number);
- a `Link`'s digest by its home and `__deepcopy__` returning itself;
- the maintainer's three rulings: the problem's roles first in a tool's root, `Link` internal,
  and `planner.params` the linked tree for one tree form across the tools.
