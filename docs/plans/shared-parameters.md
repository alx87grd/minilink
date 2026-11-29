# One home for a shared number

The workboard row: **One home for each shared number** (A6, TODO §1.1), v0.4. Steps SP-1 to
SP-6 below. Ruled by the maintainer on 2026-11-29, after three rounds of independent reviews
(§8).

## 1. The problem

A part can be held by two composites: a car that is the plant and also the system of an
`OutputField` limit; a track that a path-following law, a cost and a state set all read. On the
live objects this is right: the part's `params` is one dict, held by reference (DESIGN §4,
"Parameters", rule 2), so a write in place lands everywhere.

Every tool, though, works on a tree of values with one path per holder. The cart below has
three paths to one number `k`: `plant.k`, `cost.FieldCost.field.k`, `U.field.k`. The sharing
is lost wherever a tree is copied path by path:

- `float_leaves` (`core/params.py`), at the evaluator's build (`planning/evaluator.py`);
- `with_leaf`, which copies only along the edited path (`core/params.py`);
- the per-role and per-block copies (`trajectory_optimization/path_integral.py`,
  `core/compile/plan.py`), and the MPC's `bound_tree` (`mpc/predictive.py`);
- the JAX pytree: a dict held twice flattens to two leaves, and `jax.grad` splits the
  derivative between them.

An edit at one path then reaches one copy, and nothing says so.

### Measured

minilink `dev-alex` (d3dd44b5), a cloud machine, JAX on CPU; every number reproduced by at
least two reviewers.

A cart `m ẍ = u` with the output `P = k u ẋ`; the cost `‖x − x̄‖²_Q + R u² + P` and the input set
`P ≤ 5`, both on `OutputField(cart, "power", "P")`; a step input of 3, 1 s, `dt = 0.01`.

| Run | J | Input-set margin |
| --- | --- | --- |
| Defaults, `k = 1` | 18.95 | −4.0 |
| `with_leaf(p, "plant.k", 3.0)` | 18.95 | −4.0: the edit ignored |
| `k = 3` at all three paths | 27.95 | −22.0 |

- `J.program(wrt=["plant.k"])` has the gradient `[0.]`; the true derivative is 4.5.
- `planner.solve(params=tree)` and `problem.params = tree` route each role in turn into the
  shared dict, so the last one written wins: a `with_leaf` edit at `plant.k` is undone by the
  field's stale copy. (A tree edited after `copy.deepcopy` keeps the sharing, so DESIGN rule 4's
  recipe works today.)
- A law on `plant.k` draws the plant and leaves the limit at `k = 1`.
- An MPC port bound at `plant.k` reaches the plant only.

On the workbench's rally scene (the kinematic car, six `OutputField` limits on the ground
friction), an edit of the friction at the plant leaves the margin at 0.514 instead of 0.381,
its derivative is 0.0 instead of 6.605, and the MPC needs seven ports for one estimate.

## 2. The rule

**A part held twice is one number, written at its first path, its home. The other paths are
its repeats: the tool copies the home into them before the equations run, and refuses a path
a user names through one.**

The home is the first path in the tool's tree, with the problem's roles first (`plant`, the
cost, the sets, in the problem's order) and the loop's other blocks after them. The plant is
then the home of every part it holds, and a number has the same home in `J`, the planner and
the MPC.

What does not change:
- every tree keeps its shape and its printout;
- the fields, sets and costs, their math `V(x, u, t; p)` on their own subtree;
- `OutputField` holding its system's dict;
- `planner.params`, live as DESIGN rule 4 says;
- one leaf per MPC port.

Two distinct objects share a number by sharing the part that holds it (a terrain, a tire, a
path). Tying two leaves of unrelated parts is not part of the design.

## 3. How it works

Three internal functions in `core/params.py`, no new public name:

- **`shared_paths(view)`** returns `{repeat: home}`: each non-empty dict met a second time,
  by identity, mapped to the first path it was met at. It reads the live view, before any
  copy has lost the sharing.
- **`tied(tree, shared)`** returns the tree the equations read: each repeat replaced by its
  home's subtree, the same objects. It runs inside the traced function, so JAX sums the
  derivative over every use at the home.
- **`require_home(path, shared)`** refuses a path through a repeat:
  `'U.field.k' is a number held twice: write it at its home 'plant.k'`.

A tool reads the table once at build and ties on every call:

```python
self.shared = shared_paths(view)                                  # at build
merged = tied(checked(params, self.defaults), self.shared)        # on each call
```

Three rules fix where these run:

1. **Tie last.** The tie runs after every draw and after `z` is written into the tree, at the
   entry of the equations: the rollout, the score, the trajectory, the failure bound. A tree
   tied earlier and then edited by path splits again.
2. **Check what comes back.** A tree a user hands back (`checked`, `problem_with`, the
   problem's setter) is refused when a repeat differs from both its default and its home; a
   repeat left at its default follows the home.
3. **One table per tool, relative to its root.** An MPC's tree held inside a loop's tree
   (`controller.solve`) has its own homes, so its limits read the model's numbers, not the true
   plant's.

`float_leaves` also gains an identity memo, so `J.params` and its deep copy keep the sharing
as the live tree does.

## 4. In user code

The code a student writes without knowing of the share is right:

```python
J(with_leaf(J.params, "plant.k", 3.0))                 # the cost and the limit follow
program = J.program(wrt=["plant.k"])                    # one entry of z, every use summed
mpc = ModelPredictiveController(
    planner, inputs={"x0": "x0", "plant.terrain.friction": "friction"}
)
problem = PlanningProblem(car, ..., distributions={"plant": {"m": Uniform([0.9], [1.1])}})
```

A repeat is refused, the message naming the home:

```python
J(with_leaf(J.params, "U.field.k", 3.0))   # 'U.field.k' ... write it at its home 'plant.k'
```

In `jax.grad(J)(J.params)` the repeats read 0: the derivative is summed at the home.

## 5. Each tool

| Tool | Change |
| --- | --- |
| The compiled problem `J` (`planning/evaluator.py`) | its root with the problem's roles first; the table at build; the tie at the equations' entry; `wrt`, `bounds` and the laws through `require_home` |
| The problem's draws (`problems.py`: `realize`, `with_law_draws`, `sample_params`) | draw at the home, then tie; `step_evaluation` and the RL environment read the tied tree |
| The design-point plant (`direct_collocation.py`, `shooting.py`, `nominal_plant_params`) | the table from the live tree first, the law's mean written at the home, then tied |
| The planner face (`trajectory_optimization/compiled.py`) | `solve`, `initial`, `solution`, `problem_at` tie before the parts read the tree |
| `MPPIPlanner` (`trajectory_optimization/path_integral.py`) | the table from the live tree before its per-role copies; then as the planner face |
| `ModelPredictiveController` (`mpc/predictive.py`) | a binding at the home; `bound_tree` writes it and the solve ties; a binding at a repeat raises |
| `planner.solve(params=)`, `problem_with`, the problem's setter (`planner.py`, `problems.py`) | the check of §3, then the tie, before routing |
| `Simulator` and the compiled diagram (`core/compile/plan.py`) | one deep copy of the whole tree in place of the per-block copies |
| The Jacobian evaluator (`core/compile/evaluators/jacobian.py`) | sensitivities at the home; with its first case |

## 6. Steps and tests

- **SP-1, the pieces**: `shared_paths`, `tied`, `require_home`, the check, the memo in
  `float_leaves`.
- **SP-2, the compiled problem and the draws**: `J`'s root order, the tie, the refusals,
  `realize` and `sample_params`.
- **SP-3, the planners**: the planner face, the MPPI, the design-point plant,
  `planner.solve(params=)`, `problem_with` and the setter.
- **SP-4, the MPC**: a binding at the home, a refusal at a repeat.
- **SP-5, the simulator and the compiled diagram**: one deep copy of the tree.
- **SP-6, DESIGN**: rule 2 gains §2's rule in one sentence; rule 4 is unchanged. The
  workbench's dynamic supervisor then binds one friction port at `plant.terrain.friction`.

The tests, each in the step that makes it pass:

1. `shared_paths` finds each repeat and its home on a hand-built graph (a nested share, an
   empty dict, a share inside a share); `tied` puts the home's subtree at every repeat; a
   jitted call runs.
2. A path through a repeat raises and names the home: a `with_leaf` edit read by a tool, `wrt`,
   `bounds`, a law, an MPC binding.
3. The cart: an edit at `plant.k` gives 27.95 and −22.0.
4. `jax.grad` at the home equals a central difference (4.5 on the cart); `z` has one entry.
5. An MPC port at the home moves the plan's field constraint.
6. `planner.solve(params=)` and `problem.params = tree` keep a `with_leaf` edit at the plant.
7. A law on a plant leaf moves the limit's margin across trials; `problem.realize` and
   `sample_params` draw the limit's copy too.
8. A field on a system that is not the plant has no repeat; a deep copy of the plant (an MPC's
   model, mismatched on purpose) is a second home.
9. `test_no_recompile` passes, a deep copy keeps the `tree_digest`, and the seeded baselines of
   problems with no shared part stay byte-identical.
10. An MPC loop whose model has `k = 2` and whose plant has `k = 1`: the MPC's limits read 2.0.
11. A law on `plant.m`: `J.program(wrt=["plant.k"])` matches a central difference, and the
    batched result has one axis of trials.
12. A law at a repeat (`distributions={"U": {"field": {"k": law}}}`) is refused.
13. A stochastic planner: the limits read the law's mean, and an MPC port at `plant.k` reaches
    them.
14. A path follower and a cost on one track: the track's home is the same path in `J`,
    `planner.params` and the MPC; an edit at `controller.path` is refused.

## 7. Costs and risks

- **The tree shows every copy**: the rally problem keeps its 105 leaves; a repeat is inert
  (overwritten by the tie, or refused when edited).
- **A repeat edit is refused late**: `with_leaf` at a repeat succeeds; the tool that reads the
  tree raises, since `with_leaf` knows no tool's table.
- **The home follows the key order**: with the problem's roles first, the plant is always the
  home of what it holds; reordering cost terms can still move a home that is not the plant's.
  Every refusal names the home.
- **Read once, at build**: a part replaced after the build (a new dict assigned) needs a new
  build, as any other change of a tool's numbers (rule 6).
- **Speed**: the tie takes 1.3 µs per call for two repeats (best of 5 × 2000, host); under `jit`
  it runs at trace time only. `J(p)` on the cart, warm, median of 30: 16.6 ms against 16.5 ms
  on NumPy; 0.24–0.38 ms on both sides on JAX.
- **Size**: a prototype passed the cart, the MPC loop, the stochastic gradient, the law at a
  repeat, the draws, the shared track and the jit checks with +86 −11 lines in `params.py`,
  `evaluator.py`, `problems.py` and `predictive.py`; the other tools need about 12 more.

**Open detail [ask]**: the collision bodies. `mount` reads the plant's `tf` with no `params`
(`planning/spatial/collision.py`), so the plant's numbers are constants there, with no
gradient; holding `{"system": on.params}` would put them under this rule. In this change or
the next: the maintainer's pick.

## 8. Why this design

Three rounds of independent reviews, eleven reviewers in all, each reproducing §1.

| Design | Verdict |
| --- | --- |
| **The tie at entry** (this plan) | No silent case; about 100 lines, no new name, today's trees. Reached independently by three reviewers |
| A `Link(home)` marker at each repeat | Correct once amended, but about half its parts served the marker itself: a pytree node, deep-copy and digest special cases, every generic tree function taught it, and a rule that a marker never nests (nested in the MPC's block, it read the true plant's 1.0 for the model's 2.0). It also made `planner.params` a copy |
| The repeats pruned, a table beside the tree | Correct, but two shapes of one tree, and a bare `KeyError` at a repeat |
| The copies kept as one Python object | Silent under JAX (`grad` gave 2.0 and 10.0 for 12.0) and after `tree_map` or an optimizer step; needs this tie anyway |
| One variable wired to a list of paths | Silent for `with_leaf`, `problem_with` and a traced edit; the student types every path (`U.FieldInputSet_3.field.system.terrain.friction`); the same law at two paths draws twice |
| A guard only, no mechanism | Safe, but the MPC on one estimate and a law on a shared number become impossible |

The rulings: the tie at entry; an edit at a repeat refused, not carried to the others; the
problem's roles first; `planner.params` live. That last one supersedes the 2026-11-28 ruling
that made it a value tree.
