# One home for a shared number

The workboard row: **One home for each shared number** (A6, TODO §1.1), v0.4, on the branch
`dev-one-dict`. Ruled by the maintainer on 2026-11-29 after three designs were built and
reviewed (§5).

## 1. The problem

A part can be held by two objects of one problem: a car that is the plant and the system of
an `OutputField` limit; a body mounted on the plant; a track a path-following law, a cost and
a corridor set all read. On the live objects this is right: the part's `params` is one dict,
held by reference. Every tool works on a tree of numbers, though, and a tree copied path by
path splits the part: an edit at the plant left the limit at the old value, `jax.grad` gave
0 at the plant for a true 4.5, a law on the plant drew the plant and not the limit, and the
workbench MPC needed seven friction ports for one estimate.

## 2. The rule

**A part two objects hold is one dict at every path, in the live objects and in every tool's
tree: every path to a number is that number.**

```python
p = J.params                    # a ParamTree
p["U"]["field"]["k"] = 3.0      # the same number as p["plant"]["k"]
jax.grad(J)(p)["plant"]["k"]    # the total derivative, read the same at every path
```

- An edit, a law, an MPC port and `wrt` act on the number at any path; naming it twice in
  one list is refused (`require_named_once`).
- A tree a tool or a verb takes is refused when a shared part arrives as two dicts (a tree
  read back from a file, a plain dict JAX flattened): a tree comes from the tool's own.
- Assigning a tree to an object writes its numbers into the dicts already held.
- A part that should differ is a copy: `OutputField(copy.deepcopy(car), …)`.

## 3. How it works (`core/params.py`)

1. `ParamTree`: a `dict` registered with JAX, each distinct number one leaf named by its
   first path, a shared dict rebuilt as one dict; registered through one entry
   (`register_with_loaded_jax`) when minilink loads JAX, at import, and when a tree is built
   or copied.
2. One rebuild that keeps the sharing (`rebuilt`), under `with_leaf`, `merge_tree`,
   `merge_known` and `detached`; `map_leaves` and `canonical_tree` keep it by their own
   walks.
3. One check at each entry: `require_complete` (a tool's `params=` and every composite's
   assignment), `merge_known` (a partial tree at a boundary), and a compiled evaluator's
   check against the pairs of paths its compiled tree holds once (`held_twice`).
4. An assignment writes in place, nested dicts included, every entry read before the
   first write (`detached`): a leaf's (`own_params`, `write_in_place`) and a composite's
   (`assigned_tree`, checked complete first).
5. Every tree minilink hands out is a `ParamTree`: a tool's, a problem's, a diagram's, a
   sum's and a composite value's.
6. A number held at two paths is the plant's when the plant holds it (`path_in`): a law at
   a limit's path is the plant's law at the design point, and the sets the grid planners
   and RRT check read the design point too (`design_params`, the step model's tree).

The invariants are written in `ParamTree`'s docstring and DESIGN §4, rules 2, 3 and 5.

## 4. Rulings

- A planner's tree on a problem with a law on the plant holds the plant at the law's mean
  wherever the plant is held; a role holding the plant is then the planner's copy.
- `solve(params=tree)`: a number the tree changes drops its own law; every other law stays.
- A part given as two dicts is refused, equal values or not.
- An assignment declares numbers, never structure (2026-12-01): given another object's dict,
  it copies the numbers and ties nothing; two objects share a part by being built on it, or
  by an item write (DESIGN §4, rule 3).
- `planner.params` is a copy on every problem (2026-12-01; to build, TODO A6.15): the tree a
  caller edits and passes to `solve(params=)`. `solve()` still reads the live problem, and
  an edit of the problem is written on the problem.
- Every parameter refusal names the whole path (2026-12-01; to build, TODO A6.17): one set of
  path-aware checks for `merge_known` and `require_complete`.
- No export and no reader for a saved tree (2026-12-01): `ParamTree` and `with_leaf` stay
  internal; nothing in the library, the examples or the workbench saves a tree, and `pickle`
  keeps one whole. A reader waits in TODO's later ideas for a first use.

## 5. The three designs

| | Merged (PR #147) | Pruned tree | One dict (kept) |
| --- | --- | --- | --- |
| A tool tree | every copy, the first path wins | each part once, the copies `{}` | each part once, one dict at every path |
| What tools do | build a table, tie at each entry | fill the copies at each call | nothing |
| Lines handling sharing outside `params.py` | 36 | 81 | 36: 24 `ParamTree(...)` wraps, 12 entry checks |
| A missed site | silent (a stale copy) | loud (`KeyError`) | loud (refused at the next entry) |
| Library lines vs 16cce89b, when the three were compared | +481 / −136 | +771 / −268 | +822 / −279 (`params.py` 799 lines) |

## 6. Decisions taken during the hardening run

D1 setters write in place; D2 `planner.params` as ruled (§4); D3 no loader for a saved tree;
D4 no RULES line, the invariants in DESIGN and the docstring; D5 registration at import when
JAX is loaded; D6 no print marking of shared parts; D7 commits on `dev-one-dict` only, never
pushed by the agent.

## 7. Decisions taken during the review run

Five rounds of two independent reviewers (correctness, architecture) after the fourteen rows;
each reproduced finding fixed with a test that fails before it.

- R1 a law's random stream is named by its number's first path, so a law draws the same
  numbers at `plant.k` and at `U.field.k`; a law written at a path that is not its
  number's first draws other numbers than before.
- R2 a planner's tree holds the plant with each law on it at its mean, its seeds its own
  (`planner_view_of`), and is the problem's own when no law is on the plant.
- R3 `None` assigned to an object holding numbers empties them in place; a first
  assignment is stored as given.
- R4 tuning a number a law draws is refused (`require_undrawn`).
- R5 a shared empty dict is never a shared part.
- R6 kept, against a reviewer's proposal: the split check inside `require_complete`'s own
  walk (a second walk would cost every tool call), and RRT's design-point tree read per
  edge (cheap once `nominal_plant_params` returns at once on a problem with no law; the
  alternative threads a tree through RRT* and the extender's public `propose`).
- The four points the run left to the maintainer are ruled (§4).

## 8. Status

Merged into `dev-alex` (d25c7ea7) after its gates passed: the full suite (only the
examples-move failures `dev-alex` had too), the regression gates with the CI flags, the
flagship demos, the workbench supervisor scripts (identical with the Stanley law; the dynamic
MPC's program identical to 1e-15, its unconverged solves path-sensitive), and the rally
loop's timings within noise.

A review of the landed system (2026-11-29, three independent reviewers) left fourteen rows
(A6.1–A6.14: four silent wrong numbers, two regressions, the small JAX call's speed, the
messages, the simplifications) and two asks (A6.15, A6.16). The fourteen, and the six
review rounds after them (§7), are on `dev-alex`, each fix with a test that fails before it,
the seeded baseline byte-identical through the refactors. On the last commit of the run:
the unit suite fails only `dev-alex`'s five examples-move tests, and the regression gates
with the CI flags pass. Pendulum on JAX, warm, the median of nine alternated runs on a
4-core cloud machine, against 16cce89b: `J(q)` 212 µs against 222 µs, `J.merged(q)` 51 µs
against 50 µs, `ev.f` 43 µs against 39 µs (JAX's flatten of a `ParamTree` in Python, 2 µs
of a jitted call). This document is deleted when the work merges into `dev`.

## 9. Restarting the work

From `dev-alex`. What is left, in order:

1. **The checks before `dev`** (TODO §1.1, the shared-number row): `pytest --runslow -m
   slow`; the demo-check bridge with the flagship demos
   (`tests/unittest/test_demo_check_runners.py --runslow`); the notebook sweep
   (`tests/demo_checks/run_notebook_checks.py`); the workbench supervisor scripts on this
   branch's minilink; then the merge (the five tests the examples move had left failing
   pass again).
2. **The two rulings to build** (§4; TODO A6.15 and A6.17), built with the scoring layer
   ([problem-compile-layer.md](problem-compile-layer.md), its step 7).
3. **The random plant's planning tree** (TODO §1.1, KNOWN_ISSUES): a defect older than shared
   parameters, beside them.

How the run checked itself, to repeat after any change here:

- **The tests:** `tests/unittest/test_shared_parameters.py` (the cart, whose power limit and
  cost term hold the plant; the spring two blocks share; the arm whose clearance holds its
  link lengths), and in `tests/unittest/test_contract.py` the case that every composite's
  tree is a `ParamTree`.
- **A seeded baseline** (AGENTS.md, "Behavior-preserving refactor runs"), every number
  written to JSON and compared byte for byte: the cart evaluator on NumPy and JAX (`J`, the
  margin, an edit at `U.field.k`, a law on `plant.k` over four trials, the gradient, a
  program), direct collocation (deterministic and with the law), MPPI with a spring limit,
  the step problem's draws and judge, the RL environment's step, the simulator and the
  compiled diagram of the shared spring on both backends (their trees, `f`, the parameter
  Jacobian), and the native sampled law's run.
- **The timing:** the three calls above, alternated with 16cce89b in its own worktree, nine
  times, the median of each side's medians; a single run on a cloud machine moves 20%.
- **Reviews:** a correctness reviewer reproducing each finding against 16cce89b, and an
  architecture reviewer against CONSTITUTION and RULES, briefed with the code, never the
  agent's conclusions. The last rounds found their bugs where a planner meets a random
  problem (its tree's design point, its seeds): the corner to test first.

The pruned-tree design (§5) is commit 8dae4828: the branch `dev-pruned-tree`, or once that
branch is deleted, the annotated tag `archive/dev-pruned-tree` that keeps it.
