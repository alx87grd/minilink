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

1. `ParamTree`: a `dict` registered with JAX, each distinct number one leaf, a shared dict
   rebuilt as one dict; registered when minilink loads JAX, or at import when JAX came first.
2. One rebuild that keeps the sharing (`rebuilt`), under `with_leaf`, `merge_tree`,
   `merge_known` and `map_leaves`.
3. One check at each entry: `checked` (tools), `merge_known` (setters), and a compiled
   evaluator's check against the pairs of paths its compiled tree holds once (`held_twice`).
4. `own_params` writes an assigned tree in place, nested dicts included.
5. Every tree minilink hands out is a `ParamTree`.

The invariants are written in `ParamTree`'s docstring and DESIGN §4, rules 2, 3 and 5.

## 4. Rulings

- A planner's tree on a problem with a law on the plant holds the plant at the law's mean
  wherever the plant is held; a role holding the plant is then the planner's copy.
- `solve(params=tree)`: a number the tree changes drops its own law; every other law stays.
- A part given as two dicts is refused, equal values or not.

## 5. The three designs

| | Merged (PR #147) | Pruned tree | One dict (kept) |
| --- | --- | --- | --- |
| A tool tree | every copy, the first path wins | each part once, the copies `{}` | each part once, one dict at every path |
| What tools do | build a table, tie at each entry | fill the copies at each call | nothing |
| Lines handling sharing outside `params.py` | 36 | 81 | 36: 24 `ParamTree(...)` wraps, 12 entry checks |
| A missed site | silent (a stale copy) | loud (`KeyError`) | loud (refused at the next entry) |
| Library lines vs 16cce89b | +481 / −136 | +771 / −268 | +822 / −279 after hardening (`params.py` 799 lines) |

## 6. Decisions taken during the hardening run

D1 setters write in place; D2 `planner.params` as ruled (§4); D3 no loader for a saved tree;
D4 no RULES line, the invariants in DESIGN and the docstring; D5 registration at import when
JAX is loaded; D6 no print marking of shared parts; D7 commits on `dev-one-dict` only, never
pushed by the agent.

## 7. Status

The gates passed on the finished branch: the full suite (only the examples-move failures
`dev-alex` has too), the regression gates with the CI flags, the flagship demos, the
workbench supervisor scripts (identical to `dev-alex` with the Stanley law; the dynamic
MPC's program identical to 1e-15, its unconverged solves path-sensitive), and speed within
noise of `dev-alex`. Open: the maintainer's review and merge. This document is deleted when
the work merges into `dev`.
