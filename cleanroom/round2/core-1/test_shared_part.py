"""A part two blocks hold, on core A's prototype (parameters as plain dicts).

The shared-parameters work (ruled 2026-11-29) was built for one defect: a number held by two
objects (a law and a plant on one spring; a plant and the field of a limit; a track read by a
law, a cost and a set) split into two leaves in a tool's tree, so that ``jax.grad`` gave the
partial at one path (0 at the plant for a true 4.5), an edit at one path left the other at
the old value, and a family over the number moved one block only. Its test case:
``SpringLaw(spring) @ SpringCart(spring)``, ``ẍ = u − k x`` with ``u = −k x``.

Here the same loop in core A's prototype (``loop.params`` a dict of the blocks' own dicts):
the four checks of ``tests/unittest/test_shared_parameters.py`` (an edit at either path, the
total derivative ``∂ẍ/∂k = −2 x``, a family over ``k``), on the plain-dict tree, then with a
thirty-line helper that holds each part once (``once``/``spread``) as the simpler shape.

Run from the worktree root with ``cleanroom/core-a`` on the path.
"""

import copy

import jax
import jax.numpy as jnp
import numpy as np
from prototype.compile import compile_system
from prototype.system import DynamicSystem, System

jax.config.update("jax_enable_x64", True)


class SpringCart(DynamicSystem):
    """``ẍ = u − k x``."""

    def __init__(self, spring):
        super().__init__(2, 1, 2)
        self.params = {"spring": spring}
        self.x0 = np.array([1.0, 0.0])

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        return jnp.stack([x[1], u[0] - params["spring"]["k"] * x[0]]) if isinstance(
            x, jax.Array
        ) else np.stack([x[1], u[0] - params["spring"]["k"] * x[0]])

    def h(self, x, u, t=0.0, params=None):
        return x


class SpringLaw(System):
    """``u = −k y₀``, the law holding the cart's spring."""

    def __init__(self, spring):
        super().__init__()
        self.params = {"spring": spring}
        self.add_input_port("y", 2, np.zeros(2))
        self.add_output_port("u", 1, function=self.ctl, dependencies=("y",))

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = jnp if isinstance(u, jax.Array) else np
        return xp.stack([-params["spring"]["k"] * u[0]])


def once(tree):
    """The tree with each dict held twice kept at its first path only: ``(pruned, aliases)``."""
    seen, aliases = {}, {}

    def walk(node, path):
        if not isinstance(node, dict):
            return node
        if id(node) in seen:
            aliases[path] = seen[id(node)]
            return {}
        seen[id(node)] = path
        return {key: walk(value, path + (key,)) for key, value in node.items()}

    return walk(tree, ()), aliases


def spread(pruned, aliases):
    """The full tree read by the blocks: each alias path the same dict as its first path."""
    tree = copy.copy(pruned)

    def at(node, path):
        for key in path:
            node = node[key]
        return node

    def put(node, path, value):
        for key in path[:-1]:
            node[key] = dict(node[key])
            node = node[key]
        node[path[-1]] = value

    tree = jax.tree_util.tree_map(lambda leaf: leaf, pruned)  # fresh dicts
    for alias, first in aliases.items():
        put(tree, alias, at(tree, first))
    return tree


def main():
    spring = {"k": 1.0}
    loop = SpringLaw(spring) @ SpringCart(spring)
    compiled = compile_system(loop, backend="jax")
    x = jnp.array([1.0, 0.0])
    u = jnp.zeros(0)
    live = loop.params
    print(f"live tree: one dict at both paths: {live['controller']['spring'] is live['plant']['spring']}")
    snapshot = compiled.params
    print(f"compiled tree (deep copy): one dict at both paths: "
          f"{snapshot['controller']['spring'] is snapshot['plant']['spring']}")

    # 1. An edit at the plant's path, on a deep copy of the tool's tree
    p = copy.deepcopy(compiled.params)
    p["plant"]["spring"]["k"] = 2.0
    print(f"edit at plant.spring.k = 2 on a deep copy: ẍ = {float(compiled.f(x, u, 0.0, p)[1]):+.3f} "
          "(both blocks at k = 2: −4)")

    # 1b. The same edit on a tree rebuilt by a tree function (jax.tree_util.tree_map)
    p = jax.tree_util.tree_map(jnp.asarray, compiled.params)
    p["plant"]["spring"]["k"] = jnp.asarray(2.0)
    print(f"edit after a tree_map copy:             ẍ = {float(compiled.f(x, u, 0.0, p)[1]):+.3f} "
          "(the law kept k = 1: −3)")

    # 2. The total derivative ∂ẍ/∂k = −2 x₀ = −2
    g = jax.grad(lambda q: compiled.f(x, u, 0.0, q)[1])(compiled.params)
    print(f"jax.grad on the plain tree: at plant {float(g['plant']['spring']['k']):+.3f}, "
          f"at controller {float(g['controller']['spring']['k']):+.3f} (the total is −2)")

    # 3. A family over k: x(1) = cos(√(2k)) for k = 0.5 and 2
    def x_end(k):
        q = copy.deepcopy(compiled.params)
        q["plant"]["spring"]["k"] = k
        return compiled.rollout(x, 500, dt=0.002, params=q)[-1, 0]

    family = jax.vmap(x_end)(jnp.array([0.5, 2.0]))
    print(f"family over k by vmap of an edit at the plant: x(1) = {np.asarray(family)}, "
          f"exact {[np.cos(1.0), np.cos(2.0)]}")

    # The simpler shape: the compile keeps the live tree's sharing (a deep copy does), and the
    # transform's boundary holds each part once
    pruned, aliases = once(copy.deepcopy(loop.params))
    J = lambda q: compiled.f(x, u, 0.0, spread(q, aliases))[1]  # noqa: E731
    g = spread(jax.grad(J)(pruned), aliases)
    print(f"once/spread: jax.grad at plant {float(g['plant']['spring']['k']):+.3f}, "
          f"at controller {float(g['controller']['spring']['k']):+.3f} (aliases {aliases})")
    q = spread(copy.deepcopy(pruned), aliases)  # the tree a user edits: one dict at both paths
    q["plant"]["spring"]["k"] = 2.0
    q, _ = once(jax.tree_util.tree_map(jnp.asarray, q))  # the copy keeps the sharing; held once again
    print(f"once/spread: edit at the plant: ẍ = {float(J(q)):+.3f} (−4)")


if __name__ == "__main__":
    main()
