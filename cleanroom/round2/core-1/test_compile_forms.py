"""What the evaluator's ``@compiled`` machinery buys, measured on today and on core B's ``jax.jit``.

The compile-once plan (2026-10-28) built ``CompiledMethod``/``CompiledCall`` for two cases it
measured: a retrace (4-5 s on ``pe.evaluate``) each time a parameter leaf or ``t`` arrived as
a Python ``9.0``, a ``np.float64(9.0)`` or an int ``10``; and the per-call cost of moving a
NumPy tree to the device. Here: the number of traces for each kind of argument, on today's
evaluator and on core B's prototype (``jax.jit`` of the compiled ``f``), then on core B's ``f``
behind a ten-line canonicalizing boundary (the simpler shape).

Run headless from the worktree root with ``cleanroom/core-b/prototype`` on the path.
"""

import time

import jax
import jax.numpy as jnp
import minicore as mc
import numpy as np

from minilink import Pendulum

jax.config.update("jax_enable_x64", True)

traces = {"n": 0}


class CountedPendulum(Pendulum):
    """Today's pendulum, counting how many times its ``f`` is traced (a trace calls it with tracers)."""

    def f(self, x, u, t=0.0, params=None):
        if isinstance(x, jax.core.Tracer):
            traces["n"] += 1
        return super().f(x, u, t, params)


def calls(f, params_of):
    """The traces a sequence of calls with the same values, in different Python types, triggers."""
    x, u = np.array([0.5, 0.0]), np.zeros(1)
    rows = []
    for label, p, t in [
        ("params=None, t=0.0", None, 0.0),
        ("params=None, t=np.float64(0.5)", None, np.float64(0.5)),
        ("params=None, t=1 (int)", None, 1),
        ("tree, leaf m = 1.0 (float)", params_of(1.0), 0.0),
        ("tree, leaf m = np.float64(1.0)", params_of(np.float64(1.0)), 0.0),
        ("tree, leaf m = 1 (int)", params_of(1), 0.0),
        ("tree, leaf m = 2.0 (float, new value)", params_of(2.0), 0.0),
    ]:
        before = traces["n"]
        dx = f(x, u, t, p)
        rows.append((label, traces["n"] - before, np.asarray(dx)))
    return rows


def canonical(tree, like):
    """Each leaf in the dtype and shape of the compiled snapshot's leaf: one trace for every value."""
    return jax.tree_util.tree_map(
        lambda value, ref: np.asarray(value, dtype=ref.dtype).reshape(ref.shape),
        tree,
        like,
    )


def canonical_entry(compiled):
    """Core B's jitted ``f`` behind the canonicalizing boundary: the simpler shape of ``CompiledCall``."""
    like = jax.tree_util.tree_map(lambda leaf: np.asarray(leaf, dtype=float), compiled.params)
    snapshot = jax.tree_util.tree_map(jnp.asarray, like)

    def f(x, u, t=0.0, params=None):
        params = snapshot if params is None else canonical(params, like)
        return compiled.f(x, u, np.float64(t), params)

    return f


def main():
    plant = CountedPendulum()

    def params_of(m):
        p = {k: np.array(v, dtype=float) if np.ndim(v) else v for k, v in dict(plant.params).items()}
        p["m"] = m
        return p

    today = plant.compile(backend="jax")
    proto = mc.compile_system(mc.Hosted(plant), backend="jax")
    sides = {
        "today's evaluator (CompiledCall)": today.f,
        "core B prototype (bare jax.jit)": proto.f,
        "core B + canonical boundary": canonical_entry(proto),
    }
    results = {}
    for name, f in sides.items():
        results[name] = calls(f, params_of)
        print(f"\n{name}")
        for label, n, dx in results[name]:
            print(f"  {label:40s} traces {n}   dx = {dx}")

    # The per-call cost from Python, warm, median of 7 x 2 000 calls
    x, u = np.array([0.5, 0.0]), np.zeros(1)
    p_numpy = params_of(1.0)
    p_device = jax.tree_util.tree_map(jnp.asarray, p_numpy)
    print("\nper call from Python, warm, median of 7 x 2 000 calls:")
    for name, f, p in [
        ("today, params=None (frozen form)", today.f, None),
        ("today, a NumPy tree", today.f, p_numpy),
        ("core B + canonical, params=None (snapshot on device)", sides["core B + canonical boundary"], None),
        ("core B + canonical, a NumPy tree", sides["core B + canonical boundary"], p_numpy),
        ("core B bare, a device tree", proto.f, p_device),
    ]:
        f(x, u, 0.0, p).block_until_ready()
        times = []
        for _ in range(7):
            start = time.perf_counter()
            for _ in range(2000):
                out = f(x, u, 0.0, p)
            out.block_until_ready()
            times.append((time.perf_counter() - start) / 2000)
        print(f"  {name:55s} {1e6 * sorted(times)[3]:7.1f} us")


if __name__ == "__main__":
    main()
