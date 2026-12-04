"""Batches against loops, a part shared at two paths, and the retraces a student's number types cost.

Run from the worktree root, headless, once per side:

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD \
        python cleanroom/round3/stress-invariants/test_batches.py [--integrated]

1. ``jax.vmap`` of every plant's compiled ``f`` over 16 states against a loop; ``vmap`` of a
   closed loop's rollout over 8 starts and over 8 gains against a loop.
2. The shared part (the cases of the 2026-11-29 shared-parameters series): a spring dict two
   blocks hold. An edit at one path, ``jax.grad`` of the shared number, a family over it, a
   tree that splits it.
3. Retraces: how many times the compiled ``f`` and ``rollout`` trace for the number types a
   student passes (a list, a float32 array, an int, a Python float, ``np.float64``, an edit of
   one leaf of the tree as a Python float, an int, a ``np.float64``).
"""

import sys
import warnings
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lib  # noqa: E402

SIDE = lib.setup()
warnings.filterwarnings("ignore")

import jax  # noqa: E402
import jax.numpy as jnp  # noqa: E402
import numpy as np  # noqa: E402
from test_invariants import SpringCart, SpringLaw  # noqa: E402

from minilink import PID, Pendulum  # noqa: E402

RNG = np.random.default_rng(20261205)


def rollout(ev, x0, n, dt, P, u=None):
    """The states ``(N + 1, n)`` of a run held at ``u`` (nominal when ``None``), either side's signature."""
    if SIDE == "integrated":
        return ev.rollout(x0, u, n_steps=n, dt=dt, params=P)[0]
    return ev.rollout(x0, u, 0.0, dt, P, n_steps=n)


def paths_of(tree, key, prefix=()):
    """Every path in ``tree`` that ends at ``key``."""
    found = []
    if isinstance(tree, dict):
        for k, v in tree.items():
            if k == key:
                found.append(prefix + (k,))
            found += paths_of(v, key, prefix + (k,))
    return found


def at(tree, path):
    for key in path:
        tree = tree[key]
    return tree


def put(tree, path, value):
    for key in path[:-1]:
        tree = tree[key]
    tree[path[-1]] = value


###############################################################################
# 1. Batches against loops
###############################################################################


def vmap_of_every_plant():
    worst, at_plant, errors = 0.0, "", {}
    for name, plant in lib.catalog_plants():
        if isinstance(plant, str) or plant.n > 100:
            continue
        try:
            ev_j, ev_n = plant.compile(backend="jax"), plant.compile(backend="numpy")
            X = np.stack([lib.sample_point(plant, RNG)[0] for _ in range(16)])
            u = lib.sample_point(plant, RNG)[1]
            batched = np.asarray(jax.vmap(lambda x: ev_j.f(x, u, 0.2, None))(jnp.asarray(X)))
            looped = np.stack([np.asarray(ev_n.f(x, u, 0.2, None)) for x in X])
            gap = float(np.max(np.abs(batched - looped) / (1.0 + np.abs(looped))))
            if gap > worst:
                worst, at_plant = gap, name
        except Exception as exc:  # noqa: BLE001
            errors[name] = f"{type(exc).__name__}: {exc}"[:150]
    lib.record("1a vmap of every plant's f over 16 states against a NumPy loop (relative)",
               worst < 1e-12 and not errors, worst=worst, at=at_plant, errors=errors)


def vmap_of_a_rollout():
    loop = PID(Kp=5.0, Ki=1.0, Kd=1.2) @ Pendulum()
    ev = loop.compile(backend="jax")
    base = np.concatenate([np.zeros(loop.n - 2), [1.0, 0.0]])
    X0 = np.stack([base + 0.1 * RNG.standard_normal(loop.n) for _ in range(8)])
    P = ev.params
    batched = np.asarray(jax.vmap(lambda x0: rollout(ev, x0, 100, 0.01, P))(jnp.asarray(X0)))
    looped = np.stack([np.asarray(rollout(ev, x0, 100, 0.01, P)) for x0 in X0])
    gap_x0 = float(np.max(np.abs(batched - looped)))

    path = paths_of(P, "Kp")[0]
    gains = jnp.linspace(2.0, 9.0, 8)

    def run_at(kp):
        q = jax.tree_util.tree_map(lambda v: v, P)
        put(q, path, jnp.reshape(kp, np.shape(at(P, path))))
        return rollout(ev, base, 100, 0.01, q)

    batched_p = np.asarray(jax.vmap(run_at)(gains))
    looped_p = np.stack([np.asarray(run_at(k)) for k in gains])
    gap_p = float(np.max(np.abs(batched_p - looped_p)))
    lib.record("1b vmap of PID @ Pendulum's rollout (100 RK4 steps) over 8 starts and over 8 gains, against a loop",
               gap_x0 < 1e-12 and gap_p < 1e-12, over_starts=gap_x0, over_gains=gap_p)


###############################################################################
# 2. A part shared at two paths
###############################################################################


def shared_part():
    spring = {"k": 1.0}
    loop = SpringLaw(spring) @ SpringCart(spring)
    ev = loop.compile(backend="jax")
    x = jnp.array([1.0, 0.0])
    P = ev.params
    k_paths = paths_of(P, "k")
    first = k_paths[0]
    results = {"k paths in the compiled tree": ["/".join(p) for p in k_paths]}

    # An edit at the first path reaches both readers: ẍ = −k x − k x = −4 at k = 2
    q = jax.tree_util.tree_map(lambda v: v, P)
    put(q, first, 2.0)
    results["edit at one path: x_ddot (due -4)"] = float(ev.f(x, None, 0.0, q)[1])

    # An edit at every path where the tree names it (the student who edits both): also −4
    q = jax.tree_util.tree_map(lambda v: v, P)
    for path in k_paths:
        put(q, path, 2.0)
    results["edit at every path: x_ddot (due -4)"] = float(ev.f(x, None, 0.0, q)[1])

    # ∂ẍ/∂k = −2x = −2: the whole derivative at one number
    g = jax.grad(lambda q: ev.f(x, None, 0.0, q)[1])(P)
    grads = [float(at(g, p)) for p in k_paths]
    results["grad at each path the tree names (each due -2)"] = grads

    # A family over k moves both blocks: x(1) = cos(√(2k)), RK4 at 2 ms
    def x_end(k):
        q = jax.tree_util.tree_map(lambda v: v, P)
        put(q, first, k)
        return rollout(ev, x, 500, 0.002, q)[-1, 0]

    family = np.asarray(jax.vmap(x_end)(jnp.array([0.5, 2.0])))
    exact = np.cos(np.sqrt(2 * np.array([0.5, 2.0])))
    results["family x(1) gap to cos(sqrt(2k))"] = float(np.max(np.abs(family - exact)))

    # A tree of plain dicts that gives the part two different values is refused
    split = {"controller": {"spring": {"k": 1.0}}, "plant": {"spring": {"k": 3.0}}}
    try:
        loop.compile(backend="numpy").f(np.array([1.0, 0.0]), None, 0.0, split)
        results["split tree refused"] = False
    except (ValueError, KeyError) as exc:
        results["split tree refused"] = type(exc).__name__

    ok = (results["edit at one path: x_ddot (due -4)"] == -4.0
          and results["edit at every path: x_ddot (due -4)"] == -4.0
          and all(abs(g + 2.0) < 1e-12 for g in grads) and results["family x(1) gap to cos(sqrt(2k))"] < 1e-6
          and results["split tree refused"] is not False)
    lib.record("2 a spring held by the law and the cart: edit, gradient, family, split", ok, **results)


def shared_part_split_under_a_transform():
    """The part given as two plain dicts inside ``vmap`` and ``grad``: refused, or else read at both paths.

    A family over the cart's spring given at its own path (the second holder) must move the run,
    or be refused; ``jax.grad`` of a plain two-dict tree must not drop the second path silently.
    """
    spring = {"k": 1.0}
    loop = SpringLaw(spring) @ SpringCart(spring)
    ev = loop.compile(backend="jax")
    x = jnp.array([1.0, 0.0])

    def plain(k_law, k_cart):
        return {"controller": {"spring": {"k": k_law}}, "plant": {"spring": {"k": k_cart}}}

    results = {}
    try:
        family = np.asarray(jax.vmap(lambda k: ev.f(x, None, 0.0, plain(1.0, k))[1])(jnp.array([1.0, 3.0, 5.0])))
        results["vmap over the cart's path only: x_ddot"] = family.tolist()
        family_ok = bool(np.ptp(family) > 0.0)
    except ValueError as exc:
        results["vmap over the cart's path only: x_ddot"] = f"refused: {exc}"[:90]
        family_ok = True
    try:
        g = jax.grad(lambda q: ev.f(x, None, 0.0, q)[1])(plain(1.0, 1.0))
        pair = [float(g["controller"]["spring"]["k"]), float(g["plant"]["spring"]["k"])]
        results["grad of a plain two-dict tree (law, cart)"] = pair
        grad_ok = pair[1] != 0.0
    except ValueError as exc:
        results["grad of a plain two-dict tree (law, cart)"] = f"refused: {exc}"[:90]
        grad_ok = True
    lib.record("2b the part split by a JAX transform: refused, never read at one path silently",
               family_ok and grad_ok, **results)


###############################################################################
# 3. Retraces for a student's number types
###############################################################################


def counting(plant_class):
    traces = []
    original = plant_class.f

    def f(self, x, u, t=0.0, params=None):
        traces.append(1)
        return original(self, x, u, t, params)

    plant_class.f = f
    return traces, lambda: setattr(plant_class, "f", original)


def retraces_of_f():
    traces, restore = counting(Pendulum)
    try:
        plant = Pendulum()
        ev = plant.compile(backend="jax")
        P = ev.params
        calls = {
            "x list, u list, t 0.0": ([0.1, 0.0], [0.0], 0.0, None),
            "x float64 array, t int 0": (np.array([0.1, 0.0]), np.zeros(1), 0, None),
            "x float32 array, t np.float64": (np.array([0.1, 0.0], np.float32), np.zeros(1), np.float64(0.3), None),
            "x int list [1, 0]": ([1, 0], [0], 0.0, None),
            "t jnp.float64": (np.array([0.1, 0.0]), np.zeros(1), jnp.float64(0.5), None),
        }
        edits = {"leaf edit Python float": 2.0, "leaf edit int": 2, "leaf edit np.float64": np.float64(2.0),
                 "leaf edit np.float32": np.float32(2.0), "leaf edit jnp.float64": jnp.float64(2.0)}
        m_path = paths_of(P, "m")[0]
        counts = {}
        for name, args in calls.items():
            before = len(traces)
            try:
                ev.f(*args)
                counts[name] = len(traces) - before
            except Exception as exc:  # noqa: BLE001 - a call refused is a result
                counts[name] = f"{type(exc).__name__}"
        for name, value in edits.items():
            q = jax.tree_util.tree_map(lambda v: v, P)
            put(q, m_path, value)
            before = len(traces)
            try:
                ev.f(np.array([0.1, 0.0]), np.zeros(1), 0.0, q)
                counts[name] = len(traces) - before
            except Exception as exc:  # noqa: BLE001
                counts[name] = f"{type(exc).__name__}"
        # The snapshot again, after every edit
        before = len(traces)
        ev.f(np.array([0.1, 0.0]), np.zeros(1), 0.0, None)
        counts["snapshot again"] = len(traces) - before
    finally:
        restore()
    total = sum(v for v in counts.values() if isinstance(v, int))
    refused = [k for k, v in counts.items() if not isinstance(v, int)]
    lib.record("3a compiled f: traces for 11 calls of mixed number types (1 is the floor)",
               total <= 2 and not refused, total=total, refused=refused, per_call=counts)


def retraces_of_rollout():
    traces, restore = counting(Pendulum)
    try:
        loop = PID(Kp=5.0) @ Pendulum()
        ev = loop.compile(backend="jax")
        P = ev.params
        x0 = np.concatenate([np.zeros(loop.n - 2), [1.0, 0.0]])
        kp = paths_of(P, "Kp")[0]
        counts = {}

        def run(name, x0_, dt, q):
            before = len(traces)
            rollout(ev, x0_, 50, dt, q)
            counts[name] = len(traces) - before

        run("first run", x0, 0.01, None)
        run("dt np.float64", x0, np.float64(0.01), None)
        run("dt 0.02", x0, 0.02, None)
        run("x0 list", list(x0), 0.01, None)
        run("x0 float32", x0.astype(np.float32), 0.01, None)
        run("tree as given", x0, 0.01, P)
        for name, value in {"Kp Python float": 7.0, "Kp int": 7, "Kp np.float64": np.float64(7.0)}.items():
            q = jax.tree_util.tree_map(lambda v: v, P)
            put(q, kp, value)
            run(name, x0, 0.01, q)
    finally:
        restore()
    total = sum(counts.values())
    lib.record("3b compiled rollout: Pendulum.f traces over 9 runs of mixed number types (RK4: 4 traces a "
               "compile is the floor)", None, total=total, per_run=counts)


if __name__ == "__main__":
    for test in (vmap_of_every_plant, vmap_of_a_rollout, shared_part, shared_part_split_under_a_transform,
                 retraces_of_f, retraces_of_rollout):
        try:
            test()
        except Exception as exc:  # noqa: BLE001 - a check that errors is a failed check
            import traceback

            traceback.print_exc()
            lib.record(test.__name__, False, error=f"{type(exc).__name__}: {exc}"[:300])
    lib.save(__file__)
