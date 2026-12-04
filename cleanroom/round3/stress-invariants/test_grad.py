"""Every float parameter leaf's ``jax.grad`` against a central difference, catalog-wide, on either side.

Run from the worktree root, headless:

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD \
        python cleanroom/round3/stress-invariants/test_grad.py [--integrated]

For each system (every catalog plant, the standard blocks, the laws, the loops the requirements
build), at a seeded point ``(x, u, t)``, the scalar

    L(p) = wᵀ f(x, u, t; p) + Σ_ports vᵀ y(x, u, t; p)

is differentiated three ways for every finite float leaf of ``p`` (each element, at most
``MAX_ELEMENTS`` per leaf):

- ``ad``: ``jax.grad`` of ``L`` through the compile (``sys.compile(backend="jax")``), at the
  compile's own tree (each shared part once on the prototype);
- ``fd``: the central difference of ``L`` with the tree passed as ``params`` (NumPy compile);
- ``live``: the central difference of ``L`` with ``params=None`` after editing the system's own
  ``params`` in place: a leaf that moves ``live`` but not ``fd`` is a number the equations read
  from ``self``, not from their ``params`` argument (CONSTITUTION §2, "traces in every argument").

A rollout check differentiates ``x(T)`` of a closed loop through 200 RK4 steps the same way.
"""

import sys
import warnings
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lib  # noqa: E402

SIDE = lib.setup()
warnings.filterwarnings("ignore")

import jax  # noqa: E402
import numpy as np  # noqa: E402

from minilink import PID, Gain, LTISystem, Pendulum, Saturation, Sine  # noqa: E402

RNG = np.random.default_rng(20261204)
MAX_ELEMENTS = 12
EPS = 1e-6
REL = 1e-5
ABS = 1e-7


###############################################################################
# The tree's float leaves
###############################################################################


def float_paths(tree, prefix=()):
    """``[(path, index)]``: every element of every finite float leaf (at most ``MAX_ELEMENTS`` a leaf)."""
    out = []
    if isinstance(tree, dict):
        for key, value in tree.items():
            out += float_paths(value, prefix + (key,))
        return out
    if isinstance(tree, (bool, np.bool_, str)) or tree is None:
        return out
    try:
        array = np.asarray(tree)
    except Exception:  # noqa: BLE001
        return out
    if array.dtype.kind != "f":
        return out
    flat = array.reshape(-1)
    picks = [i for i in range(flat.size) if np.isfinite(flat[i])]
    if len(picks) > MAX_ELEMENTS:
        picks = sorted(RNG.choice(picks, MAX_ELEMENTS, replace=False).tolist())
    return out + [(prefix, i) for i in picks]


def get(tree, path):
    for key in path:
        tree = tree[key]
    return tree


def copied(tree):
    if isinstance(tree, dict):
        return {k: copied(v) for k, v in tree.items()}
    try:
        array = np.asarray(tree)
        return array.copy() if array.dtype.kind in "fiu" else tree
    except Exception:  # noqa: BLE001
        return tree


def nudged(tree, path, index, delta):
    """A copy of ``tree`` with one element moved by ``delta`` (scalars stay scalars)."""
    tree = copied(tree)
    holder = get(tree, path[:-1]) if len(path) > 1 else tree
    value = np.array(holder[path[-1]], dtype=float)
    shape = value.shape
    flat = value.reshape(-1)
    flat[index] += delta
    holder[path[-1]] = flat.reshape(shape) if shape else float(flat[0])
    return tree


def nudge_in_place(params, path, index, delta):
    """Move one element of a system's own params in place (an array element, or the dict's scalar)."""
    holder = get(params, path[:-1]) if len(path) > 1 else params
    value = holder[path[-1]]
    if isinstance(value, np.ndarray):
        value.reshape(-1)[index] += delta
    else:
        holder[path[-1]] = float(value) + delta


###############################################################################
# One system
###############################################################################


def outputs_of(ev, sys, x, u, t, P, v):
    """Today's compile reads ports through ``outputs``; the prototype's through ``output``."""
    total = 0.0
    values = ev.outputs(x, u, t, P)
    for port_id, weights in v.items():
        total = total + weights @ values[port_id]
    return total


def check_system(name, sys):
    x, u = lib.sample_point(sys, RNG)
    t = float(RNG.random())
    w = RNG.standard_normal(sys.n)
    v = {port_id: RNG.standard_normal(port.dim) for port_id, port in sys.outputs.items() if port.dim}
    ev_j = sys.compile(backend="jax")
    ev_n = sys.compile(backend="numpy")
    P = ev_n.params

    def L_on(ev, P_):
        total = w @ ev.f(x, u, t, P_) if sys.n else 0.0
        return total + outputs_of(ev, sys, x, u, t, P_, v) if v else total

    grad = jax.grad(lambda q: L_on(ev_j, q))(ev_j.params)
    paths = float_paths(P)
    worst, failures, read_from_self = 0.0, [], []
    for path, index in paths:
        value = float(np.asarray(get(P, path), dtype=float).reshape(-1)[index])
        h = EPS * max(1.0, abs(value))
        fd = (float(L_on(ev_n, nudged(P, path, index, h))) - float(L_on(ev_n, nudged(P, path, index, -h)))) / (2 * h)
        try:
            ad = float(np.asarray(get(grad, path), dtype=float).reshape(-1)[index])
        except (KeyError, TypeError):
            ad = float("nan")
        err = abs(ad - fd) / (ABS + REL * max(1.0, abs(fd)))
        worst = max(worst, err if np.isfinite(err) else np.inf)
        if not err <= 1.0:
            failures.append(("/".join(map(str, path)), index, ad, fd))
        if fd == 0.0:
            live = live_difference(sys, path, index, h, x, u, t, w, v)
            if live != 0.0:
                read_from_self.append(("/".join(map(str, path)), index, live))
    return {"leaves": len(paths), "worst_error_over_tolerance": worst, "failures": failures[:6],
            "n_failures": len(failures), "read_from_self": read_from_self[:6], "n_read_from_self": len(read_from_self)}


def live_difference(sys, path, index, h, x, u, t, w, v):
    """``∂L/∂p`` by editing the system's own params in place and calling the leaf with ``params=None``."""
    def L_live():
        total = w @ np.asarray(sys.f(x, u, t), dtype=float) if sys.n else 0.0
        for port_id, weights in v.items():
            total = total + weights @ np.asarray(sys.outputs[port_id].compute(x, u, t, None), dtype=float)
        return float(total)

    try:
        nudge_in_place(sys.params, path, index, h)
        up = L_live()
        nudge_in_place(sys.params, path, index, -2 * h)
        down = L_live()
        nudge_in_place(sys.params, path, index, h)
    except Exception:  # noqa: BLE001 - a diagram's tree is not edited this way
        return 0.0
    return (up - down) / (2 * h)


###############################################################################
# The systems
###############################################################################


def systems():
    out = [(f"plant {name}", plant) for name, plant in lib.catalog_plants() if not isinstance(plant, str)]
    from minilink import StateFeedback, TransferFunction, lqg, lqr
    from minilink.blocks.neural import MLP
    from minilink.catalog import CartPole

    cart = CartPole()
    out += [
        ("block Saturation", Saturation(-0.5, 0.5)),
        ("block Gain", Gain(np.array([[1.5, -0.3]]), dim=2)),
        ("block Sine", Sine(amplitude=0.4, omega=2.0, phase=0.1)),
        ("block TransferFunction", TransferFunction([2.0, 1.0], [1.0, 3.0, 2.0])),
        ("block MLP", MLP(2, 1)),
        ("law PID", PID(Kp=5.0, Ki=1.0, Kd=1.2)),
        ("law StateFeedback", StateFeedback(np.array([[1.0, 2.0]]))),
        ("loop PID @ Pendulum", PID(Kp=5.0, Ki=1.0, Kd=1.2) @ Pendulum()),
        ("loop lqr @ CartPole", lqr(cart, np.eye(4), np.eye(1)) @ cart),
        ("loop lqg @ CartPole", lqg(cart, np.eye(4), np.eye(1), np.eye(4), np.eye(4)) @ CartPole()),
        ("loop TF feedback", __import__("minilink").feedback(TransferFunction([1.0], [1.0, 1.0, 1.0]))),
        ("series LTI >> LTI", LTISystem(-np.eye(2), np.ones((2, 1)), np.ones((1, 2)), np.zeros((1, 1)))
         >> LTISystem(-2 * np.eye(2), np.ones((2, 1)), np.ones((1, 2)), np.zeros((1, 1)))),
    ]
    return out


def rollout_final(ev, x0, n, dt, P):
    if SIDE == "integrated":
        return ev.rollout(x0, None, n_steps=n, dt=dt, params=P)[0][-1]
    return ev.rollout(x0, None, 0.0, dt, P, n_steps=n)[-1]


def rollout_gradient():
    """``∂(wᵀ x(T))/∂p`` of PID @ Pendulum over 200 RK4 steps of 10 ms: jax.grad against central differences."""
    loop = PID(Kp=5.0, Ki=1.0, Kd=1.2) @ Pendulum()
    loop.x0 = np.concatenate([np.zeros(loop.n - 2), [1.0, 0.0]])
    ev_j, ev_n = loop.compile(backend="jax"), loop.compile(backend="numpy")
    w = RNG.standard_normal(loop.n)
    x0 = np.asarray(loop.x0, float)
    grad = jax.grad(lambda q: w @ rollout_final(ev_j, x0, 200, 0.01, q))(ev_j.params)
    P = ev_n.params
    worst, rows = 0.0, []
    for path, index in float_paths(P):
        value = float(np.asarray(get(P, path), dtype=float).reshape(-1)[index])
        h = 1e-5 * max(1.0, abs(value))
        fd = (w @ rollout_final(ev_n, x0, 200, 0.01, nudged(P, path, index, h))
              - w @ rollout_final(ev_n, x0, 200, 0.01, nudged(P, path, index, -h))) / (2 * h)
        ad = float(np.asarray(get(grad, path), dtype=float).reshape(-1)[index])
        err = abs(ad - fd) / (1e-6 + 1e-5 * max(1.0, abs(fd)))
        worst = max(worst, err)
        rows.append(("/".join(map(str, path)), index, ad, float(fd)))
    lib.record("rollout: jax.grad of w·x(2 s) for PID @ Pendulum against central differences", worst <= 1.0,
               worst_error_over_tolerance=worst, leaves=rows)


if __name__ == "__main__":
    totals = {"systems": 0, "leaves": 0, "failed_leaves": 0, "read_from_self": 0}
    for name, sys_ in systems():
        try:
            result = check_system(name, sys_)
        except Exception as exc:  # noqa: BLE001 - a system that does not differentiate is a result
            lib.record(f"grad {name}", False, error=f"{type(exc).__name__}: {exc}"[:240])
            continue
        totals["systems"] += 1
        totals["leaves"] += result["leaves"]
        totals["failed_leaves"] += result["n_failures"]
        totals["read_from_self"] += result["n_read_from_self"]
        lib.record(f"grad {name}", result["n_failures"] == 0 and result["n_read_from_self"] == 0, **result)
    try:
        rollout_gradient()
    except Exception as exc:  # noqa: BLE001
        lib.record("rollout: jax.grad of w·x(2 s) for PID @ Pendulum against central differences", False,
                   error=f"{type(exc).__name__}: {exc}"[:240])
    lib.record("totals", None, **totals)
    lib.save(__file__)
