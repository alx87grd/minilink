"""The round-2 amendments the spine carries, each checked on the integrated prototype.

Run from the worktree root, headless:

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD \
        python cleanroom/round3/integrate-spine/test_spine.py

Each check prints its numbers and PASS or FAIL; test_spine.json keeps them.
"""

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "integrated"))

import integrated.activate  # noqa: E402

integrated.activate.install()

import jax  # noqa: E402
import jax.numpy as jnp  # noqa: E402
import numpy as np  # noqa: E402
from integrated.core.compile import compile_system  # noqa: E402
from integrated.core.sampled import discretize, exact_hold  # noqa: E402

from minilink import PID, DiagramSystem, DynamicSystem, Pendulum, System  # noqa: E402

RESULTS = {}


def check(name, passed, **numbers):
    RESULTS[name] = {"pass": bool(passed), **{k: float(v) if np.ndim(v) == 0 else np.asarray(v).tolist()
                                              for k, v in numbers.items()}}
    print(f"{'PASS' if passed else 'FAIL'}  {name}: {numbers}")


class SpringCart(DynamicSystem):
    """``ẍ = u − k x``."""

    def __init__(self, spring):
        super().__init__(2, input_dim=1, output_dim=2)
        self.params = {"spring": spring}
        self.x0 = np.array([1.0, 0.0])

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = jnp if isinstance(x, jax.Array) else np

        k = params["spring"]["k"]

        dx = xp.stack([x[1], u[0] - k * x[0]])

        return dx


class SpringLaw(System):
    """``u = −k y₀``, the law holding the cart's spring."""

    def __init__(self, spring):
        super().__init__()
        self.params = {"spring": spring}
        self.add_input_port("y", dim=2)
        self.add_output_port("u", dim=1, function=self.law, dependencies=("y",))

    def law(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = jnp if isinstance(u, jax.Array) else np

        k = params["spring"]["k"]

        u_cmd = xp.stack([-k * u[0]])

        return u_cmd


def shared_part():
    """Round 2, core 4b: an edit at either path, the total derivative, a family over the part."""
    spring = {"k": 1.0}
    loop = SpringLaw(spring) @ SpringCart(spring)
    ev = compile_system(loop, backend="jax")
    x = jnp.array([1.0, 0.0])
    p = ev.params
    held_once = p["plant"]["spring"] == {} and p["controller"]["spring"] == {"k": 1.0}

    # ẍ = −2 k x at k = 2: −4, the part edited once at its first path
    p["controller"]["spring"]["k"] = 2.0
    xdd = float(ev.f(x, None, 0.0, p)[1])

    # ∂ẍ/∂k = −2 x = −2, the whole derivative at the one path
    g = jax.grad(lambda q: ev.f(x, None, 0.0, q)[1])(ev.params)
    grad = float(g["controller"]["spring"]["k"])

    # A family over k: x(1) = cos(√(2k) t) at t = 1
    def x_end(k):
        q = ev.params
        q["controller"]["spring"]["k"] = k
        return ev.rollout(x, None, n_steps=500, dt=0.002, params=q)[0][-1, 0]

    family = np.asarray(jax.vmap(x_end)(jnp.array([0.5, 2.0])))
    exact = np.cos(np.sqrt(2 * np.array([0.5, 2.0])))

    # A tree that splits the part (an edit at the second path only) is refused
    split = loop.params
    split = {"controller": {"spring": {"k": 1.0}}, "plant": {"spring": {"k": 3.0}}}
    try:
        compile_system(loop).f(np.array([1.0, 0.0]), None, 0.0, split)
        refused = False
    except ValueError:
        refused = True
    check("shared part held once", held_once and xdd == -4.0 and grad == -2.0
          and np.allclose(family, exact, atol=1e-6) and refused,
          xdd=xdd, grad=grad, family=family, exact=exact, split_refused=refused)


def canonical_boundary():
    """Round 2, core 1: a Python 9.0, a np.float64 and an int trace once."""
    traces = []
    plant = Pendulum()
    original = type(plant).f

    def counting_f(self, x, u, t=0.0, params=None):
        traces.append(type(t).__name__)
        return original(self, x, u, t, params)

    type(plant).f = counting_f
    try:
        ev = compile_system(plant, backend="jax")
        before = len(traces)
        for t in (9.0, np.float64(9.0), 9, jnp.float64(9.0)):
            ev.f([0.1, 0.0], [0.0], t)
        for x in ([0.1, 0.0], np.array([0.1, 0.0]), np.array([0.1, 0.0], dtype=np.float32)):
            ev.f(x, np.zeros(1), 0.0)
        n = len(traces) - before
    finally:
        type(plant).f = original
    check("canonical boundary: one trace for seven calls of mixed number types", n == 1, traces=n)


def nested_by_path():
    """Round 2, core 2: a nested diagram is walked by path, its f the hand-written one."""
    plant = Pendulum()
    inner = PID(Kp=5.0, Ki=1.0, Kd=1.0) @ plant
    outer = DiagramSystem()
    outer.add_subsystem(inner, "loop")
    ev = compile_system(outer)
    x = np.linspace(-0.3, 0.4, outer.n)
    flat = compile_system(inner)
    gap = float(np.max(np.abs(ev.f(x) - flat.f(x))))
    names = [leaf.name for leaf in ev.leaves]
    check("nested diagram walked by path", gap == 0.0 and all(n.startswith("loop/") for n in names),
          gap=gap)


def plant_inside_the_tick():
    """Round 2, core 3a: (pid % Δ) @ plant, the plant integrated inside each tick, no wrapper."""
    plant = Pendulum()
    pid = PID(Kp=5.0, Ki=1.0, Kd=1.0)
    loop = (pid % 0.01) @ plant
    ev = compile_system(loop)
    kinds = {leaf.name: (leaf.period, leaf.flows) for leaf in ev.leaves}

    # By hand: u_k = PID(z_k, e_k) held, the plant by 10 RK4 substeps, the law by one Euler step
    x_p, z = np.array(plant.x0, float), np.zeros(pid.n)
    x = ev.x0
    dt = 0.001
    for k in range(50):
        x = np.asarray(ev.step(x, None, k, None, substeps=10))
        t_k = k * 0.01
        u_in = np.asarray(ev.input_of("controller", np.concatenate([z, x_p]), None, t_k))
        u = pid.outputs["u"].compute(z, u_in, t_k, None)
        z = z + 0.01 * pid.f(z, u_in, t_k, None)
        for j in range(10):
            tau = t_k + j * dt
            k1 = plant.f(x_p, u, tau)
            k2 = plant.f(x_p + 0.5 * dt * k1, u, tau + 0.5 * dt)
            k3 = plant.f(x_p + 0.5 * dt * k2, u, tau + 0.5 * dt)
            k4 = plant.f(x_p + dt * k3, u, tau + dt)
            x_p = x_p + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    by_hand = np.concatenate([z, x_p])
    gap = float(np.max(np.abs(x - by_hand)))
    check("plant integrated inside the tick, no wrapper", ev.kind == "sampled" and gap < 1e-12,
          gap=gap, controller_period=kinds["controller"][0] or 0.0)


def static_branch():
    """Round 2, sim 5: a block with no state records every output."""
    block = System()
    block.add_output_port("y", dim=1, function=lambda x, u, t=0, params=None: np.array([np.sin(t)]))
    traj = block.compute_trajectory(1.0, n_samples=11)
    ok = "y" in traj.signals and np.allclose(traj.signals["y"][0], np.sin(traj.t))
    check("no-state branch records its outputs", ok, n=traj.t.size)


def substeps_and_exact_hold():
    """Round 2, core 3d and 3e: discretize(substeps=), and the zero-order hold."""
    A = np.array([[0.0, 1.0], [-2.0, -0.3]])
    B = np.array([[0.0], [1.0]])
    A_d, B_d = exact_hold(A, B, 0.1)

    # x⁺ by the hold against 100 RK4 substeps of the flow under the held u
    from integrated.core.linear import StateSpaceSystem

    model = discretize(StateSpaceSystem(A, B), 0.1, solver="rk4", substeps=100)
    x, u = np.array([1.0, 0.0]), np.array([0.5])
    gap = float(np.max(np.abs(model.step(x, u) - (A_d @ x + B_d @ u))))
    check("discretize(substeps=) against the exact hold", gap < 1e-10, gap=gap)


def multi_rate():
    """Round 2, core 3b (multi-rate): not built in the spine; a loop with two periods is refused."""
    plant = Pendulum()
    loop = (PID(Kp=5.0) % 0.01) @ plant
    loop.add_subsystem(System() % 0.03, "slow")
    try:
        compile_system(loop)
        refused = False
    except NotImplementedError:
        refused = True
    check("multi-rate refused, not built (a gap)", refused)


if __name__ == "__main__":
    for test in (shared_part, canonical_boundary, nested_by_path, plant_inside_the_tick, static_branch,
                 substeps_and_exact_hold, multi_rate):
        try:
            test()
        except Exception as exc:  # noqa: BLE001 - a check that errors is a failed check
            check(test.__name__, False, error=0.0)
            print(f"    {type(exc).__name__}: {exc}")
    (HERE / "test_spine.json").write_text(json.dumps(RESULTS, indent=1))
