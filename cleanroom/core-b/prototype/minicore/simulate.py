"""A stand-in for the simulation area: integrate a compiled system on a time grid, record its signals."""

import numpy as np
from scipy.integrate import solve_ivp

from .compile import compile_system
from .step import sampled_rollout, step_map, substeps_of
from .trajectory import Trajectory


def simulate(sys, tf=10.0, t=None, solver="scipy", x0=None, record=True):
    """The run of ``sys`` from ``x0`` on the grid ``t`` (the nominal input held): ``"scipy"`` RK45, ``"rk4"`` or ``"euler"``."""
    compiled = compile_system(sys)
    t = np.linspace(0.0, tf, 10001) if t is None else np.asarray(t, dtype=float)
    x0 = np.array(sys.x0 if x0 is None else x0, dtype=float)
    u = compiled.u_nominal
    params = compiled.params

    if solver == "scipy":
        sol = solve_ivp(
            lambda s, x: np.asarray(compiled.f(x, u, s, params)),
            [t[0], t[-1]],
            x0,
            t_eval=t,
            method="RK45",
            rtol=1e-4,
            atol=1e-7,
        )
        xs = sol.y
    else:
        xs = [x0]
        for k in range(len(t) - 1):
            xs.append(step_map(compiled.f, xs[-1], u, t[k], t[k + 1] - t[k], params, solver))
        xs = np.stack(xs, axis=1)

    signals = {}
    if record:
        samples = [compiled.signals(xs[:, k], u, t[k], params) for k in range(len(t))]
        signals = {name: np.stack([s[name] for s in samples], axis=1) for name in samples[0]}

    return Trajectory(t, xs, np.repeat(u[:, None], len(t), axis=1), signals, compiled.index())


def simulate_sampled(loop, tf, dt=None, backend="numpy", solver="rk4"):
    """The sampled loop's dense run: the plant at its substeps, the controller and the held input per period."""
    T = loop.sample_period
    n_ticks = int(round(tf / T))
    N = 1 if dt is None else substeps_of(T, dt)
    params = {"controller": loop.controller.params, "plant": loop.plant.params}
    x_c = np.array(loop.controller.x0, dtype=float)
    x_p = np.array(loop.plant.x0, dtype=float)

    dense, held, _ = sampled_rollout(loop, x_c, x_p, n_ticks, N, params, solver=solver)

    t = T * np.arange(n_ticks * N + 1) / N
    x_plant = np.concatenate([x_p[:, None], dense.T], axis=1)
    u_held = np.repeat(held.T, N, axis=1)
    u_held = np.concatenate([u_held, u_held[:, -1:]], axis=1)

    # The plant's own signals at every dense sample, its input the held command
    plant = compile_system(loop.plant)
    u_index = slice(0, held.shape[1])
    signals = {"plant:u": u_held}
    for k in range(len(t)):
        u_k = plant.u_nominal.copy()
        u_k[u_index] = u_held[:, k]
        for name, value in plant.signals(x_plant[:, k], u_k, t[k]).items():
            signals.setdefault(f"plant/{name}", []).append(value)
    signals.update({name: np.stack(v, axis=1) for name, v in signals.items() if isinstance(v, list)})

    index = {"plant": slice(0, loop.plant.n)}
    index.update({f"plant/{key}": s for key, s in plant.index().items()})
    return Trajectory(t, x_plant, u_held, signals, index)
