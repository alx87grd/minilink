"""The simulator: ``ẋ = F(x, u(t), t)`` from ``x₀``, reported on a time grid; a clocked system tick by tick.

The simulation area's prototype (round 1) on the integrated compile, with round 2's
amendments: SciPy's one preset ``"scipy"``, Euler and RK4 on core's rollout; no solver
classes, no ``solver_warnings=``, no ``port=``; the no-state branch records every output.
The run reads top to bottom: the input ``u(t)``, one of three branches (no state, adaptive,
fixed step), then a ``Trajectory``.
"""

import time
import warnings

import numpy as np
from scipy.integrate import solve_ivp

from integrated.core.system import DEFAULT_SMALLEST_TIME_CONSTANT, automatic_step_of
from minilink.core.trajectory import Trajectory

# Points an adaptive run reports on when no grid is given
DEFAULT_N_SAMPLES = 10001

# The adaptive solver: SciPy's method and its tolerances
ADAPTIVE = {"scipy": ("RK45", 1e-4, 1e-7)}

# The fixed-step solvers: the step model's formulas
FIXED_STEP = ("rk4", "euler")

###############################################################################
# Public API
###############################################################################


class Simulator:
    """A continuous system on a time grid: compiled once, run many times; ``solve`` returns a ``Trajectory``."""

    def __init__(self, sys, tf=10.0, *, x0=None, t0=0.0, n_samples=None, dt=None, solver=None,
                 backend="numpy", verbose=False):
        self.sys = sys
        self.x0 = x0
        self.backend = backend
        self.verbose = verbose
        self.compiled = sys.compile(backend=backend)
        self.solver = solver_of(sys, solver)
        self.t = time_grid_of(sys, t0, tf, n_samples, dt, self.solver)
        check_solver_on_loop(sys, self.solver, self.t)

    def solve(self, u=None, *, params=None, record=()):
        """One run: ``u`` the nominal input (``None``), a constant, ``u(t)``, or samples ``(m, N)`` held."""
        ev, t = self.compiled, self.t
        x0 = np.asarray(self.sys.x0 if self.x0 is None else self.x0, dtype=float)
        start = time.perf_counter()

        # The input: u(t), the nominal input when none is given
        u_of_t, u_samples = input_of(ev, u, t)

        # The run: ẋ = F(x, u(t), t) from x₀
        if self.sys.n == 0:
            x = np.zeros((0, t.size))
            record = record or tuple(f"{id}" for id in self.sys.outputs)
            signals = record_after(ev, x, u_samples, t, params, record)
        elif self.solver in ADAPTIVE:
            x = integrate_adaptive(ev, u_of_t, u_samples, t, x0, params)
            signals = record_after(ev, x, u_samples, t, params, record)
        else:
            x, signals = integrate_fixed_step(ev, u_samples, t, x0, params, self.solver, record)

        signals = with_state_signals(self.sys, x, signals)
        traj = Trajectory(t=t, x=x, u=u_samples, signals=signals, roles=roles_of(self.sys, signals))
        if self.verbose:
            print(f"Simulation of {self.sys.name}: {self.solver}, [{t[0]}, {t[-1]}] s, {t.size} samples, "
                  f"{self.backend}, {time.perf_counter() - start:.3f} s")
        return traj


def simulate(sys, tf=10.0, u=None, *, port=None, t0=0.0, n_samples=None, dt=None, solver=None, x0=None,
             backend="numpy", verbose=False, record="plant"):
    """The ``compute_trajectory`` verb: a clocked system by its ticks, anything else by the simulator."""
    if port is not None:
        raise TypeError("port= is gone: pass the whole input u, the other ports at their nominal values")
    if sys.compile(backend="numpy").kind != "continuous":
        return clocked_run(sys, tf, u, x0=x0, t0=t0, dt=dt, solver=solver, backend=backend, record=record)
    sim = Simulator(sys, tf, x0=x0, t0=t0, n_samples=n_samples, dt=dt, solver=solver, backend=backend,
                    verbose=verbose)
    return sim.solve(u, record=recorded_names(sys, record))


def clocked_run(sys, tf, u=None, *, x0=None, t0=0.0, dt=None, solver=None, backend="numpy", record="plant"):
    """A sampled loop over ``[t0, tf]``: each period's plant substeps kept, the clocked outputs held."""
    ev = sys.compile(backend="numpy")
    period = ev.sample_period or 1.0
    n_ticks = int(round((tf - t0) / period))
    plant_dt = dt if dt is not None else automatic_step_of(flowing_info(ev))
    substeps = max(1, int(np.ceil(period / plant_dt - 1e-9))) if ev.flows else 1
    x = np.asarray(sys.x0 if x0 is None else x0, float)
    u_k = ev.u_nominal if u is None else np.asarray(u, float)
    names = recorded_names(sys, record)
    P = ev.snapshot

    ts, xs, recs = [], [], {name: [] for name in names}
    recorded = ev.nodes_for(names)
    for k in range(n_ticks):
        # The instant t_k evaluated once: each clocked output (an MPC's solve) computed once a tick
        values = ev.evaluate(x, u_k, t0 + k * period, P, k=k)
        x_next, path, _ = ev.tick(x, u_k, k, P, substeps, dense=True, values=values)
        held = {node: value for node, value in values.items() if ev.by_name[node[0]].period}
        for j, z in enumerate(path[:-1]):
            t_j = t0 + period * (k + j / substeps)
            ts.append(t_j)
            xs.append(np.asarray(z, float))
            current = ev.evaluate(np.asarray(z), u_k, t_j, P, held, nodes=recorded) if j else values
            for name in names:
                recs[name].append(np.asarray(ev.named(name, current, np.asarray(z), u_k), float).reshape(-1))
        x = np.asarray(x_next, float)
    ts.append(t0 + period * n_ticks)
    xs.append(x)
    final = ev.evaluate(x, u_k, ts[-1], P, k=n_ticks)
    for name in names:
        recs[name].append(np.asarray(ev.named(name, final, x, u_k), float).reshape(-1))

    t = np.asarray(ts)
    signals = {name: np.stack(values, axis=1) for name, values in recs.items()}
    signals = with_state_signals(sys, np.stack(xs, axis=1), signals)
    u_samples = np.repeat(np.asarray(u_k, float).reshape(-1, 1), t.size, axis=1)
    return Trajectory(t=t, x=np.stack(xs, axis=1), u=u_samples, signals=signals, roles=roles_of(sys, signals))


def tick_run(sys, n_steps, u=None, *, x0=None, k0=0, backend="numpy"):
    """A tick law over ``n_steps`` ticks: ``x_{k+1} = step(x_k, u_k, k)``; ``t = k``, or ``k Δ`` seconds on a clock."""
    ev = sys.compile(backend=backend)
    x0 = np.asarray(sys.x0 if x0 is None else x0, float)
    u_steps = steps_of_input(ev, u, n_steps)
    xs, _, _ = ev.rollout(x0, u_steps, n_steps=n_steps)
    k = k0 + np.arange(n_steps + 1, dtype=float)
    period = getattr(sys, "sample_period", None)
    t = k if period is None else k * period
    u_samples = np.concatenate([u_steps, u_steps[-1:]]).T
    return Trajectory(t=t, x=np.asarray(xs).T, u=u_samples)


def steps_of_input(ev, u, n_steps):
    """``(N, m)``, the input of each step: the nominal input, a constant ``(m,)``, a sequence ``(m, N)`` in the layout of ``traj.u``, or ``u(k)``."""
    if callable(u):
        return np.stack([np.asarray(u(k), float).reshape(ev.m) for k in range(n_steps)])
    u = np.asarray(ev.u_nominal if u is None else u, float)
    if u.ndim <= 1:
        return np.broadcast_to(u.reshape(1, ev.m), (n_steps, ev.m))
    if u.shape != (ev.m, n_steps):
        raise ValueError(f"u: a sequence is ({ev.m}, {n_steps}), a column per step; got {u.shape}")
    return u.T


###############################################################################
# Internal machinery
###############################################################################


def flowing_info(ev):
    """The hints of the blocks integrated inside each period: ``τ_min`` over them, no hold period."""
    taus = [leaf.sys.solver_info.get("smallest_time_constant", DEFAULT_SMALLEST_TIME_CONSTANT) for leaf in ev.flows]
    return {"smallest_time_constant": min(taus, default=DEFAULT_SMALLEST_TIME_CONSTANT)}


def solver_of(sys, solver):
    """The one named, else Euler on a discontinuous loop, RK4 on held blocks, else adaptive."""
    if solver is not None:
        if solver not in ADAPTIVE and solver not in FIXED_STEP:
            raise ValueError(f"solver={solver!r}: pass one of {sorted(ADAPTIVE) + list(FIXED_STEP)}")
        return solver
    if sys.solver_info.get("discontinuous_behavior", False):
        return "euler"
    if sys.solver_info.get("sample_period") is not None:
        return "rk4"
    return "scipy"


def time_grid_of(sys, t0, tf, n_samples, dt, solver):
    """``n_samples`` points, a step ``dt`` landing on ``tf``, else the solver's own."""
    if n_samples is not None and dt is not None:
        raise ValueError("pass n_samples= or dt=, not both")
    if n_samples is None and dt is None:
        if solver in ADAPTIVE:
            n_samples = DEFAULT_N_SAMPLES
        else:
            dt = automatic_step_of(sys.solver_info)
    if n_samples is not None:
        return np.linspace(t0, tf, int(n_samples))

    # t_k = t0 + k dt, the last step shortened to land on tf
    n_steps = int(np.ceil((tf - t0) / dt - 1e-9))
    t = t0 + dt * np.arange(n_steps + 1)
    t[-1] = tf

    return t


def check_solver_on_loop(sys, solver, t):
    """Warn on a run whose solver does not suit its loop."""
    info = sys.solver_info
    period = info.get("sample_period")
    if info.get("discontinuous_behavior", False) and solver != "euler":
        warnings.warn(f"a discontinuous law under solver={solver!r}: solver='euler' with a small dt "
                      "is the faithful run", stacklevel=4)
    if period is not None and solver in ADAPTIVE:
        warnings.warn(f"blocks hold signals over {period} s: solver='rk4' places the grid on them",
                      stacklevel=4)


def input_of(ev, u, t):
    """``(u(t), samples (m, N))``: the function the adaptive solver reads (``None`` for held samples) and the samples."""
    m = ev.m
    if callable(u):
        def u_of_t(tk):
            return np.asarray(u(tk), dtype=float).reshape(m)

        return u_of_t, np.stack([u_of_t(tk) for tk in t], axis=1)

    u = np.asarray(ev.u_nominal if u is None else u, dtype=float)
    if u.ndim <= 1:
        u = np.broadcast_to(u.reshape(-1), (m,)).copy()
        return (lambda tk: u), np.repeat(u[:, None], t.size, axis=1)
    if u.shape != (m, t.size):
        raise ValueError(f"u of shape {u.shape}: samples are (m, N) = ({m}, {t.size}) on the run's grid")
    return None, u


def integrate_adaptive(ev, u_of_t, u_samples, t, x0, params):
    """``x (n, N)``: SciPy on ``ẋ = F(x, u(t), t)``; held samples restart it at each one."""
    method, rtol, atol = ADAPTIVE["scipy"]
    if u_of_t is not None:
        def F(tk, x):
            return np.asarray(ev.f(x, u_of_t(tk), tk, params), dtype=float)

        sol = solve_ivp(F, (t[0], t[-1]), x0, method=method, t_eval=t, rtol=rtol, atol=atol)
        require_success(sol)
        return sol.y

    # x_{k+1} = x_k + ∫ f(x(s), u_k, s) ds over [t_k, t_{k+1}]
    x = np.zeros((x0.size, t.size))
    x[:, 0] = x0
    for k in range(t.size - 1):
        u_k = u_samples[:, k]

        def F_k(tk, xk, u_k=u_k):
            return np.asarray(ev.f(xk, u_k, tk, params), dtype=float)

        sol = solve_ivp(F_k, (t[k], t[k + 1]), x[:, k], method=method, rtol=rtol, atol=atol)
        require_success(sol)
        x[:, k + 1] = sol.y[:, -1]
    return x


def require_success(sol):
    if not sol.success:
        raise RuntimeError(f"the adaptive solver stopped at t = {sol.t[-1]}: {sol.message}")


def integrate_fixed_step(ev, u_samples, t, x0, params, solver, record):
    """``(x (n, N), signals)``: core's rollout on the grid, each sample held over its step."""
    dt = t[1] - t[0]
    n_steps = t.size - 1
    last = t[-1] - t[-2]
    full = n_steps if np.isclose(last, dt, rtol=1e-9, atol=0.0) else n_steps - 1

    # x_{k+1} = Φ(x_k, u_k, t_k), the record from each step's first stage
    xs, recs, _ = ev.rollout(x0, u_samples[:, :full].T, n_steps=full, dt=dt, t0=t[0], params=params,
                             solver=solver, record=tuple(record))
    xs = np.asarray(xs, dtype=float)

    # The shorter last step, landing on tf
    if full < n_steps:
        x_last = ev.step(xs[-1], u_samples[:, full], t[full], params, dt=last, solver=solver)
        xs = np.vstack([xs, np.asarray(x_last, dtype=float)])
        tail = record_after(ev, xs[-2:-1].T, u_samples[:, full : full + 1], t[full : full + 1], params, record)
        recs = {name: np.concatenate([np.asarray(v, float), tail[name].T]) for name, v in recs.items()}

    signals = {}
    if record:
        last_values = record_after(ev, xs.T[:, -1:], u_samples[:, -1:], t[-1:], params, record)
        signals = {name: np.concatenate([np.asarray(recs[name], float).reshape(len(recs[name]), -1).T,
                                         last_values[name]], axis=1) for name in record}
    return xs.T, signals


def record_after(ev, x, u_samples, t, params, record):
    """The named signals at each saved sample, one signal pass a sample."""
    if not record:
        return {}
    rows = {name: [] for name in record}
    for k in range(t.size):
        for name in record:
            value = (ev.output(name, x[:, k], u_samples[:, k], t[k], params) if ":" not in name
                     else ev.signal(name, x[:, k], u_samples[:, k], t[k], params))
            rows[name].append(np.asarray(value, float).reshape(-1))
    return {name: np.stack(values, axis=1) for name, values in rows.items()}


def recorded_names(sys, record):
    """The signals a run keeps: ``"plant"`` the plant's whole input on a diagram with a plant, ``None`` nothing, ``"all"`` every output."""
    if record is None or not hasattr(sys, "subsystems"):
        return ()
    if record == "plant":
        return ("plant:u",) if "plant" in sys.subsystems and sys.subsystems["plant"].m else ()
    if record == "all":
        return tuple(sys.compile().signal_names())
    return tuple(record)


def with_state_signals(sys, x, signals):
    """Each block's state as the signal ``"path:x"``: the state is always readable as ``x``."""
    if not hasattr(sys, "subsystems"):
        return signals
    from integrated.core.diagram import subsystem_layouts

    states = {f"{path}:x": x[slice(*layout["x"])] for path, layout in subsystem_layouts(sys).items()
              if layout["x"][1] > layout["x"][0]}
    return {**states, **signals}


def roles_of(sys, signals):
    if not hasattr(sys, "subsystems"):
        return {}
    # A real cycle: the layouts read the diagram
    from integrated.core.diagram import subsystem_layouts

    return subsystem_layouts(sys, tuple(signals))
