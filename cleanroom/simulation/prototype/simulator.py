"""The continuous simulator: ẋ = F(x, u(t), t) from x₀, reported on a time grid."""

import time
import warnings

import numpy as np
from scipy.integrate import solve_ivp

from minilink.core.compile.compiler import compile as compile_system
from minilink.core.system import automatic_step_of
from minilink.core.trajectory import Trajectory

# Points an adaptive run reports on when the grid is not given: a plotting
# resolution, the integrator choosing its own steps
DEFAULT_N_SAMPLES = 10001

# The adaptive solvers: SciPy's method and its tolerances
ADAPTIVE = {
    "scipy": ("RK45", 1e-4, 1e-7),
}

# The fixed-step solvers: the step model's formulas
FIXED_STEP = ("rk4", "euler")


###############################################################################
# Public API
###############################################################################


class Simulator:
    """
    Simulate a continuous system on a time grid: compiled once, run many times.

    The run integrates ``ẋ = F(x, u(t), t)`` from ``x₀`` on ``[t0, tf]``, ``F`` the
    system's ``f`` (a diagram's closes its loops), and reports the states on the
    grid as a :class:`~minilink.core.trajectory.Trajectory`.

    Parameters
    ----------
    sys : DynamicSystem
        The system to simulate.
    tf : float
        End of the run [s].
    x0 : array_like, optional
        Initial state; the system's ``x0`` when ``None``.
    t0 : float
        Start of the run [s].
    n_samples : int, optional
        Time samples on ``[t0, tf]``, endpoints included.
    dt : float, optional
        The grid's step; a shorter last step lands on ``tf``.
    solver : {"scipy", "rk4", "euler"}, optional
        The time integration: adaptive RK45, or a fixed step on the grid. ``None``
        picks one: Euler on a discontinuous loop, RK4 when a block holds a signal
        over a period, else the adaptive solver.
    backend : {"numpy", "jax"}
        The array module the system is compiled on.
    verbose : bool
        Print the solver, the grid and the run's wall time.
    """

    def __init__(
        self,
        sys,
        tf=10.0,
        *,
        x0=None,
        t0=0.0,
        n_samples=None,
        dt=None,
        solver=None,
        backend="numpy",
        verbose=False,
    ):
        self.sys = sys
        self.x0 = x0
        self.backend = backend
        self.verbose = verbose

        # The model, compiled once
        self.evaluator = compile_system(sys, backend=backend)

        # The solver, then the grid sized to it
        self.solver = solver_of(sys, solver)
        self.t = time_grid_of(sys, t0, tf, n_samples, dt, self.solver)
        check_solver_on_loop(sys, self.solver, self.t)

    def solve(self, u=None, *, port=None, params=None, record=()):
        """
        Run the system once: a :class:`~minilink.core.trajectory.Trajectory` on the grid.

        ``u`` is the prescribed input: ``None`` the nominal input, a scalar or a
        constant vector, a function ``u(t)``, or samples ``(m, N)`` on the grid held
        over each period; ``port`` names the one port it describes. ``params`` is
        ``None`` (the system's numbers) or a whole tree. ``record`` names a diagram's
        signals kept in the trajectory, ``"block:port"`` or ``"block:u"``.
        """
        ev = self.evaluator
        t = self.t
        x0 = np.asarray(self.sys.x0 if self.x0 is None else self.x0, dtype=float)
        p = ev.call_params() if params is None else params
        start = time.perf_counter()

        # The input: u(t), the nominal input when none is given
        u_of_t, u_samples = input_of(ev, u, port, t)

        # The run: ẋ = F(x, u(t), t) from x₀
        if self.sys.n == 0:
            x = np.zeros((0, t.size))
            signals = record_after(ev, x, u_samples, t, p, record)
        elif self.solver in ADAPTIVE:
            x = integrate_adaptive(ev, u_of_t, u_samples, t, x0, p, self.solver)
            signals = record_after(ev, x, u_samples, t, p, record)
        else:
            x, signals = integrate_fixed_step(
                ev, u_samples, t, x0, p, self.solver, record
            )

        traj = Trajectory(t=t, x=x, u=u_samples, signals=signals)

        if self.verbose:
            print_run(self, time.perf_counter() - start)

        return traj


###############################################################################
# Internal machinery
###############################################################################


def solver_of(sys, solver):
    """The run's solver: the one named, else Euler on a discontinuous loop, RK4 on held blocks, else adaptive."""
    if solver is not None:
        require_solver(solver)
        return solver

    if sys.solver_info.get("discontinuous_behavior", False):
        return "euler"
    if sys.solver_info.get("sample_period") is not None:
        return "rk4"

    return "scipy"


def require_solver(solver):
    """Refuse a solver name the simulator does not have."""
    if solver not in ADAPTIVE and solver not in FIXED_STEP:
        known = sorted(ADAPTIVE) + list(FIXED_STEP)
        raise ValueError(f"solver={solver!r}: pass one of {known}")


def time_grid_of(sys, t0, tf, n_samples, dt, solver):
    """The run's grid: ``n_samples`` points, a step ``dt`` landing on ``tf``, else the solver's own."""
    if n_samples is not None and dt is not None:
        raise ValueError("pass n_samples= or dt=, not both")

    if n_samples is None and dt is None:
        if solver in ADAPTIVE:
            n_samples = DEFAULT_N_SAMPLES
        else:
            dt = automatic_step_of(sys.solver_info)

    if n_samples is not None:
        t = np.linspace(t0, tf, int(n_samples))
        return t

    # t_k = t0 + k dt, the last step shortened to land on tf
    n_steps = int(np.ceil((tf - t0) / dt - 1e-9))
    t = t0 + dt * np.arange(n_steps + 1)
    t[-1] = tf

    return t


def check_solver_on_loop(sys, solver, t):
    """Announce a run whose solver does not suit its loop: a discontinuous law, held blocks, a step off a hold period."""
    info = sys.solver_info
    period = info.get("sample_period")

    if info.get("discontinuous_behavior", False) and solver != "euler":
        warnings.warn(
            f"a discontinuous law under solver={solver!r}: its switches may flip "
            "inside a step; solver='euler' with a small dt is the faithful run",
            stacklevel=3,
        )
    if period is not None and solver in ADAPTIVE:
        warnings.warn(
            f"blocks hold signals over {period} s: an adaptive solver steps across "
            "their switches; solver='rk4' places the grid on them",
            stacklevel=3,
        )
    if period is not None and solver in FIXED_STEP and t.size > 1:
        dt = t[1] - t[0]
        ratio = period / dt
        if abs(ratio - round(ratio)) > 1e-6 * ratio:
            warnings.warn(
                f"dt={dt} does not divide the hold period {period} s: the held "
                "signals switch inside a step",
                stacklevel=3,
            )


def input_of(ev, u, port, t):
    """``(u(t), samples (m, N))``: the prescribed input as the function the adaptive solver reads (``None`` for samples, held) and the samples on the grid."""
    m = ev.nominal_input.shape[0]
    nominal = np.asarray(ev.nominal_input, dtype=float)

    if port is not None:
        u = port_input_of(ev, u, port, t)

    # A function of time, read where the solver evaluates f
    if callable(u):

        def u_of_t(tk):
            return np.asarray(u(tk), dtype=float).reshape(m)

        samples = np.stack([u_of_t(tk) for tk in t], axis=1)
        return u_of_t, samples

    u = nominal if u is None else np.asarray(u, dtype=float)

    # A constant: a scalar on a one-input system, or a vector
    if u.ndim <= 1:
        u = np.broadcast_to(u.reshape(-1), (m,)).copy()
        samples = np.repeat(u[:, None], t.size, axis=1)
        return (lambda tk: u), samples

    # Samples on the grid, each held over its period
    if u.shape != (m, t.size):
        raise ValueError(
            f"u of shape {u.shape}: samples are (m, N) = ({m}, {t.size}) on the run's "
            "grid; set n_samples= or dt= to match"
        )

    # No function: the adaptive solver restarts at each sample, where u jumps
    return None, u


def port_input_of(ev, u, port, t):
    """The whole input from one port's value: the others at their nominal values."""
    raise NotImplementedError("port= is outside the prototype")


def integrate_adaptive(ev, u_of_t, u_samples, t, x0, p, solver):
    """``x (n, N)``: the adaptive solver on ``ẋ = F(x, u(t), t)``, reported on the grid; held samples restart it at each one."""
    method, rtol, atol = ADAPTIVE[solver]

    # A function of time: one run, read where the solver evaluates f
    if u_of_t is not None:

        def F(tk, x):
            return np.asarray(ev.f(x, u_of_t(tk), tk, p), dtype=float)

        sol = solve_ivp(F, (t[0], t[-1]), x0, method=method, t_eval=t, rtol=rtol, atol=atol)
        require_success(sol)
        return sol.y

    # Samples: x_{k+1} = x_k + ∫ f(x(s), u_k, s) ds over [t_k, t_{k+1}]
    x = np.zeros((x0.size, t.size))
    x[:, 0] = x0
    for k in range(t.size - 1):
        u_k = u_samples[:, k]

        def F_k(tk, xk, u_k=u_k):
            return np.asarray(ev.f(xk, u_k, tk, p), dtype=float)

        sol = solve_ivp(F_k, (t[k], t[k + 1]), x[:, k], method=method, rtol=rtol, atol=atol)
        require_success(sol)
        x[:, k + 1] = sol.y[:, -1]

    return x


def require_success(sol):
    """Refuse a failed adaptive run, with SciPy's reason."""
    if not sol.success:
        raise RuntimeError(f"the adaptive solver stopped at t = {sol.t[-1]}: {sol.message}")


def integrate_fixed_step(ev, u_samples, t, x0, p, solver, record):
    """``(x (n, N), signals)``: the step model on the grid, each sample held over its step."""
    dt = t[1] - t[0]
    n_steps = t.size - 1
    last = t[-1] - t[-2]
    full = n_steps if np.isclose(last, dt, rtol=1e-9, atol=0.0) else n_steps - 1
    u_seq = u_samples[:, :full].T

    # x_{k+1} = Φ(x_k, u_k, t_k), the record from each step's first stage
    if record:
        xs, values = ev.rollout(
            x0, u_seq, t[0], dt, p, solver=solver, n_steps=full, record=tuple(record)
        )
    else:
        xs = ev.rollout(x0, u_seq, t[0], dt, p, solver=solver, n_steps=full)
        values = None
    xs = np.asarray(xs, dtype=float)

    # The shorter last step, landing on tf
    if full < n_steps:
        x_last = ev.step(xs[-1], u_samples[:, full], t[full], p, dt=last, solver=solver)
        xs = np.vstack([xs, np.asarray(x_last, dtype=float)])

    signals = {}
    if record:
        signals = signals_of(ev, record, np.asarray(values, dtype=float).T)
        last_values = record_after(ev, xs.T[:, -1:], u_samples[:, -1:], t[-1:], p, record)
        signals = {
            name: np.concatenate([v, last_values[name]], axis=1)
            for name, v in signals.items()
        }

    return xs.T, signals


def record_after(ev, x, u_samples, t, p, record):
    """The named signals at each saved sample, one signal pass per sample on the run's numbers."""
    if not record:
        return {}

    layout = ev.record_layout(tuple(record))
    values = np.stack(
        [
            np.asarray(ev.record_at(x[:, k], u_samples[:, k], t[k], p, layout), dtype=float)
            for k in range(t.size)
        ],
        axis=1,
    )

    return signals_of(ev, record, values)


def signals_of(ev, record, values):
    """Split the stacked recorded values ``(r, N)`` into one ``(dim, N)`` array per name."""
    layout = ev.record_layout(tuple(record))
    signals = {}
    row = 0
    for name, slc, op in layout:
        size = (slc.stop - slc.start) if slc is not None else op.u_dim
        signals[name] = values[row : row + size]
        row += size

    return signals


def print_run(sim, wall_s):
    """The verbose panel: the system, the solver, the grid, the backend and the wall time."""
    t = sim.t
    print(f"Simulation of {sim.sys.name}")
    print(f"  solver   {sim.solver}")
    print(f"  grid     [{t[0]}, {t[-1]}] s, {t.size} samples")
    print(f"  backend  {sim.backend}")
    print(f"  wall     {wall_s:.3f} s")
