"""Fixed-step fourth-order Runge–Kutta on the simulation time grid."""

import numpy as np

from minilink.core.compile.evaluators.stepping import step_body
from minilink.simulation.solvers.solver import (
    fixed_step_counters,
    require_fixed_steps,
    rollout_on_grid,
)

###############################################################################
# Public API
###############################################################################


def integrate_rk4(evaluator, times, x0, u=None, params=None, record=()):
    """
    Fixed-step RK4 on the ``times`` grid (its last step may be shorter, landing on ``tf``): ``(x, records, counters)``.

    One compiled rollout of the evaluator, each sample held over its period;
    ``u`` and the result as in :meth:`~minilink.simulation.simulator.Simulator.select_backend`. A
    function of time is read at each stage's own time, not held. A
    diagram's ``record`` is read off each step's first stage.
    """
    n_pts = times.shape[0]
    t0 = times[0]
    mode = "nominal" if u is None else "forced"
    steps = require_fixed_steps(times, "rk4")
    n_steps = n_pts - 1
    counters = fixed_step_counters("rk4", mode, n_pts, 4)

    # A function of time: every stage reads u(t)
    if callable(u):
        x = rk4_reading_the_input(evaluator, x0, u, t0, steps, n_steps, params)
        return x, None, counters

    # x_{k+1} = x_k + Δt/6 (k₁ + 2k₂ + 2k₃ + k₄), each sample u_k held over
    # [t_k, t_{k+1}] (the nominal input when none), in one compiled rollout
    u_sequence = None if u is None else u[:, :n_steps].T
    run = rollout_on_grid(evaluator, x0, u_sequence, t0, steps, n_steps, params, record)
    x_seq, records = run if record else (run, None)
    x = np.asarray(x_seq).T

    return x, records, counters


###############################################################################
# Internal machinery
###############################################################################


def rk4_reading_the_input(evaluator, x0, u_of_t, t0, steps, n_steps, params):
    """The RK4 run with the input ``u(t)`` read at each stage time: the states ``(n, n_pts)``."""
    dt, dt_last = steps
    u_unused = np.zeros(evaluator.m)

    def f(x, u, t):
        return evaluator.f(x, u_of_t(t), t, params)

    # x_{k+1} = x_k + Δt_k/6 (k₁ + 2k₂ + 2k₃ + k₄), each kᵢ at u(t) of its stage;
    # Δt_k = Δt, the last one Δt_last
    x = np.asarray(x0, dtype=float)
    x_seq = [x]
    for k in range(n_steps):
        dt_k = dt_last if k == n_steps - 1 else dt
        x = step_body(f, x, u_unused, u_unused, t0 + k * dt, dt_k, "rk4", 1)
        x_seq.append(np.asarray(x))
    x_traj = np.array(x_seq).T

    return x_traj
