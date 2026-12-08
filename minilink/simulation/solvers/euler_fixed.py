"""Fixed-step explicit Euler on the simulation time grid."""

import numpy as np

from minilink.simulation.solvers.solver import (
    fixed_step_counters,
    require_fixed_steps,
    rollout_on_grid,
    samples_of,
)

###############################################################################
# Public API
###############################################################################


def integrate_euler(evaluator, times, x0, u=None, params=None, record=()):
    """
    Fixed-step Euler on the ``times`` grid (its last step may be shorter, landing on ``tf``): ``(x, records, counters)``.

    One compiled rollout of the evaluator; ``u`` and the result as in
    :meth:`~minilink.simulation.simulator.Simulator.select_backend`. Euler evaluates ``f`` at the
    grid times only, so a function of time is read there and held. A
    diagram's ``record`` is read off each step's own pass.
    """
    n_pts = times.shape[0]
    t0 = times[0]
    mode = "nominal" if u is None else "forced"
    if callable(u):
        u = samples_of(u, times)
    steps = require_fixed_steps(times, "euler")
    n_steps = n_pts - 1

    # The samples that drive a step: the last one starts none
    u_sequence = None if u is None else np.asarray(u[:, :n_steps].T)

    # x_{k+1} = x_k + Δt f(x_k, u_k, t_k), each u_k held, in one compiled rollout
    run = rollout_on_grid(
        evaluator,
        x0,
        u_sequence,
        t0,
        steps,
        n_steps,
        params,
        record,
        solver="euler",
    )
    x_seq, records = run if record else (run, None)
    x = np.asarray(x_seq).T

    # The run's counters: one evaluation of f per step
    counters = fixed_step_counters("euler", mode, n_pts, 1)

    return x, records, counters
