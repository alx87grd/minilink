"""Fixed-step explicit Euler on the simulation time grid."""

from minilink.simulation.solvers.solver import integrate_on_grid, samples_of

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
    # A function of time, read at the grid times
    if callable(u):
        u = samples_of(u, times)

    # x_{k+1} = x_k + Δt f(x_k, u_k, t_k), each u_k held: one evaluation of f per step
    return integrate_on_grid(evaluator, times, x0, u, params, record, "euler", 1)
