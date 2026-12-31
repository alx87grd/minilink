"""Hermite-Simpson collocation: a trajectory transcribed as knots joined by cubics, the cost by Simpson's rule."""

from minilink.core.backends import array_module
from minilink.planning.trajectory_optimization.direct_collocation import (
    DirectCollocationTranscription,
)
from minilink.planning.trajectory_optimization.transcription import (
    discounted_running_cost,
    discounted_terminal_cost,
    knot_map,
)

###############################################################################
# Public API
###############################################################################


class HermiteSimpsonTranscription(DirectCollocationTranscription):
    """
    Fixed-time-grid Hermite-Simpson direct-collocation transcription.

    The decision vector is the same as direct collocation:
    ``z = [x[0, :], ..., x[n-1, :], u[0, :], ..., u[m-1, :]]``.
    On each interval the state is the cubic that meets the knots and their
    rates, the input is linear, and the dynamics and the cost are integrated
    by Simpson's rule with one more evaluation, at the midpoint. The
    trajectory is fourth order in the step where the trapezoid's is second
    order, for about twice the evaluations of the plant.
    """

    # The transcription's name in a program's metadata
    name = "hermite_simpson"

    def defect(self, f, x, u, t, dt, plant):
        """The Hermite-Simpson defect of every interval, ``(n, N)``, the plant ``f(x, u, t, plant)`` at the knots and at the midpoints."""
        dx = knot_map(f, (x, u, t), plant)
        dx_m = knot_map(f, midpoints(dx, x, u, t, dt), plant)

        # d_k = x_{k+1} − x_k − dt/6 (f_k + 4 f_m + f_{k+1})
        d = x[:, 1:] - x[:, :-1] - dt / 6.0 * (dx[:, :-1] + 4.0 * dx_m + dx[:, 1:])

        return d

    def objective(self, cost, f, x, u, t, dt, params):
        """The discounted cost by Simpson's rule, on the knots and the midpoints."""
        xp = array_module(x, t)
        dx = knot_map(f, (x, u, t), params["plant"])
        x_m, u_m, t_m = midpoints(dx, x, u, t, dt)

        # w g at the knots and at the midpoints
        g = discounted_running_cost(cost, x, u, t, params)
        g_m = discounted_running_cost(cost, x_m, u_m, t_m, params)

        # J = Σ dt/6 (w_k g_k + 4 w_m g_m + w_{k+1} g_{k+1}) + w_N h(x_N, t_N)
        running = xp.sum(dt / 6.0 * (g[:-1] + 4.0 * g_m + g[1:]))
        J = running + discounted_terminal_cost(cost, x, t, params)

        return J


###############################################################################
# Internal machinery
###############################################################################


def midpoints(dx, x, u, t, dt):
    """The state of the cubic, the input and the time in the middle of every interval, ``(x_m, u_m, t_m)``, from the rates ``dx`` at the knots."""
    # x_m = (x_k + x_{k+1})/2 + dt/8 (f_k − f_{k+1})
    x_m = 0.5 * (x[:, :-1] + x[:, 1:]) + dt / 8.0 * (dx[:, :-1] - dx[:, 1:])
    u_m = 0.5 * (u[:, :-1] + u[:, 1:])
    t_m = 0.5 * (t[:-1] + t[1:])

    return x_m, u_m, t_m
