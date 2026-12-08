"""Multiple shooting: a trajectory transcribed as knots joined by RK4 shooting defects."""

import numpy as np

from minilink.core.backends import array_module
from minilink.core.compile.evaluators.stepping import step_body
from minilink.planning.trajectory_optimization.direct_collocation import (
    DirectCollocationTranscription,
)
from minilink.planning.trajectory_optimization.transcription import knot_map

###############################################################################
# Public API
###############################################################################


class MultipleShootingTranscription(DirectCollocationTranscription):
    """
    Fixed-grid multiple-shooting transcription.

    The decision vector is the same as direct collocation:
    ``z = [x[0, :], ..., x[n-1, :], u[0, :], ..., u[m-1, :]]``.
    Dynamics are enforced by RK4 shooting defects between neighboring knots.
    """

    # The transcription's name in a program's metadata
    name = "multiple_shooting"

    def defect(self, f, x, u, t, dt, plant):
        """The RK4 shooting defect of every interval, ``(n, N)``, the plant ``f(x, u, t, plant)`` between the knots ``x``, ``u``, ``t``."""

        # One RK4 step between neighbouring knots, the input linear in between
        def rk4_step(x_k, u0, u1, t_k, plant):
            def dynamics(x, u, t):
                return f(x, u, t, plant)

            return step_body(dynamics, x_k, u0, u1, t_k, dt, "rk4", 1)

        x_next = knot_map(rk4_step, (x[:, :-1], u[:, :-1], u[:, 1:], t[:-1]), plant)

        # d_k = x_{k+1} − RK4(x_k, u_k, u_{k+1})
        d = x[:, 1:] - x_next

        return d

    def defect_rows(self, d):
        """The defects ``(n, N)`` as the program's equality rows: interval by interval on NumPy, state by state on JAX."""
        if array_module(d) is np:
            return d.T.reshape(-1)

        return d.reshape(-1)
