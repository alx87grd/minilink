"""Feedback along a schedule: the one ``TrajectoryFeedback``, and the two LQR designs that return it.

The control prototype (round 1) with round 2's amendments:

- one class for a gain that moves with time (control 4): the finite-horizon regulator about a point
  and the regulator along a path are the same law ``u = u_d(t) − K(t) (x − x_d(t))``, a constant
  ``x_d``, ``u_d`` for the first; past the schedule's end the last gain is held, or ``K_after``
  is used when given (the stationary gain);
- the Riccati sweep along a path holds ``A`` and ``B`` at each interval's mean (defect 7, pick (a)).

``lqr``, ``place`` (Ackermann's formula for one input), ``lqr_gain``, ``place_gain`` and
``lqr_gain_schedule`` are today's, borrowed: round 1's prototype has the same verbs, and round 2
keeps Ackermann (control 12) and the schedule's import (control 14).
"""

import numpy as np

from minilink.analysis.derivatives import jacobian
from minilink.analysis.linearization import design_model, require_continuous_model
from minilink.analysis.riccati import care, riccati_step
from minilink.control.design import lqr_gain, lqr_gain_schedule
from minilink.core.backends import array_module
from minilink.core.system import System
from minilink.dynamics.abstraction.state_space import design_point

###############################################################################
# Public API
###############################################################################


class TrajectoryFeedback(System):
    """
    The feedback along a schedule ``u = u_d(t) − K(t) (x − x_d(t))``, the samples read linearly between their times.

    ``t`` holds the ``N`` sample times, ``K`` the gains ``(N, m, n)``, ``x_d`` and ``u_d`` the
    reference ``(N, n)`` and ``(N, m)`` or one point for all. Past the last sample the reference
    is held, and the gain is ``K(t_N)``, or ``K_after`` when given.
    """

    def __init__(self, t, K, x_d=None, u_d=None, *, K_after=None):
        t = np.asarray(t, dtype=float).reshape(-1)
        K = np.asarray(K, dtype=float)
        N, m, n = K.shape
        x_d = np.zeros(n) if x_d is None else x_d
        u_d = np.zeros(m) if u_d is None else u_d
        super().__init__(0)

        # Parameters: the schedule's samples, and the gain past its end
        self.params = {
            "t": t,
            "K": K,
            "x_d": np.broadcast_to(np.asarray(x_d, dtype=float), (N, n)).copy(),
            "u_d": np.broadcast_to(np.asarray(u_d, dtype=float), (N, m)).copy(),
            "K_after": K[-1].copy() if K_after is None else np.asarray(K_after, dtype=float),
        }

        # Ports
        self.add_input_port("x", dim=n)
        self.add_output_port("u", dim=m, function=self.ctl, dependencies=("x",))

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(u)

        t_k = params["t"]
        K_k = params["K"]
        x_d_k = params["x_d"]
        u_d_k = params["u_d"]
        K_after = params["K_after"]

        # The schedule at t, the reference held past its ends, the gain past the end K_after
        x_d = sampled(xp, t, t_k, x_d_k)
        u_d = sampled(xp, t, t_k, u_d_k)
        K = xp.where(t > t_k[-1], K_after, sampled(xp, t, t_k, K_k))

        u_cmd = u_d - K @ (u - x_d)

        return u_cmd

    def plot_gain_schedule(self, *, figsize=None, renderer="matplotlib", show=True, ax=None):
        """Every entry of ``K(t)`` against time."""
        from minilink.control.state import plot_gain_schedule

        return plot_gain_schedule(self.params["t"], self.params["K"], title=self.name, figsize=figsize,
                                  renderer=renderer, show=show, ax=ax)


def lqr_finite_horizon(sys, Q, R, S_f, horizon, *, n_samples=1001, after="hold", x_bar=None, u_bar=None,
                       t=0.0, params=None, method="auto", eps=None):
    """The finite-horizon LQR ``u = ū − K(t) (x − x̄)``, ``K(t)`` from the Riccati equation swept back from ``S(T) = S_f``; past ``T`` the last gain held (``after="hold"``) or the stationary one."""
    if after not in ("hold", "stationary"):
        raise ValueError("after must be 'hold' or 'stationary'")
    model = design_model(sys, x_bar, u_bar, t, params, method=method, eps=eps)
    require_continuous_model(model, "lqr_finite_horizon")
    A = model.A()
    B = model.B()
    x_bar, u_bar, _ = design_point(model)

    t_k, K, _ = lqr_gain_schedule(A, B, Q, R, S_f, horizon, n_samples=n_samples)
    K_after = lqr_gain(A, B, Q, R) if after == "stationary" else None

    return TrajectoryFeedback(t_k, K, x_bar, u_bar, K_after=K_after)


def lqr_trajectory(sys, trajectory, Q, R, S_f=None, *, params=None, method="auto", eps=None):
    """
    The LQR along a planned path ``u = u_d(t) − K(t) (x − x_d(t))``, on ``A(t), B(t)`` linearized at its samples.

    The Riccati equation ``−Ṡ = AᵀS + SA − SBR⁻¹BᵀS + Q`` is swept back from ``S(T) = S_f`` (the
    algebraic solution at the path's end by default), each interval exact with ``A`` and ``B``
    held at the interval's mean.
    """
    require_continuous_model(sys, "lqr_trajectory")
    t = np.asarray(trajectory.t, dtype=float).reshape(-1)
    X = np.asarray(trajectory.x, dtype=float).T
    U = np.asarray(trajectory.u, dtype=float).T
    Q = np.asarray(Q, dtype=float)
    R = np.atleast_2d(np.asarray(R, dtype=float))
    R_inv = np.linalg.inv(R)

    # A_k = ∂f/∂x, B_k = ∂f/∂u at each sample of the path
    A = np.array([jacobian(sys, "f", "x", x, u, t_k, params, method=method, eps=eps)
                  for x, u, t_k in zip(X, U, t)])
    B = np.array([jacobian(sys, "f", "u", x, u, t_k, params, method=method, eps=eps)
                  for x, u, t_k in zip(X, U, t)])

    # S(t_N) = S_f, then S(t_{k−1}) from S(t_k) with A, B at the interval's mean
    S = np.empty((t.size,) + A.shape[1:])
    S[-1] = care(A[-1], B[-1], Q, R) if S_f is None else S_f
    for k in range(t.size - 1, 0, -1):
        A_mid = 0.5 * (A[k - 1] + A[k])
        B_mid = 0.5 * (B[k - 1] + B[k])
        S[k - 1] = riccati_step(A_mid, B_mid, Q, R_inv, S[k], t[k] - t[k - 1])

    # K_k = R⁻¹ B_kᵀ S_k
    K = R_inv @ np.swapaxes(B, 1, 2) @ S

    return TrajectoryFeedback(t, K, X, U)


###############################################################################
# Internal machinery
###############################################################################


def sampled(xp, t, t_k, values):
    """``values`` at ``t`` by linear interpolation between the samples ``t_k``, held at the ends."""
    i = xp.clip(xp.searchsorted(t_k, t) - 1, 0, t_k.size - 2)
    s = xp.clip((t - t_k[i]) / (t_k[i + 1] - t_k[i]), 0.0, 1.0)
    return (1.0 - s) * values[i] + s * values[i + 1]


__all__ = ["TrajectoryFeedback", "lqr_finite_horizon", "lqr_trajectory"]
