"""State-feedback design: LQR (infinite, finite horizon, along a path), pole placement, and the LQG box."""

import numpy as np
import scipy.integrate
import scipy.linalg
import scipy.signal

from minilink.core.diagram import DiagramSystem
from minilink.core.roles import command_port
from minilink.estimation.design import kalman_gain
from minilink.estimation.observer import StateObserver

from .laws import StateFeedback, TrajectoryFeedback
from .linearization import command_model, jacobian, port_slice

###############################################################################
# Public API
###############################################################################


def lqr_gain(A, B, Q, R):
    """The LQR gain ``K = R⁻¹ Bᵀ P``, ``P`` the solution of ``AᵀP + PA − PBR⁻¹BᵀP + Q = 0``."""
    P = scipy.linalg.solve_continuous_are(A, B, Q, R)
    K = np.linalg.solve(R, B.T @ P)

    return K


def place_gain(A, B, poles):
    """The gain ``K`` with ``eig(A − BK)`` the given poles."""
    K = scipy.signal.place_poles(A, B, poles).gain_matrix

    return K


def lqr(sys, Q, R, x_bar=None, u_bar=None):
    """The LQR state feedback ``u = ū − K (x − x̄)`` at the operating point of ``sys``."""
    model = command_model(sys, x_bar, u_bar)

    K = lqr_gain(model.A(), model.B(), np.atleast_2d(Q), np.atleast_2d(R))

    return StateFeedback(K, model.x_bar, model.u_bar)


def place(sys, poles, x_bar=None, u_bar=None):
    """The state feedback placing ``eig(A − BK)`` at ``poles``."""
    model = command_model(sys, x_bar, u_bar)

    K = place_gain(model.A(), model.B(), poles)

    return StateFeedback(K, model.x_bar, model.u_bar)


def lqr_finite_horizon(
    sys, Q, R, S_f, horizon, *, n_samples=1001, x_bar=None, u_bar=None
):
    """The finite-horizon LQR ``u = ū − K(t) (x − x̄)``, ``K(t) = R⁻¹BᵀP(t)`` from the Riccati equation integrated back from ``P(T) = S_f``."""
    model = command_model(sys, x_bar, u_bar)
    A = model.A()
    B = model.B()
    t = np.linspace(0.0, horizon, n_samples)

    P = riccati_backward(
        lambda tk: (A, B), np.atleast_2d(Q), np.atleast_2d(R), np.atleast_2d(S_f), t
    )
    K = np.linalg.solve(np.atleast_2d(R), B.T @ P)

    return TrajectoryFeedback(t, K, model.x_bar, model.u_bar)


def lqr_trajectory(sys, trajectory, Q, R, S_f=None):
    """The LQR along a planned path ``u = u_d(t) − K(t) (x − x_d(t))``, on ``A(t), B(t)`` linearized along it.

    The terminal weight ``S_f`` defaults to the infinite-horizon ``P`` at the path's end,
    so the law past the plan is the regulator about its last point.
    """
    t = np.asarray(trajectory.t, dtype=float)
    x_d = np.asarray(trajectory.x, dtype=float).T
    u_d = np.asarray(trajectory.u, dtype=float).T
    Q = np.atleast_2d(Q)
    R = np.atleast_2d(R)

    # A(t), B(t) at the samples of the path, read linearly between them
    A_k = np.array([jacobian(sys, "f", "x", x, u) for x, u in zip(x_d, u_d)])
    rows = port_slice(sys, command_port(sys))
    B_k = np.array([jacobian(sys, "f", "u", x, u)[:, rows] for x, u in zip(x_d, u_d)])

    # P(T) = S_f, else the solution of AᵀP + PA − PBR⁻¹BᵀP + Q = 0 at the end
    if S_f is None:
        S_f = scipy.linalg.solve_continuous_are(A_k[-1], B_k[-1], Q, R)

    def AB(tk):
        return interpolated(tk, t, A_k), interpolated(tk, t, B_k)

    P = riccati_backward(AB, Q, R, np.atleast_2d(S_f), t)
    K = np.linalg.solve(R, np.transpose(B_k, (0, 2, 1)) @ P)

    return TrajectoryFeedback(t, K, x_d, u_d)


def kalman(sys, Q_n, R_n, x_bar=None, u_bar=None):
    """The steady Kalman observer ``x̂̇ = A x̂ + B u + L (y − C x̂ − D u)`` at the point (the dual of ``lqr``)."""
    model = command_model(sys, x_bar, u_bar)

    L = kalman_gain(model.A(), model.C(), np.atleast_2d(Q_n), np.atleast_2d(R_n))

    return StateObserver(model, L)


def lqg(sys, Q, R, Q_n, R_n, x_bar=None, u_bar=None):
    """The LQG compensator: the Kalman observer and the LQR gain on its estimate, one box from ``y`` to ``u``."""
    gain = lqr(sys, Q, R, x_bar, u_bar)
    observer = kalman(sys, Q_n, R_n, x_bar, u_bar)

    box = DiagramSystem()
    box.name = "LQG"
    box.add_subsystem(observer, "observer")
    box.add_subsystem(gain, "controller")
    box.add_input_port("y", dim=observer.inputs["y"].dim)
    box.connect("input", "y", "observer", "y")
    box.connect("observer", "x", "controller", "x")
    box.connect("controller", "u", "observer", "u")
    box.connect_new_output_port("controller", "u", "u")

    return box


###############################################################################
# Internal machinery
###############################################################################


def riccati_backward(AB, Q, R, S_f, t):
    """``P(t)`` on the samples ``t`` from ``−Ṗ = AᵀP + PA − PBR⁻¹BᵀP + Q``, ``P(T) = S_f``."""
    n = S_f.shape[0]
    R_inv = np.linalg.inv(R)

    def minus_dP(tk, p):
        P = p.reshape(n, n)
        A, B = AB(tk)
        dP = -(A.T @ P + P @ A - P @ B @ R_inv @ B.T @ P + Q)
        return dP.reshape(-1)

    solution = scipy.integrate.solve_ivp(
        minus_dP, (t[-1], t[0]), S_f.reshape(-1), t_eval=t[::-1], rtol=1e-9, atol=1e-11
    )
    P = solution.y.T[::-1].reshape(-1, n, n)

    return P


def interpolated(tk, t, values):
    """``values`` at ``tk``, linear between the samples ``t``, held at the ends."""
    i = int(np.clip(np.searchsorted(t, tk) - 1, 0, t.size - 2))
    s = float(np.clip((tk - t[i]) / (t[i + 1] - t[i]), 0.0, 1.0))
    return (1.0 - s) * values[i] + s * values[i + 1]
