"""State-feedback design: LQR (infinite, finite horizon, along a path), pole placement, and the LQG box."""

import numpy as np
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
    """The finite-horizon LQR ``u = ū − K(t) (x − x̄)``, ``K(t) = R⁻¹BᵀS(t)`` from the Riccati equation swept back from ``S(T) = S_f``."""
    model = command_model(sys, x_bar, u_bar)
    t = np.linspace(0.0, horizon, n_samples)
    A_k = np.broadcast_to(model.A(), (n_samples,) + model.A().shape)
    B_k = np.broadcast_to(model.B(), (n_samples,) + model.B().shape)
    R = np.atleast_2d(R)

    S = riccati_backward(A_k, B_k, np.atleast_2d(Q), R, np.atleast_2d(S_f), t)
    K = np.linalg.solve(R, model.B().T @ S)

    return TrajectoryFeedback(t, K, model.x_bar, model.u_bar)


def lqr_trajectory(sys, trajectory, Q, R, S_f=None):
    """The LQR along a planned path ``u = u_d(t) − K(t) (x − x_d(t))``, on ``A(t), B(t)`` linearized at its samples.

    The terminal weight ``S_f`` defaults to the algebraic Riccati solution at the
    path's end, so the law past the plan is the regulator about its last point.
    """
    t = np.asarray(trajectory.t, dtype=float)
    x_d = np.asarray(trajectory.x, dtype=float).T
    u_d = np.asarray(trajectory.u, dtype=float).T
    Q = np.atleast_2d(Q)
    R = np.atleast_2d(R)

    # A_k = ∂f/∂x, B_k = ∂f/∂u (the command's columns) at each sample of the path
    rows = port_slice(sys, command_port(sys))
    A_k = np.array([jacobian(sys, "f", "x", x, u) for x, u in zip(x_d, u_d)])
    B_k = np.array([jacobian(sys, "f", "u", x, u)[:, rows] for x, u in zip(x_d, u_d)])

    # S(T) = S_f, else the solution of AᵀS + SA − SBR⁻¹BᵀS + Q = 0 at the end
    if S_f is None:
        S_f = scipy.linalg.solve_continuous_are(A_k[-1], B_k[-1], Q, R)

    S = riccati_backward(A_k, B_k, Q, R, np.atleast_2d(S_f), t)
    K = np.linalg.solve(R, np.transpose(B_k, (0, 2, 1)) @ S)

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


def riccati_backward(A_k, B_k, Q, R, S_f, t):
    """``S(t_k)`` from ``−Ṡ = AᵀS + SA − SBR⁻¹BᵀS + Q``, ``S(T) = S_f``, ``A, B`` held at each interval's first sample."""
    R_inv = np.linalg.inv(R)
    S = np.empty((t.size,) + S_f.shape)
    S[-1] = S_f
    for k in range(t.size - 1, 0, -1):
        S[k - 1] = riccati_step(A_k[k - 1], B_k[k - 1], Q, R_inv, S[k], t[k] - t[k - 1])
    return S


def riccati_step(A, B, Q, R_inv, S, dt):
    """``S(t) → S(t − dt)``, exact for ``A, B`` constant over the step.

    With the co-state ``λ = S x``, ``z = [x; λ]`` follows the linear Hamiltonian
    system ``ż = H z``; ``z(t − dt) = e^{−H dt} z(t)`` carries ``S`` back with no
    integration error, cut into substeps of ``‖H‖ dt ≤ 1`` to stay well conditioned.
    """
    n = S.shape[0]
    H = np.block([[A, -B @ R_inv @ B.T], [-Q, -A.T]])
    n_sub = max(1, int(np.ceil(np.linalg.norm(H, 2) * dt)))
    E = scipy.linalg.expm(-H * dt / n_sub)

    # [X; Y] = E [I; S], S ← Y X⁻¹, symmetrized against roundoff
    for _ in range(n_sub):
        X = E[:n, :n] + E[:n, n:] @ S
        Y = E[n:, :n] + E[n:, n:] @ S
        S = np.linalg.solve(X.T, Y.T).T
        S = (S + S.T) / 2.0

    return S
