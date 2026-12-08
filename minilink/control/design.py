"""Linear state-feedback design: a model or arrays in, a controller block out."""

import numpy as np
from scipy.signal import place_poles

from minilink.analysis.derivatives import jacobian
from minilink.analysis.linearization import design_model, require_continuous_model
from minilink.analysis.riccati import (
    care,
    hamiltonian_matrix,
    require_weight,
    riccati_map,
    riccati_step,
    riccati_transition,
    substeps,
)
from minilink.analysis.structural import controllability_matrix, rank
from minilink.control.state import (
    StateFeedback,
    TimeVaryingFeedback,
    TrajectoryFeedback,
)
from minilink.core.diagram import DiagramSystem
from minilink.dynamics.abstraction.state_space import design_point, require_arrays

###############################################################################
# Public API
###############################################################################


def lqr_gain(A, B, Q, R):
    """Return the optimal feedback gain ``K`` of the law ``u = -K x`` minimizing ``∫ xᵀQx + uᵀRu dt``."""
    require_arrays(A=A, B=B)
    A = np.asarray(A, dtype=float)
    B = np.atleast_2d(np.asarray(B, dtype=float))
    Q = np.asarray(Q, dtype=float)
    R = np.atleast_2d(np.asarray(R, dtype=float))
    require_weight(Q, A.shape[0], "Q", "n")
    require_weight(R, B.shape[1], "R", "m")

    # Aᵀ P + P A − P B R⁻¹ Bᵀ P + Q = 0
    P = care(A, B, Q, R)

    # K = R⁻¹ Bᵀ P
    K = np.linalg.solve(R, B.T @ P)

    return K


def place_gain(A, B, poles):
    """Return the gain ``K`` of the law ``u = -K x`` that puts the eigenvalues of ``A − B K`` at ``poles``."""
    require_arrays(A=A, B=B)
    A = np.asarray(A, dtype=float)
    B = np.atleast_2d(np.asarray(B, dtype=float))

    n, m = B.shape
    poles = requested_poles(poles, n)

    # 𝒞 = [B, AB, …, Aⁿ⁻¹B]: every pole can be moved only when rank 𝒞 = n
    ctrb = controllability_matrix(A, B)
    require_controllable(ctrb, n)

    if m == 1:
        # φ(s) = ∏ (s − pᵢ) = sⁿ + a₁ sⁿ⁻¹ + … + aₙ
        a = np.real(np.poly(poles))

        # φ(A) = Aⁿ + a₁ Aⁿ⁻¹ + … + aₙ I   (Horner)
        phi_A = np.zeros((n, n))
        for a_k in a:
            phi_A = phi_A @ A + a_k * np.eye(n)

        # Ackermann: K = [0 … 0 1] 𝒞⁻¹ φ(A)
        e_n = np.eye(n)[-1]
        K = np.linalg.solve(ctrb.T, e_n)[np.newaxis, :] @ phi_A
    else:
        # Several inputs: many K place these poles; take the robust one (Kautz–Nichols–Van Dooren)
        K = robust_gain(A, B, poles)

    require_placed(A, B, K, poles)

    return K


def lqr(
    sys, Q, R, *, x_bar=None, u_bar=None, t=0.0, params=None, method="auto", eps=None
):
    """Design an LQR on ``sys`` and return a ``StateFeedback``.

    ``sys`` is a linear model (a ``LinearizedSystem``, used as is with the
    operating point it carries, or an ``LTISystem``, about the origin) or any
    plant, linearized first about its command port at ``(x_bar, u_bar)``, the
    nominal state and inputs when omitted. The block implements
    ``u = u_bar - K (x - r)`` with ``r`` defaulting to ``x_bar``, the operating
    point of the model; wire the plant state into its ``x`` port. On arrays
    the gain is :func:`lqr_gain`, and the model ``LTISystem(A, B)``.
    Only the command port enters ``B`` (``u``, else the one input that is not a
    disturbance ``d`` or a noise ``n``); every other input is held at its
    nominal value.

    Parameters
    ----------
    sys : System
        The linear model or the plant.
    Q, R : array-like
        State and input weights of ``∫ xᵀQx + uᵀRu dt``.
    x_bar, u_bar : array-like, optional
        Operating point to linearize a plant about, the nominal by default; a
        linear model is read about its own unless one is given.
    t, params, method, eps : optional
        Linearization time, parameter set, differentiation backend and
        central-difference step, as in :func:`~minilink.analysis.linearize`.
    """
    model = design_model(sys, x_bar, u_bar, t, params, method=method, eps=eps)
    require_continuous_model(model, "lqr")
    A = model.A()
    B = model.B()
    x_bar, u_bar, _ = design_point(model)

    K = lqr_gain(A, B, Q, R)

    return StateFeedback(K, x_bar=x_bar, u_bar=u_bar)


def place(
    sys, poles, *, x_bar=None, u_bar=None, t=0.0, params=None, method="auto", eps=None
):
    """Place the closed-loop poles of ``sys`` and return a ``StateFeedback``.

    ``sys`` is a linear model or any plant, linearized first about its command
    port at ``(x_bar, u_bar)``, as in :func:`lqr`, with ``poles`` (``n`` of
    them, complex ones in conjugate pairs) in place of ``Q, R``. The block
    implements ``u = u_bar - K (x - r)`` with ``r`` defaulting to ``x_bar``. On
    arrays the gain is :func:`place_gain`.
    """
    model = design_model(sys, x_bar, u_bar, t, params, method=method, eps=eps)
    A = model.A()
    B = model.B()
    x_bar, u_bar, _ = design_point(model)

    K = place_gain(A, B, poles)

    return StateFeedback(K, x_bar=x_bar, u_bar=u_bar)


def lqg(
    sys,
    Q,
    R,
    Q_n,
    R_n,
    *,
    x_bar=None,
    u_bar=None,
    t=0.0,
    params=None,
    method="auto",
    eps=None,
):
    """Design an LQG compensator on ``sys``, an LQR gain on a Kalman estimate, and return it as one controller box.

    ``sys`` is a linear model or any plant measured through ``y``, as in
    :func:`~minilink.estimation.design.kalman`. ``Q, R`` are the LQR
    weights, ``Q_n, R_n`` the process and measurement noise intensities of
    :func:`~minilink.estimation.design.kalman`. The box holds the
    :class:`~minilink.estimation.observer.StateObserver` under ``observer`` and
    the :class:`~minilink.control.state.StateFeedback` under ``gain``,
    the estimate wired into the gain and the command back into the observer,
    with ``r``, ``y`` -> ``u`` on its edge: ``box @ plant`` closes the loop, and
    the closed-loop poles are the gain's and the observer's together (the
    separation principle).
    """
    # A real cycle: estimation.design imports place_gain from this module
    from minilink.estimation.design import kalman

    model = design_model(
        sys, x_bar, u_bar, t, params, method=method, eps=eps, measured=True
    )

    gain = lqr(model, Q, R)
    observer = kalman(model, Q_n, R_n)

    # The estimate feeds the gain, the command feeds the observer; r, y in and u out
    box = DiagramSystem()
    box.name = "LQG Controller"
    box.add_subsystem(observer, "observer")
    box.add_subsystem(gain, "gain")
    box.connect("observer", "x", "gain", "x")
    box.connect("gain", "u", "observer", "u")
    box.expose("r", "y", "u")

    return box


def lqr_gain_schedule(A, B, Q, R, S_f, horizon, *, n_samples=1001):
    """Return ``(t, K, S)``: the finite-horizon gain ``K(t)`` of the law ``u = -K(t) x`` and the Riccati matrix ``S(t)``.

    ``S`` is swept backward from the terminal weight ``S(T) = S_f``, exactly on
    a uniform grid, through the Hamiltonian system of the co-state
    (:func:`~minilink.analysis.riccati.riccati_step`): no integration error, no
    stiffness, and ``S`` stays symmetric. ``t`` holds ``n_samples`` samples from
    ``0`` to ``T = horizon``; ``K`` has shape ``(n_samples, m, n)`` and ``S`` shape
    ``(n_samples, n, n)``. ``S_f`` is the boundary condition ``S(T) = S_f`` of the
    Riccati equation, the cost's terminal weight ``S``.
    """
    require_arrays(A=A, B=B)
    A = np.asarray(A, dtype=float)
    B = np.atleast_2d(np.asarray(B, dtype=float))
    Q = np.asarray(Q, dtype=float)
    R = np.atleast_2d(np.asarray(R, dtype=float))
    S_f = np.asarray(S_f, dtype=float)
    n = A.shape[0]
    n_samples = int(n_samples)

    require_horizon(n_samples, horizon)

    R_inv = np.linalg.inv(R)
    t = np.linspace(0.0, float(horizon), n_samples)
    dt = float(horizon) / (n_samples - 1)

    # −dS/dt = S A + Aᵀ S − S B R⁻¹ Bᵀ S + Q, swept backward from S(T) = S_f; the
    # dynamics are constant, so one transition over a substep serves the whole sweep
    H = hamiltonian_matrix(A, B, Q, R_inv)
    n_sub = substeps(H, dt)
    E = riccati_transition(A, B, Q, R_inv, dt / n_sub)

    S = np.empty((n_samples, n, n))
    S[-1] = S_f
    for k in range(n_samples - 1, 0, -1):
        S_k = S[k]
        for _ in range(n_sub):
            S_k = riccati_map(E, S_k)
        S[k - 1] = S_k

    # K(t) = R⁻¹ Bᵀ S(t)
    K = R_inv @ B.T @ S

    return t, K, S


def lqr_finite_horizon(
    sys,
    Q,
    R,
    S_f,
    horizon,
    *,
    n_samples=1001,
    after="hold",
    x_bar=None,
    u_bar=None,
    t=0.0,
    params=None,
    method="auto",
    eps=None,
):
    """Design a finite-horizon LQR on ``sys`` and return a ``TimeVaryingFeedback``.

    ``sys`` is a linear model or any plant, as in :func:`lqr`. The block
    implements ``u = u_bar - K(t) (x - r)`` with
    ``K(t)`` from :func:`lqr_gain_schedule`, minimizing
    ``∫₀^T xᵀQx + uᵀRu dt + x(T)ᵀ S_f x(T)``, ``T = horizon``, for the linear
    model. Past the horizon the block keeps ``K(T)`` (``after="hold"``) or switches to the
    infinite-horizon gain of :func:`lqr_gain` (``after="stationary"``). ``S_f`` is
    the boundary condition ``S(T) = S_f`` of the Riccati equation, the cost's
    terminal weight ``S``.
    """
    require_after(after)

    model = design_model(sys, x_bar, u_bar, t, params, method=method, eps=eps)
    require_continuous_model(model, "lqr_finite_horizon")
    A = model.A()
    B = model.B()
    x_bar, u_bar, _ = design_point(model)

    t_schedule, K, _ = lqr_gain_schedule(A, B, Q, R, S_f, horizon, n_samples=n_samples)

    # Past the horizon: K(T) held, or the stationary gain
    K_after = lqr_gain(A, B, Q, R) if after == "stationary" else None

    return TimeVaryingFeedback(t_schedule, K, x_bar=x_bar, u_bar=u_bar, K_after=K_after)


def lqr_trajectory(
    sys, trajectory, Q, R, S_f=None, *, params=None, method="auto", eps=None
):
    """Design an LQR along a reference trajectory and return a ``TrajectoryFeedback``.

    ``sys`` is linearized at every sample ``(x_d(t_k), u_d(t_k))`` of
    ``trajectory``, and the Riccati differential equation of the error
    ``x - x_d`` is swept backward along the samples, the dynamics frozen on
    each interval at its mean and each interval exact, as in
    :func:`lqr_gain_schedule`. The gains give the law
    ``u = u_d(t) - K(t) (x - x_d(t))``. ``S_f``
    defaults to the algebraic Riccati solution at the final sample, so the
    gain held past the horizon is the stationary LQR of the end point.

    Parameters
    ----------
    sys : System
        Plant to stabilize.
    trajectory : Trajectory
        Reference ``(t, x_d, u_d)``, ``N`` samples at increasing times.
    Q, R : array-like
        LQR weights on the tracking error and on the input deviation.
    S_f : array-like, optional
        The boundary condition ``S(T) = S_f`` of the Riccati equation, the cost's
        terminal weight ``S``; default the stationary solution at the end.
    params : dict, optional
        Parameter dict forwarded to ``sys.f``.
    method : {"auto", "fd", "jax"}, optional
        Differentiation backend, see :func:`~minilink.analysis.derivatives.jacobian`.
    eps : float, optional
        Central-difference step. Given, the derivative is taken by central
        differences of this step on any backend; ``None``: exact under JAX,
        central differences of ``1e-6`` otherwise.
    """
    require_continuous_model(sys, "lqr_trajectory")

    t = np.asarray(trajectory.t, dtype=float).reshape(-1)
    X = np.asarray(trajectory.x, dtype=float).T
    U = np.asarray(trajectory.u, dtype=float).T
    Q = np.asarray(Q, dtype=float)
    R = np.atleast_2d(np.asarray(R, dtype=float))

    N, n = X.shape
    m = U.shape[1]
    R_inv = np.linalg.inv(R)

    # A_k = ∂f/∂x and B_k = ∂f/∂u at every sample of the reference
    A = np.empty((N, n, n))
    B = np.empty((N, n, m))
    for k in range(N):
        A[k] = jacobian(sys, "f", "x", X[k], U[k], t[k], params, method=method, eps=eps)
        B[k] = jacobian(sys, "f", "u", X[k], U[k], t[k], params, method=method, eps=eps)

    # −dS/dt = S A + Aᵀ S − S B R⁻¹ Bᵀ S + Q, swept backward from S(t_f) = S_f with the
    # dynamics frozen on each interval at its mean, Ā = (A_{k−1} + A_k)/2, B̄ likewise
    S = np.empty((N, n, n))
    S[-1] = care(A[-1], B[-1], Q, R) if S_f is None else S_f
    for k in range(N - 1, 0, -1):
        A_mean = 0.5 * (A[k - 1] + A[k])
        B_mean = 0.5 * (B[k - 1] + B[k])
        S[k - 1] = riccati_step(A_mean, B_mean, Q, R_inv, S[k], t[k] - t[k - 1])

    # K_k = R⁻¹ B_kᵀ S_k
    K = R_inv @ np.swapaxes(B, 1, 2) @ S

    return TrajectoryFeedback(trajectory, K)


###############################################################################
# Internal machinery
###############################################################################


def requested_poles(poles, n):
    """The requested poles as a complex array: exactly ``n``, complex ones in conjugate pairs."""
    poles = np.atleast_1d(np.asarray(poles, dtype=complex))
    if poles.shape != (n,):
        raise ValueError(f"place: {n} poles needed for {n} states, got {poles.size}.")
    if not np.allclose(np.sort_complex(poles), np.sort_complex(poles.conj())):
        raise ValueError(
            "place: complex poles must come in conjugate pairs (a real gain K "
            f"gives a real characteristic polynomial), got {poles}."
        )
    return poles


def require_controllable(ctrb, n):
    """Refuse an uncontrollable pair, naming the rank of the controllability matrix."""
    r = rank(ctrb)
    if r < n:
        raise ValueError(
            f"place: (A, B) is not controllable (rank 𝒞 = {r} < n = {n}): only the "
            "controllable modes can be moved."
        )


def robust_gain(A, B, poles):
    """``scipy.signal.place_poles``, its multiplicity limit said in plain words."""
    try:
        return place_poles(A, B, poles).gain_matrix
    except ValueError as error:
        raise ValueError(
            f"place: with {B.shape[1]} inputs a pole can be repeated at most "
            f"{np.linalg.matrix_rank(B)} times; spread the repeated poles ({error})."
        ) from error


def require_placed(A, B, K, poles):
    """Check ``det(sI − (A − B K)) = ∏ (s − pᵢ)``; a badly conditioned design fails loudly.

    The characteristic polynomials are compared, not the eigenvalues: a repeated
    pole is computed only to about the cube root of machine precision, while its
    polynomial stays exact.
    """
    placed = np.real(np.poly(A - B @ K))
    requested = np.real(np.poly(poles))
    if not np.allclose(
        placed, requested, rtol=1e-6, atol=1e-9 * np.max(np.abs(requested))
    ):
        raise ValueError(
            f"place: the closed loop landed at {np.linalg.eigvals(A - B @ K)}, not at "
            f"the requested {poles}; the design is badly conditioned."
        )


def require_horizon(n_samples, horizon):
    """Refuse a schedule without a positive horizon or without two samples."""
    if n_samples < 2 or horizon <= 0.0:
        raise ValueError("lqr_gain_schedule needs horizon > 0 and n_samples >= 2")


def require_after(after):
    """Refuse an unknown rule for the gain past the horizon."""
    if after not in ("hold", "stationary"):
        raise ValueError("after must be 'hold' or 'stationary'")


if __name__ == "__main__":
    from minilink.dynamics.catalog.pendulum.cartpole import CartPole

    plant = CartPole()
    x_bar = np.array([0.0, np.pi, 0.0, 0.0])  # pole inverted, cart at origin

    controller = lqr(
        plant, Q=np.diag([1.0, 10.0, 1.0, 1.0]), R=np.array([[0.1]]), x_bar=x_bar
    )
    print("LQR gain K =\n", np.round(controller.params["K"], 4))

    diagram = controller @ plant
    plant.x0 = np.array([-1.0, np.pi + 0.3, 0.0, 0.0])
    diagram.compute_trajectory(tf=8.0)
    diagram.plot_trajectory()
    diagram.animate()
