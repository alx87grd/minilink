"""State estimation, from scratch: the observer block, its two designs, and the discrete filter's slot.

The continuous observer (GRO501, the robotics notes) runs a copy of the linear model about its
operating point and corrects it by the innovation::

    ŷ   = ȳ + C (x̂ − x̄) + D (u − ū)
    dx̂  = dx̄ + A (x̂ − x̄) + B (u − ū) + L (y − ŷ)

so the error ``e = x − x̂`` follows ``de = (A − L C) e``. The gain is the dual of a
state-feedback gain: ``L = place_gain(Aᵀ, Cᵀ, poles)ᵀ`` (Luenberger) or
``L = P Cᵀ R_n⁻¹`` with ``P`` the filter Riccati solution (Kalman–Bucy).

The discrete filter (the GRO860 notes, chapter LQG, in their notation ``Σ_w``, ``Σ_v``)::

    prediction  x̂⁻_{k+1} = A x̂_k + B u_k
    correction  x̂_k      = x̂⁻_k + L (y_k − C x̂⁻_k)
    gain        L = Σ⁻ Cᵀ (C Σ⁻ Cᵀ + Σ_v)⁻¹,  Σ⁻ the fixed point of
                Σ⁻ = A (Σ⁻ − Σ⁻ Cᵀ (C Σ⁻ Cᵀ + Σ_v)⁻¹ C Σ⁻) Aᵀ + Σ_w

is a step system whose state is the prior ``x̂⁻`` and whose output is the corrected
``x̂``: it reads ``y_k`` with feedthrough and ``u_k`` without, so a gain closes on it.
It is written here only to check that the slot holds; it is not proposed as surface.
"""

from __future__ import annotations

import re

import numpy as np
import scipy.linalg

from minilink.analysis.linearization import design_model
from minilink.analysis.riccati import care
from minilink.analysis.structural import observability_matrix, rank
from minilink.control.design import place_gain
from minilink.core.discrete.step_system import StepSystem
from minilink.core.system import DynamicSystem, fastest_time_constant
from minilink.dynamics.abstraction.state_space import ConstantMatrices, design_point

###############################################################################
# Gains on arrays: the duals of place_gain and lqr_gain
###############################################################################


def luenberger_gain(A, C, poles):
    """``L`` with ``eig(A − L C) = poles``: the placement on the dual pair ``(Aᵀ, Cᵀ)``, transposed."""
    A, C = np.asarray(A, dtype=float), np.atleast_2d(np.asarray(C, dtype=float))
    r = rank(observability_matrix(A, C))
    if r < A.shape[0]:
        raise ValueError(f"luenberger: (A, C) is not observable (rank 𝒪 = {r} < n = {A.shape[0]})")
    return place_gain(A.T, C.T, poles).T


def kalman_gain(A, C, Q_n, R_n):
    """``L = P Cᵀ R_n⁻¹``, with ``A P + P Aᵀ − P Cᵀ R_n⁻¹ C P + Q_n = 0`` (the control equation on ``(Aᵀ, Cᵀ)``)."""
    A, C = np.asarray(A, dtype=float), np.atleast_2d(np.asarray(C, dtype=float))
    R_n = np.atleast_2d(np.asarray(R_n, dtype=float))
    P = care(A.T, C.T, np.asarray(Q_n, dtype=float), R_n)
    return np.linalg.solve(R_n, C @ P).T


###############################################################################
# The observer block
###############################################################################


class StateObserver(DynamicSystem):
    """``dx̂ = dx̄ + A (x̂ − x̄) + B (u − ū) + L (y − ŷ)``: ``u``, ``y`` in, the estimate ``x`` out."""

    def __init__(self, model, L):
        if not isinstance(model, ConstantMatrices) or isinstance(model, StepSystem):
            raise TypeError("StateObserver(model, L) runs a continuous linear model: LTISystem(A, B, C, D) or linearize(plant, x_bar)")
        A, B, C, D = (np.atleast_2d(np.asarray(M(), dtype=float)) for M in (model.A, model.B, model.C, model.D))
        L = np.atleast_2d(np.asarray(L, dtype=float))
        (n, m), p = B.shape, C.shape[0]
        if L.shape != (n, p):
            raise ValueError(f"L must be ({n}, {p}): one row per state, one column per output, got {L.shape}")
        x_bar, u_bar, y_bar = (np.asarray(v, dtype=float).reshape(-1) for v in design_point(model))

        super().__init__(n)
        self.id = "observer"
        self.params = {
            "A": A, "B": B, "C": C, "D": D, "L": L,
            "x_bar": x_bar, "u_bar": u_bar, "y_bar": y_bar,
            "dx_bar": np.asarray(model.f(x_bar, u_bar), dtype=float).reshape(-1),
        }
        self.state.labels = [hat(label) for label in model.state.labels]
        self.state.nominal_value = x_bar.copy()
        self.x0 = x_bar.copy()
        self.add_input_port("u", dim=m, nominal_value=u_bar)
        self.add_input_port("y", dim=p, nominal_value=y_bar)
        self.add_output_port("x", dim=n, function=self.estimate, dependencies=(), labels=self.state.labels)

    @property
    def poles(self):
        """``eig(A − L C)``, the poles of the estimation error."""
        P = self.params
        return np.linalg.eigvals(P["A"] - P["L"] @ P["C"])

    @property
    def solver_info(self) -> dict:
        return {**self.own_solver_info, "smallest_time_constant": fastest_time_constant(self.poles)}

    @solver_info.setter
    def solver_info(self, value: dict):
        self.own_solver_info = dict(value)

    def f(self, x, u, t=0, params=None):
        params = self.params if params is None else params
        A, B, C, D, L = (params[k] for k in "ABCDL")
        x_bar, u_bar, y_bar, dx_bar = params["x_bar"], params["u_bar"], params["y_bar"], params["dx_bar"]
        m = B.shape[1]
        x_hat, u_in, y = x, u[:m], u[m:]

        # The predicted output ŷ, then the model corrected by the innovation y − ŷ
        y_hat = y_bar + C @ (x_hat - x_bar) + D @ (u_in - u_bar)
        dx_hat = dx_bar + A @ (x_hat - x_bar) + B @ (u_in - u_bar) + L @ (y - y_hat)

        return dx_hat

    def estimate(self, x, u, t=0, params=None):
        return x

    def __str__(self):
        L = np.array2string(self.params["L"], precision=4, suppress_small=True, prefix="  L = ")
        poles = ", ".join(f"{pole:.3g}" for pole in np.round(self.poles, 4))
        return f"{super().__str__()}\n  L = {L}\n  poles of A − L C: {poles}"


def hat(label):
    """``θ`` -> ``θ̂``, ``x[0]`` -> ``x̂[0]``, ``theta`` -> ``theta_hat``."""
    component = re.fullmatch(r"(.)\[(\d+)\]", label)
    if component:
        return f"{component[1]}̂[{component[2]}]"
    return f"{label}̂" if len(label) == 1 else f"{label}_hat"


###############################################################################
# The designs: a model or a plant in, an observer out
###############################################################################


def luenberger(sys, poles, *, x_bar=None, u_bar=None, t=0.0, params=None, method="auto", eps=1e-6):
    """An observer for ``sys`` (a linear model, or a plant linearized at ``(x_bar, u_bar)``) with error poles at ``poles``."""
    model = design_model(sys, x_bar, u_bar, t, params, method=method, eps=eps, measured=True)
    observer = StateObserver(model, luenberger_gain(model.A(), model.C(), poles))
    observer.name = "Luenberger Observer"
    return observer


def kalman(sys, Q_n, R_n, *, x_bar=None, u_bar=None, t=0.0, params=None, method="auto", eps=1e-6):
    """The stationary Kalman–Bucy filter for ``sys``, process noise ``Q_n`` (n × n), measurement noise ``R_n`` (p × p)."""
    model = design_model(sys, x_bar, u_bar, t, params, method=method, eps=eps, measured=True)
    observer = StateObserver(model, kalman_gain(model.A(), model.C(), Q_n, R_n))
    observer.name = "Kalman Filter"
    return observer


###############################################################################
# The slot check: the discrete filter of the GRO860 notes
###############################################################################


def discrete_kalman_gain(A, C, Sigma_w, Sigma_v):
    """``(L, Σ⁻)``: the steady prior covariance (the discrete Riccati equation on ``(Aᵀ, Cᵀ)``) and its gain."""
    Sigma_prior = scipy.linalg.solve_discrete_are(A.T, C.T, Sigma_w, Sigma_v)

    # L = Σ⁻ Cᵀ (C Σ⁻ Cᵀ + Σ_v)⁻¹
    L = Sigma_prior @ C.T @ np.linalg.inv(C @ Sigma_prior @ C.T + Sigma_v)

    return L, Sigma_prior


class DiscreteKalmanFilter(StepSystem):
    """``x̂⁻_{k+1} = A x̂_k + B u_k`` with ``x̂_k = x̂⁻_k + L (y_k − C x̂⁻_k)``; state ``x̂⁻``, output ``x̂``."""

    def __init__(self, A, B, C, Sigma_w, Sigma_v):
        A, B, C = (np.atleast_2d(np.asarray(M, dtype=float)) for M in (A, B, C))
        L, _ = discrete_kalman_gain(A, C, np.asarray(Sigma_w, float), np.atleast_2d(np.asarray(Sigma_v, float)))
        (n, m), p = B.shape, C.shape[0]
        super().__init__(n)
        self.id = "observer"
        self.params = {"A": A, "B": B, "C": C, "L": L}
        self.add_input_port("u", dim=m)
        self.add_input_port("y", dim=p)
        self.add_output_port("x", dim=n, function=self.estimate, dependencies=("y",))

    def estimate(self, x, u, k=0, params=None):
        """The correction ``x̂_k = x̂⁻_k + L (y_k − C x̂⁻_k)``."""
        params = self.params if params is None else params
        C, L = params["C"], params["L"]
        m = params["B"].shape[1]
        x_prior, y = x, u[m:]

        x_post = x_prior + L @ (y - C @ x_prior)

        return x_post

    def step(self, x, u, k=0, params=None):
        """The prediction ``x̂⁻_{k+1} = A x̂_k + B u_k`` from the corrected estimate."""
        params = self.params if params is None else params
        A, B = params["A"], params["B"]
        m = B.shape[1]
        x_post, u_in = self.estimate(x, u, k, params), u[:m]

        x_prior_next = A @ x_post + B @ u_in

        return x_prior_next
