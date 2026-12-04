"""LQR as a planner: dynamic programming solved in closed form on the problem's linearization.

The planners prototype (round 1): an adapter over control's Riccati functions, its knots dropped
(round 2, planners 7). The gain of a finite horizon is control's one sweep (``lqr_gain_schedule``).
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from integrated.control.feedback import lqr_finite_horizon
from minilink.control.design import care, design_model, lqr, lqr_gain_schedule
from minilink.core.fields import QuadraticField
from minilink.planning.planner import Planner
from minilink.planning.results import PlanningSolution

###############################################################################
# Public API
###############################################################################


@dataclass(frozen=True, kw_only=True)
class RiccatiRecord:
    """The linear-quadratic design: the gain ``K``, the Riccati matrix ``P``, the closed-loop poles."""

    K: np.ndarray
    P: np.ndarray
    poles: np.ndarray
    horizon: float
    solve_time_s: float

    @property
    def success(self) -> bool:
        return bool(np.all(np.real(self.poles) < 0.0))

    def __str__(self):
        kind = (
            "infinite horizon"
            if np.isinf(self.horizon)
            else f"horizon {self.horizon:g} s"
        )
        state = "stable" if self.success else "unstable"
        return f"LQR ({kind}): closed loop {state}, poles {np.round(self.poles, 3)}, {self.solve_time_s:.3f} s"


class LQRPlanner(Planner):
    """
    The linear-quadratic regulator of a problem with a ``QuadraticCost``.

    ``(A, B)`` is the plant linearized at the cost's ``(x̄, ū)``, ``(Q, R, S)``
    the cost's weights: the algebraic Riccati equation on an infinite
    horizon, the differential one swept back from ``S(T) = S`` on a finite one.
    """

    def solve(self, *, verbose=False) -> PlanningSolution:
        problem = self.problem
        cost = problem.cost
        T = np.inf if problem.horizon is None else float(problem.horizon)
        start = time.perf_counter()

        Q = cost.params["Q"]
        R = cost.params["R"]
        S = cost.params["S"]
        x_bar = cost.params["x_bar"]
        u_bar = cost.params["u_bar"]

        model = design_model(problem.sys, x_bar=x_bar, u_bar=u_bar)
        A = model.A()
        B = model.B()

        # Infinite horizon: 0 = AᵀP + PA − PBR⁻¹BᵀP + Q, u = ū − K (x − x̄)
        if np.isinf(T):
            controller = lqr(problem.sys, Q, R, x_bar=x_bar, u_bar=u_bar)
            P = care(A, B, Q, R)
            K = np.linalg.solve(R, B.T @ P)
            cost_to_go = QuadraticField(x_bar, P)

        # Finite horizon: −Ṡ = AᵀS + SA − SBR⁻¹BᵀS + Q, S(T) = S
        else:
            controller = lqr_finite_horizon(
                problem.sys, Q, R, S, T, x_bar=x_bar, u_bar=u_bar
            )
            t, K_t, S_t = lqr_gain_schedule(A, B, Q, R, S, T)
            K = K_t[0]
            P = S_t[0]
            cost_to_go = QuadraticField(x_bar, S_t, t=problem.t0 + t)

        poles = np.linalg.eigvals(A - B @ K)
        record = RiccatiRecord(
            K=K, P=P, poles=poles, horizon=T, solve_time_s=time.perf_counter() - start
        )
        if verbose:
            print(record)

        self.last_solution = PlanningSolution(
            problem=problem, controller=controller, record=record, cost_to_go=cost_to_go
        )
        return self.last_solution
