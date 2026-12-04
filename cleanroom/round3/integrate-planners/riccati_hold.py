"""Defect 7: where A(t), B(t) are held over a Riccati interval, left sample against interval mean, on one plan.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round3/integrate-planners/riccati_hold.py

Today's library only (the plan, the Jacobians, care and the exact step are today's); each rule is
swept on the plan and on the plan resampled 4, 20 and 100 times finer (linear between samples).
"""

import numpy as np

from minilink import Pendulum, PlanningProblem, QuadraticCost
from minilink.analysis.derivatives import jacobian
from minilink.analysis.riccati import care, riccati_step
from minilink.core.sets import SingletonSet
from minilink.planning import TrajectoryOptimizationPlanner

plant = Pendulum()
problem = PlanningProblem(plant, cost=QuadraticCost.from_system(plant), x0=np.zeros(2), horizon=2.0,
                          U=plant.input_box)
problem.Xf = SingletonSet(np.array([np.pi, 0.0]))
plan = TrajectoryOptimizationPlanner(problem, n_steps=40, options={"maxiter": 500}).solve().trajectory
Q, R = np.diag([10.0, 1.0]), np.eye(1)
R_inv = np.linalg.inv(R)


def gains(refine, rule):
    t = np.linspace(plan.t[0], plan.t[-1], refine * (plan.t.size - 1) + 1)
    X = np.stack([np.interp(t, plan.t, row) for row in plan.x], axis=1)
    U = np.stack([np.interp(t, plan.t, row) for row in plan.u], axis=1)
    A = np.array([jacobian(plant, "f", "x", x, u, s) for x, u, s in zip(X, U, t)])
    B = np.array([jacobian(plant, "f", "u", x, u, s) for x, u, s in zip(X, U, t)])
    S = np.empty((t.size, 2, 2))
    S[-1] = care(A[-1], B[-1], Q, R)
    for k in range(t.size - 1, 0, -1):
        if rule == "left":
            A_k, B_k = A[k - 1], B[k - 1]
        else:
            A_k, B_k = 0.5 * (A[k - 1] + A[k]), 0.5 * (B[k - 1] + B[k])
        S[k - 1] = riccati_step(A_k, B_k, Q, R_inv, S[k], t[k] - t[k - 1])
    K = R_inv @ np.swapaxes(B, 1, 2) @ S
    return K[::refine]


reference = gains(100, "mean")
for rule in ("left", "mean"):
    for refine in (1, 4, 20, 100):
        K = gains(refine, rule)
        print(f"{rule:5s} x{refine:<4d} K(0) = {np.round(K[0].ravel(), 4)}   max |K - K_ref| over the plan's knots "
              f"{np.max(np.abs(K - reference)):.4g}")
print("plan u[:8]", np.round(plan.u[0, :8], 4))
