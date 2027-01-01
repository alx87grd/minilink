"""One linear-quadratic problem, its optimal cost from the Riccati equation, every planner."""

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from minilink import (
    BoxInputSet,
    BoxSet,
    DynamicProgrammingPlanner,
    LTISystem,
    PlanningProblem,
    QuadraticCost,
    TrajectoryOptimizationPlanner,
)
from minilink.planning import LQRPlanner, MPPIPlanner

A, B = np.array([[0.0, 1.0], [-1.0, -0.3]]), np.array([[0.0], [1.0]])
Q, R, S = np.diag([2.0, 1.0]), np.array([[0.5]]), np.eye(2)
TF, X0 = 3.0, np.array([1.0, 0.0])


def optimal_cost():
    """J* = x0' P(0) x0, with -dP/dt = A'P + P A - P B R^-1 B' P + Q and P(tf) = S."""

    def backward(s, p):
        P = p.reshape(2, 2)
        return (A.T @ P + P @ A - P @ B @ np.linalg.solve(R, B.T @ P) + Q).ravel()

    P = solve_ivp(backward, (0, TF), S.ravel(), rtol=1e-11, atol=1e-11).y[:, -1]
    return X0 @ P.reshape(2, 2) @ X0


def lq_problem():
    cost = QuadraticCost(Q=Q, R=R, S=S, x_bar=np.zeros(2), u_bar=np.zeros(1))
    return PlanningProblem(
        LTISystem(A, B, np.eye(2)),
        x0=X0,
        horizon=TF,
        cost=cost,
        X=BoxSet([-3.0, -3.0], [3.0, 3.0]),
        U=BoxInputSet(BoxSet([-4.0], [4.0])),
    )


def riccati(problem, backend):
    return LQRPlanner(problem)


def value_iteration(problem, backend):
    grids = dict(x_grid=(41, 41), u_grid=(21,), dt=0.1)
    return DynamicProgrammingPlanner(problem, **grids, backend=backend)


def sampled(problem, backend):
    return MPPIPlanner(problem, dt=0.1, n_rollouts=512, n_iterations=30)


def transcribed(transcription):
    return lambda problem, backend: TrajectoryOptimizationPlanner(
        problem, transcription=transcription, n_steps=20, backend=backend
    )


@pytest.mark.parametrize(
    "planner, backend, gap",
    [
        (riccati, "numpy", 1e-3),
        (transcribed("direct_collocation"), "numpy", 1e-2),
        (transcribed("direct_collocation"), "jax", 1e-2),
        (transcribed("hermite_simpson"), "jax", 1e-3),
        (transcribed("multiple_shooting"), "jax", 1e-2),
        (transcribed("single_shooting"), "numpy", 1e-2),
        (transcribed("single_shooting"), "jax", 1e-2),
        (value_iteration, "numpy", 5e-2),
        (value_iteration, "jax", 5e-2),
        (sampled, "jax", 1e-1),
    ],
)
def test_every_planner_reaches_the_optimal_cost(planner, backend, gap):
    if backend == "jax":
        pytest.importorskip("jax")
    problem = lq_problem()
    J = problem.evaluate(planner(problem, backend).solve(), dt=0.01).mean
    assert -2e-3 < J / optimal_cost() - 1 < gap
