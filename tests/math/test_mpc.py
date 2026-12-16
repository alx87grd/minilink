"""MPC: the linear-quadratic plan against the Riccati solution, and the loops against the loop by hand."""

import numpy as np
import pytest
from scipy.linalg import expm, solve_continuous_are

from minilink import (
    LTISystem,
    PlanningProblem,
    QuadraticCost,
    TrajectoryOptimizationPlanner,
)
from minilink.control import ModelPredictiveController, PlanFollower

# The double integrator, fully measured, under Q = I, R = I
A = np.array([[0.0, 1.0], [0.0, 0.0]])
B = np.array([[0.0], [1.0]])
Q = np.eye(2)
R = np.eye(1)
X0 = np.array([1.0, 0.0])
T = 0.1  # [s] the MPC's period, and the plan's knot spacing


def lq_planner(n_steps, backend):
    """The LQ problem over 1 s, its terminal cost the Riccati solution P."""
    # AᵀP + PA − PBR⁻¹BᵀP + Q = 0
    P = solve_continuous_are(A, B, Q, R)

    plant = LTISystem(A, B)
    cost = QuadraticCost.from_system(plant, Q=Q, R=R, S=P)
    problem = PlanningProblem(plant, x0=X0, cost=cost, horizon=1.0)
    return TrajectoryOptimizationPlanner(
        problem,
        n_steps=n_steps,
        transcription="direct_collocation",
        backend=backend,
        options={"ftol": 1e-14, "maxiter": 1000},
    )


def held(h):
    """A_d, B_d of the plant under an input held for h: exp([[A, B], [0, 0]] h)."""
    M = expm(np.block([[A, B], [np.zeros((1, 3))]]) * h)
    A_d = M[:2, :2]
    B_d = M[:2, 2:]
    return A_d, B_d


def plant_after(loop, n_ticks):
    loop.subsystems["plant"].x0 = X0.copy()
    run = loop.compute_trajectory(tf=n_ticks * T, dt=T / 10)
    return run.of("plant").x[:, -1]


def first_plan(planner, x, k):
    """The plan's inputs at its knots, solved from x at the k-th tick."""
    solution = planner.solve(params={**planner.params, "x0": x, "t0": k * T})
    return solution.trajectory.u[0]


def test_the_lq_plan_costs_the_riccati_value_at_second_order(backend):
    # With S = P the finite horizon is the infinite one: J* = x₀ᵀ P x₀; the trapezoid
    # rule's error is O(h²): e(h) / e(h/2) ≈ 4
    P = solve_continuous_are(A, B, Q, R)
    J_star = X0 @ P @ X0

    e_h = lq_planner(10, backend).solve().record.J - J_star
    e_half = lq_planner(20, backend).solve().record.J - J_star

    assert e_h / e_half == pytest.approx(4.0, rel=0.1)


def test_the_sampled_loop_is_the_loop_by_hand(backend):
    # At each tick: solve from x_k, hold u_k = u*₀ over T, x_{k+1} = A_d x_k + B_d u_k
    n_ticks = 5
    planner = lq_planner(10, backend)
    A_d, B_d = held(T)

    x = X0.copy()
    for k in range(n_ticks):
        u = first_plan(planner, x, k)
        x = A_d @ x + B_d @ u[:1]

    loop = (ModelPredictiveController(planner, delay=False) % T) @ LTISystem(A, B)
    np.testing.assert_allclose(plant_after(loop, n_ticks), x, rtol=0.0, atol=1e-6)


def test_the_dual_rate_loop_reads_the_plan_between_its_knots():
    # A follower at T/2 applies the plan's piecewise-linear input: u*₀ over the first
    # half period, ½ (u*₀ + u*₁) over the second
    n_ticks = 5
    planner = lq_planner(10, "numpy")
    A_h, B_h = held(T / 2)

    x = X0.copy()
    for k in range(n_ticks):
        u = first_plan(planner, x, k)
        x = A_h @ x + B_h @ u[:1]
        x = A_h @ x + B_h @ (0.5 * (u[:1] + u[1:2]))

    mpc = ModelPredictiveController(planner, delay=False)
    computer = (mpc % T) >> (PlanFollower(planner) % (T / 2))
    loop = computer @ LTISystem(A, B)
    np.testing.assert_allclose(plant_after(loop, n_ticks), x, rtol=0.0, atol=1e-6)
