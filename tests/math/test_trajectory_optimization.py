"""Trajectory optimization: the minimum-energy transfer of a double integrator against its closed form."""

import numpy as np
import pytest

from minilink import (
    DoubleIntegrator,
    PlanningProblem,
    QuadraticCost,
    SingletonSet,
    TrajectoryOptimizationPlanner,
)

T = 2.0  # [s]
OPTIONS = {"ftol": 1e-12, "maxiter": 1000}


def minimum_energy_problem():
    """p̈ = u from rest at 0 to rest at 1 in T, min ∫ u² dt."""
    plant = DoubleIntegrator()
    cost = QuadraticCost.from_system(plant, Q=np.zeros((2, 2)), R=np.eye(1))
    return PlanningProblem(
        plant,
        x0=np.zeros(2),
        cost=cost,
        Xf=SingletonSet(np.array([1.0, 0.0])),
        horizon=T,
    )


def optimal_cost(transcription, n_steps, backend="numpy"):
    planner = TrajectoryOptimizationPlanner(
        minimum_energy_problem(),
        transcription=transcription,
        n_steps=n_steps,
        backend=backend,
        options=OPTIONS,
    )
    solution = planner.solve()
    assert solution.success
    np.testing.assert_allclose(solution.trajectory.x[:, -1], [1.0, 0.0], atol=1e-8)
    return solution.record.J


@pytest.mark.parametrize(
    "transcription", ["direct_collocation", "multiple_shooting", "single_shooting"]
)
def test_the_optimal_cost_converges_to_the_closed_form_at_second_order(
    transcription, backend
):
    # u*(t) = 6/T² − 12 t/T³, J* = ∫₀ᵀ u*² dt = 12/T³; the trapezoid rule's error is
    # O(h²): e(h) / e(h/2) ≈ 4
    J_star = 12.0 / T**3

    e_h = optimal_cost(transcription, 10, backend) - J_star
    e_half = optimal_cost(transcription, 20, backend) - J_star

    assert e_h > 0.0 and e_half > 0.0
    assert e_h / e_half == pytest.approx(4.0, rel=0.1)


def test_multiple_and_single_shooting_solve_the_same_discrete_program():
    # The same inputs held over the same intervals, the same quadrature: one optimum
    J_multiple = optimal_cost("multiple_shooting", 10)
    J_single = optimal_cost("single_shooting", 10)

    assert J_multiple == pytest.approx(J_single, rel=1e-9)
