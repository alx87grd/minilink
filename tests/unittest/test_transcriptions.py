"""The three transcriptions: one program on NumPy and JAX, and their agreement."""

import numpy as np
import pytest

from minilink.core.backends import array_module
from minilink.core.costs import QuadraticCost
from minilink.core.sets import InputSet
from minilink.dynamics.catalog.equations.integrators import DoubleIntegrator
from minilink.planning.problems import PlanningProblem
from minilink.planning.trajectory_optimization.planner import (
    TrajectoryOptimizationPlanner,
)


class PowerLimit(InputSet):
    """The power ``P = k u ẋ`` bounded, ``P ≤ P_max``: a set of the input and the state."""

    def margin(self, u, x=None, t=0.0, params=None):
        xp = array_module(u, x)

        k = 2.0
        P_max = 5.0

        # P_max − k u v ≥ 0
        margin = xp.reshape(P_max - k * u[0] * x[1], (1,))

        return margin


def power_limited_cart():
    """A cart ``ẍ = u`` from rest toward ``x̄ = 2``, its power bounded, no state set."""
    plant = DoubleIntegrator()
    cost = QuadraticCost.from_system(
        plant, x_bar=np.array([2.0, 0.0]), Q=np.eye(2), R=0.1 * np.eye(1)
    )
    problem = PlanningProblem(
        plant, x0=np.zeros(2), cost=cost, U=PowerLimit(), horizon=2.0
    )

    return problem


def test_numpy_single_shooting_solves_a_problem_without_a_state_set():
    """The whole state space constrains nothing: no row of infinite margins, so SLSQP moves off u = 0."""
    problem = power_limited_cart()

    solution = TrajectoryOptimizationPlanner(
        problem, n_steps=10, transcription="single_shooting", backend="numpy"
    ).solve()

    record = solution.record
    assert record.optimizer_success
    assert record.success
    assert record.J < 6.0  # the plan at u = 0 costs 8.0
    assert np.max(np.abs(solution.trajectory.u)) > 1.0


@pytest.mark.parametrize(
    "transcription", ["direct_collocation", "multiple_shooting", "single_shooting"]
)
def test_numpy_and_jax_build_one_program(transcription):
    """Each transcription solves to the same plan on NumPy and on JAX."""
    pytest.importorskip("jax")
    problem = power_limited_cart()

    solutions = {
        backend: TrajectoryOptimizationPlanner(
            problem, n_steps=10, transcription=transcription, backend=backend
        ).solve()
        for backend in ("numpy", "jax")
    }

    numpy_record = solutions["numpy"].record
    jax_record = solutions["jax"].record
    assert numpy_record.success and jax_record.success
    assert numpy_record.J == pytest.approx(jax_record.J, rel=1e-6)
    np.testing.assert_allclose(
        solutions["numpy"].trajectory.u, solutions["jax"].trajectory.u, atol=1e-4
    )
