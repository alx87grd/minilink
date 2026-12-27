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


def free_end_swing_up():
    """The pendulum toward upright on a bounded torque, no terminal set: a free end."""
    from minilink import Pendulum

    plant = Pendulum()
    cost = QuadraticCost.from_system(
        plant, x_bar=np.array([np.pi, 0.0]), Q=np.eye(2), R=0.1 * np.eye(1)
    )
    problem = PlanningProblem(
        plant, x0=np.zeros(2), cost=cost, U=plant.input_box, horizon=3.0
    )

    return problem


def plan_cost(problem, transcription, n_steps):
    """``J*`` of one JAX solve, its plan feasible."""
    solution = TrajectoryOptimizationPlanner(
        problem, n_steps=n_steps, transcription=transcription, backend="jax"
    ).solve()
    assert solution.record.success

    return solution.record.J


@pytest.mark.parametrize(
    "transcription", ["direct_collocation", "multiple_shooting", "single_shooting"]
)
@pytest.mark.parametrize("backend", ["numpy", "jax"])
def test_a_plan_is_returned_as_numpy_arrays(transcription, backend):
    """The trajectory handed back is on the host: its samples and its signals, on either backend."""
    if backend == "jax":
        pytest.importorskip("jax")
    problem = free_end_swing_up()

    planner = TrajectoryOptimizationPlanner(
        problem, n_steps=5, transcription=transcription, backend=backend
    )
    plan = planner.solve().trajectory

    for samples in (plan.t, plan.x, plan.u, *plan.signals.values()):
        assert type(samples) is np.ndarray


def test_multiple_shooting_equals_single_shooting_on_a_free_end():
    """One RK4 step per interval on both: with no terminal set the two programs share their optimum."""
    pytest.importorskip("jax")
    problem = free_end_swing_up()

    J_multiple = plan_cost(problem, "multiple_shooting", 20)
    J_single = plan_cost(problem, "single_shooting", 20)

    assert J_multiple == pytest.approx(J_single, rel=1e-5)


def test_the_three_transcriptions_converge_to_one_cost():
    """The gap between the three costs shrinks as N doubles: the trapezoid's O(h²) against RK4."""
    pytest.importorskip("jax")
    problem = free_end_swing_up()
    transcriptions = ("direct_collocation", "multiple_shooting", "single_shooting")

    gaps = []
    for n_steps in (10, 20, 40):
        costs = [plan_cost(problem, name, n_steps) for name in transcriptions]
        gaps.append(max(costs) - min(costs))

    # gap(2N) ≤ gap(N) / 3: about the factor 4 of a second-order rule
    assert gaps[1] <= gaps[0] / 3.0
    assert gaps[2] <= gaps[1] / 3.0
    assert gaps[2] < 1e-4 * min(costs)


@pytest.mark.parametrize("backend", ["numpy", "jax"])
@pytest.mark.parametrize(
    "transcription", ["direct_collocation", "multiple_shooting", "single_shooting"]
)
def test_success_is_the_plans_feasibility_not_the_solvers_flag(transcription, backend):
    """A solver stopped short at an infeasible point reads failed, at a feasible one success, its flag beside it."""
    if backend == "jax":
        pytest.importorskip("jax")
    plant = DoubleIntegrator()
    plant.inputs["u"].lower = np.array([-1.0])
    plant.inputs["u"].upper = np.array([1.0])
    cost = QuadraticCost.from_system(plant)

    def record_of(problem, **options):
        return (
            TrajectoryOptimizationPlanner(
                problem,
                n_steps=8,
                transcription=transcription,
                backend=backend,
                method="slsqp",
                options=options,
            )
            .solve()
            .record
        )

    # 10 m in 1 s from rest with |u| ≤ 1: no plan reaches the goal
    out_of_reach = PlanningProblem(
        plant,
        x0=np.zeros(2),
        Xf=np.array([10.0, 0.0]),
        cost=cost,
        U=plant.input_box,
        horizon=1.0,
    )
    failed = record_of(out_of_reach)
    assert not failed.success and not failed.optimizer_success
    assert failed.max_equality_violation > failed.feasibility_tol

    # Stopped early on linear dynamics: short of the optimum, on the constraints.
    # Some SciPy versions count the starting point, infeasible here, as an SLSQP iteration
    regulation = PlanningProblem(
        plant, x0=np.array([1.0, 0.0]), cost=cost, U=plant.input_box, horizon=1.0
    )
    stopped = record_of(regulation, maxiter=2)
    assert stopped.success and not stopped.optimizer_success
    assert "limit" in stopped.message
