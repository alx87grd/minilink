"""Ipopt and SLSQP on hard programs."""

import numpy as np
import pytest

from minilink.optimization.mathematical_program import MathematicalProgram
from minilink.optimization.optimizer import Optimizer

_IPOPT_QUIET = {"print_level": 0, "max_iter": 200}


@pytest.mark.ipopt
def test_ipopt_inequality_with_bounds():
    pytest.importorskip("cyipopt")

    def J(z: np.ndarray):
        return (z[0] - 2.0) ** 2 + (z[1] - 1.0) ** 2

    def grad_J(z: np.ndarray) -> np.ndarray:
        return np.array([2.0 * (z[0] - 2.0), 2.0 * (z[1] - 1.0)])

    def g(z: np.ndarray) -> np.ndarray:
        return np.array([1.0 - z[0] - z[1]])

    def jac_g(z: np.ndarray) -> np.ndarray:
        return np.array([[-1.0, -1.0]])

    prog = MathematicalProgram(
        n_z=2,
        J=J,
        g=g,
        grad_J=grad_J,
        jac_g=jac_g,
        lower=np.zeros(2),
        upper=np.full(2, np.inf),
    )
    out = Optimizer(
        prog, z0=np.array([0.5, 0.5]), method="ipopt", options=_IPOPT_QUIET
    ).solve()
    assert out.success
    assert np.allclose(out.z, [1.0, 0.0], atol=0.0001)


@pytest.mark.jax
@pytest.mark.slow
def test_the_slsqp_preset_lets_the_cartpole_swing_up_converge():
    """SLSQP's preset caps the iterations at 500: the swing-up needs more than SciPy's own 100."""
    from minilink import (
        CartPole,
        PlanningProblem,
        QuadraticCost,
        SingletonSet,
        TrajectoryOptimizationPlanner,
    )
    from minilink.optimization.optimizer import METHODS

    assert METHODS["slsqp"][1]["options"]["maxiter"] == 500

    plant = CartPole()
    plant.inputs["u"].lower[0] = -10.0
    plant.inputs["u"].upper[0] = 10.0
    x_goal = np.array([0.0, np.pi, 0.0, 0.0])
    cost = QuadraticCost.from_system(
        plant, Q=np.diag([1.0, 1.0, 0.0, 0.0]), R=np.diag([0.01]), x_bar=x_goal
    )
    problem = PlanningProblem(
        plant,
        x0=np.zeros(4),
        Xf=SingletonSet(x_goal),
        cost=cost,
        X=plant.state.box,
        U=plant.input_box,
        horizon=4.0,
    )
    record = (
        TrajectoryOptimizationPlanner(
            problem, n_steps=40, transcription="direct_collocation", backend="jax"
        )
        .solve()
        .record
    )

    assert record.success
    assert 100 < record.n_iterations <= 500


@pytest.mark.ipopt
@pytest.mark.jax
@pytest.mark.parametrize("transcription", ["direct_collocation", "hermite_simpson"])
def test_ipopt_with_exact_second_derivatives_swings_the_cartpole_up(transcription):
    pytest.importorskip("cyipopt")
    pytest.importorskip("jax")
    from minilink import (
        CartPole,
        PlanningProblem,
        QuadraticCost,
        SingletonSet,
        TrajectoryOptimizationPlanner,
    )

    plant = CartPole()
    problem = PlanningProblem(
        plant,
        x0=np.zeros(4),
        Xf=SingletonSet(np.array([0.0, np.pi, 0.0, 0.0])),
        cost=QuadraticCost.from_system(plant, Q=np.zeros((4, 4)), R=np.eye(1)),
        horizon=3.0,
    )

    def solution(use_hessian):
        return TrajectoryOptimizationPlanner(
            problem,
            transcription=transcription,
            n_steps=60,
            method="ipopt",
            backend="jax",
            use_hessian=use_hessian,
            options={"print_level": 0, "max_iter": 2000},
        ).solve()

    exact, approximate = solution(True), solution(False)

    assert exact.success
    assert exact.record.stats["nit"] < approximate.record.stats["nit"]
