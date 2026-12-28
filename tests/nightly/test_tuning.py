"""A model predictive controller tuned by the gradient of its closed loop."""

import numpy as np
import pytest

from minilink import (
    Pendulum,
    PlanningProblem,
    QuadraticCost,
)

# Script 1


# Script 2


# Script 3


# Script 10


# Script 11


# Script 6


# Script 5


def native_mpc_problem():
    """The pendulum regulated from 0.5 rad over 2 s, and a native fixed-iteration planner on it (single shooting, Adam)."""
    from minilink.planning import TrajectoryOptimizationPlanner
    from minilink.planning.trajectory_optimization.shooting import (
        ShootingTranscription,
    )

    plant = Pendulum()
    problem = PlanningProblem(
        plant,
        horizon=2.0,
        x0=np.array([0.5, 0.0]),
        cost=QuadraticCost.from_system(plant, R=0.1 * np.eye(1)),
        U=plant.input_box,
    )
    planner = TrajectoryOptimizationPlanner(
        problem,
        transcription=ShootingTranscription(n_steps=11),
        backend="jax",
        method="adam",
        n_iterations=30,
        learning_rate=0.05,
    )
    return problem, planner


@pytest.mark.jax
@pytest.mark.slow
def test_script_05_join_the_native_mpcs_closed_loop_is_one_scan_tuned_by_gradient():
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp

    from minilink.control import ModelPredictiveController

    problem, planner = native_mpc_problem()
    mpc = ModelPredictiveController(planner, delay=True)
    pe = problem.compile(mpc % 0.1, backend="jax")
    params = pe.params

    def objective(p):
        return pe.evaluate(p).objective

    J = objective(params)
    assert np.isfinite(J)

    # vmap over starts: one closed loop per start, the same J as one by one
    starts = jnp.asarray([[0.5, 0.0], [0.3, 0.2]])
    batch = jax.vmap(lambda x: objective({**params, "x0": x}))(starts)
    np.testing.assert_allclose(batch[0], J, rtol=1e-10)
    np.testing.assert_allclose(
        batch[1], objective({**params, "x0": np.asarray(starts[1])}), rtol=1e-10
    )

    # The gradient in the controller's effort weight R, against a central difference
    def J_of_R(r):
        solve = params["controller"]["solve"]
        solve = {**solve, "cost": {**solve["cost"], "R": r}}
        return objective(
            {**params, "controller": {**params["controller"], "solve": solve}}
        )

    R = params["controller"]["solve"]["cost"]["R"]
    g = jax.grad(J_of_R)(R)
    eps = 1e-5
    central = (J_of_R(R + eps) - J_of_R(R - eps)) / (2 * eps)
    np.testing.assert_allclose(g.sum(), central, rtol=1e-4)

    # One gradient step on R lowers the loop's J
    assert J_of_R(R - 0.05 * g / jnp.abs(g).max()) < J


# Script 7
