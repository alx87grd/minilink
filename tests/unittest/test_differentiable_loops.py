"""A closed loop with a network inside and an MPC around it stays one differentiable function.

The double loop: a small network ``u = MLP(x)`` on the pendulum with a free input ``d``,
and an MPC planning ``d`` on that inner loop by a fixed count of gradient steps, compiled
once on JAX. Its cost is checked against finite differences through a plant parameter, a
network weight and an MPC weight at once, and its linearization, network and solver
included, against a finite-difference Jacobian.
"""

import numpy as np
import pytest

from minilink import Pendulum, PlanningProblem, QuadraticCost, closed_loop
from minilink.analysis import linearize_matrices, poles
from minilink.blocks import MLP
from minilink.control import ModelPredictiveController
from minilink.core.backends import configure_jax
from minilink.planning import TrajectoryOptimizationPlanner

pytestmark = pytest.mark.jax


def double_loop():
    """The compiled double loop's evaluator: the MPC (period 0.1 s) around the network on the pendulum, scored over 1 s."""
    pytest.importorskip("jax")
    configure_jax(enable_x64=True)

    # The inner loop: u = MLP(x) on the pendulum, a free input d added to u
    plant = Pendulum()
    net = MLP(input_dim=2, output_dim=1, hidden=(4,), output_gain=0.1)
    inner = closed_loop(
        net.rename_ports(u="x"), plant, reference=False, disturbance=True
    )
    inner.inputs["d"].lower = np.array([-2.0])
    inner.inputs["d"].upper = np.array([2.0])

    # The outer loop: an MPC planning d by three gradient steps a tick, its setpoint r
    x0 = np.array([1.0, 0.0])
    cost = QuadraticCost.from_system(inner, Q=np.diag([1.0, 0.1]), R=0.01 * np.eye(1))
    plan = PlanningProblem(inner, cost=cost, x0=x0, horizon=0.3, U=inner.input_box)
    planner = TrajectoryOptimizationPlanner(
        plan,
        n_steps=3,
        transcription="single_shooting",
        backend="jax",
        method="gd",
        n_iterations=3,
        learning_rate=0.05,
    )
    mpc = ModelPredictiveController(planner, inputs={"x0": "y", "cost.x_bar": "r"})

    problem = PlanningProblem(inner, cost=cost, x0=x0, horizon=1.0)
    return problem.compile(mpc % 0.1, backend="jax")


def test_the_cost_gradient_through_plant_network_and_mpc_matches_finite_differences():
    J = double_loop()
    wrt = ["plant.plant.m", "plant.controller.b1", "controller.solve.cost.R"]
    program = J.program(wrt, params=J.params)
    z0 = np.asarray(program.z0, dtype=float)

    # ∂J/∂z by reverse mode, and by central differences (J(z + ε eᵢ) − J(z − ε eᵢ)) / 2ε
    gradient = np.asarray(program.grad_J(z0))
    eps = 1e-6
    steps = eps * np.eye(z0.size)
    differences = np.array(
        [(program.J(z0 + e) - program.J(z0 - e)) / (2.0 * eps) for e in steps]
    )

    assert np.all(np.isfinite(gradient))
    assert np.all(np.abs(gradient) > 0.0)
    np.testing.assert_allclose(gradient, differences, rtol=1e-5, atol=1e-9)


def test_the_loop_linearization_matches_finite_differences_and_has_finite_poles():
    loop = double_loop().loop

    # The operating point: the pendulum at rest, the MPC's memory holding a plan
    x_bar = np.zeros(loop.n)
    x_bar[:-2] = 1e-3

    A_jax = linearize_matrices(loop, x_bar, method="jax")[0]
    A_fd = linearize_matrices(loop, x_bar, method="fd")[0]
    p = poles(loop, x_bar, method="jax")

    np.testing.assert_allclose(A_jax, A_fd, atol=1e-5)
    assert np.all(np.isfinite(p))
