"""Swing-ups, tuned loops and refined trees: the outcome of a long solve."""

import numpy as np
import pytest

from minilink import (
    CostFunction,
    Pendulum,
    PlanningProblem,
    QuadraticCost,
    closed_loop,
)
from minilink.analysis import linearize_matrices, poles
from minilink.blocks import MLP
from minilink.control import ModelPredictiveController
from minilink.core.backends import configure_jax
from minilink.planning import (
    MPPIPlanner,
    TrajectoryOptimizationPlanner,
)

pytestmark = pytest.mark.jax

jax = pytest.importorskip("jax")
jnp = jax.numpy


DT = 0.05


class SwingUpCost(CostFunction):
    """The wrapped angle to upright, a little speed and effort."""

    def g(self, x, u, t=0.0, params=None):
        theta, dtheta = x
        e = jnp.arctan2(jnp.sin(theta - jnp.pi), jnp.cos(theta - jnp.pi))
        return e**2 + 0.1 * dtheta**2 + 0.001 * u[0] ** 2

    def h(self, x, t=0.0, params=None):
        return 0.0


def swing_up_planner(**options):
    plant = Pendulum()
    plant.inputs["u"].lower = np.array([-4.0])
    plant.inputs["u"].upper = np.array([4.0])
    problem = PlanningProblem(
        plant, cost=SwingUpCost(), horizon=2.0, x0=[0.0, 0.0], U=plant.input_box
    )
    settings = dict(dt=DT, n_rollouts=512, temperature=0.1, noise=9.0)
    return MPPIPlanner(problem, **{**settings, **options})


@pytest.mark.slow
def test_the_zero_delay_mppi_swings_the_pendulum_up():
    planner = swing_up_planner(n_rollouts=1024)
    mpc = ModelPredictiveController(planner, delay=False)
    loop = (mpc % DT) @ planner.problem.sys
    run = loop.compute_trajectory(tf=6.0, dt=DT)
    theta, dtheta = run.of("plant").x[:, -1]
    upright = np.arctan2(np.sin(theta - np.pi), np.cos(theta - np.pi))
    assert abs(upright) < 0.2 and abs(dtheta) < 0.5


def double_loop():
    """The compiled double loop's evaluator: the MPC (period 0.1 s) around the network on the pendulum, scored over 1 s."""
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


@pytest.mark.slow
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
