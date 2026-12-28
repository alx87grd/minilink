"""Swing-ups, tuned loops and refined trees: the outcome of a long solve."""

import numpy as np
import pytest

from minilink import (
    CostFunction,
    Pendulum,
    PlanningProblem,
)
from minilink.control import ModelPredictiveController
from minilink.planning import MPPIPlanner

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


# The fan of sampled futures, rebuilt from a run; the verbose line
