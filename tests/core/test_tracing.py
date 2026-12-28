"""What JAX compiles, and what it reuses."""

from unittest import mock

import pytest

pytest.importorskip("jax")


import jax
import numpy as np
import pytest

from minilink import (
    PID,
    DynamicSystem,
    Pendulum,
    PlanningProblem,
    QuadraticCost,
    Uniform,
)
from minilink.core.backends import configure_jax
from minilink.planning import MPPIPlanner, TrajectoryOptimizationPlanner

pytestmark = pytest.mark.jax


configure_jax(enable_x64=True)

COMPILES = []
jax.monitoring.register_event_duration_secs_listener(
    lambda name, secs, **kw: (
        COMPILES.append(secs)
        if name == "/jax/core/compile/backend_compile_duration"
        else None
    )
)


# The frozen and the parametric forms


class Weighted(DynamicSystem):
    """``dx = −x + mean(w) u``: a block with a large parameter, as a network's weights."""

    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())
        self.params = {"w": np.ones(5_000)}

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = jax.numpy if not isinstance(x, np.ndarray) else np
        w = params["w"]
        return -x + xp.mean(w) * u


def test_a_large_frozen_leaf_is_an_argument_not_a_constant():
    ev = Weighted().compile(backend="jax")

    # First reached inside an outer jit: the traced tree is not kept
    jax.jit(jax.vmap(lambda x: ev.f(x, np.ones(1))))(np.zeros((3, 1)))
    assert ev.frozen_on_device is None
    assert ev.call_tree(None) is not None
    frozen = ev.rollout(np.zeros(1), np.ones((10, 1)), 0.0, 0.1)
    parametric = ev.rollout(np.zeros(1), np.ones((10, 1)), 0.0, 0.1, ev.params)
    np.testing.assert_allclose(frozen, parametric, rtol=1e-12)


def swing_problem(**fields):
    plant = Pendulum()
    plant.inputs["u"].lower, plant.inputs["u"].upper = (
        np.array([-20.0]),
        np.array([20.0]),
    )
    cost = QuadraticCost.from_system(plant, R=[[0.01]], x_bar=[np.pi, 0.0])
    return PlanningProblem(
        plant, cost=cost, x0=np.zeros(2), horizon=1.0, U=plant.input_box, **fields
    )


def held_trajectory_optimization():
    options = {"maxiter": 5}
    return TrajectoryOptimizationPlanner(
        swing_problem(), n_steps=8, backend="jax", options=options
    ).compile()


def held_mppi():
    return MPPIPlanner(swing_problem(), dt=0.1, n_rollouts=8, noise=4.0).compile()


def held_problem():
    return swing_problem().compile(PID(Kp=5.0, Kd=1.0), dt=0.05, backend="jax")


@pytest.mark.parametrize(
    "build, call",
    [
        (held_trajectory_optimization, "solve"),
        (held_mppi, "solve"),
        (held_problem, "evaluate"),
    ],
)
def test_a_held_tool_at_new_numbers_compiles_nothing(build, call):
    tool = build()
    tree = tool.params

    # The calls differ only in their numbers: the start x0 and the plant's mass
    for k in (1, 2, 3):
        COMPILES.clear()
        tree["x0"] = np.array([0.02 * k, -0.01 * k])
        tree["plant"]["m"] = 1.0 + 0.05 * k
        getattr(tool, call)(tree)
        assert bool(COMPILES) == (k == 1)


def test_a_batch_of_trials_compiles_once_per_set_of_batched_leaves():
    problem = swing_problem(distributions={"plant": {"m": Uniform([0.9], [1.1])}})
    J = problem.compile(PID(Kp=5.0, Kd=1.0), dt=0.05, backend="jax")
    J(J.realize(0, 4))
    COMPILES.clear()

    # Another draw of the mass, and a sweep of the mass
    J(J.realize(1, 4))
    sweep = J.params
    sweep["plant"]["m"] = np.linspace(0.9, 1.1, 4)
    J(sweep)
    assert COMPILES == []


def test_one_solve_compiles_the_plant_once():
    problem = swing_problem()
    planner = TrajectoryOptimizationPlanner(
        problem, n_steps=8, backend="numpy", options={"maxiter": 2}
    )
    with mock.patch.object(
        Pendulum, "compile", autospec=True, side_effect=Pendulum.compile
    ) as compiles:
        planner.solve(record_history=True)
    assert compiles.call_count == 1
