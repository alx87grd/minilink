"""Path-integral planning."""

import pytest

from minilink import Integrator, PlanningProblem, QuadraticCost
from minilink.core.sets import BoxSet
from minilink.planning import MPPIPlanner

pytest.importorskip("jax")

import jax.numpy as jnp
import numpy as np

from minilink import (
    CostFunction,
    Pendulum,
)
from minilink.control import ModelPredictiveController
from minilink.planning import MPPIRecord

pytestmark = pytest.mark.jax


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


def test_the_solution_is_a_held_schedule_with_its_record():
    solution = swing_up_planner().solve()
    assert isinstance(solution.record, MPPIRecord) and solution.family == "mppi"
    assert solution.record.solve_time_s > 0.0 and "solved in" in str(solution.record)
    assert solution.trajectory.t.size == 41
    source = solution.controller
    u_mid = source.h(np.zeros(0), np.zeros(0), 0.5 * DT)
    np.testing.assert_allclose(u_mid, solution.trajectory.u[:, 0])


def test_shift_holds_the_last_input_and_command_reads_the_held_one():
    pv = swing_up_planner().compile()
    U = np.arange(40.0).reshape(40, 1)
    z = np.concatenate([U.reshape(-1), [1.0]])
    shifted = pv.shift(z, 1.0 + 2 * DT)
    np.testing.assert_allclose(shifted[:3], [2.0, 3.0, 4.0])
    assert shifted[-2] == 39.0 and shifted[-1] == 1.0 + 2 * DT
    np.testing.assert_allclose(pv.command(z, None, 1.0 + 2.5 * DT), [2.0])


def test_mppi_refuses_an_unboxed_input_and_a_ragged_horizon():
    plant = Pendulum()
    cost = QuadraticCost.from_system(plant)
    problem = PlanningProblem(plant, cost=cost, horizon=2.0, x0=[0.0, 0.0])
    with pytest.raises(ValueError, match="input box"):
        MPPIPlanner(problem)
    boxed = PlanningProblem(
        plant, cost=cost, horizon=2.02, x0=[0.0, 0.0], U=plant.input_box
    )
    plant.inputs["u"].lower = np.array([-1.0])
    plant.inputs["u"].upper = np.array([1.0])
    with pytest.raises(ValueError, match="whole number of periods"):
        MPPIPlanner(boxed, dt=0.05)


# The fan of sampled futures, rebuilt from a run; the verbose line


def zero_delay_run(tf=0.5, verbose=False):
    planner = swing_up_planner()
    mpc = ModelPredictiveController(planner, delay=False, verbose=verbose)
    loop = (mpc % DT) @ planner.problem.sys
    run = loop.compute_trajectory(tf=tf, dt=DT)
    return mpc, loop, run


def test_the_overlays_and_the_figure_draw_mppi():
    import matplotlib

    matplotlib.use("Agg")
    from minilink.planning.trajectory_optimization.mpc import (
        mpc_animation_overlays,
        mpc_plans_from_rollout,
        plot_sampled_futures,
    )
    from minilink.planning.trajectory_optimization.mpc.viz import SampledFutures

    mpc, loop, run = zero_delay_run()
    plans = mpc_plans_from_rollout(run, mpc, loop=loop)
    assert len(plans) == 10 and plans[0][1].x.shape == (2, 41)
    overlays = mpc_animation_overlays(run, mpc, loop=loop, samples=8)
    fan = next(o for o in overlays if isinstance(o, SampledFutures))
    assert len(next(iter(fan.get_dynamic_geometry(0.2).values()))) == 8 + 1

    ax = plot_sampled_futures(
        run, mpc, loop=loop, ticks=[0, 5], x_axis="t", y_axis=0, show=False
    ).axes
    assert len(ax.lines) == 2 * (32 + 1) + 1


def test_the_sampled_futures_draw_on_plotly():
    pytest.importorskip("plotly")
    from minilink.planning.trajectory_optimization.mpc import plot_sampled_futures

    mpc, loop, run = zero_delay_run()
    result = plot_sampled_futures(
        run,
        mpc,
        loop=loop,
        ticks=[0],
        x_axis="t",
        y_axis=0,
        n_shown=4,
        renderer="plotly",
        show=False,
    )
    assert [trace.type for trace in result.figure.data] == ["scatter"] * (4 + 1 + 1)


def test_two_solves_between_the_knots_draw_their_own_keys():
    from minilink.planning.trajectory_optimization.path_integral import tick_key

    jax = pytest.importorskip("jax")
    on_knots = [tick_key(jax, 3, t, 0.0, 0.1) for t in (0.0, 0.1)]
    halfway = tick_key(jax, 3, 0.05, 0.0, 0.1)

    # A solve on a knot keeps the tick's key; one halfway draws its own
    expected = jax.random.fold_in(jax.random.PRNGKey(3), 1)
    np.testing.assert_array_equal(on_knots[1], expected)
    assert not np.array_equal(halfway, on_knots[0])
    assert not np.array_equal(halfway, on_knots[1])


def test_mppi_reports_a_plan_that_leaves_X():
    pytest.importorskip("jax")

    # ẋ = u ≥ 4: x(1) ≥ 4 whatever the plan
    plant = Integrator()
    plant.inputs["u"].lower, plant.inputs["u"].upper = np.array([4.0]), np.array([6.0])
    problem = PlanningProblem(
        plant,
        x0=[0.0],
        cost=QuadraticCost.from_system(plant),
        horizon=1.0,
        X=BoxSet([-1.0], [1.0]),
        U=plant.input_box,
    )
    assert not MPPIPlanner(problem, dt=0.1, n_rollouts=16).solve().success


def test_a_shift_on_a_knot_reads_that_knots_input():
    pytest.importorskip("jax")

    plant = Integrator()
    plant.inputs["u"].lower, plant.inputs["u"].upper = np.array([-9.0]), np.array([9.0])
    problem = PlanningProblem(
        plant,
        cost=QuadraticCost.from_system(plant),
        horizon=0.5,
        x0=[0.0],
        U=plant.input_box,
    )
    pv = MPPIPlanner(
        problem, dt=0.1, n_rollouts=8, temperature=0.1, noise=1.0
    ).compile()
    z = np.array([0.0, 1.0, 2.0, 3.0, 4.0, 0.0])

    # 3 · 0.1 / 0.1 < 3 in floats: the shift still starts at the third input
    np.testing.assert_allclose(pv.shift(z, 0.3)[:-1], [3.0, 4.0, 4.0, 4.0, 4.0])
