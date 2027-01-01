"""Costs: their value, their bound on a box and their sum over a period."""

import copy

import numpy as np
import pytest

from minilink import DoublePendulum, QuadraticCost
from minilink.core.costs import (
    CostFunction,
    SampledCost,
    SumCost,
    TimeCost,
    quadratic_max,
)
from minilink.core.sets import BoxSet
from minilink.core.trajectory import Trajectory


def test_time_cost_from_system_targets_the_nominal_state():
    from minilink.core.system import DynamicSystem

    sys = DynamicSystem(state_dim=2, input_dim=1)
    sys.state.nominal_value = np.array([np.pi, 0.0])
    cost = TimeCost.from_system(sys, radius=0.1)
    np.testing.assert_array_equal(cost.x_bar, [np.pi, 0.0])
    assert cost.g(np.array([np.pi, 0.0]), np.zeros(1)) == 0.0
    assert cost.g(np.zeros(2), np.zeros(1)) == 1.0
    target = TimeCost.from_system(sys, x_bar=[1.0, 2.0])
    np.testing.assert_array_equal(target.x_bar, [1.0, 2.0])


def make_quadratic(n: int = 2, m: int = 1) -> QuadraticCost:
    return QuadraticCost(
        Q=np.eye(n),
        R=np.eye(m),
        S=np.zeros((n, n)),
        x_bar=np.zeros(n),
        u_bar=np.zeros(m),
    )


def test_a_sum_holding_one_cost_object_twice_is_refused():
    q = make_quadratic()
    for twice in (lambda: q + 10 * q, lambda: q + q, lambda: 2 * q + 3 * q):
        with pytest.raises(ValueError, match="11 \\* q"):
            twice()
    with pytest.raises(ValueError, match="twice"):
        SumCost.of(q, obstacle=q)
    with pytest.raises(ValueError, match="twice"):
        (q + make_quadratic()) + q

    # One weighted term, or a copy, is the same cost
    x = np.array([1.0, 2.0])
    u = np.array([3.0])
    assert (11 * q).g(x, u) == pytest.approx(11.0 * q.g(x, u))
    assert (q + 10 * copy.deepcopy(q)).g(x, u) == pytest.approx(11.0 * q.g(x, u))


def test_the_quadratic_bound_holds_for_an_indefinite_weight():
    from minilink.core.costs import quadratic_max
    from minilink.core.sets import BoxSet

    box = BoxSet([-1.0, -1.0], [1.0, 1.0])
    grid = np.stack(np.meshgrid(*[np.linspace(-1.0, 1.0, 41)] * 2), -1).reshape(-1, 2)
    for W in (np.diag([1.0, -1.0]), np.array([[1.0, 2.0], [2.0, -1.0]])):
        largest = np.max(np.einsum("ki,ij,kj->k", grid, W, grid))
        assert quadratic_max(W, [0.0, 0.0], box) >= largest - 1e-12


def total(cost, traj, discount_rate=0.0):
    """J = ∫ e^{−ρt} g dt + h(x(t_N)) along ``traj``."""
    _, running = cost.integrate(traj, discount_rate=discount_rate)
    return float(running[-1]) + float(cost.h(traj.x[:, -1], traj.t[-1]))


def test_compute_cost_scores_a_system_or_a_block_inside_a_diagram():
    import matplotlib

    matplotlib.use("Agg", force=True)
    from minilink import Pendulum
    from minilink.control import StateFeedback

    plant = Pendulum()
    plant.x0 = np.array([0.5, 0.0])
    cost = QuadraticCost.from_system(plant, S=np.eye(2))

    # Open loop: the plant's own trajectory
    traj = plant.compute_trajectory(tf=1.0, dt=0.05, verbose=False)
    assert plant.compute_cost(cost) == pytest.approx(total(cost, traj))

    # Closed loop: the plant as it ran inside the loop, last or given trajectory
    loop = StateFeedback(K=[[5.0, 1.0]]) @ plant
    loop_traj = loop.compute_trajectory(
        tf=1.0, dt=0.05, record=("plant:u",), verbose=False
    )
    J = total(cost, loop_traj.of("plant"))
    assert loop.compute_cost(cost, of=plant) == pytest.approx(J)
    assert loop.compute_cost(cost, of="plant", traj=loop_traj) == pytest.approx(J)

    # A run without the plant's input recorded: the cost rebuilds it from the states
    bare = loop.compute_trajectory(tf=1.0, dt=0.05, verbose=False)
    assert loop.compute_cost(cost, of="plant", traj=bare) == pytest.approx(J)

    # of=None scores the loop in its own (x, u): here x = plant state, u = r
    loop_cost = QuadraticCost.from_system(loop, S=np.eye(2))
    assert loop.compute_cost(loop_cost) == pytest.approx(total(loop_cost, loop_traj))

    result = loop.plot_cost(cost, of=plant, show=False)
    assert result is not None
    assert plant.plot_cost(cost, show=False) is not None


def test_a_quadratic_cost_of_two_weights_on_jax():
    pytest.importorskip("jax")
    import jax.numpy as jnp

    cost = QuadraticCost(np.diag([2.0, 1.0]), np.array([[0.5]]))
    g = cost.g(jnp.array([1.0, -2.0]), jnp.array([3.0]))
    assert isinstance(g, jnp.ndarray)
    assert float(g) == 10.5


def test_compute_cost_needs_a_trajectory_and_a_diagram_for_of():
    from minilink import Pendulum

    plant = Pendulum()
    cost = QuadraticCost.from_system(plant)
    with pytest.raises(ValueError, match="compute_trajectory"):
        plant.compute_cost(cost)
    plant.compute_trajectory(tf=0.1, dt=0.05, verbose=False)
    with pytest.raises(ValueError, match="not a diagram"):
        plant.compute_cost(cost, of=plant)


def test_running_cost_discounts_from_t0():
    # g = 1 on [2, 3]: ∫₂³ e^{−ρ(t − 2)} dt = (1 − e^{−ρ}) / ρ
    t = np.linspace(2.0, 3.0, 2001)
    traj = Trajectory(t=t, x=np.ones((1, t.size)), u=np.zeros((1, t.size)))
    _, running = QuadraticCost(np.eye(1), np.eye(1)).integrate(
        traj, discount_rate=0.7, t0=2.0
    )
    assert running[-1] == pytest.approx((1.0 - np.exp(-0.7)) / 0.7, rel=1e-6)


def test_the_bound_of_a_cost_with_a_negative_weight():
    reward = -1.0 * QuadraticCost(
        Q=[[1.0]], R=[[1.0]], S=[[1.0]], x_bar=[0.0], u_bar=[0.0]
    )
    X, U = BoxSet([1.0], [2.0]), BoxSet([1.0], [3.0])

    # max −(x² + u²) on [1, 2] × [1, 3] is −2, at the corner nearest zero
    assert reward.g_max(X, U) == pytest.approx(-2.0, abs=0.1)
    assert reward.h_max(X) == pytest.approx(-1.0, abs=0.1)


def test_the_largest_quadratic_cost_of_a_box_is_at_its_far_corner():
    box = BoxSet([-1.0, 0.5], [2.0, 3.0])

    # Offsets from the center in [−2, 1] × [1.5, 4]: 2·2² + 0.5·4²
    assert quadratic_max(np.diag([2.0, 0.5]), [1.0, -1.0], box) == pytest.approx(16.0)


def test_a_sampled_cost_reads_the_time_of_its_period():
    """The integral of ``g = t`` over the period that starts at ``t_k = t0 + k dt``."""

    class Clock(CostFunction):
        def g(self, x, u, t=0.0, params=None):
            return t

        def h(self, x, t=0.0, params=None):
            return t

    sampled = SampledCost(Clock(), DoublePendulum(), 0.2, t0=1.0)

    x, u = np.zeros(4), np.zeros(2)
    np.testing.assert_allclose(sampled.c(x, u, k=3), 0.5 * (1.8**2 - 1.6**2))
    np.testing.assert_allclose(sampled.h(x, k=3), 1.6)
