"""LQR and value iteration on a finite horizon, step problems."""

import numpy as np
import pytest
from scipy.linalg import solve_continuous_are

from minilink import (
    DoubleIntegrator,
    DynamicProgrammingPlanner,
    LQRPlanner,
    Pendulum,
    PlanningProblem,
    QuadraticCost,
)
from minilink.control.design import lqr_gain
from minilink.control.state import (
    StateFeedback,
)
from minilink.core.costs import StepCost, TimeCost
from minilink.core.discrete.step_system import StepSystem
from minilink.core.sets import BoxSet
from minilink.planning.dynamic_programming.lookup_policy import stage_of
from minilink.planning.dynamic_programming.lqr import RiccatiRecord
from minilink.planning.step_model import step_model_of
from minilink.planning.step_problems import StepPlanningProblem
from tests.helpers import GRID, reach

# reach(): the bounded pendulum to the upright over 5 s, N = 50 stages at dt = 0.1
N = 50


def finite(verbose=False, **kwargs):
    return DynamicProgrammingPlanner(reach(), **GRID, **kwargs).solve(verbose=verbose)


def double_integrator(horizon=1.0, S=np.eye(2)):
    sys = DoubleIntegrator()
    sys.state.lower = np.array([-2.0, -2.0])
    sys.state.upper = np.array([2.0, 2.0])
    sys.inputs["u"].lower = np.array([-4.0])
    sys.inputs["u"].upper = np.array([4.0])
    cost = QuadraticCost.from_system(sys, Q=np.eye(2), R=np.eye(1), S=S)

    return PlanningProblem(
        sys,
        x0=np.array([0.5, 0.0]),
        cost=cost,
        X=sys.state.box,
        U=sys.input_box,
        horizon=horizon,
    )


def test_a_float_tick_reads_its_own_stage():
    # A tick summed from dt drifts from t_i = i dt either way by rounding; a tick a
    # hair short of t_i still reads stage i, not i − 1
    times = np.linspace(0.0, 5.0, N + 1)
    tick = 0.0
    for i in range(N):
        assert int(stage_of(times, tick, np)) == i
        assert int(stage_of(times, np.nextafter(times[i], -np.inf), np)) == i
        tick += 0.1
    assert int(stage_of(times, 5.0, np)) == 0


def test_the_cost_to_go_reads_each_stage_at_its_time():
    solution = finite()
    t, J, _ = solution.record.schedule
    grid = solution.controller.grid
    x = grid.states[40]

    for i in (0, 10, N):
        assert solution.cost_to_go(x, t=t[i]) == pytest.approx(J[i][40], rel=1e-12)


def test_lqrs_schedule_runs_on_the_problems_clock():
    problem = double_integrator().replace(t0=2.0)
    t, _, _ = LQRPlanner(problem).solve().record.schedule

    assert t[0] == 2.0 and t[-1] == pytest.approx(3.0, abs=1e-12)


@pytest.mark.jax
def test_the_jax_engine_keeps_the_same_stages():
    pytest.importorskip("jax")
    on_numpy = finite().record
    for verbose in (False, True):
        on_jax = finite(backend="jax", verbose=verbose).record

        t_np, J_np, pi_np = on_numpy.schedule
        t_jx, J_jx, pi_jx = on_jax.schedule
        np.testing.assert_array_equal(t_jx, t_np)
        np.testing.assert_allclose(J_jx, J_np, rtol=1e-9, atol=1e-9)
        np.testing.assert_array_equal(pi_jx, pi_np)
        assert on_jax.delta == pytest.approx(on_numpy.delta, rel=1e-9, abs=1e-9)


UPRIGHT = np.array([np.pi, 0.0])
Q = np.diag([10.0, 1.0])
R = np.array([[0.5]])


def pendulum_problem(tf=np.inf, S=None):
    plant = Pendulum()
    plant.inputs["u"].lower = np.array([-20.0])
    plant.inputs["u"].upper = np.array([20.0])
    cost = QuadraticCost.from_system(plant, Q=Q, R=R, S=S, x_bar=UPRIGHT)
    return PlanningProblem(
        plant,
        x0=UPRIGHT + [0.3, 0.0],
        cost=cost,
        horizon=tf,
        U=plant.input_box,
    )


def test_infinite_horizon_is_the_algebraic_riccati_solution():
    problem = pendulum_problem()
    planner = LQRPlanner(problem)
    solution = planner.solve()
    A, B = planner.linear_model()
    P = solve_continuous_are(A, B, Q, R)

    assert isinstance(solution.record, RiccatiRecord) and solution.success
    assert solution.problem is problem and solution.family == "riccati"
    np.testing.assert_allclose(solution.record.K, lqr_gain(A, B, Q, R))
    np.testing.assert_allclose(solution.record.P, P)
    assert np.all(np.real(solution.record.poles) < 0.0)
    assert isinstance(solution.controller, StateFeedback)
    np.testing.assert_allclose(solution.controller.inputs["r"].nominal_value, UPRIGHT)
    x = UPRIGHT + [0.4, -0.2]
    assert solution.cost_to_go(x) == pytest.approx((x - UPRIGHT) @ P @ (x - UPRIGHT))
    assert solution.trajectory is None and solution.dt == planner.dt
    assert "closed-loop poles" in str(solution.record)


@pytest.mark.parametrize("tf", [np.inf, 2.0])
def test_the_record_says_U_ignored_and_nothing_warns(tf):
    """LQR never reads U: its record's printout says so when U bounds the command, silently."""
    import warnings

    bounded = pendulum_problem(tf=tf)
    free = bounded.replace(U=None)
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        bounded_record = LQRPlanner(bounded).solve().record
        free_record = LQRPlanner(free).solve().record

    assert bounded_record.U_ignored and "U ignored" in str(bounded_record)
    assert not free_record.U_ignored and "U ignored" not in str(free_record)
    np.testing.assert_array_equal(bounded_record.K, free_record.K)


def test_lqr_needs_a_quadratic_cost():
    plant = Pendulum()
    problem = PlanningProblem(
        plant, cost=TimeCost.from_system(plant), horizon=np.inf, U=plant.input_box
    )
    with pytest.raises(TypeError, match="QuadraticCost"):
        LQRPlanner(problem)


# A discounted problem


def discounted_double_integrator(rho):
    plant = DoubleIntegrator()
    cost = QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1))
    return PlanningProblem(
        plant,
        cost=cost,
        X=BoxSet([-1.0, -1.0], [1.0, 1.0]),
        U=BoxSet([-2.0], [2.0]),
        discount_rate=rho,
    )


def test_a_discounted_problem_solves_the_discounted_riccati_equation_and_warns():
    rho = 1.0
    with pytest.warns(UserWarning, match="discounted"):
        solution = LQRPlanner(discounted_double_integrator(rho)).solve()
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    B = np.array([[0.0], [1.0]])
    P = solution.record.P
    K = solution.record.K

    # Aᵀ P + P A − ρ P − P B R⁻¹ Bᵀ P + Q = 0, the discounted HJB of the quadratic form
    residual = A.T @ P + P @ A - rho * P - P @ B @ B.T @ P + np.eye(2)
    np.testing.assert_allclose(residual, np.zeros((2, 2)), atol=1e-10)
    np.testing.assert_allclose(K, B.T @ P)

    # The poles are the plant's closed loop, eig(A − B K)
    np.testing.assert_allclose(
        np.sort_complex(solution.record.poles),
        np.sort_complex(np.linalg.eigvals(A - B @ K)),
    )


def swing_problem(**fields):
    plant = Pendulum()
    cost = QuadraticCost.from_system(plant, x_bar=np.array([np.pi, 0.0]))
    fields.setdefault("horizon", 2.0)
    return PlanningProblem(plant, x0=[0.3, 0.0], cost=cost, U=plant.input_box, **fields)


def test_the_stationary_stage_cost_is_the_discounted_integral():
    # c_k = ∫₀^dt e^{−ρτ} g dτ: with g = 1, (1 − e^{−ρ dt}) / ρ
    class Unit(QuadraticCost):
        def g(self, x, u, t=0.0, params=None):
            return 1.0 + 0.0 * x[0]

    problem = swing_problem(discount_rate=0.7)
    problem.cost = Unit.from_system(problem.sys)
    sampled = problem.discretize(0.1, solver="rk4", substeps=4)
    _, c = sampled.transition(np.array([0.1, 0.0]), np.zeros(1), 3)
    assert c == pytest.approx((1.0 - np.exp(-0.7 * 0.1)) / 0.7, rel=1e-10)


class Moves(StepCost):
    """``c = 1`` per tick away from the goal cell, ``0`` on it."""

    def __init__(self, goal):
        self.params = {"goal": np.asarray(goal, dtype=float)}

    def c(self, x, u, k=0, params=None):
        params = self.params if params is None else params
        return float(np.any(np.abs(x - params["goal"]) > 0.5))

    def h(self, x, k=0, params=None):
        return 0.0


class Walk(StepSystem):
    """A walker on the cells 0 to 5 of a line: ``x_{k+1} = x_k + u_k``, clipped to the line."""

    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1)
        self.state.lower[:] = [0.0]
        self.state.upper[:] = [5.0]
        self.inputs["u"].lower[:] = [-1.0]
        self.inputs["u"].upper[:] = [1.0]

    def step(self, x, u, k=0, params=None):
        return np.clip(x + u, 0.0, 5.0)


def test_a_step_problem_has_its_own_horizon_discount_and_tick_offset():
    problem = StepPlanningProblem(
        Walk(), n_steps=6, cost=Moves([4.0]), gamma=0.9, x0=[1.0], t0=2
    )
    traj = problem.rollout(lambda x, t: np.ones(1))
    np.testing.assert_array_equal(traj.x[0], [1, 2, 3, 4, 5, 5, 5])
    np.testing.assert_array_equal(traj.t, 2 + np.arange(7))  # the ticks t0 + k
    assert traj.u.shape == (1, 7)  # the last input held at the final state
    J = traj.signals["J"][0]  # J_k = Σ_{j<k} γʲ c_j, γᴺ h added at the end
    assert J[0] == 0.0 and J[3] == pytest.approx(1 + 0.9 + 0.81)
    assert J[-1] == pytest.approx(1 + 0.9 + 0.81 + 0.0 + 0.9**4 + 0.9**5)
    assert step_model_of(problem).time_of(3) == 5  # the tick offset, an integer
    assert set(problem.params) >= {"plant", "cost", "x0", "t0", "gamma"}

    with pytest.raises(TypeError, match="SampledCost"):
        StepPlanningProblem(
            Walk(), n_steps=3, cost=QuadraticCost.from_system(Pendulum())
        )
    with pytest.raises(ValueError, match="tick offset"):
        StepPlanningProblem(Walk(), n_steps=3, cost=Moves([4.0]), t0=0.5)


def grid_world(**fields):
    """A walker on a 7 × 7 grid of cells, a step to any of its 8 neighbours or none, one unit a move off the goal."""

    class Walker(StepSystem):
        def __init__(self):
            super().__init__(state_dim=2, input_dim=2, output_dim=2)
            self.state.lower[:] = [0.0, 0.0]
            self.state.upper[:] = [6.0, 6.0]
            self.inputs["u"].lower[:] = [-1.0, -1.0]
            self.inputs["u"].upper[:] = [1.0, 1.0]

        def step(self, x, u, k=0, params=None):
            return np.clip(x + u, 0.0, 6.0)

    walker = Walker()
    fields.setdefault("x0", [0.0, 0.0])
    return StepPlanningProblem(
        walker,
        cost=Moves([5.0, 3.0]),
        X=walker.state.box,
        U=walker.input_box,
        penalize_failure=True,
        failure_cost=100.0,
        **fields,
    )


class Late(StepCost):
    """``c = |x − 4| (1 + k + s) + u²``, ``h = 10 |x − 4| (1 + k + s)``: a cost that reads the tick, shifted by ``s`` ticks."""

    def __init__(self, shift=0):
        self.params = {"goal": 4.0}
        self.shift = shift

    def c(self, x, u, k=0, params=None):
        params = self.params if params is None else params
        return abs(x[0] - params["goal"]) * (1 + k + self.shift) + u[0] ** 2

    def h(self, x, k=0, params=None):
        params = self.params if params is None else params
        return 10.0 * abs(x[0] - params["goal"]) * (1 + k + self.shift)


def late_and_shifted(n_steps):
    """The walk started at ``k₀ = 3`` on :class:`Late`, and from 0 on the cost shifted by 3 ticks."""
    walk = Walk()
    fields = dict(
        n_steps=n_steps, gamma=0.9, x0=[1.0], X=walk.state.box, U=walk.input_box
    )
    late = StepPlanningProblem(walk, cost=Late(), t0=3, **fields)
    shifted = StepPlanningProblem(walk, cost=Late(shift=3), t0=0, **fields)

    return late, shifted


def test_value_iteration_on_a_step_problem_solves_at_a_tree_and_scores_on_its_run():
    import copy

    from minilink.planning import DynamicProgrammingPlanner

    vi = DynamicProgrammingPlanner(
        grid_world(gamma=0.9), x_grid=(7, 7), u_grid=(3, 3), tol=1e-9, max_iterations=50
    )
    assert "dt" not in vi.build_kwargs()

    # At a tree: a goal moved and another discount, the planner's problem unchanged
    tree = copy.deepcopy(vi.params)
    tree["cost"]["goal"] = np.array([1.0, 1.0])
    tree["gamma"] = np.asarray(0.5)
    solution = vi.solve(params=tree)
    J = solution.record.J.reshape(7, 7)
    assert J[1, 1] == 0.0 and J[2, 2] == 1.0
    assert solution.problem.gamma == 0.5 and vi.problem.gamma == 0.9
    np.testing.assert_array_equal(vi.problem.cost.params["goal"], [5.0, 3.0])

    # The step problem's params take a complete tree, routed to its parts
    problem = grid_world(gamma=0.9)
    edited = copy.deepcopy(problem.params)
    edited["gamma"] = 0.8
    edited["t0"] = 2
    problem.params = edited
    assert (problem.gamma, problem.t0) == (0.8, 2)

    # A step problem's law is scored by its run, the controller block run as it is:
    # an infinite horizon over an episode of 10 ticks
    from minilink.planning.results import drawn_trajectory_of

    solution = vi.solve()
    report = vi.problem.evaluate(solution)
    assert report.n_trials == 1 and solution.trajectory is None
    J = vi.problem.rollout(solution.controller, n_steps=10).signals["J"][0, -1]
    assert float(report.J[0]) == J == sum(0.9**k for k in range(5))
    assert bool(report.reached[0]) and not report.failed[0]
    np.testing.assert_array_equal(vi.problem.evaluate(solution.controller).J, report.J)
    run = drawn_trajectory_of(solution)
    np.testing.assert_array_equal(run.x[:, -1], [5.0, 3.0])
    np.testing.assert_array_equal(run.t, np.arange(11.0))
    receding = vi.solve_steps(3)
    assert np.isfinite(vi.problem.evaluate(receding).J[0])

    # A finite horizon over its own ticks; a start law over its draws
    finite = DynamicProgrammingPlanner(
        grid_world(gamma=0.9, n_steps=8), x_grid=(7, 7), u_grid=(3, 3)
    ).solve()
    J = finite.problem.rollout(finite.controller).signals["J"][0, -1]
    assert float(finite.problem.evaluate(finite).J[0]) == J
    from minilink import Uniform

    spread = DynamicProgrammingPlanner(
        grid_world(gamma=0.9, n_steps=8, x0=Uniform([0.0, 0.0], [2.0, 2.0])),
        x_grid=(7, 7),
        u_grid=(3, 3),
    ).solve()
    report = spread.problem.evaluate(spread, n_trials=3)
    assert report.n_trials == 3
    assert len({tuple(x) for x in report.x0}) == 3
    with pytest.raises(ValueError, match="needs n_trials"):
        spread.problem.evaluate(spread)


def episode_return(env, law):
    """One episode of ``env`` under ``u = law(x)``: its discounted return ``Σ γᵏ r_k`` and its length."""
    x, t = env.reset(0), env.t0
    total, k = 0.0, 0
    while True:
        x, t, r, terminated, truncated = env.step(x, law(x), t, None)
        total += env.model.gamma**k * float(r)
        k += 1
        if terminated or truncated:
            return total, k


def test_the_rollout_environment_steps_a_native_step_problem_on_its_model():
    from minilink.planning.environment import RolloutEnvironment

    # The model's N, γ and cost bound; a native problem ticks, its time the tick k₀ + k
    late, shifted = late_and_shifted(4)
    env = RolloutEnvironment(late, backend="numpy")
    model = step_model_of(late)
    assert (env.dt, env.t0, env.n_steps_per_episode) == (1.0, 3.0, 4)
    assert env.finite_horizon and env.reward == "stage"
    assert env.failure_cost == model.failure_cost_over(4, 0.9) == late.cost_bound()

    # One step is the model's transition, rewarded −c_k
    x_next, t_next, r, terminated, truncated = env.step(
        np.array([1.0]), np.array([1.0]), 3.0, None
    )
    assert (
        x_next[0] == 2.0
        and t_next == 4.0
        and r == -late.transition(np.array([1.0]), np.array([1.0]), 0)[1]
    )
    assert not terminated and not truncated

    # The return is −J of the problem's run, and the same from k₀ as from 0 on the shifted cost
    law = lambda x: np.array([1.0 if x[0] < 3.5 else 0.0])  # noqa: E731
    J = late.rollout(lambda x, t: law(x)).signals["J"][0, -1]
    assert episode_return(env, law) == (-J, 4)
    shifted_env = RolloutEnvironment(shifted, backend="numpy")
    assert episode_return(shifted_env, law) == (-J, 4)

    # A step problem ticks on its own clock: no control period is given
    with pytest.raises(ValueError, match="own clock"):
        RolloutEnvironment(late, dt=0.1, backend="numpy")


def test_a_step_problem_prints_its_horizon_its_discount_and_its_parts():
    from minilink import Uniform

    text = str(grid_world(gamma=0.9, n_steps=12))
    assert text.splitlines()[0] == "StepPlanningProblem, Walker, n_steps=12, gamma=0.9"
    assert "  X0: SingletonSet" in text and "  cost: Moves" in text

    # A law on the start prints the criterion and the law, as a continuous problem does
    lawful = str(grid_world(x0=Uniform([0.0, 0.0], [1.0, 1.0])))
    assert "n_steps=None, gamma=1, criterion=expectation" in lawful
    assert "  x0: Uniform" in lawful
    assert str(grid_world().cost) == "Moves"


def test_a_step_problem_replaces_a_field_and_keeps_what_it_samples():
    problem = swing_problem()
    sampled = problem.discretize(0.1)
    moved = sampled.replace(x0=[0.2, 0.0])
    assert type(moved) is StepPlanningProblem
    np.testing.assert_array_equal(moved.x0, [0.2, 0.0])
    np.testing.assert_array_equal(sampled.x0, [0.3, 0.0])
    assert (moved.n_steps, moved.dt, moved.gamma) == (
        sampled.n_steps,
        0.1,
        sampled.gamma,
    )
    assert moved.cost is sampled.cost and moved.sys is sampled.sys
    # Only the start moved: the continuous problem it samples, and its bound, are kept
    assert moved.origin is problem
    assert moved.cost_bound() == sampled.cost_bound()
    # Another task: a native step problem
    assert sampled.replace(gamma=0.9).origin is None
    with pytest.raises(TypeError, match="no field"):
        sampled.replace(horizon=1.0)


def test_a_native_step_problem_replaces_its_horizon():
    problem = StepPlanningProblem(Walk(), n_steps=5, cost=Moves([5.0]), x0=[0.0])
    longer = problem.replace(n_steps=8)
    assert (longer.n_steps, problem.n_steps) == (8, 5)
    assert longer.rollout(lambda x, t: np.array([1.0])).x.shape[1] == 9


def test_a_step_trajectory_that_is_not_finite_has_no_margin_and_costs_the_bound():
    sampled = swing_problem(
        X=Pendulum().state.box, penalize_failure=True, failure_cost=50.0
    ).discretize(0.05)
    report = sampled.evaluate(lambda x, t: np.array([np.nan]))
    assert report.feasibility_margin[0] == -np.inf
    assert report.reachability_margin[0] == -np.inf
    assert report.failed[0] and not report.reached[0]
    assert report.raw_cost[0] == np.inf
    assert report.J[0] == pytest.approx(sampled.cost_bound() + 50.0)
