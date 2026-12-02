"""Tabular reinforcement learning on a grid: the learners, exploration, and the value-iteration reference."""

import numpy as np
import pytest

from minilink import DynamicProgrammingPlanner, PlanningProblem, QuadraticCost
from minilink.dynamics.catalog.equations import DoubleIntegrator
from minilink.learning.reinforcement_learning import (
    SARSA,
    UCB,
    EpsilonGreedy,
    MonteCarloControl,
    QLearning,
    TabularLearningPlanner,
)
from minilink.planning import Uniform
from minilink.planning.dynamic_programming.lookup_policy import LookupPolicy
from minilink.planning.environment import RolloutEnvironment
from minilink.planning.results import PlanningSolution

GRID = dict(x_grid=(11, 11), u_grid=(3,), dt=0.2)


def double_integrator_problem(stochastic=False):
    plant = DoubleIntegrator()
    plant.state.lower = np.array([-2.0, -2.0])
    plant.state.upper = np.array([2.0, 2.0])
    plant.inputs["u"].lower = np.array([-1.0])
    plant.inputs["u"].upper = np.array([1.0])
    cost = QuadraticCost.from_system(plant, Q=np.diag([1.0, 0.1]), R=np.diag([0.01]))
    exit_rule = dict(
        penalize_failure=True, failure_cost=20.0
    )  # one failure_cost for both tools
    if stochastic:
        return PlanningProblem(
            plant,
            cost=cost,
            horizon=np.inf,
            X=plant.state.box,
            U=plant.input_box,
            x0=Uniform([-1, -1], [1, 1]),
            **exit_rule,
        )
    return PlanningProblem(
        plant,
        x0=[1.0, 0.0],
        cost=cost,
        horizon=np.inf,
        X=plant.state.box,
        U=plant.input_box,
        **exit_rule,
    )


def test_q_learning_approaches_value_iteration_on_the_same_grid():
    problem = double_integrator_problem()
    vi = DynamicProgrammingPlanner(problem, gamma=0.9, tol=1e-6, **GRID)
    vi.solve()

    # The same grid, Euler step and exit failure_cost; the learner samples what value iteration sweeps
    learner = TabularLearningPlanner(
        problem, gamma=0.9, learning_rate=0.1, solver="euler", seed=0, **GRID
    )
    solution = learner.solve(n_episodes=2000)
    assert isinstance(solution, PlanningSolution) and solution.success
    assert isinstance(solution.controller, LookupPolicy)
    assert (
        solution.record.J.shape == solution.record.pi.shape == (learner.grid.n_nodes,)
    )
    assert solution.record.n_episodes == 2000 and len(learner.history) == 2000
    assert solution.cost_to_go(np.zeros(2)) == learner.cost_to_go(np.zeros(2))
    assert learner.cost_to_go(np.zeros(2), t=1.0) == learner.cost_to_go(np.zeros(2))
    assert np.all(learner.visits.sum(axis=1) > 0)

    J_vi = vi.last_solution.record.J
    error = np.abs(learner.last_solution.record.J - J_vi)
    assert np.median(error) < 0.35 * np.median(J_vi)

    # The greedy law is a lookup-table block that closes the loop and regulates
    ctl = learner.controller
    assert isinstance(ctl, LookupPolicy)
    plant = problem.sys
    plant.x0 = np.array([1.0, 0.0])
    traj = (ctl @ plant).compute_trajectory(tf=6.0, dt=0.01, verbose=False)
    assert abs(traj.x[0, -1]) < 0.3


def test_nearest_rounding_aliases_a_coarse_grid():
    # From a node with a small speed, one Euler step rounds back to the same node
    problem = double_integrator_problem()
    nearest = TabularLearningPlanner(
        problem, rounding="nearest", solver="euler", seed=0, **GRID
    )
    x = nearest.grid.states[nearest.node(np.array([0.9, 0.5]))]
    x_next = x + problem.sys.f(x, np.array([0.0])) * GRID["dt"]
    assert nearest.node(x_next) == nearest.node(x)
    # stochastic rounding moves on with the probability of the fractional position
    stochastic = TabularLearningPlanner(problem, solver="euler", seed=0, **GRID)
    nodes = {stochastic.node(x_next) for _ in range(200)}
    assert len(nodes) == 2
    with pytest.raises(ValueError):
        TabularLearningPlanner(problem, rounding="floor", **GRID)


def test_the_learner_steps_with_its_grids_solver_unless_told_otherwise():
    problem = double_integrator_problem()
    learner = TabularLearningPlanner(problem, **GRID)
    assert learner.env.solver == learner.grid.solver == "euler"
    x = np.array([0.5, -0.3])
    u = np.array([1.0])
    x_next = learner.env.plant_step(x, u, 0.0)
    np.testing.assert_allclose(x_next, learner.grid.sys.f(x, u) * GRID["dt"] + x)

    rk4 = TabularLearningPlanner(problem, solver="rk4", **GRID)
    assert rk4.env.solver == "rk4"


@pytest.mark.parametrize(
    "algorithm", ["sarsa", "monte_carlo", QLearning(), SARSA(), MonteCarloControl()]
)
def test_every_tabular_algorithm_learns_from_the_same_loop(algorithm):
    learner = TabularLearningPlanner(
        double_integrator_problem(stochastic=True),
        method=algorithm,
        gamma=0.9,
        exploring_starts=False,
        **GRID,
    )
    learner.solve(n_episodes=50)
    assert len(learner.history) == 50
    assert learner.visits.sum() == sum(record["steps"] for record in learner.history)
    assert np.all(np.isfinite(learner.Q))
    assert not np.array_equal(learner.Q, np.zeros_like(learner.Q))


def test_a_second_solve_continues_from_the_table_as_it_stands():
    """One verb: solve(n_episodes=) learns on from the current table, as the RL planner's does."""
    problem = double_integrator_problem()
    learner = TabularLearningPlanner(problem, gamma=0.9, seed=0, **GRID)
    first = learner.solve(n_episodes=40)
    table_after_first = learner.Q.copy()
    second = learner.solve(n_episodes=30)

    # The history counts every episode, and the second record says so
    assert len(learner.history) == 70
    assert (first.record.n_episodes, second.record.n_episodes) == (40, 70)

    # The first solve is a fresh learner's 40 episodes from the same seed
    once = TabularLearningPlanner(problem, gamma=0.9, seed=0, **GRID)
    once.solve(n_episodes=40)
    np.testing.assert_array_equal(once.Q, table_after_first)
    assert not np.array_equal(learner.Q, table_after_first)
    assert not hasattr(learner, "learn")


def test_exploration_policies_choose_valid_actions():
    rng = np.random.default_rng(0)
    Q_s = np.array([3.0, 1.0, 1.0, 2.0])
    N_s = np.array([5, 5, 0, 5])

    greedy = EpsilonGreedy(epsilon=0.0)
    picks = {greedy.choose(Q_s, N_s, rng, 0.0) for _ in range(50)}
    assert picks <= {1, 2}  # the two greedy actions, ties broken at random

    annealed = EpsilonGreedy(epsilon=1.0, final=0.1)
    assert annealed.epsilon(0.0) == 1.0 and abs(annealed.epsilon(1.0) - 0.1) < 1e-12
    assert 0 <= annealed.choose(Q_s, N_s, rng, 0.5) < 4

    ucb = UCB(c=1.0)
    assert ucb.choose(Q_s, N_s, rng, 0.0) == 2  # an untried action comes first
    N_s = np.array([50, 50, 50, 1])
    assert ucb.choose(Q_s, N_s, rng, 0.0) in (1, 2, 3)


def test_sample_average_step_and_the_planner_arguments():
    problem = double_integrator_problem()
    learner = TabularLearningPlanner(problem, learning_rate=None, **GRID)
    solution = learner.solve(n_episodes=5)
    assert learner.gamma == 1.0  # an undiscounted cost, as for value iteration
    assert "epsilon" in learner.history[-1]
    report = problem.evaluate(solution, episode_length=learner.env.episode_length)
    assert report.n_trials == 1 and solution.trajectory is None
    assert solution.dt == learner.dt
    assert "episodes" in str(solution.record)
    with pytest.raises(ValueError):
        TabularLearningPlanner(problem, x_grid=(5, 5))
    with pytest.raises(ValueError, match="not both"):  # value iteration's rule
        TabularLearningPlanner(problem, grid=learner.grid, x_grid=(5, 5))
    with pytest.raises(ValueError):
        TabularLearningPlanner(problem, method="dqn", **GRID)


def test_numpy_environment_steps_like_the_problem():
    problem = double_integrator_problem(stochastic=True)
    env = RolloutEnvironment(problem, dt=0.2, episode_length=0.6, backend="numpy")
    rng = np.random.default_rng(0)
    x, t = env.reset(rng), 0.0
    assert x.shape == (2,)
    for k in range(3):
        x, t, r, terminated, truncated = env.step(x, np.array([0.5]), t, rng)
        assert np.isfinite(r) and not terminated
        assert bool(truncated) == (k == 2)
    # a state pushed out of the box pays the problem's exit failure_cost and terminates
    _, _, r, terminated, truncated = env.step(
        np.array([1.99, 1.99]), np.array([1.0]), 0.0, rng
    )
    assert bool(terminated) and not bool(truncated) and float(r) < -19.0


def test_a_verbose_solve_reports_the_episodes_and_the_record(capsys):
    planner = TabularLearningPlanner(double_integrator_problem(), seed=0, **GRID)
    planner.solve(5)
    assert capsys.readouterr().out == ""

    solution = planner.solve(5, verbose=True)
    printed = capsys.readouterr().out
    assert "Learning Q(x,u)" in printed and "(5 episodes)" in printed
    assert str(solution.record) in printed


def test_the_learned_cost_to_go_is_a_grid_field_priced_at_the_failure_cost_past_the_grid():
    from minilink.core.fields import GridField

    learner = TabularLearningPlanner(double_integrator_problem(), seed=0, **GRID)
    solution = learner.solve(n_episodes=50)

    # The table read on the grid, the failure cost of leaving it past its edge
    J = solution.cost_to_go
    assert isinstance(J, GridField)
    node = learner.grid.states[17]
    assert J(node) == pytest.approx(solution.record.J[17])
    assert J(np.array([3.0, 0.0])) == learner.env.failure_cost == 20.0
