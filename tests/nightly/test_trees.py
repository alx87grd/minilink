"""RRT* keeps refining after it reaches the goal."""

import pytest

from minilink.planning.search.extenders import SteeringExtender
from minilink.planning.search.rrt_star import RRTStarPlanner
from minilink.planning.search.steering import StraightLineSteering
from tests.helpers import make_holonomic_obstacle_problem


def make_steering_extender():
    return SteeringExtender(
        StraightLineSteering(speed=1.0), max_distance=0.6, resolution=0.05
    )


def path_cost(planner) -> float:
    node = planner.solution_node
    if node is None:
        return float("inf")
    return float(node.cost_to_come)


@pytest.mark.slow
def test_optimize_after_goal_runs_longer_and_refines_cost():
    problem, _ = make_holonomic_obstacle_problem()
    extender = make_steering_extender()
    base = dict(seed=4, max_iterations=3500, goal_bias=0.05)
    first_hit = RRTStarPlanner(
        problem,
        extender=extender,
        **base,
        optimize_after_goal=False,
    )
    optimized = RRTStarPlanner(
        problem,
        extender=extender,
        **base,
        optimize_after_goal=True,
        cost_tol=0.05,
        convergence_patience=400,
    )
    first_record = first_hit.solve().record
    optimized_record = optimized.solve().record
    assert first_record.reached_goal
    assert optimized_record.reached_goal
    assert optimized_record.n_iterations > first_record.n_iterations
    assert path_cost(optimized) <= path_cost(first_hit) + 1e-09


# --- the planner's compiled face ---
