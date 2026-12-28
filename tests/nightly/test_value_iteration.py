"""The per-node loop, the reference of the table method."""

import unittest

import numpy as np
import pytest

from minilink.core.costs import QuadraticCost
from minilink.core.system import DynamicSystem
from minilink.planning.dynamic_programming.discretizer import StateSpaceGrid
from minilink.planning.dynamic_programming.dp import (
    DynamicProgrammingPlanner,
)
from minilink.planning.problems import PlanningProblem


class DoubleIntegrator(DynamicSystem):
    """Minimal double integrator: dx = [x[1], u[0]]."""

    def __init__(self):
        super().__init__(state_dim=2, input_dim=1, output_dim=2, expose_state=True)
        self.state.lower = np.array([-3.0, -3.0])
        self.state.upper = np.array([3.0, 3.0])
        self.inputs["u"].lower = np.array([-1.0])
        self.inputs["u"].upper = np.array([1.0])

    def f(self, x, u, t=0, params=None):
        return np.array([x[1], u[0]])


def make_problem():
    sys = DoubleIntegrator()
    cost = QuadraticCost.from_system(sys, x_bar=np.zeros(2))
    return PlanningProblem(sys, cost=cost, U=sys.input_box)


def solve(
    problem, *, precompute=True, record_history=False, x_grid=(31, 31), **opt_kwargs
):
    grid = StateSpaceGrid(
        problem, x_grid=x_grid, u_grid=(7,), dt=0.1, precompute=precompute
    )
    options = dict(gamma=0.95, tol=0.001, max_iterations=400, **opt_kwargs)
    planner = DynamicProgrammingPlanner(problem, grid=grid, **options)
    planner.solve(record_history=record_history)
    return (planner, planner.last_solution.record)


class TestBackends(unittest.TestCase):
    @pytest.mark.slow
    def test_loop_matches_numpy(self):
        problem = make_problem()
        _, loop = solve(problem, method="loop")
        _, vectorized = solve(problem, backend="numpy")
        self.assertTrue(np.allclose(loop.J, vectorized.J))
        self.assertTrue(np.array_equal(loop.pi, vectorized.pi))
