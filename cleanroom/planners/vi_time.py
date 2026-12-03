"""Time value iteration's build and solve on the compare-planner grid, today's or the prototype's.

Usage (from the worktree root, headless): python cleanroom/planners/vi_time.py today|proto
"""

import sys
import time
from pathlib import Path

import numpy as np

if sys.argv[1] == "proto":
    sys.path.insert(0, str(Path(__file__).resolve().parent / "prototype"))
    from value_iteration import DynamicProgrammingPlanner
else:
    from minilink import DynamicProgrammingPlanner

from minilink import Pendulum, PlanningProblem, QuadraticCost

plant = Pendulum()
plant.state.lower = np.array([-2.0 * np.pi, -8.0])
plant.state.upper = np.array([2.0 * np.pi, 8.0])
x_up = np.array([np.pi, 0.0])
cost = QuadraticCost.from_system(plant, x_bar=x_up, Q=np.eye(2), R=0.1 * np.eye(1))
problem = PlanningProblem(
    plant, x0=np.zeros(2), cost=cost, X=plant.state.box, U=plant.input_box
)

start = time.perf_counter()
planner = DynamicProgrammingPlanner(
    problem,
    x_grid=(101, 101),
    u_grid=(21,),
    dt=0.05,
    tol=0.1,
    max_iterations=2000,
    out_of_bound_cost=500.0,
)
built = time.perf_counter()
solution = planner.solve()
solved = time.perf_counter()
print(
    f"{sys.argv[1]} build {built - start:.2f} s, solve {solved - built:.2f} s, "
    f"sweeps {solution.record.n_iterations}"
)
