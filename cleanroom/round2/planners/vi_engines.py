"""Time value iteration on the compare-planner grid: today's three engines against the prototype.

Usage (worktree root, headless): python cleanroom/round2/planners/vi_engines.py MODE
MODE: numpy | jax | loop | proto. The pendulum grid is 101 x 101 nodes, 21 actions; the loop
engine runs a fixed 3 sweeps (it takes minutes per sweep), the others run to tol 0.1.
"""

import sys
import time
from pathlib import Path

import numpy as np

mode = sys.argv[1]
if mode == "proto":
    root = Path(__file__).resolve().parents[2] / "planners" / "prototype"
    sys.path.insert(0, str(root))
    from value_iteration import DynamicProgrammingPlanner
else:
    from minilink import DynamicProgrammingPlanner

from minilink import Pendulum, PlanningProblem, QuadraticCost  # noqa: E402

plant = Pendulum()
plant.state.lower = np.array([-2.0 * np.pi, -8.0])
plant.state.upper = np.array([2.0 * np.pi, 8.0])
x_up = np.array([np.pi, 0.0])
cost = QuadraticCost.from_system(plant, x_bar=x_up, Q=np.eye(2), R=0.1 * np.eye(1))
problem = PlanningProblem(plant, x0=np.zeros(2), cost=cost, X=plant.state.box, U=plant.input_box)

engine = {"numpy": {}, "jax": {"backend": "jax"}, "loop": {"method": "loop"}, "proto": {}}[mode]
start = time.perf_counter()
planner = DynamicProgrammingPlanner(
    problem, x_grid=(101, 101), u_grid=(21,), dt=0.05, tol=0.1, max_iterations=2000,
    out_of_bound_cost=500.0, **engine,
)
built = time.perf_counter()
if mode == "loop":
    solution = planner.solve_steps(3)
else:
    solution = planner.solve()
solved = time.perf_counter()
J = np.asarray(solution.record.J)
print(
    f"{mode:5s} build {built - start:6.2f} s  solve {solved - built:7.2f} s  "
    f"sweeps {solution.record.n_iterations}  J(x0) {float(solution.cost_to_go(np.zeros(2))):.10f}  "
    f"sum J {J.sum():.6e}"
)
