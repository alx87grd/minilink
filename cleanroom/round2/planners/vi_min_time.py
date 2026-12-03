"""Teaching's minimum-time double integrator (201 x 201 nodes, 101 actions): today's JAX engine against the prototype.

Usage (worktree root, headless): python cleanroom/round2/planners/vi_min_time.py jax|numpy|proto
The problem and numbers are teaching's dynamic_programming/double_integrator_minimum_time.py.
"""

import resource
import sys
import time
from pathlib import Path

import numpy as np

mode = sys.argv[1]
if mode == "proto":
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "planners" / "prototype"))
    from value_iteration import DynamicProgrammingPlanner
else:
    from minilink import DynamicProgrammingPlanner

from minilink import DoubleIntegrator, PlanningProblem, TimeCost  # noqa: E402

INF = 10.0
plant = DoubleIntegrator()
plant.state.lower[:] = [-2.0, -2.0]
plant.state.upper[:] = [2.0, 2.0]
plant.inputs["u"].lower = np.array([-1.0])
plant.inputs["u"].upper = np.array([1.0])
problem = PlanningProblem(plant, cost=TimeCost.from_system(plant, radius=1e-3), U=plant.input_box)

engine = {"jax": {"backend": "jax"}, "numpy": {}, "proto": {}}[mode]
start = time.perf_counter()
planner = DynamicProgrammingPlanner(
    problem, x_grid=(201, 201), u_grid=(101,), dt=0.05, gamma=1.0, tol=1e-3,
    max_iterations=800, out_of_bound_cost=INF, **engine,
)
built = time.perf_counter()
solution = planner.solve()
solved = time.perf_counter()
J = np.asarray(solution.record.J)
print(
    f"{mode:5s} build {built - start:7.2f} s  solve {solved - built:7.2f} s  sweeps {solution.record.n_iterations}  "
    f"peak RSS {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6:5.2f} GB  "
    f"J(1.2, 0) {float(solution.cost_to_go(np.array([1.2, 0.0]))):.9f}  feasible nodes {(J < INF * 0.998).sum()}"
)
