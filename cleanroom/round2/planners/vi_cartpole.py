"""Value iteration on teaching's 4-D cart-pole: today's JAX engine against the prototype's stored P.

Usage (worktree root, headless): python cleanroom/round2/planners/vi_cartpole.py MODE SHAPE SWEEPS
MODE: jax | numpy | proto; SHAPE e.g. 31,51,31,51 (teaching's grid) or 11,21,11,21.
The plant, cost and bounds are teaching's dynamic_programming/cartpole_value_iteration.py.
Prints build and solve times, the peak resident memory, and the cost-to-go's checksum.
"""

import resource
import sys
import time
from pathlib import Path

import jax.numpy as jnp
import numpy as np

mode, shape, sweeps = sys.argv[1], tuple(int(k) for k in sys.argv[2].split(",")), int(sys.argv[3])
if mode == "proto":
    root = Path(__file__).resolve().parents[2] / "planners" / "prototype"
    sys.path.insert(0, str(root))
    from value_iteration import DynamicProgrammingPlanner, StateSpaceGrid
else:
    from minilink import DynamicProgrammingPlanner, StateSpaceGrid

from minilink import CartPole, CostFunction, PlanningProblem  # noqa: E402

plant = CartPole()
plant.inputs["u"].lower[0] = -10.0
plant.inputs["u"].upper[0] = 10.0
plant.state.lower = np.array([-5.0, -1.0 * np.pi, -5.0, -10.0])
plant.state.upper = np.array([5.0, +3.0 * np.pi, 5.0, 10.0])


class SwingUpCost(CostFunction):
    def g(self, x, u, t=0.0, params=None):
        x_cart, theta, dx, dtheta = x
        return (1.0 + jnp.cos(theta)) + 0.1 * x_cart**2 + 0.001 * (dx**2 + dtheta**2) + 0.001 * u[0] ** 2

    def h(self, x, t=0.0, params=None):
        return 0.0


problem = PlanningProblem(plant, cost=SwingUpCost(), horizon=np.inf, U=plant.input_box)

start = time.perf_counter()
if mode == "proto":
    grid = StateSpaceGrid(problem, x_grid=shape, u_grid=(5,), dt=0.02)
    planner = DynamicProgrammingPlanner(problem, grid=grid, gamma=1.0, out_of_bound_cost=500.0)
else:
    grid = StateSpaceGrid(problem, x_grid=shape, u_grid=(5,), dt=0.02, precompute=(mode == "numpy"))
    planner = DynamicProgrammingPlanner(
        problem, grid=grid, backend=mode, gamma=1.0, out_of_bound_cost=500.0
    )
built = time.perf_counter()
solution = planner.solve_steps(sweeps)
solved = time.perf_counter()
peak_gb = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6
J = np.asarray(solution.record.J)
nnz = getattr(getattr(grid, "P", None), "nnz", None)
print(
    f"{mode:5s} {shape} nodes {J.size}  build {built - start:7.2f} s  {sweeps} sweeps {solved - built:7.2f} s  "
    f"peak RSS {peak_gb:5.2f} GB  P nnz {nnz}  sum J {J.sum():.9e}"
)
