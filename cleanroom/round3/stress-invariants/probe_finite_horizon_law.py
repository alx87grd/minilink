"""The finite-horizon value iteration's law u(x, t) at four times and its cost-to-go at two, on either side.

    MINILINK_HEADLESS=1 PYTHONPATH=$PWD python cleanroom/round3/stress-invariants/probe_finite_horizon_law.py [--integrated]
"""

import contextlib
import io
import sys
import warnings
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lib  # noqa: E402

lib.setup()
warnings.filterwarnings("ignore")

import numpy as np  # noqa: E402

from minilink import DoubleIntegrator, PlanningProblem, QuadraticCost  # noqa: E402
from minilink.planning import DynamicProgrammingPlanner  # noqa: E402

s = DoubleIntegrator()
s.state.lower, s.state.upper = np.array([-2.0, -2.0]), np.array([2.0, 2.0])
s.inputs["u"].lower, s.inputs["u"].upper = np.array([-4.0]), np.array([4.0])
cost = QuadraticCost.from_system(s, Q=np.eye(2), R=np.eye(1), S=np.eye(2))
problem = PlanningProblem(s, x0=np.array([0.5, 0.0]), cost=cost, X=s.state.box, U=s.input_box, horizon=1.0)
with contextlib.redirect_stdout(io.StringIO()):
    solution = DynamicProgrammingPlanner(problem, x_grid=(41, 41), u_grid=(41,), dt=0.02, out_of_bound_cost=1e3).solve()
law = solution.controller
x = np.array([1.0, 0.5])
print(lib.SIDE, type(law).__name__)
for t in (0.0, 0.5, 0.95, 2.0):
    print(f"  u(x={x}, t={t}) = {np.asarray(law.outputs['u'].compute(np.zeros(law.n), x, t, None))}")
for t in (0.0, 0.9):
    print(f"  J(x=[0.5, 0], t={t}) = {float(solution.cost_to_go(np.array([0.5, 0.0]), t=t)):.6f}")
