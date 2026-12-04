"""The restyled backup against the integrated one: J and π equal to the bit on two engines.

    PYTHONPATH=$PWD:$PWD/cleanroom/integrated python cleanroom/round3/readability/restyled/check_restyled.py
"""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))

import integrated.activate  # noqa: E402

integrated.activate.install()

from integrated.planning.value_iteration import DynamicProgrammingPlanner  # noqa: E402
from value_iteration_backup import RestyledPlanner  # noqa: E402

from minilink import Pendulum, PlanningProblem, QuadraticCost  # noqa: E402

plant = Pendulum()
plant.inputs["u"].lower[0] = -5.0
plant.inputs["u"].upper[0] = 5.0
plant.state.lower = np.array([-10.0, -10.0])
plant.state.upper = np.array([10.0, 10.0])
cost = QuadraticCost.from_system(
    plant, x_bar=np.array([-np.pi, 0.0]), Q=np.eye(2), R=np.eye(1), S=np.diag([10.0, 10.0])
)
problem = PlanningProblem(plant, cost=cost, U=plant.input_box)

for method, grid in (("table", (61, 61)), ("loop", (21, 21))):
    options = dict(x_grid=grid, u_grid=(11,), dt=0.05, tol=0.1, max_iterations=300,
                   out_of_bound_cost=500.0, method=method)
    a = DynamicProgrammingPlanner(problem, **options).solve()
    b = RestyledPlanner(problem, **options).solve()
    same_J = np.array_equal(a.record.J, b.record.J)
    same_pi = np.array_equal(a.record.pi, b.record.pi)
    print(f"{method}: grid {grid}, sweeps {a.record.n_iterations} and {b.record.n_iterations}, "
          f"J identical {same_J}, pi identical {same_pi}")
