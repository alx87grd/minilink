"""Today's single shooting on NumPy, the pendulum of test_c2.py: does the solve leave the guess?

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round3/integrate-planners/shooting_numpy_today.py
"""

import numpy as np

from minilink import Pendulum, PlanningProblem, QuadraticCost
from minilink.planning import TrajectoryOptimizationPlanner

plant = Pendulum()
for backend in ("numpy", "jax"):
    problem = PlanningProblem(plant, cost=QuadraticCost.from_system(plant), x0=np.array([1.0, 0.0]), horizon=1.0,
                              U=plant.input_box)
    planner = TrajectoryOptimizationPlanner(problem, n_steps=10, transcription="single_shooting", backend=backend)
    solution = planner.solve()
    record = solution.record
    print(backend, "J", record.J, "iterations", record.n_iterations, "optimizer success", record.optimizer_success,
          "message", repr(getattr(record, "message", "")), "stats", record.stats,
          "max|u|", float(np.max(np.abs(solution.trajectory.u))))
    result = record.optimization_result
    print("   ", getattr(result, "message", None))
