"""Can the rollout environment's exit rule act on examples/racecar_kinematic_mppi.py?

A failure is ``out_of_X | out_of_U | ~finite`` (planning/environment.py). The example's
problem gives no X, so X is the whole state space; its samples are clipped to U before the
rollout, today and in the prototype. Only a non-finite state can then fail.
"""

import numpy as np

from minilink import PlanningProblem, QuadraticCost, UdeSRacecar

model = UdeSRacecar()
model.inputs["u"].lower = np.array([0.0, -0.52])
model.inputs["u"].upper = np.array([5.0, 0.52])
problem = PlanningProblem(
    model, x0=np.zeros(3), cost=QuadraticCost.from_system(model), U=model.input_box, horizon=1.0
)
print("X:", type(problem.X).__name__, problem.X.lower, problem.X.upper)
print("U:", type(problem.U).__name__, problem.U.lower, problem.U.upper)
print("X is the whole space:", bool(np.all(np.isinf(problem.X.lower)) and np.all(np.isinf(problem.X.upper))))
