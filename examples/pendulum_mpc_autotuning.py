"""Tune an MPC by gradient: a native fixed-iteration planner, its closed loop compiled once, its cost weights optimized."""

import numpy as np

from minilink import Optimizer, Pendulum, PlanningProblem, QuadraticCost
from minilink.control import ModelPredictiveController
from minilink.planning import TrajectoryOptimizationPlanner

TF = 3.0  # the scored trajectory, s
DT = 0.1  # the MPC's period, s
ITERATIONS = 30  # Adam steps per tick: a fixed count, so the tick traces

# The task the loop is scored on: bring the pendulum down from 1 rad with little effort
plant = Pendulum()
score = QuadraticCost.from_system(plant, Q=np.diag([1.0, 0.1]), R=0.01 * np.eye(1))
problem = PlanningProblem(
    plant, cost=score, x0=np.array([1.0, 0.0]), horizon=TF, U=plant.input_box
)

# The MPC's own plan: a shorter horizon and its own weights, the ones to tune
plan_cost = QuadraticCost.from_system(plant, Q=np.diag([1.0, 1.0]), R=np.eye(1))
horizon = 1.0  # [s]
planner = TrajectoryOptimizationPlanner(
    PlanningProblem(
        plant,
        cost=plan_cost,
        x0=np.array([1.0, 0.0]),
        horizon=horizon,
        U=plant.input_box,
    ),
    n_steps=10,
    transcription="single_shooting",
    backend="jax",
    method="adam",
    n_iterations=ITERATIONS,
    learning_rate=0.05,
)
mpc = ModelPredictiveController(planner, delay=True)
((mpc % DT) @ plant).plot_diagram()

# The closed loop, one scan on JAX: J of the plan's weights
pe = problem.compile(mpc % DT, substeps=1, backend="jax")
start = pe.params
before = pe.trajectory(start)

# The tuning program over the plan's weights, solved by the class default (L-BFGS)
wrt = ["controller.solve.cost.Q", "controller.solve.cost.R"]
weights = start["controller"]["solve"]["cost"]
print("Q before tuning")
print(np.asarray(weights["Q"]))
print("R before tuning")
print(np.asarray(weights["R"]))
print(pe.evaluate(start))
program = pe.program(wrt, params=start)
best = Optimizer(program, method="auto").solve()
print(best)

# The tuned loop, judged; the pendulum's state and its torque, before and after
tuned = program.unpack(best.z)
weights = tuned["controller"]["solve"]["cost"]
print("Q after tuning")
print(np.asarray(weights["Q"]))
print("R after tuning")
print(np.asarray(weights["R"]))
print(pe.evaluate(tuned))
after = pe.trajectory(tuned)
plant.plot_trajectory(before.of("plant"), title="Before tuning")
plant.plot_trajectory(after.of("plant"), title="After tuning")

# plant.animate(before.of("plant"))
plant.animate(after.of("plant"))
