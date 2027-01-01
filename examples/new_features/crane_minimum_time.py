"""Crane in minimum time: a hanging load moved from rest to rest, the final time optimized with the force."""

import numpy as np

from minilink import (
    BoxSet,
    CartPole,
    PlanningProblem,
    SingletonSet,
    TimeCost,
    TrajectoryOptimizationPlanner,
    TrajectorySource,
)

########################################################
### Tunables
########################################################

DISTANCE = 4.0  # [m]
F_MAX = 10.0  # [N]

########################################################
### The plant
########################################################

plant = CartPole()
plant.inputs["u"].lower[0] = -F_MAX
plant.inputs["u"].upper[0] = F_MAX

########################################################
### The Task: min T over u(t) and T
########################################################

x_start = np.array([0.0, 0.0, 0.0, 0.0])
x_goal = np.array([DISTANCE, 0.0, 0.0, 0.0])

problem = PlanningProblem(
    plant,
    x0=x_start,
    Xf=SingletonSet(x_goal),
    cost=TimeCost(x_bar=x_goal, radius=0.0),
    U=plant.input_box,
    horizon=4.0,  # the first guess of T
    horizon_set=BoxSet(0.5, 8.0),  # where T is searched
)

########################################################
### Trajectory Optimization
########################################################

planner = TrajectoryOptimizationPlanner(
    problem,
    n_steps=80,
    transcription="hermite_simpson",
    backend="jax",
    method="ipopt",
)
solution = planner.solve(verbose=True)
plan = solution.trajectory
planner.plot_trajectory()

########################################################
### Open-loop replay
########################################################

plant.x0 = x_start

open_loop = TrajectorySource(plan.t, plan.u) >> plant

open_loop.compute_trajectory(tf=plan.tf, dt=0.001, solver="rk4")

open_loop.plot_trajectory()
open_loop.animate()
