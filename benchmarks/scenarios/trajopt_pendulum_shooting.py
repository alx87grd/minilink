"""Trajectory optimization: the pendulum swing-up by multiple shooting on NumPy, the Basic install."""

import numpy as np

from benchmarks.harness import measure, report
from minilink import (
    BallSet,
    Pendulum,
    PlanningProblem,
    QuadraticCost,
    TrajectoryOptimizationPlanner,
)

SIZES = {"tiny": 10, "full": 25}  # shooting intervals

# An optimum: another processor's rounding can move the iterations, not the plan
TOLERANCE = {
    "J": (1e-4, 0.0),
    "iterations": (0.0, 10.0),
    "x_final": (1e-4, 1e-6),
}  # (rtol, atol)


def swing_up_problem():
    """The pendulum swing-up: from hanging to a ball around upright."""
    plant = Pendulum()
    plant.state.lower = np.array([-2.0 * np.pi, -8.0])
    plant.state.upper = np.array([2.0 * np.pi, 8.0])

    x_up = np.array([np.pi, 0.0])
    cost = QuadraticCost.from_system(plant, x_bar=x_up, Q=np.eye(2), R=0.1 * np.eye(1))
    return PlanningProblem(
        plant,
        x0=np.zeros(2),
        cost=cost,
        X=plant.state.box,
        U=plant.input_box,
        Xf=BallSet(x_up, 0.3),
        horizon=5.0,
    )


def scenario(size="full"):
    planner = TrajectoryOptimizationPlanner(
        swing_up_problem(),
        n_steps=SIZES[size],
        transcription="multiple_shooting",
        backend="numpy",
    )

    measure(
        planner.solve,
        lambda solution: {
            "J": solution.record.J,
            "success": solution.success,
            "iterations": solution.record.n_iterations,
            "x_final": solution.trajectory.x[:, -1],
        },
        name="numpy",
    )


if __name__ == "__main__":
    report(scenario)
