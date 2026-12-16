"""Trajectory optimization: the cart-pole swing-up by direct collocation on JAX."""

import numpy as np

from benchmarks.harness import measure, report
from minilink import (
    CartPole,
    PlanningProblem,
    QuadraticCost,
    SingletonSet,
    TrajectoryOptimizationPlanner,
)

SIZES = {"tiny": 20, "full": 40}  # collocation intervals

# An optimum: another processor's rounding can move the iterations, not the plan
TOLERANCE = {
    "J": (1e-4, 0.0),
    "iterations": (0.0, 20.0),
    "x_final": (0.0, 1e-6),
    "u_peak": (1e-4, 0.0),
}  # (rtol, atol)


def scenario(size="full"):
    plant = CartPole()
    plant.inputs["u"].lower[0] = -10.0
    plant.inputs["u"].upper[0] = 10.0

    x_goal = np.array([0.0, np.pi, 0.0, 0.0])
    cost = QuadraticCost.from_system(
        plant, Q=np.diag([1.0, 1.0, 0.0, 0.0]), R=np.diag([0.01]), x_bar=x_goal
    )
    problem = PlanningProblem(
        plant,
        x0=np.zeros(4),
        Xf=SingletonSet(x_goal),
        cost=cost,
        X=plant.state.box,
        U=plant.input_box,
        horizon=4.0,
    )
    planner = TrajectoryOptimizationPlanner(
        problem,
        n_steps=SIZES[size],
        transcription="direct_collocation",
        backend="jax",
    )

    measure(
        planner.solve,
        lambda solution: {
            "J": solution.record.J,
            "success": solution.success,
            "iterations": solution.record.n_iterations,
            "x_final": solution.trajectory.x[:, -1],
            "u_peak": np.max(np.abs(solution.trajectory.u)),
        },
        name="jax",
    )


if __name__ == "__main__":
    report(scenario)
