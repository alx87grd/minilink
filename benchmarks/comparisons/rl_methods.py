"""PPO and SAC on two plants: the mean episode cost along the training, and its speed.

Each learner trains on one budget of steps; the cost is read where the training has
spent a quarter, half and all of it. A lower cost is a better law.
"""

import numpy as np

from benchmarks.harness import REPO_ROOT, table
from benchmarks.scenarios.ppo_drone import HoverCost
from minilink import (
    Drone2D,
    Gaussian,
    Pendulum,
    PlanningProblem,
    QuadraticCost,
    ReinforcementLearningPlanner,
)

N_TIMESTEPS = 65_536  # the budget of each training
N_ROLLOUTS = 16
METHODS = ("ppo", "sac")


def drone_hover():
    plant = Drone2D()
    return PlanningProblem(
        plant,
        cost=HoverCost(),
        x0=Gaussian(np.zeros(6), [5.0, 5.0, 1.0, 1.0, 1.0, 0.2]),
        U=plant.input_box,
        horizon=np.inf,
    )


def pendulum_balance():
    plant = Pendulum()
    x_up = np.array([np.pi, 0.0])
    return PlanningProblem(
        plant,
        cost=QuadraticCost.from_system(
            plant, x_bar=x_up, Q=np.eye(2), R=0.1 * np.eye(1)
        ),
        x0=Gaussian(x_up, [0.5, 0.5]),
        U=plant.input_box,
        horizon=np.inf,
    )


PLANTS = {"drone hover": drone_hover, "pendulum balance": pendulum_balance}


def cost_at(history, share):
    """The mean episode cost when the training had spent ``share`` of its budget."""
    reached = [r for r in history if r["n_timesteps"] >= share * N_TIMESTEPS]
    return -reached[0]["ep_return_mean"]


def main():
    def run(options):
        build, method = options
        planner = ReinforcementLearningPlanner(
            build(), dt=0.05, method=method, n_rollouts=N_ROLLOUTS, gamma=0.99
        )
        solution = planner.solve(n_timesteps=N_TIMESTEPS)
        history = planner.history
        return {
            "cost at 1/4": cost_at(history, 0.25),
            "cost at 1/2": cost_at(history, 0.5),
            "cost at the end": solution.record.mean_episode_cost,
            "steps/s": history[-1]["n_timesteps"] / history[-1]["elapsed"],
        }

    rows = {
        f"{plant}, {method}": (build, method)
        for plant, build in PLANTS.items()
        for method in METHODS
    }
    table(
        rows,
        run,
        title="Reinforcement learning methods",
        save=REPO_ROOT / "benchmarks" / "reports" / "comparisons" / "rl_methods",
    )


if __name__ == "__main__":
    main()
