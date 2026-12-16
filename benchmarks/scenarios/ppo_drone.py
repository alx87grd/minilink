"""Reinforcement learning: PPO trains a neural law to bring a planar drone back to hover, a fixed budget of steps."""

import numpy as np

from benchmarks.harness import measure, report
from minilink import (
    CostFunction,
    Drone2D,
    Gaussian,
    PlanningProblem,
    ReinforcementLearningPlanner,
)

# Parallel environments and updates of 128 steps each: a large batch at full, where a GPU pays
SIZES = {"tiny": (64, 1), "full": (1024, 4)}

# A training: another processor's rounding grows over its updates, so each machine checks
# it against its own; the untrained law, drawn from the seed, every machine alike
LONG_RUN = ("mean_episode_cost", "u_at_hover")
TOLERANCE = {
    "mean_episode_cost": (0.05, 0.0),
    "u_at_hover": (0.0, 0.05),
}  # (rtol, atol)


class HoverCost(CostFunction):
    def g(self, x, u, t=0.0, params=None):
        Q = np.diag([1.0, 1.0, 6.0, 0.1, 0.1, 0.1])
        R = 0.001 * np.eye(2)

        g = x @ Q @ x + u @ R @ u

        return g

    def h(self, x, t=0.0, params=None):
        return 0.0


def scenario(size="full"):
    n_envs, n_updates = SIZES[size]
    n_timesteps = n_envs * 128 * n_updates

    plant = Drone2D()
    problem = PlanningProblem(
        plant,
        cost=HoverCost(),
        x0=Gaussian(np.zeros(6), [5.0, 5.0, 1.0, 1.0, 1.0, 0.2]),
        U=plant.input_box,
        horizon=np.inf,
    )

    def learner():
        return ReinforcementLearningPlanner(
            problem,
            dt=0.05,
            normalize=False,
            n_rollouts=n_envs,
            n_steps_per_update=128,
            batch_size=64,
            gamma=0.99,
        )

    # A fresh learner per call: a solve continues the last one's training
    measure(
        lambda: learner().solve(n_timesteps=n_timesteps),
        lambda solution: {
            "mean_episode_cost": solution.record.mean_episode_cost,
            "u_at_hover": solution.controller.ctl(np.zeros(0), np.zeros(6)),
        },
        name="jax",
        work=n_timesteps,
        unit="steps",
    )

    # The untrained law, away from hover
    x_probe = np.array([0.5, -0.5, 0.2, 0.1, -0.1, 0.05])

    return {"u_untrained": learner().actor.ctl(np.zeros(0), x_probe)}


if __name__ == "__main__":
    report(scenario)
