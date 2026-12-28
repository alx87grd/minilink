"""A Stable-Baselines3 policy as a controller."""

import unittest

import numpy as np
import pytest

from minilink.core.costs import QuadraticCost
from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

try:
    import gymnasium  # noqa: F401

    GYMNASIUM_AVAILABLE = True
except ImportError:
    GYMNASIUM_AVAILABLE = False


def make_bounded_pendulum():
    plant = Pendulum()
    plant.state.lower = np.array([-2.0 * np.pi, -12.0])
    plant.state.upper = np.array([+2.0 * np.pi, +12.0])
    plant.inputs["u"].lower = np.array([-1.0])
    plant.inputs["u"].upper = np.array([+1.0])
    plant.x0 = np.array([-np.pi, 0.0])
    return plant


@pytest.mark.rl
class TestStableBaselines3Bridge(unittest.TestCase):
    """The bridge against the real Stable-Baselines3: train through Sys2Gym, act through SB3Controller."""

    def test_ppo_trains_and_runs_closed_loop(self):
        sb3 = pytest.importorskip("stable_baselines3")
        from minilink.interfaces.gymnasium import SB3Controller, Sys2Gym

        plant = make_bounded_pendulum()
        cost = QuadraticCost.from_system(plant, x_bar=np.zeros(2))
        env = Sys2Gym(plant, cost, dt=0.05, episode_length=2.0)

        model = sb3.PPO(
            "MlpPolicy", env, n_steps=512, batch_size=64, seed=0, device="cpu"
        )
        model.learn(total_timesteps=1024)

        ctl = SB3Controller(model, sys=plant)
        u = ctl.action(plant.x0)
        self.assertEqual(u.shape, (1,))
        self.assertTrue(np.all(np.abs(u) <= 1.0))

        traj = (ctl @ plant).compute_trajectory(tf=1.0, n_samples=21, verbose=False)
        self.assertEqual(traj.x.shape, (2, 21))
        self.assertTrue(np.all(np.isfinite(traj.x)))
