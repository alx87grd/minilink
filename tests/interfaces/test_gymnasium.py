"""A problem as a Gymnasium environment."""

import unittest

import numpy as np
import pytest

from minilink import PlanningProblem
from minilink.core.costs import QuadraticCost
from minilink.core.sets import BoxSet
from minilink.dynamics.catalog.pendulum.pendulum import Pendulum
from minilink.interfaces.gymnasium import Sys2Gym
from tests.helpers import Clock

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


class _ConstantPolicy:
    """Duck-typed stand-in for a stable-baselines3 model."""

    class _Space:
        def __init__(self, shape):
            self.shape = shape

    def __init__(self, n, m, value=0.5):
        self.observation_space = self._Space((n,))
        self.action_space = self._Space((m,))
        self.value = value

    def predict(self, obs, deterministic=True):
        return np.full(self.action_space.shape[0], self.value), None


@pytest.mark.rl
@unittest.skipUnless(GYMNASIUM_AVAILABLE, "gymnasium not installed")
class TestSys2Gym(unittest.TestCase):
    def make_env(self, **kwargs):
        from minilink.interfaces.gymnasium import Sys2Gym

        plant = make_bounded_pendulum()
        cost = QuadraticCost.from_system(plant, x_bar=np.zeros(2))
        return Sys2Gym(plant, cost, dt=0.05, episode_length=1.0, **kwargs)

    def test_env_checker(self):
        from gymnasium.utils.env_checker import check_env

        check_env(self.make_env(), skip_render_check=True)

    def test_a_rendered_env_reads_the_look_again_at_each_reset(self):
        from unittest import mock

        import matplotlib.pyplot as plt

        env = self.make_env(render_mode="human")
        plant_class = type(env.sys)
        builds = []

        def counted(plant):
            builds.append(plant)
            return build(plant)

        build = plant_class.get_kinematic_geometry
        with mock.patch.object(plant_class, "get_kinematic_geometry", counted):
            env.reset(seed=0)
            env.render()
            for _ in range(3):
                env.step(np.zeros(1))
            self.assertEqual(len(builds), 1)

            # A new episode: the look is read once more, then kept
            env.reset(seed=1)
            for _ in range(3):
                env.step(np.zeros(1))
            self.assertEqual(len(builds), 2)
        plt.close("all")

    def test_rk4_and_euler_agree_at_small_dt(self):
        from minilink.interfaces.gymnasium import Sys2Gym

        plant = make_bounded_pendulum()
        cost = QuadraticCost.from_system(plant, x_bar=np.zeros(2))
        envs = [
            Sys2Gym(
                plant,
                cost,
                dt=1e-3,
                episode_length=1.0,
                solver=name,
                backend="numpy",
            )
            for name in ("rk4", "euler")
        ]
        for env in envs:
            env.reset()
        rng = np.random.default_rng(0)
        for _ in range(200):
            u = rng.uniform(-1.0, 1.0, size=1)
            for env in envs:
                env.step(u)
        np.testing.assert_allclose(envs[0].x, envs[1].x, atol=1e-4)
        self.assertGreater(np.abs(envs[0].x - envs[1].x).max(), 0.0)

    def test_unknown_solver_is_rejected(self):
        with self.assertRaises(ValueError):
            self.make_env(solver="rk45")


@pytest.mark.rl
@unittest.skipUnless(GYMNASIUM_AVAILABLE, "gymnasium not installed")
class TestSB3Controller(unittest.TestCase):
    def test_plot_control_law(self):
        import matplotlib.pyplot as plt

        from minilink.interfaces.gymnasium import SB3Controller

        plant = make_bounded_pendulum()
        ctl = SB3Controller(_ConstantPolicy(n=2, m=1, value=0.2), sys=plant)
        res = ctl.plot_control_law(grid_shape=(5, 5), show=False)
        mesh = res.axes.collections[0]
        np.testing.assert_allclose(mesh.get_array(), 0.2)
        self.assertIn(plant.state.labels[0], res.axes.get_xlabel())
        plt.close(res.figure)


def gym_view(**fields):
    plant = Clock()
    plant.inputs["u"].lower, plant.inputs["u"].upper = np.array([-9.0]), np.array([9.0])
    problem = PlanningProblem(
        plant,
        cost=QuadraticCost(Q=[[2.0]], R=[[4.0]], S=[[0.0]], x_bar=[0.0], u_bar=[0.0]),
        U=plant.input_box,
        x0=[0.5],
        horizon=1.0,
        **fields,
    )
    return Sys2Gym.from_problem(problem, dt=0.5)


@pytest.mark.rl
def test_the_reward_is_the_running_cost_at_the_start_of_the_step():
    pytest.importorskip("gymnasium")
    env = gym_view()
    env.reset(seed=0)
    # −(2 x² + 4 u²) dt at x = 0.5, u = 1
    assert env.step(np.array([1.0]))[1] == pytest.approx(-2.25)


@pytest.mark.rl
def test_a_failure_on_the_last_step_is_charged():
    pytest.importorskip("gymnasium")
    env = gym_view(X=BoxSet([-9.0], [1.5]), penalize_failure=True, failure_cost=50.0)
    env.reset(seed=0)
    # x = 0.5, 0.625 under u = 0, then 0.625 + 0.375 + 1 = 2 > 1.5 under u = 2
    assert not env.step(np.array([0.0]))[2]
    _, r, terminated, truncated, _ = env.step(np.array([2.0]))
    assert terminated and not truncated
    assert r == pytest.approx(-50.0 - (2 * 0.625**2 + 16.0) * 0.5)
