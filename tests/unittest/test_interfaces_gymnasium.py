import unittest

import numpy as np
import pytest

try:
    import gymnasium  # noqa: F401

    GYMNASIUM_AVAILABLE = True
except ImportError:
    GYMNASIUM_AVAILABLE = False

from minilink.core.costs import QuadraticCost
from minilink.dynamics.catalog.pendulum.pendulum import Pendulum


def make_bounded_pendulum():
    plant = Pendulum()
    plant.state.lower = np.array([-2.0 * np.pi, -12.0])
    plant.state.upper = np.array([+2.0 * np.pi, +12.0])
    plant.inputs["u"].lower = np.array([-1.0])
    plant.inputs["u"].upper = np.array([+1.0])
    plant.x0 = np.array([-np.pi, 0.0])
    return plant


def make_unbounded_pendulum():
    """A user plant that declares no state bounds (the ports default to +-inf)."""
    from minilink.core.system import DynamicSystem

    class UnboundedPendulum(DynamicSystem):
        def __init__(self):
            super().__init__(state_dim=2, input_dim=1, output_dim=2, expose_state=True)

        def f(self, x, u, t=0, params=None):
            return np.array([x[1], -np.sin(x[0]) + u[0]])

    return UnboundedPendulum()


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

    def test_spaces_match_bounds(self):
        env = self.make_env()
        np.testing.assert_allclose(env.observation_space.low, [-2.0 * np.pi, -12.0])
        np.testing.assert_allclose(env.observation_space.high, [+2.0 * np.pi, +12.0])
        np.testing.assert_allclose(env.action_space.low, [-1.0])
        np.testing.assert_allclose(env.action_space.high, [+1.0])

    def test_reward_is_negative_cost_increment(self):
        env = self.make_env()
        y, _ = env.reset()
        x, t, dt = env.x.copy(), env.t, env.dt
        u = np.array([0.3])
        _, r, _, _, _ = env.step(u)
        expected = -float(env.cost.g(x, u, t)) * dt
        self.assertAlmostEqual(r, expected)

    def test_euler_option_reproduces_the_explicit_formula(self):
        env = self.make_env(solver="euler")
        env.reset()
        x, t = env.x.copy(), env.t
        u = np.array([0.0])
        expected = x + env.sys.f(x, u, t) * env.dt
        env.step(u)
        np.testing.assert_allclose(env.x, expected)

    def test_default_step_is_rk4_on_the_compiled_plant(self):
        env = self.make_env(backend="numpy")
        self.assertEqual(env.solver, "rk4")
        self.assertEqual(env.backend, "numpy")
        env.reset()
        x, t, dt = env.x.copy(), env.t, env.dt
        u = np.array([0.4])
        f = env.sys.f
        k1 = f(x, u, t)
        k2 = f(x + 0.5 * dt * k1, u, t + 0.5 * dt)
        k3 = f(x + 0.5 * dt * k2, u, t + 0.5 * dt)
        k4 = f(x + dt * k3, u, t + dt)
        env.step(u)
        np.testing.assert_allclose(env.x, x + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4))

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

    def test_truncates_on_horizon(self):
        from minilink.interfaces.gymnasium import Sys2Gym

        plant = make_bounded_pendulum()
        cost = QuadraticCost.from_system(plant, x_bar=np.zeros(2))
        env = Sys2Gym(plant, cost, dt=0.1, episode_length=1.0)
        env.reset()

        # tf = 1, dt = 0.1: the episode is 10 steps, the last one truncated
        flags = [env.step(np.array([0.0]))[3] for _ in range(10)]
        self.assertEqual(flags, [False] * 9 + [True])
        self.assertAlmostEqual(env.t, 1.0)

    def test_input_clipping(self):
        env = self.make_env()
        env.reset()
        env.step(np.array([100.0]))
        self.assertLessEqual(float(env.u[0]), 1.0)

    def test_the_start_is_a_law_drawn_with_the_environments_generator(self):
        from minilink.core.distributions import Gaussian, Uniform

        for law in (
            Uniform([-0.5, -1.0], [0.5, 1.0]),
            Gaussian([0.0, 0.0], [0.1, 0.1]),
        ):
            env = self.make_env(x0=law)
            y, info = env.reset(seed=1)
            self.assertEqual(y.shape, (2,))
            self.assertIn("state", info)
            again, _ = env.reset(seed=1)
            np.testing.assert_array_equal(y, again)  # one seed, one start
        y, _ = self.make_env(x0=Uniform([-0.5, -1.0], [0.5, 1.0])).reset(seed=0)
        self.assertTrue(np.all(np.abs(y) <= [0.5, 1.0]))

    def test_no_law_starts_every_episode_at_x0(self):
        from minilink.interfaces.gymnasium import Sys2Gym

        plant = make_unbounded_pendulum()
        cost = QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1))
        env = Sys2Gym(plant, cost, backend="numpy")
        np.testing.assert_array_equal(env.reset(seed=0)[0], [0.0, 0.0])
        np.testing.assert_array_equal(env.reset(seed=1)[0], [0.0, 0.0])

    def test_from_problem_draws_the_start_from_the_problem_only(self):
        from gymnasium.utils import seeding

        from minilink.core.distributions import Uniform
        from minilink.interfaces.gymnasium import Sys2Gym
        from minilink.planning.problems import (
            PlanningProblem,
        )

        # A deterministic problem on a plant without state bounds starts at x0
        plant = make_unbounded_pendulum()
        cost = QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1))
        problem = PlanningProblem(
            plant,
            x0=np.array([0.2, 0.0]),
            cost=cost,
            horizon=1.0,
            U=plant.input_box,
        )
        env = Sys2Gym.from_problem(problem, backend="numpy")
        y, info = env.reset(seed=0)
        np.testing.assert_allclose(info["state"], [0.2, 0.0])
        np.testing.assert_allclose(y, [0.2, 0.0])
        # The start is the problem's first draw on the seeded generator
        start = Uniform([-1.0, -0.5], [1.0, 0.5])
        problem = PlanningProblem(
            make_bounded_pendulum(), cost=cost, horizon=1.0, x0=start
        )
        env = Sys2Gym.from_problem(problem, backend="numpy")
        for seed in (0, 7):
            rng, _ = seeding.np_random(seed)
            _, info = env.reset(seed=seed)
            np.testing.assert_array_equal(info["state"], start.sample(rng))

    def test_from_problem_reads_the_constraint_set_on_its_parameters(self):
        from minilink.core.backends import array_module
        from minilink.core.sets import Set
        from minilink.interfaces.gymnasium import Sys2Gym
        from minilink.planning.problems import PlanningProblem

        class Band(Set):
            """|z_i| <= r, r = 1 by default."""

            def __init__(self, r=1.0):
                self.params = {"r": r}

            def margin(self, z, t=0.0, params=None):
                r = (self.params if params is None else params)["r"]
                xp = array_module(z)

                return xp.concatenate([z + r, r - z])

        plant = make_bounded_pendulum()
        cost = QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1))
        # r = 0.5: x = 0.7 has left X; r = 3: x = 1.5 is still inside
        for r, x, leaves in ((0.5, 0.7, True), (3.0, 1.5, False)):
            problem = PlanningProblem(
                plant,
                x0=[0.0, 0.0],
                cost=cost,
                horizon=np.inf,
                X=Band(r),
                penalize_failure=True,
                failure_cost=50.0,
                U=plant.input_box,
            )
            env = Sys2Gym.from_problem(problem, backend="numpy")
            env.reset(seed=0)
            env.x = np.array([x, 0.0])
            _, reward, terminated, _, _ = env.step(np.array([0.0]))
            self.assertEqual(terminated, leaves)
            self.assertEqual(reward < -49.0, leaves)


@pytest.mark.rl
@pytest.mark.optional
@pytest.mark.jax
@unittest.skipUnless(GYMNASIUM_AVAILABLE, "gymnasium not installed")
class TestSys2GymJax(unittest.TestCase):
    def setUp(self):
        pytest.importorskip("jax")

    def _envs(self, **kwargs):
        from minilink.interfaces.gymnasium import Sys2Gym

        plant = make_bounded_pendulum()
        cost = QuadraticCost.from_system(plant, x_bar=np.zeros(2))
        return Sys2Gym(plant, cost, dt=0.05, episode_length=1.0, **kwargs)

    def test_jax_is_picked_when_the_plant_traces(self):
        env = self._envs()
        self.assertEqual(env.backend, "jax")

    def test_jax_step_matches_numpy_step(self):
        env_jax, env_np = (
            self._envs(backend="jax"),
            self._envs(backend="numpy"),
        )
        env_jax.reset()
        env_np.reset()
        for u in (np.array([0.3]), np.array([-0.7]), np.array([0.0])):
            env_jax.step(u)
            env_np.step(u)
        np.testing.assert_allclose(env_jax.x, env_np.x, rtol=1e-10, atol=1e-12)
        self.assertEqual(env_jax.x.dtype, np.float64)

    def test_untraceable_plant_falls_back_to_numpy(self):
        from minilink.core.system import DynamicSystem
        from minilink.interfaces.gymnasium import Sys2Gym

        class Branching(DynamicSystem):
            """A Python branch on the state value: NumPy only."""

            def __init__(self):
                super().__init__(state_dim=1, input_dim=1, output_dim=1)
                self.state.lower = np.array([-5.0])
                self.state.upper = np.array([5.0])
                self.inputs["u"].lower = np.array([-1.0])
                self.inputs["u"].upper = np.array([1.0])

            def f(self, x, u, t=0, params=None):
                gain = 2.0 if x[0] > 0.0 else 1.0
                return np.array([-gain * x[0] + u[0]])

        plant = Branching()
        cost = QuadraticCost.from_system(plant, x_bar=np.zeros(plant.n))
        env = Sys2Gym(plant, cost, dt=0.05, episode_length=1.0)
        self.assertEqual(env.backend, "numpy")
        env.reset()
        env.step(np.zeros(plant.m))
        with self.assertRaises(RuntimeError):
            Sys2Gym(plant, cost, dt=0.05, episode_length=1.0, backend="jax")


@pytest.mark.rl
@unittest.skipUnless(GYMNASIUM_AVAILABLE, "gymnasium not installed")
class TestSB3Controller(unittest.TestCase):
    def test_closed_loop_composition(self):
        from minilink.interfaces.gymnasium import SB3Controller

        plant = make_bounded_pendulum()
        ctl = SB3Controller(_ConstantPolicy(n=2, m=1, value=0.2))

        diagram = ctl @ plant
        self.assertEqual(diagram.connections["controller"]["x"], ("plant", "x"))
        self.assertEqual(diagram.connections["plant"]["u"], ("controller", "u"))

        traj = diagram.compute_trajectory(tf=0.5, n_samples=51, verbose=False)
        self.assertEqual(traj.x.shape[0], 2)
        np.testing.assert_allclose(ctl.action(np.zeros(2)), [0.2])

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


if __name__ == "__main__":
    unittest.main()
