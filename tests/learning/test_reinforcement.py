"""The reinforcement-learning planner."""

import pytest

from minilink import LTISystem, PlanningProblem, QuadraticCost
from minilink.learning.reinforcement_learning.collect import (
    ReplayBuffer,
    advantages,
    restart_finished_episodes,
)
from minilink.planning.environment import RolloutEnvironment
from tests.helpers import small_rl_planner

pytest.importorskip("jax")

import warnings

import jax
import jax.numpy as jnp
import numpy as np

from minilink import Pendulum, StepSystem, WhiteNoise
from minilink.control.neural import NeuralPolicy
from minilink.core.backends import array_module
from minilink.core.costs import CostFunction, StepCost
from minilink.core.distributions import Uniform
from minilink.core.fields import Field
from minilink.dynamics.catalog.pendulum.pendulum import NoisyPendulum
from minilink.learning.reinforcement_learning import (
    PPO,
    ReinforcementLearningPlanner,
)
from minilink.planning.step_problems import StepPlanningProblem

pytestmark = pytest.mark.jax


class HangCost(CostFunction):
    """Quadratic about the hanging equilibrium; a unit terminal cost."""

    def g(self, x, u, t=0.0, params=None):
        return x[0] ** 2 + 0.1 * x[1] ** 2 + 0.01 * u[0] ** 2

    def h(self, x, t=0.0, params=None):
        return 1.0


def bounded_pendulum(plant=None):
    plant = Pendulum() if plant is None else plant
    plant.inputs["u"].lower = np.array([-4.0])
    plant.inputs["u"].upper = np.array([4.0])
    plant.state.lower = np.array([-np.pi, -8.0])
    plant.state.upper = np.array([np.pi, 8.0])
    return plant


def problem(**kwargs):
    plant = bounded_pendulum()
    return PlanningProblem(
        plant,
        cost=HangCost(),
        U=plant.input_box,
        X=plant.state.box,
        x0=Uniform([-0.5, -0.5], [0.5, 0.5]),
        **kwargs,
    )


def test_neural_policy_controller_normalizes_and_composes():
    plant = bounded_pendulum()
    ctl = NeuralPolicy(plant, hidden=(8,), seed=0)
    z = ctl.observe(np.array([np.pi, 8.0]))
    np.testing.assert_allclose(z, [1.0, 1.0])
    u = ctl.action(np.zeros(2))
    assert u.shape == (1,) and -4.0 <= u[0] <= 4.0
    # traces under JAX with an explicit params pytree
    u_jax = jax.jit(lambda p, x: ctl.action(x, params=p))(ctl.params, jnp.zeros(2))
    np.testing.assert_allclose(np.asarray(u_jax), u, atol=1e-6)
    cl_sys = ctl @ plant
    traj = cl_sys.compute_trajectory(tf=0.2, dt=0.1, verbose=False)
    assert np.all(np.isfinite(traj.x))


def test_the_planner_trains_the_actor_it_is_given():
    prob = problem(horizon=np.inf)
    actor = NeuralPolicy(prob.sys, hidden=(4,), seed=5)
    planner = ReinforcementLearningPlanner(
        prob,
        dt=0.1,
        actor=actor,
        hidden=(4,),
        n_rollouts=2,
        n_steps_per_update=8,
        batch_size=16,
    )
    assert planner.actor is actor and planner.build_kwargs()["actor"] is not actor
    solution = planner.solve(n_timesteps=16)
    assert solution.controller is not actor  # the snapshot handed out
    np.testing.assert_allclose(
        solution.controller.params["mlp"]["W0"], actor.params["mlp"]["W0"]
    )


def test_the_discount_has_one_owner_and_an_announced_default():
    undiscounted = problem(horizon=np.inf)
    discounted = PlanningProblem(
        bounded_pendulum(),
        cost=HangCost(),
        U=bounded_pendulum().input_box,
        x0=Uniform([-0.5, -0.5], [0.5, 0.5]),
        discount_rate=1.0,
    )
    small = dict(
        dt=0.1, hidden=(8, 8), n_rollouts=4, n_steps_per_update=8, batch_size=32
    )

    def build(prob, **kwargs):
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            planner = ReinforcementLearningPlanner(prob, **{**small, **kwargs})
        return planner, [w for w in caught if "undiscounted" in str(w.message)]

    # nothing declared: the default, announced with its horizon
    planner, announced = build(undiscounted)
    assert planner.gamma == 0.99 and len(announced) == 1
    assert "effective horizon of 9.9 s at dt=0.1" in str(announced[0].message)

    # a declared rate, the planner's gamma, or the algorithm's own: silent
    planner, announced = build(discounted)
    np.testing.assert_allclose(planner.gamma, np.exp(-0.1))
    assert not announced
    planner, announced = build(undiscounted, gamma=0.95)
    assert planner.gamma == 0.95 and not announced
    planner, announced = build(undiscounted, method=PPO(gamma=0.9, batch_size=32))
    assert planner.gamma == planner.algorithm.gamma == 0.9 and not announced
    assert "gamma" not in vars(planner)  # the planner keeps no second copy

    with pytest.raises(ValueError, match="two discounts"):
        build(undiscounted, method=PPO(gamma=0.9, batch_size=32), gamma=0.95)


def test_the_solutions_run_is_the_undisturbed_loop_from_the_start():
    from minilink.planning.results import drawn_trajectory_of

    small = dict(
        dt=0.1, hidden=(8, 8), n_rollouts=4, n_steps_per_update=8, batch_size=32
    )

    # no disturbance port: the law from the start, no draw consumed
    prob = problem(horizon=np.inf)
    planner = ReinforcementLearningPlanner(prob, **small)
    solution = planner.solve(n_timesteps=32)
    key = np.asarray(planner.key)
    run = drawn_trajectory_of(solution)
    np.testing.assert_array_equal(np.asarray(planner.key), key)
    np.testing.assert_allclose(run.x[:, 0], prob.x0)
    assert solution.trajectory is None

    # a disturbance source: the run reads it at its mean
    noisy = PlanningProblem(
        bounded_pendulum(NoisyPendulum()),
        cost=HangCost(),
        U=bounded_pendulum(NoisyPendulum()).input_box,
        x0=Uniform([-0.5, -0.5], [0.5, 0.5]),
        disturbances={"d": WhiteNoise(1, psd=0.1, sample_period=0.1)},
    )
    planner = ReinforcementLearningPlanner(noisy, **small)
    solution = planner.solve(n_timesteps=32)
    first, second = drawn_trajectory_of(solution), drawn_trajectory_of(solution)
    np.testing.assert_array_equal(first.x, second.x)


def test_the_backends_score_a_fixed_law_on_their_own_draws():
    prob = problem(horizon=np.inf)
    plant = prob.sys

    ctl = NeuralPolicy(plant, hidden=(8,), seed=3)  # any fixed static law
    settings = dict(dt=0.05, n_trials=6, episode_length=1.0, key=0)
    report_jax = prob.evaluate(ctl, backend="jax", **settings)
    report_np = prob.evaluate(ctl, backend="numpy", **settings)
    assert report_jax.J.shape == (6,) and report_np.J.shape == (6,)
    assert report_jax.feasibility_rate == 1.0 and report_np.feasibility_rate == 1.0
    # different draws (JAX vs NumPy streams), same order of magnitude
    mean_jax, mean_np = float(report_jax.mean), float(report_np.mean)
    assert abs(mean_jax - mean_np) < 0.5 * max(mean_jax, mean_np) + 0.1
    assert "trials" in str(report_jax)


def test_sac_trains_through_the_same_planner_loop():
    from minilink.learning.reinforcement_learning import SAC

    prob = problem(horizon=np.inf)
    planner = ReinforcementLearningPlanner(
        prob,
        dt=0.1,
        hidden=(8, 8),
        method="sac",
        n_rollouts=2,
        n_steps_per_update=8,
        batch_size=16,
        learning_starts=16,
        buffer_size=64,
        gradient_steps=4,
    )
    assert isinstance(planner.algorithm, SAC) and not planner.algorithm.on_policy
    assert planner.actor.squash == "tanh"
    planner.solve(
        n_timesteps=48
    )  # three collections: fill the buffer, then two update rounds
    assert planner.replay.size == 48
    assert "critic_loss" in planner.history[-1] and "alpha" in planner.history[-1]
    u = planner.actor.action(np.zeros(2))
    assert -4.0 <= u[0] <= 4.0


def test_squashed_head_log_density_is_finite_outside_the_square():
    from minilink.learning.reinforcement_learning.policy import SquashedGaussianHead

    head = SquashedGaussianHead(n_features=2, m=2, hidden=(4,))
    params = head.init()
    mu = jnp.zeros(2)
    z = jnp.zeros(2)
    for a in ([1.5, 0.0], [-2.0, 0.3], [0.2, -0.4]):
        logp = head.log_prob(params, mu, z, jnp.asarray(a))
        assert bool(jnp.isfinite(logp)), a


def test_replay_buffer_refuses_a_draw_before_any_transition():
    from minilink.learning.reinforcement_learning.collect import ReplayBuffer

    buffer = ReplayBuffer(8, n=2, m=1)
    with pytest.raises(ValueError, match="replay buffer is empty"):
        buffer.sample(jax.random.PRNGKey(0), 4)
    one = {
        "x": jnp.zeros((1, 2)),
        "a": jnp.zeros((1, 1)),
        "reward": jnp.ones(1),
        "x_next": jnp.zeros((1, 2)),
        "terminated": jnp.zeros(1),
    }
    buffer.add(one)
    assert buffer.sample(jax.random.PRNGKey(0), 4)["reward"].shape == (4,)


def test_solve_reports_the_monte_carlo_score_and_rejects_other_criteria():
    prob = problem(horizon=np.inf)
    planner = ReinforcementLearningPlanner(
        prob, dt=0.1, hidden=(8, 8), n_rollouts=4, n_steps_per_update=16, batch_size=32
    )
    solution = planner.solve(n_timesteps=64)
    report = prob.evaluate(
        solution, n_trials=4, episode_length=planner.env.episode_length
    )
    assert np.isfinite(report.mean) and solution.success
    assert 0.0 <= report.feasibility_rate <= 1.0
    assert "truncates" in planner.env.describe()

    worst = PlanningProblem(
        bounded_pendulum(),
        cost=HangCost(),
        U=bounded_pendulum().input_box,
        x0=Uniform([-0.5, -0.5], [0.5, 0.5]),
        criterion="worst_case",
    )
    with pytest.raises(NotImplementedError):
        ReinforcementLearningPlanner(worst, dt=0.1)


def test_planner_trains_with_randomized_parameters():
    from minilink.core.distributions import Particles

    plant = bounded_pendulum()
    prob = PlanningProblem(
        plant,
        cost=HangCost(),
        x0=Uniform([-0.5, -0.5], [0.5, 0.5]),
        distributions={"plant": {"m": Particles([[0.5], [2.0]])}},
        U=plant.input_box,
    )
    planner = ReinforcementLearningPlanner(
        prob, dt=0.1, hidden=(8, 8), n_rollouts=4, n_steps_per_update=16, batch_size=32
    )
    assert (
        planner.env.randomizes_params
        and "randomized params ['m']" in planner.env.describe()
    )
    episode = planner.carry[3]
    assert set(np.unique(np.asarray(episode["plant"]["m"]))) <= {0.5, 2.0}
    planner.solve(n_timesteps=64)
    assert np.all(np.isfinite(np.asarray(planner.carry[0])))


def test_gae_limits_are_the_td_error_and_the_return_minus_the_baseline():
    from minilink.learning.reinforcement_learning import gae

    key = jax.random.PRNGKey(0)
    reward, value, last_value = (
        jax.random.normal(k, shape)
        for k, shape in zip(jax.random.split(key, 3), ((6, 2), (6, 2), (2,)))
    )
    done = jnp.zeros((6, 2)).at[3, 0].set(1.0)
    gamma = 0.9
    value_next = jnp.concatenate([value[1:], last_value[None]])
    delta = reward + gamma * value_next * (1.0 - done) - value

    np.testing.assert_allclose(gae(delta, done, gamma, 0.0), delta)
    G, returns = last_value, []
    for k in reversed(range(6)):
        G = reward[k] + gamma * G * (1.0 - done[k])
        returns.append(G)
    returns = jnp.stack(returns[::-1])
    # The two sums accumulate in another order: equal to the draws' precision
    # (float32 when the test runs before anything enables JAX's float64)
    rtol = max(1e-7, 10 * float(jnp.finfo(reward.dtype).eps))
    np.testing.assert_allclose(
        gae(delta, done, gamma, 1.0), returns - value, rtol=rtol, atol=1e-12
    )


def test_stochastic_policy_and_critics_take_one_state_or_a_batch():
    planner = ReinforcementLearningPlanner(
        problem(horizon=np.inf),
        dt=0.1,
        hidden=(8,),
        n_rollouts=2,
        n_steps_per_update=8,
        batch_size=16,
    )
    pi, V = planner.exploration_policy, planner.critic
    theta, w = planner.algorithm.params(planner.train_state).values()
    x = jnp.array([[0.1, 0.2], [-0.3, 0.4], [0.5, -0.6]])
    keys = jax.random.split(jax.random.PRNGKey(1), 3)

    a = pi.sample(theta, x, keys)
    logp = pi.log_prob(theta, x, a)
    assert a.shape == (3, 1) and logp.shape == (3,)
    for i in range(3):
        np.testing.assert_allclose(pi.sample(theta, x[i], keys[i]), a[i])
        np.testing.assert_allclose(pi.log_prob(theta, x[i], a[i]), logp[i])
        np.testing.assert_allclose(V.value(w, x[i]), V.value(w, x)[i])
    # the plant input of a normalized action spans the port bounds
    np.testing.assert_allclose(pi.input(jnp.array([1.0])), [4.0])
    np.testing.assert_allclose(pi.input(jnp.array([-3.0])), [-4.0])
    assert pi.deterministic is planner.actor
    assert pi.actor is planner.actor


def test_cost_to_go_comes_from_the_critic_only_when_the_discounts_match():
    prob = PlanningProblem(
        bounded_pendulum(),
        cost=HangCost(),
        U=bounded_pendulum().input_box,
        x0=Uniform([-0.5, -0.5], [0.5, 0.5]),
        discount_rate=1.0,
    )
    planner = ReinforcementLearningPlanner(
        prob, dt=0.1, hidden=(8, 8), n_rollouts=4, n_steps_per_update=16, batch_size=32
    )
    solution = planner.solve(n_timesteps=64)
    x = np.array([0.2, 0.0])
    w = planner.algorithm.params(planner.train_state)["critic"]

    # The critic is a field of the state, J(x) = −V_w(x), its weights its numbers
    J = solution.cost_to_go
    assert isinstance(J, Field) and J.params is w
    np.testing.assert_allclose(J(x), -float(planner.critic.value(w, jnp.asarray(x))))
    assert J.value(np.stack([x, -x])).shape == (2,)
    grads = jax.grad(lambda p: J.value(jnp.asarray(x), params=p))(J.params)
    leaves = jax.tree_util.tree_leaves(grads)
    assert leaves and all(bool(jnp.all(jnp.isfinite(g))) for g in leaves)

    # It reads x alone: the planner reads it at any time
    assert planner.cost_to_go(x, t=3.0) == planner.cost_to_go(x)

    # the same problem trained at another discount estimates something else
    other = ReinforcementLearningPlanner(
        prob,
        dt=0.1,
        hidden=(8, 8),
        n_rollouts=4,
        n_steps_per_update=16,
        batch_size=32,
        gamma=0.5,
    )
    assert other.solve(n_timesteps=64).cost_to_go is None
    with pytest.raises(
        ValueError,
        match="ReinforcementLearningPlanner's solution carries no cost-to-go",
    ):
        other.cost_to_go(x)


def test_angle_features_map_each_angle_to_its_cosine_and_sine():
    from minilink.control import angle_features

    features = angle_features([0], scales={1: 0.1})
    x = np.array([np.pi / 3, 4.0])

    # z = [cos θ, sin θ, 0.1 ω]: periodic in θ, the rate scaled, on NumPy and under jit
    z = features(x)
    np.testing.assert_allclose(z, [0.5, np.sqrt(3) / 2, 0.4])
    np.testing.assert_allclose(features(x + [2 * np.pi, 0.0]), z, atol=1e-12)
    np.testing.assert_allclose(jax.jit(features)(jnp.asarray(x)), z, atol=1e-12)


def test_the_collector_draws_each_episode_at_its_own_policy_seed():
    """The carry holds one policy seed per plant; a finished episode draws a fresh one."""
    planner = ReinforcementLearningPlanner(
        problem(horizon=np.inf),
        dt=0.1,
        episode_length=0.3,
        hidden=(8, 8),
        n_rollouts=4,
        n_steps_per_update=8,
        batch_size=32,
    )
    seeds = np.asarray(planner.carry[4])
    assert seeds.shape == (4,) and len(set(seeds.tolist())) == 4
    planner.solve(n_timesteps=32)
    assert not np.array_equal(np.asarray(planner.carry[4]), seeds)


def test_the_record_states_a_training_discount_that_is_not_the_scored_one():
    """The problem's discount by default; an override is a training choice the record names."""
    kwargs = dict(
        dt=0.1, hidden=(8, 8), n_rollouts=2, n_steps_per_update=8, batch_size=16
    )
    prob = problem(horizon=np.inf, discount_rate=0.5)
    derived = ReinforcementLearningPlanner(prob, **kwargs).solve(n_timesteps=16).record
    assert derived.gamma == derived.problem_gamma == np.exp(-prob.discount_rate * 0.1)
    assert not derived.discount_differs and "evaluated at" not in str(derived)

    override = ReinforcementLearningPlanner(prob, gamma=0.9, **kwargs)
    record = override.solve(n_timesteps=16).record
    assert record.gamma == 0.9 and record.discount_differs
    assert "trained at gamma=0.9" in str(record)


class GridWalker(StepSystem):
    """A walker on a 7 × 7 grid of cells: ``x_{k+1} = x_k + round(u_k)``, a move to a neighbour or none, clipped to the grid."""

    def __init__(self):
        super().__init__(state_dim=2, input_dim=2, output_dim=2)
        self.state.lower[:] = [0.0, 0.0]
        self.state.upper[:] = [6.0, 6.0]
        self.inputs["u"].lower[:] = [-1.0, -1.0]
        self.inputs["u"].upper[:] = [1.0, 1.0]

    def step(self, x, u, k=0, params=None):
        xp = array_module(x)

        x_next = xp.clip(x + xp.round(u), 0.0, 6.0)

        return x_next


class MovesLeft(StepCost):
    """``c = max |x − goal|``: the moves left to the goal, diagonal moves allowed."""

    def __init__(self, goal):
        self.params = {"goal": np.asarray(goal, dtype=float)}

    def c(self, x, u, k=0, params=None):
        params = self.params if params is None else params
        xp = array_module(x)

        c = xp.max(xp.abs(x - params["goal"]))

        return c

    def h(self, x, k=0, params=None):
        return 0.0 * x[0]


def grid_world(**fields):
    walker = GridWalker()
    return StepPlanningProblem(
        walker,
        cost=MovesLeft([5.0, 3.0]),
        x0=[0.0, 0.0],
        X=walker.state.box,
        U=walker.input_box,
        **fields,
    )


def test_an_undiscounted_grid_world_trains_at_the_default_discount_in_ticks():
    with pytest.warns(UserWarning, match="ticks; declare gamma on the step problem"):
        planner = ReinforcementLearningPlanner(
            grid_world(),
            n_rollouts=2,
            n_steps_per_update=8,
            hidden=(4,),
            episode_length=6,
        )
    assert planner.gamma == 0.99 and planner.env.model.gamma == 1.0
    with pytest.raises(ValueError, match="own clock"):
        ReinforcementLearningPlanner(grid_world(gamma=0.9), dt=0.1, hidden=(4,))


def test_the_advantage_stops_at_a_truncation():
    pytest.importorskip("jax")
    import jax.numpy as jnp

    class Zero:
        def value(self, w, x):
            return jnp.zeros(x.shape[:-1])

    # V = 0, r = 1, 2; the first transition ends a truncated episode
    batch = {
        "x": jnp.zeros((2, 1, 1)),
        "x_next": jnp.zeros((2, 1, 1)),
        "reward": jnp.array([[1.0], [2.0]]),
        "terminated": jnp.zeros((2, 1)),
        "done": jnp.array([[1.0], [0.0]]),
    }
    A, _ = advantages(Zero(), None, batch, 0.9, 0.8)
    np.testing.assert_allclose(A[:, 0], [1.0, 2.0])


def test_the_replay_buffer_draws_what_was_written():
    pytest.importorskip("jax")
    import jax

    buffer = ReplayBuffer(100, 1, 1)
    one = np.ones((2, 1))
    buffer.add(
        {
            "x": one,
            "a": one,
            "reward": one[:, 0],
            "x_next": one,
            "terminated": one[:, 0],
        }
    )
    assert np.all(buffer.sample(jax.random.PRNGKey(0), 50)["reward"] == 1.0)


def test_the_terminal_cost_is_discounted_one_tick_past_the_last_stage():
    # g = 0, h = x², x held at 2, e^{−ρ dt} = ½: the last reward is −½ · 4
    plant = LTISystem([[0.0]], [[1.0]])
    cost = QuadraticCost(np.zeros((1, 1)), np.zeros((1, 1)), S=np.eye(1))
    problem = PlanningProblem(
        plant, x0=[2.0], cost=cost, horizon=0.5, discount_rate=2.0 * np.log(2.0)
    )
    env = RolloutEnvironment(problem, dt=0.5, backend="numpy")
    _, _, reward, terminated, _ = env.step(np.array([2.0]), np.zeros(1), 0.0, None)
    assert terminated and reward == pytest.approx(-2.0)


def test_a_finished_episode_restarts_its_clock():
    pytest.importorskip("jax")
    import jax

    env = small_rl_planner().env
    keys = jax.random.split(jax.random.PRNGKey(0), 3)
    carry = (np.array([9.0, 9.0]), 7.0, -3.0, {}, 0)
    x, t, ep_return, _, _ = restart_finished_episodes(env, carry, True, *keys)
    assert float(t) == 0.0 and float(ep_return) == 0.0
    np.testing.assert_allclose(x, [0.1, 0.0], atol=1e-6)
