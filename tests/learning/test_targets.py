"""The losses of the learning updates, worked out by hand on two transitions."""

import pytest

pytest.importorskip("jax")

import jax
import jax.numpy as jnp
import numpy as np
from scipy.stats import norm

from minilink.learning.reinforcement_learning.algorithms.ppo import PPO
from minilink.learning.reinforcement_learning.algorithms.sac import SAC
from minilink.learning.reinforcement_learning.collect import advantages
from minilink.learning.reinforcement_learning.policy import (
    GaussianHead,
    SquashedGaussianHead,
)

pytestmark = pytest.mark.jax


class TableCritic:
    """The critic ``V = w x``, or ``Q = w x + 2 a``."""

    def value(self, w, x, a=None):
        return w * x if a is None else w * x + 2.0 * a


class NoisyPolicy:
    """A policy ``a = θ x`` of the constant log-probability ``ln π = −1.5``, entropy 0.7."""

    m = 1

    def log_prob(self, theta, x, a):
        return jnp.full_like(x, -1.5)

    def entropy(self, theta, x):
        return jnp.full_like(x, 0.7)

    def sample_and_log_prob(self, theta, x, keys):
        return theta * x, jnp.full_like(x, -1.5)


def test_an_episode_cut_by_the_clock_keeps_its_value_and_a_terminal_state_has_none():
    # Three plants, one step each: running on, stopped by the clock, ended in a terminal state
    batch = {
        "x": jnp.array([[1.0, 1.0, 1.0]]),
        "x_next": jnp.array([[2.0, 2.0, 2.0]]),
        "reward": jnp.array([[0.3, 0.3, 0.3]]),
        "terminated": jnp.array([[0.0, 0.0, 1.0]]),
        "done": jnp.array([[0.0, 1.0, 1.0]]),
    }

    advantage, returns = advantages(TableCritic(), 5.0, batch, gamma=0.9, lam=0.8)

    # r + γ V(x') − V(x), with V(x) = 5 x
    np.testing.assert_allclose(advantage, [[4.3, 4.3, -4.7]], rtol=1e-6)
    np.testing.assert_allclose(returns, [[9.3, 9.3, 0.3]], rtol=1e-6)


def soft_actor_critic(learning_rate, target_entropy=None):
    """An algorithm on the tables above, its state and two transitions, the second terminal."""
    algorithm = SAC(
        learning_rate=learning_rate, gamma=0.9, tau=0.25, target_entropy=target_entropy
    )
    algorithm.policy = NoisyPolicy()
    algorithm.critic = TableCritic()
    w = {"q1": jnp.asarray(5.0), "q2": jnp.asarray(6.0)}
    theta = jnp.asarray(0.0)
    log_alpha = jnp.log(jnp.asarray(0.4))
    init = algorithm.optimizer.init
    state = {
        "params": {"policy": theta, "critic": w},
        "target": {"q1": jnp.asarray(3.0), "q2": jnp.asarray(4.0)},
        "log_alpha": log_alpha,
        "opt": {"actor": init(theta), "critic": init(w), "alpha": init(log_alpha)},
    }
    batch = {
        "x": jnp.array([1.0, 1.0]),
        "a": jnp.array([0.0, 0.0]),
        "reward": jnp.array([0.3, 0.3]),
        "x_next": jnp.array([2.0, 2.0]),
        "terminated": jnp.array([0.0, 1.0]),
    }

    return algorithm, state, batch


def test_the_soft_bellman_target_adds_the_entropy():
    """``y = r + γ (1 − terminated) (min Q' − α ln π)``, read from the critics' loss at rest."""
    algorithm, state, batch = soft_actor_critic(learning_rate=0.0)

    _, stats = algorithm.update(state, batch, jax.random.PRNGKey(0))

    # min Q' = 3·2, and the entropy adds 0.4·1.5
    y = np.array([0.3 + 0.9 * (6.0 + 0.6), 0.3])
    loss = np.mean((5.0 - y) ** 2) + np.mean((6.0 - y) ** 2)
    np.testing.assert_allclose(stats["critic_loss"], loss, rtol=1e-5)
    np.testing.assert_allclose(stats["actor_loss"], 0.4 * -1.5 - 5.0, rtol=1e-5)
    np.testing.assert_allclose(stats["entropy"], 1.5)


@pytest.mark.parametrize("target_entropy, direction", [(2.0, 1.0), (None, -1.0)])
def test_a_soft_actor_critic_step_raises_the_value_and_holds_the_entropy(
    target_entropy, direction
):
    """The first Adam step is the learning rate, down each loss's slope."""
    algorithm, state, batch = soft_actor_critic(0.01, target_entropy)

    after, _ = algorithm.update(state, batch, jax.random.PRNGKey(0))

    # The action moves up Q = w x + 2 a; the temperature rises when the entropy, 1.5, is
    # under its target (−1 by default)
    np.testing.assert_allclose(after["params"]["policy"], 0.01, rtol=1e-3)
    step = after["log_alpha"] - state["log_alpha"]
    np.testing.assert_allclose(step, 0.01 * direction, rtol=1e-3)

    # The target critics follow at the rate τ
    w = after["params"]["critic"]["q1"]
    np.testing.assert_allclose(after["target"]["q1"], 0.75 * 3.0 + 0.25 * w, rtol=1e-6)


def test_the_clipped_surrogate_loss():
    """Two samples, their likelihood ratios outside the clip on either side."""
    algorithm = PPO(clip_range=0.2, vf_coef=0.5, ent_coef=0.01)
    algorithm.policy = NoisyPolicy()
    algorithm.critic = TableCritic()
    ratio = np.array([1.5, 0.6])
    minibatch = {
        "x": jnp.array([1.0, 2.0]),
        "a": jnp.array([0.0, 0.0]),
        "logp": jnp.asarray(-1.5 - np.log(ratio)),
        "advantage": jnp.array([4.0, 1.0]),
        "return": jnp.array([5.5, 9.0]),
    }

    loss, stats = algorithm.loss({"policy": 0.0, "critic": 5.0}, minibatch)

    # The advantages normalize to 1 and −1: min(1.5, 1.2) and min(−0.6, −0.8)
    np.testing.assert_allclose(stats["policy_loss"], -(1.2 - 0.8) / 2.0, rtol=1e-5)
    np.testing.assert_allclose(stats["value_loss"], (0.5**2 + 1.0**2) / 2.0, rtol=1e-6)
    np.testing.assert_allclose(
        stats["approx_kl"], np.mean(ratio - 1.0 - np.log(ratio)), rtol=1e-5
    )
    np.testing.assert_allclose(loss, -0.2 + 0.5 * 0.625 - 0.01 * 0.7, rtol=1e-5)


def test_the_gaussian_head_has_the_density_of_its_draws():
    head = GaussianHead(2)
    params = {"log_std": jnp.log(jnp.array([0.5, 3.0]))}
    law = norm([0.3, -0.7], [0.5, 3.0])
    mu, a = jnp.array([0.3, -0.7]), jnp.array([1.1, 0.4])

    logp = head.log_prob(params, mu, None, a)

    np.testing.assert_allclose(logp, law.logpdf(a).sum(), rtol=1e-5)
    np.testing.assert_allclose(
        head.entropy(params, None), law.entropy().sum(), rtol=1e-5
    )


def test_the_squashed_head_has_the_density_of_its_draws():
    """``p(a) = p_N(atanh a) |d atanh/da|``, the slope by central differences."""
    head = SquashedGaussianHead(3, 2, hidden=(4,))
    params, z = head.init(), jnp.array([0.2, -0.4, 0.9])
    mu = jnp.array([0.3, -0.7])
    sigma = np.exp(head.log_std(params, z))

    a, logp = head.sample_and_log_prob(params, mu, z, jax.random.PRNGKey(4))

    a = np.asarray(a, dtype=float)
    slope = (np.arctanh(a + 1e-6) - np.arctanh(a - 1e-6)) / 2e-6
    expected = np.sum(norm(mu, sigma).logpdf(np.arctanh(a)) + np.log(slope))
    np.testing.assert_allclose(logp, expected, rtol=1e-3)
    np.testing.assert_allclose(head.log_prob(params, mu, z, a), expected, rtol=1e-3)
