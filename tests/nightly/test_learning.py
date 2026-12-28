"""Diffusion and regression on two answers."""

import pytest

pytest.importorskip("jax")

import time

import numpy as np
import pytest

from minilink.core.distributions import CounterKey
from minilink.learning.imitation import (
    Diffusion,
    Regression,
)


@pytest.fixture(autouse=True)
def no_wall_clock(monkeypatch):
    """The live loop does not wait for the wall clock."""
    monkeypatch.setattr(time, "sleep", lambda s: None)


# Demonstrations


# Models


@pytest.mark.slow
def test_regression_gives_the_mean_of_two_answers_and_diffusion_one_of_them():
    from minilink.learning.imitation.planner import train

    # The expert answers ±0.5, whatever the state
    rng = np.random.default_rng(0)
    z = rng.normal(size=(2000, 1))
    a = 0.5 * rng.choice([-1.0, 1.0], size=(2000, 1))
    numbers = dict(n_iterations=2000, batch_size=128, learning_rate=1e-3, seed=0)

    regression = Regression(1, 1, hidden=(32,))
    theta, _ = train(regression.loss, regression.init(), z, a, **numbers)
    mean = regression.sample(theta, np.zeros(1), CounterKey(0, 0))

    diffusion = Diffusion(1, 1, hidden=(64, 64))
    theta, _ = train(diffusion.loss, diffusion.init(), z, a, **numbers)
    draws = np.array(
        [diffusion.sample(theta, np.zeros(1), CounterKey(0, k))[0] for k in range(200)]
    )

    assert abs(mean[0]) < 0.15
    assert np.mean(np.abs(np.abs(draws) - 0.5) < 0.15) > 0.7
    assert 0.3 < np.mean(draws > 0) < 0.7


# The receding-horizon policy


# The planner
