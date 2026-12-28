"""Distributions and their draws."""

import numpy as np
import pytest

from minilink.core.distributions import (
    Particles,
    threefry_2x32,
)


def test_threefry_matches_the_random123_vectors():
    key = np.array(
        [[0, 0xFFFFFFFF, 0x13198A2E], [0, 0xFFFFFFFF, 0x03707344]], dtype=np.uint32
    )
    count = np.array(
        [[0, 0xFFFFFFFF, 0x243F6A88], [0, 0xFFFFFFFF, 0x85A308D3]], dtype=np.uint32
    )
    x0, x1 = threefry_2x32((key[0], key[1]), (count[0], count[1]))
    assert x0.tolist() == [0x6B200159, 0x1CB996FC, 0xC4923A9C]
    assert x1.tolist() == [0x99BA4EFE, 0xBB002BE7, 0x483DF7A0]


def noisy_plant():
    """A pendulum with white noise on its sensor and its action port exported."""
    from minilink import DiagramSystem, NoisyPendulum, WhiteNoise

    plant = DiagramSystem()
    plant.add_subsystem(NoisyPendulum(), "plant")
    plant.add_subsystem(WhiteNoise(seed=5), "sensor_noise")
    plant.connect("sensor_noise", "y", "plant", "n")
    plant.add_input_port("u", dim=1)
    plant.connect("input", "u", "plant", "u")
    return plant


def test_the_rollout_environment_warns_about_noise_it_never_sees():
    import warnings

    from minilink import NoisyPendulum
    from minilink.blocks.sources import WhiteNoise
    from minilink.core.costs import QuadraticCost
    from minilink.core.distributions import Uniform
    from minilink.planning.environment import RolloutEnvironment
    from minilink.planning.problems import PlanningProblem

    def problem(sys, **disturbances):
        return PlanningProblem(
            sys,
            cost=QuadraticCost.from_system(sys),
            horizon=1.0,
            x0=Uniform([-0.5, -0.5], [0.5, 0.5]),
            disturbances=disturbances or None,
            U=sys.input_box,
        )

    cases = [
        (problem(NoisyPendulum(), d=WhiteNoise(1, psd=0.01, sample_period=0.1)), None),
        (
            problem(NoisyPendulum(), n=WhiteNoise(1, psd=0.01, sample_period=0.1)),
            "never calls h",
        ),
        (problem(noisy_plant()), "fixed seed"),
    ]
    for prob, expected in cases:
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            RolloutEnvironment(prob, dt=0.1, backend="numpy")
        messages = [str(w.message) for w in caught]
        if expected is None:
            assert not any("never calls h" in m or "fixed seed" in m for m in messages)
        else:
            assert any(expected in m for m in messages), messages


def test_a_law_reads_its_numbers_from_params():
    from minilink import Gaussian, Uniform
    from minilink.core.distributions import Particles

    law = Gaussian([0.0, 1.0], [1.0, 0.5])
    assert set(law.params) == {"mean", "std"}
    np.testing.assert_array_equal(law.cov, np.diag([1.0, 0.25]))
    wider = {"mean": law.mean, "std": 2.0 * law.std}
    np.testing.assert_allclose(
        law.sample(3, 4, wider) - law.mean, 2.0 * (law.sample(3, 4) - law.mean)
    )

    np.testing.assert_allclose(Uniform([0.0], [1.0]).cov, [[1.0 / 12.0]])
    points = np.array([[0.0, 0.0], [2.0, 4.0]])
    np.testing.assert_allclose(Particles(points).cov, [[1.0, 2.0], [2.0, 4.0]])


def test_a_full_covariance_is_drawn_through_its_cholesky_factor():
    from minilink import Gaussian

    cov = np.array([[1.0, 0.8], [0.8, 1.0]])
    law = Gaussian(np.zeros(2), cov=cov)
    assert set(law.params) == {"mean", "cov"}
    draws = law.sample(0, 20000)
    np.testing.assert_allclose(np.cov(draws, rowvar=False), cov, atol=0.03)
    with pytest.raises(ValueError, match="one spread"):
        Gaussian(np.zeros(2), std=1.0, cov=cov)


def test_a_sampled_sensor_holds_draws_of_its_datasheet_law():
    from minilink import Gaussian
    from minilink.blocks import NoiseSource

    R_d = np.array([[0.04, 0.01], [0.01, 0.09]])
    sensor = NoiseSource(Gaussian(np.zeros(2), cov=R_d), sample_period=0.02, seed=4)
    assert set(sensor.params) == {"seed", "sample_period", "law"} and sensor.dim == 2

    # The twin: the samples' covariance is the datasheet's, each sample held over Δ
    t = 0.02 * np.arange(4000) + 0.005
    w = np.array([sensor.h(None, None, tk) for tk in t])
    np.testing.assert_allclose(np.cov(w, rowvar=False), R_d, atol=0.006)
    np.testing.assert_array_equal(
        sensor.h(None, None, 0.021), sensor.h(None, None, 0.039)
    )

    # The law's numbers are parameters; no seed is the mean; a period is a hint
    quiet = dict(sensor.params, law={"mean": np.zeros(2), "cov": 0.25 * R_d})
    np.testing.assert_allclose(
        sensor.h(None, None, 0.1, quiet), 0.5 * sensor.h(None, None, 0.1)
    )
    np.testing.assert_array_equal(
        sensor.h(None, None, 0.1, dict(sensor.params, seed=None)), [0.0, 0.0]
    )
    assert sensor.solver_info["sample_period"] == 0.02


@pytest.mark.jax
def test_a_noise_source_is_the_same_signal_on_both_backends():
    pytest.importorskip("jax")
    from minilink import Uniform
    from minilink.blocks import NoiseSource
    from minilink.core.backends import ensure_jax_x64

    jax = ensure_jax_x64()
    noise = NoiseSource(Uniform([-0.005], [0.005]), sample_period=0.02, seed=3)
    t = 0.02 * np.arange(20) + 0.01
    on_numpy = np.array([noise.h(None, None, tk) for tk in t])
    on_jax = jax.vmap(lambda tk: noise.h(jax.numpy.zeros(0), jax.numpy.zeros(0), tk))(t)
    np.testing.assert_array_equal(np.asarray(on_jax), on_numpy)
    assert np.all(np.abs(on_numpy) <= 0.005)


def test_the_rollout_refuses_a_source_it_cannot_feed():
    from minilink import Pendulum
    from minilink.blocks.sources import WhiteNoise
    from minilink.core.costs import QuadraticCost
    from minilink.planning.environment import (
        RolloutEnvironment,
        episode_seed,
    )
    from minilink.planning.problems import PlanningProblem

    sys = Pendulum()
    problem = PlanningProblem(
        sys,
        cost=QuadraticCost.from_system(sys),
        horizon=1.0,
        disturbances={"n": WhiteNoise(2, psd=0.1)},
    )
    with pytest.raises(ValueError, match="no port on"):
        RolloutEnvironment(problem, dt=0.1, backend="numpy")

    # An integer key gives each port its own seed
    assert episode_seed(5, "d") != episode_seed(5, "n")
    assert episode_seed(5, "d") == episode_seed(5, "d")


def test_the_nominal_problem_is_the_problem_at_its_means():
    from minilink import Pendulum, PlanningProblem, QuadraticCost
    from minilink.blocks.sources import NoiseSource
    from minilink.core.distributions import Gaussian, Uniform

    plant = Pendulum()
    m_own = plant.params["m"]
    problem = PlanningProblem(
        plant,
        horizon=1.0,
        cost=QuadraticCost.from_system(plant),
        x0=Gaussian([0.5, 0.0], [0.1, 0.1]),
        distributions={"plant": {"m": Uniform([1.2], [1.6])}},
        disturbances={
            "d": NoiseSource(Gaussian([0.3], [1.0]), sample_period=0.1, seed=4)
        },
    )

    # realize(None): every law at its mean, every seed None
    tree = problem.realize(None, 2)
    np.testing.assert_allclose(tree["x0"], [[0.5, 0.0], [0.5, 0.0]])
    np.testing.assert_allclose(tree["plant"]["m"], [1.4, 1.4])
    assert tree["disturbance"]["seed"] is None

    # nominal(): that tree in a copy, the caller's plant untouched
    nominal = problem.nominal()
    assert not nominal.is_stochastic
    np.testing.assert_allclose(nominal.x0, [0.5, 0.0])
    assert float(np.squeeze(nominal.sys.params["m"])) == pytest.approx(1.4)
    assert plant.params["m"] == m_own and nominal.sys is not plant
    source = nominal.disturbances["d"]
    assert source.params["seed"] is None
    np.testing.assert_allclose(source.h(None, None, 0.35), [0.3])  # the mean signal
    assert problem.disturbances["d"].params["seed"] == 4


def test_a_jax_key_draws_every_particle():
    jax = pytest.importorskip("jax")

    draws = Particles([[0.0], [1.0], [2.0]]).sample(jax.random.PRNGKey(0), 3000)
    share = [np.mean(np.asarray(draws) == p) for p in (0.0, 1.0, 2.0)]
    np.testing.assert_allclose(share, 1.0 / 3.0, atol=0.05)
