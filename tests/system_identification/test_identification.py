"""Parameters fitted to trajectories."""

import warnings

import numpy as np
import pytest

from minilink import PID, Pendulum, Sine, Trajectory
from minilink.core.system import DynamicSystem
from minilink.system_identification import identify

TRUE = {"m": 1.3, "l": 0.8, "d": 0.25}
WRT = ["m", "l", "d"]
BACKENDS = ["numpy", pytest.param("jax", marks=pytest.mark.jax)]


def true_pendulum():
    plant = Pendulum()
    plant.params.update(TRUE)
    return plant


def recorded_trajectories(durations=(3.0, 2.0), noise=0.0):
    """Trajectories of the true pendulum under chirps held over each sample."""
    rng = np.random.default_rng(0)
    trajectories = []
    for i, tf in enumerate(durations):
        t = np.linspace(0.0, tf, round(tf / 0.02) + 1)
        u = 1.5 * np.sin((1 + i) * t + 0.4 * t**2)[None]
        x0 = np.array([0.5 * (i + 1), 0.0])
        traj = true_pendulum().compute_trajectory(
            tf=tf, u=u, x0=x0, n_samples=t.size, solver="rk4"
        )
        x = traj.x + noise * rng.standard_normal(traj.x.shape)
        trajectories.append(Trajectory(t=t, x=x, u=u))
    return trajectories


def numbers(sys, names=WRT):
    return [sys.params[name] for name in names]


def test_one_trajectory_and_one_name_stand_for_a_list():
    model = true_pendulum()
    model.params["l"] = 1.1
    fitted = identify(model, recorded_trajectories()[0], "l", backend="numpy")
    assert fitted.params["l"] == pytest.approx(TRUE["l"], rel=1e-3)


def test_bounds_hold():
    bounds = {"m": (None, 1.1)}
    # The bound keeps the model away from the trajectories, and the warning says so
    with pytest.warns(UserWarning, match="misses the trajectories"):
        fitted = identify(
            Pendulum(),
            recorded_trajectories(),
            ["m", "d"],
            bounds=bounds,
            backend="numpy",
        )
    assert fitted.params["m"] == pytest.approx(1.1, abs=1e-6)


@pytest.mark.parametrize("loop", ["sampled", "continuous"])
def test_the_plant_is_fitted_from_a_loops_trajectory(loop):
    plant = true_pendulum()
    plant.x0 = np.array([1.0, 0.0])
    pid = PID(Kp=5.0, Ki=0.0, Kd=1.0)
    if loop == "sampled":
        trajectory = (pid % 0.02 @ plant).compute_rollout(150).of("plant")
        hold = "zoh"
    else:
        closed_loop = Sine() >> (pid @ plant)
        traj = closed_loop.compute_trajectory(tf=3.0, n_samples=151, solver="rk4")
        trajectory = traj.of("plant")
        hold = "linear"

    fitted = identify(Pendulum(), trajectory, WRT, hold=hold, backend="numpy")
    np.testing.assert_allclose(numbers(fitted), list(TRUE.values()), rtol=0.02)


@pytest.mark.parametrize("backend", BACKENDS)
def test_parameters_the_trajectories_do_not_separate_are_named(backend):
    # The motion reads m, l and I through m l² + I and m l alone
    with pytest.warns(UserWarning, match="do not separate m, l, I:"):
        identify(
            Pendulum(), recorded_trajectories(), ["m", "l", "I", "d"], backend=backend
        )


@pytest.mark.jax
def test_noise_alone_does_not_warn_and_a_short_noisy_trajectory_does():
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        identify(Pendulum(), recorded_trajectories((5.0, 4.0, 3.0), noise=0.2), WRT)
    with pytest.warns(UserWarning, match="leave .*d.* uncertain"):
        identify(Pendulum(), recorded_trajectories((1.5,), noise=0.02), WRT)


def test_wrong_data_and_wrong_names_are_refused():
    trajectories = recorded_trajectories()
    traj = trajectories[0]
    with pytest.raises(ValueError, match="1 states and 1 inputs"):
        identify(Pendulum(), Trajectory(t=traj.t, x=traj.x[:1], u=traj.u), WRT)
    with pytest.raises(ValueError, match="not finite"):
        identify(Pendulum(), Trajectory(t=traj.t, x=traj.x * np.nan, u=traj.u), WRT)
    with pytest.raises(ValueError, match="one common period"):
        identify(Pendulum(), [traj, trajectories[1].resample(n_samples=31)], WRT)
    with pytest.raises(KeyError, match="mass"):
        identify(Pendulum(), trajectories, ["mass"])
    with pytest.raises(ValueError, match="n_steps"):
        identify(Pendulum(), trajectories, WRT, n_steps=0)
    with pytest.raises(ValueError, match="bounds of 'd'.*leave it out of wrt"):
        identify(Pendulum(), trajectories, WRT, bounds={"d": (0.3, 0.3)})
    with pytest.raises(ValueError, match="starts"):
        identify(Pendulum(), trajectories, WRT, starts="free")
    with pytest.raises(TypeError, match="continuous system"):
        identify(PID() % 0.02 @ Pendulum(), trajectories, ["plant.m"])


def test_each_segment_starts_at_its_own_time():
    class Ramp(DynamicSystem):  # ẋ = a t
        def __init__(self):
            super().__init__(1, input_dim=1)
            self.params = {"a": 1.0}

        def f(self, x, u, t=0, params=None):
            params = self.params if params is None else params
            return params["a"] * t + 0.0 * u

    # x = ½ a t² with a = 3, cut into segments of 5 periods
    t = np.linspace(0.0, 2.0, 21)
    traj = Trajectory(t=t, x=1.5 * t[None, :] ** 2, u=np.zeros((1, 21)))
    fitted = identify(Ramp(), traj, "a", n_steps=5, starts="recorded", backend="numpy")
    assert fitted.params["a"] == pytest.approx(3.0, rel=1e-6)


class Rate(DynamicSystem):
    """ẋ = a u."""

    def __init__(self):
        super().__init__(1, input_dim=1)
        self.params = {"a": 1.0}

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        return params["a"] * u


def test_the_shorter_last_segment_is_fitted_too():
    # ẋ = a u, a = 3, moved only on the last 2 of 8 periods
    u = np.array([[0.0] * 6 + [1.0] * 3])
    x = 3.0 * 0.1 * np.array([[0.0] * 7 + [1.0, 2.0]])
    traj = Trajectory(t=0.1 * np.arange(9), x=x, u=u)
    fitted = identify(Rate(), traj, "a", n_steps=3, starts="recorded", backend="numpy")
    assert fitted.params["a"] == pytest.approx(3.0, rel=1e-6)


@pytest.mark.filterwarnings("ignore")
def test_an_error_that_repeats_widens_the_uncertainty():
    # x = a t with a = 0.2 over 20 s. White noise of deviation σ = 4 leaves
    # σ_a = σ / √(Σ t²) = 0.024, 12 % of a; correlated by ρ = 0.9 it leaves
    # √((1 + ρ) / (1 − ρ)) = 4.4 times more, over the 20 % that warns
    t = 0.1 * np.arange(201)
    w = np.random.default_rng(3).standard_normal(201)
    e = np.zeros(201)
    for k in range(1, 201):
        e[k] = 0.9 * e[k - 1] + np.sqrt(1.0 - 0.9**2) * 4.0 * w[k]
    traj = Trajectory(t=t, x=(0.2 * t + e)[None], u=np.ones((1, 201)))
    sys = Rate()
    sys.params["a"] = 0.2
    with pytest.warns(UserWarning, match="uncertain"):
        identify(sys, traj, "a", starts="recorded", backend="numpy")
