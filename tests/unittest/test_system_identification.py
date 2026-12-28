"""System identification: a system's parameters recovered from its recorded trajectories."""

import warnings

import numpy as np
import pytest

from minilink import PID, Pendulum, Sine, Trajectory
from minilink.catalog import CartPole, DynamicBicycle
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


@pytest.mark.parametrize("backend", BACKENDS)
@pytest.mark.parametrize("n_steps", [None, 40])
def test_the_parameters_are_recovered_from_trajectories_of_two_lengths(
    backend, n_steps
):
    model = Pendulum()
    before = dict(model.params)

    fitted = identify(
        model, recorded_trajectories(), WRT, n_steps=n_steps, backend=backend
    )

    assert isinstance(fitted, Pendulum)
    np.testing.assert_allclose(numbers(fitted), list(TRUE.values()), rtol=1e-3)
    assert model.params == before
    assert all(isinstance(value, float) for value in numbers(fitted))


def test_one_trajectory_and_one_name_stand_for_a_list():
    model = true_pendulum()
    model.params["l"] = 1.1
    fitted = identify(model, recorded_trajectories()[0], "l", backend="numpy")
    assert fitted.params["l"] == pytest.approx(TRUE["l"], rel=1e-3)


@pytest.mark.jax
def test_noise_leaves_the_parameters_close():
    fitted = identify(
        Pendulum(), recorded_trajectories((5.0, 4.0, 3.0), noise=0.01), WRT
    )
    np.testing.assert_allclose(numbers(fitted), list(TRUE.values()), rtol=0.1)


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


@pytest.mark.jax
def test_a_diagram_is_fitted_and_returned_whole():
    loop = PID(Kp=5.0, Ki=0.0, Kd=1.0) @ true_pendulum()
    r = np.sin(np.linspace(0.0, 3.0, 151))[None]
    traj = loop.compute_trajectory(tf=3.0, u=r, n_samples=151, solver="rk4", dt=None)

    model = PID(Kp=5.0, Ki=0.0, Kd=1.0) @ Pendulum()
    fitted = identify(model, traj, [f"plant.{name}" for name in WRT])

    np.testing.assert_allclose(
        [fitted.params["plant"][name] for name in WRT], list(TRUE.values()), rtol=1e-2
    )
    # The block inside the copy holds the fitted numbers, the original its own
    assert fitted.subsystems["plant"].params["m"] == fitted.params["plant"]["m"]
    assert model.params["plant"]["m"] == 1.0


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


class DrivenDecay(DynamicSystem):
    """``ẋ = −a x + sin(t)``: a model that reads the time."""

    def __init__(self, a):
        super().__init__(state_dim=1, input_dim=1)
        self.params = {"a": a}

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        return np.array([-params["a"] * x[0] + np.sin(t)])


def test_each_segment_starts_at_its_own_time():
    traj = DrivenDecay(0.7).compute_trajectory(tf=4.0, n_samples=81, solver="rk4")
    fitted = identify(DrivenDecay(1.5), traj, "a", n_steps=20, backend="numpy")
    assert fitted.params["a"] == pytest.approx(0.7, rel=1e-3)


@pytest.mark.parametrize("backend", BACKENDS)
def test_parameters_the_trajectories_do_not_separate_are_named(backend):
    # The motion reads m, l and I through m l² + I and m l alone
    with pytest.warns(UserWarning, match="do not separate m, l, I:"):
        identify(
            Pendulum(), recorded_trajectories(), ["m", "l", "I", "d"], backend=backend
        )


def test_a_wrong_first_sample_is_fitted_or_taken_as_exact():
    trajectories = recorded_trajectories()
    for trajectory in trajectories:
        trajectory.x[:, 0] += 0.2
    error = {}
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        for starts in ("fitted", "recorded"):
            fitted = identify(
                Pendulum(), trajectories, WRT, starts=starts, backend="numpy"
            )
            ratio = np.array(numbers(fitted)) / list(TRUE.values())
            error[starts] = np.max(np.abs(ratio - 1.0))
    assert error["fitted"] < 0.06
    assert error["recorded"] > 0.1


@pytest.mark.jax
def test_noise_alone_does_not_warn_and_a_short_noisy_trajectory_does():
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        identify(Pendulum(), recorded_trajectories((5.0, 4.0, 3.0), noise=0.2), WRT)
    with pytest.warns(UserWarning, match="leave .*d.* uncertain"):
        identify(Pendulum(), recorded_trajectories((1.5,), noise=0.02), WRT)


@pytest.mark.jax
@pytest.mark.slow
def test_a_poor_minimum_warns_and_short_segments_leave_it():
    # A pole that swings over the top: whole trajectories stop on a poor minimum
    truth = CartPole()
    truth.params.update(lcg=0.4, m1=1.4, m2=0.25)
    t = np.linspace(0.0, 5.0, 251)
    u = 2.0 * np.sin(2.0 * t + 0.8 * t**2)[None]
    names = ["lcg", "m1", "m2"]
    trajectories = [
        truth.compute_trajectory(tf=5.0, u=u, x0=x0, n_samples=251, solver="rk4")
        for x0 in np.array([[0.0, 2.7, 0.0, 0.0], [0.0, 3.9, 0.0, 0.0]])
    ]
    with pytest.warns(UserWarning, match="misses the trajectories"):
        identify(CartPole(), trajectories, names)

    fitted = identify(CartPole(), trajectories, names, n_steps=25)
    np.testing.assert_allclose(numbers(fitted, names), [0.4, 1.4, 0.25], rtol=1e-3)


@pytest.mark.jax
@pytest.mark.slow
def test_the_grip_of_a_car_stays_in_reach_of_the_solver():
    # A step that takes the grip past what the tires use leaves no slope to come back
    truth = DynamicBicycle()
    truth.params.update(mu=0.8, Ca=78000.0, inertia=3125.0)
    dt = 0.01
    t = np.arange(0.0, 8.0 + dt / 2, dt)
    sizes = np.array([0.02, 0.02, 0.005, 0.05, 0.05, 0.01])
    rng = np.random.default_rng(1)
    trajectories = []
    for speed, steer in ((8.0, 0.05), (12.0, 0.12)):
        w_rear = (speed + 1.5 * np.sin(1.5 * t)) / truth.params["r_r"]
        u = np.stack([w_rear, steer * np.sin(0.8 * t + 0.15 * t**2)])
        x0 = np.array([0.0, 0.0, 0.0, speed, 0.0, 0.0])
        x = truth.compile(backend="jax").rollout(x0, u.T[:-1], 0.0, dt, substeps=4).T
        x = np.asarray(x) + sizes[:, None] * rng.standard_normal(x.shape)
        trajectories.append(Trajectory(t=t, x=x, u=u))

    names = ["mu", "Ca", "inertia"]
    fitted = identify(DynamicBicycle(), trajectories, names, n_steps=50, substeps=1)
    np.testing.assert_allclose(numbers(fitted, names), numbers(truth, names), rtol=0.05)


def test_a_parameter_that_starts_almost_at_zero_is_fitted_by_finite_differences():
    model = Pendulum()
    model.params["d"] = 1e-12
    fitted = identify(model, recorded_trajectories(), WRT, backend="numpy")
    np.testing.assert_allclose(numbers(fitted), list(TRUE.values()), rtol=1e-3)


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
