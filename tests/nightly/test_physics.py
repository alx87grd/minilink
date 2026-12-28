"""A noise against its Lyapunov variance, a stiff tire against the kinematic bicycle."""

import numpy as np
import pytest

from minilink import KinematicBicycle
from minilink.catalog import (
    UdeSRacecarDyn,
)
from minilink.dynamics.catalog.vehicles.racecar import stiff_tires


@pytest.mark.slow
def test_the_held_train_reproduces_the_lyapunov_variance():
    # ẋ = −a x + w, w white of intensity W: the stationary variance solves 0 = −2 a P + W
    from minilink import WhiteNoise
    from minilink.dynamics.abstraction.state_space import LTISystem

    a, W, period = 1.0, 1.0, 0.01
    P = W / (2.0 * a)
    plant = LTISystem(np.array([[-a]]), np.array([[1.0]]))
    noise = WhiteNoise(1, psd=W, sample_period=period)
    loop = noise >> plant
    samples = []
    for seed in range(12):
        noise.params["seed"] = seed
        traj = loop.compute_trajectory(tf=40.0, dt=period, solver="rk4", verbose=False)
        samples.append(
            traj.x[0, 500:]
        )  # after five time constants, at the sample instants
    variance = np.var(np.concatenate(samples))
    assert abs(variance / P - 1.0) < 0.15


# --- realizations: one key per experiment, the mean for analysis ---


# --- the two warnings: a shared seed, noise the stepped tools never see ---


def cruise_state(car, speed, delta=0.0, power=0.0):
    """State of the car rolling at ``speed`` with its rear wheel matched."""
    x = np.zeros(car.n)
    x[3] = speed
    x[6] = speed / car.params["r_r"]
    x[7] = delta
    x[8] = power

    return x


@pytest.mark.slow
def test_rigid_tires_reproduce_the_kinematic_bicycle():
    """With no slip left, the rear axle follows the textbook bicycle path."""
    car = UdeSRacecarDyn()
    car.params = stiff_tires(car.params)
    speed, delta, tf, n = 3.0, 0.15, 2.0, 401
    car.x0 = cruise_state(car, speed, delta)
    L = car.params["a"] + car.params["b"]
    car.x0[0] = car.params["b"]  # both models start with their rear axle at the origin
    car.x0[4] = car.params["b"] * speed * np.tan(delta) / L
    car.x0[5] = speed * np.tan(delta) / L

    u = np.vstack([np.full(n, 8.0), np.full(n, delta)])
    traj = car.compute_trajectory(u=u, tf=tf, n_samples=n, verbose=False)

    kinematic = KinematicBicycle()
    kinematic.params = {"a": car.params["a"], "b": car.params["b"]}
    kinematic.x0 = np.zeros(3)
    kin_traj = kinematic.compute_trajectory(
        u=np.vstack([traj.x[3], np.full(n, delta)]), tf=tf, n_samples=n, verbose=False
    )

    # the plant carries its pose at the centre of gravity; the bicycle at the rear axle
    b = car.params["b"]
    x_rear = traj.x[0] - b * np.cos(traj.x[2])
    y_rear = traj.x[1] - b * np.sin(traj.x[2])
    assert np.max(np.abs(traj.x[2] - kin_traj.x[2])) < 0.02
    assert np.max(np.abs(x_rear - kin_traj.x[0])) < 0.02
    assert np.max(np.abs(y_rear - kin_traj.x[1])) < 0.02
