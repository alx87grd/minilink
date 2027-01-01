"""The grip of a car, and a poor minimum."""

import numpy as np
import pytest

from minilink import Trajectory
from minilink.catalog import CartPole, DynamicBicycle
from minilink.system_identification import identify

WRT = ["m", "l", "d"]


def numbers(sys, names=WRT):
    return [sys.params[name] for name in names]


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
