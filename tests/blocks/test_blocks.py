"""The blocks: sources, sums, filters, networks."""

import unittest

import numpy as np
import pytest
from scipy.interpolate import make_interp_spline

from minilink import ComputedTorque, Pendulum, WhiteNoise, closed_loop
from minilink.blocks import NoiseSource
from minilink.blocks.neural import MLP
from minilink.blocks.nonlinear import Saturation
from minilink.blocks.polynomial import PolynomialSource
from minilink.blocks.sources import Sine, Source, TrajectorySource, intensity_root
from minilink.core.distributions import Gaussian


class TestBlocks(unittest.TestCase):
    def test_a_constant_source_takes_its_value(self):
        mu_hat = Source(value=0.9, port="mu_hat")
        self.assertEqual(mu_hat.dim, 1)
        np.testing.assert_array_equal(
            mu_hat.outputs["mu_hat"].compute([], [], 0), [0.9]
        )
        np.testing.assert_array_equal(Source(value=[1.0, 2.0]).h([], []), [1.0, 2.0])
        np.testing.assert_array_equal(Source(3, value=0.5).h([], []), [0.5, 0.5, 0.5])
        np.testing.assert_array_equal(Source(2).h([], []), [0.0, 0.0])
        with self.assertRaisesRegex(TypeError, "its size or its value"):
            Source()
        with self.assertRaises(ValueError):
            Source(3, value=[1.0, 2.0])

    def test_sine_source(self):
        sine = Sine(amplitude=[2.0, 1.0], omega=3.0, phase=[0.0, np.pi / 2], offset=1.0)
        t = 0.4
        np.testing.assert_allclose(
            sine.h(x=[], u=[], t=t),
            [1.0 + 2.0 * np.sin(3.0 * t), 1.0 + np.sin(3.0 * t + np.pi / 2)],
        )
        self.assertEqual(sine.p, 2)


class TestNonlinearBlocks(unittest.TestCase):
    def test_saturation_takes_one_end_stop_per_channel(self):
        sat = Saturation([-1.0, -2.0], [1.0, 2.0])
        self.assertEqual((sat.dim, sat.m, sat.p), (2, 2, 2))
        np.testing.assert_array_equal(sat.h(None, np.array([3.0, -3.0])), [1.0, -2.0])
        mixed = Saturation(0.0, [1.0, 2.0, 3.0])
        self.assertEqual(mixed.dim, 3)
        np.testing.assert_array_equal(
            mixed.h(None, np.array([5.0, -1.0, 2.5])), [1.0, 0.0, 2.5]
        )
        with self.assertRaisesRegex(ValueError, "one size"):
            Saturation([-1.0, -1.0], [1.0, 1.0, 1.0])
        with self.assertRaisesRegex(ValueError, "dim=3"):
            Saturation([-1.0, -1.0], [1.0, 1.0], dim=3)
        with self.assertRaisesRegex(ValueError, "upper end stop must sit above"):
            Saturation([-1.0, 1.0], [1.0, 0.0])
        self.assertEqual(Saturation(-1.0, 1.0, dim=4).dim, 4)


class TestPolynomialSource:
    t = np.array([0.5, 1.4, 3.0, 3.7])
    waypoints = np.array([[0.0, 1.0], [2.0, -1.0], [1.0, 3.0], [4.0, 0.0]])

    @pytest.mark.parametrize("order", (3, 5, 7))
    def test_the_motion_is_the_clamped_spline(self, order):
        # The spline of that order with its end derivatives 1 … r − 1 zero is the
        # motion of least ∫ |dʳq/dtʳ|² dt
        rest = [(j, np.zeros(2)) for j in range(1, (order + 1) // 2)]
        spline = make_interp_spline(
            self.t, self.waypoints, k=order, bc_type=(rest, rest)
        )
        traj = PolynomialSource(self.t, self.waypoints, order=order).to_trajectory()

        np.testing.assert_allclose(traj.x[:2].T, spline(traj.t), atol=1e-9)
        np.testing.assert_allclose(traj.x[2:].T, spline(traj.t, 1), atol=1e-9)
        np.testing.assert_allclose(traj.u.T, spline(traj.t, 2), atol=1e-9)
        if order > 3:
            jerk = traj.signal("jerk")
            np.testing.assert_allclose(jerk.T, spline(traj.t, 3), atol=1e-8)

    def test_a_loop_takes_it_as_its_reference(self):
        plant = Pendulum()
        ref = PolynomialSource([0.0, 1.0], [0.0, 2.0])
        ctl = ComputedTorque(plant)
        by_word = closed_loop(ctl, plant, reference=ref)
        by_operator = ref >> ctl @ plant
        x = by_word.compute_trajectory(tf=0.5, solver="rk4", dt=0.01).x
        x_operator = by_operator.compute_trajectory(tf=0.5, solver="rk4", dt=0.01).x
        np.testing.assert_allclose(x, x_operator, atol=1e-12)

    def test_bad_waypoints_and_orders_are_refused(self):
        with pytest.raises(ValueError, match="one row per time"):
            PolynomialSource([0.0, 1.0], [0.0, 1.0, 2.0])
        with pytest.raises(ValueError, match="strictly increasing"):
            PolynomialSource([0.0, 1.0, 1.0], [0.0, 1.0, 2.0])
        with pytest.raises(ValueError, match="finite"):
            PolynomialSource([0.0, 1.0], [0.0, np.nan])
        for order in (1, 4, 5.0):
            with pytest.raises(ValueError, match="odd number"):
                PolynomialSource([0.0, 1.0], [0.0, 1.0], order=order)
        with pytest.raises(ValueError, match="own port"):
            PolynomialSource([0.0, 1.0], [0.0, 1.0], port="q_d")
        with pytest.raises(ValueError, match="derivatives"):
            PolynomialSource([0.0, 1.0], [0.0, 1.0], derivatives=-1)


class TestWhiteNoiseSource(unittest.TestCase):
    def signal(self, noise, times, params=None):
        empty = np.array([])
        return np.array([noise.h(empty, empty, t, params) for t in times])

    def test_the_mean_for_a_none_seed_or_a_zero_intensity(self):
        times = np.linspace(0.0, 1.0, 50)
        np.testing.assert_array_equal(self.signal(WhiteNoise(2, seed=None), times), 0.0)
        np.testing.assert_array_equal(self.signal(WhiteNoise(2, psd=0.0), times), 0.0)
        with self.assertRaises(ValueError):
            WhiteNoise(1, seed=-1)

    def test_zero_order_hold_is_constant_and_the_linear_hold_continuous(self):
        zoh = WhiteNoise(1, sample_period=0.1, seed=7)
        inside = self.signal(zoh, [0.30, 0.34, 0.39])
        np.testing.assert_array_equal(inside[0], inside[1])
        np.testing.assert_array_equal(inside[0], inside[2])
        self.assertNotEqual(inside[0, 0], self.signal(zoh, [0.4])[0, 0])

        linear = WhiteNoise(1, sample_period=0.1, seed=7, hold="linear")
        left, right = self.signal(linear, [0.4 - 1e-9, 0.4 + 1e-9])[:, 0]
        self.assertLess(abs(left - right), 1e-6)
        with self.assertRaises(ValueError):
            WhiteNoise(1, hold="cubic")


class TestOneHiddenLayerMLP(unittest.TestCase):
    def test_forward_equation_and_shape(self):
        net = MLP(input_dim=2, output_dim=1, hidden=(3,))
        params = {
            "W0": np.array([[1.0, 0.0], [0.0, 1.0], [-1.0, 1.0]]),
            "b0": np.array([0.0, 0.5, -0.5]),
            "W1": np.array([[2.0, -1.0, 0.5]]),
            "b1": np.array([0.25]),
        }
        u = np.array([0.2, -0.4])
        y = net.h(np.array([]), u, params=params)
        expected = (
            params["W1"] @ np.tanh(params["W0"] @ u + params["b0"]) + params["b1"]
        )
        self.assertEqual(y.shape, (1,))
        np.testing.assert_allclose(y, expected)


def test_the_sample_variance_is_the_intensity_over_the_period():
    noise = WhiteNoise(1, psd=0.5, sample_period=0.02, seed=5)
    e = np.zeros(0)
    w = [noise.h(e, e, 0.02 * (k + 0.5))[0] for k in range(5000)]
    assert np.var(w) == pytest.approx(0.5 / 0.02, rel=0.1)


def test_a_full_intensity_colors_the_noise():
    A = np.array([[1.0, 0.0, 0.0], [2.0, 1.0, 0.0], [-1.0, 0.5, 3.0]])
    W = A @ A.T
    L = intensity_root(W, 3)
    np.testing.assert_allclose(L @ L.T, W, atol=1e-12)


def test_a_held_sample_starts_at_its_own_time():
    source = TrajectorySource([0.0, 1.0, 2.0], [3.0, 4.0, 5.0], hold="zoh")
    values = [
        source.h(np.zeros(0), np.zeros(0), t)[0] for t in (0.0, 0.9, 1.0, 1.9, 2.0)
    ]
    np.testing.assert_allclose(values, [3.0, 3.0, 4.0, 4.0, 5.0])


def test_a_noise_held_linearly_joins_its_samples():
    law = Gaussian(np.array([0.4]), cov=np.array([[0.3]]))
    held = NoiseSource(law, sample_period=0.5, seed=2)
    joined = NoiseSource(law, sample_period=0.5, seed=2, hold="linear")

    # 30 % of the way from the sample at t = 1.5 to the sample at t = 2
    samples = held.h(None, None, 1.5), held.h(None, None, 2.0)

    assert samples[0] != samples[1]
    np.testing.assert_allclose(
        joined.h(None, None, 1.65), 0.7 * samples[0] + 0.3 * samples[1]
    )
