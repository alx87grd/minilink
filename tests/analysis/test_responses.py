"""Margins, root locus, step response and their plots."""

from __future__ import annotations

import unittest

import numpy as np
import pytest

from minilink import Pendulum, TransferFunction
from minilink.analysis import linear
from minilink.analysis.frequency import (
    bode,
    frequency_response,
    margins,
    nyquist,
    plot_bode,
    plot_nyquist,
    plot_pzmap,
    plot_root_locus,
    pzmap,
    root_locus,
    transfer_function,
)
from minilink.analysis.linear import settling_horizon
from minilink.analysis.time_response import (
    plot_step_response,
    step_info,
    step_response,
)
from minilink.dynamics.abstraction.state_space import DiscreteLTISystem


def _matrices(tf):
    return tf.A(), tf.B(), tf.C(), tf.D()


class TestLinearCore(unittest.TestCase):
    """Everything is computed from (A, b, c, d)."""

    def setUp(self):
        # G(s) = (s + 2) / ((s + 1)(s + 3))
        self.G = TransferFunction([1.0, 2.0], [1.0, 4.0, 3.0])
        # L(s) = 1 / (s (s + 1)(s + 2)): gm = 20 log10(6) at sqrt(2) rad/s
        self.L = TransferFunction([1.0], [1.0, 3.0, 2.0, 0.0])

    def test_frequency_response_matches_the_formula(self):
        A, B, C, D = _matrices(self.G)
        w = np.array([0.3, 1.0, 7.0])
        s = 1j * w
        np.testing.assert_allclose(
            linear.frequency_response(A, B, C, D, w), (s + 2) / ((s + 1) * (s + 3))
        )
        self.assertEqual(linear.frequency_range(A, B, C, D), (0.1, 100.0))

    def test_margins_of_a_textbook_loop(self):
        w = np.logspace(-2, 2, 4000)
        gm, pm, w_pc, _ = linear.margins(
            w, linear.frequency_response(*_matrices(self.L), w)
        )
        self.assertAlmostEqual(gm, 6.0, places=3)
        self.assertAlmostEqual(w_pc, np.sqrt(2.0), places=4)
        self.assertAlmostEqual(pm, 53.41, places=1)
        # a stable first-order lag never crosses 0 dB or -180 deg
        gm, pm, _, _ = linear.margins(
            w, linear.frequency_response(*_matrices(self.G), w)
        )
        self.assertTrue(np.isinf(gm) and np.isinf(pm))

    def test_root_locus_stops_when_every_branch_reaches_a_zero(self):
        A, B, C, D = _matrices(
            TransferFunction([1.0, 2.0, 1.0], [1.0, 4.0, 3.0])
        )  # relative degree 0
        gains, roots = linear.root_locus(A, B, C, D)
        np.testing.assert_allclose(np.sort(roots[-1].real), [-1.0, -1.0], atol=1e-2)

    def test_step_response_is_exact(self):
        A, B, C, D = _matrices(TransferFunction([1.0], [1.0, 1.0]))
        t = np.linspace(0.0, 5.0, 101)
        np.testing.assert_allclose(
            linear.step_response(A, B, C, D, t), 1.0 - np.exp(-t), atol=1e-12
        )
        self.assertAlmostEqual(linear.settling_horizon(A), 8.0)

    def test_step_info_second_order(self):
        zeta, wn = 0.3, 2.0
        tf = TransferFunction([wn**2], [1.0, 2 * zeta * wn, wn**2])
        t = np.linspace(0.0, 15.0, 3001)
        info = step_info(t, linear.step_response(*_matrices(tf), t))
        expected = 100.0 * np.exp(-np.pi * zeta / np.sqrt(1 - zeta**2))
        self.assertAlmostEqual(info["overshoot"], expected, places=1)
        self.assertAlmostEqual(info["steady_state"], 1.0, places=3)
        self.assertAlmostEqual(
            info["peak_time"], np.pi / (wn * np.sqrt(1 - zeta**2)), places=2
        )
        self.assertGreater(info["settling_time"], info["rise_time"])

    def test_step_info_band_is_two_percent_of_the_peak_deviation(self):
        # y = t e^(-t) peaks at 1/e and returns to 0: the band is 2 % of that peak
        # deviation, and y leaves it for the last time at t = 6.834 s
        t = np.linspace(0.0, 20.0, 20001)
        info = step_info(t, t * np.exp(-t))
        self.assertAlmostEqual(info["settling_time"], 6.834, places=2)
        self.assertAlmostEqual(info["steady_state"], 0.0)

        # Its last sample is 4·10⁻⁸, inside the band: it settles at zero, so it has
        # no rise time or overshoot relative to that final value
        self.assertTrue(np.isnan(info["rise_time"]))
        self.assertTrue(np.isnan(info["overshoot"]))

        # From rest the peak deviation is |y_f|: y = 1 − e^(-t) settles at ln 50
        info = step_info(t, 1.0 - np.exp(-t))
        self.assertAlmostEqual(info["settling_time"], np.log(50.0), places=2)


class TestChannelTools(unittest.TestCase):
    """The system-level verbs share the family signature and the channel selectors."""

    def test_family_signature_on_a_nonlinear_plant(self):
        plant = Pendulum()
        plant.params["d"] = 0.5
        x_bar = [0.0, 0.0]
        w, G = frequency_response(plant, x_bar, of=("y", 1), w=[1.0])
        _, mag, phase = bode(plant, x_bar, of=("y", 1), w=[1.0])
        np.testing.assert_allclose(mag, 20 * np.log10(np.abs(G)))
        z, p, k = pzmap(plant, x_bar)
        np.testing.assert_allclose(
            np.sort_complex(p),
            np.sort_complex(np.linalg.eigvals(plant.linearize(x_bar).A())),
        )
        self.assertAlmostEqual(k, 0.5)
        gains, roots = root_locus(plant, x_bar)
        self.assertEqual(roots.shape[1], 2)
        w_n, G_n = nyquist(plant, x_bar, n_samples=50)
        self.assertEqual(G_n.shape, (50,))
        time, y = step_response(plant, x_bar, n_samples=200)
        self.assertEqual(time.shape, y.shape)
        self.assertEqual(len(margins(plant, x_bar)), 4)
        G_tf = transfer_function(plant, x_bar)
        A = plant.linearize(x_bar).A()
        np.testing.assert_allclose(
            G_tf.denominator, [1.0, -np.trace(A), np.linalg.det(A)], atol=1e-9
        )
        np.testing.assert_allclose(G_tf.numerator, [0.5], atol=1e-9)

    def test_margins_are_solved_on_the_exact_response_not_read_off_the_grid(self):
        from minilink.analysis.frequency import margins_text

        L = TransferFunction([1.0], [1.0, 3.0, 2.0, 0.0])
        coarse, fine = margins(L, n_samples=60), margins(L, n_samples=4000)
        # L(s) = 1 / (s (s + 1)(s + 2)): gm = 6 at sqrt(2) rad/s, exactly
        self.assertAlmostEqual(coarse[0], 6.0, places=8)
        self.assertAlmostEqual(coarse[2], np.sqrt(2.0), places=9)
        self.assertAlmostEqual(coarse[1], fine[1], places=8)
        self.assertAlmostEqual(coarse[3], fine[3], places=8)
        # the Bode note and margins() print one number
        self.assertEqual(margins_text(coarse), margins_text(fine))


class TestInZ(unittest.TestCase):
    """The root locus and the step response of a difference equation, in ``z``."""

    def setUp(self):
        # x_{k+1} = a x_k + u_k, y_k = x_k: G(z) = 1 / (z − a), Δ = 0.1 s
        self.a = 0.5
        self.G = DiscreteLTISystem([[self.a]], [[1.0]], [[1.0]], [[0.0]]) % 0.1

    def tearDown(self):
        import matplotlib.pyplot as plt

        plt.close("all")

    def test_a_deadbeat_system_shows_a_few_ticks_not_ten_seconds(self):
        # Its pole at z = 0 settles in n = 1 tick: the horizon spans n + 1 ticks
        G = DiscreteLTISystem([[0.0]], [[1.0]], [[1.0]], [[0.0]]) % 0.001
        time, y = step_response(G)
        np.testing.assert_allclose(time, [0.0, 0.001, 0.002])
        np.testing.assert_allclose(y, [0.0, 1.0, 1.0])

    def test_the_root_locus_is_the_closed_loop_pole_in_z(self):
        # 1 + K G(z) = 0 at z = a − K
        gains, roots = root_locus(self.G, gains=[0.0, 0.5, 1.5, 2.0])
        np.testing.assert_allclose(roots[:, 0], self.a - gains)

    def test_the_plots_draw_the_unit_circle_and_the_samples(self):
        r = plot_root_locus(self.G, show=False)
        circle = r.axes.lines[0]
        np.testing.assert_allclose(
            np.hypot(circle.get_xdata(), circle.get_ydata()), 1.0, atol=1e-12
        )
        r = plot_step_response(self.G, show=False)
        self.assertGreater(len(r.axes.lines), 0)


class TestPlots(unittest.TestCase):
    """Every control plot renders on both backends from one figure spec."""

    def setUp(self):
        self.plant = Pendulum()
        self.plant.params["d"] = 0.5
        self.x_bar = [0.0, 0.0]
        self.loop = TransferFunction([1.0], [1.0, 3.0, 2.0, 0.0])

    def tearDown(self):
        import matplotlib.pyplot as plt

        plt.close("all")

    def test_plotly_backend_draws_the_same_figures(self):
        pytest.importorskip("plotly")
        for plot, sys, expected in (
            (plot_bode, self.plant, 2),
            (plot_pzmap, self.plant, 2),
            (plot_root_locus, self.plant, 2 + 2),
            (plot_nyquist, self.loop, 3),
            (plot_step_response, self.loop, 2),
        ):
            r = plot(sys, renderer="plotly", show=False)
            self.assertEqual(r.renderer, "plotly")
            self.assertEqual(len(r.figure.data), expected, plot.__name__)
        r = plot_bode(self.plant, renderer="plotly", show=False)
        self.assertEqual(r.figure.layout.xaxis.type, "log")
        self.assertIn("Bode Diagram", r.figure.layout.title.text)
        panel_titles = [note.text for note in r.figure.layout.annotations]
        self.assertTrue(any("From: tau" in text for text in panel_titles))
        self.assertTrue(r.figure.data[0].hovertext[0].startswith("ω ="))
        r = plot_root_locus(self.plant, renderer="plotly", show=False)
        self.assertIn("K =", r.figure.data[0].hovertext[1])

    def test_unknown_backend_is_refused(self):
        with self.assertRaisesRegex(ValueError, "renderer must be one of"):
            plot_bode(self.plant, renderer="bokeh", show=False)

    def test_phase_plane_on_plotly(self):
        pytest.importorskip("plotly")
        self.plant.x0 = np.array([0.5, 0.0])
        traj = self.plant.compute_trajectory(tf=1.0, verbose=False)
        r = self.plant.plot_phase_plane(traj, renderer="plotly", show=False)
        self.assertEqual(r.renderer, "plotly")
        names = [trace.name for trace in r.figure.data]
        self.assertTrue({"trajectory", "start", "end"} <= set(names), names)
        r = self.plant.plot_phase_plane(renderer="plotly", streamplot=True, show=False)
        self.assertEqual(
            r.renderer, "plotly"
        )  # the cached trajectory is overlaid again

    def test_phase_plane_announces_its_default_window(self):
        import warnings

        mass = TransferFunction([1.0], [1.0, 0.0, 0.0])
        with pytest.warns(UserWarning, match="bounds"):
            r = mass.plot_phase_plane(show=False)
        self.assertEqual(r.axes.get_xlim(), (-10.0, 10.0))

        # A given window, or a trajectory that spans one, is no guess
        with warnings.catch_warnings():
            warnings.simplefilter("error")
            mass.plot_phase_plane(bounds=((-1.0, 1.0), (-2.0, 2.0)), show=False)
            mass.x0 = np.array([0.5, 1.0])
            traj = mass.compute_trajectory(tf=1.0, verbose=False)
            mass.plot_phase_plane(traj, show=False)


def test_the_default_horizon_of_a_difference_equation_is_in_seconds():
    # z = 1/2 every 0.1 s is σ = ln 2 / 0.1; eight time constants 1/σ
    assert settling_horizon([[0.5]], 0.1) == pytest.approx(0.8 / np.log(2.0))


def test_the_rise_time_runs_from_ten_to_ninety_percent():
    t = np.linspace(0.0, 12.0, 120001)
    info = step_info(t, 1.0 - np.exp(-t))
    assert info["rise_time"] == pytest.approx(np.log(9.0), abs=1e-3)


def test_the_step_response_of_a_model_with_a_direct_term():
    """``G(s) = 3 / (s + 2) + 0.5`` gives ``y = 1.5 (1 − e^{−2t}) + 0.5``."""
    t = np.linspace(0.0, 2.0, 21)

    y = linear.step_response([[-2.0]], [[1.0]], [[3.0]], [[0.5]], t)

    np.testing.assert_allclose(y, 1.5 * (1.0 - np.exp(-2.0 * t)) + 0.5)
