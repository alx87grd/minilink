"""Frequency and time-response tools on one state-space channel, both plot backends."""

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
from minilink.analysis.time_response import (
    plot_step_response,
    step_info,
    step_response,
)
from minilink.dynamics.abstraction.state_space import DiscreteLTISystem
from minilink.graphical.common.plot_result import PlotResult

PLOTLY = pytest.importorskip


def _matrices(tf):
    return tf.A(), tf.B(), tf.C(), tf.D()


class TestLinearCore(unittest.TestCase):
    """Everything is computed from (A, b, c, d)."""

    def setUp(self):
        # G(s) = (s + 2) / ((s + 1)(s + 3))
        self.G = TransferFunction([1.0, 2.0], [1.0, 4.0, 3.0])
        # L(s) = 1 / (s (s + 1)(s + 2)): gm = 20 log10(6) at sqrt(2) rad/s
        self.L = TransferFunction([1.0], [1.0, 3.0, 2.0, 0.0])

    def test_poles_zeros_gain(self):
        A, B, C, D = _matrices(self.G)
        np.testing.assert_allclose(np.sort(linear.poles(A)), [-3.0, -1.0], atol=1e-9)
        np.testing.assert_allclose(linear.zeros(A, B, C, D), [-2.0], atol=1e-9)
        self.assertAlmostEqual(linear.gain(A, B, C, D), 1.0)
        self.assertEqual(linear.zeros(*_matrices(self.L)).size, 0)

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

    def test_root_locus_branches_are_continuous_and_closed_loop_exact(self):
        A, B, C, D = _matrices(self.L)
        gains, roots = linear.root_locus(A, B, C, D)
        self.assertEqual(roots.shape[1], 3)
        self.assertEqual(gains[0], 0.0)
        np.testing.assert_allclose(np.sort(roots[0].real), [-2.0, -1.0, 0.0], atol=1e-9)
        self.assertLess(np.max(np.abs(np.diff(roots, axis=0))), 0.5)  # no branch jump
        K = gains[len(gains) // 2]
        expected = np.linalg.eigvals(A - K * B @ C)
        np.testing.assert_allclose(
            np.sort_complex(roots[len(gains) // 2]),
            np.sort_complex(expected),
            atol=1e-9,
        )
        # instability past K = 6 shows up as a branch crossing into Re > 0
        self.assertTrue(np.any(roots[gains > 6.5].real > 0.0))
        self.assertTrue(np.all(roots[(gains > 0.0) & (gains < 5.5)].real <= 1e-9))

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

    def test_siso_functions_refuse_a_mimo_realization(self):
        # Two inputs and two outputs: G(jw) is a 2x2 matrix, not one number
        A, B, C, D = -np.eye(2), np.eye(2), np.eye(2), np.zeros((2, 2))
        for name, call in (
            (
                "frequency_response",
                lambda: linear.frequency_response(A, B, C, D, [1.0]),
            ),
            ("gain", lambda: linear.gain(A, B, C, D)),
            ("closed_loop_poles", lambda: linear.closed_loop_poles(A, B, C, D, 1.0)),
            ("step_response", lambda: linear.step_response(A, B, C, D, [0.0, 0.1])),
            ("root_locus", lambda: linear.root_locus(A, B, C, D, [0.0, 1.0])),
        ):
            with self.subTest(name), self.assertRaisesRegex(ValueError, "one input"):
                call()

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

    def test_step_info_rise_time_skips_the_undershoot(self):
        # G(s) = (1 - s) / (s + 1)²: y = 1 - (1 + 2t) e^(-t) dips to -0.21 at t = 0.5 s,
        # then reaches 10 % at t = 1.483 s and 90 % at t = 4.631 s
        tf = TransferFunction([-1.0, 1.0], [1.0, 2.0, 1.0])
        t = np.linspace(0.0, 12.0, 12001)
        info = step_info(t, linear.step_response(*_matrices(tf), t))
        self.assertAlmostEqual(info["rise_time"], 4.631 - 1.483, places=2)

    def test_step_info_undershoot_is_not_overshoot(self):
        # G(s) = (1 - 5s) / (s + 1)²: y = 1 - (1 + 6t) e^(-t) dips to -1.608 at t = 5/6 s
        # and then rises to 1 from below, so the overshoot is 0 while |peak| > |y_∞|
        tf = TransferFunction([-5.0, 1.0], [1.0, 2.0, 1.0])
        t = np.linspace(0.0, 20.0, 20001)
        info = step_info(t, linear.step_response(*_matrices(tf), t))
        self.assertEqual(info["overshoot"], 0.0)
        self.assertAlmostEqual(info["peak"], 1.0 - 6.0 * np.exp(-5.0 / 6.0), places=4)
        info_negative = step_info(t, -linear.step_response(*_matrices(tf), t))
        self.assertEqual(info_negative["overshoot"], 0.0)

    def test_step_info_of_a_response_that_never_settles(self):
        # An integrator's step is a ramp: it has a peak (its last sample) but no
        # final value, so no rise time, settling time or overshoot either
        t = np.linspace(0.0, 5.0, 501)
        integrator = TransferFunction([1.0], [1.0, 0.0])
        for y in (t, linear.step_response(*_matrices(integrator), t)):
            info = step_info(t, y)
            self.assertTrue(np.isnan(info["rise_time"]))
            self.assertTrue(np.isnan(info["settling_time"]))
            self.assertTrue(np.isnan(info["overshoot"]))
            self.assertTrue(np.isnan(info["steady_state"]))
            self.assertAlmostEqual(info["peak_time"], 5.0)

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

    def test_the_default_channel_is_the_command_port(self):
        from minilink import NoisyPendulum

        plant = NoisyPendulum()
        _, mag_default, _ = bode(plant, w=[1.0])
        _, mag_command, _ = bode(plant, wrt="u", w=[1.0])
        np.testing.assert_allclose(mag_default, mag_command)
        with self.assertRaisesRegex(ValueError, "input port named 'u'"):
            bode(
                TransferFunction([1.0], [1.0, 1.0])
                + TransferFunction([1.0], [1.0, 2.0])
            )

    def test_transfer_function_blocks_go_through_unchanged(self):
        L = TransferFunction([1.0], [1.0, 3.0, 2.0, 0.0])
        gm, _, _, _ = margins(L)
        self.assertAlmostEqual(gm, 6.0, places=2)
        gains, roots = root_locus(L)
        self.assertEqual(roots.shape[1], 3)

    def test_root_locus_through_the_singular_gain(self):
        # (s + 1) / (s + 2) has d = 1: at K = -1/d the loop 1 + K d vanishes and no
        # pole is finite; the sweep keeps going on both sides of it
        tf = TransferFunction([1.0, 1.0], [1.0, 2.0])
        gains, roots = root_locus(tf, gains=[0.0, -0.5, -1.0, -2.0])
        self.assertEqual(roots.shape, (4, 1))
        self.assertTrue(np.isinf(roots[2, 0]))
        # p(K) = -(2 + K) / (1 + K) for this channel
        for K, p in ((0.0, -2.0), (-0.5, -3.0), (-2.0, 0.0)):
            np.testing.assert_allclose(roots[gains == K, 0], p, atol=1e-9)
        gains, roots = root_locus(tf, gains=[-2.0, -1.0, 0.0])
        self.assertTrue(np.all(np.isfinite(roots[gains != -1.0])))
        # an interval that straddles K = -1/d is not refined: the branch passes
        # through infinity there
        gains, roots = root_locus(tf, gains=[-3.0, -0.9])
        np.testing.assert_allclose(gains, [-3.0, -0.9])


class TestInZ(unittest.TestCase):
    """The root locus and the step response of a difference equation, in ``z``."""

    def setUp(self):
        # x_{k+1} = a x_k + u_k, y_k = x_k: G(z) = 1 / (z − a), Δ = 0.1 s
        self.a = 0.5
        self.G = DiscreteLTISystem([[self.a]], [[1.0]], [[1.0]], [[0.0]]) % 0.1

    def tearDown(self):
        import matplotlib.pyplot as plt

        plt.close("all")

    def test_the_step_response_is_the_geometric_sum_at_the_ticks(self):
        # y_k = Σ_{i<k} aⁱ = (1 − aᵏ) / (1 − a), at t_k = k Δ
        time, y = step_response(self.G, tf=1.0)
        k = np.arange(11)
        np.testing.assert_allclose(time, 0.1 * k)
        np.testing.assert_allclose(y, (1.0 - self.a**k) / (1.0 - self.a))

    def test_the_default_horizon_is_eight_time_constants_of_the_pole_in_z(self):
        # σ = −ln a / Δ, the horizon 8 / σ = 1.154 s: the ticks 0 to 11
        time, _ = step_response(self.G)
        self.assertEqual(time[-1], 0.1 * 11)

    def test_a_deadbeat_system_shows_a_few_ticks_not_ten_seconds(self):
        # Its pole at z = 0 settles in n = 1 tick: the horizon spans n + 1 ticks
        G = DiscreteLTISystem([[0.0]], [[1.0]], [[1.0]], [[0.0]]) % 0.001
        time, y = step_response(G)
        np.testing.assert_allclose(time, [0.0, 0.001, 0.002])
        np.testing.assert_allclose(y, [0.0, 1.0, 1.0])

    def test_a_tick_law_steps_once_per_unit_of_time(self):
        G = DiscreteLTISystem([[self.a]], [[1.0]], [[1.0]], [[0.0]])
        time, y = step_response(G, tf=4.0)
        np.testing.assert_allclose(time, np.arange(5.0))
        np.testing.assert_allclose(y[-1], (1.0 - self.a**4) / (1.0 - self.a))

    def test_the_root_locus_is_the_closed_loop_pole_in_z(self):
        # 1 + K G(z) = 0 at z = a − K
        gains, roots = root_locus(self.G, gains=[0.0, 0.5, 1.5, 2.0])
        np.testing.assert_allclose(roots[:, 0], self.a - gains)

    def test_a_held_continuous_channel_steps_as_its_continuous_response(self):
        from minilink import discretize

        # The zero-order hold is exact under a step: the two agree at the ticks
        G = TransferFunction([1.0], [1.0, 3.0, 2.0])
        time, y = step_response(discretize(G, 0.1, solver="exact"), tf=2.0)
        time_c, y_c = step_response(G, tf=2.0, n_samples=21)
        np.testing.assert_allclose(time, time_c)
        np.testing.assert_allclose(y, y_c, atol=1e-12)

    def test_the_plots_draw_the_unit_circle_and_the_samples(self):
        r = plot_root_locus(self.G, show=False)
        circle = r.axes.lines[0]
        np.testing.assert_allclose(
            np.hypot(circle.get_xdata(), circle.get_ydata()), 1.0, atol=1e-12
        )
        r = plot_step_response(self.G, show=False)
        self.assertEqual(r.figure._suptitle.get_text(), "Linear Step Response")
        self.assertEqual(r.axes.lines[0].get_linestyle(), "None")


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

    def test_the_subtitle_reads_declared_labels_else_the_port_id(self):
        from minilink.analysis.linearization import channel_subtitle

        self.assertEqual(
            channel_subtitle(self.loop, None, None), "From: u[0]  To: y[0]"
        )
        self.assertEqual(
            channel_subtitle(self.plant, ("y", 1), None), "From: tau  To: dtheta"
        )

    def test_matplotlib_titles_labels_and_axes(self):
        r = plot_bode(self.plant, self.x_bar, of=("y", 1), show=False)
        self.assertIsInstance(r, PlotResult)
        self.assertEqual(len(r.axes), 2)
        self.assertEqual(r.figure._suptitle.get_text(), "Bode Diagram")
        self.assertEqual(r.axes[0].get_title(), "From: tau  To: dtheta")
        self.assertEqual(r.axes[0].get_ylabel(), "Magnitude [dB]")
        self.assertEqual(r.axes[1].get_xlabel(), "Frequency [rad/s]")
        self.assertEqual(r.axes[0].get_xscale(), "log")
        r = plot_pzmap(self.plant, self.x_bar, show=False)
        self.assertEqual(r.figure._suptitle.get_text(), "Pole-Zero Map")
        self.assertEqual(len(r.axes.lines), 2 + 2)  # poles, zeros, two axis lines
        r = plot_root_locus(self.plant, self.x_bar, show=False)
        self.assertEqual(r.figure._suptitle.get_text(), "Root Locus")
        r = plot_nyquist(self.loop, show=False)
        self.assertEqual(r.figure._suptitle.get_text(), "Nyquist Diagram")
        r = plot_step_response(self.loop, show=False)
        self.assertEqual(r.figure._suptitle.get_text(), "Linear Step Response")
        self.assertEqual(r.axes.get_xlabel(), "Time [s]")
        r = self.plant.plot_step_response(self.x_bar, show=False)
        self.assertEqual(r.figure._suptitle.get_text(), "Linearized Step Response")
        # a linearization's response is the deviation Δy, never titled "Linear"
        r = self.plant.linearize(self.x_bar).plot_step_response(show=False)
        self.assertEqual(r.figure._suptitle.get_text(), "Linearized Step Response")
        self.assertEqual(r.axes.get_ylabel(), "Deviation Δy")

    def test_radius_frames_the_slow_roots_of_a_stiff_channel(self):
        stiff = TransferFunction([1.0], [1.0, 101.0, 100.0])  # poles at -1 and -100
        r = plot_pzmap(stiff, show=False)
        self.assertLess(r.axes.get_xlim()[0], -100.0)
        r = plot_pzmap(stiff, radius=5.0, show=False)
        self.assertGreater(r.axes.get_xlim()[0], -10.0)
        r = plot_root_locus(stiff, radius=5.0, show=False)
        self.assertGreater(r.axes.get_xlim()[0], -10.0)
        self.assertEqual(len(r.axes.lines), 2 + 2 + 2)  # two branches, markers, axes

    def test_margins_are_drawn_on_the_bode_plot(self):
        r = plot_bode(self.loop, show=False)
        texts = [t.get_text() for t in r.axes[0].texts]
        self.assertTrue(
            any("Gm = 15.6 dB" in t and "Pm = 53.4 deg" in t for t in texts), texts
        )
        self.assertEqual(len(r.axes[0].lines), 1 + 2 + 1)  # curve, two crossovers, 0 dB
        r = plot_bode(self.loop, margins=False, show=False)
        self.assertEqual(len(r.axes[0].lines), 1)

    def test_bode_plot_reports_the_margins_of_margins(self):
        # the 200 plotted points put the gain crossover at 1.28 rad/s; margins() at 1.27
        loop = TransferFunction([4.9], [1.0, 3.0, 2.0, 0.0])
        gm, pm, w_pc, w_gc = margins(loop)
        r = plot_bode(loop, show=False)
        texts = [t.get_text() for t in r.axes[0].texts]
        self.assertIn(
            f"Gm = {20 * np.log10(gm):.1f} dB (at {w_pc:.3g} rad/s)\n"
            f"Pm = {pm:.1f} deg (at {w_gc:.3g} rad/s)",
            texts,
        )
        crossovers = [line.get_xdata()[0] for line in r.axes[0].lines[1:3]]
        self.assertEqual(crossovers, [w_gc, w_pc])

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

    def test_a_short_trace_draws_its_three_arrows_on_both_backends(self):
        from minilink.graphical import FigureSpec, Panel, Trace, draw

        backends = ["matplotlib"]
        try:
            import plotly  # noqa: F401

            backends.append("plotly")
        except ImportError:
            pass
        for n in (3, 4, 5, 6):
            x = np.linspace(0.0, 1.0, n)
            trace = Trace(x=x, y=x**2, color="#1f77b4", arrows=True)
            panel = Panel(layers=(trace,), x_label="x", y_label="y")
            spec = FigureSpec(title="arrows", panels=(panel,))
            for backend in backends:
                with self.subTest(n=n, backend=backend):
                    r = draw(spec, renderer=backend, show=False)
                    if backend == "plotly":
                        arrows = r.figure.layout.annotations
                    else:
                        arrows = r.axes.texts
                    self.assertEqual(len(arrows), 3)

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


if __name__ == "__main__":
    unittest.main()
