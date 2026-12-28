"""Linearization, design, poles, frequency response, discretization."""

import os
import unittest
import warnings

import matplotlib
import numpy as np
import pytest

from minilink.analysis.discretization import discretize
from minilink.analysis.equilibria import find_steady_motion
from minilink.analysis.frequency import margins, pzmap
from minilink.analysis.linearization import linearize
from minilink.analysis.structural import (
    controllability,
    controllability_matrix,
    observability,
    observability_matrix,
)
from minilink.control.siso import PI, PID
from minilink.core.discrete.sampled_system import DiscretizedSystem, SampledSystem
from minilink.core.discrete.step_system import StepSystem
from minilink.core.system import DynamicSystem
from minilink.dynamics.abstraction.state_space import LTISystem
from minilink.dynamics.catalog.equations.integrators import DoubleIntegrator
from minilink.dynamics.catalog.pendulum.pendulum import Pendulum


class TestStructural(unittest.TestCase):
    def test_structural_verbs_linearize_a_plant_like_the_designs(self):
        plant = Pendulum()
        x_bar = [0.0, 0.0]
        model = plant.linearize(x_bar)
        ctrb, ctrb_rank = controllability(plant, x_bar)
        obsv, obsv_rank = observability(plant, x_bar)
        self.assertEqual((ctrb_rank, obsv_rank), (2, 2))
        np.testing.assert_allclose(ctrb, controllability_matrix(model.A(), model.B()))
        np.testing.assert_allclose(obsv, observability_matrix(model.A(), model.C()))
        with self.assertRaisesRegex(TypeError, "controllability_matrix"):
            controllability(np.eye(2), np.eye(2))


class TestEquilibria(unittest.TestCase):
    def test_a_steady_motion_with_every_state_free_is_the_equilibrium(self):
        x, u = find_steady_motion(Pendulum(), x_guess=[3.0, 0.0])
        np.testing.assert_allclose(x, [np.pi, 0.0], atol=1e-6)
        np.testing.assert_allclose(u, [0.0])

        with self.assertRaisesRegex(ValueError, "need as many unknowns"):
            find_steady_motion(Pendulum(), zero=("theta",), free=())


class TestPoles(unittest.TestCase):
    """``poles(sys, x_bar)``: the eigenvalues of the linear model's ``A``."""

    def test_a_linear_model_and_a_linearization_read_their_own_A(self):
        from minilink.analysis import poles

        A = np.array([[0.0, 1.0], [-2.0, -3.0]])
        model = LTISystem(A, np.array([[0.0], [1.0]]))
        np.testing.assert_allclose(np.sort(poles(model).real), [-2.0, -1.0])
        lin = linearize(Pendulum(), np.array([np.pi, 0.0]))
        np.testing.assert_array_equal(poles(lin), np.linalg.eigvals(lin.A()))


class TestModalFacade(unittest.TestCase):
    def test_facade_animate(self):
        os.environ.setdefault("MPLBACKEND", "Agg")
        result = Pendulum().animate_modal(x_bar=[0.0, 0.0], mode=0, show=False)
        self.assertEqual(result.renderer, "matplotlib")


matplotlib.use("Agg")


class _GainIntegrator(DynamicSystem):
    def __init__(self, gain=1.0):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, expose_state=True)
        self.params = {"gain": float(gain)}

    def f(self, x, u, t=0.0, params=None):
        p = self.params if params is None else params
        gain = p["gain"]
        return np.array([gain * u[0]])

    def h(self, x, u, t=0.0, params=None):
        return np.array([x[0]])


class TestDiscretize(unittest.TestCase):
    def test_exact_discretization_keeps_a_linearization_s_point_and_drift(self):
        """The exact hold of ẋ = dx̄ + A (x − x̄) + B (u − ū) is the model's own flow, off the origin and off an equilibrium."""
        from minilink.analysis import linearize

        dt = 0.1
        for x_bar in ([np.pi, 0.0], [np.pi / 2, 0.0]):
            lin = linearize(Pendulum(), x_bar=x_bar)
            x, u = np.asarray(x_bar) + np.array([0.1, 0.0]), np.array([0.2])
            exact = discretize(lin, dt, solver="exact").step(x, u)
            flow = discretize(lin, dt, solver="rk4", substeps=200).step(x, u)
            np.testing.assert_allclose(exact, flow, atol=1e-10)

    def test_discretized_system_checks_dt(self):
        plant = _GainIntegrator()
        with self.assertRaises(TypeError):
            DiscretizedSystem(plant, {"gain": 1.0, "dt": 0.1})
        with self.assertRaises(ValueError):
            DiscretizedSystem(plant, -0.1)
        with self.assertRaisesRegex(TypeError, "shared base"):
            SampledSystem(plant, 0.1)

    def test_discretize_keeps_each_input_port_of_its_source(self):
        plant = _GainIntegrator()
        plant.add_input_port("w", labels=["disturbance"], upper=[1.0])
        step_leaf = discretize(plant, 0.1)
        self.assertEqual(list(step_leaf.inputs), ["u", "w"])
        self.assertEqual(step_leaf.inputs["w"].labels, ["disturbance"])
        np.testing.assert_array_equal(step_leaf.inputs["w"].upper, [1.0])

    def test_discretize_rejects_unknown_integrator(self):
        plant = DoubleIntegrator()
        with self.assertRaises(ValueError):
            discretize(plant, 0.01, solver="bdf")

    def test_a_tick_law_keeps_its_count_and_has_no_seconds_face(self):
        class Counter(StepSystem):
            def __init__(self):
                super().__init__(state_dim=1, input_dim=1, output_dim=1)

            def step(self, x, u, k=0, params=None):
                return x + k

        sampled = discretize(Counter(), 0.1)
        np.testing.assert_array_equal(
            sampled.step(np.zeros(1), np.zeros(1), k=4), [4.0]
        )
        with self.assertRaises(TypeError):
            sampled.update(np.zeros(1), np.zeros(1), 0.4)
        with self.assertRaises(ValueError):
            discretize(Counter(), 0.1, substeps=2)


class TestLTISystem(unittest.TestCase):
    def test_explicit_output_matrices(self):
        A = np.array([[0.0, 1.0], [-1.0, -0.2]])
        B = np.array([[0.0], [2.0]])
        C = np.array([[1.0, -1.0]])
        D = np.array([[3.0]])
        sys = LTISystem(A, B, C, D)
        self.assertIs(sys.A(), A)
        self.assertIs(sys.B(), B)
        self.assertIs(sys.C(), C)
        self.assertIs(sys.D(), D)
        self.assertEqual(sys.p, 1)
        self.assertEqual(sys.outputs["y"].dependencies, ("u",))
        x = np.array([2.0, -4.0])
        u = np.array([0.5])
        np.testing.assert_allclose(sys.f(x, u), np.array([-4.0, -0.2]))
        np.testing.assert_allclose(sys.h(x, u), np.array([7.5]))

    def test_rejects_invalid_dimensions(self):
        with self.assertRaisesRegex(ValueError, "A must be"):
            LTISystem(np.array([[1.0, 2.0]]), np.array([[1.0], [2.0]]))
        with self.assertRaisesRegex(ValueError, "B row count"):
            LTISystem(np.eye(2), np.ones((3, 1)))
        with self.assertRaisesRegex(ValueError, "C column count"):
            LTISystem(np.eye(2), np.ones((2, 1)), C=np.ones((1, 3)))
        with self.assertRaisesRegex(ValueError, "C must be"):
            LTISystem(np.eye(2), np.ones((2, 1)), C=np.ones(2))
        with self.assertRaisesRegex(ValueError, "D shape"):
            LTISystem(np.eye(2), np.ones((2, 1)), C=np.ones((1, 2)), D=np.ones((2, 1)))


class TestFrequencyRangeBracketsCrossover(unittest.TestCase):
    """The automatic grid must contain the 0 dB crossing.

    Roots at the origin carry no rate and a large static gain pushes the
    crossover past the fastest root, so a band read from the poles and zeros
    alone silently reports an infinite margin — the most dangerous wrong
    answer a margin tool can give.
    """

    @staticmethod
    def _tf(num, den):
        from minilink.blocks.transfer_function import TransferFunction

        return TransferFunction(num, den)

    def test_large_static_gain(self):
        loop = self._tf([1000.0], [1.0, 1.0])  # crossover three decades up
        self.assertAlmostEqual(margins(loop)[1], 90.0573, places=3)

    def test_marginal_loop_is_exact(self):
        loop = self._tf([1.0], [1.0, 1.0, 1.0, 0.0])  # L(j1) = -1 exactly
        gm, pm, _, _ = margins(loop)
        self.assertAlmostEqual(pm, 0.0, places=3)
        self.assertAlmostEqual(gm, 1.0, places=3)


class TestMinreal(unittest.TestCase):
    """Uncontrollable and unobservable modes cancel, and nothing else moves."""

    def test_a_compensator_zero_on_a_plant_pole_drops_both(self):
        from minilink.blocks.transfer_function import TransferFunction

        plant = TransferFunction([1.0], [1.0, 3.0, 2.0])  # poles -1, -2
        lead = TransferFunction([1.0, 1.0], [1.0, 10.0])  # zero on the plant pole -1
        loop = lead >> plant

        with pytest.warns(UserWarning, match="Cancelled 1 pole/zero"):
            zeros, poles, _ = pzmap(loop)
        self.assertEqual(len(zeros), 0)
        np.testing.assert_allclose(np.sort(poles.real), [-10.0, -2.0], atol=1e-9)

        zeros, poles, _ = pzmap(loop, minimal=False)
        np.testing.assert_allclose(zeros, [-1.0], atol=1e-9)
        self.assertEqual(len(poles), 3)


class TestSensitivity(unittest.TestCase):
    """S, T, PS and CS built from the pieces agree with the loop they describe."""

    w = np.logspace(-2, 3, 300)

    def response(self, sys, **channel):
        from minilink.analysis.frequency import frequency_response

        return frequency_response(sys, w=self.w, **channel)[1]

    def pieces(self):
        from minilink.blocks.transfer_function import Lead, TransferFunction

        H = TransferFunction([1.0], [1.0, 3.0, 2.0])
        return (
            ("PID", H, PID(4.0, 2.0, 0.5)),
            ("PI", H, PI(2.0, 1.0)),
            ("Lead", TransferFunction([2.0], [1.0, 1.0, 0.0]), Lead(5.0, 1.0, 10.0)),
        )

    def test_s_plus_t_is_one(self):
        from minilink.analysis import complementary_sensitivity, sensitivity

        for label, H, C in self.pieces():
            with self.subTest(controller=label):
                S = sensitivity(plant=H, controller=C)
                T = complementary_sensitivity(plant=H, controller=C)
                np.testing.assert_allclose(
                    self.response(S) + self.response(T), 1.0, atol=1e-12
                )

    def test_a_filter_on_the_measurement(self):
        from minilink.analysis import complementary_sensitivity, sensitivity
        from minilink.blocks.transfer_function import TransferFunction
        from minilink.core.closed_loop import feedback

        H = TransferFunction([1.0], [1.0, 3.0, 2.0])
        C = PID(4.0, 2.0, 0.5)
        F = TransferFunction([1.0], [0.05, 1.0])
        loop = feedback(C >> H, F)

        S = sensitivity(plant=H, controller=C, filter=F)
        T = complementary_sensitivity(plant=H, controller=C, filter=F)
        np.testing.assert_allclose(
            self.response(S), self.response(loop, of="error:e", wrt="r"), atol=1e-9
        )
        np.testing.assert_allclose(
            self.response(T),
            self.response(loop, of="TransferFunction:y", wrt="r"),
            atol=1e-9,
        )

    def test_a_spec_is_one_bode_call(self):
        from minilink.analysis import (
            bode,
            complementary_sensitivity,
            load_sensitivity,
            noise_sensitivity,
            sensitivity,
        )
        from minilink.blocks.transfer_function import TransferFunction

        H = TransferFunction([1.0], [1.0, 3.0, 2.0])
        C = PID(4.0, 2.0, 0.5)
        for function in (
            sensitivity,
            complementary_sensitivity,
            load_sensitivity,
            noise_sensitivity,
        ):
            with self.subTest(function=function.__name__):
                G = function(plant=H, controller=C)
                _, G_db, _ = bode(G, w=2 * np.pi * 0.015)
                self.assertEqual(G_db.shape, (1,))
                s = 2j * np.pi * 0.015
                G_s = np.polyval(G.numerator, s) / np.polyval(G.denominator, s)
                expected = 20 * np.log10(np.abs(G_s))
                self.assertAlmostEqual(G_db[0], expected, places=9)

    def test_a_filter_with_several_channels_is_refused(self):
        from minilink.analysis import sensitivity

        with self.assertRaisesRegex(ValueError, "filter 'Pendulum' must be SISO"):
            sensitivity(Pendulum(), PID(4.0, 2.0, 0.5), filter=Pendulum())


class TestLinearizedSystem(unittest.TestCase):
    """A linearization is the plant's first-order model in the plant's own coordinates."""

    def setUp(self):
        self.plant = Pendulum()
        self.plant.x0 = np.array([0.3, 0.0])
        self.x_up = np.array([np.pi, 0.0])
        self.lin = linearize(self.plant, x_bar=self.x_up)

    def test_a_run_of_it_is_the_plants_linear_prediction(self):
        lin = self.lin
        dx0 = np.array([0.05, 0.0])
        run = lin.compute_trajectory(x0=self.x_up + dx0, tf=1.0, n_samples=11)
        deviations = lin.deviation_model().compute_trajectory(
            x0=dx0, tf=1.0, n_samples=11
        )
        plant_run = self.plant.compute_trajectory(
            x0=self.x_up + dx0, tf=1.0, n_samples=11
        )
        np.testing.assert_allclose(run.x, deviations.x + self.x_up[:, None], atol=1e-6)
        np.testing.assert_allclose(run.x, plant_run.x, atol=5e-3)

    def test_the_deviation_model_is_the_pure_lti_system(self):
        model = self.lin.deviation_model()
        self.assertIs(type(model), LTISystem)
        np.testing.assert_allclose(model.A(), self.lin.A())
        self.assertEqual(model.state.labels, ["Δtheta", "Δdtheta"])
        self.assertEqual(model.inputs["u"].labels, ["Δtau"])
        np.testing.assert_allclose(model.f(np.zeros(2), np.zeros(1)), 0.0)

    def test_the_analysis_off_an_equilibrium_warns_once(self):
        from minilink.analysis.frequency import bode, pzmap

        off = linearize(self.plant, x_bar=[np.pi / 4, 0.0])
        with pytest.warns(UserWarning, match="does not rest at the design point"):
            pzmap(off)
        with warnings.catch_warnings():
            warnings.simplefilter("error")
            bode(self.lin)
            pzmap(self.lin)

    def test_a_step_or_sampled_system_gives_the_step_twin(self):
        from minilink.dynamics.abstraction.state_space import (
            DiscreteLTISystem,
            LinearizedStepSystem,
        )

        sampled = self.plant % 0.1
        lin = linearize(sampled, x_bar=self.x_up)
        self.assertIsInstance(lin, LinearizedStepSystem)
        self.assertIn("per tick", str(lin))  # a tick law: seconds are the clock's
        self.assertFalse(hasattr(lin, "period"))
        np.testing.assert_allclose(lin.params["x_next_bar"], self.x_up, atol=1e-12)
        np.testing.assert_allclose(
            lin.step(self.x_up, np.zeros(1)), self.x_up, atol=1e-12
        )
        model = lin.deviation_model()
        self.assertIs(type(model), DiscreteLTISystem)
        self.assertFalse(hasattr(model, "period"))
        np.testing.assert_allclose(model.A(), lin.A())


def test_a_minimal_realization_that_does_not_converge_keeps_the_full_model():
    """The channel reduction on a 276-state model falls back to every mode, with a warning."""
    from minilink.analysis.frequency import minimal_channel

    rng = np.random.default_rng(3)
    n = 276
    A = -np.diag(rng.uniform(0.5, 50.0, n)) + np.diag(rng.uniform(5.0, 40.0, n - 1), 1)
    B = rng.standard_normal((n, 1))
    C = rng.standard_normal((1, n))
    D = np.zeros((1, 1))

    with pytest.warns(UserWarning, match="did not converge"):
        A_kept, B_kept, C_kept, D_kept = minimal_channel(A, B, C, D, True)
    assert A_kept is A and B_kept is B and C_kept is C and D_kept is D
