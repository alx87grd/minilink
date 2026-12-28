"""The gain designs and the blocks that carry their gains."""

import unittest

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from minilink import DynamicSystem
from minilink.analysis.linearization import linearize
from minilink.control.design import (
    lqr,
    lqr_finite_horizon,
    lqr_gain,
    lqr_gain_schedule,
    lqr_trajectory,
)
from minilink.control.impedance import Impedance, IntegralImpedance
from minilink.control.siso import PD, PI, PID, P
from minilink.control.state import (
    TrajectoryFeedback,
)
from minilink.core.trajectory import Trajectory
from minilink.dynamics.abstraction.state_space import LTISystem
from minilink.dynamics.catalog.equations.integrators import DoubleIntegrator
from minilink.dynamics.catalog.mass_spring_damper.linear import SingleMass
from minilink.dynamics.catalog.pendulum.pendulum import InvertedPendulum, Pendulum


class TestLQR(unittest.TestCase):
    def test_a_design_takes_a_system(self):
        lti = linearize(InvertedPendulum(), [0.0, 0.0])
        Q, R = np.eye(2), np.eye(1)
        with self.assertRaisesRegex(TypeError, r"lqr_gain\(A, B, Q, R\)"):
            lqr(lti.A(), Q, R)  # arrays go to the gain
        with self.assertRaisesRegex(TypeError, r"call it, sys\.A\(\)"):
            lqr_gain(lti.A, lti.B(), Q, R)  # the method, not its matrix


class TestTrajectoryLQR(unittest.TestCase):
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    B = np.array([[0.0], [1.0]])
    Q = np.diag([10.0, 1.0])
    R = np.array([[1.0]])

    @staticmethod
    def sinusoid(tf=8.0, n=161):
        # x_d = [sin t, cos t] is a trajectory of the double integrator under u_d = -sin t
        t = np.linspace(0.0, tf, n)
        x_d = np.vstack([np.sin(t), np.cos(t)])
        u_d = -np.sin(t).reshape(1, -1)
        return Trajectory(t=t, x=x_d, u=u_d)

    def test_equilibrium_reference_gives_the_stationary_gain_everywhere(self):
        t = np.linspace(0.0, 5.0, 51)
        rest = Trajectory(t=t, x=np.zeros((2, 51)), u=np.zeros((1, 51)))
        ctl = lqr_trajectory(DoubleIntegrator(), rest, self.Q, self.R)
        K_inf = lqr_gain(self.A, self.B, self.Q, self.R)
        np.testing.assert_allclose(
            ctl.params["K"], np.broadcast_to(K_inf, (51, 1, 2)), atol=1e-6
        )

    def test_block_interpolates_and_holds_the_end_point(self):
        reference = self.sinusoid(tf=1.0, n=3)  # samples at t = 0, 0.5, 1
        K = np.zeros((3, 1, 2))
        K[:, 0, 0] = [1.0, 2.0, 3.0]
        ctl = TrajectoryFeedback(reference, K)
        x = reference.x[:, 1]  # on the reference at t = 0.5: only the feedforward acts
        np.testing.assert_allclose(ctl.ctl(None, x, t=0.5), reference.u[:, 1])
        x = reference.x[:, 2] + np.array(
            [1.0, 0.0]
        )  # one unit off the end point, past t_f
        expected = reference.u[:, 2] - K[2] @ np.array([1.0, 0.0])
        np.testing.assert_allclose(ctl.ctl(None, x, t=4.0), expected)
        # between two samples, reference and gain are interpolated linearly
        x_mid = (reference.x[:, 0] + reference.x[:, 1]) / 2.0
        u_mid = (reference.u[:, 0] + reference.u[:, 1]) / 2.0
        np.testing.assert_allclose(ctl.ctl(None, x_mid, t=0.25), u_mid)


class TestFiniteHorizonLQR(unittest.TestCase):
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    B = np.array([[0.0], [1.0]])
    Q = np.eye(2)
    R = np.array([[1.0]])

    def test_long_horizon_recovers_the_stationary_gain(self):
        _, K, _ = lqr_gain_schedule(
            self.A, self.B, self.Q, self.R, np.zeros((2, 2)), horizon=30.0
        )
        np.testing.assert_allclose(
            K[0], lqr_gain(self.A, self.B, self.Q, self.R), atol=1e-6
        )

    def test_gain_schedule_plot_draws_on_plotly(self):
        pytest.importorskip("plotly")
        ctl = lqr_finite_horizon(
            LTISystem(self.A, self.B), self.Q, self.R, S_f=np.zeros((2, 2)), horizon=1.0
        )
        result = ctl.plot_gain_schedule(renderer="plotly", show=False)
        self.assertEqual([trace.type for trace in result.figure.data], ["scatter"] * 2)


class TestP(unittest.TestCase):
    def test_a_gain_of_another_size_is_reported_with_its_own_shape(self):
        with self.assertRaisesRegex(ValueError, r"length-2 vector, got shape \(3, 1\)"):
            P(np.ones((3, 1)), dim=2)


class TestImpedanceIntegralController(unittest.TestCase):
    def test_equations(self):
        pid = IntegralImpedance()
        np.testing.assert_allclose(
            pid.f(np.array([0.0]), np.array([1.0, 0.2, 0.5])), [0.8]
        )
        np.testing.assert_allclose(
            pid.ctl(np.array([0.5]), np.array([1.0, 0.2, 0.5])), [8.0]
        )


class TestImpedanceController(unittest.TestCase):
    def test_a_full_stiffness_matrix_couples_the_axes(self):
        Kp = np.array([[2.0, 1.0], [0.0, 3.0]])
        ctl = Impedance(dim=2, Kp=Kp, Kd=0.0)
        e = np.array([0.9, 1.8])
        u = ctl.ctl(None, np.array([1.0, 2.0, 0.1, 0.2, 0.0, 0.0]))
        np.testing.assert_allclose(u, Kp @ e)
        with self.assertRaisesRegex(ValueError, r"\(2, 2\) matrix"):
            Impedance(dim=2, Kp=np.ones((3, 3)))


class TestCompensatorStateLayout(unittest.TestCase):
    """P / PI / PD carry only the states their terms need.

    A gain is tunable, so ``PID`` cannot drop a state when ``Ki`` or ``Kd`` is
    zero — the dead state would still show as an unobservable pole. The
    dedicated forms make the absence structural, so pole and zero counts match
    the hand calculation.
    """

    def setUp(self):
        self.plant = Pendulum()
        self.plant.params["d"] = 0.5
        self.plant.x0 = np.zeros(2)

    def test_the_pid_law(self):
        """u = Kp e + Ki e_int - Kd dm."""
        ctl = PID(Kp=2.0, Ki=3.0, Kd=0.5, tau=0.1)
        x, u = np.array([1.5, -0.25]), np.array([0.4])
        dm = (-0.4 - (-0.25)) / 0.1
        np.testing.assert_allclose(ctl.ctl(x, u), [2.0 * 0.4 + 3.0 * 1.5 - 0.5 * dm])
        np.testing.assert_allclose(ctl.f(x, u), [0.4, dm])

    def test_filter_time_constant_must_be_positive(self):
        with self.assertRaises(ValueError):
            PID(tau=0.0)
        with self.assertRaises(ValueError):
            PD(Kp=1.0, Kd=1.0, tau=-0.1)
        PI(Kp=1.0, Ki=1.0)  # no filter, no tau to validate


class TestPolePlacement(unittest.TestCase):
    """Ackermann with one input, the robust choice with several, both checked."""

    DOUBLE = (np.array([[0.0, 1.0], [0.0, 0.0]]), np.array([[0.0], [1.0]]))
    TRIPLE = (
        np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 0.0]]),
        np.array([[0.0], [0.0], [1.0]]),
    )

    def test_honest_errors(self):
        from minilink.control.design import place_gain

        A, B = self.DOUBLE
        B_mimo = np.array([[1.0, 0.0], [0.0, 1.0], [1.0, 1.0]])
        for args, message in (
            ((A, [[1.0], [0.0]], [-1.0, -2.0]), "not controllable"),
            ((A, B, [-1.0]), "2 poles needed"),
            ((A, B, [-1.0 + 1.0j, -2.0]), "conjugate pairs"),
            ((np.diag([1.0, 2.0, 3.0]), B_mimo, [-1.0] * 3), "repeated at most"),
        ):
            with (
                self.subTest(message=message),
                self.assertRaisesRegex(ValueError, message),
            ):
                place_gain(*args)


class TestOutputReference(unittest.TestCase):
    """``OutputReference(K, N)``: the textbook output reference."""

    def setUp(self):
        from minilink.control.design import place_gain

        self.plant = SingleMass()
        self.plant.params["b"] = 0.5
        lin = linearize(self.plant, np.zeros(2))
        self.A, self.B, self.C = lin.A(), lin.B(), lin.C()
        self.K = place_gain(self.A, self.B, [-2.0, -3.0])

    def test_n_needs_one_row_per_command(self):
        from minilink.control.state import OutputReference

        with self.assertRaisesRegex(ValueError, "needs 1 row"):
            OutputReference(self.K, np.ones((2, 1)))


def test_pi_and_pd_are_the_pid_without_the_missing_term():
    """The same numbers, limits and wiring, one state fewer."""
    r, y, e_int, y_filt = 0.7, 0.4, 0.2, 0.1
    shared = dict(ports="reference", u_min=-9.0, u_max=0.9)
    signals = np.array([r, y])

    pi = PI(2.0, 3.0, e_int_max=0.1, e_int_min=-0.1, **shared)
    pid = PID(2.0, 3.0, 0.0, e_int_max=0.1, e_int_min=-0.1, **shared)
    x, x_full = np.array([e_int]), np.array([e_int, 0.0])
    np.testing.assert_allclose(pi.ctl(x, signals), pid.ctl(x_full, signals))
    np.testing.assert_allclose(pi.f(x, signals), pid.f(x_full, signals)[:1])

    pd = PD(2.0, 0.05, tau=0.1, y_filt0=y_filt, **shared)
    pid = PID(2.0, 0.0, 0.05, tau=0.1, **shared)
    x, x_full = np.array([y_filt]), np.array([0.0, y_filt])
    np.testing.assert_allclose(pd.x0, x)
    np.testing.assert_allclose(pd.ctl(x, signals), pid.ctl(x_full, signals))
    np.testing.assert_allclose(pd.f(x, signals), pid.f(x_full, signals)[1:])

    assert PI(1.0, 1.0, dim=2).m == PD(1.0, 1.0, dim=2).m == 2


def test_the_gain_along_a_trajectory_follows_the_riccati_equation():
    class Growing(DynamicSystem):  # ẋ = 3 t x + u
        def __init__(self):
            super().__init__(1, input_dim=1)

        def f(self, x, u, t=0.0, params=None):
            return 3.0 * t * x + u

    t = np.linspace(0.0, 1.0, 11)
    law = lqr_trajectory(
        Growing(),
        Trajectory(t=t, x=np.zeros((1, 11)), u=np.zeros((1, 11))),
        [[1.0]],
        [[1.0]],
        [[1.0]],
    )
    # −Ṡ = 2 (3 t) S − S² + 1 from S(1) = 1, and K = S
    exact = solve_ivp(
        lambda t, S: -(6.0 * t * S - S**2 + 1.0),
        (1.0, 0.0),
        [1.0],
        rtol=1e-10,
        atol=1e-12,
    ).y[0, -1]
    assert law.params["K"][0, 0, 0] == pytest.approx(exact, rel=5e-3)
