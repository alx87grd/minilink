"""Unit tests for analysis verbs (linearize, structural, equilibria) and LQR."""

import unittest
import warnings
import numpy as np
import pytest
from minilink.analysis.equilibria import find_equilibrium, find_steady_motion
from minilink.analysis.linearization import linearize, linearize_matrices
from minilink.analysis.structural import (
    controllability,
    controllability_matrix,
    observability,
    observability_matrix,
)
from minilink.control.design import (
    lqr,
    lqr_finite_horizon,
    lqr_gain,
    lqr_gain_schedule,
    lqr_trajectory,
)
from minilink.core.trajectory import Trajectory
from minilink.core.backends import array_module
from minilink.core.compile.compiler import compile_auto
from minilink.core.diagram import DiagramSystem
from minilink.core.discrete.step_system import StepSystem
from minilink.core.system import DynamicSystem
from minilink.dynamics.catalog.mass_spring_damper.linear import SingleMass
from minilink.dynamics.abstraction.state_space import LTISystem
from minilink.dynamics.catalog.pendulum.pendulum import InvertedPendulum, Pendulum


class _PortLinearSystem(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=2)
        self.name = "Port Linear System"
        self.add_input_port("force")
        self.add_input_port("bias")
        self.add_output_port("y", dim=1, function=self.h, dependencies=("bias",))
        self.add_output_port("speed", dim=1, function=self.speed)

    def f(self, x, u, t=0, params=None):
        force, bias = self.ports(u, "force", "bias")
        xp = array_module(x, u)
        return xp.array([x[1] + bias[0], -2.0 * x[0] + 3.0 * force[0] + 5.0 * bias[0]])

    def h(self, x, u, t=0, params=None):
        _, bias = self.ports(u, "force", "bias")
        xp = array_module(x, u)
        return xp.array([x[0] + 2.0 * bias[0]])

    def speed(self, x, u, t=0, params=None):
        xp = array_module(x, u)
        return xp.array([x[1]])


class _JaxIncompatibleOutputSystem(_PortLinearSystem):
    def __init__(self):
        super().__init__()
        self.add_output_port("bad", dim=1, function=self.bad)

    def bad(self, x, u, t=0, params=None):
        return np.asarray([x[0]], dtype=float)


def _build_port_diagram():
    diagram = DiagramSystem()
    diagram.add_subsystem(_PortLinearSystem(), "plant")
    diagram.add_input_port("force")
    diagram.connect("input", "force", "plant", "force")
    diagram.connect_new_output_port("plant", "speed", "y_meas")
    return diagram


class TestLinearize(unittest.TestCase):
    def test_recovers_linear_system_matrices(self):
        plant = SingleMass(mass=2.0, k=3.0, b=0.5)
        lti = linearize(plant, x_bar=[0.0, 0.0])
        np.testing.assert_allclose(lti.A(), plant.A(), atol=1e-05)
        np.testing.assert_allclose(lti.B(), plant.B(), atol=1e-05)

    def test_pendulum_mode(self):
        lti = linearize(Pendulum(), x_bar=[0.0, 0.0])
        np.testing.assert_allclose(lti.A(), [[0.0, 1.0], [-4.905, 0.0]], atol=0.0001)

    def test_linearize_matrices_returns_raw_matrices(self):
        A, B, C, D = linearize_matrices(
            _PortLinearSystem(), x_bar=[1.0, 2.0], u_bar=[3.0, 4.0]
        )
        np.testing.assert_allclose(A, [[0.0, 1.0], [-2.0, 0.0]], atol=1e-06)
        np.testing.assert_allclose(B, [[0.0, 1.0], [3.0, 5.0]], atol=1e-06)
        np.testing.assert_allclose(C, [[1.0, 0.0]], atol=1e-06)
        np.testing.assert_allclose(D, [[0.0, 2.0]], atol=1e-06)

    def test_linearize_wrapper_matches_matrices(self):
        plant = _PortLinearSystem()
        A, B, C, D = linearize_matrices(plant, x_bar=[1.0, 2.0], u_bar=[3.0, 4.0])
        lti = linearize(plant, x_bar=[1.0, 2.0], u_bar=[3.0, 4.0])
        np.testing.assert_allclose(lti.A(), A)
        np.testing.assert_allclose(lti.B(), B)
        np.testing.assert_allclose(lti.C(), C)
        np.testing.assert_allclose(lti.D(), D)

    def test_selected_input_ports_reduce_b_and_d_columns(self):
        A, B, C, D = linearize_matrices(
            _PortLinearSystem(), x_bar=[1.0, 2.0], u_bar=[3.0, 4.0], wrt="bias"
        )
        self.assertEqual(B.shape, (2, 1))
        self.assertEqual(D.shape, (1, 1))
        np.testing.assert_allclose(A, [[0.0, 1.0], [-2.0, 0.0]], atol=1e-06)
        np.testing.assert_allclose(B, [[1.0], [5.0]], atol=1e-06)
        np.testing.assert_allclose(C, [[1.0, 0.0]], atol=1e-06)
        np.testing.assert_allclose(D, [[2.0]], atol=1e-06)

    def test_selected_leaf_output_ports_reduce_c_and_d_rows(self):
        _, B, C, D = linearize_matrices(
            _PortLinearSystem(), x_bar=[1.0, 2.0], u_bar=[3.0, 4.0], of="speed"
        )
        self.assertEqual(C.shape, (1, 2))
        self.assertEqual(D.shape, (1, 2))
        np.testing.assert_allclose(B, [[0.0, 1.0], [3.0, 5.0]], atol=1e-06)
        np.testing.assert_allclose(C, [[0.0, 1.0]], atol=1e-06)
        np.testing.assert_allclose(D, [[0.0, 0.0]], atol=1e-06)

    def test_diagram_boundary_output_ports(self):
        diagram = _build_port_diagram()
        A, B, C, D = linearize_matrices(
            diagram, x_bar=[1.0, 2.0], u_bar=[3.0], of="y_meas"
        )
        np.testing.assert_allclose(A, [[0.0, 1.0], [-2.0, 0.0]], atol=1e-06)
        np.testing.assert_allclose(B, [[0.0], [3.0]], atol=1e-06)
        np.testing.assert_allclose(C, [[0.0, 1.0]], atol=1e-06)
        np.testing.assert_allclose(D, [[0.0]], atol=1e-06)

    def test_diagram_internal_wire_as_output(self):
        diagram = _build_port_diagram()
        A, B, C, D = linearize_matrices(
            diagram, x_bar=[1.0, 2.0], u_bar=[3.0], of="plant:y", method="fd"
        )
        np.testing.assert_allclose(A, [[0.0, 1.0], [-2.0, 0.0]], atol=1e-06)
        np.testing.assert_allclose(B, [[0.0], [3.0]], atol=1e-06)
        np.testing.assert_allclose(C, [[1.0, 0.0]], atol=1e-06)
        np.testing.assert_allclose(D, [[0.0]], atol=1e-06)

    @pytest.mark.optional
    @pytest.mark.jax
    def test_jax_internal_wire_is_exact(self):
        pytest.importorskip("jax")
        diagram = _build_port_diagram()
        A, B, C, D = linearize_matrices(
            diagram, x_bar=[1.0, 2.0], u_bar=[3.0], of="plant:y", method="jax"
        )
        np.testing.assert_allclose(A, [[0.0, 1.0], [-2.0, 0.0]], atol=1e-06)
        np.testing.assert_allclose(B, [[0.0], [3.0]], atol=1e-06)
        np.testing.assert_allclose(C, [[1.0, 0.0]], atol=1e-06)
        np.testing.assert_allclose(D, [[0.0]], atol=1e-06)

    @pytest.mark.optional
    @pytest.mark.jax
    def test_jax_selected_leaf_output_matches_fd(self):
        pytest.importorskip("jax")
        plant = _PortLinearSystem()
        fd = linearize_matrices(
            plant, x_bar=[1.0, 2.0], u_bar=[3.0, 4.0], of="speed", method="fd"
        )
        exact = linearize_matrices(
            plant, x_bar=[1.0, 2.0], u_bar=[3.0, 4.0], of="speed", method="jax"
        )
        for fd_matrix, exact_matrix in zip(fd, exact):
            np.testing.assert_allclose(fd_matrix, exact_matrix, atol=1e-06)

    @pytest.mark.optional
    @pytest.mark.jax
    def test_jax_diagram_boundary_output_matches_fd(self):
        pytest.importorskip("jax")
        diagram = _build_port_diagram()
        fd = linearize_matrices(
            diagram, x_bar=[1.0, 2.0], u_bar=[3.0], of="y_meas", method="fd"
        )
        exact = linearize_matrices(
            diagram, x_bar=[1.0, 2.0], u_bar=[3.0], of="y_meas", method="jax"
        )
        for fd_matrix, exact_matrix in zip(fd, exact):
            np.testing.assert_allclose(fd_matrix, exact_matrix, atol=1e-06)

    @pytest.mark.optional
    @pytest.mark.jax
    def test_untraceable_output_auto_uses_finite_differences_jax_strict_raises(self):
        pytest.importorskip("jax")
        plant = _JaxIncompatibleOutputSystem()
        with self.assertRaises(RuntimeError):
            linearize_matrices(plant, [1.0, 2.0], [3.0, 4.0], of="bad", method="jax")
        A, B, C, D = linearize_matrices(plant, [1.0, 2.0], [3.0, 4.0], of="bad")
        self.assertEqual(compile_auto(plant)[0], "numpy")
        np.testing.assert_allclose(A, [[0.0, 1.0], [-2.0, 0.0]], atol=1e-06)
        np.testing.assert_allclose(B, [[0.0, 1.0], [3.0, 5.0]], atol=1e-06)
        np.testing.assert_allclose(C, [[1.0, 0.0]], atol=1e-06)
        np.testing.assert_allclose(D, [[0.0, 0.0]], atol=1e-06)


class TestStructural(unittest.TestCase):
    def test_double_integrator_is_controllable_observable(self):
        A = np.array([[0.0, 1.0], [0.0, 0.0]])
        B = np.array([[0.0], [1.0]])
        C = np.array([[1.0, 0.0]])
        model = LTISystem(A, B, C)
        self.assertEqual(controllability(model)[1], 2)
        self.assertEqual(observability(model)[1], 2)
        # the arrays twins give the Kalman matrices themselves
        np.testing.assert_allclose(
            controllability_matrix(A, B), [[0.0, 1.0], [1.0, 0.0]]
        )
        np.testing.assert_allclose(observability_matrix(A, C), [[1.0, 0.0], [0.0, 1.0]])

    def test_uncontrollable_pair_detected(self):
        A = np.array([[1.0, 0.0], [0.0, 2.0]])
        B = np.array([[1.0], [0.0]])
        ctrb, rank = controllability(LTISystem(A, B))
        self.assertEqual(rank, 1)
        np.testing.assert_allclose(ctrb, [[1.0, 1.0], [0.0, 0.0]])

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

    def test_one_rank_rule_for_the_structural_tests_and_the_cancellation(self):
        # The second mode is reached through 1e-11: "controllable" and "cancels in
        # pzmap" must give the same answer on the same pair
        A = np.diag([-1.0, -2.0])
        B = np.array([[1.0], [1e-11]])
        C = np.array([[1.0, 1.0]])
        from minilink.analysis import linear

        model = LTISystem(A, B, C)
        self.assertEqual(controllability(model)[1], 1)
        self.assertEqual(linear.minreal(A, B, C, np.zeros((1, 1)))[0].shape[0], 1)
        self.assertEqual(observability(LTISystem(A.T, B, B.T))[1], 1)
        self.assertEqual(controllability(model, tol=1e-13)[1], 2)


class TestEquilibria(unittest.TestCase):
    def test_pendulum_hanging_equilibrium(self):
        x_eq = find_equilibrium(Pendulum(), x_guess=[0.3, 0.0])
        np.testing.assert_allclose(x_eq, [0.0, 0.0], atol=1e-06)

    def test_a_cars_cruise_is_a_steady_motion_not_an_equilibrium(self):
        from minilink.dynamics.catalog.vehicles.drivetrain_bicycle import (
            DrivetrainBicycle,
        )

        car = DrivetrainBicycle()
        v = 8.0
        x_guess = np.array(
            [1.0, 2.0, 0.3, v, 0.0, 0.0, v / car.params["r_r"], 0.0, 100.0]
        )
        u_guess = np.array([100.0, 0.0])

        # Its position keeps moving: no state cancels every rate
        with self.assertRaises(RuntimeError):
            find_equilibrium(car, x_guess, u_guess)

        # The wheel rate and the power that hold the speed, the pose and the speed given
        x, u = find_steady_motion(
            car,
            x_guess,
            u_guess,
            zero=("vx", "w_rear", "P"),
            free=("w_rear", "P", "P_cmd"),
        )
        dx = car.f(x, u, 0.0)
        np.testing.assert_allclose(dx[[3, 4, 5, 6, 7, 8]], 0.0, atol=1e-6)
        np.testing.assert_allclose(dx[0:2], v * np.array([np.cos(0.3), np.sin(0.3)]))
        np.testing.assert_allclose(x[[0, 1, 2, 3]], [1.0, 2.0, 0.3, v])
        self.assertGreater(u[0], 0.0)
        self.assertAlmostEqual(u[0], x[8])

    def test_a_steady_motion_with_every_state_free_is_the_equilibrium(self):
        x, u = find_steady_motion(Pendulum(), x_guess=[3.0, 0.0])
        np.testing.assert_allclose(x, [np.pi, 0.0], atol=1e-6)
        np.testing.assert_allclose(u, [0.0])

        with self.assertRaisesRegex(ValueError, "need as many unknowns"):
            find_steady_motion(Pendulum(), zero=("theta",), free=())

    def test_the_guess_defaults_to_the_nominal_state_not_x0(self):
        pendulum = Pendulum()
        pendulum.x0 = np.array([3.0, 0.0])
        np.testing.assert_allclose(pendulum.find_equilibrium(), [0.0, 0.0], atol=1e-6)

        pendulum.state.nominal_value = np.array([3.0, 0.0])
        np.testing.assert_allclose(pendulum.find_equilibrium(), [np.pi, 0.0], atol=1e-6)


class TestLQR(unittest.TestCase):
    def test_gain_stabilizes_double_integrator(self):
        A = np.array([[0.0, 1.0], [0.0, 0.0]])
        B = np.array([[0.0], [1.0]])
        K = lqr_gain(A, B, Q=np.eye(2), R=np.array([[1.0]]))
        closed_poles = np.linalg.eigvals(A - B @ K)
        self.assertTrue(np.all(closed_poles.real < 0.0))

    def test_the_model_and_the_plant_give_one_design(self):
        plant = InvertedPendulum()
        x_bar = [0.3, 0.0]
        Q = np.diag([10.0, 1.0])
        R = np.array([[1.0]])
        lti = linearize(plant, x_bar=x_bar)
        on_model = lqr(lti, Q, R)
        on_plant = lqr(plant, Q, R, x_bar=x_bar)
        for controller in (on_model, on_plant):
            np.testing.assert_allclose(
                controller.params["K"], lqr_gain(lti.A(), lti.B(), Q, R)
            )
            np.testing.assert_allclose(controller.inputs["r"].nominal_value, x_bar)
            np.testing.assert_allclose(controller.params["u_bar"], lti.u_bar)
        # keywords for the weights, and the nominal state when x_bar is omitted
        np.testing.assert_allclose(
            lqr(plant, Q=Q, R=R, x_bar=x_bar).params["K"], on_plant.params["K"]
        )
        plant.state.nominal_value = np.array(x_bar, dtype=float)
        np.testing.assert_allclose(lqr(plant, Q, R).params["K"], on_plant.params["K"])

    def test_a_plant_with_noise_ports_is_designed_about_its_command(self):
        from minilink.analysis.linearization import design_model
        from minilink.dynamics.catalog.pendulum.cartpole import (
            CartPole,
            NoisyCartPole,
        )

        x_up = np.array([0.0, np.pi, 0.0, 0.0])
        model = design_model(NoisyCartPole(), x_up)
        self.assertEqual(model.B().shape, (4, 1))
        self.assertEqual(model.D().shape, (4, 1))
        np.testing.assert_allclose(model.u_bar, [0.0])
        quiet = design_model(CartPole(), x_up)
        np.testing.assert_allclose(model.A(), quiet.A())
        np.testing.assert_allclose(model.B(), quiet.B())
        from minilink.blocks.routing import Gain

        box = (CartPole() >> Gain(np.eye(4)[:2])).expose(
            "x"
        )  # positions measured, state on the edge
        sensed = design_model(box, x_up)
        self.assertEqual(sensed.C().shape, (2, 4))
        np.testing.assert_allclose(sensed.y_bar, x_up[:2])
        Q, R = np.diag([1.0, 10.0, 1.0, 1.0]), np.array([[0.1]])
        K_noisy = lqr(NoisyCartPole(), Q, R, x_bar=x_up).params["K"]
        K_quiet = lqr(CartPole(), Q, R, x_bar=x_up).params["K"]
        self.assertEqual(K_noisy.shape, (1, 4))
        np.testing.assert_allclose(K_noisy, K_quiet)

    def test_a_design_takes_a_system(self):
        lti = linearize(InvertedPendulum(), [0.0, 0.0])
        Q, R = np.eye(2), np.eye(1)
        with self.assertRaisesRegex(TypeError, r"lqr_gain\(A, B, Q, R\)"):
            lqr(lti.A(), Q, R)  # arrays go to the gain
        with self.assertRaisesRegex(TypeError, r"call it, sys\.A\(\)"):
            lqr_gain(lti.A, lti.B(), Q, R)  # the method, not its matrix

    def test_a_design_on_a_linearization_regulates_to_its_point(self):
        """lqr(lin) @ lin holds x̄, and near x̄ it is the plant loop's linear prediction."""
        plant = Pendulum()
        x_up = np.array([np.pi, 0.0])
        lin = linearize(plant, x_bar=x_up)
        Q, R = np.diag([10.0, 1.0]), np.array([[1.0]])
        law = lqr(lin, Q, R)
        x0 = x_up + np.array([-0.01, 0.0])

        on_model = (law @ lin).compute_trajectory(x0=x0, tf=6.0, n_samples=61)
        on_plant = (law @ plant).compute_trajectory(x0=x0, tf=6.0, n_samples=61)

        np.testing.assert_allclose(on_model.x[:, -1], x_up, atol=1e-6)
        np.testing.assert_allclose(on_model.x, on_plant.x, atol=1e-4)
        # a point given re-linearizes the model there: the same gain, the new target
        moved = lqr(lin, Q, R, x_bar=[np.pi + 0.1, 0.0])
        np.testing.assert_allclose(moved.params["K"], law.params["K"])
        np.testing.assert_allclose(moved.inputs["r"].nominal_value, [np.pi + 0.1, 0])

    def test_lqr_closed_loop_stabilizes_inverted_pendulum(self):
        plant = InvertedPendulum()
        controller = lqr(
            plant, Q=np.diag([10.0, 1.0]), R=np.array([[1.0]]), x_bar=[0.0, 0.0]
        )
        diagram = DiagramSystem()
        diagram.add_subsystem(controller, "controller")
        diagram.add_subsystem(plant, "plant")
        diagram.connect("plant", "x", "controller", "x")
        diagram.connect("controller", "u", "plant", "u")
        plant.x0 = np.array([0.2, 0.0])
        traj = diagram.compute_trajectory(tf=10.0, n_samples=1001, verbose=False)
        np.testing.assert_allclose(traj.x[:, -1], [0.0, 0.0], atol=0.01)


from minilink.control.impedance import Impedance, IntegralImpedance
from minilink.control.siso import P
from minilink.control.siso import PD, PI, PID
from minilink.control.state import (
    StateFeedback,
    TimeVaryingFeedback,
    TrajectoryFeedback,
)
from minilink.dynamics.catalog.equations.integrators import DoubleIntegrator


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

    def test_tracks_a_moving_reference_from_a_perturbed_start(self):
        reference = self.sinusoid()
        plant = DoubleIntegrator()
        ctl = lqr_trajectory(plant, reference, self.Q, self.R)
        plant.x0 = reference.x[:, 0] + np.array([0.5, 0.5])
        loop = ctl @ plant
        traj = loop.compute_trajectory(tf=8.0, n_samples=801, verbose=False)
        np.testing.assert_allclose(traj.x[:, -1], reference.x[:, -1], atol=0.02)

    def test_stiff_weights_on_a_coarse_reference_stay_exact(self):
        # heavy state weight and a 0.4 s knot spacing: explicit Euler blows up here
        from scipy.integrate import solve_ivp
        from scipy.linalg import solve_continuous_are

        reference = self.sinusoid(tf=8.0, n=21)
        Q = 1e3 * self.Q
        A, B, R_inv = self.A, self.B, np.linalg.inv(self.R)
        K = lqr_trajectory(DoubleIntegrator(), reference, Q, self.R).params["K"]

        def riccati_rhs(tau, s):
            S = s.reshape(2, 2)
            return (S @ A + A.T @ S - S @ B @ R_inv @ B.T @ S + Q).ravel()

        # the same equation integrated adaptively, from the final sample back to t = 0
        t = reference.t
        S = solve_continuous_are(A, B, Q, self.R)
        for k in range(len(t) - 1, 0, -1):
            solution = solve_ivp(
                riccati_rhs, (0.0, t[k] - t[k - 1]), S.ravel(), rtol=1e-10, atol=1e-12
            )
            S = solution.y[:, -1].reshape(2, 2)
        np.testing.assert_allclose(K[0], R_inv @ B.T @ S, rtol=1e-6)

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

    def test_schedule_starts_at_the_terminal_weight(self):
        S_f = np.diag([3.0, 2.0])
        t, K, S = lqr_gain_schedule(self.A, self.B, self.Q, self.R, S_f, horizon=2.0)
        self.assertEqual(K.shape, (1001, 1, 2))
        np.testing.assert_allclose(t[[0, -1]], [0.0, 2.0])
        np.testing.assert_allclose(S[-1], S_f)
        np.testing.assert_allclose(K[-1], np.linalg.solve(self.R, self.B.T @ S_f))

    def test_long_horizon_recovers_the_stationary_gain(self):
        _, K, _ = lqr_gain_schedule(
            self.A, self.B, self.Q, self.R, np.zeros((2, 2)), horizon=30.0
        )
        np.testing.assert_allclose(
            K[0], lqr_gain(self.A, self.B, self.Q, self.R), atol=1e-6
        )

    def test_schedule_matches_the_riccati_equation(self):
        t, _, S = lqr_gain_schedule(
            self.A,
            self.B,
            self.Q,
            self.R,
            np.diag([1.0, 2.0]),
            horizon=3.0,
            n_samples=3001,
        )
        R_inv = np.linalg.inv(self.R)
        A, B, Q = self.A, self.B, self.Q
        # central difference of S against the right-hand side, at an interior sample
        k = 1500
        dS_dt = (S[k + 1] - S[k - 1]) / (t[k + 1] - t[k - 1])
        rhs = -(S[k] @ A + A.T @ S[k] - S[k] @ B @ R_inv @ B.T @ S[k] + Q)
        np.testing.assert_allclose(dS_dt, rhs, atol=1e-5)
        np.testing.assert_allclose(S, np.swapaxes(S, 1, 2))  # symmetric throughout

    def test_stiff_pair_on_a_coarse_grid_matches_a_fine_grid(self):
        # a fast pole at -1000 rad/s: ‖H‖ Δt ≫ 1 on every grid below
        A = np.array([[0.0, 1.0], [-1.0, -1000.0]])
        B, Q, R, S_f, tf = self.B, self.Q, self.R, np.zeros((2, 2)), 5.0
        _, _, S_fine = lqr_gain_schedule(A, B, Q, R, S_f, tf, n_samples=10001)
        for n_steps in (2, 11, 101):
            _, K, S = lqr_gain_schedule(A, B, Q, R, S_f, tf, n_samples=n_steps)
            stride = 10000 // (n_steps - 1)
            self.assertTrue(np.all(np.isfinite(K)))
            np.testing.assert_allclose(S, S_fine[::stride], rtol=1e-8, atol=1e-12)

    def test_scheduled_gain_interpolates_and_holds(self):
        t = np.array([0.0, 1.0, 2.0])
        K = np.array([[[1.0, 0.0]], [[2.0, 0.0]], [[3.0, 0.0]]])
        ctl = TimeVaryingFeedback(t, K)
        z = np.array([1.0, 0.0, 0.0, 0.0])  # x = [1, 0], r = 0
        np.testing.assert_allclose(ctl.ctl(None, z, t=-1.0), [-1.0])
        np.testing.assert_allclose(ctl.ctl(None, z, t=0.0), [-1.0])
        np.testing.assert_allclose(ctl.ctl(None, z, t=1.5), [-2.5])
        np.testing.assert_allclose(ctl.ctl(None, z, t=9.0), [-3.0])
        stationary = TimeVaryingFeedback(t, K, K_after=[[7.0, 0.0]])
        np.testing.assert_allclose(stationary.ctl(None, z, t=2.0), [-3.0])
        np.testing.assert_allclose(stationary.ctl(None, z, t=2.5), [-7.0])

    def test_scheduled_gain_refuses_a_gain_after_of_another_shape(self):
        t = np.array([0.0, 1.0, 2.0])
        K = np.array([[[1.0, 0.0]], [[2.0, 0.0]], [[3.0, 0.0]]])
        for K_after in ([[7.0]], [[7.0, 0.0], [0.0, 7.0]], 7.0):
            with self.assertRaisesRegex(ValueError, r"K_after must have shape"):
                TimeVaryingFeedback(t, K, K_after=K_after)

    def test_gain_schedule_plot_draws_every_entry(self):
        import matplotlib

        matplotlib.use("Agg")
        ctl = lqr_finite_horizon(
            LTISystem(self.A, self.B), self.Q, self.R, S_f=np.zeros((2, 2)), horizon=1.0
        )
        ax = ctl.plot_gain_schedule(show=False).axes
        self.assertEqual(len(ax.lines), 2)  # one line per entry of the 1 x 2 gain

    def test_gain_schedule_plot_draws_on_plotly(self):
        pytest.importorskip("plotly")
        ctl = lqr_finite_horizon(
            LTISystem(self.A, self.B), self.Q, self.R, S_f=np.zeros((2, 2)), horizon=1.0
        )
        result = ctl.plot_gain_schedule(renderer="plotly", show=False)
        self.assertEqual([trace.type for trace in result.figure.data], ["scatter"] * 2)

    def test_finite_horizon_after_stationary_keeps_regulating(self):
        ctl = lqr_finite_horizon(
            LTISystem(self.A, self.B),
            self.Q,
            self.R,
            S_f=np.zeros((2, 2)),
            horizon=2.0,
            after="stationary",
        )
        z = np.array([1.0, 0.0, 0.0, 0.0])
        np.testing.assert_allclose(ctl.ctl(None, z, t=2.0), [0.0], atol=1e-12)
        np.testing.assert_allclose(
            ctl.ctl(None, z, t=5.0),
            -lqr_gain(self.A, self.B, self.Q, self.R) @ [1.0, 0.0],
        )

    def test_finite_horizon_loop_reaches_the_target(self):
        ctl = lqr_finite_horizon(
            LTISystem(self.A, self.B), self.Q, self.R, S_f=20.0 * np.eye(2), horizon=5.0
        )
        plant = DoubleIntegrator()
        plant.x0 = np.array([1.0, 0.0])
        loop = ctl @ plant
        traj = loop.compute_trajectory(tf=5.0, n_samples=501, verbose=False)
        np.testing.assert_allclose(traj.x[:, -1], [0.0, 0.0], atol=0.02)


class TestP(unittest.TestCase):
    def test_decoupled_law_per_axis(self):
        ctl = P([2.0, 3.0], dim=2, ports="reference")
        u = ctl.ctl(np.zeros(0), np.array([1.0, 1.0, 0.0, 0.0]))
        np.testing.assert_allclose(u, [2.0, 3.0])
        self.assertEqual(ctl.n, 0)

    def test_limits_clip_the_command(self):
        ctl = P(10.0, u_max=1.0)
        np.testing.assert_allclose(ctl.ctl(np.zeros(0), np.array([0.5])), [1.0])

    def test_a_gain_of_another_size_is_reported_with_its_own_shape(self):
        with self.assertRaisesRegex(ValueError, r"length-2 vector, got shape \(3, 1\)"):
            P(np.ones((3, 1)), dim=2)

    def test_a_coupled_gain_is_a_gain_block_in_the_loop(self):
        from minilink import Gain

        K = np.array([[1.0, 0.5]])
        loop = Gain(K) @ Pendulum()
        self.assertEqual(list(loop.subsystems), ["controller", "plant", "error"])


class TestStateFeedbackController(unittest.TestCase):
    def test_reference_defaults_to_x_bar(self):
        ctl = StateFeedback(np.array([[1.0, 2.0]]), x_bar=[0.5, 0.0], u_bar=[0.1])
        np.testing.assert_allclose(ctl.inputs["r"].nominal_value, [0.5, 0.0])

    def test_an_operating_point_of_the_wrong_size_is_refused(self):
        K = np.array([[1.0, 2.0]])
        with self.assertRaisesRegex(ValueError, r"u_bar must have shape \(1,\)"):
            StateFeedback(K, u_bar=[0.5, 0.5])
        with self.assertRaisesRegex(ValueError, r"x_bar must have shape \(2,\)"):
            TimeVaryingFeedback([0.0, 1.0], [K, K], x_bar=[0.0])

    def test_a_state_feedback_prints_and_reads_its_gain(self):
        K = np.array([[1.0, 2.0]])
        ctl = StateFeedback(K)
        np.testing.assert_array_equal(ctl.K, K)
        self.assertIn("K = [[1. 2.]]", str(ctl))
        with self.assertRaises(AttributeError):
            ctl.K = np.zeros((1, 2))
        designed = lqr(Pendulum(), np.eye(2), np.eye(1), x_bar=np.array([np.pi, 0.0]))
        np.testing.assert_array_equal(designed.K, designed.params["K"])
        self.assertIn("K = [[", str(designed))
        from minilink.control.state import OutputReference

        reference = OutputReference(K, N=[[1.0]])
        self.assertIn("K = [[1. 2.]]", str(reference))

    def test_state_feedback_law(self):
        K = np.array([[1.0, 2.0]])
        ctl = StateFeedback(K, x_bar=[0.0, 0.0], u_bar=[0.5])
        u = ctl.ctl(None, np.array([1.0, 1.0, 0.0, 0.0]))
        np.testing.assert_allclose(u, [0.5 - 3.0])


class TestImpedanceIntegralController(unittest.TestCase):
    def test_equations(self):
        pid = IntegralImpedance()
        np.testing.assert_allclose(
            pid.f(np.array([0.0]), np.array([1.0, 0.2, 0.5])), [0.8]
        )
        np.testing.assert_allclose(
            pid.ctl(np.array([0.5]), np.array([1.0, 0.2, 0.5])), [8.0]
        )

    def test_closed_loop_removes_steady_state_error(self):
        plant = DoubleIntegrator()
        pid = IntegralImpedance(Kp=5.0, Ki=1.0, Kd=4.0)
        setpoint = 1.0
        pid.inputs["r"].nominal_value = np.array([setpoint])
        diagram = DiagramSystem()
        diagram.add_subsystem(pid, "pid")
        diagram.add_subsystem(plant, "plant")
        diagram.connect("plant", "x", "pid", "y")
        diagram.connect("pid", "u", "plant", "u")
        traj = diagram.compute_trajectory(tf=40.0, n_samples=4001, verbose=False)
        position = traj.x[1, -1]
        speed = traj.x[2, -1]
        self.assertAlmostEqual(position, setpoint, places=2)
        self.assertAlmostEqual(speed, 0.0, places=2)


class TestPID(unittest.TestCase):
    def test_equations(self):
        pid = PID(Kp=10.0, Ki=1.0, Kd=1.0, tau=0.1, ports="reference")
        np.testing.assert_allclose(
            pid.f(np.array([0.0, 0.2]), np.array([1.0, 0.2])), [0.8, 0.0]
        )
        np.testing.assert_allclose(
            pid.ctl(np.array([0.5, 0.2]), np.array([1.0, 0.2])), [8.5]
        )

    def test_f_is_jax_traceable(self):
        pytest = __import__("pytest")
        jax = pytest.importorskip("jax")
        import jax.numpy as jnp

        pid = PID(
            ports="reference",
            Kp=10.0,
            Ki=1.0,
            Kd=1.0,
            u_min=-1.0,
            u_max=1.0,
            e_int_min=-0.5,
            e_int_max=0.5,
        )
        x = jnp.array([0.0, 0.2])
        u = jnp.array([1.0, 0.2])
        jax.make_jaxpr(lambda x, u: pid.f(x, u))(x, u)

    def test_closed_loop_removes_steady_state_error(self):
        plant = DoubleIntegrator()
        pid = PID(ports="reference")
        pid.params.update({"Kp": 5.0, "Ki": 1.0, "Kd": 4.0})
        setpoint = 1.0
        pid.inputs["r"].nominal_value = np.array([setpoint])
        diagram = DiagramSystem()
        diagram.add_subsystem(pid, "pid")
        diagram.add_subsystem(plant, "plant")
        diagram.connect("plant", "y", "pid", "y")
        diagram.connect("pid", "u", "plant", "u")
        traj = diagram.compute_trajectory(tf=40.0, n_samples=4001, verbose=False)
        position = traj.x[2, -1]
        speed = traj.x[3, -1]
        self.assertAlmostEqual(position, setpoint, places=2)
        self.assertAlmostEqual(speed, 0.0, places=2)


class TestImpedanceController(unittest.TestCase):
    def test_gain_init_kwargs(self):
        ctl = Impedance(Kp=100.0, Kd=10.0)
        np.testing.assert_allclose(ctl.params["Kp"], [[100.0]])
        np.testing.assert_allclose(ctl.params["Kd"], [[10.0]])

    def test_vector_regulation(self):
        ctl = Impedance(dim=2, Kp=[2.0, 3.0], Kd=[0.5, 0.5])
        u = ctl.ctl(None, np.array([1.0, 2.0, 0.1, 0.2, 0.3, 0.4]))
        np.testing.assert_allclose(u, [2.0 * 0.9 - 0.5 * 0.3, 3.0 * 1.8 - 0.5 * 0.4])

    def test_a_full_stiffness_matrix_couples_the_axes(self):
        Kp = np.array([[2.0, 1.0], [0.0, 3.0]])
        ctl = Impedance(dim=2, Kp=Kp, Kd=0.0)
        e = np.array([0.9, 1.8])
        u = ctl.ctl(None, np.array([1.0, 2.0, 0.1, 0.2, 0.0, 0.0]))
        np.testing.assert_allclose(u, Kp @ e)
        with self.assertRaisesRegex(ValueError, r"\(2, 2\) matrix"):
            Impedance(dim=2, Kp=np.ones((3, 3)))

    def test_the_limits_clip_the_command_and_hold_the_integrator(self):
        ctl = Impedance(Kp=10.0, Kd=0.0, u_max=1.0)
        np.testing.assert_allclose(ctl.ctl(None, np.array([1.0, 0.0, 0.0])), [1.0])
        pid = IntegralImpedance(Kp=10.0, Ki=1.0, Kd=0.0, u_max=1.0)
        # the command sits on u_max with the error pushing further: the integrator is held
        np.testing.assert_allclose(
            pid.f(np.array([0.0]), np.array([1.0, 0.0, 0.0])), [0.0]
        )
        # a small error, no saturation: ė_int = e
        np.testing.assert_allclose(
            pid.f(np.array([0.0]), np.array([0.05, 0.0, 0.0])), [0.05]
        )

    def test_vector_tracking_ref(self):
        ctl = Impedance(dim=2, tracking_ref=True, Kp=[1.0, 1.0], Kd=[1.0, 1.0])
        u = ctl.ctl(None, np.array([1.0, 2.0, 0.0, 0.0, 0.5, 0.1, 0.2, 0.3]))
        np.testing.assert_allclose(
            u,
            [
                1.0 * (1.0 - 0.5) + 1.0 * (0.0 - 0.2),
                1.0 * (2.0 - 0.1) + 1.0 * (0.0 - 0.3),
            ],
        )


class TestPIDMIMO(unittest.TestCase):
    def test_dof_two_diagonal(self):
        pid = PID(dim=2, Kp=2.0, Ki=1.0, Kd=0.5, tau=0.1, ports="reference")
        np.testing.assert_allclose(
            pid.f(np.zeros(4), np.array([1.0, 2.0, 0.0, 0.0])), [1.0, 2.0, 0.0, 0.0]
        )


import os
from minilink.analysis.linearization import linearize
from minilink.analysis.modal import animate_modal, modal_analysis
from minilink.dynamics.abstraction.state_space import LTISystem
from minilink.dynamics.catalog.mass_spring_damper.linear import TwoMass


class _JAXFriendlyOscillator(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=2, input_dim=1, output_dim=1)
        self.name = "JAX Friendly Oscillator"

    def f(self, x, u, t=0, params=None):
        xp = array_module(x, u)
        return xp.array([x[1], -4.0 * x[0] + u[0]])

    def h(self, x, u, t=0, params=None):
        xp = array_module(x, u)
        return xp.array([x[0]])


class TestModalAnalysis(unittest.TestCase):
    def test_two_mass_has_four_modes(self):
        poles, modes = modal_analysis(TwoMass(), x_bar=np.zeros(4))
        self.assertEqual(len(poles), 4)

    def test_pendulum_has_two_modes(self):
        poles, modes = modal_analysis(Pendulum(), x_bar=[0.0, 0.0])
        self.assertEqual(len(poles), 2)

    def test_oscillator_poles(self):
        w = 2.0
        A = np.array([[0.0, 1.0], [-(w**2), 0.0]])
        poles, modes = modal_analysis(LTISystem(A, np.zeros((2, 1))))
        np.testing.assert_allclose(
            np.sort(poles), np.sort([1j * w, -1j * w]), atol=1e-10
        )


class TestPoles(unittest.TestCase):
    """``poles(sys, x_bar)``: the eigenvalues of the linear model's ``A``."""

    def test_the_pendulums_poles_hang_and_stand(self):
        from minilink import poles

        hanging = poles(Pendulum())
        upright = poles(Pendulum(), np.array([np.pi, 0.0]))
        # Undamped: a pair ±jω hanging, a pair ±ω upright, the same ω
        np.testing.assert_allclose(hanging.real, 0.0, atol=1e-9)
        np.testing.assert_allclose(upright.imag, 0.0, atol=1e-9)
        omega = np.max(hanging.imag)
        np.testing.assert_allclose(np.sort(upright.real), [-omega, omega])
        A = linearize(Pendulum(), np.array([np.pi, 0.0])).A()
        np.testing.assert_allclose(
            np.sort(upright.real), np.sort(np.linalg.eigvals(A).real)
        )

    def test_a_linear_model_and_a_linearization_read_their_own_A(self):
        from minilink.analysis import poles

        A = np.array([[0.0, 1.0], [-2.0, -3.0]])
        model = LTISystem(A, np.array([[0.0], [1.0]]))
        np.testing.assert_allclose(np.sort(poles(model).real), [-2.0, -1.0])
        lin = linearize(Pendulum(), np.array([np.pi, 0.0]))
        np.testing.assert_array_equal(poles(lin), np.linalg.eigvals(lin.A()))

    def test_a_step_system_has_its_poles_in_z(self):
        from minilink.analysis import discretize, poles

        dt = 0.1
        stepped = discretize(Pendulum(), dt)
        z = poles(stepped)
        s = poles(Pendulum())
        # A sampled pole z ≈ e^{s dt}, inside the unit circle for a damped plant
        np.testing.assert_allclose(
            np.sort_complex(z), np.sort_complex(np.exp(s * dt)), atol=1e-3
        )

    def test_the_poles_are_the_same_by_finite_differences_and_by_jax(self):
        pytest.importorskip("jax")
        from minilink.analysis import poles

        plant = _JAXFriendlyOscillator()
        np.testing.assert_allclose(
            np.sort_complex(poles(plant, method="fd")),
            np.sort_complex(poles(plant, method="jax")),
            atol=1e-6,
        )


class TestAnimateModal(unittest.TestCase):
    def test_mode_trajectory_starts_at_eigenvector(self):
        x_bar = np.array([0.0, 0.0])
        poles, modes = modal_analysis(Pendulum(), x_bar)
        time = np.linspace(0.0, 2.0, 101)
        delta_x = 0.5 * np.real(modes[:, 0:1] * np.exp(poles[0] * time))
        expected = x_bar + delta_x[:, 0]
        np.testing.assert_allclose(
            expected, x_bar + 0.5 * np.real(modes[:, 0]), atol=1e-10
        )

    @pytest.mark.optional
    def test_animate_one_mode_headless(self):
        os.environ.setdefault("MPLBACKEND", "Agg")
        result = animate_modal(Pendulum(), [0.0, 0.0], mode=0, show=False)
        self.assertEqual(result.renderer, "matplotlib")
        self.assertIsNotNone(result.animation)

    @pytest.mark.optional
    def test_animate_all_modes(self):
        os.environ.setdefault("MPLBACKEND", "Agg")
        results = animate_modal(Pendulum(), [0.0, 0.0], mode="all", show=False)
        self.assertEqual(len(results), 2)


class TestModalFacade(unittest.TestCase):
    @pytest.mark.optional
    def test_facade_animate(self):
        os.environ.setdefault("MPLBACKEND", "Agg")
        result = Pendulum().animate_modal(x_bar=[0.0, 0.0], mode=0, show=False)
        self.assertEqual(result.renderer, "matplotlib")


@pytest.mark.optional
@pytest.mark.jax
class TestModalJAXLinearization(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        pytest.importorskip("jax")

    def test_jax_poles_match_fd(self):
        plant = _JAXFriendlyOscillator()
        x_bar = [0.0, 0.0]
        fd_poles, _ = modal_analysis(plant, x_bar, method="fd")
        jax_poles, _ = modal_analysis(plant, x_bar, method="jax")
        np.testing.assert_allclose(np.sort(fd_poles), np.sort(jax_poles), atol=0.0001)
        fd_lti = linearize(plant, x_bar, method="fd")
        jax_lti = linearize(plant, x_bar, method="jax")
        np.testing.assert_allclose(fd_lti.A(), jax_lti.A(), atol=0.0001)


class TestInvertedPendulumModes(unittest.TestCase):
    def test_upright_has_unstable_real_mode(self):
        poles, modes = modal_analysis(InvertedPendulum(), x_bar=[0.0, 0.0])
        self.assertTrue(any((pole.real > 0.0 for pole in poles)))


class TestModalAPI(unittest.TestCase):
    def test_linearization_keyword_removed(self):
        with self.assertRaises(TypeError):
            modal_analysis(Pendulum(), x_bar=[0.0, 0.0], linearization="fd")


from minilink.analysis.frequency import bode, margins, pzmap, transfer_function
from minilink.analysis.time_response import step_response
from minilink.graphical.common.plot_result import PlotResult


class FrequencyPlant(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=1)
        self.name = "Frequency Plant"
        self.add_input_port("force", dim=2, labels=["left_force", "right_force"])
        self.add_input_port("bias", labels=["bias"])
        self.add_output_port(
            "y",
            dim=2,
            function=self.h,
            dependencies="all",
            labels=["position", "speed"],
        )
        self.add_output_port(
            "sensor",
            dim=1,
            function=self.sensor,
            dependencies=("bias",),
            labels=["sensor"],
        )

    def f(self, x, u, t=0, params=None):
        force, bias = self.ports(u, "force", "bias")
        xp = array_module(x, u)
        dx = xp.array([-2.0 * x[0] + 3.0 * force[0] + 5.0 * force[1] + 7.0 * bias[0]])
        return dx

    def h(self, x, u, t=0, params=None):
        force, _ = self.ports(u, "force", "bias")
        xp = array_module(x, u)
        y = xp.array([x[0] + 11.0 * force[0], 2.0 * x[0] + 13.0 * force[1]])
        return y

    def sensor(self, x, u, t=0, params=None):
        _, bias = self.ports(u, "force", "bias")
        xp = array_module(x, u)
        y = xp.array([4.0 * x[0] + 17.0 * bias[0]])
        return y


def build_frequency_diagram():
    diagram = DiagramSystem()
    diagram.add_subsystem(FrequencyPlant(), "plant")
    diagram.add_input_port("force", dim=2)
    diagram.add_input_port("bias")
    diagram.connect("input", "force", "plant", "force")
    diagram.connect("input", "bias", "plant", "bias")
    return diagram


def test_bode_selects_named_port_and_component():
    plant = FrequencyPlant()
    w, mag, phase = bode(
        plant,
        x_bar=[0.0],
        u_bar=[0.0, 0.0, 0.0],
        wrt=("force", 1),
        of=("y", 1),
        w=[1.0],
    )
    G = 13.0 + 10.0 / (2.0 + 1j)
    np.testing.assert_allclose(w, [1.0])
    np.testing.assert_allclose(mag, [20.0 * np.log10(abs(G))], atol=1e-06)
    np.testing.assert_allclose(phase, [np.angle(G) * 180.0 / np.pi], atol=1e-06)


def test_bode_selects_nonprimary_output_port():
    plant = FrequencyPlant()
    _, mag, phase = bode(
        plant,
        x_bar=[0.0],
        u_bar=[0.0, 0.0, 0.0],
        wrt="bias",
        of="sensor",
        w=[1.0],
    )
    G = 17.0 + 28.0 / (2.0 + 1j)
    np.testing.assert_allclose(mag, [20.0 * np.log10(abs(G))], atol=1e-06)
    np.testing.assert_allclose(phase, [np.angle(G) * 180.0 / np.pi], atol=1e-06)


def test_bode_selects_internal_diagram_output_port():
    diagram = build_frequency_diagram()
    _, mag, phase = bode(
        diagram,
        x_bar=[0.0],
        u_bar=[0.0, 0.0, 0.0],
        wrt="bias",
        of="plant:sensor",
        w=[1.0],
    )
    G = 17.0 + 28.0 / (2.0 + 1j)
    np.testing.assert_allclose(mag, [20.0 * np.log10(abs(G))], atol=1e-06)
    np.testing.assert_allclose(phase, [np.angle(G) * 180.0 / np.pi], atol=1e-06)


def test_pzmap_returns_zeros_poles_and_gain_for_selected_channel():
    plant = FrequencyPlant()
    zeros, poles, gain = pzmap(
        plant,
        x_bar=[0.0],
        u_bar=[0.0, 0.0, 0.0],
        wrt=("force", 1),
        of=("y", 1),
    )
    np.testing.assert_allclose(zeros, [-36.0 / 13.0], atol=1e-06)
    np.testing.assert_allclose(poles, [-2.0], atol=1e-06)
    np.testing.assert_allclose(gain, 13.0, atol=1e-06)


def quarter_car(scale_b=1.0, scale_c=1.0):
    """Dorf P2.46: a badly scaled but regular 4-state channel, ``u`` on the sprung mass."""
    mv, mt, k1, b1, k2, b2 = 300.0, 40.0, 15e3, 1e3, 150e3, 100.0
    # fmt: off
    A = np.array([
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
        [-k1 / mv, k1 / mv, -b1 / mv, b1 / mv],
        [k1 / mt, -(k1 + k2) / mt, b1 / mt, -(b1 + b2) / mt],
    ])
    # fmt: on
    B = scale_b * np.array([[0.0], [0.0], [1.0 / mv], [0.0]])
    C = scale_c * np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]])
    num = {
        0: np.array([mt, b1 + b2, k1 + k2]) / (mv * mt),  # sprung-mass position
        1: np.array([b1, k1]) / (mv * mt),  # tire position
    }
    return LTISystem(A, B, C), A, B, C, num


@pytest.mark.parametrize("scale_b, scale_c", [(1.0, 1.0), (1e-6, 1e6), (1e5, 1e-8)])
@pytest.mark.parametrize("i", [0, 1])
def test_transfer_function_keeps_a_small_leading_gain(scale_b, scale_c, i):
    # The leading Markov parameter is 1/mv = 3.3e-3 while |A| ~ 4e3: an absolute
    # tolerance on the Markov scan drops it and returns a zero numerator.
    sys, A, B, C, num = quarter_car(scale_b, scale_c)
    G = transfer_function(sys, of=("y", i))
    np.testing.assert_allclose(G.numerator, scale_b * scale_c * num[i], rtol=1e-09)
    np.testing.assert_allclose(G.denominator, np.poly(np.linalg.eigvals(A)), rtol=1e-09)

    s = 1j
    exact = (C[[i]] @ np.linalg.solve(s * np.eye(4) - A, B))[0, 0]
    np.testing.assert_allclose(
        np.polyval(G.numerator, s) / np.polyval(G.denominator, s), exact, rtol=1e-09
    )

    zeros, poles, gain = pzmap(sys, of=("y", i))
    np.testing.assert_allclose(gain, scale_b * scale_c * num[i][0], rtol=1e-09)
    np.testing.assert_allclose(
        np.sort_complex(zeros), np.sort_complex(np.roots(num[i])), rtol=1e-09
    )
    np.testing.assert_allclose(
        np.sort_complex(poles), np.sort_complex(np.linalg.eigvals(A)), rtol=1e-09
    )


@pytest.mark.optional
@pytest.mark.jax
def test_bode_jax_matches_fd_for_selected_channel():
    pytest.importorskip("jax")
    plant = FrequencyPlant()
    fd = bode(
        plant,
        x_bar=[0.0],
        u_bar=[0.0, 0.0, 0.0],
        wrt=("force", 1),
        of=("y", 1),
        w=[1.0, 10.0],
        method="fd",
    )
    exact = bode(
        plant,
        x_bar=[0.0],
        u_bar=[0.0, 0.0, 0.0],
        wrt=("force", 1),
        of=("y", 1),
        w=[1.0, 10.0],
        method="jax",
    )
    for fd_array, exact_array in zip(fd, exact):
        np.testing.assert_allclose(fd_array, exact_array, atol=1e-06)


@pytest.mark.optional
@pytest.mark.jax
def test_pzmap_jax_matches_fd_for_selected_channel():
    pytest.importorskip("jax")
    plant = FrequencyPlant()
    fd = pzmap(
        plant,
        x_bar=[0.0],
        u_bar=[0.0, 0.0, 0.0],
        wrt=("force", 1),
        of=("y", 1),
        method="fd",
    )
    exact = pzmap(
        plant,
        x_bar=[0.0],
        u_bar=[0.0, 0.0, 0.0],
        wrt=("force", 1),
        of=("y", 1),
        method="jax",
    )
    for fd_value, exact_value in zip(fd, exact):
        np.testing.assert_allclose(fd_value, exact_value, atol=1e-06)


def test_plot_bode_facade_returns_plot_result():
    import matplotlib.pyplot as plt

    plant = FrequencyPlant()
    result = plant.plot_bode(
        x_bar=[0.0],
        u_bar=[0.0, 0.0, 0.0],
        wrt=("force", 1),
        of=("y", 1),
        w=[1.0, 10.0],
        show=False,
    )
    assert isinstance(result, PlotResult)
    assert len(result.axes) == 2
    assert "From: right_force  To: speed" in result.axes[0].get_title()
    plt.close(result.figure)


def test_plot_pzmap_facade_returns_plot_result():
    import matplotlib.pyplot as plt

    plant = FrequencyPlant()
    result = plant.plot_pzmap(
        x_bar=[0.0],
        u_bar=[0.0, 0.0, 0.0],
        wrt=("force", 1),
        of=("y", 1),
        show=False,
    )
    assert isinstance(result, PlotResult)
    assert "From: right_force  To: speed" in result.axes.get_title()
    plt.close(result.figure)


import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from minilink.core.trajectory import Trajectory
from minilink.graphical.phase_plane import phase_plane_figure, plot_phase_plane


class PhasePlaneTestSystem(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=2, input_dim=1, output_dim=2, y_dependencies=())
        self.name = "PhasePlaneTestSystem"
        self.state.labels = ["position", "velocity"]
        self.state.units = ["m", "m/s"]
        self.state.lower = np.array([-2.0, -3.0])
        self.state.upper = np.array([2.0, 3.0])
        self.inputs["u"].nominal_value = np.array([0.5])

    def f(self, x, u, t=0, params=None):
        return np.array([x[1] + u[0], -2.0 * x[0] + t])


class OneStateSystem(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=1, output_dim=1, y_dependencies=())
        self.name = "OneStateSystem"
        self.state.lower = np.array([-1.0])
        self.state.upper = np.array([1.0])

    def f(self, x, u, t=0, params=None):
        return np.array([2.0 * x[0]])


class UnboundedPlanarSystem(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=2, output_dim=2, y_dependencies=())

    def f(self, x, u, t=0, params=None):
        return np.array([x[1], -x[0]])


class TestPhasePlane(unittest.TestCase):
    def tearDown(self):
        plt.close("all")

    def test_phase_plane_figure_evaluates_vector_field(self):
        sys = PhasePlaneTestSystem()
        panel = phase_plane_figure(
            sys,
            x_axis=0,
            y_axis=1,
            t=0.25,
            bounds=((-1.0, 1.0), (-2.0, 2.0)),
            grid_shape=(3, 2),
        ).panels[0]
        field = panel.layers[0]
        self.assertEqual(field.x.shape, (2, 3))
        self.assertEqual(field.y.shape, (2, 3))
        self.assertEqual(panel.x_label, "position [m]")
        self.assertEqual(panel.y_label, "velocity [m/s]")
        np.testing.assert_allclose(field.x[0, 2], 1.0)
        np.testing.assert_allclose(field.y[0, 2], -2.0)
        np.testing.assert_allclose(field.u[0, 2], -1.5)
        np.testing.assert_allclose(field.v[0, 2], -1.75)

    def test_one_state_system_can_use_same_axis_twice(self):
        sys = OneStateSystem()
        field = (
            phase_plane_figure(sys, x_axis=0, y_axis=0, grid_shape=(2, 2))
            .panels[0]
            .layers[0]
        )
        np.testing.assert_allclose(field.u, field.v)
        np.testing.assert_allclose(field.u, 2.0 * field.x)

    def test_infinite_bounds_fall_back_to_trajectory_with_padding(self):
        sys = UnboundedPlanarSystem()
        traj = Trajectory(
            t=np.array([0.0, 1.0]),
            x=np.array([[2.0, 4.0], [-1.0, 3.0]]),
            u=np.zeros((0, 2)),
        )
        panel = phase_plane_figure(sys, traj).panels[0]
        np.testing.assert_allclose(panel.x_lim, (1.9, 4.1))
        np.testing.assert_allclose(panel.y_lim, (-1.2, 3.2))
        path = panel.layers[1]
        np.testing.assert_allclose(path.x, np.array([2.0, 4.0]))
        np.testing.assert_allclose(path.y, np.array([-1.0, 3.0]))

    def test_plot_phase_plane_matplotlib_with_overlay(self):
        sys = PhasePlaneTestSystem()
        traj = Trajectory(
            t=np.array([0.0, 1.0, 2.0]),
            x=np.array([[0.0, 0.5, 1.0], [1.0, 0.0, -1.0]]),
            u=np.zeros((1, 3)),
        )
        result = plot_phase_plane(
            sys, traj, bounds=((-1.0, 1.0), (-1.5, 1.5)), grid_shape=(3, 3), show=False
        )
        self.assertEqual(result.renderer, "matplotlib")
        self.assertIsNotNone(result.figure)
        self.assertIs(result.axes.figure, result.figure)
        self.assertEqual(len(result.axes.lines), 3)

    def test_system_facade_uses_cached_trajectory(self):
        sys = PhasePlaneTestSystem()
        sys.traj = Trajectory(
            t=np.array([0.0, 1.0]),
            x=np.array([[0.0, 1.0], [0.0, -1.0]]),
            u=np.zeros((1, 2)),
        )
        result = sys.plot_phase_plane(
            bounds=((-1.0, 1.0), (-1.0, 1.0)), grid_shape=(3, 3), show=False
        )
        self.assertEqual(result.renderer, "matplotlib")
        self.assertEqual(len(result.axes.lines), 3)

    def test_unsupported_backend_reports_clear_error(self):
        sys = PhasePlaneTestSystem()
        with self.assertRaisesRegex(ValueError, "renderer must be one of"):
            plot_phase_plane(sys, renderer="bokeh", show=False)

    def test_axes_and_grid_refuse_booleans_and_floats(self):
        sys = PhasePlaneTestSystem()
        for axis in (np.bool_(True), 1.0, np.float64(1.0), 0.5):
            with self.subTest(axis=axis):
                with self.assertRaisesRegex(ValueError, "integer state index"):
                    phase_plane_figure(sys, x_axis=axis, grid_shape=(2, 2))
        for grid_shape in ((np.bool_(True), 3), (2.5, 3), (3.0, 3)):
            with self.subTest(grid_shape=grid_shape):
                with self.assertRaisesRegex(ValueError, "must be integers"):
                    phase_plane_figure(sys, grid_shape=grid_shape)
        panel = phase_plane_figure(
            sys, x_axis=np.int64(1), y_axis=0, grid_shape=(np.int64(2), 3)
        ).panels[0]
        self.assertEqual(
            (panel.x_label, panel.layers[0].x.shape), ("velocity [m/s]", (3, 2))
        )

    def test_plotly_draws_the_field_and_the_trajectory(self):
        pytest.importorskip("plotly")
        sys = PhasePlaneTestSystem()
        traj = Trajectory(
            t=np.array([0.0, 1.0, 2.0]),
            x=np.array([[0.0, 0.5, 1.0], [1.0, 0.0, -1.0]]),
            u=np.zeros((1, 3)),
        )
        for streamplot in (False, True):
            result = plot_phase_plane(
                sys,
                traj,
                bounds=((-1.0, 1.0), (-1.5, 1.5)),
                grid_shape=(5, 5),
                streamplot=streamplot,
                renderer="plotly",
                show=False,
            )
            names = [trace.name for trace in result.figure.data]
            self.assertEqual(names[-3:], ["trajectory", "start", "end"])
            self.assertTrue(
                all(type(t).__name__ == "Scatter" for t in result.figure.data)
            )

    def test_a_second_trajectory_draws_into_the_first_plot(self):
        sys = PhasePlaneTestSystem()
        first = plot_phase_plane(
            sys, bounds=((-1.0, 1.0), (-1.5, 1.5)), grid_shape=(3, 3), show=False
        )
        traj = Trajectory(
            t=np.array([0.0, 1.0]),
            x=np.array([[0.0, 0.5], [1.0, 0.0]]),
            u=np.zeros((1, 2)),
        )
        plot_phase_plane(
            sys,
            traj,
            bounds=((-1.0, 1.0), (-1.5, 1.5)),
            grid_shape=(3, 3),
            ax=first.axes,
        )
        self.assertEqual(len(first.axes.lines), 3)


from minilink.analysis.discretization import discretize
from minilink.core.discrete.sampled_system import DiscretizedSystem, SampledSystem


def _rk4_step(f, x, u, t, dt, params):
    k1 = f(x, u, t, params)
    k2 = f(x + 0.5 * dt * k1, u, t + 0.5 * dt, params)
    k3 = f(x + 0.5 * dt * k2, u, t + 0.5 * dt, params)
    k4 = f(x + dt * k3, u, t + dt, params)
    return x + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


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
    def test_discretize_rk4_matches_source_step(self):
        plant = DoubleIntegrator()
        dt = 0.05
        step_leaf = discretize(plant, dt)
        p = step_leaf.params
        x0 = np.array([0.2, -0.1])
        u = np.array([0.4])
        x1_ref = _rk4_step(plant.f, x0, u, 0.0, dt, p)
        x1 = step_leaf.step(x0, u, k=0)
        np.testing.assert_allclose(x1, x1_ref, rtol=1e-09, atol=1e-09)
        self.assertEqual(step_leaf.sample_period, dt)

    def test_the_method_facade_is_the_function(self):
        plant = DoubleIntegrator()
        x = np.array([0.2, -0.1])
        u = np.array([0.4])
        np.testing.assert_array_equal(
            plant.discretize(0.05, solver="euler").step(x, u, k=3),
            discretize(plant, 0.05, solver="euler").step(x, u, k=3),
        )

    def test_discretize_h_delegates_to_source(self):
        plant = DoubleIntegrator()
        dt = 0.05
        step_leaf = discretize(plant, dt)
        p = step_leaf.params
        x = np.array([0.2, -0.1])
        u = np.array([0.4])
        np.testing.assert_allclose(
            step_leaf.h(x, u, k=2), plant.h(x, u, t=2 * dt, params=p)
        )

    def test_discretize_euler_matches_source_step(self):
        plant = DoubleIntegrator()
        dt = 0.05
        step_leaf = discretize(plant, dt, solver="euler")
        p = step_leaf.params
        x0 = np.array([0.2, -0.1])
        u = np.array([0.4])
        x1_ref = x0 + dt * plant.f(x0, u, 0.0, p)
        x1 = step_leaf.step(x0, u, k=0)
        np.testing.assert_allclose(x1, x1_ref, rtol=1e-09, atol=1e-09)
        self.assertEqual(step_leaf.solver, "euler")

    def test_discretize_keeps_full_feedthrough(self):
        plant = _GainIntegrator()
        plant.outputs["y"].dependencies = "all"
        step_leaf = discretize(plant, 0.1)
        self.assertEqual(step_leaf.outputs["y"].dependencies, "all")

    def test_discretize_keeps_the_partial_feedthrough_of_each_port(self):
        from minilink.dynamics.catalog.pendulum.pendulum import NoisyPendulum

        plant = NoisyPendulum()  # y reads the noise port n alone
        step_leaf = discretize(plant, 0.05)
        self.assertEqual(step_leaf.outputs["y"].dependencies, ("n",))
        x = np.array([0.3, 0.1])
        u = np.array([0.2, 0.0, 0.5])  # torque, disturbance, noise
        x1 = step_leaf.step(x, u, k=0)
        np.testing.assert_allclose(x1, _rk4_step(plant.f, x, u, 0.0, 0.05, None))
        np.testing.assert_allclose(step_leaf.h(x, u, k=0), [0.3, 0.6])
        self.assertEqual(discretize(Pendulum(), 0.05).outputs["y"].dependencies, ())

    def test_discretize_refuses_a_dt_in_the_source_params(self):
        plant = _GainIntegrator()
        plant.params["dt"] = 0.05
        with self.assertRaisesRegex(ValueError, "remove 'dt'"):
            discretize(plant, 0.05)

    def test_discretize_requires_the_sample_time(self):
        with self.assertRaises(TypeError):
            discretize(Pendulum())

    def test_exact_discretization_matches_cont2discrete(self):
        from scipy.signal import cont2discrete

        from minilink.analysis import linearize

        lin = linearize(Pendulum())
        dt = 0.1
        A_d, B_d, *_ = cont2discrete((lin.A(), lin.B(), lin.C(), lin.D()), dt)
        step_leaf = discretize(lin, dt, solver="exact")
        x, u = np.array([0.3, -0.2]), np.array([0.5])
        np.testing.assert_allclose(step_leaf.step(x, u), A_d @ x + B_d @ u, atol=1e-12)
        with self.assertRaisesRegex(TypeError, "linear model"):
            discretize(Pendulum(), dt, solver="exact")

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

    def test_substeps_split_the_period(self):
        plant = Pendulum()
        x, u = np.array([1.0, 0.0]), np.array([0.0])
        fine = discretize(plant, 0.2, substeps=50).step(x, u)
        coarse = discretize(plant, 0.2).step(x, u)
        two = discretize(plant, 0.2, substeps=2).step(x, u)
        self.assertLess(np.max(np.abs(two - fine)), np.max(np.abs(coarse - fine)))

    def test_step_params_override_gain(self):
        plant = _GainIntegrator(gain=1.0)
        step_leaf = discretize(plant, 0.1)
        u = np.array([1.0])
        x0 = np.array([0.0])
        x_nom = step_leaf.step(x0, u, k=0)
        p_fast = {**step_leaf.params, "gain": 3.0}
        x_fast = step_leaf.step(x0, u, k=0, params=p_fast)
        self.assertGreater(x_fast[0], x_nom[0])

    def test_dt_sets_the_step_length(self):
        plant = _GainIntegrator(gain=1.0)
        u = np.array([1.0])
        x0 = np.array([0.0])
        x_short = discretize(plant, 0.02).step(x0, u, k=0)
        x_long = discretize(plant, 0.2).step(x0, u, k=0)
        self.assertLess(x_short[0], x_long[0])

    def test_step_takes_the_source_params(self):
        plant = Pendulum()
        step_leaf = discretize(plant, 0.01)
        x = np.array([0.3, 0.1])
        u = np.array([0.2])
        np.testing.assert_allclose(
            step_leaf.step(x, u, 0, plant.params), step_leaf.step(x, u)
        )

    def test_step_reads_the_source_live_params(self):
        plant = _GainIntegrator(gain=1.0)
        step_leaf = discretize(plant, 0.1)
        u = np.array([1.0])
        x0 = np.array([0.0])
        x_nom = step_leaf.step(x0, u, k=0)
        plant.params["gain"] = 3.0
        x_fast = step_leaf.step(x0, u, k=0)
        self.assertGreater(x_fast[0], x_nom[0])
        plant.params = {**plant.params, "gain": 5.0}
        x_faster = step_leaf.step(x0, u, k=0)
        self.assertGreater(x_faster[0], x_fast[0])

    def test_discretize_steps_a_closed_loop(self):
        loop = PID(Kp=1.0, Ki=0.0, Kd=0.0) @ Pendulum()
        dt = 0.01
        step_leaf = discretize(loop, dt)
        x = np.linspace(0.1, 0.4, loop.n)
        u = np.zeros(loop.m)
        x1_ref = _rk4_step(loop.f, x, u, 0.0, dt, None)
        x1 = step_leaf.step(x, u, k=0)
        np.testing.assert_allclose(x1, x1_ref, rtol=1e-09, atol=1e-09)

    def test_discretized_system_checks_dt(self):
        plant = _GainIntegrator()
        with self.assertRaises(TypeError):
            DiscretizedSystem(plant, {"gain": 1.0, "dt": 0.1})
        with self.assertRaises(ValueError):
            DiscretizedSystem(plant, -0.1)
        with self.assertRaisesRegex(TypeError, "shared base"):
            SampledSystem(plant, 0.1)

    def test_discretize_keeps_the_y_metadata(self):
        plant = Pendulum()
        plant.outputs["y"].lower = np.array([-np.pi, -8.0])
        plant.outputs["y"].upper = np.array([np.pi, 8.0])
        step_leaf = discretize(plant, 0.05)
        y_port, plant_y = step_leaf.outputs["y"], plant.outputs["y"]
        self.assertEqual(y_port.labels, plant_y.labels)
        self.assertEqual(y_port.units, plant_y.units)
        np.testing.assert_array_equal(y_port.lower, [-np.pi, -8.0])
        np.testing.assert_array_equal(y_port.upper, [np.pi, 8.0])

    def test_discretize_keeps_source_x0_and_signal_metadata(self):
        plant = Pendulum()
        plant.x0 = np.array([0.5, 0.0])
        plant.inputs["u"].nominal_value = np.array([0.3])
        step_leaf = discretize(plant, 0.05)
        np.testing.assert_array_equal(step_leaf.x0, plant.x0)
        self.assertEqual(step_leaf.state.labels, plant.state.labels)
        self.assertEqual(step_leaf.state.units, plant.state.units)
        np.testing.assert_array_equal(step_leaf.state.upper, plant.state.upper)
        u_port, plant_u = step_leaf.inputs["u"], plant.inputs["u"]
        self.assertEqual(u_port.labels, plant_u.labels)
        self.assertEqual(u_port.units, plant_u.units)
        np.testing.assert_array_equal(u_port.lower, plant_u.lower)
        np.testing.assert_array_equal(u_port.nominal_value, [0.3])
        rollout = step_leaf.compute_rollout(n_steps=3, u=np.zeros((1, 3)))
        self.assertGreater(np.abs(rollout.x[0, -1]), 0.4)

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

    def test_discretize_reads_a_static_block_at_the_sampling_instants(self):
        gain = P(2.0, ports="reference")
        sampled = discretize(gain, dt=0.01)
        u = np.array([1.0, 0.25])
        self.assertEqual(sampled.n, 0)
        self.assertEqual(list(sampled.inputs), list(gain.inputs))
        np.testing.assert_array_equal(
            sampled.h(np.zeros(0), u, k=3), gain.h(np.zeros(0), u, 0.03)
        )
        self.assertEqual(sampled.step(np.zeros(0), u, k=3).shape, (0,))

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


from minilink.dynamics.abstraction.state_space import LTISystem, StateSpaceSystem


class TestLTISystem(unittest.TestCase):
    def test_defaults_to_full_state_output(self):
        A = np.array([[0.0, 1.0], [-2.0, -3.0]])
        B = np.array([[0.0], [1.0]])
        sys = LTISystem(A, B)
        self.assertEqual(sys.n, 2)
        self.assertEqual(sys.m, 1)
        self.assertEqual(sys.p, 2)
        np.testing.assert_allclose(sys.C(), np.eye(2))
        np.testing.assert_allclose(sys.D(), np.zeros((2, 1)))
        self.assertEqual(sys.outputs["y"].dependencies, ())
        x = np.array([1.0, 2.0])
        u = np.array([0.5])
        np.testing.assert_allclose(sys.f(x, u), np.array([2.0, -7.5]))
        np.testing.assert_allclose(sys.h(x, u), x)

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

    def test_the_matrices_are_the_params(self):
        sys = LTISystem(np.array([[2.0]]), np.array([[3.0]]))
        x, u = np.array([4.0]), np.array([5.0])
        np.testing.assert_allclose(sys.f(x, u), np.array([23.0]))
        moved = {**sys.params, "A": np.array([[0.0]])}
        np.testing.assert_allclose(sys.f(x, u, params=moved), np.array([15.0]))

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

    @pytest.mark.optional
    @pytest.mark.jax
    def test_jax_arrays_are_preserved_and_traceable_if_available(self):
        jax = pytest.importorskip("jax")
        jnp = pytest.importorskip("jax.numpy")
        A = jnp.array([[0.0, 1.0], [-2.0, -3.0]])
        B = jnp.array([[0.0], [1.0]])
        sys = LTISystem(A, B)
        self.assertIs(sys.A(), A)
        self.assertIs(sys.B(), B)
        x = jnp.array([1.0, 2.0])
        u = jnp.array([0.5])
        jax.make_jaxpr(lambda xx, uu: sys.f(xx, uu))(x, u)
        jax.make_jaxpr(lambda xx, uu: sys.h(xx, uu))(x, u)
        np.testing.assert_allclose(np.asarray(sys.f(x, u)), np.array([2.0, -7.5]))
        np.testing.assert_allclose(np.asarray(sys.h(x, u)), np.array([1.0, 2.0]))


class TestStateSpaceSystem(unittest.TestCase):
    def test_subclass_builds_matrices_from_params(self):

        class Gain(StateSpaceSystem):
            def __init__(self):
                super().__init__(state_dim=1, input_dim=1, output_dim=1, name="Gain")
                self.params = {"a": -2.0, "b": 3.0}

            def A(self, t=0.0, params=None):
                params = self.params if params is None else params
                return np.array([[params["a"]]])

            def B(self, t=0.0, params=None):
                params = self.params if params is None else params
                return np.array([[params["b"]]])

        sys = Gain()
        x = np.array([4.0])
        u = np.array([5.0])
        np.testing.assert_allclose(sys.f(x, u), np.array([-8.0 + 15.0]))
        np.testing.assert_allclose(sys.h(x, u), x)
        np.testing.assert_allclose(
            sys.f(x, u, params={"a": 0.0, "b": 1.0}), np.array([5.0])
        )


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

    def test_state_dimensions(self):
        self.assertEqual(P(2.0).n, 0)
        self.assertEqual(PI(Kp=2.0, Ki=1.0).n, 1)
        self.assertEqual(PD(Kp=2.0, Kd=1.0).n, 1)
        self.assertEqual(PID(Kp=2.0, Ki=1.0, Kd=1.0).n, 2)
        self.assertEqual(PI(Kp=2.0, Ki=1.0, dim=3).n, 3)
        self.assertEqual(PD(Kp=2.0, Kd=1.0, dim=3).n, 3)

    def test_loop_gain_pole_and_zero_counts(self):
        plant_poles = 2
        for controller, extra_poles, n_zeros in (
            (P(20.0), 0, 0),
            (PI(Kp=20.0, Ki=10.0), 1, 1),
            (PD(Kp=20.0, Kd=2.0, tau=0.05), 1, 1),
            (PID(Kp=20.0, Ki=10.0, Kd=2.0, tau=0.05), 2, 2),
        ):
            with self.subTest(controller=type(controller).__name__):
                zeros, poles, _ = pzmap(controller >> self.plant)
                self.assertEqual(len(poles), plant_poles + extra_poles)
                self.assertEqual(len(zeros), n_zeros)

    def test_the_rate_measured_pair_adds_no_filter_pole(self):
        plant_poles = 2
        for controller, extra_poles in (
            (Impedance(Kp=20.0, Kd=2.0), 0),
            (IntegralImpedance(Kp=20.0, Ki=10.0, Kd=2.0), 1),
        ):
            with self.subTest(controller=type(controller).__name__):
                _, poles, _ = pzmap(controller @ self.plant)
                self.assertEqual(len(poles), plant_poles + extra_poles)
                self.assertFalse(np.any(np.abs(poles + 20.0) < 1e-9))  # no -1/tau

    def test_pi_has_the_integrator_pole_and_pd_the_filter_pole(self):
        _, pi_poles, _ = pzmap(PI(Kp=20.0, Ki=10.0) >> self.plant)
        self.assertEqual(np.sum(np.abs(pi_poles) < 1e-9), 1)

        _, pd_poles, _ = pzmap(PD(Kp=20.0, Kd=2.0, tau=0.05) >> self.plant)
        self.assertEqual(np.sum(np.abs(pd_poles) < 1e-9), 0)
        self.assertTrue(np.any(np.abs(pd_poles + 20.0) < 1e-9))  # -1/tau

    def test_integral_action_removes_the_static_error(self):
        from minilink.analysis import step_info

        pd_final = step_info(*step_response(PD(Kp=20.0, Kd=2.0, tau=0.05) @ self.plant))
        pid_final = step_info(
            *step_response(PID(Kp=20.0, Ki=10.0, Kd=2.0, tau=0.05) @ self.plant)
        )
        self.assertLess(pd_final["steady_state"], 0.9)  # static offset without Ki
        self.assertAlmostEqual(pid_final["steady_state"], 1.0, places=2)

    def test_pid_law_is_unchanged_by_the_split(self):
        """The full form still computes what it did: u = Kp e + Ki e_int - Kd dm."""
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

    def test_f_and_ctl_agree_on_tau(self):
        """A tiny tau must drive the state rate and the command identically."""
        ctl = PD(Kp=1.0, Kd=1.0, tau=1e-6)
        x, u = np.zeros(1), np.array([1.0])
        dm_filt = ctl.f(x, u)[0]
        np.testing.assert_allclose(ctl.ctl(x, u), [1.0 * 1.0 - 1.0 * dm_filt])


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

    def test_integrator_loop(self):
        loop = self._tf([10.0], [1.0, 10.0, 0.0])  # 10 / (s (s + 10))
        self.assertAlmostEqual(margins(loop)[1], 84.3173, places=3)

    def test_large_static_gain(self):
        loop = self._tf([1000.0], [1.0, 1.0])  # crossover three decades up
        self.assertAlmostEqual(margins(loop)[1], 90.0573, places=3)

    def test_marginal_loop_is_exact(self):
        loop = self._tf([1.0], [1.0, 1.0, 1.0, 0.0])  # L(j1) = -1 exactly
        gm, pm, _, _ = margins(loop)
        self.assertAlmostEqual(pm, 0.0, places=3)
        self.assertAlmostEqual(gm, 1.0, places=3)

    def test_flat_low_frequency_gain_keeps_a_tidy_band(self):
        from minilink.analysis import linear

        loop = self._tf(
            [1.0], np.polymul(np.polymul([1.0, 1.0], [1.0, 2.0]), [1.0, 3.0])
        )
        w_min, w_max = linear.frequency_range(loop.A(), loop.B(), loop.C(), loop.D())
        self.assertAlmostEqual(w_min, 0.1)  # no walk down a DC plateau
        self.assertAlmostEqual(w_max, 100.0)
        self.assertTrue(np.isinf(margins(loop)[1]))

    def test_singular_feedback_gain_is_not_a_crash(self):
        from minilink.analysis import linear

        tf = self._tf([1.0, 2.0], [1.0, 1.0])  # d = 1, so K = -1 is singular
        poles = linear.closed_loop_poles(tf.A(), tf.B(), tf.C(), tf.D(), -1.0)
        self.assertTrue(np.all(np.isinf(poles)))


class TestMinreal(unittest.TestCase):
    """Uncontrollable and unobservable modes cancel, and nothing else moves."""

    def test_phantom_modes_cancel(self):
        from minilink.analysis import linear
        from minilink.blocks.transfer_function import TransferFunction

        # A pure-P pendulum loop with two phantom modes:
        # (10 s² + 200 s) / (s⁴ + 20.25 s³ + 9.905 s² + 98.1 s) = 10 / (s² + 0.25 s + 4.905)
        loop = TransferFunction([10.0, 200.0, 0.0], [1.0, 20.25, 9.905, 98.1, 0.0])
        A_min, _, _, _ = linear.minreal(loop.A(), loop.B(), loop.C(), loop.D())
        self.assertEqual(A_min.shape, (2, 2))

        with pytest.warns(UserWarning, match="Cancelled 2 pole/zero"):
            H = loop.transfer_function()
        np.testing.assert_allclose(H.numerator, [10.0], atol=1e-9)
        np.testing.assert_allclose(H.denominator, [1.0, 0.25, 4.905], atol=1e-9)

        with warnings.catch_warnings():
            warnings.simplefilter("error")
            raw = loop.transfer_function(minimal=False)
        self.assertEqual(len(raw.denominator), 5)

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

    def test_a_minimal_realization_comes_back_unchanged(self):
        from minilink.analysis import linear

        for scale_b, scale_c in [(1.0, 1.0), (1e-6, 1e6), (1e5, 1e-8)]:
            with self.subTest(scale_b=scale_b, scale_c=scale_c):
                lti, A, B, C, _ = quarter_car(scale_b, scale_c)
                D = np.zeros((C.shape[0], B.shape[1]))
                for given, kept in zip((A, B, C, D), linear.minreal(A, B, C, D)):
                    np.testing.assert_array_equal(kept, given)
                with warnings.catch_warnings():
                    warnings.simplefilter("error")
                    pzmap(lti, of=("y", 0))

    def test_mimo_drops_the_uncontrollable_and_the_unobservable_mode(self):
        from minilink.analysis import linear

        A = np.diag([-1.0, -2.0, -3.0, -4.0])
        B = np.array(
            [[1.0, 0.0], [0.0, 1.0], [0.0, 0.0], [1.0, 1.0]]
        )  # mode 3 unreached
        C = np.array([[1.0, 0.0, 1.0, 0.0], [0.0, 1.0, 1.0, 0.0]])  # mode 4 unseen
        D = np.zeros((2, 2))

        A_min, B_min, C_min, D_min = linear.minreal(A, B, C, D)
        self.assertEqual(A_min.shape, (2, 2))

        # G(s) = C (sI − A)⁻¹ B + D is the same transfer matrix
        for s in 1j * np.array([0.1, 0.5, 1.0, 3.0, 10.0]):
            G = C @ np.linalg.solve(s * np.eye(4) - A, B) + D
            G_min = C_min @ np.linalg.solve(s * np.eye(2) - A_min, B_min) + D_min
            np.testing.assert_allclose(G_min, G, atol=1e-12)

    def test_empty_and_unreachable_systems(self):
        from minilink.analysis import linear

        A, B, C, D = linear.minreal(
            np.zeros((0, 0)), np.zeros((0, 1)), np.zeros((1, 0)), [[2.0]]
        )
        self.assertEqual(A.shape, (0, 0))
        np.testing.assert_array_equal(D, [[2.0]])

        A, B, C, D = linear.minreal(
            -np.eye(2), np.zeros((2, 1)), np.ones((1, 2)), [[0.5]]
        )
        self.assertEqual(A.shape, (0, 0))
        np.testing.assert_array_equal(D, [[0.5]])


class TestPolePlacement(unittest.TestCase):
    """Ackermann with one input, the robust choice with several, both checked."""

    DOUBLE = (np.array([[0.0, 1.0], [0.0, 0.0]]), np.array([[0.0], [1.0]]))
    TRIPLE = (
        np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 0.0]]),
        np.array([[0.0], [0.0], [1.0]]),
    )

    def test_single_input_matches_the_hand_calculation(self):
        from minilink.control.design import place_gain

        # s² + k₂ s + k₁ = (s + 1)(s + 2) = s² + 3 s + 2
        np.testing.assert_allclose(
            place_gain(*self.DOUBLE, [-1.0, -2.0]), [[2.0, 3.0]], atol=1e-12
        )

        # (s + 2)³ = s³ + 6 s² + 12 s + 8: a pole repeated more often than rank B
        np.testing.assert_allclose(
            place_gain(*self.TRIPLE, [-2.0] * 3), [[8.0, 12.0, 6.0]], atol=1e-12
        )

    def test_a_complex_pair_and_a_real_pole(self):
        from minilink.control.design import place_gain

        A, B = self.TRIPLE
        poles = [-1.0 + 0.5j, -1.0 - 0.5j, -1.0]
        K = place_gain(A, B, poles)
        # det(sI − (A − B K)) = (s + 1 − 0.5i)(s + 1 + 0.5i)(s + 1)
        np.testing.assert_allclose(
            np.poly(A - B @ K), np.real(np.poly(poles)), atol=1e-9
        )

    def test_several_inputs_take_the_robust_gain(self):
        from minilink.control.design import place_gain

        A = np.diag([1.0, 2.0, 3.0])
        B = np.array([[1.0, 0.0], [0.0, 1.0], [1.0, 1.0]])
        K = place_gain(A, B, [-1.0, -2.0, -3.0])
        self.assertEqual(K.shape, (2, 3))
        np.testing.assert_allclose(
            np.sort(np.linalg.eigvals(A - B @ K).real), [-3.0, -2.0, -1.0], atol=1e-9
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

    def test_operating_point_design_closes_the_loop(self):
        from minilink import place, place_gain

        plant = InvertedPendulum()
        x_bar = np.zeros(2)
        poles = [-3.0, -3.0]

        ctl = place(plant, poles, x_bar=x_bar)
        lin = linearize(plant, x_bar)
        np.testing.assert_allclose(ctl.params["K"], place_gain(lin.A(), lin.B(), poles))
        np.testing.assert_allclose(ctl.params["K"], place(lin, poles).params["K"])
        np.testing.assert_allclose(ctl.inputs["r"].nominal_value, x_bar)

        plant.x0 = np.array([0.4, 0.0])
        trajectory = (ctl @ plant).compute_trajectory(tf=6.0)
        self.assertLess(np.max(np.abs(trajectory.x[:, -1])), 1e-3)


class TestOutputReference(unittest.TestCase):
    """``OutputReference(K, N)``: the textbook output reference."""

    def setUp(self):
        from minilink.control.design import place_gain

        self.plant = SingleMass()
        self.plant.params["b"] = 0.5
        lin = linearize(self.plant, np.zeros(2))
        self.A, self.B, self.C = lin.A(), lin.B(), lin.C()
        self.K = place_gain(self.A, self.B, [-2.0, -3.0])

    def test_y_tracks_r_at_steady_state(self):
        from minilink.control.state import OutputReference

        A, B, C, K = self.A, self.B, self.C, self.K
        N = -np.linalg.inv(C @ np.linalg.inv(A - B @ K) @ B)
        ctl = OutputReference(K, N)
        self.assertEqual(ctl.inputs["r"].dim, 1)

        loop = ctl @ self.plant
        loop.inputs["r"].nominal_value = np.array([0.5])
        self.plant.x0 = np.zeros(2)
        trajectory = loop.compute_trajectory(tf=8.0, verbose=False)
        np.testing.assert_allclose(C @ trajectory.x[:, -1], [0.5], atol=1e-4)

    def test_the_state_reference_is_the_other_block(self):
        from minilink.control.state import StateFeedback

        ctl = StateFeedback(self.K, x_bar=[0.1, 0.0])
        self.assertEqual(ctl.inputs["r"].dim, 2)
        np.testing.assert_allclose(ctl.inputs["r"].nominal_value, [0.1, 0.0])
        self.assertEqual(set(ctl.params), {"K", "u_bar"})
        x, r = np.array([0.3, -0.2]), np.array([0.1, 0.0])
        np.testing.assert_allclose(
            ctl.ctl(None, np.concatenate([x, r])), -self.K @ (x - r)
        )
        with self.assertRaises(TypeError):
            StateFeedback(self.K, N=np.ones((1, 1)))

    def test_n_needs_one_row_per_command(self):
        from minilink.control.state import OutputReference

        with self.assertRaisesRegex(ValueError, "needs 1 row"):
            OutputReference(self.K, np.ones((2, 1)))


class TestPrint(unittest.TestCase):
    """``print`` shows the mathematics under the system's summary."""

    def test_transfer_function_prints_g_of_s(self):
        from minilink.blocks.transfer_function import Lead, TransferFunction

        self.assertIn(
            "G(s) = (s + 2) / (s² + 3 s + 2)",
            str(TransferFunction([1.0, 2.0], [1.0, 3.0, 2.0])),
        )
        self.assertIn("G(s) = (5 s + 5) / (s + 10)", str(Lead(5.0, 1.0, 10.0)))
        self.assertIn(
            "G(s) = (-2 s² + 1) / s²",
            str(TransferFunction([-2.0, 0.0, 1.0], [1.0, 0.0, 0.0])),
        )

    def test_lti_system_prints_its_matrices(self):
        text = str(linearize(Pendulum(), np.zeros(2)))
        self.assertIn("inputs: u (1)", text)
        for name in ("A = ", "B = ", "C = ", "D = "):
            self.assertIn(name, text)
        self.assertNotIn("-0. ", text)


class _NonlinearTank(DynamicSystem):
    """A SISO plant whose linearization depends on the operating point."""

    def __init__(self):
        super().__init__(state_dim=1)
        self.name = "Nonlinear Tank"
        self.add_input_port("u")
        self.add_output_port("y", dim=1, function=self.h)

    def f(self, x, u, t=0, params=None):
        xp = array_module(x, u)
        return xp.array([-xp.sqrt(1.0 + x[0] ** 2) + u[0]])

    def h(self, x, u, t=0, params=None):
        return x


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

    def test_each_function_matches_the_loop_wire(self):
        from minilink.analysis import (
            complementary_sensitivity,
            load_sensitivity,
            noise_sensitivity,
            sensitivity,
        )

        for label, H, C in self.pieces():
            with self.subTest(controller=label):
                loop = C @ H
                S = self.response(sensitivity(plant=H, controller=C))
                T = self.response(complementary_sensitivity(plant=H, controller=C))
                PS = self.response(load_sensitivity(plant=H, controller=C))
                CS = self.response(noise_sensitivity(plant=H, controller=C))

                np.testing.assert_allclose(
                    S, self.response(loop, of="error:e", wrt="r"), atol=1e-9
                )
                np.testing.assert_allclose(
                    T, self.response(loop, of="plant:y", wrt="r"), atol=1e-9
                )
                np.testing.assert_allclose(
                    CS, self.response(loop, of="controller:u", wrt="r"), atol=1e-9
                )
                np.testing.assert_allclose(PS, self.response(H) * S, atol=1e-9)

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

    def test_the_automatic_grid_stops_at_the_high_frequency_plateau(self):
        from minilink.analysis import bode, noise_sensitivity, sensitivity
        from minilink.blocks.transfer_function import TransferFunction

        H = TransferFunction([1.0], [1.0, 3.0, 2.0])
        C = PID(4.0, 2.0, 0.5)
        for G in (
            sensitivity(plant=H, controller=C),
            noise_sensitivity(plant=H, controller=C),
            C,
        ):
            with self.subTest(G=G.name):
                w, _, _ = bode(G)
                self.assertLessEqual(w.max(), 1e4)

    def test_each_function_names_its_channel(self):
        from minilink.analysis import (
            complementary_sensitivity,
            load_sensitivity,
            noise_sensitivity,
            plot_bode,
            sensitivity,
        )
        from minilink.blocks.transfer_function import TransferFunction

        H = TransferFunction([1.0], [1.0, 3.0, 2.0])
        C = PID(4.0, 2.0, 0.5)
        for function, subtitle in (
            (sensitivity, "From: r  To: e"),
            (complementary_sensitivity, "From: r  To: y"),
            (load_sensitivity, "From: d  To: y"),
            (noise_sensitivity, "From: n  To: u"),
        ):
            with self.subTest(function=function.__name__):
                result = plot_bode(function(plant=H, controller=C), show=False)
                self.assertEqual(result.axes[0].get_title(), subtitle)
                result.figure.clf()

    def test_the_operating_point_reaches_the_plant(self):
        from minilink.analysis import sensitivity, transfer_function

        plant, C = _NonlinearTank(), PI(2.0, 1.0)
        for x_bar in ([0.0], [2.0]):
            with self.subTest(x_bar=x_bar):
                S = sensitivity(plant=plant, controller=C, x_bar=x_bar, u_bar=[1.0])
                H = transfer_function(plant, x_bar, [1.0])
                np.testing.assert_allclose(
                    self.response(S),
                    self.response(sensitivity(plant=H, controller=C)),
                    atol=1e-9,
                )

    def test_the_plant_is_read_on_bodes_channel_and_positional(self):
        """``sensitivity(plant, controller)`` reads the plant's channel as ``bode`` does."""
        from minilink.analysis import (
            complementary_sensitivity,
            load_sensitivity,
            noise_sensitivity,
            sensitivity,
            transfer_function,
        )

        plant, C = Pendulum(), PID(4.0, 2.0, 0.5)
        H = transfer_function(plant, of=("y", 0))
        for verb in (
            sensitivity,
            complementary_sensitivity,
            load_sensitivity,
            noise_sensitivity,
        ):
            with self.subTest(verb.__name__):
                np.testing.assert_allclose(
                    self.response(verb(plant, C)),
                    self.response(verb(plant=H, controller=C)),
                    atol=1e-9,
                )
        self.assertEqual(sensitivity(plant, C).n, 4)
        pytest.importorskip("jax")
        np.testing.assert_allclose(
            self.response(sensitivity(plant, C, method="jax")),
            self.response(sensitivity(plant, C, method="fd")),
            atol=1e-6,
        )
        rate = sensitivity(plant, C, of=("y", 1))
        np.testing.assert_allclose(
            self.response(rate),
            self.response(sensitivity(transfer_function(plant, of=("y", 1)), C)),
            atol=1e-9,
        )

    def test_a_filter_with_several_channels_is_refused(self):
        from minilink.analysis import sensitivity

        with self.assertRaisesRegex(ValueError, "filter 'Pendulum' must be SISO"):
            sensitivity(Pendulum(), PID(4.0, 2.0, 0.5), filter=Pendulum())

    def test_a_reference_form_controller_is_refused_with_its_fix(self):
        from minilink.analysis import sensitivity, transfer_function
        from minilink.blocks.transfer_function import TransferFunction

        H = TransferFunction([1.0], [1.0, 3.0, 2.0])
        C = PI(2.0, 1.0, ports="reference")
        fix = r'controller=transfer_function\(controller, wrt="r"\)'
        with self.assertRaisesRegex(ValueError, r"2 input\(s\).*" + fix):
            sensitivity(plant=H, controller=C)
        np.testing.assert_allclose(
            self.response(
                sensitivity(plant=H, controller=transfer_function(C, wrt="r"))
            ),
            self.response(sensitivity(plant=H, controller=PI(2.0, 1.0))),
            atol=1e-9,
        )


def test_a_structural_test_returns_its_matrix_and_rank():
    from minilink.analysis import controllability

    A = np.array([[1.0, 0.0], [0.0, 2.0]])
    B = np.array([[1.0], [0.0]])
    ctrb, rank = controllability(LTISystem(A, B))

    # 𝒞 = [B, A B] and its rank, below n = 2: not controllable
    np.testing.assert_allclose(ctrb, [[1.0, 1.0], [0.0, 0.0]])
    assert rank == 1


class TestLinearizedSystem(unittest.TestCase):
    """A linearization is the plant's first-order model in the plant's own coordinates."""

    def setUp(self):
        self.plant = Pendulum()
        self.plant.x0 = np.array([0.3, 0.0])
        self.x_up = np.array([np.pi, 0.0])
        self.lin = linearize(self.plant, x_bar=self.x_up)

    def test_it_carries_the_plants_signals_and_its_point(self):
        from minilink.dynamics.abstraction.state_space import LinearizedSystem

        lin, plant = self.lin, self.plant
        self.assertIsInstance(lin, LinearizedSystem)
        self.assertNotIsInstance(lin, LTISystem)
        self.assertEqual(lin.state.labels, plant.state.labels)
        self.assertEqual(lin.state.units, plant.state.units)
        self.assertEqual(list(lin.inputs), list(plant.inputs))
        self.assertEqual(lin.inputs["u"].labels, plant.inputs["u"].labels)
        self.assertEqual(lin.outputs["y"].labels, plant.outputs["y"].labels)
        np.testing.assert_allclose(lin.x0, plant.x0)
        np.testing.assert_allclose(lin.state.nominal_value, self.x_up)
        np.testing.assert_allclose(lin.u_nominal, [0.0])
        self.assertEqual(
            set(lin.params),
            {"A", "B", "C", "D", "x_bar", "u_bar", "y_bar", "dx_bar"},
        )
        np.testing.assert_allclose(lin.x_bar, self.x_up)
        np.testing.assert_allclose(lin.y_bar, plant.h(self.x_up, np.zeros(1)))
        np.testing.assert_allclose(lin.params["dx_bar"], 0.0, atol=1e-12)
        text = str(lin)
        self.assertIn("x_bar = [3.1416 0.    ]", text)
        self.assertIn("dx_bar", text)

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

    def test_its_nominal_point_lands_on_each_input_port(self):
        from minilink.control.siso import PID
        from minilink.dynamics.catalog.pendulum.pendulum import NoisyPendulum

        # A plant with ports u, d, n: each port takes its share of ū
        lin = linearize(
            NoisyPendulum(), x_bar=self.x_up, u_bar=np.array([1.0, 2.0, 3.0])
        )
        self.assertEqual(list(lin.inputs), ["u", "d", "n"])
        lin.set_nominal_point()
        for port_id, value in (("u", 1.0), ("d", 2.0), ("n", 3.0)):
            np.testing.assert_allclose(lin.inputs[port_id].nominal_value, [value])

        # A loop whose input port is not u
        loop_lin = linearize(PID(Kp=1.0) >> Pendulum())
        loop_lin.set_nominal_point()
        np.testing.assert_allclose(loop_lin.inputs["e"].nominal_value, loop_lin.u_bar)


def test_the_time_varying_riccati_sweep_converges_at_the_interval_mean():
    """``lqr_trajectory`` on 41 knots holds A and B at each interval's mean: its gains match a 100-times finer sweep."""
    from minilink import Pendulum
    from minilink.analysis.riccati import care, riccati_step
    from minilink.core.trajectory import Trajectory

    plant = Pendulum()
    Q, R = np.diag([10.0, 1.0]), np.eye(1)

    def path(t):
        theta = 0.5 * np.pi * (1.0 - np.cos(0.5 * np.pi * t))
        omega = 0.25 * np.pi**2 * np.sin(0.5 * np.pi * t)
        return np.stack([theta, omega]), np.atleast_2d(2.0 * np.sin(np.pi * t))

    def jac(x, u, wrt, eps=1e-6):
        z = x if wrt == "x" else u
        columns = []
        for e in np.eye(z.size):
            if wrt == "x":
                up, down = plant.f(x + eps * e, u), plant.f(x - eps * e, u)
            else:
                up, down = plant.f(x, u + eps * e), plant.f(x, u - eps * e)
            columns.append((up - down) / (2 * eps))
        return np.stack(columns, axis=1)

    t = np.linspace(0.0, 2.0, 41)
    X, U = path(t)
    K = np.asarray(
        lqr_trajectory(plant, Trajectory(t=t, x=X, u=U), Q, R).params["K"], dtype=float
    ).reshape(t.size, -1)

    tf = np.linspace(0.0, 2.0, 100 * 40 + 1)
    Xf, Uf = path(tf)
    A = np.array([jac(x, u, "x") for x, u in zip(Xf.T, Uf.T)])
    B = np.array([jac(x, u, "u") for x, u in zip(Xf.T, Uf.T)])
    S = np.empty((tf.size, 2, 2))
    S[-1] = care(A[-1], B[-1], Q, R)
    R_inv = np.linalg.inv(R)
    for k in range(tf.size - 1, 0, -1):
        A_mean, B_mean = 0.5 * (A[k - 1] + A[k]), 0.5 * (B[k - 1] + B[k])
        S[k - 1] = riccati_step(A_mean, B_mean, Q, R_inv, S[k], tf[k] - tf[k - 1])
    K_ref = (R_inv @ np.swapaxes(B, 1, 2) @ S)[::100].reshape(t.size, -1)

    assert np.max(np.abs(K - K_ref)) < 0.05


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
