import unittest
import numpy as np
import pytest
from scipy.interpolate import make_interp_spline

from minilink.blocks.basic import Integrator
from minilink.blocks.sources import Sine, Source, Step
from minilink.blocks.transfer_function import TransferFunction
from minilink.control.siso import P
from minilink.core.backends import ensure_jax_x64
from minilink.core.diagram import DiagramSystem


class TestBlocks(unittest.TestCase):
    def test_source(self):
        s = Source(dim=2)
        s.params["value"] = np.array([3.0, 4.0])
        y = s.h(x=[], u=[], t=0)
        np.testing.assert_array_equal(y, np.array([3.0, 4.0]))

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

    def test_step_source(self):
        step = Step(
            initial_value=np.array([0.0]), final_value=np.array([1.0]), step_time=2.0
        )
        y_before = step.h(x=[], u=[], t=1.0)
        y_after = step.h(x=[], u=[], t=3.0)
        np.testing.assert_array_equal(y_before, np.array([0.0]))
        np.testing.assert_array_equal(y_after, np.array([1.0]))

    def test_a_bare_step_is_the_unit_step_at_one_second(self):
        np.testing.assert_array_equal(Step().h(x=[], u=[], t=0.999), [0.0])
        np.testing.assert_array_equal(Step().h(x=[], u=[], t=1.0), [1.0])
        # the final level first; a scalar level takes the other's size
        np.testing.assert_array_equal(Step(2.0, 0.5).h(x=[], u=[], t=0.0), [0.5])
        np.testing.assert_array_equal(Step(2.0, 0.5).h(x=[], u=[], t=2.0), [2.0])
        np.testing.assert_array_equal(Step([1.0, 2.0]).h(x=[], u=[], t=0.0), [0, 0])
        with self.assertRaisesRegex(ValueError, "same shape"):
            Step([1.0, 2.0], [0.0, 0.0, 0.0])

    def test_sine_source(self):
        sine = Sine(amplitude=[2.0, 1.0], omega=3.0, phase=[0.0, np.pi / 2], offset=1.0)
        t = 0.4
        np.testing.assert_allclose(
            sine.h(x=[], u=[], t=t),
            [1.0 + 2.0 * np.sin(3.0 * t), 1.0 + np.sin(3.0 * t + np.pi / 2)],
        )
        self.assertEqual(sine.p, 2)

    def test_sine_source_traces_under_jax(self):
        jnp = pytest.importorskip("jax.numpy")
        sine = Sine(amplitude=0.5, omega=2.0)
        np.testing.assert_allclose(
            sine.h(x=None, u=None, t=jnp.asarray(0.3)), sine.h(x=[], u=[], t=0.3)
        )

    def test_a_compensator_transfer_function_declares_only_its_own_ports(self):
        from minilink.dynamics.abstraction.state_space import LTISystem

        bare = LTISystem([[-1.0]], [[1.0]], declare_ports=False)
        self.assertEqual((dict(bare.inputs), dict(bare.outputs)), ({}, {}))
        lead = TransferFunction([5.0, 5.0], [1.0, 10.0], ports="error")
        self.assertEqual((list(lead.inputs), list(lead.outputs)), (["e"], ["u"]))
        self.assertEqual(lead.outputs["u"].dependencies, ("e",))

    def test_integrator_dynamics_and_output(self):
        plant = Integrator()
        plant.params["k"] = 2.0
        np.testing.assert_array_equal(
            plant.f(np.array([3.0]), np.array([4.0])), np.array([8.0])
        )
        np.testing.assert_array_equal(
            plant.h(np.array([3.0]), np.array([4.0])), np.array([3.0])
        )

    def test_an_integrator_of_dim_channels_on_both_backends(self):
        plant = Integrator(dim=2)
        plant.params["k"] = 2.0
        self.assertEqual((plant.n, plant.m, plant.p), (2, 2, 2))
        x = np.array([3.0, -1.0])
        u = np.array([4.0, 0.5])
        np.testing.assert_array_equal(plant.f(x, u), [8.0, 1.0])
        np.testing.assert_array_equal(plant.h(x, u), x)
        traj = plant.compute_trajectory(tf=1.0, u=np.array([1.0, -1.0]), verbose=False)
        np.testing.assert_allclose(traj.x[:, -1], [2.0, -2.0])
        self.assertEqual(Integrator().n, 1)

        jax = pytest.importorskip("jax")
        import jax.numpy as jnp

        dx = jax.jit(plant.f)(jnp.asarray(x), jnp.asarray(u))
        y = jax.jit(plant.h)(jnp.asarray(x), jnp.asarray(u))
        np.testing.assert_array_equal(np.asarray(dx), [8.0, 1.0])
        np.testing.assert_array_equal(np.asarray(y), x)
        ev = plant.compile(backend="jax")
        np.testing.assert_allclose(np.asarray(ev.f(x, u, 0.0)), [8.0, 1.0])

    def test_integrator_compiled_rollout(self):
        plant = Integrator()
        evaluator = plant.compile()
        u_sequence = np.ones((3, 1))
        x = evaluator.rollout(np.array([0.0]), u_sequence, t0=0.0, dt=0.1)
        np.testing.assert_allclose(x[:, 0], np.array([0.0, 0.1, 0.2, 0.3]))

    def test_integrator_compiled_parametric_rollout(self):
        plant = Integrator()
        evaluator = plant.compile()
        u_sequence = np.ones((2, 1))
        x = evaluator.rollout(
            np.array([0.0]), u_sequence, t0=0.0, dt=0.1, params={"k": 2.0}
        )
        np.testing.assert_allclose(x[:, 0], np.array([0.0, 0.2, 0.4]))

    def test_transfer_function_first_order_step(self):
        plant = TransferFunction([1.0], [1.0, 1.0])
        self.assertEqual(list(plant.inputs), ["u"])
        self.assertEqual(list(plant.outputs), ["y", "x"])
        x = np.array([0.0])
        u = np.array([1.0])
        dx = plant.f(x, u)
        np.testing.assert_allclose(dx, np.array([1.0]))
        np.testing.assert_allclose(plant.h(x, u), np.array([0.0]))
        np.testing.assert_allclose(
            plant.compile(backend="numpy").f(x, u, 0.0), np.array([1.0])
        )

    def test_prop_controller_scales_tracking_error(self):
        controller = P(2.5, ports="reference")
        np.testing.assert_array_equal(
            controller.ctl(np.array([]), np.array([3.0, 1.0])), np.array([5.0])
        )

    def test_basic_blocks_are_jax_jittable(self):
        jax = pytest.importorskip("jax")
        import jax.numpy as jnp

        plant = Integrator()
        plant.params["k"] = 2.0
        controller = P(2.5, ports="reference")
        dx = jax.jit(plant.f)(jnp.asarray([3.0]), jnp.asarray([4.0]))
        y = jax.jit(plant.h)(jnp.asarray([3.0]), jnp.asarray([4.0]))
        u_cmd = jax.jit(controller.ctl)(jnp.asarray([]), jnp.asarray([3.0, 1.0]))
        np.testing.assert_allclose(np.asarray(dx), [8.0])
        np.testing.assert_allclose(np.asarray(y), [3.0])
        np.testing.assert_allclose(np.asarray(u_cmd), [5.0])

    def test_gain_jax_static_compile(self):
        pytest.importorskip("jax")
        import jax.numpy as jnp
        from minilink.blocks.routing import Gain
        from minilink.core.compile.evaluators.flow import FlowEvaluator

        gain = Gain(K=2.0, dim=1)
        ev = gain.compile(backend="jax")
        self.assertIsInstance(ev, FlowEvaluator)
        out = ev.outputs(jnp.array([]), jnp.array([3.0]), 0.0)
        np.testing.assert_allclose(np.asarray(out["y"]), [6.0])


from minilink.blocks.filters import LowPassFilter
from minilink.blocks.nonlinear import Saturation
from minilink.blocks.routing import Demux, Error, Gain, Mux, Sum
from minilink.blocks.sources import TrajectorySource
from minilink.core.trajectory import Trajectory


class TestRoutingBlocks(unittest.TestCase):
    def test_error_is_r_minus_y(self):
        block = Error()
        e = block.outputs["e"].compute(None, np.array([5.0, 2.0]))
        np.testing.assert_allclose(e, [3.0])
        self.assertEqual(list(block.inputs), ["+", "-"])
        self.assertEqual(list(block.outputs), ["e"])

    def test_error_vector(self):
        block = Error(dim=2)
        e = block.outputs["e"].compute(None, np.array([1.0, 4.0, 0.5, 1.0]))
        np.testing.assert_allclose(e, [0.5, 3.0])

    def test_sum_default_is_tracking_error(self):
        block = Sum()
        y = block.outputs["y"].compute(None, np.array([5.0, 2.0]))
        np.testing.assert_allclose(y, [3.0])

    def test_sum_custom_signs_and_dim(self):
        block = Sum(signs=(1.0, 1.0, -1.0), dim=2)
        u = np.array([1.0, 2.0, 3.0, 4.0, 0.5, 0.5])
        y = block.outputs["y"].compute(None, u)
        np.testing.assert_allclose(y, [1.0 + 3.0 - 0.5, 2.0 + 4.0 - 0.5])

    def test_gain_matrix_vector_scalar(self):
        np.testing.assert_allclose(
            Gain([[2.0, 0.0], [0.0, 3.0]])
            .outputs["y"]
            .compute(None, np.array([1.0, 1.0])),
            [2.0, 3.0],
        )
        np.testing.assert_allclose(
            Gain([2.0, 3.0]).outputs["y"].compute(None, np.array([1.0, 1.0])),
            [2.0, 3.0],
        )
        np.testing.assert_allclose(
            Gain(2.0, dim=2).outputs["y"].compute(None, np.array([1.0, 4.0])),
            [2.0, 8.0],
        )

    def test_a_scalar_gain_is_one_channel_by_default(self):
        gain = Gain(2.0)
        self.assertEqual((gain.m, gain.p), (1, 1))
        np.testing.assert_array_equal(gain.params["K"], [[2.0]])
        np.testing.assert_allclose(gain.h(None, np.array([3.0])), [6.0])

    def test_mux_demux_round_trip(self):
        mux = Mux(dims=(2, 1))
        self.assertEqual(mux.m, 3)
        u = np.array([1.0, 2.0, 9.0])
        np.testing.assert_allclose(mux.outputs["y"].compute(None, u), u)
        demux = Demux(dims=(2, 1))
        self.assertEqual(list(demux.inputs), ["u"])
        self.assertEqual(list(demux.outputs), ["u[0:2]", "u[2]"])
        np.testing.assert_allclose(demux.outputs["u[0:2]"].compute(None, u), [1.0, 2.0])
        np.testing.assert_allclose(demux.outputs["u[2]"].compute(None, u), [9.0])
        named = Demux(dims=(1, 1), port="y")
        self.assertEqual(list(named.inputs), ["y"])
        self.assertEqual(list(named.outputs), ["y[0]", "y[1]"])


class TestNonlinearBlocks(unittest.TestCase):
    def test_saturation_clips(self):
        sat = Saturation(lower=-1.0, upper=2.0)
        out = [sat.h(None, np.array([v]))[0] for v in (-3.0, 0.5, 5.0)]
        np.testing.assert_allclose(out, [-1.0, 0.5, 2.0])

    def test_saturation_refuses_crossed_limits(self):
        with self.assertRaisesRegex(ValueError, "upper end stop must sit above"):
            Saturation(lower=1.0, upper=-1.0)
        flat = Saturation(lower=0.5, upper=0.5)  # equal limits: a constant output
        np.testing.assert_allclose(flat.h(None, np.array([3.0])), [0.5])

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

    def test_a_vector_saturation_on_jax(self):
        jax = pytest.importorskip("jax")
        import jax.numpy as jnp

        sat = Saturation([-1.0, -2.0], [1.0, 2.0])
        y = jax.jit(sat.h)(None, jnp.array([3.0, -3.0]))
        self.assertIsInstance(y, jnp.ndarray)
        np.testing.assert_array_equal(np.asarray(y), [1.0, -2.0])


class TestFilterBlocks(unittest.TestCase):
    def _dc_gain(self, lti):
        A, B, C, D = (lti.A(), lti.B(), lti.C(), lti.D())
        return float((-C @ np.linalg.solve(A, B) + D)[0, 0])

    def test_low_pass_pole_and_dc_gain(self):
        lpf = LowPassFilter(cutoff_hz=0.5)
        np.testing.assert_allclose(lpf.poles, [-2.0 * np.pi * 0.5])
        self.assertAlmostEqual(self._dc_gain(lpf), 1.0, places=6)

    def test_a_filter_is_not_a_plant_and_exposes_no_state(self):
        for block in (LowPassFilter(),):
            with self.subTest(block=block.name):
                self.assertEqual(list(block.inputs), ["u"])
                self.assertEqual(list(block.outputs), ["y"])


class TestTrajectorySource(unittest.TestCase):
    def test_interpolates_and_clamps(self):
        t = np.linspace(0.0, 10.0, 11)
        src = TrajectorySource(t, np.vstack([t, t**2]))
        self.assertEqual(src.p, 2)
        np.testing.assert_allclose(src.h(np.array([]), np.array([]), 2.5), [2.5, 6.5])
        np.testing.assert_allclose(src.h(np.array([]), np.array([]), -1.0), [0.0, 0.0])
        np.testing.assert_allclose(
            src.h(np.array([]), np.array([]), 99.0), [10.0, 100.0]
        )

    def test_from_trajectory_replays_input(self):
        t = np.linspace(0.0, 1.0, 5)
        traj = Trajectory(t=t, x=np.zeros((1, 5)), u=np.vstack([2.0 * t]))
        src = TrajectorySource.from_trajectory(traj, signal="u")
        np.testing.assert_allclose(src.h(np.array([]), np.array([]), 0.5), [1.0])


from minilink import ComputedTorque, Pendulum, closed_loop
from minilink.blocks.polynomial import PolynomialSource


class TestPolynomialSource:
    t = np.array([0.5, 1.4, 3.0, 3.7])
    waypoints = np.array([[0.0, 1.0], [2.0, -1.0], [1.0, 3.0], [4.0, 0.0]])

    def test_a_rest_to_rest_motion_is_the_textbook_profile(self):
        T = 2.0
        for order, profile in (
            (3, lambda s: 3 * s**2 - 2 * s**3),
            (5, lambda s: 10 * s**3 - 15 * s**4 + 6 * s**5),
            (7, lambda s: 35 * s**4 - 84 * s**5 + 70 * s**6 - 20 * s**7),
        ):
            traj = PolynomialSource([0.0, T], [1.0, 4.0], order=order).to_trajectory()
            np.testing.assert_allclose(
                traj.x[0], 1.0 + 3.0 * profile(traj.t / T), atol=1e-12
            )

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

    def test_the_signal_stacks_the_derivatives_and_holds_the_ends(self):
        src = PolynomialSource(self.t, self.waypoints, order=3, acceleration=True)
        without = PolynomialSource(self.t, self.waypoints, order=3)
        traj = src.to_trajectory(n_samples=9)
        for k in range(9):
            y = src.h(None, None, traj.t[k])
            np.testing.assert_allclose(y, np.r_[traj.x[:, k], traj.u[:, k]], atol=1e-12)
            np.testing.assert_array_equal(without.h(None, None, traj.t[k]), y[:4])

        for t, end in ((0.0, 0), (9.0, -1)):
            rest = np.r_[self.waypoints[end], np.zeros(4)]
            np.testing.assert_allclose(src.h(None, None, t), rest, atol=1e-12)

    def test_every_derivative_has_a_port_and_is_zero_above_the_order(self):
        src = PolynomialSource(self.t, self.waypoints, order=5, derivatives=7)
        names = ["q_d", "dq_d", "ddq_d", "jerk", "snap", "d5q", "d6q", "d7q"]
        assert list(src.outputs) == ["r", *names]
        assert src.outputs["jerk"].labels == ["jerk1", "jerk2"]

        def port(name, t):
            return src.outputs[name].compute(None, None, t)

        # r stacks the first two
        stack = np.concatenate([port(name, 2.1) for name in names[:2]])
        np.testing.assert_allclose(src.h(None, None, 2.1), stack, atol=1e-12)

        # Each derivative is the slope of the one before it, inside a segment
        eps = 1e-5
        for below, name in zip(names[:5], names[1:6]):
            slope = (port(below, 2.1 + eps) - port(below, 2.1 - eps)) / (2 * eps)
            np.testing.assert_allclose(port(name, 2.1), slope, rtol=1e-6)
        for name in names[6:]:
            np.testing.assert_array_equal(port(name, 2.1), np.zeros(2))

        # At a waypoint the snap is continuous; the derivative 5 is the next segment's
        t_k = self.t[1]
        before, after = t_k - 1e-9, t_k + 1e-9
        np.testing.assert_allclose(port("snap", before), port("snap", after), 1e-5)
        assert np.all(np.abs(port("d5q", before) - port("d5q", after)) > 1.0)
        np.testing.assert_allclose(port("d5q", t_k), port("d5q", after))

        # The export carries them by the same names
        assert list(src.to_trajectory().signals) == names[3:]

    def test_a_loop_takes_it_as_its_reference(self):
        plant = Pendulum()
        ref = PolynomialSource([0.0, 1.0], [0.0, 2.0])
        ctl = ComputedTorque(plant)
        by_word = closed_loop(ctl, plant, reference=ref)
        by_operator = ref >> ctl @ plant
        x = by_word.compute_trajectory(tf=0.5, solver="rk4", dt=0.01).x
        x_operator = by_operator.compute_trajectory(tf=0.5, solver="rk4", dt=0.01).x
        np.testing.assert_allclose(x, x_operator, atol=1e-12)

    def test_a_derivative_port_is_wired_in_a_diagram(self):
        # The jerk, integrated from rest three times, is the position it came from
        src = PolynomialSource([0.0, 1.0], [0.0, 2.0], order=5, derivatives=3)
        diagram = DiagramSystem()
        diagram.add_subsystem(src, "ref")
        previous = ("ref", "jerk")
        for name in ("ddq", "dq", "q"):
            diagram.add_subsystem(Integrator(), name)
            diagram.connect(*previous, name, "u")
            previous = (name, "y")
        traj = diagram.compute_trajectory(tf=1.0, solver="rk4", dt=0.01)
        np.testing.assert_allclose(traj.x[:, -1], [0.0, 0.0, 2.0], atol=1e-6)

    @pytest.mark.jax
    def test_a_gradient_reaches_the_times_and_the_waypoints(self):
        from minilink.core.backends import ensure_jax_x64

        jax = ensure_jax_x64()
        loop = PolynomialSource(self.t, self.waypoints, port="u") >> Integrator(dim=4)
        ev = loop.compile(backend="jax")

        # A scalar of a run, off the times where a step meets a waypoint
        def J(source):
            tree = {**ev.params, "PolynomialSource": source}
            x = ev.rollout(np.zeros(4), None, 0.0, 0.017, tree, n_steps=240)
            return jax.numpy.sum(x[-1] ** 2) + jax.numpy.sum(x[100] ** 2)

        source = dict(ev.params["PolynomialSource"])
        grad = jax.jit(jax.grad(J))(source)
        J = jax.jit(J)
        eps = 1e-6
        for key, value in source.items():
            for i in np.ndindex(np.shape(value)):
                step = np.zeros(np.shape(value))
                step[i] = eps
                up = J({**source, key: value + step})
                down = J({**source, key: value - step})
                slope = (up - down) / (2 * eps)
                np.testing.assert_allclose(grad[key][i], slope, rtol=1e-5, atol=1e-5)

    @pytest.mark.jax
    def test_the_gradients_exist_at_the_waypoint_times(self):
        from minilink.core.backends import ensure_jax_x64

        jax = ensure_jax_x64()
        src = PolynomialSource(self.t, self.waypoints)

        def q(t, t_k):
            return src.h(None, None, t, {"t": t_k, "waypoints": self.waypoints})[:2]

        # At an interior waypoint, moving its own time slides the motion: ∂q/∂t_k = −q̇
        t_1 = self.t[1]
        dq = src.outputs["dq_d"].compute(None, None, t_1)
        np.testing.assert_allclose(jax.jacobian(q)(t_1, self.t), dq, rtol=1e-9)
        slopes = jax.jacobian(q, argnums=1)(t_1, self.t)
        np.testing.assert_allclose(slopes[:, 1], -dq, rtol=1e-9)

        # Second derivatives are finite before, at and after every waypoint
        def J(params, t):
            return jax.numpy.sum(src.h(None, None, t, params) ** 2)

        hessian = jax.jit(jax.hessian(J))
        for t in (0.0, *self.t, 5.0):
            for leaf in jax.tree.leaves(hessian(src.params, t)):
                assert np.all(np.isfinite(leaf))

    @pytest.mark.jax
    def test_the_exported_trajectory_traces(self):
        from minilink.core.backends import ensure_jax_x64

        jax = ensure_jax_x64()
        src = PolynomialSource(self.t, self.waypoints)

        def effort(params):
            return jax.numpy.sum(src.to_trajectory(params=params).u ** 2)

        grad = jax.jit(jax.grad(effort))(src.params)
        assert all(np.all(np.isfinite(leaf)) for leaf in grad.values())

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


from minilink.graphical.signals.signal_colors import (
    INPUT_COLOR,
    INTERNAL_SIGNAL_COLORS,
    STATE_COLOR,
    color_for_signal,
    is_core_input,
    is_core_state,
    is_internal_signal,
)


class TestSignalColors(unittest.TestCase):
    def test_core_state_is_blue(self):
        style = color_for_signal("x")
        self.assertEqual(style.color, STATE_COLOR)
        self.assertEqual(style.linewidth, 2.0)

    def test_core_inputs_are_red(self):
        for name in ("u", "u_cmd"):
            style = color_for_signal(name)
            self.assertEqual(style.color, INPUT_COLOR)
            self.assertEqual(style.linewidth, 2.0)

    def test_internal_signals_are_not_red(self):
        for name in ("controller:u", "y", "r", "plant:dq"):
            style = color_for_signal(name, internal_index=0)
            self.assertNotEqual(style.color, INPUT_COLOR)

    def test_internal_palette_cycles_by_index(self):
        first = color_for_signal("y", internal_index=0)
        second = color_for_signal("r", internal_index=1)
        self.assertEqual(first.color, INTERNAL_SIGNAL_COLORS[0])
        self.assertEqual(second.color, INTERNAL_SIGNAL_COLORS[1])
        self.assertNotEqual(first.color, second.color)

    def test_multi_component_shading_same_hue_different_alpha(self):
        style0 = color_for_signal("x", component=0, n_components=2)
        style1 = color_for_signal("x", component=1, n_components=2)
        self.assertEqual(style0.color, style1.color)
        self.assertLess(style0.alpha, style1.alpha)

    def test_single_component_alpha_is_one(self):
        style = color_for_signal("x", component=0, n_components=1)
        self.assertEqual(style.alpha, 1.0)

    def test_classification_helpers(self):
        self.assertTrue(is_core_state("x"))
        self.assertFalse(is_core_state("u"))
        self.assertTrue(is_core_input("u"))
        self.assertTrue(is_core_input("u_cmd"))
        self.assertFalse(is_core_input("controller:u"))
        self.assertTrue(is_internal_signal("controller:u"))
        self.assertFalse(is_internal_signal("x"))

    def test_the_palette_is_hex_every_renderer_reads(self):
        for color in (STATE_COLOR, INPUT_COLOR, *INTERNAL_SIGNAL_COLORS):
            self.assertRegex(color, r"^#[0-9a-f]{6}$")


from minilink.blocks.sources import WhiteNoise


class TestWhiteNoiseSource(unittest.TestCase):
    def signal(self, noise, times, params=None):
        empty = np.array([])
        return np.array([noise.h(empty, empty, t, params) for t in times])

    def test_same_seed_same_signal_and_a_different_seed_differs(self):
        times = np.linspace(0.0, 2.0, 200)
        y1 = self.signal(WhiteNoise(1, seed=123), times)
        y2 = self.signal(WhiteNoise(1, seed=123), times)
        y3 = self.signal(WhiteNoise(1, seed=124), times)
        np.testing.assert_array_equal(y1, y2)
        self.assertFalse(np.allclose(y1, y3))

    def test_the_mean_for_a_none_seed_or_a_zero_intensity(self):
        times = np.linspace(0.0, 1.0, 50)
        np.testing.assert_array_equal(self.signal(WhiteNoise(2, seed=None), times), 0.0)
        np.testing.assert_array_equal(self.signal(WhiteNoise(2, psd=0.0), times), 0.0)
        with self.assertRaises(ValueError):
            WhiteNoise(1, seed=-1)

    def test_per_sample_covariance_is_the_intensity_over_the_period(self):
        period = 0.02
        instants = period * np.arange(20_000) + 0.5 * period
        for psd in ([1.0, 4.0], [[1.0, 0.6], [0.6, 2.0]]):
            noise = WhiteNoise(2, psd=psd, sample_period=period, seed=5)
            W = np.diag(psd) if np.ndim(psd) == 1 else np.asarray(psd)
            samples = self.signal(noise, instants)
            scale = np.max(W / period)
            np.testing.assert_allclose(
                np.cov(samples.T), W / period, rtol=0.06, atol=0.02 * scale
            )

    def test_editing_params_changes_the_next_signal_without_refresh(self):
        noise = WhiteNoise(1, seed=0)
        times = np.linspace(0.0, 1.0, 20)
        before = self.signal(noise, times)
        noise.params["seed"] = 1
        self.assertFalse(np.allclose(before, self.signal(noise, times)))
        noise.params["psd"] = 4.0
        scaled = self.signal(noise, times)
        noise.params["psd"] = 1.0
        np.testing.assert_allclose(scaled, 2.0 * self.signal(noise, times))
        edited = self.signal(WhiteNoise(1, seed=0), times, dict(noise.params, seed=1))
        self.assertFalse(np.allclose(before, edited))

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

    @pytest.mark.optional
    @pytest.mark.jax
    def test_the_same_signal_on_numpy_and_jax_and_a_traced_params_family(self):
        pytest.importorskip("jax")
        from minilink.core.backends import require_jax, require_jax_numpy

        jax, jnp = require_jax(), require_jax_numpy()
        noise = WhiteNoise(2, psd=[1.0, 2.0], sample_period=0.05, seed=9)
        empty = np.array([])
        times = np.linspace(0.0, 1.0, 40)
        on_numpy = self.signal(noise, times)
        on_jax = np.array([noise.h(empty, empty, jnp.asarray(t)) for t in times])
        # The same draws, to the rounding of each library's log and cos
        np.testing.assert_allclose(on_numpy, on_jax, rtol=1e-14)

        jitted = jax.jit(lambda t, params: noise.h(empty, empty, t, params))
        np.testing.assert_allclose(
            jitted(0.3, noise.params), noise.h(empty, empty, 0.3)
        )

        # a family of three intensities, the seed a shared integer leaf
        family = dict(
            noise.params, psd=jnp.asarray([[1.0, 2.0], [4.0, 8.0], [9.0, 18.0]])
        )
        axes = ({"seed": None, "sample_period": None, "psd": 0},)
        ws = jax.vmap(lambda params: noise.h(empty, empty, 0.3, params), in_axes=axes)(
            family
        )
        np.testing.assert_allclose(ws[1], 2.0 * ws[0])
        np.testing.assert_allclose(ws[2], 3.0 * ws[0])

    def test_a_loop_with_noise_has_a_finite_params_jacobian(self):
        from minilink import Pendulum
        from minilink.analysis import jacobian

        loop = WhiteNoise(1, seed=2) >> Pendulum()
        J = jacobian(loop, "f", "params", loop.x0, method="fd")
        for leaf in J.values():
            for value in leaf.values():
                self.assertTrue(np.all(np.isfinite(value)))


from minilink.blocks.neural import MLP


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

    def test_explicit_params_override_defaults(self):
        net = MLP(input_dim=1, output_dim=1, hidden=(2,))
        net.params = {
            "W0": np.array([[1.0], [1.0]]),
            "b0": np.array([0.0, 0.0]),
            "W1": np.array([[1.0, 1.0]]),
            "b1": np.array([0.0]),
        }
        override = {
            "W0": np.zeros((2, 1)),
            "b0": np.zeros(2),
            "W1": np.zeros((1, 2)),
            "b1": np.array([3.0]),
        }
        y_default = net.h(np.array([]), np.array([1.0]))
        y_override = net.h(np.array([]), np.array([1.0]), params=override)
        np.testing.assert_allclose(y_default, [2.0 * np.tanh(1.0)])
        np.testing.assert_allclose(y_override, [3.0])

    def test_h_is_jax_traceable(self):
        jax = pytest.importorskip("jax")
        import jax.numpy as jnp

        net = MLP(input_dim=2, output_dim=1, hidden=(3,))
        params = {key: jnp.asarray(value) for key, value in net.params.items()}
        y = jax.jit(lambda u, params: net.h([], u, params=params))(
            jnp.array([1.0, -1.0]), params
        )
        self.assertEqual(np.asarray(y).shape, (1,))


@pytest.mark.jax
@pytest.mark.parametrize("name", ["amplitude", "omega", "phase", "offset"])
def test_a_sine_differentiates_in_every_number_at_a_python_time(name):
    """The array module is read from the parameters too: ``t`` a float still traces."""
    pytest.importorskip("jax")
    jax = ensure_jax_x64()
    source = Sine(2.0, omega=3.0, phase=0.4, offset=0.1)
    empty = np.zeros(0)

    def y(value):
        return source.h(empty, empty, 0.3, {**source.params, name: value})[0]

    p, eps = source.params[name], 1e-6
    central = (y(p + eps) - y(p - eps)) / (2.0 * eps)
    np.testing.assert_allclose(jax.grad(y)(p), [central], rtol=1e-7)
