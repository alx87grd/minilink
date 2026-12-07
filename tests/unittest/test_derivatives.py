"""``jacobian(of, wrt)`` on evaluators and systems, and the analysis family pattern."""

from __future__ import annotations

import unittest

import numpy as np
import pytest

from minilink import (
    CartPole,
    DoublePendulum,
    Impedance,
    InvertedPendulum,
    Pendulum,
    controllability,
    discretize,
    lqr,
    observability,
)
from minilink.analysis.frequency import bode, pzmap, transfer_function
from minilink.analysis.linearization import linearize, linearize_matrices
from minilink.analysis.structural import controllability_matrix
from minilink.blocks.transfer_function import TransferFunction
from minilink.control.state import StateFeedback
from minilink.core.backends import array_module, jax_installed
from minilink.core.compile.compiler import compile_auto
from minilink.core.discrete.step_system import StepSystem
from minilink.core.system import DynamicSystem

JAX = jax_installed()
jax_only = pytest.mark.skipif(not JAX, reason="JAX not installed")


class _Affine(DynamicSystem):
    """dx = A x + B u + c t, y = C x + D u, z = x[0]: every Jacobian is known."""

    A = np.array([[0.0, 1.0], [-2.0, -3.0]])
    B = np.array([[0.0, 1.0], [3.0, 5.0]])
    C = np.array([[1.0, 0.0]])
    D = np.array([[0.0, 2.0]])
    c = np.array([0.5, -1.0])

    def __init__(self):
        super().__init__(state_dim=2)
        self.name = "Affine"
        self.params = {"gain": 1.0}
        self.add_input_port("force")
        self.add_input_port("bias")
        self.add_output_port("y", dim=1, function=self.h, dependencies=("bias",))
        self.add_output_port("z", dim=1, function=self.z)

    def f(self, x, u, t=0, params=None):
        params = self.params if params is None else params
        return params["gain"] * (self.A @ x + self.B @ u) + self.c * t

    def h(self, x, u, t=0, params=None):
        return self.C @ x + self.D @ u

    def z(self, x, u, t=0, params=None):
        xp = array_module(x, u)
        return xp.array([x[0]])


class _Counter(StepSystem):
    """x_{k+1} = a x_k + b u_k."""

    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1)
        self.params = {"a": 0.9, "b": 0.2}

    def step(self, x, u, k=0, params=None):
        params = self.params if params is None else params
        return params["a"] * x + params["b"] * u


class _Untraceable(Pendulum):
    def f(self, x, u, t=0, params=None):
        return np.asarray(super().f(np.asarray(x), np.asarray(u), t, params), float)


def _closed_loop():
    return Impedance() @ Pendulum()


class TestJacobianValues(unittest.TestCase):
    """Known Jacobians of the affine leaf, both backends."""

    def setUp(self):
        self.plant = _Affine()
        self.x = np.array([0.3, -0.2])
        self.u = np.array([0.4, 0.1])

    def check(self, method):
        plant, x, u = self.plant, self.x, self.u
        np.testing.assert_allclose(
            plant.jacobian("f", "x", x, u, method=method), _Affine.A, atol=1e-6
        )
        np.testing.assert_allclose(
            plant.jacobian("f", "u", x, u, method=method), _Affine.B, atol=1e-6
        )
        np.testing.assert_allclose(
            plant.jacobian("f", "bias", x, u, method=method),
            _Affine.B[:, [1]],
            atol=1e-6,
        )
        np.testing.assert_allclose(
            plant.jacobian("y", "x", x, u, method=method), _Affine.C, atol=1e-6
        )
        np.testing.assert_allclose(
            plant.jacobian("y", "u", x, u, method=method), _Affine.D, atol=1e-6
        )
        np.testing.assert_allclose(
            plant.jacobian("z", "x", x, u, method=method), [[1.0, 0.0]], atol=1e-6
        )
        np.testing.assert_allclose(
            plant.jacobian("f", "t", x, u, 2.0, method=method), _Affine.c, atol=1e-6
        )
        S = plant.jacobian("f", "params", x, u, method=method)
        self.assertEqual(set(S), {"gain"})
        np.testing.assert_allclose(S["gain"], _Affine.A @ x + _Affine.B @ u, atol=1e-6)

    def test_finite_differences(self):
        self.check("fd")

    @jax_only
    def test_jax(self):
        self.check("jax")

    def test_defaults_are_the_nominal_point(self):
        plant = self.plant
        plant.state.nominal_value = np.array([1.0, 2.0])
        plant.x0 = np.array([-3.0, 4.0])  # the simulation start plays no part
        plant.inputs["bias"].nominal_value = np.array([0.7])
        expected = plant.jacobian(
            "f", "params", plant.state.nominal_value, plant.u_nominal
        )
        np.testing.assert_allclose(
            plant.jacobian("f", "params")["gain"], expected["gain"]
        )
        self.assertFalse(
            np.allclose(
                plant.jacobian("f", "params", plant.x0)["gain"], expected["gain"]
            )
        )

    def test_returns_numpy_float_arrays(self):
        J = self.plant.jacobian("f", "x")
        self.assertIsInstance(J, np.ndarray)
        self.assertEqual(J.dtype, np.float64)
        self.assertEqual(J.shape, (2, 2))
        self.assertEqual(self.plant.jacobian("f", "t").shape, (2,))


class TestJacobianSelectors(unittest.TestCase):
    def test_unknown_names_list_the_choices(self):
        plant = _Affine()
        with self.assertRaisesRegex(ValueError, "of must be 'f' or 'y' or 'z'"):
            plant.jacobian("h", "x")
        with self.assertRaisesRegex(ValueError, "wrt must be 'x' or 'u'"):
            plant.jacobian("f", "q")
        with self.assertRaisesRegex(ValueError, "not a diagram"):
            plant.jacobian("f", "plant:u")

    def test_static_block_x_reaches_the_port(self):
        ctl = StateFeedback(np.array([[1.0, 2.0]]), x_bar=[0.0, 0.0], u_bar=[0.5])
        np.testing.assert_allclose(ctl.jacobian("u", "x"), [[-1.0, -2.0]], atol=1e-8)
        np.testing.assert_allclose(ctl.jacobian("u", "r"), [[1.0, 2.0]], atol=1e-8)
        with self.assertRaisesRegex(ValueError, "not a step system|of must be"):
            ctl.jacobian("f", "u")

    def test_static_block_without_x_port_has_no_state(self):
        gain = Impedance()
        with self.assertRaisesRegex(ValueError, "no state"):
            gain.jacobian("u", "x")

    def test_dynamic_block_with_clashing_port_is_refused(self):
        class Clash(DynamicSystem):
            def __init__(self):
                super().__init__(state_dim=1, output_dim=1)
                self.add_input_port("x")

            def f(self, x, u, t=0, params=None):
                return -x + u

        with self.assertRaisesRegex(ValueError, "ambiguous"):
            Clash().jacobian("f", "x")

    def test_step_system_uses_step_and_k(self):
        counter = _Counter()
        np.testing.assert_allclose(counter.jacobian("step", "x"), [[0.9]], atol=1e-8)
        np.testing.assert_allclose(
            counter.jacobian("step", "u", [1.0], [0.0], 3), [[0.2]], atol=1e-8
        )
        np.testing.assert_allclose(
            counter.jacobian("step", "params")["b"], [0.0], atol=1e-8
        )
        with self.assertRaisesRegex(ValueError, "k is an integer"):
            counter.jacobian("step", "t")
        with self.assertRaisesRegex(ValueError, "of must be 'step'"):
            counter.jacobian("f", "x")

    def test_params_without_float_leaves_is_refused(self):
        with self.assertRaisesRegex(ValueError, "float leaves"):
            _Affine().jacobian("f", "params", params={})


class TestJacobianDiagram(unittest.TestCase):
    def setUp(self):
        self.loop = _closed_loop()
        self.plant_id = [
            wire for wire in self.loop.compile()._jac_wires if wire.endswith(":y")
        ][0].split(":")[0]

    def test_closed_loop_matrices_match_finite_differences(self):
        loop = self.loop
        A_fd = loop.jacobian("f", "x", method="fd")
        self.assertEqual(A_fd.shape, (2, 2))
        self.assertLess(A_fd[1, 1], 0.0)  # damping from the controller
        if JAX:
            np.testing.assert_allclose(
                loop.jacobian("f", "x", method="jax"), A_fd, atol=1e-6
            )

    def test_wire_as_output_and_as_perturbation(self):
        loop, plant = self.loop, self.plant_id
        np.testing.assert_allclose(
            loop.jacobian(f"{plant}:y", "x", method="fd"), np.eye(2), atol=1e-6
        )
        # a disturbance added to the controller command enters f like u does
        B_dist = loop.jacobian("f", "controller:u", method="fd")
        np.testing.assert_allclose(
            B_dist, Pendulum().jacobian("f", "u", method="fd"), atol=1e-6
        )
        np.testing.assert_allclose(
            loop.jacobian("controller:u", "controller:u", method="fd"),
            [[1.0]],
            atol=1e-6,
        )
        if JAX:
            np.testing.assert_allclose(
                loop.jacobian("f", "controller:u", method="jax"), B_dist, atol=1e-6
            )
        with self.assertRaisesRegex(ValueError, "Unknown wire"):
            loop.jacobian("f", "nowhere:u")

    def test_params_dict_is_nested_like_the_diagram(self):
        S = self.loop.jacobian("f", "params", method="fd")
        self.assertEqual(set(S), set(self.loop.params))
        for block, leaves in S.items():
            for key, value in leaves.items():
                self.assertEqual(value.shape[0], 2, (block, key))
        if JAX:
            S_jax = self.loop.jacobian("f", "params", method="jax")
            np.testing.assert_allclose(
                S_jax["controller"]["Kp"], S["controller"]["Kp"], atol=1e-5
            )


class TestCatalogAgreement(unittest.TestCase):
    """Exact and finite-difference Jacobians agree on catalog plants."""

    @jax_only
    def test_fd_matches_jax(self):
        rng = np.random.default_rng(0)
        for plant in (Pendulum(), InvertedPendulum(), CartPole(), DoublePendulum()):
            x = 0.3 * rng.standard_normal(plant.n)
            u = 0.3 * rng.standard_normal(plant.m)
            for of, wrt in (("f", "x"), ("f", "u"), ("y", "x")):
                exact = plant.jacobian(of, wrt, x, u, method="jax")
                fd = plant.jacobian(of, wrt, x, u, method="fd")
                np.testing.assert_allclose(
                    exact, fd, atol=1e-5, err_msg=f"{plant.name} {of}/{wrt}"
                )
            S_exact = plant.jacobian("f", "params", x, u, method="jax")
            S_fd = plant.jacobian("f", "params", x, u, method="fd")
            for key in S_fd:
                np.testing.assert_allclose(
                    S_exact[key], S_fd[key], atol=1e-4, err_msg=f"{plant.name} {key}"
                )


class TestMethod(unittest.TestCase):
    def test_auto_falls_back_to_finite_differences_and_jax_is_strict(self):
        plant = _Untraceable()
        A = plant.jacobian("f", "x")
        self.assertEqual(compile_auto(plant)[0], "numpy")
        np.testing.assert_allclose(
            A, Pendulum().jacobian("f", "x", method="fd"), atol=1e-8
        )
        if JAX:
            with self.assertRaises(RuntimeError):
                plant.jacobian("f", "x", method="jax")

    def test_unknown_method_is_refused(self):
        with self.assertRaisesRegex(ValueError, "method must be"):
            Pendulum().jacobian("f", "x", method="ad")

    def test_parameter_and_structure_edits_are_seen_by_the_next_call(self):
        plant = Pendulum()
        a_before = plant.jacobian("f", "x")[1, 0]
        plant.params["gravity"] = 2.0 * plant.params["gravity"]
        np.testing.assert_allclose(
            plant.jacobian("f", "x")[1, 0], 2.0 * a_before, rtol=1e-6
        )
        plant.add_output_port("angle", dim=1, function=lambda x, u, t, p=None: x[:1])
        np.testing.assert_allclose(
            plant.jacobian("angle", "x"), [[1.0, 0.0]], atol=1e-8
        )
        # a port added to a block already inside a diagram is seen by the diagram
        loop = _closed_loop()
        loop.jacobian("f", "x")
        ctl = loop.subsystems["controller"]
        ctl.add_output_port(
            "twice",
            dim=1,
            function=lambda x, u, t, p=None: 2.0 * ctl.ctl(x, u, t, p),
            dependencies="all",
        )
        np.testing.assert_allclose(
            loop.jacobian("controller:twice", "r")[0, 0],
            2.0 * loop.jacobian("controller:u", "r")[0, 0],
        )

    def test_nothing_is_stored_on_the_system(self):
        import copy
        import pickle

        plant = Pendulum()
        before = set(vars(plant))
        plant.jacobian("f", "x")
        plant.linearize()
        self.assertEqual(set(vars(plant)), before)
        twin = pickle.loads(pickle.dumps(copy.deepcopy(plant)))
        np.testing.assert_allclose(twin.jacobian("f", "x"), plant.jacobian("f", "x"))

    @jax_only
    def test_auto_uses_finite_differences_when_params_do_not_trace(self):
        from minilink.dynamics.catalog.mass_spring_damper.linear import TwoMass

        class NumpyTwoMass(TwoMass):
            def A(self, t=0.0, params=None):
                # A NumPy matrix built from the params as floats: they do not trace
                params = self.params if params is None else params
                numbers = {key: float(value) for key, value in params.items()}
                return np.asarray(super().A(0.0, numbers))

        plant = NumpyTwoMass()
        self.assertEqual(compile_auto(plant)[0], "jax")
        S = plant.jacobian("f", "params")
        S_fd = plant.jacobian("f", "params", method="fd")
        for key in S_fd:
            np.testing.assert_allclose(S[key], S_fd[key])
        with self.assertRaises(Exception):
            plant.jacobian("f", "params", method="jax")


class TestEvaluatorArrayForm(unittest.TestCase):
    """``ev.jacobian`` is the array at a point; the method unevaluated is the function."""

    def test_numpy_evaluator_returns_the_array_and_keeps_the_built_derivative(self):
        plant = _Affine()
        ev = plant.compile(backend="numpy")
        A = ev.jacobian("f", "x", np.zeros(2), np.zeros(2), 0.0, plant.params)
        np.testing.assert_allclose(A, _Affine.A, atol=1e-6)

        # The compiled parameters when none are given; one build per (of, wrt)
        np.testing.assert_allclose(ev.jacobian("f", "x", np.zeros(2), np.zeros(2)), A)
        self.assertEqual(len(ev.jacobians), 1)

    @jax_only
    def test_the_method_as_a_function_composes_with_jit(self):
        from functools import partial

        import jax
        import jax.numpy as jnp

        plant = _Affine()
        dfdx = jax.jit(partial(plant.compile(backend="jax").jacobian, "f", "x"))
        J = dfdx(jnp.zeros(2), jnp.zeros(2), 0.0, plant.params)
        np.testing.assert_allclose(np.asarray(J), _Affine.A, atol=1e-6)


class TestFamilyPattern(unittest.TestCase):
    """The analysis verbs share one signature and the same selectors."""

    def test_linearize_default_channels(self):
        plant = _Affine()
        A, B, C, D = linearize_matrices(plant, [0.1, 0.2], [0.3, 0.4], method="fd")
        np.testing.assert_allclose(A, _Affine.A, atol=1e-6)
        np.testing.assert_allclose(B, _Affine.B, atol=1e-6)
        np.testing.assert_allclose(C, _Affine.C, atol=1e-6)
        np.testing.assert_allclose(D, _Affine.D, atol=1e-6)
        lti = plant.linearize([0.1, 0.2], [0.3, 0.4])
        np.testing.assert_allclose(lti.A(), A)
        # the plant's own labels; the deviation model's carry a Δ
        self.assertEqual(lti.state.labels[0], "x[0]")
        self.assertEqual(lti.deviation_model().state.labels[0], "Δx[0]")

    def test_the_linear_model_carries_its_operating_point(self):
        plant = _Affine()
        x_bar, u_bar = np.array([0.1, 0.2]), np.array([0.3, 0.4])
        lti = plant.linearize(x_bar, u_bar)
        np.testing.assert_allclose(lti.x_bar, x_bar)
        np.testing.assert_allclose(lti.u_bar, u_bar)
        np.testing.assert_allclose(lti.y_bar, plant.h(x_bar, u_bar))
        # the selected columns and rows: u_bar and y_bar follow B and C
        part = linearize(plant, x_bar, u_bar, of=["z", ("y", 0)], wrt=("bias", 0))
        np.testing.assert_allclose(part.u_bar, [0.4])
        np.testing.assert_allclose(part.y_bar, [x_bar[0], plant.h(x_bar, u_bar)[0]])
        # the nominal state is the default point; a model from arrays sits at the origin
        plant.state.nominal_value = np.array(x_bar, dtype=float)
        np.testing.assert_allclose(plant.linearize().x_bar, x_bar)
        from minilink.dynamics.abstraction.state_space import LTISystem, design_point

        origin = LTISystem(_Affine.A, _Affine.B, _Affine.C, _Affine.D)
        self.assertFalse(hasattr(origin, "x_bar"))
        for component in design_point(origin):
            np.testing.assert_allclose(component, 0.0)

    def test_linearize_selects_rows_and_columns(self):
        plant = _Affine()
        A, B, C, D = linearize_matrices(
            plant, of=["z", ("y", 0)], wrt=("bias", 0), method="fd"
        )
        np.testing.assert_allclose(B, _Affine.B[:, [1]], atol=1e-6)
        np.testing.assert_allclose(C, np.vstack([[1.0, 0.0], _Affine.C]), atol=1e-6)
        np.testing.assert_allclose(D, [[0.0], [2.0]], atol=1e-6)

    def test_linearize_without_y_port_uses_the_state(self):
        class Bare(DynamicSystem):
            def __init__(self):
                super().__init__(state_dim=2, input_dim=1)

            def f(self, x, u, t=0, params=None):
                return np.array([x[1], -x[0] + u[0]])

        A, B, C, D = linearize_matrices(Bare(), method="fd")
        np.testing.assert_allclose(C, np.eye(2))
        np.testing.assert_allclose(D, np.zeros((2, 1)))

    def test_channel_tools_share_of_and_wrt(self):
        plant = _Affine()
        w, mag, phase = bode(plant, of="y", wrt=("bias", 0), w=[1.0], method="fd")
        # y / bias: C (sI - A)^-1 b + d with b = B[:, 1], d = 2
        G = (
            _Affine.C @ np.linalg.solve(1j * np.eye(2) - _Affine.A, _Affine.B[:, [1]])
            + 2.0
        )
        np.testing.assert_allclose(mag, [20 * np.log10(abs(G[0, 0]))], atol=1e-6)
        zeros, poles, gain = pzmap(plant, of="y", wrt="bias", method="fd")
        np.testing.assert_allclose(
            np.sort(poles), np.sort(np.linalg.eigvals(_Affine.A)), atol=1e-6
        )
        G = transfer_function(plant, of="y", wrt="bias", method="fd")
        self.assertIsInstance(G, TransferFunction)
        np.testing.assert_allclose(np.sort(G.poles), np.sort(poles), atol=1e-6)
        self.assertIn("y[0] / bias[0]", G.name)
        self.assertIsInstance(
            plant.transfer_function(of="y", wrt="bias"), TransferFunction
        )

    def test_static_channel_is_a_pure_gain(self):
        ctl = StateFeedback(np.array([[1.0, 2.0]]), x_bar=[0.0, 0.0], u_bar=[0.5])
        G = transfer_function(ctl, of="u", wrt=("x", 1))
        np.testing.assert_allclose(G.numerator, [-2.0])
        np.testing.assert_allclose(G.denominator, [1.0])
        zeros, poles, gain = pzmap(ctl, of="u", wrt=("x", 1))
        self.assertEqual(poles.size, 0)
        np.testing.assert_allclose(gain, -2.0)

    def test_a_static_block_linearizes_to_its_feedthrough(self):
        """A block with no state is the model D alone: no drift, y = ȳ + D (u − ū)."""
        from minilink import Gain

        model = linearize(Gain(2.0, dim=1))
        np.testing.assert_allclose(model.D(), [[2.0]])
        self.assertEqual(model.A().shape, (0, 0))
        np.testing.assert_allclose(model.h(np.zeros(0), np.array([1.5])), [3.0])

    def test_methods_on_the_system_mirror_the_functions(self):
        plant = Pendulum()
        x_bar = [0.0, 0.0]
        np.testing.assert_allclose(
            plant.linearize(x_bar).A(), linearize(plant, x_bar).A()
        )
        np.testing.assert_allclose(
            plant.find_equilibrium([0.3, 0.0]), [0.0, 0.0], atol=1e-6
        )

    def test_a_point_given_with_a_linearization_reads_it_there(self):
        from minilink.analysis.derivatives import jacobian
        from minilink.analysis.modal import modal_analysis

        lin = InvertedPendulum().linearize([0.0, 0.0])
        moved = linearize(lin, [0.1, 0.0])
        # the same Jacobians, about the new point: f there is the model's drift
        np.testing.assert_allclose(moved.A(), lin.A())
        np.testing.assert_allclose(moved.x_bar, [0.1, 0.0])
        np.testing.assert_allclose(
            moved.params["dx_bar"], lin.A() @ np.array([0.1, 0.0])
        )
        np.testing.assert_allclose(lin.linearize([0.1, 0.0]).A(), lin.A())
        poles, _ = modal_analysis(lin, [0.1, 0.0])
        np.testing.assert_allclose(np.sort(poles), np.sort(np.linalg.eigvals(lin.A())))
        # the raw derivative evaluates where it is told: lqr_trajectory reads it along x(t)
        np.testing.assert_allclose(jacobian(lin, "f", "x", [0.1, 0.0]), lin.A())

    def test_the_operating_point_size_is_checked_by_name(self):
        plant = Pendulum()
        with self.assertRaisesRegex(ValueError, "x_bar has 3 entries"):
            bode(plant, [0.0, 0.0, 0.0], w=[1.0])
        with self.assertRaisesRegex(ValueError, "u_bar has 2 entries"):
            pzmap(plant, u_bar=[0.0, 0.0])

    def test_structural_tests_accept_an_lti_system(self):
        lti = InvertedPendulum().linearize([0.0, 0.0])
        self.assertEqual(controllability(lti)[1], 2)
        self.assertEqual(observability(lti)[1], 2)
        self.assertEqual(
            controllability(lti)[1],
            np.linalg.matrix_rank(controllability_matrix(lti.A(), lti.B())),
        )

    def test_lqr_on_a_plant_takes_method_and_eps(self):
        plant = InvertedPendulum()
        Q, R = np.diag([10.0, 1.0]), [[1.0]]
        fd = lqr(plant, Q, R, x_bar=[0.0, 0.0], method="fd", eps=1e-5)
        auto = lqr(plant, Q, R, x_bar=[0.0, 0.0])
        np.testing.assert_allclose(fd.params["K"], auto.params["K"], atol=1e-4)

    def test_discretize_names_its_solver(self):
        disc = discretize(Pendulum(), 0.05, solver="euler")
        self.assertEqual(disc.solver, "euler")
        np.testing.assert_allclose(
            disc.jacobian("step", "x")[0], [1.0, 0.05], atol=1e-8
        )
        with self.assertRaises(TypeError):
            discretize(Pendulum(), 0.05, method="euler")

    def test_old_channel_keywords_are_gone(self):
        with self.assertRaises(TypeError):
            bode(Pendulum(), input_port="u")
        with self.assertRaises(TypeError):
            linearize_matrices(Pendulum(), inputs=["u"])
        with self.assertRaises(TypeError):
            linearize_matrices(Pendulum(), epsilon=1e-6)
        loop = _closed_loop()
        with self.assertRaisesRegex(TypeError, "integer index"):
            linearize_matrices(
                loop, of=("controller", "u")
            )  # the old (sys_id, port_id) form
        with self.assertRaisesRegex(TypeError, "one channel"):
            bode(loop, of=["y", "y"])
        with self.assertRaisesRegex(TypeError, "LTISystem"):
            controllability(np.eye(2))


if __name__ == "__main__":
    unittest.main()


@pytest.mark.jax
def test_a_given_eps_means_central_differences_of_that_step():
    """``linearize(eps=)`` takes central differences of ``eps``; without it the derivative is exact."""
    from minilink import Pendulum

    plant = Pendulum()
    x, u = np.array([0.7, 0.2]), np.array([0.1])
    eps = 0.1
    fd = np.stack(
        [
            (plant.f(x + eps * e, u) - plant.f(x - eps * e, u)) / (2 * eps)
            for e in np.eye(2)
        ],
        axis=1,
    )
    exact = np.asarray(plant.jacobian("f", "x", x, u, method="jax"), dtype=float)

    A_eps = np.asarray(plant.linearize(x, u, eps=eps).A(), dtype=float)
    A_default = np.asarray(plant.linearize(x, u).A(), dtype=float)

    np.testing.assert_allclose(A_eps, fd, rtol=0.0, atol=1e-12)
    assert np.max(np.abs(A_eps - exact)) > 1e-6
    np.testing.assert_allclose(A_default, exact, rtol=0.0, atol=1e-12)
