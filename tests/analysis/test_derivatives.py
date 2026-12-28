"""Jacobians of a system on any channel."""

from __future__ import annotations

import unittest

import numpy as np
import pytest

from minilink import (
    Impedance,
    Pendulum,
    WhiteNoise,
    controllability,
    jacobian,
)
from minilink.analysis.frequency import bode, pzmap, transfer_function
from minilink.analysis.linearization import linearize, linearize_matrices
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


class TestJacobianSelectors(unittest.TestCase):
    def test_unknown_names_list_the_choices(self):
        plant = _Affine()
        with self.assertRaisesRegex(ValueError, "of must be 'f' or 'y' or 'z'"):
            plant.jacobian("h", "x")
        with self.assertRaisesRegex(ValueError, "wrt must be 'x' or 'u'"):
            plant.jacobian("f", "q")
        with self.assertRaisesRegex(ValueError, "not a diagram"):
            plant.jacobian("f", "plant:u")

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


class TestJacobianDiagram(unittest.TestCase):
    def setUp(self):
        self.loop = _closed_loop()
        self.plant_id = [
            wire for wire in self.loop.compile()._jac_wires if wire.endswith(":y")
        ][0].split(":")[0]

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


class TestMethod(unittest.TestCase):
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


class TestFamilyPattern(unittest.TestCase):
    """The analysis verbs share one signature and the same selectors."""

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

    def test_the_operating_point_size_is_checked_by_name(self):
        plant = Pendulum()
        with self.assertRaisesRegex(ValueError, "x_bar has 3 entries"):
            bode(plant, [0.0, 0.0, 0.0], w=[1.0])
        with self.assertRaisesRegex(ValueError, "u_bar has 2 entries"):
            pzmap(plant, u_bar=[0.0, 0.0])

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


def test_an_integer_parameter_is_not_differentiated():
    """The seed of a noise is a number, not a leaf of the Jacobian."""
    loop = WhiteNoise(1, seed=2) >> Pendulum()
    J = jacobian(loop, "f", "params", loop.x0, method="fd")
    assert all(np.all(np.isfinite(d)) for part in J.values() for d in part.values())
