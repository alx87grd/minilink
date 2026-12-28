"""Compiled evaluators: the same equations, on both backends, traced once."""

import unittest
import warnings

import numpy as np
import pytest

from minilink import (
    DiagramSystem,
    DynamicSystem,
    Integrator,
    P,
    System,
)
from minilink.core.assembly import flatten_diagram
from minilink.core.backends import array_module
from minilink.core.compile.compiler import compile
from minilink.core.compile.evaluators.base import signals_by_name
from minilink.core.discrete.step_diagram import StepDiagramSystem
from minilink.core.discrete.step_system import StepSystem
from minilink.core.topology import check_algebraic_loops, evaluation_order_of
from minilink.optimization.mathematical_program import MathematicalProgram


class _JAXFriendlyPController(System):
    """P controller using NumPy or JAX ops so ``compile(..., backend='jax')`` traces."""

    def __init__(self):
        super().__init__()
        self.params = {"Kp": 10.0}
        self.name = "Controller"
        self.add_input_port("r", nominal_value=0.0)
        self.add_input_port("y", nominal_value=0.0)
        self.add_output_port("u", function=self.ctl, dependencies=("r", "y"))

    def ctl(self, x, u, t=0, params=None):
        if params is None:
            params = self.params
        Kp = params["Kp"]
        xp = array_module(u)
        r, y_ = self.ports(u, "r", "y")
        return xp.array([Kp * (r[0] - y_[0])])


class _JAXFriendlyIntegrator(DynamicSystem):
    """``dx = k u`` integrator; mirrors :class:`Integrator` with JAX-friendly arrays."""

    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())
        self.params = {"k": 1.0}
        self.name = "Integrator"

    def f(self, x, u, t=0, params=None):
        if params is None:
            params = self.params
        k = params["k"]
        xp = array_module(x)
        return xp.array([k * u[0]])

    def h(self, x, u, t=0, params=None):
        xp = array_module(x)
        return xp.array([x[0]])


def _build_small_closed_loop_jax():
    """Same wiring as :func:`_build_small_closed_loop` with JAX-traceable blocks."""
    diag = DiagramSystem()
    ctl = _JAXFriendlyPController()
    plant = _JAXFriendlyIntegrator()
    ctl.params["Kp"] = 2.5
    diag.add_subsystem(ctl, "controller")
    diag.add_subsystem(plant, "plant")
    diag.add_input_port("r")
    diag.connect("input", "r", "controller", "r")
    diag.connect("plant", "y", "controller", "y")
    diag.connect("controller", "u", "plant", "u")
    return diag


def _build_small_closed_loop():
    """Step → P → Integrator → feedback to controller."""
    diag = DiagramSystem()
    ctl = P(2.5, ports="reference")
    plant = Integrator()
    diag.add_subsystem(ctl, "controller")
    diag.add_subsystem(plant, "plant")
    diag.add_input_port("r")
    diag.connect("input", "r", "controller", "r")
    diag.connect("plant", "y", "controller", "y")
    diag.connect("controller", "u", "plant", "u")
    return diag


def _build_closed_loop_with_external_output():
    """Same as ``_build_small_closed_loop`` plus one diagram output port."""
    diag = _build_small_closed_loop()
    diag.connect_new_output_port("plant", "y", "y_meas")
    return diag


def _build_feedthrough_loop():
    """Three feedthrough blocks wired in a cycle (algebraic loop)."""

    class FeedthroughSystem(System):
        def __init__(self, name):
            super().__init__()
            self.name = name
            self.add_input_port("u")
            self.add_output_port("y", function=self.h, dependencies=("u",))

        def h(self, x, u, t=0, params=None):
            return u * 2

    diag = DiagramSystem()
    diag.add_subsystem(FeedthroughSystem("A"), "A")
    diag.add_subsystem(FeedthroughSystem("B"), "B")
    diag.add_subsystem(FeedthroughSystem("C"), "C")
    diag.connect("A", "y", "B", "u")
    diag.connect("B", "y", "C", "u")
    diag.connect("C", "y", "A", "u")
    return diag


class TestCheckAlgebraicLoops(unittest.TestCase):
    """Test standalone algebraic loop detection."""

    def test_loop_raises(self):
        diag = _build_feedthrough_loop()
        for check in (check_algebraic_loops, evaluation_order_of):
            with self.assertRaises(RuntimeError) as ctx:
                check(diag)
            self.assertIn("Algebraic loop detected", str(ctx.exception))


class _JAXFriendlyStepIntegrator(StepSystem):
    """``x_{k+1} = x_k + k u_k``; the step twin of :class:`_JAXFriendlyIntegrator`."""

    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())
        self.params = {"k": 1.0}
        self.x0 = np.zeros(1)

    def step(self, x, u, k=0, params=None):
        params = self.params if params is None else params
        xp = array_module(x)
        return xp.array([x[0] + params["k"] * u[0]])

    def h(self, x, u, k=0, params=None):
        xp = array_module(x)
        return xp.array([x[0]])


def _build_step_loop_jax():
    """r → P → step integrator → feedback to the controller, its command a boundary output."""
    diag = StepDiagramSystem()
    ctl = _JAXFriendlyPController()
    ctl.params["Kp"] = 2.5
    diag.add_subsystem(ctl, "controller")
    diag.add_subsystem(_JAXFriendlyStepIntegrator(), "plant")
    diag.add_input_port("r")
    diag.connect("input", "r", "controller", "r")
    diag.connect("plant", "y", "controller", "y")
    diag.connect("controller", "u", "plant", "u")
    diag.connect_new_output_port("controller", "u", "u_cmd")
    return diag


@pytest.mark.parametrize("backend", ["numpy", "jax"])
def test_a_missing_block_in_params_raises(backend):
    """A tree that omits a block is refused, on both backends."""
    if backend == "jax":
        pytest.importorskip("jax")
    x = np.array([0.3])
    u = np.array([1.0])
    plant_only = {"plant": {"k": 2.0}}

    flow = _build_small_closed_loop_jax()
    flow.connect_new_output_port("controller", "u", "u_cmd")
    ev = flow.compile(backend=backend)
    with pytest.raises(ValueError, match="missing"):
        ev.f(x, u, 0.0, plant_only)

    # A copy of the snapshot with the plant replaced: the compiled gain stays
    p = {**ev.params, "plant": {"k": 2.0}}
    flow.subsystems["controller"].params["Kp"] = 100.0
    np.testing.assert_allclose(np.asarray(ev.f(x, u, 0.0, p)), [3.5])
    signals = signals_by_name(ev.signals(x, u, 0.0, p), ev.layout)
    np.testing.assert_allclose(np.asarray(signals["controller:u"]), [1.75])
    outputs = ev.outputs(x, u, 0.0, p)
    np.testing.assert_allclose(np.asarray(outputs["u_cmd"]), [1.75])

    loop = _build_step_loop_jax()
    step_ev = loop.compile(backend=backend)
    with pytest.raises(ValueError, match="missing"):
        step_ev.step(x, u, 0, plant_only)
    p_step = {**step_ev.params, "plant": {"k": 2.0}}
    loop.subsystems["controller"].params["Kp"] = 100.0
    np.testing.assert_allclose(np.asarray(step_ev.step(x, u, 0, p_step)), [3.8])
    step_outputs = step_ev.outputs(x, u, 0, p_step)
    np.testing.assert_allclose(np.asarray(step_outputs["u_cmd"]), [1.75])


@pytest.mark.jax
class TestDiagramEvaluatorOutputsJax(unittest.TestCase):
    """The JAX diagram evaluator's boundary outputs are compiled and match NumPy."""

    def test_integer_state_gives_float_derivatives(self):
        import jax.numpy as jnp

        diag = DiagramSystem()
        diag.add_subsystem(Integrator(), "plant")
        diag.add_input_port("u")
        diag.connect("input", "u", "plant", "u")
        diag.connect_new_output_port("plant", "y", "y")
        for xp in (jnp, np):
            ev = compile(diag, backend="jax")
            with warnings.catch_warnings(record=True) as caught:
                warnings.simplefilter("always")
                dx = ev.f(xp.array([0]), xp.array([0.7]), 0.0)
            np.testing.assert_allclose(np.asarray(dx), [0.7])
            self.assertEqual(
                [w for w in caught if issubclass(w.category, FutureWarning)], []
            )
        x32 = jnp.array([0.0], dtype=jnp.float32)
        u32 = jnp.array([0.7], dtype=jnp.float32)
        self.assertEqual(ev.f(x32, u32, 0.0).dtype, jnp.float32)
        x = jnp.array([0.0])
        self.assertEqual(ev.f(x, jnp.array([0.7]), 0.0).dtype, x.dtype)


class TestDiagramParamsContract(unittest.TestCase):
    """Nested params routing and the ``DiagramSystem.params`` live view."""

    def setUp(self):
        self.diag = _build_small_closed_loop()
        self.x = np.array([0.5])
        self.u = np.array([2.0])

    def test_params_setter_unknown_id_raises(self):
        with self.assertRaises(ValueError):
            self.diag.params = {"plnt": {"k": 3.0}}

    def test_non_mapping_params_raises_typeerror(self):
        message = r"Diagram params must be a mapping keyed by subsystem id .* got list"
        with self.assertRaisesRegex(TypeError, message):
            self.diag.f(self.x, self.u, 0.0, params=[1.0, 2.0])
        with self.assertRaisesRegex(TypeError, message):
            self.diag.subsystem_params([1.0, 2.0], "plant")


class TestNumpyDiagramParametricTier(unittest.TestCase):
    """The diagram evaluator's ``f`` / ``outputs`` with nested params."""

    def setUp(self):
        self.diag = _build_closed_loop_with_external_output()
        self.evaluator = compile(self.diag, backend="numpy")
        self.x = np.array([0.5])
        self.u = np.array([2.0])

    def test_a_missing_block_raises(self):
        with self.assertRaises(ValueError):
            self.evaluator.f(self.x, self.u, 0.0, {"plant": {"k": 3.0}})


class TestEvaluatorApi(unittest.TestCase):
    def test_dynamic_evaluator_h_is_the_y_port(self):
        ev = compile(Integrator())
        x = np.array([0.7])
        np.testing.assert_allclose(ev.h(x), ev.outputs(x, ev.nominal_input)["y"])
        self.assertFalse(hasattr(ev, "h_p"))


def test_a_mathematical_program_without_a_start_has_none():

    def J(z: np.ndarray):
        return z @ z

    program = MathematicalProgram(n_z=2, J=J, metadata={"source": "test"})
    assert program.backend == "numpy"
    assert program.n_z == 2
    assert program.z0 is None
    assert program.metadata == {"source": "test"}
    with pytest.raises(ValueError, match=r"z0 must have shape \(2,\)"):
        MathematicalProgram(n_z=2, J=J, z0=np.zeros(3))


def test_mathematical_program_validates_bounds_order():
    with pytest.raises(ValueError, match="lower bounds must be less"):
        MathematicalProgram(
            n_z=1, J=lambda z: z[0] * z[0], lower=np.array([2.0]), upper=np.array([1.0])
        )


class TestEquationShapeValidation(unittest.TestCase):
    """S02: wrong-shape f / h fail loudly at compile on both backends."""

    def _bad_f(self):
        class BadF(DynamicSystem):
            def __init__(self):
                super().__init__(state_dim=2, input_dim=1, output_dim=2)

            def f(self, x, u, t=0, params=None):
                return np.array([x[1]])  # (1,) instead of (2,)

        return BadF()

    def test_wrong_f_shape_inside_a_diagram(self):
        from minilink.blocks.sources import Step

        with self.assertRaises(ValueError):
            (Step() >> self._bad_f()).compile(backend="numpy")


@pytest.mark.jax
class TestRolloutBatch(unittest.TestCase):
    """rollout_batch equals a loop of single rollouts for x0, input, and params families."""

    def setUp(self):
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        self.sys = Pendulum()
        self.ev = self.sys.compile(backend="jax")
        self.rng = np.random.default_rng(0)
        self.x0s = self.rng.standard_normal((4, 2))
        self.dt = 0.02
        self.n_steps = 15
        self.u_nominal = np.tile(self.sys.u_nominal, (self.n_steps, 1))

    def test_shape_errors(self):
        with self.assertRaises(ValueError):
            self.ev.rollout_batch(self.x0s, dt=self.dt)
        with self.assertRaises(ValueError):
            self.ev.rollout_batch(self.x0s[:, :1], n_steps=3, dt=self.dt)
        with self.assertRaises(ValueError):
            self.ev.rollout_batch(self.x0s, np.zeros((3, 5, 1)), dt=self.dt)


# The step model: one step body and one rollout body per backend


def nested_and_flat_outer_loops():
    """A PID loop nested under an outer gain law, and the same blocks wired flat."""
    from minilink.blocks.routing import Gain
    from minilink.control.siso import PID
    from minilink.dynamics.catalog.mass_spring_damper.linear import SingleMass

    pid = PID(Kp=5.0, Ki=2.0, Kd=1.0, ports="reference")
    mass = SingleMass()
    outer = Gain([-0.5])

    inner = DiagramSystem()
    inner.add_subsystem(pid, "controller")
    inner.add_subsystem(mass, "plant")
    inner.add_input_port("r")
    inner.connect("input", "r", "controller", "r")
    inner.connect("plant", "y", "controller", "y")
    inner.connect("controller", "u", "plant", "u")
    inner.connect_new_output_port("plant", "y", "y")

    nested = DiagramSystem()
    nested.add_subsystem(outer, "outer")
    nested.add_subsystem(inner, "inner")
    nested.connect("inner", "y", "outer", "u")
    nested.connect("outer", "y", "inner", "r")

    flat = DiagramSystem()
    flat.add_subsystem(outer, "outer")
    flat.add_subsystem(pid, "controller")
    flat.add_subsystem(mass, "plant")
    flat.connect("plant", "y", "outer", "u")
    flat.connect("outer", "y", "controller", "r")
    flat.connect("plant", "y", "controller", "y")
    flat.connect("controller", "u", "plant", "u")

    mass.x0 = np.array([1.0, 0.0])  # a diagram rebuilds its x0 from its blocks' x0
    return nested, flat


class TestCompileFlatten(unittest.TestCase):
    """A flattened diagram compiles to the nested reference dynamics."""

    def test_flatten_jacobian_wire_ids(self):
        nested, _flat = nested_and_flat_outer_loops()
        ev = compile(flatten_diagram(nested)[0])
        x = np.array([0.3, -0.2, 0.5, 0.1])
        u = np.zeros(0)
        jac = ev.jacobian("f", "inner__controller:u", x, u, 0.0, None)
        self.assertEqual(jac.shape[0], nested.n)


# Wiring mistakes fail at wiring time


def test_compile_probes_a_custom_port_function_for_an_undeclared_input():
    from minilink.core.system import System

    class Doubler(System):
        def __init__(self, dependencies):
            super().__init__(0)
            self.add_input_port("u", dim=1)
            self.add_output_port(
                "y", dim=1, function=self.doubled, dependencies=dependencies
            )

        def doubled(self, x, u, t=0.0, params=None):
            return 2.0 * u

    # A port added with its own function is probed like the shortcut's h
    with pytest.raises(
        ValueError, match="output 'y' of 'Doubler' moves with input 'u'"
    ):
        compile(Doubler(dependencies=()))
    compile(Doubler(dependencies=("u",)))


def test_verbose_compile_reads_its_steps_in_order_on_every_path(capsys):
    """compile(verbose=True) names its steps in the order it runs them, and closes with Done on every backend."""
    from minilink.core.compile.compiler import compile
    from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

    backends = ("numpy", "jax")
    loop = P(2.0) @ Pendulum()
    for backend in backends:
        if backend == "jax":
            pytest.importorskip("jax")
        compile(Pendulum(), backend=backend, verbose=True)
        leaf = capsys.readouterr().out.splitlines()
        assert leaf[-1].startswith("[compile] Done.")

        compile(flatten_diagram(loop)[0], backend=backend, verbose=True)
        lines = capsys.readouterr().out.splitlines()
        steps = [line.split("...")[0] for line in lines]
        expected = [
            "[compile] Checking for algebraic loops",
            "[compile] Building execution plan (6 ports, 1 states)",
        ]
        if backend == "jax":
            expected.append("[compile] Checking JAX compatibility of 4 subsystems")
        assert steps[:-1] == expected
        assert lines[-1].startswith("[compile] Done.")


@pytest.mark.parametrize(
    "backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)]
)
def test_a_running_cost_integrates_the_plants_cost_from_zero(backend):
    """rollout(running_cost=g) returns (x, C), C_0 = 0, the states the plain run's (to the last bit of the traced run on JAX); one Euler step of a leaf is dt g(x0, u0)."""
    if backend == "jax":
        pytest.importorskip("jax")
    from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

    def g(x, u, t):
        return x @ x + u @ u

    loop = P(2.0) @ Pendulum()
    ev = loop.compile(backend=backend)
    x0 = np.array([0.4, -0.1])[: ev.n]
    xs, C = ev.rollout(x0, None, 0.0, 0.01, n_steps=20, running_cost=g)

    assert float(C[0]) == 0.0 and np.all(np.diff(np.asarray(C)) > 0.0)
    plain = ev.rollout(x0, None, 0.0, 0.01, n_steps=20)
    np.testing.assert_allclose(xs, plain, rtol=1e-14, atol=1e-15)

    leaf = Pendulum().compile(backend=backend)
    x0, u = np.array([0.4, -0.1]), np.array([0.3])
    _, C = leaf.rollout(x0, u[None, :], 0.0, 0.01, solver="euler", running_cost=g)
    np.testing.assert_allclose(C, [0.0, 0.01 * g(x0, u, 0.0)], rtol=1e-12)
