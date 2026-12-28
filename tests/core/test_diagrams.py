"""Diagrams: wiring, loops, roles, topology, flattening."""

from __future__ import annotations

import unittest

import numpy as np
import pytest

from minilink import (
    PID,
    DoubleIntegrator,
    Integrator,
    P,
    Pendulum,
    Step,
    StepSystem,
    TransferFunction,
    feedback,
)
from minilink.analysis import linearize
from minilink.analysis.linear import poles
from minilink.blocks.routing import Gain
from minilink.blocks.step import UnitDelay
from minilink.control import StateFeedback
from minilink.core.assembly import flatten_diagram
from minilink.core.backends import array_module
from minilink.core.compile.compiler import compile
from minilink.core.diagram import DiagramSystem
from minilink.core.discrete.sampled_diagram import SampledDiagramSystem
from minilink.core.system import DynamicSystem
from minilink.dynamics.abstraction.state_space import (
    LinearizedStepSystem,
)
from minilink.graphical.diagrams import (
    build_diagram_topology,
    export_diagram_topology,
    get_system_block_html,
    plot_diagram,
)
from minilink.simulation.simulator import Simulator


class TestDiagrams(unittest.TestCase):
    def test_a_port_name_with_markup_characters_is_escaped(self):
        block = Gain(np.eye(1))
        block.add_output_port("a<b", function=lambda x, u, t, params: u, dim=1)
        html = get_system_block_html(block, "gain")
        self.assertIn(">a&lt;b</TD>", html)

    def test_plot_diagram_without_graphviz_warns_once_and_skips(self):
        import sys
        from unittest import mock

        # Diagrams are optional: a missing graphviz wrapper skips the figure.
        with mock.patch.dict(sys.modules, {"graphviz": None}):
            with pytest.warns(UserWarning, match="pip install graphviz") as record:
                result = plot_diagram(self._make_diagram(), show=False)
        self.assertIsNone(result.figure)
        self.assertEqual(len(record), 1)

    def test_topology_builder_contains_ports_and_edges(self):
        topology = build_diagram_topology(self._make_diagram())
        node_ids = [node.id for node in topology.nodes]
        self.assertEqual(node_ids, ["input", "controller", "plant", "output"])
        edges = [
            (edge.source_node, edge.source_port, edge.target_node, edge.target_port)
            for edge in topology.edges
        ]
        self.assertIn(("input", "r", "controller", "r"), edges)
        self.assertIn(("controller", "u", "plant", "u"), edges)
        self.assertIn(("plant", "y", "output", "y_meas"), edges)

    def test_a_backend_is_a_name_or_an_object_with_an_export_method(self):
        diagram = self._make_diagram()
        for backend in (3, object()):
            with self.subTest(backend=backend):
                with self.assertRaisesRegex(TypeError, "'graphviz' or an exporter"):
                    export_diagram_topology(diagram, backend=backend)

        class NodeLister:
            def export(self, topology):
                return [node.id for node in topology.nodes]

        nodes = export_diagram_topology(diagram, backend=NodeLister())
        self.assertEqual(nodes, ["input", "controller", "plant", "output"])

    @staticmethod
    def _make_diagram():
        diagram = DiagramSystem()
        diagram.add_subsystem(P(ports="reference"), "controller")
        diagram.add_subsystem(Integrator(), "plant")
        diagram.add_input_port("r")
        diagram.connect("input", "r", "controller", "r")
        diagram.connect("plant", "y", "controller", "y")
        diagram.connect("controller", "u", "plant", "u")
        diagram.connect_new_output_port("plant", "y", "y_meas")
        return diagram


def _build_nested_speed_loop():
    """A speed loop whose controller is a nested diagram, itself holding a limiter diagram."""
    from minilink.blocks import Gain, LowPassFilter, Saturation, Step, Sum
    from minilink.control import PI

    limiter = DiagramSystem()
    limiter.name = "Limiter"
    limiter.add_subsystem(Gain([2.0]), "scale")
    limiter.add_subsystem(Saturation(), "sat")
    limiter.add_input_port("u")
    limiter.connect("input", "u", "scale", "u")
    limiter.connect("scale", "y", "sat", "u")
    limiter.connect_new_output_port("sat", "y", "y")

    controller = DiagramSystem()
    controller.name = "Controller"
    controller.add_subsystem(LowPassFilter(), "lpf")
    controller.add_subsystem(PI(ports="reference"), "pi")
    controller.add_subsystem(Gain([0.5]), "ff")
    controller.add_subsystem(Sum(signs=(1.0, 1.0)), "sum")
    controller.add_subsystem(limiter, "limiter")
    controller.add_input_port("r")
    controller.add_input_port("y")
    controller.add_input_port("spare")
    controller.connect("input", "r", "pi", "r")
    controller.connect("input", "r", "ff", "u")
    controller.connect("input", "y", "lpf", "u")
    controller.connect("lpf", "y", "pi", "y")
    controller.connect("pi", "u", "sum", "in0")
    controller.connect("ff", "y", "sum", "in1")
    controller.connect("sum", "y", "limiter", "u")
    controller.connect_new_output_port("limiter", "y", "u")
    controller.connect_new_output_port("pi", "u", "u_raw")

    loop = DiagramSystem()
    loop.add_subsystem(Step(), "ref")
    loop.add_subsystem(controller, "controller")
    loop.add_subsystem(Integrator(), "plant")
    loop.connect("ref", "y", "controller", "r")
    loop.connect("plant", "y", "controller", "y")
    loop.connect("controller", "u", "plant", "u")
    loop.connect_new_output_port("plant", "y", "speed")
    return loop


def _edge_tuples(topology):
    return [
        (edge.source_node, edge.source_port, edge.target_node, edge.target_port)
        for edge in topology.edges
    ]


class TestNestedDiagramPlot(unittest.TestCase):
    def test_the_expanded_edges_cross_the_boundaries(self):
        edges = _edge_tuples(
            build_diagram_topology(_build_nested_speed_loop(), expand=True)
        )
        # One boundary input feeds two inner blocks; two boundaries before the plant.
        for edge in (
            ("ref", "y", "controller__pi", "r"),
            ("ref", "y", "controller__ff", "u"),
            ("controller__sum", "y", "controller__limiter__scale", "u"),
            ("controller__limiter__sat", "y", "plant", "u"),
        ):
            self.assertIn(edge, edges)

    def test_boundary_port_unconnected_outside_draws_no_edge(self):
        loop = _build_nested_speed_loop()
        loop.connections["controller"]["y"] = None
        topology = build_diagram_topology(loop, expand=True)
        edges = _edge_tuples(topology)
        self.assertNotIn(("plant", "y", "controller__lpf", "u"), edges)
        self.assertFalse(
            [edge for edge in edges if edge[2:] == ("controller__lpf", "u")]
        )
        # The unused boundary output and the unwired boundary input leave no trace.
        self.assertFalse([edge for edge in edges if "u_raw" in edge or "spare" in edge])


def _build_closed_loop():
    diagram = DiagramSystem()
    diagram.add_subsystem(P(2.5, ports="reference"), "controller")
    diagram.add_subsystem(Integrator(), "plant")
    diagram.add_input_port("r")
    diagram.connect("input", "r", "controller", "r")
    diagram.connect("plant", "y", "controller", "y")
    diagram.connect("controller", "u", "plant", "u")
    return diagram


class TestWiringMixin(unittest.TestCase):
    def test_connect_dimension_mismatch_raises(self):
        diagram = DiagramSystem()
        diagram.add_subsystem(P(ports="reference"), "controller")
        diagram.add_input_port("r", dim=2)
        with self.assertRaises(ValueError) as ctx:
            diagram.connect("input", "r", "controller", "r")
        self.assertIn("dimension mismatch", str(ctx.exception).lower())

    def test_boundary_output_feedthrough_is_derived_from_wiring(self):
        diagram = _build_closed_loop()
        diagram.connect_new_output_port("plant", "y", "y_meas")
        diagram.connect_new_output_port("controller", "u", "u_meas")
        diagram.connect_new_output_port("controller", "u", "u_all", dependencies="all")
        self.assertEqual(diagram.outputs["y_meas"].dependencies, ())
        self.assertEqual(diagram.outputs["u_meas"].dependencies, ("r",))
        self.assertEqual(diagram.outputs["u_all"].dependencies, "all")

    def test_a_block_is_found_by_its_id_alone_when_one_carries_it(self):
        from minilink.core.discrete.sampled_diagram import SampledDiagramSystem

        def group(**blocks):
            diagram = DiagramSystem()
            for sys_id, block in blocks.items():
                diagram.add_subsystem(block, sys_id)
            return diagram

        # Two levels down, the middle one on a clock
        law, filter_a, filter_b = Integrator(), Integrator(), Integrator()
        controller = group(inner=group(law=law, filter=filter_a), filter=filter_b)
        loop = SampledDiagramSystem()
        loop.add_subsystem(controller % 0.1, "controller")
        loop.add_subsystem(Integrator(), "plant")

        self.assertIs(loop.of("law"), law)
        self.assertIs(loop.of("controller/inner/law"), law)
        self.assertIs(loop.of("controller/filter"), filter_b)
        with self.assertRaisesRegex(ValueError, "2 blocks are named 'filter'"):
            loop.of("filter")
        with self.assertRaisesRegex(ValueError, "no block 'motor'"):
            loop.of("motor")
        with self.assertRaisesRegex(ValueError, "not a diagram"):
            loop.of("plant/law")
        # A block of the diagram's own level comes before a deeper one of its id
        self.assertIs(controller.of("filter"), filter_b)

    def test_a_block_selector_refuses_an_unknown_id(self):
        diagram = _build_closed_loop()
        traj = diagram.compute_trajectory(tf=0.1, dt=0.05, verbose=False)
        with self.assertRaises(ValueError):
            traj.of("motor")
        with self.assertRaises(ValueError):
            diagram.subsystem_id(Integrator())
        with self.assertRaises(ValueError):
            diagram.of("motor")


class _Counter(StepSystem):
    def __init__(self):
        super().__init__(state_dim=1)


class TestSimBoundaries(unittest.TestCase):
    def test_static_leaf_rejects_simulator(self):
        gain = Gain(K=1.0, dim=1)
        with self.assertRaises(TypeError):
            Simulator(gain, t0=0, tf=1, n_samples=3)


class TestSubsystemEvolutionKind(unittest.TestCase):
    """A flow diagram holds continuous and static blocks, never a step block."""

    def test_flow_diagram_rejects_a_step_system(self):
        diagram = DiagramSystem()
        diagram.add_subsystem(Integrator(), "plant")
        with self.assertRaises(TypeError) as ctx:
            diagram.add_subsystem(_Counter(), "counter")
        self.assertIn("block % dt @ plant", str(ctx.exception))
        self.assertEqual(list(diagram.subsystems), ["plant"])
        self.assertEqual(diagram.n, 1)


class TestFeedbackMissingPortMessage(unittest.TestCase):
    """S04: a plant without a 'y' port gets a message that names the fix."""

    def test_missing_plant_output_port_message(self):
        from minilink.control.siso import P
        from minilink.core.system import DynamicSystem

        class NoOutput(DynamicSystem):
            def __init__(self):
                super().__init__(state_dim=2, input_dim=1, expose_state=True)

            def f(self, x, u, t=0, params=None):
                return np.array([x[1], u[0] - x[0]])

        with self.assertRaises(ValueError) as ctx:
            P(ports="reference") @ NoOutput()
        message = str(ctx.exception)
        self.assertIn("has no 'y' output port", message)
        self.assertIn("output_dim=", message)
        self.assertNotIn("dim None", message)


def test_a_selective_reconstruction_evaluates_only_what_the_port_reads():
    from minilink import PID, Pendulum

    plant = Pendulum()
    loop = PID(Kp=8.0, Ki=1.0, Kd=2.0) @ plant
    traj = loop.compute_trajectory(tf=0.2, verbose=False)
    calls = []
    port = loop.subsystems["controller"].outputs["u"]
    original = port.compute

    def counting(*args, **kwargs):
        calls.append(1)
        return original(*args, **kwargs)

    port.compute = counting
    loop.reconstruct_internal_signals(traj, ports=["plant:y"])
    assert calls == []  # the plant's output reads its state, not the controller
    with pytest.raises(KeyError, match="no signal"):
        loop.reconstruct_internal_signals(traj, ports=["controller:nope"])


def test_a_nested_blocks_signal_is_recorded_by_its_path():
    from minilink import PID, Pendulum

    inner = PID(Kp=10.0, Kd=1.0) @ Pendulum()
    outer = PID(Kp=1.0) @ inner
    traj = outer.compute_trajectory(tf=0.5, dt=0.01, record=("plant/plant:u",))

    # The input recorded under the role's path, equal to the inner loop's own read-back
    run = traj.of("plant/plant")
    assert run.u.shape == (1, traj.n_samples)
    expected = inner.reconstruct_internal_signals(
        _inner_run(outer, traj), ports=("plant:u",)
    ).signal("plant:u")
    np.testing.assert_allclose(run.u, expected, atol=1e-12)


def _inner_run(outer, traj):
    return outer.rebuilt_trajectory("plant", traj)


class _TwoInTwoOut(DynamicSystem):
    """dx = -x + u, y = x on two channels."""

    def __init__(self):
        super().__init__(state_dim=2, input_dim=2, output_dim=2)

    def f(self, x, u, t=0, params=None):
        return -x + u


class _TwoInThreeOut(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=3, input_dim=2, output_dim=3)

    def f(self, x, u, t=0, params=None):
        return -x + np.array([u[0], u[1], u[0] + u[1]])


def _poles(diagram):
    return np.sort_complex(np.linalg.eigvals(diagram.jacobian("f", "x")))


def _damped_pendulum():
    plant = Pendulum()
    plant.params["d"] = 0.5
    return plant


class TestJunction(unittest.TestCase):
    def test_closed_loop_poles_are_the_roots_of_one_plus_L(self):
        C, G = PID(Kp=20.0, Ki=5.0, Kd=2.0, tau=0.05), _damped_pendulum()
        L = C >> G
        T = C @ G
        loop_tf = L.transfer_function()  # L(s) of the wired diagram
        roots = np.roots(np.polyadd(loop_tf.denominator, loop_tf.numerator))
        np.testing.assert_allclose(_poles(T), np.sort_complex(roots), atol=1e-6)
        np.testing.assert_allclose(_poles(T), _poles(feedback(L)), atol=1e-9)

    def test_sign_and_plant_alone(self):
        T = feedback(_damped_pendulum(), sign=+1.0)
        np.testing.assert_allclose(T.subsystems["sum"].signs, [1.0, 1.0])
        T = feedback(_damped_pendulum())
        self.assertEqual(list(T.subsystems), ["plant", "demux", "error"])

    def test_mismatches_are_refused_with_guidance(self):
        with self.assertRaisesRegex(ValueError, "Cannot close the loop"):
            feedback(_TwoInThreeOut())
        with self.assertRaisesRegex(ValueError, "selects one component"):
            feedback(_TwoInTwoOut(), of=("y", 0))
        with self.assertRaisesRegex(ValueError, "of index must be in"):
            feedback(_damped_pendulum(), of=("y", 5))


class TestSeriesRule(unittest.TestCase):
    """``A >> B`` connects one output to one input by a fixed rule on the edges."""

    def test_feedback_closes_on_the_command_input_or_refuses(self):
        T = feedback(PID() >> Integrator())
        self.assertEqual(T.connections["PID"]["e"], ("error", "e"))
        with self.assertRaisesRegex(ValueError, "measurement on 'y' \\(on its edge\\)"):
            feedback(P(ports="reference") >> Integrator())
        from minilink import DiagramSystem

        two_outputs = DiagramSystem()
        two_outputs.add_subsystem(Pendulum(), "plant")
        two_outputs.add_input_port("u", dim=1)
        two_outputs.connect("input", "u", "plant", "u")
        two_outputs.connect_new_output_port("plant", "y", "angles")
        two_outputs.connect_new_output_port("plant", "x", "state")
        with self.assertRaisesRegex(ValueError, "Cannot choose what comes back"):
            feedback(two_outputs)


class TestLoopNames(unittest.TestCase):
    """``@`` names ``controller`` and ``plant``; the other operators keep the blocks' names."""

    def test_two_loops_cannot_sit_side_by_side(self):
        loop = P(ports="reference") @ Integrator()
        other = P(ports="reference") @ Integrator()
        for build in (lambda: loop + other, lambda: loop >> other):
            with self.assertRaisesRegex(ValueError, "already has a 'controller'"):
                build()


class TestPortLayouts(unittest.TestCase):
    def test_pid_layouts_share_one_law(self):
        plant = Integrator()
        poles_error = _poles(PID(Kp=4.0, Ki=1.0, Kd=0.5, tau=0.1) @ plant)
        poles_reference = _poles(
            PID(Kp=4.0, Ki=1.0, Kd=0.5, tau=0.1, ports="reference") @ plant
        )
        np.testing.assert_allclose(poles_error, poles_reference, atol=1e-9)
        pid = PID(Kp=2.0, Ki=1.0, Kd=0.0, ports="reference")
        self.assertEqual(list(pid.inputs), ["r", "y"])
        np.testing.assert_allclose(pid.ctl(np.zeros(2), np.array([1.0, 0.25])), [1.5])
        pid = PID(Kp=2.0, Ki=1.0, Kd=0.0)
        np.testing.assert_allclose(pid.ctl(np.zeros(2), np.array([0.75])), [1.5])
        with self.assertRaises(ValueError):
            PID(ports="both")


class TestLoopInputs(unittest.TestCase):
    """``closed_loop(reference=, disturbance=, noise=)``: the loop inputs ``r``, ``d``, ``n``."""

    def setUp(self):
        self.H = TransferFunction([1.0], [1.0, 3.0, 2.0])

    def test_a_plant_that_declares_d_and_n_owns_them(self):
        from minilink import NoisyPendulum, WhiteNoise, lqg
        from minilink.core.closed_loop import closed_loop

        plant = NoisyPendulum()
        box = lqg(plant, np.eye(2), np.eye(1), 1e-2 * np.eye(2), 1e-3 * np.eye(2))
        loop = closed_loop(box, plant, disturbance=True, noise=True)
        self.assertEqual(list(loop.inputs), ["r", "d", "n"])
        self.assertEqual(list(loop.subsystems), ["controller", "plant"])
        self.assertEqual(loop.connections["plant"]["d"], ("input", "d"))
        self.assertEqual(loop.connections["plant"]["n"], ("input", "n"))
        self.assertEqual(list(loop.inputs["d"].labels), ["disturbance"])
        self.assertEqual(list(loop.inputs["d"].units), ["Nm"])

        sources = closed_loop(
            box,
            plant,
            disturbance=WhiteNoise(1, psd=1e-2, seed=1),
            noise=WhiteNoise(1, psd=1e-4, seed=2),
        )
        self.assertEqual(list(sources.inputs), ["r"])
        self.assertEqual(sources.connections["plant"]["d"], ("disturbance", "y"))
        self.assertEqual(sources.connections["plant"]["n"], ("noise", "y"))

    def test_a_loop_input_is_a_flag_or_a_source(self):
        from minilink.blocks.routing import Gain
        from minilink.core.closed_loop import closed_loop

        with self.assertRaisesRegex(TypeError, "source block"):
            closed_loop(PID(4.0, 2.0, 0.5), self.H, disturbance=0.1)
        reads_x_alone = Gain(np.array([[1.0, 2.0]])).rename_ports(u="x", y="u")
        plant = DoubleIntegrator()
        plant.add_output_port("x", dim=2)
        with self.assertRaisesRegex(ValueError, "reads no reference"):
            closed_loop(reads_x_alone, plant, reference=Step())
        loop = closed_loop(PID(4.0, 2.0, 0.5), self.H, disturbance=True)
        with self.assertRaisesRegex(ValueError, r"closed_loop\(\.\.\., reference="):
            Step() >> loop


class DiscreteLowPass(StepSystem):
    """``z_{k+1} = α z_k + (1 − α) u_k``, ``y = z``: a tick law."""

    def __init__(self, alpha=0.6):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())
        self.params = {"alpha": float(alpha)}

    def step(self, x, u, k=0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)
        alpha = params["alpha"]

        # z_{k+1} = α z_k + (1 − α) u_k
        z_next = xp.array([alpha * x[0] + (1.0 - alpha) * u[0]])

        return z_next

    def h(self, x, u, k=0, params=None):
        return x


def pendulum():
    plant = Pendulum()
    plant.x0 = np.array([0.3, 0.0])
    return plant


def pid():
    return PID(Kp=8.0, Ki=1.0, Kd=2.0)


# The pipelines, as the user writes them


def test_a_pure_step_chain_rolls_out_and_linearizes_in_z_per_tick():
    chain = UnitDelay() >> DiscreteLowPass(0.5)
    run = chain.compute_rollout(5, u=np.ones(1))
    np.testing.assert_allclose(run.t, np.arange(6))
    model = linearize(chain)
    assert isinstance(model, LinearizedStepSystem) and "per tick" in str(model)
    np.testing.assert_allclose(np.sort(np.abs(poles(model.A()))), [0.0, 0.5])


def test_the_sampled_loop_runs_its_ticks_and_its_dense_run():
    loop = (pid() % 0.01) @ pendulum()
    ticks = loop.compute_rollout(20, dt=0.002)
    dense = loop.compute_trajectory(tf=0.2, dt=0.002, record=["controller:u"])
    np.testing.assert_array_equal(dense.x[:, ::5], ticks.x)
    assert dense.has_signal("controller:u") and "plant" in dense.roles

    # A ticks run records the plant's input and its role too
    assert ticks.has_signal("plant:u") and "plant" in ticks.roles
    euler = loop.compute_trajectory(tf=0.2, dt=0.002, solver="euler")
    assert not np.array_equal(euler.x, dense.x)


# The refusals, each with its message


def test_two_continuous_systems_in_one_sampled_diagram_are_refused():
    both = SampledDiagramSystem()
    both.add_subsystem((P(1.0) % 0.01) @ Integrator(), "a")
    both.add_subsystem((P(1.0) % 0.01) @ Integrator(), "b")
    with pytest.raises(ValueError, match="compose them into one continuous system"):
        both.compile()


def test_the_step_knobs_on_a_loop_with_no_plant_are_refused():
    computer = (PID() % 0.01) >> (DiscreteLowPass() % 0.01)
    with pytest.raises(ValueError, match="no continuous plant"):
        computer.compute_trajectory(tf=0.1, u=np.ones(1), dt=0.001)


def _proportional_loop() -> DiagramSystem:
    """``r → P → integrator``, the integrator output fed back and exposed as ``y``."""
    from minilink import Integrator, P

    loop = DiagramSystem()
    loop.add_subsystem(P(2.0, ports="reference"), "controller")
    loop.add_subsystem(Integrator(), "plant")
    loop.add_input_port("r")
    loop.connect("input", "r", "controller", "r")
    loop.connect("plant", "y", "controller", "y")
    loop.connect("controller", "u", "plant", "u")
    loop.connect_new_output_port("plant", "y", "y")
    return loop


def _outer_feedback(block_id="gain") -> DiagramSystem:
    """A gain closing an outer loop around the nested ``loop`` box."""
    from minilink import Gain

    outer = DiagramSystem()
    outer.add_subsystem(Gain([-1.0]), block_id)
    outer.add_subsystem(_proportional_loop(), "loop")
    outer.connect("loop", "y", block_id, "u")
    outer.connect(block_id, "y", "loop", "r")
    return outer


def test_flatten_params_remap_follows_a_renamed_block():
    from minilink.core.assembly import remap_params_nested_to_flat

    # A top-level block already holds the name the nested plant would take
    outer = _outer_feedback(block_id="loop__plant")
    flat, id_map = flatten_diagram(outer)
    assert id_map["loop/plant"] == "loop__plant2"

    params = {**outer.params, "loop": {**outer.params["loop"]}}
    params["loop"]["controller"] = {
        **params["loop"]["controller"],
        "Kp": np.array([5.0]),
    }
    flat_params = remap_params_nested_to_flat(outer, params)
    assert set(flat_params) == set(flat.subsystems)

    x = np.array([0.7])
    u = np.zeros(0)
    ev = compile(flatten_diagram(outer)[0])
    np.testing.assert_allclose(
        ev.f(x, u, 0.0, params=flat_params), outer.f(x, u, 0.0, params=params)
    )


def test_a_resampled_loop_trajectory_keeps_its_plant():
    loop = StateFeedback(K=[[5.0, 1.0]]) @ Pendulum()
    traj = loop.compute_trajectory(tf=1.0, dt=0.1)
    plant = traj.resample(n_samples=5).of("plant")
    np.testing.assert_allclose(plant.x[:, -1], traj.x[:, -1])
