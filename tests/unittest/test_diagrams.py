import os
import shutil
import unittest
import pytest
from minilink.blocks.basic import Integrator
from minilink.control.siso import P
from minilink.core.diagram import DiagramSystem
from minilink.graphical.diagrams import (
    build_diagram_topology,
    export_diagram_topology,
    get_diagram,
    get_system_block_html,
    plot_diagram,
)


def require_dot():
    """Skip a test that renders a diagram without Graphviz: its Python package and its ``dot`` program."""
    pytest.importorskip("graphviz")
    if shutil.which("dot") is None:
        pytest.skip("the Graphviz program (dot) is not installed")


class TestDiagrams(unittest.TestCase):
    def test_system_block_html_includes_named_ports(self):
        html = get_system_block_html(P(ports="reference"), "controller")
        self.assertIn("P::controller", html)
        self.assertIn('PORT="in_r"', html)
        self.assertIn('PORT="out_u"', html)

    def test_a_port_name_with_markup_characters_is_escaped(self):
        block = Gain(np.eye(1))
        block.add_output_port("a<b", function=lambda x, u, t, params: u, dim=1)
        html = get_system_block_html(block, "gain")
        self.assertIn(">a&lt;b</TD>", html)

    def test_error_block_html_shows_plus_minus_e(self):
        from minilink.blocks.routing import Error

        html = get_system_block_html(Error(), "error")
        self.assertIn("Error::error", html)
        self.assertIn(">+<", html)
        self.assertIn(">-<", html)
        self.assertIn(">e<", html)
        self.assertIn('PORT="in_plus"', html)
        self.assertIn('PORT="in_minus"', html)
        self.assertIn('PORT="out_e"', html)

    def test_demux_block_html_shows_numpy_slices(self):
        from minilink.blocks.routing import Demux

        html = get_system_block_html(Demux(dims=(1, 1), port="y"), "demux")
        self.assertIn("Demux::demux", html)
        self.assertIn(">y[0]<", html)
        self.assertIn(">y[1]<", html)
        self.assertIn('PORT="in_y"', html)
        self.assertIn('PORT="out_y_0_"', html)
        self.assertIn('PORT="out_y_1_"', html)

    def test_system_diagram_contains_block_label(self):
        pytest.importorskip("graphviz")
        graph = get_diagram(Integrator())
        self.assertIsNotNone(graph)
        self.assertIn("Integrator", graph.source)
        self.assertIn('PORT="out_y"', graph.source)

    def test_diagram_graph_contains_subsystems_and_connections(self):
        pytest.importorskip("graphviz")
        diagram = self._make_diagram()
        graph = get_diagram(diagram)
        self.assertIsNotNone(graph)
        self.assertIn("controller", graph.source)
        self.assertIn("plant", graph.source)
        self.assertIn("input:out_r:e -> controller:in_r:w", graph.source)
        self.assertIn("output:in_y__meas:w", graph.source)

    def test_port_ids_stay_distinct_across_case_and_role(self):
        # Graphviz matches HTML PORT names case-insensitively: a block with an
        # input ``v`` and an output ``V`` needs two identifiers that differ
        # once folded, or the edge into ``v`` lands on the ``V`` cell.
        from minilink.graphical.diagrams.dot import graphviz_port_id

        block = Integrator()
        block.add_input_port("v")
        block.add_input_port("v_d")
        block.add_output_port("V")
        html = get_system_block_html(block, "arduino")
        self.assertIn('PORT="in_v"', html)
        self.assertIn('PORT="out__v"', html)
        self.assertIn('PORT="in_v__d"', html)
        self.assertNotIn('PORT="v"', html)
        self.assertNotIn('PORT="V"', html)

        folded = {
            graphviz_port_id("v", "in").lower(),
            graphviz_port_id("V", "in").lower(),
            graphviz_port_id("v", "out").lower(),
            graphviz_port_id("V", "out").lower(),
            graphviz_port_id("v_d", "in").lower(),
            graphviz_port_id("vD", "in").lower(),
        }
        self.assertEqual(len(folded), 6)
        with self.assertRaises(ValueError):
            graphviz_port_id("v", "left")

        pytest.importorskip("graphviz")
        inner, outer = self._make_case_diagrams()
        # the one-block view of the nested diagram: its own ``v`` / ``V`` cells
        source = get_diagram(outer, expand=False).source
        self.assertIn('PORT="in_v"', source)
        self.assertIn('PORT="out__v"', source)
        self.assertIn("racecar:out_y:e -> arduino:in_v:w", source)
        self.assertIn("racecar:out_y:e -> arduino:in_v__d:w", source)
        self.assertIn("arduino:out__v:e -> output:in__v__out:w", source)
        self.assertNotIn("arduino:v:w", source)
        self.assertNotIn("arduino:V:e", source)

        # The nested diagram's own ::Inputs / ::Outputs boundary nodes carry
        # the same role-prefixed identifiers.
        source = get_diagram(inner).source
        self.assertIn('PORT="out_v"', source)
        self.assertIn('PORT="out_v__d"', source)
        self.assertIn('PORT="in__v"', source)
        self.assertIn("input:out_v:e -> integ:in_u:w", source)
        self.assertIn("integ:out_y:e -> output:in__v:w", source)

    def test_plot_diagram_no_display_returns_a_record_of_the_graph(self):
        pytest.importorskip("graphviz")
        result = plot_diagram(Integrator(), show=False)
        self.assertEqual(result.renderer, "graphviz")
        self.assertIn("Integrator", result.figure.source)

    def test_a_window_opens_the_vector_pdf_in_the_viewer(self):
        require_dot()
        from unittest import mock

        from minilink.graphical.common import environment
        from minilink.graphical.common.environment import override_env
        from minilink.graphical.diagrams import dot as dot_module

        override_env("script")
        try:
            with (
                mock.patch.dict(os.environ, {"MINILINK_HEADLESS": ""}),
                mock.patch.object(environment, "has_display", return_value=True),
                mock.patch.object(dot_module, "open_in_viewer") as viewer,
            ):
                result = plot_diagram(Integrator(), show="window")
        finally:
            override_env(None)
        (path,) = viewer.call_args.args
        self.assertEqual(path.suffix, ".pdf")
        self.assertTrue(path.read_bytes().startswith(b"%PDF"))
        self.assertIn("Integrator", result.figure.source)

    def test_inline_plot_diagram_displays_once_at_the_call(self):
        """The diagram shows at the line that draws it, and the record displays nothing more."""
        from unittest import mock

        graphviz = pytest.importorskip("graphviz")
        pytest.importorskip("IPython")
        from minilink.graphical.common.environment import override_env

        override_env("jupyter")
        try:
            with (
                mock.patch.dict(os.environ, {"MINILINK_HEADLESS": ""}),
                mock.patch.object(graphviz.Digraph, "pipe", return_value=b"<svg/>"),
                mock.patch("IPython.display.display") as display,
            ):
                result = plot_diagram(Integrator(), show="inline")
        finally:
            override_env(None)
        display.assert_called_once()
        self.assertIsNone(result._ipython_display_())
        self.assertIn("Integrator", result.figure.source)

    def test_save_writes_the_format_of_the_extension(self):
        require_dot()
        import tempfile
        from pathlib import Path

        result = plot_diagram(Integrator(), show=False)
        with tempfile.TemporaryDirectory() as tmp:
            svg = result.save(Path(tmp) / "loop.svg")
            pdf = result.save(Path(tmp) / "loop")
            self.assertIn(b"<svg", svg.read_bytes())
            self.assertEqual(pdf.name, "loop.pdf")
            self.assertTrue(pdf.read_bytes().startswith(b"%PDF"))
            self.assertEqual(
                sorted(p.name for p in Path(tmp).iterdir()), ["loop.pdf", "loop.svg"]
            )

    def test_the_viewer_file_is_portable_and_named_by_its_source(self):
        pytest.importorskip("graphviz")
        from minilink.graphical.diagrams.dot import viewer_path_of

        first = get_diagram(Integrator())
        first.name = "Step >> PID @ Plant"
        path = viewer_path_of(first)
        self.assertRegex(path.name, r"^Step_PID_Plant-[0-9a-f]{8}\.pdf$")
        other = get_diagram(self._make_diagram())
        other.name = first.name
        self.assertNotEqual(viewer_path_of(other), path)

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

    def test_topology_abstract_boundary_collapses_external_nodes(self):
        topology = build_diagram_topology(self._make_diagram(), abstract_boundary=True)
        node_ids = [node.id for node in topology.nodes]
        self.assertEqual(node_ids, ["controller", "plant"])
        edges = [
            (edge.source_node, edge.source_port, edge.target_node, edge.target_port)
            for edge in topology.edges
        ]
        self.assertIn(("controller", "u", "plant", "u"), edges)
        self.assertNotIn(("input", "r", "controller", "r"), edges)
        inputs = {
            ref.diagram_port: (ref.node_id, ref.port_id)
            for ref in topology.boundary_inputs
        }
        outputs = {
            ref.diagram_port: (ref.node_id, ref.port_id)
            for ref in topology.boundary_outputs
        }
        self.assertEqual(inputs["r"], ("controller", "r"))
        self.assertEqual(outputs["y_meas"], ("plant", "y"))

    def test_exporters_refuse_keywords_they_do_not_take(self):
        diagram = self._make_diagram()
        pytest.importorskip("graphviz")
        with self.assertRaisesRegex(TypeError, "rank_dir"):
            export_diagram_topology(diagram, backend="graphviz", rank_dir="TB")
        graph = export_diagram_topology(
            diagram, backend="graphviz", rankdir="TB", engine="neato"
        )
        self.assertEqual(graph.engine, "neato")
        self.assertIn("rankdir=TB", graph.source)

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

    def test_print_system_is_a_short_summary(self):
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        text = str(Pendulum())
        self.assertIn("Pendulum, n=2", text)
        self.assertIn("inputs: u (1)", text)
        self.assertIn("outputs: y (", text)
        self.assertNotIn("0x", text)

    def test_print_diagram_lists_block_keys(self):
        text = str(self._make_diagram())
        self.assertIn("n=1", text)
        self.assertIn("inputs: r (1)", text)
        self.assertIn("outputs: y_meas (1)", text)
        self.assertIn("subsystems: controller, plant", text)

    @staticmethod
    def _make_case_diagrams():
        # A subsystem with an input ``v``, an output ``V`` and an input ``v_d``.
        inner = DiagramSystem()
        inner.add_subsystem(Integrator(), "integ")
        inner.add_input_port("v")
        inner.add_input_port("v_d")
        inner.connect("input", "v", "integ", "u")
        inner.connect_new_output_port("integ", "y", "V")

        outer = DiagramSystem()
        outer.add_subsystem(Integrator(), "racecar")
        outer.add_subsystem(inner, "arduino")
        outer.add_input_port("r")
        outer.connect("input", "r", "racecar", "u")
        outer.connect("racecar", "y", "arduino", "v")
        outer.connect("racecar", "y", "arduino", "v_d")
        outer.connect_new_output_port("arduino", "V", "V_out")
        return inner, outer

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


class TestSumSigns(unittest.TestCase):
    """A summing junction draws its signs beside the port ids it is wired by."""

    def test_the_topology_carries_the_signs(self):
        from minilink.blocks.routing import Error, Sum

        d = DiagramSystem()
        d.add_subsystem(Sum(signs=(1.0, -1.0, 2.5)), "sum")
        d.add_subsystem(Error(), "error")
        nodes = {node.id: node for node in build_diagram_topology(d).nodes}
        self.assertEqual(
            [port.text for port in nodes["sum"].inputs], ["+ in0", "- in1", "+2.5 in2"]
        )
        self.assertEqual([port.text for port in nodes["error"].inputs], ["+", "-"])

    def test_graphviz_draws_the_signs_and_keeps_the_port_ids(self):
        from minilink.blocks.routing import Sum

        d = DiagramSystem()
        d.add_subsystem(Sum(signs=(1.0, 1.0)), "sum")
        graph = get_diagram(d)
        if graph is None:
            self.skipTest("graphviz Python package not installed")
        self.assertIn(">+ in0</TD>", graph.source)
        self.assertIn('PORT="in_in0"', graph.source)


class TestNestedDiagramPlot(unittest.TestCase):
    def test_expanded_topology_is_the_flat_diagram(self):
        topology = build_diagram_topology(_build_nested_speed_loop(), expand=True)
        node_ids = [node.id for node in topology.nodes]
        self.assertEqual(
            node_ids,
            [
                "ref",
                "controller__lpf",
                "controller__pi",
                "controller__ff",
                "controller__sum",
                "controller__limiter__scale",
                "controller__limiter__sat",
                "plant",
                "output",
            ],
        )
        edges = _edge_tuples(topology)
        # A boundary input read by two inner blocks becomes two edges.
        self.assertIn(("ref", "y", "controller__pi", "r"), edges)
        self.assertIn(("ref", "y", "controller__ff", "u"), edges)
        self.assertIn(("plant", "y", "controller__lpf", "u"), edges)
        # Two boundaries are crossed between the saturation and the plant.
        self.assertIn(("controller__limiter__sat", "y", "plant", "u"), edges)
        self.assertIn(
            ("controller__sum", "y", "controller__limiter__scale", "u"), edges
        )
        self.assertIn(("controller__lpf", "y", "controller__pi", "y"), edges)
        # No edge ends on a nested diagram or on its boundary nodes.
        for source_node, _, target_node, _ in edges:
            self.assertIn(source_node, node_ids)
            self.assertIn(target_node, node_ids)

    def test_expanded_topology_clusters_follow_the_nesting(self):
        topology = build_diagram_topology(_build_nested_speed_loop(), expand=True)
        (controller,) = topology.clusters
        self.assertEqual(
            (controller.id, controller.name, controller.display_id),
            ("controller", "Controller", "controller"),
        )
        self.assertEqual(
            controller.node_ids,
            ("controller__lpf", "controller__pi", "controller__ff", "controller__sum"),
        )
        (limiter,) = controller.clusters
        self.assertEqual(limiter.id, "controller__limiter")
        self.assertEqual(limiter.display_id, "limiter")
        self.assertEqual(
            limiter.node_ids,
            ("controller__limiter__scale", "controller__limiter__sat"),
        )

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

    def test_expanded_graph_boxes_the_nested_diagrams(self):
        pytest.importorskip("graphviz")
        source = get_diagram(_build_nested_speed_loop()).source
        self.assertIn("subgraph cluster_controller {", source)
        self.assertIn("label=<<B>Controller::controller</B>>", source)
        self.assertIn("subgraph cluster_controller__limiter {", source)
        self.assertIn("label=<<B>Limiter::limiter</B>>", source)
        for node_id in ("lpf", "pi", "ff", "sum", "limiter__scale", "limiter__sat"):
            self.assertIn(f"controller__{node_id} [label=<", source)
        self.assertNotIn("controller [label=<", source)
        # Wires go from the outer ports straight to the inner block ports.
        self.assertRegex(source, r"ref:\w+:e -> controller__pi:\w+:w")
        self.assertRegex(source, r"ref:\w+:e -> controller__ff:\w+:w")
        self.assertRegex(source, r"plant:\w+:e -> controller__lpf:\w+:w")
        self.assertRegex(source, r"controller__limiter__sat:\w+:e -> plant:\w+:w")
        self.assertNotRegex(source, r"-> controller:")

    def test_collapsed_graph_draws_a_nested_diagram_as_one_block(self):
        pytest.importorskip("graphviz")
        loop = _build_nested_speed_loop()
        source = get_diagram(loop, expand=False).source
        self.assertNotIn("cluster", source)
        self.assertNotIn("controller__", source)
        self.assertIn("controller [label=<", source)
        self.assertIn("Controller::controller", source)
        self.assertRegex(source, r"ref:\w+:e -> controller:\w+:w")
        self.assertRegex(source, r"controller:\w+:e -> plant:\w+:w")
        self.assertEqual(
            source, loop.plot_diagram(show=False, expand=False).figure.source
        )
        topology = build_diagram_topology(loop)
        self.assertEqual(
            [node.id for node in topology.nodes],
            ["ref", "controller", "plant", "output"],
        )
        self.assertEqual(topology.clusters, ())

    def test_a_name_holding_markup_characters_is_drawn(self):
        require_dot()
        series = P(2.0) >> Integrator()
        self.assertIn(">>", series.name)
        loop = P(1.0) @ (series >> Integrator())
        for expand in (True, False):
            graph = get_diagram(loop, expand=expand)
            self.assertIn("&gt;&gt;", graph.source)
            self.assertIn(b"<svg", graph.pipe(format="svg"))

    def test_expand_nested_diagram_inside_sampled_system(self):
        pytest.importorskip("graphviz")
        inner = _build_closed_loop()
        inner.connect_new_output_port("plant", "y", "y")
        sampled = (P(1.0) % 0.1) @ inner
        source = get_diagram(sampled, expand=True).source
        self.assertIn("cluster_plant", source)
        self.assertIn("plant__controller", source)
        self.assertIn("plant__plant", source)


import numpy as np
from minilink.core.system import System
from minilink.core.wiring import WiredDiagramMixin, check_diagram_params
from minilink.core.topology import check_algebraic_loops, evaluation_order_of
from minilink.graphical.diagrams import build_diagram_topology


def _build_closed_loop():
    diagram = DiagramSystem()
    diagram.add_subsystem(P(2.5, ports="reference"), "controller")
    diagram.add_subsystem(Integrator(), "plant")
    diagram.add_input_port("r")
    diagram.connect("input", "r", "controller", "r")
    diagram.connect("plant", "y", "controller", "y")
    diagram.connect("controller", "u", "plant", "u")
    return diagram


def _nested_and_flat_outer_loops():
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


def _build_feedthrough_loop():

    class FeedthroughSystem(System):
        def __init__(self, name):
            super().__init__()
            self.name = name
            self.add_input_port("u")
            self.add_output_port("y", function=self.h, dependencies=("u",))

        def h(self, x, u, t=0, params=None):
            return u * 2

    diagram = DiagramSystem()
    diagram.add_subsystem(FeedthroughSystem("A"), "A")
    diagram.add_subsystem(FeedthroughSystem("B"), "B")
    diagram.add_subsystem(FeedthroughSystem("C"), "C")
    diagram.connect("A", "y", "B", "u")
    diagram.connect("B", "y", "C", "u")
    diagram.connect("C", "y", "A", "u")
    return diagram


class TestWiringMixin(unittest.TestCase):
    def test_diagram_inherits_mixin(self):
        diagram = DiagramSystem()
        self.assertIsInstance(diagram, WiredDiagramMixin)

    def test_topology_parity(self):
        diagram = _build_closed_loop()
        diagram.connect_new_output_port("plant", "y", "y_meas")
        topology = build_diagram_topology(diagram)
        node_ids = [node.id for node in topology.nodes]
        self.assertEqual(node_ids, ["input", "controller", "plant", "output"])
        edges = [
            (edge.source_node, edge.source_port, edge.target_node, edge.target_port)
            for edge in topology.edges
        ]
        self.assertIn(("input", "r", "controller", "r"), edges)
        self.assertIn(("controller", "u", "plant", "u"), edges)
        self.assertIn(("plant", "y", "output", "y_meas"), edges)

    def test_connect_dimension_mismatch_raises(self):
        diagram = DiagramSystem()
        diagram.add_subsystem(P(ports="reference"), "controller")
        diagram.add_input_port("r", dim=2)
        with self.assertRaises(ValueError) as ctx:
            diagram.connect("input", "r", "controller", "r")
        self.assertIn("dimension mismatch", str(ctx.exception).lower())

    def test_gather_chain_matches_ports(self):
        diagram = _build_closed_loop()
        x = np.array([0.25])
        u = np.array([1.0])
        t = 0.5
        plant_y = diagram.compute_subsystem_output_port(x, u, t, "plant", "y")
        ctl_u = diagram.compute_subsystem_output_port(x, u, t, "controller", "u")
        np.testing.assert_allclose(plant_y, np.array([0.25]))
        np.testing.assert_allclose(ctl_u, np.array([2.5 * (1.0 - 0.25)]))
        local_u = diagram.get_local_input(x, u, t, "controller")
        self.assertEqual(local_u.shape, (2,))

    def test_loop_free_diagram_passes_the_check_and_has_an_order(self):
        diagram = _build_closed_loop()
        self.assertIsNone(diagram.check_algebraic_loops())
        self.assertIsNone(check_algebraic_loops(diagram))
        order = evaluation_order_of(diagram)
        self.assertGreaterEqual(len(order), 1)

    def test_check_algebraic_loops_detects_cycle(self):
        diagram = _build_feedthrough_loop()
        for call in (
            diagram.check_algebraic_loops,
            lambda: evaluation_order_of(diagram),
        ):
            with self.assertRaises(RuntimeError) as ctx:
                call()
            self.assertIn("Algebraic loop detected", str(ctx.exception))

    def test_state_index_after_multi_subsystem_add(self):
        diagram = _build_closed_loop()
        self.assertEqual(diagram.n, 1)
        self.assertEqual(diagram.state_index["controller"], (0, 0))
        self.assertEqual(diagram.state_index["plant"], (0, 1))

    def test_check_diagram_params_unknown_sys_id(self):
        diagram = _build_closed_loop()
        with self.assertRaises(ValueError) as ctx:
            check_diagram_params({"unknown": {"Kp": 1.0}}, diagram.subsystems)
        self.assertIn("Unknown subsystem ids", str(ctx.exception))

    def test_params_setter_unknown_sys_id(self):
        diagram = _build_closed_loop()
        with self.assertRaises(ValueError):
            diagram.params = {"typo": {"Kp": 1.0}}

    def test_tf_and_geometry_route_params_to_each_block(self):
        """A diagram's frames and geometry read each block's params, as its f does."""

        class Arm(DynamicSystem):
            def __init__(self):
                super().__init__(1)
                self.params = {"l": 1.0}

            def f(self, x, u, t=0, params=None):
                return u

            def tf(self, x, u, t=0, params=None):
                params = self.params if params is None else params
                return {"tip": np.array([params["l"] * x[0]])}

            def get_dynamic_geometry(self, x, u, t=0, params=None):
                params = self.params if params is None else params
                return {"tip": [params["l"]]}

        plant = Arm()
        diagram = DiagramSystem()
        diagram.add_subsystem(plant, "plant")
        x, u, p = np.array([0.5]), np.zeros(0), {"l": 3.0}

        frames = diagram.tf(x, u, 0.0, {"plant": p})
        geometry = diagram.get_dynamic_geometry(x, u, 0.0, {"plant": p})
        np.testing.assert_allclose(
            frames["plant:tip"], plant.tf(x, np.zeros(1), 0.0, p)["tip"]
        )
        self.assertEqual(geometry["plant:tip"], [3.0])
        with self.assertRaises(ValueError):
            diagram.tf(x, u, 0.0, {"typo": p})
        with self.assertRaises(ValueError):
            diagram.get_dynamic_geometry(x, u, 0.0, {"typo": p})

    def test_boundary_output_feedthrough_is_derived_from_wiring(self):
        diagram = _build_closed_loop()
        diagram.connect_new_output_port("plant", "y", "y_meas")
        diagram.connect_new_output_port("controller", "u", "u_meas")
        diagram.connect_new_output_port("controller", "u", "u_all", dependencies="all")
        self.assertEqual(diagram.outputs["y_meas"].dependencies, ())
        self.assertEqual(diagram.outputs["u_meas"].dependencies, ("r",))
        self.assertEqual(diagram.outputs["u_all"].dependencies, "all")

    def test_boundary_output_feedthrough_tracks_later_wiring(self):
        diagram = DiagramSystem()
        diagram.add_subsystem(P(2.5, ports="reference"), "controller")
        diagram.add_input_port("r")
        diagram.connect_new_output_port("controller", "u", "u")
        self.assertEqual(diagram.outputs["u"].dependencies, ())
        diagram.connect("input", "r", "controller", "r")
        self.assertEqual(diagram.outputs["u"].dependencies, ("r",))

    def test_nested_closed_loop_matches_flat_diagram(self):
        """A closed loop nested in an outer loop is the same system as the flat wiring."""
        nested, flat = _nested_and_flat_outer_loops()
        x = np.array([0.3, -0.2, 0.5, 0.1])
        u = np.zeros(0)
        np.testing.assert_allclose(nested.f(x, u, 0.0), flat.f(x, u, 0.0))
        np.testing.assert_allclose(
            nested.compile().f(x, u, 0.0), flat.compile().f(x, u, 0.0)
        )
        traj_nested = nested.compute_trajectory(tf=2.0, dt=0.01, verbose=False)
        traj_flat = flat.compute_trajectory(tf=2.0, dt=0.01, verbose=False)
        self.assertGreater(np.abs(traj_flat.x).max(), 0.1)  # the loop actually moves
        np.testing.assert_allclose(traj_nested.x, traj_flat.x, atol=1e-10)

    def test_nested_closed_loop_matches_flat_diagram_jax(self):
        pytest.importorskip("jax")
        nested, flat = _nested_and_flat_outer_loops()
        x = np.array([0.3, -0.2, 0.5, 0.1])
        u = np.zeros(0)
        np.testing.assert_allclose(
            nested.compile(backend="jax").f(x, u, 0.0),
            flat.compile(backend="jax").f(x, u, 0.0),
            atol=1e-12,
        )

    def test_a_diagram_run_selects_a_block_by_its_id(self):
        """A run carries every block's state slice; the input it fed a block is recorded on request."""
        nested, flat = _nested_and_flat_outer_loops()
        mass = flat.subsystems["plant"]
        traj = flat.compute_trajectory(
            tf=1.0, dt=0.01, record=("plant:u",), verbose=False
        )
        signals = flat.reconstruct_internal_signals(traj).signals

        mass_traj = traj.of("plant")
        np.testing.assert_array_equal(mass_traj.t, traj.t)
        np.testing.assert_allclose(mass_traj.x, signals["plant:x"])
        np.testing.assert_allclose(mass_traj.u, signals["controller:u"])
        self.assertIs(flat.of("plant"), mass)
        self.assertEqual(flat.subsystem_id("plant"), flat.subsystem_id(mass))

        # A block inside a nested loop: its path; its input empty unless recorded
        nested_traj = nested.compute_trajectory(tf=1.0, dt=0.01, verbose=False)
        mass_nested = nested_traj.of("inner/plant")
        np.testing.assert_allclose(mass_nested.x, mass_traj.x, atol=1e-10)
        self.assertEqual(mass_nested.u.shape, (0, nested_traj.n_samples))
        self.assertIs(nested.of("inner/plant"), mass)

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

    def test_closed_loop_euler_trajectory_matches_compiled_f(self):
        """Reference ``diagram.f`` and compiled evaluator stay aligned over rollout."""
        diagram = _build_closed_loop()
        evaluator = diagram.compile(backend="numpy")
        x0 = np.array([0.0])
        u = np.array([1.0])
        dt = 0.1
        n_steps = 10
        x_ref = x0.copy()
        x_comp = x0.copy()
        for step in range(n_steps):
            t = step * dt
            dx_ref = diagram.f(x_ref, u, t)
            dx_comp = evaluator.f(x_comp, u, t)
            np.testing.assert_allclose(dx_comp, dx_ref, atol=1e-10)
            x_ref = x_ref + dx_ref * dt
            x_comp = x_comp + dx_comp * dt
        np.testing.assert_allclose(x_comp, x_ref, atol=1e-10)


from minilink.blocks.routing import Gain
from minilink.core.compile.evaluators.flow import FlowEvaluator
from minilink.core.facades.animation import DynamicAnimation, SystemAnimation
from minilink.core.facades.simulation import (
    DynamicSimulation,
    StepSimulation,
    SystemSimulation,
)
from minilink.core.system import DynamicSystem
from minilink.core.discrete.step_system import StepSystem
from minilink.simulation.simulator import Simulator
from minilink.simulation.static_simulator import StaticSimulator


class _Counter(StepSystem):
    def __init__(self):
        super().__init__(state_dim=1)


def _unity_feedback_diagram():
    from minilink.control.siso import P

    diagram = DiagramSystem()
    diagram.add_subsystem(P(ports="reference"), "controller")
    diagram.add_subsystem(Integrator(), "plant")
    diagram.add_input_port("r")
    diagram.connect("input", "r", "controller", "r")
    diagram.connect("plant", "y", "controller", "y")
    diagram.connect("controller", "u", "plant", "u")
    return diagram


class TestFacadeMixinMRO(unittest.TestCase):
    def test_gain_shared_facades_only(self):
        gain = Gain(K=1.0, dim=1)
        self.assertIsInstance(gain, SystemSimulation)
        self.assertIsInstance(gain, SystemAnimation)
        self.assertNotIsInstance(gain, DynamicSimulation)
        self.assertNotIsInstance(gain, DynamicAnimation)
        self.assertNotIsInstance(gain, StepSimulation)
        self.assertTrue(hasattr(gain, "compute_trajectory"))
        self.assertTrue(hasattr(gain, "animate"))
        self.assertFalse(hasattr(type(gain), "plot_phase_plane"))
        self.assertFalse(hasattr(type(gain), "game"))
        self.assertFalse(hasattr(type(gain), "compute_rollout"))

    def test_integrator_dynamic_facades(self):
        plant = Integrator()
        self.assertIsInstance(plant, DynamicSimulation)
        self.assertIsInstance(plant, SystemSimulation)
        self.assertTrue(hasattr(plant, "plot_phase_plane"))
        self.assertTrue(hasattr(plant, "game"))
        self.assertFalse(hasattr(type(plant), "compute_rollout"))

    def test_step_system_rollout_facade(self):
        counter = _Counter()
        self.assertIsInstance(counter, StepSimulation)
        self.assertTrue(hasattr(counter, "compute_rollout"))
        self.assertFalse(hasattr(type(counter), "plot_phase_plane"))

    def test_diagram_is_dynamic_system(self):
        diagram = _unity_feedback_diagram()
        self.assertIsInstance(diagram, DynamicSystem)
        self.assertIsInstance(diagram, DynamicSimulation)


class TestSimBoundaries(unittest.TestCase):
    def test_static_leaf_rejects_simulator(self):
        gain = Gain(K=1.0, dim=1)
        with self.assertRaises(TypeError):
            Simulator(gain, t0=0, tf=1, n_samples=3)

    def test_static_simulator_accepts_gain(self):
        gain = Gain(K=1.0, dim=1)
        sim = StaticSimulator(gain, t0=0, tf=1, n_samples=3)
        self.assertIsInstance(sim, StaticSimulator)

    def test_static_simulator_rejects_diagram(self):
        diagram = _unity_feedback_diagram()
        with self.assertRaises(TypeError):
            StaticSimulator(diagram, t0=0, tf=1, n_samples=3)


class TestCompileTypes(unittest.TestCase):
    def test_compile_gain_static_evaluator(self):
        gain = Gain(K=2.0, dim=1)
        ev = gain.compile()
        self.assertIsInstance(ev, FlowEvaluator)
        self.assertFalse(hasattr(ev, "f"))

    def test_compile_integrator_dynamic_evaluator(self):
        plant = Integrator()
        self.assertIsInstance(plant.compile(), FlowEvaluator)

    def test_compile_diagram_diagram_evaluator(self):
        diagram = _unity_feedback_diagram()
        self.assertIsInstance(diagram.compile(), FlowEvaluator)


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


class TestDiagramRenderWithoutDot(unittest.TestCase):
    """plot_diagram() in a notebook without the Graphviz binary warns, never raises."""

    def test_inline_render_warns_when_dot_is_missing(self):
        import warnings
        from unittest import mock

        from minilink.control.impedance import Impedance
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum
        from minilink.graphical.diagrams import dot as dot_module

        graph = (Impedance() @ Pendulum()).get_diagram()
        if graph is None:
            self.skipTest("graphviz Python package not installed")

        with mock.patch.object(
            graph,
            "pipe",
            side_effect=RuntimeError("failed to execute PosixPath('dot')"),
        ):
            with warnings.catch_warnings(record=True) as caught:
                warnings.simplefilter("always")
                dot_module.present_diagram(graph, "inline")
        self.assertTrue(any("Graphviz binary" in str(w.message) for w in caught))

    def test_plot_diagram_in_a_notebook_without_dot_warns_and_returns_the_graph(self):
        import warnings
        from unittest import mock

        graphviz = pytest.importorskip("graphviz")
        from minilink.control.impedance import Impedance
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum
        from minilink.graphical.common.environment import override_env

        loop = Impedance() @ Pendulum()
        missing_dot = RuntimeError("failed to execute PosixPath('dot')")
        override_env("jupyter")
        try:
            with (
                mock.patch.dict(os.environ, {"MINILINK_HEADLESS": ""}),
                mock.patch.object(graphviz.Digraph, "pipe", side_effect=missing_dot),
            ):
                with warnings.catch_warnings(record=True) as caught:
                    warnings.simplefilter("always")
                    result = loop.plot_diagram(show="inline")
        finally:
            override_env(None)
        self.assertEqual(result.renderer, "graphviz")
        self.assertTrue(any("Graphviz binary" in str(w.message) for w in caught))


def test_a_block_id_holding_a_path_separator_is_refused():
    diagram = DiagramSystem()
    for sys_id in ("motor.v2", "g:1", "a/b"):
        with pytest.raises(ValueError, match="block id"):
            diagram.add_subsystem(Integrator(), sys_id)


def test_record_keeps_a_diagrams_signals_equal_to_the_reconstruction():
    from minilink import PID, Pendulum

    plant = Pendulum()
    plant.x0 = np.array([0.4, 0.0])
    loop = PID(Kp=8.0, Ki=1.0, Kd=2.0) @ plant
    traj = loop.compute_trajectory(tf=1.0, record=("controller:u",), verbose=False)
    full = loop.reconstruct_internal_signals(traj)
    np.testing.assert_array_equal(
        traj.signal("controller:u"), full.signal("controller:u")
    )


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


def test_a_sampled_loops_nested_block_is_selected_by_the_id_it_was_added_under():
    """A hand-built plant diagram: its leaf's path is the id it carries there, not "plant"."""
    from minilink import PID, Demux, Pendulum

    pendulum = Pendulum()
    pendulum.x0 = np.array([0.4, 0.0])
    inner = DiagramSystem()
    inner.add_subsystem(pendulum, "car")
    inner.add_subsystem(Demux((1, 1), port="y"), "angle")
    inner.add_input_port("u", dim=1)
    inner.connect("input", "u", "car", "u")
    inner.connect("car", "y", "angle", "y")
    inner.connect_new_output_port("angle", "y[0]", "y")
    loop = (PID(Kp=8.0, Kd=1.0) % 0.05) @ inner
    traj = loop.compute_trajectory(tf=0.5, dt=0.01, verbose=False)

    # The leaf's run under "<loop id>/<its id>": the inner diagram's only state
    car = traj.of("plant/car")
    assert car.x.shape == (2, traj.n_samples)
    np.testing.assert_array_equal(car.x, traj.of("plant").x)
    assert np.abs(car.x[0] - 0.4).max() > 1e-3  # the loop actually moves it

    # The loop's role name repeated is no path: the refusal lists the recorded ones
    with pytest.raises(ValueError, match="plant/car"):
        traj.of("plant/plant")


def _inner_run(outer, traj):
    return outer.rebuilt_trajectory("plant", traj)
