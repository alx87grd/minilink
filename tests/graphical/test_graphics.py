"""Primitives, cameras, skins, renderers."""

import contextlib
import io
import unittest
from types import SimpleNamespace

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
import pytest

from minilink.catalog import UdeSRacecarDyn
from minilink.control.impedance import Impedance
from minilink.control.siso import P
from minilink.core.assembly import propagate_animation_camera
from minilink.core.diagram import DiagramSystem
from minilink.core.discrete.sampled_diagram import SampledDiagramSystem
from minilink.core.geometry import Box as GeomBox
from minilink.core.kinematics import identity, translation
from minilink.core.options import import_pygame
from minilink.core.system import DynamicSystem, System
from minilink.core.trajectory import Trajectory
from minilink.graphical.animation import Animator
from minilink.graphical.animation.drawables import (
    BlockOverlay,
    SceneHistory,
    require_overlay,
)
from minilink.graphical.animation.primitives import (
    Arrow,
    CustomLine,
    HorizonPolyline,
    Point,
    camera_matrix,
)
from minilink.graphical.animation.renderers.meshcat_renderer import (
    MeshcatCanvas,
    MeshcatRenderer,
    _import_meshcat,
    fold_growing_prefix,
    polyline_strip_mesh,
)
from minilink.graphical.animation.renderers.plotly_renderer import (
    PlotlyRenderer,
)
from minilink.graphical.animation.renderers.pygame_renderer import (
    PygameCanvas,
)
from minilink.graphical.animation.visualization import WORLD as WORLD_FRAME
from minilink.graphical.catalog.racecar_skin import (
    LINKS,
    racecar_frames,
    racecar_skin_2d,
    racecar_skin_3d,
    track_lines,
    track_scene,
)
from minilink.graphical.common.environment import override_env
from minilink.graphical.signals import (
    plot_time_signals,
    signal_figure,
)
from minilink.planning.spatial.scene import Scene
from minilink.simulation.simulator import Simulator
from tests.helpers import resolve_draw_frame

matplotlib.use("Agg")


class TestPropagateAnimationCamera(unittest.TestCase):
    def test_namespaces_follow_frame_through_nested_boxes(self):
        plant = DynamicSystem(2, input_dim=1, output_dim=1, expose_state=True)
        plant.skin = lambda _self: {"body": []}
        plant.camera_follow_frame = "body"
        inner = DiagramSystem()
        inner.add_subsystem(plant, "car")
        propagate_animation_camera(inner, plant)

        # The box itself in a diagram, and the box on a clock in a sampled diagram
        for box, outer in (
            (inner, DiagramSystem()),
            (inner % 0.01, SampledDiagramSystem()),
        ):
            outer.add_subsystem(box, "plant")
            propagate_animation_camera(outer, box)
            self.assertEqual(outer.camera_follow_frame, "plant:car:body")


class TestAnimatorPipesCameraToRenderer(unittest.TestCase):
    def setUp(self):
        override_env("jupyter")
        self.addCleanup(override_env, None)

    def test_follow_target_shifts_3d_view_box(self):
        s = DynamicSystem(2, input_dim=1, output_dim=1, expose_state=True)
        a = Animator(s)
        from minilink.graphical.animation.renderers.matplotlib_renderer import (
            MatplotlibRenderer,
        )

        backend = MatplotlibRenderer(a)
        camera = camera_matrix(target=(5.0, -2.0, 1.0), scale=4.0)
        backend.open_scene(is_3d=True, show=False, camera=camera)
        self.assertEqual(backend.ax.get_xlim3d(), (1.0, 9.0))
        self.assertEqual(backend.ax.get_ylim3d(), (-6.0, 2.0))
        self.assertEqual(backend.ax.get_zlim3d(), (-3.0, 5.0))
        plt.close(backend.fig)


class WorldOnlyPlant(System):
    """World-fixed geometry with an empty ``tf`` (implicit world)."""

    def get_kinematic_geometry(self):
        return {
            "world": [
                CustomLine(np.array([[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]]), color="k")
            ]
        }

    def tf(self, x, u, t=0, params=None):
        return {}


class TestDiagramSharedWorld(unittest.TestCase):
    def test_diagram_resolves_shared_world_geometry(self):
        diagram = DiagramSystem()
        diagram.add_subsystem(WorldOnlyPlant(), "marker")
        frame = resolve_draw_frame(diagram, np.zeros(diagram.n), np.zeros(diagram.m))
        self.assertEqual(len(frame["primitives"]), 1)


class TestOverlayValidation(unittest.TestCase):
    def test_rejects_bare_system(self):
        sys = DynamicSystem(1, output_dim=1, expose_state=True)
        with self.assertRaisesRegex(TypeError, "not an overlay"):
            require_overlay(sys)


class TestSceneHistory(unittest.TestCase):
    def test_dynamic_layers_rebuild_with_time(self):
        plans = [
            (
                0.0,
                Trajectory(
                    t=np.array([0.0, 1.0]),
                    x=np.array([[0.0, 1.0], [0.0, 0.0]]),
                    u=np.zeros((0, 2)),
                ),
            )
        ]
        history = SceneHistory(
            reference=CustomLine([[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]], color="k"),
            horizon=HorizonPolyline(plans, color="tab:orange"),
        )
        kin = history.get_kinematic_geometry()
        self.assertEqual(len(kin["world"]), 1)
        early_pts = history.get_dynamic_geometry(t=0.0)["world"][0].pts
        late_pts = history.get_dynamic_geometry(t=0.5)["world"][0].pts
        self.assertFalse(np.allclose(early_pts, late_pts))


class TestAnimatorOverlays(unittest.TestCase):
    def test_block_overlay_draws_the_block_at_the_frames_sample(self):
        class Pointer(System):
            """A static block that draws a line from the origin to its input."""

            def __init__(self):
                super().__init__()
                self.add_input_port("p", dim=2)

            def get_dynamic_geometry(self, x, u, t=0, params=None):
                tip = [float(u[0]), float(u[1]), 0.0]
                return {WORLD_FRAME: [CustomLine([[0.0, 0.0, 0.0], tip], color="k")]}

        t = np.array([0.0, 1.0, 2.0])
        u = np.array([[1.0, 2.0, 3.0], [0.0, 0.0, 0.0]])
        overlay = BlockOverlay(Pointer(), t, u)

        # Held between two samples, the last one past the end
        for time, tip in ((0.0, 1.0), (0.5, 1.0), (1.0, 2.0), (9.0, 3.0)):
            (line,) = overlay.get_dynamic_geometry(time)[WORLD_FRAME]
            self.assertEqual(np.asarray(line.pts)[-1, 0], tip)

        sys = DynamicSystem(0)
        frame = Animator(sys).resolve_frame(
            np.array([]),
            np.array([]),
            1.5,
            kinematic=sys.get_kinematic_geometry(),
            overlays=[overlay],
        )
        self.assertEqual(len(frame["primitives"]), 1)

        with self.assertRaisesRegex(ValueError, "reads 2 inputs at 3 times"):
            BlockOverlay(Pointer(), t, u[:1])

    def test_scene_visualizer_draws_obstacle(self):
        scene = Scene(obstacles=[GeomBox(np.array([1.0, 2.0]), np.array([3.0, 4.0]))])
        sys = DynamicSystem(0)
        frame = Animator(sys).resolve_frame(
            np.array([]),
            np.array([]),
            0.0,
            kinematic=sys.get_kinematic_geometry(),
            overlays=[scene.as_visualizer()],
        )
        self.assertEqual(len(frame["primitives"]), 1)


def _has_meshcat():
    try:
        _import_meshcat()
    except ImportError:
        return False
    return True


def _has_pygame():
    try:
        import_pygame("renderer='pygame'")
    except ImportError:
        return False
    return True


def _line_frames(*lines):
    """One frame per line, every line drawn in slot 0 at the identity."""
    cam = camera_matrix()
    return [
        {"primitives": [line], "transforms": [np.eye(4)], "camera": cam, "t": 0.1 * k}
        for k, line in enumerate(lines)
    ]


def _schedule(n_frames):
    from minilink.graphical.animation.renderers.timing import AnimationFrameSchedule

    return AnimationFrameSchedule(
        nsteps=n_frames,
        skip_steps=1,
        interval_ms=33.0,
        n_frames=n_frames,
        target_fps=30.0,
    )


class TestMeshcatFlipbook(unittest.TestCase):
    def test_a_growing_trail_folds_into_pieces_that_add_up(self):
        pts = np.array([[0.0, 0.0, 0.0], [0.7, 0.0, 0.0], [1.3, 0.0, 0.0], [2.0, 0, 0]])
        trail = [CustomLine(pts[:n], linewidth=1.0, style="--") for n in (2, 3, 4)]
        folded = fold_growing_prefix([(k, k + 1, line) for k, line in enumerate(trail)])
        # each piece is shown from its own frame to the end of the chain
        self.assertEqual([(a, b) for a, b, _ in folded], [(0, 3), (1, 3), (2, 3)])
        self.assertIs(folded[0][2], trail[0])
        np.testing.assert_allclose(folded[2][2].pts, pts[2:])

        def stations(line):
            vertices, _ = polyline_strip_mesh(
                line.pts, linewidth=line.linewidth, style=line.style
            )
            return np.unique(np.round(vertices[:, 0], 9))

        # the pieces carry the dash phase: together they dash like the whole line
        pieces = np.unique(np.concatenate([stations(p) for _, _, p in folded]))
        np.testing.assert_allclose(pieces, stations(trail[-1]))


class _FakePath:
    """Stand-in for meshcat.path.Path so Animation.at_frame can key clips."""

    def __init__(self, name=""):
        self._name = name

    def append(self, other):
        extra = other if isinstance(other, str) else getattr(other, "_name", str(other))
        if not self._name:
            return _FakePath(extra)
        return _FakePath(f"{self._name}/{extra}")

    def lower(self):
        return self._name


class _FakeMeshcatNode:
    """Minimal meshcat path tree for canvas smoke tests (no ZMQ server)."""

    def __init__(self, path=None):
        self.children = {}
        self.object = None
        self.transform = None
        self.properties = {}
        self.path = _FakePath() if path is None else path

    def __getitem__(self, key):
        child = self.children.get(key)
        if child is None:
            child = _FakeMeshcatNode(path=self.path.append(key))
            self.children[key] = child
        return child

    def set_object(self, obj):
        self.object = obj

    def set_transform(self, transform):
        self.transform = transform

    def set_property(self, key, value):
        self.properties[key] = value

    def delete(self):
        self.children.clear()
        self.object = None
        self.transform = None


class TestMeshcatOptionalSmoke(unittest.TestCase):
    @pytest.mark.skipif(not _has_meshcat(), reason="meshcat not installed")
    def test_native_clip_flips_pages_when_a_line_changes(self):
        import io
        from contextlib import redirect_stdout

        import meshcat.geometry as g

        class _Anim:
            sys = type("S", (), {"name": "trail"})()

        a = CustomLine([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
        b = CustomLine([[0.0, 1.0, 0.0], [1.0, 1.0, 0.0]])  # moved, not grown
        renderer = MeshcatRenderer(_Anim())
        renderer.canvas = canvas = MeshcatCanvas(_FakeMeshcatNode(), is_3d=True)
        buf = io.StringIO()
        with redirect_stdout(buf):
            animation_obj = renderer._build_meshcat_animation(
                _line_frames(a, a, b), _schedule(3)
            )
        self.assertEqual(buf.getvalue(), "")
        # the slot holds no geometry of its own, one page per run
        self.assertIsNone(canvas._base_path(0).object)
        first, second = canvas.page_path(0, 0), canvas.page_path(0, 2)
        self.assertIsInstance(first.object, g.Mesh)
        self.assertIsInstance(second.object, g.Mesh)
        self.assertNotIn("visible", first.properties)
        self.assertIs(second.properties["visible"], False)
        clips = {path.lower(): clip for path, clip in animation_obj.clips.items()}
        for page, values in ((first, [True, False]), (second, [False, True])):
            track = clips[page.path.lower()].tracks["visible"]
            self.assertEqual(track.jstype, "boolean")
            self.assertEqual(track.frames, [0, 2])
            self.assertEqual(track.values, values)

    @pytest.mark.skipif(not _has_meshcat(), reason="meshcat not installed")
    def test_native_clip_moves_an_arrow_and_skips_a_collapsed_one(self):
        from minilink.graphical.animation.primitives import Arrow

        class _Anim:
            sys = type("S", (), {"name": "force"})()

        long = Arrow([0.0, 0.0, 0.0], [1.0, 0.0, 0.0])
        collapsed = CustomLine([[0.0, 0.0, 0.0]])
        short = Arrow([0.0, 0.0, 0.0], [0.5, 0.0, 0.0])
        cam = camera_matrix()
        frames = [
            {"primitives": [p], "transforms": [translation(x, 0.0, 0.0)], "camera": cam}
            for x, p in ((0.0, long), (1.0, collapsed), (2.0, short))
        ]
        renderer = MeshcatRenderer(_Anim())
        renderer.canvas = canvas = MeshcatCanvas(_FakeMeshcatNode(), is_3d=True)
        animation_obj = renderer._build_meshcat_animation(frames, _schedule(3))
        clips = {path.lower(): clip for path, clip in animation_obj.clips.items()}
        # the slot carries the pose, its pages the shapes
        pose = clips[canvas._base_path(0).path.lower()].tracks["position"]
        np.testing.assert_allclose(np.asarray(pose.values)[:, 0], [0.0, 1.0, 2.0])
        collapsed_page = canvas.page_path(0, 1)
        self.assertIsNone(collapsed_page.object)
        self.assertNotIn(collapsed_page.path.lower(), clips)
        shown = clips[canvas.page_path(0, 0).path.lower()].tracks["visible"]
        self.assertEqual(
            dict(zip(shown.frames, shown.values)), {0: True, 1: False, 2: False}
        )

    @pytest.mark.skipif(not _has_meshcat(), reason="meshcat not installed")
    def test_meshcat_draws_lines_as_ribbons_whatever_is_3d(self):
        from unittest import mock

        import meshcat.geometry as g

        class _Anim:
            sys = type("S", (), {"name": "line"})()

        line = CustomLine(np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]), linewidth=2.0)
        for is_3d in (False, True):
            renderer = MeshcatRenderer(_Anim())
            with mock.patch("meshcat.Visualizer", _FakeMeshcatNode):
                renderer.open_scene(is_3d=is_3d, show=False, camera=camera_matrix())
            renderer.draw_frame([line], [np.eye(4)], 0.0, camera_matrix())
            drawn = renderer.canvas._base_path(0).object
            # a ribbon mesh with a real width, never a one-pixel WebGL line
            self.assertIsInstance(drawn, g.Mesh)
            self.assertNotIsInstance(drawn, g.Line)


class TestPygameOptionalSmoke(unittest.TestCase):
    @pytest.mark.skipif(not _has_pygame(), reason="pygame not installed")
    def test_canvas_maps_world_coordinates_to_screen(self):
        pygame = import_pygame("renderer='pygame'")
        pygame.init()
        try:
            surface = pygame.Surface((100, 100))
            canvas = PygameCanvas(surface, scale=1.0, is_3d=False)
            self.assertEqual(canvas._to_screen(0.0, 0.0), (50, 50))
        finally:
            pygame.quit()


class Integrator(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())

    def f(self, x, u, t=0, params=None):
        return np.array([u[0]])

    def h(self, x, u, t=0, params=None):
        return np.array([x[0]])


class PController(System):
    def __init__(self):
        super().__init__()
        self.params = {"Kp": 5.0}
        self.add_input_port("r", nominal_value=1.0)
        self.add_input_port("y", nominal_value=0.0)
        self.add_output_port("u", function=self.ctl, dependencies=("r", "y"))

    def ctl(self, x, u, t=0, params=None):
        Kp = params["Kp"] if params else self.params["Kp"]
        r, y = self.ports(u, "r", "y")
        return np.array([Kp * (r[0] - y[0])])


class Step(System):
    def __init__(self):
        super().__init__()
        self.add_output_port("y", function=self.compute)

    def compute(self, x, u, t=0, params=None):
        return np.array([1.0])


class TestAdvancedPlotting(unittest.TestCase):
    def setUp(self):
        self.sys = Integrator()
        self.ctl = PController()
        self.step = Step()
        self.diagram = DiagramSystem()
        self.diagram.add_subsystem(self.step, "step")
        self.diagram.add_subsystem(self.ctl, "controller")
        self.diagram.add_subsystem(self.sys, "plant")
        self.diagram.connect("step", "y", "controller", "r")
        self.diagram.connect("controller", "u", "plant", "u")
        self.diagram.connect("plant", "y", "controller", "y")
        self.sim = Simulator(self.diagram, t0=0, tf=2.0, dt=0.1, verbose=False)
        self.traj = self.sim.solve()

    def test_the_state_port_reads_the_state_labels(self):
        from minilink.control.impedance import Impedance
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        pendulum = Pendulum()
        outer = DiagramSystem()
        outer.add_subsystem(Impedance() @ pendulum, "loop")
        traj = outer.compute_trajectory(tf=0.2, verbose=False)
        spec = signal_figure(outer, traj, signals=((pendulum, "x"),))
        self.assertEqual(
            [panel.layers[0].label for panel in spec.panels],
            list(pendulum.state.labels),
        )

    def test_subsystem_signal_resolves_diagram_id(self):
        self.assertEqual(self.diagram.subsystem_signal(self.sys, "y"), "plant:y")
        self.assertEqual(self.diagram.subsystem_signal(self.ctl, "u"), "controller:u")

    def test_plot_trajectory_uses_default_signals_for_closed_loop(self):
        from minilink.graphical.common.environment import override_env

        override_env("jupyter")
        self.addCleanup(override_env, None)
        result = self.diagram.plot_trajectory(self.traj, show=False)
        self.assertIsNotNone(result.figure)
        plt.close(result.figure)

    def test_unknown_signal_reports_available_names(self):
        with self.assertRaisesRegex(ValueError, "controller:u"):
            signal_figure(self.diagram, self.traj, signals=("missing",))


def debug_state_skin(plant):
    """One marker per state upward and per input downward, in a column along y."""
    markers = []
    for row, color in [(i, "blue") for i in range(plant.n)] + [
        (-i - 1, "red") for i in range(plant.m)
    ]:
        marker = Point(color=color, marker="o")
        marker.local_transform = np.eye(4)
        marker.local_transform[1, 3] = float(row)
        markers.append(marker)
    return {"world": markers}


class Integrator_plotly_renderer(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())

    def f(self, x, u, t=0, params=None):
        return np.array([u[0]])

    def h(self, x, u, t=0, params=None):
        return x


class TestPlotlyRendererOptionalImport(unittest.TestCase):
    def test_plotly_is_not_interactive_loop_backend(self):
        from minilink.simulation.realtime import RealtimeSimulator

        sys = DynamicSystem(1, output_dim=1, expose_state=True)

        with self.assertRaisesRegex(ValueError, "interactive loops"):
            RealtimeSimulator(sys, renderer="plotly", max_steps=1)


class TestPlotlyRenderer(unittest.TestCase):
    def setUp(self):
        pytest.importorskip("plotly")

    def test_static_3d_frame_builds_scatter3d(self):
        sys = DynamicSystem(1, input_dim=1, output_dim=1, expose_state=True)
        sys.skin = debug_state_skin
        animator = Animator(sys)
        backend = PlotlyRenderer(animator)
        frame = animator.resolve_frame(
            np.array([0.5]),
            np.array([1.0]),
            0.0,
            kinematic=sys.get_kinematic_geometry(),
        )
        backend.open_scene(
            is_3d=True, show=False, camera=frame["camera"], title="Plotly 3D smoke"
        )
        backend.draw_frame(
            frame["primitives"], frame["transforms"], 0.0, frame["camera"]
        )
        fig = backend.present(block=False)
        self.assertEqual(len(fig.data), 2)
        self.assertEqual(fig.data[0].type, "scatter3d")
        self.assertEqual(fig.layout.scene.aspectmode, "cube")

    def test_inline_animation_updates_xy_camera_axis_ranges(self):
        sys = DynamicSystem(0)
        backend = PlotlyRenderer(Animator(sys))
        point = Point()
        frames = [
            {
                "t": 0.0,
                "primitives": [point],
                "transforms": [identity()],
                "camera": camera_matrix(target=(0.0, 0.0, 0.0), scale=2.0),
            },
            {
                "t": 0.1,
                "primitives": [point],
                "transforms": [translation(10.0, 3.0, 0.0)],
                "camera": camera_matrix(target=(10.0, 3.0, 0.0), scale=2.0),
            },
        ]
        fig, _ = backend.build_clip(
            [point], frames, SimpleNamespace(interval_ms=50), is_3d=False
        )
        self.assertEqual(tuple(fig.layout.xaxis.range), (-2.0, 2.0))
        self.assertEqual(tuple(fig.layout.yaxis.range), (-2.0, 2.0))
        self.assertEqual(tuple(fig.frames[1].layout.xaxis.range), (8.0, 12.0))
        self.assertEqual(tuple(fig.frames[1].layout.yaxis.range), (1.0, 5.0))
        np.testing.assert_allclose(
            np.asarray(fig.frames[1].data[0].x, dtype=float), [10.0]
        )
        np.testing.assert_allclose(
            np.asarray(fig.frames[1].data[0].y, dtype=float), [3.0]
        )

    def test_a_plotly_animation_saves_as_a_page_and_refuses_an_image(self):
        import tempfile
        from pathlib import Path

        sys = DynamicSystem(1, input_dim=1, output_dim=1, expose_state=True)
        sys.skin = debug_state_skin
        traj = Trajectory(
            t=np.array([0.0, 0.1]), x=np.array([[0.0, 0.1]]), u=np.array([[1.0, 1.0]])
        )
        result = Animator(sys).animate_simulation(traj, renderer="plotly", show=False)
        self.assertEqual(len(result.figure.frames), 2)
        with tempfile.TemporaryDirectory() as tmp:
            written = result.save(Path(tmp) / "swing")
            self.assertEqual(written.name, "swing.html")
            self.assertIn("<html", written.read_text(encoding="utf-8").lower())
            with self.assertRaisesRegex(ValueError, ".html page"):
                result.save(Path(tmp) / "swing.png")


class TestPlotlySignalPlot(unittest.TestCase):
    def test_plotly_live_update_moves_faint_traces_and_their_legend_keys(self):
        """A faint labelled trace draws a legend key of its own: the update moves both, the key to the first sample."""
        pytest.importorskip("plotly")
        from minilink.graphical.common.plotly_style import LEGEND_KEY
        from minilink.graphical.figure import FigureSpec, Panel, Trace
        from minilink.graphical.signals.plotly_backend import open_plotly_signal_plot

        def figure(scale):
            t = np.array([0.0, 1.0, 2.0])
            return FigureSpec(
                panels=(
                    Panel(layers=(Trace(t, scale * t, alpha=0.5, label="faint"),)),
                    Panel(layers=(Trace(t, -scale * t, label="opaque"),)),
                )
            )

        handle = open_plotly_signal_plot(figure(1.0), show=False)
        keys = [trace for trace in handle.fig.data if trace.meta == LEGEND_KEY]
        self.assertEqual([key.name for key in keys], ["faint"])

        handle.update(figure(3.0))
        signals = [trace for trace in handle.fig.data if trace.meta != LEGEND_KEY]
        np.testing.assert_allclose(signals[0].y, [0.0, 3.0, 6.0])
        np.testing.assert_allclose(signals[1].y, [0.0, -3.0, -6.0])
        self.assertEqual((tuple(keys[0].x), tuple(keys[0].y)), ((0.0,), (0.0,)))

    def test_plotly_ylabels_bracket_units_once(self):
        pytest.importorskip("plotly")
        sys = Integrator_plotly_renderer()
        sys.state.units = [
            "[m]"
        ]  # a unit written with its brackets is not bracketed twice
        sys.inputs["u"].units = ["N"]
        traj = Trajectory(
            t=np.array([0.0, 1.0]), x=np.array([[0.0, 1.0]]), u=np.array([[1.0, 1.0]])
        )
        result = plot_time_signals(
            sys, traj, signals=("x", "u"), renderer="plotly", show=False
        )
        layout = result.figure.layout
        self.assertEqual(layout.yaxis.title.text, "x[0]<br>[m]")
        self.assertEqual(layout.yaxis2.title.text, "u[0]<br>[N]")


class TestLineOpacity(unittest.TestCase):
    """A line primitive carries its opacity to the matplotlib, plotly and meshcat renderers."""

    def setUp(self):
        self.line = CustomLine(
            [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], color="#1f77b4", opacity=0.4
        )
        self.camera = camera_matrix(scale=2.0)

    def test_a_line_is_opaque_unless_told_and_the_vehicle_body_keeps_its_opacity(self):
        from minilink.graphical.animation.primitives import vehicle_body

        self.assertEqual(CustomLine([[0.0, 0.0], [1.0, 1.0]]).opacity, 1.0)
        self.assertEqual(vehicle_body().opacity, 0.85)
        self.assertEqual(vehicle_body(opacity=0.5).opacity, 0.5)

    def test_matplotlib_draws_the_line_with_its_opacity(self):
        from minilink.graphical.animation.renderers.matplotlib_renderer import (
            MatplotlibRenderer,
        )

        backend = MatplotlibRenderer(Animator(DynamicSystem(0)))
        backend.open_scene(is_3d=False, show=False, camera=self.camera)
        backend.draw_frame([self.line], [np.eye(4)], 0.0, self.camera)
        self.assertAlmostEqual(backend.canvas.drawn_objects[0].get_alpha(), 0.4)
        plt.close(backend.fig)

    def test_plotly_draws_the_line_with_its_opacity(self):
        pytest.importorskip("plotly")
        backend = PlotlyRenderer(Animator(DynamicSystem(0)))
        backend.open_scene(is_3d=False, show=False, camera=self.camera, title="line")
        backend.draw_frame([self.line], [np.eye(4)], 0.0, self.camera)
        fig = backend.present(block=False)
        self.assertAlmostEqual(fig.data[0].opacity, 0.4)

    @pytest.mark.skipif(not _has_meshcat(), reason="meshcat not installed")
    def test_meshcat_draws_the_line_with_its_opacity(self):
        for is_3d in (False, True):
            with self.subTest(is_3d=is_3d):
                canvas = MeshcatCanvas(_FakeMeshcatNode(), is_3d=is_3d)
                canvas.ensure_objects([self.line])
                material = canvas.scene["p0"].object.material
                self.assertAlmostEqual(material.opacity, 0.4)
                self.assertTrue(material.transparent)
                canvas.clear()


class TestArrowGeometry(unittest.TestCase):
    def test_mismatched_dimensions_raise(self):
        with self.assertRaises(ValueError):
            Arrow(base=(0.0, 0.0), vector=(1.0, 0.0, 0.0))


# Port-map plotting: plot_input_output_map + plot_control_law
#
# Slice-value tests: evaluate a known law through the plotting engine and
# assert the drawn surface matches the textbook expression — the guard for
# error-space sign conventions (e = r − y, de = vel_d − rate).


class TestPlotControlLaw(unittest.TestCase):
    def test_error_space_line_values(self):
        prop = P(Kp=2.0, ports="reference")
        res = prop.plot_control_law(bounds=(-1.0, 1.0), show=False)
        line = res.axes.lines[0]
        e = line.get_xdata()
        np.testing.assert_allclose(line.get_ydata(), 2.0 * e)
        self.assertEqual(res.axes.get_xlabel(), "e")
        plt.close(res.figure)

    def test_impedance_error_plane_values(self):
        pd = Impedance(dim=1, Kp=10.0, Kd=1.0)
        res = pd.plot_control_law(
            bounds=((-1.0, 1.0), (-2.0, 2.0)), grid_shape=(5, 5), show=False
        )
        self.assertEqual(res.axes.get_xlabel(), "e")
        self.assertEqual(res.axes.get_ylabel(), "de")
        U = res.axes.collections[0].get_array().reshape(5, 5)
        e_vals = np.linspace(-1.0, 1.0, 5)
        de_vals = np.linspace(-2.0, 2.0, 5)
        # regulation at r = 0: pos = -e, rate = -de → u = Kp e + Kd de
        for row, de in enumerate(de_vals):
            for col, e in enumerate(e_vals):
                self.assertAlmostEqual(U[row, col], 10.0 * e + 1.0 * de)
        plt.close(res.figure)

    def test_a_boolean_or_float_grid_entry_is_refused(self):
        from minilink.blocks.routing import Mux

        mux = Mux(dims=(1, 1))
        for grid_shape in ((5.5, 5), (5, np.bool_(True)), (True, 5)):
            with self.subTest(grid_shape=grid_shape):
                with self.assertRaisesRegex(ValueError, "entries must be integers"):
                    mux.plot_input_output_map(
                        in_port="in0",
                        bounds=(-1.0, 1.0),
                        grid_shape=grid_shape,
                        show=False,
                    )


class TestGifExport(unittest.TestCase):
    """A matplotlib animation saves as ``{name}.gif`` exactly once, a GIF without a suffix."""

    def test_save_keeps_or_appends_the_gif_suffix(self):
        import os
        import tempfile

        sys = DynamicSystem(1, output_dim=1, expose_state=True)
        sys.skin = debug_state_skin
        traj = Trajectory(
            t=np.array([0.0, 0.1]), x=np.array([[0.0, 1.0]]), u=np.zeros((0, 2))
        )
        with tempfile.TemporaryDirectory() as tmp:
            with contextlib.redirect_stdout(io.StringIO()):
                for name in ("clip.gif", "plain"):
                    sys.animate(traj, show=False).save(os.path.join(tmp, name))
            self.assertEqual(sorted(os.listdir(tmp)), ["clip.gif", "plain.gif"])

    def test_save_refuses_a_format_that_is_not_a_clip(self):
        sys = DynamicSystem(1, output_dim=1, expose_state=True)
        sys.skin = debug_state_skin
        traj = Trajectory(
            t=np.array([0.0, 0.1]), x=np.array([[0.0, 1.0]]), u=np.zeros((0, 2))
        )
        before = plt.get_fignums()
        for name in ("clip.html", "clip.png"):
            with self.assertRaisesRegex(ValueError, r"\.gif or an \.mp4"):
                sys.animate(traj, show=False).save(name)
        self.assertEqual(plt.get_fignums(), before)  # refused before any figure


# --- the catalog's drawing pieces: skins keyed to frames, primitives as declared ---


def test_a_rendered_frame_is_on_its_figure_and_saves_as_an_image(tmp_path):
    from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

    still = Pendulum().render(np.array([1.0, 0.0]), np.array([0.0]), 0.5, show=False)
    ax = still.figure.axes[0]
    assert ax.lines or ax.patches or ax.collections
    assert still.save(tmp_path / "still.png").stat().st_size > 0
    plt.close("all")


class TestGifClipPalette(unittest.TestCase):
    def test_a_clip_of_too_many_colours_is_left_to_a_palette_per_frame(self):
        from PIL import Image

        from minilink.graphical.animation.renderers.matplotlib_frames import (
            frames_on_one_palette,
        )

        rng = np.random.default_rng(0)
        frames = [
            Image.fromarray(
                rng.integers(0, 256, size=(64, 64, 3), dtype=np.uint8), mode="RGB"
            ).resize((512, 512), Image.NEAREST)
            for _ in range(3)
        ]

        self.assertIsNone(frames_on_one_palette(frames))


class TestMatplotlibLayeredPaths(unittest.TestCase):
    """The other users of the layered frames: a figure with a layout, a live scene, a video."""

    def pendulum_run(self, tf=0.3):
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        pendulum = Pendulum()
        pendulum.x0 = np.array([2.0, 0.0])

        return pendulum, pendulum.compute_trajectory(tf=tf)

    def test_a_live_scene_shows_the_frame_a_full_draw_gives(self):
        from matplotlib.backends.backend_agg import FigureCanvasAgg

        from minilink.graphical.animation import make_renderer

        pendulum, _ = self.pendulum_run()
        animator = Animator(pendulum)
        backend = make_renderer("matplotlib", animator)
        u = np.zeros(pendulum.m)
        animator.open_live_scene(backend, np.array([2.0, 0.0]), u, 0.0)
        for k in range(1, 6):
            animator.update_live_frame(
                backend, np.array([2.0 + 0.1 * k, 0.0]), u, 0.1 * k
            )

        window = backend.fig.canvas
        self.assertIsNotNone(backend.layers.background)
        layered = np.asarray(window.buffer_rgba()).copy()
        FigureCanvasAgg.draw(window)
        full = np.asarray(window.buffer_rgba())
        np.testing.assert_array_equal(layered, full)
        backend.close_scene()


def _page_commands(html) -> list:
    """The commands a Meshcat page replays: what its server held, in order."""
    import base64
    import re

    import umsgpack

    packed = re.findall(r"data:application/octet-binary;base64,([A-Za-z0-9+/=]+)", html)

    return [umsgpack.unpackb(base64.b64decode(command)) for command in packed]


class TestMeshcatServer(unittest.TestCase):
    """The renderer's commands reach a Meshcat server, the page it gives back holds them."""

    def setUp(self):
        if not _has_meshcat():
            self.skipTest("meshcat not installed")

    def pendulum(self):
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        pendulum = Pendulum()
        pendulum.x0 = np.array([2.0, 0.0])

        return pendulum

    def test_a_clip_reaches_the_server_and_saves_its_page(self):
        import tempfile
        from pathlib import Path

        pendulum = self.pendulum()
        traj = pendulum.compute_trajectory(tf=0.3)
        result = pendulum.animate(traj, renderer="meshcat", show=False)
        with tempfile.TemporaryDirectory() as folder:
            page = result.save(Path(folder, "pendulum.html")).read_text()

        commands = _page_commands(page)
        kinds = [command["type"] for command in commands]
        objects = [c["path"] for c in commands if c["type"] == "set_object"]
        # The kinematic geometry, the first slots, each has its object
        n_kinematic = sum(len(p) for p in pendulum.get_kinematic_geometry().values())
        self.assertGreater(n_kinematic, 0)
        for i in range(n_kinematic):
            self.assertIn(f"/meshcat/minilink_scene/p{i}", objects)
        self.assertEqual(kinds.count("set_animation"), 1)
        animation = commands[kinds.index("set_animation")]
        self.assertGreater(len(animation["animations"]), 0)

    def test_live_frames_reach_the_server_in_order(self):
        from unittest import mock

        import meshcat

        from minilink.graphical.animation import make_renderer

        pendulum = self.pendulum()
        animator = Animator(pendulum)
        backend = make_renderer("meshcat", animator)
        u = np.zeros(pendulum.m)
        with (
            mock.patch.object(meshcat.Visualizer, "open", lambda self: self),
            mock.patch.object(meshcat.Visualizer, "wait", lambda self: None),
        ):
            animator.open_live_scene(backend, np.array([2.0, 0.0]), u, 0.0)
            # more commands than the pipeline holds before it reads the answers
            for k in range(1, 121):
                animator.update_live_frame(
                    backend, np.array([2.0 + 0.01 * k, 0.0]), u, 0.01 * k
                )
            frame = animator.resolve_frame(
                np.array([3.2, 0.0]), u, 1.2, kinematic=animator.kinematic_geometry()
            )
            page = backend.vis.static_html()
            backend.close_scene()

        # The scene the server holds is the last frame's: each slot at its last pose
        poses = {
            c["path"]: np.array(c["matrix"]).reshape(4, 4).T
            for c in _page_commands(page)
            if c["type"] == "set_transform"
        }
        rod = next(
            i for i, p in enumerate(frame["primitives"]) if type(p).__name__ == "Rod"
        )
        expected = frame["transforms"][rod].copy()
        np.testing.assert_allclose(
            poses[f"/meshcat/minilink_scene/p{rod}"][:3, :3],
            expected[:3, :3],
            atol=1e-12,
        )


def test_frames_carry_the_whole_robot():
    """Placement returns the bicycle frames and every link, as valid poses."""
    frames = racecar_frames(1.0, 2.0, 0.3, 0.2)

    assert {"body", "axle_front"}.issubset(frames)
    assert set(LINKS).issubset(frames)
    for name, T in frames.items():
        R = np.asarray(T)[:3, :3]
        assert np.asarray(T).shape == (4, 4), name
        assert R @ R.T == pytest.approx(np.eye(3), abs=1e-9), name


@pytest.mark.parametrize("look", [racecar_skin_2d, racecar_skin_3d])
def test_the_plant_places_every_frame_its_look_needs(look):
    """The animator flattens the look against ``tf``: a missing frame is a KeyError."""
    car = UdeSRacecarDyn(wheel_angles=True)
    car.scene_bounds = (-2.0, 2.0, -1.0, 1.0)

    geometry = look(car)
    frames = car.tf(np.zeros(car.n), np.zeros(car.m))

    assert set(geometry) - {"world"} <= set(frames)
    assert "world" not in frames


@pytest.mark.parametrize("scene", [track_scene, track_lines])
def test_the_walls_of_the_scene_are_optional(scene):
    """The same ground with and without the corridor walls, and never camera-fitted."""
    bounds = (-1.0, 3.0, -1.0, 1.0)

    open_floor = scene(bounds, walls=False)
    corridor = scene(bounds, walls=True)

    assert len(corridor) == len(open_floor) + 2
    assert all(not primitive.camera_fit for primitive in corridor)
