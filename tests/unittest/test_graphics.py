"""Tests for the standard camera transform contract (DESIGN.md §3.2 / §4.7a)."""

import contextlib
import importlib
import io
import unittest
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from minilink.core.assembly import propagate_animation_camera
from minilink.core.diagram import DiagramSystem
from minilink.core.discrete.sampled_diagram import SampledDiagramSystem
from minilink.core.kinematics import translation
from minilink.core.system import DynamicSystem
from minilink.graphical.animation import Animator
from minilink.graphical.animation.camera import resolve_camera_from_hints
from minilink.graphical.animation.renderers.timing import trajectory_frame_schedule
from minilink.graphical.animation.primitives import (
    Arrow,
    Point,
    arrow_pts,
    camera_matrix,
    world_to_camera,
)
from minilink.graphical.animation.renderers.matplotlib_renderer import (
    _camera_3d_view_init,
)
from minilink.graphical.animation.renderers.renderer import axis_label_from_column
from minilink.graphical.common.animation_result import Clip
from minilink.graphical.common.environment import override_env


class TestCameraMatrix(unittest.TestCase):
    def test_default_matches_legacy_box(self):
        T = camera_matrix()
        np.testing.assert_array_equal(T[:3, :3], np.eye(3))
        np.testing.assert_array_equal(T[:3, 3], np.zeros(3))
        self.assertEqual(T[3, 3], 10.0)

    def test_plot_axes_xz_swaps_columns(self):
        T = camera_matrix(plot_axes=(0, 2), scale=5.0)
        np.testing.assert_array_equal(T[:3, 0], [1.0, 0.0, 0.0])
        np.testing.assert_array_equal(T[:3, 1], [0.0, 0.0, 1.0])
        np.testing.assert_array_equal(T[:3, 2], [0.0, -1.0, 0.0])
        self.assertEqual(T[3, 3], 5.0)

    def test_plot_axes_yz_is_right_handed(self):
        T = camera_matrix(plot_axes=(1, 2))
        np.testing.assert_array_equal(T[:3, 0], [0.0, 1.0, 0.0])
        np.testing.assert_array_equal(T[:3, 1], [0.0, 0.0, 1.0])
        np.testing.assert_array_equal(T[:3, 2], [1.0, 0.0, 0.0])

    def test_target_translates(self):
        T = camera_matrix(target=(2.0, -1.0, 3.0), scale=4.0)
        np.testing.assert_array_equal(T[:3, 3], [2.0, -1.0, 3.0])
        self.assertEqual(T[3, 3], 4.0)

    def test_invalid_plot_axes_raises(self):
        with self.assertRaises(ValueError):
            camera_matrix(plot_axes=(0, 0))
        with self.assertRaises(ValueError):
            camera_matrix(plot_axes=(0, 5))

    def test_world_to_camera_is_inverse_of_pose(self):
        T = camera_matrix(target=(2.0, -1.0, 3.0), plot_axes=(0, 2), scale=7.0)
        W = world_to_camera(T)
        T_pose = T.copy()
        T_pose[3, 3] = 1.0
        np.testing.assert_allclose(T_pose @ W, np.eye(4), atol=1e-12)

    def test_world_to_camera_centers_target_at_origin(self):
        target = np.array([2.0, -1.0, 3.0])
        T = camera_matrix(target=target, scale=4.0)
        W = world_to_camera(T)
        p = np.append(target, 1.0)
        np.testing.assert_allclose(W @ p, [0.0, 0.0, 0.0, 1.0], atol=1e-12)


class TestResolveCameraFromHints(unittest.TestCase):
    def test_default_camera_matches_factory(self):
        s = DynamicSystem(2, input_dim=1, output_dim=1, expose_state=True)
        T = resolve_camera_from_hints(s, {}, np.zeros(2), np.zeros(1), 0.0)
        np.testing.assert_array_equal(T, camera_matrix())

    def test_camera_attributes_match_camera_matrix(self):
        s = DynamicSystem(2, input_dim=1, output_dim=1, expose_state=True)
        s.camera_scale = 2.0
        s.camera_plot_axes = (1, 2)
        s.camera_target[:] = (1.0, -1.0, 0.5)
        T = resolve_camera_from_hints(s, {}, np.zeros(2), np.zeros(1), 0.0)
        np.testing.assert_array_equal(
            T, camera_matrix(target=(1.0, -1.0, 0.5), plot_axes=(1, 2), scale=2.0)
        )

    def test_follow_frame_adds_frame_origin_to_target(self):
        s = DynamicSystem(2, input_dim=1, output_dim=1, expose_state=True)
        s.camera_follow_frame = "body"
        s.camera_scale = 4.0
        frames = {"body": translation(10.0, 3.0, 0.0)}
        T = resolve_camera_from_hints(s, frames, np.zeros(2), np.zeros(1), 0.0)
        np.testing.assert_allclose(T[:3, 3], [10.0, 3.0, 0.0])
        self.assertEqual(T[3, 3], 4.0)

    def test_override_constant_matrix(self):
        s = DynamicSystem(2, input_dim=1, output_dim=1, expose_state=True)
        override = camera_matrix(target=(5.0, -2.0, 1.0), scale=4.0)
        T = resolve_camera_from_hints(
            s, {}, np.zeros(2), np.zeros(1), 0.0, override=override
        )
        np.testing.assert_array_equal(T, override)

    def test_override_callable(self):
        s = DynamicSystem(2, input_dim=1, output_dim=1, expose_state=True)

        def custom(frames, x, u, t):
            return camera_matrix(plot_axes=(0, 2), scale=3.0)

        T = resolve_camera_from_hints(
            s, {}, np.zeros(2), np.zeros(1), 0.0, override=custom
        )
        np.testing.assert_array_equal(T, camera_matrix(plot_axes=(0, 2), scale=3.0))


class TestPropagateAnimationCamera(unittest.TestCase):
    def test_namespaces_follow_frame_on_diagram(self):
        plant = DynamicSystem(2, input_dim=1, output_dim=1, expose_state=True)
        plant.skin = lambda _self: {"body": []}
        plant.camera_follow_frame = "body"
        plant.camera_scale = 6.0
        diagram = DiagramSystem()
        diagram.add_subsystem(plant, "bike")
        propagate_animation_camera(diagram, plant)
        self.assertEqual(diagram.camera_follow_frame, "bike:body")
        self.assertEqual(diagram.camera_scale, 6.0)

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

    def test_series_inherits_plant_camera_scale(self):
        from minilink.blocks.sources import Step
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        plant = Pendulum()
        diagram = Step(final_value=[1.0]) >> plant
        self.assertEqual(diagram.camera_scale, plant.camera_scale)

    def test_prefers_geometry_leaf_over_step(self):
        from minilink.blocks.sources import Step

        plant = DynamicSystem(2, input_dim=1, output_dim=1, expose_state=True)
        plant.skin = lambda _self: {"body": []}
        plant.camera_scale = 3.0
        step = Step(final_value=[1.0])
        diagram = DiagramSystem()
        diagram.add_subsystem(step, "step")
        diagram.add_subsystem(plant, "plant")
        propagate_animation_camera(diagram, *diagram.subsystems.values())
        self.assertEqual(diagram.camera_scale, 3.0)


class TestAnimatorPipesCameraToRenderer(unittest.TestCase):
    def setUp(self):
        override_env("jupyter")
        self.addCleanup(override_env, None)

    def test_default_2d_view_uses_target_plus_minus_scale(self):
        s = DynamicSystem(2, input_dim=1, output_dim=1, expose_state=True)
        a = Animator(s)
        a.render_frame(np.zeros(2), np.zeros(1), 0.0, renderer="matplotlib", show=False)
        from minilink.graphical.animation.renderers.matplotlib_renderer import (
            MatplotlibRenderer,
        )

        backend = MatplotlibRenderer(a)
        camera = resolve_camera_from_hints(s, {}, np.zeros(2), np.zeros(1), 0.0)
        backend.open_scene(is_3d=False, show=False, camera=camera)
        self.assertEqual(backend.ax.get_xlim(), (-10.0, 10.0))
        self.assertEqual(backend.ax.get_ylim(), (-10.0, 10.0))
        self.assertEqual(backend.ax.get_xlabel(), "X")
        self.assertEqual(backend.ax.get_ylabel(), "Y")
        plt.close(backend.fig)

    def test_follow_frame_keeps_2d_geometry_in_world_coordinates(self):
        from minilink.graphical.animation.renderers.matplotlib_renderer import (
            MatplotlibRenderer,
        )

        s = DynamicSystem(0)
        s.camera_follow_frame = "body"
        s.camera_scale = 4.0
        a = Animator(s)
        backend = MatplotlibRenderer(a)
        frames = {"body": translation(10.0, 3.0, 0.0)}
        camera = resolve_camera_from_hints(s, frames, np.zeros(0), np.zeros(0), 0.0)
        backend.open_scene(is_3d=False, show=False, camera=camera)
        backend.draw_frame([Point()], [translation(10.0, 3.0, 0.0)], 0.0, camera)
        self.assertEqual(backend.ax.get_xlim(), (6.0, 14.0))
        self.assertEqual(backend.ax.get_ylim(), (-1.0, 7.0))
        point_line = backend.canvas.drawn_objects[0]
        np.testing.assert_allclose(point_line.get_xdata(), np.array([10.0]))
        np.testing.assert_allclose(point_line.get_ydata(), np.array([3.0]))
        plt.close(backend.fig)

    def test_xz_camera_sets_z_as_vertical_axis(self):
        s = DynamicSystem(2, input_dim=1, output_dim=1, expose_state=True)
        a = Animator(s)
        from minilink.graphical.animation.renderers.matplotlib_renderer import (
            MatplotlibRenderer,
        )

        backend = MatplotlibRenderer(a)
        camera = camera_matrix(plot_axes=(0, 2), scale=3.0)
        backend.open_scene(is_3d=False, show=False, camera=camera)
        self.assertEqual(backend.ax.get_xlim(), (-3.0, 3.0))
        self.assertEqual(backend.ax.get_ylim(), (-3.0, 3.0))
        self.assertEqual(backend.ax.get_xlabel(), "X")
        self.assertEqual(backend.ax.get_ylabel(), "Z")
        plt.close(backend.fig)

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


class TestRendererHelpers(unittest.TestCase):
    def test_axis_label_axis_aligned(self):
        self.assertEqual(axis_label_from_column([1.0, 0.0, 0.0]), "X")
        self.assertEqual(axis_label_from_column([0.0, 1.0, 0.0]), "Y")
        self.assertEqual(axis_label_from_column([0.0, 0.0, 1.0]), "Z")
        self.assertEqual(axis_label_from_column([-1.0, 0.0, 0.0]), "-X")

    def test_axis_label_blank_for_oblique(self):
        v = np.array([1.0, 1.0, 0.0]) / np.sqrt(2)
        self.assertEqual(axis_label_from_column(v), "")

    def test_view_init_decode_default_top_down(self):
        T = camera_matrix()
        elev, azim = _camera_3d_view_init(T)
        self.assertAlmostEqual(elev, 90.0)
        self.assertAlmostEqual(azim, 0.0)

    def test_view_init_decode_xz_view(self):
        T = camera_matrix(plot_axes=(0, 2))
        elev, azim = _camera_3d_view_init(T)
        self.assertAlmostEqual(elev, 0.0, places=5)
        self.assertAlmostEqual(azim, -90.0, places=5)


from minilink.core.kinematics import SE2
from minilink.core.system import DynamicSystem, System
from minilink.graphical.animation.drawables import SceneHistory
from minilink.graphical.animation.primitives import CustomLine, Point
from minilink.graphical.animation.visualization import (
    WORLD,
    ensure_world_frame,
    flatten_draw_list,
)
from tests.unittest.graphics_contract_helpers import resolve_draw_frame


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


class TestEnsureWorldFrame(unittest.TestCase):
    def test_injects_identity_when_absent(self):
        frames = ensure_world_frame({})
        self.assertIn(WORLD, frames)
        np.testing.assert_allclose(frames[WORLD], np.eye(4))

    def test_preserves_existing_frames(self):
        body = SE2(1.0, 2.0, 0.5)
        frames = ensure_world_frame({"body": body})
        np.testing.assert_allclose(frames["body"], body)
        np.testing.assert_allclose(frames[WORLD], np.eye(4))


class TestEmptyTfWorldGeometry(unittest.TestCase):
    def test_flatten_draw_list_resolves_world_keyed_primitives(self):
        plant = WorldOnlyPlant()
        draw_list = flatten_draw_list(
            plant.tf(np.array([]), np.array([])), plant.get_kinematic_geometry()
        )
        self.assertEqual(len(draw_list), 1)
        _, transform = draw_list[0]
        np.testing.assert_allclose(transform, np.eye(4))


class TestDiagramSharedWorld(unittest.TestCase):
    def test_subsystem_world_geometry_merges_under_shared_world(self):
        diagram = DiagramSystem()
        diagram.add_subsystem(WorldOnlyPlant(), "marker")
        geom = diagram.get_kinematic_geometry()
        self.assertIn("world", geom)
        self.assertNotIn("marker:world", geom)
        self.assertEqual(len(geom["world"]), 1)

    def test_diagram_tf_omits_namespaced_world(self):
        diagram = DiagramSystem()
        diagram.add_subsystem(WorldOnlyPlant(), "marker")
        frames = diagram.tf(np.zeros(diagram.n), np.zeros(diagram.m))
        self.assertNotIn("marker:world", frames)

    def test_diagram_resolves_shared_world_geometry(self):
        diagram = DiagramSystem()
        diagram.add_subsystem(WorldOnlyPlant(), "marker")
        frame = resolve_draw_frame(diagram, np.zeros(diagram.n), np.zeros(diagram.m))
        self.assertEqual(len(frame["primitives"]), 1)

    def test_multiple_subsystems_merge_world_geometry(self):

        class WorldLineA(WorldOnlyPlant):
            def get_kinematic_geometry(self):
                return {
                    "world": [
                        CustomLine(
                            np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]), color="k"
                        )
                    ]
                }

        class WorldLineB(WorldOnlyPlant):
            def get_kinematic_geometry(self):
                return {
                    "world": [
                        CustomLine(
                            np.array([[0.0, 1.0, 0.0], [1.0, 1.0, 0.0]]), color="r"
                        )
                    ]
                }

        diagram = DiagramSystem()
        diagram.add_subsystem(WorldLineA(), "a")
        diagram.add_subsystem(WorldLineB(), "b")
        geom = diagram.get_kinematic_geometry()
        self.assertEqual(len(geom["world"]), 2)
        frame = resolve_draw_frame(diagram, np.zeros(diagram.n), np.zeros(diagram.m))
        self.assertEqual(len(frame["primitives"]), 2)

    def test_articulated_frames_still_namespaced(self):

        class BodyPlant(DynamicSystem):
            def __init__(self):
                super().__init__(1, input_dim=1, output_dim=1, expose_state=True)

            def f(self, x, u, t=0.0, params=None):
                return np.array([u[0]])

            def h(self, x, u, t=0.0, params=None):
                return np.array([x[0]])

            def tf(self, x, u, t=0, params=None):
                return {"body": SE2(float(x[0]), 0.0, 0.0)}

            def get_kinematic_geometry(self):
                return {}

        diagram = DiagramSystem()
        diagram.add_subsystem(BodyPlant(), "vehicle")
        frames = diagram.tf(np.array([2.0]), np.zeros(diagram.m))
        self.assertIn("vehicle:body", frames)
        self.assertNotIn("vehicle:world", frames)


class TestOverlayImplicitWorld(unittest.TestCase):
    def test_scene_history_tf_is_empty(self):
        history = SceneHistory(
            reference=CustomLine([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], color="k")
        )
        self.assertEqual(history.tf(), {})
        draw_list = flatten_draw_list(history.tf(), history.get_kinematic_geometry())
        self.assertEqual(len(draw_list), 1)


class TestCameraFollowWorld(unittest.TestCase):
    def test_empty_tf_plant_with_camera_follow_world(self):

        class FollowWorldPlant(DynamicSystem):
            def __init__(self):
                super().__init__(1, input_dim=1, output_dim=1, expose_state=True)
                self.camera_follow_frame = "world"

            def f(self, x, u, t=0.0, params=None):
                return np.array([u[0]])

            def h(self, x, u, t=0.0, params=None):
                return np.array([x[0]])

            def tf(self, x, u, t=0, params=None):
                return {}

            def get_kinematic_geometry(self):
                marker = Point(color="blue", marker="o", size=8)
                marker.local_transform = SE2(0.0, 0.0, 0.0)
                return {"world": [marker]}

        frame = resolve_draw_frame(FollowWorldPlant(), np.zeros(1), np.zeros(1))
        self.assertIsNotNone(frame["camera"])


from minilink.core.geometry import Box as GeomBox
from minilink.core.trajectory import Trajectory
from minilink.core.system import System
from minilink.graphical.animation.drawables import (
    BlockOverlay,
    SceneHistory,
    require_overlay,
)
from minilink.graphical.animation.visualization import WORLD as WORLD_FRAME
from minilink.graphical.animation.primitives import (
    CustomLine,
    HorizonPolyline,
    TrajectoryPolyline,
)
from minilink.planning.spatial.scene import Scene


class TestOverlayValidation(unittest.TestCase):
    def test_rejects_raw_scene(self):
        scene = Scene(obstacles=[GeomBox(np.array([0.0, 0.0]), np.array([1.0, 1.0]))])
        with self.assertRaisesRegex(TypeError, "as_visualizer"):
            require_overlay(scene)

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


class TestTrajectoryPolyline(unittest.TestCase):
    def test_prefix_window_grows_with_playback_time(self):
        traj = Trajectory(
            t=np.array([0.0, 1.0, 2.0, 3.0]),
            x=np.array(
                [
                    [0.0, 1.0, 2.0, 3.0],
                    [0.0, 0.2, 0.1, 0.0],
                    np.zeros(4),
                    np.full(4, 5.0),
                    np.zeros(4),
                    np.zeros(4),
                ]
            ),
            u=np.zeros((2, 4)),
        )
        prim = TrajectoryPolyline(traj, window="prefix")
        pts_early = prim.compute_pts(1.0)
        pts_late = prim.compute_pts(2.5)
        self.assertEqual(pts_early.shape[0], 2)
        self.assertEqual(pts_late.shape[0], 3)


class TestAnimatorOverlays(unittest.TestCase):
    def test_merges_overlay_primitives(self):
        sys = DynamicSystem(0)
        history = SceneHistory(
            reference=CustomLine([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], color="k")
        )
        frame = Animator(sys).resolve_frame(
            np.array([]),
            np.array([]),
            0.0,
            kinematic=sys.get_kinematic_geometry(),
            overlays=[history],
        )
        self.assertEqual(len(frame["primitives"]), 1)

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


import pytest
from minilink.graphical.animation.primitives import Point
from minilink.graphical.animation.primitives import CustomLine
from minilink.graphical.animation.renderers.meshcat_renderer import (
    MeshcatCanvas,
    MeshcatRenderer,
    _import_meshcat,
    camera_eye_position,
    camera_world_shift,
    flipbook_pages,
    fold_growing_prefix,
    page_visibility,
    polyline_strip_mesh,
)
from minilink.core.options import import_pygame
from minilink.graphical.animation.renderers.pygame_renderer import (
    PygameCanvas,
)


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


class TestMeshcatPolylineStrip(unittest.TestCase):
    def test_solid_ground_line_is_lifted_ribbon(self):
        mesh = polyline_strip_mesh(
            [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
            linewidth=2.0,
            style="-",
        )
        self.assertIsNotNone(mesh)
        vertices, faces = mesh
        self.assertGreaterEqual(len(vertices), 8)
        self.assertGreaterEqual(len(faces), 2)
        self.assertGreater(float(np.min(vertices[:, 2])), 0.0)

    def test_dashed_style_leaves_a_gap(self):
        dashed = polyline_strip_mesh(
            [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
            linewidth=1.0,
            style="--",
            dash_unit=0.2,
        )
        xs = dashed[0][:, 0]
        # "--" is 2 on / 1.25 off → first on [0, 0.4], first gap (0.4, 0.65).
        self.assertTrue(np.any(xs < 0.2))
        self.assertFalse(np.any(np.abs(xs - 0.52) < 0.06))

    def test_matplotlib_dash_tuple_is_honored(self):
        mesh = polyline_strip_mesh(
            [[0.0, 0.0, 0.0], [3.0, 0.0, 0.0]],
            linewidth=1.1,
            style=(0, (5, 4)),
        )
        self.assertIsNotNone(mesh)
        self.assertGreater(len(mesh[1]), 0)

    def test_short_polyline_is_skipped(self):
        self.assertIsNone(polyline_strip_mesh([[0.0, 0.0, 0.0]]))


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
    def test_one_primitive_throughout_is_a_single_page(self):
        a = CustomLine([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
        pages = flipbook_pages(_line_frames(a, a, a), 0, key=id)
        self.assertEqual(pages, [(0, 3, a)])

    def test_runs_of_equal_geometry_share_a_page(self):
        a, b = object(), object()
        frames = [{"primitives": [p]} for p in (a, a, b, b, a)]
        pages = flipbook_pages(frames, 0, key=id)
        self.assertEqual(pages, [(0, 2, a), (2, 4, b), (4, 5, a)])

    def test_a_frame_without_the_slot_is_in_no_page(self):
        a = object()
        frames = [{"primitives": [a]}, {"primitives": []}, {"primitives": [a]}]
        pages = flipbook_pages(frames, 0, key=id)
        self.assertEqual(pages, [(0, 1, a), (2, 3, a)])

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

    def test_a_line_that_does_not_grow_keeps_its_pages(self):
        a = CustomLine([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
        b = CustomLine([[0.5, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
        pages = [(0, 1, a), (1, 2, b)]
        self.assertEqual(fold_growing_prefix(pages), pages)

    def test_page_visibility_spans_its_run_and_keys_the_last_frame(self):
        self.assertEqual(page_visibility(0, 6, 6), {0: True, 5: True})
        self.assertEqual(
            page_visibility(2, 4, 6), {0: False, 2: True, 4: False, 5: False}
        )
        self.assertEqual(page_visibility(5, 6, 6), {0: False, 5: True})
        self.assertEqual(page_visibility(0, 1, 6), {0: True, 1: False, 5: False})


class TestMeshcatCamera(unittest.TestCase):
    def test_world_slides_so_the_target_sits_at_the_orbit_origin(self):
        shift = camera_world_shift(camera_matrix(target=(1.0, 2.0, 3.0), scale=4.0))
        np.testing.assert_allclose(shift, [-1.0, -2.0, -3.0])

    def test_eye_sits_on_the_view_out_side_at_the_camera_distance(self):
        # x-z side view: the view-out axis is -y, so the eye is 5 m toward -y,
        # which the viewer's Y-up camera frame writes as +z.
        eye = camera_eye_position(camera_matrix(plot_axes=(0, 2), scale=5.0))
        np.testing.assert_allclose(eye, [0.0, 0.0, 5.0], atol=1e-12)

    def test_top_down_hint_lands_on_the_viewer_default_eye(self):
        eye = camera_eye_position(camera_matrix(scale=np.sqrt(10.0)))
        np.testing.assert_allclose(eye, [3.0, 1.0, 0.0], atol=1e-12)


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


@pytest.mark.optional
@pytest.mark.visualization
class TestVisualizationOptionalImports(unittest.TestCase):
    def test_import_meshcat_reports_extra_when_missing(self):
        try:
            meshcat = _import_meshcat()
        except ImportError as exc:
            self.assertIn("pip install meshcat", str(exc))
        else:
            self.assertTrue(hasattr(meshcat, "Visualizer"))

    def test_import_pygame_reports_extra_when_missing(self):
        try:
            pygame = import_pygame("renderer='pygame'")
        except ImportError as exc:
            self.assertIn("pip install pygame", str(exc))
        else:
            self.assertTrue(hasattr(pygame, "init"))


@pytest.mark.optional
@pytest.mark.visualization
class TestMeshcatOptionalSmoke(unittest.TestCase):
    @pytest.mark.skipif(not _has_meshcat(), reason="meshcat not installed")
    def test_canvas_can_create_point_geometry_without_opening_browser(self):
        canvas = MeshcatCanvas(_FakeMeshcatNode(), is_3d=True)
        canvas.ensure_objects([Point([0.0, 0.0, 0.0])])
        canvas.update_primitive(0, Point([0.0, 0.0, 0.0]), np.eye(4))
        self.assertEqual(canvas._n_slots, 1)
        slot = canvas.scene["p0"]
        self.assertIsNotNone(slot.object)
        self.assertIsNotNone(slot.transform)
        canvas.clear()

    @pytest.mark.skipif(not _has_meshcat(), reason="meshcat not installed")
    def test_canvas_draws_3d_custom_line_as_a_mesh(self):
        import meshcat.geometry as g

        canvas = MeshcatCanvas(_FakeMeshcatNode(), is_3d=True)
        line = CustomLine(
            [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]],
            color="#ef6c00",
            linewidth=2.0,
            style="--",
        )
        canvas.ensure_objects([line])
        obj = canvas.scene["p0"].object
        self.assertIsInstance(obj, g.Mesh)
        self.assertIsInstance(obj.geometry, g.TriangularMeshGeometry)
        canvas.clear()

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
    def test_native_clip_keeps_a_still_rigid_slot_as_one_object(self):
        class _Anim:
            sys = type("S", (), {"name": "dot"})()

        prim = Point([0.0, 0.0, 0.0])
        frames = _line_frames(prim, prim, prim)
        renderer = MeshcatRenderer(_Anim())
        renderer.canvas = canvas = MeshcatCanvas(_FakeMeshcatNode(), is_3d=True)
        animation_obj = renderer._build_meshcat_animation(frames, _schedule(3))
        slot = canvas._base_path(0)
        self.assertIsNotNone(slot.object)
        self.assertEqual(slot.children, {})
        self.assertNotIn(slot.path.lower(), {p.lower() for p in animation_obj.clips})

    @pytest.mark.skipif(not _has_meshcat(), reason="meshcat not installed")
    def test_native_clip_keyframes_the_world_slide(self):
        from minilink.graphical.animation.renderers.timing import AnimationFrameSchedule

        class _Anim:
            sys = type("S", (), {"name": "dot"})()

        prim = Point([0.0, 0.0, 0.0])
        T = np.eye(4)
        targets = [(0.0, 0.0, 0.0), (1.0, 0.5, 0.0), (2.0, 1.0, 0.0)]
        frames = [
            {
                "primitives": [prim],
                "transforms": [T],
                "camera": camera_matrix(target=target, scale=2.0),
                "t": 0.1 * k,
            }
            for k, target in enumerate(targets)
        ]
        schedule = AnimationFrameSchedule(
            nsteps=3, skip_steps=1, interval_ms=33.0, n_frames=3, target_fps=30.0
        )
        renderer = MeshcatRenderer(_Anim())
        renderer.canvas = MeshcatCanvas(_FakeMeshcatNode(), is_3d=True)
        animation_obj = renderer._build_meshcat_animation(frames, schedule)
        clips = {path.lower(): clip for path, clip in animation_obj.clips.items()}
        for path in ("", "/Grid", "/Axes"):
            slide = clips[path].tracks["position"]
            self.assertEqual(slide.frames, [0, 1, 2])
            np.testing.assert_allclose(slide.values, -np.asarray(targets))
        eye = renderer.canvas.vis["/Cameras/default/rotated/<object>"]
        np.testing.assert_allclose(
            eye.properties["position"], camera_eye_position(frames[0]["camera"])
        )

    @pytest.mark.skipif(not _has_meshcat(), reason="meshcat not installed")
    def test_draw_frame_shifts_each_primitive_to_the_camera_target(self):
        class _Anim:
            sys = type("S", (), {"name": "dot"})()

        renderer = MeshcatRenderer(_Anim())
        renderer.canvas = MeshcatCanvas(_FakeMeshcatNode(), is_3d=True)
        camera = camera_matrix(target=(3.0, -1.0, 0.5), scale=2.0)
        renderer.draw_frame(
            [Point([0.0, 0.0, 0.0])], [translation(3.0, -1.0, 0.5)], 0.0, camera
        )
        vis = renderer.canvas.vis
        # the followed point sits on the orbit origin through its own transform;
        # the scene root is not slid, so no frame shows the point ahead of the view
        point = renderer.canvas._base_path(0)
        np.testing.assert_allclose(point.transform[:3, 3], [0.0, 0.0, 0.0], atol=1e-12)
        self.assertNotIn("position", vis.properties)
        for node in (vis["/Grid"], vis["/Axes"]):
            np.testing.assert_allclose(node.properties["position"], [-3.0, 1.0, -0.5])

    @pytest.mark.skipif(not _has_meshcat(), reason="meshcat not installed")
    def test_a_static_frame_prints_nothing(self):
        from unittest import mock

        class _Anim:
            sys = type("S", (), {"name": "dot"})()

        module = "minilink.graphical.animation.renderers.meshcat_renderer"
        renderer = MeshcatRenderer(_Anim())
        renderer.vis = mock.Mock()
        out = io.StringIO()
        with (
            mock.patch(f"{module}.detect_env", return_value="colab"),
            mock.patch("IPython.display.display") as display,
            contextlib.redirect_stdout(out),
        ):
            renderer.present(block=True)
        display.assert_called_once()
        self.assertEqual(out.getvalue(), "")

    @pytest.mark.skipif(not _has_meshcat(), reason="meshcat not installed")
    def test_scene_grid_hint_hides_the_viewer_grid_and_axes(self):
        from unittest import mock

        from minilink.graphical.animation.renderers.timing import AnimationFrameSchedule

        class _Underwater:
            sys = type("S", (), {"name": "net", "scene_grid": False})()

        class _Default:
            sys = type("S", (), {"name": "dot"})()

        prim = Point([0.0, 0.0, 0.0])
        cam = camera_matrix()
        frames = [{"primitives": [prim], "transforms": [np.eye(4)], "camera": cam}]
        schedule = AnimationFrameSchedule(
            nsteps=1, skip_steps=1, interval_ms=33.0, n_frames=1, target_fps=30.0
        )
        # the live viewer and the native clip read the same hint
        live = MeshcatRenderer(_Underwater())
        with mock.patch("meshcat.Visualizer", _FakeMeshcatNode):
            live.open_scene(is_3d=True, show=False, camera=cam)
        native = MeshcatRenderer(_Underwater())
        native.canvas = MeshcatCanvas(_FakeMeshcatNode(), is_3d=True)
        native._build_meshcat_animation(frames, schedule)
        for renderer in (live, native):
            for path in ("/Grid", "/Axes"):
                self.assertIs(renderer.canvas.vis[path].properties["visible"], False)
        # without the hint the viewer keeps its grid and axes
        default = MeshcatRenderer(_Default())
        with mock.patch("meshcat.Visualizer", _FakeMeshcatNode):
            default.open_scene(is_3d=True, show=False, camera=cam)
        for path in ("/Grid", "/Axes"):
            self.assertNotIn("visible", default.canvas.vis[path].properties)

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

    @pytest.mark.skipif(not _has_meshcat(), reason="meshcat not installed")
    def test_export_animation_writes_standalone_html(self):
        import tempfile
        from pathlib import Path

        from minilink.graphical.animation.renderers.timing import AnimationFrameSchedule

        class _Anim:
            sys = type("S", (), {"name": "dot"})()

        prim = Point([0.0, 0.0, 0.0])
        T = np.eye(4)
        cam = camera_matrix()
        frames = [
            {"primitives": [prim], "transforms": [T], "camera": cam, "t": 0.0},
            {"primitives": [prim], "transforms": [T], "camera": cam, "t": 0.1},
        ]
        schedule = AnimationFrameSchedule(
            nsteps=2, skip_steps=1, interval_ms=33.0, n_frames=2, target_fps=30.0
        )
        with tempfile.TemporaryDirectory() as tmp:
            dest = Path(tmp) / "lap.html"
            backend = MeshcatRenderer(_Anim())
            backend.save_clip(Clip(backend, frames, schedule, is_3d=True), dest)
            html = dest.read_text(encoding="utf-8")
            self.assertTrue(dest.is_file())
            self.assertIn("<html", html.lower())
            self.assertGreater(len(html), 100)

    @pytest.mark.skipif(not _has_meshcat(), reason="meshcat not installed")
    def test_exported_page_flips_its_pages_through_the_server(self):
        import base64
        import re
        import tempfile
        from pathlib import Path

        import umsgpack

        class _Anim:
            sys = type("S", (), {"name": "trail"})()

        a = CustomLine([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
        b = CustomLine([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
        with tempfile.TemporaryDirectory() as tmp:
            dest = Path(tmp) / "trail.html"
            backend = MeshcatRenderer(_Anim())
            clip = Clip(backend, _line_frames(a, a, b), _schedule(3), is_3d=True)
            backend.save_clip(clip, dest)
            html = dest.read_text(encoding="utf-8")
        commands = [
            umsgpack.unpackb(base64.b64decode(blob))
            for blob in re.findall(r'base64,([A-Za-z0-9+/=]+)"', html)
        ]
        tracks = {
            animation["path"]: animation["clip"]["tracks"]
            for command in commands
            if command["type"] == "set_animation"
            for animation in command["animations"]
        }
        late_page = "/meshcat/minilink_scene/p0/f2"
        self.assertEqual(
            [(track["name"], track["type"]) for track in tracks[late_page]],
            [(".visible", "boolean")],
        )
        # the page stays hidden in the page itself, before the clip plays
        self.assertIn(
            (late_page, "visible", False),
            [
                (c["path"], c["property"], c["value"])
                for c in commands
                if c["type"] == "set_property"
            ],
        )


@pytest.mark.optional
@pytest.mark.visualization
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

    @pytest.mark.skipif(not _has_pygame(), reason="pygame not installed")
    def test_canvas_draws_point_to_surface(self):
        pygame = import_pygame("renderer='pygame'")
        pygame.init()
        try:
            surface = pygame.Surface((100, 100))
            canvas = PygameCanvas(surface, scale=1.0, is_3d=False)
            canvas.draw_primitive(Point([0.0, 0.0, 0.0]), np.eye(4), pygame)
        finally:
            pygame.quit()


import pytest
from minilink.graphical.signals import (
    signal_figure,
    open_time_signal_plot,
    plot_time_signals,
    resolve_plot_signals,
)
from minilink.simulation.simulator import Simulator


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

    def test_plotting_import_is_quiet(self):
        import minilink.graphical.signals as signals

        interactive = plt.isinteractive()
        stream = io.StringIO()
        with contextlib.redirect_stdout(stream):
            importlib.reload(signals)
        self.assertEqual(stream.getvalue(), "")
        self.assertEqual(plt.isinteractive(), interactive)

    def test_reconstruct_internal_signals(self):
        self.assertFalse(self.traj.has_signal("step:y"))
        traj_plus = self.diagram.reconstruct_internal_signals(self.traj)
        self.assertTrue(traj_plus.has_signal("step:y"))
        self.assertTrue(traj_plus.has_signal("controller:u"))
        self.assertTrue(traj_plus.has_signal("plant:y"))
        n_pts = len(self.traj.t)
        self.assertEqual(traj_plus.signal("controller:u").shape, (1, n_pts))

    def test_plot_time_signals_does_not_crash(self):
        from minilink.graphical.common.environment import override_env

        override_env("jupyter")
        self.addCleanup(override_env, None)
        result = plot_time_signals(
            self.diagram,
            self.traj,
            signals=("x", "controller:u", "plant:y"),
            show=False,
        )
        self.assertIsNotNone(result.figure)
        plt.close(result.figure)

    def test_plot_time_signals_accepts_subsystem_port_tuples(self):
        from minilink.graphical.common.environment import override_env

        override_env("jupyter")
        self.addCleanup(override_env, None)
        result = plot_time_signals(
            self.diagram,
            self.traj,
            signals=("x", (self.ctl, "u"), (self.sys, "y")),
            show=False,
        )
        self.assertIsNotNone(result.figure)
        plt.close(result.figure)

    def test_plot_time_signals_accepts_single_subsystem_port_pair(self):
        from minilink.graphical.common.environment import override_env

        override_env("jupyter")
        self.addCleanup(override_env, None)
        result = plot_time_signals(
            self.diagram, self.traj, signals=(self.sys, "y"), show=False
        )
        self.assertIsNotNone(result.figure)
        plt.close(result.figure)

    def test_a_block_nested_in_a_sub_diagram_is_plotted_by_identity(self):
        from minilink.control.impedance import Impedance
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        pendulum = Pendulum()
        pendulum.x0 = np.array([0.3, 0.0])
        outer = DiagramSystem()
        outer.add_subsystem(Impedance() @ pendulum, "loop")
        traj = outer.compute_trajectory(tf=0.5, verbose=False)

        spec = signal_figure(outer, traj, signals=((pendulum, "y"),))
        values = np.vstack([panel.layers[0].y for panel in spec.panels])
        np.testing.assert_allclose(
            values, traj.x
        )  # the static controller adds no state
        with self.assertRaisesRegex(ValueError, "not part of this diagram"):
            signal_figure(outer, traj, signals=((Pendulum(), "y"),))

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

    def test_plot_trajectory_computes_missing_trajectory_then_plots(self):
        sys = Integrator()
        result = sys.plot_trajectory(show=False)
        self.assertEqual(result.renderer, "matplotlib")
        self.assertIsNotNone(result.figure)
        self.assertIsNotNone(sys.traj)
        plt.close(result.figure)

    def test_resolve_plot_signals_leaf_integrator(self):
        self.assertEqual(resolve_plot_signals(self.sys), ("x", "u"))

    def test_resolve_plot_signals_closed_loop_diagram(self):
        self.assertEqual(
            resolve_plot_signals(self.diagram), ("x", "step:y", "controller:u")
        )

    def test_resolve_plot_signals_lqr_at_cartpole(self):
        from minilink.control.design import lqr
        from minilink.dynamics.catalog.pendulum.cartpole import CartPole

        plant = CartPole()
        controller = lqr(
            plant,
            np.diag([1.0, 10.0, 1.0, 1.0]),
            np.array([[0.1]]),
            x_bar=[0.0, np.pi, 0.0, 0.0],
        )
        diagram = controller @ plant
        signals = resolve_plot_signals(diagram)
        self.assertEqual(signals[0], "x")
        self.assertTrue(signals[1].endswith(":u"))

    def test_resolve_plot_signals_series_into_closed_loop(self):
        from minilink.blocks.sources import Step
        from minilink.control.impedance import Impedance
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        diagram = Step(final_value=[1.0], step_time=0.0) >> Impedance() @ Pendulum()
        self.assertEqual(resolve_plot_signals(diagram), ("x", "Step:y", "controller:u"))

    def test_resolve_plot_signals_dynamic_controller(self):
        from minilink.blocks.sources import Step
        from minilink.control.siso import PID
        from minilink.dynamics.catalog.equations.integrators import DoubleIntegrator

        diagram = (
            Step(final_value=[1.0], step_time=0.0)
            >> PID(ports="reference") @ DoubleIntegrator()
        )
        self.assertEqual(resolve_plot_signals(diagram), ("x", "Step:y", "controller:u"))

    def test_plot_trajectory_uses_default_signals_for_closed_loop(self):
        from minilink.graphical.common.environment import override_env

        override_env("jupyter")
        self.addCleanup(override_env, None)
        result = self.diagram.plot_trajectory(self.traj, show=False)
        self.assertIsNotNone(result.figure)
        plt.close(result.figure)

    def test_signal_spec_resolves_core_and_extra_signals(self):
        traj = Trajectory(
            t=np.array([0.0, 1.0]),
            x=np.array([[0.0, 1.0]]),
            u=np.array([[1.0, 1.0]]),
            signals={"extra": np.ones((2, 2))},
        )
        spec = signal_figure(self.sys, traj, signals=("x", "u", "extra"))
        labels = [panel.layers[0].label for panel in spec.panels]
        self.assertIn("x[0]", labels)
        self.assertIn("u[0]", labels)
        self.assertIn("extra[0]", labels)
        self.assertIn("extra[1]", labels)

    def test_signal_spec_assigns_distinct_tier_colors(self):
        traj_plus = self.diagram.reconstruct_internal_signals(self.traj)
        spec = signal_figure(
            self.diagram, traj_plus, signals=("x", "step:y", "controller:u")
        )
        # The state first, then the source's output, then the controller's command
        colors = [panel.layers[0].color for panel in spec.panels]
        state, source, command = colors[0], colors[-2], colors[-1]
        self.assertNotEqual(state, source)
        self.assertNotEqual(source, command)
        self.assertNotEqual(state, command)

    def test_signal_spec_plots_an_input_port_by_its_name(self):
        # A port of several components, read from u by its name
        class Arm(System):
            def __init__(self):
                super().__init__()
                self.add_input_port("tau", dim=2, nominal_value=np.zeros(2))
                self.add_input_port("f", dim=3, nominal_value=np.zeros(3))

        u = np.arange(10.0).reshape(5, 2)
        traj = Trajectory(t=np.array([0.0, 1.0]), x=np.zeros((0, 2)), u=u)
        spec = signal_figure(Arm(), traj, signals=("f",))

        self.assertEqual(len(spec.panels), 3)
        np.testing.assert_array_equal(spec.panels[0].layers[0].y, u[2])
        np.testing.assert_array_equal(spec.panels[2].layers[0].y, u[4])

    def test_unknown_signal_reports_available_names(self):
        with self.assertRaisesRegex(ValueError, "controller:u"):
            signal_figure(self.diagram, self.traj, signals=("missing",))

    def test_live_time_signal_plot_reuses_artists(self):
        traj0 = Trajectory(
            t=np.array([0.0, 1.0]), x=np.array([[0.0, 1.0]]), u=np.array([[1.0, 1.0]])
        )
        traj1 = Trajectory(
            t=np.array([0.0, 1.0]), x=np.array([[0.0, 0.5]]), u=np.array([[0.5, 0.5]])
        )
        handle = open_time_signal_plot(self.sys, traj0, signals=("x", "u"), show=False)
        try:
            fig_id = id(handle.fig)
            line_ids = [id(line) for line in handle.lines]
            handle.update(traj1)
            self.assertEqual(id(handle.fig), fig_id)
            self.assertEqual([id(line) for line in handle.lines], line_ids)
            np.testing.assert_allclose(
                handle.lines[0].get_ydata(), np.array([0.0, 0.5])
            )
        finally:
            handle.close()


from types import SimpleNamespace
from minilink.core.kinematics import identity, translation
from minilink.graphical.animation import Animator, make_renderer
from minilink.graphical.animation.primitives import Point, camera_matrix
from minilink.graphical.animation.renderers.plotly_renderer import (
    PlotlyRenderer,
    _import_plotly,
)
from minilink.graphical.common.plotly_style import (
    PLOTLY_ANIMATION_2D_MARGIN,
    PLOTLY_ANIMATION_HEIGHT,
    PLOTLY_FIG_WIDTH,
)
from minilink.graphical.signals import open_time_signal_plot, plot_time_signals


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


@pytest.mark.plotting
class TestPlotlyRendererOptionalImport(unittest.TestCase):
    def test_import_plotly_reports_extra_when_missing(self):
        try:
            go = _import_plotly()
        except ImportError as exc:
            self.assertIn("pip install plotly", str(exc))
        else:
            self.assertTrue(hasattr(go, "Figure"))

    def testmake_renderer_accepts_plotly(self):
        animator = Animator(DynamicSystem(1, output_dim=1, expose_state=True))
        backend = make_renderer("plotly", animator)
        self.assertIsInstance(backend, PlotlyRenderer)

    def test_plotly_is_not_interactive_loop_backend(self):
        from minilink.simulation.realtime import RealtimeSimulator

        sys = DynamicSystem(1, output_dim=1, expose_state=True)

        with self.assertRaisesRegex(ValueError, "interactive loops"):
            RealtimeSimulator(sys, renderer="plotly", max_steps=1)


@pytest.mark.plotting
class TestPlotlyRenderer(unittest.TestCase):
    def setUp(self):
        pytest.importorskip("plotly")

    def test_static_2d_frame_builds_figure_without_showing(self):
        sys = DynamicSystem(1, input_dim=1, output_dim=1, expose_state=True)
        sys.skin = debug_state_skin
        sys.camera_scale = 10.0  # explicit hint: fixed +-10 window
        animator = Animator(sys)
        backend = PlotlyRenderer(animator)
        x = np.array([0.5])
        u = np.array([1.0])
        frame = animator.resolve_frame(
            x, u, 0.0, kinematic=sys.get_kinematic_geometry()
        )
        backend.open_scene(
            is_3d=False, show=False, camera=frame["camera"], title="Plotly smoke"
        )
        backend.draw_frame(
            frame["primitives"], frame["transforms"], 0.0, frame["camera"]
        )
        fig = backend.present(block=False)
        self.assertEqual(len(fig.data), 2)
        self.assertEqual(fig.data[0].type, "scatter")
        self.assertEqual(fig.layout.width, PLOTLY_FIG_WIDTH)
        self.assertEqual(fig.layout.height, PLOTLY_ANIMATION_HEIGHT)
        self.assertEqual(tuple(fig.layout.xaxis.range), (-10.0, 10.0))
        self.assertEqual(tuple(fig.layout.yaxis.range), (-10.0, 10.0))

    def test_static_xy_camera_keeps_geometry_in_world_coordinates(self):
        sys = DynamicSystem(0)
        animator = Animator(sys)
        backend = PlotlyRenderer(animator)
        camera = camera_matrix(target=(10.0, 3.0, 0.0), scale=4.0)
        backend.open_scene(
            is_3d=False, show=False, camera=camera, title="Plotly camera"
        )
        backend.draw_frame([Point()], [translation(10.0, 3.0, 0.0)], 0.0, camera)
        fig = backend.present(block=False)
        self.assertEqual(tuple(fig.layout.xaxis.range), (6.0, 14.0))
        self.assertEqual(tuple(fig.layout.yaxis.range), (-1.0, 7.0))
        np.testing.assert_allclose(np.asarray(fig.data[0].x, dtype=float), [10.0])
        np.testing.assert_allclose(np.asarray(fig.data[0].y, dtype=float), [3.0])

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

    def test_inline_animation_has_expected_frames(self):
        sys = DynamicSystem(1, input_dim=1, output_dim=1, expose_state=True)
        sys.skin = debug_state_skin
        traj = Trajectory(
            t=np.array([0.0, 0.1, 0.2]),
            x=np.array([[0.0, 0.1, 0.2]]),
            u=np.array([[1.0, 1.0, 1.0]]),
        )
        fig = (
            Animator(sys).animate_simulation(traj, renderer="plotly", show=False).figure
        )
        self.assertEqual(len(fig.data), 2)
        self.assertEqual(len(fig.frames), 3)
        self.assertEqual(len(fig.frames[0].data), 2)
        self.assertEqual(fig.layout.width, PLOTLY_FIG_WIDTH)
        self.assertEqual(fig.layout.height, PLOTLY_ANIMATION_HEIGHT)
        self.assertEqual(fig.layout.margin.b, PLOTLY_ANIMATION_2D_MARGIN["b"])

    def test_inline_animation_uses_fixed_camera_2d_axes(self):
        sys = DynamicSystem(1, output_dim=1, expose_state=True)
        sys.skin = debug_state_skin
        sys.camera_scale = 10.0  # explicit hint: fixed +-10 window
        traj = Trajectory(
            t=np.array([0.0, 0.1, 0.2]),
            x=np.array([[0.0, 25.0, -5.0]]),
            u=np.zeros((0, 3)),
        )
        fig = (
            Animator(sys).animate_simulation(traj, renderer="plotly", show=False).figure
        )
        self.assertEqual(tuple(fig.layout.xaxis.range), (-10.0, 10.0))
        self.assertEqual(tuple(fig.layout.yaxis.range), (-10.0, 10.0))
        self.assertFalse(fig.layout.xaxis.autorange)
        self.assertFalse(fig.layout.yaxis.autorange)
        self.assertIsNone(fig.frames[0].layout.xaxis.range)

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

    def test_a_plotly_clip_plays_inline_through_a_renderer_that_runs_the_autoplay(self):
        import plotly.io as pio

        from minilink.graphical.animation.renderers.plotly_renderer import (
            inline_renderer_of,
        )

        default = pio.renderers.default
        try:
            pio.renderers.default = "plotly_mimetype+notebook"
            self.assertEqual(inline_renderer_of(pio.renderers), "notebook_connected")
            pio.renderers.default = "colab"
            self.assertIsNone(inline_renderer_of(pio.renderers))
        finally:
            pio.renderers.default = default


@pytest.mark.plotting
class TestPlotlySignalPlot(unittest.TestCase):
    def test_plotly_static_and_live_update(self):
        pytest.importorskip("plotly")
        sys = Integrator_plotly_renderer()
        traj0 = Trajectory(
            t=np.array([0.0, 1.0]), x=np.array([[0.0, 1.0]]), u=np.array([[1.0, 1.0]])
        )
        traj1 = Trajectory(
            t=np.array([0.0, 1.0]),
            x=np.array([[0.0, 0.25]]),
            u=np.array([[0.25, 0.25]]),
        )
        result = plot_time_signals(
            sys, traj0, signals=("x", "u"), renderer="plotly", show=False
        )
        self.assertEqual(len(result.figure.data), 2)
        self.assertEqual(result.figure.layout.width, 150 * result.spec.figsize[0])
        handle = open_time_signal_plot(
            sys, traj0, signals=("x", "u"), renderer="plotly", show=False
        )
        handle.update(traj1)
        np.testing.assert_allclose(handle.fig.data[0].y, np.array([0.0, 0.25]))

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

    def test_stacked_figsize_caps_height_for_popup_layout(self):
        from minilink.graphical.common.matplotlib_style import (
            TRAJECTORY_MAX_FIG_HEIGHT_POPUP,
            TRAJECTORY_ROW_HEIGHT,
            trajectory_stack_figsize,
        )

        n = 20
        _, h_tall = trajectory_stack_figsize(n, allow_tall=True)
        self.assertEqual(h_tall, TRAJECTORY_ROW_HEIGHT * n)
        _, h_cap = trajectory_stack_figsize(n, allow_tall=False)
        self.assertEqual(h_cap, TRAJECTORY_MAX_FIG_HEIGHT_POPUP)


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
    def test_planar_arrow_matches_historical_xy_geometry(self):
        pts = arrow_pts((0.0, 0.0), (1.0, 0.0), scale=2.0, head_ratio=0.15)
        self.assertEqual(pts.shape, (5, 3))
        np.testing.assert_allclose(pts[0], [0.0, 0.0, 0.0])
        np.testing.assert_allclose(pts[1], [2.0, 0.0, 0.0])
        self.assertTrue(np.allclose(pts[:, 2], 0.0))

    def test_spatial_axial_and_oblique_arrows(self):
        axial = arrow_pts((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), scale=1.5)
        np.testing.assert_allclose(axial[0], [0.0, 0.0, 0.0])
        np.testing.assert_allclose(axial[1], [0.0, 0.0, 1.5])
        self.assertGreater(np.linalg.norm(axial[2] - axial[1]), 0.0)

        oblique = arrow_pts((1.0, 2.0, 3.0), (1.0, 0.0, 1.0), scale=2.0)
        tip = oblique[1]
        expected_tip = np.array([1.0, 2.0, 3.0]) + 2.0 * np.array([1.0, 0.0, 1.0])
        np.testing.assert_allclose(tip, expected_tip)
        self.assertFalse(np.allclose(oblique[:, 2], oblique[0, 2]))

    def test_near_zero_collapses_and_scale_is_honored(self):
        collapsed = arrow_pts((0.1, -0.2, 0.3), (0.0, 0.0, 0.0))
        self.assertEqual(collapsed.shape, (1, 3))
        np.testing.assert_allclose(collapsed[0], [0.1, -0.2, 0.3])

        arrow = Arrow(base=(0.0, 0.0, 0.0), vector=(0.0, 1.0, 0.0), scale=3.0)
        np.testing.assert_allclose(arrow.pts[1], [0.0, 3.0, 0.0])
        self.assertEqual(arrow.pts.shape[1], 3)

    def test_mismatched_dimensions_raise(self):
        with self.assertRaises(ValueError):
            Arrow(base=(0.0, 0.0), vector=(1.0, 0.0, 0.0))


# Port-map plotting: plot_input_output_map + plot_control_law
#
# Slice-value tests: evaluate a known law through the plotting engine and
# assert the drawn surface matches the textbook expression — the guard for
# error-space sign conventions (e = r − y, de = vel_d − rate).

from minilink.blocks.nonlinear import Saturation  # noqa: E402
from minilink.control.impedance import Impedance  # noqa: E402
from minilink.control.modelbased import ComputedTorque  # noqa: E402
from minilink.control.siso import P  # noqa: E402
from minilink.control.siso import PID  # noqa: E402
from minilink.control.state import StateFeedback  # noqa: E402
from minilink.dynamics.catalog.pendulum.pendulum import Pendulum  # noqa: E402
from minilink.graphical import port_map  # noqa: E402


class TestPlotInputOutputMap(unittest.TestCase):
    def test_saturation_line_values(self):
        sat = Saturation(-1.0, 1.0)
        res = sat.plot_input_output_map(bounds=(-2.0, 2.0), show=False)
        line = res.axes.lines[0]
        np.testing.assert_allclose(
            line.get_ydata(), np.clip(line.get_xdata(), -1.0, 1.0)
        )
        plt.close(res.figure)

    def test_params_override_and_existing_ax(self):
        sat = Saturation(-1.0, 1.0)
        fig, ax = plt.subplots()
        res = sat.plot_input_output_map(
            bounds=(-2.0, 2.0),
            params={"lower": -0.5, "upper": 0.5},
            ax=ax,
            show=False,
        )
        self.assertIs(res.axes, ax)
        line = ax.lines[0]
        np.testing.assert_allclose(
            line.get_ydata(), np.clip(line.get_xdata(), -0.5, 0.5)
        )
        plt.close(fig)

    def test_two_axes_heatmap(self):
        from minilink.blocks.routing import Mux

        mux = Mux(dims=(1, 1))
        res = mux.plot_input_output_map(
            in_port="in0", bounds=(-1.0, 1.0), grid_shape=(5, 5), show=False
        )
        self.assertIsNotNone(res.figure)
        plt.close(res.figure)

    def test_plotly_draws_the_line_the_heatmap_and_the_surface(self):
        pytest.importorskip("plotly")
        sat = Saturation(-1.0, 1.0)
        line = sat.plot_input_output_map(renderer="plotly", show=False)
        self.assertEqual([type(t).__name__ for t in line.figure.data], ["Scatter"])
        law = StateFeedback(np.array([[3.0, 1.0]]))
        for is_3d, kind in ((False, "Heatmap"), (True, "Surface")):
            res = law.plot_input_output_map(
                x_axis=0,
                y_axis=1,
                grid_shape=(5, 5),
                is_3d=is_3d,
                renderer="plotly",
                show=False,
            )
            self.assertEqual([type(t).__name__ for t in res.figure.data], [kind])


class TestPlotControlLaw(unittest.TestCase):
    def test_error_space_line_values(self):
        prop = P(Kp=2.0, ports="reference")
        res = prop.plot_control_law(bounds=(-1.0, 1.0), show=False)
        line = res.axes.lines[0]
        e = line.get_xdata()
        np.testing.assert_allclose(line.get_ydata(), 2.0 * e)
        self.assertEqual(res.axes.get_xlabel(), "e")
        plt.close(res.figure)

    def test_state_space_surface_values(self):
        K = np.array([[3.0, 1.0]])
        x_bar = np.array([np.pi, 0.0])
        u_bar = np.array([0.5])
        lqr = StateFeedback(K, x_bar=x_bar, u_bar=u_bar)
        spec_bounds = ((0.0, 2 * np.pi), (-4.0, 4.0))
        res = lqr.plot_control_law(bounds=spec_bounds, grid_shape=(5, 5), show=False)
        mesh = res.axes.collections[0]
        U = mesh.get_array().reshape(5, 5)
        x0_vals = np.linspace(0.0, 2 * np.pi, 5)
        x1_vals = np.linspace(-4.0, 4.0, 5)
        for row, x1 in enumerate(x1_vals):
            for col, x0 in enumerate(x0_vals):
                x = np.array([x0, x1])
                expected = u_bar - K @ (x - x_bar)
                self.assertAlmostEqual(U[row, col], expected[0])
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

    def test_modelbased_default_axes_are_qdq(self):
        ct = ComputedTorque(Pendulum())
        res = ct.plot_control_law(grid_shape=(5, 5), show=False)
        self.assertEqual(res.axes.get_xlabel(), "q1")
        self.assertEqual(res.axes.get_ylabel(), "dq1")
        plt.close(res.figure)

    def test_dynamic_law_pins_internal_state_at_x0(self):
        Kp, Ki, Kd, tau = 4.0, 1.0, 0.5, 0.1
        pid = PID(Kp=Kp, Ki=Ki, Kd=Kd, tau=tau, ports="reference")
        res = pid.plot_control_law(bounds=(-1.0, 1.0), show=False)
        line = res.axes.lines[0]
        e = line.get_xdata()
        # x0 = 0: e_int = 0, y_filt = 0, y = -e → dy_filt = -e / tau
        expected = Kp * e - Kd * (-e / tau)
        np.testing.assert_allclose(line.get_ydata(), expected)
        plt.close(res.figure)

    def test_dynamic_law_windup_slice(self):
        Kp, Ki = 4.0, 1.0
        pid = PID(Kp=Kp, Ki=Ki, Kd=0.0, ports="reference")
        res = pid.plot_control_law(
            x_axis=0,
            y_axis=1,
            bounds=((-1.0, 1.0), (-2.0, 2.0)),
            grid_shape=(5, 5),
            show=False,
        )
        self.assertEqual(res.axes.get_xlabel(), "e")
        self.assertEqual(res.axes.get_ylabel(), "e_int0")
        U = res.axes.collections[0].get_array().reshape(5, 5)
        e_vals = np.linspace(-1.0, 1.0, 5)
        e_int_vals = np.linspace(-2.0, 2.0, 5)
        for row, e_int in enumerate(e_int_vals):
            for col, e in enumerate(e_vals):
                self.assertAlmostEqual(U[row, col], Kp * e + Ki * e_int)
        plt.close(res.figure)

    def test_reference_pin_and_3d(self):
        prop = P(Kp=2.0, ports="reference")
        res = prop.plot_control_law(r=np.array([0.5]), bounds=(-1.0, 1.0), show=False)
        line = res.axes.lines[0]
        np.testing.assert_allclose(line.get_ydata(), 2.0 * line.get_xdata())
        plt.close(res.figure)

        lqr = StateFeedback(np.array([[1.0, 1.0]]))
        res = lqr.plot_control_law(
            bounds=((-1.0, 1.0), (-1.0, 1.0)),
            grid_shape=(5, 5),
            is_3d=True,
            show=False,
        )
        self.assertEqual(res.axes.name, "3d")
        plt.close(res.figure)

    def test_undeclared_block_raises_with_hint(self):
        class Bare(System):
            def __init__(self):
                super().__init__()
                self.add_input_port("v", dim=1)
                self.add_input_port("w_in", dim=1)
                self.add_output_port(
                    "w",
                    dim=1,
                    function=lambda x, u, t, params=None: u[:1],
                    dependencies=("v", "w_in"),
                )

        with self.assertRaisesRegex(ValueError, "plot_input_output_map"):
            port_map.plot_control_law(Bare(), show=False)

    def test_solver_block_without_plot_space_refuses(self):
        class SolverLike(System):
            plot_space = None  # a solve call, not a static law

            def __init__(self):
                super().__init__()
                self.add_input_port("y", dim=1)
                self.add_output_port(
                    "u",
                    dim=1,
                    function=lambda x, u, t, params=None: u,
                    dependencies=("y",),
                )

        with self.assertRaisesRegex(ValueError, "not a static map"):
            port_map.plot_control_law(SolverLike(), show=False)

    def test_a_boolean_or_float_axis_is_refused(self):
        sat = Saturation(-1.0, 1.0)
        for axis in (np.bool_(True), 0.0, np.float64(0.0), 0.5):
            with self.subTest(axis=axis):
                with self.assertRaisesRegex(ValueError, "integer component index"):
                    sat.plot_input_output_map(x_axis=axis, show=False)
        res = sat.plot_input_output_map(x_axis=np.int64(0), show=False)
        self.assertEqual(len(res.axes.lines), 1)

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


class TestAutoFitCamera(unittest.TestCase):
    """``camera_scale=None`` fits the view to the drawn geometry (DESIGN §7)."""

    def test_a_backdrop_plane_is_left_out_of_the_fit(self):
        from minilink.graphical.animation.primitives import bounding_points
        from minilink.graphical.catalog import Plane, Rod

        self.assertIsNone(bounding_points(Plane()))
        pts, pad = bounding_points(Rod(length=2.0, radius=0.1))
        self.assertAlmostEqual(float(np.max(np.linalg.norm(pts, axis=1)) + pad), 2.1)

    def test_animation_camera_frames_the_whole_trajectory(self):
        from minilink.core.kinematics import translation
        from minilink.graphical.animation.primitives import Box

        class Slider(DynamicSystem):
            def __init__(self):
                super().__init__(1, output_dim=1, expose_state=True)
                self.skin = lambda sys: {"body": [Box(1.0, 1.0, 1.0)]}

            def f(self, x, u, t=0, params=None):
                return np.zeros(1)

            def tf(self, x, u, t=0, params=None):
                return {"body": translation(x[0], 0.0, 0.0)}

        sys = Slider()
        self.assertIsNone(sys.camera_scale)
        traj = Trajectory(
            t=np.array([0.0, 0.1, 0.2]),
            x=np.array([[0.0, 25.0, -5.0]]),
            u=np.zeros((0, 3)),
        )
        animator = Animator(sys)
        schedule = trajectory_frame_schedule(traj, 1.0)
        frames = animator.build_frames(
            traj, schedule, kinematic=sys.get_kinematic_geometry(), camera_override=None
        )
        cameras = [frame["camera"] for frame in frames]
        self.assertTrue(all(np.array_equal(c, cameras[0]) for c in cameras))
        target, scale = cameras[0][:3, 3], cameras[0][3, 3]
        self.assertAlmostEqual(target[0], 10.0, places=6)  # midpoint of [-5, 25]
        self.assertGreater(scale, 15.0)  # half-span (15 + box radius) with margin
        self.assertLess(scale, 20.0)

    def test_explicit_hint_wins_over_auto_fit(self):
        sys = DynamicSystem(1, output_dim=1, expose_state=True)
        sys.skin = debug_state_skin
        sys.camera_scale = 3.0
        frame = Animator(sys).resolve_frame(
            np.array([25.0]), np.array([]), 0.0, kinematic=sys.get_kinematic_geometry()
        )
        self.assertEqual(frame["camera"][3, 3], 3.0)


class TestAnimationFrameSchedule(unittest.TestCase):
    """Playback subsamples the trajectory and always ends on its final sample."""

    def test_last_frame_is_the_final_sample(self):
        from minilink.graphical.animation.renderers.timing import sim_index_for_frame

        for n in (2, 1000, 1001, 10001):
            traj = Trajectory(
                t=np.linspace(0.0, 10.0, n), x=np.zeros((1, n)), u=np.zeros((0, n))
            )
            schedule = trajectory_frame_schedule(traj, 1.0)
            last = sim_index_for_frame(schedule.n_frames - 1, schedule)
            before_last = sim_index_for_frame(schedule.n_frames - 2, schedule)
            self.assertEqual(last, n - 1, msg=f"n={n}")
            self.assertLess(before_last, n - 1, msg=f"n={n}")

    def test_one_sample_trajectory_is_one_still_frame(self):
        traj = Trajectory(
            t=np.array([0.0]), x=np.array([[1.0], [0.0]]), u=np.zeros((1, 1))
        )
        schedule = trajectory_frame_schedule(traj, 1.0)
        self.assertEqual(schedule.n_frames, 1)
        self.assertGreater(schedule.interval_ms, 0.0)
        Pendulum().animate(traj, show=False)

    def test_zero_duration_trajectory_shows_every_sample(self):
        from minilink.graphical.animation.renderers.timing import sim_index_for_frame

        traj = Trajectory(
            t=np.zeros(3),
            x=np.array([[1.0, 1.1, 1.2], [0.0, 0.0, 0.0]]),
            u=np.zeros((1, 3)),
        )
        schedule = trajectory_frame_schedule(traj, 1.0)
        self.assertEqual(schedule.n_frames, 3)
        self.assertEqual(sim_index_for_frame(schedule.n_frames - 1, schedule), 2)
        Pendulum().animate(traj, show=False)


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


def catalog_skins():
    from minilink import KinematicBicycle, UR5Manipulator
    from minilink.graphical.catalog import car_skin_2d, ur5_skin

    return [
        (KinematicBicycle, car_skin_2d),
        (UR5Manipulator, ur5_skin),
    ]


def test_each_catalog_skin_draws_on_the_frames_its_plant_places():
    from minilink.graphical.animation.primitives import GraphicPrimitive

    for plant_class, skin in catalog_skins():
        plant = plant_class()
        frames = plant.tf(plant.x0, np.zeros(plant.m), 0.0)
        look = skin(plant)

        # A skin is (plant) -> {frame: [primitive]}: the frames of tf, or the world
        assert set(look) <= set(frames) | {"world"}, plant_class.__name__
        assert all(isinstance(p, GraphicPrimitive) for ps in look.values() for p in ps)


def test_the_line_primitives_span_what_their_docstrings_state():
    from minilink.graphical.catalog import ground_line, spring_between, spring_line

    # The ground: a backdrop of span L at height y
    ground = ground_line(length=4.0, y=-1.0)
    np.testing.assert_allclose(ground.pts, [[-2.0, -1.0, 0.0], [2.0, -1.0, 0.0]])
    assert ground.camera_fit is False

    # The unit spring: from x = 0 to x = 1, 2·coils + 1 coil vertices within ±amplitude
    spring = spring_line(coils=4, amplitude=0.2)
    assert spring.pts[0, 0] == 0.0 and spring.pts[-1, 0] == 1.0
    assert len(spring.pts) == 2 * 4 + 1 + 4 and np.max(np.abs(spring.pts[:, 1])) == 0.2

    # The spring between two points: its ends pinned on them
    coil = spring_between([0.0, 0.0], [3.0, 4.0])
    np.testing.assert_allclose(coil.pts[0], [0.0, 0.0, 0.0])
    np.testing.assert_allclose(coil.pts[-1], [3.0, 4.0, 0.0])


def test_the_solid_primitives_hold_their_declared_extents():
    from minilink.graphical.catalog import ExtrudedPolygon, wheel_box

    # A wheel: a flat box of the given length and width
    wheel = wheel_box(length=0.5, width=0.2)
    assert (wheel.length_x, wheel.length_y) == (0.5, 0.2)

    # An extruded polygon: its outline on z = ∓h/2, the closing repeat dropped
    prism = ExtrudedPolygon([[0, 0], [1, 0], [0, 1], [0, 0]], height=2.0)
    vertices = prism.vertices_local()
    assert vertices.shape == (6, 3)
    np.testing.assert_allclose(vertices[:3, 2], -1.0)
    np.testing.assert_allclose(vertices[3:, 2], 1.0)


def test_the_poses_place_a_unit_primitive_between_two_points():
    from minilink.graphical.catalog import link_pose_3d, point_pose, segment_pose_2d

    p0 = np.array([1.0, 2.0, 0.5])
    p1 = np.array([1.0, 5.0, 4.5])

    # The rod's pose: a rotation (orthonormal, det +1) at p0, its −y along p1 − p0
    T = link_pose_3d(p0, p1)
    R = T[:3, :3]
    np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-12)
    assert np.linalg.det(R) == pytest.approx(1.0)
    np.testing.assert_allclose(T[:3, 3], p0)
    np.testing.assert_allclose(-R[:, 1], (p1 - p0) / 5.0, atol=1e-12)

    # A point's pose: the identity rotation, the point lifted to z = 0
    np.testing.assert_allclose(point_pose([1.0, 2.0])[:3, 3], [1.0, 2.0, 0.0])

    # The planar segment: (0, 0) ↦ p0 and (1, 0) ↦ p1
    S = segment_pose_2d([1.0, 1.0], [4.0, 5.0])
    np.testing.assert_allclose(S @ [0.0, 0.0, 0.0, 1.0], [1.0, 1.0, 0.0, 1.0])
    np.testing.assert_allclose(S @ [1.0, 0.0, 0.0, 1.0], [4.0, 5.0, 0.0, 1.0])


def test_a_rendered_frame_is_on_its_figure_and_saves_as_an_image(tmp_path):
    from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

    still = Pendulum().render(np.array([1.0, 0.0]), np.array([0.0]), 0.5, show=False)
    ax = still.figure.axes[0]
    assert ax.lines or ax.patches or ax.collections
    assert still.save(tmp_path / "still.png").stat().st_size > 0
    plt.close("all")


class TestKinematicGeometryBuiltOnce(unittest.TestCase):
    """A session builds kinematic geometry once, a diagram's subsystems included."""

    def test_a_diagram_subsystem_builds_its_skin_once_over_the_frames(self):
        calls = []

        def counted_skin(plant):
            calls.append(plant)
            return {"world": [Point()]}

        plant = DynamicSystem(1, output_dim=1, expose_state=True)
        plant.skin = counted_skin
        diagram = DiagramSystem()
        diagram.add_subsystem(plant, "plant")
        animator = Animator(diagram)

        # The diagram's per-frame geometry holds no kinematic geometry
        dynamic = diagram.get_dynamic_geometry(np.zeros(1), np.zeros(diagram.m))
        self.assertEqual(dynamic, {})
        self.assertEqual(len(calls), 0)

        frames = [
            animator.resolve_frame(
                np.array([float(k)]),
                np.zeros(diagram.m),
                0.1 * k,
                kinematic=animator.kinematic_geometry(),
            )
            for k in range(5)
        ]

        self.assertEqual(len(calls), 1)
        self.assertEqual(len(frames[0]["primitives"]), 1)
        self.assertIs(frames[0]["primitives"][0], frames[4]["primitives"][0])


@pytest.mark.optional
@pytest.mark.visualization
class TestMeshcatFastPaths(unittest.TestCase):
    """The batched forms give what Meshcat's one-at-a-time forms give."""

    def setUp(self):
        if not _has_meshcat():
            self.skipTest("meshcat not installed")

    def poses(self):
        import meshcat.transformations as tf

        rng = np.random.default_rng(0)
        poses = [np.eye(4), tf.rotation_matrix(np.pi, [0.0, 0.0, 1.0])]
        for _ in range(20):
            T = tf.random_rotation_matrix(rng.random(3))
            T[:3, 3] = rng.normal(size=3)
            poses.append(T)

        return np.stack(poses)

    def test_pose_quaternions_match_the_viewer_conversion(self):
        from meshcat.animation import js_quaternion

        from minilink.graphical.animation.renderers.meshcat_renderer import (
            pose_quaternions,
        )

        poses = self.poses()
        expected = np.array([js_quaternion(T) for T in poses])
        np.testing.assert_array_equal(pose_quaternions(poses), expected)

    def test_a_pose_command_packs_to_the_same_bytes(self):
        import umsgpack
        from meshcat.commands import SetTransform
        from meshcat.path import Path

        from minilink.graphical.animation.renderers.meshcat_renderer import (
            pose_message,
        )

        heads = {}
        for T in self.poses():
            command = SetTransform(T, Path(("meshcat", "minilink_scene", "p3")))
            data = command.lower()
            kind, address, packed = pose_message(command, heads, umsgpack.packb)
            self.assertEqual(kind, data["type"].encode("utf-8"))
            self.assertEqual(address, data["path"].encode("utf-8"))
            self.assertEqual(packed, umsgpack.packb(data))


class TestMatplotlibLayeredFrames(unittest.TestCase):
    """A clip's frames drawn in layers are the frames full draws of the figure give."""

    def players_of(self, system, traj):
        import itertools
        import uuid
        from unittest import mock

        from minilink.graphical.animation.renderers.matplotlib_renderer import (
            player_html,
        )

        result = system.animate(traj, renderer="matplotlib", show=False)
        fig, ani = result.clip.built()
        fps = 1000.0 / result.clip.schedule.interval_ms
        players = []
        for layers in (None, result.clip.backend.clip_layers):
            # the player names its page elements by a random id
            ids = (uuid.UUID(int=i) for i in itertools.count())
            with mock.patch("uuid.uuid4", lambda ids=ids: next(ids)):
                players.append(player_html(ani, layers=layers, fps=fps))
        plt.close(fig)

        return players

    def test_the_player_is_the_same_on_a_still_view(self):
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        pendulum = Pendulum()
        pendulum.x0 = np.array([2.0, 0.0])
        traj = pendulum.compute_trajectory(tf=0.5)

        full, layered = self.players_of(pendulum, traj)

        self.assertTrue(full == layered)

    def test_the_player_is_the_same_when_the_view_moves(self):
        class Slider(DynamicSystem):
            def __init__(self):
                super().__init__(1)
                self.skin = debug_state_skin
                self.camera_scale = 2.0
                self.camera_follow_frame = "body"

            def f(self, x, u, t=0, params=None):
                return np.ones(1)

            def tf(self, x, u, t=0, params=None):
                return {"body": translation(x[0], 0.0, 0.0)}

        slider = Slider()
        # the body moves, stands still, moves again: full draws and layered ones
        positions = [0.0, 0.5, 1.0, 1.0, 1.0, 1.0, 1.5, 2.0, 2.0, 2.0]
        traj = Trajectory(
            t=np.linspace(0.0, 0.3, 10),
            x=np.array([positions]),
            u=np.zeros((0, 10)),
        )

        full, layered = self.players_of(slider, traj)

        self.assertTrue(full == layered)


class TestGifClipPalette(unittest.TestCase):
    def test_frames_share_one_palette_and_keep_their_few_colours(self):
        from PIL import Image

        from minilink.graphical.animation.renderers.matplotlib_frames import (
            frames_on_one_palette,
        )

        colours = [(255, 255, 255), (0, 0, 0), (200, 30, 30), (30, 60, 200)]
        frames = []
        for k in range(8):
            pixels = np.zeros((6, 8, 3), dtype=np.uint8)
            pixels[:] = colours[0]
            pixels[k % 6, :] = colours[1 + k % 3]
            frames.append(Image.fromarray(pixels, mode="RGB"))

        indexed = frames_on_one_palette(frames)

        self.assertEqual(len(indexed), len(frames))
        self.assertTrue(all(image.mode == "P" for image in indexed))
        self.assertTrue(
            all(image.getpalette() == indexed[0].getpalette() for image in indexed)
        )
        for frame, image in zip(frames, indexed):
            np.testing.assert_array_equal(
                np.asarray(image.convert("RGB")), np.asarray(frame)
            )

    def test_a_colour_that_appears_mid_clip_keeps_its_place(self):
        from PIL import Image

        from minilink.graphical.animation.renderers.matplotlib_frames import (
            frames_on_one_palette,
        )

        # More colours than a palette holds, and a disc of a new colour in one frame
        rng = np.random.default_rng(0)
        shades = rng.integers(100, 140, size=(40, 60, 3), dtype=np.uint8)
        frames = []
        for k in range(12):
            pixels = shades.copy()
            if k == 7:
                pixels[5:25, 5:25] = (255, 165, 0)
            frames.append(Image.fromarray(pixels, mode="RGB"))

        indexed = frames_on_one_palette(frames)

        disc = np.asarray(indexed[7].convert("RGB"))[5:25, 5:25].astype(int)
        self.assertLessEqual(np.abs(disc - (255, 165, 0)).max(), 16)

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

    def test_a_figure_with_a_layout_engine_is_drawn_in_full(self):
        pendulum, traj = self.pendulum_run()
        with matplotlib.rc_context({"figure.constrained_layout.use": True}):
            result = pendulum.animate(traj, renderer="matplotlib", show=False)
            fig, ani = result.clip.built()
            layers = result.clip.backend.clip_layers
            full, layered = [], []
            for k in range(len(result.clip.frames)):
                ani._func(k)
                buffer = io.BytesIO()
                fig.savefig(buffer, format="rgba", dpi=fig.dpi)
                full.append(buffer.getvalue())
            layers.open(fig.dpi)
            for k in range(len(result.clip.frames)):
                ani._func(k)
                layered.append(layers.rgba().tobytes())
            layers.close()
            plt.close(fig)

        self.assertTrue(full == layered)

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

    def test_a_video_is_the_same_file_with_and_without_layers(self):
        import tempfile
        from pathlib import Path

        import matplotlib.animation as animation

        from minilink.graphical.animation.renderers.matplotlib_renderer import (
            save_matplotlib_clip,
        )

        if not animation.writers.is_available("ffmpeg"):
            self.skipTest("ffmpeg not installed")
        pendulum, traj = self.pendulum_run()
        result = pendulum.animate(traj, renderer="matplotlib", show=False)
        fig, ani = result.clip.built()
        with tempfile.TemporaryDirectory() as folder:
            full = save_matplotlib_clip(ani, Path(folder, "full.mp4"), 30.0)
            layered = save_matplotlib_clip(
                ani,
                Path(folder, "layered.mp4"),
                30.0,
                layers=result.clip.backend.clip_layers,
            )
            same = full.read_bytes() == layered.read_bytes()
        plt.close(fig)

        self.assertTrue(same)


def _page_commands(html) -> list:
    """The commands a Meshcat page replays: what its server held, in order."""
    import base64
    import re

    import umsgpack

    packed = re.findall(r"data:application/octet-binary;base64,([A-Za-z0-9+/=]+)", html)

    return [umsgpack.unpackb(base64.b64decode(command)) for command in packed]


@pytest.mark.optional
@pytest.mark.visualization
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
