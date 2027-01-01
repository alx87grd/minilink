"""Time-only overlay drawables for composition at ``animate(overlays=[...])``."""

from __future__ import annotations

import numpy as np

from minilink.core.kinematics import translation
from minilink.graphical.animation.primitives import (
    Box,
    Circle,
    CustomLine,
    HorizonPolyline,
    TrajectoryPolyline,
)
from minilink.graphical.animation.visualization import WORLD

__all__ = [
    "Overlay",
    "SceneHistory",
    "BlockOverlay",
    "SceneVisualizer",
    "scene_as_visualizer",
    "require_overlay",
]


###############################################################################
# Public API
###############################################################################


class Overlay:
    """Base overlay: time-only drawable hooks with empty defaults.

    Overlays reuse the same three drawable hooks as :class:`~minilink.core.system.System`
    but are driven by playback time *t* only (no ``x`` / ``u``). The animator resolves
    each overlay with ``tf(t)``, cached ``get_kinematic_geometry()``, and
    ``get_dynamic_geometry(t)``, then concatenates the flat draw lists after the
    primary plant.
    """

    def tf(self, t=0.0, params=None):
        return {}

    def get_kinematic_geometry(self):
        return {}

    def get_dynamic_geometry(self, t=0.0, params=None):
        return {}


class SceneHistory(Overlay):
    """Time-indexed plan/trail/reference polylines (graphics-only, not collision).

    Static layers (e.g. a fixed reference :class:`~minilink.graphical.animation.primitives.CustomLine`)
    live in kinematic geometry. Layers with :meth:`~HorizonPolyline.points_at` /
    :meth:`~TrajectoryPolyline.points_at` are rebuilt each frame in
    ``get_dynamic_geometry(t)``.
    """

    def __init__(self, **layers):
        # The layers: the static ones drawn as they are, the time-indexed ones rebuilt
        self._kinematic = []
        self._dynamic_sources = []
        for primitive in layers.values():
            if primitive is None:
                continue

            if isinstance(primitive, (HorizonPolyline, TrajectoryPolyline)):
                self._dynamic_sources.append(primitive)
            else:
                self._kinematic.append(primitive)

    def tf(self, t=0.0, params=None):
        return {}

    def get_kinematic_geometry(self):
        if not self._kinematic:
            return {}

        return {WORLD: list(self._kinematic)}

    def get_dynamic_geometry(self, t=0.0, params=None):
        if not self._dynamic_sources:
            return {}

        # Each time-indexed layer as the polyline it shows at time t
        lines = []
        for source in self._dynamic_sources:
            pts = source.points_at(t)
            lines.append(
                CustomLine(
                    pts,
                    color=source.color,
                    linewidth=source.linewidth,
                    style=source.style,
                )
            )

        return {WORLD: lines}


class BlockOverlay(Overlay):
    """
    A block's own drawing along a trajectory: its frames and geometry at the input and state it had at the frame's time.

    A sampled loop's animation draws its plant. Another block that draws (a
    sensor's field of view, a path it perceives, a target it tracks) is added as
    this overlay, on the signals of the trajectory it read::

        traj = loop.compute_trajectory(tf=10.0, record=("plant:u", "plant:pose"))
        sensor_view = BlockOverlay(sensor, traj.t, traj.signal("plant:pose"))
        loop.animate(traj, overlays=[sensor_view])

    The block's drawing methods are called at each frame, on those signals; a
    drawing that calls the block's own law evaluates it there. Between two
    samples the block is drawn at the earlier one.

    Parameters
    ----------
    block : System
        The block, its ``tf``, ``get_kinematic_geometry`` and
        ``get_dynamic_geometry`` the drawing.
    t : array, shape ``(N,)``
        The trajectory's times.
    u : array, shape ``(m, N)``
        The block's stacked input at each time.
    x : array, shape ``(n, N)``, optional
        The block's state at each time; a static block has none.
    """

    def __init__(self, block, t, u, x=None):
        # The block and its trajectory: the times, its input and its state at each
        self.block = block
        self.t = np.asarray(t, dtype=float)
        self.u = np.asarray(u, dtype=float)
        self.x = np.zeros((0, self.t.size)) if x is None else np.asarray(x, dtype=float)
        require_block_run(block, self.t, self.u, self.x)

    def sample(self, t):
        """``(x_k, u_k, t_k)``: the block's state and input at the last sample at or before ``t``."""
        # The last sample at or before t, the first one before the simulation starts
        k = np.searchsorted(self.t, t, side="right") - 1
        k = int(np.clip(k, 0, self.t.size - 1))

        return self.x[:, k], self.u[:, k], self.t[k]

    def tf(self, t=0.0, params=None):
        x, u, t_k = self.sample(t)

        return self.block.tf(x, u, t_k)

    def get_kinematic_geometry(self):
        return self.block.get_kinematic_geometry()

    def get_dynamic_geometry(self, t=0.0, params=None):
        x, u, t_k = self.sample(t)

        return self.block.get_dynamic_geometry(x, u, t_k)


class SceneVisualizer(Overlay):
    """Static obstacle skin exported from a collision-first :class:`~minilink.planning.spatial.scene.Scene`."""

    def __init__(self, scene, *, color="#c44e52", opacity=0.45):
        # Every obstacle's primitives, drawn in the world frame
        primitives = []
        for obstacle in scene.obstacles:
            primitives.extend(
                shape_to_primitives(obstacle, color=color, opacity=opacity)
            )

        self._geometry = {WORLD: primitives} if primitives else {}

    def tf(self, t=0.0, params=None):
        return {}

    def get_kinematic_geometry(self):
        return dict(self._geometry)


def require_block_run(block, t, u, x):
    """Refuse a trajectory whose input or state is not the block's size at each of the times."""
    if u.shape != (block.m, t.size):
        raise ValueError(
            f"u is {u.shape}; {block.name!r} reads {block.m} inputs at {t.size} "
            f"times, ({block.m}, {t.size})"
        )
    if x.shape != (block.n, t.size):
        raise ValueError(
            f"x is {x.shape}; {block.name!r} has {block.n} states at {t.size} "
            f"times, ({block.n}, {t.size})"
        )


def require_overlay(overlay) -> None:
    """Refuse a drawable that is not an overlay: a raw scene, a bare system, a missing hook."""
    # Lazy import: the system and scene classes load on first use, not with the overlays
    from minilink.core.system import System
    from minilink.planning.spatial.scene import Scene

    if isinstance(overlay, Scene):
        raise TypeError(
            "Pass scene.as_visualizer(), not a raw planning.Scene, into overlays=[...]."
        )

    if isinstance(overlay, System):
        raise TypeError(
            "A bare system is not an overlay: pass a scene visualizer, a SceneHistory "
            "or a primitive with tf, get_kinematic_geometry and get_dynamic_geometry."
        )

    for method in ("tf", "get_kinematic_geometry", "get_dynamic_geometry"):
        if not callable(getattr(overlay, method, None)):
            raise TypeError(
                f"overlay {type(overlay).__name__!r} is missing callable {method}()."
            )


def scene_as_visualizer(scene, **kwargs):
    """Build a :class:`SceneVisualizer` overlay for *scene*."""
    return SceneVisualizer(scene, **kwargs)


###############################################################################
# Internal machinery
###############################################################################


def shape_to_primitives(shape, *, color, opacity):
    """Map a planning :class:`~minilink.core.geometry.Shape` to graphic primitives."""
    # Lazy import: the core shapes load on first use, not with the overlays
    from minilink.core.geometry import Box as GeomBox
    from minilink.core.geometry import DistanceGrid, Inflated, Union
    from minilink.core.geometry import Sphere as GeomSphere

    # A sphere as a filled circle at its centre, on the plane when it is planar
    if isinstance(shape, GeomSphere):
        center = np.asarray(shape.center, dtype=float)
        if center.size == 2:
            circle = Circle(radius=float(shape.radius), color=color, fill=True)
            circle.local_transform = translation(center[0], center[1], 0.0)
            return [circle]

        sphere = Circle(radius=float(shape.radius), color=color, fill=True)
        sphere.local_transform = translation(center[0], center[1], center[2])
        return [sphere]

    # A box at its centre, 0.1 thick when it is planar
    if isinstance(shape, GeomBox):
        lower = np.asarray(shape.lower, dtype=float)
        upper = np.asarray(shape.upper, dtype=float)
        center = 0.5 * (lower + upper)
        lengths = upper - lower
        box = Box(
            length_x=float(lengths[0]),
            length_y=float(lengths[1]),
            length_z=float(lengths[2]) if lengths.size > 2 else 0.1,
            color=color,
            opacity=opacity,
        )
        box.local_transform = translation(
            center[0], center[1], center[2] if center.size > 2 else 0.0
        )
        return [box]

    # A distance grid as its boundary, the curves where the table is zero
    if isinstance(shape, DistanceGrid):
        return [
            CustomLine(np.column_stack([x, y, np.zeros(len(x))]), color=color)
            for x, y in shape.outlines()
        ]

    # An inflated sphere is the larger sphere; any other inflated shape draws its base
    if isinstance(shape, Inflated):
        if isinstance(shape.base, GeomSphere):
            inflated = GeomSphere(
                center=shape.base.center,
                radius=float(shape.base.radius) + float(shape.radius),
            )
            return shape_to_primitives(inflated, color=color, opacity=opacity)

        return shape_to_primitives(shape.base, color=color, opacity=opacity)

    # A union draws each of its members
    if isinstance(shape, Union):
        out = []
        for member in shape.shapes:
            out.extend(shape_to_primitives(member, color=color, opacity=opacity))
        return out

    raise TypeError(
        f"unsupported obstacle shape for visualization: {type(shape).__name__}"
    )
