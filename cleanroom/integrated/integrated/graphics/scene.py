"""A run turned into what a renderer draws: posed shapes, instant by instant, and the camera."""

from dataclasses import dataclass

import numpy as np

from .shapes import Shape

WORLD = "world"
FPS = 30.0


@dataclass
class Instant:
    t: float
    poses: dict  # frame -> 4x4 world pose
    dynamic: list  # [(shape, 4x4 world pose)]


@dataclass
class Camera:
    target: np.ndarray  # the centre of the view, world
    scale: float  # half-width of the view, metres
    plot_axes: tuple  # the two world axes of a flat drawing
    follow: str | None = None  # a frame the view tracks
    offset: np.ndarray = None  # the target's offset from the followed frame's origin

    def centre(self, poses):
        """The view's centre at an instant: the target, or the followed frame's origin plus the offset."""
        if self.follow is None or self.follow not in poses:
            return self.target
        return poses[self.follow][:3, 3] + self.offset


def static_of(source):
    """The static skin as ``[(shape, frame)]``, read once."""
    return [(shape_of(s), frame) for frame, shapes in source.get_kinematic_geometry().items()
            for s in shapes]


def instant_of(sys, x, u, t, overlays=()):
    """The poses and the per-instant shapes of the system and the overlays at ``(x, u, t)``."""
    poses = {WORLD: np.eye(4)}
    poses.update({k: np.asarray(T, float) for k, T in sys.tf(x, u, t).items()})
    dynamic = posed(sys.get_dynamic_geometry(x, u, t), poses)

    for overlay in overlays:
        overlay_poses = {WORLD: np.eye(4), **overlay.tf(t)}
        poses.update({f"overlay{id(overlay)}:{k}": v for k, v in overlay_poses.items()})
        dynamic += posed(overlay.get_dynamic_geometry(t), overlay_poses)

    return Instant(float(t), poses, dynamic)


def frames_of(sys, traj, *, overlays=(), speed=1.0):
    """The instants drawn when ``traj`` plays at ``speed``, and the wall time between them.

    Every ``skip``-th sample, so that a frame lasts about a thirtieth of a wall second,
    and always the last sample.
    """
    t = np.asarray(traj.t)
    n = len(t)
    skip = 1 if n < 2 or t[-1] == t[0] else max(1, int(np.round(speed / FPS / ((t[-1] - t[0]) / (n - 1)))))
    k = list(range(0, n, skip))
    if k[-1] != n - 1:
        k.append(n - 1)
    interval = 1000.0 / FPS if n < 2 or t[-1] == t[0] else 1000.0 * (t[-1] - t[0]) / (n - 1) * skip / speed

    x = np.asarray(traj.x)
    u = np.asarray(traj.u) if traj.u.shape[0] else np.zeros((sys.m, n))
    frames = [instant_of(sys, x[:, i], u[:, i], t[i], overlays) for i in k]

    return frames, interval


def static_with_overlays(sys, overlays=()):
    """The system's static skin and each overlay's, the overlay frames named apart."""
    static = static_of(sys)
    for overlay in overlays:
        static += [(s, f"overlay{id(overlay)}:{frame}") for s, frame in static_of(overlay)]
    return static


def posed(geometry, poses):
    """``{frame: [shapes]}`` as ``[(shape, world pose)]``."""
    return [(shape_of(s), poses[frame]) for frame, shapes in geometry.items() for s in shapes]


def world_points(shape, pose):
    """A shape's outline in the world, k×3."""
    p = shape.outline()
    T = pose @ shape.pose
    return p @ T[:3, :3].T + T[:3, 3]


def camera_of(sys, static, frames, override=None):
    """``camera=`` when given (a constant 4x4); else the system's hints; else the box of the whole run."""
    if override is not None:
        # The columns name the plot's two world axes, T[3, 3] its half-width
        T = np.asarray(override, float)
        plot_axes = tuple(int(np.argmax(np.abs(T[:3, k]))) for k in (0, 1))
        return Camera(T[:3, 3].copy(), float(T[3, 3]), plot_axes)

    plot_axes = tuple(getattr(sys, "camera_plot_axes", (0, 1)))
    follow = getattr(sys, "camera_follow_frame", None)
    scale = getattr(sys, "camera_scale", None)
    target = np.asarray(getattr(sys, "camera_target", np.zeros(3)), float)
    if scale is not None:
        return Camera(target, float(scale), plot_axes, follow, target)

    # Auto-fit: the box of every drawn body over every instant, padded by a tenth
    points = [world_points(s, inst.poses[f]) for inst in frames for s, f in static if s.fit]
    points += [world_points(s, T) for inst in frames for s, T in inst.dynamic if s.fit]
    if not points:
        return Camera(target, 1.0, plot_axes, follow, target)
    cloud = np.vstack(points)
    lo, hi = cloud.min(axis=0), cloud.max(axis=0)
    centre = 0.5 * (lo + hi)
    half = 0.5 * (hi - lo)[list(plot_axes)].max() * 1.1

    return Camera(centre, max(half, 1e-3), plot_axes, follow, np.zeros(3))


def shape_of(obj):
    """A shape; one of today's primitives goes through the bridge (the plants still draw them)."""
    if isinstance(obj, Shape):
        return obj
    # Borrowed: today's plants hand today's primitives
    from .bridge import as_shape

    return as_shape(obj)
