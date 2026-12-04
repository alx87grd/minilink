"""The seven shapes a skin is drawn with, and the helpers that return them.

A shape is data in its frame's coordinates: ``outline()`` is the one method the flat
renderers need (its silhouette's points, k×3), the 3-D renderer reads the fields.
``pose`` is a fixed offset within the frame; ``fit=False`` keeps a backdrop or a force
glyph out of the auto-fit camera.
"""

from dataclasses import dataclass, field

import numpy as np


def _eye():
    return np.eye(4)


@dataclass
class Shape:
    color: object = "blue"
    alpha: float = 1.0
    pose: np.ndarray = field(default_factory=_eye)
    fit: bool = True
    kind = "solid"


@dataclass
class Line(Shape):
    points: np.ndarray = None
    width: float = 1.0
    style: object = "-"
    kind = "line"

    def outline(self):
        return points3(self.points)


@dataclass
class Point(Shape):
    position: np.ndarray = (0.0, 0.0, 0.0)
    size: float = 5.0
    kind = "point"

    def outline(self):
        return points3([self.position])


@dataclass
class Circle(Shape):
    radius: float = 1.0
    center: np.ndarray = (0.0, 0.0, 0.0)
    fill: bool = False

    @property
    def kind(self):
        return "solid" if self.fill else "line"

    def outline(self):
        theta = np.linspace(0.0, 2.0 * np.pi, 33)
        ring = np.column_stack([np.cos(theta), np.sin(theta), 0.0 * theta])
        return points3(self.center) + self.radius * ring


@dataclass
class Sphere(Shape):
    radius: float = 1.0
    center: np.ndarray = (0.0, 0.0, 0.0)

    def outline(self):
        theta = np.linspace(0.0, 2.0 * np.pi, 33)
        ring = np.column_stack([np.cos(theta), np.sin(theta), 0.0 * theta])
        return points3(self.center) + self.radius * ring


@dataclass
class Box(Shape):
    size: np.ndarray = (1.0, 1.0, 1.0)
    center: np.ndarray = (0.0, 0.0, 0.0)

    def outline(self):
        corners = np.array(np.meshgrid([-0.5, 0.5], [-0.5, 0.5], [-0.5, 0.5])).reshape(3, -1).T
        return points3(self.center) + corners * np.asarray(self.size, float)


@dataclass
class Cylinder(Shape):
    """Along the z axis of its pose."""

    radius: float = 1.0
    length: float = 1.0
    width: float = None  # a rod: drawn flat as its axis, a line of this width

    @property
    def kind(self):
        return "solid" if self.width is None else "line"

    def outline(self):
        if self.width is not None:
            return np.array([[0.0, 0.0, -0.5 * self.length], [0.0, 0.0, 0.5 * self.length]])
        theta = np.linspace(0.0, 2.0 * np.pi, 17)
        ring = np.column_stack([self.radius * np.cos(theta), self.radius * np.sin(theta)])
        bottom = np.column_stack([ring, np.full(len(ring), -0.5 * self.length)])
        top = np.column_stack([ring, np.full(len(ring), 0.5 * self.length)])
        return np.vstack([bottom, top])


@dataclass
class Mesh(Shape):
    vertices: np.ndarray = None
    faces: np.ndarray = None

    def outline(self):
        return np.asarray(self.vertices, float)


###############################################################################
# Helpers: what a skin draws that is not a shape of its own
###############################################################################


def arrow(base, vector, scale=1.0, head=0.15, **style):
    """A straight arrow from ``base`` along ``scale * vector``: the shaft, then the chevron.

    The barbs are ``tip − d ŝ ± d n̂``, with ``d = head ‖s‖`` and ``n̂ ⟂ ŝ``.
    """
    base, shaft = points3([base])[0], points3([vector])[0] * scale
    length = np.linalg.norm(shaft)
    if length < 1e-12:
        return Line(points=base.reshape(1, 3), fit=False, **style)

    tip = base + shaft
    s = shaft / length
    n = perpendicular(s)
    d = head * length
    points = [base, tip, tip - d * s + d * n, tip, tip - d * s - d * n]

    return Line(points=np.array(points), fit=False, **style)


def torque_arc(sweep, radius=1.0, head=0.4, **style):
    """An arc of ``sweep`` radians at ``radius``, a chevron at its tip."""
    if abs(sweep) < 1e-6:
        return Line(points=np.zeros((1, 3)), fit=False, **style)

    # The arc r (cos φ, sin φ), φ from 0 to the sweep
    n = max(3, int(abs(sweep) / (2.0 * np.pi) * 40))
    phi = np.linspace(0.0, sweep, n)
    arc = np.column_stack([radius * np.cos(phi), radius * np.sin(phi), 0.0 * phi])

    # The chevron: tip ± (d/2) r̂ − (d/2) ŵ, with ŵ the direction of travel
    d = head * radius
    radial = np.array([np.cos(sweep), np.sin(sweep), 0.0])
    travel = np.sign(sweep) * np.array([-np.sin(sweep), np.cos(sweep), 0.0])
    tip = radius * radial
    barbs = [tip + d / 2 * (-radial - travel), tip, tip + d / 2 * (radial - travel)]

    return Line(points=np.vstack([arc, barbs]), fit=False, **style)


def rod(length, radius=0.0, **style):
    """A rod of ``length`` along −y from the frame's origin: a cylinder in 3-D, a line flat."""
    pose = np.array([[1.0, 0, 0, 0], [0, 0, 1, -length / 2], [0, -1, 0, 0], [0, 0, 0, 1]])
    return Cylinder(radius=radius, length=length, pose=pose, **style)


def ground_line(length=20.0, y=0.0, color="black", style="--"):
    """The dashed ground: a backdrop the camera does not fit."""
    points = [[-0.5 * length, y, 0.0], [0.5 * length, y, 0.0]]
    return Line(points=np.array(points), color=color, style=style, fit=False)


def spring_between(p0, p1, coils=6, amplitude=0.12, **style):
    """A zigzag spring from ``p0`` to ``p1``."""
    p0, p1 = points3([p0])[0], points3([p1])[0]
    s = np.linspace(0.0, 1.0, 4 * coils + 1)
    zig = amplitude * np.sin(np.pi * 2 * coils * s) * (s > 0.05) * (s < 0.95)
    d = p1 - p0
    n = perpendicular(d / (np.linalg.norm(d) + 1e-12))
    return Line(points=p0 + np.outer(s, d) + np.outer(zig, n), color="black", **style)


def extruded(polygon_xy, height, center=(0.0, 0.0, 0.0), **style):
    """A convex polygon of the xy plane extruded along z: a ``Mesh``."""
    xy = np.asarray(polygon_xy, float) + np.asarray(center, float)[:2]
    n = len(xy)
    z0, z1 = center[2] - height / 2, center[2] + height / 2
    bottom = np.column_stack([xy, np.full(n, z0)])
    top = np.column_stack([xy, np.full(n, z1)])
    faces = [[0, i + 1, i] for i in range(1, n - 1)] + [[n, n + i, n + i + 1] for i in range(1, n - 1)]
    for i in range(n):
        j = (i + 1) % n
        faces += [[i, j, n + i], [j, n + j, n + i]]
    return Mesh(vertices=np.vstack([bottom, top]), faces=np.array(faces), **style)


def point_pose(p):
    """The translation that places a shape at ``p``."""
    T = np.eye(4)
    T[:3, 3] = points3([p])[0]
    return T


def perpendicular(d):
    """A unit vector ⟂ ``d``: in the plane for a planar ``d``, else a fixed choice."""
    if abs(d[2]) < 1e-12:
        return np.array([-d[1], d[0], 0.0])
    other = np.array([1.0, 0.0, 0.0]) if abs(d[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    n = np.cross(d, other)
    return n / np.linalg.norm(n)


# The names a course notebook calls
Arrow = arrow
Rod = rod
ExtrudedPolygon = extruded


def points3(points):
    """Points as k×3, a planar point on z = 0."""
    p = np.atleast_2d(np.asarray(points, dtype=float))
    if p.shape[1] == 2:
        p = np.column_stack([p, np.zeros(len(p))])
    return p
