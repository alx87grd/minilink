"""Workspace solids by their signed distance ``sdf(p)``: negative inside, zero on the surface."""

import functools
from abc import ABC, abstractmethod

import numpy as np

from minilink.core.backends import array_module, guarded_norm
from minilink.core.params import held_params, member_keys, own_params, param_view
from minilink.core.sets import require_box_bounds, require_nonnegative_radius

###############################################################################
# Public API
###############################################################################


class Shape(ABC):
    """
    Base class for workspace solids defined by a signed-distance function.

    A point ``p`` is inside the solid when :meth:`sdf` is negative. The solid
    may depend on time and optional parameters, so the generic signature is
    ``sdf(p, t, params)``. ``params`` is the shape's own numbers (``{}`` for a
    shape with none): ``params=None`` reads them, a tree passed instead moves
    the shape.
    """

    params = own_params()

    @property
    @abstractmethod
    def dim(self) -> int:
        """Workspace dimension (2 or 3)."""
        ...

    @abstractmethod
    def sdf(self, p, t=0.0, params=None):
        """Return the signed distance from ``p`` to the shape surface."""
        ...

    def contains(self, p, t: float = 0.0, params=None) -> bool:
        """Return ``True`` when ``p`` lies inside the solid (``sdf < 0``)."""
        p_arr = np.asarray(p, dtype=float).reshape(-1)
        sdf = self.sdf(p_arr, t, params)
        inside = bool(np.asarray(sdf) < 0.0)

        return inside

    def __or__(self, other: "Shape") -> "Union":
        """Return the union of this shape and ``other`` (``sdf = min``)."""
        return Union((self, other))

    def inflate(self, radius: float) -> "Inflated":
        """Return this shape grown by ``radius`` (Minkowski clearance)."""
        return Inflated(self, float(radius))


class Sphere(Shape):
    """
    Ball ``||p - center|| <= radius`` (a disc in 2-D, a sphere in 3-D).

    Parameters
    ----------
    center : array_like
        Center with shape ``(dim,)``.
    radius : float
        Nonnegative radius.
    """

    def __init__(self, center, radius):
        center = np.asarray(center, dtype=float).reshape(-1).copy()
        radius = float(radius)
        require_nonnegative_radius(radius)

        self.params = {"center": center, "radius": radius}

    center = param_view("center")
    radius = param_view("radius")

    @property
    def dim(self) -> int:
        return int(np.size(self.center))

    def sdf(self, p, t=0.0, params=None):
        params = self.params if params is None else params

        center = params["center"]
        radius = params["radius"]

        # ‖p − c‖ − r, the norm's derivative taken as zero at the centre
        sdf = guarded_norm(p - center) - radius

        return sdf


class Box(Shape):
    """
    Axis-aligned box ``lower <= p <= upper``.

    Parameters
    ----------
    lower, upper : array_like
        Opposite corners with shape ``(dim,)``.
    """

    def __init__(self, lower, upper):
        lower = np.asarray(lower, dtype=float).reshape(-1).copy()
        upper = np.asarray(upper, dtype=float).reshape(-1).copy()
        require_box_bounds(lower, upper)

        self.params = {"lower": lower, "upper": upper}

    lower = param_view("lower")
    upper = param_view("upper")

    @property
    def dim(self) -> int:
        return int(np.size(self.lower))

    def sdf(self, p, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(p)

        lower = params["lower"]
        upper = params["upper"]

        # dᵢ = max(lowerᵢ − pᵢ, pᵢ − upperᵢ), the signed gap to the faces of axis i
        d = xp.maximum(lower - p, p - upper)

        # sdf = ‖max(d, 0)‖ + min(maxᵢ dᵢ, 0): the exterior distance plus the interior depth
        outside = guarded_norm(xp.maximum(d, 0.0))
        inside = xp.minimum(xp.max(d), 0.0)
        sdf = outside + inside

        return sdf


class DistanceGrid(Shape):
    """
    The planar solid where a tabulated signed distance is negative: a map, a costmap, a learned distance.

    The table gives the signed distance at the centres of a grid of square
    cells, placed in the world by the pose of its corner; between four
    centres it is read bilinearly; past the outer centres the edge is held,
    or the distance is ``outside`` when a number is given. The table, the
    grid's pose and the cell's side are numbers: a new map or a moved grid is
    a new ``params``, never a new shape.

    Parameters
    ----------
    values : array_like, shape ``(H, W)``
        The signed distance at the cell centres, rows along the grid's ``y``,
        columns along its ``x``; ``H`` and ``W`` at least 2.
    pose : array_like, shape ``(3,)``
        The grid's frame in the world, ``(x, y, θ)``: its corner, and the
        heading of its ``x`` axis [rad].
    cell : float
        The cells' side.
    outside : float, optional
        The distance read past the outer centres, in place of the edge's.
    """

    def __init__(self, values, pose=(0.0, 0.0, 0.0), cell=0.1, outside=None):
        values = np.asarray(values, dtype=float)
        require_table(values)
        pose = np.asarray(pose, dtype=float).reshape(3).copy()

        # A value outside the table is structure: the leaf is there when given
        self.has_outside = outside is not None

        self.params = {"values": values, "pose": pose, "cell": float(cell)}
        if self.has_outside:
            self.params["outside"] = float(outside)

    values = param_view("values")
    pose = param_view("pose")
    cell = param_view("cell")

    @property
    def dim(self) -> int:
        return 2

    def sdf(self, p, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(p, *params.values())

        values = xp.asarray(params["values"])
        pose = xp.asarray(params["pose"])
        origin = pose[:2]
        theta = pose[2]
        cell = params["cell"]
        H, W = values.shape

        # The point in the grid's frame: q = R(−θ)(p − origin)
        dp = xp.asarray(p, dtype=float) - origin
        c = xp.cos(theta)
        s = xp.sin(theta)
        qx = c * dp[..., 0] + s * dp[..., 1]
        qy = -s * dp[..., 0] + c * dp[..., 1]

        # In cell-centre indices: the centre (j, i) is at q = (i + ½, j + ½) cell
        col = qx / cell - 0.5
        row = qy / cell - 0.5

        # The four centres round the point, held at the table's edge, and the point's place a, b between them
        col_held = xp.clip(col, 0.0, W - 1.0)
        row_held = xp.clip(row, 0.0, H - 1.0)
        i = xp.clip(xp.floor(col_held), 0, W - 2).astype(int)
        j = xp.clip(xp.floor(row_held), 0, H - 2).astype(int)
        a = col_held - i
        b = row_held - j

        # d = (1 − a)(1 − b) d₀₀ + a (1 − b) d₀₁ + (1 − a) b d₁₀ + a b d₁₁
        d = (
            (1.0 - a) * (1.0 - b) * values[j, i]
            + a * (1.0 - b) * values[j, i + 1]
            + (1.0 - a) * b * values[j + 1, i]
            + a * b * values[j + 1, i + 1]
        )

        # A number past the outer centres, when one is given
        if self.has_outside:
            # To a rounding of the turn, so an outer centre reads its table value
            eps = 1e-9
            inside = (
                (col >= -eps)
                & (col <= W - 1.0 + eps)
                & (row >= -eps)
                & (row <= H - 1.0 + eps)
            )
            d = xp.where(inside, d, params["outside"])

        return d

    def outlines(self, level=0.0):
        """
        The closed curves where the tabulated distance is ``level``, in the world: the solid's boundary at 0.

        Each is ``(x, y)``, two arrays; a solid that reaches the table's border
        is closed along it. The curves are those of the table read bilinearly,
        so they are the boundary of what :meth:`sdf` calls inside, on the table.
        """
        # Lazy import: the contour tracer loads on first use, not with the core
        from contourpy import contour_generator

        values = np.asarray(self.values, dtype=float)
        x, y, theta = np.asarray(self.pose, dtype=float)
        cell = float(self.cell)
        H, W = values.shape

        # The table with a free border half a cell out, which closes every curve
        free = max(float(np.max(values)), level) + 1.0
        padded = np.pad(values, 1, constant_values=free)
        columns = np.concatenate([[0.0], np.arange(W) + 0.5, [W]]) * cell
        rows = np.concatenate([[0.0], np.arange(H) + 0.5, [H]]) * cell

        # In the world: p = corner + R(θ) q
        c = np.cos(theta)
        s = np.sin(theta)
        curves = []
        for q in contour_generator(columns, rows, padded).lines(level):
            curves.append(
                (x + c * q[:, 0] - s * q[:, 1], y + s * q[:, 0] + c * q[:, 1])
            )

        return curves


class Union(Shape):
    """
    Union of several shapes, with ``sdf = min`` over the members.

    This is the obstacle-field primitive: a point is occupied when it lies
    inside any member shape. ``params`` holds the members' own trees by class
    name, a repeat numbered, ``{"Sphere": ..., "Sphere_2": ...}``.
    """

    params = held_params(
        "The members' numbers by class name, a repeat numbered (``Sphere``, ``Sphere_2``)."
    )

    def __init__(self, shapes):
        shapes = tuple(shapes)
        require_members(shapes)

        self.shapes = shapes
        self.params = {
            key: shape.params for key, shape in zip(member_keys(shapes), shapes)
        }

    def param_parts(self) -> dict:
        """The members by key: the parts an assignment routes to."""
        return dict(zip(member_keys(self.shapes), self.shapes))

    @property
    def dim(self) -> int:
        return self.shapes[0].dim

    def sdf(self, p, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(p)

        shapes = self.shapes

        # sdf = minᵢ sdfᵢ(p), the nearest member surface, reduced with xp.minimum so it
        # traces under JAX (Python min() would compare traced values and break jit)
        sdf = functools.reduce(
            xp.minimum,
            (
                shape.sdf(p, t, params[key])
                for key, shape in zip(member_keys(shapes), shapes)
            ),
        )

        return sdf


class Inflated(Shape):
    """
    Shape grown outward by ``radius`` (Minkowski sum with a ball).

    Subtracting the radius from a base signed distance gives the clearance for
    a disc-shaped robot, or a safety margin around a hard obstacle. ``params``
    holds ``{"base": the base shape's own numbers, "radius"}``.
    """

    params = held_params('``{"base": the base shape\'s numbers, "radius"}``.')

    def __init__(self, base: Shape, radius: float):
        self.base = base
        self.params = {"base": base.params, "radius": radius}

    radius = param_view("radius")

    def param_parts(self) -> dict:
        """The base shape: the part an assignment routes to."""
        return {"base": self.base}

    @property
    def dim(self) -> int:
        return self.base.dim

    def sdf(self, p, t=0.0, params=None):
        params = self.params if params is None else params

        base = self.base
        base_params = params["base"]
        radius = params["radius"]

        # sdf = sdf_base(p) − r: every surface moves outward by r
        sdf = base.sdf(p, t, base_params) - radius

        return sdf


###############################################################################
# Internal machinery
###############################################################################


def require_table(values):
    """Refuse a table that is not ``(H, W)`` with ``H`` and ``W`` at least 2."""
    if values.ndim != 2 or min(values.shape) < 2:
        raise ValueError(
            f"values must be an (H, W) table, H and W at least 2; got {values.shape}"
        )


def require_members(shapes):
    """Refuse a union of no shapes."""
    if not shapes:
        raise ValueError("Union requires at least one shape")


if __name__ == "__main__":
    disc = Sphere(center=[0.0, 0.0], radius=1.0)
    wall = Box(lower=[2.0, -1.0], upper=[3.0, 1.0])
    field = disc | wall

    print("disc.sdf([0, 0]) =", disc.sdf(np.array([0.0, 0.0])))  # -1.0 inside
    print("disc.sdf([2, 0]) =", disc.sdf(np.array([2.0, 0.0])))  # +1.0 outside
    print("field.sdf([2.5, 0]) =", field.sdf(np.array([2.5, 0.0])))  # inside wall
    print("field.contains([2.5, 0]) =", field.contains([2.5, 0.0]))
