"""The workspace scene, from scratch: a track, a scene, a mounted body, and one probe field.

Two domains, as the textbook draws them. On the workspace, ``p ∈ ℝ²``: a track's distance
``d(p)`` and corridor margin ``w − d(p)``, a scene's clearance ``min_k sdf_k(p)`` and cost
density ``Σ_j ρ_j(p)``. On the state, ``x``: a body's probes ``pᵢ(x) = T_frame(x) cᵢ`` with
radii ``rᵢ``, placed by the plant's own ``tf``. A field of the state reads a workspace query
at each probe and keeps the probe that decides::

    clearance  c(x) = minᵢ (clearance(pᵢ) − rᵢ)
    corridor   m(x) = minᵢ (w − d(pᵢ) − rᵢ)
    distance   e(x) = minᵢ (d(pᵢ) − rᵢ)
    terrain    ρ(x) = maxᵢ density(pᵢ)

Each verb (``scene.clearance_field(body)``, ``track.corridor_field(body)``, …) writes its
equation where it is called; one class, :class:`ProbeField`, carries the probes and the
parameter tree for all four. The tree keeps today's shape: ``{"scene" | "track": …,
"system": …}``, so a problem's path to an obstacle's centre is unchanged.

The shapes (``Sphere``, ``Union``) and the paths (``from_waypoints``) are today's
``minilink.core.geometry``; ``Field`` and the parameter helpers are today's core.
"""

from __future__ import annotations

import numpy as np

from minilink.core.backends import array_module
from minilink.core.fields import Field
from minilink.core.geometry import Shape, Sphere, Union
from minilink.core.kinematics import apply
from minilink.core.params import held_params, member_keys, param_view

###############################################################################
# The workspace: a track and a scene
###############################################################################


class ReferenceTrack:
    """A centerline path with a corridor of half-width ``w`` around it; ``params`` is ``{"path", "half_width"}``."""

    params = held_params('``{"path", "half_width"}``: the centerline\'s numbers and the corridor\'s radius.')

    def __init__(self, path, half_width: float = 1.0):
        if half_width <= 0.0:
            raise ValueError("half_width must be positive")
        self.path = path
        self.params = {"path": path.params, "half_width": half_width}

    half_width = param_view("half_width")

    def param_parts(self) -> dict:
        return {"path": self.path}

    def distance(self, p, t=0.0, params=None):
        """``d(p)``, the distance from ``p`` to the centerline."""
        params = self.params if params is None else params
        return self.path.distance(p, t=t, params=params["path"])

    def corridor_margin(self, p, t=0.0, params=None):
        """``w − d(p)``: positive inside the corridor."""
        params = self.params if params is None else params
        xp = array_module(p)
        return xp.asarray(params["half_width"]) - self.distance(p, t, params)

    def distance_field(self, body) -> Field:
        """``e(x) = minᵢ (d(pᵢ) − rᵢ)``: the probe closest to the centerline decides."""
        return ProbeField(self, "track", body, lambda p, r, t, q: self.distance(p, t, q) - r, "min")

    def corridor_field(self, body) -> Field:
        """``m(x) = minᵢ (w − d(pᵢ) − rᵢ)``: nonnegative in the tube; the probe nearest the wall decides."""
        return ProbeField(self, "track", body, lambda p, r, t, q: self.corridor_margin(p, t, q) - r, "min")


class Scene:
    """Hard obstacles (``Shape``) and soft densities on the workspace; ``params`` is ``{"obstacles", "workspace_fields"}``."""

    params = held_params('``{"obstacles", "workspace_fields"}``: each obstacle\'s and each density\'s numbers by class name.')

    def __init__(self, obstacles=(), workspace_fields=()):
        self.obstacles = tuple(obstacles)
        self.workspace_fields = tuple(workspace_fields)
        self.params = {
            "obstacles": dict(zip(member_keys(self.obstacles), (s.params for s in self.obstacles))),
            "workspace_fields": dict(
                zip(member_keys(self.workspace_fields), (f.params for f in self.workspace_fields))
            ),
        }

    def param_parts(self) -> dict:
        return {
            "obstacles": dict(zip(member_keys(self.obstacles), self.obstacles)),
            "workspace_fields": dict(zip(member_keys(self.workspace_fields), self.workspace_fields)),
        }

    def clearance(self, p, t=0.0, params=None):
        """``min_k sdf_k(p)``: the signed distance to the nearest obstacle."""
        params = self.params if params is None else params
        if not self.obstacles:
            raise ValueError("Scene has no obstacles; clearance is undefined")
        return Union(self.obstacles).sdf(p, t=t, params=params["obstacles"])

    def cost_density(self, p, t=0.0, params=None):
        """``Σ_j ρ_j(p)``: the summed penalty densities, 0 with none."""
        params = self.params if params is None else params
        xp = array_module(p)
        density = xp.asarray(0.0)
        keys = member_keys(self.workspace_fields)
        for key, field in zip(keys, self.workspace_fields):
            density = density + field.density(p, t=t, params=params["workspace_fields"][key])
        return density

    def clearance_field(self, body) -> Field:
        """``c(x) = minᵢ (clearance(pᵢ) − rᵢ)``: nonnegative when every probe disc is free."""
        if not self.obstacles:
            raise ValueError("Scene has no obstacles to build a clearance field")
        return ProbeField(self, "scene", body, lambda p, r, t, q: self.clearance(p, t, q) - r, "min")

    def cost_field(self, body) -> Field:
        """``ρ(x) = maxᵢ density(pᵢ)``: the costliest probe decides."""
        return ProbeField(self, "scene", body, lambda p, r, t, q: self.cost_density(p, t, q), "max")


###############################################################################
# The body: probes mounted on a plant's frames
###############################################################################


def disc(radius: float) -> Sphere:
    """A probe disc of ``radius`` at the frame's origin."""
    return Sphere(np.zeros(2), float(radius))


def point_probe() -> Sphere:
    """A probe of radius zero at the frame's origin."""
    return disc(0.0)


def car_outline(length: float, width: float, *, margin: float = 0.0) -> tuple:
    """A rectangular footprint as eight probes: the four corners, then the four edge midpoints."""
    hl, hw = 0.5 * length, 0.5 * width
    corners = [(hl, hw), (hl, -hw), (-hl, hw), (-hl, -hw), (hl, 0.0), (-hl, 0.0), (0.0, hw), (0.0, -hw)]
    return tuple(Sphere([px, py], margin) for px, py in corners)


class Body:
    """Probe discs bound to frames of ``system.tf``: ``pᵢ(x) = T_frame(x) cᵢ``, radius ``rᵢ``."""

    def __init__(self, system, bindings):
        self.system = system
        self.bindings = bindings  # ((frame, (Sphere, ...)), ...)

    def probes(self, x, u=None, t=0.0, params=None):
        """Yield ``(pᵢ, rᵢ)``, each probe's world centre and radius, on the system's ``params``."""
        if u is None and self.system.m:
            u = np.zeros(self.system.m)
        frames = self.system.tf(x, u, t, params)
        for frame, spheres in self.bindings:
            T = frames[frame]
            for sphere in spheres:
                # p = T c, the probe's centre in the world
                yield apply(T, sphere.center), sphere.radius


def mount(geometry, *, on, frame: str = "body") -> Body:
    """Mount probe discs on a frame of ``on.tf``; a list of ``(frame, geometry)`` pairs mounts on several."""
    if isinstance(geometry, list) and geometry and isinstance(geometry[0], tuple) and isinstance(geometry[0][0], str):
        pairs = geometry
    else:
        pairs = [(frame, geometry)]
    bindings = tuple((key, spheres_of(g)) for key, g in pairs)
    return Body(on, bindings)


def spheres_of(geometry) -> tuple:
    """One sphere or several, as a tuple; any other shape is refused (a body is probed by discs)."""
    shapes = (geometry,) if isinstance(geometry, Shape) else tuple(geometry)
    for shape in shapes:
        if not isinstance(shape, Sphere):
            raise NotImplementedError("Only Sphere body parts are supported")
    return shapes


###############################################################################
# The state field: one workspace query read at every probe
###############################################################################


class ProbeField(Field):
    """``value(x) = reduceᵢ term(pᵢ(x), rᵢ)`` over a body's probes; ``params`` is ``{source_key, "system"}``."""

    params = held_params('``{"scene" | "track", "system"}``: the source\'s numbers and the body\'s system\'s.')

    def __init__(self, source, key, body, term, reduce):
        self.source, self.key, self.body = source, key, body
        self.term, self.reduce = term, reduce
        self.params = {key: source.params, "system": body.system.params}

    def param_parts(self) -> dict:
        return {self.key: self.source, "system": self.body.system}

    def value(self, x, u=None, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x)

        # One term per probe, read on the source's numbers
        terms = [self.term(p, r, t, params[self.key]) for p, r in self.body.probes(x, u, t, params["system"])]

        # The probe that decides: the smallest or the largest term
        stacked = xp.stack(terms)
        return xp.min(stacked) if self.reduce == "min" else xp.max(stacked)
