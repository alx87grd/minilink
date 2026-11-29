"""The workspace fields: clearance, cost density and the track's distances, each a :class:`~minilink.core.fields.Field` of the state."""

from __future__ import annotations

from typing import TYPE_CHECKING

from minilink.core.backends import array_module
from minilink.core.fields import Field
from minilink.core.params import held_params
from minilink.planning.spatial.collision import CollisionBody, iter_probes
from minilink.planning.spatial.scene import Scene

if TYPE_CHECKING:
    from minilink.planning.spatial.track import ReferenceTrack


###############################################################################
# Public API
###############################################################################


class ClearanceField(Field):
    """
    ``value(x) = minᵢ (clearance(pᵢ) − rᵢ)`` over the body's probes; nonnegative when free.

    ``params`` holds the scene's numbers and the body's system's
    (``{"scene": …, "system": …}``), as on every workspace field (a track's in
    place of the scene's for the track's fields): the body's probes are placed
    by the system's kinematics on the field's own ``"system"`` numbers.
    """

    params = held_params(
        '``{"scene", "system"}``: the scene\'s numbers and the body\'s system\'s.'
    )

    def __init__(self, scene: Scene, body: CollisionBody):
        self.scene = scene
        self.body = body
        self.params = {"scene": scene.params, "system": system_params_of(body)}

    def param_parts(self) -> dict:
        """The scene and the body's system: the parts an assignment routes to."""
        return {"scene": self.scene, "system": self.body.system}

    def value(self, x, u=None, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x)

        scene = self.scene
        scene_params = params["scene"]
        system_params = params["system"]
        body = self.body

        # cᵢ = clearance(pᵢ) − rᵢ, the room around each probe disc
        c = []
        for world, radius in iter_probes(body, x, u, t, system_params):
            c.append(scene.clearance(world, t=t, params=scene_params) - radius)

        # value(x) = minᵢ cᵢ: the probe closest to an obstacle decides
        clearance = xp.min(xp.stack(c))

        return clearance


class CostDensityField(Field):
    """
    ``value(x) = maxᵢ density(pᵢ)`` over the body's probes.

    The probes are placed by the body's system's kinematics on the field's own
    ``"system"`` numbers.
    """

    params = held_params(
        '``{"scene", "system"}``: the scene\'s numbers and the body\'s system\'s.'
    )

    def __init__(self, scene: Scene, body: CollisionBody):
        self.scene = scene
        self.body = body
        self.params = {"scene": scene.params, "system": system_params_of(body)}

    def param_parts(self) -> dict:
        """The scene and the body's system: the parts an assignment routes to."""
        return {"scene": self.scene, "system": self.body.system}

    def value(self, x, u=None, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x)

        scene = self.scene
        scene_params = params["scene"]
        system_params = params["system"]
        body = self.body

        # dᵢ = density(pᵢ), at the center of each probe disc
        d = []
        for world, _ in iter_probes(body, x, u, t, system_params):
            d.append(scene.cost_density(world, t=t, params=scene_params))

        # value(x) = maxᵢ dᵢ: the costliest probe decides
        density = xp.max(xp.stack(d))

        return density


class PathDistanceField(Field):
    """
    ``value(x) = minᵢ (distance(pᵢ) − rᵢ)`` to the reference centerline.

    The probes are placed by the body's system's kinematics on the field's own
    ``"system"`` numbers.
    """

    params = held_params(
        '``{"track", "system"}``: the track\'s numbers and the body\'s system\'s.'
    )

    def __init__(self, track: ReferenceTrack, body: CollisionBody):
        self.track = track
        self.body = body
        self.params = {"track": track.params, "system": system_params_of(body)}

    def param_parts(self) -> dict:
        """The track and the body's system: the parts an assignment routes to."""
        return {"track": self.track, "system": self.body.system}

    def value(self, x, u=None, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x)

        track = self.track
        track_params = params["track"]
        system_params = params["system"]
        body = self.body

        # dᵢ = distance(pᵢ) − rᵢ, from each probe disc to the centerline
        d = []
        for world, radius in iter_probes(body, x, u, t, system_params):
            d.append(track.distance(world, t=t, params=track_params) - radius)

        # value(x) = minᵢ dᵢ: the closest probe decides
        distance = xp.min(xp.stack(d))

        return distance


class CorridorMarginField(Field):
    """
    ``value(x) = minᵢ (w − distance(pᵢ) − rᵢ)``; nonnegative in the tube.

    The probes are placed by the body's system's kinematics on the field's own
    ``"system"`` numbers.
    """

    params = held_params(
        '``{"track", "system"}``: the track\'s numbers, its corridor\'s half-width '
        "among them, and the body's system's."
    )

    def __init__(self, track: ReferenceTrack, body: CollisionBody):
        self.track = track
        self.body = body
        self.params = {"track": track.params, "system": system_params_of(body)}

    def param_parts(self) -> dict:
        """The track and the body's system: the parts an assignment routes to."""
        return {"track": self.track, "system": self.body.system}

    def value(self, x, u=None, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x)

        track = self.track
        body = self.body
        track_params = params["track"]
        system_params = params["system"]
        half_width = track_params["half_width"]

        # mᵢ = w − distance(pᵢ) − rᵢ, the room each probe disc has to the wall
        m = []
        for world, radius in iter_probes(body, x, u, t, system_params):
            m.append(
                half_width - track.distance(world, t=t, params=track_params) - radius
            )

        # value(x) = minᵢ mᵢ: the probe nearest the corridor wall decides
        margin = xp.min(xp.stack(m))

        return margin


###############################################################################
# Internal machinery
###############################################################################


def system_params_of(body: CollisionBody) -> dict:
    """The numbers of the system that places ``body``: its own dict, ``{}`` for a body that places itself."""
    system = body.system
    if system is None:
        return {}

    return system.params
