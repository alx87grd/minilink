"""Boat skin: the planar boat's top-view silhouette."""

from minilink.graphical.animation.primitives import Point

###############################################################################
# Public API
###############################################################################


def boat_skin_2d(plant, color="blue"):
    """Top view: the hull silhouette in ``body`` and a dot at the c.g. in ``center``.

    Like every skin, a ``(plant) -> dict[frame, list[primitive]]`` with no state
    math: the plant's ``tf`` places the frames. ``body`` has the c.g. at its
    origin and the bow along local +X.
    """
    return {
        "body": [plant.body_shape()],
        "center": [Point(color=color, marker="o", size=5)],
    }
