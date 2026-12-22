"""Workspace geometry: solids by their signed distance, and the paths a vehicle follows."""

from minilink.core.geometry.paths import (
    PolylinePath,
    ReferencePath,
    circuit_waypoints,
    from_waypoints,
    is_closed,
    resample,
)
from minilink.core.geometry.shapes import (
    Box,
    DistanceGrid,
    Inflated,
    Shape,
    Sphere,
    Union,
)

__all__ = [
    "Box",
    "DistanceGrid",
    "Inflated",
    "PolylinePath",
    "ReferencePath",
    "Shape",
    "Sphere",
    "Union",
    "circuit_waypoints",
    "from_waypoints",
    "is_closed",
    "resample",
]
