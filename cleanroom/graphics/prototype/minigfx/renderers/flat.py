"""What the two flat renderers share: a shape posed and projected on the camera's two axes."""

import numpy as np

from ..scene import world_points


def projected(shape, pose, plot_axes):
    """The shape's silhouette on the plot plane: a polyline (k×2), or a convex polygon for a solid."""
    p = world_points(shape, pose)[:, list(plot_axes)]
    if shape.kind == "solid" and len(p) > 2:
        return convex_hull(p)
    return p


def convex_hull(p):
    """The convex hull of planar points, counter-clockwise (monotone chain)."""
    p = np.unique(np.round(p, 12), axis=0)
    if len(p) < 3:
        return p

    def half(points):
        hull = []
        for q in points:
            while len(hull) >= 2 and cross(hull[-2], hull[-1], q) <= 0:
                hull.pop()
            hull.append(q)
        return hull[:-1]

    return np.array(half(p) + half(p[::-1]))


def cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
