"""Today's drawing primitives, which the catalog plants and skins still return, as the seven shapes.

Borrowed, not a pick: the plant pages and the skins would construct the shapes directly
(stage A2 mapped all 775 drawing objects of the catalog onto them; the rewrite is not done).
"""

import numpy as np

from . import shapes as S


def as_shape(p):
    """One of today's primitives as a shape, in the same frame."""
    name = type(p).__name__
    style = dict(color=getattr(p, "color", "blue"), alpha=float(getattr(p, "opacity", 1.0)),
                 pose=np.asarray(getattr(p, "local_transform", np.eye(4)), float),
                 fit=bool(getattr(p, "camera_fit", True)))
    width = float(getattr(p, "linewidth", 1.0))
    line_style = getattr(p, "style", "-")

    if name in ("CustomLine", "Arrow", "TorqueArrow"):
        return S.Line(points=p.pts, width=width, style=line_style, **style)
    if name in ("HorizonPolyline", "TrajectoryPolyline"):
        return S.Line(points=p.points_at(0.0), width=width, style=line_style, **style)
    if name == "Point":
        return S.Point(position=p.pt, size=p.size, **style)
    if name == "Circle":
        return S.Circle(radius=p.radius, center=p.center, fill=p.fill, **style)
    if name == "Sphere":
        return S.Sphere(radius=p.radius, center=p.center, **style)
    if name == "Rod":
        # Along the frame's -y axis: a cylinder in 3-D, a line of its width flat
        pose = style.pop("pose")
        rod = S.rod(p.length, p.radius, **style)
        rod.pose = pose @ rod.pose
        rod.width = width
        return rod
    if name == "Box":
        return S.Box(size=(p.length_x, p.length_y, p.length_z), center=p.center, **style)
    if name in ("ExtrudedPolygon", "TriangleMesh"):
        vertices, faces = p.mesh_data()
        return S.Mesh(vertices=vertices, faces=faces, **style)
    if name == "Plane":
        n = p.normal / np.linalg.norm(p.normal)
        a = np.cross(n, [1.0, 0, 0] if abs(n[0]) < 0.9 else [0, 1.0, 0])
        a /= np.linalg.norm(a)
        b = np.cross(n, a)
        c = p.offset * n
        h = p.size / 2
        quad = np.array([c + h * (sa * a + sb * b) for sa, sb in [(-1, -1), (1, -1), (1, 1), (-1, 1)]])
        return S.Mesh(vertices=quad, faces=np.array([[0, 1, 2], [0, 2, 3]]), **{**style, "fit": False})
    raise TypeError(f"bridge: no shape for {name}")
