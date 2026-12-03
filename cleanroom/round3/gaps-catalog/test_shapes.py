"""Which drawing classes every catalog plant and skin uses, and whether each maps onto the seven shapes.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD \
        python cleanroom/round3/gaps-catalog/test_shapes.py > cleanroom/round3/gaps-catalog/test_shapes.out

Each look is a catalog plant with its own skin, or with one of the skins the examples set
(``plant.skin = racecar_skin_3d``). For each, the static geometry
(``get_kinematic_geometry()``) and the geometry at the nominal point
(``get_dynamic_geometry(x0, u0, 0)``) are read on today's library, and every drawing object
is converted to round 1's seven shapes (``cleanroom/graphics/prototype/minigfx/shapes.py``)
by round 1's bridge, with round 2's amendment: a ``Rod`` is a ``Cylinder`` along −y, not a
``Line``. A conversion counts when the shape's ``outline()`` is finite and has the same
silhouette extent as today's object where today's object has points of its own
(``pts`` of a line, the corners of a box).

Results go to ``test_shapes.json`` (counts per look, per class) and to stdout.
"""

import json
import sys
from collections import Counter
from functools import partial
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "cleanroom/graphics/prototype"))

from minigfx import shapes as S  # noqa: E402

import minilink.catalog as catalog  # noqa: E402
from minilink.graphical import catalog as gcat  # noqa: E402

FACTORIES = {"KinematicManipulator": lambda: catalog.KinematicManipulator(2, 2)}


def as_shape(p):
    """Round 1's bridge (``cleanroom/graphics/prototype/bridge.py``), ``Rod`` amended."""
    name = type(p).__name__
    style = dict(
        color=getattr(p, "color", "blue"),
        alpha=float(getattr(p, "opacity", 1.0)),
        pose=np.asarray(getattr(p, "local_transform", np.eye(4)), float),
        fit=bool(getattr(p, "camera_fit", True)),
    )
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
        # Round 2's amendment: a cylinder of the rod's radius along −y from the origin
        turn = np.array([[1, 0, 0, 0], [0, 0, 1, -p.length / 2], [0, -1, 0, 0], [0, 0, 0, 1.0]])
        style["pose"] = style["pose"] @ turn
        return S.Cylinder(radius=p.radius, length=p.length, **style)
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
    raise TypeError(f"no shape for {name}")


def reference_extent(p):
    """Today's own points of the object, where it has them, in its frame."""
    name = type(p).__name__
    if name in ("CustomLine", "Arrow", "TorqueArrow"):
        pts = np.asarray(p.pts, float)
    elif name == "Box":
        c = np.asarray(p.center, float)
        half = np.array([p.length_x, p.length_y, p.length_z]) / 2
        pts = np.array([c - half, c + half])
    elif name == "Rod":
        pts = np.array([[0.0, 0.0, 0.0], [0.0, -p.length, 0.0]])
    else:
        return None
    pts = pts.reshape(-1, pts.shape[-1])
    if pts.shape[1] == 2:
        pts = np.column_stack([pts, np.zeros(len(pts))])
    return pts


def shape_extent(shape):
    pts = np.asarray(shape.outline(), float)
    pts = np.column_stack([pts, np.ones(len(pts))]) @ np.asarray(shape.pose).T
    return pts[:, :3]


def check(p):
    """``(ok, why)``: the object converts and keeps its extent."""
    try:
        shape = as_shape(p)
    except Exception as error:  # noqa: BLE001
        return False, f"{type(error).__name__}: {error}"
    try:
        out = shape_extent(shape)
    except Exception as error:  # noqa: BLE001
        return False, f"outline: {type(error).__name__}: {error}"
    if not np.all(np.isfinite(out)):
        return False, "outline not finite"
    ref = reference_extent(p)
    if ref is not None:
        ref = np.column_stack([ref, np.ones(len(ref))]) @ np.asarray(getattr(p, "local_transform", np.eye(4)), float).T
        ref = ref[:, :3]
        for axis in range(3):
            lo, hi = ref[:, axis].min(), ref[:, axis].max()
            slo, shi = out[:, axis].min(), out[:, axis].max()
            # The shape may be wider (a rod's radius); it must reach today's ends
            if slo > lo + 1e-9 or shi < hi - 1e-9:
                return False, f"extent on axis {axis}: [{slo:.3g}, {shi:.3g}] vs [{lo:.3g}, {hi:.3g}]"
    return True, ""


def looks():
    """``[(label, factory)]``: every catalog plant, and the skins set by the examples."""
    out = []
    for name in catalog.__all__:
        out.append((name, FACTORIES.get(name, getattr(catalog, name))))

    def with_skin(cls, skin):
        def make():
            plant = cls()
            plant.skin = skin
            return plant

        return make

    out += [
        ("UdeSRacecarDyn+racecar_skin_3d", with_skin(catalog.UdeSRacecarDyn, gcat.racecar_skin_3d)),
        ("UdeSRacecarDyn+racecar_skin_2d", with_skin(catalog.UdeSRacecarDyn, gcat.racecar_skin_2d)),
        ("UdeSRacecar+racecar_skin_3d", with_skin(catalog.UdeSRacecar, gcat.racecar_skin_3d)),
        ("DynamicBicycle+car_skin_3d", with_skin(catalog.DynamicBicycle, gcat.car_skin_3d)),
        ("KinematicBicycle+car_skin_3d", with_skin(catalog.KinematicBicycle, partial(gcat.car_skin_3d))),
        ("DrivetrainBicycle+offroad_car_skin_3d", with_skin(catalog.DrivetrainBicycle, gcat.offroad_car_skin_3d)),
    ]
    return out


def main():
    report = {}
    all_classes = Counter()
    failures = []
    for label, make in looks():
        try:
            plant = make()
            static = plant.get_kinematic_geometry()
            x0 = np.asarray(plant.x0, float)
            u0 = np.asarray(plant.u_nominal, float)
            dynamic = plant.get_dynamic_geometry(x0, u0, 0.0)
        except Exception as error:  # noqa: BLE001
            report[label] = {"error": f"{type(error).__name__}: {error}"}
            print(f"{label:42s} ERROR {type(error).__name__}: {error}")
            continue
        counts = Counter()
        ok = 0
        total = 0
        for part in (static, dynamic or {}):
            for frame, items in part.items():
                for p in items:
                    counts[type(p).__name__] += 1
                    total += 1
                    good, why = check(p)
                    ok += good
                    if not good:
                        failures.append(f"{label} {frame} {type(p).__name__}: {why}")
        all_classes.update(counts)
        report[label] = {"objects": total, "converted": ok, "classes": dict(sorted(counts.items()))}
        print(f"{label:42s} {ok:4d}/{total:<4d} " + ", ".join(f"{k} {v}" for k, v in sorted(counts.items())))
    print("\nclasses over every look:", dict(all_classes.most_common()))
    print(f"\nfailures: {len(failures)}")
    for line in failures[:40]:
        print("  " + line)
    report["_classes"] = dict(all_classes.most_common())
    report["_failures"] = failures
    (HERE / "test_shapes.json").write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")


if __name__ == "__main__":
    main()
