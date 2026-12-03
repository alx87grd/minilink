"""The pendulum's and the cart-pole's looks on the seven shapes, against today's drawing.

    MINILINK_HEADLESS=1 PYTHONPATH=$PWD \
        python cleanroom/round3/gaps-catalog/test_pendulum_looks.py > cleanroom/round3/gaps-catalog/test_pendulum_looks.out

For each plant, on 50 seeded states and inputs (the input within its box): today's
static and dynamic geometry is converted to the seven shapes by round 1's bridge (with
round 2's ``Rod`` amendment, ``test_shapes.as_shape``), and compared with
``prototype/pendulum_looks.py``, frame by frame, object by object: the shape's class, its
pose, and its outline placed by its pose (``pose @ outline``). The largest difference is
printed per object kind; ``0`` is identical.

Also printed: the code lines of today's drawing on the two pages and of the prototype
(check-1's method).
"""

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "prototype"))
sys.path.insert(0, str(HERE.parents[1] / "graphics/prototype"))

import pendulum_looks as looks  # noqa: E402
from lines_by_name import code_lines  # noqa: E402
from test_shapes import as_shape  # noqa: E402

import minilink.catalog as catalog  # noqa: E402

ROOT = HERE.parents[2]


def placed(shape):
    pts = np.asarray(shape.outline(), float)
    return (np.column_stack([pts, np.ones(len(pts))]) @ np.asarray(shape.pose, float).T)[:, :3]


def compare(today, proto, gaps, label):
    assert sorted(today) == sorted(proto), (label, sorted(today), sorted(proto))
    for frame in today:
        a = [as_shape(p) for p in today[frame]]
        b = proto[frame]
        assert len(a) == len(b), (label, frame, len(a), len(b))
        for i, (sa, sb) in enumerate(zip(a, b)):
            key = f"{label}:{frame}[{i}] {type(sa).__name__}"
            assert type(sa) is type(sb), (key, type(sb).__name__)
            pa, pb = placed(sa), placed(sb)
            gap = float(np.max(np.abs(pa - pb))) if pa.shape == pb.shape else float("inf")
            gaps[key] = max(gaps.get(key, 0.0), gap)


def run(plant, look, glyphs, label, gaps):
    compare(plant.get_kinematic_geometry(), look(plant), gaps, f"{label} static")
    rng = np.random.default_rng(0)
    upper = plant.inputs["u"].upper
    for _ in range(50):
        x = np.asarray(plant.x0, float) + rng.standard_normal(plant.n)
        u = rng.uniform(-upper, upper)
        compare(plant.get_dynamic_geometry(x, u, 0.0), glyphs(plant, x, u), gaps, f"{label} glyphs")


def drawing_lines():
    """Today's drawing code lines on the two pages, and the prototype's."""
    import ast

    out = {}
    for name, names in (
        ("pendulum/pendulum.py", {"Pendulum": ("get_kinematic_geometry", "get_dynamic_geometry"),
                                  None: ("link_geometry", "pivot_mount", "torque_arc")}),
        ("pendulum/cartpole.py", {"CartPole": ("get_kinematic_geometry", "get_dynamic_geometry")}),
    ):
        source = (ROOT / "minilink/dynamics/catalog" / name).read_text()
        tree, code = code_lines(source)
        total = 0
        for node in tree.body:
            if isinstance(node, ast.ClassDef) and node.name in names:
                for item in node.body:
                    if isinstance(item, ast.FunctionDef) and item.name in names[node.name]:
                        total += len(code & set(range(item.lineno, item.end_lineno + 1)))
            if isinstance(node, ast.FunctionDef) and node.name in names.get(None, ()):
                total += len(code & set(range(node.lineno, node.end_lineno + 1)))
        out[f"today {name}"] = total
    source = (HERE / "prototype/pendulum_looks.py").read_text()
    tree, code = code_lines(source)
    helpers = {"rod", "ground_line", "torque_arc"}
    for node in tree.body:
        if isinstance(node, ast.FunctionDef):
            span = set(range(node.lineno, node.end_lineno + 1))
            key = "prototype helpers" if node.name in helpers else "prototype looks"
            out[key] = out.get(key, 0) + len(code & span)
    return out


def main():
    gaps = {}
    run(catalog.Pendulum(), looks.pendulum_look, looks.pendulum_glyphs, "Pendulum", gaps)
    run(catalog.CartPole(), looks.cartpole_look, looks.cartpole_glyphs, "CartPole", gaps)
    for key, gap in gaps.items():
        print(f"{key:44s} max |Δ| = {gap:.3g}")
    lines = drawing_lines()
    print()
    for key, n in lines.items():
        print(f"{key:30s} {n:4d} code lines")
    (HERE / "test_pendulum_looks.json").write_text(
        json.dumps({"gaps": gaps, "lines": lines}, indent=1, sort_keys=True) + "\n"
    )


if __name__ == "__main__":
    main()
