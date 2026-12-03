"""The lines each support tier keeps of today's two catalogs, measured on today's code.

    python cleanroom/round3/gaps-catalog/spectrum.py > cleanroom/round3/gaps-catalog/spectrum.txt

Every top-level class and function of both catalog folders is a node; a node needs every
other node whose name its source writes (a base class, a helper, a skin set on
``self.skin``). Names are unique across the two folders (checked). A tier's roots are the
plants and skins its evidence names; its lines are the code lines (check-1's method) of
the needed nodes, plus the module level (imports, constants, parameter sets) of every
module that holds a needed node, plus the package ``__init__`` files of those modules.

The tiers are cumulative, each adding the roots of its evidence:

1. hard: the examples and the 19 course notebooks (``usage.txt``, hard tier);
2. tutorial: the tutorials (``usage.txt``), the K8 rule's third source;
3. GMC714 and GRO501 gates: the plants ROADMAP §4.2 and §4.3 name as the courses' surface;
4. research: workbench's prototypes (jaxnet imports neither catalog);
5. teaching: the rest of the teaching repository's scripts;
6. notes only: plants no script runs whose model the class notes draw (the robotics
   notes' 1-DoF quarter car and 3-DoF plane in the vertical plane);
7. all: every plant and skin today.

These lines are today's code, kept as it is: the reductions within a kept plant (twins,
drawing on the shapes, the constructor's copied labels) are separate, in the report.
"""

import ast
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from lines_by_name import code_lines  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
FOLDERS = ("minilink/dynamics/catalog", "minilink/graphical/catalog")

TIERS = [
    (
        "hard",
        """Pendulum InvertedPendulum CartPole NoisyCartPole Drone2D DoubleIntegrator
        SingleMass UR5Manipulator UdeSRacecar UdeSRacecarDyn OffRoadCar3D Terrain Bumps
        racecar_skin_3d racecar_skin_2d spring_between point_pose""",
    ),
    ("tutorial", "Rocket NoisyPendulum BicycleDynRate"),
    (
        "course gates",
        """KinematicBicycle TwoLinkManipulator ThreeLinkManipulator LongitudinalTorqueCar
        DynamicBicycle""",
    ),
    ("research", "DrivetrainBicycle BrushTire offroad_car_skin_3d"),
    (
        "teaching",
        """ThreeBody Lorenz FiveLinkManipulator KinematicManipulator Boat2DWithCurrent
        FormulaCar3D HolonomicMobileRobot""",
    ),
    ("notes only", "QuarterCar Plane2D"),
    ("all", None),
]


def nodes():
    """``{name: (module, node, code_lines_of_node)}`` and ``{module: (code, module_level)}``."""
    out = {}
    modules = {}
    for folder in FOLDERS:
        for path in sorted((ROOT / folder).rglob("*.py")):
            rel = str(path.relative_to(ROOT))
            source = path.read_text()
            tree, code = code_lines(source)
            owned = set()
            for node in tree.body:
                if isinstance(node, (ast.ClassDef, ast.FunctionDef)):
                    start = min([node.lineno] + [d.lineno for d in node.decorator_list])
                    span = set(range(start, node.end_lineno + 1))
                    owned |= span
                    out[node.name] = (rel, node, len(code & span))
            modules[rel] = len(code - owned)
    return out, modules


def needed(roots, graph):
    seen = set()
    stack = list(roots)
    while stack:
        name = stack.pop()
        if name in seen:
            continue
        seen.add(name)
        stack.extend(graph[name] - seen)
    return seen


def main():
    table, modules = nodes()
    graph = {}
    for name, (_, node, _) in table.items():
        words = {n.id for n in ast.walk(node) if isinstance(n, ast.Name)}
        words |= {n.attr for n in ast.walk(node) if isinstance(n, ast.Attribute)}
        graph[name] = {w for w in words if w in table and w != name}

    roots = set()
    print(f"{'tier':14s} {'plants':>7s} {'skins':>7s} {'total':>7s}   roots added")
    for tier, names in TIERS:
        roots |= set(table) if names is None else set(names.split())
        keep = needed(roots, graph)
        used_modules = {table[n][0] for n in keep}
        inits = {
            str(Path(m).parent / "__init__.py")
            for m in used_modules
        } | {f"{folder}/__init__.py" for folder in FOLDERS}
        lines = {folder: 0 for folder in FOLDERS}
        for n in keep:
            module = table[n][0]
            lines[next(f for f in FOLDERS if module.startswith(f))] += table[n][2]
        for m in used_modules | (inits & set(modules)):
            lines[next(f for f in FOLDERS if m.startswith(f))] += modules[m]
        plants, skins = lines[FOLDERS[0]], lines[FOLDERS[1]]
        added = "every name" if names is None else " ".join(names.split())
        print(f"{tier:14s} {plants:7d} {skins:7d} {plants + skins:7d}   {added}")
        if tier in ("hard", "teaching"):
            classes = sorted(n for n in keep if isinstance(table[n][1], ast.ClassDef))
            print(f"{'':14s} classes kept: {', '.join(classes)}")


if __name__ == "__main__":
    main()


def within_kept():
    """Per tier: the plant-page drawing lines (hooks and helpers, ``tf`` apart) and the
    lines that copy the state's labels or units onto an output, in the kept code."""
    import re

    from page_anatomy import DRAWING

    table, _ = nodes()
    graph = {}
    for name, (_, node, _) in table.items():
        words = {n.id for n in ast.walk(node) if isinstance(n, ast.Name)}
        words |= {n.attr for n in ast.walk(node) if isinstance(n, ast.Attribute)}
        graph[name] = {w for w in words if w in table and w != name}
    copy = re.compile(r"\.(labels|units) = (list\()?self\.state\.(labels|units)")
    roots = set()
    print(f"\n{'tier':14s} {'drawing':>8s} {'copies':>7s}   (in the kept plant code)")
    for tier, names in TIERS:
        roots |= set(table) if names is None else set(names.split())
        keep = needed(roots, graph)
        drawing = copies = 0
        for n in keep:
            module, node, _ = table[n]
            if not module.startswith(FOLDERS[0]):
                continue
            source = (ROOT / module).read_text()
            _, code = code_lines(source)
            lines = source.splitlines()
            inner = [node] if isinstance(node, ast.FunctionDef) else node.body
            for item in inner:
                if isinstance(item, ast.FunctionDef) and item.name in DRAWING and item.name != "tf":
                    drawing += len(code & set(range(item.lineno, item.end_lineno + 1)))
            span = range(node.lineno, node.end_lineno + 1)
            copies += sum(1 for i in span if copy.search(lines[i - 1]))
        print(f"{tier:14s} {drawing:8d} {copies:7d}")


if __name__ == "__main__":
    within_kept()


def by_family():
    """The kept lines per plant family (and the skins) at each tier."""
    table, modules = nodes()
    graph = {}
    for name, (_, node, _) in table.items():
        words = {n.id for n in ast.walk(node) if isinstance(n, ast.Name)}
        words |= {n.attr for n in ast.walk(node) if isinstance(n, ast.Attribute)}
        graph[name] = {w for w in words if w in table and w != name}

    def family(module):
        if module.startswith(FOLDERS[1]):
            return "skins"
        return Path(module).relative_to(FOLDERS[0]).parts[0]

    families = sorted({family(m) for m in modules if not m.endswith("catalog/__init__.py")})
    roots = set()
    print(f"\n{'tier':14s} " + " ".join(f"{f[:9]:>9s}" for f in families))
    for tier, names in TIERS:
        roots |= set(table) if names is None else set(names.split())
        keep = needed(roots, graph)
        used = {table[n][0] for n in keep}
        used |= {str(Path(m).parent / "__init__.py") for m in used} & set(modules)
        lines = dict.fromkeys(families, 0)
        for n in keep:
            lines[family(table[n][0])] += table[n][2]
        for m in used:
            if not m.endswith("catalog/__init__.py"):
                lines[family(m)] += modules[m]
        print(f"{tier:14s} " + " ".join(f"{lines[f]:9d}" for f in families))


if __name__ == "__main__":
    by_family()
