"""What a catalog plant page is made of: its equations, and what sits around them.

    python cleanroom/round3/gaps-catalog/page_anatomy.py > cleanroom/round3/gaps-catalog/page_anatomy.txt

Every method of every plant class, and every module function of a plant module, is put in
one of six roles by its name, and its code lines (check-1's method) are summed per role:

- equations: the model (``f``, ``h``, the mechanical hooks, the forces, the kinematics,
  the parts' laws);
- build: the constructor and the port, number and part set-up it calls;
- outputs: the extra output ports (speed, slips, grip, IMU, load transfer, power);
- hints: the solver hints (``solver_info``, ``fastest_mode``);
- drawing: the frames and shapes (``tf``, the geometry hooks, drawing helpers);
- module: imports, constants and parameter dicts at module level.

The split is by name, so it is approximate where a method mixes roles; the names of each
role are listed below so the reader can check them.
"""

import ast
import sys
from collections import Counter, defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from lines_by_name import code_lines  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
PLANTS = ROOT / "minilink/dynamics/catalog"

DRAWING = {
    "tf",
    "get_kinematic_geometry",
    "get_dynamic_geometry",
    "body_shape",
    "chord_line",
    "joint_torque_arc",
    "drone_body",
    "link_geometry",
    "pivot_mount",
    "torque_arc",
    "mass_box",
    "force_arrow",
    "planar_reach_camera",
    "planar_kinematic_geometry",
    "planar_frames",
    "planar_torque_geometry",
    "planar_velocity_geometry",
    "link_frames",
    "wheel_parts",
}
BUILD = {
    "__init__",
    "add_command_ports",
    "add_sensor_ports",
    "set_numbers",
    "param_parts",
    "rest_state",
    "bound_commands",
    "require_three_masses",
    "initial_state_of",
    "require_output_mass",
    "mass_output_matrix",
    "require_manipulator",
    "lent_tire_params",
    "part_tire_params",
    "lent_tire_stiffnesses",
    "part_tire_stiffnesses",
    "track",
    "stiff_tires",
    "from_manipulator",
    "link_lengths",
}
OUTPUTS = {"speed", "slips", "grip", "imu", "ltr", "power", "loads", "rollover", "h_height",
           "h_gradient", "h_friction"}
HINTS = {"solver_info", "fastest_mode"}
ROLES = ("equations", "build", "outputs", "hints", "drawing", "module")

FAMILIES = {
    "pendulum": "pendulums and cart-poles",
    "mass_spring_damper": "mass-spring-damper chains",
    "equations": "equation-level (integrators, oscillators)",
    "astro": "three bodies",
    "contact": "contact (bouncing spheres)",
    "manipulators": "manipulators (planar arms, UR5)",
    "aerial": "aerial (drones, rocket, planes)",
    "marine": "marine (boat)",
    "vehicles": "vehicles (the car ladder, its parts, mountain car)",
}


def role_of(name):
    if name in DRAWING:
        return "drawing"
    if name in BUILD:
        return "build"
    if name in OUTPUTS:
        return "outputs"
    if name in HINTS:
        return "hints"
    return "equations"


def main():
    by_family = defaultdict(Counter)
    by_class = {}
    names = defaultdict(set)
    for path in sorted(PLANTS.rglob("*.py")):
        source = path.read_text()
        tree, code = code_lines(source)
        family = path.relative_to(PLANTS).parts[0] if path.parent != PLANTS else "-"
        owned = set()
        for node in tree.body:
            if isinstance(node, ast.ClassDef):
                counts = Counter()
                start = min([node.lineno] + [d.lineno for d in node.decorator_list])
                span = set(range(start, node.end_lineno + 1))
                owned |= span
                inner = set()
                for item in node.body:
                    if isinstance(item, ast.FunctionDef):
                        s = min([item.lineno] + [d.lineno for d in item.decorator_list])
                        item_span = set(range(s, item.end_lineno + 1))
                        inner |= item_span
                        role = role_of(item.name)
                        names[role].add(item.name)
                        counts[role] += len(code & item_span)
                counts["build"] += len(code & (span - inner))
                by_class[f"{path.relative_to(PLANTS)}:{node.name}"] = counts
                by_family[family] += counts
            elif isinstance(node, ast.FunctionDef):
                span = set(range(node.lineno, node.end_lineno + 1))
                owned |= span
                role = role_of(node.name)
                names[role].add(node.name)
                by_family[family][role] += len(code & span)
        by_family[family]["module"] += len(code - owned)

    header = f"{'':46s} " + " ".join(f"{r:>9s}" for r in ROLES) + f" {'total':>7s} {'eq %':>5s}"
    print("# Per family\n")
    print(header)
    grand = Counter()
    for family, counts in sorted(by_family.items()):
        total = sum(counts.values())
        grand += counts
        label = FAMILIES.get(family, family)
        share = 100 * counts["equations"] / total if total else 0
        print(f"{label:46s} " + " ".join(f"{counts[r]:9d}" for r in ROLES) + f" {total:7d} {share:5.0f}")
    total = sum(grand.values())
    print(f"{'all':46s} " + " ".join(f"{grand[r]:9d}" for r in ROLES) + f" {total:7d} {100 * grand['equations'] / total:5.0f}")
    print("\n# Per class\n")
    print(header)
    for key, counts in by_class.items():
        total = sum(counts.values())
        share = 100 * counts["equations"] / total if total else 0
        print(f"{key[-46:]:46s} " + " ".join(f"{counts[r]:9d}" for r in ROLES) + f" {total:7d} {share:5.0f}")
    print("\n# The names in each role\n")
    for role in ROLES[:-1]:
        print(f"{role}: {', '.join(sorted(names[role]))}\n")


if __name__ == "__main__":
    main()
