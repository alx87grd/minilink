"""Find calls by name and keyword with the AST, so multi-line calls are seen (the regex search misses them).

    python cleanroom/check-2/call_keywords.py

Scans minilink's examples/ and tutorials/, all of teaching and all of workbench (.py files and the
code cells of .ipynb files, shell and magic lines dropped). Prints, per question, every call whose
function name (the last attribute) is in NAMES and that passes one of KEYWORDS.
"""

import ast
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PLACES = [ROOT / "examples", ROOT / "tutorials", Path("/home/user/teaching"), Path("/home/user/workbench")]

VERBS = {
    "bode", "plot_bode", "margins", "pzmap", "plot_pzmap", "root_locus", "plot_root_locus",
    "step_response", "plot_step_response", "transfer_function", "frequency_response", "nyquist",
    "plot_nyquist", "controllability", "observability", "sensitivity", "complementary_sensitivity",
    "load_sensitivity", "noise_sensitivity", "region_of_attraction", "plot_region_of_attraction",
    "lqr", "place", "kalman", "lqg", "animate_modal", "modal_trajectory", "step_info",
}
QUESTIONS = [
    ("control: linearization knobs on analysis and design verbs", VERBS, {"t", "params", "method", "eps", "n_samples"}),
    ("control: linearize / jacobian knobs", {"linearize", "jacobian"}, {"t", "params", "method", "eps", "of", "wrt"}),
    ("control: minimal=", VERBS, {"minimal"}),
    ("control: analysis plot passthrough", VERBS, {"title", "figsize", "ax", "renderer", "radius"}),
    ("planners: DP engine keywords", {"DynamicProgrammingPlanner"}, {"method", "backend", "interpolation", "solver", "gamma"}),
    ("planners: LQRPlanner knobs", {"LQRPlanner"}, {"x_bar", "u_bar", "dt", "n_samples", "t", "method", "eps"}),
    ("planners: MPPI options", {"MPPIPlanner"}, {"control_cost", "noise", "n_iterations", "solver", "seed", "discount", "top_k", "predict_start"}),
    ("planners: MPC options", {"ModelPredictiveController"}, {"inputs", "delay", "warm_start", "backend", "verbose"}),
    ("planners: overlay options", {"mpc_animation_overlays"}, {"traj", "samples", "block", "reference_pad", "scene", "track"}),
    ("planners: RRT options", {"RRTPlanner", "RRTStarPlanner"}, {"extender", "seed", "max_iterations", "metric", "edge_resolution", "max_sample_attempts", "return_best_effort", "nearest_method", "goal_bias", "cost_tol", "callback"}),
    ("planners: RL options", {"ReinforcementLearningPlanner"}, {"method", "features", "actor", "activation", "training_zone", "reward", "solver", "substeps", "log_std_init", "seed"}),
    ("graphics: animate options", {"animate", "game", "render"}, {"camera", "is_3d", "renderer", "plot_renderer", "overlays", "speed"}),
    ("graphics: plot_cost_to_go / plot_control_law options", {"plot_cost_to_go", "plot_control_law"}, {"is_3d", "renderer", "ax", "jmax", "vmin", "vmax"}),
]


def code_of(path):
    if path.suffix == ".py":
        return [path.read_text(errors="replace")]
    cells = []
    for cell in json.loads(path.read_text(errors="replace")).get("cells", []):
        if cell.get("cell_type") == "code":
            lines = [line for line in "".join(cell["source"]).splitlines() if not line.lstrip().startswith(("!", "%"))]
            cells.append("\n".join(lines))
    return cells


def name_of(func):
    if isinstance(func, ast.Attribute):
        return func.attr
    if isinstance(func, ast.Name):
        return func.id
    return None


def short(path):
    for base, label in ((Path("/home/user/teaching"), "teaching"), (Path("/home/user/workbench"), "workbench"), (ROOT, "minilink")):
        try:
            return f"{label}/{path.relative_to(base)}"
        except ValueError:
            pass
    return str(path)


if __name__ == "__main__":
    files = sorted(p for place in PLACES for p in place.rglob("*") if p.suffix in (".py", ".ipynb") and ".git" not in p.parts)
    found = {q[0]: [] for q in QUESTIONS}
    for path in files:
        for source in code_of(path):
            try:
                tree = ast.parse(source)
            except SyntaxError:
                continue
            for node in ast.walk(tree):
                if not isinstance(node, ast.Call):
                    continue
                name = name_of(node.func)
                for title, names, keywords in QUESTIONS:
                    passed = sorted(k.arg for k in node.keywords if k.arg in keywords)
                    if name in names and passed:
                        found[title].append(f"{short(path)}: {name}({', '.join(passed)})")
    for title, rows in found.items():
        print(f"## {title} ({len(rows)})")
        for row in sorted(set(rows)):
            print("  " + row)
        print()
