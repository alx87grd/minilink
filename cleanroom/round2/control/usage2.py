"""Where each control and analysis name, and each keyword round 1 drops, is written, by place.

    python cleanroom/round2/control/usage2.py > cleanroom/round2/control/usage2.txt

Round 1's usage.py counted four tiers. Round 2 also reads jaxnet, workbench split into its live
folders (prototypes/, courses/) and its frozen log/, minilink's tests/ and benchmarks/, and pyro
(the predecessor). Names are matched as words (one file counts once); keyword uses are found with
the AST, so multi-line calls count. Every judgement in the report was read by hand at the file.
"""

import ast
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
TEACHING = Path("/home/user/teaching")
WORKBENCH = Path("/home/user/workbench")
JAXNET = Path("/home/user/jaxnet")
PYRO = Path("/home/user/sherbyrobotics/pyro")

NAMES = """
linearize_matrices modal_analysis poles animate_modal modal_trajectory
controllability_matrix observability_matrix controllability observability
lqr_gain place_gain kalman_gain lqr_gain_schedule lqr_finite_horizon lqr_trajectory plot_gain_schedule
TimeVaryingFeedback TrajectoryFeedback StateFeedback OutputReference
Impedance JointImpedance TaskImpedance IntegralImpedance ComputedTorque SlidingMode
TaskKinematic TaskKinematicNullspace
PurePursuit Stanley LineOfSight HeadingController
NeuralPolicy GaussianPolicy SquashedGaussianPolicy
region_of_attraction plot_region_of_attraction
sensitivity complementary_sensitivity load_sensitivity noise_sensitivity
plot_sensitivity
PID PI PD P place lqr
""".split()

KEYWORDS = [
    ("analysis verbs: t/params/method/eps",
     {"bode", "plot_bode", "margins", "pzmap", "plot_pzmap", "root_locus", "plot_root_locus",
      "step_response", "plot_step_response", "transfer_function", "frequency_response", "nyquist",
      "plot_nyquist", "controllability", "observability", "sensitivity", "complementary_sensitivity",
      "load_sensitivity", "noise_sensitivity", "plot_sensitivity", "poles", "modal_analysis",
      "animate_modal", "lqr", "place", "lqg", "kalman", "luenberger", "lqr_finite_horizon",
      "lqr_trajectory", "region_of_attraction", "plot_region_of_attraction", "find_equilibrium"},
     {"t", "params", "method", "eps"}),
    ("linearize/jacobian knobs", {"linearize", "jacobian"}, {"t", "params", "method", "eps", "of", "wrt"}),
    ("minimal=", {"pzmap", "plot_pzmap", "root_locus", "plot_root_locus", "transfer_function"}, {"minimal"}),
    ("lqr_finite_horizon after=", {"lqr_finite_horizon", "lqr_trajectory", "lqr_gain_schedule"}, {"after", "S_f", "horizon"}),
    ("region of attraction options", {"region_of_attraction", "plot_region_of_attraction"},
     {"method", "basin", "regions", "n_samples", "tf", "level"}),
    ("NeuralPolicy display", {"NeuralPolicy"},
     {"squash", "show_setpoint", "setpoint_plant", "setpoint_radius", "task_target", "task_target_radius", "name", "features"}),
    ("PID options", {"PID", "PI", "PD", "P"},
     {"ports", "u_min", "u_max", "e_int_min", "e_int_max", "y_filt0", "tau", "dim", "derivative"}),
    ("impedance options", {"Impedance", "JointImpedance", "TaskImpedance", "IntegralImpedance"},
     {"plant", "gravity", "gravity_comp", "tracking_ref", "task_target_radius", "show_task_force", "dim", "Ki"}),
]


def places():
    examples = sorted((ROOT / "examples").rglob("*.py"))
    tutorials = sorted((ROOT / "tutorials").rglob("*.ipynb")) + sorted((ROOT / "tutorials").rglob("*.py"))
    course = set()
    for md in (TEACHING / "courses").glob("*.md"):
        course |= set(re.findall(r"[\w/]+\.ipynb", md.read_text()))
    teaching = [p for p in sorted(TEACHING.rglob("*.ipynb")) + sorted(TEACHING.rglob("*.py")) if ".git" not in p.parts]
    on_list = [p for p in teaching if any(str(p).endswith(c.lstrip("/")) for c in course)]
    wb = [p for p in sorted(WORKBENCH.rglob("*.py")) + sorted(WORKBENCH.rglob("*.ipynb")) if ".git" not in p.parts]
    return {
        "examples": examples,
        "course": on_list,
        "tutorials": tutorials,
        "teaching": [p for p in teaching if p not in on_list],
        "wb-live": [p for p in wb if "log" not in p.relative_to(WORKBENCH).parts[:1]],
        "wb-log": [p for p in wb if "log" in p.relative_to(WORKBENCH).parts[:1]],
        "jaxnet": [p for p in sorted(JAXNET.rglob("*.py")) + sorted(JAXNET.rglob("*.ipynb")) if ".git" not in p.parts],
        "tests": sorted((ROOT / "tests").rglob("*.py")),
        "bench": sorted((ROOT / "benchmarks").rglob("*.py")),
        "pyro": [p for p in sorted(PYRO.rglob("*.py")) if ".git" not in p.parts],
    }


def source(path):
    text = path.read_text(errors="ignore")
    if path.suffix != ".ipynb":
        return text
    try:
        nb = json.loads(text)
    except json.JSONDecodeError:
        return ""
    cells = []
    for cell in nb.get("cells", []):
        if cell.get("cell_type") == "code":
            src = "".join(cell.get("source", []))
            cells.append("\n".join(l for l in src.splitlines() if not l.lstrip().startswith(("!", "%"))))
    return "\n".join(cells)


def calls(text):
    try:
        tree = ast.parse(text)
    except SyntaxError:
        return []
    out = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            f = node.func
            name = f.attr if isinstance(f, ast.Attribute) else getattr(f, "id", None)
            out.append((name, {k.arg for k in node.keywords if k.arg}, node.lineno))
    return out


def main():
    tiers = places()
    texts = {t: [(p, source(p)) for p in ps] for t, ps in tiers.items()}
    print("## Names: files per place (code only for notebooks)\n")
    print(f"{'name':26s} " + " ".join(f"{t:>9s}" for t in tiers))
    for name in NAMES:
        if name in ("P", "PI", "PD", "PID", "place", "lqr", "poles"):
            pat = re.compile(rf"(?<![\w.]){name}\(|import[^\n]*\b{name}\b|\.{name}\(")
        else:
            pat = re.compile(rf"\b{re.escape(name)}\b")
        counts = [sum(bool(pat.search(s)) for _, s in texts[t]) for t in tiers]
        print(f"{name:26s} " + " ".join(f"{c:9d}" for c in counts))
    print("\n## Keyword uses (AST), file:line\n")
    parsed = {t: [(p, calls(s)) for p, s in texts[t]] for t in tiers}
    for title, funcs, kws in KEYWORDS:
        print(f"### {title}")
        for t in tiers:
            if t == "pyro":
                continue
            for p, cs in parsed[t]:
                for name, used, line in cs:
                    hit = used & kws
                    if name in funcs and hit:
                        print(f"  [{t}] {p}:{line} {name}({', '.join(sorted(hit))})")
        print()


if __name__ == "__main__":
    main()
