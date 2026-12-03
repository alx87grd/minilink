"""Count where each public name of the control and analysis area is written, by tier of requirement.

    python cleanroom/control/usage.py

Tiers: hard (the flagship examples, the games, the 20 course notebooks), tutorial
(minilink's tutorials/), teaching (the rest of the teaching repository), workbench.
A name counts once per file that writes it as a word (a call, an import or a method).
"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TEACHING = Path("/home/user/teaching")
WORKBENCH = Path("/home/user/workbench")

NAMES = """
jacobian linearize linearize_matrices find_equilibrium controllability observability
controllability_matrix observability_matrix transfer_function pzmap plot_pzmap bode
plot_bode margins nyquist plot_nyquist root_locus plot_root_locus frequency_response
step_response plot_step_response step_info poles modal_analysis animate_modal
region_of_attraction plot_region_of_attraction sensitivity complementary_sensitivity
load_sensitivity noise_sensitivity discretize
lqr lqr_gain place place_gain lqr_finite_horizon lqr_gain_schedule lqr_trajectory lqg
plot_gain_schedule StateFeedback OutputReference TimeVaryingFeedback TrajectoryFeedback
P PI PD PID Impedance IntegralImpedance JointImpedance TaskImpedance TaskKinematic
TaskKinematicNullspace ComputedTorque SlidingMode PurePursuit Stanley LineOfSight
HeadingController NeuralPolicy GaussianPolicy SquashedGaussianPolicy angle_features
minimal show_task_force
""".split()


def files():
    """Every requirement file by tier."""
    course = set()
    for md in (TEACHING / "courses").glob("*.md"):
        course |= set(re.findall(r"[\w/]+\.ipynb", md.read_text()))
    hard = sorted((ROOT / "examples").glob("*.py")) + sorted(
        (ROOT / "examples" / "game_mode").glob("*.py")
    )
    teaching = sorted(TEACHING.rglob("*.ipynb")) + sorted(TEACHING.rglob("*.py"))
    on_list = [
        p for p in teaching if any(str(p).endswith(c.lstrip("/")) for c in course)
    ]
    return {
        "hard": hard + on_list,
        "tutorial": sorted((ROOT / "tutorials").rglob("*.ipynb")),
        "teaching": [p for p in teaching if p not in on_list and ".git" not in p.parts],
        "workbench": [
            p
            for p in sorted(WORKBENCH.rglob("*.py"))
            + sorted(WORKBENCH.rglob("*.ipynb"))
            if ".git" not in p.parts
        ],
    }


def main():
    tiers = files()
    texts = {
        tier: [(p, p.read_text(errors="ignore")) for p in ps]
        for tier, ps in tiers.items()
    }
    print(f"{'name':28s} " + " ".join(f"{t:>9s}" for t in tiers))
    for name in NAMES:
        pattern = re.compile(rf"(?<![\w.]){re.escape(name)}\b|\.{re.escape(name)}\(")
        if name in ("P", "PI", "PD"):
            pattern = re.compile(rf"\b{name}\(|import[^\n]*\b{name}\b")
        counts = [
            sum(bool(pattern.search(text)) for _, text in texts[t]) for t in tiers
        ]
        print(f"{name:28s} " + " ".join(f"{c:9d}" for c in counts))


if __name__ == "__main__":
    main()
