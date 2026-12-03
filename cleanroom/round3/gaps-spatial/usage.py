"""Count where each public name of the four unreviewed areas is written, by tier.

    python cleanroom/round3/gaps-spatial/usage.py > cleanroom/round3/gaps-spatial/usage.txt

The areas: ``planning/spatial/``, ``estimation/``, ``interfaces/`` (Gymnasium) and
``experimental/c_export/``.

Tiers, each read on its newest branch through git (no checkout is touched):

- hard: minilink's ``examples/`` (the scripts and the games) and the 20 course notebooks
  on the two lists of teaching ``courses/*.md``;
- tutorial: minilink's ``tutorials/``;
- tests: minilink's ``tests/`` and ``benchmarks/``;
- docs: minilink's ``docs/make_assets.py`` and the library outside the area itself;
- teaching: the rest of the teaching repository (``origin/dev-alex``);
- workbench: ``prototypes/`` and ``courses/`` of workbench (``dev-alex``), ``log/`` apart;
- wb-log: workbench's frozen ``log/`` (counted only);
- jaxnet: jaxnet (``dev``).

A name counts once per file that writes it as a word.
"""

import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
TEACHING = ("/home/user/teaching", "origin/dev-alex")
WORKBENCH = ("/home/user/workbench", "dev-alex")
JAXNET = ("/home/user/jaxnet", "dev")

AREAS = {
    "spatial": """
        ReferenceTrack Scene mount car_outline point_probe disc CollisionBody
        ClearanceField CostDensityField PathDistanceField CorridorMarginField
        clearance_field cost_field distance_field corridor_field corridor_margin
        cost_density GaussianField WorkspaceField workspace_fields plot_scene plot_track
        plot_cost_field is_3d show_clearance_contour TrackCorridorOverlay as_visualizer
        sample_grid pad_bounds iter_probes collision_spheres body_poses
        iter_placed_parts quadratic_hinge quadratic_excess inverse_barrier occupancy
        mpc_animation_overlays
    """,
    "estimation": """
        StateObserver kalman luenberger kalman_gain luenberger_gain lqg observer
    """,
    "gymnasium": """
        Sys2Gym from_problem SB3Controller ProblemEnv render_mode termination_is_reached
        clipping_inputs clipping_states substeps check_env
    """,
    "c_export": """
        export_system_to_c load_exported_c compile_c_shared transpile_jaxpr_to_c
    """,
}

# Files of the areas themselves are not callers
OWN = (
    "minilink/planning/spatial/",
    "minilink/estimation/",
    "minilink/interfaces/",
    "minilink/experimental/",
)


def git_files(repo, ref, suffixes=(".py", ".ipynb")):
    """``{path: text}`` of every file of ``repo`` at ``ref`` with one of ``suffixes``."""
    names = subprocess.run(
        ["git", "-C", repo, "ls-tree", "-r", "--name-only", ref],
        capture_output=True,
        text=True,
        check=True,
    ).stdout.split()
    out = {}
    for name in names:
        if name.endswith(suffixes):
            out[name] = subprocess.run(
                ["git", "-C", repo, "show", f"{ref}:{name}"],
                capture_output=True,
                text=True,
                errors="ignore",
            ).stdout
    return out


def local_files(globs):
    out = {}
    for pattern in globs:
        for p in sorted(ROOT.glob(pattern)):
            rel = str(p.relative_to(ROOT))
            if "__pycache__" in rel or rel.startswith(OWN):
                continue
            out[rel] = p.read_text(errors="ignore")
    return out


def tiers():
    teaching = git_files(*TEACHING)
    lists = {k: v for k, v in git_files(*TEACHING, suffixes=(".md",)).items() if k.startswith("courses/")}
    on_list = set()
    for text in lists.values():
        for link in re.findall(r"\(\.\./([\w/]+\.ipynb)\)", text):
            on_list.add(link)
    workbench = git_files(*WORKBENCH)
    return {
        "hard": {
            **local_files(["examples/*.py", "examples/game_mode/*.py"]),
            **{f"teaching:{k}": v for k, v in teaching.items() if k in on_list},
        },
        "tutorial": local_files(["tutorials/**/*.ipynb"]),
        "tests": local_files(["tests/**/*.py", "benchmarks/**/*.py"]),
        "library": local_files(["minilink/**/*.py", "docs/make_assets.py"]),
        "teaching": {k: v for k, v in teaching.items() if k not in on_list},
        "workbench": {k: v for k, v in workbench.items() if not k.startswith("log/")},
        "wb-log": {k: v for k, v in workbench.items() if k.startswith("log/")},
        "jaxnet": git_files(*JAXNET),
    }, sorted(on_list)


def main():
    texts, on_list = tiers()
    print(f"course notebooks found on the lists: {len(on_list)}")
    for area, names in AREAS.items():
        print(f"\n## {area}\n")
        print(f"{'name':24s} " + " ".join(f"{t:>9s}" for t in texts))
        for name in names.split():
            pattern = re.compile(rf"(?<![\w]){re.escape(name)}\b")
            counts = [sum(bool(pattern.search(t)) for t in texts[tier].values()) for tier in texts]
            print(f"{name:24s} " + " ".join(f"{c:9d}" for c in counts))
        # Which hard-tier and tutorial files use the area at all
        anyname = re.compile(r"(?<![\w])(" + "|".join(map(re.escape, names.split())) + r")\b")
        for tier in ("hard", "tutorial", "teaching", "workbench"):
            users = sorted(k for k, t in texts[tier].items() if anyname.search(t))
            print(f"  {tier} files: {', '.join(users) if users else '-'}")


if __name__ == "__main__":
    main()
