"""Search every place a proposed drop could break or block, one pattern per drop.

    python cleanroom/check-1/search_drops.py > cleanroom/check-1/search_drops.txt

Places: the hard set (minilink's ``examples/`` and the 20 course notebooks), the tutorials,
the rest of the teaching repository (all of it), workbench (all of it), and ROADMAP and TODO.
Each row: the drop, the pattern (a ripgrep regex), the count of files per place, and the files
outside the library's own tests. Notebooks are searched as text (their JSON source).
"""

import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TEACHING = Path("/home/user/teaching")
WORKBENCH = Path("/home/user/workbench")

COURSES = []
for course in ("gro501", "gro860"):
    text = (TEACHING / "courses" / f"{course}.md").read_text()
    COURSES += sorted({m for m in re.findall(r"[\w/]+\.ipynb", text)})
COURSE_FILES = {str(p) for name in COURSES for p in TEACHING.rglob(Path(name).name) if p.suffix == ".ipynb"}

PLACES = {
    "examples": [ROOT / "examples" / "game_mode"] + sorted((ROOT / "examples").glob("*.py")),
    "tutorials": [ROOT / "tutorials"],
    "teaching": [TEACHING],
    "workbench": [WORKBENCH],
    "roadmap/todo": [ROOT / "docs/dev/ROADMAP.md", ROOT / "docs/plans/TODO.md"],
}

# (area, drop, pattern)
DROPS = [
    # Core
    ("core", "expose_state", r"expose_state"),
    ("core", "ParamTree path helpers", r"held_params|member_keys|with_leaf|param_view|delegated_params|set_leaf|write_in_place"),
    ("core", "ParamTree by name", r"ParamTree|OwnParams"),
    ("core", "NativeSampledSystem / exact hold", r"NativeSampledSystem|solver=\\?[\"']exact"),
    ("core", "SampledSystem kind=", r"kind=\\?[\"'](law|model|plant)"),
    ("core", "GeneralizedMechanicalSystem and its plants", r"GeneralizedMechanicalSystem|Boat2D|Plane3D"),
    ("core", "linear lattice names", r"\bLTISystem|LinearizedSystem|DiscreteLTISystem|StateSpaceSystem|LinearizedStepSystem|OperatingPoint|ConstantMatrices"),
    ("core", "autowire", r"autowire"),
    ("core", "expose / disconnect / subsystem_id", r"\.expose\(|\.disconnect\(|subsystem_id|subsystem_signal"),
    ("core", "closed_loop reference= / filter=", r"closed_loop\([^)]*(reference|filter)="),
    ("core", "feedback(", r"\bfeedback\("),
    ("core", "on_the_loop_clock / assembly helpers", r"on_the_loop_clock|add_system_to_diagram|algebra_of|propagate_animation_camera|inline_diagram"),
    ("core", "multi-rate (several % clocks)", r"hybrid_multi_rate|mpc_dual_rate|dual.rate|multi.rate"),
    ("core", "flatten=", r"flatten=|flatten_diagram"),
    ("core", "render / get_diagram / plot_input_output_map", r"\.render\(|get_diagram|plot_input_output_map"),
    ("core", "Trajectory save/load", r"\.save\(|Trajectory\.load|traj\w*\.load"),
    ("core", "Trajectory resample / at", r"\.resample\(|traj\w*\.at\("),
    ("core", "Trajectory with_cost", r"with_cost"),
    ("core", "Step block", r"\bStep\("),
    ("core", "UnitDelay / NoiseSource", r"UnitDelay|NoiseSource"),
    ("core", "Integrator / Mux / Sum / Source / LowPassFilter", r"\bIntegrator\(|\bMux\(|\bSum\(|\bSource\(|LowPassFilter"),
    ("core", "StepCost / SampledCost", r"StepCost|SampledCost"),
    ("core", "CallableSet / OutputField / Particles", r"CallableSet|OutputField|Particles"),
    ("core", "barrier shapings", r"inverse_barrier|occupancy|quadratic_hinge|quadratic_excess|QuadraticHinge"),
    ("core", "field adapters", r"FieldSet|FieldInputSet|FieldCost|FieldTerminalCost"),
    ("core", "IntersectionInputSet", r"IntersectionInputSet|IntersectionSet"),
    ("core", "compute_rollout / plot_rollout / rollout_batch / compute_cost", r"compute_rollout|plot_rollout|rollout_batch|compute_cost"),
    ("core", "LaTeX reprs", r"_repr_latex_|latex"),
    ("core", "Demux / slice ports", r"Demux|\[\d+:\d+\]\""),
    ("core", "linearize eps", r"linearize\([^)]*eps="),
    ("core", "core.backends internals", r"core\.backends|array_module|require_jax"),
    ("core", "compile( on a system / evaluator methods", r"\.compile\(backend|rollout_dense|call_params|port_signals"),
    ("core", "StepSystem / StepDiagramSystem", r"StepSystem|StepDiagramSystem"),
    ("core", "Manipulator", r"Manipulator|UR5|ur5"),
    # Simulation
    ("sim", "solver presets beyond scipy/euler/rk4", r"scipy_stiff|scipy_tight|scipy_dop|scipy_lsoda|scipy_bdf|scipy_radau|\"(Radau|BDF|LSODA|DOP853)\""),
    ("sim", "solver_warnings=", r"solver_warnings"),
    ("sim", "last_* records", r"last_traj|last_debug|last_solve|n_overruns"),
    ("sim", "StaticSimulator", r"StaticSimulator"),
    ("sim", "clock runner", r"clock_runner|ClockRunner|run_on_host"),
    ("sim", "realtime sync / max_steps", r"sync=|max_steps"),
    ("sim", "RealtimeInput / RealtimeOutput / output=", r"RealtimeInput|RealtimeOutput|RealtimeSimulator\([^)]*output="),
    ("sim", "PygameInput", r"PygameInput"),
    ("sim", "camera_axes / gain= / joystick", r"camera_axes|joystick_axes|PygameInput\([^)]*gain="),
    ("sim", "realtime live plot", r"plot=True|plot_renderer|LivePlot|live_plot"),
    ("sim", "Simulator port=", r"\.solve\([^)]*port=|compute_trajectory\([^)]*port="),
    ("sim", "game( keywords", r"\.game\("),
    ("sim", "RealtimeSimulator", r"RealtimeSimulator"),
    # Trajopt
    ("trajopt", "criterion=", r"criterion="),
    ("trajopt", "X0=", r"\bX0="),
    ("trajopt", "multiple_shooting", r"multiple_shooting|MultipleShooting"),
    ("trajopt", "single_shooting", r"single_shooting|SingleShooting"),
    ("trajopt", "use_hessian / trust-constr", r"use_hessian|trust-constr"),
    ("trajopt", "record_history", r"record_history"),
    ("trajopt", "StepPlanningProblem", r"StepPlanningProblem"),
    ("trajopt", "StepModel / RolloutEnvironment", r"StepModel|RolloutEnvironment"),
    ("trajopt", "problem.discretize", r"problem\w*\.discretize"),
    ("trajopt", "planner.compile() / pv. face / CompiledTrajectoryPlanner", r"planner\w*\.compile\(|\bpv\.|CompiledTrajectoryPlanner"),
    ("trajopt", "solve(params= / planner.params / solution.params", r"solve\([^)]*params=|planner\w*\.params|solution\w*\.params|sol\.params"),
    ("trajopt", "penalize_failure", r"penalize_failure"),
    ("trajopt", "failure_cost", r"failure_cost"),
    ("trajopt", "program_evaluator", r"program_evaluator"),
    ("trajopt", "live_plot (trajopt)", r"live_plot"),
    ("trajopt", "as_step_system", r"as_step_system"),
    ("trajopt", "gd / adam methods", r"method=\\?[\"'](gd|adam)"),
    ("trajopt", "ipopt", r"ipopt"),
    ("trajopt", "cvar / difference / evaluate_trajectory", r"\.cvar|\.difference\(|evaluate_trajectory"),
    ("trajopt", "default_initial_trajectory / guess=", r"default_initial_trajectory|guess="),
    ("trajopt", "maxiter on trajopt / n_iterations", r"maxiter|n_iterations"),
    ("trajopt", "Transcription classes", r"DirectCollocationTranscription|ShootingTranscription|Transcription\("),
]


def files_matching(pattern, roots):
    cmd = ["rg", "-l", "-e", pattern, "--glob", "*.py", "--glob", "*.ipynb", "--glob", "*.md"]
    out = subprocess.run(cmd + [str(r) for r in roots], capture_output=True, text=True).stdout
    return sorted(set(out.split()))


def short(path):
    for base, name in ((TEACHING, "teaching"), (WORKBENCH, "workbench"), (ROOT, "minilink")):
        try:
            return f"{name}/{Path(path).relative_to(base)}"
        except ValueError:
            continue
    return path


if __name__ == "__main__":
    for area, drop, pattern in DROPS:
        print(f"## [{area}] {drop}    /{pattern}/")
        for place, roots in PLACES.items():
            found = files_matching(pattern, roots)
            if place == "teaching":
                course = [f for f in found if f in COURSE_FILES]
                rest = [f for f in found if f not in COURSE_FILES]
                print(f"  course notebooks ({len(course)}): {', '.join(short(f) for f in course)}")
                print(f"  teaching other ({len(rest)}): {', '.join(short(f) for f in rest)}")
            else:
                print(f"  {place} ({len(found)}): {', '.join(short(f) for f in found)}")
        print()
