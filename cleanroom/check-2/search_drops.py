"""(Adapted from check-1: same places, same output; the drops of planners, control and graphics.)

Search every place a proposed drop could break or block, one pattern per drop.

    python cleanroom/check-2/search_drops.py > cleanroom/check-1/search_drops.txt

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
    # Planners: value iteration
    ("planners", "VI loop engine", r"method=\\?[\"']loop|backend=\\?[\"']loop|backward_step_loop"),
    ("planners", "VI JAX engine (dp_jax, or the DP keyword on one line; multi-line calls checked by hand)", r"dp_jax|DynamicProgrammingPlanner\([^)]*backend=\\?[\"']jax|ensure_jax_transition"),
    ("planners", "VI interpolation=", r"interpolation=\\?[\"'](nearest|cubic|quintic)"),
    ("planners", "VI StateSpaceGrid solver=rk4", r"StateSpaceGrid\([^)]*solver="),
    ("planners", "VI out_of_bound_cost (callable or number)", r"out_of_bound_cost"),
    ("planners", "VI evaluate_policy", r"evaluate_policy"),
    ("planners", "VI clean_infeasible", r"clean_infeasible"),
    ("planners", "VI solve_steps", r"solve_steps"),
    ("planners", "grid save/load", r"StateSpaceGrid\.load|grid\w*\.save\(|grid\w*\.load\("),
    ("planners", "approximation.py names", r"LinearApproximator|QuadraticFeatures|RadialBasisFeatures|ConcatenatedFeatures|dynamic_programming\.approximation"),
    ("planners", "VI plots (cost-to-go / control law / animations)", r"plot_cost_to_go|animate_cost_to_go|animate_policy|plot_policy|animate_sweeps|plot_value"),
    ("planners", "LQRPlanner knobs", r"LQRPlanner\([^)]*(x_bar|u_bar|dt=|n_samples|method=|eps=|\bt=)"),
    ("planners", "lqr_matrices", r"lqr_matrices"),
    ("planners", "LQRPlanner", r"LQRPlanner"),
    # Planners: search
    ("planners", "RRT*", r"RRTStar|rrt_star"),
    ("planners", "steering extender / functions", r"SteeringExtender|StraightLineSteering|SteeringFunction"),
    ("planners", "Dubins", r"Dubins|dubins"),
    ("planners", "search live plot / callbacks", r"LiveSearchPlot|TreeSearchIteration|callback="),
    ("planners", "animate_search / animate_convergence / plot_tree", r"animate_search|animate_convergence|plot_tree"),
    ("planners", "k-d tree / nearest_method", r"nearest_method|kdtree|KDTree"),
    ("planners", "metric= / edge_resolution / max_sample_attempts / return_best_effort", r"metric=|edge_resolution|max_sample_attempts|return_best_effort"),
    ("planners", "path_cost", r"path_cost"),
    ("planners", "RRTPlanner", r"RRTPlanner"),
    # Planners: MPPI and MPC
    ("planners", "MPPI control_cost=", r"control_cost="),
    ("planners", "MPPI options (discount, top_k, predict_start, covariance noise)", r"MPPIPlanner\([^)]*(discount|top_k|predict_start)|predict_start|S_weighted|exit_rate"),
    ("planners", "MPPIPlanner", r"MPPIPlanner"),
    ("planners", "PlanFollower", r"PlanFollower"),
    ("planners", "plot_sampled_futures / mpc_plans_from_rollout / mpc_sampled_futures", r"plot_sampled_futures|mpc_plans_from_rollout|mpc_sampled_futures|SampledFutures"),
    ("planners", "mpc_animation_overlays traj= / block= / reference_pad", r"mpc_animation_overlays|reference_pad"),
    ("planners", "traced / tuned MPC (compile of an mpc, wrt=controller.solve)", r"compile\(\s*mpc|wrt=\\?[\"']controller\.solve|controller\.solve\.cost"),
    ("planners", "MPC x_ref / u_ref ports", r"x_ref|u_ref"),
    ("planners", "ModelPredictiveController", r"ModelPredictiveController"),
    # Planners: RL
    ("planners", "RL method other than ppo", r"method=\\?[\"'](sac|reinforce|actor_critic|a2c|q_learning|sarsa)"),
    ("planners", "tabular RL", r"TabularLearningPlanner|QLearning|SARSA|MonteCarloControl|EpsilonGreedy|\bUCB\b"),
    ("planners", "SAC / ReplayBuffer / QFunction / SquashedGaussianHead", r"\bSAC\b|ReplayBuffer|QFunction|SquashedGaussianHead"),
    ("planners", "REINFORCE / actor-critic classes", r"REINFORCE|Reinforce\b|ActorCritic"),
    ("planners", "RL planner options", r"ReinforcementLearningPlanner\([^)]*(features=|actor=|activation=|training_zone=|reward=|solver=|substeps=|log_std_init=)|log_std_init|training_zone"),
    ("planners", "ReinforcementLearningPlanner", r"ReinforcementLearningPlanner"),
    ("planners", "RolloutEnvironment", r"RolloutEnvironment"),
    ("planners", "ExplorationPolicy / gae / returns_to_go", r"ExplorationPolicy|\bgae\(|returns_to_go"),
    # Control and analysis
    ("control", "linearization knobs on analysis verbs", r"(bode|margins|pzmap|root_locus|step_response|transfer_function|frequency_response|nyquist|controllability|observability|sensitivity|region_of_attraction)\([^)]*(method=|eps=|params=|n_samples=)"),
    ("control", "linearize eps= / method=", r"linearize\([^)]*(eps=|method=)"),
    ("control", "z-domain (period=, analysis of a sampled loop)", r"period=|z-domain|z domain|plan z|plan en z"),
    ("control", "minimal=", r"minimal="),
    ("control", "linearize_matrices / modal_analysis / poles verb", r"linearize_matrices|modal_analysis|\.poles\(|analysis\.poles|import[^\n]*\bpoles\b"),
    ("control", "controllability_matrix / observability_matrix", r"controllability_matrix|observability_matrix"),
    ("control", "region_of_attraction simulation / basin=", r"method=\\?[\"']simulation|basin="),
    ("control", "sensitivity functions", r"complementary_sensitivity|load_sensitivity|noise_sensitivity|\bsensitivity\("),
    ("control", "OutputReference", r"OutputReference"),
    ("control", "TimeVaryingFeedback / TrajectoryFeedback / K_after / after=", r"TimeVaryingFeedback|TrajectoryFeedback|K_after|after=\\?[\"']"),
    ("control", "lqr_gain_schedule", r"lqr_gain_schedule"),
    ("control", "JointImpedance / IntegralImpedance", r"JointImpedance|IntegralImpedance"),
    ("control", "GMC714 laws (TaskImpedance, ComputedTorque, SlidingMode, TaskKinematic)", r"TaskImpedance|ComputedTorque|SlidingMode|TaskKinematic"),
    ("control", "Impedance", r"\bImpedance\("),
    ("control", "path tracking laws", r"PurePursuit|Stanley|LineOfSight|HeadingController"),
    ("control", "GaussianPolicy / SquashedGaussianPolicy / angle_features", r"GaussianPolicy|angle_features"),
    ("control", "NeuralPolicy display options", r"squash=|show_setpoint|setpoint_plant|setpoint_radius|task_target"),
    ("control", "NeuralPolicy", r"NeuralPolicy"),
    ("control", "PID options with no user", r"e_int_min|e_int_max|y_filt0"),
    ("control", "PID family names", r"\b(PID|PI|PD|P)\("),
    ("control", "nyquist / frequency_response / step_info", r"nyquist|frequency_response\(|step_info"),
    ("control", "analysis plot passthrough (title=, figsize=, ax=, renderer=)", r"plot_(bode|pzmap|root_locus|step_response|nyquist)\([^)]*(title=|figsize=|ax=|renderer=)"),
    ("control", "place / place_gain", r"\bplace\(|place_gain"),
    ("control", "linearize wires of=", r"linearize\([^)]*of="),
    # Graphics
    ("graphics", "renderer=plotly", r"renderer\s*=\s*\\?[\"']plotly|RENDERER\s*=\s*\\?[\"']plotly"),
    ("graphics", "renderer= keyword at all", r"renderer\s*="),
    ("graphics", "plot_renderer=", r"plot_renderer"),
    ("graphics", "FigureSpec and layer classes", r"FigureSpec|\bPanel\(|\bTrace\(|RefLine|\bHeatmap\(|\bContour\(|\bSurface\(|\bArrows\(|\bNote\("),
    ("graphics", "is_3d", r"is_3d"),
    ("graphics", "time-indexed primitives / SceneHistory", r"HorizonPolyline|TrajectoryPolyline|SceneHistory"),
    ("graphics", "primitives dropped as classes", r"\bRod\(|\bPlane\(|ExtrudedPolygon|TorqueArrow|CustomLine"),
    ("graphics", "primitives kept as names", r"\bArrow\(|point_pose|spring_between"),
    ("graphics", "graphical.animation.primitives import", r"graphical\.animation\.primitives|graphical\.animation import"),
    ("graphics", "animate(camera=) / camera_priority", r"animate\([^)]*camera=|camera_priority"),
    ("graphics", "sys.render(", r"\.render\("),
    ("graphics", "diagram topology / exporter", r"DiagramTopology|export_diagram_topology|TopologyExporter|diagram_topology"),
    ("graphics", "plot_input_output_map", r"plot_input_output_map"),
    ("graphics", "plot_control_law", r"plot_control_law"),
    ("graphics", "save to gif / mp4 / html", r"\.save\([^)]*\.(gif|mp4|html)"),
    ("graphics", "show=inline / window", r"show=\\?[\"'](inline|window)"),
    ("graphics", "plot_diagram", r"plot_diagram"),
    ("graphics", "live plot (plot=True)", r"plot=True|LivePlot|live_plot"),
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
