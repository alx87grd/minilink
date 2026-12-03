"""Who writes a feature: files matching each pattern, by group (hard requirements, tutorials, teaching, workbench, library).

Run from the worktree root: python cleanroom/trajopt/usage.py. Notebooks are read as their code cells.
"""

import glob
import json
import pathlib
import re

ROOT = pathlib.Path(".")
TEACHING = pathlib.Path("/home/user/teaching")
WORKBENCH = pathlib.Path("/home/user/workbench")
NOTEBOOK_LIST = ROOT / "cleanroom/requirements/courses_trace/notebooks.txt"

PATTERNS = {
    "X0=": r"\bX0\s*=",
    "criterion=": r"criterion\s*=",
    "penalize_failure=": r"penalize_failure\s*=",
    "failure_cost=": r"failure_cost\s*=",
    "distributions=": r"distributions\s*=",
    "disturbances=": r"disturbances\s*=",
    "discount_rate=": r"discount_rate\s*=",
    "goal_point(": r"\.goal_point\(",
    "cost_bound(": r"\.cost_bound\(",
    "horizon_kind(": r"\.horizon_kind\(",
    "realize(": r"\.realize\(",
    "nominal()": r"\.nominal\(\)",
    "sample_params(": r"\.sample_params\(",
    "problem.discretize(": r"problem\w*\.discretize\(",
    "StepPlanningProblem(": r"StepPlanningProblem\(",
    ".evaluate(": r"\.evaluate\(",
    ".compare(": r"\.compare\(",
    ".compile( on a problem": r"problem\w*\.compile\(",
    ".program(": r"\.program\(",
    "evaluate_trajectory": r"evaluate_trajectory",
    ".difference(": r"\.difference\(",
    ".cvar(": r"\.cvar\(",
    "TrajectoryOptimizationPlanner": r"TrajectoryOptimizationPlanner\(",
    "direct_collocation": r"direct_collocation",
    "single_shooting": r"single_shooting",
    "multiple_shooting": r"multiple_shooting",
    "Transcription classes": r"(DirectCollocation|Shooting|MultipleShooting)Transcription",
    "use_hessian": r"use_hessian",
    "feasibility_tol": r"feasibility_tol",
    "guess=": r"\bguess\s*=",
    "live_plot": r"live_plot",
    "record_history (trajopt)": r"TrajectoryOptimization.*record_history|record_history.*trajopt",
    "callback=": r"callback\s*=",
    "solve(params=": r"\.solve\(\s*params\s*=",
    "planner.compile()": r"planner\w*\.compile\(|trajopt\w*\.compile\(",
    "pv. face": r"\bpv\.",
    "default_initial_trajectory": r"default_initial_trajectory",
    "MathematicalProgram(": r"MathematicalProgram\(",
    "Optimizer(": r"Optimizer\(",
    "method='slsqp'": r"method\s*=\s*['\"]slsqp",
    "method='ipopt'": r"ipopt",
    "method='trust-constr'": r"trust-constr",
    "method='l-bfgs'": r"l-bfgs",
    "method='gd'": r"method\s*=\s*['\"]gd",
    "method='adam'": r"method\s*=\s*['\"]adam",
    "n_iterations=": r"n_iterations\s*=",
    "as_step_system": r"as_step_system",
    "program_evaluator": r"program_evaluator",
    "solution.params / planner.params": r"\b(solution|plan|sol|planner|trajopt|vi|lqr)\.params\b",
    "solution.family": r"\.family\b",
    "plot_cost(": r"\.plot_cost\(",
    "Planner.cost_to_go(": r"planner\w*\.cost_to_go\(",
    "RolloutEnvironment": r"RolloutEnvironment",
}


def code_of(path):
    if path.suffix == ".ipynb":
        cells = json.loads(path.read_text()).get("cells", [])
        return "\n".join("".join(c["source"]) for c in cells if c["cell_type"] == "code")
    return path.read_text(errors="ignore")


def groups():
    course = {line.split()[1] for line in NOTEBOOK_LIST.read_text().splitlines() if line.strip()}
    course_files = [TEACHING / f"{name}.ipynb" for name in course]
    hard = [pathlib.Path(p) for p in glob.glob("examples/*.py") + glob.glob("examples/game_mode/*.py")] + course_files
    tutorials = [pathlib.Path(p) for p in glob.glob("tutorials/**/*.ipynb", recursive=True)]
    teaching = [p for p in TEACHING.rglob("*") if p.suffix in (".py", ".ipynb") and p not in course_files and "tests" not in p.parts]
    workbench = [p for p in WORKBENCH.rglob("*") if p.suffix in (".py", ".ipynb")]
    library = [pathlib.Path(p) for p in glob.glob("minilink/**/*.py", recursive=True)]
    return {"hard": hard, "tutorials": tutorials, "teaching": teaching, "workbench": workbench, "library": library}


if __name__ == "__main__":
    texts = {group: [(p, code_of(p)) for p in files] for group, files in groups().items()}
    print(f"{'feature':>34} " + " ".join(f"{g:>10}" for g in texts))
    for name, pattern in PATTERNS.items():
        regex = re.compile(pattern)
        counts = [sum(1 for _, text in files if regex.search(text)) for files in texts.values()]
        print(f"{name:>34} " + " ".join(f"{c:>10}" for c in counts))
