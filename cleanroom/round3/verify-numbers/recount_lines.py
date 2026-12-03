"""Recount every line figure of the two syntheses that names today's code or a prototype.

    python cleanroom/round3/verify-numbers/recount_lines.py > cleanroom/round3/verify-numbers/recount_lines.txt

One counter, check-1's (``count.py`` in this folder, copied unchanged):

- physical: ``len(source.splitlines())``;
- code: lines that carry a token other than a comment or layout, minus docstring lines.

A target is a path (file or folder, every ``.py`` under it) or ``path::Name`` / ``path::Class.method``
(the definition's span, decorators included). Each row prints the synthesis's figure, its unit
(code or physical, as the synthesis states it), and both recounted values.
"""

import ast
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from count import counts, files_of  # noqa: E402


def code_lines(source):
    import io
    import tokenize

    from count import SKIP

    docstrings = set()
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            first = node.body[0] if node.body else None
            if (
                isinstance(first, ast.Expr)
                and isinstance(first.value, ast.Constant)
                and isinstance(first.value.value, str)
            ):
                docstrings.update(range(first.lineno, first.end_lineno + 1))
    code = set()
    for token in tokenize.generate_tokens(io.StringIO(source).readline):
        if token.type not in SKIP:
            code.update(range(token.start[0], token.end[0] + 1))
    return code - docstrings


def find(tree, dotted):
    nodes = tree.body
    found = None
    for part in dotted.split("."):
        found = next(
            (
                n
                for n in nodes
                if isinstance(n, (ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef))
                and n.name == part
            ),
            None,
        )
        if found is None:
            raise KeyError(dotted)
        nodes = found.body
    return found


def count_target(target):
    """``(files, physical, code)`` of one target (comma-separated items)."""
    files = physical = code = 0
    for item in target.split(","):
        if "::" in item:
            path, names = item.split("::")
            source = open(path, encoding="utf-8").read()
            tree = ast.parse(source)
            lines = code_lines(source)
            for name in names.split("+"):
                node = find(tree, name)
                start = min([node.lineno] + [d.lineno for d in node.decorator_list])
                span = set(range(start, node.end_lineno + 1))
                physical += len(span)
                code += len(lines & span)
            files += 1
            continue
        for f in files_of(item):
            p, c, _ = counts(f)
            files, physical, code = files + 1, physical + p, code + c
    return files, physical, code


L = "minilink/"
PLANNING_TRAJOPT = ",".join(
    L + "planning/" + p
    for p in (
        "comparison.py", "environment.py", "evaluation.py", "evaluator.py", "initial_guess.py",
        "planner.py", "plotting.py", "policies.py", "problems.py", "results.py",
        "step_model.py", "step_problems.py", "trajectory_optimization/__init__.py",
        "trajectory_optimization/compiled.py", "trajectory_optimization/direct_collocation.py",
        "trajectory_optimization/live_plot.py", "trajectory_optimization/multiple_shooting.py",
        "trajectory_optimization/planner.py", "trajectory_optimization/shooting.py",
        "trajectory_optimization/transcription.py",
    )
)
PLANNERS = ",".join(
    [
        L + "planning/dynamic_programming",
        L + "planning/search",
        L + "planning/trajectory_optimization/path_integral.py",
        L + "planning/trajectory_optimization/mpc",
        L + "learning",
    ]
)
CORE = f"{L}core,{L}blocks,{L}dynamics/abstraction"
CONTROL = f"{L}control,{L}analysis"
INITS = f"{L}__init__.py,{L}planning/__init__.py,{L}catalog,{L}dynamics/__init__.py"
VI_ENGINES = f"{L}planning/dynamic_programming/dp_jax.py"

# (label, synthesis, the figure it states, unit, target)
ROWS = [
    # ---- round 1 synthesis, §1 and §2.1: today's library and areas
    ("library, files", "R1 §1", 290, "files", L),
    ("library", "R1 §1", 84663, "physical", L),
    ("library", "R1 §1, R2 §4", 50401, "code", L),
    ("core area", "R1 §2.1", 11219, "code", CORE),
    ("simulation area", "R1 §2.1", 2072, "code", L + "simulation"),
    (
        "trajopt area (planning problem, judge, trajopt, optimizer)",
        "R1 §2.1",
        7665,
        "code",
        PLANNING_TRAJOPT + "," + L + "optimization",
    ),
    ("other planners area", "R1 §2.1", 6079, "code", PLANNERS),
    ("control and analysis area", "R1 §2.1", 4217, "code", CONTROL),
    (
        "graphics machinery (skins apart)",
        "R1 §2.1",
        7306,
        "code",
        ",".join(
            os.path.join(L + "graphical", p)
            for p in sorted(os.listdir(L + "graphical"))
            if p not in ("catalog", "__pycache__", "assets")
        ),
    ),
    ("catalog plants", "R1 §1", 6369, "code", L + "dynamics/catalog"),
    ("catalog skins", "R1 §1", 1934, "code", L + "graphical/catalog"),
    ("planning/spatial", "R1 §1, §2.3", 999, "code", L + "planning/spatial"),
    ("experimental", "R1 §1, §2.3", 1704, "code", L + "experimental"),
    ("interfaces", "R1 §2.3", 221, "code", L + "interfaces"),
    ("estimation", "R1 §2.3", 206, "code", L + "estimation"),
    ("package __init__ files and catalog index", "R1 totals.py", 410, "code", INITS),
    (
        "interfaces + estimation + inits",
        "R1 §1",
        837,
        "code",
        f"{L}interfaces,{L}estimation," + INITS,
    ),
    # ---- prototypes (round 1)
    ("core A prototype, all (spine 882 + adopt.py 87)", "R1 §2.1, §6.3; check-1", 969, "code", "cleanroom/core-a/prototype"),
    ("core A harness adopt.py", "check-1", 87, "code", "cleanroom/core-a/prototype/adopt.py"),
    ("core B prototype, all", "check-1", 1039, "code", "cleanroom/core-b/prototype"),
    ("simulation prototype", "R1 §2.1, §6.3", 416, "code", "cleanroom/simulation/prototype"),
    ("trajopt prototype", "R1 §2.1, §6.1", 771, "code", "cleanroom/trajopt/prototype"),
    ("planners prototype", "R1 §6.3", 986, "code", "cleanroom/planners/prototype"),
    ("control prototype (with __init__)", "R1 §2.1, §6.3", 796, "code", "cleanroom/control/prototype"),
    ("graphics prototype (minigfx)", "R1 §2.1, §6.1", 709, "code", "cleanroom/graphics/prototype/minigfx"),
    # ---- named pieces of today's code, round 1
    ("trajectory-optimization files (7 + initial_guess)", "R1 §2.1 (1,957)", 1957, "code",
     ",".join(L + "planning/trajectory_optimization/" + p for p in (
         "__init__.py", "compiled.py", "direct_collocation.py", "live_plot.py",
         "multiple_shooting.py", "planner.py", "shooting.py", "transcription.py"))
     + "," + L + "planning/initial_guess.py"),
    ("compile (evaluators and plans)", "R1 §5.2 d1, R2 §5.2 d1", 2438, "code", L + "core/compile"),
    ("FigureSpec and its two renderers", "R1 §2.2", 825, "code",
     f"{L}graphical/figure.py,{L}graphical/figure_renderers"),
    ("Plotly animation renderer", "R1 §2.2, R2 Graphics 2", 633, "code",
     L + "graphical/animation/renderers/plotly_renderer.py"),
    ("layered matplotlib frames", "R1 §5.4 G5, R2 Graphics 5", 237, "code",
     L + "graphical/animation/renderers/matplotlib_frames.py"),
    ("graphics signals/", "R1 §6.1", 629, "code", L + "graphical/signals"),
    ("solver classes (SolverBackend and three subclasses)", "R1 §5.4 S1, R2 Sim 1", 338, "code",
     L + "simulation/solvers"),
    ("approximation.py", "R1 §5.4 P3", 199, "physical", L + "planning/dynamic_programming/approximation.py"),
    ("approximation.py", "R2 P3 (−≈110)", 110, "code", L + "planning/dynamic_programming/approximation.py"),
    ("rollout environment", "R1 §5.3 rule 5", 254, "code", L + "planning/environment.py"),
    ("control/stochastic.py", "R1 §5.3 rule 4", 136, "code", L + "control/stochastic.py"),
    ("sensitivity functions module", "R1 §5.4 C9", 139, "code", L + "analysis/sensitivity_functions.py"),
    ("VI loop and JAX engines: dp_jax.py + the JAX build + backward_step_loop", "R1 §2.2 (≈660 physical)", 660,
     "physical", VI_ENGINES + "," + L + "planning/dynamic_programming/discretizer.py::StateSpaceGrid.ensure_jax_transition"
     "+StateSpaceGrid.compute_transition_jax+StateSpaceGrid.build_xnext_jax_chunks,"
     + L + "planning/dynamic_programming/dp.py::DynamicProgrammingPlanner.backward_step_loop"),
    ("math objects (sets, costs, fields, distributions, shaping, kinematics, geometry/)", "R1 §6.4 (≈2,138)", 2138,
     "code", ",".join(L + "core/" + p for p in ("costs.py", "sets.py", "distributions.py", "fields.py", "shaping.py",
                                                "kinematics.py", "geometry"))),
    # ---- named pieces of today's code, round 2
    ("params.py", "R2 core 4b", 510, "code", L + "core/params.py"),
    ("facades", "R2 core 7", 1082, "code", L + "core/facades"),
    ("linear classes (state_space.py)", "R2 core 6", 361, "code", L + "dynamics/abstraction/state_space.py"),
    ("GeneralizedMechanicalSystem", "R2 core 10", 115, "code", L + "dynamics/abstraction/generalized_mechanical.py"),
    ("NativeSampledSystem", "R2 core 3f", 72, "code", L + "core/discrete/sampled_system.py::NativeSampledSystem"),
    ("planner compile face (compiled.py)", "R2 trajopt 1", 244, "code", L + "planning/trajectory_optimization/compiled.py"),
    ("multiple_shooting.py", "R2 trajopt 2", 110, "code", L + "planning/trajectory_optimization/multiple_shooting.py"),
    ("step problem (step_problems + step_model)", "R2 trajopt 6", 630, "code",
     f"{L}planning/step_problems.py,{L}planning/step_model.py"),
    ("LiveSearchPlot (search/live_plot.py)", "R2 P4 (132-line class)", 132, "physical", L + "planning/search/live_plot.py"),
    ("trajopt live_plot.py", "R1 §5.4 T9 (48)", 48, "code", L + "planning/trajectory_optimization/live_plot.py"),
    ("IntegralImpedance", "R2 C6", 62, "code", L + "control/impedance.py::IntegralImpedance"),
    ("JointImpedance", "R2 §7", 55, "code", L + "control/robotic.py::JointImpedance"),
    ("StaticSimulator module", "R2 Sim 5", None, "code", L + "simulation/static_simulator.py"),
    ("finite-horizon law per stage (today)", "R1 §5.4 P2, R2 P2 (≈130 physical)", 130, "physical", None),
    ("JAX VI engine: dp_jax.py + StateSpaceGrid's three JAX build methods", "R2 P1b (≈584 physical)", 584, "physical",
     VI_ENGINES + "," + L + "planning/dynamic_programming/discretizer.py::StateSpaceGrid.ensure_jax_transition"
     "+StateSpaceGrid.compute_transition_jax+StateSpaceGrid.build_xnext_jax_chunks"),
    ("VI loop engine: DynamicProgrammingPlanner.backward_step_loop", "R1 §2.2 (part of ≈660)", None, "physical",
     L + "planning/dynamic_programming/dp.py::DynamicProgrammingPlanner.backward_step_loop"),
    ("host clock runner (clock_runner.py)", "R2 Sim 6 (59)", 59, "code", L + "simulation/discrete/clock_runner.py"),
    ("Meshcat pipelined window (PipelinedWindow + pipelined)", "R2 §3 44 (48)", 48, "code",
     L + "graphical/animation/renderers/meshcat_renderer.py::PipelinedWindow+pipelined"),
    ("poles", "R2 C13 (15)", 15, "code", L + "analysis/modal.py::poles"),
]


def main():
    print(f"{'figure':62s} {'source':34s} {'stated':>8s} {'unit':>8s} {'phys':>7s} {'code':>7s} {'files':>5s}  diff")
    for label, source, stated, unit, target in ROWS:
        if target is None:
            print(f"{label:62s} {source:34s} {stated!s:>8s} {unit:>8s} {'(located by hand, see report)':>30s}")
            continue
        files, physical, code = count_target(target)
        value = {"code": code, "physical": physical, "files": files}[unit]
        diff = "" if stated is None else f"{value - stated:+d}"
        print(f"{label:62s} {source:34s} {stated!s:>8s} {unit:>8s} {physical:7d} {code:7d} {files:5d}  {diff}")


if __name__ == "__main__":
    main()
