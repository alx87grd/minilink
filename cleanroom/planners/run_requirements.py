"""Run the area's requirement scripts on today's minilink and on the prototype, seeded, and print both sets of numbers.

Usage (from the worktree root, headless):

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/planners/run_requirements.py [case ...]

Each case runs twice in its own process, once per implementation; the prototype
replaces the area's classes on the script's path (the names the script imports
from ``minilink``), everything else is today's library. A case prints its
numbers as JSON and the parent compares them under the tolerance stated in
``CASES``.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
PROTOTYPE = Path(__file__).resolve().parent / "prototype"
TEACHING = Path(os.environ.get("TEACHING", "/home/user/teaching"))
OUT = Path(os.environ.get("PLANNERS_OUT", "/tmp/planners-runs"))

#: case -> (script, tolerance statement)
CASES = {
    "pendulum_value_iteration": (
        ROOT / "examples/pendulum_value_iteration.py",
        "same scheme: the table J to 1e-9 relative on every node, the sweep count equal, "
        "the greedy law equal on the feasible nodes (J below the failure cost), the closed-loop end state to 1e-6",
    ),
    "pendulum_compare_planner": (
        ROOT / "examples/pendulum_compare_planner.py",
        "LQR and value iteration: same scheme, K, P and the table to 1e-9, the simulated J of "
        "each to 1e-3 relative; RRT: another random search, so the verdict is the search "
        "reaching Xf and its plan's nominal J (scored on the problem, no simulation) within 25 %; "
        "the open-loop replays are printed, not judged",
    ),
    "double_integrator_minimum_time": (
        TEACHING / "dynamic_programming/double_integrator_minimum_time.ipynb",
        "same scheme: J*(x0), the sweep counts and the Bellman residual to 1e-9",
    ),
    "double_integrator_policy_evaluation": (
        TEACHING / "dynamic_programming/double_integrator_policy_evaluation.ipynb",
        "same scheme: J_pi and J* tables to 1e-9 on the feasible nodes",
    ),
    "pendulum_cost_to_go_approximation": (
        TEACHING / "dynamic_programming/pendulum_cost_to_go_approximation.ipynb",
        "same scheme: the table and the least-squares weights to 1e-9; the Riccati P exact",
    ),
    "racecar_kinematic_mppi": (
        ROOT / "examples/racecar_kinematic_mppi.py",
        "a sampled method with another random stream: the lap's arc length, its least corridor "
        "and obstacle margins and its running cost within 10 % (both laps clean)",
    ),
    "racecar_dynamic_mpc": (
        ROOT / "examples/racecar_dynamic_mpc.py",
        "the same planner (today's trajectory optimization) closed by the prototype's MPC block: "
        "the same scheme, so the lap's end state and arc length to 1e-6 relative",
    ),
    "drone_learns_to_fly": (
        ROOT / "examples/drone_learns_to_fly.py",
        "a learned law with another random stream: the Monte Carlo E[J] of the learned law within "
        "25 % and the flight's end state near hover (|x| < 0.5) on both",
    ),
}


###############################################################################
# One run, in its own process
###############################################################################


def patch_minilink():
    """Put the prototype's classes where the requirement scripts import them from."""
    sys.path.insert(0, str(PROTOTYPE))
    import lqr_planner
    import mpc
    import path_integral
    import rrt
    import value_iteration

    import minilink
    import minilink.control
    import minilink.planning
    import minilink.planning.trajectory_optimization.mpc as mpc_package

    names = {
        "DynamicProgrammingPlanner": value_iteration.DynamicProgrammingPlanner,
        "StateSpaceGrid": value_iteration.StateSpaceGrid,
        "LQRPlanner": lqr_planner.LQRPlanner,
        "RRTPlanner": rrt.RRTPlanner,
        "KinodynamicExtender": rrt.KinodynamicExtender,
        "MPPIPlanner": path_integral.MPPIPlanner,
        "ModelPredictiveController": mpc.ModelPredictiveController,
        "mpc_animation_overlays": mpc.mpc_animation_overlays,
        "plant_run": mpc.plant_run,
    }
    try:
        import reinforcement_learning

        names["ReinforcementLearningPlanner"] = (
            reinforcement_learning.ReinforcementLearningPlanner
        )
    except ImportError:
        pass
    for module in (minilink, minilink.planning, minilink.control, mpc_package):
        for name, value in names.items():
            if hasattr(module, name):
                setattr(module, name, value)


def code_of(path):
    """A script's source, or a notebook's code cells joined (shell and magic lines dropped)."""
    if path.suffix != ".ipynb":
        return path.read_text()
    cells = json.loads(path.read_text())["cells"]
    lines = []
    for cell in cells:
        if cell["cell_type"] != "code":
            continue
        for line in "".join(cell["source"]).splitlines():
            if line.lstrip().startswith(("%", "!")) or "get_ipython" in line:
                line = line[: len(line) - len(line.lstrip())] + "pass"
            lines.append(line)
    return "\n".join(lines)


def run_one(case, impl):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    if impl == "proto":
        patch_minilink()
    plt.show = lambda *args, **kwargs: None

    script, _ = CASES[case]
    namespace = {"__name__": "__main__", "__file__": str(script)}
    start = time.perf_counter()
    exec(compile(code_of(script), str(script), "exec"), namespace)
    wall = time.perf_counter() - start

    numbers = SUMMARIES[case](namespace)
    numbers["wall_s"] = wall
    tables = numbers.pop("tables", {})
    OUT.mkdir(parents=True, exist_ok=True)
    np.savez(OUT / f"{case}-{impl}.npz", **tables)
    print("NUMBERS " + json.dumps(numbers, default=float))


###############################################################################
# What each case reports
###############################################################################


def vi_numbers(planner):
    record = planner.last_solution.record
    return {"n_iterations": int(record.n_iterations)}, {
        "J": np.asarray(record.J),
        "pi": np.asarray(record.pi),
    }


def summary_pendulum_value_iteration(ns):
    numbers, tables = vi_numbers(ns["planner"])
    traj = ns["traj"]
    numbers["x_end"] = traj.x[-2:, -1].tolist()
    numbers["J_x0"] = float(ns["planner"].cost_to_go(np.array([-0.1, 0.0])))
    numbers["tables"] = tables
    return numbers


def comparison_numbers(comparison):
    return {
        name: [float(evaluation.mean), float(evaluation.success_rate)]
        for name, evaluation in comparison.evaluations.items()
    }


def summary_pendulum_compare_planner(ns):
    numbers = {
        "lqr_K": np.asarray(ns["lqr"].record.K).tolist(),
        "vi_n_iterations": int(ns["vi"].record.n_iterations),
        "rrt": str(ns["rrt"].record),
        "rrt_reached": bool(ns["rrt"].record.success),
        "nominal": comparison_numbers(ns["comparison"]),
        "monte_carlo": comparison_numbers(ns["comparison_x0"]),
    }
    from minilink.planning.comparison import nominal_score_of

    rrt_nominal = nominal_score_of(ns["comparison"], "RRT")
    numbers["rrt_nominal"] = [float(rrt_nominal.mean), bool(rrt_nominal.reached[0])]
    numbers["tables"] = {
        "J": np.asarray(ns["vi"].record.J),
        "P": np.asarray(ns["lqr"].record.P),
    }
    return numbers


def summary_double_integrator_minimum_time(ns):
    planner = ns["planner"]
    numbers, tables = vi_numbers(planner)
    numbers["J_x0"] = float(planner.cost_to_go(ns["X0"]))
    numbers["max_residual_interior"] = float(
        np.abs(ns["residual"][ns["interior"]]).max()
    )
    numbers["t_arrival"] = float(ns["t_arrival"])
    numbers["tables"] = tables
    return numbers


def summary_double_integrator_policy_evaluation(ns):
    numbers = {
        "J_pi_x0": float(ns["J_pi"](ns["X0"])),
        "J_star_x0": float(ns["planner"].cost_to_go(ns["X0"])),
    }
    numbers["tables"] = {
        "J_pi": np.asarray(ns["J_pi"].params["values"]).reshape(-1),
        "J": np.asarray(ns["J_star"]),
    }
    return numbers


def summary_pendulum_cost_to_go_approximation(ns):
    numbers = {
        "w_quadratic": np.asarray(ns["w"]).tolist(),
        "lqr_P": np.asarray(ns["S"]).tolist(),
    }
    numbers["tables"] = {"J": np.asarray(ns["J"]), "J_hat": np.asarray(ns["J_hat"])}
    return numbers


def summary_racecar_kinematic_mppi(ns):
    lap = ns["lap"]
    xy = lap.x[0:2]
    track = ns["track"]
    scene = ns["scene"]
    centre = ns["centre"]
    corridor = track.corridor_field(centre)
    clearance = scene.clearance_field(centre)
    pose = np.stack([lap.x[0], lap.x[1], lap.x[2]], axis=1)
    numbers = {
        "arc_length": float(np.sum(np.linalg.norm(np.diff(xy, axis=1), axis=0))),
        "least_corridor_margin": float(min(corridor.value(p) for p in pose[::5])),
        "least_clearance": float(min(clearance.value(p) for p in pose[::5])),
        "x_end": lap.x[:3, -1].tolist(),
    }
    return numbers


def summary_racecar_dynamic_mpc(ns):
    lap = ns["traj"].of("plant")
    xy = lap.x[0:2]
    return {
        "arc_length": float(np.sum(np.linalg.norm(np.diff(xy, axis=1), axis=0))),
        "x_end": lap.x[:, -1].tolist(),
        "n_overlays": len(ns["overlays"]),
    }


def summary_drone_learns_to_fly(ns):
    evaluation = ns["problem"].evaluate(
        ns["controller"], dt=0.05, n_trials=100, episode_length=10.0, key=1
    )
    return {
        "E_J": float(evaluation.mean),
        "success_rate": float(evaluation.success_rate),
        "x_end": ns["traj"].x[:6, -1].tolist(),
        "record": str(ns["planner"].last_solution.record),
    }


SUMMARIES = {
    name[len("summary_") :]: value
    for name, value in globals().items()
    if name.startswith("summary_")
}


###############################################################################
# The comparison, in the parent
###############################################################################


def launch(case, impl):
    env = dict(
        os.environ,
        MINILINK_HEADLESS="1",
        MPLBACKEND="Agg",
        SDL_VIDEODRIVER="dummy",
        PYTHONPATH=str(ROOT),
    )
    return subprocess.Popen(
        [sys.executable, __file__, "--one", case, impl],
        cwd=str(ROOT),
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )


def numbers_of(output):
    for line in output.splitlines()[::-1]:
        if line.startswith("NUMBERS "):
            return json.loads(line[len("NUMBERS ") :])
    return None


def table_differences(case):
    today = np.load(OUT / f"{case}-today.npz")
    proto = np.load(OUT / f"{case}-proto.npz")
    lines = []
    for key in today.files:
        a, b = today[key], proto[key]
        if a.shape != b.shape:
            lines.append(f"  {key}: shapes {a.shape} vs {b.shape}")
            continue
        scale = max(float(np.max(np.abs(a))), 1e-12)
        close = np.abs(a - b) <= 1e-9 * scale
        lines.append(
            f"  {key}: max |today - proto| = {float(np.max(np.abs(a - b))):.3g} (relative {float(np.max(np.abs(a - b))) / scale:.3g}), entries beyond 1e-9 relative: {int(np.sum(~close))} of {a.size}"
        )
        if key.startswith("J") and a.ndim == 1:
            # The feasible nodes: both tables below their top, the failure cost
            feasible = (a < a.max()) & (b < b.max())
            beyond = int(np.sum(~close[feasible]))
            lines.append(
                f"    on the {int(feasible.sum())} nodes feasible on both: max |difference| {float(np.max(np.abs(a - b)[feasible], initial=0.0)):.3g}, beyond 1e-9 relative: {beyond}"
            )
    return lines


def main(cases):
    results = {}
    pending = [(case, impl) for case in cases for impl in ("today", "proto")]
    running = []
    while pending or running:
        while pending and len(running) < 2:
            case, impl = pending.pop(0)
            running.append((case, impl, launch(case, impl)))
        time.sleep(1.0)
        for item in list(running):
            case, impl, process = item
            if process.poll() is not None:
                output = process.stdout.read()
                results[(case, impl)] = (numbers_of(output), output)
                running.remove(item)

    for case in cases:
        print("=" * 78)
        print(case)
        print("tolerance:", CASES[case][1])
        for impl in ("today", "proto"):
            numbers, output = results[(case, impl)]
            if numbers is None:
                print(
                    f"  {impl}: FAILED\n"
                    + "\n".join("    " + line for line in output.splitlines()[-15:])
                )
            else:
                print(f"  {impl}: {json.dumps(numbers, default=float)}")
        if (
            all(results[(case, impl)][0] is not None for impl in ("today", "proto"))
            and (OUT / f"{case}-today.npz").exists()
        ):
            for line in table_differences(case):
                print(line)


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--one":
        run_one(sys.argv[2], sys.argv[3])
    else:
        main(sys.argv[1:] or list(CASES))
