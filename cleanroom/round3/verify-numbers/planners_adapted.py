"""Round 1's planners runner, adapted to today's examples, without editing it.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD PLANNERS_OUT=<scratch> \
        python cleanroom/round3/verify-numbers/planners_adapted.py [case ...]

The committed ``cleanroom/planners/run_requirements.py`` is imported as a module and three
things are changed, each because an example changed after round 1 ran (fb463e126, 479d94f0e):

- ``racecar_kinematic_mppi``: the script names the lap ``traj_plant`` (was ``lap``);
- ``drone_learns_to_fly``: the script is ``drone_learns_to_fly_with_PPO.py``; it names the law
  ``ctl`` (was ``controller``) and keeps no ``traj``, so the flight is recomputed from its
  ``closed_loop`` with the script's own call (``tf=10.0, dt=0.01``);
- each child process runs this file, so the patches hold there too.

Every other line of the runner (cases, tolerances, the prototype swap, the comparison) is
round 1's.
"""

import importlib.util
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location(
    "planners_run_requirements", ROOT / "cleanroom/planners/run_requirements.py"
)
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)

runner.CASES["drone_learns_to_fly"] = (
    ROOT / "examples/drone_learns_to_fly_with_PPO.py",
    runner.CASES["drone_learns_to_fly"][1],
)

summary_mppi = runner.SUMMARIES["racecar_kinematic_mppi"]


def summary_racecar_kinematic_mppi(ns):
    if "lap" not in ns:
        ns["lap"] = ns["traj_plant"]
    return summary_mppi(ns)


def summary_drone_learns_to_fly(ns):
    controller = ns.get("controller", ns.get("ctl"))
    traj = ns["closed_loop"].compute_trajectory(tf=10.0, dt=0.01)
    evaluation = ns["problem"].evaluate(
        controller, dt=0.05, n_trials=100, episode_length=10.0, key=1
    )
    return {
        "E_J": float(evaluation.mean),
        "success_rate": float(evaluation.success_rate),
        "x_end": traj.x[:6, -1].tolist(),
        "record": str(ns["planner"].last_solution.record),
    }


runner.SUMMARIES["racecar_kinematic_mppi"] = summary_racecar_kinematic_mppi
runner.SUMMARIES["drone_learns_to_fly"] = summary_drone_learns_to_fly

def launch_here(case, impl):
    """Today's ``launch`` with this file as the child's script."""
    import os
    import subprocess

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


runner.launch = launch_here

if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--one":
        runner.run_one(sys.argv[2], sys.argv[3])
    else:
        runner.main(sys.argv[1:] or list(runner.CASES))
