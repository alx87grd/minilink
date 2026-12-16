"""Run the scenarios listed below and save this machine's report, as ``python -m benchmarks report``.

Open and Run. The report goes to ``benchmarks/reports/<date>_<host>_<commit>_<size>.json``
with its ``.md`` table beside it. ``HOST`` names the machine (``"mac_m3"``); ``None`` takes
the detected name. ``SAVE_BASELINE`` also writes ``benchmarks/baselines/<host>.json``, the
reference ``check`` then gates this machine's seconds against.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from benchmarks.__main__ import main  # noqa: E402

SCENARIOS = [
    "simulation_racecar_loop",
    "simulation_batch_family",
    "compile_dense_diagram",
    "trajopt_cartpole_collocation",
    "trajopt_pendulum_shooting",
    "mpc_racecar",
    "mppi_racecar",
    "value_iteration_pendulum",
    "ppo_drone",
    "dynamics_ur5_arm",
    "gradient_pid_autotuning",
    "evaluation_cartpole_lqg",
]
SIZE = "full"
HOST = None
SAVE_BASELINE = False

if __name__ == "__main__":
    argv = ["report", *SCENARIOS, "--size", SIZE]
    if HOST is not None:
        argv += ["--host", HOST]
    if SAVE_BASELINE:
        argv.append("--save-baseline")
    sys.exit(main(argv))
