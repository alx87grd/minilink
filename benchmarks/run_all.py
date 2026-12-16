"""Run the scenarios listed below on this machine, gated, as ``python -m benchmarks check``.

Open and Run. Edit the list to run a few; ``SIZE`` is ``"tiny"`` for a quick check and
``"full"`` for the sizes a machine report uses.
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
SIZE = "tiny"

if __name__ == "__main__":
    sys.exit(main(["check", *SCENARIOS, "--size", SIZE]))
