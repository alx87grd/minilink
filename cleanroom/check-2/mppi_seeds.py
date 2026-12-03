"""Rerun the MPPI racecar case of cleanroom/planners/run_requirements.py at other seeds, today and prototype.

    PLANNERS_OUT=<scratch> python cleanroom/check-2/mppi_seeds.py today|proto SEED

The planners runner is imported unchanged; only the example's source gets ``seed=SEED`` added to
its ``MPPIPlanner(...)`` call before it runs. Prints the runner's NUMBERS line.
"""

import importlib.util
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("planners_run", ROOT / "cleanroom/planners/run_requirements.py")
run = importlib.util.module_from_spec(spec)
spec.loader.exec_module(run)

impl, seed = sys.argv[1], int(sys.argv[2])
original = run.code_of


def seeded(path):
    source = original(path)
    marker = "    control_cost=1.0,\n)"
    assert marker in source, "the example's MPPIPlanner call changed"
    return source.replace(marker, f"    control_cost=1.0,\n    seed={seed},\n)", 1)


run.code_of = seeded
run.run_one("racecar_kinematic_mppi", impl)
