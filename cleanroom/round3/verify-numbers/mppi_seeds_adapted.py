"""Check-2's MPPI seed sweep (cleanroom/check-2/mppi_seeds.py), on today's renamed example.

    PLANNERS_OUT=<scratch> PYTHONPATH=$PWD python cleanroom/round3/verify-numbers/mppi_seeds_adapted.py today|proto SEED

As check-2's script, with round 1's runner taken through ``planners_adapted.py`` (the example
names its lap ``traj_plant`` today). Prints the runner's NUMBERS line.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import planners_adapted  # noqa: E402

run = planners_adapted.runner
impl, seed = sys.argv[1], int(sys.argv[2])
original = run.code_of


def seeded(path):
    source = original(path)
    marker = "    control_cost=1.0,\n)"
    assert marker in source, "the example's MPPIPlanner call changed"
    return source.replace(marker, f"    control_cost=1.0,\n    seed={seed},\n)", 1)


run.code_of = seeded
run.run_one("racecar_kinematic_mppi", impl)
