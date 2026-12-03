"""MPPI's ``control_cost`` read as a weight of one: the racecar lap (R1 §5.1 d8, "10.1 m instead of 23.1 m").

    PLANNERS_OUT=<scratch> PYTHONPATH=$PWD python cleanroom/round3/verify-numbers/mppi_weight.py today|proto

Both planners read ``control_cost`` as Williams et al.'s α in ``λ (1 − α) Σ uᵀ Σ⁻¹ ε``, so the
weight-one reading the round-1 prototype first used is α = 0. The example's ``control_cost=1.0``
is replaced by ``0.0`` before it runs, through round 1's runner (``planners_adapted.py``).
Prints the runner's NUMBERS line.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import planners_adapted  # noqa: E402

run = planners_adapted.runner
original = run.code_of


def weighted(path):
    source = original(path)
    marker = "    control_cost=1.0,\n)"
    assert marker in source, "the example's MPPIPlanner call changed"
    return source.replace(marker, "    control_cost=0.0,\n)", 1)


run.code_of = weighted
run.run_one("racecar_kinematic_mppi", sys.argv[1])
