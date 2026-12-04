"""Count the planner-face solves of one example's run, today against integrated.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round3/integrate-planners/count_solves.py today|integrated examples/racecar_dynamic_mpc.py
"""

import contextlib
import io
import os
import runpy
import sys
import time

side, script = sys.argv[1], os.path.abspath(sys.argv[2])
if side == "integrated":
    sys.path.insert(0, "cleanroom/integrated")
    import integrated.activate as activate

    activate.install()
    from integrated.planning.trajopt import TrajectoryFace as Face
else:
    from minilink.planning.trajectory_optimization.compiled import (
        CompiledTrajectoryPlanner as Face,
    )

calls = {"n": 0, "seconds": 0.0, "iterations": 0}
original = Face.solve


def solve(self, *args, **kwargs):
    start = time.perf_counter()
    result = original(self, *args, **kwargs)
    calls["n"] += 1
    calls["seconds"] += time.perf_counter() - start
    calls["iterations"] += int(result[1]["n_iterations"] or 0)
    return result


Face.solve = solve
os.chdir(os.path.dirname(script))
sys.path.insert(0, os.path.dirname(script))
start = time.perf_counter()
with contextlib.redirect_stdout(io.StringIO()):
    runpy.run_path(script, run_name="__main__")
print(side, "solves", calls["n"], "solve time", round(calls["seconds"], 2), "iterations", calls["iterations"],
      "total", round(time.perf_counter() - start, 2))
