"""Defect 1: the cart-pole swing-up of examples/cartpole_swingup_trajopt.py, its solve's record, today against integrated.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round3/integrate-planners/swingup_record.py today|integrated
"""

import contextlib
import io
import sys

side = sys.argv[1]
if side == "integrated":
    sys.path.insert(0, "cleanroom/integrated")
    import integrated.activate as activate

    activate.install()

source = open("examples/cartpole_swingup_trajopt.py").read().split("plan = planner.solve()")[0]
namespace = {"__name__": "swingup"}
with contextlib.redirect_stdout(io.StringIO()):
    exec(compile(source, "cartpole_swingup_trajopt", "exec"), namespace)
record = namespace["planner"].solve().record
print(side, record)
print(side, "J", record.J, "iterations", record.n_iterations, "feasible", record.success)
