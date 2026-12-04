"""One solve of pendulum_mpc_autotuning's planner face (single shooting, Adam, 30 steps), today against integrated.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round3/integrate-planners/adam_face.py today|integrated
"""

import contextlib
import io
import sys

import numpy as np

side = sys.argv[1]
if side == "integrated":
    sys.path.insert(0, "cleanroom/integrated")
    import integrated.activate as activate

    activate.install()

source = open("examples/pendulum_mpc_autotuning.py").read().split("mpc = ModelPredictiveController")[0]
namespace = {"__name__": "tuning"}
with contextlib.redirect_stdout(io.StringIO()):
    exec(compile(source, "pendulum_mpc_autotuning", "exec"), namespace)
face = namespace["planner"].compile()
P = face.params
z0 = np.asarray(face.initial(P))
z, status = face.solve(P, z0=z0)
np.set_printoptions(precision=15)
print(side, "z0", z0)
print(side, "z", np.asarray(z))
print(side, "J", float(status["J"]), "P method", P["method"])
