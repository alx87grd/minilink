"""The MPC-tuning program of examples/pendulum_mpc_autotuning.py at its start: J, ∇J and g, today against integrated.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round3/integrate-planners/mpc_tuning_program.py today|integrated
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
import jax  # noqa: E402

source = open("examples/pendulum_mpc_autotuning.py").read().split("best = Optimizer")[0]
namespace = {"__name__": "tuning"}
with contextlib.redirect_stdout(io.StringIO()):
    exec(compile(source, "pendulum_mpc_autotuning", "exec"), namespace)
program = namespace["program"]
z0 = np.asarray(program.z0, dtype=float)
if side == "today":
    J, g, dJ = program.J(z0), program.g(z0), program.grad_J(z0)
else:
    J, g, dJ = program.J(z0, None), program.g(z0, None), jax.grad(program.J)(z0, None)
np.set_printoptions(precision=17)
print(side, "z0", z0)
print(side, "J", repr(float(J)))
print(side, "dJ", np.asarray(dJ))
print(side, "g", np.asarray(g))
