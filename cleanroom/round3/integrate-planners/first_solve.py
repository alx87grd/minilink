"""The first solve of examples/racecar_dynamic_mpc.py's planner face, and its program at the guess, today against integrated.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round3/integrate-planners/first_solve.py today|integrated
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

source = open("examples/racecar_dynamic_mpc.py").read().split("mpc = ModelPredictiveController")[0]
namespace = {"__name__": "racecar"}
with contextlib.redirect_stdout(io.StringIO()):
    exec(compile(source, "racecar", "exec"), namespace)
face = namespace["planner"].compile()
P = face.params
z0 = face.initial(P)
z, status = face.solve(P, z0=z0)
print(side, "n_z", face.n_z, "|z0|", float(np.linalg.norm(z0)), "J", status["J"], "iterations",
      status["n_iterations"], "|z|", float(np.linalg.norm(z)))

# The program at the guess: J, ∇J, h and ∂h/∂z, saved for a byte comparison
program = face.program
z_dec = np.asarray(z0[:-1])
if side == "today":
    from minilink.planning.planner import planner_tree_parts

    p = {**planner_tree_parts(P)[0], "method": P["method"]}
else:
    p = P
J0 = float(program.J(z_dec, p))
dJ = np.asarray(jax.grad(program.J)(z_dec, p))
h0 = np.asarray(program.h(z_dec, p))
Jh = np.asarray(jax.jacfwd(program.h)(z_dec, p))
print(side, "J0", J0, "|h0|", float(np.linalg.norm(h0)), "|dJ|", float(np.linalg.norm(dJ)))
np.save(f"cleanroom/round3/integrate-planners/first_solve_{side}.npy", np.concatenate([[J0], dJ, h0, Jh.ravel()]))
