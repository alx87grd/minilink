import contextlib
import io

import numpy as np

src = open("examples/racecar_dynamic_mpc.py").read().split("mpc = ModelPredictiveController")[0]
ns = {"__name__": "x"}
with contextlib.redirect_stdout(io.StringIO()):
    exec(compile(src, "racecar", "exec"), ns)
face = ns["planner"].compile()
P = face.params
z0 = face.initial(P)
rng = np.random.default_rng(0)
for scale in (0.0, 1e-14, 1e-12):
    z, st = face.solve(P, z0=z0 + scale * rng.standard_normal(z0.size) * (np.arange(z0.size) < z0.size - 1))
    print("today, guess perturbed by", scale, ": J", st["J"], "iterations", st["n_iterations"])
