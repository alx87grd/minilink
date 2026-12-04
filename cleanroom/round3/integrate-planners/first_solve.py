import sys, os, runpy, io, contextlib
side = sys.argv[1]
if side == "integrated":
    sys.path.insert(0, "cleanroom/integrated")
    import integrated.activate as a; a.install()
import numpy as np
src = open("examples/racecar_dynamic_mpc.py").read().split("mpc = ModelPredictiveController")[0]
ns = {"__name__": "x"}
with contextlib.redirect_stdout(io.StringIO()):
    exec(compile(src, "racecar", "exec"), ns)
face = ns["planner"].compile()
P = face.params
z0 = face.initial(P)
z, st = face.solve(P, z0=z0)
np.set_printoptions(precision=10)
print(side, "n_z", face.n_z, "|z0|", float(np.linalg.norm(z0)), "J", st["J"], "it", st["n_iterations"], "|z|", float(np.linalg.norm(z)))
prog = face.program
zd = np.asarray(z0[:-1])
if side == "today":
    from minilink.planning.planner import planner_tree_parts
    pp = {**planner_tree_parts(P)[0], "method": P["method"]}
    J0 = prog.J(zd, pp); h0 = np.asarray(prog.h(zd, pp)); g0 = None if prog.g is None else np.asarray(prog.g(zd, pp))
    import jax; dJ = np.asarray(jax.grad(prog.J)(zd, pp))
else:
    J0 = prog.J(zd, P); h0 = np.asarray(prog.h(zd, P)); g0 = None if prog.g is None else np.asarray(prog.g(zd, P))
    import jax; dJ = np.asarray(jax.grad(prog.J)(zd, P))
lo, up = np.asarray(prog.lower, float), np.asarray(prog.upper, float)
print(side, "J0", float(J0), "|h0|", float(np.linalg.norm(h0)), "h0[:5]", h0[:5], "g", None if g0 is None else g0.shape, "|dJ|", float(np.linalg.norm(dJ)))
print(side, "finite lower", int(np.isfinite(lo).sum()), "finite upper", int(np.isfinite(up).sum()), "sum lo", float(lo[np.isfinite(lo)].sum()), "sum up", float(up[np.isfinite(up)].sum()))
pp_ = pp if side == "today" else P
Jh = np.asarray(jax.jacfwd(prog.h)(zd, pp_))
np.save(f"/tmp/claude-0/-home-user/dfb4c979-17e1-5b10-81db-997529f6e1ca/scratchpad/c2/fs_{side}.npy", np.concatenate([[float(J0)], dJ, h0, Jh.ravel()]))
