import sys, time, runpy, os
side = sys.argv[1]; script = os.path.abspath(sys.argv[2])
if side == "integrated":
    sys.path.insert(0, "cleanroom/integrated")
    import integrated.activate as a; a.install()
    from integrated.planning.trajopt import TrajectoryFace as F
else:
    from minilink.planning.trajectory_optimization.compiled import CompiledTrajectoryPlanner as F
calls = {"n": 0, "s": 0.0, "it": 0}
orig = F.solve
def solve(self, *a, **k):
    t = time.perf_counter(); r = orig(self, *a, **k); calls["n"] += 1; calls["s"] += time.perf_counter() - t
    calls["it"] += int(r[1]["n_iterations"] or 0); return r
F.solve = solve
os.chdir(os.path.dirname(script)); sys.path.insert(0, os.path.dirname(script))
t = time.perf_counter()
import io, contextlib
with contextlib.redirect_stdout(io.StringIO()):
    runpy.run_path(script, run_name="__main__")
print(side, "solves", calls["n"], "solve time", round(calls["s"], 2), "iterations", calls["it"], "total", round(time.perf_counter() - t, 2))
