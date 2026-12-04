"""Which law of pendulum_compare_planner.py does not trace on the integrated judge, and why.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round3/stress-speed/probe_compare_trace.py [--integrated]

``problem.compare`` runs every entry on NumPy when one entry's loop does not trace on JAX
(comparison.score_entries). The probe wraps each side's trace check and prints, per law, the
backend the judge picked and the exception that sent it to NumPy; then the script runs as is.
"""

import runpy
import sys
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench_hot  # noqa: E402,F401 - activates the side asked

if bench_hot.INTEGRATED:
    from integrated import judge

    def traces(self):
        try:
            import jax

            jax.eval_shape(lambda p: self.score(p)["J"], self.defaults)
            print(f"TRACE ok: {type(self.controller).__name__ if hasattr(self, 'controller') else self.loop.name}",
                  flush=True)
            return True
        except Exception as exc:  # noqa: BLE001
            names = [type(s).__name__ for s in self.loop.subsystems.values()]
            print(f"TRACE fails: blocks {names}: {type(exc).__name__}: {str(exc)[:300]}", flush=True)
            print("".join(traceback.format_exception(exc)[-6:])[:1500], flush=True)
            return False

    judge.ProblemEvaluator.traces = traces
else:
    from minilink.planning import evaluator

    init = evaluator.ProblemEvaluator.__init__

    def logged(self, *args, **kwargs):
        init(self, *args, **kwargs)
        print(f"BACKEND {getattr(self, 'backend', '?')}: blocks "
              f"{[type(s).__name__ for s in self.loop.subsystems.values()] if hasattr(self, 'loop') else '?'}",
              flush=True)

    evaluator.ProblemEvaluator.__init__ = logged

sys.path.insert(0, str(HERE.parent / "integrate-sweep"))
import run_case  # noqa: E402

run_case.headless_live_sessions()
script = HERE.parents[2] / "examples" / "pendulum_compare_planner.py"
sys.argv = [str(script)]
runpy.run_path(str(script), run_name="__main__")
