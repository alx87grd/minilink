"""What a retrace costs a student: one rollout of PID @ Pendulum (500 RK4 steps) on JAX, cold, warm, and after
an edit of the gain written as a Python float, an int and a ``np.float64``.

    MINILINK_HEADLESS=1 PYTHONPATH=$PWD python cleanroom/round3/stress-invariants/time_retrace.py [--integrated]
"""

import sys
import time
import warnings
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lib  # noqa: E402

SIDE = lib.setup()
warnings.filterwarnings("ignore")

import jax  # noqa: E402
import numpy as np  # noqa: E402
from test_batches import paths_of, put, rollout  # noqa: E402

from minilink import PID, Pendulum  # noqa: E402

loop = PID(Kp=5.0, Ki=1.0, Kd=1.0) @ Pendulum()
ev = loop.compile(backend="jax")
P = ev.params
x0 = np.concatenate([np.zeros(loop.n - 2), [1.0, 0.0]])
kp = paths_of(P, "Kp")[0]


def timed(q):
    start = time.perf_counter()
    np.asarray(rollout(ev, x0, 500, 0.01, q))
    return round((time.perf_counter() - start) * 1e3, 1)


times = {"cold": timed(P), "warm": timed(P)}
for name, value in (("Kp = 7.0", 7.0), ("Kp = 7", 7), ("Kp = np.float64(7.0)", np.float64(7.0)),
                    ("Kp = np.array([7.0])", np.array([7.0]))):
    q = jax.tree_util.tree_map(lambda v: v, P)
    put(q, kp, value)
    times[name] = timed(q)
    times[name + ", again"] = timed(q)
lib.record("rollout wall time [ms], one process", None, **times)
lib.save(__file__)
