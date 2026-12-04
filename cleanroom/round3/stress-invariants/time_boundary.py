"""The cost of one compiled ``f`` call through the boundary, warm: median of 7 repeats of 300 calls.

    MINILINK_HEADLESS=1 PYTHONPATH=$PWD python cleanroom/round3/stress-invariants/time_boundary.py [--integrated]

Pendulum and PID @ Pendulum, on JAX and NumPy, with ``params=None`` and with the compile's tree passed.
"""

import sys
import time
import warnings
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lib  # noqa: E402

SIDE = lib.setup()
warnings.filterwarnings("ignore")

import numpy as np  # noqa: E402

from minilink import PID, Pendulum  # noqa: E402


def per_call(fn, n=300, repeats=7):
    fn()
    times = []
    for _ in range(repeats):
        start = time.perf_counter()
        for _ in range(n):
            fn()
        times.append((time.perf_counter() - start) / n)
    return float(np.median(times)) * 1e6


for name, sys_ in (("Pendulum", Pendulum()), ("PID @ Pendulum", PID(Kp=5.0, Ki=1.0, Kd=1.0) @ Pendulum())):
    for backend in ("jax", "numpy"):
        ev = sys_.compile(backend=backend)
        x, u = np.full(sys_.n, 0.1), np.zeros(sys_.m)
        P = ev.params
        none = per_call(lambda: ev.f(x, u, 0.0, None))
        tree = per_call(lambda: ev.f(x, u, 0.0, P))
        lib.record(f"{name}, {backend}: one f call [us]", None, params_none=round(none, 1), tree=round(tree, 1))
lib.save(__file__)
