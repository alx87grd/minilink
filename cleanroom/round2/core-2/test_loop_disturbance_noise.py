"""Item 9 (ii): the ``Sum`` insertion and the boolean loop inputs of ``closed_loop``.

Run from the worktree root, headless:
    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round2/core-2/test_loop_disturbance_noise.py

The case: teaching's ``control/sensitivity_functions.ipynb`` (code cell 22) builds
``closed_loop(C, SingleMass(), disturbance=True, noise=True)`` on a plant with no ``d`` and no
``n`` port, and reads the four sensitivity functions off the loop: a load force ``d`` at the
plant input, a measurement noise ``n`` before the error. The GRO501 guide's specifications are
exactly these two (``Sensibilité à une perturbation en force``, ``Sensibilité au bruit sur la
mesure``).

1. Today: the loop builds, with ``Sum`` blocks at the plant input and on the measurement, and
   its linearization from ``d`` to ``y`` is the load sensitivity ``PS = H / (1 + L)`` and from
   ``n`` to ``y`` is ``−T``, checked at three frequencies against the transfer functions.
2. Reviewer B's prototype ``closed_loop(controller, plant, disturbance=, noise=)`` on the same
   plant: it wires a source into ``plant.d`` and ``plant.n`` only, and its ``closed_loop`` has
   no path for an error-driven law (the PID goes through ``@`` only).
"""

import sys

import numpy as np

from minilink import PID, SingleMass, closed_loop
from minilink.analysis.linearization import linearize

sys.path.insert(0, "cleanroom/core-b/prototype")
import minicore as mc  # noqa: E402

plant = SingleMass()
plant.params["b"] = 0.5
C = PID(Kp=10.0, Ki=5.0, Kd=4.0, tau=0.05)

# 1. Today
loop = closed_loop(C, plant, disturbance=True, noise=True)
print("1. today: blocks", sorted(loop.subsystems), "inputs", list(loop.inputs))

lin = linearize(loop)
A, B, Cm, D = lin.A(), lin.B(), lin.C(), lin.D()
d_col = lin.get_input_port_slice("d")
n_col = lin.get_input_port_slice("n")


def G(s, cols):
    n = A.shape[0]
    return (Cm @ np.linalg.solve(s * np.eye(n) - A, B[:, cols]) + D[:, cols])[0, 0]


worst = 0.0
for w in (0.3, 1.6, 20.0):
    s = 1j * w
    m, k, b = 1.0, 2.0, 0.5
    Hs = 1.0 / (m * s**2 + b * s + k)
    Cs = 10.0 + 5.0 / s + 4.0 * s / (0.05 * s + 1.0)
    L = Cs * Hs
    PS = Hs / (1 + L)
    T = L / (1 + L)
    worst = max(worst, abs(G(s, d_col) - PS) / abs(PS), abs(G(s, n_col) + T) / abs(T))
print(f"   d -> y is PS and n -> y is -T: worst relative error {worst:.1e}")

# 2. Reviewer B's prototype on the same plant: the PID, then a state-feedback law (reads x)
from minilink.control.design import lqr  # noqa: E402

from minilink import Step  # noqa: E402

source = mc.Hosted(Step())  # a source block with the output y
for name, law in (("PID", C), ("lqr", lqr(plant, np.eye(2), np.eye(1)))):
    try:
        mc.closed_loop(mc.Hosted(law), mc.Hosted(plant), disturbance=source, noise=source)
        print(f"2. prototype, {name}: built")
    except Exception as exc:  # the prototype's refusal, whatever its type
        print(f"2. prototype, {name}: {type(exc).__name__}: {exc}")
