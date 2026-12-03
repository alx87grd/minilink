"""Pole placement with a repeated pole on one input: today's Ackermann against the round-1 prototype.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round2/control/test_place_repeated.py

Ackermann's formula was written (commit 5dd1baed2) because the general solver refuses a pole
repeated more than rank B times, so every repeated pole with one input. The GRO501 notes' own
worked exercise (Dorf P11.11, procedural 6) designs for zeta = 1, the double pole -10, -10:
K = [30, 96]. The round-1 prototype's place_gain calls the general solver always.
"""

import sys
from pathlib import Path

import numpy as np

from minilink.control.design import place_gain

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "control"))
from prototype.design import place_gain as prototype_place_gain  # noqa: E402

CASES = {
    "GRO501 procedural 6, Dorf P11.11 (zeta = 1)": (
        np.array([[-5.0, -2.0], [2.0, 0.0]]),
        np.array([[0.5], [0.0]]),
        [-10.0, -10.0],
    ),
    "double integrator, critically damped": (
        np.array([[0.0, 1.0], [0.0, 0.0]]),
        np.array([[0.0], [1.0]]),
        [-2.0, -2.0],
    ),
    "distinct poles (control case)": (
        np.array([[-5.0, -2.0], [2.0, 0.0]]),
        np.array([[0.5], [0.0]]),
        [-8.0, -12.0],
    ),
}

for name, (A, B, poles) in CASES.items():
    print(f"## {name}: poles {poles}")
    for label, fn in (("today (Ackermann)", place_gain), ("round-1 prototype", prototype_place_gain)):
        try:
            K = fn(A, B, poles)
            placed = np.sort_complex(np.linalg.eigvals(A - B @ K))
            print(f"  {label}: K = {np.round(K, 6).tolist()}, eig(A - BK) = {np.round(placed, 6).tolist()}")
        except Exception as error:  # the refusal is the result
            print(f"  {label}: {type(error).__name__}: {error}")
