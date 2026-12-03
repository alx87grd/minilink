"""Check the control report's decision 3: where A(t), B(t) are held on each interval of the Riccati sweep along a plan.

    PYTHONPATH=$PWD python cleanroom/check-2/riccati_freeze.py

The plan is the control runner's swing-up reference (cleanroom/control/run_requirements.py,
41 samples on 4 s). The sweep is the control prototype's exact step (which reproduces today's
numbers), started from the CARE at the plan's end, as in the control area's own check. K(0) is
printed for: the left sample (today's rule), the mean of the two ends (the report's proposal),
and two converged references on a grid 100 times finer, one with the plan's x and u
interpolated linearly, one with x on a cubic spline and u linear; the fine sweeps hold the
left sample, which converges as the step shrinks.
"""

import sys
from pathlib import Path

import numpy as np
import scipy.interpolate
import scipy.linalg

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "cleanroom/control"))
import run_requirements as rr  # noqa: E402
from prototype.design import riccati_step  # noqa: E402
from prototype.linearization import jacobian  # noqa: E402

from minilink import CartPole  # noqa: E402

Q = np.diag([1.0, 10.0, 1.0, 1.0])
R = np.array([[1.0]])
R_inv = np.linalg.inv(R)

plant = CartPole()
plant.inputs["u"].lower[0] = -10.0
plant.inputs["u"].upper[0] = 10.0

ref = rr.swing_up_reference()
t, X, U = ref.t, ref.x.T, ref.u.T


def gains_at_start(t, X, U, hold):
    A = np.array([jacobian(plant, "f", "x", x, u) for x, u in zip(X, U)])
    B = np.array([jacobian(plant, "f", "u", x, u) for x, u in zip(X, U)])
    S = scipy.linalg.solve_continuous_are(A[-1], B[-1], Q, R)
    for k in range(t.size - 1, 0, -1):
        if hold == "left":
            A_k, B_k = A[k - 1], B[k - 1]
        else:
            A_k, B_k = 0.5 * (A[k - 1] + A[k]), 0.5 * (B[k - 1] + B[k])
        S = riccati_step(A_k, B_k, Q, R_inv, S, t[k] - t[k - 1])
    return (R_inv @ B[0].T @ S).ravel()


fine = np.linspace(t[0], t[-1], 100 * (t.size - 1) + 1)
U_fine = np.stack([np.interp(fine, t, U[:, j]) for j in range(U.shape[1])], axis=1)
X_linear = np.stack([np.interp(fine, t, X[:, j]) for j in range(X.shape[1])], axis=1)
X_cubic = scipy.interpolate.CubicSpline(t, X, axis=0)(fine)

rows = {
    "left sample, plan grid (today)": gains_at_start(t, X, U, "left"),
    "mean of ends, plan grid (proposal)": gains_at_start(t, X, U, "mean"),
    "converged, x and u linear (x100)": gains_at_start(fine, X_linear, U_fine, "left"),
    "converged, x cubic, u linear (x100)": gains_at_start(fine, X_cubic, U_fine, "left"),
}
for name, K in rows.items():
    print(f"{name:40s} K(0) = {np.array2string(K, precision=3)}")
for reference in ("converged, x and u linear (x100)", "converged, x cubic, u linear (x100)"):
    for name in ("left sample, plan grid (today)", "mean of ends, plan grid (proposal)"):
        error = np.linalg.norm(rows[name] - rows[reference])
        print(f"|K(0) {name.split(',')[0]} - {reference}| = {error:.3f}")
