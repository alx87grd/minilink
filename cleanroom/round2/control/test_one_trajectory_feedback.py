"""Is the finite-horizon regulator a case of the trajectory feedback? (round-1 decision 4)

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round2/control/test_one_trajectory_feedback.py

GRO860's cartpole_lqr design: the cart-pole linearized upright, Q = diag(10, 10, 1, 1), R = 1,
S_f = 0, horizon 4 s. Today `lqr_finite_horizon` returns a TimeVaryingFeedback (reference port
r holding x_bar, K_after past the end). The merge builds today's TrajectoryFeedback on a constant
trajectory (x_d = x_bar, u_d = u_bar on the same schedule) with the same gains, and compares the
law at random states and times inside and past the horizon, for after="hold" (the only tail a
TrajectoryFeedback has) and after="stationary" (which it cannot express without a K_after).
"""

import numpy as np

from minilink import CartPole, linearize, lqr_finite_horizon
from minilink.control.state import TrajectoryFeedback
from minilink.core.trajectory import Trajectory

plant = CartPole()
X_BAR = np.array([0.0, np.pi, 0.0, 0.0])
lti = linearize(plant, X_BAR, np.zeros(1))
Q, R, S_F, TF = np.diag([10.0, 10.0, 1.0, 1.0]), np.eye(1), np.zeros((4, 4)), 4.0

rng = np.random.default_rng(0)
xs = X_BAR + rng.normal(scale=0.3, size=(200, 4))
ts = rng.uniform(0.0, 2.0 * TF, size=200)

for after in ("hold", "stationary"):
    tv = lqr_finite_horizon(lti, Q, R, S_F, TF, after=after)
    t = tv.params["t"]
    n_t = t.size
    reference = Trajectory(
        t=t,
        x=np.repeat(X_BAR[:, None], n_t, axis=1),
        u=np.repeat(np.atleast_1d(tv.params["u_bar"])[:, None], n_t, axis=1),
    )
    tf_block = TrajectoryFeedback(reference, tv.params["K"])

    inside, past = [], []
    for x, s in zip(xs, ts):
        u_tv = tv.ctl(None, np.concatenate([x, X_BAR]), s)
        u_tr = tf_block.ctl(None, x, s)
        (inside if s <= TF else past).append(float(np.max(np.abs(u_tv - u_tr))))
    print(
        f"after={after!r}: max |u_TimeVarying - u_Trajectory| inside the horizon {max(inside):.3e}"
        f" ({len(inside)} points), past it {max(past):.3e} ({len(past)} points)"
    )
