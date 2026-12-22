"""Two-link arm on a polynomial trajectory: computed torque without, then with, the desired acceleration."""

import matplotlib.pyplot as plt
import numpy as np

from minilink import ComputedTorque, PolynomialSource, TwoLinkManipulator

########################################################
### Tunables
########################################################

T_WAYPOINTS = [0.0, 0.8, 2.0]  # [s]
WAYPOINTS = [[0.0, 0.5], [1.0, 1.2], [1.5, 0.3]]  # joint angles [rad]
TF = 3.0  # [s]

########################################################
### Reference: a smooth motion through the waypoints
########################################################

# r = [q; dq; ddq], and a port per derivative: q_d, dq_d, ddq_d, jerk, snap
ref = PolynomialSource(T_WAYPOINTS, WAYPOINTS, order=5, derivatives=4)
ref_no_acceleration = PolynomialSource(T_WAYPOINTS, WAYPOINTS, order=5, derivatives=1)

########################################################
### Arm at rest on the first waypoint
########################################################

plant = TwoLinkManipulator()
plant.x0 = plant.q2x(np.array(WAYPOINTS[0]), np.zeros(2))

########################################################
### Computed torque: q̈ = Kp e + Kd ė, then q̈ = q̈_d + Kp e + Kd ė
########################################################

ctl = ComputedTorque(plant)
ctl_feedforward = ComputedTorque(plant, feedforward=True)

closed_loop = ref_no_acceleration >> ctl @ plant
closed_loop_feedforward = ref >> ctl_feedforward @ plant
closed_loop_feedforward.plot_diagram()

########################################################
### Runs and animation
########################################################

traj = closed_loop.compute_trajectory(tf=TF, n_samples=301)
traj_feedforward = closed_loop_feedforward.compute_trajectory(tf=TF, n_samples=301)

closed_loop_feedforward.plot_trajectory(signals=((ref, "q_d"), (plant, "x")))
closed_loop_feedforward.plot_trajectory(
    signals=((ref, "ddq_d"), (ref, "jerk"), (ref, "snap"))
)
closed_loop_feedforward.animate(traj_feedforward)

########################################################
### Tracking error of the two loops
########################################################

fig, axes = plt.subplots(2, 1, sharex=True)
for system, trajectory, label in (
    (closed_loop, traj, "without q̈_d"),
    (closed_loop_feedforward, traj_feedforward, "with q̈_d"),
):
    signals = system.reconstruct_internal_signals(trajectory)
    q_d = signals.signal("PolynomialSource:q_d")
    q = signals.signal("plant:x")[:2]
    e = np.rad2deg(q_d - q)
    axes[0].plot(trajectory.t, e[0], label=label)
    axes[1].plot(trajectory.t, e[1], label=label)
axes[0].set_ylabel("e1 [deg]")
axes[1].set_ylabel("e2 [deg]")
axes[1].set_xlabel("t [s]")
axes[0].legend()
plt.show()
