"""Franka Panda from its URDF file: a seven-axis arm whose hand draws a circle on a task impedance."""

from pathlib import Path

import numpy as np

from minilink import TaskImpedance, TrajectorySource
from minilink.interfaces import load_urdf

TF = 8.0  # [s]
RADIUS = 0.15  # [m] of the circle

########################################################
### Arm, read from its file
########################################################

file = Path(__file__).parent / "robots/panda_description/urdf/panda.urdf"
plant = load_urdf(file, tool="panda_hand_tcp")

q_start = np.array([0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785])  # [rad]
plant.x0 = plant.q2x(q_start, np.zeros(7))

# Joint friction [N m s/rad]: it damps the motion that leaves the hand still
plant.params["b"] = np.full(7, 2.0)

########################################################
### Circle through the hand's start, in the vertical plane
########################################################

omega = 2.0 * np.pi / (TF / 2.0)  # [rad/s]
p_start = plant.forward_kinematics(q_start)

t = np.linspace(0.0, TF, 201)
y = RADIUS * np.sin(omega * t)
z = RADIUS * (np.cos(omega * t) - 1.0)
target = TrajectorySource(t, p_start[:, None] + np.stack([0.0 * t, y, z]))

########################################################
### Task impedance
########################################################

ctl = TaskImpedance(
    plant,
    gravity_comp=True,
    Kp=[600.0, 600.0, 600.0],
    Kd=[60.0, 60.0, 60.0],
    show_task_force=True,
)

closed_loop = target >> ctl @ plant
closed_loop.plot_diagram()

########################################################
### Simulation and 3-D animation
########################################################

traj = closed_loop.compute_trajectory(tf=TF, backend="jax")
closed_loop.plot_trajectory(signals=((target, "y"), (plant, "p")))
closed_loop.animate(traj, renderer="meshcat", is_3d=True)
