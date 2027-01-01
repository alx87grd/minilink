"""PUMA 560 from its published Denavit-Hartenberg table: the arm released from rest, its brakes off."""

import numpy as np

from minilink.dynamics import dh_manipulator

TF = 6.0  # [s]

########################################################
### Published table and link data (Corke and Armstrong-Helouvry, 1994)
########################################################

# Geometry
theta = np.zeros(6)  # [rad]
d = [0.67183, 0.0, 0.15005, 0.4318, 0.0, 0.0]  # [m]
a = [0.0, 0.4318, 0.0203, 0.0, 0.0, 0.0]  # [m]
alpha = np.pi / 2 * np.array([1.0, 0.0, -1.0, 1.0, -1.0, 0.0])  # [rad]

# Links: masses, centers of mass and principal inertias, in the table's frames
m = [0.0, 17.4, 4.8, 0.82, 0.34, 0.09]  # [kg]
c = [
    [0.0, 0.0, 0.0],
    [-0.3638, 0.006, 0.2275],
    [-0.0203, -0.0141, 0.070],
    [0.0, 0.019, 0.0],
    [0.0, 0.0, 0.0],
    [0.0, 0.0, 0.032],
]  # [m]
I = [
    np.diag([0.0, 0.35, 0.0]),
    np.diag([0.13, 0.524, 0.539]),
    np.diag([0.066, 0.086, 0.0125]),
    np.diag([1.8e-3, 1.3e-3, 1.8e-3]),
    np.diag([0.3e-3, 0.4e-3, 0.3e-3]),
    np.diag([0.15e-3, 0.15e-3, 0.04e-3]),
]  # [kg m²]

# Motors: rotor inertias, viscous frictions and gear ratios
J_m = np.array([200e-6, 200e-6, 200e-6, 33e-6, 33e-6, 33e-6])  # [kg m²]
b_m = np.array([1.48e-3, 0.817e-3, 1.38e-3, 71.2e-6, 82.6e-6, 36.7e-6])  # [N m s/rad]
N = np.array([-62.6111, 107.815, -53.7063, 76.0364, 71.923, 76.686])

########################################################
### Arm
########################################################

arm = dh_manipulator(theta, d, a, alpha, m, c, I, b=b_m * N**2, I_r=J_m * N**2)
arm.x0 = arm.q2x(np.array([0.0, 0.6, -0.8, 0.0, 0.5, 0.0]), np.zeros(6))

########################################################
### Simulation and 3-D animation
########################################################

arm.compute_trajectory(tf=TF)
arm.plot_trajectory()
arm.animate(renderer="meshcat", is_3d=True)
