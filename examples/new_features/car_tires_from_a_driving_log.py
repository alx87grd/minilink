"""The tires of a car identified from two noisy driving logs, and checked on a third."""

import matplotlib.pyplot as plt
import numpy as np

from minilink import Trajectory
from minilink.catalog import DynamicBicycle
from minilink.system_identification import identify

########################################################
### Tunables
########################################################

TF = 8.0  # [s]
NOISE = 1.0  # sensor noise, 1 the sizes below
N_STEPS = 50  # samples simulated from each recorded state

########################################################
### The car on the road: its grip, tires and inertia unknown
########################################################

plant = DynamicBicycle()
plant.params["mu"] = 0.8
plant.params["Ca"] = 78000.0  # [N/rad]
plant.params["inertia"] = 3125.0  # [kg m²]

########################################################
### Driving logs: a weave of rising frequency, one speed each
########################################################

dt = 0.01  # [s]
t = np.arange(0.0, TF + dt / 2, dt)
sigma = np.array([0.02, 0.02, 0.005, 0.05, 0.05, 0.01])  # [m, m, rad, m/s, m/s, rad/s]
rng = np.random.default_rng(1)

logs = []
for speed, steer in ((8.0, 0.05), (12.0, 0.12), (14.0, 0.16)):  # [m/s], [rad]
    w_rear = (speed + 1.5 * np.sin(1.5 * t)) / plant.params["r_r"]
    delta = steer * np.sin(0.8 * t + 0.15 * t**2)
    u = np.stack([w_rear, delta])
    traj = plant.compute_trajectory(
        tf=TF, u=u, x0=np.array([0.0, 0.0, 0.0, speed, 0.0, 0.0]), n_samples=t.size
    )
    noise = NOISE * sigma[:, None] * rng.standard_normal(traj.x.shape)
    logs.append(Trajectory(t=t, x=traj.x + noise, u=u))

########################################################
### Identification: min ‖x̂(p) − x‖² over the first two logs
########################################################

model = DynamicBicycle()
fitted = identify(model, logs[:2], ["mu", "Ca", "inertia"], n_steps=N_STEPS, substeps=1)
for name in ("mu", "Ca", "inertia"):
    print(name, plant.params[name], model.params[name], fitted.params[name])

########################################################
### The third log, at the grip limit: the car before and after the fit
########################################################

check = logs[2]
x0 = np.array([0.0, 0.0, 0.0, 14.0, 0.0, 0.0])
traj_model = model.compute_trajectory(tf=TF, u=check.u, x0=x0, n_samples=t.size)
traj_fitted = fitted.compute_trajectory(tf=TF, u=check.u, x0=x0, n_samples=t.size)

fig, axes = plt.subplots(2, 1)
for traj, label, style in (
    (check, "log", "k."),
    (traj_model, "before the fit", "C1--"),
    (traj_fitted, "after the fit", "C0-"),
):
    axes[0].plot(traj.x[0], traj.x[1], style, markersize=2, label=label)
    axes[1].plot(traj.t, traj.x[5], style, markersize=2, label=label)
axes[0].set_xlabel("x [m]")
axes[0].set_ylabel("y [m]")
axes[1].set_xlabel("t [s]")
axes[1].set_ylabel("yaw rate [rad/s]")
axes[0].legend()
fig.tight_layout()
plt.show()
