"""Cart-pole LQG: a Kalman filter and an LQR gain balancing under noise, scored over many trials."""

import numpy as np

from minilink import (
    NoisyCartPole,
    PlanningProblem,
    QuadraticCost,
    WhiteNoise,
    closed_loop,
    controllability,
    kalman,
    lqr,
    observability,
)
from minilink.control import lqg

########################################################
### Tunables
########################################################

TF = 8.0  # [s]
N_TRIALS = 200

x_up = np.array([0.0, np.pi, 0.0, 0.0])

########################################################
### The plant
########################################################

plant = NoisyCartPole()
plant.x0 = np.array([-0.5, np.pi + 0.2, 0.0, 0.0])

########################################################
### Linear Analysis
########################################################

plant.animate_modal()

A = plant.jacobian(of="f", wrt="x", x_bar=x_up)
B = plant.jacobian(of="f", wrt="u", x_bar=x_up)

ss = plant.linearize(x_up)

A = ss.A()
B = ss.B()

ctrb, ctrb_rank = controllability(plant, x_up)
obsv, obsv_rank = observability(plant, x_up)

print("A =\n", A)
print("B =\n", B)
print(f"controllability matrix, rank {ctrb_rank} of {plant.n}:\n", ctrb)
print(f"observability matrix, rank {obsv_rank} of {plant.n}:\n", obsv)


########################################################
### Noise model for the filter design
########################################################

w = 1e-2  # [N^2 s]
v = 1e-4

B_w = plant.jacobian("f", "d", x_up)
Q_n = w * B_w @ B_w.T + 1e-9 * np.eye(4)
R_n = v * np.eye(4)

########################################################
### LQR gain and Kalman filter at the upright
########################################################

Q = np.diag([1.0, 10.0, 1.0, 1.0])
R = np.array([[0.1]])

gain = lqr(plant, Q, R, x_bar=x_up)
observer = kalman(plant, Q_n, R_n, x_bar=x_up)

########################################################
### One stochastic closed-loop trajectory
########################################################

loop = closed_loop(
    gain,
    plant,
    observer=observer,
    disturbance=WhiteNoise(1, psd=w, seed=1),
    noise=WhiteNoise(4, psd=v, seed=2),
)
loop.plot_diagram()

loop.compute_trajectory(tf=TF)
loop.plot_trajectory()
loop.animate()

########################################################
### Monte Carlo score over many draws
########################################################

cost = QuadraticCost.from_system(
    plant, Q=Q, R=np.diag([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]), x_bar=x_up
)
problem = PlanningProblem(
    plant,
    x0=plant.x0,
    cost=cost,
    horizon=TF,
    disturbances={
        "d": WhiteNoise(1, psd=w, sample_period=0.01, seed=1),
        "n": WhiteNoise(4, psd=v, sample_period=0.01, seed=2),
    },
)
compensator = lqg(plant, Q, R, Q_n, R_n, x_bar=x_up)

evaluation = problem.evaluate(
    compensator, dt=0.01, backend="jax", n_trials=N_TRIALS, key=1
)
print(evaluation)
