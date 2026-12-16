"""Stochastic judge: a cart-pole balanced by LQG under noise, scored by Monte Carlo on JAX."""

import numpy as np

from benchmarks.harness import measure, report
from minilink import NoisyCartPole, PlanningProblem, QuadraticCost, WhiteNoise
from minilink.control import lqg

SIZES = {"tiny": 200, "full": 5_000}  # trials

# Means over noisy runs: another processor's rounding grows along each
TOLERANCE = {
    "J_mean": (1e-6, 0.0),
    "J_std": (1e-5, 0.0),
    "J_max": (1e-5, 0.0),
}  # (rtol, atol)


def scenario(size="full"):
    n_trials = SIZES[size]
    x_up = np.array([0.0, np.pi, 0.0, 0.0])

    plant = NoisyCartPole()

    # The noise: a force disturbance and a sensor noise
    w = 1e-2  # [N² s]
    v = 1e-4
    B_w = plant.jacobian("f", "d", x_up)
    Q_n = w * B_w @ B_w.T + 1e-9 * np.eye(4)
    R_n = v * np.eye(4)

    Q = np.diag([1.0, 10.0, 1.0, 1.0])
    R = np.array([[0.1]])
    compensator = lqg(plant, Q, R, Q_n, R_n, x_bar=x_up)

    cost = QuadraticCost.from_system(
        plant, Q=Q, R=np.diag([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]), x_bar=x_up
    )
    problem = PlanningProblem(
        plant,
        x0=np.array([-0.5, np.pi + 0.2, 0.0, 0.0]),
        cost=cost,
        horizon=8.0,
        disturbances={
            "d": WhiteNoise(1, psd=w, sample_period=0.01, seed=1),
            "n": WhiteNoise(4, psd=v, sample_period=0.01, seed=2),
        },
    )

    measure(
        lambda: problem.evaluate(
            compensator, dt=0.01, backend="jax", n_trials=n_trials, key=1
        ),
        lambda evaluation: {
            "J_mean": evaluation.mean,
            "J_std": evaluation.std,
            "J_max": np.max(evaluation.raw_cost),
        },
        name="jax",
        work=n_trials,
        unit="trials",
    )


if __name__ == "__main__":
    report(scenario)
