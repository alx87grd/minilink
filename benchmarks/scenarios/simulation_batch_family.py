"""Simulation: a batch of pendulum rollouts on JAX, at the compiled numbers and over a family of rod lengths."""

import numpy as np

from benchmarks.harness import measure, report
from minilink import Pendulum

SIZES = {"tiny": 2_000, "full": 20_000}  # rollouts
N_STEPS = 1_000  # RK4 steps per rollout

# Sums over the batch move with the order of a sum
TOLERANCE = {
    "x_final_sum_plain": (1e-9, 1e-9),
    "x_final_sum_family": (1e-9, 1e-9),
}  # (rtol, atol)


def scenario(size="full"):
    n_rollouts = SIZES[size]

    pendulum = Pendulum()
    evaluator = pendulum.compile(backend="jax")
    x0s = np.tile([1.0, 0.0], (n_rollouts, 1))

    # One rod length per member: a params leaf with a leading batch axis
    family = dict(pendulum.params, l=np.linspace(0.5, 2.0, n_rollouts))

    for name, params in (("plain", None), ("family", family)):
        measure(
            lambda params=params: evaluator.rollout_batch(
                x0s, n_steps=N_STEPS, dt=0.005, params=params
            ),
            lambda x, name=name: {
                f"x_final_sum_{name}": np.sum(np.asarray(x)[:, -1, :], axis=0),
                f"x_final_first_{name}": np.asarray(x)[0, -1, :],
                f"x_final_third_{name}": np.asarray(x)[n_rollouts // 3, -1, :],
            },
            name=name,
            work=n_rollouts,
            unit="rollouts",
        )


if __name__ == "__main__":
    report(scenario)
