"""Differentiable loop: the gradient of a cost through a digital PID on a pendulum, then its gains tuned, on JAX."""

import jax
import numpy as np

from benchmarks.harness import measure, report
from minilink import PID, Optimizer, Pendulum, PlanningProblem, QuadraticCost

SIZES = {"tiny": 5.0, "full": 20.0}  # the horizon [s]
N_GRADIENTS = 50
DT = 0.01  # [s]

# An optimum: another processor's rounding can move the iterations, not the gains
TOLERANCE = {"J_tuned": (1e-4, 0.0), "gains": (1e-3, 1e-6)}  # (rtol, atol)


def scenario(size="full"):
    tf = SIZES[size]
    r_ref = 1.0  # [rad]

    plant = Pendulum()
    u_ss = (
        plant.params["m"] * plant.params["gravity"] * plant.params["l"] * np.sin(r_ref)
    )
    cost = QuadraticCost.from_system(
        plant,
        Q=np.diag([1.0 / tf, 0.0]),
        R=0.01 / tf * np.eye(1),
        x_bar=np.array([r_ref, 0.0]),
        u_bar=np.array([u_ss]),
    )
    problem = PlanningProblem(plant, cost=cost, horizon=tf)

    closed_loop = PID(Kp=1.0, Ki=0.0, Kd=1.0) % DT @ plant
    J = problem.compile(closed_loop, substeps=1)
    start = J.params
    start["r"] = np.array([r_ref])

    # ∂J/∂p through the loop, many times
    def gradients():
        for _ in range(N_GRADIENTS):
            gradient = jax.grad(J)(start)
        return gradient

    measure(
        gradients,
        lambda gradient: {
            "dJ_dKp": gradient["controller"]["Kp"],
            "dJ_dKd": gradient["controller"]["Kd"],
        },
        name="gradient",
        work=N_GRADIENTS,
        unit="gradients",
    )

    # The gains tuned by the optimizer on the same cost
    program = J.program(
        ["controller.Kp", "controller.Ki", "controller.Kd"], params=start
    )
    measure(
        lambda: Optimizer(program, method="auto").solve(),
        lambda best: {"J_tuned": best.J, "gains": best.z},
        name="tuning",
    )


if __name__ == "__main__":
    report(scenario)
