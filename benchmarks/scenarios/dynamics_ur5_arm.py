"""Plant equations: the UR5 arm's forward and inverse dynamics, and a short run under a task impedance, on NumPy and JAX."""

import numpy as np

from benchmarks.harness import measure, report
from minilink import Simulator, TaskImpedance, TrajectorySource, UR5Manipulator
from minilink.core.backends import require_jax

# Calls of f and of the inverse dynamics, and the impedance run's simulated time [s],
# each a few tenths of a second at tiny
SIZES = {
    "tiny": {"numpy": (300, 0.05), "jax": (10_000, 3.0)},
    "full": {"numpy": (3_000, 0.5), "jax": (30_000, 10.0)},
}

# The impedance run's final state: another processor's rounding grows along it, so each
# machine checks it against its own; one evaluation of the dynamics, every machine alike
LONG_RUN = ("x_final_numpy", "x_final_jax")


def scenario(size="full"):
    jax = require_jax()

    arm = UR5Manipulator()
    q = np.array([0.1, -1.0, 1.2, -1.4, 0.2, 0.3])
    v = np.array([0.5, -0.3, 0.2, 0.1, -0.4, 0.6])
    x = arm.q2x(q, v)
    u = np.array([1.0, -2.0, 0.5, 0.2, -0.1, 0.05])
    acceleration = np.array([0.3, 0.2, -0.1, 0.4, -0.2, 0.1])

    # The hand pulled from one point to another by a spring and a damper
    p_start, p_goal = np.array([-0.5, 0.0, 0.5]), np.array([0.0, 0.5, 0.5])  # [m]
    target = TrajectorySource([0.0, 3.0], np.array([p_start, p_goal]).T)
    plant = UR5Manipulator()
    q_start = plant.inverse_kinematics(
        p_start, q_guess=[0.0, -1.0, 1.2, -1.4, 0.0, 0.0]
    )
    plant.x0 = plant.q2x(q_start, np.zeros(6))
    ctl = TaskImpedance(plant, gravity_comp=True, Kp=[100.0] * 3, Kd=[20.0] * 3)
    closed_loop = target >> ctl @ plant

    for backend, (n_calls, tf) in SIZES[size].items():
        if backend == "jax":
            f = jax.jit(arm.compile(backend="jax").f)
            inverse_dynamics = jax.jit(arm.inverse_dynamics)
        else:
            f = arm.compile(backend="numpy").f
            inverse_dynamics = arm.inverse_dynamics

        def calls(equation, *args, n_calls=n_calls):
            for _ in range(n_calls):
                out = equation(*args)
            return np.asarray(out)

        measure(
            lambda f=f: calls(f, x, u, 0.0),
            lambda dx, backend=backend: {f"dx_{backend}": dx},
            name=f"f_{backend}",
            work=n_calls,
            unit="f calls",
        )
        measure(
            lambda inverse_dynamics=inverse_dynamics: calls(
                inverse_dynamics, q, v, acceleration
            ),
            lambda tau, backend=backend: {f"tau_{backend}": tau},
            name=f"inverse_dynamics_{backend}",
            work=n_calls,
            unit="calls",
        )

        simulator = Simulator(
            closed_loop, tf=tf, dt=0.001, solver="rk4", backend=backend
        )
        measure(
            simulator.solve,
            lambda traj, backend=backend: {f"x_final_{backend}": traj.x[:, -1]},
            name=f"impedance_{backend}",
            work=tf,
            unit="simulated s",
        )


if __name__ == "__main__":
    report(scenario)
