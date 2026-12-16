"""MPC: the dynamic racecar on a circuit, a trajectory optimization on JAX at every tick of a sampled loop."""

import numpy as np

from benchmarks.harness import measure, report
from minilink import (
    PlanningProblem,
    QuadraticCost,
    TrajectoryOptimizationPlanner,
    UdeSRacecarDyn,
)
from minilink.control import ModelPredictiveController
from minilink.planning import (
    ReferenceTrack,
    circuit_waypoints,
    from_waypoints,
    mount,
    point_probe,
    quadratic_hinge,
)

SIZES = {"tiny": 0.5, "full": 8.0}  # simulated time [s]
PERIOD = 0.1  # [s]

# A lap of solves: another processor's rounding can move an iteration of one, so each
# machine checks the lap against its own; the first plan, converged, every machine alike
LONG_RUN = ("x_final",)
TOLERANCE = {
    "x_final": (1e-3, 1e-4),
    "J_first_plan": (1e-6, 0.0),
    "u_first_plan": (1e-5, 1e-8),
}  # (rtol, atol)


def scenario(size="full"):
    tf = SIZES[size]

    # The circuit and its planning corridor
    path = circuit_waypoints(length=6.0, width=4.0, radius=1.0)
    planned_track = ReferenceTrack(from_waypoints(path), half_width=0.4)

    # The dynamic model for planning, its wheel speed, steer and power boxed
    v_target = 5.5  # [m/s]
    model = UdeSRacecarDyn()
    r_r = model.params["r_r"]
    delta_max = model.params["delta_max"]
    P_max = model.params["P_max"]
    model.state.lower[6:9] = [0.0, -delta_max, -P_max]
    model.state.upper[6:9] = [3.0 * v_target / r_r, delta_max, P_max]

    # The cost: the target speed, a cruise power, and the corridor
    p_cruise = 15.0  # [W]
    centre = mount(point_probe(), on=model)
    x_target = np.zeros(model.n)
    x_target[3] = v_target
    x_target[6] = v_target / r_r
    x_target[8] = p_cruise
    cost = QuadraticCost.from_system(
        model,
        Q=np.diag([0.0, 0.0, 0.0, 4.0, 1.0, 0.0, 0.0, 2.0, 0.0]),
        R=np.diag([0.0005, 60.0]),
        S=np.diag([0.0, 0.0, 0.0, 8.0, 2.0, 0.0, 0.0, 2.0, 0.0]),
        x_bar=x_target,
        u_bar=np.array([p_cruise, 0.0]),
    ) + planned_track.corridor_field(centre).as_cost(
        weight=400.0, shaping=quadratic_hinge()
    )

    # The start, at rest on the line
    heading = np.arctan2(path[1, 1] - path[0, 1], path[1, 0] - path[0, 0])
    x0 = np.zeros(model.n)
    x0[0:3] = [
        path[0, 0] - 0.1 * np.sin(heading),
        path[0, 1] + 0.1 * np.cos(heading),
        heading,
    ]
    x0[8] = p_cruise

    planner = TrajectoryOptimizationPlanner(
        PlanningProblem(
            model, x0=x0, cost=cost, X=model.state.box, U=model.input_box, horizon=1.2
        ),
        n_steps=12,
        backend="jax",
        method="slsqp",
        options={"maxiter": 60, "ftol": 0.3},
    )
    mpc = ModelPredictiveController(planner, delay=False)

    plant = UdeSRacecarDyn()
    plant.x0 = x0.copy()
    closed_loop = (mpc % PERIOD) @ plant

    measure(
        lambda: closed_loop.compute_trajectory(tf=tf, dt=0.002),
        lambda traj: {"x_final": traj.of("plant").x[:, -1]},
        name="jax",
        work=round(tf / PERIOD),
        unit="ticks",
    )

    # The first plan, solved to convergence: a loose stop moves with the rounding
    converged = TrajectoryOptimizationPlanner(
        planner.problem,
        n_steps=12,
        backend="jax",
        method="slsqp",
        options={"maxiter": 1000, "ftol": 1e-12},
    )
    first_plan = converged.solve()

    return {
        "J_first_plan": first_plan.record.J,
        "u_first_plan": first_plan.trajectory.u[:, 0],
    }


if __name__ == "__main__":
    report(scenario)
