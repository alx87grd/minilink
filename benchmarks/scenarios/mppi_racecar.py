"""MPPI: the kinematic racecar on a circuit, sampled futures on JAX at every tick of a sampled loop."""

import numpy as np

from benchmarks.harness import measure, report
from minilink import PlanningProblem, QuadraticCost, UdeSRacecar
from minilink.control import ModelPredictiveController
from minilink.planning import (
    MPPIPlanner,
    ReferenceTrack,
    Scene,
    Sphere,
    circuit_waypoints,
    from_waypoints,
    mount,
    point_probe,
    quadratic_hinge,
)

SIZES = {"tiny": 1.0, "full": 8.0}  # simulated time [s]
PERIOD = 0.1  # [s]

# A lap of sampled plans: another processor's rounding can move one, so each machine
# checks the lap against its own; one plan from the start, every machine alike
LONG_RUN = ("x_final",)
TOLERANCE = {"x_final": (1e-3, 1e-4)}  # (rtol, atol)


def scenario(size="full"):
    tf = SIZES[size]

    # The circuit, its corridor and one obstacle
    path = circuit_waypoints(length=6.0, width=4.0, radius=1.0)
    track = ReferenceTrack(from_waypoints(path), half_width=0.6)
    scene = Scene(obstacles=[Sphere((0.0, 2.0), 0.15)])

    # The kinematic model, its speed and steer boxed
    v_cruise = 3.0  # [m/s]
    model = UdeSRacecar()
    model.inputs["u"].lower = np.array([0.0, -0.52])
    model.inputs["u"].upper = np.array([5.0, 0.52])
    model.inputs["u"].nominal_value = np.array([v_cruise, 0.0])

    # The cost: the cruise speed, the corridor and the obstacle's clearance
    centre = mount(point_probe(), on=model)
    cost = (
        QuadraticCost.from_system(
            model,
            Q=np.zeros((3, 3)),
            R=np.diag([2.0, 1.0]),
            u_bar=np.array([v_cruise, 0.0]),
        )
        + track.corridor_field(centre).as_cost(weight=20.0, shaping=quadratic_hinge())
        + scene.clearance_field(centre).as_cost(
            weight=40.0, shaping=quadratic_hinge(threshold=0.2)
        )
    )

    heading = np.arctan2(path[1, 1] - path[0, 1], path[1, 0] - path[0, 0])
    x0 = np.array(
        [
            path[0, 0] - 0.1 * np.sin(heading),
            path[0, 1] + 0.1 * np.cos(heading),
            heading,
        ]
    )

    planner = MPPIPlanner(
        PlanningProblem(model, x0=x0, cost=cost, U=model.input_box, horizon=1.0),
        dt=PERIOD,
        n_rollouts=2048,
        temperature=0.05,
        noise=np.square([0.3, 0.15]),
        alpha=1.0,
    )
    mpc = ModelPredictiveController(planner, delay=False)

    plant = UdeSRacecar()
    plant.x0 = x0.copy()
    closed_loop = (mpc % PERIOD) @ plant

    measure(
        lambda: closed_loop.compute_trajectory(tf=tf, dt=0.01),
        lambda traj: {"x_final": traj.of("plant").x[:, -1]},
        name="jax",
        work=round(tf / PERIOD),
        unit="ticks",
    )

    # One plan from the start
    first_plan = planner.solve()

    return {"u_first_plan": first_plan.trajectory.u[:, 0]}


if __name__ == "__main__":
    report(scenario)
