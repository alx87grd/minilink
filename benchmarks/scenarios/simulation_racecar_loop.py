"""Simulation: the dynamic racecar around a circuit, a Stanley steer and a PI speed loop, on NumPy and JAX."""

import numpy as np

from benchmarks.harness import measure, report
from minilink import PI, DiagramSystem, Simulator, UdeSRacecarDyn
from minilink.blocks import Source
from minilink.control import Stanley
from minilink.planning import circuit_waypoints, from_waypoints

# Simulated time per backend [s], each a few tenths of a second of compute at tiny
SIZES = {"tiny": {"numpy": 0.5, "jax": 24.0}, "full": {"numpy": 4.0, "jax": 60.0}}
DT = 0.001  # [s]

# A final state after seconds of a closed loop: another processor's rounding grows along it,
# so each machine checks it against its own; one step from the start, every machine alike
LONG_RUN = ("x_final_numpy", "x_final_jax")
TOLERANCE = {"x_final_numpy": (1e-4, 1e-6), "x_final_jax": (1e-4, 1e-6)}  # (rtol, atol)


def scenario(size="full"):
    # The circuit and the car on its line
    path = circuit_waypoints(length=6.0, width=4.0, radius=1.0)
    plant = UdeSRacecarDyn(named_ports=True)
    heading = np.arctan2(path[1, 1] - path[0, 1], path[1, 0] - path[0, 0])
    plant.x0[0:3] = [path[0, 0], path[0, 1], heading]

    # Steer onto the line, power to a cruise speed
    v_cruise = 2.0  # [m/s]
    closed_loop = DiagramSystem()
    closed_loop.add_subsystem(plant, "car")
    closed_loop.add_subsystem(
        Stanley(from_waypoints(path, closed=True), front_offset=0.17), "steer"
    )
    closed_loop.add_subsystem(
        PI(Kp=40.0, Ki=40.0, ports="reference", u_min=-80.0, u_max=80.0), "speed"
    )
    closed_loop.add_subsystem(Source(value=[v_cruise]), "v_ref")
    closed_loop.connect("car", "y", "steer", "y")
    closed_loop.connect("steer", "u", "car", "delta_cmd")
    closed_loop.connect("v_ref", "y", "speed", "r")
    closed_loop.connect("car", "speed", "speed", "y")
    closed_loop.connect("speed", "u", "car", "P_cmd")

    for backend, tf in SIZES[size].items():
        simulator = Simulator(closed_loop, tf=tf, dt=DT, solver="rk4", backend=backend)
        measure(
            simulator.solve,
            lambda traj, backend=backend: {f"x_final_{backend}": traj.x[:, -1]},
            name=backend,
            work=tf,
            unit="simulated s",
        )

    # One step from the start
    one_step = {}
    for backend in SIZES[size]:
        simulator = Simulator(closed_loop, tf=DT, dt=DT, solver="rk4", backend=backend)
        one_step[f"x_step_{backend}"] = simulator.solve().x[:, -1]

    return one_step


if __name__ == "__main__":
    report(scenario)
