"""A constant input under the adaptive solver: today's restarts against the prototype's one solve.

Today coerces a constant vector to samples and restarts ``solve_ivp`` at every sample of
the 10 001-point grid; the prototype (cleanroom/simulation/prototype) solves once. Two
plants: the pendulum (the course's) and the 3-D car of tests/unittest/test_suspension_car.py.
Prints the wall time of each and the largest relative state difference.
"""

import time

import numpy as np

from cleanroom.simulation.prototype.simulator import Simulator as Prototype
from minilink import Pendulum
from minilink.dynamics.catalog.vehicles.suspension_car import SuspensionCar3D
from minilink.simulation.simulator import Simulator as Today


def free_body():
    car = SuspensionCar3D()
    for wheel in car.wheels:
        car.params["suspension"][wheel]["F_eps"] = 1.0e-9
    car.x0 = car.x0.copy()
    car.x0[9] = 50.0
    car.x0[13:15] = [0.8, -0.5]
    car.x0[5] = 0.6
    return car


def timed(make, sys, tf, u):
    start = time.perf_counter()
    traj = make(sys, tf=tf, solver="scipy").solve(u=u)
    return traj, time.perf_counter() - start


for name, build, tf, u in (
    ("pendulum, u = 0.5", Pendulum, 10.0, np.array([0.5])),
    ("3-D car, u = 0", free_body, 2.0, np.zeros(2)),
):
    today, t_today = timed(Today, build(), tf, u)
    proto, t_proto = timed(Prototype, build(), tf, u)
    scale = np.maximum(np.abs(today.x), 1.0)
    rel = np.max(np.abs(today.x - proto.x) / scale)
    print(
        f"{name:20s} today {t_today:7.2f} s   prototype {t_proto:6.2f} s   "
        f"largest difference {rel:.1e} (relative, floor 1)"
    )
