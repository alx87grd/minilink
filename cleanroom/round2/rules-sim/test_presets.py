"""Does the 3-D car's energy test need a tight preset? The free spinning body of
tests/unittest/test_suspension_car.py, run under each adaptive preset of today."""

import time

import numpy as np

from minilink.dynamics.catalog.vehicles.suspension_car import (
    SuspensionCar3D,
    attitude,
    euler_rate_map,
)


def run(solver):
    car = SuspensionCar3D()
    p = car.params
    for wheel in car.wheels:
        p["suspension"][wheel]["F_eps"] = 1.0e-9
    car.x0 = car.x0.copy()
    car.x0[9] = 50.0
    car.x0[13:15] = [0.8, -0.5]
    car.x0[5] = 0.6
    start = time.perf_counter()
    traj = car.compute_trajectory(tf=2.0, u=np.zeros(2), solver=solver, verbose=False)
    wall = time.perf_counter() - start
    I = np.diag([p["Ixx"], p["Iyy"], p["inertia"]])

    def em(x):
        w = euler_rate_map(x[10], x[11]) @ np.array([x[13], x[14], x[5]])
        return 0.5 * w @ I @ w, attitude(x[10], x[11], x[2]) @ I @ w

    e0, h0 = em(traj.x[:, 0])
    e1, h1 = em(traj.x[:, -1])
    de = abs(e1 - e0) / abs(e0)
    ok = de < 1e-5 and np.allclose(h1, h0, rtol=1e-5, atol=1e-6)
    print(f"{solver:12s} energy drift {de:.2e}  momentum {np.max(np.abs(h1 - h0)):.2e}  "
          f"test passes: {ok}  wall {wall:.1f} s")


for solver in ("scipy", "scipy_stiff", "scipy_max", "rk4"):
    run(solver)
