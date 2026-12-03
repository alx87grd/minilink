"""What a released key returns to: the catalog plane's own game, its keys untouched.

Plane3D's ``__main__`` is a live session in ``mode="hold"`` with the trim thrust as the
nominal input. Under SDL's dummy driver no key is held, so each pilot reports what a
player who lets go of every key commands. The plane then flies 5 s on that input.
"""

import numpy as np

from cleanroom.simulation.prototype.realtime import PygameInput as Prototype
from minilink.dynamics.catalog.aerial.plane import Plane3D
from minilink.simulation.realtime import PygameInput as Today

KEYS = [("w", "s"), ("up", "down"), ("right", "left"), ("d", "a")]


def trimmed_plane():
    """The trimmed plane of Plane3D's __main__, its bounds and nominal input."""
    sys = Plane3D()
    alpha, u_b, T_trim = 0.0577, 16.92, 198.1
    sys.x0 = np.array(
        [50.0, 0.0, 20.0, 0.0, -alpha, np.pi,
         u_b, 0.0, u_b * np.tan(alpha), 0.0, 0.0, 0.0]
    )
    u = sys.inputs["u"]
    u.lower[:] = [0.0, -0.12, -0.12, -0.12]
    u.upper[:] = [1000.0, 0.12, 0.12, 0.12]
    u.nominal_value = np.array([T_trim, 0.0, 0.0, 0.0])
    return sys


sys = trimmed_plane()

today = Today(mode="hold", key_axes=KEYS)
today.open(sys)
u_today, _ = today.poll(0.0, sys.x0)
today.close()

proto = Prototype(KEYS, mode="hold")
proto.open(sys, "pygame")
u_proto, _ = proto.read(0.0, 1 / 30)
proto.close()

for name, u in (("today", u_today), ("prototype", u_proto)):
    traj = sys.compute_trajectory(tf=5.0, u=u, solver="rk4", verbose=False)
    x = traj.x[:, -1]
    speed = np.linalg.norm(x[6:9])
    print(
        f"{name:10s} keys released: u = {np.round(u, 1)}   after 5 s: "
        f"altitude {x[2]:6.2f} m (from 20.00), speed {speed:5.2f} m/s (from 16.97)"
    )
