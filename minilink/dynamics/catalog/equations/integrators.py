"""Integrator chains: the simple and double integrators."""

import numpy as np

from minilink.core.backends import array_module
from minilink.core.kinematics import SE2
from minilink.core.system import DynamicSystem
from minilink.graphical.animation.primitives import Point

###############################################################################
# Public API
###############################################################################


class DoubleIntegrator(DynamicSystem):
    """Double integrator ``d(position)/dt = speed``, ``d(speed)/dt = u``."""

    def __init__(self):
        super().__init__(state_dim=2, input_dim=1, output_dim=1, expose_state=True)

        # Signal labels, units and bounds
        self.state.labels = ["position", "speed"]
        self.state.units = ["m", "m/s"]
        self.state.lower[:] = [-10.0, -10.0]
        self.state.upper[:] = [10.0, 10.0]
        self.inputs["u"].labels = ["force"]
        self.inputs["u"].units = ["N"]
        self.outputs["y"].labels = ["position"]
        self.outputs["y"].units = ["m"]

    def f(self, x, u, t=0.0, params=None):
        xp = array_module(x)

        speed = x[1]
        force = u[0]

        dx = xp.array([speed, force])

        return dx

    def h(self, x, u, t=0.0, params=None):
        xp = array_module(x)

        position = x[0]

        y = xp.array([position])

        return y

    def get_kinematic_geometry(self):
        return {}

    def tf(self, x, u, t=0, params=None):
        return {}

    def get_dynamic_geometry(self, x, u, t=0, params=None):
        # One point per state, the speed's row half a unit above the position's
        p0 = Point(color="blue", marker="o", size=8)
        p0.local_transform = SE2(x[0], 0.0, 0.0)
        p1 = Point(color="blue", marker="o", size=8)
        p1.local_transform = SE2(x[1], 0.5, 0.0)

        return {"world": [p0, p1]}


if __name__ == "__main__":
    sys = DoubleIntegrator()
    sys.plot_phase_plane()

    sys.x0 = np.array([-2.0, -2.0])
    sys.inputs["u"].nominal_value = np.array([1.0])
    sys.compute_trajectory(tf=20.0)
    sys.plot_phase_plane()
    sys.animate()
