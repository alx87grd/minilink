"""Spheres dropped on a floor: point masses under gravity, with a spring-damper contact."""

import numpy as np

from minilink.core.backends import array_module
from minilink.core.kinematics import translation
from minilink.core.system import DynamicSystem
from minilink.graphical.animation.primitives import Plane, Sphere

###############################################################################
# Public API
###############################################################################


class BouncingSpheres(DynamicSystem):
    """A grid of ``n_x × n_y`` spheres dropped from staggered heights onto the floor ``z = 0``.

    State layout (``6 N``, ``N = n_x n_y``):

        x = [p_1, …, p_N, v_1, …, v_N]

    with ``p_i, v_i ∈ R³`` the centre and its rate. Each sphere, of mass ``m_i`` and
    radius ``r_i``, falls under gravity and is pushed back by the floor where it
    sinks into it, by the depth ``d_i = r_i − z_i``::

        m_i v̇_i = −m_i g e_z + f_i e_z,   f_i = max(0, k d_i − c ż_i) if d_i > 0, else 0

    The spheres do not touch each other, and nothing makes them spin.
    """

    def __init__(self, n_x=12, n_y=10):
        n_spheres = n_x * n_y
        super().__init__(state_dim=6 * n_spheres, output_dim=6 * n_spheres)

        # Parameters: radius and mass graded across the grid, a stiff floor
        self.params = {
            "masses": np.linspace(0.6, 1.8, n_spheres),
            "radii": np.linspace(0.18, 0.35, n_spheres),
            "g": 9.81,
            "k_contact": 1000.0,
            "c_contact": 1.0,
        }
        self.n_spheres = n_spheres

        # Signal labels and units
        axes = ("x", "y", "z")
        self.state.labels = [f"p{i}_{a}" for i in range(n_spheres) for a in axes] + [
            f"v{i}_{a}" for i in range(n_spheres) for a in axes
        ]
        self.state.units = ["m"] * (3 * n_spheres) + ["m/s"] * (3 * n_spheres)
        self.outputs["y"].labels = list(self.state.labels)
        self.outputs["y"].units = list(self.state.units)

        # Solver hints: the floor's time scale √(m/k), and a force that starts at zero depth
        self.solver_info = {
            "smallest_time_constant": 0.01,
            "discontinuous_behavior": False,
        }

        # Initial state: the grid over a 12 m × 9 m patch, at rest, from 1 m to 6 m up
        x_grid, y_grid = np.meshgrid(
            np.linspace(-6.0, 6.0, n_x), np.linspace(-4.5, 4.5, n_y)
        )
        z = np.linspace(1.0, 6.0, n_spheres)
        p0 = np.column_stack([x_grid.ravel(), y_grid.ravel(), z])
        self.x0 = np.concatenate([p0.ravel(), np.zeros(3 * n_spheres)])

    def f(self, x, u, t=0, params=None):
        params = self.params if params is None else params
        xp = array_module(x)

        m = params["masses"]
        r = params["radii"]
        g = params["g"]
        k = params["k_contact"]
        c = params["c_contact"]

        p = self.positions(x)
        v = self.velocities(x)

        # Floor force: f = max(0, k d − c ż) where the depth d = r − z is positive
        d = r - p[:, 2]
        f = xp.where(d > 0.0, xp.maximum(k * d - c * v[:, 2], 0.0), 0.0)

        # v̇ = −g e_z + (f / m) e_z
        a_z = f / m - g
        a = xp.stack([xp.zeros_like(a_z), xp.zeros_like(a_z), a_z], axis=1)

        # ẋ = [v, v̇]
        dx = xp.concatenate([v.reshape(-1), a.reshape(-1)])

        return dx

    def h(self, x, u, t=0, params=None):
        return x

    def get_kinematic_geometry(self):
        radii = self.params["radii"]

        geometry = {
            f"sphere{i}": [Sphere(radius=float(radii[i]), color="red")]
            for i in range(self.n_spheres)
        }
        geometry["world"] = [
            Plane(
                normal=np.array([0.0, 0.0, 1.0]),
                offset=0.0,
                size=100.0,
                thickness=0.1,
                color="blue",
                opacity=0.0,
            )
        ]

        return geometry

    def tf(self, x, u, t=0, params=None):
        p = np.asarray(self.positions(x), dtype=float)

        frames = {
            f"sphere{i}": translation(p[i, 0], p[i, 1], p[i, 2])
            for i in range(self.n_spheres)
        }

        return frames

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def positions(self, x):
        """The centres, shape ``(N, 3)``."""
        return x[: 3 * self.n_spheres].reshape(self.n_spheres, 3)

    def velocities(self, x):
        """The centres' rates, shape ``(N, 3)``."""
        return x[3 * self.n_spheres :].reshape(self.n_spheres, 3)


if __name__ == "__main__":
    sys = BouncingSpheres()

    sys.compute_trajectory()
    sys.animate(renderer="meshcat")
