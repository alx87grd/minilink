"""Push-T: a disc pushes a T-shaped block to a goal pose on a table, by quasi-static contact."""

import numpy as np

from minilink.core.backends import array_module
from minilink.core.kinematics import SE2, Rz, translation
from minilink.core.system import DynamicSystem
from minilink.graphical.animation.primitives import Circle, CustomLine

###############################################################################
# Public API
###############################################################################


class PushT(DynamicSystem):
    """A disc-shaped pusher moves a T-shaped block on a table, by contact alone.

    State ``[p_x, p_y, x, y, theta]``: the pusher's centre ``p``, and the pose of the
    block at its centroid. Input ``u``: the velocity of the pusher. The motion is
    quasi-static: friction on the table balances the push at every instant, and a
    block that is not pushed does not move.

    In the frame of the block, the push ``λ`` at the contact point ``r`` moves the
    block along the normal of the ellipsoidal limit surface of its table friction::

        v = λ,   ω = (s·λ) / c²,   s = [−r_y, r_x]

    ``c`` is the ratio of the largest friction moment to the largest friction force,
    a length. The mass and the table's friction coefficient scale ``λ`` and leave the
    motion unchanged. The contact point then moves at ``M λ``, with
    ``M = I + s sᵀ / c²``. With no overlap, the pusher sticks, ``M λ = u``, as
    long as ``λ`` is in the friction cone ``|λ_t| ≤ μ λ_n``; it slides on the
    edge of the cone otherwise.
    """

    def __init__(self):
        super().__init__(state_dim=5, input_dim=2, output_dim=5, expose_state=True)

        # Parameters: the T of a bar 4 w × w on a stem w × 3 w, the pusher's radius,
        # the friction of the contact, the friction length c of the T under uniform
        # pressure, and the time constant that closes a small overlap
        self.params = {
            "w": 0.03,
            "radius": 0.015,
            "mu": 0.5,
            "c": 0.0399,  # 1.33 w
            "tau": 0.02,
        }

        # Signal labels, units and bounds: a 0.5 m table
        self.state.labels = ["p_x", "p_y", "x", "y", "theta"]
        self.state.units = ["m", "m", "m", "m", "rad"]
        self.state.lower = np.array([-0.25, -0.25, -0.25, -0.25, -np.inf])
        self.state.upper = np.array([0.25, 0.25, 0.25, 0.25, np.inf])
        self.inputs["u"].labels = ["v_x", "v_y"]
        self.inputs["u"].units = ["m/s", "m/s"]
        self.inputs["u"].lower = np.array([-0.2, -0.2])
        self.inputs["u"].upper = np.array([0.2, 0.2])
        for port in ("y", "x"):
            self.outputs[port].labels = list(self.state.labels)
            self.outputs[port].units = list(self.state.units)

        self.solver_info = {
            "smallest_time_constant": 0.02,
            "discontinuous_behavior": True,
        }

        self.x0 = np.array([0.15, -0.15, -0.08, 0.05, 0.0])

        # Graphics: the goal pose is drawn, it does not enter the dynamics
        self.goal = np.array([0.0, 0.0, np.pi / 4])
        self.camera_scale = 0.3
        self.camera_follow_frame = None

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)

        radius = params["radius"]
        mu = params["mu"]
        c = params["c"]
        tau = params["tau"]

        p = x[:2]
        q = x[2:4]
        theta = x[4]

        # Rotation of the block, and the pusher seen from the block
        R = Rz(theta)[:2, :2]
        p_b = R.T @ (p - q)
        u_b = R.T @ u

        # Contact: nearest point r of the T, normal n into the block, overlap d
        r, n, distance = self.nearest_point(p_b, params)
        n_t = xp.stack([-n[1], n[0]])
        d = radius - distance

        # Velocity asked of the contact point: the pusher's, plus the closing of the overlap
        v_c = u_b + d / tau * n

        # Contact mobility: M = I + s sᵀ / c²
        s = xp.stack([-r[1], r[0]])
        M = xp.eye(2) + xp.outer(s, s) / c**2

        # The contact only pushes: with an overlap, and unless the pusher leaves
        pushes = (d > 0.0) & (n @ v_c > 0.0)

        # Sticking: M λ = v_c
        lam_stick = xp.linalg.solve(M, v_c)
        lam_n = n @ lam_stick
        lam_t = n_t @ lam_stick

        # Sliding on the edge e = n ± μ t of the cone: λ = e (n·v_c) / (n·M e)
        e = n + mu * xp.sign(lam_t) * n_t
        lam_slide = e * (n @ v_c) / xp.where(pushes, n @ M @ e, 1.0)

        sticks = xp.abs(lam_t) <= mu * lam_n
        lam = xp.where(sticks, lam_stick, lam_slide)
        lam = xp.where(pushes, lam, 0.0)

        # Motion of the block: v = λ, ω = (s·λ) / c²
        v = R @ lam
        omega = s @ lam / c**2

        # ẋ = [u, v, ω]
        dx = xp.concatenate([u, v, omega[None]])

        return dx

    def get_kinematic_geometry(self):
        w = self.params["w"]
        radius = self.params["radius"]

        (bar_lower, bar_upper), (stem_lower, stem_upper) = self.boxes(self.params)
        outline = np.array(
            [
                [bar_lower[0], bar_upper[1], 0.0],
                [bar_upper[0], bar_upper[1], 0.0],
                [bar_upper[0], bar_lower[1], 0.0],
                [stem_upper[0], stem_upper[1], 0.0],
                [stem_upper[0], stem_lower[1], 0.0],
                [stem_lower[0], stem_lower[1], 0.0],
                [stem_lower[0], stem_upper[1], 0.0],
                [bar_lower[0], bar_lower[1], 0.0],
                [bar_lower[0], bar_upper[1], 0.0],
            ]
        )
        side = 0.25 + 0.5 * w
        table = side * np.array(
            [[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0], [-1, -1, 0]], dtype=float
        )

        return {
            "world": [CustomLine(table, color="gray", linewidth=1)],
            "goal": [CustomLine(outline, color="green", linewidth=3, style="--")],
            "block": [CustomLine(outline, color="black", linewidth=3)],
            "pusher": [Circle(radius=radius, color="blue", fill=True)],
        }

    def tf(self, x, u, t=0, params=None):
        return {
            "goal": SE2(*self.goal),
            "block": SE2(x[2], x[3], x[4]),
            "pusher": translation(x[0], x[1], 0.0),
        }

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def boxes(self, params):
        """The bar and the stem, ``(lower, upper)`` corners about the centroid."""
        w = params["w"]
        xp = array_module(w)

        # Centroid below the top of the bar: (4 w² · w/2 + 3 w² · 5w/2) / 7 w²
        y_top = 19.0 / 14.0 * w
        bar = (xp.stack([-2.0 * w, y_top - w]), xp.stack([2.0 * w, y_top]))
        stem = (xp.stack([-0.5 * w, y_top - 4.0 * w]), xp.stack([0.5 * w, y_top - w]))

        return bar, stem

    def nearest_point(self, p, params):
        """The point of the T nearest to ``p``, the unit vector towards it, the distance."""
        xp = array_module(p)

        bar, stem = self.boxes(params)
        r_bar = xp.clip(p, bar[0], bar[1])
        r_stem = xp.clip(p, stem[0], stem[1])
        d_bar = xp.sum((p - r_bar) ** 2)
        d_stem = xp.sum((p - r_stem) ** 2)
        r = xp.where(d_bar <= d_stem, r_bar, r_stem)

        # A centre inside the T has no direction: the small number keeps it finite
        distance = xp.sqrt(xp.sum((p - r) ** 2) + 1e-18)
        n = (r - p) / distance

        return r, n, distance


if __name__ == "__main__":
    sys = PushT()

    sys.x0 = np.array([-0.03, 0.12, 0.0, 0.0, 0.0])
    sys.compute_trajectory(tf=1.0, u=np.array([0.0, -0.1]))
    sys.animate()
