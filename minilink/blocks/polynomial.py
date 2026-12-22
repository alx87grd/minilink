"""Polynomial reference: a smooth motion through waypoints, with its derivatives, as a signal."""

from functools import partial
from math import perm

import numpy as np

from minilink.blocks.sources import Source
from minilink.core.backends import array_module
from minilink.core.trajectory import Trajectory

###############################################################################
# Public API
###############################################################################


class PolynomialSource(Source):
    """
    Piecewise-polynomial reference ``q(t)`` through waypoints, at rest at both ends.

    The output ``r = [q; dq]`` stacks the position and the velocity, the reference
    a tracking law reads (``source >> ComputedTorque(plant) @ plant``);
    ``acceleration=True`` stacks the acceleration too, ``[q; dq; ddq]``, for a law
    built with the same keyword. The position and each of its first
    ``derivatives`` time derivatives also have a port of their own, one entry per
    axis: ``q_d``, ``dq_d``, ``ddq_d``, ``jerk``, ``snap``, then ``d5q``, ``d6q``, …

    Between two waypoints ``q`` is a polynomial of ``order`` ``2m − 1``. The motion
    starts and stops with its derivatives ``1 … m − 1`` at zero, and at a waypoint
    in between it is continuous up to its derivative ``2m − 2``. Of all the motions
    through the waypoints with these end conditions, it is the one of least
    ``∫ |dᵐq/dtᵐ|² dt``: order 3 gives the least acceleration, order 5 the least
    jerk, order 7 the least snap. Before the first time and after the last one the
    reference holds the end waypoint, its derivatives zero.

    The times and the waypoints are the block's ``params``
    (``{"t": ..., "waypoints": ...}``) and the coefficients are solved from them at
    each evaluation, so a gradient reaches both; the order is structure. In
    ``params`` the waypoints always have shape ``(K + 1, d)``.

    Parameters
    ----------
    t : array_like, shape (K + 1,)
        Increasing times of the waypoints; the last one ends the motion.
    waypoints : array_like, shape (K + 1, d) or (K + 1,)
        One waypoint per row, ``d`` axes; a flat array is one axis. The axes share
        the times and are otherwise independent.
    order : int
        Odd order of the polynomials, 3 or more.
    derivatives : int
        Highest time derivative given a port, any number: 4 adds ``jerk`` and
        ``snap``.
    acceleration : bool
        Stack the acceleration in ``r``: ``[q; dq; ddq]``.
    port : str
        Name of the stacked output: ``r``, or the input it drives.

    Notes
    -----
    A derivative above ``order`` is zero. At a waypoint in between, the
    derivatives ``2m − 1`` and above jump: the value there is the next segment's.
    At the two ends, where the reference is at rest outside, the derivatives ``m``
    and above jump: the value at the end's own time is the motion's.

    The linear system of the coefficients loses digits as the order grows: on one
    segment the position is exact to about ``1e-14`` at order 7, ``1e-10`` at order
    13 and ``1e-6`` at order 19.
    """

    def __init__(
        self, t, waypoints, *, order=5, derivatives=2, acceleration=False, port="r"
    ):
        # The waypoints: K + 1 increasing times, and a (K + 1, d) array of positions
        t = np.array(t, dtype=float).reshape(-1)
        waypoints = np.array(waypoints, dtype=float)
        if waypoints.ndim == 1:
            waypoints = waypoints.reshape(-1, 1)
        require_waypoints(t, waypoints)
        require_odd_order(order)
        require_derivatives(derivatives)

        # The order and the derivatives given a port are structure
        d = waypoints.shape[1]
        self.order = order
        self.derivatives = derivatives
        self.acceleration = acceleration

        # Port: r = [q; dq], or [q; dq; ddq] with the acceleration
        names = derivative_names(derivatives)
        r_names = derivative_names(2 if acceleration else 1)
        require_port_name(port, names)
        Source.__init__(self, len(r_names) * d, port=port)
        self.outputs[port].labels = axis_labels(r_names, d)

        # Ports: the position and each derivative on its own
        for j, name in enumerate(names):
            self.add_output_port(
                name,
                dim=d,
                function=partial(self.derivative, j),
                labels=axis_labels([name], d),
            )

        # Parameters: the times and the waypoints
        self.params = {"t": t, "waypoints": waypoints}

    def h(self, x, u, t=0, params=None):
        """The reference at ``t``: ``[q; dq]``, or ``[q; dq; ddq]`` with the acceleration, flat."""
        params = self.params if params is None else params
        xp = array_module(t, params["t"], params["waypoints"])

        t_k = xp.asarray(params["t"])
        q_k = xp.asarray(params["waypoints"])
        order = self.order
        r_derivatives = 2 if self.acceleration else 1

        # The coefficients through the waypoints, then the polynomials at t
        p = polynomial_coefficients(t_k, q_k, order)
        Q = polynomial_motion(p, t_k, t, r_derivatives)
        r = Q.reshape(-1)

        return r

    def derivative(self, j, x, u, t=0, params=None):
        """The derivative ``j`` of the position at ``t``, one entry per axis (``j = 0`` is the position)."""
        params = self.params if params is None else params
        xp = array_module(t, params["t"], params["waypoints"])

        t_k = xp.asarray(params["t"])
        q_k = xp.asarray(params["waypoints"])
        order = self.order

        p = polynomial_coefficients(t_k, q_k, order)
        Q = polynomial_motion(p, t_k, t, j)
        dj_q = Q[j]

        return dj_q

    def to_trajectory(self, n_samples=201, params=None):
        """
        The motion sampled from its first time to its last, as a :class:`Trajectory`.

        ``x = [q; dq]`` and ``u = ddq``, the state and the input of a double
        integrator on each axis, with the signals ``"jerk"`` and ``"snap"``, and
        ``"d5q"``, ``"d6q"``, … up to the block's ``derivatives``, at ``n_samples``
        equally spaced times. ``params`` is the block's tree (``None`` reads its
        own). A ``TrajectorySource`` replays the samples without solving for the
        coefficients at each evaluation.
        """
        params = self.params if params is None else params
        xp = array_module(params["t"], params["waypoints"])

        t_k = xp.asarray(params["t"])
        q_k = xp.asarray(params["waypoints"])
        order = self.order
        derivatives = max(self.derivatives, 4)

        t = xp.linspace(t_k[0], t_k[-1], n_samples)

        # The motion and its derivatives, the snap at least, shape (N, derivatives + 1, d)
        p = polynomial_coefficients(t_k, q_k, order)
        Q = polynomial_motion(p, t_k, t, derivatives)

        # x = [q; q̇], u = q̈
        x = xp.concatenate([Q[:, 0], Q[:, 1]], axis=1).T
        u = Q[:, 2].T
        names = derivative_names(derivatives)
        signals = {names[j]: Q[:, j].T for j in range(3, derivatives + 1)}

        return Trajectory(t=t, x=x, u=u, signals=signals)


# The polynomials


def polynomial_coefficients(t_k, waypoints, order):
    """
    Coefficients of the polynomials through the waypoints, at rest at both ends.

    On segment ``k`` the motion is ``q(t) = Σᵢ pᵢ sⁱ``, with
    ``s = (t − t_k) / T_k`` in ``[0, 1]`` and ``T_k = t_{k+1} − t_k``. The
    waypoints, the ends at rest and the continuity between segments are one square
    linear system ``A p = b``. Returns ``p``, shape ``(K, order + 1, d)``.
    """
    xp = array_module(t_k, waypoints)

    K = waypoints.shape[0] - 1
    d = waypoints.shape[1]
    n = order + 1
    m = n // 2
    T = t_k[1:] - t_k[:-1]

    # Row j of M(s): the derivative j of the monomials 1, s, …, s^order, at both ends
    M0 = monomial_derivatives(0.0, order, order)
    M1 = monomial_derivatives(1.0, order, order)
    j = xp.arange(1, order)

    # e_k ⊗ M: the rows M on the coefficients of segment k, zero on the others
    e = xp.eye(K)
    zeros = xp.zeros((m - 1, d))

    # The start and the end at rest: q = q_0 and q = q_K, their derivatives 1 … m − 1 zero
    A = [xp.kron(e[0], M0[:m]), xp.kron(e[K - 1], M1[:m])]
    b = [waypoints[:1], zeros, waypoints[-1:], zeros]

    # Between segments k − 1 and k
    for k in range(1, K):
        # Each segment meets the waypoint: q_{k−1}(1) = q_k(0) = the waypoint
        A.append(xp.kron(e[k - 1], M1[:1]))
        A.append(xp.kron(e[k], M0[:1]))
        b.append(waypoints[k : k + 1])
        b.append(waypoints[k : k + 1])

        # The derivatives 1 … 2m − 2 continue: q⁽ʲ⁾_{k−1}(1) − (T_{k−1} / T_k)ʲ q⁽ʲ⁾_k(0) = 0
        ratio = (T[k - 1] / T[k]) ** j
        A.append(xp.kron(e[k - 1], M1[1:]) - ratio[:, None] * xp.kron(e[k], M0[1:]))
        b.append(xp.zeros((order - 1, d)))

    # A p = b, one right-hand side per axis
    A = xp.concatenate(A)
    b = xp.concatenate(b)
    p = xp.linalg.solve(A, b)
    p = p.reshape(K, n, d)

    return p


def polynomial_motion(p, t_k, t, derivatives):
    """
    The motion and its first ``derivatives`` time derivatives at ``t``, held outside the waypoints.

    ``p`` holds the coefficients of :func:`polynomial_coefficients` on the times
    ``t_k``. Returns shape ``(derivatives + 1, d)`` at one time, and
    ``(N, derivatives + 1, d)`` at ``N`` times.
    """
    xp = array_module(p, t_k, t)
    t = xp.asarray(t)

    order = p.shape[1] - 1
    j = xp.arange(derivatives + 1)

    # The segment of t, and s = (t − t_k) / T_k, held at 0 before the start and 1 after the end
    k = xp.clip(xp.searchsorted(t_k, t, side="right") - 1, 0, p.shape[0] - 1)
    T = t_k[k + 1] - t_k[k]
    s = (t - t_k[k]) / T
    s = xp.where(t < t_k[0], 0.0, xp.where(t > t_k[-1], 1.0, s))

    # q⁽ʲ⁾(t) = Σᵢ i! / (i − j)! sⁱ⁻ʲ pᵢ / Tʲ
    M = monomial_derivatives(s, order, derivatives + 1)
    Q = (M @ p[k]) / T[..., None, None] ** j[:, None]

    # Outside the waypoints the reference is at rest: every derivative is zero
    moving = (t >= t_k[0]) & (t <= t_k[-1])
    Q = xp.where(moving[..., None, None] | (j[:, None] == 0), Q, 0.0)

    return Q


def monomial_derivatives(s, order, n_rows):
    """``M(s)``: row ``j`` holds the derivative ``j`` of the monomials ``1, s, …, s^order``."""
    xp = array_module(s)
    s = xp.asarray(s)[..., None]

    # i! / (i − j)!, zero for i < j, and the exponents i − j
    i = xp.arange(order + 1)
    j = xp.arange(n_rows)[:, None]
    C = xp.array(
        [[perm(i, j) for i in range(order + 1)] for j in range(n_rows)], dtype=float
    )
    i_minus_j = xp.maximum(i - j, 0)

    # 1, s, s², … as products, whose derivatives exist at s = 0
    factors = [xp.ones_like(s)] + [s] * order
    powers = xp.cumprod(xp.concatenate(factors, axis=-1), axis=-1)

    # M_ji = i! / (i − j)! sⁱ⁻ʲ
    M = C * powers[..., i_minus_j]

    return M


###############################################################################
# Internal machinery
###############################################################################


def derivative_names(derivatives):
    """The port of the position and of each derivative: ``q_d``, ``dq_d``, ``ddq_d``, ``jerk``, ``snap``, ``d5q``, …"""
    names = ["q_d", "dq_d", "ddq_d", "jerk", "snap"]
    names += [f"d{j}q" for j in range(5, derivatives + 1)]

    return names[: derivatives + 1]


def axis_labels(names, d):
    """Each name on ``d`` axes: ``q_d1``, ``q_d2``, ``dq_d1``, …"""
    return [f"{name}{i + 1}" for name in names for i in range(d)]


def require_waypoints(t, waypoints):
    """Refuse waypoints that are not one row per time, on at least two increasing times."""
    if waypoints.ndim != 2 or waypoints.shape[0] != t.size:
        raise ValueError(
            "waypoints must have one row per time, shape (len(t), d), got "
            f"{waypoints.shape} for {t.size} times"
        )
    if t.size < 2 or not np.all(np.diff(t) > 0.0):
        raise ValueError("t must hold at least two strictly increasing times")
    if not (np.all(np.isfinite(t)) and np.all(np.isfinite(waypoints))):
        raise ValueError("t and waypoints must be finite")


def require_odd_order(order):
    """Refuse an order that is not 3, 5, 7, …: each end takes half of the coefficients."""
    if not isinstance(order, (int, np.integer)) or order < 3 or order % 2 == 0:
        raise ValueError(f"order must be an odd number, 3 or more, got {order}")


def require_derivatives(derivatives):
    """Refuse a number of derivatives that is not 0, 1, 2, …"""
    if not isinstance(derivatives, (int, np.integer)) or derivatives < 0:
        raise ValueError(
            f"derivatives must be an integer, 0 or more, got {derivatives}"
        )


def require_port_name(port, names):
    """Refuse to name the stacked output as one of the derivatives' ports."""
    if port in names:
        raise ValueError(
            f"port {port!r} is a derivative's own port: {', '.join(names)}"
        )
