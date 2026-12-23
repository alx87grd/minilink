"""Serial arms from their geometry: the chain ``T(q) = T₀ A(q₁) T₁ A(q₂) ⋯ A(qₙ) Tₙ`` and its rigid links."""

import copy

import numpy as np

from minilink.core.backends import array_module
from minilink.core.kinematics import SE3, Rx, Ry, Rz
from minilink.core.params import held_params, own_params
from minilink.dynamics.abstraction.manipulator import Manipulator
from minilink.graphical.catalog.skins import serial_arm_skin

###############################################################################
# Public API
###############################################################################


class SerialChain:
    """
    The geometry of a serial arm: ``n`` joints and the ``n + 1`` constant poses between them.

    Frame ``i`` is fixed on link ``i``, its ``z`` axis along joint ``i``. The joint
    moves it by ``A(q)``, a rotation about ``z`` or a slide along ``z``. ``T₀`` is the
    pose of the first joint in the base, ``T_i`` the pose of joint ``i + 1`` in link
    ``i``, and ``Tₙ`` the pose of the tool in the last link::

        T(q) = T₀ A(q₁) T₁ A(q₂) T₂ ⋯ A(qₙ) Tₙ

    Any ``p`` and ``rpy`` describe a valid arm, so both are free parameters.

    Parameters
    ----------
    p : array-like, shape (n + 1, 3)
        Position of each pose [m].
    rpy : array-like, shape (n + 1, 3)
        Roll, pitch and yaw of each pose [rad], ``R = Rz(yaw) Ry(pitch) Rx(roll)``.
    joints : str, optional
        One letter per joint, ``"R"`` revolute or ``"P"`` prismatic; all revolute by default.
    """

    params = own_params()

    def __init__(self, p, rpy, joints=None):
        xp = array_module(p, rpy)

        # Parameters: the poses
        self.params = {
            "p": xp.array(p, dtype=float),
            "rpy": xp.array(rpy, dtype=float),
        }

        # Structure: the joint types
        self.n = len(p) - 1
        self.joints = "R" * self.n if joints is None else joints
        require_joint_types(self.joints, self.n)
        require_shapes(self.params, {"p": (self.n + 1, 3), "rpy": (self.n + 1, 3)})

    def frames(self, q, params=None):
        """Poses in the base of the link frames ``1 … n`` and of the tool, shape ``(n + 1, 4, 4)``."""
        params = self.params if params is None else params
        xp = array_module(q)

        n = self.n
        joints = self.joints
        p = params["p"]
        rpy = params["rpy"]

        # T(q) = T₀ A(q₁) T₁ A(q₂) ⋯ A(qₙ) Tₙ, the frame of link i read after A(qᵢ)
        T = pose(p[0], rpy[0])
        frames = []
        for i in range(n):
            T = T @ joint_motion(joints[i], q[i])
            frames.append(T)
            T = T @ pose(p[i + 1], rpy[i + 1])
        frames.append(T)

        frames = xp.stack(frames)

        return frames

    def screws(self, frames):
        """
        Motion ``Sᵢ = [ω; v]`` of joint ``i`` at a unit rate, in base coordinates, shape ``(n, 6)``.

        ``ω`` is the angular velocity and ``v`` the velocity of the body point at the
        base origin; ``frames`` are the poses at ``q`` (:meth:`frames`).
        """
        xp = array_module(frames)

        n = self.n
        joints = self.joints

        S = []
        for i in range(n):
            z = frames[i, :3, 2]
            o = frames[i, :3, 3]

            # Revolute: S = [z; o × z], a rotation about the axis through o.
            # Prismatic: S = [0; z]
            if joints[i] == "R":
                S.append(xp.concatenate([z, xp.cross(o, z)]))
            else:
                S.append(xp.concatenate([xp.zeros(3), z]))

        S = xp.stack(S)

        return S


class SerialManipulator(Manipulator):
    """
    A serial arm of rigid links on a :class:`SerialChain`, gravity along ``−z`` of the base.

    The equations use spatial vectors in base coordinates: a motion is ``[ω; v]`` and a
    force ``[n; f]``, the velocity and the moment taken at the base origin. The
    accelerations come from the articulated-body algorithm, and the inverse dynamics from
    the recursive Newton-Euler algorithm.

    The links outward of a joint must together have some inertia about it, or its motor a
    rotor inertia, else no finite acceleration exists.

    Parameters
    ----------
    chain : SerialChain
        The geometry; its numbers are ``params["chain"]``.
    m : array-like, shape (n,)
        Mass of each link [kg].
    c : array-like, shape (n, 3)
        Center of mass of each link, in its link frame [m].
    I : array-like, shape (n, 3, 3)
        Inertia of each link about its center of mass, along the link frame's axes [kg m²].
    b : array-like, shape (n,), optional
        Viscous friction of each joint [N m s/rad, or N s/m]; zero by default.
    I_r : array-like, shape (n,), optional
        Rotor inertia of each motor seen at the joint, the gear ratio squared included
        [kg m², or kg]; zero by default.
    g : float, optional
        Gravity [m/s²].
    """

    params = held_params()

    def __init__(self, chain, m, c, I, b=None, I_r=None, g=9.81):
        n = chain.n
        super().__init__(dof=n, task_dim=3)
        xp = array_module(m, c, I, b, I_r)

        # Parameters: the chain, a part holding its own numbers, then the links
        self.chain = copy.deepcopy(chain)
        self.params.update(
            {
                "chain": self.chain.params,
                "m": xp.array(m, dtype=float),
                "c": xp.array(c, dtype=float),
                "I": xp.array(I, dtype=float),
                "b": xp.zeros(n) if b is None else xp.array(b, dtype=float),
                "I_r": xp.zeros(n) if I_r is None else xp.array(I_r, dtype=float),
                "g": g,
            }
        )
        require_shapes(
            self.params,
            {"m": (n,), "c": (n, 3), "I": (n, 3, 3), "b": (n,), "I_r": (n,)},
        )

        # Signal units: a prismatic joint slides [m] under a force [N]
        for i, joint in enumerate(self.chain.joints):
            if joint == "P":
                self.state.units[i] = "m"
                self.state.units[n + i] = "m/s"
                self.inputs["u"].units[i] = "N"
        self.outputs["y"].units = list(self.state.units)

        # Graphics: cylinders along the chain
        self.skin = serial_arm_skin

    def forward_kinematics(self, q, params=None):
        """Tool position in the base, ``p = f(q)``."""
        params = self.params if params is None else params

        frames = self.chain.frames(q, params["chain"])
        p = frames[-1, :3, 3]

        return p

    def J(self, q, params=None):
        """Jacobian of the tool position, ``ṗ = J(q) q̇``."""
        params = self.params if params is None else params
        xp = array_module(q)

        frames = self.chain.frames(q, params["chain"])
        S = self.chain.screws(frames)
        p = frames[-1, :3, 3]

        # Column i: the velocity v + ω × p that joint i gives to the point p
        J = (S[:, 3:] + xp.cross(S[:, :3], p)).T

        return J

    def H(self, q, params=None):
        """Inertia matrix, the sum of the links' ``JᵢᵀIᵢJᵢ``."""
        params = self.params if params is None else params
        xp = array_module(q)

        dof = self.dof
        I_r = params["I_r"]

        S, I = self.bodies(q, params)

        # H = Σᵢ Jᵢᵀ Iᵢ Jᵢ + I_r, where link i moves with the joints 1 … i only
        H = xp.eye(dof) * I_r
        for i in range(dof):
            J = S.T * (xp.arange(dof) <= i)
            H = H + J.T @ I[i] @ J

        return H

    def C(self, q, dq, params=None):
        """Coriolis matrix of the Christoffel symbols, for which ``Ḣ = C + Cᵀ``."""
        params = self.params if params is None else params
        xp = array_module(q, dq)

        dof = self.dof

        # The bias b(q̇) = C(q, q̇) q̇ + g(q), quadratic in q̇
        def bias(dq):
            return self.rnea(q, dq, xp.zeros(dof), params)

        # Column j is its polar form, C eⱼ = ½ [b(q̇ + eⱼ) − b(q̇) − b(eⱼ) + b(0)]
        b = bias(dq)
        b_0 = bias(xp.zeros(dof))
        columns = [0.5 * (bias(dq + e) - b - bias(e) + b_0) for e in xp.eye(dof)]

        C = xp.stack(columns, axis=1)

        return C

    def g(self, q, params=None):
        """Gravity torques, the inverse dynamics at rest."""
        params = self.params if params is None else params
        xp = array_module(q)

        zero = xp.zeros(self.dof)

        g = self.rnea(q, zero, zero, params)

        return g

    def d(self, q, dq, u=None, t=0.0, params=None):
        """Viscous friction of the joints."""
        params = self.params if params is None else params

        b = params["b"]

        d = b * dq

        return d

    def forward_dynamics(self, q, v, u, t=0.0, params=None):
        """Joint accelerations, by the articulated-body algorithm."""
        params = self.params if params is None else params

        tau = self.generalized_force(q, v, u, t, params)
        d = self.d(q, v, u, t, params)

        # H q̈ + C q̇ + g = τ − d
        tau_net = tau - d
        ddq = self.aba(q, v, tau_net, params)

        return ddq

    def inverse_dynamics(self, q, v, acceleration, u=None, t=0.0, params=None):
        """Joint torques of a motion, by the recursive Newton-Euler algorithm."""
        params = self.params if params is None else params

        d = self.d(q, v, u, t, params)
        tau_rnea = self.rnea(q, v, acceleration, params)

        # τ = H q̈ + C q̇ + g + d
        tau = tau_rnea + d

        return tau

    def tf(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x)

        dof = self.dof

        q, _ = self.x2q(x)
        frames = self.chain.frames(q, params["chain"])

        poses = {f"link{i + 1}": frames[i] for i in range(dof)}
        poses["base"] = xp.eye(4)
        poses["tool"] = frames[-1]

        return poses

    # The recursive algorithms

    def rnea(self, q, dq, ddq, params=None):
        """Recursive Newton-Euler algorithm: the torques ``H q̈ + C q̇ + g``."""
        params = self.params if params is None else params
        xp = array_module(q, dq, ddq)

        dof = self.dof
        I_r = params["I_r"]
        g = params["g"]

        S, I = self.bodies(q, params)

        # Outward: the motion of each link, then the force it needs. The base accelerates
        # upward at g, which stands for gravity on every link
        v = xp.zeros(6)
        a = xp.array([0.0, 0.0, 0.0, 0.0, 0.0, 1.0]) * g
        F = []
        for i in range(dof):
            # vᵢ = vᵢ₋₁ + Sᵢ q̇ᵢ and aᵢ = aᵢ₋₁ + Sᵢ q̈ᵢ + vᵢ × Sᵢ q̇ᵢ
            v = v + S[i] * dq[i]
            a = a + S[i] * ddq[i] + motion_cross(v) @ S[i] * dq[i]

            # Fᵢ = Iᵢ aᵢ + vᵢ ×* Iᵢ vᵢ, with v×* = −(v×)ᵀ
            F.append(I[i] @ a - motion_cross(v).T @ (I[i] @ v))

        # Inward: joint i carries the force of every link outward of it
        f = xp.zeros(6)
        tau = []
        for i in reversed(range(dof)):
            f = f + F[i]
            tau.append(S[i] @ f)

        tau = xp.stack(tau[::-1]) + I_r * ddq

        return tau

    def aba(self, q, dq, tau, params=None):
        """Articulated-body algorithm: ``q̈`` such that ``H q̈ + C q̇ + g = τ``, in ``O(n)``."""
        params = self.params if params is None else params
        xp = array_module(q, dq, tau)

        dof = self.dof
        I_r = params["I_r"]
        g = params["g"]

        S, I = self.bodies(q, params)

        # Outward: the velocity terms cᵢ = vᵢ × Sᵢ q̇ᵢ and pᵢ = vᵢ ×* Iᵢ vᵢ
        v = xp.zeros(6)
        c = []
        p = []
        for i in range(dof):
            v = v + S[i] * dq[i]
            c.append(motion_cross(v) @ S[i] * dq[i])
            p.append(-motion_cross(v).T @ (I[i] @ v))

        # Inward: Iᴬ and pᴬ, the articulated inertia and bias of the links from i outward,
        # then Iᵃ and pᵃ, what link i − 1 feels of them through the free joint
        I_a = xp.zeros((6, 6))
        p_a = xp.zeros(6)
        U = [None] * dof
        D = [None] * dof
        u = [None] * dof
        for i in reversed(range(dof)):
            I_A = I[i] + I_a
            p_A = p[i] + p_a

            # Uᵢ = Iᴬ Sᵢ, Dᵢ = Sᵢᵀ Uᵢ + I_r, and uᵢ = τᵢ − Sᵢᵀ pᴬ
            U[i] = I_A @ S[i]
            D[i] = S[i] @ U[i] + I_r[i]
            u[i] = tau[i] - S[i] @ p_A

            # Iᵃ = Iᴬ − Uᵢ Dᵢ⁻¹ Uᵢᵀ, and pᵃ = pᴬ + Iᵃ cᵢ + Uᵢ Dᵢ⁻¹ uᵢ
            I_a = I_A - xp.outer(U[i], U[i]) / D[i]
            p_a = p_A + I_a @ c[i] + U[i] * u[i] / D[i]

        # Outward: a′ = aᵢ₋₁ + cᵢ, q̈ᵢ = Dᵢ⁻¹ (uᵢ − Uᵢᵀ a′), and aᵢ = a′ + Sᵢ q̈ᵢ.
        # The base accelerates upward at g, which stands for gravity on every link
        a = xp.array([0.0, 0.0, 0.0, 0.0, 0.0, 1.0]) * g
        ddq = []
        for i in range(dof):
            a_c = a + c[i]
            ddq_i = (u[i] - U[i] @ a_c) / D[i]
            a = a_c + S[i] * ddq_i
            ddq.append(ddq_i)

        ddq = xp.stack(ddq)

        return ddq

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def param_parts(self) -> dict:
        """The part whose own numbers the tree holds: the chain."""
        return {"chain": self.chain}

    def bodies(self, q, params):
        """Joint screws ``(n, 6)`` and link spatial inertias ``(n, 6, 6)`` at ``q``, in base coordinates."""
        xp = array_module(q)

        dof = self.dof
        m = params["m"]
        c = params["c"]
        I = params["I"]

        frames = self.chain.frames(q, params["chain"])
        S = self.chain.screws(frames)

        inertias = []
        for i in range(dof):
            R = frames[i, :3, :3]
            o = frames[i, :3, 3]

            # The center of mass r = o + R c, and the inertia R I Rᵀ along the base's axes
            inertias.append(spatial_inertia(m[i], o + R @ c[i], R @ I[i] @ R.T))

        inertias = xp.stack(inertias)

        return S, inertias


def dh_chain(theta, d, a, alpha, joints=None):
    """
    The :class:`SerialChain` of a standard Denavit-Hartenberg table, ``n`` rows.

    Row ``i`` is ``Rz(θ) Tz(d) Tx(a) Rx(α)``; the joint variable adds to ``θ`` for a
    revolute joint and to ``d`` for a prismatic one, so ``theta`` and ``d`` are their
    values at ``q = 0``. The tool is the last frame of the table. The function
    traces under JAX arrays, so a gradient reaches the numbers of the table.

    Parameters
    ----------
    theta, d, a, alpha : array-like, shape (n,)
        The columns of the table [rad, m, m, rad].
    joints : str, optional
        One letter per joint, ``"R"`` or ``"P"``; all revolute by default.
    """
    xp = array_module(theta, d, a, alpha)

    theta = xp.asarray(theta)
    d = xp.asarray(d)
    a = xp.asarray(a)
    alpha = xp.asarray(alpha)
    zero = xp.zeros(len(a))

    # The joint's motion about or along z commutes with Rz(θ) Tz(d), so
    # T_i = [Rz(θ) Rx(α), (a cos θ, a sin θ, d)], and T₀ = 𝟙
    p = xp.stack([a * xp.cos(theta), a * xp.sin(theta), d], axis=1)
    rpy = xp.stack([alpha, zero, theta], axis=1)

    base = xp.zeros((1, 3))
    p = xp.concatenate([base, p])
    rpy = xp.concatenate([base, rpy])

    return SerialChain(p, rpy, joints)


def dh_manipulator(
    theta, d, a, alpha, m, c, I, b=None, I_r=None, g=9.81, joints=None
) -> SerialManipulator:
    """
    The :class:`SerialManipulator` of a Denavit-Hartenberg table and its link data.

    The table is read by :func:`dh_chain`. ``c`` and ``I`` are given as such tables
    publish them, in the frame of row ``i``, which sits at the far end of link ``i``.
    The other arguments are those of :class:`SerialManipulator`.
    """
    chain = dh_chain(theta, d, a, alpha, joints)
    xp = array_module(chain.params["p"], c, I)

    p = chain.params["p"]
    rpy = chain.params["rpy"]
    c = xp.asarray(c)
    I = xp.asarray(I)

    # From the frame of row i to the frame of link i: c ← p + R c and I ← R I Rᵀ
    c_link = []
    I_link = []
    for i in range(chain.n):
        R = pose(p[i + 1], rpy[i + 1])[:3, :3]
        c_link.append(p[i + 1] + R @ c[i])
        I_link.append(R @ I[i] @ R.T)

    c_link = xp.stack(c_link)
    I_link = xp.stack(I_link)

    return SerialManipulator(chain, m, c_link, I_link, b=b, I_r=I_r, g=g)


# Rigid-body algebra


def pose(p, rpy):
    """4×4 pose of position ``p`` and angles ``rpy``, ``R = Rz(yaw) Ry(pitch) Rx(roll)``."""
    roll = rpy[0]
    pitch = rpy[1]
    yaw = rpy[2]

    R = Rz(yaw) @ Ry(pitch) @ Rx(roll)
    T = SE3(R, p)

    return T


def skew(v):
    """The cross-product matrix ``[v]×`` of a 3-vector."""
    xp = array_module(v)

    v = xp.asarray(v)
    zero = xp.zeros_like(v[0])

    # fmt: off
    v_cross = xp.array([
        [ zero, -v[2],  v[1]],
        [ v[2],  zero, -v[0]],
        [-v[1],  v[0],  zero],
    ])
    # fmt: on

    return v_cross


def motion_cross(v):
    """The spatial motion cross-product matrix ``v×`` of a 6-vector ``[ω; v]``."""
    xp = array_module(v)

    v = xp.asarray(v)
    w = skew(v[:3])
    vlin = skew(v[3:])
    z = xp.zeros((3, 3))

    # v× = [[ω]× 0; [v]× [ω]×]
    top = xp.concatenate([w, z], axis=1)
    bottom = xp.concatenate([vlin, w], axis=1)
    v_cross = xp.concatenate([top, bottom], axis=0)

    return v_cross


def spatial_inertia(mass, com, inertia):
    """The 6×6 spatial inertia of a body from its mass, center of mass and COM inertia."""
    xp = array_module(com, inertia, mass)

    mass = xp.asarray(mass)
    com = xp.asarray(com)
    inertia = xp.asarray(inertia)
    c = skew(com)

    # I = [I_c + m [c]×ᵀ [c]×, m [c]×; m [c]×ᵀ, m 𝟙], about the frame's origin
    I_ang = inertia + mass * (c.T @ c)
    m_c = mass * c
    m_eye = mass * xp.eye(3)

    top = xp.concatenate([I_ang, m_c], axis=1)
    bottom = xp.concatenate([m_c.T, m_eye], axis=1)
    I = xp.concatenate([top, bottom], axis=0)

    return I


###############################################################################
# Internal machinery
###############################################################################


def joint_motion(joint, q):
    """4×4 motion ``A(q)`` of a joint: a rotation about ``z`` or a slide along ``z``."""
    xp = array_module(q)

    if joint == "R":
        A = SE3(Rz(q))
    else:
        A = SE3(xp.eye(3), xp.array([0.0, 0.0, 1.0]) * q)

    return A


def require_joint_types(joints, n):
    """Refuse joint types that are not one letter ``R`` or ``P`` per joint."""
    if len(joints) != n or set(joints) - {"R", "P"}:
        raise ValueError(
            f"joints takes one letter per joint, 'R' or 'P', {n} here "
            f"(one pose more than joints), got {joints!r}"
        )


def require_shapes(params, shapes):
    """Refuse an array whose shape is not the one its number of joints gives."""
    for key, shape in shapes.items():
        if np.shape(params[key]) != shape:
            raise ValueError(
                f"{key} must have shape {shape}, got {np.shape(params[key])}"
            )


if __name__ == "__main__":
    # A turning base, a shoulder and an elbow
    arm = dh_manipulator(
        theta=[0.0, 0.0, 0.0],
        d=[0.4, 0.0, 0.0],
        a=[0.0, 0.5, 0.3],
        alpha=[np.pi / 2, 0.0, 0.0],
        m=[4.0, 3.0, 1.0],
        c=[[0.0, -0.2, 0.0], [-0.25, 0.0, 0.0], [-0.15, 0.0, 0.0]],
        I=[np.diag([0.05, 0.01, 0.05]), 0.06 * np.eye(3), 0.01 * np.eye(3)],
        b=[0.5, 0.5, 0.5],
    )
    arm.x0 = np.array([0.0, 0.8, -0.5, 1.0, 0.0, 0.0])
    arm.compute_trajectory(tf=5.0)
    arm.animate(renderer="meshcat", is_3d=True)
