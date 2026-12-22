"""URDF robots: a robot file read as the :class:`~minilink.dynamics.SerialManipulator` from its base to one tool link."""

from __future__ import annotations

import xml.etree.ElementTree as ElementTree
from pathlib import Path

import numpy as np

from minilink.core.kinematics import SE3, Ry, Rz, inv
from minilink.dynamics.abstraction.serial_manipulator import (
    SerialChain,
    SerialManipulator,
    pose,
)

###############################################################################
# Public API
###############################################################################


def load_urdf(file, tip=None, g=9.81) -> SerialManipulator:
    """
    Read a URDF file as a serial arm, from the root link to the link ``tip``.

    Each moving joint of the path is a joint of the arm, its frame turned so that ``z``
    lies on the joint's ``axis``. Links welded by fixed joints are one body, and the
    joints of a side branch, a gripper's fingers for example, are welded at zero. The
    joint names, limits, efforts and dampings become the arm's labels, bounds and
    friction ``b``; Coulomb friction, mimic joints and floating bases are not read.
    The start ``x0`` is the position nearest zero within the limits, at rest.

    The arm is drawn with the file's visual shapes: boxes, cylinders, spheres and STL
    meshes. A link whose visual mesh has another format is drawn with its collision
    shapes, and with cylinders when these are not readable either.

    Parameters
    ----------
    file : str or Path
        The URDF file; its meshes are looked up beside it and in its parent folders.
    tip : str, optional
        The tool link. A robot whose branches hold different joints needs it.
    g : float, optional
        Gravity along ``−z`` of the root link [m/s²].
    """
    robot = Robot(file)
    tip = robot.tip_of(tip)
    root, path = robot.path_to(tip)

    # The moving joints split the path into bodies: each is the links welded to it, by
    # their pose in its frame, and ends on the pose of the next joint, or of the tool
    joints = []
    poses = []
    bodies = [{}]
    T = np.eye(4)
    robot.weld(root, T, path, bodies[-1])
    for joint in path:
        T = T @ origin_of(joint)
        if is_moving(joint):
            require_supported(joint)

            # The link frame, z on the joint's axis: the link's own frame in it is W⁻¹
            W = SE3(z_onto(axis_of(joint)))
            poses.append(T @ W)
            joints.append(joint)
            bodies.append({})
            T = inv(W)
        robot.weld(joint.find("child").get("link"), T, path, bodies[-1])
    poses.append(T)
    require_moving_joint(joints, tip)

    # The chain and its links
    chain = SerialChain(
        p=[T[:3, 3] for T in poses],
        rpy=[rpy_of(T[:3, :3]) for T in poses],
        joints="".join("P" if j.get("type") == "prismatic" else "R" for j in joints),
    )
    links = [lumped_body(robot, body) for body in bodies[1:]]
    m, c, I = (np.array(values) for values in zip(*links))
    require_mass_outward(m, joints)

    arm = SerialManipulator(
        chain, m, c, I, b=[number_of(j, "dynamics", "damping") for j in joints], g=g
    )
    arm.name = robot.name

    # Signal labels and bounds, then the start within them
    names = [joint.get("name") for joint in joints]
    q_lower, q_upper = np.array([position_limits_of(j) for j in joints]).T
    dq_max = np.array([number_of(j, "limit", "velocity", np.inf) for j in joints])
    u_max = np.array([number_of(j, "limit", "effort", np.inf) for j in joints])

    arm.state.labels = names + [f"d{name}" for name in names]
    arm.state.lower = np.concatenate([q_lower, -dq_max])
    arm.state.upper = np.concatenate([q_upper, dq_max])
    arm.outputs["y"].labels = list(arm.state.labels)
    arm.inputs["u"].labels = [f"tau_{name}" for name in names]
    arm.inputs["u"].lower = -u_max
    arm.inputs["u"].upper = u_max
    arm.x0 = arm.q2x(np.clip(np.zeros(chain.n), q_lower, q_upper), np.zeros(chain.n))

    # Graphics: the file's shapes, read on the first drawing
    arm.skin = UrdfSkin(robot, bodies)

    return arm


class UrdfSkin:
    """The look of a URDF arm: ``skin(plant)`` is its shapes by frame, ``base`` and ``link1`` … ``linkn``."""

    def __init__(self, robot, bodies):
        self.robot = robot
        self.bodies = bodies

    def __call__(self, plant):
        # Lazy import: the graphics load on first use, not with the reader
        from minilink.graphical.catalog.skins import serial_arm_skin

        # The cylinders of the chain, replaced wherever the file's shapes can be read
        geometry = serial_arm_skin(plant)
        for i, body in enumerate(self.bodies):
            shapes = []
            for name, T in body.items():
                shapes += self.robot.shapes_of(name, T)
            if shapes:
                geometry[f"link{i}" if i > 0 else "base"] = shapes

        return geometry


###############################################################################
# Internal machinery
###############################################################################


class Robot:
    """The links and joints of a URDF file, and the tree they form."""

    def __init__(self, file):
        self.file = Path(file)
        tree = ElementTree.parse(self.file).getroot()

        # The links and joints by name, a link's joint to its parent, and its joints outward
        self.name = tree.get("name", self.file.stem)
        self.links = {link.get("name"): link for link in tree.findall("link")}
        self.parent_joint = {}
        self.child_joints = {name: [] for name in self.links}
        for joint in tree.findall("joint"):
            self.parent_joint[joint.find("child").get("link")] = joint
            self.child_joints[joint.find("parent").get("link")].append(joint)

    def path_to(self, tip):
        """The root link, and the joints from it to ``tip``."""
        path = []
        link = tip
        while link in self.parent_joint:
            joint = self.parent_joint[link]
            path.insert(0, joint)
            link = joint.find("parent").get("link")

        return link, path

    def tip_of(self, tip):
        """The tool link: the one named, else the last link when every branch lies on one chain of moving joints."""
        if tip is not None:
            if tip not in self.links:
                raise ValueError(
                    f"no link {tip!r} in {self.file.name}; its links: {list(self.links)}"
                )
            return tip

        # The end of each branch, with the moving joints that lead to it
        ends = [name for name in self.links if not self.child_joints[name]]
        moving = {
            name: [joint for joint in self.path_to(name)[1] if is_moving(joint)]
            for name in ends
        }
        tip = max(
            ends, key=lambda name: (len(moving[name]), len(self.path_to(name)[1]))
        )
        if any(moving[name] != moving[tip][: len(moving[name])] for name in ends):
            raise ValueError(
                f"{self.file.name} branches: pass tip= the tool link, one of {list(self.links)}"
            )

        return tip

    def weld(self, link, T, path, body):
        """Add to ``body`` the link at pose ``T``, and every link outward of it that is not on ``path``."""
        body[link] = T
        for joint in self.child_joints[link]:
            if joint not in path:
                self.weld(
                    joint.find("child").get("link"), T @ origin_of(joint), path, body
                )

    def shapes_of(self, link, T):
        """The primitives of a link at pose ``T``: its visual shapes, else its collision shapes, else none."""
        for kind in ("visual", "collision"):
            elements = self.links[link].findall(kind)
            shapes = [
                self.shape_of(element.find("geometry")[0]) for element in elements
            ]
            if shapes and all(shape is not None for shape in shapes):
                for element, shape in zip(elements, shapes):
                    shape.local_transform = (
                        T @ origin_of(element) @ shape.local_transform
                    )
                return shapes

        return []

    def shape_of(self, geometry):
        """The primitive of a ``<geometry>`` entry, ``None`` for a mesh that is not a readable STL file."""
        # Lazy import: the graphics load on first use, not with the reader
        from minilink.graphical.catalog.shapes import Box, Rod, Sphere, link_pose_3d
        from minilink.graphical.meshes import TriangleMesh, load_stl

        color = "#c7c9cb"
        if geometry.tag == "box":
            return Box(*vector_of(geometry, "size"), color=color)
        if geometry.tag == "sphere":
            return Sphere(radius=float(geometry.get("radius")), color=color)
        if geometry.tag == "cylinder":
            length = float(geometry.get("length"))
            rod = Rod(length=length, radius=float(geometry.get("radius")), color=color)
            rod.local_transform = link_pose_3d(
                [0.0, 0.0, -length / 2], [0.0, 0.0, length / 2]
            )
            return rod
        if geometry.tag == "mesh":
            file = self.mesh_file(geometry.get("filename"))
            if file is not None and file.suffix.lower() == ".stl":
                scale = vector_of(geometry, "scale", (1.0, 1.0, 1.0))
                return TriangleMesh(*load_stl(file, scale=scale), color=color)

        return None

    def mesh_file(self, uri):
        """The file of a mesh URI, its longest ending found under a folder that holds the URDF, else ``None``."""
        parts = uri.split("://")[-1].strip("/").split("/")
        for i in range(len(parts)):
            for folder in self.file.resolve().parents:
                candidate = folder.joinpath(*parts[i:])
                if candidate.is_file():
                    return candidate

        return None


def is_moving(joint):
    """Whether a joint moves: every type but ``fixed``."""
    return joint.get("type") != "fixed"


def vector_of(element, key, default=(0.0, 0.0, 0.0)):
    """An attribute of numbers, or its default when the element or the attribute is absent."""
    if element is None or element.get(key) is None:
        return np.array(default)

    return np.array(element.get(key).split(), dtype=float)


def number_of(joint, tag, key, default=0.0):
    """A number of a joint's child element, or its default when either is absent."""
    element = joint.find(tag)
    if element is None or element.get(key) is None:
        return default

    return float(element.get(key))


def origin_of(element):
    """4×4 pose of an element's ``<origin>``, the identity when it has none."""
    origin = element.find("origin")

    T = pose(vector_of(origin, "xyz"), vector_of(origin, "rpy"))

    return T


def axis_of(joint):
    """The unit axis of a joint, ``x`` when the file gives none."""
    axis = vector_of(joint.find("axis"), "xyz", (1.0, 0.0, 0.0))

    return axis / np.linalg.norm(axis)


def position_limits_of(joint):
    """The position limits ``(lower, upper)`` of a joint, infinite on a continuous one."""
    if joint.get("type") == "continuous" or joint.find("limit") is None:
        return -np.inf, np.inf

    return number_of(joint, "limit", "lower"), number_of(joint, "limit", "upper")


def z_onto(axis):
    """The rotation that carries ``z`` onto a unit ``axis``, the identity for ``z`` itself."""
    # In spherical angles, axis = Rz(φ) Ry(θ) z
    phi = np.arctan2(axis[1], axis[0])
    theta = np.arctan2(np.hypot(axis[0], axis[1]), axis[2])
    R = Rz(phi) @ Ry(theta)

    return R


def rpy_of(R):
    """Roll, pitch and yaw of a rotation, ``R = Rz(yaw) Ry(pitch) Rx(roll)``; yaw is 0 at a pitch of ±90°."""
    yaw = np.arctan2(R[1, 0], R[0, 0])
    s = np.sin(yaw)
    c = np.cos(yaw)

    # Rz(yaw)ᵀ R = Ry(pitch) Rx(roll)
    pitch = np.arctan2(-R[2, 0], c * R[0, 0] + s * R[1, 0])
    roll = np.arctan2(s * R[0, 2] - c * R[1, 2], c * R[1, 1] - s * R[0, 1])
    rpy = np.array([roll, pitch, yaw])

    return rpy


def lumped_body(robot, body):
    """Mass, center of mass and inertia about it of the links welded in one body, in its frame."""
    masses = []
    centers = []
    inertias = []
    for name, T in body.items():
        inertial = robot.links[name].find("inertial")
        if inertial is None:
            continue
        T = T @ origin_of(inertial)
        R = T[:3, :3]

        entries = inertial.find("inertia")
        ixx, ixy, ixz, iyy, iyz, izz = (
            float(entries.get(key))
            for key in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")
        )
        I = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])

        masses.append(float(inertial.find("mass").get("value")))
        centers.append(T[:3, 3])
        inertias.append(R @ I @ R.T)

    m = float(np.sum(masses))
    c = np.zeros(3)
    I = np.zeros((3, 3))
    if m > 0.0:
        c = np.average(centers, axis=0, weights=masses)
    for m_i, c_i, I_i in zip(masses, centers, inertias):
        # The parallel-axis theorem: I = Σ Iᵢ + mᵢ (|r|² 𝟙 − r rᵀ), r = cᵢ − c
        r = c_i - c
        I = I + I_i + m_i * (r @ r * np.eye(3) - np.outer(r, r))

    return m, c, I


def require_supported(joint):
    """Refuse a joint of the path that is not one free revolute or prismatic joint."""
    kind = joint.get("type")
    if kind not in ("revolute", "continuous", "prismatic") or (
        joint.find("mimic") is not None
    ):
        raise ValueError(
            f"joint {joint.get('name')!r} ({kind}) is not supported on the arm: "
            "revolute, continuous and prismatic joints are, without a mimic"
        )


def require_moving_joint(joints, tip):
    """Refuse a tool link that no joint moves."""
    if not joints:
        raise ValueError(f"no joint moves the link {tip!r}: pass another tip=")


def require_mass_outward(m, joints):
    """Refuse a joint that carries no mass: its acceleration would be infinite."""
    for i, joint in enumerate(joints):
        if np.sum(m[i:]) <= 0.0:
            raise ValueError(
                f"the links outward of joint {joint.get('name')!r} have no mass in the "
                "file: give them an <inertial>, or pass a tip= before this joint"
            )
