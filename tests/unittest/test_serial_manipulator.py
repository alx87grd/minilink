"""Serial arms from their geometry: the chain, the recursive dynamics, and the Denavit-Hartenberg and URDF readers."""

from pathlib import Path

import numpy as np
import pytest

from minilink.core.backends import configure_jax
from minilink.core.kinematics import SE3, Ry
from minilink.dynamics import (
    SerialChain,
    SerialManipulator,
    dh_chain,
    dh_manipulator,
)
from minilink.dynamics.catalog.manipulators.ur5 import UR5Manipulator
from minilink.graphical.catalog import serial_arm_skin
from minilink.interfaces import load_urdf

PANDA = (
    Path(__file__).resolve().parents[2]
    / "examples/new_features/robots/panda_description/urdf/panda.urdf"
)


def ur5_from_table(a=None):
    """The UR5 block's own table and link data, read as a general arm."""
    p = UR5Manipulator().params

    return dh_manipulator(
        np.zeros(6),
        p["d"],
        p["a"] if a is None else a,
        p["alpha"],
        p["mass"],
        p["com"],
        p["inertia"],
        b=p["damping"],
    )


def mixed_arm():
    """A four-joint arm with two prismatic joints, skewed poses and rotor inertias."""
    rng = np.random.default_rng(0)
    chain = SerialChain(rng.normal(size=(5, 3)), rng.normal(size=(5, 3)), "RPRP")

    return SerialManipulator(
        chain,
        m=rng.uniform(1.0, 2.0, 4),
        c=rng.normal(size=(4, 3)),
        I=[np.diag(d) for d in rng.uniform(1.0, 2.0, (4, 3))],
        I_r=rng.uniform(0.1, 1.0, 4),
    )


# The chain and the dynamics


def test_the_ur5_table_gives_the_ur5_block():
    arm = ur5_from_table()
    block = UR5Manipulator()
    rng = np.random.default_rng(1)

    for _ in range(5):
        q, v, dv, u = rng.uniform(-2.0, 2.0, (4, 6))
        x = np.concatenate([q, v])
        for new, old in (
            (arm.forward_kinematics(q), block.forward_kinematics(q)),
            (arm.J(q), block.J(q)),
            (arm.H(q), block.H(q)),
            (arm.g(q), block.g(q)),
            (arm.inverse_dynamics(q, v, dv), block.inverse_dynamics(q, v, dv)),
            (arm.f(x, u), block.f(x, u)),
        ):
            np.testing.assert_allclose(new, old, rtol=1e-9, atol=1e-10)


def test_the_algorithms_agree_on_revolute_and_prismatic_joints():
    arm = mixed_arm()
    q, v, dv = np.random.default_rng(2).normal(size=(3, 4))

    tau = arm.H(q) @ dv + arm.C(q, v) @ v + arm.g(q)

    np.testing.assert_allclose(arm.rnea(q, v, dv), tau, atol=1e-10)
    np.testing.assert_allclose(arm.aba(q, v, tau), dv, atol=1e-10)


@pytest.mark.optional
@pytest.mark.jax
def test_the_matrices_are_the_lagrangian_ones():
    jax = pytest.importorskip("jax")
    jnp = pytest.importorskip("jax.numpy")
    configure_jax(enable_x64=True)
    arm = mixed_arm()
    q, v = jnp.asarray(np.random.default_rng(3).normal(size=(2, 4)))

    def potential(q):
        poses = arm.tf(arm.q2x(q, 0.0 * q), None)
        heights = [
            (poses[f"link{i + 1}"][:3, :3] @ arm.params["c"][i])[2]
            + poses[f"link{i + 1}"][2, 3]
            for i in range(4)
        ]
        return arm.params["g"] * jnp.dot(arm.params["m"], jnp.stack(heights))

    # J = ∂p/∂q, g = ∂V/∂q, Ḣ = C + Cᵀ, and C q̇ = Ḣ q̇ − ½ ∂(q̇ᵀ H q̇)/∂q
    C = arm.C(q, v)
    dH = jax.jvp(arm.H, (q,), (v,))[1]
    dT = jax.grad(lambda q: 0.5 * v @ arm.H(q) @ v)(q)

    np.testing.assert_allclose(
        arm.J(q), jax.jacobian(arm.forward_kinematics)(q), atol=1e-10
    )
    np.testing.assert_allclose(arm.g(q), jax.grad(potential)(q), atol=1e-9)
    np.testing.assert_allclose(C + C.T, dH, atol=1e-9)
    np.testing.assert_allclose(C @ v, dH @ v - dT, atol=1e-9)


@pytest.mark.optional
@pytest.mark.jax
def test_a_gradient_reaches_the_table_and_every_parameter():
    jax = pytest.importorskip("jax")
    jnp = pytest.importorskip("jax.numpy")
    configure_jax(enable_x64=True)
    arm = ur5_from_table()
    a = UR5Manipulator().params["a"]
    x, u = (
        jnp.asarray(np.random.default_rng(4).normal(size=12)),
        jnp.arange(6.0),
    )

    @jax.jit
    def accelerations(a_2):
        params = ur5_from_table(jnp.asarray(a).at[1].set(a_2)).params
        return jnp.sum(arm.f(x, u, 0.0, params)[6:8])

    eps = 1e-6
    slope = (accelerations(a[1] + eps) - accelerations(a[1] - eps)) / (2 * eps)
    np.testing.assert_allclose(jax.grad(accelerations)(a[1]), slope, rtol=1e-6)

    tree = jax.tree.map(jnp.asarray, dict(arm.params))
    gradient = jax.grad(lambda p: jnp.sum(arm.f(x, u, 0.0, p) ** 2))(tree)
    for leaf in jax.tree.leaves(gradient):
        assert np.all(np.isfinite(leaf))

    np.testing.assert_allclose(
        jax.jit(arm.f)(x, u), arm.f(np.asarray(x), np.asarray(u)), rtol=1e-9
    )


def test_the_chain_is_a_part_of_the_arm():
    chain = dh_chain([0.0, 0.0], [0.0, 0.0], [1.0, 1.0], [0.0, 0.0])
    arm = SerialManipulator(chain, [1.0, 1.0], np.zeros((2, 3)), [np.eye(3)] * 2)

    # One home for a length: the arm's tree and its chain
    arm.params["chain"]["p"][2, 0] = 0.5
    np.testing.assert_allclose(arm.forward_kinematics(np.zeros(2)), [1.5, 0.0, 0.0])
    np.testing.assert_allclose(arm.chain.params["p"][2, 0], 0.5)
    np.testing.assert_allclose(chain.params["p"][2, 0], 1.0)


@pytest.mark.parametrize(
    "build",
    [
        lambda: SerialChain(np.zeros((3, 3)), np.zeros((3, 3)), "R"),
        lambda: SerialChain(np.zeros((3, 3)), np.zeros((3, 3)), "RX"),
        lambda: SerialChain(np.zeros((3, 3)), np.zeros((2, 3))),
        lambda: SerialManipulator(
            SerialChain(np.zeros((2, 3)), np.zeros((2, 3))), [1.0], [0, 0, 0], np.eye(3)
        ),
    ],
)
def test_inconsistent_arms_are_refused(build):
    with pytest.raises(ValueError):
        build()


# URDF files


def test_a_public_urdf_gives_its_robot():
    arm = load_urdf(PANDA, tool="panda_hand_tcp")
    q = np.array([0.3, -0.6, 0.4, -2.0, 0.5, 1.8, -0.7])
    v = np.array([0.5, -0.4, 0.3, 0.6, -0.2, 0.7, -0.5])
    dv = np.array([1.0, 2.0, -1.0, 0.5, -2.0, 1.0, 3.0])

    # The reference: an independent rigid-body library on the same file, fingers welded
    p = [0.2512064114826766, 0.3750850857681544, 0.6070759845807077]
    tau = [
        -0.7339865863926249,
        -4.407147538828078,
        -8.77252520655798,
        19.931582792497846,
        0.8534100149508863,
        2.574305360692346,
        0.013448289190004025,
    ]
    np.testing.assert_allclose(arm.forward_kinematics(q), p, atol=1e-12)
    np.testing.assert_allclose(arm.rnea(q, v, dv), tau, atol=1e-10)

    # The file's limits, and a start within them
    assert arm.state.labels[0] == "panda_joint1"
    assert arm.state.upper[3] == -0.0698 and arm.x0[3] == -0.0698
    assert arm.inputs["u"].upper[0] == 87.0
    np.testing.assert_allclose(arm.params["b"], 0.003)


def test_a_urdf_arm_is_drawn_with_its_shapes():
    arm = load_urdf(PANDA, tool="panda_hand_tcp")

    geometry = arm.get_kinematic_geometry()
    poses = arm.tf(arm.x0, np.zeros(7))

    assert set(geometry) <= set(poses)
    assert type(geometry["link1"][0]).__name__ == "TriangleMesh"
    # The hand's mesh and the boxes of the welded fingers, on the last link
    assert len(geometry["link7"]) == 10


def test_a_table_arm_is_drawn_with_cylinders():
    arm = ur5_from_table()

    geometry = serial_arm_skin(arm)

    assert set(geometry) == {"base", *(f"link{i + 1}" for i in range(6)), "tool"}
    assert set(geometry) <= set(arm.tf(arm.x0, np.zeros(6)))


INERTIAL = (
    '<inertial><origin xyz="0 0 0.1" rpy="0.3 0 0"/><mass value="2"/>'
    '<inertia ixx="1" iyy="2" izz="2.5" ixy="0.1" ixz="0" iyz="0"/></inertial>'
)


def small_robot(tmp_path, joint_2='type="prismatic"', extra="", inertial=INERTIAL):
    """Two joints off the z axis, an extra link welded to the first one."""
    file = tmp_path / "small.urdf"
    file.write_text(
        f"""<robot name="small">
        <link name="base"/>
        <link name="arm">{INERTIAL}<visual><geometry><box size="1 2 3"/></geometry></visual></link>
        <link name="plate">{INERTIAL}</link>
        <link name="slide">{inertial}</link>
        <joint name="j1" type="continuous"><parent link="base"/><child link="arm"/>
          <origin xyz="0.1 0 0.2" rpy="0 0.4 0"/><axis xyz="0 -3 4"/></joint>
        <joint name="weld" type="fixed"><parent link="arm"/><child link="plate"/>
          <origin xyz="0.5 0 0" rpy="0 0 1"/></joint>
        <joint name="j2" {joint_2}><parent link="arm"/><child link="slide"/>
          <origin xyz="0 0.3 0"/><limit lower="0.1" upper="0.5" effort="9" velocity="1"/>
          {extra}</joint>
        </robot>"""
    )

    return file


def test_axes_off_z_and_welded_links_keep_the_motion(tmp_path):
    arm = load_urdf(small_robot(tmp_path), tool="slide")
    q = np.array([0.7, 0.25])

    # p = T₁ Rot(axis, q₁) ([0, 0.3, 0] + q₂ x), Rodrigues' formula on the unit axis
    w = np.array([0.0, -0.6, 0.8])
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    R = np.eye(3) + np.sin(q[0]) * K + (1 - np.cos(q[0])) * K @ K
    T = SE3(Ry(0.4), np.array([0.1, 0.0, 0.2])) @ SE3(R)
    p = (T @ np.array([q[1], 0.3, 0.0, 1.0]))[:3]

    assert arm.chain.joints == "RP"
    np.testing.assert_allclose(arm.forward_kinematics(q), p, atol=1e-12)
    np.testing.assert_allclose(arm.params["m"], [4.0, 2.0])

    # The weight of the welded pair and the slide, against the height of their centers
    def potential(q):
        poses = arm.tf(arm.q2x(q, 0.0 * q), None)
        r = [poses[f"link{i + 1}"] @ [*arm.params["c"][i], 1.0] for i in range(2)]
        return 9.81 * (4.0 * r[0][2] + 2.0 * r[1][2])

    eps = 1e-6
    slope = [
        (potential(q + eps * e) - potential(q - eps * e)) / (2 * eps) for e in np.eye(2)
    ]
    np.testing.assert_allclose(arm.g(q), slope, atol=1e-7)

    # The inertia of the welded pair about its center, its trace invariant to the frame:
    # Σ tr(I) + 2 Σ m |r|², the two centers 1/2 m apart
    np.testing.assert_allclose(np.trace(arm.params["I"][0]), 11.0 + 4.0 * 0.0625 * 2)

    # Limits and units by joint
    assert arm.state.upper[0] == np.inf and arm.state.upper[1] == 0.5
    assert arm.state.units == ["rad", "m", "rad/s", "m/s"]
    assert arm.x0[1] == 0.1


@pytest.mark.parametrize(
    ("robot", "tool", "message"),
    [
        ({"extra": '<mimic joint="j1"/>'}, "slide", "not supported"),
        ({"joint_2": 'type="floating"'}, "slide", "not supported"),
        ({"inertial": ""}, "slide", "no inertia"),
        ({"extra": '<axis xyz="0 0 0"/>'}, "slide", "zero <axis>"),
        ({}, "hand", "tool= a link"),
        ({}, "base", "no joint moves"),
    ],
)
def test_a_urdf_the_arm_cannot_hold_is_refused(tmp_path, robot, tool, message):
    with pytest.raises(ValueError, match=message):
        load_urdf(small_robot(tmp_path, **robot), tool=tool)


def test_the_default_inverse_kinematics_stays_within_the_files_limits():
    arm = load_urdf(PANDA, tool="panda_hand_tcp")
    arm.state.upper[6] = np.inf  # One joint without a limit keeps the others' own
    p = arm.forward_kinematics(np.array([0.3, -0.6, 0.4, -2.0, 0.5, 1.8, -0.7]))

    q = arm.inverse_kinematics(p)

    np.testing.assert_allclose(arm.forward_kinematics(q), p, atol=1e-6)
    assert np.all(q >= arm.state.lower[:7]) and np.all(q <= arm.state.upper[:7])


def test_the_arm_holds_its_own_float_arrays():
    m = np.array([1, 1])
    chain = dh_chain([0, 0], [0, 0], [1, 1], [0, 0])
    arm = SerialManipulator(chain, m, np.zeros((2, 3)), [np.eye(3)] * 2)

    arm.params["m"][0] = 2.5

    assert arm.params["m"][0] == 2.5 and m[0] == 1


def test_a_branched_robot_needs_its_tool_link():
    with pytest.raises(ValueError, match="tool="):
        load_urdf(PANDA)
