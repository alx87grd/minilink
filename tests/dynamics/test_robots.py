"""Mechanical systems, arms and their control laws."""

import unittest
from pathlib import Path

import numpy as np
import pytest

from minilink.control.modelbased import ComputedTorque, SlidingMode
from minilink.control.robotic import (
    JointImpedance,
    TaskImpedance,
    TaskKinematic,
    TaskKinematicNullspace,
)
from minilink.dynamics import (
    SerialChain,
    SerialManipulator,
    dh_manipulator,
)
from minilink.dynamics.abstraction.generalized_mechanical import (
    GeneralizedMechanicalSystem,
)
from minilink.dynamics.abstraction.manipulator import Manipulator
from minilink.dynamics.catalog.manipulators import UR5Manipulator
from minilink.dynamics.catalog.manipulators.arms import (
    FiveLinkManipulator,
    KinematicManipulator,
    TwoLinkManipulator,
)
from minilink.dynamics.catalog.pendulum.pendulum import Pendulum
from minilink.graphical.animation.primitives import Arrow, Sphere
from minilink.interfaces import load_urdf


class TestGeneralizedMechanicalSystem(unittest.TestCase):
    def test_default_dynamics_are_double_integrator_chain(self):
        sys = GeneralizedMechanicalSystem(dof=2)
        x = np.array([0.1, -0.2, 0.3, 0.4])
        u = np.array([1.0, -2.0])
        dx = sys.f(x, u)
        np.testing.assert_allclose(dx, np.array([0.3, 0.4, 1.0, -2.0]))


class TestManipulator(unittest.TestCase):
    def test_default_kinematics_ports_are_zero(self):
        sys = Manipulator(dof=2, task_dim=2)
        x = np.array([0.2, -0.1, 0.0, 0.0])
        u = np.zeros(sys.m)
        p = sys.h_p(x, u)
        pdot = sys.h_pdot(x, u)
        np.testing.assert_allclose(p, np.zeros(2))
        np.testing.assert_allclose(pdot, np.zeros(2))


class TestRoboticWrappers(unittest.TestCase):
    def test_model_joint_impedance_gravity_at_setpoint(self):
        arm = TwoLinkManipulator()
        ctl = JointImpedance(arm, gravity_comp=True)
        q = np.array([0.8, -0.5])
        r = q.copy()
        u = ctl.ctl_with_gravity(None, np.concatenate([r, q, np.zeros(2)]))
        np.testing.assert_allclose(u, arm.g(q))
        self.assertIs(
            ctl.outputs["u"].compute.__func__, JointImpedance.ctl_with_gravity
        )

    def test_model_joint_impedance_custom_gravity_hook(self):
        arm = TwoLinkManipulator()
        ctl = JointImpedance(
            arm, gravity_comp=True, gravity=lambda q: np.array([1.0, 2.0])
        )
        q = np.array([0.2, 0.3])
        u = ctl.ctl_with_gravity(None, np.concatenate([q, q, np.zeros(2)]))
        np.testing.assert_allclose(u, [1.0, 2.0])

    def test_task_impedance_gravity_feedforward(self):
        arm = TwoLinkManipulator()
        ctl = TaskImpedance(arm, gravity_comp=True)
        q = np.array([0.8, -0.5])
        p_d = arm.forward_kinematics(q)
        u = ctl.ctl_with_gravity(None, np.concatenate([p_d, q, np.zeros(2)]))
        np.testing.assert_allclose(u, arm.g(q))
        self.assertIs(ctl.outputs["u"].compute.__func__, TaskImpedance.ctl_with_gravity)

    def test_task_impedance_force_arrow_off_by_default(self):
        arm = TwoLinkManipulator()
        ctl = TaskImpedance(arm)
        q = np.array([0.2, -0.1])
        p_d = arm.forward_kinematics(np.zeros(2))
        u = np.concatenate([p_d, q, np.zeros(2)])
        self.assertEqual(ctl.tf(None, u), {})
        self.assertEqual(ctl.get_dynamic_geometry(None, u), {})

    def test_task_impedance_force_arrow_matches_task_wrench(self):
        arm = TwoLinkManipulator()
        ctl = TaskImpedance(
            arm, gravity_comp=True, show_task_force=True, task_force_scale=0.02
        )
        q = np.array([0.4, -0.2])
        dq = np.array([0.1, -0.05])
        p_d = arm.forward_kinematics(np.zeros(2))
        u = np.concatenate([p_d, q, dq])

        p = arm.forward_kinematics(q)
        J = arm.J(q)
        pdot = J @ dq
        f_task = ctl.params["Kp"] * (p_d - p) - ctl.params["Kd"] * pdot
        tau = ctl.ctl_with_gravity(None, u)
        np.testing.assert_allclose(tau, J.T @ f_task + arm.g(q))

        frames = ctl.tf(None, u)
        np.testing.assert_allclose(frames["task_force"][:2, 3], p)
        np.testing.assert_allclose(frames["task_force"][2, 3], 0.0)
        np.testing.assert_allclose(frames["task_target"][:2, 3], p_d)
        geom = ctl.get_dynamic_geometry(None, u)
        self.assertIsInstance(geom["task_target"][0], Sphere)
        self.assertEqual(geom["task_target"][0].radius, ctl.task_target_radius)
        arrow = geom["task_force"][0]
        self.assertIsInstance(arrow, Arrow)
        np.testing.assert_allclose(arrow.vector, f_task)
        self.assertEqual(arrow.scale, 0.02)
        # Gravity must not appear in the visualized task force.
        self.assertFalse(np.allclose(arrow.vector, tau))

    def test_ur5_tool_force_arrow_on_f_port(self):
        arm = UR5Manipulator()
        q = np.array([0.0, -1.0, 1.2, -1.4, 0.0, 0.0])
        x = arm.q2x(q, np.zeros(6))
        frames = arm.tf(x, np.zeros(6))
        np.testing.assert_allclose(frames["force"][:3, 3], arm.forward_kinematics(q))
        np.testing.assert_allclose(frames["force"][:3, :3], np.eye(3))
        self.assertEqual(arm.get_dynamic_geometry(x, np.zeros(6)), {})

        arm.add_input_port("f", dim=3, nominal_value=np.zeros(3))
        f = np.array([1.0, -2.0, 4.0])
        u = np.concatenate([np.zeros(6), f])
        arrow = arm.get_dynamic_geometry(x, u)["force"][0]
        self.assertIsInstance(arrow, Arrow)
        np.testing.assert_allclose(arrow.vector, f)
        self.assertEqual(arrow.scale, arm.force_arrow_scale)
        self.assertEqual(
            arm.get_dynamic_geometry(x, np.concatenate([np.zeros(6), np.zeros(3)])),
            {},
        )

    def test_neural_setpoint_ball_on_joint_reference(self):
        from minilink.control.neural import NeuralPolicy

        arm = TwoLinkManipulator()
        inner = JointImpedance(arm) @ arm
        inner.inputs["r"].lower = -np.ones(2)
        inner.inputs["r"].upper = np.ones(2)
        x = inner.x0
        ctl = NeuralPolicy(inner, hidden=(4,), seed=0)
        self.assertEqual(ctl.tf(None, x), {})
        self.assertEqual(ctl.get_dynamic_geometry(None, x), {})

        ctl.show_setpoint = True
        r = ctl.action(x)
        p = arm.forward_kinematics(r)
        frames = ctl.tf(None, x)
        np.testing.assert_allclose(frames["setpoint"][:2, 3], p)
        geom = ctl.get_dynamic_geometry(None, x)
        self.assertIsInstance(geom["setpoint"][0], Sphere)
        self.assertEqual(geom["setpoint"][0].radius, ctl.setpoint_radius)
        self.assertNotIn("task", frames)

        p_star = np.array([0.5, 0.4])
        ctl.task_target = p_star
        frames = ctl.tf(None, x)
        np.testing.assert_allclose(frames["task"][:2, 3], p_star)
        geom = ctl.get_dynamic_geometry(None, x)
        self.assertEqual(geom["task"][0].color, "gold")

    def test_task_kinematic_law(self):
        arm = KinematicManipulator.from_manipulator(TwoLinkManipulator())
        ctl = TaskKinematic(arm, Kp=[1.0, 1.0])
        q = np.array([0.2, -0.1])
        p_d = np.array([0.5, 0.5])
        dq = ctl.ctl(None, np.concatenate([p_d, q]))
        p = arm.forward_kinematics(q)
        J = arm.J(q)
        expected = np.linalg.solve(J, p_d - p)
        np.testing.assert_allclose(dq, expected)

    def test_task_kinematic_nullspace_projection(self):
        arm = KinematicManipulator.from_manipulator(FiveLinkManipulator())
        ctl = TaskKinematicNullspace(arm, Kp=[1.0, 1.0], K_null=[10.0] * 5)
        q = np.array([0.1, 0.1, 0.1, 0.1, 0.1])
        p_d = np.array([1.0, 1.0])
        q_null = np.array([-1.0] * 5)
        dq = ctl.ctl(None, np.concatenate([p_d, q_null, q]))
        J = arm.J(q)
        J_pinv = np.linalg.pinv(J)
        null_proj = np.eye(5) - J_pinv @ J
        q_e = q_null - q
        dq_null_only = null_proj @ (ctl.params["K_null"] * q_e)
        np.testing.assert_allclose(J @ dq_null_only, np.zeros(2), atol=1e-10)
        dq_task = J_pinv @ (ctl.params["Kp"] * (p_d - arm.forward_kinematics(q)))
        np.testing.assert_allclose(dq, dq_task + dq_null_only)


class TestInverseKinematics(unittest.TestCase):
    def test_two_link_roundtrip(self):
        arm = TwoLinkManipulator()
        q_true = np.array([0.5, -0.3])
        p = arm.forward_kinematics(q_true)
        q = arm.inverse_kinematics(p, q_true + 0.05)
        np.testing.assert_allclose(arm.forward_kinematics(q), p, atol=1e-08)


class TestModelBasedControllers(unittest.TestCase):
    def test_the_law_adds_the_reference_acceleration(self):
        plant = TwoLinkManipulator()
        q_d, dq_d, ddq_d = np.array([[0.4, -0.2], [0.3, 0.1], [2.0, -1.5]])
        q, dq = np.array([[0.1, 0.2], [-0.3, 0.5]])

        # q̈ = q̈_d + Kp e + Kd ė, on the plant's own equation of motion
        ctl = ComputedTorque(plant, acceleration=True, Kp=30.0, Kd=6.0)
        tau = ctl.ctl(None, np.concatenate([q_d, dq_d, ddq_d, q, dq]))
        ddq = plant.f(np.concatenate([q, dq]), tau)[2:]
        np.testing.assert_allclose(ddq, ddq_d + 30.0 * (q_d - q) + 6.0 * (dq_d - dq))

        # τ gains H(q) q̈_d on the sliding surface's law
        without = SlidingMode(plant).ctl(None, np.concatenate([q_d, dq_d, q, dq]))
        smc = SlidingMode(plant, acceleration=True)
        tau = smc.ctl(None, np.concatenate([q_d, dq_d, ddq_d, q, dq]))
        np.testing.assert_allclose(tau - without, plant.H(q) @ ddq_d)

    def test_the_acceleration_needs_a_tracking_reference(self):
        for law in (ComputedTorque, SlidingMode):
            with self.assertRaisesRegex(ValueError, "tracking_ref=True"):
                law(Pendulum(), tracking_ref=False, acceleration=True)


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


def test_a_urdf_arm_is_drawn_with_its_shapes():
    arm = load_urdf(PANDA, tool="panda_hand_tcp")

    geometry = arm.get_kinematic_geometry()
    poses = arm.tf(arm.x0, np.zeros(7))

    assert set(geometry) <= set(poses)
    assert type(geometry["link1"][0]).__name__ == "TriangleMesh"
    # The hand's mesh and the boxes of the welded fingers, on the last link
    assert len(geometry["link7"]) == 10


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
