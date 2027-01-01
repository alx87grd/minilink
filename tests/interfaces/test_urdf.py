"""URDF files: what an arm reads from one, and what it refuses."""

from pathlib import Path

import numpy as np
import pytest

from minilink.interfaces import load_urdf

PANDA = (
    Path(__file__).resolve().parents[2]
    / "examples/new_features/robots/panda_description/urdf/panda.urdf"
)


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


def test_a_urdf_inertia_is_turned_by_its_origin(tmp_path):
    file = tmp_path / "arm.urdf"
    file.write_text(
        """<robot name="arm"><link name="base"/><link name="tip"><inertial>
        <origin rpy="1.5707963267948966 0 0"/><mass value="1"/>
        <inertia ixx="1" iyy="2" izz="3" ixy="0" ixz="0" iyz="0"/></inertial></link>
        <joint name="j" type="revolute"><parent link="base"/><child link="tip"/>
        <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1"/></joint></robot>"""
    )
    # A quarter turn about x puts the body's y axis on the joint's z axis: H = I_yy
    np.testing.assert_allclose(load_urdf(file).H(np.zeros(1)), [[2.0]], atol=1e-12)
