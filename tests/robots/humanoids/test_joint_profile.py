"""
Description
-----------
Tests JointProfile and write_profile_urdfs on a small, made-up robot: which joints
are locked, where locked links end up, detached subtrees, mesh paths and the
errors for profiles that do not fit the model.
"""

import tempfile
import unittest
from unittest import mock
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from pydrake.all import MultibodyPlant, Parser

from brom_drake.robots.humanoids import JointProfile, write_profile_urdfs

# A torso with two 2-joint arms; the right arm ends in a 1-finger gripper
TOY_URDF = """<?xml version="1.0"?>
<robot name="toy">
  <material name="grey"><color rgba="0.5 0.5 0.5 1"/></material>
  <link name="torso">
    <inertial><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
    <visual><geometry><mesh filename="meshes/torso.obj"/></geometry></visual>
  </link>
  {arm_left}
  {arm_right}
  <joint name="right_gripper_mount" type="fixed">
    <origin xyz="0.1 0 0" rpy="0 0 0.5"/>
    <parent link="right_link2"/>
    <child link="right_gripper_base"/>
  </joint>
  <link name="right_gripper_base">
    <inertial><mass value="0.1"/><inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/></inertial>
  </link>
  <joint name="right_finger_joint" type="prismatic">
    <parent link="right_gripper_base"/>
    <child link="right_finger"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.01" upper="0.02" effort="10" velocity="1"/>
  </joint>
  <link name="right_finger">
    <inertial><mass value="0.05"/><inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/></inertial>
  </link>
</robot>
"""

ARM = """
  <joint name="{side}_joint1" type="revolute">
    <origin xyz="0 {y} 0.3" rpy="0.1 0 0"/>
    <parent link="torso"/>
    <child link="{side}_link1"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2" upper="2" effort="10" velocity="1"/>
  </joint>
  <link name="{side}_link1">
    <inertial><mass value="0.5"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
  </link>
  <joint name="{side}_joint2" type="revolute">
    <origin xyz="0.2 0 0" rpy="0 0 0"/>
    <parent link="{side}_link1"/>
    <child link="{side}_link2"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="10" velocity="1"/>
  </joint>
  <link name="{side}_link2">
    <inertial><mass value="0.5"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
  </link>
"""


def write_toy_robot(folder: Path) -> Path:
    """Writes the toy robot (and an empty mesh) and returns its URDF's path."""
    (folder / "meshes").mkdir()
    (folder / "meshes" / "torso.obj").write_text("")
    path = folder / "toy.urdf"
    path.write_text(
        TOY_URDF.format(
            arm_left=ARM.format(side="left", y=0.2),
            arm_right=ARM.format(side="right", y=-0.2),
        )
    )
    return path


def load(urdf: Path):
    """A finalized plant with the URDF's model, with its root welded to the world."""
    plant = MultibodyPlant(0.0)
    model = Parser(plant).AddModels(str(urdf))[0]
    root = ET.parse(urdf).getroot().find("link").get("name")
    plant.WeldFrames(plant.world_frame(), plant.GetFrameByName(root, model))
    plant.Finalize()
    return plant, plant.CreateDefaultContext()


def set_position(plant, context, joint_name: str, value: float):
    """Sets one revolute or prismatic joint's position."""
    joint = plant.GetJointByName(joint_name)
    if joint.type_name() == "prismatic":
        joint.set_translation(context, value)
    else:
        joint.set_angle(context, value)


class JointProfileTest(unittest.TestCase):
    def setUp(self):
        self._folder = tempfile.TemporaryDirectory()
        self.folder = Path(self._folder.name)
        self.source = write_toy_robot(self.folder)
        self.output = self.folder / "out"

    def tearDown(self):
        self._folder.cleanup()

    def write(self, profile: JointProfile):
        return write_profile_urdfs(self.source, profile, output_dir=self.output)

    def test_inactive_joints_are_locked1(self):
        """Only the active joints are left free, in the URDF's order."""
        profile = JointProfile(
            name="right",
            active_joints=("right_joint2", "right_joint1"),
            detached_links=("right_gripper_base",),
        )
        models = self.write(profile)

        self.assertEqual(models.active_joints, ("right_joint1", "right_joint2"))
        self.assertEqual(models.locked_joints, {"left_joint1": 0.0, "left_joint2": 0.0})
        plant, _ = load(models.body_urdf)
        self.assertEqual(plant.num_positions(), 2)

    def test_locked_links_keep_their_poses1(self):
        """Every link is where it is in the full model with the joints at their nominal positions."""
        nominal = {"left_joint1": 0.7, "left_joint2": -0.4}
        profile = JointProfile(
            name="right", active_joints=("right_joint1",), nominal_positions=nominal
        )
        models = self.write(profile)
        q_right1 = 0.3

        full, full_context = load(self.source)
        for name, value in {
            **nominal,
            "right_joint1": q_right1,
            "right_finger_joint": 0.0,
        }.items():
            set_position(full, full_context, name, value)

        locked, locked_context = load(models.body_urdf)
        locked.GetJointByName("right_joint1").set_angle(locked_context, q_right1)

        for link in ("left_link1", "left_link2", "right_link2", "right_finger"):
            X_full = full.EvalBodyPoseInWorld(full_context, full.GetBodyByName(link))
            X_locked = locked.EvalBodyPoseInWorld(
                locked_context, locked.GetBodyByName(link)
            )
            np.testing.assert_allclose(
                X_locked.GetAsMatrix4(), X_full.GetAsMatrix4(), atol=1e-9, err_msg=link
            )

    def test_detached_subtree1(self):
        """A detached subtree gets its own URDF, and the body loses its links."""
        profile = JointProfile(
            name="right",
            active_joints=("right_joint1", "right_joint2"),
            detached_links=("right_gripper_base",),
        )
        models = self.write(profile)

        body_links = {
            link.get("name")
            for link in ET.parse(models.body_urdf).getroot().findall("link")
        }
        self.assertNotIn("right_gripper_base", body_links)
        self.assertNotIn("right_finger", body_links)

        gripper, _ = load(models.detached_urdfs["right_gripper_base"])
        self.assertEqual(gripper.num_positions(), 1)  # the finger is not locked

        parent, X_ParentGripper = models.attachments["right_gripper_base"]
        self.assertEqual(parent, "right_link2")
        np.testing.assert_allclose(X_ParentGripper.translation(), [0.1, 0.0, 0.0])

    def test_mesh_paths_are_absolute1(self):
        """Written URDFs point at the source model's meshes, with file:// URIs."""
        models = self.write(JointProfile(name="none", active_joints=()))
        mesh = ET.parse(models.body_urdf).getroot().find(".//mesh")
        self.assertEqual(
            mesh.get("filename"), (self.folder / "meshes/torso.obj").resolve().as_uri()
        )

    def test_default_output_directory1(self):
        """By default the URDFs go to a folder in the brom directory named after the profile."""
        profile = JointProfile(name="right", active_joints=("right_joint1",))
        with mock.patch.dict("os.environ", {"BROM_DIR": str(self.folder)}):
            models = write_profile_urdfs(self.source, profile)
        self.assertTrue(str(models.body_urdf).startswith(str(self.folder / "models")))
        self.assertIn("right_", models.body_urdf.parent.name)

    def test_bad_profiles1(self):
        """Profiles that do not fit the model are refused with a message that names the problem."""
        cases = {
            "unknown_joint": JointProfile(name="a", active_joints=("elbow",)),
            "detached_joint": JointProfile(
                name="b",
                active_joints=("right_finger_joint",),
                detached_links=("right_gripper_base",),
            ),
            "unknown_link": JointProfile(
                name="c", active_joints=(), detached_links=("hand",)
            ),
            "movable_mount": JointProfile(
                name="d", active_joints=(), detached_links=("right_link2",)
            ),
            "outside_limits": JointProfile(
                name="e", active_joints=(), nominal_positions={"left_joint2": 1.5}
            ),
        }
        for case, profile in cases.items():
            with self.subTest(case=case):
                with self.assertRaises(ValueError):
                    self.write(profile)

    def test_profile_checks_itself1(self):
        """A joint listed twice, or both active and held, is refused."""
        with self.assertRaises(ValueError):
            JointProfile(name="a", active_joints=("left_joint1", "left_joint1"))
        with self.assertRaises(ValueError):
            JointProfile(
                name="b",
                active_joints=("left_joint1",),
                nominal_positions={"left_joint1": 0.1},
            )


if __name__ == "__main__":
    unittest.main()
