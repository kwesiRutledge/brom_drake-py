"""
Description
-----------
Tests JointProfile and write_profile_urdfs on a small, made-up robot: which joints
are locked, where locked links end up, detached subtrees, mesh paths and the
errors for profiles that do not fit the model.
"""

import copy
import pickle
import tempfile
import unittest
from unittest import mock
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from pydrake.all import (
    AddMultibodyPlantSceneGraph,
    DiagramBuilder,
    MultibodyPlant,
    Parser,
)

from brom_drake.file_manipulation.urdf import DrakeReadyURDFConverter

from brom_drake.robots.humanoids import JointProfile, write_profile_urdfs

# A torso with two 2-joint arms; the right arm ends in a 1-finger gripper
TOY_URDF = """<?xml version="1.0"?>
<robot name="toy" xmlns:drake="http://drake.mit.edu">
  <material name="grey"><color rgba="0.5 0.5 0.5 1"/></material>
  <link name="torso">
    <inertial><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
    <visual><geometry><mesh filename="meshes/torso.obj"/></geometry></visual>
    <collision><geometry><box size="0.05 0.05 0.05"/></geometry></collision>
  </link>
  {arm_left}
  {arm_right}
  <joint name="neck_joint" type="continuous">
    <parent link="torso"/>
    <child link="head"/>
  </joint>
  <link name="head">
    <inertial><mass value="0.2"/><inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/></inertial>
    <collision><geometry><box size="0.05 0.05 0.05"/></geometry></collision>
  </link>
  <transmission name="neck_transmission">
    <type>transmission_interface/SimpleTransmission</type>
    <joint name="neck_joint"><hardwareInterface>EffortJointInterface</hardwareInterface></joint>
    <actuator name="neck_motor"><mechanicalReduction>1</mechanicalReduction><drake:rotor_inertia value="0.5"/></actuator>
  </transmission>
  <gazebo reference="torso"><material>Gazebo/Grey</material></gazebo>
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
    <collision><geometry><box size="0.05 0.05 0.05"/></geometry></collision>
  </link>
  <link name="right_finger_tip">
    <inertial><mass value="0.01"/><inertia ixx="0.0001" ixy="0" ixz="0" iyy="0.0001" iyz="0" izz="0.0001"/></inertial>
    <collision><geometry><box size="0.05 0.05 0.05"/></geometry></collision>
  </link>
  <joint name="right_tip_mount" type="fixed">
    <origin xyz="0 0.03 0"/>
    <parent link="right_finger"/>
    <child link="right_finger_tip"/>
  </joint>
  <frame name="tool" link="right_finger" xyz="0 0 0.01" rpy="0 0 0"/>
  <drake:collision_filter_group name="no_self_contact">
    <drake:member link="torso"/>
    <drake:member link="head"/>
    <drake:member link="right_finger"/>
    <drake:member link="right_finger_tip"/>
    <drake:ignored_collision_filter_group name="no_self_contact"/>
  </drake:collision_filter_group>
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


#: A small mesh, so the toy's visual loads with a SceneGraph
TETRAHEDRON_OBJ = (
    "v 0 0 0\nv 0.1 0 0\nv 0 0.1 0\nv 0 0 0.1\n" "f 1 2 3\nf 1 2 4\nf 1 3 4\nf 2 3 4\n"
)


def write_toy_robot(folder: Path) -> Path:
    """Writes the toy robot (and an empty mesh) and returns its URDF's path."""
    (folder / "meshes").mkdir()
    (folder / "meshes" / "torso.obj").write_text(TETRAHEDRON_OBJ)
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
        """Only the active joints are left free, listed in Drake's order."""
        profile = JointProfile(
            name="right",
            active_joints=("right_joint2", "right_joint1"),
            detached_links=("right_gripper_base",),
        )
        models = self.write(profile)

        self.assertEqual(models.active_joints, ("right_joint1", "right_joint2"))
        self.assertEqual(
            models.locked_joints,
            {"left_joint1": 0.0, "left_joint2": 0.0, "neck_joint": 0.0},
        )
        plant, _ = load(models.body_urdf)
        self.assertEqual(plant.num_positions(), 2)

    def test_locked_links_keep_their_poses1(self):
        """Every link is where it is in the full model with the joints at their nominal positions."""
        # Revolute, continuous (with no origin or axis) and prismatic joints
        nominal = {
            "left_joint1": 0.7,
            "left_joint2": -0.4,
            "neck_joint": 2.5,
            "right_finger_joint": 0.015,
        }
        profile = JointProfile(
            name="right", active_joints=("right_joint1",), nominal_positions=nominal
        )
        models = self.write(profile)
        q_right1 = 0.3

        full, full_context = load(self.source)
        for name, value in {**nominal, "right_joint1": q_right1}.items():
            set_position(full, full_context, name, value)

        locked, locked_context = load(models.body_urdf)
        locked.GetJointByName("right_joint1").set_angle(locked_context, q_right1)

        for link in ("left_link1", "left_link2", "right_link2", "right_finger", "head"):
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
            mesh.get("filename"),
            "file://" + (self.folder / "meshes/torso.obj").resolve().as_posix(),
        )

    def test_default_output_directory1(self):
        """By default the URDFs go to a folder in the brom directory named after the profile."""
        profile = JointProfile(name="right", active_joints=("right_joint1",))
        with mock.patch.dict("os.environ", {"BROM_DIR": str(self.folder)}):
            models = write_profile_urdfs(self.source, profile)
        self.assertTrue(str(models.body_urdf).startswith(str(self.folder / "models")))
        self.assertIn("right_", models.body_urdf.parent.name)

        with mock.patch.dict("os.environ", {"BROM_DIR": str(self.folder)}):
            same = write_profile_urdfs(self.source, profile)
            other_profile = write_profile_urdfs(
                self.source,
                JointProfile(
                    name="right",
                    active_joints=("right_joint1",),
                    nominal_positions={"left_joint1": 0.2},
                ),
            )
            self.source.write_text(self.source.read_text() + "<!-- changed -->")
            other_source = write_profile_urdfs(self.source, profile)
        self.assertEqual(same.body_urdf, models.body_urdf)
        self.assertNotEqual(other_profile.body_urdf.parent, models.body_urdf.parent)
        self.assertNotEqual(other_source.body_urdf.parent, models.body_urdf.parent)
        # The file names carry the hash too (the converter names its folder after them)
        self.assertNotEqual(other_profile.body_urdf.name, models.body_urdf.name)

    def test_detached_subtree_rewelds_in_place1(self):
        """Welding the detached subtree where `attachments` says puts it where the full model has it."""
        nominal = {"left_joint1": 0.3}
        profile = JointProfile(
            name="right",
            active_joints=("right_joint1", "right_joint2"),
            nominal_positions=nominal,
            detached_links=("right_gripper_base",),
        )
        models = self.write(profile)
        parent, X_ParentGripper = models.attachments["right_gripper_base"]

        plant = MultibodyPlant(0.0)
        body = Parser(plant).AddModels(str(models.body_urdf))[0]
        gripper = Parser(plant).AddModels(
            str(models.detached_urdfs["right_gripper_base"])
        )[0]
        plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("torso", body))
        plant.WeldFrames(
            plant.GetFrameByName(parent, body),
            plant.GetFrameByName("right_gripper_base", gripper),
            X_ParentGripper,
        )
        plant.Finalize()
        context = plant.CreateDefaultContext()
        plant.GetJointByName("right_joint1").set_angle(context, 0.4)
        plant.GetJointByName("right_joint2").set_angle(context, -0.2)

        full, full_context = load(self.source)
        for name, value in {
            **nominal,
            "right_joint1": 0.4,
            "right_joint2": -0.2,
        }.items():
            set_position(full, full_context, name, value)

        X_full = full.EvalBodyPoseInWorld(
            full_context, full.GetBodyByName("right_finger")
        )
        X_parts = plant.EvalBodyPoseInWorld(
            context, plant.GetBodyByName("right_finger")
        )
        np.testing.assert_allclose(
            X_parts.GetAsMatrix4(), X_full.GetAsMatrix4(), atol=1e-9
        )

    def test_active_joints_in_drake_order1(self):
        """`active_joints` is in the order of the joints' positions in Drake, even when the URDF lists them in another order."""
        # List the joints breadth first: left_joint1, right_joint1, left_joint2, ...
        root = ET.parse(self.source).getroot()
        joints = {joint.get("name"): joint for joint in root.findall("joint")}
        for joint in joints.values():
            root.remove(joint)
        for name in (
            "left_joint1",
            "right_joint1",
            "neck_joint",
            "left_joint2",
            "right_joint2",
            "right_gripper_mount",
            "right_finger_joint",
        ):
            root.append(joints[name])
        shuffled = self.folder / "shuffled.urdf"
        ET.ElementTree(root).write(shuffled)

        profile = JointProfile(
            name="arms",
            active_joints=(
                "right_joint2",
                "left_joint2",
                "right_joint1",
                "left_joint1",
            ),
        )
        models = write_profile_urdfs(shuffled, profile, output_dir=self.output)
        plant, _ = load(models.body_urdf)
        drake_order = sorted(
            (
                plant.get_joint(index)
                for index in plant.GetJointIndices()
                if plant.get_joint(index).num_positions() == 1
            ),
            key=lambda joint: joint.position_start(),
        )
        self.assertEqual(models.active_joints, tuple(j.name() for j in drake_order))

    def test_other_elements1(self):
        """Transmissions of locked joints are left out; other elements are kept."""
        locked = self.write(JointProfile(name="locked", active_joints=()))
        free = self.write(JointProfile(name="free", active_joints=("neck_joint",)))
        for models, has_transmission in ((locked, False), (free, True)):
            body = ET.parse(models.body_urdf).getroot()
            self.assertEqual(body.find("transmission") is not None, has_transmission)
            self.assertIsNotNone(body.find("gazebo"))

    def test_folder_with_a_space1(self):
        """A model in a folder whose name has a space converts and loads."""
        spaced = self.folder / "with space"
        spaced.mkdir()
        (spaced / "meshes").mkdir()
        (spaced / "meshes" / "torso.obj").write_text(TETRAHEDRON_OBJ)
        source = spaced / "toy.urdf"
        source.write_text(self.source.read_text())
        profile = JointProfile(name="none", active_joints=())
        models = write_profile_urdfs(source, profile, output_dir=spaced / "out")
        with mock.patch.dict("os.environ", {"BROM_DIR": str(self.folder / "brom")}):
            converted = DrakeReadyURDFConverter(str(models.body_urdf)).convert_urdf()
        plant = MultibodyPlant(0.0)
        Parser(plant).AddModels(str(converted))
        plant.Finalize()
        self.assertEqual(plant.num_positions(), 7)  # the free torso

    def test_drake_elements_survive1(self):
        """drake: elements keep working: the collision filter and the rotor inertia."""
        profile = JointProfile(name="neck", active_joints=("neck_joint",))
        models = self.write(profile)

        builder = DiagramBuilder()
        plant, scene_graph = AddMultibodyPlantSceneGraph(builder, 0.0)
        model = Parser(plant).AddModels(str(models.body_urdf))[0]
        plant.Finalize()
        inspector = scene_graph.model_inspector()
        # Not neighbors, so only the group filters them
        head, finger = (
            plant.GetCollisionGeometriesForBody(plant.GetBodyByName(link))[0]
            for link in ("head", "right_finger")
        )
        self.assertTrue(inspector.CollisionFiltered(head, finger))
        actuator = plant.get_joint_actuator(plant.GetJointActuatorIndices(model)[0])
        self.assertEqual(actuator.default_rotor_inertia(), 0.5)

    def test_elements_follow_their_links1(self):
        """A frame on a detached link moves with it; each model keeps its own filter-group members."""
        profile = JointProfile(
            name="right",
            active_joints=("right_joint1",),
            detached_links=("right_gripper_base",),
        )
        models = self.write(profile)
        body = ET.parse(models.body_urdf).getroot()
        gripper = ET.parse(models.detached_urdfs["right_gripper_base"]).getroot()
        self.assertIsNone(body.find("frame"))
        self.assertEqual(gripper.find("frame").get("name"), "tool")

        group = "{http://drake.mit.edu}collision_filter_group"
        member = "{http://drake.mit.edu}member"
        self.assertEqual(
            {m.get("link") for m in body.find(group).iter(member)}, {"torso", "head"}
        )
        self.assertEqual(
            {m.get("link") for m in gripper.find(group).iter(member)},
            {"right_finger", "right_finger_tip"},
        )
        # Both still load (the frame finds its link)
        for urdf in (models.body_urdf, models.detached_urdfs["right_gripper_base"]):
            load(urdf)

    def test_texture_paths1(self):
        """Relative texture paths are made absolute too."""
        root = ET.parse(self.source).getroot()
        material = root.find("material")
        ET.SubElement(material, "texture", {"filename": "meshes/grey.png"})
        textured = self.folder / "textured.urdf"
        ET.ElementTree(root).write(textured)
        models = write_profile_urdfs(
            textured, JointProfile(name="none", active_joints=()), self.output
        )
        texture = ET.parse(models.body_urdf).getroot().find(".//texture")
        self.assertEqual(
            texture.get("filename"),
            "file://" + (self.folder / "meshes/grey.png").resolve().as_posix(),
        )

    def test_bad_profiles1(self):
        """Profiles that do not fit the model are refused with a message that names the problem."""
        cases = {
            "unknown_joint": (
                JointProfile(name="a", active_joints=("elbow",)),
                "elbow.*does not have",
            ),
            "detached_joint": (
                JointProfile(
                    name="b",
                    active_joints=("right_finger_joint",),
                    detached_links=("right_gripper_base",),
                ),
                "fixed or inside a detached subtree",
            ),
            "unknown_link": (
                JointProfile(name="c", active_joints=(), detached_links=("hand",)),
                "hand.*does not have",
            ),
            "movable_mount": (
                JointProfile(
                    name="d", active_joints=(), detached_links=("right_link2",)
                ),
                "not a fixed joint",
            ),
            "root": (
                JointProfile(name="e", active_joints=(), detached_links=("torso",)),
                "root",
            ),
            "outside_limits": (
                JointProfile(
                    name="f", active_joints=(), nominal_positions={"left_joint2": 1.5}
                ),
                "outside its limits",
            ),
        }
        for case, (profile, message) in cases.items():
            with self.subTest(case=case):
                with self.assertRaisesRegex(ValueError, message):
                    self.write(profile)

    def test_profile_checks_itself1(self):
        """A bad name, one string for a list, a joint listed twice, a non-finite position, or a joint both active and held, is refused."""
        for name in ("right arm", "a\n", ""):
            with self.assertRaises(ValueError):
                JointProfile(name=name, active_joints=())
        with self.assertRaises(ValueError):
            JointProfile(
                name="n",
                active_joints=(),
                nominal_positions={"neck_joint": float("nan")},
            )
        with self.assertRaises(TypeError):
            JointProfile(name="a", active_joints="left_joint1")
        with self.assertRaises(ValueError):
            JointProfile(name="a", active_joints=("left_joint1", "left_joint1"))
        with self.assertRaises(ValueError):
            JointProfile(
                name="b",
                active_joints=("left_joint1",),
                nominal_positions={"left_joint1": 0.1},
            )

    def test_profile_is_frozen_and_hashable1(self):
        """A profile cannot be changed after it is made, and can be a dict key."""
        profile = JointProfile(
            name="a", active_joints=["left_joint1"], nominal_positions={"neck_joint": 1}
        )
        with self.assertRaises(TypeError):
            profile.nominal_positions["neck_joint"] = 2.0
        same = JointProfile(
            name="a",
            active_joints=("left_joint1",),
            nominal_positions={"neck_joint": 1.0},
        )
        self.assertEqual({profile: 1}[same], 1)

        # It survives pickling and copying
        self.assertEqual(pickle.loads(pickle.dumps(profile)), profile)
        self.assertEqual(copy.deepcopy(profile), profile)


if __name__ == "__main__":
    unittest.main()
