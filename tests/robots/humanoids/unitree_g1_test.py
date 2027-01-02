"""
Description
-----------
Tests the bundled Unitree G1 model and its joint profiles: the model's files and
license, that each profile loads in Drake with the joints it lists, that locked
links keep their poses, and the detached right gripper.
"""

import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest import mock

import numpy as np
from pydrake.all import MultibodyPlant, Parser

from brom_drake.file_manipulation.urdf import DrakeReadyURDFConverter
from brom_drake.robots.humanoids import (
    G1_BASE_LINK,
    JointProfile,
    G1_BODY_JOINTS,
    G1_DEX1_URDF_PATH,
    G1_PROFILES,
    G1_RIGHT_ARM,
    G1_STANDING_PELVIS_HEIGHT,
    G1_UPPER_BODY,
    g1_arm_joints,
    g1_gripper_base_link,
    g1_gripper_finger_joints,
    write_profile_urdfs,
)

MODEL_DIR = Path(G1_DEX1_URDF_PATH).parent


#: Drake-ready versions of the URDFs converted so far (the full G1 takes ~2 s)
_CONVERTED = {}


def convert(urdf: Path) -> str:
    """The Drake-ready version of a URDF, converted once per test run."""
    key = str(Path(urdf).resolve())
    if key not in _CONVERTED:
        _CONVERTED[key] = str(DrakeReadyURDFConverter(str(urdf)).convert_urdf())
    return _CONVERTED[key]


def load(urdf: Path, weld_base: bool = True):
    """A finalized plant with the Drake-ready version of a URDF."""
    converted = convert(urdf)
    plant = MultibodyPlant(0.0)
    model = Parser(plant).AddModels(str(converted))[0]
    if weld_base:
        root = ET.parse(urdf).getroot().find("link").get("name")
        plant.WeldFrames(plant.world_frame(), plant.GetFrameByName(root, model))
    plant.Finalize()
    return plant, model


class UnitreeG1ModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._brom_dir = tempfile.TemporaryDirectory()
        cls._env = mock.patch.dict("os.environ", {"BROM_DIR": cls._brom_dir.name})
        cls._env.start()

    @classmethod
    def tearDownClass(cls):
        cls._env.stop()
        cls._brom_dir.cleanup()

    def test_model_files1(self):
        """The URDF, its license and every mesh it names are bundled."""
        self.assertTrue((MODEL_DIR / "LICENSE").is_file())
        self.assertIn("BSD 3-Clause", (MODEL_DIR / "LICENSE").read_text())
        meshes = {
            mesh.get("filename")
            for mesh in ET.parse(G1_DEX1_URDF_PATH).getroot().iter("mesh")
        }
        self.assertEqual(len(meshes), 37)
        for mesh in meshes:
            self.assertTrue((MODEL_DIR / mesh).is_file(), mesh)

    def test_conversion_leaves_the_model_alone1(self):
        """Converting a profile and its gripper writes nothing into the bundled model's folder."""

        def snapshot():
            return {
                str(path.relative_to(MODEL_DIR)): (
                    path.stat().st_size,
                    path.stat().st_mtime_ns,
                )
                for path in MODEL_DIR.rglob("*")
            }

        before = snapshot()
        models = write_profile_urdfs(G1_DEX1_URDF_PATH, G1_RIGHT_ARM)
        # (Not through the cached convert(): this test must convert)
        DrakeReadyURDFConverter(str(models.body_urdf)).convert_urdf()
        DrakeReadyURDFConverter(
            str(models.detached_urdfs[g1_gripper_base_link("right")])
        ).convert_urdf()
        self.assertEqual(snapshot(), before)

    def test_body_joints1(self):
        """G1_BODY_JOINTS lists the 29 body joints in the URDF's order."""
        movable = [
            joint.get("name")
            for joint in ET.parse(G1_DEX1_URDF_PATH).getroot().findall("joint")
            if joint.get("type") != "fixed" and "dex1" not in joint.get("name")
        ]
        self.assertEqual(tuple(movable), G1_BODY_JOINTS)
        self.assertEqual(len(G1_BODY_JOINTS), 29)

    def test_profiles_load1(self):
        """Each profile loads in Drake with exactly its active joints (plus the free pelvis)."""
        for name, profile in G1_PROFILES.items():
            with self.subTest(profile=name):
                models = write_profile_urdfs(G1_DEX1_URDF_PATH, profile)
                plant, _ = load(models.body_urdf, weld_base=False)
                n_active = len(profile.active_joints)
                self.assertEqual(plant.num_actuators(), n_active)
                # The pelvis is a free body: 7 positions (quaternion and position)
                self.assertEqual(plant.num_positions(), n_active + 7)
                self.assertEqual(set(models.active_joints), set(profile.active_joints))
                # active_joints is the order of the positions in Drake
                drake_order = sorted(
                    (
                        plant.get_joint(index)
                        for index in plant.GetJointIndices()
                        if plant.get_joint(index).num_positions() == 1
                    ),
                    key=lambda joint: joint.position_start(),
                )
                self.assertEqual(
                    models.active_joints, tuple(joint.name() for joint in drake_order)
                )

    def test_right_arm_profile1(self):
        """The right-arm profile leaves 7 joints, in shoulder-to-wrist order, and detaches the gripper."""
        models = write_profile_urdfs(G1_DEX1_URDF_PATH, G1_RIGHT_ARM)
        self.assertEqual(models.active_joints, g1_arm_joints("right"))
        # The left gripper's fingers are locked with the rest of the body
        for finger in g1_gripper_finger_joints("left"):
            self.assertIn(finger, models.locked_joints)

        gripper_root = g1_gripper_base_link("right")
        gripper, _ = load(models.detached_urdfs[gripper_root])
        self.assertEqual(gripper.num_actuators(), 2)  # the two fingers
        parent, X_WristGripper = models.attachments[gripper_root]
        self.assertEqual(parent, "right_wrist_yaw_link")
        np.testing.assert_allclose(X_WristGripper.translation(), [0.0415, 0.0, 0.0])

    def test_gripper_rewelds_in_place1(self):
        """The detached right gripper, welded where `attachments` says, is where the full model has it."""
        nominal = {
            "left_elbow_joint": 0.5,
            "waist_yaw_joint": 0.2,
            "left_knee_joint": 0.6,
            "left_dex1_finger_joint_1": 0.01,
        }
        profile = JointProfile(
            name="right_arm_bent",
            active_joints=G1_RIGHT_ARM.active_joints,
            nominal_positions=nominal,
            detached_links=G1_RIGHT_ARM.detached_links,
        )
        models = write_profile_urdfs(G1_DEX1_URDF_PATH, profile)
        root = g1_gripper_base_link("right")
        parent, X_ParentGripper = models.attachments[root]

        plant = MultibodyPlant(0.0)
        body = Parser(plant).AddModels(
            str(DrakeReadyURDFConverter(str(models.body_urdf)).convert_urdf())
        )[0]
        gripper = Parser(plant).AddModels(
            str(
                DrakeReadyURDFConverter(str(models.detached_urdfs[root])).convert_urdf()
            )
        )[0]
        plant.WeldFrames(plant.world_frame(), plant.GetFrameByName(G1_BASE_LINK, body))
        plant.WeldFrames(
            plant.GetFrameByName(parent, body),
            plant.GetFrameByName(root, gripper),
            X_ParentGripper,
        )
        plant.Finalize()
        context = plant.CreateDefaultContext()
        q_arm = np.array([0.3, -0.2, 0.1, 0.8, 0.2, -0.3, 0.4])
        plant.SetPositions(context, body, q_arm)

        full, _ = load(Path(G1_DEX1_URDF_PATH))
        full_context = full.CreateDefaultContext()
        for name, value in {
            **nominal,
            **dict(zip(models.active_joints, q_arm)),
        }.items():
            joint = full.GetJointByName(name)
            if joint.type_name() == "prismatic":
                joint.set_translation(full_context, value)
            else:
                joint.set_angle(full_context, value)

        for link in (
            "right_dex1_finger_link_1",
            "left_wrist_yaw_link",
            "left_ankle_roll_link",
            "left_dex1_finger_link_1",
        ):
            X_full = full.EvalBodyPoseInWorld(full_context, full.GetBodyByName(link))
            X_parts = plant.EvalBodyPoseInWorld(context, plant.GetBodyByName(link))
            np.testing.assert_allclose(
                X_parts.GetAsMatrix4(), X_full.GetAsMatrix4(), atol=1e-9, err_msg=link
            )

    def test_locked_links_keep_their_poses1(self):
        """With every joint at 0, each link is where the full model puts it."""
        full, _ = load(Path(G1_DEX1_URDF_PATH))
        full_context = full.CreateDefaultContext()
        models = write_profile_urdfs(G1_DEX1_URDF_PATH, G1_UPPER_BODY)
        locked, _ = load(models.body_urdf)
        locked_context = locked.CreateDefaultContext()

        for link in ("left_ankle_roll_link", "torso_link", "right_dex1_finger_link_1"):
            X_full = full.EvalBodyPoseInWorld(full_context, full.GetBodyByName(link))
            X_locked = locked.EvalBodyPoseInWorld(
                locked_context, locked.GetBodyByName(link)
            )
            np.testing.assert_allclose(
                X_locked.GetAsMatrix4(), X_full.GetAsMatrix4(), atol=1e-9, err_msg=link
            )

    def test_standing_height1(self):
        """With the pelvis at G1_STANDING_PELVIS_HEIGHT and every joint at 0, the soles touch the floor."""
        plant, _ = load(Path(G1_DEX1_URDF_PATH))
        context = plant.CreateDefaultContext()

        # Each foot touches the floor through 4 small spheres
        lowest = np.inf
        for link in ET.parse(G1_DEX1_URDF_PATH).getroot().findall("link"):
            if not link.get("name").endswith("ankle_roll_link"):
                continue
            X_PelvisFoot = plant.CalcRelativeTransform(
                context,
                plant.GetFrameByName(G1_BASE_LINK),
                plant.GetFrameByName(link.get("name")),
            )
            for collision in link.findall("collision"):
                sphere = collision.find("geometry/sphere")
                p_FootSphere = [
                    float(x) for x in collision.find("origin").get("xyz").split()
                ]
                z = (X_PelvisFoot @ np.array(p_FootSphere))[2] - float(
                    sphere.get("radius")
                )
                lowest = min(lowest, z)

        self.assertAlmostEqual(-lowest, G1_STANDING_PELVIS_HEIGHT, places=4)


if __name__ == "__main__":
    unittest.main()
