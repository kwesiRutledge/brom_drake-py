"""
Description
-----------
This module tests the ClassicalArmStation base class: the mount pose
(X_WorldBase) that every classical station accepts, and how the UR10e and
Kinova Gen3 stations relate to the base class.
"""

import numpy as np
import os
from pathlib import Path
from pydrake.all import (
    AbstractValue,
    ConstantValueSource,
    ConstantVectorSource,
    DiagramBuilder,
    RigidTransform,
    RollPitchYaw,
    Simulator,
)
import tempfile
import unittest
from unittest.mock import patch

# Internal imports
from brom_drake.file_manipulation.urdf import DrakeReadyURDFConverter
from brom_drake.control import GripperTarget
from brom_drake.stations.classical import (
    ARM_SPECS,
    ArmChoice,
    ClassicalArmStation,
    KinovaGen3Station,
    UR10eStation,
    make_station,
)

from brom_drake.stations.classical.unitree_g1 import X_WORLD_PELVIS_STANDING

# A configuration away from every arm's singularities, cut to each arm's joint count
Q_TEST = np.array([0.3, 0.5, -0.4, 1.2, 0.2, 0.8, -0.3])

# A pedestal top 0.75 m up, off the origin and turned about z
X_WorldPedestal = RigidTransform(RollPitchYaw(0.0, 0.0, 0.4), [0.2, -0.1, 0.75])


def q_for(arm: ArmChoice) -> np.ndarray:
    return Q_TEST[: ARM_SPECS[arm].num_dofs]


def frame_pose_in_world(plant, frame_name: str, model_instance, q) -> RigidTransform:
    """Pose of a frame in the world when the arm is at q (other joints at default)."""
    context = plant.CreateDefaultContext()
    plant.SetPositions(context, model_instance, q)
    frame = plant.GetFrameByName(frame_name)
    return frame.CalcPoseInWorld(context)


class TestClassicalArmStationHierarchy(unittest.TestCase):
    def test_stations_are_siblings1(self):
        """
        This test verifies that the UR10e and Kinova Gen3 stations both
        subclass ClassicalArmStation, and that neither subclasses the other.
        """
        self.assertTrue(issubclass(UR10eStation, ClassicalArmStation))
        self.assertTrue(issubclass(KinovaGen3Station, ClassicalArmStation))
        self.assertFalse(issubclass(KinovaGen3Station, UR10eStation))
        self.assertFalse(issubclass(UR10eStation, KinovaGen3Station))

        station = KinovaGen3Station(meshcat_port_number=None)
        self.assertNotIsInstance(station, UR10eStation)

    def test_add_arm_is_shared1(self):
        """
        This test verifies that AddArm() is defined once, in the base class.
        """
        self.assertIn("AddArm", vars(ClassicalArmStation))
        self.assertNotIn("AddArm", vars(UR10eStation))
        self.assertNotIn("AddArm", vars(KinovaGen3Station))

    def test_base_class_cannot_be_constructed1(self):
        """
        This test verifies that ClassicalArmStation itself cannot be built.
        """
        with self.assertRaises(TypeError):
            ClassicalArmStation(meshcat_port_number=None)

    def test_flange_frame_names1(self):
        """
        This test verifies each station's flange frame name, which the gripper is welded to.
        """
        self.assertEqual(UR10eStation.flange_frame_name, "tool0")
        self.assertEqual(KinovaGen3Station.flange_frame_name, "end_effector_link")


class TestMountPose(unittest.TestCase):
    def test_default_base_at_origin1(self):
        """
        This test verifies that, by default, every pedestal arm's base is at the
        world origin, and the G1's pelvis at standing height above it, in both
        the plant and the controller plant.
        """
        for arm in ArmChoice:
            with self.subTest(arm=arm):
                station = make_station(arm, meshcat_port_number=None)
                station.Finalize()
                expected = (
                    X_WORLD_PELVIS_STANDING
                    if arm == ArmChoice.kUnitreeG1RightArm
                    else RigidTransform()
                )
                self.assertTrue(station.X_WorldBase.IsExactlyEqualTo(expected))
                for plant, instance in [
                    (station.plant, station.arm),
                    (station.controller_plant, station.controller_arm),
                ]:
                    X = frame_pose_in_world(
                        plant, station.base_frame_name, instance, q_for(arm)
                    )
                    self.assertTrue(X.IsNearlyEqualTo(expected, 1e-12))

    def test_pedestal_offset_shifts_end_effector1(self):
        """
        This test verifies that a station built on a 0.75 m pedestal reports
        its end_effector pose 0.75 m higher than a station at the origin,
        for every arm.
        """
        X_WorldBase = RigidTransform([0.0, 0.0, 0.75])
        for arm in ArmChoice:
            with self.subTest(arm=arm):
                at_origin = make_station(
                    arm, meshcat_port_number=None, X_WorldBase=RigidTransform()
                )
                on_pedestal = make_station(
                    arm, meshcat_port_number=None, X_WorldBase=X_WorldBase
                )
                at_origin.Finalize()
                on_pedestal.Finalize()

                X_origin = frame_pose_in_world(
                    at_origin.plant, "end_effector", at_origin.arm, q_for(arm)
                )
                X_pedestal = frame_pose_in_world(
                    on_pedestal.plant, "end_effector", on_pedestal.arm, q_for(arm)
                )
                np.testing.assert_allclose(
                    X_pedestal.translation() - X_origin.translation(),
                    [0.0, 0.0, 0.75],
                    atol=1e-12,
                )
                self.assertTrue(
                    X_pedestal.rotation().IsNearlyEqualTo(X_origin.rotation(), 1e-12)
                )

    def test_mount_pose_moves_whole_arm1(self):
        """
        This test verifies that, with a mount pose that is turned and offset,
        the base and end effector frames are the origin station's poses composed
        with X_WorldBase, in both the plant and the controller plant.
        """
        for arm in ArmChoice:
            with self.subTest(arm=arm):
                at_origin = make_station(
                    arm, meshcat_port_number=None, X_WorldBase=RigidTransform()
                )
                mounted = make_station(
                    arm, meshcat_port_number=None, X_WorldBase=X_WorldPedestal
                )
                at_origin.Finalize()
                mounted.Finalize()

                self.assertTrue(
                    mounted.X_WorldBase.IsNearlyEqualTo(X_WorldPedestal, 1e-12)
                )
                for frame_name in [mounted.base_frame_name, "end_effector"]:
                    X_origin = frame_pose_in_world(
                        at_origin.plant, frame_name, at_origin.arm, q_for(arm)
                    )
                    expected = X_WorldPedestal @ X_origin
                    for plant, instance in [
                        (mounted.plant, mounted.arm),
                        (mounted.controller_plant, mounted.controller_arm),
                    ]:
                        X = frame_pose_in_world(plant, frame_name, instance, q_for(arm))
                        self.assertTrue(
                            X.IsNearlyEqualTo(expected, 1e-10),
                            f"{frame_name} is at\n{X}\nexpected\n{expected}",
                        )

    def test_gripper_follows_mount1(self):
        """
        This test verifies that the gripper is welded to the mounted arm,
        so its base moves with the mount pose.
        """
        at_origin = UR10eStation(meshcat_port_number=None)
        mounted = UR10eStation(meshcat_port_number=None, X_WorldBase=X_WorldPedestal)
        at_origin.Finalize()
        mounted.Finalize()

        q = q_for(ArmChoice.kUR10e)
        X_origin = frame_pose_in_world(
            at_origin.plant, "robotiq_arg2f_base_link", at_origin.arm, q
        )
        X_mounted = frame_pose_in_world(
            mounted.plant, "robotiq_arg2f_base_link", mounted.arm, q
        )
        self.assertTrue(X_mounted.IsNearlyEqualTo(X_WorldPedestal @ X_origin, 1e-10))

    def test_mount_pose_is_copied1(self):
        """
        This test verifies that the station keeps its own copy of X_WorldBase,
        so changing the caller's transform afterwards changes nothing.
        """
        X_WorldBase = RigidTransform([0.0, 0.0, 0.75])
        station = UR10eStation(meshcat_port_number=None, X_WorldBase=X_WorldBase)
        X_WorldBase.set_translation([5.0, 5.0, 5.0])
        np.testing.assert_allclose(station.X_WorldBase.translation(), [0, 0, 0.75])

    def test_holds_configuration_on_tilted_mount1(self):
        """
        This test verifies that the controller holds the arm still when the
        mount is tilted. Gravity then acts on the arm from a new direction, so this
        only works if the controller plant's arm is mounted like the plant's arm.
        """
        X_WorldTilted = RigidTransform(RollPitchYaw(0.5, -0.3, 0.2), [0.1, 0.2, 0.75])
        for arm in [ArmChoice.kUR10e, ArmChoice.kKinovaGen3_7dof]:
            with self.subTest(arm=arm):
                self.check_holds_configuration(arm, X_WorldTilted)

    def check_holds_configuration(self, arm: ArmChoice, X_WorldBase: RigidTransform):
        """Holds the arm at q_for(arm) for 1 second and checks that it stays there."""
        q_des = q_for(arm)
        builder = DiagramBuilder()
        station = builder.AddSystem(
            make_station(arm, meshcat_port_number=None, X_WorldBase=X_WorldBase)
        )
        station.Finalize()

        q_source = builder.AddSystem(ConstantVectorSource(q_des))
        builder.Connect(
            q_source.get_output_port(), station.GetInputPort("desired_joint_positions")
        )
        type_source = builder.AddSystem(
            ConstantValueSource(AbstractValue.Make(GripperTarget.kPosition))
        )
        builder.Connect(
            type_source.get_output_port(), station.GetInputPort("gripper_target_type")
        )
        target_source = builder.AddSystem(ConstantVectorSource(np.array([0.0])))
        builder.Connect(
            target_source.get_output_port(), station.GetInputPort("gripper_target")
        )

        diagram = builder.Build()
        diagram_context = diagram.CreateDefaultContext()
        station.plant.SetPositions(
            station.plant.GetMyMutableContextFromRoot(diagram_context),
            station.arm,
            q_des,
        )

        simulator = Simulator(diagram, diagram_context)
        simulator.AdvanceTo(1.0)

        q = station.GetOutputPort(
            f"{station.arm_port_prefix}_arm_position_measured"
        ).Eval(station.GetMyContextFromRoot(simulator.get_context()))
        np.testing.assert_allclose(q, q_des, atol=1e-3)


class TestConvertedArmReuse(unittest.TestCase):
    """
    Stations reuse an arm model already converted in this process. Each test
    converts into its own temporary brom directory, so it never changes the
    models other tests use.
    """

    ARM = ArmChoice.kKinovaGen3_6dof  # the quickest arm to convert

    def setUp(self):
        ClassicalArmStation.clear_converted_arm_urdf_cache()
        self.brom_dir = tempfile.TemporaryDirectory()
        environment = patch.dict(os.environ, {"BROM_DIR": self.brom_dir.name})
        environment.start()
        self.addCleanup(environment.stop)
        self.addCleanup(self.brom_dir.cleanup)
        self.addCleanup(ClassicalArmStation.clear_converted_arm_urdf_cache)

    def build_and_count_conversions(self, n_stations: int = 1) -> int:
        """Builds n_stations stations and returns how many conversions they ran."""
        with patch(
            "brom_drake.stations.classical.classical_arm_station.DrakeReadyURDFConverter",
            wraps=DrakeReadyURDFConverter,
        ) as converter:
            for _ in range(n_stations):
                make_station(self.ARM, meshcat_port_number=None).Finalize()
        return converter.call_count

    def converted_path(self) -> Path:
        return Path(
            make_station(self.ARM, meshcat_port_number=None).converted_arm_urdf_path()
        )

    def test_second_station_reuses_conversion1(self):
        """
        This test verifies that a second station for the same arm does not
        convert the arm's URDF again, and is built like the first.
        """
        self.assertEqual(self.build_and_count_conversions(2), 1)

        first = make_station(self.ARM, meshcat_port_number=None)
        second = make_station(self.ARM, meshcat_port_number=None)
        first.Finalize()
        second.Finalize()
        self.assertEqual(
            first.plant.num_positions(first.arm), second.plant.num_positions(second.arm)
        )
        self.assertTrue(
            Path(first.converted_arm_urdf_path()).is_relative_to(
                Path(self.brom_dir.name).resolve()
            )
        )

    def test_changed_file_is_converted_again1(self):
        """
        This test verifies that the arm is converted again when the converted
        file was changed or deleted since it was written.
        """
        path = self.converted_path()

        path.write_text(path.read_text() + "\n<!-- changed -->\n")
        self.assertEqual(self.build_and_count_conversions(), 1)

        path.unlink()
        self.assertEqual(self.build_and_count_conversions(), 1)
        self.assertTrue(path.exists())

    def test_new_brom_dir_is_converted_again1(self):
        """
        This test verifies that a station converts into a new brom directory
        rather than reusing a file from another one.
        """
        self.converted_path()
        with tempfile.TemporaryDirectory() as other_dir:
            with patch.dict(os.environ, {"BROM_DIR": other_dir}):
                self.assertEqual(self.build_and_count_conversions(), 1)
                self.assertTrue(
                    self.converted_path().is_relative_to(Path(other_dir).resolve())
                )

    def test_clearing_the_cache_converts_again1(self):
        """
        This test verifies that clear_converted_arm_urdf_cache() makes the next
        station convert again.
        """
        self.converted_path()
        ClassicalArmStation.clear_converted_arm_urdf_cache()
        self.assertEqual(self.build_and_count_conversions(), 1)


if __name__ == "__main__":
    unittest.main()
