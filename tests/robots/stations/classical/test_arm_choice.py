"""
Description
-----------
This module tests the arm registry (ArmChoice, ArmSpec, ARM_SPECS and make_station).
"""

import numpy as np
import unittest

# Internal imports
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical import (
    PEDESTAL_ARMS,
    ARM_SPECS,
    ArmChoice,
    ArmSpec,
    KinovaGen3Station,
    KinovaGen3Variant,
    UR10eStation,
    make_station,
)


class TestArmChoice(unittest.TestCase):
    def test_every_choice_has_a_spec1(self):
        """
        This test verifies that ARM_SPECS has an entry for every ArmChoice.
        """
        self.assertEqual(set(ARM_SPECS), set(ArmChoice))

    def test_choice_from_string1(self):
        """
        This test verifies that an ArmChoice can be made from its value,
        as scenario files and the command line give it.
        """
        self.assertIs(ArmChoice("ur10e"), ArmChoice.kUR10e)
        self.assertIs(ArmChoice("kinova_gen3_7dof"), ArmChoice.kKinovaGen3_7dof)
        self.assertIs(ArmChoice("kinova_gen3_6dof"), ArmChoice.kKinovaGen3_6dof)

    def test_spec_rejects_wrong_number_of_limits1(self):
        """
        This test verifies that an ArmSpec needs one joint limit per joint.
        """
        with self.assertRaises(ValueError):
            ArmSpec(station_cls=UR10eStation, num_dofs=6, joint_limits=(1.0,) * 5)

    def test_make_station_builds_every_arm1(self):
        """
        This test verifies that make_station builds and finalizes a station
        with the arm's default gripper for every ArmChoice, that the arm has
        spec.num_dofs actuated joints, and that its joint limits match the spec.
        """
        for arm in ArmChoice:
            with self.subTest(arm=arm):
                spec = ARM_SPECS[arm]
                station = make_station(arm, meshcat_port_number=None)
                station.Finalize()

                self.assertIsInstance(station, spec.station_cls)
                self.assertEqual(station.gripper_type, spec.default_gripper_type)
                self.assertIsNotNone(station.gripper)

                plant = station.plant
                self.assertEqual(plant.num_actuated_dofs(station.arm), spec.num_dofs)
                self.assertEqual(plant.num_positions(station.arm), spec.num_dofs)

                lower, upper = [], []
                for joint_index in plant.GetJointIndices(station.arm):
                    joint = plant.get_joint(joint_index)
                    if joint.num_positions() == 0:
                        continue
                    lower.extend(joint.position_lower_limits())
                    upper.extend(joint.position_upper_limits())
                np.testing.assert_allclose(upper, spec.upper_limits)
                np.testing.assert_allclose(lower, spec.lower_limits)
                np.testing.assert_allclose(
                    spec.joint_limits, np.maximum(np.abs(lower), np.abs(upper))
                )

    def test_asymmetric_limits_and_grippers1(self):
        """
        This test verifies an ArmSpec's lower and upper limits (given, or from
        the symmetric joint_limits), within_limits(), and that make_station
        refuses a gripper the arm cannot carry.
        """
        g1 = ARM_SPECS[ArmChoice.kUnitreeG1RightArm]
        self.assertEqual(g1.lower_limits[3], -1.0472)  # the elbow
        self.assertEqual(g1.upper_limits[3], 2.0944)
        self.assertTrue(g1.within_limits([0.0] * 7))
        self.assertFalse(g1.within_limits([0.0, 0.0, 0.0, -1.5, 0.0, 0.0, 0.0]))
        self.assertFalse(g1.within_limits([0.0] * 6))

        ur10e = ARM_SPECS[ArmChoice.kUR10e]
        self.assertEqual(ur10e.lower_limits, tuple(-x for x in ur10e.joint_limits))

        with self.assertRaises(ValueError):
            ArmSpec(
                station_cls=UR10eStation,
                num_dofs=2,
                lower_limits=(0.0, 1.0),
                upper_limits=(1.0, 0.5),
            )
        with self.assertRaises(ValueError):
            ArmSpec(station_cls=UR10eStation, num_dofs=1, lower_limits=(0.0,))

        with self.assertRaisesRegex(ValueError, "leave joint_limits out"):
            ArmSpec(
                station_cls=UR10eStation,
                num_dofs=1,
                joint_limits=(2.0,),
                lower_limits=(-1.0,),
                upper_limits=(1.0,),
            )
        with self.assertRaisesRegex(ValueError, "cannot be negative"):
            ArmSpec(station_cls=UR10eStation, num_dofs=1, joint_limits=(-1.0,))
        with self.assertRaisesRegex(ValueError, "default_gripper_type"):
            ArmSpec(
                station_cls=UR10eStation,
                num_dofs=1,
                joint_limits=(1.0,),
                default_gripper_type=GripperType.Unitree_Dex1_1,
            )
        with self.assertRaisesRegex(ValueError, "mount"):
            ArmSpec(
                station_cls=UR10eStation,
                num_dofs=1,
                joint_limits=(1.0,),
                mount="ceiling",
            )
        # Lists become tuples, so a spec's limits cannot be changed afterwards
        spec = ArmSpec(
            station_cls=UR10eStation,
            num_dofs=2,
            lower_limits=[-1.0, -2.0],
            upper_limits=[1.0, 0.5],
        )
        self.assertEqual(spec.lower_limits, (-1.0, -2.0))
        self.assertEqual(spec.joint_limits, (1.0, 2.0))

        with self.assertRaisesRegex(ValueError, "cannot carry"):
            make_station(
                ArmChoice.kUnitreeG1RightArm,
                meshcat_port_number=None,
                gripper_type=GripperType.Robotiq_2f_85,
            )
        with self.assertRaisesRegex(ValueError, "cannot carry"):
            make_station(
                ArmChoice.kUR10e,
                meshcat_port_number=None,
                gripper_type=GripperType.Unitree_Dex1_1,
            )

    def test_pedestal_arms1(self):
        """
        This test verifies that PEDESTAL_ARMS is every arm but the humanoid,
        from the specs' mount field.
        """
        self.assertEqual(
            set(PEDESTAL_ARMS), set(ArmChoice) - {ArmChoice.kUnitreeG1RightArm}
        )
        self.assertEqual(ARM_SPECS[ArmChoice.kUnitreeG1RightArm].mount, "standing")

    def test_make_station_picks_kinova_variant1(self):
        """
        This test verifies that the Kinova choices build a KinovaGen3Station
        of the matching variant, and that a string works as the arm.
        """
        for arm, variant in [
            ("kinova_gen3_7dof", KinovaGen3Variant.kSevenDof),
            ("kinova_gen3_6dof", KinovaGen3Variant.kSixDof),
        ]:
            with self.subTest(arm=arm):
                station = make_station(arm, meshcat_port_number=None)
                self.assertIsInstance(station, KinovaGen3Station)
                self.assertIs(station.variant, variant)

    def test_make_station_passes_options1(self):
        """
        This test verifies that make_station passes its options to the station.
        """
        station = make_station(
            ArmChoice.kUR10e,
            time_step=1e-3,
            meshcat_port_number=None,
            gripper_type=GripperType.NoGripper,
            model_gripper_in_controller=False,
        )
        self.assertEqual(station.time_step, 1e-3)
        self.assertEqual(station.gripper_type, GripperType.NoGripper)
        self.assertFalse(station.model_gripper_in_controller)

    def test_make_station_rejects_unknown_arm1(self):
        """
        This test verifies that make_station raises ValueError for a name
        that is not an ArmChoice.
        """
        with self.assertRaises(ValueError):
            make_station("panda", meshcat_port_number=None)


if __name__ == "__main__":
    unittest.main()
