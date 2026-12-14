"""
Description
-----------
This module tests ArmSwappableMixin: building the station for the chosen arm,
and the inverse and forward kinematics it provides for every ArmChoice.
"""

import numpy as np
from pydrake.all import RigidTransform, RollPitchYaw
import unittest

# Internal Imports
from brom_drake.productions.types import (
    ArmSwappableMixin,
    MotionPlanningAndGraspingProduction,
)
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical import (
    ARM_SPECS,
    ArmChoice,
    KinovaGen3Station,
    UR10eStation,
)

# A pedestal top 0.70 m up, off the origin and turned about z
X_WorldPedestal = RigidTransform(RollPitchYaw(0.0, 0.0, 0.3), [0.1, -0.2, 0.70])

# Configurations away from singularities, cut to each arm's joint count
Q_REFERENCE = np.array([0.3, -1.2, 1.4, -0.8, 1.1, 0.5, -0.4])
Q_REFERENCE_UR10E = np.array([0.3, -1.2, 1.4, -1.6, -1.5, 0.5])

# The plan's round-trip requirement
POSITION_ACCURACY = 1e-3  # m


def reference_configuration(arm: ArmChoice) -> np.ndarray:
    if arm == ArmChoice.kUR10e:
        return Q_REFERENCE_UR10E
    return Q_REFERENCE[: ARM_SPECS[arm].num_dofs]


class ArmProduction(ArmSwappableMixin):
    """The smallest production-like class that uses the mixin."""

    def __init__(self, arm, **kwargs):
        self.setup_arm(arm, meshcat_port_number=None, **kwargs)


class ArmPickAndPlaceProduction(ArmSwappableMixin, MotionPlanningAndGraspingProduction):
    """The mixin in front of the pick-and-place base, as the plan uses it."""

    def __init__(self, arm, start_pose=None):
        super().__init__(start_pose=start_pose)
        self.setup_arm(arm, meshcat_port_number=None)


class SetupArmTest(unittest.TestCase):
    def test_setup_arm_builds_each_arm1(self):
        """
        This test verifies that setup_arm builds the right station for every
        arm and sets the attributes productions share.
        """
        for arm in ArmChoice:
            with self.subTest(arm=arm):
                production = ArmProduction(arm)
                spec = ARM_SPECS[arm]

                self.assertIs(production.arm_choice, arm)
                self.assertIs(production.arm_spec, spec)
                self.assertIsInstance(production.station, spec.station_cls)
                self.assertIs(production.arm, production.station.arm)
                self.assertIs(production.robot_model_idx_, production.station.arm)
                self.assertIs(production.plant, production.station.plant)
                self.assertIs(production.scene_graph, production.station.scene_graph)

                # The station is not finalized, so the production can add its scene
                self.assertFalse(production.plant.is_finalized())

    def test_setup_arm_accepts_a_string1(self):
        """
        This test verifies that setup_arm accepts the arm's name, as scenario
        files and the command line give it, and rejects unknown names.
        """
        production = ArmProduction("kinova_gen3_6dof")
        self.assertIs(production.arm_choice, ArmChoice.kKinovaGen3_6dof)
        self.assertIsInstance(production.station, KinovaGen3Station)

        with self.assertRaises(ValueError):
            ArmProduction("panda")

    def test_setup_arm_passes_options1(self):
        """
        This test verifies that setup_arm passes the gripper, time step and
        mount pose to the station.
        """
        production = ArmProduction(
            ArmChoice.kUR10e,
            gripper_type=GripperType.NoGripper,
            time_step=2e-3,
            X_WorldBase=X_WorldPedestal,
        )
        self.assertIsInstance(production.station, UR10eStation)
        self.assertEqual(production.station.gripper_type, GripperType.NoGripper)
        self.assertEqual(production.station.time_step, 2e-3)
        self.assertTrue(
            production.station.X_WorldBase.IsNearlyEqualTo(X_WorldPedestal, 1e-12)
        )


class KinematicsTest(unittest.TestCase):
    def assert_round_trip(self, production, X_WorldTarget, frame_name, q=None):
        """Checks that IK's answer puts frame_name at X_WorldTarget, through FK."""
        if q is None:
            q = production.solve_pose_ik_problem(X_WorldTarget, frame_name)
        self.assertEqual(q.shape, (production.arm_spec.num_dofs,))

        X_reached = production.solve_forward_kinematics_problem_for_arm(q, frame_name)
        position_error = np.linalg.norm(
            X_reached.translation() - X_WorldTarget.translation()
        )
        angle_error = (
            X_reached.rotation()
            .InvertAndCompose(X_WorldTarget.rotation())
            .ToAngleAxis()
        ).angle()
        self.assertLess(position_error, POSITION_ACCURACY)
        self.assertLess(angle_error, production.ik_orientation_tolerance + 1e-6)
        return q

    def test_round_trip_every_arm1(self):
        """
        This test verifies, for every arm on a pedestal, that inverse kinematics
        followed by forward kinematics reaches the target pose to within 1 mm,
        for the end effector frame and for the gripper's base frame.
        The targets come from forward kinematics, so every arm can reach them.
        """
        for arm in ArmChoice:
            production = ArmProduction(arm, X_WorldBase=X_WorldPedestal)
            for frame_name in ["end_effector", "robotiq_arg2f_base_link"]:
                with self.subTest(arm=arm, frame=frame_name):
                    X_WorldTarget = production.solve_forward_kinematics_problem_for_arm(
                        reference_configuration(arm), frame_name
                    )
                    self.assert_round_trip(production, X_WorldTarget, frame_name)

    def test_forward_kinematics_uses_mount1(self):
        """
        This test verifies that forward kinematics accounts for the mount pose.
        """
        for arm in ArmChoice:
            with self.subTest(arm=arm):
                at_origin = ArmProduction(arm)
                mounted = ArmProduction(arm, X_WorldBase=X_WorldPedestal)
                q = reference_configuration(arm)
                X_origin = at_origin.solve_forward_kinematics_problem_for_arm(q)
                X_mounted = mounted.solve_forward_kinematics_problem_for_arm(q)
                self.assertTrue(
                    X_mounted.IsNearlyEqualTo(X_WorldPedestal @ X_origin, 1e-10)
                )

    def test_ik_is_repeatable1(self):
        """
        This test verifies that the same problem gives the same answer twice.
        """
        production = ArmProduction(ArmChoice.kKinovaGen3_7dof)
        X_WorldTarget = production.solve_forward_kinematics_problem_for_arm(
            reference_configuration(ArmChoice.kKinovaGen3_7dof)
        )
        q1 = production.solve_pose_ik_problem(X_WorldTarget)
        q2 = production.solve_pose_ik_problem(X_WorldTarget)
        np.testing.assert_array_equal(q1, q2)

    def test_seed_keeps_solution_nearby1(self):
        """
        This test verifies that, with a seed, inverse kinematics returns the
        solution near the seed. Each arm has several joint solutions for one
        pose, so this is what keeps consecutive poses from flipping between them.
        """
        for arm in ArmChoice:
            with self.subTest(arm=arm):
                production = ArmProduction(arm)
                q_reference = reference_configuration(arm)

                # A target 2 cm from the reference pose; the seed is the reference
                X_reference = production.solve_forward_kinematics_problem_for_arm(
                    q_reference
                )
                X_WorldTarget = X_reference @ RigidTransform([0.0, 0.0, 0.02])

                q = production.solve_pose_ik_problem(X_WorldTarget, q_seed=q_reference)
                self.assert_round_trip(production, X_WorldTarget, "end_effector", q=q)
                self.assertLess(np.max(np.abs(q - q_reference)), 0.2)

    def test_unreachable_pose_raises1(self):
        """
        This test verifies that a pose out of the arm's reach raises a
        RuntimeError that names the arm.
        """
        production = ArmProduction(ArmChoice.kKinovaGen3_6dof)
        production.n_ik_initial_guesses = 3  # keep the test quick
        with self.assertRaisesRegex(RuntimeError, "kinova_gen3_6dof"):
            production.solve_pose_ik_problem(RigidTransform([3.0, 0.0, 0.5]))

    def test_bad_inputs_raise1(self):
        """
        This test verifies that an unknown frame and configurations of the
        wrong length raise ValueError.
        """
        production = ArmProduction(ArmChoice.kUR10e)
        with self.assertRaisesRegex(ValueError, "no_such_frame"):
            production.solve_pose_ik_problem(RigidTransform(), "no_such_frame")
        with self.assertRaises(ValueError):
            production.solve_pose_ik_problem(RigidTransform(), q_seed=np.zeros(7))
        with self.assertRaises(ValueError):
            production.solve_forward_kinematics_problem_for_arm(np.zeros(7))

    def test_kinematics_station_is_separate1(self):
        """
        This test verifies that the kinematics use their own finalized station,
        so the production's plant stays unfinalized for its scene.
        """
        production = ArmProduction(ArmChoice.kUR10e)
        production.solve_forward_kinematics_problem_for_arm(np.zeros(6))
        self.assertIsNot(production.kinematics_station, production.station)
        self.assertTrue(production.kinematics_station.plant.is_finalized())
        self.assertFalse(production.plant.is_finalized())


class MixinOrderTest(unittest.TestCase):
    def test_mixin_replaces_base_ik1(self):
        """
        This test verifies that, mixed in before MotionPlanningAndGraspingProduction,
        the mixin's kinematics replace the base class's, so the base class's
        start_configuration (computed from a start pose) uses them.
        """
        self.assertIs(
            ArmPickAndPlaceProduction.solve_pose_ik_problem,
            ArmSwappableMixin.solve_pose_ik_problem,
        )

        arm = ArmChoice.kKinovaGen3_7dof
        helper = ArmProduction(arm)
        start_pose = helper.solve_forward_kinematics_problem_for_arm(
            reference_configuration(arm)
        )

        production = ArmPickAndPlaceProduction(arm, start_pose=start_pose)
        q_start = production.start_configuration
        self.assertEqual(q_start.shape, (7,))
        X_start = production.solve_forward_kinematics_problem_for_arm(q_start)
        self.assertLess(
            np.linalg.norm(X_start.translation() - start_pose.translation()),
            POSITION_ACCURACY,
        )


if __name__ == "__main__":
    unittest.main()
