"""
Description
-----------
Tests for plan_placement_for_arm: after a top-down grasp of the sugar box in
WarehouseLogistics1's tote, every arm finds a place pose in the default
placement region, with configurations that reach it and keep the arm, the
gripper and the held box clear of the scene.
"""

import unittest

import numpy as np
from pydrake.all import RigidTransform

# Internal Imports
from brom_drake.productions.pick_and_place.warehouse_logistics1 import SUGAR_BOX_URL
from brom_drake.productions.pick_and_place import (
    PlacementPlanningProduction,
    WarehouseLogistics1,
    plan_placement_for_arm,
)
from brom_drake.productions.pick_and_place.placement_to_arm import (
    DEFAULT_MAX_JOINT_STEP,
    DEFAULT_MIN_CLEARANCE,
    turned_first_joint,
)
from brom_drake.stations.classical import ARM_SPECS
from brom_drake.stations.classical import ArmChoice
from brom_drake.utils.pick_and_place import PlacementRegion

from grasp_to_arm_test import (
    GRASP_TOLERANCE,
    robot_clearance_from_fixtures,
    top_down_grasp,
)


class PlanPlacementForEveryArmTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.runs = {}
        for arm in WarehouseLogistics1.supported_arms:
            production = WarehouseLogistics1(
                path_to_object=SUGAR_BOX_URL, arm=arm, meshcat_port_number=None
            )
            grasp_plan = production.plan_grasp(top_down_grasp)
            placement_plan = production.plan_placement()
            cls.runs[arm] = (production, grasp_plan, placement_plan)

    def test_every_arm_finds_a_place_pose_in_the_region1(self):
        """
        Every arm places the box inside the default region, on a face the
        grasp allows, resting drop_clearance above the middle shelf.
        """
        for arm, (production, _, plan) in self.runs.items():
            with self.subTest(arm=arm):
                region = production.placement_region
                self.assertTrue(region.contains(plan.X_WorldObject_place))
                self.assertNotIn(plan.face.index, plan.ruled_out)
                lowest = production.object_geometry.lowest_point_height(
                    plan.X_WorldObject_place
                )
                self.assertAlmostEqual(
                    lowest,
                    production.middle_shelf_height + region.drop_clearance,
                    delta=1e-6,
                )

    def test_upright_is_tried_first1(self):
        """
        With the default scene, every arm places the box as it stood in the
        tote: on the same face, with the gripper not turned at all.
        """
        for arm, (production, _, plan) in self.runs.items():
            with self.subTest(arm=arm):
                self.assertTrue(
                    plan.X_WorldObject_place.rotation().IsNearlyEqualTo(
                        production.X_WorldObject.rotation(), 1e-6
                    )
                )
                self.assertEqual(plan.failures, {})

    def test_place_poses_are_reached1(self):
        """
        Forward kinematics on each configuration puts the gripper's base
        within 2 mm of its planned pose, and the place pose holds the box
        with the grasp unchanged.
        """
        for arm, (production, grasp_plan, plan) in self.runs.items():
            frame = grasp_plan.gripper_frame_name
            for q, X_target in (
                (plan.q_pre_place, plan.X_WorldGripper_pre_place),
                (plan.q_place, plan.X_WorldGripper_place),
                (plan.q_retreat, plan.X_WorldGripper_retreat),
            ):
                with self.subTest(arm=arm):
                    X = production.solve_forward_kinematics_problem_for_arm(q, frame)
                    self.assertLess(
                        np.linalg.norm(X.translation() - X_target.translation()),
                        GRASP_TOLERANCE,
                    )
                    self.assertTrue(
                        X.rotation().IsNearlyEqualTo(X_target.rotation(), 1e-2)
                    )
            X_ObjectGripper = (
                plan.X_WorldObject_place.inverse() @ plan.X_WorldGripper_place
            )
            self.assertTrue(
                X_ObjectGripper.IsNearlyEqualTo(grasp_plan.X_ObjectGripper_grasp, 1e-9)
            )

    def test_pre_place_is_above_and_retreat_is_back1(self):
        """
        The pre-place pose is straight above the place pose, and the retreat
        pose is back along the gripper's approach axis.
        """
        for arm, (_, _, plan) in self.runs.items():
            with self.subTest(arm=arm):
                p_place = plan.X_WorldGripper_place.translation()
                np.testing.assert_allclose(
                    plan.X_WorldGripper_pre_place.translation() - p_place,
                    [0.0, 0.0, 0.06],
                    atol=1e-12,
                )
                approach = plan.X_WorldGripper_place.rotation().matrix()[:, 2]
                np.testing.assert_allclose(
                    plan.X_WorldGripper_retreat.translation() - p_place,
                    -0.06 * approach,
                    atol=1e-12,
                )

    def test_configurations_are_clear_of_the_scene1(self):
        """
        The plan's clearance is at least the minimum, and, checked in a
        separately built copy of the production, the arm and gripper stay at
        least that far from the fixtures at the three configurations.
        """
        for arm, (production, _, plan) in self.runs.items():
            with self.subTest(arm=arm):
                self.assertGreaterEqual(plan.clearance, DEFAULT_MIN_CLEARANCE)
                built = WarehouseLogistics1(
                    path_to_object=SUGAR_BOX_URL, arm=arm, meshcat_port_number=None
                )
                clearances = robot_clearance_from_fixtures(
                    built, [plan.q_pre_place, plan.q_place, plan.q_retreat]
                )
                self.assertGreaterEqual(min(clearances), DEFAULT_MIN_CLEARANCE)

    def test_consecutive_configurations_are_close1(self):
        """
        The pre-place, place and retreat configurations differ by less than
        the largest joint step, so the short moves between them don't swing
        the arm.
        """
        for arm, (_, _, plan) in self.runs.items():
            with self.subTest(arm=arm):
                for a, b in (
                    (plan.q_pre_place, plan.q_place),
                    (plan.q_place, plan.q_retreat),
                ):
                    self.assertLess(np.max(np.abs(b - a)), DEFAULT_MAX_JOINT_STEP)

    def test_metadata_records_the_placement1(self):
        """
        The production's metadata records the region and the chosen place
        pose.
        """
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL, arm=ArmChoice.kUR10e, meshcat_port_number=None
        )
        production.plan_grasp(top_down_grasp)
        plan = production.plan_placement()
        production.add_cast_and_build(with_watcher=False)
        metadata = production._metadata
        self.assertEqual(metadata["placement_plan"]["face"], plan.face.index)
        np.testing.assert_allclose(metadata["placement_plan"]["q_place"], plan.q_place)
        lower, upper = production.placement_region.bounding_box()
        np.testing.assert_allclose(
            metadata["placement_region"]["bounding_box"], [lower, upper]
        )

    def test_production_type_annotation1(self):
        """
        The production satisfies the interface plan_placement_for_arm needs.
        """
        production, _, _ = self.runs[ArmChoice.kUR10e]
        for name in PlacementPlanningProduction.__annotations__:
            self.assertTrue(hasattr(production, name), name)


class PlanPlacementFailuresTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL, arm=ArmChoice.kUR10e, meshcat_port_number=None
        )
        cls.grasp_plan = cls.production.plan_grasp(top_down_grasp)

    def test_needs_a_grasp_plan1(self):
        """
        Planning the placement needs a grasp.
        """
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL, arm=ArmChoice.kUR10e, meshcat_port_number=None
        )
        with self.assertRaises(ValueError):
            production.plan_placement()

    def test_no_place_pose_lists_every_face1(self):
        """
        When only the tote's face is allowed and the gripper must rise 10 cm
        above the upright box, the UR10e's wrist reaches the shelf above at
        every yaw. The error lists each face and why it failed.
        """
        region = self.production.placement_region
        tote_face = PlacementRegion.face_down(
            region.stable_faces(self.production.object_geometry),
            self.production.X_WorldObject.rotation(),
        )
        narrowed = PlacementRegion.box_on_shelf(
            region.center(),
            region.bounding_box()[1] - region.bounding_box()[0],
            allowed_faces=[tote_face.index],
        )
        with self.assertRaises(RuntimeError) as context:
            plan_placement_for_arm(
                self.production,
                self.grasp_plan,
                region=narrowed,
                pre_place_height=0.10,
                n_positions=1,
            )
        message = str(context.exception)
        self.assertIn("ur10e found no place pose", message)
        self.assertIn(f"face {tote_face.index}", message)
        self.assertIn("collision", message)
        self.assertIn("grasp: a finger pad touches this face", message)
        self.assertIn("not allowed by the region", message)

    def test_region_out_of_reach1(self):
        """
        A region far from the arm fails for reach.
        """
        far = PlacementRegion.box_on_shelf([3.0, 0.0, 1.01], [0.3, 0.2, 0.12])
        with self.assertRaises(RuntimeError) as context:
            plan_placement_for_arm(
                self.production, self.grasp_plan, region=far, n_positions=1
            )
        self.assertIn("reach", str(context.exception))

    def test_custom_region1(self):
        """
        A placement region passed to the constructor is used, drawn and kept
        in the target description.
        """
        region = PlacementRegion.box_on_shelf([0.2, 0.55, 1.01], [0.2, 0.2, 0.12])
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL,
            arm=ArmChoice.kUR10e,
            meshcat_port_number=None,
            placement_region=region,
        )
        self.assertIs(production.placement_region, region)
        self.assertIs(production.target.placement_region, region)
        self.assertIs(production.placement_region_box(), region.positions)
        np.testing.assert_allclose(
            production.placement_region_center, [0.2, 0.55, 1.01]
        )


class TurnedFirstJointTest(unittest.TestCase):
    def test_turns_wraps_and_skips1(self):
        """
        This test verifies that the first joint is turned by the wrapped angle,
        brought back within its limits by a whole turn when that works, and
        that the seed is skipped (None) when no whole turn brings it back, as
        on the G1's shoulder (-3.0892 to 2.6704 rad).
        """
        q = np.array([0.5, 1.0])
        np.testing.assert_allclose(
            turned_first_joint(q, 0.3, -np.pi, np.pi), [0.8, 1.0]
        )
        # 0.5 + 3.0 = 3.5 > pi, so a whole turn back
        np.testing.assert_allclose(
            turned_first_joint(q, 3.0, -np.pi, np.pi), [3.5 - 2 * np.pi, 1.0]
        )
        np.testing.assert_allclose(q, [0.5, 1.0])  # q itself is unchanged

        spec = ARM_SPECS[ArmChoice.kUnitreeG1RightArm]
        lower, upper = spec.lower_limits[0], spec.upper_limits[0]
        # 2.0 + 1.0 = 3.0 > 2.6704; 3.0 - 2 pi = -3.283 < -3.0892
        self.assertIsNone(turned_first_joint([2.0, 0.0], 1.0, lower, upper))
        np.testing.assert_allclose(
            turned_first_joint([2.0, 0.0], 0.5, lower, upper), [2.5, 0.0]
        )


if __name__ == "__main__":
    unittest.main()
