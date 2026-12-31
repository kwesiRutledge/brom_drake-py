"""
Description
-----------
Tests for plan_grasp_for_arm: a grasp selection algorithm's grasp of the
sugar box in WarehouseLogistics1's tote becomes arm configurations for every
arm, which reach the grasp and keep the arm clear of the scene.
"""

import unittest
from types import SimpleNamespace
from typing import get_type_hints

import numpy as np
from pydrake.all import Box, RigidTransform, RotationMatrix

# Internal Imports
from brom_drake.productions.pick_and_place.warehouse_logistics1 import SUGAR_BOX_URL
from brom_drake.productions.grasping.object_description import ObjectGeometry
from brom_drake.productions.pick_and_place import (
    GraspPlanningProduction,
    WarehouseLogistics1,
    plan_grasp_for_arm,
)
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical import ARM_SPECS, ArmChoice
from brom_drake.stations.classical import PEDESTAL_ARMS

GRASP_TOLERANCE = 2e-3  # m, the plan's "done when" tolerance

# Gripper base: z (approach) along the object's -x (down, as the box stands
# in the tote), fingers closing along the object's z (its 39 mm thickness).
R_ObjectGripper = RotationMatrix(np.column_stack([[0, -1, 0], [0, 0, 1], [-1, 0, 0]]))


def top_down_grasp(geometry: ObjectGeometry) -> RigidTransform:
    """
    One grasp pose: the point between the open finger pads (0.13 m along the
    gripper's z) 2.5 cm below the top of the standing sugar box.
    """
    box = next(s for s in geometry.collision_shapes if isinstance(s.shape, Box))
    top = box.X_ObjectShape.translation()[0] + box.shape.width() / 2.0
    return RigidTransform(R_ObjectGripper, [top - 0.025, 0.0, 0.0]) @ RigidTransform(
        [0.0, 0.0, -0.13]
    )


def top_down_grasp_with_pre_grasp(geometry: ObjectGeometry):
    """
    Three poses: 0.20 m and 0.05 m back along the approach, then the grasp.
    """
    X_ObjectGrasp = top_down_grasp(geometry)
    return [
        X_ObjectGrasp @ RigidTransform([0.0, 0.0, -0.20]),
        X_ObjectGrasp @ RigidTransform([0.0, 0.0, -0.05]),
        X_ObjectGrasp,
    ]


def robot_clearance_from_fixtures(production, q_list):
    """
    For each arm configuration, the smallest distance between the arm (or its
    gripper) and the scene's fixtures, in a built copy of the production.
    """
    diagram, diagram_context = production.add_cast_and_build(with_watcher=False)
    plant = production.plant
    plant_context = plant.GetMyContextFromRoot(diagram_context)
    scene_graph_context = production.scene_graph.GetMyContextFromRoot(diagram_context)
    robot = {production.arm, production.station.gripper}
    fixtures = set(production.fixture_model_indices.values())

    clearances = []
    for q in q_list:
        plant.SetPositions(plant_context, production.arm, q)
        query_object = production.scene_graph.get_query_output_port().Eval(
            scene_graph_context
        )
        inspector = query_object.inspector()
        closest = np.inf
        for result in query_object.ComputeSignedDistancePairwiseClosestPoints(1.0):
            A = plant.GetBodyFromFrameId(inspector.GetFrameId(result.id_A))
            B = plant.GetBodyFromFrameId(inspector.GetFrameId(result.id_B))
            A_robot, B_robot = A.model_instance() in robot, B.model_instance() in robot
            A_fixture = A.model_instance() in fixtures
            B_fixture = B.model_instance() in fixtures
            if (A_robot and B_fixture) or (B_robot and A_fixture):
                closest = min(closest, result.distance)
        clearances.append(closest)
    return clearances


class PlanGraspForEveryArmTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.runs = {}
        for arm in PEDESTAL_ARMS:
            production = WarehouseLogistics1(
                path_to_object=SUGAR_BOX_URL, arm=arm, meshcat_port_number=None
            )
            plan = production.plan_grasp(top_down_grasp)
            cls.runs[arm] = (production, plan)

    def assert_reaches(self, production, q, X_target, frame):
        X = production.solve_forward_kinematics_problem_for_arm(q, frame)
        self.assertLess(
            np.linalg.norm(X.translation() - X_target.translation()), GRASP_TOLERANCE
        )
        self.assertTrue(X.rotation().IsNearlyEqualTo(X_target.rotation(), 1e-2))

    def test_grasp_is_reached1(self):
        """
        Forward kinematics on the grasp configuration puts the gripper base
        within 2 mm of the planned grasp pose, for every arm.
        """
        for arm, (production, plan) in self.runs.items():
            with self.subTest(arm=arm):
                self.assertEqual(plan.gripper_frame_name, "robotiq_arg2f_base_link")
                self.assertEqual(plan.q_grasp.shape, (ARM_SPECS[arm].num_dofs,))
                self.assert_reaches(
                    production,
                    plan.q_grasp,
                    plan.X_WorldGripper_grasp,
                    plan.gripper_frame_name,
                )

    def test_grasp_pose_is_placed_on_the_object1(self):
        """
        The planned grasp is the algorithm's pose placed at the object's pose,
        the same for every arm.
        """
        for arm, (production, plan) in self.runs.items():
            with self.subTest(arm=arm):
                X_expected = production.X_WorldObject @ top_down_grasp(
                    production.object_geometry
                )
                self.assertTrue(
                    plan.X_WorldGripper_grasp.IsNearlyEqualTo(X_expected, 1e-12)
                )
                self.assertTrue(
                    plan.X_ObjectGripper_grasp.IsNearlyEqualTo(
                        top_down_grasp(production.object_geometry), 1e-12
                    )
                )

    def test_automatic_pre_grasp_and_lift1(self):
        """
        One grasp pose gets a pre-grasp 0.10 m back along the approach axis
        (straight up here) and a lift 0.15 m above, both reached by the arm.
        """
        for arm, (production, plan) in self.runs.items():
            with self.subTest(arm=arm):
                self.assertEqual(len(plan.q_approach), 2)
                p_grasp = plan.X_WorldGripper_grasp.translation()
                np.testing.assert_allclose(
                    plan.X_WorldGripper_trajectory[0].translation(),
                    p_grasp + [0.0, 0.0, 0.10],
                    atol=1e-12,
                )
                np.testing.assert_allclose(
                    plan.X_WorldGripper_lift.translation(),
                    p_grasp + [0.0, 0.0, 0.15],
                    atol=1e-12,
                )
                self.assert_reaches(
                    production,
                    plan.q_approach[0],
                    plan.X_WorldGripper_trajectory[0],
                    plan.gripper_frame_name,
                )
                self.assert_reaches(
                    production,
                    plan.q_lift,
                    plan.X_WorldGripper_lift,
                    plan.gripper_frame_name,
                )

    def test_configurations_are_clear_of_the_scene1(self):
        """
        Inverse kinematics ignores collisions, but every configuration in the
        plan keeps the arm and gripper clear of the pedestal, conveyor, tote
        and shelf rack. (Without trying the start pose with the wrist turned
        half a turn, the UR10e reached this grasp through the conveyor.)
        The plan is also recorded in the production's metadata.
        """
        for arm, (production, plan) in self.runs.items():
            with self.subTest(arm=arm):
                clearances = robot_clearance_from_fixtures(
                    production, plan.q_approach + [plan.q_lift]
                )
                self.assertGreater(min(clearances), 0.02, clearances)
                self.assertEqual(
                    production._metadata["grasp_plan"]["q_lift"], plan.q_lift.tolist()
                )

    def test_consecutive_configurations_are_close1(self):
        """
        Seeding each pose with the previous solution keeps the arm on one
        joint solution: no joint moves more than 0.5 rad between consecutive
        configurations.
        """
        for arm, (production, plan) in self.runs.items():
            with self.subTest(arm=arm):
                qs = plan.q_approach + [plan.q_lift]
                for q_a, q_b in zip(qs, qs[1:]):
                    self.assertLess(np.max(np.abs(q_b - q_a)), 0.5)

    def test_gripper_command1(self):
        """
        The plan carries the production's grasp gripper command.
        """
        production, plan = self.runs[ArmChoice.kUR10e]
        np.testing.assert_array_equal(plan.grasp_gripper_command, [0.8])


class PlanGraspOptionsTest(unittest.TestCase):
    def test_production_type_annotation1(self):
        self.assertIs(
            get_type_hints(plan_grasp_for_arm)["production"], GraspPlanningProduction
        )

    def test_given_pre_grasp_poses_are_kept1(self):
        """
        When the algorithm returns several poses, no pre-grasp is added.
        """
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL,
            arm=ArmChoice.kKinovaGen3_7dof,
            meshcat_port_number=None,
        )
        plan = plan_grasp_for_arm(production, top_down_grasp_with_pre_grasp)
        self.assertEqual(len(plan.q_approach), 3)
        self.assertEqual(len(plan.X_ObjectGripper_trajectory), 3)

    def test_unreachable_pose_names_the_arm_and_pose1(self):
        """
        A grasp the arm cannot reach raises an error naming the arm, the pose
        and where it is.
        """
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL,
            arm=ArmChoice.kKinovaGen3_6dof,
            meshcat_port_number=None,
        )
        production.n_ik_initial_guesses = 3
        with self.assertRaisesRegex(
            RuntimeError,
            r"kinova_gen3_6dof cannot reach grasp pose 1 of 2 at \[3\.000, ",
        ):
            plan_grasp_for_arm(
                production,
                lambda geometry: RigidTransform(),
                X_WorldObject=RigidTransform([3.0, 0.0, 1.0]),
            )

    def test_custom_gripper_command1(self):
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL,
            grasp_gripper_command=[0.55],
            meshcat_port_number=None,
        )
        np.testing.assert_array_equal(production.grasp_gripper_command, [0.55])

    def test_gripper_without_pads_is_rejected1(self):
        production = SimpleNamespace(gripper_type=GripperType.NoGripper)
        with self.assertRaisesRegex(ValueError, "finger pads"):
            plan_grasp_for_arm(production, top_down_grasp)


if __name__ == "__main__":
    unittest.main()
