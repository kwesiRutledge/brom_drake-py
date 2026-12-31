"""
Description
-----------
Tests for the WarehouseLogistics1 scene: it builds for every arm, every arm
is mounted at the same pose on the pedestal, the object settles in the tote
while the arm holds still, and the tote and the placement region are within
reach of every arm.
"""

import unittest

import numpy as np
from pydrake.all import (
    RigidTransform,
    RollPitchYaw,
    RotationMatrix,
    Simulator,
)

# Internal Imports
from brom_drake.productions.pick_and_place.warehouse_logistics1 import SUGAR_BOX_URL
from brom_drake.productions.all import WarehouseLogistics1
from brom_drake.productions.ids import ProductionID
from brom_drake.stations.classical import ARM_SPECS, ArmChoice

SETTLE_TIME = 0.5  # s
SETTLED_SPEED = 0.01  # m/s
START_CLEARANCE = 0.08  # m, between the robot and the scene at the start

# The gripper base pointing straight down, its fingers closing across world y
R_TopDown = RollPitchYaw(np.pi, 0.0, np.pi / 2.0)


class WarehouseLogistics1SceneTest(unittest.TestCase):
    """
    Builds the production once per arm, then simulates it for SETTLE_TIME
    with the arm holding its start configuration.
    """

    @classmethod
    def setUpClass(cls):
        cls.runs = {}
        for arm in WarehouseLogistics1.supported_arms:
            production = WarehouseLogistics1(
                path_to_object=SUGAR_BOX_URL, arm=arm, meshcat_port_number=None
            )
            diagram, diagram_context = production.add_cast_and_build(with_watcher=False)
            plant = production.plant
            plant_context = plant.GetMyContextFromRoot(diagram_context)

            run = {
                "production": production,
                "X_WorldBaseLink": plant.GetFrameByName(
                    "base_link", production.arm
                ).CalcPoseInWorld(plant_context),
                "q_arm_start": plant.GetPositions(plant_context, production.arm),
                "robot_scene_pairs_at_start": cls.robot_scene_pairs_within(
                    production, diagram_context, START_CLEARANCE
                ),
            }

            Simulator(diagram, diagram_context).AdvanceTo(SETTLE_TIME)

            run["q_arm_end"] = plant.GetPositions(plant_context, production.arm)
            run["X_WorldObject_end"] = plant.EvalBodyPoseInWorld(
                plant_context, production.object_body
            )
            run["object_speed_end"] = np.linalg.norm(
                plant.EvalBodySpatialVelocityInWorld(
                    plant_context, production.object_body
                ).translational()
            )
            cls.runs[arm] = run

    @staticmethod
    def robot_scene_pairs_within(production, diagram_context, distance):
        """
        The (robot body, scene body) pairs closer than ``distance``, where
        the robot is the arm and its gripper.
        """
        plant = production.plant
        query_object = production.scene_graph.get_query_output_port().Eval(
            production.scene_graph.GetMyContextFromRoot(diagram_context)
        )
        inspector = query_object.inspector()
        robot = {production.arm, production.station.gripper}

        pairs = []
        for result in query_object.ComputeSignedDistancePairwiseClosestPoints(distance):
            body_A = plant.GetBodyFromFrameId(inspector.GetFrameId(result.id_A))
            body_B = plant.GetBodyFromFrameId(inspector.GetFrameId(result.id_B))
            A_is_robot = body_A.model_instance() in robot
            B_is_robot = body_B.model_instance() in robot
            if A_is_robot != B_is_robot:
                pairs.append((body_A.name(), body_B.name(), result.distance))
        return pairs

    def test_builds_for_every_arm1(self):
        """
        This test verifies that the production builds for every arm, with the
        arm's joint count from the registry.
        """
        for arm, run in self.runs.items():
            with self.subTest(arm=arm):
                production = run["production"]
                self.assertEqual(
                    production.plant.num_actuated_dofs(production.arm),
                    ARM_SPECS[arm].num_dofs,
                )
                self.assertEqual(
                    production.start_configuration.shape, (ARM_SPECS[arm].num_dofs,)
                )

    def test_every_arm_on_pedestal_top1(self):
        """
        This test verifies that every arm's base_link is at the top of the
        pedestal, the same pose for every arm.
        """
        X_WorldPedestalTop = RigidTransform([0.0, 0.0, 0.70])
        for arm, run in self.runs.items():
            with self.subTest(arm=arm):
                self.assertTrue(
                    run["X_WorldBaseLink"].IsNearlyEqualTo(X_WorldPedestalTop, 1e-12)
                )

    def test_object_settles_in_tote1(self):
        """
        This test verifies that the object comes to rest inside the tote
        within SETTLE_TIME, close to where it started.
        """
        for arm, run in self.runs.items():
            with self.subTest(arm=arm):
                production = run["production"]
                self.assertLess(run["object_speed_end"], SETTLED_SPEED)

                p_end = run["X_WorldObject_end"].translation()
                p_start = production.X_WorldObject.translation()
                np.testing.assert_allclose(p_end[:2], p_start[:2], atol=5e-3)
                # It starts object_drop_clearance above the floor and falls onto it
                self.assertAlmostEqual(
                    p_end[2],
                    p_start[2] - production.object_drop_clearance,
                    delta=1e-3,
                )

    def test_arm_holds_still1(self):
        """
        This test verifies that the arm does not move while the object settles.
        """
        for arm, run in self.runs.items():
            with self.subTest(arm=arm):
                np.testing.assert_allclose(
                    run["q_arm_end"], run["q_arm_start"], atol=1e-6
                )

    def test_start_pose_reached1(self):
        """
        This test verifies that the start configuration puts the end effector
        at the default start pose: the same pose above the pedestal for every arm.
        """
        for arm, run in self.runs.items():
            with self.subTest(arm=arm):
                production = run["production"]
                X_reached = production.solve_forward_kinematics_problem_for_arm(
                    production.start_configuration
                )
                X_expected = (
                    production.X_WorldPedestalTop @ WarehouseLogistics1.X_PedestalHome
                )
                self.assertTrue(X_reached.IsNearlyEqualTo(X_expected, 1e-3))

    def test_start_is_clear_of_scene1(self):
        """
        This test verifies that, at the start, the arm and gripper are at
        least START_CLEARANCE from the scene (pedestal, conveyor, tote,
        object, shelf rack and floor).
        """
        for arm, run in self.runs.items():
            with self.subTest(arm=arm):
                self.assertEqual(run["robot_scene_pairs_at_start"], [])

    def test_tote_and_region_within_reach1(self):
        """
        This test verifies that every arm can put its gripper base straight
        above the object in the tote and above the placement region (ignoring
        collisions), so the scene fits the shortest-reach arm.
        """
        for arm, run in self.runs.items():
            production = run["production"]
            object_top = production.X_WorldObject.translation() + [0.0, 0.0, 0.17]
            region_top = production.placement_region_center + [0.0, 0.0, 0.17]
            for name, p_target in (("tote", object_top), ("region", region_top)):
                with self.subTest(arm=arm, target=name):
                    production.solve_pose_ik_problem(
                        RigidTransform(R_TopDown, p_target),
                        frame_name="robotiq_arg2f_base_link",
                    )


class WarehouseLogistics1ConstructionTest(unittest.TestCase):
    """
    Tests that do not need the production to be built.
    """

    def test_arm_given_as_string1(self):
        """
        This test verifies that the arm can be given by its value.
        """
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL,
            arm="kinova_gen3_6dof",
            meshcat_port_number=None,
        )
        self.assertEqual(production.arm_choice, ArmChoice.kKinovaGen3_6dof)

    def test_refuses_the_humanoid1(self):
        """
        This test verifies that the production refuses an arm that does not
        mount on its pedestal (the Unitree G1), naming the arms it takes.
        """
        with self.assertRaisesRegex(ValueError, "cannot be built with"):
            WarehouseLogistics1(
                path_to_object=SUGAR_BOX_URL,
                arm=ArmChoice.kUnitreeG1RightArm,
                meshcat_port_number=None,
            )

    def test_pedestal_pose_moves_arm1(self):
        """
        This test verifies that the arm is mounted at the pedestal's position
        and yaw, and that the default start pose moves with the pedestal.
        """
        position, yaw = [0.1, 0.05, 0.6], 0.5
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL,
            arm=ArmChoice.kKinovaGen3_7dof,
            pedestal_position=position,
            pedestal_yaw=yaw,
            meshcat_port_number=None,
        )
        X_expected = RigidTransform(RollPitchYaw(0.0, 0.0, yaw), position)
        self.assertTrue(production.X_WorldPedestalTop.IsNearlyEqualTo(X_expected, 0.0))
        self.assertTrue(production.station.X_WorldBase.IsNearlyEqualTo(X_expected, 0.0))
        self.assertTrue(
            production.start_pose.IsNearlyEqualTo(
                X_expected @ WarehouseLogistics1.X_PedestalHome, 1e-12
            )
        )

    def test_subclass_object_orientations1(self):
        """
        This test verifies that a subclass's object_orientations sets the
        object's default orientation.
        """
        R_tilted = RotationMatrix.MakeXRotation(np.pi / 2.0)

        class TiltedBox(WarehouseLogistics1):
            object_orientations = {SUGAR_BOX_URL: R_tilted}

        production = TiltedBox(path_to_object=SUGAR_BOX_URL, meshcat_port_number=None)
        self.assertTrue(
            production.X_WorldObject.rotation().IsNearlyEqualTo(R_tilted, 1e-12)
        )

    def test_default_object_pose1(self):
        """
        This test verifies that the default sugar box is centered in the tote,
        standing on a long, narrow face (its 39 mm thickness across world y),
        with its lowest point just above the tote's floor.
        """
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL, meshcat_port_number=None
        )
        X = production.X_WorldObject
        np.testing.assert_allclose(
            X.translation()[:2], WarehouseLogistics1.conveyor_center_xy
        )
        # The model's z axis (its thickness) points along world y
        z_axis = X.rotation().matrix()[:, 2]
        np.testing.assert_allclose(np.abs(z_axis), [0.0, 1.0, 0.0], atol=1e-12)
        self.assertAlmostEqual(
            production.object_geometry.lowest_point_height(X),
            production.tote_floor_height + production.object_drop_clearance,
        )

    def test_given_object_pose_is_kept1(self):
        """
        This test verifies that a given object pose is used as is.
        """
        X_WorldObject = RigidTransform([0.05, -0.5, 0.9])
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL,
            X_WorldObject=X_WorldObject,
            meshcat_port_number=None,
        )
        self.assertTrue(production.X_WorldObject.IsExactlyEqualTo(X_WorldObject))

    def test_placement_region_on_middle_shelf1(self):
        """
        This test verifies that the placement region sits on the middle shelf
        and contains its center.
        """
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL, meshcat_port_number=None
        )
        region = production.placement_region_box()
        center = production.placement_region_center
        self.assertTrue(region.PointInSet(center))
        self.assertAlmostEqual(
            center[2] - production.placement_region_size[2] / 2.0,
            production.shelf_levels[1],
        )
        self.assertTrue(production.target.goal_region.PointInSet(center))

    def test_invalid_arguments1(self):
        """
        This test verifies that bad arguments raise ValueError with a message
        naming the problem.
        """
        cases = [
            ({"arm": "ur5"}, "ur5"),
            ({"pedestal_position": [0.0, 0.0, 0.0]}, "above the floor"),
            ({"pedestal_position": [0.0, 0.0]}, "3 values"),
            ({"start_configuration": np.zeros(7)}, "7 joints; ur10e has 6"),
        ]
        for kwargs, message in cases:
            with self.subTest(kwargs=kwargs):
                with self.assertRaisesRegex(ValueError, message):
                    WarehouseLogistics1(
                        path_to_object=SUGAR_BOX_URL, meshcat_port_number=None, **kwargs
                    )

    def test_script_needs_a_motion_plan1(self):
        """
        This test verifies that build_script says the motions must be planned
        first (by easy_cast_and_build), since its timeouts come from them.
        """
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL, meshcat_port_number=None
        )
        with self.assertRaisesRegex(ValueError, "easy_cast_and_build"):
            production.build_script()

    def test_id_and_cameras1(self):
        """
        This test verifies the production's ID and its default cameras.
        """
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL, meshcat_port_number=None
        )
        self.assertEqual(production.id, ProductionID.kWarehouseLogistics1)
        self.assertEqual(
            [camera.name for camera in production.default_cameras()],
            ["cell", "tote", "shelf"],
        )


if __name__ == "__main__":
    unittest.main()
