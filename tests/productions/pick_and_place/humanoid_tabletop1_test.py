"""
Description
-----------
Tests HumanoidTabletop1: the scene (the G1 standing at the table, the soup can
upright on it, the placement region on the table top), its Scenario checks,
and a full headless run with the starter's grasp and planner, which places the
can (placement_success) and reports the metrics Saphira compares.
"""

import json
import unittest

import numpy as np
from pydrake.all import RigidTransform, Simulator

from brom_drake.productions.all import HumanoidTabletop1, WarehouseLogistics1
from brom_drake.productions.ids import ProductionID
from brom_drake.productions.pick_and_place.humanoid_tabletop1 import (
    HUMANOID_TABLETOP1_METRICS,
    SOUP_CAN_URL,
)
from brom_drake.productions.starters import humanoid_tabletop1 as starter
from brom_drake.productions.types.base.scenario import ScenarioError
from brom_drake.productions.types.pick_and_place import PickAndPlaceScriptState
from brom_drake.robots.humanoids import G1_STANDING_PELVIS_HEIGHT
from brom_drake.stations.classical import ArmChoice, UnitreeG1RightArmStation

#: How long the can is left to settle on the table (s)
SETTLE_TIME = 0.5

#: How far the robot must be from the scene at the start (m)
START_CLEARANCE = 0.01


class HumanoidTabletop1SceneTest(unittest.TestCase):
    """
    Builds the production once, then simulates it for SETTLE_TIME with the arm
    holding its start configuration.
    """

    @classmethod
    def setUpClass(cls):
        cls.production = production = HumanoidTabletop1(meshcat_port_number=None)
        diagram, diagram_context = production.add_cast_and_build(with_watcher=False)
        plant = production.plant
        plant_context = plant.GetMyContextFromRoot(diagram_context)
        cls.X_WorldPelvis = plant.GetFrameByName(
            "pelvis", production.arm
        ).CalcPoseInWorld(plant_context)
        cls.q_start = plant.GetPositions(plant_context, production.arm)
        cls.start_clearance = production.scene_clearance(
            production.start_configuration,
            X_WorldObject=production.X_WorldObject,
            object_is_obstacle=True,
        )

        Simulator(diagram, diagram_context).AdvanceTo(SETTLE_TIME)
        cls.q_end = plant.GetPositions(plant_context, production.arm)
        cls.X_WorldObject_end = plant.EvalBodyPoseInWorld(
            plant_context, production.object_body
        )

    def test_robot_and_id(self):
        """The G1's station, its right arm's 7 joints, and the production's ID."""
        production = self.production
        self.assertIsInstance(production.station, UnitreeG1RightArmStation)
        self.assertEqual(production.arm_choice, ArmChoice.kUnitreeG1RightArm)
        self.assertEqual(production.plant.num_positions(production.arm), 7)
        self.assertEqual(production.id, ProductionID.kHumanoidTabletop1)
        self.assertEqual(production.path_to_object, SOUP_CAN_URL)

    def test_g1_stands_at_the_origin(self):
        """The pelvis is at standing height above the origin, facing +x."""
        self.assertTrue(
            self.X_WorldPelvis.IsNearlyEqualTo(
                RigidTransform([0.0, 0.0, G1_STANDING_PELVIS_HEIGHT]), 1e-12
            )
        )

    def test_can_stands_on_the_table_and_settles(self):
        """The can starts upright at the pick spot, and stays there, upright."""
        production = self.production
        X_start = production.X_WorldObject
        # The can's axis (its model's y axis) points up
        np.testing.assert_allclose(X_start.rotation().col(1), [0, 0, 1], atol=1e-12)
        np.testing.assert_allclose(X_start.translation()[:2], production.pick_xy)
        lowest = production.object_geometry.lowest_point_height(X_start)
        self.assertAlmostEqual(
            lowest, production.table_height + production.object_drop_clearance, 9
        )

        X_end = self.X_WorldObject_end
        np.testing.assert_allclose(
            X_end.translation()[:2], X_start.translation()[:2], atol=2e-3
        )
        self.assertGreater(X_end.rotation().col(1)[2], np.cos(np.deg2rad(2.0)))

    def test_arm_holds_its_start_pose(self):
        """The start configuration reaches the start pose, and the arm stays
        there, clear of the table and the can."""
        production = self.production
        X_reached = production.solve_forward_kinematics_problem_for_arm(
            production.start_configuration
        )
        self.assertTrue(
            X_reached.IsNearlyEqualTo(
                production.X_WorldPedestalTop @ HumanoidTabletop1.X_PedestalHome, 1e-3
            )
        )
        np.testing.assert_allclose(self.q_end, self.q_start, atol=1e-3)
        self.assertGreater(self.start_clearance, START_CLEARANCE)

    def test_placement_region_on_the_table(self):
        """The region rests on the table top, to the left of the can, and asks
        for the can to stand on the face it starts on."""
        production = self.production
        lower, upper = production.placement_region.bounding_box()
        self.assertAlmostEqual(lower[2], production.table_height, places=9)
        np.testing.assert_allclose(
            (lower[:2] + upper[:2]) / 2.0, production.placement_region_center_xy
        )
        # Clear of the can (66 mm across) at its start
        self.assertGreater(lower[1], production.pick_xy[1] + 0.033)
        self.assertEqual(len(production.placement_region.allowed_faces), 1)

    def test_g1_body_is_an_obstacle(self):
        """The G1's still bodies (torso, head, legs, left arm) are obstacles
        for the right arm, which moves."""
        production = self.production
        names = production.robot_obstacle_body_names()
        for name in ["torso_link", "head_link", "left_elbow_link", "pelvis"]:
            self.assertIn(name, names)
        for name in HumanoidTabletop1.right_arm_link_names:
            self.assertNotIn(name, names)
        # Folding the right forearm into the chest touches the torso
        q = np.array(production.start_configuration)
        q[0], q[1], q[3] = -0.3, 0.6, 2.0
        self.assertLess(production.scene_clearance(q, max_distance=0.05), 0.0)


class HumanoidTabletop1ConstructionTest(unittest.TestCase):
    def test_refuses_pedestal_arms(self):
        """Only the G1 can be built, and WarehouseLogistics1 still refuses it."""
        with self.assertRaisesRegex(ValueError, "cannot be built with"):
            HumanoidTabletop1(arm=ArmChoice.kUR10e, meshcat_port_number=None)
        self.assertNotIn(
            ArmChoice.kUnitreeG1RightArm, WarehouseLogistics1.supported_arms
        )

    def test_refuses_pedestal_arguments(self):
        """The G1 stands at the origin with its Dex1-1: no pedestal or gripper."""
        for kwargs in [
            {"pedestal_position": [0.0, 0.0, 0.5]},
            {"pedestal_yaw": 1.0},
            {"gripper_type": None},
        ]:
            with self.subTest(kwargs=kwargs):
                with self.assertRaisesRegex(TypeError, "does not take"):
                    HumanoidTabletop1(meshcat_port_number=None, **kwargs)
        accepted = HumanoidTabletop1.accepted_arguments()
        for name in HumanoidTabletop1.refused_arguments:
            self.assertNotIn(name, accepted)
        self.assertIn("placement_faces", accepted)

    def test_placement_faces(self):
        """placement_faces must be a known choice and not come with a region."""
        with self.assertRaisesRegex(ValueError, "placement_faces must be"):
            HumanoidTabletop1(meshcat_port_number=None, placement_faces="top")
        region = HumanoidTabletop1(meshcat_port_number=None).placement_region
        with self.assertRaisesRegex(ValueError, "not both"):
            HumanoidTabletop1(
                meshcat_port_number=None,
                placement_region=region,
                placement_faces="all",
            )
        production = HumanoidTabletop1(meshcat_port_number=None, placement_faces="all")
        self.assertIsNone(production.placement_region.allowed_faces)

    def test_metrics_need_a_run(self):
        """metrics() asks for a run first."""
        production = HumanoidTabletop1(meshcat_port_number=None)
        with self.assertRaisesRegex(ValueError, "evaluate_placement"):
            production.metrics()

    def test_scenario_checks(self):
        """The defaults pass; an object off the table, a region off the table
        top and a start configuration outside the joint limits do not."""
        Scenario = HumanoidTabletop1.Scenario
        Scenario.validate({})
        Scenario.validate(
            {
                "placement_center": [0.3, -0.05, 0.74],
                "placement_size": [0.12, 0.12, 0.12],
                "start_configuration": [0.0] * 7,
            }
        )
        for values, message in [
            (
                {"X_WorldObject": {"xyz": [0.40, -0.20, 0.73], "rpy": [0, 0, 0]}},
                "X_WorldObject",
            ),
            (
                {"start_pose": {"xyz": [0.25, -0.15, 0.60], "rpy": [3.14, 0, 0]}},
                "start_pose",
            ),
            ({"placement_center": [0.25, -0.20, 0.74]}, "covers the object's start"),
            ({"placement_yaw_range": [1.0, -1.0]}, "greater than the maximum"),
            (
                # Upright, the can's center is 50.5 mm above its lowest point
                {"X_WorldObject": {"xyz": [0.25, -0.22, 0.70], "rpy": [1.5708, 0, 0]}},
                "inside the table",
            ),
            (
                {"X_WorldObject": {"xyz": [0.29, -0.22, 0.74], "rpy": [1.5708, 0, 0]}},
                "X_WorldObject",
            ),
            ({"placement_center": [0.25, 0.0, 0.80]}, "not on the table top"),
            (
                {
                    "placement_center": [0.22, 0.05, 0.74],
                    "placement_size": [0.40, 0.14, 0.12],
                },
                "does not fit on",
            ),
            (
                {"start_configuration": [0.0, 0.0, 0.0, -1.5, 0.0, 0.0, 0.0]},
                r"start_configuration\[3\]: -1.5 is outside",
            ),
        ]:
            with self.subTest(message=message):
                with self.assertRaisesRegex(ScenarioError, message):
                    Scenario.validate(values)

    def test_scenario_values_build(self):
        """Scenario values become constructor arguments that build."""
        kwargs = HumanoidTabletop1.Scenario.constructor_kwargs(
            {"placement_center": [0.3, -0.05, 0.74], "grasp_gripper_command": [0.8]}
        )
        production = HumanoidTabletop1(meshcat_port_number=None, **kwargs)
        np.testing.assert_allclose(production.placement_region_center[:2], [0.3, -0.05])
        np.testing.assert_allclose(production.grasp_gripper_command, [0.8])


class HumanoidTabletop1RunTest(unittest.TestCase):
    def test_starter_places_the_can(self):
        """
        The starter's top-down grasp and RRT-Connect planner place the can:
        the script ends in kDone, placement_success is True, and the metrics
        have every name Saphira compares, with values that fit the run.
        """
        production = HumanoidTabletop1(meshcat_port_number=None)
        planning_algorithm, carry_planning_algorithm = starter.make_planner(production)
        diagram, diagram_context = production.easy_cast_and_build(
            planning_algorithm,
            starter.make_grasp_selection(production),
            with_watcher=False,
            carry_planning_algorithm=carry_planning_algorithm,
        )
        # The file written at build time already has the scene
        metadata = json.loads(production.metadata_path.read_text())
        self.assertEqual(
            metadata["pelvis_position"], [0.0, 0.0, G1_STANDING_PELVIS_HEIGHT]
        )
        self.assertNotIn("pedestal_position", metadata)
        self.assertNotIn("pedestal_yaw", metadata)
        self.assertEqual(metadata["table"]["height"], production.table_height)

        simulator = Simulator(diagram, diagram_context)
        production.add_termination_monitor(simulator)
        simulator.AdvanceTo(production.time_limit)

        self.assertTrue(production.evaluate_placement(diagram_context))
        self.assertEqual(
            production.script_state(diagram_context), PickAndPlaceScriptState.kDone
        )
        self.assertIsNone(production.failed_state)

        metrics = starter.saphira_metrics(production)
        self.assertEqual(set(metrics), set(HUMANOID_TABLETOP1_METRICS))
        self.assertIs(starter.SAPHIRA_METRICS, HUMANOID_TABLETOP1_METRICS)
        self.assertEqual(metrics["Pick and Place: Placement Success"], 1.0)
        self.assertLess(metrics["Pick and Place: Distance to Region Center"], 0.05)
        self.assertGreater(metrics["Pick and Place: Min Path Clearance"], 0.0)
        self.assertLess(metrics["Pick and Place: Carry Tilt"], np.deg2rad(5.0))
        t_done = next(
            t
            for t, state in production.dispenser.state_log
            if state == PickAndPlaceScriptState.kDone
        )
        self.assertEqual(metrics["Pick and Place: Task Time"], t_done)
        self.assertLessEqual(t_done, diagram_context.get_time())

        # After the run, the file also has the metrics
        metadata = json.loads(production.metadata_path.read_text())
        self.assertEqual(metadata["table"]["height"], production.table_height)
        self.assertEqual(metadata["metrics"], metrics)
        self.assertTrue(metadata["placement_success"])

    def test_failed_run_reports_the_time_limit(self):
        """
        A run that cannot hold the can (the gripper never closes) fails, and
        its metrics report no success and the time limit as its task time.
        """
        production = HumanoidTabletop1(
            meshcat_port_number=None, grasp_gripper_command=[0.0]
        )
        planning_algorithm, carry_planning_algorithm = starter.make_planner(production)
        diagram, diagram_context = production.easy_cast_and_build(
            planning_algorithm,
            starter.make_grasp_selection(production),
            with_watcher=False,
            carry_planning_algorithm=carry_planning_algorithm,
        )
        simulator = Simulator(diagram, diagram_context)
        production.add_termination_monitor(simulator)
        simulator.AdvanceTo(production.time_limit)

        self.assertFalse(production.evaluate_placement(diagram_context))
        self.assertIsNotNone(production.failed_state)
        metrics = production.metrics()
        self.assertEqual(metrics["Pick and Place: Placement Success"], 0.0)
        self.assertEqual(metrics["Pick and Place: Task Time"], production.time_limit)


if __name__ == "__main__":
    unittest.main()
