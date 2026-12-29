"""
Description
-----------
Tests CornellTech2: the obstacle, the two roles, and the plan's "done when":
the default planner (RRT-Connect through OfflinePlannerAdapter) reaches the goal
with each of the three trackers (default, ideal and, if installed, ARMOUR), and
CornellTech1 is unchanged.
"""

import importlib.util
import unittest

import numpy as np
from pydrake.all import Simulator

from brom_drake.all import CornellTech1, CornellTech2, IdealTracker
from brom_drake.motion_planning.systems import OfflinePlannerAdapter
from brom_drake.productions.catalog import get_production_info
from brom_drake.productions.motion_planning.online import make_collision_check
from brom_drake.stations.classical import KinovaGen3Station


def run(production: CornellTech2, tracker=None, planner=None):
    """Builds with the given performers, simulates the plan, returns the metrics."""
    diagram, context = production.easy_cast_and_build(planner=planner, tracker=tracker)
    simulator = Simulator(diagram, context)
    simulator.Initialize()
    simulator.AdvanceTo(production.simulation_duration)
    return production.metrics(simulator.get_context())


class CornellTech2SceneTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.production = CornellTech2(meshcat_port_number=None)
        cls.production.prepare_scene()
        cls.collides = staticmethod(make_collision_check(cls.production.station))

    def test_station_takes_torques(self):
        station = self.production.station
        self.assertTrue(station.HasInputPort("applied_arm_torque"))
        self.assertFalse(station.HasInputPort("desired_joint_positions"))

    def test_obstacle_blocks_the_straight_path_but_not_start_or_goal(self):
        """Test that the default pole forces a detour, with the ends clear."""
        q_start = self.production.start_configuration
        q_goal = self.production.goal_configuration
        self.assertFalse(self.collides(q_start))
        self.assertFalse(self.collides(q_goal))
        self.assertTrue(
            any(
                self.collides((1 - s) * q_start + s * q_goal)
                for s in np.linspace(0, 1, 80)
            )
        )

    def test_roles_and_catalog(self):
        names = [role.name for role in self.production.suggested_roles]
        self.assertEqual(names, ["OnlineMotionPlanner", "JointTrajectoryTracker"])
        info = get_production_info("CornellTech2")
        self.assertEqual(info.role_names, names)
        self.assertIsInstance(self.production.default_planner(), OfflinePlannerAdapter)

    def test_initial_state_is_in_the_plant_before_the_build(self):
        """Test that the beaker sits on the desk before anything is built."""
        plant = self.production.plant
        body = plant.get_body(
            plant.GetBodyIndices(self.production.beaker_model_index)[0]
        )
        np.testing.assert_allclose(
            plant.GetDefaultFloatingBaseBodyPose(body).translation(),
            self.production.pose_WorldBeaker.translation(),
        )

    def test_plan_execution_speed_is_refused(self):
        with self.assertRaisesRegex(TypeError, "plan_execution_speed"):
            CornellTech2(meshcat_port_number=None, plan_execution_speed=0.5)

    def test_simulation_duration_needs_a_plan(self):
        with self.assertRaises(RuntimeError):
            CornellTech2(meshcat_port_number=None).simulation_duration

    def test_simulation_duration_asks_a_replanning_planner(self):
        from pydrake.trajectories import PiecewisePolynomial

        from brom_drake.metrics import PlanningRecord

        class Replanner:
            def __init__(self, expected):
                self.expected, self.asked = expected, None
                first = PiecewisePolynomial.FirstOrderHold([0.0, 1.0], np.zeros((7, 2)))
                self.planning_records = [
                    PlanningRecord(
                        time=0.0, solve_time=0.1, succeeded=True, trajectory=first
                    )
                ]

            def expected_duration(self, q_start, goals):
                self.asked = (q_start, goals)
                return self.expected

        production = CornellTech2(meshcat_port_number=None)
        production.prepare_scene()  # the start configuration needs the finalized scene
        production.planner = Replanner(12.0)
        self.assertAlmostEqual(production.simulation_duration, 13.0)
        q_start, goals = production.planner.asked
        np.testing.assert_allclose(q_start, production.start_configuration)
        self.assertEqual(goals.shape, (1, len(production.goal_configuration)))
        # Never shorter than the plans already made
        production.planner = Replanner(0.2)
        self.assertAlmostEqual(production.simulation_duration, 2.0)


class CornellTech2TrackersTest(unittest.TestCase):
    """The default planner reaches the goal with each tracker."""

    def check_reaches_goal(self, metrics, joint_tolerance):
        self.assertEqual(metrics["Planning: Failed Plans"], 0)
        self.assertLess(metrics["Planning: Final Speed"], 1e-9)
        self.assertGreater(metrics["Planning: Planned Clearance"], 0.0)
        self.assertEqual(metrics["Execution: Time in Collision"], 0.0)
        self.assertLess(metrics["Execution: Peak Torque / Effort Limit"], 1.0)
        self.assertLess(metrics["Goal: Final Joint Error"], joint_tolerance)

    def test_default_tracker(self):
        metrics = run(CornellTech2(meshcat_port_number=None))
        self.check_reaches_goal(metrics, 1e-3)
        self.assertLess(metrics["Execution: Peak Joint Error"], 1e-2)

    def test_ideal_tracker(self):
        production = CornellTech2(meshcat_port_number=None)
        production.prepare_scene()
        metrics = run(
            production, tracker=IdealTracker(production.plant, production.arm)
        )
        self.check_reaches_goal(metrics, 1e-6)

    @unittest.skipUnless(
        importlib.util.find_spec("brom_robust_tracking_ideas"),
        "brom-robust-tracking-ideas is not installed",
    )
    def test_armour_tracker(self):
        from brom_robust_tracking_ideas.armour.performer import create_performer

        production = CornellTech2(meshcat_port_number=None)
        production.prepare_scene()
        tracker = create_performer(
            production.station.controller_plant, production.station.controller_arm
        )
        self.check_reaches_goal(run(production, tracker=tracker), 1e-2)

    def test_build_metadata_records_the_initial_state(self):
        production = CornellTech2(meshcat_port_number=None)
        production.easy_cast_and_build()
        report = production._metadata["initial_conditions"]
        arm_name = production.plant.GetModelInstanceName(production.arm)
        np.testing.assert_allclose(
            report["configurations"][arm_name]["positions"],
            production.start_configuration,
        )
        self.assertEqual(len(report["poses"]), 1)  # the beaker

    def test_metrics_without_a_context_use_the_last_sample(self):
        production = CornellTech2(meshcat_port_number=None)
        with_context = run(production)
        without = production.metrics()
        self.assertAlmostEqual(
            without["Goal: Final Joint Error"],
            with_context["Goal: Final Joint Error"],
            places=3,
        )


class CornellTech1UnchangedTest(unittest.TestCase):
    def test_cornell_tech1_keeps_its_built_in_controller(self):
        """Test that CornellTech1 still builds its station with the controller."""
        production = CornellTech1(meshcat_port_number=None)
        station = production.make_station()
        self.assertIsInstance(station, KinovaGen3Station)
        self.assertTrue(station.use_built_in_arm_controller)
        self.assertEqual(production.id.value, "CornellTech1")
        self.assertEqual(
            [role.name for role in production.suggested_roles], ["OfflineMotionPlanner"]
        )


if __name__ == "__main__":
    unittest.main()
