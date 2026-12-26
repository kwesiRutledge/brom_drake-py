"""
Description
-----------
Tests the two-level metrics: planning metrics from PlanningRecords, the robot's
clearance, and the ExecutionMonitor, alone and on a Kinova Gen3 station that takes
torques, driven by the OfflinePlannerAdapter and a tracker.
"""

import unittest

import numpy as np
from pydrake.all import (
    AbstractValue,
    Box,
    ConstantValueSource,
    ConstantVectorSource,
    CoulombFriction,
    DiagramBuilder,
    PassThrough,
    RigidTransform,
    Simulator,
    SpatialInertia,
)
from pydrake.trajectories import PiecewisePolynomial

from brom_drake.control import GripperTarget, IdealTracker, InverseDynamicsTracker
from brom_drake.metrics import (
    METRIC_DEFINITIONS,
    ExecutionMonitor,
    PlanningRecord,
    make_clearance_function,
    planning_metrics,
    robot_model_instances,
    two_level_metrics,
)
from brom_drake.motion_planning.systems import OfflinePlannerAdapter
from brom_drake.productions.roles.all import (
    kJointTrajectoryTracker,
    kOnlineMotionPlanner,
)
from brom_drake.stations.classical import KinovaGen3Station

Q_START = np.array([0.0, 0.5, 0.0, 1.5, 0.0, 1.0, 0.0])
Q_GOAL = np.array([0.6, 0.2, -0.3, 1.2, 0.4, 0.6, 0.5])
DESIRED = [
    "desired_joint_positions",
    "desired_joint_velocities",
    "desired_joint_accelerations",
]


def make_station(box_position=(0.0, 0.6, 0.3)) -> KinovaGen3Station:
    """A Gen3 station that takes torques, with a 10 cm box welded at box_position."""
    station = KinovaGen3Station(
        meshcat_port_number=None, use_built_in_arm_controller=False
    )
    plant = station.plant
    model = plant.AddModelInstance("obstacle")
    body = plant.AddRigidBody(
        "box", model, SpatialInertia.SolidBoxWithMass(1.0, 0.1, 0.1, 0.1)
    )
    plant.RegisterCollisionGeometry(
        body, RigidTransform(), Box(0.1, 0.1, 0.1), "box", CoulombFriction(0.5, 0.5)
    )
    plant.WeldFrames(
        plant.world_frame(), body.body_frame(), RigidTransform(box_position)
    )
    station.Finalize()
    return station


def gripper_position_at(q: np.ndarray) -> np.ndarray:
    """Where the gripper's base is, in the world, with the arm at q."""
    station = KinovaGen3Station(meshcat_port_number=None)
    station.Finalize()
    plant = station.plant
    context = plant.CreateDefaultContext()
    plant.SetPositions(context, station.arm, q)
    body = plant.GetBodyByName("robotiq_arg2f_base_link", station.gripper)
    return plant.EvalBodyPoseInWorld(context, body).translation()


def line(q0, q1, duration):
    """A straight line at constant speed (it does not stop), for test records."""
    return PiecewisePolynomial.FirstOrderHold([0.0, duration], np.vstack([q0, q1]).T)


class PlanningMetricsTest(unittest.TestCase):
    def test_counts_and_solve_times(self):
        """Test the counts and solve times from a few records."""
        records = [
            PlanningRecord(time=0.0, solve_time=0.1, succeeded=True, deadline=0.5),
            PlanningRecord(time=0.5, solve_time=0.7, succeeded=True, deadline=0.5),
            PlanningRecord(
                time=1.0, solve_time=0.3, succeeded=False, fail_safe_stop=True
            ),
        ]
        metrics = planning_metrics(records)
        self.assertEqual(metrics["Planning: Plans"], 3)
        self.assertEqual(metrics["Planning: Failed Plans"], 1)
        self.assertEqual(metrics["Planning: Missed Deadlines"], 1)
        self.assertEqual(metrics["Planning: Fail-safe Stops"], 1)
        self.assertAlmostEqual(metrics["Planning: Mean Solve Time"], 1.1 / 3)
        self.assertAlmostEqual(metrics["Planning: Max Solve Time"], 0.7)
        self.assertNotIn("Planning: Final Speed", metrics)  # no trajectories

    def test_final_speed_catches_plans_that_do_not_stop(self):
        """Test that a plan ending in motion shows up in Final Speed."""
        moving = PlanningRecord(0.0, 0.1, True, trajectory=line(Q_START, Q_GOAL, 2.0))
        metrics = planning_metrics([moving])
        expected = np.max(np.abs(Q_GOAL - Q_START)) / 2.0
        self.assertAlmostEqual(metrics["Planning: Final Speed"], expected)

    def test_no_records_no_metrics(self):
        """Test that a planner with no records reports nothing."""
        self.assertEqual(planning_metrics([]), {})
        self.assertEqual(two_level_metrics(planner=object()), {})

    def test_every_metric_has_a_definition(self):
        """Test that every metric name is defined, with Saphira's keys only."""
        for definition in METRIC_DEFINITIONS.values():
            self.assertLessEqual(set(definition), {"better", "unit", "tolerance"})
            if "better" in definition:
                self.assertIn(definition["better"], ("higher", "lower"))


class ClearanceTest(unittest.TestCase):
    def test_robot_is_the_arm_and_its_gripper(self):
        """Test that the robot is the arm and its gripper, not the welded box."""
        station = make_station()
        models = robot_model_instances(station.plant, station.arm)
        self.assertEqual(set(models), {station.arm, station.gripper})

    def test_clearance_is_positive_away_and_negative_inside(self):
        """Test the robot's clearance against a box, away from it and through it."""
        # The box sits where the gripper is when the arm is at the goal
        station = make_station(box_position=gripper_position_at(Q_GOAL))
        clearance = make_clearance_function(station, station.plant, station.arm)
        self.assertGreater(clearance(Q_START), 0.0)
        self.assertLess(clearance(Q_GOAL), 0.0)

    def test_planned_clearance(self):
        """Test that planning metrics report the smallest clearance along a plan."""
        station = make_station(box_position=(0.4, 0.0, 0.4))
        clearance = make_clearance_function(station, station.plant, station.arm)
        record = PlanningRecord(0.0, 0.1, True, trajectory=line(Q_START, Q_GOAL, 2.0))
        metrics = planning_metrics([record], clearance=clearance)
        samples = [
            clearance(record.trajectory.value(t).ravel())
            for t in np.linspace(0, 2, 101)
        ]
        self.assertAlmostEqual(metrics["Planning: Planned Clearance"], min(samples))


class ExecutionMonitorTest(unittest.TestCase):
    def run_production(
        self, tracker_name, bounds=None, box_position=(0.0, 0.6, 0.3), duration=4.0
    ):
        """Adapter -> tracker -> station, with an ExecutionMonitor watching."""
        goal = Q_GOAL
        station = make_station(box_position)
        builder = DiagramBuilder()
        builder.AddSystem(station)
        goals = builder.AddSystem(
            ConstantValueSource(AbstractValue.Make(goal.reshape(1, -1)))
        )
        goals.set_name("goal_configurations")
        for name in DESIRED:
            builder.AddNamedSystem(name, PassThrough(7))
        type_source = builder.AddSystem(
            ConstantValueSource(AbstractValue.Make(GripperTarget.kPosition))
        )
        builder.Connect(
            type_source.get_output_port(), station.GetInputPort("gripper_target_type")
        )
        gripper = builder.AddSystem(ConstantVectorSource(np.array([0.0])))
        builder.Connect(
            gripper.get_output_port(), station.GetInputPort("gripper_target")
        )

        planner = OfflinePlannerAdapter(station.controller_plant)
        if tracker_name == "ideal":
            tracker = IdealTracker(station.plant, station.arm)
        else:
            tracker = InverseDynamicsTracker(station.controller_plant)
        kJointTrajectoryTracker.connect_performer_ports_to(builder, tracker)
        kOnlineMotionPlanner.connect_performer_ports_to(builder, planner)

        monitor = builder.AddSystem(ExecutionMonitor(station.plant, station.arm))
        builder.Connect(
            station.GetOutputPort("measured_arm_position"),
            monitor.GetInputPort("measured_position"),
        )
        desired = [
            s for s in builder.GetSystems() if s.get_name() == "desired_joint_positions"
        ][0]
        builder.Connect(
            desired.get_output_port(), monitor.GetInputPort("desired_position")
        )
        builder.Connect(
            station.GetOutputPort("kinova_gen3_arm_torque_commanded"),
            monitor.GetInputPort("applied_torque"),
        )
        builder.Connect(
            station.GetOutputPort("query_object"), monitor.GetInputPort("query_object")
        )
        if bounds is not None:
            source = builder.AddSystem(ConstantVectorSource(bounds))
            builder.Connect(
                source.get_output_port(), monitor.GetInputPort("tracking_error_bounds")
            )

        diagram = builder.Build()
        simulator = Simulator(diagram)
        root = simulator.get_mutable_context()
        station.plant.SetPositions(
            station.plant.GetMyMutableContextFromRoot(root), station.arm, Q_START
        )
        if tracker_name == "ideal":
            tracker.bind_plant_context(diagram, root)
        simulator.Initialize()
        simulator.AdvanceTo(duration)
        return planner, monitor

    def test_tracked_run_reports_both_levels(self):
        """Test a clean run: small error, torque within limits, no collision."""
        bounds = np.concatenate([np.full(7, 0.1), np.full(7, 1.0)])
        planner, monitor = self.run_production("inverse_dynamics", bounds=bounds)
        metrics = two_level_metrics(planner, monitor)

        self.assertEqual(metrics["Planning: Plans"], 1)
        self.assertEqual(metrics["Planning: Failed Plans"], 0)
        self.assertGreater(metrics["Planning: Max Solve Time"], 0.0)
        self.assertLess(metrics["Planning: Final Speed"], 1e-9)  # ends at rest

        self.assertLess(metrics["Execution: Peak Joint Error"], 0.05)
        self.assertAlmostEqual(
            metrics["Execution: Peak Error / Bound"],
            metrics["Execution: Peak Joint Error"] / 0.1,
        )
        self.assertGreater(metrics["Execution: Peak Torque / Effort Limit"], 0.0)
        self.assertGreater(metrics["Execution: Actual Clearance"], 0.0)
        self.assertEqual(metrics["Execution: Time in Collision"], 0.0)
        self.assertLessEqual(set(metrics), set(METRIC_DEFINITIONS))

    def test_ideal_tracker_has_no_error(self):
        """Test that the ideal tracker's run has (almost) no joint error."""
        _, monitor = self.run_production("ideal")
        metrics = monitor.metrics()
        self.assertLess(metrics["Execution: Peak Joint Error"], 1e-2)
        self.assertNotIn("Execution: Peak Error / Bound", metrics)  # no bounds given

    def test_collision_is_reported(self):
        """Test that driving the arm into the box shows up as time in collision."""
        # The box sits where the gripper is when the arm is at the goal
        _, monitor = self.run_production(
            "ideal", box_position=gripper_position_at(Q_GOAL)
        )
        metrics = monitor.metrics()
        self.assertLess(metrics["Execution: Actual Clearance"], 0.0)
        self.assertGreater(metrics["Execution: Time in Collision"], 0.0)


if __name__ == "__main__":
    unittest.main()
