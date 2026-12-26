"""
Description
-----------
Tests the OfflinePlannerAdapter (an OnlineMotionPlanner performer) and the
IdealTracker (a JointTrajectoryTracker performer), alone and together with a
Kinova Gen3 station that takes torques.
"""

import unittest

import numpy as np
from pydrake.all import (
    AbstractValue,
    ConstantValueSource,
    ConstantVectorSource,
    DiagramBuilder,
    PassThrough,
    Simulator,
)

from brom_drake.control import GripperTarget, IdealTracker, InverseDynamicsTracker
from brom_drake.motion_planning.systems import OfflinePlannerAdapter, time_path
from brom_drake.motion_planning.systems.offline_planner_adapter import (
    create_performer,
)
from brom_drake.productions.roles.all import (
    find_missing_role_ports,
    kJointTrajectoryTracker,
    kOnlineMotionPlanner,
)
from brom_drake.stations.classical import KinovaGen3Station

Q_START = np.array([0.0, 0.5, 0.0, 1.5, 0.0, 1.0, 0.0])
Q_GOAL = np.array([0.6, 0.2, -0.3, 1.2, 0.4, 0.6, 0.5])
Q_MIDDLE = np.array([0.3, 0.8, 0.2, 1.0, -0.2, 0.8, 0.3])
Q_ON_THE_WAY = (Q_START + Q_GOAL) / 2 + 0.05 * np.array([1, -1, 1, 1, -1, 1, -1])
DESIRED = [
    "desired_joint_positions",
    "desired_joint_velocities",
    "desired_joint_accelerations",
]


def make_torque_station() -> KinovaGen3Station:
    station = KinovaGen3Station(
        meshcat_port_number=None, use_built_in_arm_controller=False
    )
    station.Finalize()
    return station


def connect_gripper_inputs(builder: DiagramBuilder, station):
    """Holds the gripper open, so that every station input is connected."""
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


def sample(trajectory, times, derivative=0):
    return np.array([trajectory.EvalDerivative(t, derivative).ravel() for t in times])


class TimePathTest(unittest.TestCase):
    def setUp(self):
        self.plant = make_torque_station().controller_plant
        rng = np.random.default_rng(0)
        self.waypoints = Q_START + np.cumsum(rng.uniform(-0.1, 0.1, (12, 7)), axis=0)
        self.v_max = np.full(7, 0.8)
        self.a_max = np.full(7, 1.5)
        self.trajectory = time_path(self.waypoints, self.plant, self.v_max, self.a_max)
        self.times = np.linspace(0, self.trajectory.end_time(), 3001)

    def test_within_limits(self):
        """Test that the timed path keeps every joint within its limits."""
        v = sample(self.trajectory, self.times, 1)
        a = sample(self.trajectory, self.times, 2)
        self.assertLessEqual(np.max(np.abs(v) / self.v_max), 1.0 + 1e-3)
        self.assertLessEqual(np.max(np.abs(a) / self.a_max), 1.0 + 1e-3)

    def test_derivatives_match_finite_differences(self):
        """Test that the reported velocities and accelerations are the path's."""
        dt = self.times[1] - self.times[0]
        q = sample(self.trajectory, self.times)
        v = sample(self.trajectory, self.times, 1)
        a = sample(self.trajectory, self.times, 2)
        v_scale = np.max(np.abs(v))
        a_scale = np.max(np.abs(a))
        self.assertLess(
            np.max(np.abs(np.gradient(q, dt, axis=0) - v)[2:-2]), 0.02 * v_scale
        )
        # TOPPRA's accelerations jump between grid points, so compare away from jumps
        a_fd = np.gradient(v, dt, axis=0)
        self.assertLess(np.median(np.abs(a_fd - a)), 0.02 * a_scale)

    def test_starts_and_ends_at_rest_on_the_waypoints(self):
        """Test that the path goes from the first waypoint to the last, at rest."""
        end = self.trajectory.end_time()
        np.testing.assert_allclose(
            self.trajectory.value(0).ravel(), self.waypoints[0], atol=1e-9
        )
        np.testing.assert_allclose(
            self.trajectory.value(end).ravel(), self.waypoints[-1], atol=1e-9
        )
        np.testing.assert_allclose(
            self.trajectory.EvalDerivative(0, 1).ravel(), 0, atol=1e-9
        )
        np.testing.assert_allclose(
            self.trajectory.EvalDerivative(end, 1).ravel(), 0, atol=1e-9
        )

    def test_start_time_shifts_the_path(self):
        """Test that a later start time delays the same path."""
        shifted = time_path(
            self.waypoints, self.plant, self.v_max, self.a_max, start_time=2.0
        )
        self.assertAlmostEqual(shifted.start_time(), 2.0)
        for t in [0.0, 0.3 * self.trajectory.end_time(), self.trajectory.end_time()]:
            np.testing.assert_allclose(
                shifted.value(t + 2.0), self.trajectory.value(t), atol=1e-9
            )

    def test_one_waypoint_holds_still(self):
        """Test that repeated waypoints give a trajectory that stays put."""
        trajectory = time_path(
            np.vstack([Q_START, Q_START]), self.plant, self.v_max, self.a_max
        )
        np.testing.assert_allclose(trajectory.value(1.0).ravel(), Q_START)


class OfflinePlannerAdapterTest(unittest.TestCase):
    def setUp(self):
        self.station = make_torque_station()
        self.goals = Q_GOAL.reshape(1, -1)

    def test_fills_the_role(self):
        """Test that the adapter and the ideal tracker have their roles' ports."""
        adapter = create_performer(self.station.controller_plant)
        self.assertEqual(find_missing_role_ports(kOnlineMotionPlanner, adapter), [])
        self.assertEqual(create_performer.fills_role, kOnlineMotionPlanner.name)
        tracker = IdealTracker(self.station.plant, self.station.arm)
        self.assertEqual(find_missing_role_ports(kJointTrajectoryTracker, tracker), [])

    def test_failed_plan_holds_start(self):
        """Test that the adapter holds the start when the planner fails."""

        def failing_planner(q_start, q_goal, collision_check):
            raise RuntimeError("no path")

        adapter = OfflinePlannerAdapter(
            self.station.controller_plant, planning_algorithm=failing_planner
        )
        trajectory, succeeded = adapter.plan_and_time(Q_START, Q_GOAL)
        self.assertFalse(succeeded)
        np.testing.assert_allclose(trajectory.value(3.0).ravel(), Q_START)

    def test_passes_collision_check_to_planner(self):
        """Test that the planner gets the adapter's collision check."""
        seen = []

        def planner(q_start, q_goal, collision_check):
            seen.append(collision_check(q_goal))
            return np.vstack([q_start, q_goal])

        adapter = OfflinePlannerAdapter(
            self.station.controller_plant,
            planning_algorithm=planner,
            collision_check=lambda q: True,
        )
        _, succeeded = adapter.plan_and_time(Q_START, Q_GOAL)
        self.assertTrue(succeeded)
        self.assertEqual(seen, [True])

    def run_with(self, tracker_name: str, duration: float):
        """Connects adapter -> tracker -> station through the roles and simulates."""
        station = self.station
        builder = DiagramBuilder()
        builder.AddSystem(station)
        goals = builder.AddSystem(ConstantValueSource(AbstractValue.Make(self.goals)))
        goals.set_name("goal_configurations")
        for name in DESIRED:
            builder.AddNamedSystem(name, PassThrough(7))

        adapter = OfflinePlannerAdapter(station.controller_plant)
        if tracker_name == "ideal":
            tracker = IdealTracker(station.plant, station.arm)
        else:
            tracker = InverseDynamicsTracker(station.controller_plant)
        kJointTrajectoryTracker.connect_performer_ports_to(builder, tracker)
        kOnlineMotionPlanner.connect_performer_ports_to(builder, adapter)

        connect_gripper_inputs(builder, station)
        diagram = builder.Build()
        simulator = Simulator(diagram)
        root = simulator.get_mutable_context()
        plant_context = station.plant.GetMyMutableContextFromRoot(root)
        station.plant.SetPositions(plant_context, station.arm, Q_START)
        if tracker_name == "ideal":
            tracker.bind_plant_context(diagram, root)
        simulator.Initialize()

        errors = []
        for t in np.arange(0.05, duration, 0.05):
            simulator.AdvanceTo(t)
            q = station.plant.GetPositions(plant_context, station.arm)
            q_d = adapter.GetOutputPort("desired_joint_positions").Eval(
                adapter.GetMyContextFromRoot(root)
            )
            errors.append(np.max(np.abs(q - q_d)))
        succeeded = adapter.GetOutputPort("planning_succeeded").Eval(
            adapter.GetMyContextFromRoot(root)
        )
        self.torque = tracker.GetOutputPort("applied_arm_torque").Eval(
            tracker.GetMyContextFromRoot(root)
        )
        return station.plant.GetPositions(plant_context, station.arm), errors, succeeded

    def test_ideal_tracker_follows_plan_exactly(self):
        """Test that the ideal tracker keeps the arm on the planned trajectory."""
        q_final, errors, succeeded = self.run_with("ideal", duration=4.0)
        self.assertTrue(succeeded)
        self.assertLess(max(errors), 1e-2)
        np.testing.assert_allclose(q_final, Q_GOAL, atol=1e-3)

        # At rest at the goal, a perfect tracker's torque holds the arm against gravity
        plant = self.station.controller_plant
        context = plant.CreateDefaultContext()
        plant.SetPositions(context, Q_GOAL)
        np.testing.assert_allclose(
            self.torque, -plant.CalcGravityGeneralizedForces(context), atol=1e-6
        )

    def test_goes_through_goals_in_order_and_stops_at_each(self):
        """Test that the adapter visits every goal in order, at rest."""
        adapter = OfflinePlannerAdapter(self.station.controller_plant)
        trajectory, succeeded = adapter.plan_and_time(
            Q_START, np.vstack([Q_MIDDLE, Q_GOAL])
        )
        self.assertTrue(succeeded)
        middle = trajectory.segment(0).end_time()
        np.testing.assert_allclose(
            trajectory.value(middle).ravel(), Q_MIDDLE, atol=1e-9
        )
        np.testing.assert_allclose(
            trajectory.EvalDerivative(middle, 1).ravel(), 0, atol=1e-9
        )
        np.testing.assert_allclose(
            trajectory.value(trajectory.end_time()).ravel(), Q_GOAL, atol=1e-9
        )

    def test_passes_through_goals_without_stopping(self):
        """Test that stop_at_each_goal=False moves through the middle goal."""
        # Every joint keeps its direction through this middle goal
        goals = np.vstack([Q_ON_THE_WAY, Q_GOAL])
        stopping = OfflinePlannerAdapter(self.station.controller_plant)
        passing = OfflinePlannerAdapter(
            self.station.controller_plant, stop_at_each_goal=False
        )
        stopped, _ = stopping.plan_and_time(Q_START, goals)
        passed, succeeded = passing.plan_and_time(Q_START, goals)
        self.assertTrue(succeeded)

        # Faster, and it still ends at rest on the last goal
        self.assertLess(passed.end_time(), stopped.end_time())
        end = passed.end_time()
        np.testing.assert_allclose(passed.value(end).ravel(), Q_GOAL, atol=1e-9)
        np.testing.assert_allclose(passed.EvalDerivative(end, 1).ravel(), 0, atol=1e-9)

        # It goes through the middle goal, moving there
        times = np.linspace(0, end, 4001)
        q = np.array([passed.value(t).ravel() for t in times])
        i = np.argmin(np.linalg.norm(q - Q_ON_THE_WAY, axis=1))
        self.assertLess(np.linalg.norm(q[i] - Q_ON_THE_WAY), 1e-3)
        self.assertGreater(
            np.linalg.norm(passed.EvalDerivative(times[i], 1).ravel()), 0.05
        )

        # And it stays within the limits
        v = np.array([passed.EvalDerivative(t, 1).ravel() for t in times])
        a = np.array([passed.EvalDerivative(t, 2).ravel() for t in times])
        self.assertLessEqual(np.max(np.abs(v) / passing.velocity_limits), 1.0 + 1e-3)
        self.assertLessEqual(
            np.max(np.abs(a) / passing.acceleration_limits), 1.0 + 1e-3
        )

    def test_factory_reports_that_it_stops(self):
        """Test the flag that says the default performer stops at each goal."""
        self.assertTrue(create_performer.stops_at_each_goal)
        self.assertTrue(
            create_performer(self.station.controller_plant).stop_at_each_goal
        )
        self.assertFalse(
            create_performer(
                self.station.controller_plant, stop_at_each_goal=False
            ).stop_at_each_goal
        )

    def test_goal_at_start_is_skipped(self):
        """Test that a goal the arm is already at adds no leg."""
        adapter = OfflinePlannerAdapter(self.station.controller_plant)
        trajectory, succeeded = adapter.plan_and_time(
            Q_START, np.vstack([Q_START, Q_GOAL])
        )
        self.assertTrue(succeeded)
        self.assertEqual(trajectory.get_number_of_segments(), 1)
        trajectory, succeeded = adapter.plan_and_time(Q_START, Q_START)
        self.assertTrue(succeeded)
        np.testing.assert_allclose(trajectory.value(1.0).ravel(), Q_START)

    def test_planner_is_called_once_per_goal(self):
        """Test that each leg starts where the previous goal was."""
        starts = []

        def planner(q_start, q_goal, collision_check):
            starts.append(q_start)
            return np.vstack([q_start, q_goal])

        adapter = OfflinePlannerAdapter(
            self.station.controller_plant, planning_algorithm=planner
        )
        adapter.plan_and_time(Q_START, np.vstack([Q_MIDDLE, Q_GOAL]))
        np.testing.assert_allclose(np.array(starts), np.vstack([Q_START, Q_MIDDLE]))

    def test_inverse_dynamics_tracker_reaches_goal_through_two_goals(self):
        """Test that the default tracker follows a two-goal plan to the last goal."""
        self.goals = np.vstack([Q_MIDDLE, Q_GOAL])
        q_final, errors, succeeded = self.run_with("inverse_dynamics", duration=6.0)
        self.assertTrue(succeeded)
        self.assertLess(max(errors), 0.05)
        np.testing.assert_allclose(q_final, Q_GOAL, atol=0.03)

    def test_inverse_dynamics_tracker_reaches_goal(self):
        """Test that the default tracker follows the adapter's plan to the goal."""
        q_final, errors, succeeded = self.run_with("inverse_dynamics", duration=4.0)
        self.assertTrue(succeeded)
        self.assertLess(max(errors), 0.05)
        np.testing.assert_allclose(q_final, Q_GOAL, atol=0.03)


if __name__ == "__main__":
    unittest.main()
