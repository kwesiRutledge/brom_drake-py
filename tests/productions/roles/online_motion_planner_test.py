"""
Description
-----------
Tests the OnlineMotionPlanner role, and connecting two roles (a planner and a
tracker) to each other through named PassThroughs, in either order.
"""

import unittest

import numpy as np
from pydrake.all import (
    AbstractValue,
    ConstantValueSource,
    ConstantVectorSource,
    DiagramBuilder,
    LeafSystem,
    PassThrough,
)

from brom_drake.productions.roles.all import (
    find_missing_role_ports,
    kJointTrajectoryTracker,
    kOnlineMotionPlanner,
)

N = 2
DESIRED = [
    "desired_joint_positions",
    "desired_joint_velocities",
    "desired_joint_accelerations",
]


class FakePlanner(LeafSystem):
    def __init__(self, with_bounds: bool = False):
        LeafSystem.__init__(self)
        for name in ["arm_joint_position", "arm_joint_velocity"]:
            self.DeclareVectorInputPort(name, N)
        self.DeclareAbstractInputPort(
            "goal_configurations", AbstractValue.Make(np.zeros((1, N)))
        )
        if with_bounds:
            self.DeclareVectorInputPort("tracking_error_bounds", 2 * N)
        for name in DESIRED:
            self.DeclareVectorOutputPort(
                name, N, lambda c, o: o.SetFromVector([1, 2]), {self.nothing_ticket()}
            )


class FakeTracker(LeafSystem):
    def __init__(self):
        LeafSystem.__init__(self)
        for name in ["arm_joint_position", "arm_joint_velocity"] + DESIRED:
            self.DeclareVectorInputPort(name, N)
        self.DeclareVectorOutputPort(
            "applied_arm_torque", N, lambda c, o: o.SetFromVector(np.zeros(N))
        )


class FakeRobot(LeafSystem):
    def __init__(self):
        LeafSystem.__init__(self)
        self.DeclareVectorInputPort("applied_arm_torque", N)
        for name in ["measured_arm_position", "measured_arm_velocity"]:
            self.DeclareVectorOutputPort(
                name,
                N,
                lambda c, o: o.SetFromVector(np.zeros(N)),
                {self.nothing_ticket()},
            )


def make_builder(with_pass_throughs: bool = True) -> DiagramBuilder:
    builder = DiagramBuilder()
    builder.AddSystem(FakeRobot())
    goals = builder.AddSystem(ConstantValueSource(AbstractValue.Make(np.zeros((3, N)))))
    goals.set_name("goal_configurations")
    if with_pass_throughs:
        for name in DESIRED:
            builder.AddNamedSystem(name, PassThrough(N))
    return builder


class OnlineMotionPlannerTest(unittest.TestCase):
    def test_role_ports(self):
        """Test that the role lists the planner's ports, with only the bounds optional."""
        names = {
            a.performer_port_name: a for a in kOnlineMotionPlanner.port_assignments
        }
        self.assertEqual(kOnlineMotionPlanner.name, "OnlineMotionPlanner")
        self.assertEqual(
            set(names),
            {
                "arm_joint_position",
                "arm_joint_velocity",
                "goal_configurations",
                "tracking_error_bounds",
            }
            | set(DESIRED),
        )
        optional = [n for n, a in names.items() if not a.is_required]
        self.assertEqual(optional, ["tracking_error_bounds"])
        self.assertEqual(
            find_missing_role_ports(kOnlineMotionPlanner, FakePlanner()), []
        )

    def check_planner_feeds_tracker(self, roles_in_order):
        builder = make_builder()
        performers = {
            kOnlineMotionPlanner.name: FakePlanner(),
            kJointTrajectoryTracker.name: FakeTracker(),
        }
        for role in roles_in_order:
            role.connect_performer_ports_to(builder, performers[role.name])

        # The tracker's desired ports read what the planner sends
        diagram = builder.Build()
        context = diagram.CreateDefaultContext()
        tracker = performers[kJointTrajectoryTracker.name]
        for name in DESIRED:
            value = tracker.GetInputPort(name).Eval(
                tracker.GetMyContextFromRoot(context)
            )
            np.testing.assert_array_equal(value, [1, 2])

    def test_planner_then_tracker(self):
        """Test that the planner can join the diagram before the tracker."""
        self.check_planner_feeds_tracker(
            [kOnlineMotionPlanner, kJointTrajectoryTracker]
        )

    def test_tracker_then_planner(self):
        """Test that the tracker can join the diagram before the planner."""
        self.check_planner_feeds_tracker(
            [kJointTrajectoryTracker, kOnlineMotionPlanner]
        )

    def test_optional_bounds_without_a_source(self):
        """Test that a planner with a bounds port works when nothing provides bounds."""
        builder = make_builder()
        planner = FakePlanner(with_bounds=True)
        kOnlineMotionPlanner.connect_performer_ports_to(builder, planner)
        self.assertFalse(
            builder.IsConnectedOrExported(planner.GetInputPort("tracking_error_bounds"))
        )

    def test_optional_bounds_with_a_source(self):
        """Test that a planner with a bounds port reads the bounds when they exist."""
        builder = make_builder()
        bounds = builder.AddSystem(ConstantVectorSource(np.ones(2 * N)))
        bounds.set_name("tracking_error_bounds")
        planner = FakePlanner(with_bounds=True)
        kOnlineMotionPlanner.connect_performer_ports_to(builder, planner)
        self.assertTrue(
            builder.IsConnectedOrExported(planner.GetInputPort("tracking_error_bounds"))
        )

    def test_planner_needs_somewhere_to_send(self):
        """Test that the planner's outputs must have a target."""
        builder = make_builder(with_pass_throughs=False)
        with self.assertRaises(Exception):
            kOnlineMotionPlanner.connect_performer_ports_to(builder, FakePlanner())

    def test_two_free_targets_are_ambiguous(self):
        """Test that an output with two unconnected targets is an error."""
        builder = make_builder()
        builder.AddSystem(FakeTracker())  # a second, unconnected desired_... input
        with self.assertRaises(AssertionError):
            kOnlineMotionPlanner.connect_performer_ports_to(builder, FakePlanner())


if __name__ == "__main__":
    unittest.main()


class SimulationDurationForTest(unittest.TestCase):
    """The shared rule for how long to simulate a production with an online planner."""

    @staticmethod
    def planner(plan_ends=(1.0,), expected=None):
        from types import SimpleNamespace

        from pydrake.trajectories import PiecewisePolynomial

        from brom_drake.metrics import PlanningRecord

        records = [
            PlanningRecord(
                time=start,
                solve_time=0.1,
                succeeded=True,
                trajectory=PiecewisePolynomial.FirstOrderHold(
                    [0.0, length], np.zeros((2, 2))
                ),
            )
            for start, length in plan_ends
        ]
        planner = SimpleNamespace(planning_records=records, asked=None)
        if expected is not None:

            def expected_duration(q_start, goals):
                planner.asked = (q_start, goals)
                return expected

            planner.expected_duration = expected_duration
        return planner

    def test_until_the_last_plan_ends(self):
        from brom_drake.productions.roles.all import simulation_duration_for

        planner = self.planner(plan_ends=[(0.0, 1.0), (0.5, 2.0)])
        self.assertAlmostEqual(
            simulation_duration_for(planner, np.zeros(2), np.ones(2)), 3.5
        )
        self.assertAlmostEqual(
            simulation_duration_for(planner, np.zeros(2), np.ones(2), settle_time=0.0),
            2.5,
        )

    def test_asks_a_replanning_planner(self):
        from brom_drake.productions.roles.all import simulation_duration_for

        planner = self.planner(plan_ends=[(0.0, 1.0)], expected=8.0)
        self.assertAlmostEqual(
            simulation_duration_for(planner, [0.1, 0.2], [1.0, 2.0]), 9.0
        )
        q_start, goals = planner.asked
        np.testing.assert_allclose(q_start, [0.1, 0.2])
        self.assertEqual(goals.shape, (1, 2))  # a single goal becomes a 1 x n array
        # Never shorter than the plans already made
        planner = self.planner(plan_ends=[(0.0, 3.0)], expected=0.5)
        self.assertAlmostEqual(
            simulation_duration_for(planner, [0.0, 0.0], [1.0, 1.0]), 4.0
        )

    def test_needs_a_plan(self):
        from types import SimpleNamespace

        from brom_drake.productions.roles.all import simulation_duration_for

        with self.assertRaises(RuntimeError):
            simulation_duration_for(
                SimpleNamespace(planning_records=[]), np.zeros(2), np.ones(2)
            )
