"""
Description
-----------
Tests for PickAndPlaceConditions, with fixed inputs: when the object counts
as settled, when the arm has reached a target, when the gripper is still,
when the object is held, and when it has been dropped.
"""

import unittest

import numpy as np
from pydrake.all import (
    AbstractValue,
    BodyIndex,
    RigidTransform,
    RollPitchYaw,
    Simulator,
    SpatialVelocity,
)

# Internal Imports
from brom_drake.productions.types.pick_and_place import PickAndPlaceConditions

OBJECT, GRIPPER = BodyIndex(2), BodyIndex(1)
X_GripperObject_grasp = RigidTransform([0.0, 0.0, 0.13])


def make_conditions(**kwargs) -> PickAndPlaceConditions:
    return PickAndPlaceConditions(
        arm_targets={"home": np.zeros(3), "lift": np.array([0.1, 0.2, 0.3])},
        object_body_index=OBJECT,
        gripper_base_body_index=GRIPPER,
        X_GripperObject_grasp=X_GripperObject_grasp,
        n_gripper_positions=2,
        **kwargs,
    )


def fix_inputs(
    system,
    context,
    q=np.zeros(3),
    gripper_velocity=0.0,
    object_speed=0.0,
    X_GripperObject=X_GripperObject_grasp,
):
    X_WorldGripper = RigidTransform([0.3, -0.5, 1.2])
    poses = [RigidTransform(), X_WorldGripper, X_WorldGripper @ X_GripperObject]
    velocities = [
        SpatialVelocity(np.zeros(3), np.zeros(3)),
        SpatialVelocity(np.zeros(3), np.zeros(3)),
        SpatialVelocity(np.zeros(3), np.array([object_speed, 0.0, 0.0])),
    ]
    system.GetInputPort("arm_positions").FixValue(context, q)
    system.GetInputPort("gripper_state").FixValue(
        context, np.array([0.4, 0.4, gripper_velocity, gripper_velocity])
    )
    system.GetInputPort("body_poses").FixValue(context, AbstractValue.Make(poses))
    system.GetInputPort("body_spatial_velocities").FixValue(
        context, AbstractValue.Make(velocities)
    )


def output(system, context, name) -> bool:
    return system.GetOutputPort(name).Eval(context)


class PickAndPlaceConditionsTest(unittest.TestCase):
    def test_ports1(self):
        """
        There is one reached_<name> output per arm target, plus the other
        four conditions.
        """
        system = make_conditions()
        names = [
            system.get_output_port(i).get_name()
            for i in range(system.num_output_ports())
        ]
        self.assertEqual(
            names,
            [
                "object_settled",
                "reached_home",
                "reached_lift",
                "gripper_still",
                "object_held",
                "object_dropped",
            ],
        )

    def test_object_settles_after_rest_duration1(self):
        """
        A still object counts as settled once it has been still for
        rest_duration; a moving one never does. The speed is recorded.
        """
        for speed, expected in ((0.0, [False, True]), (0.05, [False, False])):
            with self.subTest(speed=speed):
                system = make_conditions(rest_duration=0.5)
                context = system.CreateDefaultContext()
                fix_inputs(system, context, object_speed=speed)
                simulator = Simulator(system, context)
                simulator.AdvanceTo(0.3)
                settled = [output(system, context, "object_settled")]
                simulator.AdvanceTo(0.6)
                settled.append(output(system, context, "object_settled"))
                self.assertEqual(settled, expected)
                self.assertAlmostEqual(system.speed_history[-1][1], speed)

    def test_reached1(self):
        """
        A target is reached when every joint is within joint_tolerance.
        """
        system = make_conditions(joint_tolerance=0.02)
        context = system.CreateDefaultContext()
        fix_inputs(system, context, q=np.array([0.1, 0.21, 0.3]))
        self.assertTrue(output(system, context, "reached_lift"))
        self.assertFalse(output(system, context, "reached_home"))
        fix_inputs(system, context, q=np.array([0.1, 0.23, 0.3]))
        self.assertFalse(output(system, context, "reached_lift"))

    def test_gripper_still1(self):
        """
        The gripper is still when all its joint speeds are small.
        """
        system = make_conditions(gripper_still_speed=0.05)
        context = system.CreateDefaultContext()
        fix_inputs(system, context, gripper_velocity=0.01)
        self.assertTrue(output(system, context, "gripper_still"))
        fix_inputs(system, context, gripper_velocity=0.5)
        self.assertFalse(output(system, context, "gripper_still"))

    def test_object_held1(self):
        """
        The object is held while it stays within slip_limit of where the
        grasp put it, relative to the gripper.
        """
        system = make_conditions(slip_limit=0.02)
        context = system.CreateDefaultContext()
        fix_inputs(system, context)
        self.assertTrue(output(system, context, "object_held"))
        slipped = X_GripperObject_grasp @ RigidTransform([0.0, 0.0, 0.03])
        fix_inputs(system, context, X_GripperObject=slipped)
        self.assertFalse(output(system, context, "object_held"))

    def test_object_dropped1(self):
        """
        The object counts as dropped once it is more than drop_distance from
        where the grasp put it, or turned by more than drop_angle, relative
        to the gripper; a small slip or tilt does not count.
        """
        system = make_conditions(drop_distance=0.05, drop_angle=np.deg2rad(15.0))
        context = system.CreateDefaultContext()
        cases = [
            (RigidTransform(), False),
            (RigidTransform([0.0, 0.03, 0.0]), False),
            (RigidTransform([0.0, 0.06, 0.0]), True),
            (
                RigidTransform(RollPitchYaw(np.deg2rad(10.0), 0.0, 0.0), [0, 0, 0]),
                False,
            ),
            (
                RigidTransform(RollPitchYaw(0.0, np.deg2rad(-30.0), 0.0), [0, 0, 0]),
                True,
            ),
        ]
        for X_GraspObject, expected in cases:
            with self.subTest(X_GraspObject=X_GraspObject):
                fix_inputs(
                    system,
                    context,
                    X_GripperObject=X_GripperObject_grasp @ X_GraspObject,
                )
                self.assertEqual(output(system, context, "object_dropped"), expected)


if __name__ == "__main__":
    unittest.main()
