"""
Description:
    This file contains tests for the kJointTrajectoryTracker role.
"""

import unittest

import numpy as np
from pydrake.systems.framework import DiagramBuilder, LeafSystem
from pydrake.systems.primitives import ConstantVectorSource

from brom_drake.productions.roles.all import PairingType, kJointTrajectoryTracker


class FakeArmStation(LeafSystem):
    def __init__(self):
        LeafSystem.__init__(self)
        self.DeclareVectorInputPort("applied_arm_torque", 2)
        for name, value in [
            ("measured_arm_position", 1.0),
            ("measured_arm_velocity", 2.0),
        ]:
            self.DeclareVectorOutputPort(
                name,
                2,
                lambda context, output, value=value: output.SetFromVector([value] * 2),
                {self.nothing_ticket()},
            )


class FakeTracker(LeafSystem):
    """Outputs the weighted sum of its inputs, to reveal any swapped connections."""

    def __init__(self, input_names):
        LeafSystem.__init__(self)
        for name in input_names:
            self.DeclareVectorInputPort(name, 2)
        self.DeclareVectorOutputPort("applied_arm_torque", 2, self.CalcTorque)

    def CalcTorque(self, context, output):
        total = np.zeros(2)
        for i in range(self.num_input_ports()):
            total += 10.0**i * self.get_input_port(i).Eval(context)
        output.SetFromVector(total)


class JointTrajectoryTrackerTest(unittest.TestCase):
    input_names = [
        "arm_joint_position",
        "arm_joint_velocity",
        "desired_joint_positions",
        "desired_joint_velocities",
        "desired_joint_accelerations",
    ]

    def create_builder(self) -> DiagramBuilder:
        builder = DiagramBuilder()
        builder.AddNamedSystem("station", FakeArmStation())
        for i, name in enumerate(self.input_names[2:]):
            builder.AddNamedSystem(name, ConstantVectorSource([3.0 + i] * 2))
        return builder

    def test_port_assignments1(self):
        """Every port of the role is required."""
        ports = {
            a.performer_port_name: a.pairing_type
            for a in kJointTrajectoryTracker.port_assignments
        }
        expected = {name: PairingType.kInput for name in self.input_names}
        expected["applied_arm_torque"] = PairingType.kOutput
        self.assertEqual(ports, expected)
        self.assertTrue(
            all(a.is_required for a in kJointTrajectoryTracker.port_assignments)
        )

    def test_connect_performer_ports_to1(self):
        """Each signal reaches the correct port."""
        builder = self.create_builder()
        kJointTrajectoryTracker.connect_performer_ports_to(
            builder, FakeTracker(self.input_names)
        )
        diagram = builder.Build()
        context = diagram.CreateDefaultContext()

        station = diagram.GetSubsystemByName("station")
        torque = station.GetInputPort("applied_arm_torque").Eval(
            station.GetMyContextFromRoot(context)
        )
        np.testing.assert_allclose(torque, [54321.0] * 2)

    def test_connect_performer_ports_to2(self):
        """A performer without one of the inputs is rejected."""
        with self.assertRaisesRegex(ValueError, "desired_joint_accelerations"):
            kJointTrajectoryTracker.connect_performer_ports_to(
                self.create_builder(), FakeTracker(self.input_names[:-1])
            )


if __name__ == "__main__":
    unittest.main()
