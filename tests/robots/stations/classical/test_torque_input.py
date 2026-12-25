"""
Description
-----------
Tests the classical stations without their built-in arm controller, driven by a
performer of kJointTrajectoryTracker (the InverseDynamicsTracker).
"""

import unittest
from importlib.metadata import PackageNotFoundError, distribution

import numpy as np
from pydrake.all import (
    AbstractValue,
    ConstantValueSource,
    ConstantVectorSource,
    DiagramBuilder,
    Simulator,
    TrajectorySource,
)
from pydrake.trajectories import PiecewisePolynomial

from brom_drake.control import GripperTarget, InverseDynamicsTracker
from brom_drake.productions.roles.all import (
    find_missing_role_ports,
    find_performers,
    kJointTrajectoryTracker,
    load_performer_factory,
)
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical import (
    ArmChoice,
    KinovaGen3Station,
    UR10eStation,
    make_station,
)

Q_DES = np.array([0.0, 0.5, 0.0, 1.5, 0.0, 1.0, 0.0])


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


def simulate(builder: DiagramBuilder, station, duration: float, q0=None):
    """Simulates the diagram and returns the arm's positions every 10 ms."""
    diagram = builder.Build()
    simulator = Simulator(diagram)
    context = station.plant.GetMyMutableContextFromRoot(simulator.get_mutable_context())
    if q0 is not None:
        station.plant.SetPositions(context, station.arm, q0)
    positions = []
    for t in np.arange(0.0, duration + 1e-9, 0.01):
        simulator.AdvanceTo(t)
        positions.append(station.plant.GetPositions(context, station.arm).copy())
    return np.array(positions)


class TestTorqueInputStation(unittest.TestCase):
    def test_ports1(self):
        """Without the built-in controller, the station has the role's port names."""
        for station_class in [KinovaGen3Station, UR10eStation]:
            with self.subTest(station_class.__name__):
                station = station_class(
                    meshcat_port_number=None, use_built_in_arm_controller=False
                )
                station.Finalize()
                n = station.plant.num_actuated_dofs(station.arm)

                self.assertIsNone(station.controller)
                self.assertFalse(station.HasInputPort("desired_joint_positions"))
                self.assertEqual(station.GetInputPort("applied_arm_torque").size(), n)
                for name in [
                    "measured_arm_position",
                    "measured_arm_velocity",
                    f"{station.arm_port_prefix}_arm_position_measured",
                    f"{station.arm_port_prefix}_arm_torque_commanded",
                    "measured_ee_wrench",
                ]:
                    self.assertTrue(station.HasOutputPort(name), name)

    def test_default_unchanged1(self):
        """By default, the station keeps its built-in controller and its ports."""
        station = KinovaGen3Station(meshcat_port_number=None)
        station.Finalize()
        self.assertIsNotNone(station.controller)
        self.assertTrue(station.HasInputPort("desired_joint_positions"))
        self.assertFalse(station.HasInputPort("applied_arm_torque"))
        self.assertFalse(station.HasOutputPort("measured_arm_position"))

    def test_make_station_passes_option1(self):
        station = make_station(
            ArmChoice("kinova_gen3_7dof"),
            meshcat_port_number=None,
            use_built_in_arm_controller=False,
        )
        self.assertFalse(station.use_built_in_arm_controller)

    def test_same_motion_as_built_in_controller1(self):
        """
        The InverseDynamicsTracker, set up like the built-in controller (zero desired
        velocity, no feedforward), moves the arm exactly as the built-in controller does.
        """
        q0 = np.zeros(7)

        # Built-in controller
        builder = DiagramBuilder()
        station = builder.AddSystem(KinovaGen3Station(meshcat_port_number=None))
        station.Finalize()
        connect_gripper_inputs(builder, station)
        target = builder.AddSystem(ConstantVectorSource(Q_DES))
        builder.Connect(
            target.get_output_port(), station.GetInputPort("desired_joint_positions")
        )
        built_in = simulate(builder, station, 1.0, q0)

        # Torque input, with the tracker filling the role
        builder = DiagramBuilder()
        station = builder.AddSystem(
            KinovaGen3Station(
                meshcat_port_number=None, use_built_in_arm_controller=False
            )
        )
        station.Finalize()
        connect_gripper_inputs(builder, station)
        for name, value in [
            ("desired_joint_positions", Q_DES),
            ("desired_joint_velocities", np.zeros(7)),
            ("desired_joint_accelerations", np.zeros(7)),
        ]:
            builder.AddNamedSystem(name, ConstantVectorSource(value))
        tracker = InverseDynamicsTracker(
            station.controller_plant,
            station.controller_arm,
            use_desired_velocity=False,
            use_desired_acceleration=False,
        )
        kJointTrajectoryTracker.connect_performer_ports_to(builder, tracker)
        with_tracker = simulate(builder, station, 1.0, q0)

        np.testing.assert_allclose(with_tracker, built_in, atol=1e-9)
        # (and it is a real motion, from zero to most of the way to Q_DES)
        np.testing.assert_allclose(with_tracker[-1], Q_DES, atol=0.03)

    def test_feedforward_tracks_better1(self):
        """With the desired velocity and acceleration, a moving target is tracked more closely."""
        q_d = PiecewisePolynomial.CubicWithContinuousSecondDerivatives(
            [0.0, 1.5],
            np.column_stack([Q_DES, Q_DES + 0.4]),
            np.zeros(7),
            np.zeros(7),
        )
        v_d = q_d.MakeDerivative()

        largest_error = {}
        for use_feedforward in [False, True]:
            builder = DiagramBuilder()
            station = builder.AddSystem(
                KinovaGen3Station(
                    meshcat_port_number=None, use_built_in_arm_controller=False
                )
            )
            station.Finalize()
            connect_gripper_inputs(builder, station)
            for name, trajectory in [
                ("desired_joint_positions", q_d),
                ("desired_joint_velocities", v_d),
                ("desired_joint_accelerations", v_d.MakeDerivative()),
            ]:
                builder.AddNamedSystem(name, TrajectorySource(trajectory))
            tracker = InverseDynamicsTracker(
                station.controller_plant,
                station.controller_arm,
                use_desired_velocity=use_feedforward,
                use_desired_acceleration=use_feedforward,
            )
            kJointTrajectoryTracker.connect_performer_ports_to(builder, tracker)
            positions = simulate(builder, station, 1.5, Q_DES)
            desired = np.array(
                [q_d.value(t).flatten() for t in np.arange(0.0, 1.5 + 1e-9, 0.01)]
            )
            largest_error[use_feedforward] = np.abs(positions - desired).max()

        self.assertLess(largest_error[True], 0.2 * largest_error[False])

    def test_tracker_ports1(self):
        station = KinovaGen3Station(
            meshcat_port_number=None, gripper_type=GripperType.NoGripper
        )
        station.Finalize()
        tracker = InverseDynamicsTracker(
            station.controller_plant, station.controller_arm
        )
        self.assertEqual(find_missing_role_ports(kJointTrajectoryTracker, tracker), [])

    def test_tracker_rejects_wrong_plant1(self):
        """A plant with other joints than the arm's is refused."""
        station = KinovaGen3Station(meshcat_port_number=None)  # gripper joints in plant
        station.Finalize()
        with self.assertRaisesRegex(ValueError, "only joints are the arm's"):
            InverseDynamicsTracker(station.plant, station.arm)

    def test_found_by_performer_discovery1(self):
        """brom_drake declares the tracker as the "inverse_dynamics" performer."""
        try:
            distribution("brom_drake")
        except PackageNotFoundError:
            self.skipTest(
                "brom_drake is not installed, so its entry points are absent."
            )
        names = [p.name for p in find_performers(kJointTrajectoryTracker)]
        if "inverse_dynamics" not in names:
            self.skipTest("The installed brom_drake predates this entry point.")
        factory = load_performer_factory(kJointTrajectoryTracker, "inverse_dynamics")
        station = KinovaGen3Station(meshcat_port_number=None)
        station.Finalize()
        self.assertIsInstance(
            factory(station.controller_plant, station.controller_arm),
            InverseDynamicsTracker,
        )


if __name__ == "__main__":
    unittest.main()
