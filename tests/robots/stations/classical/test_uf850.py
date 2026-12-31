"""
Description
-----------
Tests the UFACTORY 850 model and station: the bundled model, the station's ports
and end-effector frame, its joint friction, and holding a pose with the built-in
controller and with the default tracker (InverseDynamicsTracker) on the torque input.
"""

import unittest
import warnings
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest import mock

import numpy as np
from pydrake.all import ConstantVectorSource, DiagramBuilder, Simulator

from brom_drake.control import InverseDynamicsTracker
from brom_drake.stations.classical import UF850Station
from brom_drake.stations.classical.uf850 import (
    DEFAULT_UF850_REFLECTED_INERTIA,
    UF850_URDF_PATH,
    drake_simulates_joint_friction,
)

# Shoulder and elbow bent, so gravity pulls on both
Q_HOLD = np.array([0.0, -0.3, -1.2, 0.3, 0.2, 0.0])

# From UFACTORY's joint_limits.yaml and URDF (see the model's readme)
EFFORT_LIMITS = [382.5, 382.5, 243.525, 117.3, 38.25, 38.25]
DAMPING = [16.6, 12.5, 4.0, 3.6, 3.45, 3.4]
FRICTION = [9.6, 12.1, 5.5, 2.2, 3.2, 1.1]
TWO_PI = 2 * np.pi
LOWER_LIMITS = [-TWO_PI, -2.3038346, -4.2236968, -TWO_PI, -2.1642, -TWO_PI]
UPPER_LIMITS = [TWO_PI, 2.3038346, 0.061087, TWO_PI, 2.1642, TWO_PI]
TOTAL_MASS = 19.845  # kg, base included


def arm_joints(plant, arm):
    """The arm's moving joints, in order."""
    joints = [plant.get_joint(index) for index in plant.GetJointIndices(arm)]
    return sorted(
        (joint for joint in joints if joint.num_velocities() == 1),
        key=lambda joint: joint.velocity_start(),
    )


def simulate(builder, station, q0, duration=2.0, frictionless=False):
    """Simulates and returns the arm's final positions."""
    diagram = builder.Build()
    simulator = Simulator(diagram)
    plant = station.plant
    context = plant.GetMyMutableContextFromRoot(simulator.get_mutable_context())
    if frictionless and drake_simulates_joint_friction():
        for joint in arm_joints(plant, station.arm):
            joint.SetDryFriction(context, 0.0)
    plant.SetPositions(context, station.arm, q0)
    simulator.AdvanceTo(duration)
    return plant.GetPositions(context, station.arm)


def torque_station_with(builder, torques=None, **station_kwargs):
    """A torque-input station, driven by the default tracker unless ``torques``."""
    station = builder.AddSystem(
        UF850Station(
            meshcat_port_number=None,
            use_built_in_arm_controller=False,
            **station_kwargs,
        )
    )
    station.Finalize()
    if torques is not None:
        source = builder.AddSystem(ConstantVectorSource(torques))
        builder.Connect(
            source.get_output_port(), station.GetInputPort("applied_arm_torque")
        )
        return station

    tracker = builder.AddSystem(InverseDynamicsTracker(station.controller_plant))
    builder.Connect(
        station.GetOutputPort("measured_arm_position"),
        tracker.GetInputPort("arm_joint_position"),
    )
    builder.Connect(
        station.GetOutputPort("measured_arm_velocity"),
        tracker.GetInputPort("arm_joint_velocity"),
    )
    for name, value in [
        ("desired_joint_positions", Q_HOLD),
        ("desired_joint_velocities", np.zeros(6)),
        ("desired_joint_accelerations", np.zeros(6)),
    ]:
        source = builder.AddSystem(ConstantVectorSource(value))
        builder.Connect(source.get_output_port(), tracker.GetInputPort(name))
    builder.Connect(
        tracker.GetOutputPort("applied_arm_torque"),
        station.GetInputPort("applied_arm_torque"),
    )
    return station


class UF850ModelTest(unittest.TestCase):
    def test_model_ships_with_its_license(self):
        """Test that the model's folder has UFACTORY's BSD-3-Clause license.

        (The readme beside it is not packaged, so it is not checked here.)
        """
        text = (Path(UF850_URDF_PATH).parent / "LICENSE").read_text()
        self.assertIn("UFACTORY Inc.", text)
        self.assertIn("Redistribution and use in source and binary forms", text)
        self.assertIn("Neither the name of the copyright holder", text)

    def test_model_needs_no_ros(self):
        """Test that every mesh is bundled, by relative path, with no ROS elements."""
        folder = Path(UF850_URDF_PATH).parent
        robot = ET.parse(UF850_URDF_PATH).getroot()
        meshes = [mesh.get("filename") for mesh in robot.iter("mesh")]
        self.assertEqual(len(meshes), 14)  # visual and collision, for 7 links
        for path in meshes:
            self.assertTrue(path.startswith("./meshes/"), path)
            self.assertTrue((folder / path).is_file(), path)
        for tag in ["ros2_control", "gazebo", "transmission"]:
            self.assertIsNone(robot.find(tag), tag)


class UF850StationTest(unittest.TestCase):
    def test_six_joints_and_no_gripper_ports(self):
        """Test the arm's size and the station's ports in both modes."""
        station = UF850Station(meshcat_port_number=None)
        station.Finalize()
        self.assertEqual(station.plant.num_positions(), 6)
        self.assertEqual(station.plant.num_actuators(), 6)
        self.assertEqual(station.controller_plant.num_positions(), 6)
        inputs = [
            station.get_input_port(i).get_name()
            for i in range(station.num_input_ports())
        ]
        self.assertEqual(inputs, ["desired_joint_positions"])
        self.assertTrue(station.HasOutputPort("uf850_arm_position_measured"))
        self.assertFalse(station.HasOutputPort("gripper_state"))

        torque_station = UF850Station(
            meshcat_port_number=None, use_built_in_arm_controller=False
        )
        torque_station.Finalize()
        self.assertTrue(torque_station.HasInputPort("applied_arm_torque"))
        self.assertTrue(torque_station.HasOutputPort("measured_arm_position"))
        self.assertTrue(torque_station.HasOutputPort("measured_arm_velocity"))

    def test_model_numbers_reach_the_plants(self):
        """Test that UFACTORY's limits, mass, damping and friction survive conversion."""
        station = UF850Station(meshcat_port_number=None)
        station.Finalize()
        for plant, arm in [
            (station.plant, station.arm),
            (station.controller_plant, station.controller_arm),
        ]:
            joints = arm_joints(plant, arm)
            self.assertEqual(
                [joint.name() for joint in joints], [f"joint{i}" for i in range(1, 7)]
            )
            effort = {
                plant.get_joint_actuator(i)
                .joint()
                .name(): plant.get_joint_actuator(i)
                .effort_limit()
                for i in plant.GetJointActuatorIndices(arm)
            }
            np.testing.assert_allclose(
                [effort[joint.name()] for joint in joints], EFFORT_LIMITS
            )
            np.testing.assert_allclose(
                [joint.default_damping() for joint in joints], DAMPING
            )
            np.testing.assert_allclose(plant.GetPositionLowerLimits(), LOWER_LIMITS)
            np.testing.assert_allclose(plant.GetPositionUpperLimits(), UPPER_LIMITS)
            np.testing.assert_allclose(plant.GetVelocityUpperLimits(), 6 * [3.14])
            self.assertAlmostEqual(
                plant.CalcTotalMass(plant.CreateDefaultContext()), TOTAL_MASS
            )
            if drake_simulates_joint_friction():
                np.testing.assert_allclose(
                    [joint.default_dry_friction() for joint in joints], FRICTION
                )

    def test_warns_if_drake_leaves_friction_out(self):
        """Test the warning for a Drake that does not simulate joint friction."""
        name = "brom_drake.stations.classical.uf850.drake_simulates_joint_friction"
        with mock.patch(name, return_value=False):
            with self.assertWarnsRegex(UserWarning, "joint friction"):
                UF850Station(meshcat_port_number=None)
        with mock.patch(name, return_value=True):
            with warnings.catch_warnings():
                warnings.simplefilter("error", UserWarning)
                UF850Station(meshcat_port_number=None)

    def test_end_effector_frame_is_the_flange(self):
        """Test that "end_effector" is UFACTORY's own flange frame, link_eef."""
        station = UF850Station(meshcat_port_number=None)
        station.Finalize()
        plant = station.plant
        context = plant.CreateDefaultContext()
        plant.SetPositions(context, station.arm, Q_HOLD)
        X_FlangeEE = plant.CalcRelativeTransform(
            context, plant.GetFrameByName("link_eef", station.arm), station.arm_ee_frame
        )
        np.testing.assert_allclose(
            X_FlangeEE.GetAsMatrix4(), np.eye(4), rtol=0, atol=1e-12
        )

    def test_zero_pose_points_the_flange_down(self):
        """Test the zero pose: the flange is in front of the base, pointing down."""
        station = UF850Station(meshcat_port_number=None)
        station.Finalize()
        plant = station.plant
        X = plant.CalcRelativeTransform(
            plant.CreateDefaultContext(), plant.world_frame(), station.arm_ee_frame
        )
        np.testing.assert_allclose(X.rotation().col(2), [0, 0, -1], atol=1e-4)
        # From the URDF's joint origins: z = 0.364 + 0.39 - 0.426 - 0.09
        np.testing.assert_allclose(X.translation(), [0.15, 0.0, 0.238], atol=1e-4)

    def test_bent_pose_guards_the_model(self):
        """Test the kinematics, masses and inertias with every joint bent.

        The numbers were computed from this URDF once it was checked against
        UFACTORY's, so they guard against later edits to the model.
        """
        station = UF850Station(meshcat_port_number=None)
        station.Finalize()
        plant = station.controller_plant
        context = plant.CreateDefaultContext()
        plant.SetPositions(context, [0.4, -0.5, -1.1, 0.7, 0.6, 0.9])
        X = plant.CalcRelativeTransform(
            context, plant.world_frame(), station.controller_arm_ee_frame
        )
        np.testing.assert_allclose(
            X.translation(), [0.588718, 0.213364, 0.400002], atol=1e-5
        )
        np.testing.assert_allclose(
            X.rotation().col(0), [0.094158, -0.969492, 0.226317], atol=1e-5
        )
        np.testing.assert_allclose(
            plant.CalcGravityGeneralizedForces(context),
            [0.0, -32.149345, 16.362889, -0.257729, -0.309058, 0.000763],
            atol=1e-5,
        )
        np.testing.assert_allclose(
            # The links' share, without the motors'
            np.diag(plant.CalcMassMatrix(context)) - DEFAULT_UF850_REFLECTED_INERTIA,
            [1.494896, 2.090166, 0.739364, 9.42260e-3, 3.77611e-3, 2.32578e-4],
            rtol=1e-5,
        )

    def test_wrist_does_not_touch_itself(self):
        """Test that joint5 reaches both limits without a false link4-link6 contact."""
        station = UF850Station(meshcat_port_number=None)
        station.Finalize()
        plant = station.plant
        context = plant.GetMyMutableContextFromRoot(station.CreateDefaultContext())
        for q5 in [LOWER_LIMITS[4], UPPER_LIMITS[4]]:
            q = Q_HOLD.copy()
            q[4] = q5
            plant.SetPositions(context, station.arm, q)
            query = plant.get_geometry_query_input_port().Eval(context)
            self.assertEqual(query.ComputePointPairPenetration(), [])

        # Other contacts still count: here the arm folds back into its own base
        plant.SetPositions(context, station.arm, [0.0, -2.3, 0.0, 0.0, 0.0, 0.0])
        query = plant.get_geometry_query_input_port().Eval(context)
        self.assertNotEqual(query.ComputePointPairPenetration(), [])

    def built_in_controller_error(self, frictionless):
        """How far from Q_HOLD the built-in controller ends, from 0.05 rad off."""
        builder = DiagramBuilder()
        station = builder.AddSystem(UF850Station(meshcat_port_number=None))
        station.Finalize()
        source = builder.AddSystem(ConstantVectorSource(Q_HOLD))
        builder.Connect(
            source.get_output_port(), station.GetInputPort("desired_joint_positions")
        )
        q_final = simulate(
            builder, station, Q_HOLD + 0.05, duration=4.0, frictionless=frictionless
        )
        return q_final - Q_HOLD

    def test_built_in_controller_returns_to_pose(self):
        """Test that, without friction, the built-in controller reaches the pose."""
        error = self.built_in_controller_error(frictionless=True)
        np.testing.assert_allclose(error, 0, atol=1e-3)

    @unittest.skipUnless(
        drake_simulates_joint_friction(), "needs a Drake with joint friction (1.60+)"
    )
    def test_friction_stops_the_built_in_controller_short(self):
        """Test the default behavior: friction leaves an error on every joint."""
        error = np.abs(self.built_in_controller_error(frictionless=False))
        self.assertGreater(np.min(error), 1e-3)
        self.assertLess(np.max(error), 0.04)

    def test_default_tracker_holds_pose(self):
        """Test that, without friction, the default tracker holds and returns."""
        for offset, tolerance in [(0.0, 1e-6), (0.05, 1e-3)]:
            builder = DiagramBuilder()
            station = torque_station_with(builder)
            q_final = simulate(
                builder, station, Q_HOLD + offset, duration=4.0, frictionless=True
            )
            np.testing.assert_allclose(q_final, Q_HOLD, atol=tolerance)

    @unittest.skipUnless(
        drake_simulates_joint_friction(), "needs a Drake with joint friction (1.60+)"
    )
    def test_friction_stops_the_default_tracker_short(self):
        """Test that friction acts: the default tracker, which ignores it, stops short."""
        builder = DiagramBuilder()
        station = torque_station_with(builder)
        error = simulate(builder, station, Q_HOLD + 0.05) - Q_HOLD
        self.assertGreater(np.min(error), 1e-3)
        self.assertLess(np.max(error), 0.04)

    @unittest.skipUnless(
        drake_simulates_joint_friction(), "needs a Drake with joint friction (1.60+)"
    )
    def test_motor_inertia_lets_the_wrist_move(self):
        """Test that joint6 comes back with the motors' inertia, and not without it."""
        offset = np.array([0, 0, 0, 0, 0, 0.5])
        for inertia, low, high in [
            (0.0, 0.49, 0.51),
            (DEFAULT_UF850_REFLECTED_INERTIA, 0.0, 0.02),
        ]:
            builder = DiagramBuilder()
            station = torque_station_with(builder, reflected_inertia=inertia)
            error = simulate(builder, station, Q_HOLD + offset, duration=4.0) - Q_HOLD
            self.assertGreaterEqual(abs(error[5]), low)
            self.assertLessEqual(abs(error[5]), high)

    def test_arm_falls_without_torque(self):
        """Test that gravity acts: it beats the friction and the arm falls."""
        builder = DiagramBuilder()
        station = torque_station_with(builder, torques=np.zeros(6))
        q_final = simulate(builder, station, Q_HOLD, duration=0.5)
        self.assertGreater(np.max(np.abs(q_final - Q_HOLD)), 0.05)


if __name__ == "__main__":
    unittest.main()
