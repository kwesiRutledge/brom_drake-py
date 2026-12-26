"""
Description
-----------
Tests the Trossen WidowX AI model and station: the bundled model, the station's
ports and end-effector frame, and holding a pose with the built-in controller
and with the default tracker (InverseDynamicsTracker) on the torque input.
"""

import unittest
from pathlib import Path

import numpy as np
from pydrake.all import ConstantVectorSource, DiagramBuilder, Simulator

from brom_drake.control import InverseDynamicsTracker
from brom_drake.stations.classical import TrossenWidowXAIStation
from brom_drake.stations.classical.trossen_widowx_ai import (
    WIDOWX_AI_FINGERTIP_OFFSET,
    WIDOWX_AI_URDF_PATH,
)

# Shoulder and elbow bent, so gravity pulls on every link
Q_HOLD = np.array([0.0, 1.0, 0.8, 0.3, 0.2, 0.0])


def simulate(builder, station, q0, duration=2.0):
    """Simulates and returns the arm's final positions."""
    diagram = builder.Build()
    simulator = Simulator(diagram)
    plant = station.plant
    context = plant.GetMyMutableContextFromRoot(simulator.get_mutable_context())
    plant.SetPositions(context, station.arm, q0)
    simulator.AdvanceTo(duration)
    return plant.GetPositions(context, station.arm)


def torque_station_with(builder, torques=None):
    """A torque-input station, driven by the default tracker unless ``torques``."""
    station = builder.AddSystem(
        TrossenWidowXAIStation(
            meshcat_port_number=None, use_built_in_arm_controller=False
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


class WidowXAIModelTest(unittest.TestCase):
    def test_model_ships_with_its_license(self):
        """Test that the model's folder has Trossen's BSD-3 license.

        (The readme beside it is not packaged, so it is not checked here.)
        """
        folder = Path(WIDOWX_AI_URDF_PATH).parent
        self.assertIn("BSD 3-Clause", (folder / "LICENSE").read_text())

    def test_model_needs_no_ros_package(self):
        """Test that every mesh path is relative and every mesh is bundled."""
        text = Path(WIDOWX_AI_URDF_PATH).read_text()
        self.assertNotIn("package://", text)
        folder = Path(WIDOWX_AI_URDF_PATH).parent
        for line in text.splitlines():
            if 'filename="./' in line:
                path = line.split('filename="')[1].split('"')[0]
                self.assertTrue((folder / path).is_file(), path)


class WidowXAIStationTest(unittest.TestCase):
    def test_six_joints_and_no_gripper_ports(self):
        """Test the arm's size and the station's ports in both modes."""
        station = TrossenWidowXAIStation(meshcat_port_number=None)
        station.Finalize()
        self.assertEqual(station.plant.num_positions(), 6)
        self.assertEqual(station.plant.num_actuators(), 6)
        self.assertEqual(station.controller_plant.num_positions(), 6)
        inputs = [
            station.get_input_port(i).get_name()
            for i in range(station.num_input_ports())
        ]
        self.assertEqual(inputs, ["desired_joint_positions"])
        self.assertTrue(station.HasOutputPort("widowx_ai_arm_position_measured"))
        self.assertFalse(station.HasOutputPort("gripper_state"))

        torque_station = TrossenWidowXAIStation(
            meshcat_port_number=None, use_built_in_arm_controller=False
        )
        torque_station.Finalize()
        self.assertTrue(torque_station.HasInputPort("applied_arm_torque"))
        self.assertTrue(torque_station.HasOutputPort("measured_arm_position"))

    def test_end_effector_frame_is_between_the_fingertips(self):
        """Test that "end_effector" is 0.156 m out of the wrist, z-axis outward."""
        station = TrossenWidowXAIStation(meshcat_port_number=None)
        station.Finalize()
        plant = station.plant
        context = plant.CreateDefaultContext()
        plant.SetPositions(context, station.arm, Q_HOLD)
        X_WristEE = plant.CalcRelativeTransform(
            context, plant.GetFrameByName("link_6", station.arm), station.arm_ee_frame
        )
        np.testing.assert_allclose(
            X_WristEE.translation(), [WIDOWX_AI_FINGERTIP_OFFSET, 0, 0], atol=1e-12
        )
        np.testing.assert_allclose(X_WristEE.rotation().col(2), [1, 0, 0], atol=1e-12)

        # The same point as Trossen's own fingertip frame
        X_WorldEE = plant.CalcRelativeTransform(
            context, plant.world_frame(), station.arm_ee_frame
        )
        X_WorldTip = plant.CalcRelativeTransform(
            context,
            plant.world_frame(),
            plant.GetFrameByName("ee_gripper_link", station.arm),
        )
        np.testing.assert_allclose(
            X_WorldEE.translation(), X_WorldTip.translation(), atol=1e-12
        )

    def test_built_in_controller_holds_pose(self):
        """Test that the built-in controller holds the arm against gravity."""
        builder = DiagramBuilder()
        station = builder.AddSystem(TrossenWidowXAIStation(meshcat_port_number=None))
        station.Finalize()
        source = builder.AddSystem(ConstantVectorSource(Q_HOLD))
        builder.Connect(
            source.get_output_port(), station.GetInputPort("desired_joint_positions")
        )
        q_final = simulate(builder, station, Q_HOLD)
        np.testing.assert_allclose(q_final, Q_HOLD, atol=1e-3)

    def test_default_tracker_holds_pose(self):
        """Test that the default tracker holds the pose, and returns to it."""
        builder = DiagramBuilder()
        station = torque_station_with(builder)
        np.testing.assert_allclose(
            simulate(builder, station, Q_HOLD), Q_HOLD, atol=1e-6
        )

        builder = DiagramBuilder()
        station = torque_station_with(builder)
        q_final = simulate(builder, station, Q_HOLD + 0.05)
        np.testing.assert_allclose(q_final, Q_HOLD, atol=1e-3)

    def test_arm_falls_without_torque(self):
        """Test that gravity acts: with no torque, the arm does not stay put."""
        builder = DiagramBuilder()
        station = torque_station_with(builder, torques=np.zeros(6))
        q_final = simulate(builder, station, Q_HOLD, duration=0.5)
        self.assertGreater(np.max(np.abs(q_final - Q_HOLD)), 0.05)


if __name__ == "__main__":
    unittest.main()
