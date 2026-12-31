"""
Description
-----------
Tests the UnitreeG1Station and the Dex1-1 gripper's support: the station's ports
and models, its end-effector and grasp frames, holding an arm posture, opening
and closing the gripper, reaching three top-down poses above a table, and the
Dex1-1's GripperController and finger-pad geometry.
"""

import unittest

import numpy as np
from pydrake.all import (
    AbstractValue,
    ConstantValueSource,
    ConstantVectorSource,
    DiagramBuilder,
    InverseKinematics,
    RigidTransform,
    RotationMatrix,
    Simulator,
    Solve,
)

from brom_drake.control.grippers import GripperController, GripperTarget
from brom_drake.robots.gripper_geometry import (
    GRIPPER_FINGER_PADS,
    calc_grasp_point_in_world,
)
from brom_drake.robots.gripper_type import GripperType
from brom_drake.robots.humanoids import (
    G1_RIGHT_ARM_WAIST,
    G1_STANDING_PELVIS_HEIGHT,
    G1_UPPER_BODY,
    g1_arm_joints,
)
from brom_drake.stations.classical import UnitreeG1Station, UR10eStation

#: The right arm reaching forward over a table (shoulder pitched, elbow bent)
Q_HOLD = np.array([-0.6, -0.2, 0.3, 0.6, 0.1, -0.3, 0.2])

#: Positions of the end effector (m, world frame) that the right arm can reach
#: pointing straight down, over a table in front of the robot
TABLETOP_POINTS = [
    [0.25, -0.15, 0.85],
    [0.30, -0.05, 0.80],
    [0.20, -0.25, 0.90],
]


def build_with_sources(station, q_desired, gripper_target):
    """The station, finalized, with constant arm and gripper commands."""
    builder = DiagramBuilder()
    builder.AddSystem(station)
    station.Finalize()
    for name, value in [
        ("desired_joint_positions", q_desired),
        ("gripper_target", np.array([gripper_target])),
    ]:
        source = builder.AddSystem(ConstantVectorSource(value))
        builder.Connect(source.get_output_port(), station.GetInputPort(name))
    target_type = builder.AddSystem(
        ConstantValueSource(AbstractValue.Make(GripperTarget.kPosition))
    )
    builder.Connect(
        target_type.get_output_port(), station.GetInputPort("gripper_target_type")
    )
    return builder.Build()


def simulate(station, q_desired, gripper_target, duration, q0=None):
    """Simulates and returns the simulator and the plant's context."""
    diagram = build_with_sources(station, q_desired, gripper_target)
    simulator = Simulator(diagram)
    context = station.plant.GetMyMutableContextFromRoot(simulator.get_mutable_context())
    if q0 is not None:
        station.plant.SetPositions(context, station.arm, q0)
    simulator.AdvanceTo(duration)
    return simulator, context


class UnitreeG1StationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.station = UnitreeG1Station(meshcat_port_number=None)
        cls.station.Finalize()

    def test_ports_and_models(self):
        """Test the arm's size, the gripper's model and the station's ports."""
        station = self.station
        plant = station.plant
        self.assertEqual(plant.num_positions(station.arm), 7)
        self.assertEqual(plant.num_actuators(station.arm), 7)
        self.assertEqual(plant.num_positions(station.gripper), 2)
        self.assertEqual(plant.num_actuators(station.gripper), 2)
        # The controller's model has the arm's joints only (its gripper is static)
        self.assertEqual(station.controller_plant.num_positions(), 7)
        self.assertEqual(station.profile_models.active_joints, g1_arm_joints("right"))

        inputs = [
            station.get_input_port(i).get_name()
            for i in range(station.num_input_ports())
        ]
        self.assertEqual(
            inputs, ["desired_joint_positions", "gripper_target", "gripper_target_type"]
        )
        self.assertEqual(station.GetOutputPort("gripper_state").size(), 4)
        self.assertEqual(
            station.GetOutputPort("unitree_g1_arm_position_measured").size(), 7
        )

    def test_pelvis_stands_at_the_origin(self):
        """Test that the pelvis is welded at standing height above the origin."""
        plant = self.station.plant
        context = plant.CreateDefaultContext()
        X_WPelvis = plant.GetFrameByName("pelvis").CalcPoseInWorld(context)
        np.testing.assert_allclose(
            X_WPelvis.translation(), [0, 0, G1_STANDING_PELVIS_HEIGHT], atol=1e-12
        )

    def test_end_effector_between_the_fingertips(self):
        """Test that "end_effector" sits between the open fingers' pads, pointing
        along them, in both plants, and matches the grasp frame."""
        station = self.station
        plant = station.plant
        context = plant.CreateDefaultContext()
        plant.SetPositions(context, station.gripper, [0.0245, 0.0245])

        X_WEndEffector = plant.GetFrameByName("end_effector").CalcPoseInWorld(context)
        X_WGrasp = plant.GetFrameByName(
            GRIPPER_FINGER_PADS[GripperType.Unitree_Dex1_1].base_link,
            station.gripper,
        ).CalcPoseInWorld(context)
        X_WBase = plant.GetFrameByName(
            "right_dex1_base_link", station.gripper
        ).CalcPoseInWorld(context)

        # The grasp frame's z-axis is the gripper base's x-axis (along the fingers)
        np.testing.assert_allclose(
            X_WGrasp.rotation().col(2), X_WBase.rotation().col(0), atol=1e-12
        )
        np.testing.assert_allclose(
            X_WGrasp.rotation().col(1), X_WBase.rotation().col(1), atol=1e-12
        )
        # The end effector is 0.115 m along the grasp frame's z-axis
        self.assertTrue(
            X_WEndEffector.IsNearlyEqualTo(
                X_WGrasp @ RigidTransform([0.0, 0.0, 0.115]), 1e-12
            )
        )
        # ... which is the grasp point between the pads
        np.testing.assert_allclose(
            calc_grasp_point_in_world(
                plant, context, station.gripper, GripperType.Unitree_Dex1_1
            ),
            X_WEndEffector.translation(),
            atol=1e-9,
        )

        # The controller plant's end effector is in the same place
        controller_context = station.controller_plant.CreateDefaultContext()
        X_WControllerEndEffector = station.controller_plant.GetFrameByName(
            "end_effector"
        ).CalcPoseInWorld(controller_context)
        self.assertTrue(X_WControllerEndEffector.IsNearlyEqualTo(X_WEndEffector, 1e-12))

    def test_controller_models_the_gripper_mass(self):
        """Test that the controller plant carries the gripper's mass, fingers open."""
        station = self.station
        controller_plant = station.controller_plant
        gripper_mass = sum(
            station.plant.get_body(index).default_mass()
            for index in station.plant.GetBodyIndices(station.gripper)
        )
        static_mass = sum(
            controller_plant.get_body(index).default_mass()
            for index in controller_plant.GetBodyIndices(station.controller_gripper)
        )
        self.assertAlmostEqual(static_mass, gripper_mass, places=9)
        self.assertGreater(gripper_mass, 0.3)

    def test_reaches_three_tabletop_poses_pointing_down(self):
        """Test that IK finds the right arm's joints for three top-down poses
        above a table in front of the robot."""
        plant = self.station.controller_plant
        end_effector = plant.GetFrameByName("end_effector")
        R_WDown = RotationMatrix.MakeXRotation(np.pi)
        lower, upper = plant.GetPositionLowerLimits(), plant.GetPositionUpperLimits()
        rng = np.random.default_rng(0)

        for point in TABLETOP_POINTS:
            solved = False
            for _ in range(10):
                ik = InverseKinematics(plant)
                ik.AddPositionConstraint(
                    end_effector,
                    np.zeros(3),
                    plant.world_frame(),
                    np.array(point) - 0.002,
                    np.array(point) + 0.002,
                )
                ik.AddOrientationConstraint(
                    end_effector, RotationMatrix(), plant.world_frame(), R_WDown, 0.02
                )
                ik.get_mutable_prog().SetInitialGuess(ik.q(), rng.uniform(lower, upper))
                result = Solve(ik.prog())
                if result.is_success():
                    solved = True
                    q = result.GetSolution(ik.q())
                    self.assertTrue(
                        np.all(q >= lower - 1e-6) and np.all(q <= upper + 1e-6)
                    )
                    break
            self.assertTrue(solved, point)


class UnitreeG1StationSimulationTest(unittest.TestCase):
    def test_holds_an_arm_posture_and_closes_the_gripper(self):
        """Test that the built-in controller brings the arm to a posture and
        holds it, and that the gripper closes on command."""
        station = UnitreeG1Station(meshcat_port_number=None)
        _, context = simulate(
            station, Q_HOLD, gripper_target=1.0, duration=2.0, q0=np.zeros(7)
        )
        np.testing.assert_allclose(
            station.plant.GetPositions(context, station.arm), Q_HOLD, atol=0.02
        )
        np.testing.assert_allclose(
            station.plant.GetPositions(context, station.gripper),
            [-0.02, -0.02],
            atol=0.002,
        )

    def test_opens_the_gripper(self):
        """Test that the gripper opens fully on command."""
        station = UnitreeG1Station(meshcat_port_number=None)
        diagram = build_with_sources(station, Q_HOLD, gripper_target=0.0)
        simulator = Simulator(diagram)
        context = station.plant.GetMyMutableContextFromRoot(
            simulator.get_mutable_context()
        )
        station.plant.SetPositions(context, station.arm, Q_HOLD)
        station.plant.SetPositions(context, station.gripper, [-0.02, -0.02])
        simulator.AdvanceTo(1.0)
        np.testing.assert_allclose(
            station.plant.GetPositions(context, station.gripper),
            [0.0245, 0.0245],
            atol=0.002,
        )


class UnitreeG1StationOptionsTest(unittest.TestCase):
    def test_without_a_gripper(self):
        """Test that the station can leave the gripper off."""
        station = UnitreeG1Station(
            meshcat_port_number=None, gripper_type=GripperType.NoGripper
        )
        station.Finalize()
        self.assertEqual(station.plant.num_positions(), 7)
        self.assertFalse(station.HasInputPort("gripper_target"))
        self.assertFalse(station.HasOutputPort("gripper_state"))

    def test_other_profiles(self):
        """Test that a profile with the waist moves the waist too, and that a
        profile that keeps the gripper in the body needs NoGripper."""
        station = UnitreeG1Station(meshcat_port_number=None, profile=G1_RIGHT_ARM_WAIST)
        station.Finalize()
        self.assertEqual(station.plant.num_positions(station.arm), 10)
        self.assertEqual(station.controller_plant.num_positions(), 10)

        with self.assertRaisesRegex(ValueError, "keeps the right gripper"):
            UnitreeG1Station(meshcat_port_number=None, profile=G1_UPPER_BODY)

    def test_refuses_other_grippers(self):
        """Test that the G1 carries only the Dex1-1, and other arms not it."""
        with self.assertRaisesRegex(ValueError, "Dex1-1"):
            UnitreeG1Station(
                meshcat_port_number=None, gripper_type=GripperType.Robotiq_2f_85
            )
        with self.assertRaisesRegex(ValueError, "cannot carry"):
            UR10eStation(
                meshcat_port_number=None, gripper_type=GripperType.Unitree_Dex1_1
            )


class Dex1GripperControllerTest(unittest.TestCase):
    def setUp(self):
        self.controller = GripperController(GripperType.Unitree_Dex1_1)
        self.context = self.controller.CreateDefaultContext()

    def evaluate(self, state, target, target_type=GripperTarget.kPosition):
        """The controller's torques and measured position for a state and target."""
        self.controller.GetInputPort("gripper_state").FixValue(self.context, state)
        self.controller.GetInputPort("gripper_target").FixValue(self.context, [target])
        self.controller.GetInputPort("gripper_target_type").FixValue(
            self.context, target_type
        )
        tau = self.controller.GetOutputPort("applied_gripper_torque").Eval(self.context)
        position = self.controller.GetOutputPort("measured_gripper_position").Eval(
            self.context
        )
        return tau, position

    def test_ports(self):
        """Test the controller's port sizes for the Dex1-1."""
        self.assertEqual(self.controller.GetInputPort("gripper_state").size(), 4)
        self.assertEqual(
            self.controller.GetOutputPort("applied_gripper_torque").size(), 2
        )

    def test_pushes_fingers_toward_the_target(self):
        """Test that closing pulls open fingers in and opening pushes closed ones
        out, and that open fingers measure as a full width."""
        tau, position = self.evaluate([0.0245, 0.0245, 0, 0], target=1.0)
        self.assertTrue(np.all(tau < 0))
        np.testing.assert_allclose(position, [1.0])

        tau, _ = self.evaluate([-0.02, -0.02, 0, 0], target=0.0)
        self.assertTrue(np.all(tau > 0))

        tau, _ = self.evaluate([0.0245, 0.0245, 0, 0], target=0.0)
        np.testing.assert_allclose(tau, [0, 0], atol=1e-12)

    def test_joint_positions_for_position_targets(self):
        """Test the joint positions for open, closed and halfway targets."""
        find = self.controller.find_joint_positions_for_position_target
        np.testing.assert_allclose(find(0.0), [0.0245, 0.0245])
        np.testing.assert_allclose(find(1.0), [-0.02, -0.02])
        width = self.controller.gripper_width
        np.testing.assert_allclose(find(0.5), [0.5 * width - 0.02294] * 2)


if __name__ == "__main__":
    unittest.main()
