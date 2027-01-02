"""
Description
-----------
Tests the UnitreeG1RightArmStation and the Dex1-1 gripper's support: the station's ports
and models, its end-effector and grasp frames, holding an arm posture, opening
and closing the gripper, reaching three top-down poses above a table, and the
Dex1-1's GripperController and finger-pad geometry.
"""

import struct
import unittest
from pathlib import Path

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
    held_object_pose_in_body,
)
from brom_drake.robots.gripper_type import GripperType
from brom_drake.robots.humanoids import (
    G1_DEX1_URDF_PATH,
    G1_RIGHT_ARM,
    G1_RIGHT_ARM_WAIST,
    G1_STANDING_PELVIS_HEIGHT,
    G1_UPPER_BODY,
    JointProfile,
    g1_arm_joints,
    g1_gripper_base_link,
    g1_gripper_finger_joints,
)
from brom_drake.stations.classical import UnitreeG1RightArmStation, UR10eStation
from brom_drake.stations.classical.unitree_g1 import (
    X_DEX1_BASE_GRASP_FRAME,
    g1_right_gripper_attachment,
)

#: The bundled G1 model's meshes
MESH_DIR = Path(G1_DEX1_URDF_PATH).parent / "meshes"


def read_stl_triangles(path: Path) -> np.ndarray:
    """The triangles (n x 3 x 3) of a binary STL file."""
    data = path.read_bytes()
    count = struct.unpack("<I", data[80:84])[0]
    records = np.frombuffer(
        data[84 : 84 + 50 * count],
        dtype=np.dtype([("normal", "<3f4"), ("vertices", "<9f4"), ("attr", "<u2")]),
    )
    return records["vertices"].reshape(-1, 3, 3).astype(float)


def mesh_slice(triangles: np.ndarray, x: float) -> np.ndarray:
    """The points where the mesh's edges cross the plane at ``x``."""
    points = []
    for triangle in triangles:
        for a, b in zip(triangle, np.roll(triangle, -1, axis=0)):
            if (a[0] - x) * (b[0] - x) < 0:
                points.append(a + (x - a[0]) / (b[0] - a[0]) * (b - a))
    return np.array(points)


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


class UnitreeG1RightArmStationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.station = UnitreeG1RightArmStation(meshcat_port_number=None)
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

    def test_end_effector_between_the_fingers(self):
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

    def test_pad_contacts_on_the_fingers_inner_faces(self):
        """Test that each pad's contact point is on its finger's inner face, at
        0.02294 m plus the finger's joint position from the centre line, on the
        side that finger is on, for open, middle and closed fingers."""
        station = self.station
        plant = station.plant
        context = plant.CreateDefaultContext()
        pads = GRIPPER_FINGER_PADS[GripperType.Unitree_Dex1_1]
        base = plant.GetBodyByName("right_dex1_base_link", station.gripper)
        for q in [0.0245, 0.0, -0.02]:
            plant.SetPositions(context, station.gripper, [q, q])
            X_BaseW = plant.EvalBodyPoseInWorld(context, base).inverse()
            for pad_name, p_PadContact, side in zip(
                pads.pad_bodies, pads.p_PadContact, [-1.0, 1.0]
            ):
                pad = plant.GetBodyByName(pad_name, station.gripper)
                p_BaseContact = (
                    X_BaseW
                    @ plant.EvalBodyPoseInWorld(context, pad)
                    @ np.array(p_PadContact)
                )
                np.testing.assert_allclose(
                    p_BaseContact, [0.115, side * (0.02294 + q), 0.0], atol=1e-12
                )

            # The grasp point stays on the grasp frame's z-axis, 0.115 m out
            p_GraspFrameGraspPoint = (
                X_DEX1_BASE_GRASP_FRAME.inverse()
                @ X_BaseW
                @ calc_grasp_point_in_world(
                    plant, context, station.gripper, GripperType.Unitree_Dex1_1
                )
            )
            np.testing.assert_allclose(
                p_GraspFrameGraspPoint, pads.p_BaseGraspPoint_open, atol=1e-12
            )

    def test_controller_models_the_open_gripper(self):
        """Test that the controller plant's static gripper has the simulated
        gripper's bodies, masses and poses with the fingers open."""
        station = self.station
        plant, controller_plant = station.plant, station.controller_plant
        context = plant.CreateDefaultContext()
        plant.SetPositions(context, station.arm, Q_HOLD)
        plant.SetPositions(context, station.gripper, [0.0245, 0.0245])
        controller_context = controller_plant.CreateDefaultContext()
        controller_plant.SetPositions(controller_context, Q_HOLD)

        bodies = [
            plant.get_body(index) for index in plant.GetBodyIndices(station.gripper)
        ]
        self.assertEqual(len(bodies), 3)
        for body in bodies:
            static_body = controller_plant.GetBodyByName(
                body.name(), station.controller_gripper
            )
            self.assertAlmostEqual(
                static_body.default_mass(), body.default_mass(), places=12
            )
            X_WBody = plant.EvalBodyPoseInWorld(context, body)
            X_WStatic = controller_plant.EvalBodyPoseInWorld(
                controller_context, static_body
            )
            self.assertTrue(X_WStatic.IsNearlyEqualTo(X_WBody, 1e-9), body.name())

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


class UnitreeG1RightArmStationSimulationTest(unittest.TestCase):
    def test_holds_an_arm_posture_and_closes_the_gripper(self):
        """Test that the built-in controller brings the arm to a posture and
        holds it, and that the gripper closes on command."""
        station = UnitreeG1RightArmStation(meshcat_port_number=None)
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
        station = UnitreeG1RightArmStation(meshcat_port_number=None)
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


class UnitreeG1RightArmStationOptionsTest(unittest.TestCase):
    def test_other_options_build(self):
        """Test that the station builds without the gripper in the controller,
        without the built-in controller, and somewhere else in the world."""
        station = UnitreeG1RightArmStation(
            meshcat_port_number=None, model_gripper_in_controller=False
        )
        station.Finalize()
        self.assertIsNone(station.controller_gripper)

        station = UnitreeG1RightArmStation(
            meshcat_port_number=None, use_built_in_arm_controller=False
        )
        station.Finalize()
        self.assertEqual(station.GetInputPort("applied_arm_torque").size(), 7)
        self.assertTrue(station.HasOutputPort("measured_arm_position"))

        X_WorldPelvis = RigidTransform(
            RotationMatrix.MakeZRotation(0.5), [1.0, 2.0, 0.9]
        )
        station = UnitreeG1RightArmStation(
            meshcat_port_number=None, X_WorldBase=X_WorldPelvis
        )
        station.Finalize()
        context = station.plant.CreateDefaultContext()
        self.assertTrue(
            station.plant.GetFrameByName("pelvis")
            .CalcPoseInWorld(context)
            .IsNearlyEqualTo(X_WorldPelvis, 1e-12)
        )

    def test_without_a_gripper_keeping_it_in_the_body(self):
        """Test that with NoGripper, a profile that keeps the right gripper in
        the body builds, with the end effector between its fingers."""
        station = UnitreeG1RightArmStation(
            meshcat_port_number=None,
            gripper_type=GripperType.NoGripper,
            profile=G1_UPPER_BODY,
        )
        station.Finalize()
        plant = station.plant
        self.assertEqual(plant.num_positions(station.arm), 17)
        context = plant.CreateDefaultContext()
        X_WBase = plant.GetFrameByName(
            g1_gripper_base_link("right"), station.arm
        ).CalcPoseInWorld(context)
        X_WEndEffector = plant.GetFrameByName("end_effector").CalcPoseInWorld(context)
        self.assertTrue(
            X_WEndEffector.IsNearlyEqualTo(
                X_WBase @ X_DEX1_BASE_GRASP_FRAME @ RigidTransform([0, 0, 0.115]),
                1e-9,
            )
        )

    def test_refuses_profiles_it_cannot_drive(self):
        """Test that the profile must free the right arm and detach nothing but
        the right gripper."""
        left_arm = JointProfile(
            name="left_arm",
            active_joints=g1_arm_joints("left"),
            detached_links=(g1_gripper_base_link("right"),),
        )
        with self.assertRaisesRegex(ValueError, "must free all 7"):
            UnitreeG1RightArmStation(meshcat_port_number=None, profile=left_arm)

        both_grippers = JointProfile(
            name="right_arm_no_grippers",
            active_joints=G1_RIGHT_ARM.active_joints,
            detached_links=(
                g1_gripper_base_link("right"),
                g1_gripper_base_link("left"),
            ),
        )
        with self.assertRaisesRegex(ValueError, "may\\s+detach only"):
            UnitreeG1RightArmStation(meshcat_port_number=None, profile=both_grippers)

        free_fingers = JointProfile(
            name="upper_body_free_fingers",
            active_joints=G1_UPPER_BODY.active_joints
            + g1_gripper_finger_joints("right"),
        )
        with self.assertRaisesRegex(ValueError, "keep the right gripper's"):
            UnitreeG1RightArmStation(
                meshcat_port_number=None,
                gripper_type=GripperType.NoGripper,
                profile=free_fingers,
            )

    def test_attachment_is_a_fresh_copy(self):
        """Test that changing one station's gripper pose leaves later ones alone."""
        station = UnitreeG1RightArmStation(meshcat_port_number=None)
        expected = RigidTransform(station.X_FlangeGripper)
        station.X_FlangeGripper.set_translation([1.0, 2.0, 3.0])
        self.assertTrue(
            g1_right_gripper_attachment()[1].IsNearlyEqualTo(expected, 1e-15)
        )

    def test_finger_contact_spheres(self):
        """Test that each finger gets seven contact spheres with friction 1, each
        reaching the plane of the finger's innermost point (0.02294 m from the
        centre line), at most 0.5 mm proud of the face where the collision mesh
        slants away, and inside the face's width, and that they can be left
        out."""

        def contact_spheres(station):
            plant = station.plant
            inspector = station.scene_graph.model_inspector()
            found = {}
            for finger_name in GRIPPER_FINGER_PADS[
                GripperType.Unitree_Dex1_1
            ].pad_bodies:
                finger = plant.GetBodyByName(finger_name, station.gripper)
                found[finger_name] = [
                    (
                        inspector.GetPoseInFrame(geometry).translation(),
                        inspector.GetShape(geometry).radius(),
                        inspector.GetProximityProperties(geometry).GetProperty(
                            "material", "coulomb_friction"
                        ),
                    )
                    for geometry in plant.GetCollisionGeometriesForBody(finger)
                    if "contact_sphere" in inspector.GetName(geometry)
                ]
            return found

        triangles = {
            side: read_stl_triangles(MESH_DIR / f"dex1_col_{index}.stl")
            for side, index in [(-1.0, 1), (1.0, 2)]
        }
        station = UnitreeG1RightArmStation(meshcat_port_number=None)
        for (finger_name, spheres), side in zip(
            contact_spheres(station).items(), (-1.0, 1.0)
        ):
            self.assertEqual(len(spheres), 7, finger_name)
            for center, radius, friction in spheres:
                self.assertEqual(friction.static_friction(), 1.0)
                self.assertEqual(friction.dynamic_friction(), 1.0)
                # The mesh's cross-section at the sphere's x, near its z
                points = mesh_slice(triangles[side], center[0])
                # Distances from the centre line on this finger's side (a
                # sphere on the other side would come out negative)
                face_y = np.min(side * points[:, 1])
                innermost = side * center[1] - radius
                self.assertAlmostEqual(innermost, 0.02294, places=12)
                self.assertLessEqual(face_y - innermost, 5e-4)
                self.assertGreaterEqual(face_y - innermost, -1e-6)
                on_face = points[side * points[:, 1] < face_y + 5e-4]
                self.assertGreaterEqual(center[2] - radius, on_face[:, 2].min())
                self.assertLessEqual(center[2] + radius, on_face[:, 2].max())

        station = UnitreeG1RightArmStation(
            meshcat_port_number=None, finger_contact_spheres=False
        )
        for spheres in contact_spheres(station).values():
            self.assertEqual(spheres, [])

    def test_show_collision_geometry(self):
        """Test that Meshcat draws the collision geometry, finger contact spheres
        included, only when asked to, and the visual geometry either way."""
        for options, expected in [
            ({}, False),
            ({"show_collision_geometry": True}, True),
        ]:
            with self.subTest(options=options):
                station = UnitreeG1RightArmStation(meshcat_port_number=0, **options)
                station.Finalize()
                station.ForcedPublish(station.CreateDefaultContext())

                inspector = station.scene_graph.model_inspector()
                finger = station.plant.GetBodyByName(
                    "right_dex1_finger_link_1", station.gripper
                )
                names = [
                    inspector.GetName(geometry).replace("::", "/")
                    for geometry in station.plant.GetCollisionGeometriesForBody(finger)
                ]
                spheres = [name for name in names if "contact_sphere" in name]
                self.assertEqual(len(spheres), 7)
                link_path = (
                    f"{station.plant.GetModelInstanceName(station.gripper)}"
                    "/right_dex1_finger_link_1"
                )
                self.assertTrue(
                    station.meshcat.HasPath(f"/drake/visualizer/{link_path}")
                )
                for sphere in spheres:
                    path = f"/drake/proximity/{link_path}/{sphere}"
                    self.assertEqual(station.meshcat.HasPath(path), expected, path)

    def test_held_object_pose_in_the_gripper_body(self):
        """Test that held_object_pose_in_body() gives the gripper base link and
        the object's pose in it, from its pose in the grasp frame."""
        station = UnitreeG1RightArmStation(meshcat_port_number=None)
        station.Finalize()
        plant = station.plant
        context = plant.CreateDefaultContext()
        plant.SetPositions(context, station.arm, Q_HOLD)
        X_GraspObject = RigidTransform(
            RotationMatrix.MakeZRotation(0.3), [0.01, -0.02, 0.12]
        )
        body_index, X_BodyObject = held_object_pose_in_body(
            plant, station.gripper, GripperType.Unitree_Dex1_1, X_GraspObject
        )
        body = plant.get_body(body_index)
        self.assertEqual(body.name(), "right_dex1_base_link")
        X_WGrasp = plant.GetFrameByName(
            "right_dex1_grasp_frame", station.gripper
        ).CalcPoseInWorld(context)
        self.assertTrue(
            (plant.EvalBodyPoseInWorld(context, body) @ X_BodyObject).IsNearlyEqualTo(
                X_WGrasp @ X_GraspObject, 1e-12
            )
        )

    def test_without_a_gripper(self):
        """Test that the station can leave the gripper off."""
        station = UnitreeG1RightArmStation(
            meshcat_port_number=None, gripper_type=GripperType.NoGripper
        )
        station.Finalize()
        self.assertEqual(station.plant.num_positions(), 7)
        self.assertFalse(station.HasInputPort("gripper_target"))
        self.assertFalse(station.HasOutputPort("gripper_state"))

    def test_other_profiles(self):
        """Test that a profile with the waist moves the waist too, and that a
        profile that keeps the gripper in the body needs NoGripper."""
        station = UnitreeG1RightArmStation(
            meshcat_port_number=None, profile=G1_RIGHT_ARM_WAIST
        )
        station.Finalize()
        self.assertEqual(station.plant.num_positions(station.arm), 10)
        self.assertEqual(station.controller_plant.num_positions(), 10)

        with self.assertRaisesRegex(ValueError, "keeps the right gripper"):
            UnitreeG1RightArmStation(meshcat_port_number=None, profile=G1_UPPER_BODY)

    def test_refuses_other_grippers(self):
        """Test that the G1 carries only the Dex1-1, and other arms not it."""
        with self.assertRaisesRegex(ValueError, "Dex1-1"):
            UnitreeG1RightArmStation(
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

    def test_measured_velocity(self):
        """Test that closing fingers measure a negative velocity, opening ones a
        positive one, scaled by the gripper's width."""
        for v in [-0.1, 0.1]:
            # (The measured outputs recompute when time changes, not when an
            # input does, so each value gets a fresh context)
            self.context = self.controller.CreateDefaultContext()
            self.evaluate([0.0, 0.0, v, v], target=0.0)
            velocity = self.controller.GetOutputPort("measured_gripper_velocity").Eval(
                self.context
            )
            np.testing.assert_allclose(
                velocity, [v / self.controller.gripper_width], rtol=1e-12
            )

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

    def test_velocity_targets_and_damping(self):
        """Test velocity targets (positive closes) and that moving fingers are
        damped."""
        tau, _ = self.evaluate(
            [0.0245, 0.0245, 0, 0], target=1.0, target_type=GripperTarget.kVelocity
        )
        self.assertTrue(np.all(tau < 0))
        tau, _ = self.evaluate(
            [0.0245, 0.0245, 0, 0], target=-1.0, target_type=GripperTarget.kVelocity
        )
        self.assertTrue(np.all(tau > 0))

        # Fingers opening at their target position are pushed back
        tau, _ = self.evaluate([0.0245, 0.0245, 0.1, 0.1], target=0.0)
        self.assertTrue(np.all(tau < 0))
        np.testing.assert_allclose(tau, -self.controller.Kd @ [0.1, 0.1])

    def test_joint_positions_for_position_targets(self):
        """Test the joint positions for open, closed and halfway targets."""
        find = self.controller.find_joint_positions_for_position_target
        np.testing.assert_allclose(find(0.0), [0.0245, 0.0245])
        np.testing.assert_allclose(find(1.0), [-0.02, -0.02])
        width = self.controller.gripper_width
        np.testing.assert_allclose(find(0.5), [0.5 * width - 0.02294] * 2)


if __name__ == "__main__":
    unittest.main()
