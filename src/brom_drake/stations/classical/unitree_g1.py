"""
unitree_g1.py
Description:

    The ``UnitreeG1RightArmStation``: a Unitree G1 humanoid, standing with its pelvis
    held in place, that reaches and grasps with its right arm and its Dex1-1
    gripper. Every other joint is locked by a joint profile (see
    ``brom_drake.robots.humanoids``), so the station drives the arm the same way
    as the other classical stations drive theirs.
"""

import xml.etree.ElementTree as ET
from functools import lru_cache
from typing import Optional, Sequence, Tuple, Union

import numpy as np
from pydrake.all import (
    CoulombFriction,
    Parser,
    RigidTransform,
    RollPitchYaw,
    RotationMatrix,
    Sphere,
)
from pydrake.multibody.tree import FixedOffsetFrame

# Local imports
from brom_drake.control.grippers.gripper_controller import (
    DEX1_FINGER_FACE_OFFSET,
    DEX1_FINGER_JOINT_LIMITS,
)
from brom_drake.robots.gripper_geometry import GRIPPER_FINGER_PADS
from brom_drake.robots.gripper_type import GripperType
from brom_drake.robots.humanoids import (
    G1_BASE_LINK,
    G1_DEX1_URDF_PATH,
    G1_RIGHT_ARM,
    G1_STANDING_PELVIS_HEIGHT,
    JointProfile,
    ProfileModels,
    g1_arm_joints,
    g1_gripper_base_link,
    g1_gripper_finger_joints,
    g1_wrist_link,
    write_profile_urdfs,
)
from brom_drake.robots.humanoids.joint_profile import origin_transform
from brom_drake.stations.classical.classical_arm_station import ClassicalArmStation

#: The G1's right gripper (the Dex1-1's base link)
G1_RIGHT_GRIPPER_BASE_LINK = g1_gripper_base_link("right")

#: The frame that the station adds on the right gripper's base link for grasp
#: poses. Its z-axis points along the fingers (the base link's x-axis) and its
#: y-axis is the base link's, along which the fingers close.
G1_RIGHT_GRASP_FRAME = GRIPPER_FINGER_PADS[GripperType.Unitree_Dex1_1].base_link

#: The pose of ``G1_RIGHT_GRASP_FRAME`` in the gripper's base link
X_DEX1_BASE_GRASP_FRAME = RigidTransform(RotationMatrix.MakeYRotation(np.pi / 2))

#: Where the station puts small contact spheres on each finger's inner face, in
#: the gripper's base link at q = 0, in meters: (x, z), where x is along the
#: fingers and z across them. The face runs from x = 0.095 m to the fingertip
#: at 0.140 m and narrows from about +/-13 mm (up to x = 0.115 m) to +/-2.5 mm at
#: the tip; each sphere sits inside it (read from the finger's collision mesh,
#: dex1_col_1.stl). The spheres reach the face's innermost offset
#: (``DEX1_FINGER_FACE_OFFSET``, at the tip), so they lie in one plane: the face
#: itself slants away from the centre line by 0.4 mm toward the palm, and spheres
#: that followed it would leave only the one nearest the tip touching.
DEX1_PAD_SPHERES = (
    # Down the middle of the face, where a round object along the fingers
    # (such as an upright can, grasped from above) touches it
    (0.097, 0.0),
    (0.115, 0.0),
    (0.133, 0.0),
    # Toward its edges, for flat objects
    (0.097, -0.008),
    (0.097, 0.008),
    (0.115, -0.008),
    (0.115, 0.008),
)

#: The contact spheres' radius (m)
DEX1_PAD_SPHERE_RADIUS = 0.003

#: The friction of the contact spheres
DEX1_PAD_FRICTION = CoulombFriction(static_friction=1.0, dynamic_friction=1.0)

#: The pelvis pose of a G1 standing with its feet on the ground at the world origin
X_WORLD_PELVIS_STANDING = RigidTransform([0.0, 0.0, G1_STANDING_PELVIS_HEIGHT])

#: The reflected inertia of each arm joint's motor and gearbox (kg m^2). A
#: PLACEHOLDER: Unitree's URDF has none, and we have no published value for the
#: G1. Without some, the wrist is too light for the controller's gains.
DEFAULT_G1_REFLECTED_INERTIA = 0.05

#: The profile of the gripper copy in the controller plant: no free joints, the
#: fingers held open (as the Robotiq 2F-85's static copy is)
_STATIC_OPEN_DEX1 = JointProfile(
    name="static_open",
    active_joints=(),
    nominal_positions={
        joint: DEX1_FINGER_JOINT_LIMITS[1]
        for joint in g1_gripper_finger_joints("right")
    },
    description="The right Dex1-1 with its fingers held open.",
)


@lru_cache(maxsize=None)
def _right_gripper_attachment_joint() -> Tuple[str, Tuple[float, ...]]:
    """The parent link of the right gripper's (fixed) attaching joint, and its
    origin as (x, y, z, roll, pitch, yaw), read once from the G1 model."""
    robot = ET.parse(G1_DEX1_URDF_PATH).getroot()
    for joint in robot.findall("joint"):
        if joint.find("child").get("link") != G1_RIGHT_GRIPPER_BASE_LINK:
            continue
        if joint.get("type") != "fixed":
            raise RuntimeError(
                f"{G1_DEX1_URDF_PATH} attaches {G1_RIGHT_GRIPPER_BASE_LINK} with a "
                f'{joint.get("type")} joint; the station expects a fixed one.'
            )
        X = origin_transform(joint)
        rpy = RollPitchYaw(X.rotation()).vector()
        return joint.find("parent").get("link"), tuple(X.translation()) + tuple(rpy)
    raise RuntimeError(
        f"{G1_DEX1_URDF_PATH} has no joint that attaches {G1_RIGHT_GRIPPER_BASE_LINK}."
    )


def g1_right_gripper_attachment() -> Tuple[str, RigidTransform]:
    """
    *Description*

    Where the full G1 model attaches the right gripper: the parent link (the
    right wrist) and the pose of the gripper's base link in it. Each call
    returns a new ``RigidTransform``.
    """
    parent, values = _right_gripper_attachment_joint()
    return parent, RigidTransform(RollPitchYaw(values[3:]), values[:3])


class UnitreeG1RightArmStation(ClassicalArmStation):
    """
    *Description*

    A template system diagram for controlling a Unitree G1 (29 body joints, with
    Dex1-1 grippers) in a simulated environment, through its right arm. It is a
    ``ClassicalArmStation``, with the same controller and arm ports as the
    ``KinovaGen3Station`` and ``UR10eStation``.

    The pelvis is welded to the world at ``X_WorldBase``: by default, standing
    with its feet on the ground at the world origin, facing +x. The joint
    profile (``G1_RIGHT_ARM`` by default) chooses which joints move; the others
    are locked at the profile's nominal positions (straight legs, arms down).
    The right gripper is a model of its own (``station.gripper``), welded to the
    right wrist where the full model attaches it, so the gripper controller
    drives its two fingers.

    Each finger also gets seven small contact spheres on its inner face
    (``DEX1_PAD_SPHERES``), in one plane with its innermost point. The
    finger's own collision geometry is a convex mesh, which touches a round
    object at a single point, so two fingers would hold it on one axis that it
    could turn about (a can swings out of the grip as it is lifted). The
    spheres touch it at several points along each finger. Pass
    ``finger_contact_spheres=False`` to leave them out.

    The "end_effector" frame is between the fingers' inner faces, 0.115 m out
    from the gripper's base (about 25 mm short of the fingertips), with its z-axis
    pointing along the fingers (out of the gripper), like the other stations'.
    Unlike theirs, its y-axis is the axis the fingers close along (the Robotiq
    stations' pads close along their end effector's x-axis), as in the
    ``right_dex1_grasp_frame`` that grasp poses are given in.

    *Parameters*

    time_step: float, optional
        The time step of the station's plants, by default 0.002.

    meshcat_port_number: int, optional
        The port number for meshcat visualization, by default 7001.
        Use None to disable meshcat.

    gripper_type: GripperType, optional
        ``GripperType.Unitree_Dex1_1`` (the default), or ``GripperType.NoGripper``
        for no gripper model of its own (no gripper ports). With
        ``NoGripper``, a profile that detaches the right gripper leaves it off
        (the arm ends at the wrist), and one that keeps it in the body (such as
        ``G1_UPPER_BODY``) holds it at the profile's nominal finger positions.

    model_gripper_in_controller: bool, optional
        Whether the arm controller's model includes the gripper (with its
        fingers open), by default True.

    X_WorldBase: RigidTransform, optional
        The pose of the pelvis in the world frame. By default (None),
        ``X_WORLD_PELVIS_STANDING``.

    use_built_in_arm_controller: bool, optional
        Whether the station controls the arm itself, by default True. When False,
        the arm takes torques on ``applied_arm_torque``, for a performer of
        ``kJointTrajectoryTracker`` (see ``ClassicalArmStation``).

    reflected_inertia: float or list of floats, optional
        The reflected inertia of each free joint's motor and gearbox (kg m^2),
        by default 0.05 kg m^2 per joint (``DEFAULT_G1_REFLECTED_INERTIA``), a
        placeholder. Use None for none, as in Unitree's URDF.

    profile: JointProfile, optional
        Which of the G1's joints move, by default ``G1_RIGHT_ARM`` (the right
        arm's 7 joints). The profile must free the right arm's 7 joints, may
        detach nothing but the right gripper, and may not free the right
        gripper's fingers (the arm controller would drive them). With the Dex1-1, it must detach
        the right gripper (as ``G1_RIGHT_ARM`` and ``G1_RIGHT_ARM_WAIST`` do).
        The free joints' order is ``station.profile_models.active_joints``.

    finger_contact_spheres: bool, optional
        Whether to add the contact spheres to the fingers' inner faces, by
        default True. They are collision geometry, so Meshcat draws them only
        with ``show_collision_geometry=True``.

    show_collision_geometry: bool, optional
        Whether Meshcat also draws the collision geometry (see
        ``ClassicalArmStation``), by default False. To see the contact spheres,
        hide the ``drake/visualizer`` layer in Meshcat's controls.

    *Diagram*

    With the built-in controller and ``G1_RIGHT_ARM``, the station takes
    ``desired_joint_positions`` (size 7), ``gripper_target`` and
    ``gripper_target_type``, and outputs ``gripper_state`` (size 4: the two
    fingers' positions, then their velocities). The arm-related output ports
    are prefixed with ``unitree_g1`` (e.g., ``unitree_g1_arm_position_measured``).
    """

    station_name: str = "UnitreeG1_Station"
    arm_port_prefix: str = "unitree_g1"
    flange_frame_name: str = g1_wrist_link("right")
    base_frame_name: str = G1_BASE_LINK

    def __init__(
        self,
        time_step: float = 0.002,
        meshcat_port_number: int = 7001,
        gripper_type: GripperType = GripperType.Unitree_Dex1_1,
        model_gripper_in_controller: bool = True,
        X_WorldBase: Optional[RigidTransform] = None,
        use_built_in_arm_controller: bool = True,
        reflected_inertia: Optional[
            Union[float, Sequence[float]]
        ] = DEFAULT_G1_REFLECTED_INERTIA,
        profile: JointProfile = G1_RIGHT_ARM,
        finger_contact_spheres: bool = True,
        show_collision_geometry: bool = False,
    ):
        if gripper_type not in (GripperType.Unitree_Dex1_1, GripperType.NoGripper):
            raise ValueError(
                "The UnitreeG1RightArmStation carries the Dex1-1 gripper "
                f"(GripperType.Unitree_Dex1_1) or none, not {gripper_type.name}."
            )
        missing_arm_joints = [
            joint
            for joint in g1_arm_joints("right")
            if joint not in profile.active_joints
        ]
        if missing_arm_joints:
            raise ValueError(
                f'The profile "{profile.name}" locks the right arm\'s '
                f"{', '.join(missing_arm_joints)}; the station drives the right arm, "
                "so its profile must free all 7 of its joints."
            )
        free_fingers = [
            joint
            for joint in g1_gripper_finger_joints("right")
            if joint in profile.active_joints
        ]
        if free_fingers:
            raise ValueError(
                f'The profile "{profile.name}" frees {", ".join(free_fingers)}; the '
                "arm controller would drive them, so keep the right gripper's "
                "fingers locked or detached."
            )
        other_detached = [
            link
            for link in profile.detached_links
            if link != G1_RIGHT_GRIPPER_BASE_LINK
        ]
        if other_detached:
            raise ValueError(
                f'The profile "{profile.name}" detaches {", ".join(other_detached)}; '
                "the station would leave them out of the simulation, so it may "
                f"detach only {G1_RIGHT_GRIPPER_BASE_LINK}."
            )
        if (
            gripper_type == GripperType.Unitree_Dex1_1
            and G1_RIGHT_GRIPPER_BASE_LINK not in profile.detached_links
        ):
            raise ValueError(
                f'The profile "{profile.name}" keeps the right gripper in the body; '
                "detach it (as G1_RIGHT_ARM does) so the station can drive its "
                "fingers, or use GripperType.NoGripper."
            )

        self.profile = profile
        self.finger_contact_spheres = finger_contact_spheres
        self.profile_models: ProfileModels = write_profile_urdfs(
            G1_DEX1_URDF_PATH, profile
        )
        super().__init__(
            time_step=time_step,
            meshcat_port_number=meshcat_port_number,
            gripper_type=gripper_type,
            model_gripper_in_controller=model_gripper_in_controller,
            X_WorldBase=X_WORLD_PELVIS_STANDING if X_WorldBase is None else X_WorldBase,
            use_built_in_arm_controller=use_built_in_arm_controller,
            reflected_inertia=reflected_inertia,
            show_collision_geometry=show_collision_geometry,
        )

    def arm_urdf_path(self) -> str:
        """
        *Description*

        The G1's body for the station's profile (its free joints only), as
        ``write_profile_urdfs()`` wrote it.
        """
        return str(self.profile_models.body_urdf)

    def X_FlangeGripperBase(self) -> RigidTransform:
        """
        *Description*

        The pose of the right gripper's base link in the right wrist's frame,
        where the full G1 model attaches it.
        """
        parent, X_ParentGripper = g1_right_gripper_attachment()
        if parent != self.flange_frame_name:
            raise RuntimeError(
                f"The G1 model attaches {G1_RIGHT_GRIPPER_BASE_LINK} to {parent}, "
                f"not to {self.flange_frame_name}."
            )
        return X_ParentGripper

    def end_effector_pose_in_flange(self) -> RigidTransform:
        """
        *Description*

        Between the Dex1-1's fingers (at ``p_BaseGraspPoint_open`` in the grasp
        frame), with its z-axis along the fingers. Without a gripper, the same
        pose: where the gripper's grasp point would be.
        """
        p_GraspFrameEndEffector = GRIPPER_FINGER_PADS[
            GripperType.Unitree_Dex1_1
        ].p_BaseGraspPoint_open
        return (
            self.X_FlangeGripperBase()
            @ X_DEX1_BASE_GRASP_FRAME
            @ RigidTransform(np.array(p_GraspFrameEndEffector))
        )

    def add_gripper(self):
        """
        *Description*

        Adds the right Dex1-1 gripper (unless ``gripper_type`` is ``NoGripper``),
        its grasp frame and its controller, and a static copy of it to the
        controller plant if ``model_gripper_in_controller``.
        """
        if self.gripper_type == GripperType.NoGripper:
            return

        gripper_urdf = self.profile_models.detached_urdfs[G1_RIGHT_GRIPPER_BASE_LINK]
        self.gripper = Parser(plant=self.plant).AddModels(
            self.converted_urdf_path(str(gripper_urdf))
        )[0]
        self.X_FlangeGripper = self.X_FlangeGripperBase()
        self.plant.WeldFrames(
            self.plant.GetFrameByName(self.flange_frame_name, self.arm),
            self.plant.GetFrameByName(G1_RIGHT_GRIPPER_BASE_LINK, self.gripper),
            self.X_FlangeGripper,
        )
        if self.finger_contact_spheres:
            self.add_finger_contact_spheres()
        self.gripper_grasp_frame = self.plant.AddFrame(
            FixedOffsetFrame(
                G1_RIGHT_GRASP_FRAME,
                self.plant.GetFrameByName(G1_RIGHT_GRIPPER_BASE_LINK, self.gripper),
                X_DEX1_BASE_GRASP_FRAME,
                self.gripper,
            )
        )

        if self.model_gripper_in_controller:
            static_urdf = write_profile_urdfs(gripper_urdf, _STATIC_OPEN_DEX1).body_urdf
            self.controller_gripper = Parser(plant=self.controller_plant).AddModels(
                self.converted_urdf_path(str(static_urdf))
            )[0]
            self.controller_plant.WeldFrames(
                self.controller_plant.GetFrameByName(
                    self.flange_frame_name, self.controller_arm
                ),
                self.controller_plant.GetFrameByName(
                    G1_RIGHT_GRIPPER_BASE_LINK, self.controller_gripper
                ),
                self.X_FlangeGripper,
            )

        self.add_gripper_controller()

    def add_finger_contact_spheres(self):
        """
        *Description*

        Adds the contact spheres to each finger's inner face (collision
        geometry only), reaching the plane of the face's innermost point (up to
        0.4 mm proud of the face where it slants away). See the class
        description.
        """
        pads = GRIPPER_FINGER_PADS[GripperType.Unitree_Dex1_1]
        for finger_name, side in zip(pads.pad_bodies, (-1.0, 1.0)):
            finger = self.plant.GetBodyByName(finger_name, self.gripper)
            # Inside the finger, so each sphere's surface reaches the face
            y = side * (DEX1_FINGER_FACE_OFFSET + DEX1_PAD_SPHERE_RADIUS)
            for ii, (x, z) in enumerate(DEX1_PAD_SPHERES):
                self.plant.RegisterCollisionGeometry(
                    finger,
                    RigidTransform([x, y, z]),
                    Sphere(DEX1_PAD_SPHERE_RADIUS),
                    f"{finger_name}_contact_sphere_{ii}",
                    DEX1_PAD_FRICTION,
                )
