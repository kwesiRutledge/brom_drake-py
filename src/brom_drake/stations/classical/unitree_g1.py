"""
unitree_g1.py
Description:

    The ``UnitreeG1Station``: a Unitree G1 humanoid, standing with its pelvis
    held in place, that reaches and grasps with its right arm and its Dex1-1
    gripper. Every other joint is locked by a joint profile (see
    ``brom_drake.robots.humanoids``), so the station drives the arm the same way
    as the other classical stations drive theirs.
"""

from typing import Optional, Sequence, Union

import numpy as np
from pydrake.all import Parser, RigidTransform, RotationMatrix
from pydrake.multibody.tree import FixedOffsetFrame

# Local imports
from brom_drake.robots.gripper_geometry import GRIPPER_FINGER_PADS
from brom_drake.robots.gripper_type import GripperType
from brom_drake.robots.humanoids import (
    G1_BASE_LINK,
    G1_DEX1_URDF_PATH,
    G1_RIGHT_ARM,
    G1_STANDING_PELVIS_HEIGHT,
    JointProfile,
    ProfileModels,
    g1_gripper_base_link,
    g1_gripper_finger_joints,
    g1_wrist_link,
    write_profile_urdfs,
)
from brom_drake.stations.classical.classical_arm_station import ClassicalArmStation

#: The G1's right gripper (the Dex1-1's base link)
G1_RIGHT_GRIPPER_BASE_LINK = g1_gripper_base_link("right")

#: The frame that the station adds on the right gripper's base link for grasp
#: poses. Its z-axis points along the fingers (the base link's x-axis) and its
#: y-axis is the base link's, along which the fingers close.
G1_RIGHT_GRASP_FRAME = GRIPPER_FINGER_PADS[GripperType.Unitree_Dex1_1].base_link

#: The pose of ``G1_RIGHT_GRASP_FRAME`` in the gripper's base link
X_DEX1_BASE_GRASP_FRAME = RigidTransform(RotationMatrix.MakeYRotation(np.pi / 2))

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
    nominal_positions={joint: 0.0245 for joint in g1_gripper_finger_joints("right")},
    description="The right Dex1-1 with its fingers held open.",
)


class UnitreeG1Station(ClassicalArmStation):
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

    The "end_effector" frame is between the gripper's fingertips, with its z-axis
    pointing along the fingers (out of the gripper), like the other stations'.

    *Parameters*

    time_step: float, optional
        The time step of the station's plants, by default 0.002.

    meshcat_port_number: int, optional
        The port number for meshcat visualization, by default 7001.
        Use None to disable meshcat.

    gripper_type: GripperType, optional
        ``GripperType.Unitree_Dex1_1`` (the default), or ``GripperType.NoGripper``
        to leave the right gripper off (the arm then ends at the wrist).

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
        arm's 7 joints). With a gripper, the profile must keep the right wrist
        in the body and detach the right gripper (as ``G1_RIGHT_ARM`` and
        ``G1_RIGHT_ARM_WAIST`` do). The free joints' order is
        ``station.profile_models.active_joints``.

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
    ):
        if gripper_type not in (GripperType.Unitree_Dex1_1, GripperType.NoGripper):
            raise ValueError(
                "The UnitreeG1Station carries the Dex1-1 gripper "
                f"(GripperType.Unitree_Dex1_1) or none, not {gripper_type.name}."
            )
        if self.flange_frame_name in _links_moved_off_body(profile):
            raise ValueError(
                f'The profile "{profile.name}" detaches the right wrist, which the '
                "station's arm ends at."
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
        parent, X_ParentGripper = self.profile_models.attachments[
            G1_RIGHT_GRIPPER_BASE_LINK
        ]
        assert parent == self.flange_frame_name, parent
        return X_ParentGripper

    def end_effector_pose_in_flange(self) -> RigidTransform:
        """
        *Description*

        Between the Dex1-1's fingertips (``p_BaseGraspPoint_open`` in the
        grasp frame), with its z-axis along the fingers. Without a gripper, the
        same pose: where the fingertips would be.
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


def _links_moved_off_body(profile: JointProfile) -> set:
    """The right wrist, if the profile detaches it or a link above it."""
    # The links from the pelvis to the right wrist
    chain = {
        "right_shoulder_pitch_link",
        "right_shoulder_roll_link",
        "right_shoulder_yaw_link",
        "right_elbow_link",
        "right_wrist_roll_link",
        "right_wrist_pitch_link",
        "right_wrist_yaw_link",
        "torso_link",
        "waist_yaw_link",
        "waist_roll_link",
    }
    if chain & set(profile.detached_links):
        return {g1_wrist_link("right")}
    return set()
