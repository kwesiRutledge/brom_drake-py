"""
The Unitree G1 humanoid (29 joints, with Unitree's Dex1-1 two-finger grippers),
and the joint profiles that brom_drake uses it with.

The model is ``robots/models/unitree/g1/g1_29dof_mode_15_with_dex1_1.urdf`` (see
the readme in that folder). Every profile here uses that one file:

- ``G1_RIGHT_ARM``: the right arm's 7 joints; the right gripper is detached so a
  station can drive it as a gripper. For pick and place.
- ``G1_RIGHT_ARM_WAIST``: the same, plus the 3 waist joints, for a longer reach.
- ``G1_UPPER_BODY``: both arms and the waist (17 joints), grippers held at 0, for
  simple movements such as waving.
- ``G1_WHOLE_BODY``: all 29 body joints, for whole-body control (the pelvis is
  free unless a station welds it).

Locked joints are held at 0 (standing straight, arms at the sides), except where
a profile says otherwise.
"""

from importlib import resources as impresources
from typing import Dict, Tuple

from brom_drake import robots
from brom_drake.robots.humanoids.joint_profile import JointProfile

#: The G1's URDF (29 body joints and two Dex1-1 grippers)
G1_DEX1_URDF_PATH = str(
    impresources.files(robots) / "models/unitree/g1/g1_29dof_mode_15_with_dex1_1.urdf"
)

#: The G1's root link
G1_BASE_LINK = "pelvis"

#: Height (m) of the pelvis above the floor when the G1 stands with every joint
#: at 0: the bottoms of its foot contact spheres are 0.7919 m below the pelvis.
G1_STANDING_PELVIS_HEIGHT = 0.7919

_SIDES = ("left", "right")


def g1_leg_joints(side: str) -> Tuple[str, ...]:
    """The 6 joints of one leg (``side`` is ``"left"`` or ``"right"``), hip to ankle."""
    _check_side(side)
    return tuple(
        f"{side}_{name}_joint"
        for name in (
            "hip_pitch",
            "hip_roll",
            "hip_yaw",
            "knee",
            "ankle_pitch",
            "ankle_roll",
        )
    )


def g1_arm_joints(side: str) -> Tuple[str, ...]:
    """The 7 joints of one arm (``side`` is ``"left"`` or ``"right"``), shoulder to wrist."""
    _check_side(side)
    return tuple(
        f"{side}_{name}_joint"
        for name in (
            "shoulder_pitch",
            "shoulder_roll",
            "shoulder_yaw",
            "elbow",
            "wrist_roll",
            "wrist_pitch",
            "wrist_yaw",
        )
    )


def g1_gripper_finger_joints(side: str) -> Tuple[str, ...]:
    """The 2 prismatic finger joints of one Dex1-1 gripper."""
    _check_side(side)
    return (f"{side}_dex1_finger_joint_1", f"{side}_dex1_finger_joint_2")


def g1_gripper_base_link(side: str) -> str:
    """The base link of one Dex1-1 gripper (welded to that arm's wrist)."""
    _check_side(side)
    return f"{side}_dex1_base_link"


def g1_wrist_link(side: str) -> str:
    """The last link of one arm, which the gripper is welded to."""
    _check_side(side)
    return f"{side}_wrist_yaw_link"


def _check_side(side: str):
    if side not in _SIDES:
        raise ValueError(f'side must be "left" or "right"; received "{side}".')


#: The 3 waist joints
G1_WAIST_JOINTS: Tuple[str, ...] = (
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
)

#: All 29 body joints (legs, waist, arms), in the order the URDF lists them
G1_BODY_JOINTS: Tuple[str, ...] = (
    g1_leg_joints("left")
    + g1_leg_joints("right")
    + G1_WAIST_JOINTS
    + g1_arm_joints("left")
    + g1_arm_joints("right")
)

#: The right arm, with the right gripper detached (for pick and place)
G1_RIGHT_ARM = JointProfile(
    name="right_arm",
    active_joints=g1_arm_joints("right"),
    detached_links=(g1_gripper_base_link("right"),),
    description="The right arm's 7 joints; the right gripper is a separate model.",
)

#: The right arm and the waist, with the right gripper detached
G1_RIGHT_ARM_WAIST = JointProfile(
    name="right_arm_waist",
    active_joints=G1_WAIST_JOINTS + g1_arm_joints("right"),
    detached_links=(g1_gripper_base_link("right"),),
    description="The waist and the right arm (10 joints), for a longer reach.",
)

#: Both arms and the waist; the grippers are locked
G1_UPPER_BODY = JointProfile(
    name="upper_body",
    active_joints=G1_WAIST_JOINTS + g1_arm_joints("left") + g1_arm_joints("right"),
    description="The waist and both arms (17 joints), for simple movements.",
)

#: Every body joint; the grippers are locked
G1_WHOLE_BODY = JointProfile(
    name="whole_body",
    active_joints=G1_BODY_JOINTS,
    description="All 29 body joints, for whole-body control.",
)

#: The G1's profiles, by name
G1_PROFILES: Dict[str, JointProfile] = {
    profile.name: profile
    for profile in (G1_RIGHT_ARM, G1_RIGHT_ARM_WAIST, G1_UPPER_BODY, G1_WHOLE_BODY)
}
