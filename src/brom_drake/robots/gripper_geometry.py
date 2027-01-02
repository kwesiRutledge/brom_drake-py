"""
Plain data about the grippers that brom_drake ships, and the grasp point
computed from it.

The table in this module is data on purpose (names and numbers only), so that
other languages (for example a C++ port) can read the same values.
"""

from dataclasses import dataclass
from typing import Dict, Tuple

import numpy as np
from pydrake.all import (
    BodyIndex,
    Context,
    ModelInstanceIndex,
    MultibodyPlant,
    RigidTransform,
)

from .gripper_type import GripperType


@dataclass(frozen=True)
class GripperFingerPads:
    """
    *Description*

    Where a gripper's finger pads are.

    The *grasp point* of a gripper is the midpoint of its two finger pads'
    contact centres (``p_PadContact`` in each pad body's frame): the point an
    object should be at to be held between the pads.

    *Parameters*

    base_link: str
        The name of the gripper's base *frame*: the frame that grasp poses are
        given in, with its z-axis pointing out of the gripper (the approach
        axis). For the Robotiq 2F-85 it is also a body, the base link (which a
        wrist or puppet attaches to). For the Dex1-1, whose base link points
        out of the gripper along x, it is a frame on the base link that
        ``UnitreeG1RightArmStation`` adds, so look it up as a frame
        (``GetFrameByName``), not as a body.

    pad_bodies: Tuple[str, str]
        The names of the two finger pad bodies.

    p_BaseGraspPoint_open: Tuple[float, float, float]
        The grasp point in the base frame when the gripper is fully open, in
        meters. A grasp selection algorithm can use it to place the pads (rather
        than the base frame) on the object.

    closing_axis: str
        The axis of the base frame (``"x"``, ``"y"`` or ``"z"``) along which the
        pads move toward each other.

    p_PadContact: Tuple[Tuple[float, float, float], Tuple[float, float, float]]
        The centre of each pad's contact surface in that pad body's frame, in
        meters. Zero (the default) where the pad body's frame is already there,
        as for the Robotiq 2F-85's pads.
    """

    base_link: str
    pad_bodies: Tuple[str, str]
    p_BaseGraspPoint_open: Tuple[float, float, float]
    closing_axis: str
    p_PadContact: Tuple[Tuple[float, float, float], Tuple[float, float, float]] = (
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
    )


GRIPPER_FINGER_PADS: Dict[GripperType, GripperFingerPads] = {
    GripperType.Robotiq_2f_85: GripperFingerPads(
        base_link="robotiq_arg2f_base_link",
        pad_bodies=("left_inner_finger_pad", "right_inner_finger_pad"),
        # The pad frames are at (0, -/+0.0462, 0.1303) m in the base link when open
        p_BaseGraspPoint_open=(0.0, 0.0, 0.130),
        closing_axis="y",
    ),
    # The G1's RIGHT Dex1-1 (the names are the right gripper's, the only one
    # that UnitreeG1RightArmStation drives)
    GripperType.Unitree_Dex1_1: GripperFingerPads(
        # A frame on right_dex1_base_link, turned so its z-axis points along the
        # fingers (the base link's x-axis) and its y-axis is the base link's;
        # UnitreeG1RightArmStation adds it
        base_link="right_dex1_grasp_frame",
        pad_bodies=("right_dex1_finger_link_1", "right_dex1_finger_link_2"),
        # Each finger's inner face is ridged: it is closest to the centre line on
        # the fingertip pad (0.140 to 0.143 m along the base link's x-axis) and
        # on two bumps (about 0.092 and 0.115 m), and recessed between them. The
        # grasp point is on the bump at 0.115 m, -/+0.0474 m from each face when
        # open. (The base link's x-axis is the grasp frame's z-axis.)
        p_BaseGraspPoint_open=(0.0, 0.0, 0.115),
        closing_axis="y",
        # That bump on each finger's inner face, in the finger's frame (which is
        # at the base link's origin when the finger's joint is at 0). The y is
        # the face's innermost offset, on the fingertip pad; the bump itself is
        # about 0.2 mm further out.
        p_PadContact=((0.115, -0.02294, 0.0), (0.115, 0.02294, 0.0)),
    ),
}
"""
The finger pads of each gripper that has them, by :py:class:`GripperType`.
:py:attr:`GripperType.NoGripper` has no entry.
"""


def get_gripper_finger_pads(gripper_type: GripperType) -> GripperFingerPads:
    """
    *Description*

    Looks up a gripper's entry in :py:data:`GRIPPER_FINGER_PADS`.

    *Parameters*

    gripper_type: GripperType
        The gripper.

    *Returns*

    finger_pads: GripperFingerPads
        Where the gripper's finger pads are.

    *Raises*

    ValueError
        If the gripper has no finger pads in the table (for example
        ``GripperType.NoGripper``).
    """
    if gripper_type not in GRIPPER_FINGER_PADS:
        raise ValueError(
            f"Gripper type {gripper_type} has no finger pads in GRIPPER_FINGER_PADS; "
            f"the grippers with finger pads are {[g.name for g in GRIPPER_FINGER_PADS]}."
        )
    return GRIPPER_FINGER_PADS[gripper_type]


def calc_grasp_point_in_world(
    plant: MultibodyPlant,
    plant_context: Context,
    gripper_model_instance: ModelInstanceIndex,
    gripper_type: GripperType,
) -> np.ndarray:
    """
    *Description*

    The gripper's grasp point (the midpoint of its two finger pads' contact
    centres, ``p_PadContact``) in the world frame, at the state in
    ``plant_context``.

    The pads follow the gripper's linkage as it closes, so this point is more
    accurate than ``p_BaseGraspPoint_open`` once the gripper has moved.

    *Parameters*

    plant: MultibodyPlant
        The plant that contains the gripper.

    plant_context: Context
        The plant's context (not the root diagram's context).

    gripper_model_instance: ModelInstanceIndex
        The gripper's model instance in ``plant``.

    gripper_type: GripperType
        Which gripper the model instance is.

    *Returns*

    p_WorldGraspPoint: np.ndarray
        The grasp point in the world frame, shape (3,), in meters.

    *Raises*

    ValueError
        If the gripper has no finger pads in :py:data:`GRIPPER_FINGER_PADS`.
    """
    finger_pads = get_gripper_finger_pads(gripper_type)
    pad_positions = [
        plant.EvalBodyPoseInWorld(
            plant_context, plant.GetBodyByName(pad_name, gripper_model_instance)
        )
        @ np.array(p_PadContact)
        for pad_name, p_PadContact in zip(
            finger_pads.pad_bodies, finger_pads.p_PadContact
        )
    ]
    return 0.5 * (pad_positions[0] + pad_positions[1])


def held_object_pose_in_body(
    plant: MultibodyPlant,
    gripper: ModelInstanceIndex,
    gripper_type: GripperType,
    X_GripperObject: RigidTransform,
) -> Tuple[BodyIndex, RigidTransform]:
    """
    *Description*

    The body that the gripper's base frame (``GRIPPER_FINGER_PADS[...].base_link``)
    is on, and a held object's pose in that body, from its pose in the base
    frame. ``PickAndPlaceConditions`` watches bodies, and the Dex1-1's base
    frame is not a body's own frame (the Robotiq 2F-85's is, so the pose is
    unchanged).

    *Returns*

    body_index: BodyIndex
        The base frame's body.

    X_BodyObject: RigidTransform
        The object's pose in that body.
    """
    frame = plant.GetFrameByName(GRIPPER_FINGER_PADS[gripper_type].base_link, gripper)
    return frame.body().index(), frame.GetFixedPoseInBodyFrame() @ X_GripperObject
