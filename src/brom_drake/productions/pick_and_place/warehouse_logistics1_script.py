"""
The script of WarehouseLogistics1: when each pick-and-place phase starts.
"""

from dataclasses import dataclass

import numpy as np

# Internal Imports
from brom_drake.productions.types.pick_and_place.script import PickAndPlaceScript


@dataclass
class WarehouseLogistics1Script(PickAndPlaceScript):
    """
    *Description*

    WarehouseLogistics1's script: the edges of
    :py:class:`~brom_drake.productions.types.pick_and_place.script.PickAndPlaceScript`,
    with the tolerances its conditions use.

    ======================  ==================================================
    State                   Starts when
    ======================  ==================================================
    ``kPreGrasp``           the object has settled in the tote
    ``kGrasp``              the arm reaches the pre-grasp configuration
    ``kGraspClosing``       the arm reaches the grasp configuration
    ``kPostGrasp``          the gripper has closed and is still
    ``kPrePlace``           the arm reaches the lift configuration, with the
                            object still in the gripper
    ``kPlace``              the arm reaches the pre-place configuration
    ``kReleasing``          the arm reaches the place configuration
    ``kPostPlace``          the gripper has opened and is still
    ``kDone``               the arm reaches the retreat configuration
    ======================  ==================================================

    Any state that lasts longer than its timeout moves to ``kFailed``, and so
    does ``kPostGrasp``, ``kPrePlace`` or ``kPlace`` as soon as the object
    is no longer in the gripper (it moved more than ``drop_distance`` or
    turned more than ``drop_angle`` from where the grasp put it).

    *Attributes*

    joint_tolerance: float, optional
        How close (rad, every joint) the arm must be to a configuration to
        have reached it, by default 0.02.

    slip_limit: float, optional
        How far (m) the object may drift from where the grasp put it,
        relative to the gripper, and still count as held, by default 0.02.

    drop_distance, drop_angle: float, optional
        The object has left the gripper while being carried when it is more
        than ``drop_distance`` (m) from where the grasp put it, or turned by
        more than ``drop_angle`` (rad), relative to the gripper, by default
        0.05 m and 15 degrees.

    rest_speed, rest_duration: float, optional
        The object has settled when its speed stays below ``rest_speed``
        (m/s) for ``rest_duration`` (s), by default 0.01 and 0.5.

    gripper_still_speed: float, optional
        The gripper is still when its joints move slower than this (rad/s),
        by default 0.05.
    """

    joint_tolerance: float = 0.02
    slip_limit: float = 0.02
    drop_distance: float = 0.05
    drop_angle: float = float(np.deg2rad(15.0))
    rest_speed: float = 0.01
    rest_duration: float = 0.5
    gripper_still_speed: float = 0.05
