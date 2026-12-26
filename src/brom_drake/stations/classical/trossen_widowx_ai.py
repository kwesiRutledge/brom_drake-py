from importlib import resources as impresources
from typing import Optional

import numpy as np
from pydrake.all import RigidTransform, RotationMatrix

# Local imports
from brom_drake import robots
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical.classical_arm_station import ClassicalArmStation

#: The path to the Trossen WidowX AI's URDF (in brom_drake's robot models)
WIDOWX_AI_URDF_PATH = str(
    impresources.files(robots) / "models/trossen/widowx_ai/widowx_ai.urdf"
)

#: How far the point between the WidowX AI's fingertips is along the wrist's x-axis (m)
WIDOWX_AI_FINGERTIP_OFFSET = 0.156062


class TrossenWidowXAIStation(ClassicalArmStation):
    """
    *Description*

    A template system diagram for controlling a Trossen WidowX AI arm (6 joints)
    in a simulated environment. It is a ``ClassicalArmStation``, with the same
    controller and arm ports as the ``KinovaGen3Station`` and ``UR10eStation``.

    The WidowX AI's gripper is built into the arm, so the station adds no Robotiq
    gripper. For now the built-in gripper is locked closed (see the model's
    readme), so the station has no gripper inputs or gripper state output.

    The "end_effector" frame sits between the fingertips, with its z-axis pointing
    out of the gripper (along the wrist's x-axis), like the other stations'.

    *Parameters*

    time_step: float, optional
        The time step of the station's plants, by default 0.002.

    meshcat_port_number: int, optional
        The port number for meshcat visualization, by default 7001.
        Use None to disable meshcat.

    X_WorldBase: RigidTransform, optional
        The pose of the arm's base (``base_link``) in the world frame.
        By default (None), the world origin.

    use_built_in_arm_controller: bool, optional
        Whether the station controls the arm itself, by default True. When False,
        the arm takes torques on ``applied_arm_torque``, for a performer of
        ``kJointTrajectoryTracker`` (see ``ClassicalArmStation``).

    *Diagram*

    With the built-in controller, the station takes ``desired_joint_positions``
    (size 6). Without it, it takes ``applied_arm_torque`` (size 6) and outputs
    ``measured_arm_position`` and ``measured_arm_velocity``. The arm-related output
    ports are prefixed with ``widowx_ai`` (e.g., ``widowx_ai_arm_position_measured``).
    """

    station_name: str = "TrossenWidowXAI_Station"
    arm_port_prefix: str = "widowx_ai"
    flange_frame_name: str = "link_6"

    #: The number of joints (and actuators) in the arm
    num_dofs: int = 6

    def __init__(
        self,
        time_step: float = 0.002,
        meshcat_port_number: int = 7001,
        X_WorldBase: Optional[RigidTransform] = None,
        use_built_in_arm_controller: bool = True,
    ):
        super().__init__(
            time_step=time_step,
            meshcat_port_number=meshcat_port_number,
            gripper_type=GripperType.NoGripper,
            model_gripper_in_controller=False,
            X_WorldBase=X_WorldBase,
            use_built_in_arm_controller=use_built_in_arm_controller,
        )

    def arm_urdf_path(self) -> str:
        """
        *Description*

        The path to the WidowX AI's URDF.
        """
        return WIDOWX_AI_URDF_PATH

    def end_effector_pose_in_flange(self) -> RigidTransform:
        """
        *Description*

        Between the fingertips, along the wrist's (``link_6``'s) x-axis, turned so
        that the frame's z-axis points out of the gripper.
        """
        return RigidTransform(
            RotationMatrix.MakeYRotation(np.pi / 2),
            [WIDOWX_AI_FINGERTIP_OFFSET, 0.0, 0.0],
        )
