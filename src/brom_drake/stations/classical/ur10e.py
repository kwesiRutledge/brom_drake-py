from importlib import resources as impresources
from pydrake.all import RigidTransform
from typing import Optional

# Local imports
from brom_drake import robots
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical.classical_arm_station import ClassicalArmStation


class UR10eStation(ClassicalArmStation):
    """
    *Description*

    A template system diagram for controlling a UR10e robot in a simulated environment.

    *Parameters*

    time_step: float, optional
        The time step of the station's plants, by default 0.002.

    meshcat_port_number: int, optional
        The port number for meshcat visualization, by default 7001.
        Use None to disable meshcat. Negative values raise ValueError.

    gripper_type: GripperType, optional
        The type of gripper to use, by default GripperType.Robotiq_2f_85.

    model_gripper_in_controller: bool, optional
        Whether the arm controller's model of the robot includes the gripper
        (as a rigid load on the arm's flange), by default True.
        When False, the controller does not compensate for the gripper's weight,
        and the measured end effector wrench includes it.

    X_WorldBase: RigidTransform, optional
        The pose of the arm's base (``base_link``) in the world frame,
        e.g., the top of a pedestal. By default (None), the world origin.

    *Diagram*

    The diagram's inputs and outputs can be represented as: ::

                                            -----------------
                                            |               |
        gripper_target -------------------->|               |
        (Vector, np.array)                  |   UR10e       |
                                            |               |
        gripper_target_type --------------->|   Station     |
        (Abstract, GripperTarget Enum)      |               |
                                            |               |
        desired_joint_positions ----------->|               |
        (Vector, np.array)                  |               |
                                            |               |
                                            -----------------

    The arm-related output ports are prefixed with ``ur10e``
    (e.g., ``ur10e_arm_position_measured``). The gripper (if any) is welded to
    the arm's tool flange (``tool0``). See ``ClassicalArmStation`` for the
    controller, the gripper and the other ports, which every classical station shares.
    """

    station_name: str = "UR10e_Station"
    arm_port_prefix: str = "ur10e"
    flange_frame_name: str = "tool0"

    def __init__(
        self,
        time_step: float = 0.002,
        meshcat_port_number: int = 7001,
        gripper_type: GripperType = GripperType.Robotiq_2f_85,
        model_gripper_in_controller: bool = True,
        X_WorldBase: Optional[RigidTransform] = None,
        use_built_in_arm_controller: bool = True,
    ):
        super().__init__(
            time_step=time_step,
            meshcat_port_number=meshcat_port_number,
            gripper_type=gripper_type,
            model_gripper_in_controller=model_gripper_in_controller,
            X_WorldBase=X_WorldBase,
            use_built_in_arm_controller=use_built_in_arm_controller,
        )

    def arm_urdf_path(self) -> str:
        """
        *Description*

        The path to the UR10e's URDF file (in brom_drake's robot models).
        """
        return str(impresources.files(robots) / "models/ur/ur10e.urdf")
