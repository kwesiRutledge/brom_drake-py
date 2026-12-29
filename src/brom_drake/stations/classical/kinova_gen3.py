from enum import Enum
from importlib import resources as impresources
from pydrake.all import RigidTransform
from typing import Optional, Sequence, Union

import numpy as np

# Local imports
from brom_drake import robots
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical.classical_arm_station import ClassicalArmStation


class KinovaGen3Variant(Enum):
    """
    *Description*

    The variants of the Kinova Gen3 arm that brom_drake has models for.
    """

    #: The 7 degree-of-freedom Gen3 (the most common variant)
    kSevenDof = "gen3_7dof"

    #: The 6 degree-of-freedom Gen3
    kSixDof = "gen3_6dof"

    @property
    def urdf_path(self) -> str:
        """
        *Description*

        The path to this variant's URDF file (in brom_drake's robot models).
        """
        return str(
            impresources.files(robots) / f"models/kinova/{self.value}/{self.value}.urdf"
        )

    @property
    def num_dofs(self) -> int:
        """
        *Description*

        The number of joints (and actuators) in this variant of the arm.
        """
        return {KinovaGen3Variant.kSevenDof: 7, KinovaGen3Variant.kSixDof: 6}[self]


#: The reflected inertia of each Gen3 joint's motor and gearbox (kg m^2), as the
#: "armature" of MuJoCo Menagerie's Gen3 model (kinova_gen3/gen3.xml). brom_drake's URDFs
#: have no motor inertia; without it the wrist is unrealistically light, which makes
#: simulations need very small time steps and robust controllers' guarantees very loose.
DEFAULT_GEN3_REFLECTED_INERTIA = 0.1


class KinovaGen3Station(ClassicalArmStation):
    """
    *Description*

    A template system diagram for controlling a Kinova Gen3 arm (6-DoF or 7-DoF)
    in a simulated environment. It has the same controller, optional Robotiq
    2F-85 gripper and ports as the ``UR10eStation`` (both are
    ``ClassicalArmStation`` subclasses), but uses the Kinova Gen3 models that
    ship with brom_drake.

    The gripper (if any) is welded to the arm's tool flange (``end_effector_link``).

    *Parameters*

    time_step: float, optional
        The time step of the station's plants, by default 0.002.

    meshcat_port_number: int, optional
        The port number for meshcat visualization, by default 7001.
        Use None to disable meshcat.

    gripper_type: GripperType, optional
        The type of gripper to use, by default GripperType.Robotiq_2f_85.

    variant: KinovaGen3Variant, optional
        Which Gen3 arm to use, by default KinovaGen3Variant.kSevenDof.

    model_gripper_in_controller: bool, optional
        Whether the arm controller's model of the robot includes the gripper
        (as a rigid load on the arm's flange), by default True.

    X_WorldBase: RigidTransform, optional
        The pose of the arm's base (``base_link``) in the world frame,
        e.g., the top of a pedestal. By default (None), the world origin.

    use_built_in_arm_controller: bool, optional
        Whether the station controls the arm itself, by default True. When False,
        the arm takes torques on ``applied_arm_torque``, for a performer of
        ``kJointTrajectoryTracker`` (see ``ClassicalArmStation``).

    reflected_inertia: float or list of floats, optional
        The reflected inertia of each joint's motor and gearbox (kg m^2), one value
        for every joint or one per joint, set on the arm's actuators in both the
        simulated plant and the controller's plant. By default 0.1 kg m^2 per joint
        (``DEFAULT_GEN3_REFLECTED_INERTIA``, the armature of MuJoCo Menagerie's Gen3
        model). Use 0 for none, as before brom_drake 1.3.5.

        .. versionadded:: 1.3.5

    *Diagram*

    The diagram's inputs and outputs can be represented as: ::

                                            -----------------
                                            |               |
        gripper_target -------------------->|               |
        (Vector, np.array)                  |   Kinova      |
                                            |   Gen3        |
        gripper_target_type --------------->|   Station     |
        (Abstract, GripperTarget Enum)      |               |
                                            |               |
        desired_joint_positions ----------->|               |
        (Vector, np.array)                  |               |
                                            |               |
                                            -----------------

    The arm-related output ports are prefixed with ``kinova_gen3``
    (e.g., ``kinova_gen3_arm_position_measured``), for both variants.
    The size of ``desired_joint_positions`` (and of the arm's measured
    positions and velocities) is ``variant.num_dofs``.
    """

    station_name: str = "KinovaGen3_Station"
    arm_port_prefix: str = "kinova_gen3"
    flange_frame_name: str = "end_effector_link"

    def __init__(
        self,
        time_step: float = 0.002,
        meshcat_port_number: int = 7001,
        gripper_type: GripperType = GripperType.Robotiq_2f_85,
        variant: KinovaGen3Variant = KinovaGen3Variant.kSevenDof,
        model_gripper_in_controller: bool = True,
        X_WorldBase: Optional[RigidTransform] = None,
        use_built_in_arm_controller: bool = True,
        reflected_inertia: Union[
            float, Sequence[float]
        ] = DEFAULT_GEN3_REFLECTED_INERTIA,
    ):
        # The variant and the motors must be known before the parent constructor calls AddArm()
        self.variant = variant
        values = np.asarray(reflected_inertia, dtype=float).reshape(-1)
        if values.size not in (1, variant.num_dofs) or np.any(values < 0):
            raise ValueError(
                f"reflected_inertia must be one non-negative value or {variant.num_dofs} "
                f"(one per joint); received {reflected_inertia}."
            )
        self.reflected_inertia = np.broadcast_to(values, (variant.num_dofs,)).copy()

        super().__init__(
            time_step=time_step,
            meshcat_port_number=meshcat_port_number,
            gripper_type=gripper_type,
            model_gripper_in_controller=model_gripper_in_controller,
            X_WorldBase=X_WorldBase,
            use_built_in_arm_controller=use_built_in_arm_controller,
        )

    def add_arm_to_plant_with_ee_frame(self, arm_urdf_path, plant, *args, **kwargs):
        """
        Adds the arm as ``ClassicalArmStation`` does, then gives each of its actuators
        the station's reflected inertia (rotor inertia, with a gear ratio of 1).
        """
        arm, end_effector_frame = super().add_arm_to_plant_with_ee_frame(
            arm_urdf_path, plant, *args, **kwargs
        )
        actuators = [
            plant.get_joint_actuator(index)
            for index in plant.GetJointActuatorIndices(arm)
        ]
        actuators.sort(key=lambda actuator: actuator.joint().velocity_start())
        for actuator, inertia in zip(actuators, self.reflected_inertia):
            actuator.set_default_gear_ratio(1.0)
            actuator.set_default_rotor_inertia(float(inertia))
        return arm, end_effector_frame

    def arm_urdf_path(self) -> str:
        """
        *Description*

        The path to the URDF file of the station's Gen3 variant.
        """
        return self.variant.urdf_path
