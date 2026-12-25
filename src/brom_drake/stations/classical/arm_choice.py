"""
A registry of the arms that brom_drake's classical stations can simulate.

``ArmChoice`` names an arm, and ``ARM_SPECS`` maps each choice to an
``ArmSpec``: the station class that builds it, the keyword arguments that
select the arm within that class, and the facts about the arm that code
needs before a station is built (joint count, joint limits and reach).
``make_station()`` builds the station for a choice.

Productions that let the user pick an arm should read this table instead of
naming a station class themselves.
"""

from dataclasses import dataclass, field
from enum import Enum
import math
from pydrake.all import RigidTransform
from typing import Any, Dict, Optional, Tuple, Type, Union

# Local imports
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical.classical_arm_station import ClassicalArmStation
from brom_drake.stations.classical.kinova_gen3 import (
    KinovaGen3Station,
    KinovaGen3Variant,
)
from brom_drake.stations.classical.ur10e import UR10eStation

TWO_PI = 2.0 * math.pi

# The Kinova models give pi as 3.14159; these limits are copied as written.
KINOVA_PI = 3.14159


class ArmChoice(str, Enum):
    """
    *Description*

    The arms that a production can be built with.

    The values are the names used in scenario files and on the command line,
    so ``ArmChoice("ur10e")`` gives ``ArmChoice.kUR10e``. Each member is also
    equal to its value (``ArmChoice.kUR10e == "ur10e"``), so a production's
    scenario default can be the plain string.
    """

    #: Universal Robots UR10e (6 joints)
    kUR10e = "ur10e"

    #: Kinova Gen3, 7 degree-of-freedom variant
    kKinovaGen3_7dof = "kinova_gen3_7dof"

    #: Kinova Gen3, 6 degree-of-freedom variant
    kKinovaGen3_6dof = "kinova_gen3_6dof"


@dataclass(frozen=True)
class ArmSpec:
    """
    *Description*

    What a production needs to know about an arm, including what it needs
    before the arm's station is built.

    *Attributes*

    station_cls: Type[ClassicalArmStation]
        The station class that builds this arm.

    station_kwargs: Dict[str, Any]
        Keyword arguments that select this arm within ``station_cls``
        (e.g., ``{"variant": KinovaGen3Variant.kSevenDof}``).

    num_dofs: int
        The number of joints (and actuators) in the arm.

    joint_limits: Tuple[float, ...]
        The symmetric position limit of each joint, in radians, as written in
        the arm's model. Joint ``i`` may move within
        ``[-joint_limits[i], joint_limits[i]]``.

    reach_m: float
        About how far the arm reaches from its base, in meters.
    """

    station_cls: Type[ClassicalArmStation]
    station_kwargs: Dict[str, Any] = field(default_factory=dict)
    num_dofs: int = 0
    joint_limits: Tuple[float, ...] = ()
    reach_m: float = 0.0

    def __post_init__(self):
        if len(self.joint_limits) != self.num_dofs:
            raise ValueError(
                f"An ArmSpec with {self.num_dofs} joints needs {self.num_dofs} "
                f"joint limits; got {len(self.joint_limits)}."
            )


#: The spec of every arm in ``ArmChoice``.
ARM_SPECS: Dict[ArmChoice, ArmSpec] = {
    ArmChoice.kUR10e: ArmSpec(
        station_cls=UR10eStation,
        station_kwargs={},
        num_dofs=6,
        # From robots/models/ur/ur10e.urdf: every joint is +/-2*pi except the elbow.
        joint_limits=(TWO_PI, TWO_PI, math.pi, TWO_PI, TWO_PI, TWO_PI),
        reach_m=1.3,
    ),
    ArmChoice.kKinovaGen3_7dof: ArmSpec(
        station_cls=KinovaGen3Station,
        station_kwargs={"variant": KinovaGen3Variant.kSevenDof},
        num_dofs=7,
        # From robots/models/kinova/gen3_7dof/gen3_7dof.urdf
        joint_limits=(KINOVA_PI, 2.24, KINOVA_PI, 2.57, KINOVA_PI, 2.09, KINOVA_PI),
        reach_m=0.9,
    ),
    ArmChoice.kKinovaGen3_6dof: ArmSpec(
        station_cls=KinovaGen3Station,
        station_kwargs={"variant": KinovaGen3Variant.kSixDof},
        num_dofs=6,
        # From robots/models/kinova/gen3_6dof/gen3_6dof.urdf
        joint_limits=(KINOVA_PI, 2.24, 2.57, KINOVA_PI, 2.09, KINOVA_PI),
        reach_m=0.9,
    ),
}


def make_station(
    arm: Union[ArmChoice, str],
    *,
    time_step: float = 0.002,
    meshcat_port_number: int = 7001,
    gripper_type: GripperType = GripperType.Robotiq_2f_85,
    model_gripper_in_controller: bool = True,
    X_WorldBase: Optional[RigidTransform] = None,
    use_built_in_arm_controller: bool = True,
) -> ClassicalArmStation:
    """
    *Description*

    Build the station for an arm. The station is not finalized, so the
    caller can still add models to its plant.

    *Parameters*

    arm: ArmChoice or str
        The arm to build, as an ``ArmChoice`` or its value (e.g., ``"ur10e"``).

    time_step: float, optional
        The time step of the station's plants, by default 0.002.

    meshcat_port_number: int, optional
        The port number for meshcat visualization, by default 7001.
        Use None to disable meshcat.

    gripper_type: GripperType, optional
        The type of gripper to use, by default GripperType.Robotiq_2f_85.

    model_gripper_in_controller: bool, optional
        Whether the arm controller's model of the robot includes the gripper,
        by default True.

    X_WorldBase: RigidTransform, optional
        The pose of the arm's base (``base_link``) in the world frame,
        e.g., the top of a pedestal. By default (None), the world origin.

    use_built_in_arm_controller: bool, optional
        Whether the station controls the arm itself, by default True. When False,
        the arm takes torques on ``applied_arm_torque``, for a performer of
        ``kJointTrajectoryTracker``.

    *Returns*

    station: ClassicalArmStation
        A ``ClassicalArmStation`` subclass (e.g., ``UR10eStation`` or
        ``KinovaGen3Station``). All of them have the same input ports.

    *Raises*

    ValueError
        If ``arm`` is a string that names no ``ArmChoice``.
    """
    spec = ARM_SPECS[ArmChoice(arm)]
    return spec.station_cls(
        time_step=time_step,
        meshcat_port_number=meshcat_port_number,
        gripper_type=gripper_type,
        model_gripper_in_controller=model_gripper_in_controller,
        X_WorldBase=X_WorldBase,
        use_built_in_arm_controller=use_built_in_arm_controller,
        **spec.station_kwargs,
    )
