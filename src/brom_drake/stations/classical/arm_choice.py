"""
A registry of the arms that brom_drake's classical stations can simulate.

``ArmChoice`` names an arm, and ``ARM_SPECS`` maps each choice to an
``ArmSpec``: the station class that builds it, the keyword arguments that
select the arm within that class, and the facts about the arm that code
needs before a station is built (joint count, joint limits, reach and
grippers).
``make_station()`` builds the station for a choice.

Productions that let the user pick an arm should read this table instead of
naming a station class themselves.
"""

from dataclasses import dataclass, field
from enum import Enum
import math
from pydrake.all import RigidTransform
from typing import Any, Dict, Literal, Optional, Tuple, Type, Union

# Local imports
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical.classical_arm_station import ClassicalArmStation
from brom_drake.stations.classical.kinova_gen3 import (
    KinovaGen3Station,
    KinovaGen3Variant,
)
from brom_drake.stations.classical.unitree_g1 import UnitreeG1RightArmStation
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

    #: Unitree G1 humanoid's right arm (7 joints) with its Dex1-1 gripper, the
    #: pelvis held in place and every other joint locked (``UnitreeG1RightArmStation``)
    kUnitreeG1RightArm = "unitree_g1_right_arm"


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
        the arm's model: joint ``i`` may move within
        ``[-joint_limits[i], joint_limits[i]]``. For an arm whose limits are not
        symmetric, leave this out and give ``lower_limits`` and
        ``upper_limits``; it is then each joint's largest limit, ``max(|lower|,
        |upper|)``, so use ``lower_limits`` and ``upper_limits`` to check a
        position.

    reach_m: float
        About how far the arm reaches from its base, in meters.

    lower_limits, upper_limits: Tuple[float, ...]
        Each joint's lower and upper position limits, in radians. By default,
        ``-joint_limits`` and ``joint_limits``.

    default_gripper_type: GripperType
        The gripper the arm carries unless asked for another, by default the
        Robotiq 2F-85.

    gripper_types: Tuple[GripperType, ...]
        The grippers the arm can carry (``NoGripper`` included), by default
        ``NoGripper`` and the Robotiq 2F-85.

    mount: str
        How the arm's base is held: ``"pedestal"`` (welded to a pedestal, a
        table or the floor, the default) or ``"standing"`` (a humanoid's pelvis,
        held at standing height). See ``PEDESTAL_ARMS``.

    The limits are worked out when the spec is made, so
    ``dataclasses.replace()`` cannot change them (it passes the worked-out
    values back): make a new ``ArmSpec`` instead.
    """

    station_cls: Type[ClassicalArmStation]
    station_kwargs: Dict[str, Any] = field(default_factory=dict)
    num_dofs: int = 0
    joint_limits: Tuple[float, ...] = ()
    reach_m: float = 0.0
    lower_limits: Tuple[float, ...] = ()
    upper_limits: Tuple[float, ...] = ()
    default_gripper_type: GripperType = GripperType.Robotiq_2f_85
    gripper_types: Tuple[GripperType, ...] = (
        GripperType.NoGripper,
        GripperType.Robotiq_2f_85,
    )
    mount: Literal["pedestal", "standing"] = "pedestal"

    def __post_init__(self):
        for name in ("joint_limits", "lower_limits", "upper_limits", "gripper_types"):
            object.__setattr__(self, name, tuple(getattr(self, name)))
        if self.mount not in ("pedestal", "standing"):
            raise ValueError(
                f'mount must be "pedestal" or "standing"; received {self.mount!r}.'
            )
        if bool(self.lower_limits) != bool(self.upper_limits):
            raise ValueError("Give both lower_limits and upper_limits, or neither.")
        if self.lower_limits:
            for name in ("lower_limits", "upper_limits"):
                if len(getattr(self, name)) != self.num_dofs:
                    raise ValueError(
                        f"An ArmSpec with {self.num_dofs} joints needs "
                        f"{self.num_dofs} {name}; got {len(getattr(self, name))}."
                    )
            if any(lo > hi for lo, hi in zip(self.lower_limits, self.upper_limits)):
                raise ValueError("Each lower limit must be at most its upper limit.")
            symmetric = tuple(
                max(abs(lo), abs(hi))
                for lo, hi in zip(self.lower_limits, self.upper_limits)
            )
            if self.joint_limits and tuple(self.joint_limits) != symmetric:
                raise ValueError(
                    "With lower_limits and upper_limits, leave joint_limits out."
                )
            object.__setattr__(self, "joint_limits", symmetric)
        elif len(self.joint_limits) != self.num_dofs:
            raise ValueError(
                f"An ArmSpec with {self.num_dofs} joints needs {self.num_dofs} "
                f"joint limits; got {len(self.joint_limits)}."
            )
        elif any(limit < 0 for limit in self.joint_limits):
            raise ValueError("Symmetric joint limits cannot be negative.")
        else:
            object.__setattr__(
                self, "lower_limits", tuple(-limit for limit in self.joint_limits)
            )
            object.__setattr__(self, "upper_limits", tuple(self.joint_limits))
        if self.default_gripper_type not in self.gripper_types:
            raise ValueError(
                f"default_gripper_type {self.default_gripper_type.name} is not one "
                "of gripper_types."
            )

    def within_limits(self, q, tolerance: float = 0.0) -> bool:
        """
        *Description*

        Whether every joint position in ``q`` (one per joint, in radians) is
        within its limits, give or take ``tolerance``.
        """
        return len(q) == self.num_dofs and all(
            lo - tolerance <= q_i <= hi + tolerance
            for q_i, lo, hi in zip(q, self.lower_limits, self.upper_limits)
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
    ArmChoice.kUnitreeG1RightArm: ArmSpec(
        station_cls=UnitreeG1RightArmStation,
        station_kwargs={},
        num_dofs=7,
        # From robots/models/unitree/g1/g1_29dof_mode_15_with_dex1_1.urdf
        lower_limits=(-3.0892, -2.2515, -2.618, -1.0472, -1.972222054)
        + (-1.614429558,) * 2,
        upper_limits=(2.6704, 1.5882, 2.618, 2.0944, 1.972222054) + (1.614429558,) * 2,
        # From the pelvis (the base) to the end effector at its farthest; the
        # shoulder reaches 0.57 m
        reach_m=0.85,
        default_gripper_type=GripperType.Unitree_Dex1_1,
        gripper_types=(GripperType.NoGripper, GripperType.Unitree_Dex1_1),
        mount="standing",
    ),
}


#: The arms whose base mounts on a pedestal or a table (every arm but the
#: humanoid's, whose pelvis stands at standing height instead). Productions
#: built around a pedestal, such as WarehouseLogistics1, offer these.
PEDESTAL_ARMS: Tuple[ArmChoice, ...] = tuple(
    arm for arm, spec in ARM_SPECS.items() if spec.mount == "pedestal"
)


def make_station(
    arm: Union[ArmChoice, str],
    *,
    time_step: float = 0.002,
    meshcat_port_number: int = 7001,
    gripper_type: Optional[GripperType] = None,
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
        The type of gripper to use, one of the arm's ``gripper_types``. By
        default (None), the arm's ``default_gripper_type`` (the Robotiq 2F-85,
        or the Dex1-1 for the Unitree G1).

    model_gripper_in_controller: bool, optional
        Whether the arm controller's model of the robot includes the gripper,
        by default True.

    X_WorldBase: RigidTransform, optional
        The pose of the arm's base (``base_link``, or the G1's pelvis) in the
        world frame, e.g., the top of a pedestal. By default (None), the
        station's default: the world origin for the pedestal arms, and for the
        Unitree G1 its pelvis at standing height above it
        (``X_WORLD_PELVIS_STANDING``), so the G1 stands on the origin.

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
        If ``arm`` is a string that names no ``ArmChoice``, or the arm cannot
        carry ``gripper_type``.
    """
    choice = ArmChoice(arm)
    spec = ARM_SPECS[choice]
    if gripper_type is None:
        gripper_type = spec.default_gripper_type
    if gripper_type not in spec.gripper_types:
        raise ValueError(
            f"{choice.value} cannot carry a {gripper_type.name} gripper; it carries "
            + ", ".join(g.name for g in spec.gripper_types)
            + "."
        )
    return spec.station_cls(
        time_step=time_step,
        meshcat_port_number=meshcat_port_number,
        gripper_type=gripper_type,
        model_gripper_in_controller=model_gripper_in_controller,
        X_WorldBase=X_WorldBase,
        use_built_in_arm_controller=use_built_in_arm_controller,
        **spec.station_kwargs,
    )
