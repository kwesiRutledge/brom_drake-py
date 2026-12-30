from importlib import resources as impresources
from typing import Optional, Sequence, Union
import warnings

from pydrake.all import (
    CollisionFilterDeclaration,
    GeometrySet,
    RevoluteJoint,
    RigidTransform,
)

# Local imports
from brom_drake import robots
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical.classical_arm_station import ClassicalArmStation

#: The path to the UFACTORY 850's URDF (in brom_drake's robot models)
UF850_URDF_PATH = str(impresources.files(robots) / "models/ufactory/uf850/uf850.urdf")

#: The reflected inertia of each UF850 joint's motor and gearbox (kg m^2). A
#: PLACEHOLDER: UFACTORY's URDF has none, and we have no published value, so this is the
#: Kinova Gen3's (``DEFAULT_GEN3_REFLECTED_INERTIA``). The UF850's larger shoulder
#: motors probably have more, and its wrist motors less.
DEFAULT_UF850_REFLECTED_INERTIA = 0.1


def drake_simulates_joint_friction() -> bool:
    """
    *Description*

    Whether the installed Drake simulates the dry (Coulomb) friction in a URDF's
    ``<dynamics friction="...">``. Drake 1.59 and older parse the model but leave
    the friction out.
    """
    return hasattr(RevoluteJoint, "default_dry_friction")


class UF850Station(ClassicalArmStation):
    """
    *Description*

    A template system diagram for controlling a UFACTORY 850 arm (6 joints) in a
    simulated environment. It is a ``ClassicalArmStation``, with the same
    controller and arm ports as the ``KinovaGen3Station`` and ``UR10eStation``.

    The arm's tool flange is bare, so the station has no gripper inputs or gripper
    state output. The "end_effector" frame is the flange itself (``link6``), with
    its z-axis pointing out of it.

    Unlike the other arms' models, this one has joint friction and damping. They are
    UFACTORY's values, but how they were found is not documented, so do not present a
    simulation with them as measured UF850 performance. What they change:

    - The station's controller and ``InverseDynamicsTracker`` compensate for damping
      (their model has it too) but not for friction, so friction leaves a tracking
      error that the gains alone must shrink.
    - A joint stops about friction / (gain x mass matrix diagonal) from its target. The
      URDF has no motor inertia, so the wrist would be too light for the gains to move:
      with the arm bent, joints 4, 5 and 6 could stop 0.25, 0.85 and 4.7 rad off. The
      station therefore adds motor inertia (see ``reflected_inertia``), after which
      each joint moved on its own stops within about 0.03 rad. For the wrist joints
      that error is roughly inversely proportional to this placeholder inertia, so
      compare trackers with it, but do not read much into its size.
    - ``measured_ee_wrench`` subtracts only gravity, so it reports the torques that
      friction and damping cost as a wrench on the end effector: tens of newtons,
      from friction even when the arm is still and touches nothing.

    Simulating the friction needs Drake 1.60 or later and a discrete plant
    (``time_step`` > 0; Drake ignores the friction otherwise). With an older Drake, the
    station warns and simulates the arm without it. With friction, Drake cannot convert
    the station's plants to symbolic (``ToSymbolic``); ``ToAutoDiffXd`` still works.

    Contact between ``link4`` and ``link6`` is turned off (in the simulated plant):
    Drake collides their convex hulls, which overlap near joint5's limits although the
    real links never touch.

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

    reflected_inertia: float or list of floats, optional
        The reflected inertia of each joint's motor and gearbox (kg m^2), one value
        for every joint or one per joint, in both the simulated plant and the
        controller plant. By default 0.1 kg m^2 per joint
        (``DEFAULT_UF850_REFLECTED_INERTIA``), a placeholder until a value for this arm
        is known. Use 0 (or None) for none, as in UFACTORY's URDF.

    *Diagram*

    With the built-in controller, the station takes ``desired_joint_positions``
    (size 6). Without it, it takes ``applied_arm_torque`` (size 6) and outputs
    ``measured_arm_position`` and ``measured_arm_velocity``. The arm-related output
    ports are prefixed with ``uf850`` (e.g., ``uf850_arm_position_measured``).
    """

    station_name: str = "UF850_Station"
    arm_port_prefix: str = "uf850"
    flange_frame_name: str = "link6"

    #: The number of joints (and actuators) in the arm
    num_dofs: int = 6

    def __init__(
        self,
        time_step: float = 0.002,
        meshcat_port_number: int = 7001,
        X_WorldBase: Optional[RigidTransform] = None,
        use_built_in_arm_controller: bool = True,
        reflected_inertia: Union[
            float, Sequence[float]
        ] = DEFAULT_UF850_REFLECTED_INERTIA,
    ):
        if not drake_simulates_joint_friction():
            warnings.warn(
                "This version of Drake does not simulate joint friction, so the UF850 "
                "will move without it. Install Drake 1.60 or later to include it.",
                stacklevel=2,
            )
        super().__init__(
            time_step=time_step,
            meshcat_port_number=meshcat_port_number,
            gripper_type=GripperType.NoGripper,
            model_gripper_in_controller=False,
            X_WorldBase=X_WorldBase,
            use_built_in_arm_controller=use_built_in_arm_controller,
            reflected_inertia=reflected_inertia,
        )

    def arm_urdf_path(self) -> str:
        """
        *Description*

        The path to the UFACTORY 850's URDF.
        """
        return UF850_URDF_PATH

    def AddArm(self):
        """
        *Description*

        Adds the arm as ``ClassicalArmStation`` does, then turns off contact between
        ``link4`` and ``link6``. UFACTORY's own SRDF for this arm does the same, with
        the reason "Never" (they never touch).
        """
        super().AddArm()
        link4, link6 = [
            GeometrySet(
                self.plant.GetBodyFrameIdOrThrow(
                    self.plant.GetBodyByName(name, self.arm).index()
                )
            )
            for name in ["link4", "link6"]
        ]
        self.scene_graph.collision_filter_manager().Apply(
            CollisionFilterDeclaration().ExcludeBetween(link4, link6)
        )

    def end_effector_pose_in_flange(self) -> RigidTransform:
        """
        *Description*

        The flange itself: its z-axis already points out of the arm.
        """
        return RigidTransform()
