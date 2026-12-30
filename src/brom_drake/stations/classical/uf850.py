from importlib import resources as impresources
from typing import Optional
import warnings

from pydrake.all import RevoluteJoint, RigidTransform

# Local imports
from brom_drake import robots
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical.classical_arm_station import ClassicalArmStation

#: The path to the UFACTORY 850's URDF (in brom_drake's robot models)
UF850_URDF_PATH = str(impresources.files(robots) / "models/ufactory/uf850/uf850.urdf")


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

    Unlike the other arms' models, this one has joint friction and damping
    (UFACTORY's values; see the model's readme for what is known about them). The
    station's controller and ``InverseDynamicsTracker`` do not compensate for
    friction, so it leaves an error that their gains alone must shrink. On the light
    wrist joints that error is large: with no motor inertia in the model, the gains
    (scaled by the mass matrix) may be too weak to move them at all.

    Simulating the friction needs Drake 1.60 or later. With an older Drake, the
    station warns and simulates the arm without it.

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
        )

    def arm_urdf_path(self) -> str:
        """
        *Description*

        The path to the UFACTORY 850's URDF.
        """
        return UF850_URDF_PATH

    def end_effector_pose_in_flange(self) -> RigidTransform:
        """
        *Description*

        The flange itself: its z-axis already points out of the arm.
        """
        return RigidTransform()
