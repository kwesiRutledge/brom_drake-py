"""
Description:
    A performer of the JointTrajectoryTracker role that commands joint positions, not
    torques: a simulated joint servo turns them into torques.
"""

import warnings
from typing import Callable, Optional

import numpy as np
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import ModelInstanceIndex
from pydrake.systems.framework import (
    BasicVector,
    Context,
    Diagram,
    DiagramBuilder,
    LeafSystem,
)
from pydrake.systems.primitives import PassThrough

from brom_drake.control.arms.joint_servo import DEFAULT_HOLD_TIME, Gain, JointServo
from brom_drake.control.arms.joint_trajectory_table import JointTrajectoryTable

#: Commands this far from the desired positions at the same moment are probably meant for
#: another trajectory (rad)
SUSPICIOUS_DISTANCE = 0.3

#: Commands that end this far from the desired end probably stop too early (rad)
SUSPICIOUS_END = 0.1

#: Turns the desired trajectory into the positions to command, given the servo that
#: will follow them
CommandShaper = Callable[[JointTrajectoryTable, JointServo], JointTrajectoryTable]


class _CommandSource(LeafSystem):
    """Outputs the table's positions if there is one, or else the desired positions."""

    def __init__(self, n: int):
        LeafSystem.__init__(self)
        self.set_name("command_source")
        self.table: Optional[JointTrajectoryTable] = None
        #: Why there is no table yet, if there should be one
        self.missing: Optional[str] = None
        self.desired_port = self.DeclareVectorInputPort("desired_joint_positions", n)
        self.DeclareVectorOutputPort(
            "commanded_joint_positions", BasicVector(n), self._calc
        )

    def _calc(self, context: Context, output: BasicVector):
        if self.table is not None:
            output.SetFromVector(self.table.position_at(context.get_time()))
        elif self.missing is not None:
            raise RuntimeError(self.missing)
        else:
            output.SetFromVector(self.desired_port.Eval(context))


class PositionCommandTracker(Diagram):
    """
    *Description*

    Fills the ``kJointTrajectoryTracker`` role the way many real robots are used: it
    sends the robot joint positions, and the robot's own servo
    (:py:class:`JointServo`, simulated here) turns them into torques. ::

        desired trajectory --> command shaper --> JointServo --> applied_arm_torque
                                (optional)            ^
        arm_joint_position, arm_joint_velocity -------'

    What it commands is one of:

    - **the desired positions**, by default. The servo trails them, which gives the
      baseline to improve on;
    - **what a** ``shaper`` **computes** before the run from the whole desired
      trajectory, to make up for the servo and the arm;
    - **a table of** ``commands`` computed elsewhere, for example in another
      environment and loaded with ``JointTrajectoryTable.load``.

    A production scores the arm against the desired trajectory, whatever is commanded.

    *Parameters*

    plant: MultibodyPlant
        A finalized plant with the servo's model of the arm, whose only joints are the
        arm's (e.g., a classical station's ``controller_plant``).
    arm_model: ModelInstanceIndex, optional
        The arm in ``plant``. If given, it is checked to hold every joint of ``plant``.
    shaper: callable, optional
        ``shaper(trajectory, servo)`` gets the desired trajectory, sampled every
        ``servo.hold_time``, and the ``JointServo``. It returns the commands as a
        ``JointTrajectoryTable``, which may end later than the trajectory. It needs the
        production to call :py:meth:`prepare`.
    commands: JointTrajectoryTable, optional
        The commands to play. The first is held before the table starts, and the last
        after it ends.
    position_gain, damping, hold_time: optional
        The servo's settings (see :py:class:`JointServo`).

    *Usage*

    .. code-block:: python

        production = CornerTracking1()
        tracker = PositionCommandTracker(production.station.controller_plant)
        production.easy_cast_and_build(tracker)
    """

    def __init__(
        self,
        plant: MultibodyPlant,
        arm_model: Optional[ModelInstanceIndex] = None,
        shaper: Optional[CommandShaper] = None,
        commands: Optional[JointTrajectoryTable] = None,
        position_gain: Optional[Gain] = None,
        damping: Optional[Gain] = None,
        hold_time: float = DEFAULT_HOLD_TIME,
    ):
        Diagram.__init__(self)
        self.set_name("PositionCommandTracker")
        if shaper is not None and commands is not None:
            raise ValueError("Give a shaper or commands, not both.")

        builder = DiagramBuilder()
        self.servo = builder.AddSystem(
            JointServo(plant, arm_model, position_gain, damping, hold_time)
        )
        n = self.servo.n
        self.source = builder.AddSystem(_CommandSource(n))
        self.shaper = shaper
        if commands is not None:
            self._check_commands(commands)
            self.source.table = commands
        elif shaper is not None:
            self.source.missing = (
                "PositionCommandTracker has a shaper, which needs the whole desired "
                "trajectory before the run. Call prepare(reference) first, or use a "
                "production that does (such as CornerTracking1)."
            )

        builder.Connect(self.source.get_output_port(), self.servo.command_port)
        builder.ExportInput(self.servo.position_port, "arm_joint_position")
        builder.ExportInput(self.servo.velocity_port, "arm_joint_velocity")
        builder.ExportInput(self.source.desired_port, "desired_joint_positions")
        # Every input of the role exists, even when its value is not used
        for name in ["desired_joint_velocities", "desired_joint_accelerations"]:
            unused = builder.AddNamedSystem(name, PassThrough(n))
            builder.ExportInput(unused.get_input_port(), name)
        builder.ExportOutput(self.servo.get_output_port(), "applied_arm_torque")
        builder.BuildInto(self)

    @property
    def commands(self) -> Optional[JointTrajectoryTable]:
        """The commands to play, or None if the desired positions are sent directly."""
        return self.source.table

    def _check_commands(self, commands: JointTrajectoryTable):
        if not isinstance(commands, JointTrajectoryTable):
            raise TypeError(
                "The commands must be a JointTrajectoryTable; received "
                f"{type(commands).__name__}."
            )
        if commands.num_joints != self.servo.n:
            raise ValueError(
                f"The commands are for {commands.num_joints} joints, but the arm has "
                f"{self.servo.n}."
            )

    def configure_servo(self, **settings):
        """
        *Description*

        Changes the servo's settings. A production that has its own calls this before
        :py:meth:`prepare`. See :py:meth:`JointServo.configure`.
        """
        self.servo.configure(**settings)

    def prepare(self, reference):
        """
        *Description*

        Computes the commands with the ``shaper``, if there is one, and checks that the
        servo is stable all along the trajectory. Productions that know the whole
        desired trajectory in advance call this before they build.

        Commands given as a table are only compared with the trajectory: if they are far
        from it (as when they were computed for another speed, are in degrees, or end
        too early), this warns.

        *Parameters*

        reference: PathReference
            The desired trajectory (read-only). It holds its last position at any time
            after ``reference.duration``.
        """
        desired = JointTrajectoryTable.from_reference(reference, self.servo.hold_time)
        every = max(1, len(desired.times) // 100)
        self.servo.check_path(desired.positions[::every])
        if self.shaper is not None:
            commands = self.shaper(desired, self.servo)
            self._check_commands(commands)
            self.source.table = commands
        elif self.source.table is not None:
            commanded = np.array(
                [self.source.table.position_at(t) for t in desired.times]
            )
            distance = np.max(np.abs(commanded - desired.positions))
            end = np.max(
                np.abs(self.source.table.positions[-1] - desired.positions[-1])
            )
            if distance > SUSPICIOUS_DISTANCE:
                warnings.warn(
                    f"The commands are up to {distance:.2f} rad from the desired "
                    "positions at the same moment. Were they computed for this "
                    "trajectory, at this speed, and in radians? (If they are late on "
                    "purpose, ignore this.)",
                    stacklevel=2,
                )
            elif end > SUSPICIOUS_END:
                warnings.warn(
                    f"The commands end {end:.2f} rad from where the desired trajectory "
                    "ends. Do they stop too early?",
                    stacklevel=2,
                )


def create_performer(
    plant: MultibodyPlant,
    arm_model: Optional[ModelInstanceIndex] = None,
    **config,
) -> PositionCommandTracker:
    """
    *Description*

    The factory that brom_drake's performer discovery finds as ``position_command`` for
    ``kJointTrajectoryTracker``. ``config`` is passed to ``PositionCommandTracker``.
    """
    return PositionCommandTracker(plant, arm_model, **config)


create_performer.fills_role = "JointTrajectoryTracker"
