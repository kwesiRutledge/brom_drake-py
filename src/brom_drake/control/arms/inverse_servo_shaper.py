"""
Description:
    A command shaper that inverts a model of the servo and the arm, for
    PositionCommandTracker.
"""

import warnings
from typing import Optional

import numpy as np
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import ModelInstanceIndex, MultibodyForces

from brom_drake.control.arms.joint_servo import Gain, JointServo
from brom_drake.control.arms.joint_trajectory_table import JointTrajectoryTable
from brom_drake.control.arms.position_command_tracker import PositionCommandTracker

#: By default, the joint speed above which friction is made up for in full (rad/s)
DEFAULT_FRICTION_SPEED = 0.001


class InverseServoShaper:
    """
    *Description*

    A ``shaper`` for :py:class:`PositionCommandTracker` that commands the positions with
    which the servo's torque is just what the desired motion needs::

        command = q + (M(q) a + C(q, v) v + (d + D) v + F sign(v)) / K

    q, v and a are the desired joint positions, velocities and accelerations. K and D are
    the servo's gains. M, C, the joint damping d and the dry friction F come from the
    servo's model of the arm (``servo.plant``). The servo already makes up for gravity.
    Each command is also taken a little ahead of time, by ``servo.command_age``.

    It uses no measurements, so it is only as good as the model:

    - it does not know about a payload that is not in the model. The arm sags under it
      about as much as without the shaper, and can overshoot corners more. With a soft
      servo and a heavy payload, it can end up slightly further off the path than without
      the shaper, though less late;
    - where the arm has less friction than the model, it pushes too hard, which can be
      worse than sending the desired positions unchanged;
    - it cannot ask for more than the servo's effort limits. It warns if the motion needs
      more according to the model, which leaves out payloads, a start off the path, and
      the jumps between commands that are held for long.

    It is a baseline for other shapers, and in simulation a flattering one: the station's
    arm has the same friction, damping and inertia as the model, unless a scenario
    changes them.

    *Parameters*

    friction: float or np.ndarray, optional
        The dry friction to make up for (N m), for every joint or one per joint. By
        default (None), the model's. Before Drake 1.60, models have no dry friction, and
        this is 0.
    friction_speed: float, optional
        The friction's sign is smoothed with tanh(v / friction_speed) (rad/s). A larger
        value makes up for less friction in slow motions, and does a little less harm
        where there is less friction than in the model.

    *Usage*

    .. code-block:: python

        production = CornerTracking1()
        plant = production.station.controller_plant
        tracker = PositionCommandTracker(plant, shaper=InverseServoShaper())
        production.easy_cast_and_build(tracker)
    """

    def __init__(
        self,
        friction: Optional[Gain] = None,
        friction_speed: float = DEFAULT_FRICTION_SPEED,
    ):
        if friction is not None:
            friction = np.array(friction, dtype=float).reshape(-1)
            if not np.all(np.isfinite(friction) & (friction >= 0)):
                raise ValueError(
                    f"friction must be finite and not negative; received {friction}."
                )
        if not 0 < friction_speed < np.inf:
            raise ValueError(
                f"friction_speed must be positive; received {friction_speed}."
            )
        self.friction = friction
        self.friction_speed = friction_speed

    def __call__(
        self, trajectory: JointTrajectoryTable, servo: JointServo
    ) -> JointTrajectoryTable:
        """
        *Description*

        Computes the commands for a trajectory, which needs velocities and
        accelerations.
        """
        q, v, a = trajectory.positions, trajectory.velocities, trajectory.accelerations
        if v is None or a is None:
            raise ValueError(
                "InverseServoShaper needs a trajectory with velocities and "
                "accelerations."
            )
        friction = self._friction_of(servo.plant)
        plant, context = servo.plant, servo.plant.CreateDefaultContext()
        no_forces = MultibodyForces(plant)
        no_forces.SetZero()

        torques, gravity = np.empty_like(q), np.empty_like(q)
        for k in range(len(q)):
            plant.SetPositions(context, q[k])
            plant.SetVelocities(context, v[k])
            # (Inertia only: gravity and joint damping are forces in Drake)
            torques[k] = plant.CalcInverseDynamics(context, a[k], no_forces)
            gravity[k] = plant.CalcGravityGeneralizedForces(context)
        torques += servo.joint_damping * v
        torques += friction * np.tanh(v / self.friction_speed)
        used = np.max(np.abs(torques - gravity), axis=0) / servo.effort_limits
        if np.any(used > 1):
            warnings.warn(
                f"The motion needs {np.max(used):.2f} times the effort limit of "
                f"{plant.GetPositionNames()[int(np.argmax(used))]}, so the servo cannot "
                "follow the commands.",
                stacklevel=2,
            )
        torques += servo.damping * v
        ideal = JointTrajectoryTable(
            trajectory.times, q + torques / servo.position_gain
        )
        return JointTrajectoryTable(
            trajectory.times,
            np.array(
                [ideal.position_at(t + servo.command_age) for t in trajectory.times]
            ),
        )

    def _friction_of(self, plant: MultibodyPlant) -> np.ndarray:
        n = plant.num_velocities()
        if self.friction is not None:
            if self.friction.size not in (1, n):
                raise ValueError(
                    f"friction has {self.friction.size} values, but the arm has {n} "
                    "joints."
                )
            return np.broadcast_to(self.friction, (n,))
        friction = np.zeros(n)
        for index in plant.GetJointIndices():
            joint = plant.get_joint(index)
            if joint.num_velocities() == 1 and hasattr(joint, "default_dry_friction"):
                friction[joint.velocity_start()] = joint.default_dry_friction()
        return friction


def create_performer(
    plant: MultibodyPlant,
    arm_model: Optional[ModelInstanceIndex] = None,
    friction: Optional[Gain] = None,
    friction_speed: float = DEFAULT_FRICTION_SPEED,
    **config,
) -> PositionCommandTracker:
    """
    *Description*

    The factory that brom_drake's performer discovery finds as
    ``shaped_position_command`` for ``kJointTrajectoryTracker``: a
    ``PositionCommandTracker`` with an ``InverseServoShaper``. The rest of ``config`` is
    passed to ``PositionCommandTracker``, except ``shaper`` and ``commands``.
    """
    for name in ("shaper", "commands"):
        if name in config:
            raise TypeError(
                f"shaped_position_command has its own shaper; to give {name}, use "
                "position_command."
            )
    shaper = InverseServoShaper(friction, friction_speed)
    shaper._friction_of(plant)  # refuses a wrong number of values now, not in prepare
    return PositionCommandTracker(plant, arm_model, shaper=shaper, **config)


create_performer.fills_role = "JointTrajectoryTracker"
