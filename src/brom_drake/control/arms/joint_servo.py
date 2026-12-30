"""
Description:
    A simple model of the position controller inside a robot's own control box: it is
    sent joint positions, and it decides the torques.
"""

from typing import Optional, Union

import numpy as np
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import ModelInstanceIndex
from pydrake.systems.framework import (
    BasicVector,
    Context,
    DiscreteValues,
    EventStatus,
    LeafSystem,
)

Gain = Union[float, np.ndarray]

#: By default, a joint uses its full torque when it is this far from its command (rad)
FULL_TORQUE_ERROR = 0.1

#: By default, how far a joint trails a command that moves at constant speed (s). It is
#: the damping divided by the position gain.
DEFAULT_LAG = 0.05

#: How long each command is held, by default (s)
DEFAULT_HOLD_TIME = 0.004


class JointServo(LeafSystem):
    """
    *Description*

    Turns joint position commands into torques, as a robot's own servo does. Each
    command is held for ``hold_time``; meanwhile, the torque is ::

        u = position_gain * (q_command - q) - damping * v + g(q)

    limited to the actuators' effort limits. g(q) is the gravity torque of the model in
    ``plant``, which is all the servo knows about the arm. So it is imperfect on
    purpose: it trails a moving command by about damping / position_gain (s), stops
    short when a joint has friction, and sags under a payload that is not in its model.

    The default gains are placeholders, not those of any real robot. ::

                                         --------------
        commanded_joint_positions -----> |            |
        arm_joint_position ------------> | JointServo | ----> applied_arm_torque
        arm_joint_velocity ------------> |            |
                                         --------------

    *Parameters*

    plant: MultibodyPlant
        A finalized plant with the servo's model of the arm, whose only joints are the
        arm's (e.g., a classical station's ``controller_plant``).
    arm_model: ModelInstanceIndex, optional
        The arm in ``plant``. If given, it is checked to hold every joint of ``plant``.
    position_gain: float or np.ndarray, optional
        The torque per position error (N m/rad), for every joint or one per joint. By
        default (None), what gives each joint its full torque at 0.1 rad.
    damping: float or np.ndarray, optional
        The torque per joint speed (N m s/rad). By default (None), 0.05 s times the
        position gain.
    hold_time: float, optional
        How long each command is held (s), by default 0.004.
    """

    def __init__(
        self,
        plant: MultibodyPlant,
        arm_model: Optional[ModelInstanceIndex] = None,
        position_gain: Optional[Gain] = None,
        damping: Optional[Gain] = None,
        hold_time: float = DEFAULT_HOLD_TIME,
    ):
        LeafSystem.__init__(self)
        self.set_name("joint_servo")
        self.plant = plant
        self.plant_context = plant.CreateDefaultContext()
        n = plant.num_positions()
        if plant.num_velocities() != n or plant.num_actuators() != n:
            raise ValueError(
                "JointServo needs a plant with one actuator, position and velocity per "
                f"joint; this one has {plant.num_actuators()}, {n} and "
                f"{plant.num_velocities()}."
            )
        if arm_model is not None and plant.num_positions(arm_model) != n:
            raise ValueError(
                "JointServo needs a plant whose only joints are the arm's; the arm has "
                f"{plant.num_positions(arm_model)} of the plant's {n} positions."
            )
        self.n = n
        self.effort_limits = np.zeros(n)
        for index in plant.GetJointActuatorIndices():
            actuator = plant.get_joint_actuator(index)
            self.effort_limits[actuator.joint().velocity_start()] = (
                actuator.effort_limit()
            )
        if position_gain is None:
            if not np.all(np.isfinite(self.effort_limits)):
                raise ValueError(
                    "The arm has no effort limits to choose a default position_gain "
                    "from; please give one."
                )
            position_gain = self.effort_limits / FULL_TORQUE_ERROR
        self._damping_is_given = False
        self.configure(position_gain, damping, hold_time)

        self.command_port = self.DeclareVectorInputPort("commanded_joint_positions", n)
        self.position_port = self.DeclareVectorInputPort("arm_joint_position", n)
        self.velocity_port = self.DeclareVectorInputPort("arm_joint_velocity", n)

        # The held command, then how many hold times had passed when it was read
        self.state_index = self.DeclareDiscreteState(n + 1)
        self.DeclareInitializationDiscreteUpdateEvent(self._read_first_command)
        # (Not a periodic event, whose period could not change after this)
        self.DeclarePerStepDiscreteUpdateEvent(self._read_next_command)

        self.DeclareVectorOutputPort(
            "applied_arm_torque", BasicVector(n), self.calc_torque
        )

    def configure(
        self,
        position_gain: Optional[Gain] = None,
        damping: Optional[Gain] = None,
        hold_time: Optional[float] = None,
    ):
        """
        *Description*

        Changes the servo's settings (see the class). Call it before simulating. None
        leaves a setting as it is, except that the damping keeps following the position
        gain (0.05 s times it) until it is given.

        *Raises*

        ValueError
            If a value is negative or not finite, or there are too few or too many; or
            if the damping is too strong for the plant's time step (see
            :py:meth:`check_stability`).
        """
        if position_gain is None:
            position_gain = self.position_gain
        position_gain = self._one_per_joint("position_gain", position_gain)
        damping_is_given = damping is not None or self._damping_is_given
        if damping is None:
            damping = self.damping if damping_is_given else DEFAULT_LAG * position_gain
        damping = self._one_per_joint("damping", damping)
        if hold_time is None:
            hold_time = self.hold_time
        if not 0 < hold_time < np.inf:
            raise ValueError(f"hold_time must be positive; received {hold_time}.")
        self.check_stability(damping)
        self.position_gain, self.damping = position_gain, damping
        self._damping_is_given = damping_is_given
        self.hold_time = float(hold_time)

    def _one_per_joint(self, name: str, values: Gain) -> np.ndarray:
        values = np.asarray(values, dtype=float).reshape(-1)
        if values.size not in (1, self.n) or not np.all(
            np.isfinite(values) & (values >= 0)
        ):
            raise ValueError(
                f"{name} must be one non-negative value or {self.n} (one per joint); "
                f"received {values}."
            )
        return np.broadcast_to(values, (self.n,)).copy()

    def check_stability(self, damping: np.ndarray):
        """
        *Description*

        Refuses a damping that would make the simulation blow up. The torque is
        computed once per time step, so damping * time_step must stay below about twice
        the joint's inertia. Arms with no motor inertia in their model have very light
        wrists, which fail this easily.
        """
        time_step = self.plant.time_step()
        inertia = np.diag(self.plant.CalcMassMatrix(self.plant_context))
        ratio = damping * time_step / inertia
        joint = int(np.argmax(ratio))
        if ratio[joint] >= 2.0:
            name = self.plant.GetPositionNames()[joint]
            raise ValueError(
                f"The damping of {name} ({damping[joint]:.3g} N m s/rad) is too strong "
                f"for its inertia ({inertia[joint]:.3g} kg m^2) at a time step of "
                f"{time_step} s: the simulation would blow up. Use less damping or a "
                "shorter time step, or give the arm its motors' inertia "
                "(reflected_inertia, on stations that take it)."
            )

    def _read_first_command(self, context: Context, state: DiscreteValues):
        # The simulation may start at any time
        self._read_command(context, state)
        return EventStatus.Succeeded()

    def _read_next_command(self, context: Context, state: DiscreteValues):
        last = context.get_discrete_state(self.state_index).get_value()[-1]
        if self._holds_passed(context) <= last:
            return EventStatus.DidNothing()
        self._read_command(context, state)
        return EventStatus.Succeeded()

    def _holds_passed(self, context: Context) -> float:
        # (The small number keeps rounding from delaying a command by a step)
        return np.floor(context.get_time() / self.hold_time + 1e-6)

    def _read_command(self, context: Context, state: DiscreteValues):
        state.set_value(
            self.state_index,
            np.append(self.command_port.Eval(context), self._holds_passed(context)),
        )

    def calc_torque(self, context: Context, output: BasicVector):
        q = self.position_port.Eval(context)
        v = self.velocity_port.Eval(context)
        command = context.get_discrete_state(self.state_index).get_value()[:-1]
        self.plant.SetPositions(self.plant_context, q)
        gravity = -self.plant.CalcGravityGeneralizedForces(self.plant_context)
        torque = self.position_gain * (command - q) - self.damping * v + gravity
        output.SetFromVector(np.clip(torque, -self.effort_limits, self.effort_limits))
