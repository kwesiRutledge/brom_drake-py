"""
Description:
    A simple model of the position controller inside a robot's own control box: it is
    sent joint positions, and it decides the torques.
"""

import warnings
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

#: By default, the damping divided by the position gain (s): most of the time by which a
#: joint trails a moving command (see JointServo.lag)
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
    purpose: it trails a moving command (see :py:attr:`lag`), stops short when a joint
    has friction, and sags under a payload that is not in its model.

    The default gains are placeholders, not those of any real robot.

    The torque is computed once per time step, so strong gains on a light joint make the
    simulation unstable. The servo refuses such gains (see
    :py:meth:`check_stability`). ::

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
        self.joint_damping = np.zeros(n)
        for index in plant.GetJointIndices():
            joint = plant.get_joint(index)
            if joint.num_velocities() == 1:
                self.joint_damping[joint.velocity_start()] = joint.default_damping()
        self._path_is_checked = False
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
            If a value is negative or not finite, a position gain or the hold time is
            0, or there are too few or too many values.
        """
        if position_gain is None:
            position_gain = self.position_gain
        position_gain = self._one_per_joint("position_gain", position_gain)
        if np.any(position_gain == 0):
            raise ValueError(
                f"position_gain must be positive; received {position_gain}."
            )
        damping_is_given = damping is not None or self._damping_is_given
        if damping is None:
            damping = self.damping if damping_is_given else DEFAULT_LAG * position_gain
        damping = self._one_per_joint("damping", damping)
        if hold_time is None:
            hold_time = self.hold_time
        if not 0 < hold_time < np.inf:
            raise ValueError(f"hold_time must be positive; received {hold_time}.")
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

    @property
    def lag(self) -> np.ndarray:
        """
        *Description*

        About how long each joint trails a command that moves at constant speed (s): the
        servo's damping and the joint's own, over the position gain, plus how old the
        held command is on average. Joint friction in the simulated arm adds to it.
        """
        ratio = (self.damping + self.joint_damping) / self.position_gain
        return ratio + self.command_age

    @property
    def command_age(self) -> float:
        """How old the held command is on average, when it takes effect (s)."""
        time_step = self.plant.time_step()
        return 0.5 * (max(self.hold_time, time_step) + time_step)

    def check_path(self, positions: np.ndarray):
        """
        *Description*

        Checks the gains along a whole path (see :py:meth:`check_stability`). After
        that, a start in a pose where they are too strong only warns.
        """
        self.check_stability(positions)
        self._path_is_checked = True

    def check_stability(self, configurations: np.ndarray):
        """
        *Description*

        Refuses gains that would make the simulation unstable in any of the given poses.
        With K and D the gains, M the mass matrix and h the time step, every eigenvalue
        of M^-1 (h D + h^2 K / 2) must stay below 2. Arms with no motor inertia in their
        model have very light wrists, which fail this easily. A payload that is not in
        the model only helps.

        *Parameters*

        configurations: np.ndarray
            The joint positions to check (rad; one row per pose).

        *Raises*

        ValueError
            If the gains are too strong somewhere, naming the joint that matters most.
        """
        h = self.plant.time_step()
        scale = np.sqrt(h * self.damping + 0.5 * h**2 * self.position_gain)
        worst, joint = 0.0, 0
        for q in np.atleast_2d(configurations):
            self.plant.SetPositions(self.plant_context, q)
            M = self.plant.CalcMassMatrix(self.plant_context)
            # The same eigenvalues, from a symmetric matrix
            values, vectors = np.linalg.eigh(
                scale[:, None] * np.linalg.inv(M) * scale[None, :]
            )
            if values[-1] > worst:
                worst, joint = values[-1], int(np.argmax(np.abs(vectors[:, -1])))
        if worst >= 2.0:
            raise ValueError(
                "The servo's gains would make the simulation unstable at a time step "
                f"of {h} s ({worst:.2f}, where the limit is 2), mostly because of "
                f"{self.plant.GetPositionNames()[joint]} (damping "
                f"{self.damping[joint]:.3g} N m s/rad). Use less damping or a time step "
                f"below about {h * 2.0 / worst:.2g} s, or give the arm its motors' "
                "inertia (reflected_inertia, on stations that take it)."
            )

    def _read_first_command(self, context: Context, state: DiscreteValues):
        # (The simulation may start at any time, and in any pose)
        try:
            self.check_stability(self.position_port.Eval(context))
        except ValueError as error:
            if not self._path_is_checked:
                raise
            # The arm soon leaves this pose for a path along which the gains are fine
            warnings.warn(f"In the pose where the arm starts: {error}", stacklevel=2)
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
