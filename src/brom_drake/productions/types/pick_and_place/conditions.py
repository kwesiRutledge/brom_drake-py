"""
The conditions a pick-and-place script's edges check, computed from the
robot's and the object's state.

NetworkXFSM can only compare its inputs with a value (or wait), so
:py:class:`PickAndPlaceConditions` turns the arm's joint positions, the
gripper's state and the object's pose and velocity into boolean outputs
(``object_settled``, ``reached_<target>``, ``gripper_still``,
``object_held``, ``object_dropped``) that a :py:class:`~brom_drake.productions.types.pick_and_place.script.PickAndPlaceScript`
connects to its FSM.
"""

from typing import Dict, List, Tuple

import numpy as np
from pydrake.all import (
    AbstractValue,
    BodyIndex,
    Context,
    DiscreteValues,
    LeafSystem,
    RigidTransform,
    SpatialVelocity,
)


class PickAndPlaceConditions(LeafSystem):
    """
    *Description*

    Computes the conditions of a pick-and-place script.

    **Block Diagram** ::

                                   |------------------|
        arm_positions ------------>|                  |---> object_settled
        gripper_state ------------>|  PickAndPlace    |---> reached_<target> (one per target)
        body_poses --------------->|  Conditions      |---> gripper_still
        body_spatial_velocities -->|                  |---> object_held
                                   |                  |---> object_dropped
                                   |------------------|

    All outputs are ``AbstractValue[bool]``. ``body_poses`` and
    ``body_spatial_velocities`` are the plant's outputs of the same names.

    - ``object_settled``: the object's speed has stayed below
      ``rest_speed`` for ``rest_duration`` seconds.
    - ``reached_<name>``: every joint is within ``joint_tolerance`` of the
      target configuration ``arm_targets[name]``.
    - ``gripper_still``: the gripper's joint speeds are below
      ``gripper_still_speed``.
    - ``object_held``: the object is within ``slip_limit`` of where the grasp
      put it, relative to the gripper's base.
    - ``object_dropped``: the object has moved more than ``drop_distance``
      or turned more than ``drop_angle`` from where the grasp put it,
      relative to the gripper's base (it slipped out, or is about to).

    The object's speed is sampled every ``period`` seconds; the samples are
    kept in ``speed_history`` as (time, speed) pairs.

    *Parameters*

    arm_targets: Dict[str, np.ndarray]
        Named joint configurations to compare with the measured
        ``arm_positions`` input. All configurations must have the same
        number of joints, in the same order as that input. Each name creates
        a boolean output ``reached_<name>``, which is True when every joint
        differs from its target by strictly less than ``joint_tolerance``.
        For example, ``{"pre_grasp": np.array([0.1, 0.2, 0.3])}`` creates
        ``reached_pre_grasp``; with the default tolerance it is True for
        measured positions ``[0.1, 0.21, 0.3]``. The script can connect that
        output to its ``reached_pre_grasp`` input to trigger a transition.

    object_body_index: BodyIndex
        The object's body in the plant.

    gripper_base_body_index: BodyIndex
        The gripper's base body in the plant.

    X_GripperObject_grasp: RigidTransform
        The object's pose relative to the gripper's base at the grasp.

    n_gripper_positions: int
        How many positions the gripper's state has (the state is its
        positions, then its velocities).

    joint_tolerance: float, optional
        By default 0.02 rad.

    rest_speed: float, optional
        By default 0.01 m/s.

    rest_duration: float, optional
        By default 0.5 s.

    gripper_still_speed: float, optional
        By default 0.05 rad/s.

    slip_limit: float, optional
        By default 0.02 m.

    drop_distance: float, optional
        By default 0.05 m.

    drop_angle: float, optional
        By default 15 degrees (in rad).

    period: float, optional
        How often the object's speed is sampled, by default 0.01 s.
    """

    def __init__(
        self,
        arm_targets: Dict[str, np.ndarray],
        object_body_index: BodyIndex,
        gripper_base_body_index: BodyIndex,
        X_GripperObject_grasp: RigidTransform,
        n_gripper_positions: int,
        joint_tolerance: float = 0.02,
        rest_speed: float = 0.01,
        rest_duration: float = 0.5,
        gripper_still_speed: float = 0.05,
        slip_limit: float = 0.02,
        drop_distance: float = 0.05,
        drop_angle: float = np.deg2rad(15.0),
        period: float = 0.01,
    ):
        LeafSystem.__init__(self)
        self.arm_targets = {
            name: np.asarray(q, dtype=float) for name, q in arm_targets.items()
        }
        n_dof = {q.size for q in self.arm_targets.values()}
        if len(n_dof) != 1:
            raise ValueError("Every arm target must have the same number of joints.")
        self.n_dof = n_dof.pop()
        self.object_body_index = object_body_index
        self.gripper_base_body_index = gripper_base_body_index
        self.X_GripperObject_grasp = X_GripperObject_grasp
        self.n_gripper_positions = n_gripper_positions
        self.joint_tolerance = joint_tolerance
        self.rest_speed = rest_speed
        self.rest_duration = rest_duration
        self.gripper_still_speed = gripper_still_speed
        self.slip_limit = slip_limit
        self.drop_distance = drop_distance
        self.drop_angle = drop_angle
        self.speed_history: List[Tuple[float, float]] = []

        # Inputs
        self.arm_positions_port = self.DeclareVectorInputPort(
            "arm_positions", self.n_dof
        )
        self.gripper_state_port = self.DeclareVectorInputPort(
            "gripper_state", 2 * n_gripper_positions
        )
        self.body_poses_port = self.DeclareAbstractInputPort(
            "body_poses", AbstractValue.Make([RigidTransform()])
        )
        self.body_velocities_port = self.DeclareAbstractInputPort(
            "body_spatial_velocities", AbstractValue.Make([SpatialVelocity()])
        )

        # State: the time since which the object has been slow (-1: moving)
        self.slow_since_index = self.DeclareDiscreteState(np.array([-1.0]))
        self.DeclarePeriodicDiscreteUpdateEvent(period, 0.0, self.UpdateSlowSince)

        # Outputs
        self._declare_bool_output("object_settled", self.CalcObjectSettled)
        for name in self.arm_targets:
            self._declare_bool_output(
                f"reached_{name}",
                lambda context, output, n=name: self.CalcReached(context, output, n),
            )
        self._declare_bool_output("gripper_still", self.CalcGripperStill)
        self._declare_bool_output("object_held", self.CalcObjectHeld)
        self._declare_bool_output("object_dropped", self.CalcObjectDropped)

    def _declare_bool_output(self, name: str, calc):
        self.DeclareAbstractOutputPort(name, lambda: AbstractValue.Make(False), calc)

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def object_speed(self, context: Context) -> float:
        """The object's translational speed (m/s)."""
        velocities = self.body_velocities_port.Eval(context)
        return float(
            np.linalg.norm(velocities[int(self.object_body_index)].translational())
        )

    def X_GripperObject(self, context: Context) -> RigidTransform:
        """The object's pose relative to the gripper's base."""
        poses = self.body_poses_port.Eval(context)
        X_WorldGripper = poses[int(self.gripper_base_body_index)]
        X_WorldObject = poses[int(self.object_body_index)]
        return X_WorldGripper.inverse() @ X_WorldObject

    def grasp_error(self, context: Context) -> Tuple[float, float]:
        """
        How far (m) the object is from where the grasp put it, relative to
        the gripper's base, and how far it has turned (rad).
        """
        X = self.X_GripperObject(context)
        X_grasp = self.X_GripperObject_grasp
        distance = np.linalg.norm(X.translation() - X_grasp.translation())
        R_error = X_grasp.rotation().inverse() @ X.rotation()
        angle = abs(R_error.ToAngleAxis().angle())
        return float(distance), float(angle)

    def X_WorldObject(self, context: Context) -> RigidTransform:
        """The object's pose."""
        return self.body_poses_port.Eval(context)[int(self.object_body_index)]

    # ------------------------------------------------------------------
    # Update and outputs
    # ------------------------------------------------------------------

    def UpdateSlowSince(self, context: Context, discrete_state: DiscreteValues):
        t = context.get_time()
        speed = self.object_speed(context)
        self.speed_history.append((t, speed))
        slow_since = context.get_discrete_state(self.slow_since_index).GetAtIndex(0)
        if speed >= self.rest_speed:
            slow_since = -1.0
        elif slow_since < 0.0:
            slow_since = t
        discrete_state.get_mutable_vector(self.slow_since_index).SetAtIndex(
            0, slow_since
        )

    def object_settled(self, context: Context) -> bool:
        slow_since = context.get_discrete_state(self.slow_since_index).GetAtIndex(0)
        return bool(
            slow_since >= 0.0 and context.get_time() - slow_since >= self.rest_duration
        )

    def CalcObjectSettled(self, context: Context, output: AbstractValue):
        output.set_value(self.object_settled(context))

    def CalcReached(self, context: Context, output: AbstractValue, name: str):
        q = self.arm_positions_port.Eval(context)
        error = np.max(np.abs(q - self.arm_targets[name]))
        output.set_value(bool(error < self.joint_tolerance))

    def CalcGripperStill(self, context: Context, output: AbstractValue):
        state = self.gripper_state_port.Eval(context)
        velocities = state[self.n_gripper_positions :]
        output.set_value(bool(np.max(np.abs(velocities)) < self.gripper_still_speed))

    def CalcObjectHeld(self, context: Context, output: AbstractValue):
        slip, _ = self.grasp_error(context)
        output.set_value(bool(slip < self.slip_limit))

    def CalcObjectDropped(self, context: Context, output: AbstractValue):
        distance, angle = self.grasp_error(context)
        output.set_value(
            bool(distance > self.drop_distance or angle > self.drop_angle)
        )
