"""
Plays a pick-and-place task's planned motions, one phase at a time.
"""

from dataclasses import dataclass
from typing import Dict, List, Tuple

import numpy as np
from pydrake.all import (
    BasicVector,
    Context,
    DiscreteValues,
    LeafSystem,
    PiecewisePolynomial,
)


@dataclass
class PhaseMotion:
    """
    *Description*

    The motion planned for one state of a pick-and-place script.

    *Attributes*

    q_trajectory: PiecewisePolynomial
        The arm's joint positions, from time 0 (when the state starts).

    gripper_trajectory: PiecewisePolynomial
        The gripper command (0 open, 1 closed), from time 0.
    """

    q_trajectory: PiecewisePolynomial
    gripper_trajectory: PiecewisePolynomial

    @property
    def duration(self) -> float:
        return max(self.q_trajectory.end_time(), self.gripper_trajectory.end_time())

    def q_at(self, t: float) -> np.ndarray:
        t = min(max(t, 0.0), self.q_trajectory.end_time())
        return self.q_trajectory.value(t).ravel()

    def gripper_at(self, t: float) -> np.ndarray:
        t = min(max(t, 0.0), self.gripper_trajectory.end_time())
        return self.gripper_trajectory.value(t).ravel()

    @classmethod
    def hold(cls, q: np.ndarray, gripper: float) -> "PhaseMotion":
        """A motion that holds the arm at ``q`` and the gripper at ``gripper``."""
        q = np.asarray(q, dtype=float).reshape(-1, 1)
        return cls(
            PiecewisePolynomial.ZeroOrderHold([0.0, 1.0], np.hstack([q, q])),
            PiecewisePolynomial.ZeroOrderHold(
                [0.0, 1.0], np.array([[gripper, gripper]])
            ),
        )


class PickAndPlaceDispenser(LeafSystem):
    """
    *Description*

    Plays the motion of the script's active state from the time that state
    started, and holds the motion's last point once it ends. States with no
    motion (e.g., ``kDone`` or ``kFailed``) hold where the previous state's
    motion was when it ended.

    **Block Diagram** ::

                         |---------------|
                         | PickAndPlace  |---> desired_joint_positions (n)
        fsm_state ------>| Dispenser     |---> gripper_target (1)
        (1)              |               |---> script_state (1)
                         |---------------|

    The script's state is read every ``period`` seconds, so a state's start
    time is known to within ``period``. Every change of state is appended to
    ``state_log`` as (time, state).

    *Parameters*

    motions: Dict[int, PhaseMotion]
        The motion for each state (by the state's integer value).

    initial_state: int
        The script's first state.

    period: float, optional
        How often the script's state is read, by default 1 ms.
    """

    def __init__(
        self,
        motions: Dict[int, PhaseMotion],
        initial_state: int,
        period: float = 1e-3,
    ):
        LeafSystem.__init__(self)
        if initial_state not in motions:
            raise ValueError(f"The initial state {initial_state} needs a motion.")
        self.motions = {int(state): motion for state, motion in motions.items()}
        self.initial_state = int(initial_state)
        n_dofs = {motion.q_trajectory.rows() for motion in self.motions.values()}
        if len(n_dofs) != 1:
            raise ValueError("Every motion must have the same number of joints.")
        self.n_dof = n_dofs.pop()
        self.state_log: List[Tuple[float, int]] = [(0.0, self.initial_state)]

        self.DeclareVectorInputPort("fsm_state", 1)

        # State: [state, its start time, the last state with a motion, its start time]
        self.state_index = self.DeclareDiscreteState(
            np.array([initial_state, 0.0, initial_state, 0.0], dtype=float)
        )
        self.DeclarePeriodicDiscreteUpdateEvent(period, 0.0, self.UpdateState)

        self.DeclareVectorOutputPort(
            "desired_joint_positions",
            self.n_dof,
            self.CalcDesiredJointPositions,
            {self.time_ticket(), self.discrete_state_ticket(self.state_index)},
        )
        self.DeclareVectorOutputPort(
            "gripper_target",
            1,
            self.CalcGripperTarget,
            {self.time_ticket(), self.discrete_state_ticket(self.state_index)},
        )
        self.DeclareVectorOutputPort(
            "script_state",
            1,
            self.CalcScriptState,
            {self.discrete_state_ticket(self.state_index)},
        )

    def UpdateState(self, context: Context, discrete_state: DiscreteValues):
        state, t_start, motion_state, motion_t_start = context.get_discrete_state(
            self.state_index
        ).get_value()
        new_state = int(round(self.get_input_port(0).Eval(context)[0]))
        if new_state == int(state):
            return
        t = context.get_time()
        if new_state in self.motions:
            motion_state, motion_t_start = new_state, t
        discrete_state.get_mutable_vector(self.state_index).SetFromVector(
            np.array([new_state, t, motion_state, motion_t_start])
        )
        self.state_log.append((t, new_state))

    def _active_motion(self, context: Context) -> Tuple[PhaseMotion, float]:
        state, t_start, motion_state, motion_t_start = context.get_discrete_state(
            self.state_index
        ).get_value()
        motion = self.motions[int(motion_state)]
        if int(state) == int(motion_state):
            return motion, context.get_time() - motion_t_start
        # No motion for this state: hold where the last motion was when it ended
        return motion, t_start - motion_t_start

    def CalcDesiredJointPositions(self, context: Context, output: BasicVector):
        motion, t = self._active_motion(context)
        output.SetFromVector(motion.q_at(t))

    def CalcGripperTarget(self, context: Context, output: BasicVector):
        motion, t = self._active_motion(context)
        output.SetFromVector(motion.gripper_at(t))

    def CalcScriptState(self, context: Context, output: BasicVector):
        state = context.get_discrete_state(self.state_index).GetAtIndex(0)
        output.SetFromVector(np.array([state]))
