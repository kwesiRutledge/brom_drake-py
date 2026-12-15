from typing import List

# Internal Imports
from brom_drake.systems.network_fsm.fsm_transition_condition import (
    FSMTransitionCondition,
)

#: The priority of an edge that does not set one.
DEFAULT_EDGE_PRIORITY = 0


class FSMEdgeDefinition:
    """
    *Description*

    One edge of a NetworkXFSM: the FSM moves from state ``src`` to state
    ``dst`` when all of ``conditions`` hold.

    *Parameters*

    conditions: List[FSMTransitionCondition]
        The conditions, all of which must hold (at least one).

    src: int
        The state the edge leaves.

    dst: int
        The state the edge enters.

    priority: int, optional
        Settles ties: if several edges out of the current state are satisfied
        in the same step, the FSM takes the one with the lowest priority
        number. By default 0, so edges that don't set a priority all tie, and
        satisfying two of them at once is an error, as before priorities.
    """

    def __init__(
        self,
        conditions: List[FSMTransitionCondition],
        src: int,
        dst: int,
        priority: int = DEFAULT_EDGE_PRIORITY,
    ):
        # Input Checking
        assert len(conditions) > 0, "At least one condition must be provided."

        # Assign Attributes
        self.conditions = conditions
        self.src = src
        self.dst = dst
        self.priority = priority

    def __repr__(self) -> str:
        return (
            f"FSMEdgeDefinition(src={self.src}, dst={self.dst}, "
            f"priority={self.priority}, conditions={self.conditions})"
        )
