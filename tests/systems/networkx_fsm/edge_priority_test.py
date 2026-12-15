"""
Description
-----------
Tests for edge priorities in NetworkXFSM: when several edges out of the
current state hold in the same step, the FSM takes the one with the lowest
priority; equal priorities are still an error, and a priority must be an
integer.
"""

import unittest

import networkx as nx
import numpy as np
from pydrake.all import AbstractValue, ConstantValueSource, DiagramBuilder

# Internal Imports
from brom_drake.systems.network_fsm import (
    FSMOutputDefinition,
    FSMTransitionCondition,
    FSMTransitionConditionType,
    NetworkXFSM,
)
from brom_drake.systems.network_fsm.errors import EdgePriorityNotAnIntegerError

DONE, TIMED_OUT = 1, 2


def condition_or_timeout_graph(
    condition_priority=None, timeout_priority=None
) -> nx.DiGraph:
    """
    State 0 has two edges: to DONE when the "signal" input is True, and to
    TIMED_OUT 0.5 s after the state starts. Priorities of None are left out.
    """
    graph = nx.DiGraph()
    graph.add_node(0, outputs=[FSMOutputDefinition("phase", 0)])
    graph.add_node(DONE, outputs=[FSMOutputDefinition("phase", DONE)])
    graph.add_node(TIMED_OUT, outputs=[FSMOutputDefinition("phase", TIMED_OUT)])

    condition_edge = {
        "conditions": [
            FSMTransitionCondition(
                input_port_name="signal",
                condition_type=FSMTransitionConditionType.kEqual,
                condition_value=True,
            )
        ]
    }
    if condition_priority is not None:
        condition_edge["priority"] = condition_priority
    timeout_edge = {"conditions": [FSMTransitionCondition.ForAfterThisManySeconds(0.5)]}
    if timeout_priority is not None:
        timeout_edge["priority"] = timeout_priority

    graph.add_edge(0, DONE, **condition_edge)
    graph.add_edge(0, TIMED_OUT, **timeout_edge)
    return graph


def state_after(graph: nx.DiGraph, signal: bool, t: float) -> int:
    """
    The FSM's state when it is first checked at time ``t``, with the signal
    held at ``signal`` (so, for t > 0.5, both edges hold in that one step).
    """
    builder = DiagramBuilder()
    fsm = builder.AddSystem(NetworkXFSM(graph))
    source = builder.AddSystem(ConstantValueSource(AbstractValue.Make(signal)))
    builder.Connect(source.get_output_port(), fsm.GetInputPort("signal"))
    diagram = builder.Build()

    context = diagram.CreateDefaultContext()
    context.SetTime(t)
    fsm_context = fsm.GetMyContextFromRoot(context)
    return int(fsm.GetOutputPort("fsm_state").Eval(fsm_context)[0])


class EdgePriorityTest(unittest.TestCase):
    def test_condition_beats_timeout1(self):
        """
        When the condition edge (priority 0) and the timeout edge (priority
        1) hold in the same step, the FSM takes the condition edge.
        """
        graph = condition_or_timeout_graph(condition_priority=0, timeout_priority=1)
        self.assertEqual(state_after(graph, signal=True, t=1.0), DONE)

    def test_default_priority_is_zero1(self):
        """
        An edge without a priority has priority 0, so a timeout edge with
        priority 1 still loses to it.
        """
        graph = condition_or_timeout_graph(timeout_priority=1)
        self.assertEqual(state_after(graph, signal=True, t=1.0), DONE)

    def test_lower_number_wins1(self):
        """
        Priorities are compared, not their edges' order: giving the timeout
        the lower number makes it win, and negative numbers work.
        """
        graph = condition_or_timeout_graph(condition_priority=0, timeout_priority=-1)
        self.assertEqual(state_after(graph, signal=True, t=1.0), TIMED_OUT)

    def test_only_one_edge_holds1(self):
        """
        Priorities don't matter when only one edge holds.
        """
        graph = condition_or_timeout_graph(condition_priority=0, timeout_priority=1)
        self.assertEqual(state_after(graph, signal=False, t=1.0), TIMED_OUT)
        self.assertEqual(state_after(graph, signal=True, t=0.25), DONE)
        self.assertEqual(state_after(graph, signal=False, t=0.25), 0)

    def test_equal_priorities_raise1(self):
        """
        Two satisfied edges with the same priority (set or default) still
        raise a ValueError, as before priorities.
        """
        for priorities in ((None, None), (3, 3)):
            with self.subTest(priorities=priorities):
                graph = condition_or_timeout_graph(*priorities)
                with self.assertRaises(ValueError) as context:
                    state_after(graph, signal=True, t=1.0)
                self.assertIn(
                    "More than one condition is satisfied", str(context.exception)
                )
                self.assertIn("priority", str(context.exception))

    def test_non_integer_priority_is_rejected1(self):
        """
        A priority that is not an integer (a float, a string or a bool) is
        rejected when the FSM is built; numpy integers are accepted.
        """
        for priority in (1.5, "high", True):
            with self.subTest(priority=priority):
                graph = condition_or_timeout_graph(timeout_priority=priority)
                with self.assertRaises(EdgePriorityNotAnIntegerError):
                    NetworkXFSM(graph)

        graph = condition_or_timeout_graph(timeout_priority=np.int64(1))
        self.assertEqual(state_after(graph, signal=True, t=1.0), DONE)


if __name__ == "__main__":
    unittest.main()
