"""
Description
-----------
Tests for PickAndPlaceScript: its graph (condition edges, drop edges,
timeout edges and their priorities), its timeouts, and the FSM it builds, run with constant
conditions.
"""

import unittest

import numpy as np
from pydrake.all import AbstractValue, ConstantValueSource, DiagramBuilder

# Internal Imports
from brom_drake.productions.types.pick_and_place import (
    PickAndPlaceScript,
    PickAndPlaceScriptState,
)
from brom_drake.utils.pick_and_place.phase import PickAndPlacePhase

S = PickAndPlaceScriptState

DURATIONS = {
    S.kPreGrasp: 3.0,
    S.kGrasp: 1.0,
    S.kGraspClosing: 0.6,
    S.kPostGrasp: 1.5,
    S.kPrePlace: 8.0,
    S.kPlace: 0.6,
    S.kReleasing: 0.6,
    S.kPostPlace: 0.6,
}


def run_fsm(script: PickAndPlaceScript, conditions: dict, times) -> list:
    """
    The FSM's state at each time, with each condition port held at the given
    value (True if not given). Each check moves along at most one edge.
    """
    builder = DiagramBuilder()
    fsm = builder.AddSystem(script.to_networkx_fsm())
    for name in script.condition_ports:
        source = builder.AddSystem(
            ConstantValueSource(AbstractValue.Make(bool(conditions.get(name, True))))
        )
        builder.Connect(source.get_output_port(), fsm.GetInputPort(name))
    diagram = builder.Build()
    context = diagram.CreateDefaultContext()
    fsm_context = fsm.GetMyContextFromRoot(context)
    states = []
    for t in times:
        context.SetTime(t)
        states.append(S(int(fsm.GetOutputPort("fsm_state").Eval(fsm_context)[0])))
    return states


class PickAndPlaceScriptTest(unittest.TestCase):
    def setUp(self):
        self.script = PickAndPlaceScript(durations=DURATIONS)
        self.graph = self.script.to_networkx_graph()

    def test_condition_edges_form_a_chain1(self):
        """
        The condition edges (priority 1) lead from kSettling through every
        phase to kDone, one edge out of each state, and the gripper states
        wait for the gripper to move before checking that it is still.
        """
        condition_edges = [
            (u, v, d) for u, v, d in self.graph.edges(data=True) if d["priority"] == 1
        ]
        self.assertEqual(len(condition_edges), 9)
        chain = [S.kSettling]
        while chain[-1] != S.kDone:
            out = [v for u, v, d in condition_edges if u == chain[-1]]
            self.assertEqual(len(out), 1, chain)
            chain.append(S(out[0]))
        self.assertEqual(chain, [s for s in S if s != S.kFailed])

        closing = self.graph.edges[S.kGraspClosing, S.kPostGrasp, 0]["conditions"]
        waits = [c.condition_value for c in closing if c.input_port_name is None]
        self.assertEqual(waits, [0.6 + self.script.gripper_settle_time])

    def test_every_state_times_out1(self):
        """
        Every non-terminal state has a timeout edge to kFailed with priority
        2, after twice its planned duration (plus any wait), and at least
        min_timeout. kDone and kFailed have no edges out.
        """
        for state in S:
            out = list(self.graph.out_edges(state.value, data=True))
            if state in (S.kDone, S.kFailed):
                self.assertEqual(out, [])
                continue
            timeouts = [
                (v, d)
                for _, v, d in out
                if v == S.kFailed and d["conditions"][0].input_port_name is None
            ]
            self.assertEqual(len(timeouts), 1, state)
            self.assertEqual(timeouts[0][1]["priority"], 2)
            seconds = timeouts[0][1]["conditions"][0].condition_value
            self.assertAlmostEqual(seconds, self.script.timeout(state))

        self.assertAlmostEqual(self.script.timeout(S.kPrePlace), 16.0)
        self.assertAlmostEqual(self.script.timeout(S.kSettling), 5.0)
        self.assertAlmostEqual(self.script.timeout(S.kGraspClosing), 2 * 0.6 + 1.1)
        self.assertAlmostEqual(self.script.timeout(S.kPlace), 2.0)  # min_timeout

    def test_drop_edges1(self):
        """
        While the object is carried (kPostGrasp, kPrePlace, kPlace), an edge
        with priority 0 leads to kFailed when object_dropped holds; no other
        state has one.
        """
        drops = [
            (u, v, d)
            for u, v, d in self.graph.edges(data=True)
            if any(c.input_port_name == "object_dropped" for c in d["conditions"])
        ]
        self.assertEqual(
            sorted(S(u) for u, _, _ in drops), [S.kPostGrasp, S.kPrePlace, S.kPlace]
        )
        for _, v, d in drops:
            self.assertEqual(v, S.kFailed)
            self.assertEqual(d["priority"], 0)
            self.assertEqual(len(d["conditions"]), 1)
        self.assertIn("object_dropped", self.script.condition_ports)

    def test_phase_outputs1(self):
        """
        Each state outputs its pick-and-place phase (the gripper states
        report their parent phase), and 0 outside the phases.
        """
        self.assertEqual(S.kGraspClosing.phase, PickAndPlacePhase.kGrasp)
        self.assertEqual(S.kReleasing.phase, PickAndPlacePhase.kPlace)
        self.assertIsNone(S.kDone.phase)
        for state in S:
            output = self.graph.nodes[state.value]["outputs"][0]
            self.assertEqual(output.output_port_name, "phase")
            np.testing.assert_array_equal(
                output.output_port_value, [state.phase_output]
            )

    def test_phase_output_port1(self):
        """
        The FSM's vector output ``phase`` can be evaluated (e.g., by a
        DiagramWatcher) and follows the state.
        """
        builder = DiagramBuilder()
        fsm = builder.AddSystem(self.script.to_networkx_fsm())
        for name in self.script.condition_ports:
            source = builder.AddSystem(ConstantValueSource(AbstractValue.Make(True)))
            builder.Connect(source.get_output_port(), fsm.GetInputPort(name))
        diagram = builder.Build()
        context = diagram.CreateDefaultContext()
        fsm_context = fsm.GetMyContextFromRoot(context)
        phase = fsm.GetOutputPort("phase").Eval(fsm_context)
        np.testing.assert_array_equal(phase, [PickAndPlacePhase.kPreGrasp.value])

    def test_fsm_runs_to_done1(self):
        """
        With every condition holding, the FSM moves one state per check
        (the first check already leaves kSettling), waits in the gripper
        states, and ends in kDone.
        """
        states = run_fsm(
            self.script, {"object_dropped": False}, np.arange(0.0, 6.0, 0.25)
        )
        self.assertEqual(states[-1], S.kDone)
        self.assertNotIn(S.kFailed, states)
        # Each state appears in order
        seen = [s for i, s in enumerate(states) if i == 0 or s != states[i - 1]]
        self.assertEqual(seen, [s for s in S if s not in (S.kSettling, S.kFailed)])

    def test_fsm_times_out1(self):
        """
        If the object never settles, the FSM fails after the settling
        timeout; if the arm never reaches the pre-grasp configuration, it
        fails in kPreGrasp.
        """
        held = {"object_dropped": False}
        states = run_fsm(
            self.script, {**held, "object_settled": False}, [0.0, 4.9, 5.1]
        )
        self.assertEqual(states, [S.kSettling, S.kSettling, S.kFailed])

        states = run_fsm(
            self.script, {**held, "reached_pre_grasp": False}, [0.0, 5.9, 6.1]
        )
        self.assertEqual(states, [S.kPreGrasp, S.kPreGrasp, S.kFailed])

    def test_condition_beats_timeout1(self):
        """
        When a state's condition and its timeout hold in the same step, the
        condition edge wins (edge priority).
        """
        # kPreGrasp times out at 6 s
        states = run_fsm(self.script, {"object_dropped": False}, [0.0, 10.0])
        self.assertEqual(states, [S.kPreGrasp, S.kGrasp])

    def test_drop_fails_the_carry1(self):
        """
        If the object leaves the gripper while it is carried, the FSM goes
        to kFailed at once, even though the state's own condition holds too
        (the drop edge wins).
        """
        times = np.arange(0.0, 6.0, 0.25)
        states = run_fsm(self.script, {"object_dropped": True}, times)
        seen = [s for i, s in enumerate(states) if i == 0 or s != states[i - 1]]
        self.assertEqual(
            seen, [S.kPreGrasp, S.kGrasp, S.kGraspClosing, S.kPostGrasp, S.kFailed]
        )


if __name__ == "__main__":
    unittest.main()
