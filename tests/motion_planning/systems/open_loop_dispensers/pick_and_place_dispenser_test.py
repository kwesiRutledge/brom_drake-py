"""
Description
-----------
Tests for PickAndPlaceDispenser: it plays the active state's motion from
the time that state started, holds the motion's end, and holds where the
last motion was for states without one.
"""

import unittest

import numpy as np
from pydrake.all import PiecewisePolynomial, Simulator

# Internal Imports
from brom_drake.motion_planning.systems.open_loop_dispensers import (
    PhaseMotion,
    PickAndPlaceDispenser,
)

HOME = np.array([0.0, 0.0])
GOAL = np.array([1.0, -1.0])


def ramp_motion() -> PhaseMotion:
    """From HOME to GOAL over 1 s, closing the gripper to 0.7."""
    return PhaseMotion(
        PiecewisePolynomial.FirstOrderHold([0.0, 1.0], np.column_stack([HOME, GOAL])),
        PiecewisePolynomial.FirstOrderHold([0.0, 1.0], np.array([[0.0, 0.7]])),
    )


class PickAndPlaceDispenserTest(unittest.TestCase):
    def setUp(self):
        self.dispenser = PickAndPlaceDispenser(
            {0: PhaseMotion.hold(HOME, 0.0), 1: ramp_motion()}, initial_state=0
        )
        self.context = self.dispenser.CreateDefaultContext()
        self.state_port = self.dispenser.GetInputPort("fsm_state")
        self.state_port.FixValue(self.context, np.array([0.0]))
        self.simulator = Simulator(self.dispenser, self.context)

    def outputs(self):
        return (
            self.dispenser.GetOutputPort("desired_joint_positions").Eval(self.context),
            self.dispenser.GetOutputPort("gripper_target").Eval(self.context),
            self.dispenser.GetOutputPort("script_state").Eval(self.context)[0],
        )

    def test_plays_from_the_state_start1(self):
        """
        Motion 1 starts when the state changes to 1 (here at 2 s), not at
        time 0, and holds its end after it finishes.
        """
        self.simulator.AdvanceTo(2.0)
        q, gripper, state = self.outputs()
        np.testing.assert_allclose(q, HOME)
        self.assertEqual(state, 0)

        self.state_port.FixValue(self.context, np.array([1.0]))
        self.simulator.AdvanceTo(2.5)
        q, gripper, state = self.outputs()
        self.assertEqual(state, 1)
        np.testing.assert_allclose(q, 0.5 * GOAL, atol=2e-3)
        np.testing.assert_allclose(gripper, [0.35], atol=2e-3)

        self.simulator.AdvanceTo(5.0)
        q, gripper, _ = self.outputs()
        np.testing.assert_allclose(q, GOAL)
        np.testing.assert_allclose(gripper, [0.7])

    def test_state_without_motion_holds1(self):
        """
        A state with no motion (e.g., kFailed) holds where the last motion
        was when that state started, and the log records each change.
        """
        self.state_port.FixValue(self.context, np.array([1.0]))
        self.simulator.AdvanceTo(0.25)
        self.state_port.FixValue(self.context, np.array([10.0]))
        self.simulator.AdvanceTo(2.0)
        q, gripper, state = self.outputs()
        self.assertEqual(state, 10)
        np.testing.assert_allclose(q, 0.25 * GOAL, atol=3e-3)
        self.assertEqual([s for _, s in self.dispenser.state_log], [0, 1, 10])
        self.assertAlmostEqual(self.dispenser.state_log[-1][0], 0.25, delta=2e-3)

    def test_invalid_motions1(self):
        """
        The initial state needs a motion, and every motion must have the
        same number of joints.
        """
        with self.assertRaises(ValueError):
            PickAndPlaceDispenser({1: ramp_motion()}, initial_state=0)
        with self.assertRaises(ValueError):
            PickAndPlaceDispenser(
                {0: PhaseMotion.hold(HOME, 0.0), 1: PhaseMotion.hold(np.zeros(3), 0.0)},
                initial_state=0,
            )


if __name__ == "__main__":
    unittest.main()
