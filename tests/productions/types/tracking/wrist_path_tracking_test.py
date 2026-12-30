"""
Description
-----------
Tests WristPathTrackingProduction and PathReference with a path that is not a circle:
one joint swinging from rest to rest. (CircleCalibration1's tests cover the rest.)
"""

import unittest

import numpy as np
from pydrake.all import PiecewisePolynomial, Simulator

from brom_drake.productions.tracking import CIRCLE_ARMS, CircleCalibration1
from brom_drake.productions.types.tracking import (
    PathReference,
    WristPathTrackingProduction,
)

Q_START = np.array([0.0, 1.0, 0.8, 0.0, 0.0, 0.0])


def smooth_step(t, duration):
    """A parameter from 0 to 1, from rest to rest, and its derivatives."""
    u = np.clip(t / duration, 0.0, 1.0)
    return np.array(
        [
            10 * u**3 - 15 * u**4 + 6 * u**5,
            (30 * u**2 - 60 * u**3 + 30 * u**4) / duration,
            (60 * u - 180 * u**2 + 120 * u**3) / duration**2,
        ]
    )


class JointSwing(WristPathTrackingProduction):
    """Swings one joint of the WidowX AI by ``swing`` (rad)."""

    path_noun = "swing"
    path_advice = "Swing less."

    def __init__(self, joint=0, swing=0.4, duration=2.0, **kwargs):
        super().__init__(**kwargs)
        self.joint, self.swing, self.duration = joint, swing, duration
        arm = CIRCLE_ARMS["trossen_widowx_ai"]
        self.set_up("trossen_widowx_ai", arm, arm.make_station(1e-3, None))

    def path_marks(self):
        return np.array([[0.3, -0.1, 0.2], [0.3, 0.1, 0.2]])

    def make_reference(self):
        q_end = Q_START.copy()
        q_end[self.joint] += self.swing
        joints = PiecewisePolynomial.CubicWithContinuousSecondDerivatives(
            [0.0, 0.5, 1.0],
            np.column_stack([Q_START, 0.5 * (Q_START + q_end), q_end]),
            np.zeros((6, 1)),
            np.zeros((6, 1)),
        )
        return PathReference(
            joints, lambda t: smooth_step(t, self.duration), self.duration
        )


class PathReferenceTest(unittest.TestCase):
    def test_derivatives_match_finite_differences(self):
        """Test the velocities and accelerations of an open path."""
        reference = JointSwing().reference
        times = np.linspace(0.0, reference.duration, 4001)
        q, v, a = (np.array(x) for x in zip(*map(reference.evaluate, times)))
        dt = times[1] - times[0]
        np.testing.assert_allclose(np.gradient(q, dt, axis=0)[2:-2], v[2:-2], atol=1e-5)
        np.testing.assert_allclose(np.gradient(v, dt, axis=0)[2:-2], a[2:-2], atol=1e-3)

    def test_open_path_holds_its_end(self):
        """Test that an open path does not wrap around to its start."""
        reference = JointSwing().reference
        q, v, a = reference.evaluate(reference.duration + 1.0)
        np.testing.assert_allclose(q[0], 0.4)
        np.testing.assert_allclose(np.concatenate([v, a]), 0.0, atol=1e-12)

    def test_closed_path_wraps(self):
        """Test that a closed path repeats after its period."""
        production = CircleCalibration1(meshcat_port_number=None, laps=2.0)
        reference = production.reference
        self.assertAlmostEqual(reference.period, 2 * np.pi)
        lap = production.circle.period
        np.testing.assert_allclose(
            reference.evaluate(3.0)[0], reference.evaluate(3.0 + lap)[0], atol=1e-9
        )


class WristPathTrackingProductionTest(unittest.TestCase):
    def test_runs_and_measures(self):
        """Test a whole run: the names, the start, the end and the metrics."""
        production = JointSwing()
        self.assertEqual(production.wrist_error_metrics("Swing"), {})  # not run yet
        self.assertEqual(production.reference.get_name(), "swing_reference")
        np.testing.assert_allclose(production.path_center, [0.3, 0.0, 0.2])
        np.testing.assert_allclose(production.start_configuration, Q_START)
        self.assertAlmostEqual(production.simulation_duration, 2.5)

        diagram, context = production.easy_cast_and_build()
        simulator = Simulator(diagram, context)
        simulator.AdvanceTo(production.simulation_duration)
        plant = production.plant
        q = plant.GetPositions(
            plant.GetMyContextFromRoot(simulator.get_context()), production.arm
        )
        np.testing.assert_allclose(q, Q_START + [0.4, 0, 0, 0, 0, 0], atol=1e-4)
        metrics = production.wrist_error_metrics("Swing")
        self.assertEqual(
            set(metrics),
            {
                "Swing: Peak Wrist Error",
                "Swing: RMS Wrist Error",
                "Swing: Settling Time",
                "Swing: Steady-State Wrist Error",
            },
        )
        self.assertLess(metrics["Swing: Peak Wrist Error"], 1e-3)

    def test_refusals_name_the_path_and_the_place(self):
        """Test the messages for a path too fast, past a limit, and in the table."""
        with self.assertRaisesRegex(
            ValueError, r"this swing: .*rad/s, above its limit.*0\.5 along it.*slower"
        ):
            JointSwing(duration=0.1)
        with self.assertRaisesRegex(ValueError, "position limit.*1 along it. Swing le"):
            JointSwing(joint=2, swing=1.7, duration=10.0)
        with self.assertRaisesRegex(ValueError, "would touch.*along it. Swing less"):
            JointSwing(joint=1, swing=1.5, duration=10.0)

    def test_hooks_must_be_provided(self):
        """Test that a subclass without its hooks fails clearly."""

        class NoPath(WristPathTrackingProduction):
            pass

        for hook in ["path_marks", "make_reference"]:
            with self.assertRaisesRegex(NotImplementedError, f"NoPath.*{hook}"):
                getattr(NoPath(), hook)()


if __name__ == "__main__":
    unittest.main()
