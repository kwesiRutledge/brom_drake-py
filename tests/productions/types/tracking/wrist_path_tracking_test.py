"""
Description
-----------
Tests WristPathTrackingProduction and PathReference with a path that is not a circle:
one joint swinging from rest to rest. (CircleCalibration1's tests cover the rest.)
"""

import re
import unittest
from unittest import mock

import numpy as np
from pydrake.all import PiecewisePolynomial, Simulator

from brom_drake.productions.tracking import (
    CIRCLE_ARMS,
    CircleCalibration1,
    CirclePlane,
    CornerPlane,
    CornerTracking1,
)
from brom_drake.productions.types.tracking import (
    PathReference,
    WristPathTrackingProduction,
)
from brom_drake.productions.types.base.scenario import ScenarioError
from brom_drake.productions.types.tracking.wrist_path_tracking import (
    ARM_IDS,
    PATH_PLANES,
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

    arms = CIRCLE_ARMS
    default_arm = "trossen_widowx_ai"
    path_noun = "swing"
    path_advice = "Swing less."

    def __init__(self, joint=0, swing=0.4, duration=2.0, **kwargs):
        super().__init__(meshcat_port_number=None, **kwargs)
        self.joint, self.swing, self.duration = joint, swing, duration
        self.set_up()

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

    def test_closed_path_may_start_anywhere(self):
        """Test wrapping when the parameter does not start at 0."""
        joints = PiecewisePolynomial.CubicWithContinuousSecondDerivatives(
            [1.0, 1.5, 2.0], np.array([[0.0, 1.0, 0.0]]), periodic_end_condition=True
        )
        reference = PathReference(joints, lambda t: (1.0 + t, 1.0, 0.0), 2.0, period=1)
        for t in [0.0, 0.25, 0.9, 1.25, 1.9]:
            np.testing.assert_allclose(
                reference.evaluate(t)[0], joints.value(1.0 + t % 1.0).ravel()
            )

        self.assertAlmostEqual(reference.place(1.25), 1.25)  # the second lap

    def test_period_must_match_the_path(self):
        """Test the error for a period that is not the path's length."""
        joints = JointSwing().reference.joints_over_path
        with self.assertRaisesRegex(ValueError, "must be the length"):
            PathReference(joints, lambda t: (t, 1.0, 0.0), 2.0, period=0.5)


class SharedParametersTest(unittest.TestCase):
    """The parameters that the parent class defines for every production."""

    SHARED = ["arm", "path_plane", "start_configuration", "start_offset", "time_step"]

    def test_every_production_has_them(self):
        """Test that they mean the same everywhere, but for each one's arms."""
        parent = WristPathTrackingProduction.Scenario.schema()["fields"]
        self.assertEqual([field["name"] for field in parent], self.SHARED)
        productions = [
            production
            for production in WristPathTrackingProduction.__subclasses__()
            if production.__module__.startswith("brom_drake.")
        ]
        self.assertLessEqual({CircleCalibration1, CornerTracking1}, set(productions))
        for production in productions:
            with self.subTest(production=production.__name__):
                self.assertIs(production.__bases__[0], WristPathTrackingProduction)
                fields = {
                    field["name"]: field
                    for field in production.Scenario.schema()["fields"]
                }
                for field in parent[1:]:
                    self.assertEqual(fields[field["name"]], field)
                self.assertEqual(set(fields["arm"]["choices"]), set(production.arms))
                self.assertLessEqual(set(production.arms), set(ARM_IDS))
                self.assertEqual(fields["arm"]["default"], production.default_arm)
                self.assertEqual(fields["arm"]["subject"], "robot")
                # The subclass's own scenario does not define them again
                own = production.Scenario.__annotations__
                self.assertEqual(set(own) & set(self.SHARED), {"arm"})
                self.assertLessEqual(
                    set(self.SHARED), set(production.accepted_arguments())
                )

    def test_planes_are_the_same_for_every_path(self):
        self.assertEqual({plane.value for plane in CirclePlane}, set(PATH_PLANES))
        self.assertEqual({plane.value for plane in CornerPlane}, set(PATH_PLANES))

    def test_they_reach_the_station(self):
        production = CornerTracking1(
            arm="ufactory_uf850",
            path_plane="horizontal",
            start_offset=0.1,
            time_step=2e-3,
            meshcat_port_number=None,
        )
        self.assertEqual(production.path_plane, "horizontal")
        self.assertIs(production.path.plane, CornerPlane.kHorizontal)
        self.assertEqual(production.plant.time_step(), 2e-3)
        np.testing.assert_allclose(
            production.start_configuration, production.path_start + 0.1
        )

    def test_bad_values(self):
        for kwargs, message in [
            (dict(arm="trossen_widowx_ai"), "CornerTracking1 has no arm.*uf850"),
            (dict(path_plane="diagonal"), "Unknown path_plane.*vertical"),
        ]:
            with self.subTest(**kwargs), self.assertRaisesRegex(ValueError, message):
                CornerTracking1(meshcat_port_number=None, **kwargs)
        for production in [CircleCalibration1, CornerTracking1]:
            with self.assertRaisesRegex(ScenarioError, "not both"):
                production.Scenario.validate(
                    {"start_configuration": [0.0] * 6, "start_offset": 0.1}
                )
            with self.assertRaisesRegex(ValueError, "needs 6 joint positions"):
                production(start_configuration=[0.0] * 7, meshcat_port_number=None)

    def test_a_subclass_without_arms(self):
        class NoArms(WristPathTrackingProduction):
            pass

        with self.assertRaisesRegex(TypeError, "NoArms must set arms, and default_arm"):
            NoArms()
        with self.assertRaisesRegex(TypeError, "NoArms must set arms, and default_arm"):
            NoArms.suggested_simulation_settings()

    def test_suggested_time_step_is_the_arms(self):
        for production, scenario, name in [
            (CircleCalibration1, None, "the Trossen WidowX AI"),
            (CircleCalibration1, {"arm": "ufactory_uf850"}, "the UFACTORY 850"),
            (CornerTracking1, {}, "the UFACTORY 850"),
        ]:
            setting = production.suggested_simulation_settings(scenario)["time_step"]
            self.assertEqual(setting.reason, f"suggested for {name}")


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
        monitor = production.wrist_error_monitor
        distances = np.linalg.norm(
            np.subtract(monitor.measured_positions, monitor.desired_positions), axis=1
        )
        np.testing.assert_allclose(distances, monitor.errors)
        self.assertEqual(len(monitor.times), len(monitor.errors))
        # Which list is which: at the end, the measured one is where the arm is
        root = simulator.get_context()
        wrist = plant.GetFrameByName("link_6", production.arm)
        np.testing.assert_allclose(
            monitor.measured_positions[-1],
            wrist.CalcPoseInWorld(plant.GetMyContextFromRoot(root)).translation(),
            atol=1e-9,
        )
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

        # A new run starts from empty lists
        simulator.Initialize()
        for records in [
            monitor.times,
            monitor.errors,
            monitor.measured_positions,
            monitor.desired_positions,
        ]:
            self.assertEqual(len(records), 1)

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

    def test_dwell_does_not_change_the_motion(self):
        """Test a longer settle_time: it lengthens the run, not the reference."""
        production = JointSwing()
        production.settle_time = 3.0
        self.assertAlmostEqual(production.simulation_duration, 5.0)
        self.assertAlmostEqual(production.reference.duration, 2.0)

        # The steady state is the end of the motion, not the dwell after it
        times = np.linspace(0.0, 5.0, 501)
        errors = np.where(times <= 1.4, 5e-3, np.where(times <= 2.0, 2e-3, 9e-3))
        with mock.patch.object(production, "wrist_error_monitor") as monitor:
            monitor.times, monitor.errors = list(times), list(errors)
            metrics = production.wrist_error_metrics("Swing")
        self.assertAlmostEqual(metrics["Swing: Steady-State Wrist Error"], 2e-3)
        self.assertAlmostEqual(metrics["Swing: Peak Wrist Error"], 9e-3)
        self.assertAlmostEqual(metrics["Swing: Settling Time"], 5.0)

    def test_speed_advice_is_enough(self):
        """Test that following the advice once is enough."""
        with self.assertRaises(ValueError) as caught:
            JointSwing(duration=0.15)
        slower = float(re.search(r"([\d.]+) times slower", str(caught.exception))[1])
        JointSwing(duration=0.15 * slower)

    def test_hooks_must_be_provided(self):
        """Test that a subclass without its hooks fails clearly."""

        class NoPath(WristPathTrackingProduction):
            arms = CIRCLE_ARMS
            default_arm = "ufactory_uf850"

        for hook in ["path_marks", "make_reference"]:
            with self.assertRaisesRegex(NotImplementedError, f"NoPath.*{hook}"):
                getattr(NoPath(), hook)()
        with self.assertRaisesRegex(RuntimeError, "NoPath must call set_up"):
            NoPath().easy_cast_and_build()


if __name__ == "__main__":
    unittest.main()
