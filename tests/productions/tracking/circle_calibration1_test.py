"""
Description
-----------
Tests CircleCalibration1: the circle and its timing, the scenario, and the
defaults the plan asks to check: at the smallest, default and largest radius
(in both planes), each arm reaches the whole circle within its joint position,
speed and torque limits, clear of the table and of itself. Then it follows the
circle with the default and ideal trackers.
"""

import importlib.util
import re
import copy
from dataclasses import dataclass
import inspect
import pickle
import unittest
from unittest import mock

import numpy as np
from pydrake.all import MultibodyForces, Simulator

from brom_drake.all import CircleCalibration1, IdealTracker
from brom_drake.metrics import robot_geometry_ids, robot_model_instances
from brom_drake.productions.types.base.scenario import ChoiceParam, param
from brom_drake.productions.catalog import get_production_info
from brom_drake.productions.tracking import (
    CIRCLE_ARMS,
    CircleArm,
    CirclePlane,
    CircleSpec,
)
from brom_drake.stations.classical.uf850 import drake_simulates_joint_friction

RADII = (0.02, 0.10, 0.15)  # the smallest, default and largest radius
PLANES = ("horizontal", "vertical")


def sample_reference(production: CircleCalibration1, samples: int = 600):
    """The reference's joint positions, velocities and accelerations over time."""
    times = np.linspace(0.0, production.circle.duration, samples)
    q, v, a = zip(*(production.reference.evaluate(t) for t in times))
    return times, np.array(q), np.array(v), np.array(a)


class CircleSpecTest(unittest.TestCase):
    def test_angle_starts_and_ends_at_rest(self):
        """Test that the angle ramps smoothly from rest, to speed, to rest."""
        circle = CircleSpec(center=np.zeros(3), radius=0.1, period=10.0, laps=1.0)
        start, end = circle.angle(0.0), circle.angle(circle.duration)
        np.testing.assert_allclose(start, [0, 0, 0], atol=1e-12)
        np.testing.assert_allclose(end, [2 * np.pi, 0, 0], atol=1e-12)
        middle = circle.angle(circle.duration / 2)
        self.assertAlmostEqual(middle[1], 2 * np.pi / 10.0)  # full speed

        # The angle's derivatives match finite differences
        times = np.linspace(0, circle.duration, 4001)
        angles = np.array([circle.angle(t) for t in times])
        dt = times[1] - times[0]
        np.testing.assert_allclose(
            np.gradient(angles[:, 0], dt)[2:-2], angles[2:-2, 1], atol=1e-4
        )
        np.testing.assert_allclose(
            np.gradient(angles[:, 1], dt)[2:-2], angles[2:-2, 2], atol=2e-3
        )  # (the jerk jumps where a ramp ends, which costs finite differences a little)

    def test_points_lie_on_the_circle(self):
        """Test the circle's points in both planes."""
        for plane in CirclePlane:
            circle = CircleSpec(center=np.array([0.3, 0, 0.2]), radius=0.1, plane=plane)
            e1, e2, tool = plane.axes
            for angle in np.linspace(0, 2 * np.pi, 9):
                offset = circle.point(angle) - circle.center
                self.assertAlmostEqual(np.linalg.norm(offset), 0.1)
                self.assertAlmostEqual(offset @ np.cross(e1, e2), 0.0)

    def test_too_short_for_its_ramps(self):
        """Test that a circle shorter than its ramps is refused."""
        circle = CircleSpec(np.zeros(3), 0.1, period=1.0, laps=0.05, ramp_time=1.0)
        with self.assertRaises(ValueError):
            circle.duration


class CircleDefaultsTest(unittest.TestCase):
    """The checks the plan asks for, at three radii in both planes."""

    def check_circle(self, arm: str, radius: float, plane: str):
        production = CircleCalibration1(
            arm=arm,
            meshcat_port_number=None,
            circle_radius=radius,
            path_plane=plane,
            circle_period=5.0,  # the fastest
        )
        plant = production.station.controller_plant
        _, q, v, a = sample_reference(production)

        # Within the joint position limits
        lo, hi = plant.GetPositionLowerLimits(), plant.GetPositionUpperLimits()
        self.assertTrue(np.all(q >= lo) and np.all(q <= hi))

        # Within the joint speed limits
        self.assertLessEqual(np.max(np.abs(v) / plant.GetVelocityUpperLimits()), 1.0)

        # Within the torque limits (inverse dynamics of the reference)
        effort = np.array(
            [
                plant.get_joint_actuator(index).effort_limit()
                for index in plant.GetJointActuatorIndices(
                    production.station.controller_arm
                )
            ]
        )
        context = plant.CreateDefaultContext()
        for qk, vk, ak in zip(q, v, a):
            plant.SetPositions(context, qk)
            plant.SetVelocities(context, vk)
            forces = MultibodyForces(plant)
            plant.CalcForceElementsContribution(context, forces)
            torque = plant.CalcInverseDynamics(context, ak, forces)
            self.assertLessEqual(np.max(np.abs(torque) / effort), 1.0)

        # Clear of the table and of itself, all the way around
        station_context = production.station.CreateDefaultContext()
        sim_plant = production.plant
        plant_context = sim_plant.GetMyMutableContextFromRoot(station_context)
        robot = robot_geometry_ids(
            sim_plant, robot_model_instances(sim_plant, production.arm)
        )
        for angle in np.linspace(0, 2 * np.pi, 73):
            sim_plant.SetPositions(
                plant_context,
                production.arm,
                production.joints_over_angle.value(angle).ravel(),
            )
            query = sim_plant.get_geometry_query_input_port().Eval(plant_context)
            for pair in query.ComputeSignedDistancePairwiseClosestPoints(0.05):
                with self.subTest(arm=arm, radius=radius, plane=plane, angle=angle):
                    self.assertGreater(pair.distance, 0.0)

        # The wrist is on the circle
        wrist = plant.GetFrameByName(production.arm_info.wrist_frame_name)
        for angle in np.linspace(0, 2 * np.pi, 13):
            plant.SetPositions(
                context, production.joints_over_angle.value(angle).ravel()
            )
            position = plant.CalcPointsPositions(
                context, wrist, np.zeros(3), plant.world_frame()
            ).ravel()
            np.testing.assert_allclose(
                position, production.circle.point(angle), atol=2e-3
            )

    def test_every_radius_in_both_planes(self):
        for arm in CIRCLE_ARMS:
            for plane in PLANES:
                for radius in RADII:
                    with self.subTest(arm=arm, radius=radius, plane=plane):
                        self.check_circle(arm, radius, plane)

    def test_circle_that_self_collides_is_refused(self):
        """Test that a circle that brings link_3 and link_5 together is refused."""
        with self.assertRaises(ValueError) as caught:
            CircleCalibration1(
                meshcat_port_number=None,
                circle_center=[0.28, 0.15, 0.25],
                path_plane="horizontal",
            )
        self.assertIn("link_3", str(caught.exception))

    def test_unreachable_circle_is_refused(self):
        """Test that a circle the arm cannot reach raises a clear error."""
        with self.assertRaises(ValueError):
            CircleCalibration1(
                meshcat_port_number=None,
                circle_center=[0.45, 0.25, 0.45],
                path_plane="horizontal",
            )

    def test_uf850_refuses_what_it_cannot_follow(self):
        """Test the UF850's refusals: out of reach, and too fast for a joint."""
        with self.assertRaisesRegex(ValueError, "Could not reach"):
            CircleCalibration1(
                arm="ufactory_uf850",
                meshcat_port_number=None,
                circle_center=[0.6, 0.25, 0.6],
                circle_radius=0.15,
                path_plane="horizontal",
            )
        near_a_singularity = dict(
            arm="ufactory_uf850",
            meshcat_port_number=None,
            circle_center=[0.25, 0.0, 0.55],
            circle_radius=0.15,
        )
        with self.assertRaisesRegex(
            ValueError, r"rad/s, above its limit of 3\.14.*at least 10\.\d s"
        ):
            CircleCalibration1(circle_period=5.0, **near_a_singularity)
        CircleCalibration1(circle_period=20.0, **near_a_singularity)  # slow enough

    def test_speed_advice_is_enough(self):
        """Test that the lap time in the message is accepted, and not much too long."""
        circle = dict(
            arm="ufactory_uf850",
            meshcat_port_number=None,
            circle_center=[0.2, -0.15, 0.6],
            circle_radius=0.15,
        )
        with self.assertRaises(ValueError) as caught:
            CircleCalibration1(circle_period=5.0, **circle)
        advised = float(re.search(r"at least ([\d.]+) s", str(caught.exception))[1])
        CircleCalibration1(circle_period=advised, **circle)
        with self.assertRaises(ValueError):
            CircleCalibration1(circle_period=0.95 * advised, **circle)

    def test_path_past_a_joint_limit(self):
        """Test a circle whose spline swings 0.0075 rad past a joint's limit."""
        production = CircleCalibration1(  # accepted: within the tolerance
            meshcat_port_number=None,
            circle_center=[0.15, -0.25, 0.10],
            circle_radius=0.02,
        )
        with self.assertRaisesRegex(ValueError, "position limit by 0.00[78] rad"):
            production.check_joint_limits(position_tolerance=1e-3)

    def test_center_range_depends_on_the_arm(self):
        """Test that the scenario checks the center against the chosen arm."""
        scenario = CircleCalibration1.Scenario
        far = [0.55, 0.0, 0.5]
        scenario.validate({"arm": "ufactory_uf850", "circle_center": far})
        with self.assertRaisesRegex(ValueError, "Trossen WidowX AI"):
            scenario.validate({"circle_center": far})
        for arm in CIRCLE_ARMS.values():
            low, high = arm.center_range
            for center in arm.default_centers.values():
                self.assertTrue(np.all(np.less_equal(low, center)))
                self.assertTrue(np.all(np.less_equal(center, high)))
        # The scenario's own range is wide enough for every arm's
        for arm_id, arm in CIRCLE_ARMS.items():
            for corner in arm.center_range:
                scenario.validate({"arm": arm_id, "circle_center": list(corner)})

    def test_arm_without_a_center_range(self):
        """Test that an arm described as in brom_drake 1.3.5 still works."""
        old = CIRCLE_ARMS["trossen_widowx_ai"]
        arm = CircleArm(
            old.make_station,
            old.wrist_frame_name,
            old.tool_axis_in_wrist,
            old.default_centers,
            old.default_radius,
            old.q_seed,
            "an arm",
            2e-3,
        )
        self.assertEqual((arm.name, arm.time_step), ("an arm", 2e-3))
        with mock.patch.dict(CIRCLE_ARMS, {"trossen_widowx_ai": arm}):
            CircleCalibration1.Scenario.validate({"circle_center": [0.55, 0.0, 0.5]})


class CircleCalibration1Test(unittest.TestCase):
    def run_production(self, tracker_name: str, **kwargs):
        production = CircleCalibration1(meshcat_port_number=None, **kwargs)
        tracker = None
        if tracker_name == "ideal":
            tracker = IdealTracker(production.plant, production.arm)
        diagram, context = production.easy_cast_and_build(tracker)
        simulator = Simulator(diagram, context)
        simulator.Initialize()
        simulator.AdvanceTo(production.simulation_duration)
        return production, production.metrics()

    def test_default_tracker_follows_the_circle(self):
        """Test the default tracker's run and its metrics, in both planes."""
        for plane in PLANES:
            with self.subTest(plane=plane):
                _, metrics = self.run_production("default", path_plane=plane)
                peak = metrics["Circle: Peak Wrist Error"]
                self.assertLess(peak, 1e-3)
                self.assertLessEqual(metrics["Circle: RMS Wrist Error"], peak)
                self.assertLess(metrics["Execution: Peak Torque / Effort Limit"], 1.0)
                self.assertGreater(metrics["Execution: Actual Clearance"], 0.0)
                self.assertEqual(metrics["Execution: Time in Collision"], 0.0)

    def test_uf850_follows_both_circles_without_contact(self):
        """Test the UF850: millimeters of error (its joints have friction), no contact."""
        for plane in PLANES:
            with self.subTest(plane=plane):
                _, metrics = self.run_production(
                    "default", arm="ufactory_uf850", path_plane=plane
                )
                peak = metrics["Circle: Peak Wrist Error"]
                self.assertLess(peak, 0.012)
                if drake_simulates_joint_friction():
                    self.assertGreater(peak, 0.003)
                self.assertLess(metrics["Execution: Peak Torque / Effort Limit"], 0.5)
                self.assertEqual(metrics["Execution: Time in Collision"], 0.0)

    def test_uf850_ideal_tracker_is_nearly_exact(self):
        """Test the ideal tracker on an arm with friction.

        Friction acts during the one step after each correction, which leaves about
        0.008 mm.
        """
        _, metrics = self.run_production("ideal", arm="ufactory_uf850")
        self.assertLess(metrics["Circle: Peak Wrist Error"], 5e-5)

    def test_ideal_tracker_is_bound_and_exact(self):
        """Test that the ideal tracker is bound by the production and has no error."""
        _, metrics = self.run_production("ideal")
        self.assertLess(metrics["Circle: Peak Wrist Error"], 1e-6)

    @unittest.skipUnless(
        importlib.util.find_spec("brom_robust_tracking_ideas"),
        "brom-robust-tracking-ideas is not installed",
    )
    def test_armour_follows_the_circle(self):
        """Test the ARMOUR tracker, if its package is installed."""
        from brom_robust_tracking_ideas.armour.performer import create_performer

        production = CircleCalibration1(meshcat_port_number=None)
        tracker = create_performer(
            production.station.controller_plant, production.station.controller_arm
        )
        diagram, context = production.easy_cast_and_build(tracker)
        simulator = Simulator(diagram, context)
        simulator.AdvanceTo(production.simulation_duration)
        self.assertLess(production.metrics()["Circle: Peak Wrist Error"], 1e-3)

    def test_default_circle_is_upright(self):
        """Test that the default circle is the upright one, at its own centre."""
        production = CircleCalibration1(meshcat_port_number=None)
        self.assertIs(production.circle.plane, CirclePlane.kVertical)
        np.testing.assert_allclose(production.circle.center, [0.35, 0.0, 0.30])
        self.assertAlmostEqual(production.circle.radius, 0.10)
        defaults = {
            field["name"]: field["default"]
            for field in CircleCalibration1.Scenario.schema()["fields"]
        }
        self.assertEqual(defaults["path_plane"], "vertical")

    def test_start_offset_settles_then_tracks(self):
        """Test a start 0.2 rad off on every joint: a big error, closed quickly."""
        production = CircleCalibration1(meshcat_port_number=None, start_offset=0.2)
        np.testing.assert_allclose(
            production.start_configuration, production.circle_start + 0.2
        )
        diagram, context = production.easy_cast_and_build()
        simulator = Simulator(diagram, context)
        simulator.AdvanceTo(production.simulation_duration)
        metrics = production.metrics()
        self.assertGreater(metrics["Circle: Peak Wrist Error"], 0.05)  # the offset
        self.assertGreater(metrics["Circle: Settling Time"], 0.0)
        self.assertLess(metrics["Circle: Settling Time"], 2.0)
        self.assertLess(metrics["Circle: Steady-State Wrist Error"], 1e-3)

    def test_start_on_the_circle_has_nothing_to_settle(self):
        """Test that the default start needs no settling."""
        production, metrics = self.run_production("default")
        np.testing.assert_allclose(
            production.start_configuration, production.circle_start
        )
        self.assertEqual(metrics["Circle: Settling Time"], 0.0)

    def test_start_configuration(self):
        """Test an explicit start, and the errors for bad ones."""
        start = np.array([0.0, 1.2, 0.9, 0.3, 0.2, 0.0])
        production = CircleCalibration1(
            meshcat_port_number=None, start_configuration=start
        )
        np.testing.assert_allclose(production.start_configuration, start)
        context = production.plant.CreateDefaultContext()
        np.testing.assert_allclose(
            production.plant.GetPositions(context, production.arm), start
        )
        with self.assertRaises(ValueError):  # both ways of choosing a start
            CircleCalibration1(
                meshcat_port_number=None, start_configuration=start, start_offset=0.1
            )
        with self.assertRaises(ValueError):  # the wrong number of joints
            CircleCalibration1(meshcat_port_number=None, start_configuration=[0.0] * 7)

    def test_start_that_touches_the_table_is_refused(self):
        """Test that a start with link_3 in the table is refused, naming it."""
        with self.assertRaises(ValueError) as caught:
            CircleCalibration1(
                meshcat_port_number=None,
                start_configuration=[0.0, 2.5, 0.3, 0.0, 0.0, 0.0],
            )
        self.assertIn("link_3", str(caught.exception))
        self.assertIn("at the start", str(caught.exception))

    def test_scenario_and_catalog(self):
        """Test the scenario's fields and the catalog entry."""
        names = [f.name for f, _ in CircleCalibration1.Scenario.param_fields()]
        self.assertEqual(
            names,
            [
                "arm",
                "path_plane",
                "start_configuration",
                "start_offset",
                "time_step",
                "circle_center",
                "circle_radius",
                "circle_period",
                "laps",
            ],
        )
        for name in names:
            self.assertIn(name, CircleCalibration1.accepted_arguments())
        info = get_production_info("CircleCalibration1")
        self.assertEqual(info.role_names, ["JointTrajectoryTracker"])
        self.assertEqual(info.task.value, "trajectory_tracking")


class ReleasedNamesTest(unittest.TestCase):
    """The public names of brom_drake 1.3.5 that have moved or changed since."""

    def test_circle_plane_still_works(self):
        """Test path_plane's old name, as an argument and in a scenario."""
        Scenario = CircleCalibration1.Scenario
        for kwargs in [
            dict(circle_plane="horizontal"),
            dict(circle_plane=CirclePlane.kHorizontal),
            dict(path_plane="horizontal"),
            dict(path_plane="horizontal", circle_plane="horizontal"),
            dict(path_plane="horizontal", circle_plane="vertical"),
            Scenario.constructor_kwargs({"circle_plane": "horizontal"}),
        ]:
            with self.subTest(**kwargs):
                production = CircleCalibration1(meshcat_port_number=None, **kwargs)
                self.assertIs(production.circle.plane, CirclePlane.kHorizontal)
        # By position, as in 1.3.5: arm, center, radius, plane, period, laps, start,
        # offset, time step, port
        production = CircleCalibration1(
            "ufactory_uf850", None, 0.08, "horizontal", 12.0, 2.0, None, 0.1, 2e-3, None
        )
        self.assertIs(production.circle.plane, CirclePlane.kHorizontal)
        self.assertEqual(production.circle.period, 12.0)
        self.assertEqual(production.plant.time_step(), 2e-3)

        self.assertEqual(
            Scenario.validate({"circle_plane": "horizontal"}),
            {"path_plane": "horizontal"},
        )
        # The new name counts, even with the default's value
        with self.assertWarnsRegex(UserWarning, 'circle_plane "horizontal" is ignored'):
            production = CircleCalibration1(
                path_plane="vertical",
                circle_plane="horizontal",
                meshcat_port_number=None,
            )
        self.assertIs(production.circle.plane, CirclePlane.kVertical)
        # A copy of the default is still the default
        default = inspect.signature(CircleCalibration1).parameters["path_plane"].default
        for copied in [copy.deepcopy(default), pickle.loads(pickle.dumps(default))]:
            production = CircleCalibration1(
                path_plane=copied, circle_plane="horizontal", meshcat_port_number=None
            )
            self.assertIs(production.circle.plane, CirclePlane.kHorizontal)
        with self.assertRaisesRegex(ValueError, "path_plane is given more than once"):
            Scenario.validate({"circle_plane": "vertical", "path_plane": "vertical"})

    def test_subclasses_written_for_1_3_5(self):
        """Test subclasses that use circle_plane in their own way."""

        class Flat(CircleCalibration1):
            def __init__(self, circle_plane="horizontal", **kwargs):
                super().__init__(circle_plane=circle_plane, **kwargs)

            @dataclass
            class Scenario(CircleCalibration1.Scenario):
                circle_plane: str = param(
                    ChoiceParam({"horizontal": "horizontal"}), "horizontal"
                )

        production = Flat(meshcat_port_number=None)
        self.assertIs(production.circle.plane, CirclePlane.kHorizontal)
        production = Flat(path_plane="vertical", meshcat_port_number=None)
        self.assertIs(production.circle.plane, CirclePlane.kVertical)
        # It has one plane field, its own
        fields = [f.name for f, _ in Flat.Scenario.param_fields()]
        self.assertIn("circle_plane", fields)
        self.assertNotIn("path_plane", fields)
        kwargs = Flat.Scenario.constructor_kwargs(
            Flat.Scenario.values_with_defaults({})
        )
        production = Flat(meshcat_port_number=None, **kwargs)
        self.assertIs(production.circle.plane, CirclePlane.kHorizontal)
        given = {"circle_plane": "horizontal"}
        self.assertEqual(Flat.Scenario.validate(given), given)
        with self.assertRaisesRegex(ValueError, "circle_plane"):
            Flat.Scenario.validate({"circle_plane": "vertical"})

    def test_a_subclass_with_its_own_arms(self):
        class Mine(CircleCalibration1):
            arms = {"mine": CIRCLE_ARMS["ufactory_uf850"]}
            default_arm = "mine"

            def __init__(self, arm="mine", **kwargs):
                super().__init__(arm=arm, **kwargs)

            @dataclass
            class Scenario(CircleCalibration1.Scenario):
                arm: str = param(ChoiceParam({"mine": "mine"}), "mine")

        self.assertEqual(Mine.Scenario.validate({"laps": 2.0}), {"laps": 2.0})
        self.assertEqual(Mine(meshcat_port_number=None).arm_id, "mine")

    def test_names_in_the_module(self):
        """Test the names that can still be imported from circle_calibration1."""
        from brom_drake.productions.tracking import circle_calibration1 as module
        from brom_drake.productions.types.tracking import wrist_path_tracking as moved

        for name in [
            "SETTLING_TOLERANCE",
            "TABLE_COLOR",
            "TABLE_SIZE",
            "WristErrorMonitor",
        ]:
            self.assertIs(getattr(module, name), getattr(moved, name))
        self.assertIn("Circle: Peak Wrist Error", module.CIRCLE_METRIC_DEFINITIONS)

    def test_names_on_the_production(self):
        """Test the attributes, and that overridden methods are still called."""
        calls = []

        class Traced(CircleCalibration1):
            def check_circle_is_clear(self):  # 1.3.5 called it with no arguments
                calls.append("clear")
                super().check_circle_is_clear()

            def add_table_and_circle_marks(self):
                calls.append("marks")
                super().add_table_and_circle_marks()

        production = Traced(meshcat_port_number=None)
        self.assertEqual(calls, ["marks", "clear"])
        reference = production.reference
        np.testing.assert_allclose(
            production.circle_start, production.joints_over_angle.value(0.0).ravel()
        )
        self.assertIs(reference.q_of_angle, production.joints_over_angle)
        _, v, _ = reference.evaluate(production.circle.duration / 2)
        rate = reference.dq_of_angle.value(np.pi).ravel()
        np.testing.assert_allclose(v, rate * production.circle.angular_speed, atol=1e-9)
        self.assertEqual(reference.ddq_of_angle.rows(), 6)


if __name__ == "__main__":
    unittest.main()
