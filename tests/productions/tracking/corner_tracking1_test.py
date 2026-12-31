"""
Description
-----------
Tests CornerTracking1: the rounded rectangle and its timing, how deviations from it are
measured, the inverse kinematics, the metrics on known motions, and whole runs, whose
errors should be near zero without friction or a payload and grow with speed and payload.
"""

import tempfile
import unittest
import warnings
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from pydrake.all import RigidTransform, Simulator

from brom_drake.all import (
    CircleCalibration1,
    CornerTracking1,
    IdealTracker,
    InverseServoShaper,
    JointTrajectoryTable,
    PositionCommandTracker,
)
from brom_drake.productions.catalog import get_production_info
from brom_drake.productions.tracking import (
    CORNER_TRACKING1_METRICS,
    CornerIKError,
    CornerPathSpec,
    CornerPlane,
    measure_deviation,
    nearest_on_polyline,
    solve_corner_ik,
)
from brom_drake.stations.classical.uf850 import drake_simulates_joint_friction

PLANES = ("vertical", "horizontal")
needs_friction = unittest.skipUnless(
    drake_simulates_joint_friction(), "needs a Drake with joint friction (1.60+)"
)


def run(tracker=None, **kwargs):
    """Builds and simulates the production; returns it and its metrics."""
    production = CornerTracking1(meshcat_port_number=None, **kwargs)
    if tracker == "ideal":
        tracker = IdealTracker(production.plant, production.arm)
    diagram, context = production.easy_cast_and_build(tracker)
    simulator = Simulator(diagram, context)
    simulator.AdvanceTo(production.simulation_duration)
    return production, production.metrics()


class CornerPathSpecTest(unittest.TestCase):
    def setUp(self):
        self.path = CornerPathSpec(center=np.array([0.45, 0.0, 0.45]))

    def sample(self, n=20001):
        distances = np.linspace(0.0, self.path.length, n)
        xy, heading = zip(*(self.path.in_plane(s) for s in distances))
        return distances, np.array(xy), np.array(heading)

    def test_shape(self):
        """Test the size, that the lap closes, and the parameter being a distance."""
        distances, xy, heading = self.sample()
        np.testing.assert_allclose(np.min(xy, axis=0), [-0.15, -0.10], atol=1e-6)
        np.testing.assert_allclose(np.max(xy, axis=0), [0.15, 0.10], atol=1e-6)
        np.testing.assert_allclose(xy[0], [0.0, -0.10], atol=1e-12)
        np.testing.assert_allclose(xy[-1], xy[0], atol=1e-6)
        self.assertAlmostEqual(heading[-1], 2 * np.pi)
        speeds = np.linalg.norm(np.diff(xy, axis=0), axis=1) / distances[1]
        np.testing.assert_allclose(speeds, 1.0, atol=1e-3)

    def test_curvature_is_continuous_and_peaks_at_the_corner_radius(self):
        """Test the corners' blends: no jump in curvature, tightest at 2 cm."""
        distances, _, heading = self.sample()
        curvature = np.gradient(heading, distances[1])
        self.assertAlmostEqual(np.max(curvature), 1 / 0.02, delta=0.05)
        self.assertGreater(np.min(curvature), -1e-6)
        self.assertLess(np.max(np.abs(np.diff(curvature))), 0.5)  # of a peak of 50
        for start, end in self.path.corners:
            inside = (distances > start) & (distances < end)
            self.assertTrue(np.all(curvature[inside][5:-5] > 0))
        self.assertAlmostEqual(self.path.corners[0, 0], 0.15 - 0.02852, places=4)

    def test_planes(self):
        """Test where the path is drawn, and the wrist's orientation, in each plane."""
        x, y, z = np.eye(3)
        for plane, width, height, tool in [
            (CornerPlane.kVertical, y, z, x),
            (CornerPlane.kHorizontal, x, y, -z),
        ]:
            path = CornerPathSpec(center=np.array([0.4, 0.1, 0.3]), plane=plane)
            np.testing.assert_allclose(path.point(0.0) - path.center, -0.1 * height)
            quarter = path.point(path.length / 4) - path.center  # on the right side
            self.assertAlmostEqual(quarter @ width, 0.15)
            np.testing.assert_allclose(plane.R_BaseWrist.col(2), tool, atol=1e-12)

    def test_timing(self):
        """Test the ramps, the constant speed between them, and the derivatives."""
        path, T = self.path, self.path.duration
        np.testing.assert_allclose(path.distance(0.0), 0.0, atol=1e-12)
        for t in [T, T + 1.0]:
            np.testing.assert_allclose(path.distance(t), [path.length, 0, 0])
        np.testing.assert_allclose(path.distance(T / 2)[1:], [0.25, 0.0])
        times = np.linspace(0.0, T, 40001)
        s, v, a = np.array([path.distance(t) for t in times]).T
        np.testing.assert_allclose(np.gradient(s, times)[1:-1], v[1:-1], atol=1e-6)
        np.testing.assert_allclose(np.gradient(v, times)[1:-1], a[1:-1], atol=2e-3)

    def test_impossible_paths_are_refused(self):
        """Test corners that do not fit, a path shorter than its ramps, and signs."""
        center = np.zeros(3)
        with self.assertRaisesRegex(ValueError, "corner_radius 0.08 m is too large"):
            CornerPathSpec(center, corner_radius=0.08)
        with self.assertRaisesRegex(ValueError, "too short for its ramps"):
            CornerPathSpec(center, speed=1.0, ramp_time=2.0)
        with self.assertRaisesRegex(ValueError, "speed must be positive"):
            CornerPathSpec(center, speed=0.0)


class MeasureDeviationTest(unittest.TestCase):
    def test_points_on_the_path(self):
        """Test points of the path itself, in both planes."""
        for plane in CornerPlane:
            path = CornerPathSpec(center=np.array([0.4, 0.1, 0.3]), plane=plane)
            distances = np.linspace(0.01, path.length - 0.01, 97)
            deviation = measure_deviation(path, [path.point(s) for s in distances])
            np.testing.assert_allclose(deviation.from_path, 0.0, atol=3e-6)
            np.testing.assert_allclose(deviation.distances, distances, atol=1e-5)

    def test_known_offsets(self):
        """Test points outside, inside and off the plane, by known amounts."""
        for plane in CornerPlane:
            path = CornerPathSpec(center=np.array([0.4, 0.1, 0.3]), plane=plane)
            width, height, normal = plane.R_BasePath.matrix().T
            bottom = path.center - 0.1 * height
            deviation = measure_deviation(
                path,
                [
                    bottom - 0.003 * height,
                    bottom + 0.004 * height,
                    bottom + 0.005 * normal,
                    bottom - 0.003 * height + 0.004 * normal,
                    path.center + 0.152 * width,
                ],
            )
            np.testing.assert_allclose(
                deviation.from_path,
                [0.003, 0.004, 0.005, 0.005, 0.002],
                atol=1e-9,
            )
            np.testing.assert_allclose(
                deviation.outward[[0, 1, 3, 4]], [0.003, -0.004, 0.003, 0.002]
            )

    def test_a_skipped_part_of_the_path_counts(self):
        """Test a motion that stays on the path but follows only half of it."""
        path = CornerPathSpec(center=np.array([0.45, 0.0, 0.45]))
        half = [path.point(s) for s in np.linspace(0.0, path.length / 2, 400)]
        deviation = measure_deviation(path, half)
        self.assertLess(np.max(deviation.from_path), 1e-5)
        self.assertGreater(np.max(deviation.from_motion), 0.1)

    def test_nearest_on_polyline_matches_brute_force(self):
        """Test the nearest points against dense sampling, across chunks."""
        rng = np.random.default_rng(0)
        vertices, points = rng.normal(size=(12, 3)), rng.normal(size=(50, 3))
        nearest, places = nearest_on_polyline(points, vertices, chunk=7)
        dense_places = np.linspace(0, 11, 110001)
        k = np.minimum(dense_places.astype(int), 10)
        dense = vertices[k] + (dense_places - k)[:, None] * np.diff(vertices, axis=0)[k]
        for point, near, place in zip(points, nearest, places):
            distances = np.linalg.norm(dense - point, axis=1)
            self.assertAlmostEqual(
                np.linalg.norm(near - point), np.min(distances), places=4
            )
            self.assertAlmostEqual(place, dense_places[np.argmin(distances)], places=2)
        np.testing.assert_allclose(  # a motion that never moves
            nearest_on_polyline(points, np.repeat(vertices[:1], 3, axis=0))[0],
            np.repeat(vertices[:1], 50, axis=0),
        )


class CornerIKTest(unittest.TestCase):
    def test_wrist_is_on_the_path_and_does_not_turn(self):
        """Test the wrist's pose between the solved points, at the tightest corners."""
        for plane in PLANES:
            with self.subTest(plane=plane):
                production = CornerTracking1(
                    path_plane=plane, corner_radius=0.01, meshcat_port_number=None
                )
                plant = production.station.controller_plant
                context = plant.CreateDefaultContext()
                wrist = plant.GetFrameByName("link6")
                path = production.path
                for s in np.linspace(0.0, path.length, 777):
                    plant.SetPositions(
                        context, production.reference.joints_over_path.value(s).ravel()
                    )
                    X = wrist.CalcPoseInWorld(context)
                    np.testing.assert_allclose(
                        X.translation(), path.point(s), atol=2e-5
                    )
                    turn = X.rotation().inverse() @ path.plane.R_BaseWrist
                    self.assertLess(abs(turn.ToAngleAxis().angle()), 1e-4)

    def test_very_tight_corners_are_not_cut(self):
        """Test 1 mm corners, much tighter than the scenario allows."""
        production = CornerTracking1(
            corner_radius=1e-3, speed_scale=0.2, meshcat_port_number=None
        )
        plant, path = production.station.controller_plant, production.path
        context, wrist = plant.CreateDefaultContext(), plant.GetFrameByName("link6")
        start, end = path.corners[0]
        for s in np.linspace(start, end, 101):
            plant.SetPositions(
                context, production.reference.joints_over_path.value(s).ravel()
            )
            position = wrist.CalcPoseInWorld(context).translation()
            np.testing.assert_allclose(position, path.point(s), atol=5e-6)

    def test_out_of_reach(self):
        """Test the errors for a path whose start, or a later point, is out of reach."""
        production = CornerTracking1(meshcat_port_number=None)
        plant = production.station.controller_plant
        for center, message in [
            ([1.5, 0.0, 0.45], "Could not reach the start"),
            ([0.8, 0.0, 0.85], "m along it"),
        ]:
            with self.assertRaisesRegex(CornerIKError, message):
                solve_corner_ik(
                    CornerPathSpec(center=np.array(center)),
                    plant,
                    plant.GetFrameByName("link6"),
                    np.array([0.0, -0.32, -0.53, 0.0, 1.36, 0.0]),
                )


class CornerTracking1MetricsTest(unittest.TestCase):
    """The metrics on wrist motions made up for the test."""

    def metrics_for(self, points, times, errors=None, **kwargs):
        production = CornerTracking1(meshcat_port_number=None, **kwargs)
        production.wrist_error_monitor = SimpleNamespace(
            times=list(times),
            errors=[0.0] * len(times) if errors is None else list(errors),
            measured_positions=list(points),
        )
        return production.metrics()

    def setUp(self):
        self.path = CornerTracking1(meshcat_port_number=None).path
        self.T = self.path.duration

    def test_being_late_is_a_tracking_error_only(self):
        """Test a wrist that follows the path and stops perfectly, but late."""
        times = np.linspace(0.0, self.T + 1.0, 2000)
        for lag in [0.05, 0.1, 0.3]:
            points = [self.path.point(self.path.distance(t - lag)[0]) for t in times]
            errors = [
                np.linalg.norm(p - self.path.point(self.path.distance(t)[0]))
                for p, t in zip(points, times)
            ]
            metrics = self.metrics_for(points, times, errors)
            self.assertGreater(metrics["Corner: Peak Tracking Error"], 0.2 * lag)
            for name in [
                "Peak Contour Error",
                "RMS Contour Error",
                "Corner Overshoot",
                "Residual Motion",
                "Final Position Error",
            ]:
                self.assertLess(metrics[f"Corner: {name}"], 1e-4, name)

    def test_being_late_at_speed(self):
        """Test a late stop from before the last corner: fast, with wide corners."""
        fast = dict(speed_scale=2.0, corner_radius=0.05)
        path = CornerTracking1(meshcat_port_number=None, **fast).path
        times = np.linspace(0.0, path.duration + 1.0, 2000)
        for lag in [0.3, 0.4]:
            points = [path.point(path.distance(t - lag)[0]) for t in times]
            metrics = self.metrics_for(points, times, **fast)
            self.assertLess(metrics["Corner: Residual Motion"], 1e-4)
            self.assertLess(metrics["Corner: Corner Overshoot"], 1e-4)

    def test_vibration_counts_at_any_frequency(self):
        """Test a sideways 5 mm vibration (3.5 mm RMS), slow and fast."""
        for wavelength in [0.05, 0.005]:
            metrics = self.metrics_for(
                *self.moved(
                    lambda s: [0.005 * np.sin(2 * np.pi * s / wavelength), 0, 0]
                )
            )
            self.assertAlmostEqual(
                metrics["Corner: RMS Contour Error"], 3.5e-3, delta=7e-4
            )

    def test_overshoot_of_a_lightly_damped_arm(self):
        """Test a 10 Hz servo with damping 0.1, which swings inside the corners."""
        dt, wn, zeta = 1e-3, 2 * np.pi * 10, 0.1
        times = np.arange(0.0, self.T + 1.0, dt)
        x, v = self.path.point(0.0).copy(), np.zeros(3)
        points = []
        for t in times:
            goal = self.path.point(self.path.distance(t)[0])
            v += dt * (wn**2 * (goal - x) - 2 * zeta * wn * v)
            x = x + dt * v
            points.append(x)
        outward = measure_deviation(self.path, points).outward
        metrics = self.metrics_for(points, times)
        self.assertGreater(np.max(outward), 5e-4)
        self.assertAlmostEqual(
            metrics["Corner: Corner Overshoot"], np.max(outward), delta=1e-4
        )

    def test_overshoot_ignores_a_sag_corrected_in_the_dwell(self):
        """Test a wrist that sags 1 cm, stops 1 mm short, and is then corrected."""
        points, times = self.moved(lambda s: np.array([0.0, 0.0, -0.01]))
        goal = self.path.point(self.path.length) - [0.0, 0.001, 0.0]
        dwell = np.linspace(0.002, 1.0, 500)
        points += [goal - [0.0, 0.0, 0.01 * np.exp(-20 * t)] for t in dwell]
        metrics = self.metrics_for(points, np.append(times, self.T + dwell))
        self.assertLess(metrics["Corner: Corner Overshoot"], 1.5e-3)

    def test_standing_still_is_not_rewarded(self):
        """Test a wrist that never leaves the start, which is on the path."""
        times = np.linspace(0.0, self.T + 1.0, 500)
        metrics = self.metrics_for([self.path.point(0.0)] * 500, times)
        self.assertGreater(metrics["Corner: Peak Contour Error"], 0.2)
        self.assertGreater(metrics["Corner: RMS Contour Error"], 0.1)

    def moved(self, offsets):
        """The path at 2000 times, plus an offset for each distance along it."""
        times = np.linspace(0.0, self.T, 2000)
        places = [self.path.distance(t)[0] for t in times]
        return [self.path.point(s) + offsets(s) for s in places], times

    def test_overshoot_ignores_a_steady_offset(self):
        """Test a wrist that sags by 1 cm all along the path."""
        for offset in 0.01 * np.vstack([np.eye(3), -np.eye(3)]):
            metrics = self.metrics_for(*self.moved(lambda s: offset))
            self.assertLess(metrics["Corner: Corner Overshoot"], 1e-4)
        self.assertAlmostEqual(metrics["Corner: Peak Contour Error"], 0.01, delta=1e-4)
        self.assertLess(metrics["Corner: Corner Overshoot"], 1e-4)

    def test_overshoot_measures_a_swing_after_a_corner(self):
        """Test a decaying swing outward (+y) after the first corner, and inward."""
        end = self.path.corners[0, 1]

        def swing(size):
            return lambda s: np.array(
                [0.0, size * np.exp(-(((s - end - 0.01) / 0.005) ** 2)), 0.0]
            )

        metrics = self.metrics_for(*self.moved(swing(0.004)))
        self.assertAlmostEqual(metrics["Corner: Corner Overshoot"], 0.004, delta=1e-4)
        metrics = self.metrics_for(*self.moved(swing(-0.004)))
        self.assertLess(metrics["Corner: Corner Overshoot"], 1e-4)

    def test_dwell(self):
        """Test a steady offset, a sideways swing, and running past the end."""
        end = self.path.point(self.path.length)
        times = np.concatenate([[0.0], self.T + np.linspace(0.001, 1.0, 500)])
        decay = np.exp(-8 * np.maximum(times - self.T, 0.0))
        offset = np.array([0.002, 0.0, 0.0])
        for direction, residual in [
            ([0.0, 0.0, 0.0], 0.0),
            ([0.0, 0.0, 0.003], 0.003),  # sideways
            ([0.0, 0.003, 0.0], 0.003),  # past the end: the last side goes along +y
            ([0.0, -0.003, 0.0], 0.0),  # arriving late along the last side
        ]:
            points = end + offset + decay[:, None] * np.array(direction)
            metrics = self.metrics_for(points, times)
            self.assertAlmostEqual(
                metrics["Corner: Residual Motion"], residual, delta=5e-5
            )
            self.assertAlmostEqual(
                metrics["Corner: Final Position Error"], 0.002, delta=5e-6
            )


class CornerTracking1Test(unittest.TestCase):
    def test_whole_range_can_be_followed(self):
        """Test that the arm can follow the path at the ends of the scenario's ranges."""
        for plane in PLANES:
            for radius in [0.01, 0.05]:
                with self.subTest(plane=plane, radius=radius):
                    CornerTracking1(
                        path_plane=plane,
                        corner_radius=radius,
                        speed_scale=2.0,
                        meshcat_port_number=None,
                    )

    def test_too_fast_is_refused_with_advice(self):
        """Test 1 m/s, which joint4 cannot do, and that the advice is accepted."""
        with self.assertRaisesRegex(
            ValueError,
            r"joint4_q would move at .*rad/s, above its limit of 3.14.*speed_scale of at most 3\.\d+",
        ):
            CornerTracking1(speed_scale=4.0, meshcat_port_number=None)
        CornerTracking1(speed_scale=3.2, meshcat_port_number=None)

    def test_bad_arguments(self):
        """Test the errors for arguments that make no sense."""
        for bad in [
            dict(speed_scale=0.0),
            dict(payload_mass=-1.0),
            dict(friction_scale=-0.1),
            dict(friction_scale=np.nan),
            dict(speed_scale=np.inf),
            dict(path_plane="diagonal"),
        ]:
            with self.subTest(**bad):
                with self.assertRaises(ValueError):
                    CornerTracking1(meshcat_port_number=None, **bad)

    def test_only_the_simulated_arm_differs(self):
        """Test the payload and friction: in the simulated plant, not the tracker's."""
        nominal = CornerTracking1(meshcat_port_number=None)
        changed = CornerTracking1(
            payload_mass=2.0, friction_scale=0.5, meshcat_port_number=None
        )

        def mass(plant):
            return plant.CalcTotalMass(plant.CreateDefaultContext())

        self.assertAlmostEqual(mass(changed.plant) - mass(nominal.plant), 2.0)
        model, nominal_model = [p.station.controller_plant for p in (changed, nominal)]
        self.assertAlmostEqual(mass(model), mass(nominal_model))
        if drake_simulates_joint_friction():
            for name, friction in [("joint1", 9.6), ("joint6", 1.1)]:
                self.assertAlmostEqual(
                    changed.plant.GetJointByName(name).default_dry_friction(),
                    0.5 * friction,
                )
                self.assertAlmostEqual(
                    model.GetJointByName(name).default_dry_friction(), friction
                )

        # The payload sits on the flange, along the tool's axis
        plant = changed.plant
        X_FlangePayload = plant.CalcRelativeTransform(
            plant.CreateDefaultContext(),
            plant.GetFrameByName("link6"),
            plant.GetFrameByName("payload"),
        )
        self.assertTrue(
            X_FlangePayload.IsNearlyEqualTo(RigidTransform([0, 0, 0.05]), 1e-12)
        )

    def test_ideal_tracker(self):
        """Test that the ideal tracker's errors are about zero."""
        _, metrics = run("ideal")
        self.assertEqual(
            set(metrics),
            set(CORNER_TRACKING1_METRICS) - {"Execution: Peak Error / Bound"},
        )
        for name, value in metrics.items():
            if name.startswith("Corner:"):
                self.assertLess(value, 5e-5, name)

    def test_errors_grow_with_speed_without_friction(self):
        """Test the nominal arm: a small error that grows with speed."""
        contour = []
        for speed_scale in [0.4, 1.0, 2.0]:
            _, metrics = run(friction_scale=0.0, speed_scale=speed_scale)
            contour.append(metrics["Corner: Peak Contour Error"])
            self.assertEqual(metrics["Execution: Time in Collision"], 0.0)
            self.assertLess(metrics["Execution: Peak Torque / Effort Limit"], 0.5)
        self.assertLess(contour[0], 5e-5)
        self.assertLess(contour[2], 3e-4)
        self.assertEqual(contour, sorted(contour))

    def test_errors_grow_with_the_payload(self):
        """Test payloads the tracker does not know about."""
        contour = [
            run(friction_scale=0.0, payload_mass=mass)[1]["Corner: Peak Contour Error"]
            for mass in [0.0, 1.0, 4.6]
        ]
        self.assertLess(contour[0], 1e-4)
        self.assertGreater(contour[1], 2e-3)
        self.assertGreater(contour[2], 2 * contour[1])

    def test_a_payload_swings_more_at_speed(self):
        """Test the overshoot after corners and the swing after the stop."""
        slow, fast = [
            run(payload_mass=4.6, speed_scale=scale)[1] for scale in [0.4, 2.0]
        ]
        for name, times in [("Corner Overshoot", 2), ("Residual Motion", 5)]:
            self.assertGreater(
                fast[f"Corner: {name}"], times * slow[f"Corner: {name}"], name
            )

    def test_start_offset_does_not_count_as_overshoot(self):
        """Test that the approach from a start offset is left out of the overshoot."""
        plain, offset = [
            run(path_plane="horizontal", start_offset=q)[1]["Corner: Corner Overshoot"]
            for q in [0.0, 0.3]
        ]
        self.assertAlmostEqual(plain, offset, delta=3e-4)

    def test_hardest_case_runs(self):
        """Test every setting at its hardest at once: no contact, torque to spare."""
        for plane in PLANES:
            with self.subTest(plane=plane):
                _, metrics = run(
                    path_plane=plane,
                    speed_scale=2.0,
                    corner_radius=0.01,
                    payload_mass=5.0,
                    friction_scale=3.0,
                )
                self.assertEqual(metrics["Execution: Time in Collision"], 0.0)
                self.assertLess(metrics["Execution: Peak Torque / Effort Limit"], 0.8)

    @needs_friction
    def test_friction_costs_millimeters(self):
        """Test that friction alone makes the default tracker miss the path."""
        for plane in PLANES:
            with self.subTest(plane=plane):
                _, metrics = run(path_plane=plane)
                self.assertGreater(metrics["Corner: Peak Contour Error"], 2e-3)
                self.assertLess(metrics["Corner: Peak Contour Error"], 1.5e-2)
                self.assertEqual(metrics["Execution: Time in Collision"], 0.0)

    def test_default_cameras_face_the_path(self):
        """Test the second camera: in front of an upright path, above a flat one."""
        for plane, name in [("vertical", "front"), ("horizontal", "top")]:
            production = CornerTracking1(path_plane=plane, meshcat_port_number=None)
            names = [camera.name for camera in production.default_cameras()]
            self.assertEqual(names, ["angled", name])

    def test_scenario_and_catalog(self):
        """Test the scenario's fields and the catalog entry."""
        names = [f.name for f, _ in CornerTracking1.Scenario.param_fields()]
        self.assertEqual(
            names,
            [
                "arm",
                "path_plane",
                "start_configuration",
                "start_offset",
                "time_step",
                "speed_scale",
                "corner_radius",
                "payload_mass",
                "friction_scale",
                "servo_position_gain",
                "servo_damping",
                "servo_hold_time",
            ],
        )
        info = get_production_info("CornerTracking1")
        self.assertEqual(info.role_names, ["JointTrajectoryTracker"])
        self.assertEqual(info.task.value, "trajectory_tracking")
        self.assertEqual(
            CornerTracking1.suggested_simulation_settings()["time_step"].value, 1e-3
        )


class PositionCommandsTest(unittest.TestCase):
    """CornerTracking1 with a tracker that sends position commands to a servo."""

    def run_with(self, make_tracker, production_class=CornerTracking1, **kwargs):
        production = production_class(meshcat_port_number=None, **kwargs)
        tracker = make_tracker(production.station.controller_plant)
        diagram, context = production.easy_cast_and_build(tracker)
        simulator = Simulator(diagram, context)
        simulator.AdvanceTo(production.simulation_duration)
        return production, tracker, production.metrics()

    def test_same_performer_on_both_productions(self):
        """Test the servo alone on the corners and on the circle."""
        _, _, corner = self.run_with(PositionCommandTracker)
        self.assertGreater(corner["Corner: Peak Contour Error"], 1e-3)
        self.assertLess(corner["Corner: Peak Contour Error"], 8e-3)
        # It trails the path by about its lag, 0.05 s and a little more for damping
        self.assertGreater(corner["Corner: RMS Tracking Error"], 0.25 * 0.05)
        _, _, circle = self.run_with(
            PositionCommandTracker, CircleCalibration1, arm="ufactory_uf850"
        )
        self.assertLess(circle["Circle: Peak Wrist Error"], 0.01)

    def test_servo_errors_grow_with_speed(self):
        """Test that, unlike the default tracker, the servo does worse at speed."""
        slow, fast = [
            self.run_with(PositionCommandTracker, speed_scale=scale)[2]
            for scale in [0.4, 2.0]
        ]
        for name in ["Corner: Peak Contour Error", "Corner: Peak Tracking Error"]:
            self.assertGreater(fast[name], 2 * slow[name])

    def test_scenario_sets_the_servo(self):
        """Test that the servo settings reach the tracker, and leave the others."""
        gain, damping = [3000.0] * 3 + [1000.0] * 3, [100.0] * 3 + [30.0] * 3
        production, tracker, _ = self.run_with(
            lambda plant: PositionCommandTracker(plant, hold_time=0.002),
            servo_position_gain=gain,
            servo_damping=damping,
        )
        np.testing.assert_allclose(tracker.servo.position_gain, gain)
        np.testing.assert_allclose(tracker.servo.damping, damping)
        self.assertEqual(tracker.servo.hold_time, 0.002)
        CornerTracking1.Scenario.validate(
            {"servo_position_gain": gain, "servo_hold_time": 0.008}
        )

    def test_servo_ranges_can_be_simulated(self):
        """Test the strongest gains of the scenario, at the suggested time step."""
        fields = {f.name: spec for f, spec in CornerTracking1.Scenario.param_fields()}
        for plane in PLANES:
            for setting in [
                dict(servo_position_gain=fields["servo_position_gain"].max),
                dict(servo_damping=fields["servo_damping"].max),
            ]:
                with self.subTest(plane=plane, **setting):
                    _, _, metrics = self.run_with(
                        PositionCommandTracker,
                        path_plane=plane,
                        friction_scale=0.0,
                        speed_scale=2.0,
                        **setting,
                    )
                    self.assertLess(metrics["Corner: Residual Motion"], 0.02)
                    self.assertLess(
                        metrics["Execution: Peak Torque / Effort Limit"], 1.0
                    )

    def test_softest_servo_with_the_heaviest_payload(self):
        """Test the weakest gains of the scenario: far off, but touching nothing."""
        fields = {f.name: spec for f, spec in CornerTracking1.Scenario.param_fields()}
        for plane in PLANES:
            with self.subTest(plane=plane):
                _, _, metrics = self.run_with(
                    PositionCommandTracker,
                    path_plane=plane,
                    payload_mass=5.0,
                    friction_scale=0.0,
                    servo_position_gain=fields["servo_position_gain"].min,
                )
                self.assertEqual(metrics["Execution: Time in Collision"], 0.0)
                self.assertLess(metrics["Corner: Peak Contour Error"], 0.1)

    def test_strong_servo_far_from_the_path(self):
        """Test that a start in a lighter pose warns, but runs."""
        fields = {f.name: spec for f, spec in CornerTracking1.Scenario.param_fields()}
        with self.assertWarnsRegex(UserWarning, "where the arm starts"):
            _, _, metrics = self.run_with(
                PositionCommandTracker,
                start_offset=0.5,
                servo_position_gain=fields["servo_position_gain"].max,
            )
        self.assertLess(metrics["Corner: Residual Motion"], 0.01)

    def test_softer_servo_at_a_longer_time_step(self):
        """Test that the scenario's damping is what is checked, not the default's."""
        with self.assertRaisesRegex(ValueError, "unstable at a time step of 0.004"):
            self.run_with(PositionCommandTracker, time_step=4e-3)
        self.run_with(PositionCommandTracker, time_step=4e-3, servo_damping=6 * [15.0])

    def test_commands_for_another_speed_warn(self):
        """Test commands computed for the path at another speed."""
        slow = CornerTracking1(meshcat_port_number=None)
        commands = JointTrajectoryTable.from_reference(slow.reference, 0.004)
        with self.assertWarnsRegex(UserWarning, "at this speed"):
            self.run_with(
                lambda plant: PositionCommandTracker(plant, commands=commands),
                speed_scale=2.0,
            )

    def shaped(self, plant):
        return PositionCommandTracker(plant, shaper=InverseServoShaper())

    def test_shaper_beats_the_servo_alone(self):
        """Test every error, at both speeds, with payloads it was not told about."""
        friction = drake_simulates_joint_friction()
        for plane in PLANES:
            for scale in [0.4, 1.0]:  # 0.10 and 0.25 m/s
                for payload in [0.0, 2.0, 5.0]:
                    with self.subTest(plane=plane, scale=scale, payload=payload):
                        scenario = dict(
                            path_plane=plane, speed_scale=scale, payload_mass=payload
                        )
                        _, _, alone = self.run_with(PositionCommandTracker, **scenario)
                        _, _, shaped = self.run_with(self.shaped, **scenario)
                        for kind in ["Peak", "RMS"]:
                            # Most of the contour error under a payload is sag, which
                            # the shaper can't change: all of it without friction
                            sag_only = payload and (kind == "RMS" or not friction)
                            tie = 1.01 if sag_only else 1.0
                            metric = f"Corner: {kind} Contour Error"
                            self.assertLess(shaped[metric], tie * alone[metric])
                            metric = f"Corner: {kind} Tracking Error"
                            self.assertLess(shaped[metric], alone[metric])
                        if payload == 0.0:
                            self.assertLess(
                                shaped["Corner: Peak Tracking Error"], 1.5e-4
                            )

    def test_shaper_with_the_wrong_friction_does_harm(self):
        """Test that the production tells good compensation from bad."""
        scenario = dict(friction_scale=0.0, speed_scale=0.4)
        _, _, alone = self.run_with(PositionCommandTracker, **scenario)
        _, _, wrong = self.run_with(self.shaped, **scenario)
        _, _, right = self.run_with(
            lambda plant: PositionCommandTracker(
                plant, shaper=InverseServoShaper(friction=0.0)
            ),
            **scenario,
        )
        name = "Corner: Peak Contour Error"
        if drake_simulates_joint_friction():
            self.assertGreater(wrong[name], 2 * alone[name])
            overshoot = "Corner: Corner Overshoot"
            self.assertGreater(wrong[overshoot], alone[overshoot] + 1e-3)
        self.assertLess(right[name], 0.2 * alone[name])

    def test_shaper_on_the_circle(self):
        _, _, metrics = self.run_with(
            self.shaped, CircleCalibration1, arm="ufactory_uf850"
        )
        self.assertLess(metrics["Circle: Peak Wrist Error"], 1e-3)

    def test_stiffer_servo_does_better(self):
        """Test that the servo's gain matters to the result."""
        soft, stiff = [
            self.run_with(PositionCommandTracker, servo_position_gain=6 * [gain])[2]
            for gain in [500.0, 2000.0]
        ]
        self.assertLess(
            stiff["Corner: Final Position Error"], soft["Corner: Final Position Error"]
        )

    def test_servo_settings_without_a_servo_warn(self):
        """Test the warning when the tracker has no servo to set."""
        production = CornerTracking1(meshcat_port_number=None, servo_hold_time=0.01)
        with self.assertWarnsRegex(UserWarning, "servo settings.*no effect"):
            production.easy_cast_and_build()
        production = CornerTracking1(meshcat_port_number=None)
        with warnings.catch_warnings():
            warnings.simplefilter("error", UserWarning)
            production.easy_cast_and_build()

    def test_scoring_uses_the_original_path(self):
        """Test commands 1 cm off: the error is measured from the path, not from them."""

        def shifted(trajectory, servo):
            return JointTrajectoryTable(
                trajectory.times, trajectory.positions + [0.02, 0, 0, 0, 0, 0]
            )

        production, tracker, metrics = self.run_with(
            lambda plant: PositionCommandTracker(plant, shaper=shifted),
            friction_scale=0.0,
        )
        # joint1 turns the wrist about the vertical axis, 0.45 m away at the end
        self.assertAlmostEqual(
            metrics["Corner: Final Position Error"], 0.45 * 0.02, delta=2e-4
        )
        np.testing.assert_allclose(
            production.reference.evaluate(0.0)[0],
            tracker.commands.positions[0] - [0.02, 0, 0, 0, 0, 0],
        )

    def test_commands_through_a_file(self):
        """Test the exchange with another program: save, compute, load, replay."""
        production = CornerTracking1(meshcat_port_number=None)
        with tempfile.TemporaryDirectory() as folder:
            desired, commands = Path(folder) / "desired.csv", Path(folder) / "out.csv"
            table = JointTrajectoryTable.from_reference(production.reference, 0.004)
            table.save(desired)
            JointTrajectoryTable.load(desired).save(commands)  # the other program
            loaded = JointTrajectoryTable.load(commands)
        _, _, replayed = self.run_with(
            lambda plant: PositionCommandTracker(plant, commands=loaded)
        )
        _, _, direct = self.run_with(PositionCommandTracker)
        for name, value in direct.items():
            self.assertAlmostEqual(replayed[name], value, places=6, msg=name)


if __name__ == "__main__":
    unittest.main()
