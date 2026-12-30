"""
Description
-----------
Tests CornerTracking1: the rounded rectangle and its timing, how deviations from it are
measured, the inverse kinematics, the metrics on known motions, and whole runs, whose
errors should be near zero without friction or a payload and grow with speed and payload.
"""

import unittest
from types import SimpleNamespace

import numpy as np
from pydrake.all import RigidTransform, Simulator

from brom_drake.all import CornerTracking1, IdealTracker
from brom_drake.productions.catalog import get_production_info
from brom_drake.productions.tracking import (
    CORNER_TRACKING1_METRICS,
    CornerIKError,
    CornerPathSpec,
    CornerPlane,
    measure_deviation,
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
            np.testing.assert_allclose(deviation.contour_errors, 0.0, atol=3e-6)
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
                deviation.contour_errors,
                [0.003, 0.004, 0.005, 0.005, 0.002],
                atol=1e-9,
            )
            np.testing.assert_allclose(
                deviation.outward[[0, 1, 3, 4]], [0.003, -0.004, 0.003, 0.002]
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

    def metrics_for(self, points, times, errors=None):
        production = CornerTracking1(meshcat_port_number=None)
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
        """Test a wrist that follows the shape perfectly, but late."""
        times = np.linspace(0.0, self.T, 500)
        points = [self.path.point(self.path.distance(t - 0.1)[0]) for t in times]
        errors = [
            np.linalg.norm(p - self.path.point(self.path.distance(t)[0]))
            for p, t in zip(points, times)
        ]
        metrics = self.metrics_for(points, times, errors)
        self.assertLess(metrics["Corner: Peak Contour Error"], 1e-5)
        self.assertGreater(metrics["Corner: Peak Tracking Error"], 0.02)

    def test_overshoot_counts_only_outside_and_near_corners(self):
        """Test swings out of a corner, into it, and out of a straight side."""
        start, end = self.path.corners[0]
        out_of_corner = self.path.center + [0.0, 0.1532, -0.05]
        near = self.path.length / 4 - 0.05  # on the right side, just past the corner
        self.assertTrue(end < near < end + self.path.corner_length)
        times = [0.0, 1.0, 2.0]
        at_start = self.path.point(0.0)
        for point, expected in [
            (out_of_corner, 0.0032),
            (self.path.center + [0.0, 0.1468, -0.05], 0.0),
            (self.path.center + [0.0, 0.0, 0.104], 0.0),  # middle of the top
        ]:
            metrics = self.metrics_for([at_start, point, at_start], times)
            self.assertAlmostEqual(
                metrics["Corner: Corner Overshoot"], expected, places=5
            )

    def test_residual_motion_ignores_a_steady_offset(self):
        """Test the dwell: a steady offset does not count, a decaying swing does."""
        end = self.path.point(self.path.length) + [0.002, 0.0, 0.0]
        times = np.concatenate([[0.0], self.T + np.linspace(0.01, 1.0, 200)])
        steady = [end] * len(times)
        metrics = self.metrics_for(steady, times)
        self.assertEqual(metrics["Corner: Residual Motion"], 0.0)
        swing = [
            end + [0.0, 0.003 * np.exp(-8 * (t - self.T)), 0.0] if t > self.T else end
            for t in times
        ]
        metrics = self.metrics_for(swing, times)
        self.assertAlmostEqual(
            metrics["Corner: Residual Motion"], 0.003 * np.exp(-0.08), places=5
        )
        # The dwell does not count towards the errors along the path
        self.assertAlmostEqual(metrics["Corner: Peak Contour Error"], 0.002, places=5)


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
        """Test 1 m/s, which joint1 cannot do, and that the advice is accepted."""
        with self.assertRaisesRegex(
            ValueError, r"rad/s, above its limit of 3.14.*speed_scale of at most 3\.\d+"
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
        contour, residual = [], []
        for speed_scale in [0.4, 1.0, 2.0]:
            _, metrics = run(friction_scale=0.0, speed_scale=speed_scale)
            contour.append(metrics["Corner: Peak Contour Error"])
            residual.append(metrics["Corner: Residual Motion"])
            self.assertEqual(metrics["Execution: Time in Collision"], 0.0)
            self.assertLess(metrics["Execution: Peak Torque / Effort Limit"], 0.5)
        self.assertLess(contour[0], 5e-5)
        self.assertLess(contour[2], 3e-4)
        self.assertEqual(contour, sorted(contour))
        self.assertEqual(residual, sorted(residual))

    def test_errors_grow_with_the_payload(self):
        """Test payloads the tracker does not know about."""
        contour = [
            run(friction_scale=0.0, payload_mass=mass)[1]["Corner: Peak Contour Error"]
            for mass in [0.0, 1.0, 4.6]
        ]
        self.assertLess(contour[0], 1e-4)
        self.assertGreater(contour[1], 2e-3)
        self.assertGreater(contour[2], 2 * contour[1])

    def test_speed_with_a_payload_shows_in_the_residual_motion(self):
        """Test that the arm swings more after a faster stop."""
        residual = [
            run(payload_mass=4.6, speed_scale=scale)[1]["Corner: Residual Motion"]
            for scale in [0.4, 2.0]
        ]
        self.assertGreater(residual[1], 5 * residual[0])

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
                "path_plane",
                "speed_scale",
                "corner_radius",
                "payload_mass",
                "friction_scale",
                "start_configuration",
                "start_offset",
                "time_step",
            ],
        )
        info = get_production_info("CornerTracking1")
        self.assertEqual(info.role_names, ["JointTrajectoryTracker"])
        self.assertEqual(info.task.value, "trajectory_tracking")
        self.assertEqual(
            CornerTracking1.suggested_simulation_settings()["time_step"].value, 1e-3
        )


if __name__ == "__main__":
    unittest.main()
