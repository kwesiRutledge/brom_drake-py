"""
Description
-----------
Tests for merge_collinear_waypoints: runs of waypoints along one line are
merged, turns (including turning back along the same line) are kept, and
the tolerance bounds how far a removed waypoint is from the merged path.
"""

import unittest

import numpy as np

# Internal Imports
from brom_drake.motion_planning.paths import merge_collinear_waypoints


class MergeCollinearWaypointsTest(unittest.TestCase):
    def test_merges_steps_along_a_line1(self):
        """
        Steps along one line (as RRT-Connect's connect step makes them)
        become one segment, despite rounding error.
        """
        a, b = np.array([0.1, -0.3, 0.7]), np.array([1.3, 0.2, -0.4])
        path = a + np.linspace(0.0, 1.0, 25)[:, None] * (b - a)
        np.testing.assert_allclose(merge_collinear_waypoints(path), [a, b])

    def test_keeps_the_corners1(self):
        """
        An L-shaped path made of short steps keeps its start, corner and end.
        """
        leg1 = np.linspace([0.0, 0.0], [1.0, 0.0], 11)
        leg2 = np.linspace([1.0, 0.0], [1.0, 1.0], 11)[1:]
        merged = merge_collinear_waypoints(np.vstack([leg1, leg2]))
        np.testing.assert_allclose(merged, [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]])

    def test_keeps_a_turn_back_along_the_same_line1(self):
        """
        Going out and back along one line keeps the waypoint where it turns.
        """
        path = np.array([[0.0], [0.5], [1.0], [0.5], [0.2]])
        np.testing.assert_allclose(
            merge_collinear_waypoints(path), [[0.0], [1.0], [0.2]]
        )

    def test_removes_repeated_waypoints1(self):
        """
        Repeated waypoints are removed.
        """
        path = np.array([[0.0, 0.0], [0.0, 0.0], [1.0, 1.0], [1.0, 1.0], [2.0, 0.0]])
        np.testing.assert_allclose(
            merge_collinear_waypoints(path), [[0.0, 0.0], [1.0, 1.0], [2.0, 0.0]]
        )

    def test_tolerance_bounds_the_change1(self):
        """
        A waypoint 1e-3 off the line is kept with the default tolerance and
        removed with a tolerance of 1e-2.
        """
        path = np.array([[0.0, 0.0], [0.5, 1e-3], [1.0, 0.0]])
        self.assertEqual(len(merge_collinear_waypoints(path)), 3)
        np.testing.assert_allclose(
            merge_collinear_waypoints(path, tolerance=1e-2), [[0.0, 0.0], [1.0, 0.0]]
        )

    def test_short_paths_are_unchanged1(self):
        """
        Paths with one or two waypoints are returned as they are (a copy).
        """
        for path in (np.array([[1.0, 2.0]]), np.array([[1.0, 2.0], [1.0, 2.0]])):
            merged = merge_collinear_waypoints(path)
            np.testing.assert_array_equal(merged, path)
            self.assertIsNot(merged, path)

    def test_bad_inputs_raise1(self):
        """
        A path that is not 2D, or a negative tolerance, raises a ValueError.
        """
        with self.assertRaises(ValueError):
            merge_collinear_waypoints(np.zeros(3))
        with self.assertRaises(ValueError):
            merge_collinear_waypoints(np.zeros((3, 2)), tolerance=-1.0)


if __name__ == "__main__":
    unittest.main()
