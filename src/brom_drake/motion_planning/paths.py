"""
Tools for paths in configuration space: arrays of waypoints, one per row,
joined by straight segments.
"""

import numpy as np


def merge_collinear_waypoints(path: np.ndarray, tolerance: float = 1e-8) -> np.ndarray:
    """
    *Description*

    Removes the waypoints of a path that lie on the straight segment between
    their neighbours, so the path has fewer waypoints but (up to
    ``tolerance``) the same shape. Repeated waypoints are removed too.

    Planners such as RRT-Connect return long runs of short steps along one
    direction. A trajectory that stops at every waypoint (as the
    pick-and-place motions do) is then slow and jerky; with the runs merged,
    it stops only where the path turns.

    The first and last waypoints are always kept. A waypoint is removed only
    if it is within ``tolerance`` of the segment that replaces it, so a path
    that turns back along the same line keeps the waypoint where it turns.

    *Parameters*

    path: np.ndarray
        The waypoints, one per row (shape (n, n_joints)).

    tolerance: float, optional
        The largest distance (in the path's units, e.g., rad; Euclidean over
        all joints) between a removed waypoint and the segment that replaces
        it, by default 1e-8. The default only merges waypoints that are on
        one line up to rounding error, so the path keeps its shape and the
        collision checks of its segments still hold. A larger tolerance
        removes more waypoints but moves the path, and the new segments are
        not checked for collisions.

    *Returns*

    merged: np.ndarray
        The waypoints that are kept, in order (shape (m, n_joints), m <= n).
    """
    # Input Processing
    path = np.asarray(path, dtype=float)
    if path.ndim != 2:
        raise ValueError(
            f"Expected the path to have one waypoint per row (2 dimensions); "
            f"received an array of shape {path.shape}."
        )
    if tolerance < 0.0:
        raise ValueError(f"Expected a tolerance >= 0; received {tolerance}.")

    if len(path) <= 2:
        return path.copy()

    # Algorithm: from the last kept waypoint (the anchor), extend the segment
    # as far as every waypoint in between stays within the tolerance of it.
    kept = [0]
    anchor = 0
    for candidate in range(2, len(path)):
        between = path[anchor + 1 : candidate]
        if _max_distance_to_segment(between, path[anchor], path[candidate]) > tolerance:
            anchor = candidate - 1
            kept.append(anchor)
    kept.append(len(path) - 1)

    return path[kept]


def _max_distance_to_segment(points: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    """The largest distance from ``points`` (one per row) to the segment a-b."""
    ab = b - a
    length_squared = float(ab @ ab)
    if length_squared == 0.0:
        return float(np.max(np.linalg.norm(points - a, axis=1)))
    s = np.clip((points - a) @ ab / length_squared, 0.0, 1.0)
    closest = a + s[:, None] * ab
    return float(np.max(np.linalg.norm(points - closest, axis=1)))
