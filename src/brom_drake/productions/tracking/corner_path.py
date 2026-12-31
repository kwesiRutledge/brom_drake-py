"""
Description:
    A rounded rectangle for an arm's wrist to follow at constant speed, its timing, and
    how far a measured wrist strays from it.
"""

from dataclasses import dataclass, field
from enum import Enum
from typing import Optional, Tuple

import numpy as np
from pydrake.math import RigidTransform, RotationMatrix
from pydrake.multibody.inverse_kinematics import InverseKinematics
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import Frame, JacobianWrtVariable
from pydrake.solvers import Solve
from pydrake.trajectories import PiecewisePolynomial


class CornerPlane(str, Enum):
    """
    *Description*

    The plane the rectangle lies in, and the wrist's fixed orientation along it.
    """

    #: Parallel to the floor, with the tool (the wrist's z-axis) pointing down
    kHorizontal = "horizontal"

    #: Upright, facing the arm (normal to the base's x-axis), with the tool pointing
    #: forward along x
    kVertical = "vertical"

    @property
    def R_BasePath(self) -> RotationMatrix:
        """
        The path's frame in the arm's base frame: the rectangle's width is along its
        x-axis and its height along its y-axis.
        """
        if self is CornerPlane.kHorizontal:
            return RotationMatrix()
        return RotationMatrix(np.array([[0.0, 0, 1], [1, 0, 0], [0, 1, 0]]))

    @property
    def R_BaseWrist(self) -> RotationMatrix:
        """The wrist's orientation in the arm's base frame, all along the path."""
        if self is CornerPlane.kHorizontal:
            return RotationMatrix(np.diag([1.0, -1.0, -1.0]))
        return RotationMatrix(np.array([[0.0, 0, 1], [0, -1, 0], [1, 0, 0]]))


@dataclass(frozen=True)
class CornerPathSpec:
    """
    *Description*

    One counterclockwise lap of a rounded rectangle, from rest to rest, starting and
    ending in the middle of the bottom side. The parameter is the distance along the
    path (m).

    In each corner, the curvature rises smoothly from 0 to 1 / ``corner_radius`` and
    falls back to 0 (a parabola over the distance). So at constant speed the wrist's
    acceleration has no jumps, which it would have with circular corners. Each corner
    takes up about 1.43 ``corner_radius`` of the sides it joins.

    *Attributes*

    center: np.ndarray
        The rectangle's center in the arm's base frame (m).
    plane: CornerPlane
        The plane it lies in, which also sets the wrist's orientation.
    width, height: float
        The rectangle's size (m).
    corner_radius: float
        The tightest radius of curvature in the corners (m).
    speed: float
        The wrist's speed between the ramps (m/s).
    ramp_time: float
        How long the wrist takes to speed up from rest, and to stop at the end (s).
    """

    center: np.ndarray
    plane: CornerPlane = CornerPlane.kVertical
    width: float = 0.30
    height: float = 0.20
    corner_radius: float = 0.02
    speed: float = 0.25
    ramp_time: float = 0.25
    _corner: Tuple[np.ndarray, np.ndarray, np.ndarray] = field(
        init=False, repr=False, compare=False
    )

    def __post_init__(self):
        for name in [
            "width",
            "height",
            "corner_radius",
            "speed",
            "ramp_time",
        ]:
            if not getattr(self, name) > 0:
                raise ValueError(f"{name} must be positive.")
        # One corner, from heading 0 to 90 degrees: distances, headings and positions
        s = np.linspace(0.0, self.corner_length, 2001)
        u = s / self.corner_length
        heading = 0.5 * np.pi * (3 * u**2 - 2 * u**3)
        tangents = np.column_stack([np.cos(heading), np.sin(heading)])
        steps = 0.5 * (tangents[1:] + tangents[:-1]) * s[1]
        points = np.vstack([np.zeros(2), np.cumsum(steps, axis=0)])
        object.__setattr__(self, "_corner", (s, heading, points))
        if min(self._straights) < 0:
            raise ValueError(
                f"corner_radius {self.corner_radius} m is too large for a "
                f"{self.width} x {self.height} m rectangle."
            )
        if self.length < self.speed * self.ramp_time:
            raise ValueError(
                "The path is too short for its ramps: use a lower speed or a shorter "
                "ramp_time."
            )

    @property
    def corner_length(self) -> float:
        """The distance along one corner (m)."""
        return 1.5 * 0.5 * np.pi * self.corner_radius  # 1.5: peak over mean curvature

    @property
    def _straights(self) -> np.ndarray:
        """The lengths of the five straight pieces between the four corners (m)."""
        leg = self._corner[2][-1, 0]
        half = self.width / 2 - leg
        side, top = self.height - 2 * leg, self.width - 2 * leg
        return np.array([half, side, top, side, half])

    @property
    def length(self) -> float:
        """The distance along the whole path (m)."""
        return float(np.sum(self._straights) + 4 * self.corner_length)

    @property
    def corners(self) -> np.ndarray:
        """Where each corner starts and ends along the path (m; one row per corner)."""
        starts = np.cumsum(self._straights[:4]) + np.arange(4) * self.corner_length
        return np.column_stack([starts, starts + self.corner_length])

    @property
    def duration(self) -> float:
        """How long the motion takes, from rest to rest (s)."""
        return self.ramp_time + self.length / self.speed

    def in_plane(self, distance: float) -> Tuple[np.ndarray, float]:
        """The point (m, from the center) and the heading (rad) at this distance."""
        s = float(np.clip(distance, 0.0, self.length))
        corner_s, corner_heading, corner_points = self._corner
        point, heading = np.array([0.0, -self.height / 2]), 0.0
        for k, straight in enumerate(self._straights):
            c, sn = np.cos(heading), np.sin(heading)
            R = np.array([[c, -sn], [sn, c]])
            if s <= straight or k == 4:
                return point + R @ [s, 0.0], heading
            s -= straight
            point = point + R @ [straight, 0.0]
            if s <= self.corner_length:
                local = [np.interp(s, corner_s, corner_points[:, i]) for i in (0, 1)]
                turn = np.interp(s, corner_s, corner_heading)
                return point + R @ local, heading + float(turn)
            s -= self.corner_length
            point = point + R @ corner_points[-1]
            heading += 0.5 * np.pi

    def point(self, distance: float) -> np.ndarray:
        """The point at this distance along the path, in the arm's base frame (m)."""
        xy, _ = self.in_plane(distance)
        return np.asarray(self.center, dtype=float) + self.plane.R_BasePath @ np.append(
            xy, 0.0
        )

    def distance(self, t: float) -> np.ndarray:
        """
        *Description*

        The distance along the path at time t, and its first two derivatives. The
        speed rises smoothly from 0 over ``ramp_time``, stays at ``speed``, then falls
        smoothly to 0, with no jump in acceleration.
        """
        v, tau, T = self.speed, self.ramp_time, self.duration
        t = float(np.clip(t, 0.0, T))
        if t < tau:  # speeding up: v * (3u^2 - 2u^3)
            u = t / tau
            return np.array(
                [
                    v * tau * (u**3 - u**4 / 2),
                    v * (3 * u**2 - 2 * u**3),
                    v / tau * (6 * u - 6 * u**2),
                ]
            )
        if t > T - tau:  # slowing down, the mirror image
            mirrored = self.distance(T - t)
            return np.array([self.length - mirrored[0], mirrored[1], -mirrored[2]])
        return np.array([v * tau / 2 + v * (t - tau), v, 0.0])


def nearest_on_polyline(
    points: np.ndarray, vertices: np.ndarray, chunk: int = 256
) -> Tuple[np.ndarray, np.ndarray]:
    """
    *Description*

    The nearest point of a polyline to each of the given points.

    *Parameters*

    points: np.ndarray
        The points (one per row).
    vertices: np.ndarray
        The polyline's vertices, in order (one per row).
    chunk: int, optional
        How many points to handle at once, which bounds the memory used.

    *Returns*

    nearest: np.ndarray
        The nearest point on the polyline to each point.
    places: np.ndarray
        Where it is: the index of the vertex before it, plus the fraction of the way
        to the next vertex.
    """
    points, vertices = np.atleast_2d(points), np.asarray(vertices, dtype=float)
    if len(vertices) == 1:
        return np.repeat(vertices, len(points), axis=0), np.zeros(len(points))
    starts, segments = vertices[:-1], np.diff(vertices, axis=0)
    squared = np.sum(segments**2, axis=1)
    squared = np.where(squared > 0, squared, 1.0)  # (a repeated vertex)
    nearest, places = [], []
    for first in range(0, len(points), chunk):
        offsets = points[first : first + chunk, None, :] - starts[None]
        fractions = np.clip(np.sum(offsets * segments, axis=2) / squared, 0.0, 1.0)
        gaps = offsets - fractions[..., None] * segments
        k = np.argmin(np.sum(gaps**2, axis=2), axis=1)
        fraction = fractions[np.arange(len(k)), k]
        nearest.append(starts[k] + fraction[:, None] * segments[k])
        places.append(k + fraction)
    return np.concatenate(nearest), np.concatenate(places)


@dataclass(frozen=True)
class PathDeviation:
    """
    *Description*

    How far a measured motion is from a path, whenever it got there.

    *Attributes*

    from_path: np.ndarray
        The distance of each measured point from the path (m).
    from_motion: np.ndarray
        The distance of points of the path, evenly spaced along it, from the measured
        motion (m). A motion that skips part of the path is far from that part, even if
        all of its own points are on the path.
    outward: np.ndarray
        For each measured point, the part of ``from_path`` in the path's plane:
        positive outside the rectangle, negative inside (m).
    distances: np.ndarray
        For each measured point, where along the path its nearest point is (m).
    headings: np.ndarray
        For each measured point, the path's heading there (rad), from 0 to 2*pi.
    """

    from_path: np.ndarray
    from_motion: np.ndarray
    outward: np.ndarray
    distances: np.ndarray
    headings: np.ndarray


def measure_deviation(
    path: CornerPathSpec, points: np.ndarray, spacing: float = 5e-4
) -> PathDeviation:
    """
    *Description*

    Compares a measured motion with the path's shape, ignoring time.

    *Parameters*

    points: np.ndarray
        The measured points in the arm's base frame, in order (m; one per row).
    spacing: float, optional
        The path is taken as straight between points this far apart (m).
    """
    points = np.atleast_2d(np.asarray(points, dtype=float))
    n = int(np.ceil(path.length / spacing))
    distances = np.linspace(0.0, path.length, n + 1)
    vertices = np.array([path.point(s) for s in distances])

    nearest, places = nearest_on_polyline(points, vertices)
    gaps = points - nearest
    along = places * distances[1]
    headings = np.array([path.in_plane(s)[1] for s in along])
    R = path.plane.R_BasePath.matrix()
    outward_directions = np.column_stack([np.sin(headings), -np.cos(headings)]) @ (
        R[:, :2].T
    )

    sampled = vertices[:: max(1, int(round(1e-3 / spacing)))]  # about every 1 mm
    return PathDeviation(
        from_path=np.linalg.norm(gaps, axis=1),
        from_motion=np.linalg.norm(
            sampled - nearest_on_polyline(sampled, points)[0], axis=1
        ),
        outward=np.sum(gaps * outward_directions, axis=1),
        distances=along,
        headings=headings,
    )


class CornerIKError(RuntimeError):
    """Raised when inverse kinematics cannot put the wrist on some point of the path."""


def solve_corner_ik(
    path: CornerPathSpec,
    plant: MultibodyPlant,
    wrist_frame: Frame,
    q_seed: np.ndarray,
    base_frame: Optional[Frame] = None,
    spacing: float = 2e-3,
) -> PiecewisePolynomial:
    """
    *Description*

    Finds joint positions that hold the wrist's full orientation fixed while its origin
    follows the path. The first point is solved with Drake's ``InverseKinematics``, and
    each next one with Newton's method from the one before, to about 1e-10 m and rad.
    (A looser solution leaves noise that differentiating twice turns into large joint
    accelerations.) Returns a periodic cubic spline of the joint positions over the
    distance along the path.

    It does not check joint limits; ``WristPathTrackingProduction`` does.

    *Parameters*

    plant: MultibodyPlant
        A finalized plant whose positions are exactly the arm's 6 joints.
    wrist_frame: Frame
        The frame that follows the path.
    q_seed: np.ndarray
        A configuration near the first point.
    base_frame: Frame, optional
        The arm's base frame, in which the path is given. Defaults to the world.
    spacing: float, optional
        How far apart the solved points are, at most (m). Each corner gets at least 24
        of them.

    *Raises*

    CornerIKError
        If some point cannot be reached, or the arm does not come back to where it
        started.
    """
    if plant.num_positions() != 6:
        raise ValueError(
            "Fixing the wrist's position and orientation needs an arm with 6 joints; "
            f"this one has {plant.num_positions()}."
        )
    base_frame = base_frame or plant.world_frame()
    R = path.plane.R_BaseWrist
    first = path.point(0.0)

    ik = InverseKinematics(plant)
    ik.AddPositionConstraint(wrist_frame, np.zeros(3), base_frame, first, first)
    ik.AddOrientationConstraint(base_frame, R, wrist_frame, RotationMatrix(), 0.0)
    ik.prog().AddQuadraticErrorCost(np.eye(6), q_seed, ik.q())
    ik.prog().SetInitialGuess(ik.q(), q_seed)
    result = Solve(ik.prog())
    if not result.is_success():
        raise CornerIKError(f"Could not reach the start, {np.round(first, 4)} m.")
    q = result.GetSolution(ik.q())

    context = plant.CreateDefaultContext()

    def refine(q: np.ndarray, X_target: RigidTransform) -> Optional[np.ndarray]:
        for _ in range(20):
            plant.SetPositions(context, q)
            X = plant.CalcRelativeTransform(context, base_frame, wrist_frame)
            turn = (X_target.rotation() @ X.rotation().inverse()).ToAngleAxis()
            error = np.append(
                turn.angle() * turn.axis(), X_target.translation() - X.translation()
            )
            if np.max(np.abs(error)) < 1e-10:
                return q
            J = plant.CalcJacobianSpatialVelocity(
                context,
                JacobianWrtVariable.kV,
                wrist_frame,
                np.zeros(3),
                base_frame,
                base_frame,
            )
            step = np.linalg.lstsq(J, error, rcond=1e-6)[0]
            if np.max(np.abs(step)) > 0.5:  # near a singularity
                return None
            q = q + step
        return None

    n = int(np.ceil(path.length / min(spacing, path.corner_length / 24)))
    distances = np.linspace(0.0, path.length, n + 1)
    solutions = []
    for s in distances:
        q = refine(q, RigidTransform(R, path.point(s)))
        if q is None:
            raise CornerIKError(
                f"Could not reach {np.round(path.point(s), 4)} m, {s:.3f} m along it."
            )
        solutions.append(q)
    if np.max(np.abs(solutions[-1] - solutions[0])) > 1e-6:
        raise CornerIKError("The arm does not come back to where it started.")
    solutions[-1] = solutions[0]
    return PiecewisePolynomial.CubicWithContinuousSecondDerivatives(
        distances, np.array(solutions).T, periodic_end_condition=True
    )
