"""
Where a pick-and-place task may leave its object.

A :py:class:`PlacementRegion` is a set of positions for the object's origin
(an ``HPolyhedron`` in the world frame), plus the orientations the object may
rest in. By default every orientation is allowed: the object may rest on any
of its stable faces (:py:meth:`PlacementRegion.stable_faces`), at any yaw::

    region = PlacementRegion.box_on_shelf(
        center=np.array([0.0, 0.55, 1.01]), size=np.array([0.30, 0.20, 0.12])
    )
    for X_WorldObject in region.candidate_poses(geometry, X_ObjectGripper_grasp):
        ...  # try to place the object here

    region.placed(X_WorldObject_final, speed_history)  # at rest, inside?
"""

from dataclasses import dataclass, field
from typing import (
    TYPE_CHECKING,
    Dict,
    Iterator,
    List,
    Optional,
    Sequence,
    Tuple,
)

import numpy as np
from pydrake.all import (
    Box,
    Capsule,
    Cylinder,
    Ellipsoid,
    HPolyhedron,
    RandomGenerator,
    RigidTransform,
    RollPitchYaw,
    RotationMatrix,
    Sphere,
)
from scipy.optimize import linprog
from scipy.spatial import ConvexHull

if TYPE_CHECKING:  # Imported only for type hints, to avoid a circular import.
    from brom_drake.productions.grasping.object_description import ObjectGeometry

#: Points used to approximate round shapes (spheres, cylinders, ...) when
#: computing the convex hull of an object.
_N_ROUND_SAMPLES = 24

#: Shapes smaller than this (m) are treated as points (e.g., the tiny corner
#: spheres some YCB models carry for contact).
_POINT_SHAPE_SIZE = 1e-4

#: Tolerances (m and unitless) for merging the hull's triangles into faces.
_PLANE_TOLERANCE = 1e-6

#: How far (m) the gripper's base may be below the object's center of mass
#: before a face is ruled out (see ``PlacementRegion.faces_ruled_out_by_grasp``).
_BASE_BELOW_CENTER_TOLERANCE = 5e-3


@dataclass
class RestingFace:
    """
    *Description*

    A face of an object's convex hull that the object can rest on.

    *Attributes*

    index: int
        The face's index in the list from ``PlacementRegion.stable_faces``.

    normal_Object: np.ndarray
        The face's outward unit normal, in the object frame.

    vertices_Object: np.ndarray
        The face's corners (N x 3), in the object frame.

    R_WorldObject: RotationMatrix
        An orientation of the object with this face down (its normal along
        world -z). This is the face's "zero yaw"; turning it about world z
        keeps the face down.

    rest_height: float
        The height of the object's origin above the surface it rests on, when
        it rests on this face.

    area: float
        The face's area (m^2).
    """

    index: int
    normal_Object: np.ndarray
    vertices_Object: np.ndarray
    R_WorldObject: RotationMatrix
    rest_height: float
    area: float

    def R_WorldObject_at_yaw(self, yaw: float) -> RotationMatrix:
        """The orientation with this face down, turned by ``yaw`` about world z."""
        return RotationMatrix.MakeZRotation(yaw) @ self.R_WorldObject


@dataclass
class PlacementCandidate:
    """
    *Description*

    One place pose suggested by ``PlacementRegion.candidate_poses``.

    *Attributes*

    X_WorldObject: RigidTransform
        The object's pose when released (``drop_clearance`` above the surface).

    face: RestingFace
        The face the object rests on.

    yaw: float
        The yaw (about world z) applied to the face's zero-yaw orientation.
    """

    X_WorldObject: RigidTransform
    face: RestingFace
    yaw: float


@dataclass
class PlacementRegion:
    """
    *Description*

    Where an object may end up: positions for its origin, and the faces and
    yaws it may rest in. By default every stable face and every yaw is
    allowed, and success only needs the object to come to rest inside the
    region (:py:meth:`placed`).

    *Attributes*

    positions: HPolyhedron
        Where the object's origin may be, in the world frame.

    support_height: float
        The height of the surface the object rests on (e.g., a shelf's top).

    allowed_faces: Sequence[int], optional
        Indices (into ``stable_faces(geometry)``) of the faces the object may
        rest on. None (the default) allows every stable face.

    yaw_range: Tuple[float, float], optional
        The yaws (about world z) the object may have on each face, by default
        any yaw.

    n_yaw_samples: int, optional
        How many yaws ``candidate_poses`` tries per face, evenly spaced over
        ``yaw_range``, by default 12.

    rest_speed: float, optional
        Below this speed (m/s) the object counts as at rest, by default 0.01.

    rest_duration: float, optional
        How long (s) the object must stay below ``rest_speed``, by default 0.5.

    drop_clearance: float, optional
        How far (m) above the surface the object is when it is released, by
        default 0.01.
    """

    positions: HPolyhedron
    support_height: float
    allowed_faces: Optional[Sequence[int]] = None
    yaw_range: Tuple[float, float] = (-np.pi, np.pi)
    n_yaw_samples: int = 12
    rest_speed: float = 0.01
    rest_duration: float = 0.5
    drop_clearance: float = 0.01
    _box: Optional[Tuple[np.ndarray, np.ndarray]] = field(default=None, repr=False)

    def __post_init__(self):
        if self.positions.ambient_dimension() != 3:
            raise ValueError(
                "positions must be a 3D HPolyhedron; received one of dimension "
                f"{self.positions.ambient_dimension()}."
            )
        if not self.positions.IsBounded():
            raise ValueError("positions must be bounded.")
        lo, hi = self.yaw_range
        if not hi >= lo:
            raise ValueError(
                f"yaw_range must be (low, high); received {self.yaw_range}."
            )
        if self.n_yaw_samples < 1:
            raise ValueError(
                f"n_yaw_samples must be at least 1; received {self.n_yaw_samples}."
            )

    # ------------------------------------------------------------------
    # Construction
    # ------------------------------------------------------------------

    @classmethod
    def box_on_shelf(
        cls, center: Sequence[float], size: Sequence[float], **kwargs
    ) -> "PlacementRegion":
        """
        *Description*

        An axis-aligned box of positions, resting on a surface at the box's
        bottom (``support_height = center z - size z / 2``).

        *Parameters*

        center: Sequence[float]
            The box's center (x, y, z) in the world frame.

        size: Sequence[float]
            The box's size (x, y, z). Its height must fit the object's origin
            on every face you allow (see ``RestingFace.rest_height``), plus
            ``drop_clearance``.

        **kwargs
            Any other field of ``PlacementRegion``.
        """
        center = np.asarray(center, dtype=float)
        size = np.asarray(size, dtype=float)
        if center.shape != (3,) or size.shape != (3,):
            raise ValueError("center and size must each have 3 values (x, y, z).")
        if np.any(size <= 0.0):
            raise ValueError(f"size must be positive; received {size.tolist()}.")
        lo, hi = center - size / 2.0, center + size / 2.0
        return cls(
            positions=HPolyhedron.MakeBox(lo, hi),
            support_height=float(lo[2]),
            _box=(lo, hi),
            **kwargs,
        )

    @classmethod
    def from_positions(
        cls,
        positions: HPolyhedron,
        support_height: Optional[float] = None,
        **kwargs,
    ) -> "PlacementRegion":
        """
        *Description*

        A region from positions alone (e.g., an existing goal ``HPolyhedron``),
        with every face and yaw allowed unless ``kwargs`` say otherwise.

        *Parameters*

        positions: HPolyhedron
            Where the object's origin may be, in the world frame.

        support_height: float, optional
            The height of the surface the object rests on. By default (None),
            the bottom of ``positions`` (the lowest z of its bounding box).

        **kwargs
            Any other field of ``PlacementRegion``.
        """
        region = cls(positions=positions, support_height=0.0, **kwargs)
        if support_height is None:
            support_height = float(region.bounding_box()[0][2])
        region.support_height = float(support_height)
        return region

    @property
    def box(self) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """The (lower, upper) corners, if the region was made by ``box_on_shelf``."""
        return self._box

    def bounding_box(self) -> Tuple[np.ndarray, np.ndarray]:
        """
        *Description*

        The (lower, upper) corners of the smallest axis-aligned box that
        contains ``positions``.
        """
        if self._box is not None:
            return self._box[0].copy(), self._box[1].copy()
        A, b = self.positions.A(), self.positions.b()
        lower, upper = np.zeros(3), np.zeros(3)
        for axis in range(3):
            cost = np.zeros(3)
            cost[axis] = 1.0
            for sign, out in ((1.0, lower), (-1.0, upper)):
                result = linprog(sign * cost, A_ub=A, b_ub=b, bounds=[(None, None)] * 3)
                out[axis] = result.x[axis]
        return lower, upper

    # ------------------------------------------------------------------
    # The object's faces
    # ------------------------------------------------------------------

    @staticmethod
    def stable_faces(
        geometry: "ObjectGeometry", p_ObjectCom: Optional[Sequence[float]] = None
    ) -> List[RestingFace]:
        """
        *Description*

        The faces of the object's convex hull that it can rest on: those
        where its center of mass projects inside the face. A box gives six.

        The faces are sorted by area (largest first), then by their normals,
        so their indices are the same every time.

        *Parameters*

        geometry: ObjectGeometry
            The object's collision geometry.

        p_ObjectCom: Sequence[float], optional
            The object's center of mass in the object frame. By default, the
            centroid of the convex hull (as for a solid of constant density).

        *Returns*

        faces: List[RestingFace]
            The stable faces.
        """
        points = _hull_points(geometry)
        hull = ConvexHull(points)
        com = (
            _hull_centroid(points, hull)
            if p_ObjectCom is None
            else np.asarray(p_ObjectCom, dtype=float)
        )

        # Merge the hull's triangles into planar faces.
        planes: List[Tuple[np.ndarray, float, set]] = []
        for equation, simplex in zip(hull.equations, hull.simplices):
            normal, offset = equation[:3], equation[3]
            for plane_normal, plane_offset, vertex_ids in planes:
                if (
                    np.dot(plane_normal, normal) > 1.0 - _PLANE_TOLERANCE
                    and abs(plane_offset - offset) < _PLANE_TOLERANCE
                ):
                    vertex_ids.update(simplex.tolist())
                    break
            else:
                planes.append((normal, offset, set(simplex.tolist())))

        faces = []
        for normal, offset, vertex_ids in planes:
            vertices = points[sorted(vertex_ids)]
            polygon, area = _face_polygon(vertices, normal)
            # The center of mass, projected along the normal onto the face
            p_projected = com - (np.dot(normal, com) + offset) * normal
            if not _inside_polygon(p_projected, polygon, normal):
                continue
            R_WorldObject = _face_down_rotation(normal)
            rest_height = -float(np.min((R_WorldObject.matrix() @ points.T)[2, :]))
            faces.append(
                RestingFace(
                    index=-1,
                    normal_Object=normal,
                    vertices_Object=polygon,
                    R_WorldObject=R_WorldObject,
                    rest_height=rest_height,
                    area=area,
                )
            )

        faces.sort(key=lambda f: (-round(f.area, 8), *np.round(-f.normal_Object, 6)))
        for ii, face in enumerate(faces):
            face.index = ii
        return faces

    @staticmethod
    def face_down(
        faces: Sequence[RestingFace], R_WorldObject: RotationMatrix
    ) -> RestingFace:
        """
        *Description*

        The face that points most nearly down when the object has the
        orientation ``R_WorldObject`` (e.g., the face it sits on in a tote).
        """
        down = np.array([0.0, 0.0, -1.0])
        R = R_WorldObject.matrix()
        return max(faces, key=lambda f: float(np.dot(R @ f.normal_Object, down)))

    @staticmethod
    def faces_ruled_out_by_grasp(
        geometry: "ObjectGeometry",
        faces: Sequence[RestingFace],
        X_ObjectGripper_grasp: RigidTransform,
        p_GripperGraspPoint: Sequence[float],
        closing_axis: str,
        p_ObjectCom: Optional[Sequence[float]] = None,
    ) -> Dict[int, str]:
        """
        *Description*

        The faces the object can never be placed on with this grasp, which
        stays fixed while the object is carried:

        - a face a finger pad touches (the finger would be trapped between
          the object and the surface), and
        - a face that would put the gripper's base below the object's center
          of mass (the gripper would have to reach from under the surface).

        *Parameters*

        geometry: ObjectGeometry
            The object's collision geometry.

        faces: Sequence[RestingFace]
            The object's stable faces (from ``stable_faces``).

        X_ObjectGripper_grasp: RigidTransform
            The pose of the gripper's base relative to the object at the grasp.

        p_GripperGraspPoint: Sequence[float]
            The point between the finger pads, in the gripper base's frame
            (e.g., ``GRIPPER_FINGER_PADS[...].p_BaseGraspPoint_open``).

        closing_axis: str
            The axis of the gripper base's frame (``"x"``, ``"y"`` or ``"z"``)
            along which the pads close.

        p_ObjectCom: Sequence[float], optional
            The object's center of mass, by default the hull's centroid.

        *Returns*

        ruled_out: Dict[int, str]
            For each face ruled out, its index and the reason.
        """
        points = _hull_points(geometry)
        hull = ConvexHull(points)
        com = (
            _hull_centroid(points, hull)
            if p_ObjectCom is None
            else np.asarray(p_ObjectCom, dtype=float)
        )

        axis = "xyz".index(closing_axis)
        R_ObjectGripper = X_ObjectGripper_grasp.rotation().matrix()
        d_closing = R_ObjectGripper[:, axis]
        p_grasp = X_ObjectGripper_grasp.multiply(np.asarray(p_GripperGraspPoint))
        p_base = X_ObjectGripper_grasp.translation()

        # The faces the pads touch: where the closing axis, from the grasp
        # point, leaves the hull in each direction.
        touched = []
        for direction in (d_closing, -d_closing):
            exit_normal = _exit_normal(hull, p_grasp, direction)
            if exit_normal is not None:
                touched.append(exit_normal)

        ruled_out = {}
        for face in faces:
            if any(np.dot(face.normal_Object, n) > 1.0 - 1e-6 for n in touched):
                ruled_out[face.index] = "a finger pad touches this face"
                continue
            R = face.R_WorldObject.matrix()
            if (R @ p_base)[2] < (R @ com)[2] - _BASE_BELOW_CENTER_TOLERANCE:
                ruled_out[face.index] = (
                    "the gripper's base would be below the object's center"
                )
        return ruled_out

    # ------------------------------------------------------------------
    # Place poses
    # ------------------------------------------------------------------

    def yaw_samples(self) -> np.ndarray:
        """The yaws ``candidate_poses`` tries on each face."""
        lo, hi = self.yaw_range
        full_turn = hi - lo >= 2.0 * np.pi - 1e-9
        return np.linspace(lo, hi, self.n_yaw_samples, endpoint=not full_turn)

    def candidate_poses(
        self,
        geometry: "ObjectGeometry",
        X_ObjectGripper_grasp: RigidTransform,
        faces: Optional[Sequence[RestingFace]] = None,
        ruled_out: Optional[Dict[int, str]] = None,
        R_WorldObject_start: Optional[RotationMatrix] = None,
        n_positions: int = 4,
        seed: int = 0,
    ) -> Iterator[PlacementCandidate]:
        """
        *Description*

        Place poses to try, in order. The first position is the x-y center
        of the region (see ``center``); the rest are uniform samples of it. At each
        position, every allowed face (except those in ``ruled_out``) and yaw
        sample is tried, with the origin at the face's rest height plus
        ``drop_clearance``. Poses whose origin is outside the region are
        skipped.

        The orientations are tried in this order: the face the object starts
        on (``R_WorldObject_start``) first, then by how far the gripper must
        turn from its orientation at the grasp.

        *Parameters*

        geometry: ObjectGeometry
            The object's collision geometry.

        X_ObjectGripper_grasp: RigidTransform
            The pose of the gripper's base relative to the object at the grasp.

        faces: Sequence[RestingFace], optional
            The object's stable faces, by default ``stable_faces(geometry)``.

        ruled_out: Dict[int, str], optional
            Faces to skip (e.g., from ``faces_ruled_out_by_grasp``).

        R_WorldObject_start: RotationMatrix, optional
            The object's orientation before it is picked up. By default, the
            identity.

        n_positions: int, optional
            How many positions to try, by default 4.

        seed: int, optional
            The seed for the position samples, by default 0.

        *Yields*

        candidate: PlacementCandidate
            A place pose, with its face and yaw.
        """
        if faces is None:
            faces = self.stable_faces(geometry)
        ruled_out = {} if ruled_out is None else ruled_out
        if R_WorldObject_start is None:
            R_WorldObject_start = RotationMatrix()

        allowed = [
            face
            for face in faces
            if (self.allowed_faces is None or face.index in self.allowed_faces)
            and face.index not in ruled_out
        ]
        start_face = self.face_down(faces, R_WorldObject_start)
        R_WorldGripper_start = R_WorldObject_start @ X_ObjectGripper_grasp.rotation()

        orientations = []
        for face in allowed:
            for yaw in self.yaw_samples():
                R_WorldObject = face.R_WorldObject_at_yaw(yaw)
                R_WorldGripper = R_WorldObject @ X_ObjectGripper_grasp.rotation()
                turn = _rotation_angle(R_WorldGripper_start.inverse() @ R_WorldGripper)
                orientations.append(
                    (face.index != start_face.index, turn, face, yaw, R_WorldObject)
                )
        orientations.sort(key=lambda o: (o[0], o[1], o[2].index, o[3]))

        for p_xy in self._position_samples(n_positions, seed):
            for _, _, face, yaw, R_WorldObject in orientations:
                z = self.support_height + face.rest_height + self.drop_clearance
                X = RigidTransform(R_WorldObject, np.array([*p_xy, z]))
                if self.contains(X):
                    yield PlacementCandidate(X_WorldObject=X, face=face, yaw=yaw)

    def center(self) -> np.ndarray:
        """
        *Description*

        The region's center: the middle of the box for a region made by
        ``box_on_shelf``, else the Chebyshev center of ``positions``.
        """
        if self._box is not None:
            return (self._box[0] + self._box[1]) / 2.0
        return self.positions.ChebyshevCenter()

    def _position_samples(self, n: int, seed: int) -> Iterator[np.ndarray]:
        center = self.center()
        yield center[:2]
        generator = RandomGenerator(seed)
        sample = center
        for _ in range(n - 1):
            sample = self.positions.UniformSample(generator, sample)
            yield sample[:2]

    # ------------------------------------------------------------------
    # Checks
    # ------------------------------------------------------------------

    def contains(self, X_WorldObject: RigidTransform, tol: float = 1e-9) -> bool:
        """
        *Description*

        Whether the object's origin is inside the region. Any orientation
        counts.
        """
        return bool(self.positions.PointInSet(X_WorldObject.translation(), tol))

    def at_rest(self, speed_history: Sequence[Tuple[float, float]]) -> bool:
        """
        *Description*

        Whether the object has stayed below ``rest_speed`` for the last
        ``rest_duration`` seconds.

        *Parameters*

        speed_history: Sequence[Tuple[float, float]]
            (time, speed) samples, oldest first.
        """
        if len(speed_history) == 0:
            return False
        times = np.array([t for t, _ in speed_history], dtype=float)
        speeds = np.array([s for _, s in speed_history], dtype=float)
        t_end = times[-1]
        if t_end - times[0] < self.rest_duration:
            return False
        recent = times >= t_end - self.rest_duration
        return bool(np.all(speeds[recent] < self.rest_speed))

    def placed(
        self,
        X_WorldObject: RigidTransform,
        speed_history: Sequence[Tuple[float, float]],
    ) -> bool:
        """
        *Description*

        Whether the object is placed: at rest (``at_rest``) with its origin
        inside the region (``contains``). It need not stay upright.

        *Parameters*

        X_WorldObject: RigidTransform
            The object's latest pose.

        speed_history: Sequence[Tuple[float, float]]
            (time, speed) samples of the object's speed, oldest first.
        """
        return self.at_rest(speed_history) and self.contains(X_WorldObject)


# ----------------------------------------------------------------------
# Helpers
# ----------------------------------------------------------------------


def _hull_points(geometry: "ObjectGeometry") -> np.ndarray:
    """Points (N x 3, object frame) whose convex hull is the object's hull."""
    points = []
    for collision_shape in geometry.collision_shapes:
        local = _shape_points(collision_shape.shape)
        points.append(collision_shape.X_ObjectShape.multiply(local.T).T)
    return np.vstack(points)


def _shape_points(shape) -> np.ndarray:
    """Points (N x 3, shape frame) whose convex hull covers the shape."""
    if isinstance(shape, Box):
        half = np.array([shape.width(), shape.depth(), shape.height()]) / 2.0
        signs = np.array(np.meshgrid([-1, 1], [-1, 1], [-1, 1])).reshape(3, -1).T
        return signs * half

    angles = np.linspace(0.0, 2.0 * np.pi, _N_ROUND_SAMPLES, endpoint=False)
    circle = np.column_stack([np.cos(angles), np.sin(angles), np.zeros_like(angles)])
    if isinstance(shape, Sphere):
        if shape.radius() < _POINT_SHAPE_SIZE:
            return np.zeros((1, 3))
        return shape.radius() * _sphere_directions()
    if isinstance(shape, Ellipsoid):
        return _sphere_directions() * np.array([shape.a(), shape.b(), shape.c()])
    if isinstance(shape, Cylinder):
        r, h = shape.radius(), shape.length() / 2.0
        return np.vstack([r * circle + [0, 0, h], r * circle - [0, 0, h]])
    if isinstance(shape, Capsule):
        r, h = shape.radius(), shape.length() / 2.0
        caps = r * _sphere_directions()
        return np.vstack([caps + [0, 0, h], caps - [0, 0, h]])
    if hasattr(shape, "GetConvexHull"):
        hull = shape.GetConvexHull()
        return np.array([hull.vertex(i) for i in range(hull.num_vertices())])
    raise TypeError(
        f"Cannot find the convex hull of a {type(shape).__name__} shape; "
        + "use a Box, Cylinder, Sphere, Capsule, Ellipsoid, Mesh or Convex."
    )


def _sphere_directions() -> np.ndarray:
    """Unit directions spread over a sphere (latitude-longitude grid)."""
    directions = [[0.0, 0.0, 1.0], [0.0, 0.0, -1.0]]
    for polar in np.linspace(0.0, np.pi, 8)[1:-1]:
        for azimuth in np.linspace(0.0, 2.0 * np.pi, _N_ROUND_SAMPLES, endpoint=False):
            directions.append(
                [
                    np.sin(polar) * np.cos(azimuth),
                    np.sin(polar) * np.sin(azimuth),
                    np.cos(polar),
                ]
            )
    return np.array(directions)


def _hull_centroid(points: np.ndarray, hull: ConvexHull) -> np.ndarray:
    """The centroid of the solid convex hull (constant density)."""
    reference = points[hull.vertices].mean(axis=0)
    total_volume = 0.0
    weighted = np.zeros(3)
    for simplex in hull.simplices:
        a, b, c = points[simplex]
        volume = (
            abs(np.dot(a - reference, np.cross(b - reference, c - reference))) / 6.0
        )
        total_volume += volume
        weighted += volume * (a + b + c + reference) / 4.0
    return weighted / total_volume


def _face_polygon(vertices: np.ndarray, normal: np.ndarray) -> Tuple[np.ndarray, float]:
    """The face's corners in order around it (2D hull in its plane), and its area."""
    u, v = _plane_axes(normal)
    uv = np.column_stack([vertices @ u, vertices @ v])
    if len(vertices) < 3:
        return vertices, 0.0
    polygon_hull = ConvexHull(uv)
    return vertices[polygon_hull.vertices], float(polygon_hull.volume)


def _plane_axes(normal: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    helper = np.array([1.0, 0.0, 0.0])
    if abs(np.dot(helper, normal)) > 0.9:
        helper = np.array([0.0, 1.0, 0.0])
    u = np.cross(normal, helper)
    u /= np.linalg.norm(u)
    return u, np.cross(normal, u)


def _inside_polygon(point: np.ndarray, polygon: np.ndarray, normal: np.ndarray) -> bool:
    """Whether ``point`` (on the face's plane) is strictly inside the face."""
    if len(polygon) < 3:
        return False
    n = len(polygon)
    signs = []
    for ii in range(n):
        a, b = polygon[ii], polygon[(ii + 1) % n]
        signs.append(np.dot(np.cross(b - a, point - a), normal))
    signs = np.array(signs)
    margin = 1e-9
    return bool(np.all(signs > margin) or np.all(signs < -margin))


def _face_down_rotation(normal: np.ndarray) -> RotationMatrix:
    """The smallest rotation that turns ``normal`` (object frame) to world -z."""
    down = np.array([0.0, 0.0, -1.0])
    axis = np.cross(normal, down)
    sin_angle = np.linalg.norm(axis)
    cos_angle = float(np.dot(normal, down))
    if sin_angle < 1e-12:
        if cos_angle > 0:
            return RotationMatrix()
        return RotationMatrix(RollPitchYaw(np.pi, 0.0, 0.0))
    axis /= sin_angle
    K = np.array(
        [
            [0.0, -axis[2], axis[1]],
            [axis[2], 0.0, -axis[0]],
            [-axis[1], axis[0], 0.0],
        ]
    )
    R = np.eye(3) + sin_angle * K + (1.0 - cos_angle) * (K @ K)
    return RotationMatrix(R)


def _exit_normal(
    hull: ConvexHull, point: np.ndarray, direction: np.ndarray
) -> Optional[np.ndarray]:
    """The outward normal of the hull face where the ray from ``point`` leaves it."""
    best_t, best_normal = np.inf, None
    for equation in hull.equations:
        normal, offset = equation[:3], equation[3]
        rate = np.dot(normal, direction)
        if rate <= 1e-12:
            continue
        t = -(np.dot(normal, point) + offset) / rate
        if t < best_t:
            best_t, best_normal = t, normal
    return best_normal


def _rotation_angle(R: RotationMatrix) -> float:
    """The angle (rad) of a rotation."""
    return float(R.ToAngleAxis().angle())
