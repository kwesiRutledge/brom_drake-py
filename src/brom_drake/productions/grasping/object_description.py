from dataclasses import dataclass
from typing import List, Tuple

import numpy as np
from pydrake.all import (
    AddMultibodyPlantSceneGraph,
    Box,
    Capsule,
    Cylinder,
    DiagramBuilder,
    Ellipsoid,
    Parser,
    RigidTransform,
    Role,
    RotationMatrix,
    Shape,
    Sphere,
)

from brom_drake.utils.model_files import resolve_model_path


@dataclass
class ObjectCollisionShape:
    """
    *Description*

    One of the collision shapes of an object.

    *Attributes*

    name: str
        The name of the geometry in the model of the object.

    shape: Shape
        The Drake shape (e.g., Box, Cylinder, Sphere, Mesh or Convex).

    X_ObjectShape: RigidTransform
        The pose of the shape with respect to the object frame. This is the same frame
        that a grasp selection algorithm should express the Gripper Frame's poses in.
    """

    name: str
    shape: Shape
    X_ObjectShape: RigidTransform


@dataclass
class ObjectGeometry:
    """
    *Description*

    The geometry of an object, as seen by the collision engine of the simulation.

    *Attributes*

    collision_shapes: List[ObjectCollisionShape]
        Each of the object's collision shapes and its pose in the object frame.
    """

    collision_shapes: List[ObjectCollisionShape]

    @classmethod
    def from_model_file(cls, path_to_object: str) -> "ObjectGeometry":
        """
        *Description*

        Loads a model into a temporary plant and collects its collision geometry.

        *Parameters*

        path_to_object: str
            The file path to the URDF/SDF of the object, or a Drake ``package://`` URL.
            The model must contain one body, which defines the object frame.

        *Returns*

        geometry: ObjectGeometry
            The object's geometry.
        """
        # Setup
        builder = DiagramBuilder()
        plant, scene_graph = AddMultibodyPlantSceneGraph(builder, time_step=0.0)

        # Load the model
        model_indices = Parser(plant=plant).AddModels(
            resolve_model_path(path_to_object)
        )
        if len(model_indices) != 1:
            raise ValueError(
                f"Expected {path_to_object} to contain one model; received {len(model_indices)}."
            )

        n_bodies = len(plant.GetBodyIndices(model_indices[0]))
        if n_bodies != 1:
            raise ValueError(
                f"Expected {path_to_object} to contain one body; received {n_bodies}."
            )

        plant.Finalize()

        # Collect the shapes. They are cloned because the originals are owned by the temporary SceneGraph.
        inspector = scene_graph.model_inspector()
        collision_shapes = [
            ObjectCollisionShape(
                name=inspector.GetName(geometry_id),
                shape=inspector.GetShape(geometry_id).Clone(),
                X_ObjectShape=inspector.GetPoseInFrame(geometry_id),
            )
            for geometry_id in inspector.GetAllGeometryIds(Role.kProximity)
        ]

        if len(collision_shapes) == 0:
            raise ValueError(f"{path_to_object} does not contain collision geometry.")

        return cls(collision_shapes=collision_shapes)

    def lowest_point_height(self, X_WorldObject: RigidTransform) -> float:
        """
        *Description*

        The height (world z) of the lowest point of the object's collision
        geometry when the object is at ``X_WorldObject``. To rest the object
        on a surface at height ``h``, raise it by ``h - lowest_point_height(X)``.

        *Parameters*

        X_WorldObject: RigidTransform
            The pose of the object frame in the world frame.

        *Returns*

        z_min: float
            The lowest world z of any collision shape.

        *Raises*

        TypeError
            If a collision shape is not a Box, Sphere, Cylinder, Capsule,
            Ellipsoid, Mesh or Convex.
        """
        return min(
            lowest_z_of_shape(shape.shape, X_WorldObject @ shape.X_ObjectShape)
            for shape in self.collision_shapes
        )

    def world_bounding_box(
        self, X_WorldObject: RigidTransform
    ) -> Tuple[np.ndarray, np.ndarray]:
        """
        *Description*

        The world-axis-aligned bounding box of the object's collision
        geometry when the object is at ``X_WorldObject``. Like
        :py:meth:`lowest_point_height`, it is exact for the primitive shapes
        and uses the convex hull of meshes.

        *Returns*

        lower, upper: Tuple[np.ndarray, np.ndarray]
            The box's lower and upper corners (x, y, z) in the world frame.
        """
        lower, upper = np.full(3, np.inf), np.full(3, -np.inf)
        for c in self.collision_shapes:
            X_WorldShape = X_WorldObject @ c.X_ObjectShape
            for i in range(3):
                lower[i] = min(
                    lower[i],
                    lowest_z_of_shape(
                        c.shape, RigidTransform(_AXIS_TO_Z[i]) @ X_WorldShape
                    ),
                )
                upper[i] = max(
                    upper[i],
                    -lowest_z_of_shape(
                        c.shape, RigidTransform(_AXIS_TO_MINUS_Z[i]) @ X_WorldShape
                    ),
                )
        return lower, upper


#: Rotations that turn each world axis into world z (so the lowest z gives the
#: lower bound along it) and into -z (for the upper bound)
_AXIS_TO_Z = (
    RotationMatrix.MakeYRotation(-np.pi / 2),
    RotationMatrix.MakeXRotation(np.pi / 2),
    RotationMatrix(),
)
_AXIS_TO_MINUS_Z = (
    RotationMatrix.MakeYRotation(np.pi / 2),
    RotationMatrix.MakeXRotation(-np.pi / 2),
    RotationMatrix.MakeXRotation(np.pi),
)


def lowest_z_of_shape(shape: Shape, X_WorldShape: RigidTransform) -> float:
    """
    *Description*

    The lowest world z coordinate of a Drake shape at the given pose.

    Meshes and Convex shapes use their convex hull. Primitive shapes
    (Box, Cylinder, Sphere, Capsule, Ellipsoid), which YCB models use for
    collision, are handled exactly.

    *Parameters*

    shape: Shape
        The shape.

    X_WorldShape: RigidTransform
        The pose of the shape's frame in the world.

    *Returns*

    min_z: float
        The smallest z coordinate of any point of the shape, in the world frame.
    """
    p_z = X_WorldShape.translation()[2]
    # Row z of the rotation: how much each of the shape's axes points up.
    R_z = X_WorldShape.rotation().matrix()[2, :]

    if isinstance(shape, Box):
        half_size = np.array([shape.width(), shape.depth(), shape.height()]) / 2.0
        return p_z - float(np.abs(R_z) @ half_size)
    if isinstance(shape, Sphere):
        return p_z - shape.radius()
    if isinstance(shape, Cylinder):
        # The lowest point is on the rim of the lower end cap.
        axis_z = abs(R_z[2])
        rim = shape.radius() * np.sqrt(max(0.0, 1.0 - axis_z**2))
        return p_z - axis_z * shape.length() / 2.0 - rim
    if isinstance(shape, Capsule):
        return p_z - abs(R_z[2]) * shape.length() / 2.0 - shape.radius()
    if isinstance(shape, Ellipsoid):
        semi_axes = np.array([shape.a(), shape.b(), shape.c()])
        return p_z - float(np.linalg.norm(R_z * semi_axes))
    if hasattr(shape, "GetConvexHull"):
        hull = shape.GetConvexHull()
        vertices = np.array([hull.vertex(i) for i in range(hull.num_vertices())])
        return float(np.min(X_WorldShape.multiply(vertices.T)[2, :]))

    raise TypeError(
        f"Cannot find the lowest point of a {type(shape).__name__} shape; "
        + "use a Box, Cylinder, Sphere, Capsule, Ellipsoid, Mesh or Convex."
    )


@dataclass
class ObjectDescription:
    """
    *Description*

    Everything that a grasp selection algorithm can know about the object being grasped.

    *Attributes*

    path_to_object: str
        The file path to the URDF/SDF of the object. This tells the algorithm which
        object it is grasping on purpose: GraspSelection1 is the "easiest case" grasp,
        where the selector may know the object's identity and model.
        When the production was given a ``package://`` URL, this is the resolved file.

    geometry: ObjectGeometry
        The object's geometry.
    """

    path_to_object: str
    geometry: ObjectGeometry

    @classmethod
    def from_model_file(cls, path_to_object: str) -> "ObjectDescription":
        """
        *Description*

        Creates the description of the object in a model file.

        *Parameters*

        path_to_object: str
            The file path to the URDF/SDF of the object, or a Drake ``package://`` URL
            (stored resolved to a file).

        *Returns*

        description: ObjectDescription
            The description of the object.
        """
        resolved_path = resolve_model_path(path_to_object)
        return cls(
            path_to_object=resolved_path,
            geometry=ObjectGeometry.from_model_file(resolved_path),
        )
