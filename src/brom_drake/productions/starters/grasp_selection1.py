"""
A starter script for the GraspSelection1 production (grasp selection).

It places a YCB gelatin box on the floor, picks a grasp with a simple
top-down grasp selection algorithm, attempts it with a Robotiq 2F-85 gripper
without Meshcat, and drops the floor away to see whether the box stays in
the gripper. To test your own algorithm, replace ``top_down_grasp`` below.

The first run downloads Drake's models (the YCB objects) from github.com and
caches them in ~/.cache/drake.
"""

from typing import List

import numpy as np
from pydrake.all import Box, Cylinder, RigidTransform, RotationMatrix, Simulator, Sphere

from brom_drake.all import (
    GRIPPER_FINGER_PADS,
    GraspSelection1,
    GripperType,
    ObjectDescription,
)

# Distance from the gripper's base frame to the center of its open finger pads,
# along the gripper's approach (z) axis. The fingers close along the gripper's y axis.
PAD_DEPTH = GRIPPER_FINGER_PADS[GripperType.Robotiq_2f_85].p_BaseGraspPoint_open[2]


def _shape_corners(shape) -> np.ndarray:
    """The 8 corners of a shape's bounding box, in the shape's frame."""
    if isinstance(shape, Box):
        half = np.array([shape.width(), shape.depth(), shape.height()]) / 2.0
    elif isinstance(shape, Cylinder):
        half = np.array([shape.radius(), shape.radius(), shape.length() / 2.0])
    elif isinstance(shape, Sphere):
        half = np.full(3, shape.radius())
    else:
        raise TypeError(f"Unexpected collision shape {shape}")
    signs = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
    return signs * half


def top_down_grasp(object_description: ObjectDescription) -> List[RigidTransform]:
    """
    Replace this with your own grasp selection algorithm. Return the
    waypoints of the gripper's base frame with respect to the object; the
    last one is the grasp pose.

    This one comes straight down from above and closes across the narrower
    horizontal side of the object's bounding box. It grasps every YCB object
    in GraspSelection1's scenario catalog.
    """
    geometry = object_description.geometry
    points = np.vstack(
        [
            c.X_ObjectShape.multiply(_shape_corners(c.shape).T).T
            for c in geometry.collision_shapes
        ]
    )
    lo, hi = points.min(axis=0), points.max(axis=0)
    center = (lo + hi) / 2.0

    # Gripper z (approach) points down; the fingers close along gripper y.
    R_ObjectGripper = RotationMatrix.MakeXRotation(np.pi)
    if hi[0] - lo[0] <= hi[1] - lo[1]:
        # Close along the object's x axis instead.
        R_ObjectGripper = RotationMatrix.MakeZRotation(np.pi / 2.0) @ R_ObjectGripper

    # Put the pads low on the object, but clear of the floor.
    p_ObjectPads = np.array([center[0], center[1], max(center[2], lo[2] + 0.04)])
    approach = R_ObjectGripper.col(2)
    X_ObjectGrasp = RigidTransform(R_ObjectGripper, p_ObjectPads - PAD_DEPTH * approach)
    X_ObjectPreGrasp = RigidTransform(
        R_ObjectGripper, p_ObjectPads - (PAD_DEPTH + 0.1) * approach
    )
    return [X_ObjectPreGrasp, X_ObjectGrasp]


def main():
    production = GraspSelection1(
        path_to_object="package://drake_models/ycb/009_gelatin_box.sdf",
        gripper_choice=GripperType.Robotiq_2f_85,
        grasp_gripper_command=np.array([0.9]),
        meshcat_port_number=None,  # headless
    )
    diagram, diagram_context = production.easy_cast_and_build(
        top_down_grasp,
        with_watcher=True,
    )

    simulator = Simulator(diagram, diagram_context)
    simulator.Initialize()
    simulator.AdvanceTo(production.config.script.total_time())


if __name__ == "__main__":
    main()
