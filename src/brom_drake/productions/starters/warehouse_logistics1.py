"""
A starter script for the WarehouseLogistics1 production (pick and place).

A UR10e on a pedestal picks a YCB sugar box out of a tote, carries it to the
shelf rack and places it in the placement region, without Meshcat. The grasp
comes from a simple top-down grasp selection algorithm, and the arm's moves
from brom_drake's built-in RRT-Connect planner. The script stops when the
pick-and-place script ends, then prints whether the box was placed.

To test your own algorithms, replace ``make_planner`` (it must return a
function ``(q_start, q_goal, is_colliding) -> plan``) and
``make_grasp_selection`` (it must return a grasp selection algorithm) below.

The first run downloads Drake's models (the YCB objects) from github.com and
caches them in ~/.cache/drake.
"""

from typing import List

import numpy as np
from pydrake.all import Box, Cylinder, RigidTransform, RotationMatrix, Simulator, Sphere

from brom_drake.all import (
    GRIPPER_FINGER_PADS,
    BidirectionalRRTConnectPlanner,
    BidirectionalRRTConnectPlannerConfig,
    GripperType,
    ObjectDescription,
    WarehouseLogistics1,
)

# Not exported by brom_drake.all: the sugar box's model URL, and the wrappers
# that add a clearance and a tilt limit to a planner's collision check.
from brom_drake.productions.pick_and_place import (
    with_collision_margin,
    with_tilt_limit,
)
from brom_drake.productions.pick_and_place.warehouse_logistics1 import SUGAR_BOX_URL

# Distance from the gripper's base frame to the center of its open finger pads,
# along the gripper's approach (z) axis. The fingers close along the gripper's y axis.
PAD_DEPTH = GRIPPER_FINGER_PADS[GripperType.Robotiq_2f_85].p_BaseGraspPoint_open[2]


def make_planner(production: WarehouseLogistics1):
    """
    Replace this with your own planner. Return a function
    ``(q_start, q_goal, is_colliding) -> plan``; the built-in RRT-Connect
    planner below lets the first run pass before you do.

    The production's collision check only reports overlaps with the scene,
    so this planner keeps a 5 mm margin from it (``with_collision_margin``).
    It returns the planner for the moves to the pre-grasp and pre-place
    configurations, and one for the carry that also keeps the held box
    within 5 degrees of upright (``with_tilt_limit``): a tilted box slips
    out of the gripper.
    """
    planner = BidirectionalRRTConnectPlanner(
        production.arm,
        production.plant,
        production.scene_graph,
        config=BidirectionalRRTConnectPlannerConfig(random_seed=23),
    )
    planning_algorithm = with_collision_margin(planner.plan, 0.005)
    carry_planning_algorithm = with_collision_margin(
        with_tilt_limit(planner.plan, production, np.deg2rad(5.0)), 0.005
    )
    return planning_algorithm, carry_planning_algorithm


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


def make_grasp_selection(production: WarehouseLogistics1):
    """
    Replace this with your own grasp selection algorithm. Return a function
    that takes the object's ObjectDescription and returns the waypoints of
    the gripper's base frame with respect to the object; the last one is the
    grasp pose.

    The one below comes straight down from above (in the world, using the
    object's orientation in the tote) and closes across the narrower
    horizontal side of the object's bounding box, with the finger pads
    2.5 cm below its top.
    """
    R_WorldObject = production.X_WorldObject.rotation()

    def top_down_grasp(object_description: ObjectDescription) -> List[RigidTransform]:
        geometry = object_description.geometry
        points_Object = np.vstack(
            [
                c.X_ObjectShape.multiply(_shape_corners(c.shape).T).T
                for c in geometry.collision_shapes
            ]
        )
        # The bounding box in a frame at the object's origin, with the world's axes
        points = (R_WorldObject.matrix() @ points_Object.T).T
        lo, hi = points.min(axis=0), points.max(axis=0)
        center = (lo + hi) / 2.0

        # Gripper z (approach) points down, gripper x along the world's -x, and
        # the fingers close along gripper y (the world's y). The gripper is
        # symmetric, so the yaw turned 180 degrees grasps the same way, but it
        # changes the arm's configurations: with the planner above, that yaw
        # dropped the sugar box during the carry.
        R_Gripper = RotationMatrix(np.diag([-1.0, 1.0, -1.0]))
        if hi[0] - lo[0] <= hi[1] - lo[1]:
            # Close along the world's x axis instead.
            R_Gripper = RotationMatrix.MakeZRotation(np.pi / 2.0) @ R_Gripper

        # Put the pads near the top of the object (no lower than its middle).
        p_Pads = np.array([center[0], center[1], max(center[2], hi[2] - 0.025)])
        approach = R_Gripper.col(2)

        # Back to the object's frame
        R_ObjectWorld = R_WorldObject.inverse()
        R_ObjectGripper = R_ObjectWorld @ R_Gripper
        X_ObjectGrasp = RigidTransform(
            R_ObjectGripper, R_ObjectWorld @ (p_Pads - PAD_DEPTH * approach)
        )
        X_ObjectPreGrasp = RigidTransform(
            R_ObjectGripper, R_ObjectWorld @ (p_Pads - (PAD_DEPTH + 0.1) * approach)
        )
        return [X_ObjectPreGrasp, X_ObjectGrasp]

    return top_down_grasp


def main():
    production = WarehouseLogistics1(
        path_to_object=SUGAR_BOX_URL,
        arm="ur10e",
        meshcat_port_number=None,  # headless
    )
    planning_algorithm, carry_planning_algorithm = make_planner(production)
    diagram, diagram_context = production.easy_cast_and_build(
        planning_algorithm,
        make_grasp_selection(production),
        with_watcher=False,
        carry_planning_algorithm=carry_planning_algorithm,
    )

    # Stops when the script ends (kDone with the box at rest, or kFailed)
    simulator = Simulator(diagram, diagram_context)
    production.add_termination_monitor(simulator)
    simulator.AdvanceTo(production.time_limit)
    placement_success = production.evaluate_placement(diagram_context)

    print(f"placement_success: {placement_success}")
    if production.failed_state is not None:
        print(f"The script failed in {production.failed_state.name}.")


if __name__ == "__main__":
    main()
