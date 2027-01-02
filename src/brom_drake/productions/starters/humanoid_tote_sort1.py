"""
A starter script for the HumanoidToteSort1 production (tote-to-tote pick and
place with a humanoid, in a warehouse).

A Unitree G1, standing at a work cart, picks a part (the orange block) out of
the grey pick tote with its right hand (a Dex1-1 gripper) and puts it down in
the blue place tote, without Meshcat. The grasp comes from a simple top-down
grasp selection algorithm, and the arm's moves from brom_drake's built-in
RRT-Connect planner, which steers around the totes' walls. The script stops
when the pick-and-place script ends, then prints whether the part was placed
and the run's metrics.

Pass ``--video`` to also record the run from the production's default
cameras, lit with ``RenderSettings.warehouse()``, into ``brom/videos``.

To test your own algorithms, replace ``make_planner`` (it must return a
function ``(q_start, q_goal, is_colliding) -> plan``) and
``make_grasp_selection`` (it must return a grasp selection algorithm) below.
"""

import sys
from typing import List

import numpy as np
from pydrake.all import Box, Cylinder, RigidTransform, RotationMatrix, Simulator, Sphere

from brom_drake.all import (
    GRIPPER_FINGER_PADS,
    BidirectionalRRTConnectPlanner,
    BidirectionalRRTConnectPlannerConfig,
    GripperType,
    HUMANOID_TOTE_SORT1_METRICS,
    HumanoidToteSort1,
    ObjectDescription,
    RenderSettings,
)

# Not exported by brom_drake.all: the wrappers that add a clearance and a tilt
# limit to a planner's collision check.
from brom_drake.productions.pick_and_place import (
    with_collision_margin,
    with_tilt_limit,
)

# Saphira reports and compares these on every pull request (see its custom metrics
# guide): how to compare each metric, and the function that returns them.
SAPHIRA_METRICS = HUMANOID_TOTE_SORT1_METRICS


def saphira_metrics(production: HumanoidToteSort1) -> dict:
    return production.metrics()


# Distance from the Dex1-1's grasp frame to the point between its open fingers,
# along the gripper's approach (z) axis. The fingers close along its y axis.
PAD_DEPTH = GRIPPER_FINGER_PADS[GripperType.Unitree_Dex1_1].p_BaseGraspPoint_open[2]

# The planner gives up on a move after this many iterations, so a start or
# region it cannot connect fails (in well under a minute) instead of hanging.
# Scenarios that plan take up to about 2,500.
MAX_PLANNER_ITERATIONS = 10_000


def make_planner(production: HumanoidToteSort1):
    """
    Replace this with your own planner. Return a function
    ``(q_start, q_goal, is_colliding) -> plan``; the built-in RRT-Connect
    planner below lets the first run pass before you do.

    The production's collision check only reports overlaps with the scene,
    so this planner keeps a 5 mm margin from it (``with_collision_margin``).
    It returns the planner for the moves to the pre-grasp and pre-place
    configurations, and one for the carry that also keeps the held part
    within 5 degrees of upright (``with_tilt_limit``).
    """
    planner = BidirectionalRRTConnectPlanner(
        production.arm,
        production.plant,
        production.scene_graph,
        config=BidirectionalRRTConnectPlannerConfig(
            random_seed=23, max_iterations=MAX_PLANNER_ITERATIONS
        ),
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


def make_grasp_selection(production: HumanoidToteSort1):
    """
    Replace this with your own grasp selection algorithm. Return a function
    that takes the object's ObjectDescription and returns the waypoints of
    the gripper's grasp frame with respect to the object; the last one is the
    grasp pose.

    The one below comes straight down from above (in the world, using the
    object's orientation in the tote), 8 cm above the grasp first, and
    closes across the object's center with the point between the fingers
    3 cm below its top.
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

        # The grasp frame's z (approach) points down, its x along the world's x,
        # and the fingers close along its y (the world's -y). (Turned half a
        # turn, the G1's wrist cannot reach the grasp pointing down.)
        R_Gripper = RotationMatrix(np.diag([1.0, -1.0, -1.0]))
        p_Pads = np.array([center[0], center[1], max(center[2], hi[2] - 0.03)])
        approach = R_Gripper.col(2)

        # Back to the object's frame
        R_ObjectWorld = R_WorldObject.inverse()
        R_ObjectGripper = R_ObjectWorld @ R_Gripper
        X_ObjectGrasp = RigidTransform(
            R_ObjectGripper, R_ObjectWorld @ (p_Pads - PAD_DEPTH * approach)
        )
        X_ObjectPreGrasp = RigidTransform(
            R_ObjectGripper, R_ObjectWorld @ (p_Pads - (PAD_DEPTH + 0.08) * approach)
        )
        return [X_ObjectPreGrasp, X_ObjectGrasp]

    return top_down_grasp


def main(record_video: bool = False):
    production = HumanoidToteSort1(meshcat_port_number=None)  # headless
    if record_video:
        production.add_cameras(render_settings=RenderSettings.warehouse())
    planning_algorithm, carry_planning_algorithm = make_planner(production)
    diagram, diagram_context = production.easy_cast_and_build(
        planning_algorithm,
        make_grasp_selection(production),
        with_watcher=True,
        carry_planning_algorithm=carry_planning_algorithm,
    )

    # Stops when the script ends (kDone with the part at rest, or kFailed)
    simulator = Simulator(diagram, diagram_context)
    production.add_termination_monitor(simulator)
    simulator.AdvanceTo(production.time_limit)
    placement_success = production.evaluate_placement(diagram_context)

    print(f"placement_success: {placement_success}")
    if production.failed_state is not None:
        print(f"The script failed in {production.failed_state.name}.")
    for name, value in production.metrics().items():
        print(f"{name}: {value:.6g}")
    if record_video:
        for name, path in production.save_videos(grid=True, grid_columns=2).items():
            print(f"Saved {name}: {path}")
    return production


if __name__ == "__main__":
    main(record_video="--video" in sys.argv[1:])
