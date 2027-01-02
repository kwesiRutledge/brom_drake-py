"""
example.py
Description:

    Runs WarehouseLogistics1 with one arm: the arm grasps a sugar box in the
    tote, carries it to the shelf and places it in the placement region.
    Choose the arm with --arm. The scene, box, grasp and planner seed stay
    the same, so every arm does the same task.

    Outputs (in ./brom/suggested_use1/<arm>, next to this file):

        cell.mp4, tote.mp4, shelf.mp4    The default cameras (skip them with --no-video)

    The production also saves its metadata file (the result, the place pose
    it chose, the states the script visited and the motion plan's planning
    time, path length and clearances). The example prints its path.

    Usage:

        python example.py                          # UR10e, with videos
        python example.py --arm kinova_gen3_7dof   # Another arm
        python example.py --no-video               # Skip the cameras (much faster)
"""

import argparse
import math
import sys
from pathlib import Path
from typing import Optional, Sequence

import numpy as np
from pydrake.all import (
    Box,
    RigidTransform,
    RotationMatrix,
    Simulator,
)

# Internal Imports
from brom_drake.motion_planning.algorithms.rrt.bidirectional_connect import (
    BidirectionalRRTConnectPlanner,
    BidirectionalRRTConnectPlannerConfig,
)
from brom_drake.productions.grasping.object_description import ObjectGeometry
from brom_drake.productions.pick_and_place import (
    WarehouseLogistics1,
    with_collision_margin,
    with_tilt_limit,
)
from brom_drake.productions.pick_and_place.warehouse_logistics1 import SUGAR_BOX_URL
from brom_drake.stations.classical import ArmChoice

OUTPUT_DIR = Path(__file__).resolve().parent / "brom" / "suggested_use1"


def top_down_grasp(geometry: ObjectGeometry) -> RigidTransform:
    """
    A grasp selection algorithm (the same kind GraspSelection1 takes): one
    gripper pose, relative to the object, that grasps the standing sugar box
    from above. The point between the open finger pads (0.13 m along the
    gripper's z) is 2.5 cm below the top of the box, and the fingers close
    across the box's 39 mm thickness (its z axis).

    The ``ObjectGeometry`` annotation asks the production for the object's
    collision shapes (rather than its model file).
    """
    # Gripper z (approach) along the object's -x, which points down as the
    # box stands in the tote; fingers closing along the object's z.
    R_ObjectGripper = RotationMatrix(
        np.column_stack([[0, -1, 0], [0, 0, 1], [-1, 0, 0]])
    )
    box = next(s for s in geometry.collision_shapes if isinstance(s.shape, Box))
    top = box.X_ObjectShape.translation()[0] + box.shape.width() / 2.0
    return RigidTransform(R_ObjectGripper, [top - 0.025, 0.0, 0.0]) @ RigidTransform(
        [0.0, 0.0, -0.13]
    )


def run(
    arm: ArmChoice = ArmChoice.kUR10e,
    output_dir: Path = OUTPUT_DIR,
    record_video: bool = True,
    meshcat_port_number: Optional[int] = None,
) -> WarehouseLogistics1:
    """
    *Description*

    Builds WarehouseLogistics1 with ``arm``, plans the pick and place with
    RRT-Connect (seed 23), simulates it until the script ends and checks
    the placement.

    The production's collision check only reports overlaps with the scene,
    so the planner adds what it needs: a 5 mm margin from the scene for
    both long moves, and, for the carry, a 5 degree limit on how far the
    box tilts (a tilted box slips out of the gripper). With ``record_video``, saves each default camera's video
    to ``output_dir / arm``.

    *Returns*

    production: WarehouseLogistics1
        After the run: ``placement_success``, ``placement_plan``,
        ``motion_plan`` and ``metadata_path`` hold the results.
    """
    arm = ArmChoice(arm)
    production = WarehouseLogistics1(
        SUGAR_BOX_URL, arm=arm, meshcat_port_number=meshcat_port_number
    )
    if record_video:
        production.add_cameras(output_dir=Path(output_dir) / arm.value)

    planner = BidirectionalRRTConnectPlanner(
        production.arm,
        production.plant,
        production.scene_graph,
        config=BidirectionalRRTConnectPlannerConfig(random_seed=23),
    )
    diagram, diagram_context = production.easy_cast_and_build(
        with_collision_margin(planner.plan, 0.005),
        top_down_grasp,
        with_watcher=False,
        carry_planning_algorithm=with_collision_margin(
            with_tilt_limit(planner.plan, production, np.deg2rad(5.0)), 0.005
        ),
    )

    # Stops when the script ends (kDone with the box at rest, or kFailed)
    simulator = Simulator(diagram, diagram_context)
    production.add_termination_monitor(simulator)
    simulator.AdvanceTo(production.time_limit)
    production.evaluate_placement(diagram_context)

    if record_video:
        production.save_videos()
    return production


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("Usage:")[0])
    parser.add_argument(
        "--arm",
        choices=[arm.value for arm in WarehouseLogistics1.supported_arms],
        default=ArmChoice.kUR10e.value,
        help="The arm on the pedestal.",
    )
    parser.add_argument("--no-video", action="store_true", help="Skip the cameras.")
    parser.add_argument("--output-dir", type=Path, default=OUTPUT_DIR)
    args = parser.parse_args(argv)

    production = run(args.arm, args.output_dir, record_video=not args.no_video)

    placement = production.placement_plan
    plan = production.motion_plan
    print(f"Arm:              {args.arm}")
    print(f"Placed:           {'yes' if production.placement_success else 'no'}")
    if production.failed_state is not None:
        print(f"Failed in:        {production.failed_state.name}")
    print(
        f"Place pose:       face {placement.face.index}, "
        f"yaw {math.degrees(placement.yaw):.0f} deg"
    )
    print(f"Planning time:    {plan.planning_time:.2f} s")
    print(f"Path length:      {plan.path_length:.2f} rad (joint space)")
    print(f"Metadata:         {production.metadata_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
