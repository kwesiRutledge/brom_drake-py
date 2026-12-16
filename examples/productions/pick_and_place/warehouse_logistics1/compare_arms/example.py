"""
example.py
Description:

    Compares the three arms of WarehouseLogistics1 (UR10e, Kinova Gen3 7-DoF
    and Kinova Gen3 6-DoF) on the same task: the same scene, the same sugar
    box, the same top-down grasp and the same planner (RRT-Connect, seed 23).
    Only the arm on the pedestal changes.

    Each arm runs in its own Python process (so the runs share no Drake
    state) and records every default camera (cell, tote, shelf). The
    comparison then:

    - prints a table with, for each arm: whether the box was placed, the
      state the script ended in, where in the placement region the box was
      placed (face and yaw), the planning time, the arm's path length in
      joint space, the carry tilt and the run's simulated and wall times;
    - combines the three "cell" videos into one 1x3 grid video.

    All outputs are written to ./brom/compare_arms (next to this file):

        <arm>/<camera>.mp4    One video per arm and camera
        <arm>/summary.json    That arm's results
        summary.json          Every arm's results
        summary.md            The comparison table
        compare_cell.mp4      The 1x3 grid of the cell camera

    Usage:

        python example.py                   # Run every arm, then compare them
        python example.py --arm ur10e       # Run one arm only (what each process does)
        python example.py --no-video        # Skip the cameras (much faster)
        python example.py --shortcuts       # Straight lines or shortcut paths for the long moves
        python example.py --combine-only    # Rebuild the table and grid from saved runs
"""

import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence

import numpy as np
from pydrake.all import Box, RigidTransform, RotationMatrix

# Internal Imports
from brom_drake.productions.grasping.object_description import ObjectGeometry

OUTPUT_DIR = Path(__file__).resolve().parent / "brom" / "compare_arms"

#: The arms, by their ArmChoice values (in the order of the grid's tiles)
ARMS = ["ur10e", "kinova_gen3_7dof", "kinova_gen3_6dof"]

ARM_LABELS = {
    "ur10e": "UR10e",
    "kinova_gen3_7dof": "Kinova Gen3 7-DoF",
    "kinova_gen3_6dof": "Kinova Gen3 6-DoF",
}

PLANNER_RANDOM_SEED = 23
GRID_CAMERA = "cell"


# ---------------------------------------------------------------------------
# The grasp (the same for every arm)
# ---------------------------------------------------------------------------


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


# ---------------------------------------------------------------------------
# One arm (one process)
# ---------------------------------------------------------------------------


def run_arm(
    arm: str,
    output_dir: Path = OUTPUT_DIR,
    record_video: bool = True,
    shortcuts: bool = False,
    meshcat_port_number: Optional[int] = None,
) -> Dict:
    """
    *Description*

    Builds WarehouseLogistics1 with ``arm``, plans and runs the pick and
    place, and writes the results to ``output_dir / arm / summary.json``
    (and, with ``record_video``, a video per default camera next to it).

    *Returns*

    summary: dict
        The results (see the module docstring), as written to the file.
    """
    from pydrake.all import RollPitchYaw, Simulator

    from brom_drake.motion_planning.algorithms.rrt.bidirectional_connect import (
        BidirectionalRRTConnectPlanner,
        BidirectionalRRTConnectPlannerConfig,
    )
    from brom_drake.productions.pick_and_place import (
        WarehouseLogistics1,
        rrt_connect_with_shortcuts,
    )
    from brom_drake.productions.pick_and_place.warehouse_logistics1 import (
        SUGAR_BOX_URL,
    )
    from brom_drake.productions.types.pick_and_place import PickAndPlaceScriptState

    arm_dir = Path(output_dir) / arm
    arm_dir.mkdir(parents=True, exist_ok=True)

    t_start = time.time()
    production = WarehouseLogistics1(
        SUGAR_BOX_URL, arm=arm, meshcat_port_number=meshcat_port_number
    )
    if record_video:
        production.add_cameras(output_dir=arm_dir)

    if shortcuts:
        planning_algorithm = rrt_connect_with_shortcuts(production)
    else:
        planning_algorithm = BidirectionalRRTConnectPlanner(
            production.arm,
            production.plant,
            production.scene_graph,
            config=BidirectionalRRTConnectPlannerConfig(
                random_seed=PLANNER_RANDOM_SEED
            ),
        ).plan

    summary = {"arm": arm, "shortcuts": shortcuts}
    try:
        diagram, diagram_context = production.easy_cast_and_build(
            planning_algorithm, top_down_grasp, with_watcher=False
        )
    except Exception as error:  # A plan that cannot be made is a result too
        summary.update(
            placement_success=False,
            error=f"{type(error).__name__}: {error}",
            plan_and_build_wall_time=time.time() - t_start,
        )
        _write_json(arm_dir / "summary.json", summary)
        return summary
    t_built = time.time()

    simulator = Simulator(diagram, diagram_context)
    production.add_termination_monitor(simulator)
    simulator.AdvanceTo(production.time_limit)
    placement_success = production.evaluate_placement(diagram_context)
    t_simulated = time.time()

    placement_plan = production.placement_plan
    motion_plan = production.motion_plan
    failed_state = production.failed_state
    summary.update(
        placement_success=bool(placement_success),
        final_state=production.script_state(diagram_context).name,
        failed_state=None if failed_state is None else failed_state.name,
        place_face=int(placement_plan.face.index),
        place_yaw=float(placement_plan.yaw),
        place_position=placement_plan.X_WorldObject_place.translation().tolist(),
        final_position=production.X_WorldObject_final.translation().tolist(),
        final_yaw=float(
            RollPitchYaw(production.X_WorldObject_final.rotation()).yaw_angle()
        ),
        planning_time=float(motion_plan.planning_time),
        path_length=float(motion_plan.path_length),
        carry_tilt=float(motion_plan.carry_tilt),
        carry_clearance=float(
            motion_plan.path_clearance.get(PickAndPlaceScriptState.kPrePlace, math.nan)
        ),
        sim_time=float(diagram_context.get_time()),
        plan_and_build_wall_time=t_built - t_start,
        simulation_wall_time=t_simulated - t_built,
    )

    if record_video:
        video_paths = production.save_videos()
        summary["videos"] = {
            name: {
                "path": str(path),
                "fps": production.video_recorders[name].fps,
                "first_frame_time": production.video_recorders[name].first_frame_time,
            }
            for name, path in video_paths.items()
        }

    _write_json(arm_dir / "summary.json", summary)
    return summary


# ---------------------------------------------------------------------------
# The comparison
# ---------------------------------------------------------------------------


def run_every_arm(
    arms: Sequence[str],
    output_dir: Path = OUTPUT_DIR,
    record_video: bool = True,
    shortcuts: bool = False,
) -> List[Dict]:
    """
    Runs each arm in its own process (this file with ``--arm``) and returns
    their summaries. An arm whose process fails gets a summary with an
    ``error`` instead.
    """
    summaries = []
    for arm in arms:
        print(f"Running {arm}...", flush=True)
        command = [
            sys.executable,
            str(Path(__file__).resolve()),
            "--arm",
            arm,
            "--output-dir",
            str(output_dir),
        ]
        if not record_video:
            command.append("--no-video")
        if shortcuts:
            command.append("--shortcuts")
        result = subprocess.run(command)
        if result.returncode != 0:
            summaries.append(
                {
                    "arm": arm,
                    "placement_success": False,
                    "error": f"the process exited with code {result.returncode}",
                }
            )
            continue
        summaries.append(load_summary(arm, output_dir))
    return summaries


def load_summary(arm: str, output_dir: Path = OUTPUT_DIR) -> Dict:
    """The summary that ``run_arm`` saved for ``arm``."""
    with open(Path(output_dir) / arm / "summary.json") as f:
        return json.load(f)


def format_table(summaries: Sequence[Dict]) -> str:
    """
    *Description*

    A Markdown table comparing the arms: one row per summary.
    """
    header = [
        "Arm",
        "Placed",
        "Script ended in",
        "Place face / yaw",
        "Planning (s)",
        "Path length (rad)",
        "Carry tilt (deg)",
        "Carry clearance (mm)",
        "Run (sim s)",
        "Wall time (s)",
    ]
    rows = []
    for s in summaries:
        label = ARM_LABELS.get(s["arm"], s["arm"])
        if "error" in s:
            rows.append([label, "no", f"error: {s['error']}"] + [""] * 7)
            continue
        ended = s["final_state"]
        if s.get("failed_state"):
            ended += f" (in {s['failed_state']})"
        wall = s["plan_and_build_wall_time"] + s["simulation_wall_time"]
        rows.append(
            [
                label,
                "yes" if s["placement_success"] else "no",
                ended,
                f"{s['place_face']} / {math.degrees(s['place_yaw']):.0f} deg",
                f"{s['planning_time']:.2f}",
                f"{s['path_length']:.2f}",
                f"{math.degrees(s['carry_tilt']):.1f}",
                f"{1000.0 * s['carry_clearance']:.1f}",
                f"{s['sim_time']:.1f}",
                f"{wall:.0f}",
            ]
        )

    def line(cells):
        return "| " + " | ".join(str(c) for c in cells) + " |"

    return "\n".join(
        [line(header), line(["---"] * len(header))] + [line(r) for r in rows]
    )


def combine_grid(
    summaries: Sequence[Dict],
    output_dir: Path = OUTPUT_DIR,
    camera: str = GRID_CAMERA,
) -> Optional[Path]:
    """
    *Description*

    Combines each arm's ``camera`` video into one grid video (one row, one
    tile per arm, labelled with the arm and whether it placed the box).
    Returns None if no arm recorded that camera.
    """
    from brom_drake.systems.video.grid import GridSource, combine_videos_into_grid

    sources = []
    for s in summaries:
        video = s.get("videos", {}).get(camera)
        if video is None:
            continue
        outcome = "placed" if s["placement_success"] else "not placed"
        sources.append(
            GridSource(
                name=f"{ARM_LABELS.get(s['arm'], s['arm'])} - {outcome}",
                path=Path(video["path"]),
                fps=video["fps"],
                first_frame_time=video["first_frame_time"] or 0.0,
            )
        )
    if not sources:
        return None
    return combine_videos_into_grid(
        sources, Path(output_dir) / f"compare_{camera}.mp4", columns=len(sources)
    )


def compare(summaries: Sequence[Dict], output_dir: Path = OUTPUT_DIR) -> str:
    """
    Writes ``summary.json`` and ``summary.md`` and the grid video to
    ``output_dir``, and returns the table.
    """
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    table = format_table(summaries)
    _write_json(output_dir / "summary.json", list(summaries))
    (output_dir / "summary.md").write_text(table + "\n")
    grid = combine_grid(summaries, output_dir)
    if grid is not None:
        print(f"Saved the grid video: {grid}")
    return table


def _write_json(path: Path, data) -> None:
    with open(path, "w") as f:
        json.dump(data, f, indent=2)


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("Usage:")[0])
    parser.add_argument("--arm", choices=ARMS, help="Run only this arm.")
    parser.add_argument("--output-dir", type=Path, default=OUTPUT_DIR)
    parser.add_argument("--no-video", action="store_true", help="Skip the cameras.")
    parser.add_argument(
        "--shortcuts",
        action="store_true",
        help="Use straight lines or shortcut paths for the long moves.",
    )
    parser.add_argument(
        "--combine-only",
        action="store_true",
        help="Rebuild the table and the grid video from saved runs.",
    )
    args = parser.parse_args(argv)

    if args.arm is not None:
        summary = run_arm(args.arm, args.output_dir, not args.no_video, args.shortcuts)
        print(format_table([summary]))
        return 0

    if args.combine_only:
        summaries = [
            load_summary(arm, args.output_dir)
            for arm in ARMS
            if (args.output_dir / arm / "summary.json").exists()
        ]
    else:
        summaries = run_every_arm(
            ARMS, args.output_dir, not args.no_video, args.shortcuts
        )
    print(compare(summaries, args.output_dir))
    return 0


if __name__ == "__main__":
    sys.exit(main())
