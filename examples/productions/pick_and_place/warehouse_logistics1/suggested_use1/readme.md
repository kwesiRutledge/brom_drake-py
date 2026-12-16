# Comparing the Arms of WarehouseLogistics1

Runs the same pick and place with each arm that `WarehouseLogistics1` supports (UR10e, Kinova Gen3 7-DoF and Kinova Gen3 6-DoF). Every run uses the same scene, sugar box, top-down grasp and planner (RRT-Connect with seed 23). Only the arm on the pedestal changes.

- **One process per arm.** The runs share no Drake state, and a crash in one run doesn't stop the others.
- **A summary table** (`summary.md`) with one row per arm. Its columns are: whether the box was placed, the state the script ended in, the placement face and yaw, planning time, joint-space path length, carry tilt, carry clearance, and simulated and wall times.
- **A grid video** (`compare_cell.mp4`) with the three `cell` camera videos side by side. Each tile is labelled with the arm and whether it placed the box.

Outputs go to `brom/compare_arms/` next to `example.py`:

```
<arm>/{cell,tote,shelf}.mp4   One video per arm and camera
<arm>/summary.json            That arm's results
summary.json, summary.md      Every arm's results and the table
compare_cell.mp4              The 1x3 grid video
```

## Usage

```bash
python example.py                  # Run every arm, then compare them (several minutes with video)
python example.py --arm ur10e      # Run one arm only
python example.py --no-video       # Skip the cameras (much faster)
python example.py --shortcuts      # Shortcut the long moves (rrt_connect_with_shortcuts)
python example.py --combine-only   # Rebuild the table and grid from saved runs
```

## Requirements

Recording videos needs `brom-drake[video]`, and the EGL libraries on Linux. See the [single camera example](../../../recording_videos/single_camera1/readme.md) for how to install them. With `--no-video`, nothing extra is needed.
