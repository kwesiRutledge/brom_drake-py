# suggested_use1

This example runs the `WarehouseLogistics1` production with one arm. The arm grasps a sugar box in the tote, carries it to the shelf and places it inside the placement region.

- **Choose the arm** with `--arm`: `ur10e` (the default), `kinova_gen3_7dof` or `kinova_gen3_6dof`. The scene, box, grasp and planner seed stay the same, so every arm does the same task.
- **The grasp** is a grasp selection algorithm, the same kind `GraspSelection1` takes. Here it is one top-down gripper pose relative to the box.
- **The planner** is RRT-Connect. The production's collision check only reports overlaps with the scene, so the example adds what the planner needs. `with_collision_margin` keeps a 5 mm margin from the scene, and `with_tilt_limit` (for the carry) keeps the box within 5° of upright. Without these, plain RRT-Connect tilts the box and drops it during the carry with the UR10e and the Gen3 6-DoF.
- **The run** stops when the production's script ends: in `kDone` with the box at rest, or in `kFailed`. Then `evaluate_placement()` checks whether the box rests inside the region.

```bash
python example.py                          # UR10e, with videos
python example.py --arm kinova_gen3_7dof   # Another arm
python example.py --no-video               # Skip the cameras (much faster)
```

Outputs:

- The default camera videos (`cell`, `tote` and `shelf`) are saved to `brom/suggested_use1/<arm>/`.
- The production's metadata file holds the result, the place pose it chose, the states the script visited, and the motion plan's planning time, path length and clearances. The example prints its path.

## Requirements

Recording videos needs `brom-drake[video]` (and the EGL libraries on Linux). See the [single camera example](../../../recording_videos/single_camera1/readme.md) for the install steps. With `--no-video`, nothing extra is needed.
