"""
Description
-----------
The WarehouseLogistics1 compare_arms example: its arm list matches ArmChoice,
one arm's run writes a summary, the comparison table reports placed, failed
and broken runs, and the grid video puts one tile per arm in a row.
"""

import importlib.util
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

# Internal Imports
from brom_drake.stations.classical import ArmChoice

EXAMPLE_PATH = (
    Path(__file__).resolve().parents[3]
    / "examples"
    / "productions"
    / "pick_and_place"
    / "warehouse_logistics1"
    / "compare_arms"
    / "example.py"
)


def load_example():
    spec = importlib.util.spec_from_file_location("compare_arms_example", EXAMPLE_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


example = load_example()


def placed_summary(arm, **changes):
    """A summary like run_arm's for an arm that placed the box."""
    summary = {
        "arm": arm,
        "shortcuts": False,
        "placement_success": True,
        "final_state": "kDone",
        "failed_state": None,
        "place_face": 3,
        "place_yaw": -np.pi / 2,
        "place_position": [0.0, 0.55, 1.004],
        "final_position": [0.0, 0.55, 0.994],
        "final_yaw": -np.pi / 2,
        "planning_time": 0.21,
        "path_length": 7.54,
        "carry_tilt": np.radians(1.8),
        "carry_clearance": 0.0109,
        "sim_time": 16.4,
        "plan_and_build_wall_time": 2.0,
        "simulation_wall_time": 10.0,
    }
    summary.update(changes)
    return summary


def write_video(path: Path, rgb, n_frames: int = 6, fps: float = 30.0):
    import imageio.v2 as imageio

    path.parent.mkdir(parents=True, exist_ok=True)
    frame = np.empty((48, 64, 3), dtype=np.uint8)
    frame[:, :] = rgb
    writer = imageio.get_writer(
        str(path), fps=fps, codec="libx264", pixelformat="yuv420p", macro_block_size=1
    )
    for _ in range(n_frames):
        writer.append_data(frame)
    writer.close()


class CompareArmsExampleTest(unittest.TestCase):
    def test_arms_are_arm_choices1(self):
        """The example compares every ArmChoice, each with a label."""
        self.assertEqual(example.ARMS, [arm.value for arm in ArmChoice])
        self.assertEqual(set(example.ARM_LABELS), set(example.ARMS))

    def test_table_reports_every_outcome1(self):
        """
        The table has one row per arm: a placed box, a run that failed (with
        the state it failed in), and a run that could not be planned.
        """
        table = example.format_table(
            [
                placed_summary("ur10e"),
                placed_summary(
                    "kinova_gen3_7dof",
                    placement_success=False,
                    final_state="kFailed",
                    failed_state="kPrePlace",
                ),
                {
                    "arm": "kinova_gen3_6dof",
                    "placement_success": False,
                    "error": "RuntimeError: no path",
                },
            ]
        )
        lines = table.splitlines()
        self.assertEqual(len(lines), 2 + 3)
        self.assertIn(
            "| UR10e | yes | kDone | 3 / -90 deg | 0.21 | 7.54 | 1.8 |", lines[2]
        )
        self.assertIn("| no | kFailed (in kPrePlace) |", lines[3])
        self.assertIn("Kinova Gen3 6-DoF | no | error: RuntimeError: no path", lines[4])
        # Every row has as many cells as the header
        self.assertEqual({line.count("|") for line in lines}, {lines[0].count("|")})

    def test_grid_has_one_tile_per_arm1(self):
        """
        combine_grid puts each arm's cell video side by side, in one row, and
        skips arms that recorded no video.
        """
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            summaries = []
            for arm, rgb in zip(example.ARMS[:2], [(220, 30, 30), (30, 30, 220)]):
                path = tmp / arm / "cell.mp4"
                write_video(path, rgb)
                summaries.append(
                    placed_summary(
                        arm,
                        videos={
                            "cell": {
                                "path": str(path),
                                "fps": 30.0,
                                "first_frame_time": 0.0,
                            }
                        },
                    )
                )
            summaries.append(placed_summary(example.ARMS[2]))  # No video

            grid = example.combine_grid(summaries, tmp)
            self.assertEqual(grid, tmp / "compare_cell.mp4")

            import imageio.v2 as imageio

            reader = imageio.get_reader(str(grid))
            frame = np.asarray(reader.get_data(0))
            reader.close()
            self.assertEqual(frame.shape[:2], (48, 2 * 64))
            # Red tile on the left, blue on the right (away from the labels)
            self.assertGreater(frame[40, 32, 0], 150)
            self.assertGreater(frame[40, 96, 2], 150)

            self.assertIsNone(example.combine_grid([placed_summary("ur10e")], tmp))

    def test_combine_only_writes_the_comparison1(self):
        """
        With --combine-only, the example reads the saved summaries and writes
        summary.json and summary.md, without running any arm.
        """
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            for arm in example.ARMS[:2]:
                (tmp / arm).mkdir()
                with open(tmp / arm / "summary.json", "w") as f:
                    json.dump(placed_summary(arm), f)

            self.assertEqual(
                example.main(["--combine-only", "--output-dir", str(tmp)]), 0
            )
            with open(tmp / "summary.json") as f:
                self.assertEqual([s["arm"] for s in json.load(f)], example.ARMS[:2])
            self.assertEqual(len((tmp / "summary.md").read_text().splitlines()), 4)

    def test_run_arm_places_the_box1(self):
        """
        One arm's run (without cameras) places the box, and its summary file
        records the result, the place pose and the plan.
        """
        with tempfile.TemporaryDirectory() as tmp:
            summary = example.run_arm("kinova_gen3_7dof", Path(tmp), record_video=False)
            with open(Path(tmp) / "kinova_gen3_7dof" / "summary.json") as f:
                self.assertEqual(json.load(f), summary)

        self.assertTrue(summary["placement_success"])
        self.assertEqual(summary["final_state"], "kDone")
        self.assertIsNone(summary["failed_state"])
        self.assertIsInstance(summary["place_face"], int)
        self.assertGreater(summary["path_length"], 0.0)
        self.assertGreater(summary["carry_clearance"], 0.0)
        self.assertLess(summary["sim_time"], 30.0)
        self.assertNotIn("videos", summary)


if __name__ == "__main__":
    unittest.main()
