"""
Description
-----------
The WarehouseLogistics1 suggested_use1 example: it offers every ArmChoice,
and one arm's run places the box and saves the result in the production's
metadata file.
"""

import importlib.util
import json
import tempfile
import unittest
from pathlib import Path

# Internal Imports
from brom_drake.stations.classical import ArmChoice
from brom_drake.stations.classical import PEDESTAL_ARMS

EXAMPLE_PATH = (
    Path(__file__).resolve().parents[3]
    / "examples"
    / "productions"
    / "pick_and_place"
    / "warehouse_logistics1"
    / "suggested_use1"
    / "example.py"
)


def load_example():
    spec = importlib.util.spec_from_file_location(
        "warehouse_logistics1_suggested_use1", EXAMPLE_PATH
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


example = load_example()


class WarehouseLogistics1ExampleTest(unittest.TestCase):
    def test_every_arm_is_a_choice1(self):
        """--arm accepts each ArmChoice value and rejects anything else."""
        for arm in PEDESTAL_ARMS:
            with self.subTest(arm=arm):
                with self.assertRaises(SystemExit):
                    # --help exits after parsing --arm
                    example.main(["--arm", arm.value, "--help"])
        with self.assertRaises(SystemExit) as raised:
            example.main(["--arm", "not_an_arm"])
        self.assertEqual(raised.exception.code, 2)

    def test_run_places_the_box1(self):
        """
        One arm's run (without cameras) places the box, and the production's
        metadata file records the arm and the result.
        """
        with tempfile.TemporaryDirectory() as tmp:
            production = example.run(
                ArmChoice.kKinovaGen3_7dof, Path(tmp), record_video=False
            )
            self.assertEqual(list(Path(tmp).iterdir()), [])  # No videos

        self.assertTrue(production.placement_success)
        self.assertIsNone(production.failed_state)
        with open(production.metadata_path) as f:
            metadata = json.load(f)
        self.assertEqual(metadata["arm"], "kinova_gen3_7dof")
        self.assertTrue(metadata["placement_success"])
        self.assertEqual(metadata["final_script_state"], "kDone")


if __name__ == "__main__":
    unittest.main()
