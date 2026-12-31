"""
Checks that ``docs/generate_production_catalog.py`` keeps up with the catalog.

The docs are only built when a tag is pushed, so without these tests a task or
status that the generator does not know about is first noticed at a release.
"""

import importlib.util
from pathlib import Path
import textwrap
import unittest

from brom_drake.productions.catalog import (
    ProductionStatus,
    ProductionTask,
    all_productions,
    get_production_info,
)

GENERATOR_PATH = (
    Path(__file__).resolve().parents[2] / "docs" / "generate_production_catalog.py"
)


def load_generator():
    """Import the generator from its path (docs/ is not a package)."""
    spec = importlib.util.spec_from_file_location(
        "generate_production_catalog", GENERATOR_PATH
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ProductionCatalogDocsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.generator = load_generator()

    def test_every_task_has_a_title(self):
        missing = [
            t.name for t in ProductionTask if t not in self.generator.TASK_TITLES
        ]
        self.assertEqual(
            missing, [], f"Add these tasks to TASK_TITLES in {GENERATOR_PATH.name}"
        )

    def test_every_status_has_a_label(self):
        missing = [
            s.name for s in ProductionStatus if s not in self.generator.STATUS_LABELS
        ]
        self.assertEqual(
            missing, [], f"Add these statuses to STATUS_LABELS in {GENERATOR_PATH.name}"
        )

    def test_examples_of_productions_with_performers_run(self):
        """Test that they run as written, driven by the default performers."""
        for name in ["CircleCalibration1", "CornerTracking1", "CornellTech2"]:
            with self.subTest(production=name):
                snippet = self.generator._usage_snippet(get_production_info(name))
                self.assertEqual(snippet[:2], [".. code-block:: python", ""])
                namespace = {}
                exec(textwrap.dedent("\n".join(snippet[2:])), namespace)
                production, simulator = namespace["production"], namespace["simulator"]
                self.assertGreater(simulator.get_context().get_time(), 1.0)
                # Something drove the arm: it did not just fall
                error = production.metrics()["Execution: Peak Joint Error"]
                self.assertLess(error, 0.2)

    def test_index_lists_every_arm(self):
        index = self.generator._catalog_index(all_productions())
        self.assertIn("- ``ufactory_uf850``: :doc:`CircleCalibration1`", index)
        others = [line for line in index.splitlines() if "None of these" in line][0]
        self.assertNotIn("Tracking1", others)
        self.assertNotIn("CircleCalibration1", others)

    def test_examples_that_need_a_cast_point_to_the_starter(self):
        snippet = "\n".join(
            self.generator._usage_snippet(get_production_info("WarehouseLogistics1"))
        )
        self.assertIn("starter script", snippet)
        self.assertNotIn("add_cast_and_build", snippet)

    def test_arms_come_from_the_scenario_if_the_entry_has_none(self):
        self.assertEqual(
            self.generator._arms(get_production_info("CircleCalibration1")),
            "trossen_widowx_ai, ufactory_uf850",
        )
        self.assertEqual(
            self.generator._arms(get_production_info("ShelfPlanning1")), "ur10e"
        )


if __name__ == "__main__":
    unittest.main()
