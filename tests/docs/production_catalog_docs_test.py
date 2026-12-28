"""
Checks that ``docs/generate_production_catalog.py`` keeps up with the catalog.

The docs are only built when a tag is pushed, so without these tests a task or
status that the generator does not know about is first noticed at a release.
"""

import importlib.util
from pathlib import Path
import unittest

from brom_drake.productions.catalog import ProductionStatus, ProductionTask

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


if __name__ == "__main__":
    unittest.main()
