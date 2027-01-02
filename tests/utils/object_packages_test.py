"""
Description:
    Tests for finding the objects that Drake and other installed packages provide.
"""

import importlib
import sys
import tempfile
import unittest
import warnings
from pathlib import Path
from unittest import mock

from brom_drake.productions.scenario_presets import DRAKE_YCB_OBJECT_URLS
from brom_drake.productions.types.base.scenario import CHOICE_ID_PATTERN
from brom_drake.robots.gripper_type import GripperType
from brom_drake.utils import object_packages
from brom_drake.utils.model_files import resolve_model_path
from brom_drake.utils.object_packages import (
    find_object,
    find_objects,
    object_choices,
    object_url,
)

try:
    import brom_drake_objects
except ImportError:
    brom_drake_objects = None

MODULE = """
from pathlib import Path

def object_package():
    return {{
        "package_name": "{package_name}",
        "package_dir": str(Path(__file__).parent / "{name}_data"),
        "objects": {objects!r},
    }}
"""


class FakePackagesTestCase(unittest.TestCase):
    """Replaces the installed object packages with fake ones made in a temporary folder."""

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        sys.path.insert(0, str(self.root))
        self.addCleanup(sys.path.remove, str(self.root))

        # Only the fake packages, whatever is really installed
        real_entry_points = object_packages.entry_points

        def fake_entry_points(**kwargs):
            return [
                e for e in real_entry_points(**kwargs) if e.name.startswith("fake_")
            ]

        patch = mock.patch.object(object_packages, "entry_points", fake_entry_points)
        patch.start()
        self.addCleanup(patch.stop)

        object_packages._installed_packages.cache_clear()
        self.addCleanup(object_packages._installed_packages.cache_clear)

    def install(self, name, objects, package_name=None, files=("part.sdf",)):
        """Creates an installed package (a module, its data and its dist-info)."""
        (self.root / f"{name}.py").write_text(
            MODULE.format(name=name, package_name=package_name or name, objects=objects)
        )
        self.addCleanup(sys.modules.pop, name, None)
        data = self.root / f"{name}_data"
        data.mkdir()
        for file in files:
            (data / file).write_text("<sdf/>")
        dist_info = self.root / f"{name}-0.1.0.dist-info"
        dist_info.mkdir()
        (dist_info / "METADATA").write_text(
            f"Metadata-Version: 2.1\nName: {name}\nVersion: 0.1.0\n"
        )
        (dist_info / "entry_points.txt").write_text(
            f"[brom_drake.objects]\n{name} = {name}:object_package\n"
        )
        importlib.invalidate_caches()
        object_packages._installed_packages.cache_clear()


class FindObjectsTest(FakePackagesTestCase):
    def test_drake_objects_need_no_package1(self):
        self.assertEqual(
            {info.object_id: info.url for info in find_objects()}, DRAKE_YCB_OBJECT_URLS
        )
        self.assertEqual(
            object_choices(GripperType.Robotiq_2f_85), DRAKE_YCB_OBJECT_URLS
        )

    def test_package_objects_are_listed1(self):
        entry = {
            "model": "part.sdf",
            "name": "A part",
            "mass_kg": 0.2,
            "size_m": [0.1, 0.05, 0.04],
            "tags": ["industrial"],
            "grippers": ["robotiq_2f_85"],
        }
        self.install("fake_a", {"part": entry, "bare_part": {"model": "part.sdf"}})

        info = find_object("part")
        self.assertEqual(info.url, "package://fake_a/part.sdf")
        self.assertEqual(info.distribution, "fake_a")
        self.assertEqual(info.size_m, (0.1, 0.05, 0.04))
        self.assertEqual(info.to_dict()["tags"], ["industrial"])
        self.assertEqual(
            [i.object_id for i in find_objects(tag="industrial")], ["part"]
        )
        self.assertEqual(find_object("bare_part").name, "bare_part")
        self.assertIsNone(find_object("bare_part").mass_kg)

        # Only objects that say the gripper can hold them are offered to Scenarios
        for gripper in ("robotiq_2f_85", GripperType.Robotiq_2f_85):
            self.assertIn("part", object_choices(gripper))
            self.assertNotIn("bare_part", object_choices(gripper))

    def test_url_resolves_to_the_file1(self):
        self.install("fake_a", {"part": {"model": "part.sdf"}})
        path = Path(resolve_model_path(object_url("part")))
        self.assertTrue(path.samefile(self.root / "fake_a_data" / "part.sdf"))

    def test_unknown_object_is_explained1(self):
        with self.assertRaisesRegex(ValueError, r"ycb_009_gelatin_box.*\[objects\]"):
            object_url("no_such_object")

    def test_repeated_id_is_refused1(self):
        for name in ("fake_a", "fake_b"):
            self.install(
                name, {"part": {"model": "part.sdf", "grippers": ["robotiq_2f_85"]}}
            )
        self.assertEqual(
            [i.distribution for i in find_objects() if i.object_id == "part"],
            ["fake_a", "fake_b"],
        )
        with self.assertRaisesRegex(ValueError, "fake_a.*fake_b"):
            object_url("part")
        self.assertNotIn("part", object_choices("robotiq_2f_85"))

    def test_id_pattern_is_the_scenarios1(self):
        self.assertEqual(object_packages.OBJECT_ID_PATTERN.pattern, CHOICE_ID_PATTERN)


class UnreadablePackagesTest(FakePackagesTestCase):
    """A package that cannot be read is ignored with a warning; the others still work."""

    def assert_ignored(self, message):
        self.install("fake_good", {"good_part": {"model": "part.sdf"}})
        with self.assertWarnsRegex(UserWarning, message):
            ids = [info.object_id for info in find_objects()]
        self.assertIn("good_part", ids)
        self.assertNotIn("part", ids)

    def test_bad_id1(self):
        self.install("fake_bad", {"Bad ID": {"model": "part.sdf"}})
        self.assert_ignored("fake_bad.*Bad ID")

    def test_missing_model1(self):
        self.install("fake_bad", {"part": {"model": "missing.sdf"}})
        self.assert_ignored("missing.sdf")

    def test_model_outside_the_package1(self):
        self.install("fake_bad", {"part": {"model": "../fake_bad.py"}})
        self.assert_ignored("not in the package")

    def test_package_name_that_drake_uses1(self):
        self.install("fake_bad", {"part": {"model": "part.sdf"}}, "drake_models")
        self.assert_ignored("drake_models")

    def test_package_name_already_used1(self):
        self.install("fake_z", {"part": {"model": "part.sdf"}}, "fake_good")
        self.assert_ignored("already uses the name")

    def test_tags_that_are_not_a_list1(self):
        self.install("fake_bad", {"part": {"model": "part.sdf", "tags": "tape"}})
        self.assert_ignored("must be a list")

    def test_package_that_raises1(self):
        self.install("fake_bad", {"part": {"model": "part.sdf"}})
        (self.root / "fake_bad.py").write_text("raise RuntimeError('broken')")
        self.assert_ignored("RuntimeError: broken")


@unittest.skipIf(brom_drake_objects is None, "brom-drake-objects is not installed")
class BromDrakeObjectsTest(unittest.TestCase):
    def test_every_object_is_a_grasp_selection_choice1(self):
        from brom_drake.productions.grasping.grasp_selection import GraspSelection1
        from brom_drake.productions.grasping.object_description import ObjectGeometry

        for object_id in brom_drake_objects.object_ids():
            with self.subTest(object_id=object_id):
                kwargs = GraspSelection1.Scenario.constructor_kwargs(
                    {"path_to_object": object_id}
                )
                self.assertEqual(kwargs["path_to_object"], object_url(object_id))
                geometry = ObjectGeometry.from_model_file(kwargs["path_to_object"])
                self.assertGreater(len(geometry.collision_shapes), 0)


if __name__ == "__main__":
    unittest.main()
