import json
import unittest
from pathlib import Path

import brom_drake.all
from brom_drake.productions.catalog import (
    ProductionInfo,
    ProductionStatus,
    ProductionTask,
    all_productions,
    describe_production,
    get_production_info,
    list_productions,
    register_production,
)
from brom_drake.productions.ids import ProductionID
from brom_drake.productions.motion_planning.offline.kinematic.shelf import (
    ShelfPlanning1,
)
from brom_drake.productions.roles.motion_planners.kinematic import (
    kKinematicMotionPlanner,
)
from brom_drake.productions.types.base.base import BaseProduction
from brom_drake.stations.classical.arm_choice import ArmChoice

REPO_ROOT = Path(__file__).resolve().parents[2]


def _all_subclasses(cls):
    for sub in cls.__subclasses__():
        yield sub
        yield from _all_subclasses(sub)


class ProductionCatalogCompletenessTest(unittest.TestCase):
    """
    Description
    -----------
    Every production in brom_drake has a catalog entry, and every entry
    points at things that exist.
    """

    def test_every_production_id_has_an_entry1(self):
        registered = {info.id for info in all_productions()}
        for production_id in ProductionID:
            if production_id == ProductionID.kNotDefined:
                continue
            with self.subTest(production_id=production_id):
                self.assertIn(production_id, registered)

    def test_every_concrete_production_class_has_an_entry1(self):
        registered = {info.production_class for info in all_productions()}
        checked = 0
        for cls in _all_subclasses(BaseProduction):
            try:
                production_id = cls.id.fget(None)
            except Exception:
                continue  # an abstract base whose id needs an instance
            if production_id == ProductionID.kNotDefined:
                continue
            if (
                cls.__module__.startswith("brom_drake.")
                and "tests" not in cls.__module__
            ):
                checked += 1
                with self.subTest(cls=cls.__name__):
                    self.assertIn(cls, registered)
        self.assertGreaterEqual(checked, len(all_productions()))

    def test_ids_are_unique1(self):
        ids = [info.id for info in all_productions()]
        self.assertEqual(len(ids), len(set(ids)))

    def test_classes_are_importable_from_import_path1(self):
        for info in all_productions():
            with self.subTest(name=info.name):
                self.assertEqual(info.import_path, "brom_drake.all")
                self.assertIs(getattr(brom_drake.all, info.name), info.production_class)

    def test_linked_files_exist1(self):
        for info in all_productions():
            with self.subTest(name=info.name):
                if info.example is not None:
                    self.assertTrue((REPO_ROOT / info.example).is_file(), info.example)
                if info.image is not None:
                    self.assertTrue((REPO_ROOT / info.image).is_file(), info.image)
                if info.docs_page is not None:
                    page = REPO_ROOT / "docs" / "source" / f"{info.docs_page}.rst"
                    self.assertTrue(page.is_file(), str(page))

    def test_entries_are_filled_in1(self):
        for info in all_productions():
            with self.subTest(name=info.name):
                self.assertTrue(info.summary.strip())
                self.assertTrue(info.user_provides.strip())
                if info.status != ProductionStatus.kStable:
                    self.assertTrue(info.notes.strip(), "non-stable entries need notes")

    def test_to_dict_is_json1(self):
        for info in all_productions():
            with self.subTest(name=info.name):
                data = json.loads(json.dumps(info.to_dict()))
                self.assertEqual(data["id"], info.id.value)
                self.assertEqual(data["name"], info.name)
                if info.scenario_class is None:
                    self.assertIsNone(data["scenario"])
                else:
                    self.assertEqual(data["scenario"], info.scenario_class.schema())


class ProductionCatalogLookupTest(unittest.TestCase):
    def test_get_by_id_class_and_strings1(self):
        info = get_production_info(ProductionID.kShelfPlanning1)
        self.assertIs(info.production_class, ShelfPlanning1)
        self.assertIs(get_production_info(ShelfPlanning1), info)
        self.assertIs(get_production_info("shelfplanning1"), info)
        self.assertEqual(get_production_info("ChemLab-Planning1").name, "ChemLab1")

    def test_unknown_name_lists_known_names1(self):
        with self.assertRaises(KeyError) as cm:
            get_production_info("NotAProduction")
        self.assertIn("ShelfPlanning1", cm.exception.args[0])

    def test_roles_are_read_from_the_class1(self):
        info = get_production_info(ShelfPlanning1)
        self.assertEqual(info.roles, [kKinematicMotionPlanner])
        self.assertEqual(info.role_names, [kKinematicMotionPlanner.name])

    def test_register_rejects_duplicates1(self):
        info = get_production_info(ShelfPlanning1)
        with self.assertRaises(ValueError):
            register_production(info)
        register_production(info, replace=True)  # no change, but allowed

    def test_register_rejects_undefined_id1(self):
        class NoIdProduction(BaseProduction):
            pass

        with self.assertRaises(ValueError):
            register_production(
                ProductionInfo(
                    production_class=NoIdProduction,
                    task=ProductionTask.kDebugging,
                    summary="x",
                    user_provides="x",
                )
            )

    def test_describe_mentions_key_facts1(self):
        text = describe_production("ShelfPlanning1")
        for expected in (
            "ShelfPlanning1",
            "kinematic_motion_planning",
            "ur10e",
            "OfflineMotionPlanner",
            "shelf_pose",
            "At most one of: start_configuration, start_pose",
            "shelf1.py",
        ):
            self.assertIn(expected, text)


class ProductionCatalogFilterTest(unittest.TestCase):
    def test_no_filters_returns_everything1(self):
        self.assertEqual(list_productions(), all_productions())

    def test_filter_by_task1(self):
        infos = list_productions(task="kinematic_motion_planning")
        self.assertEqual({i.name for i in infos}, {"ChemLab1", "ShelfPlanning1"})
        self.assertEqual(
            infos, list_productions(task=ProductionTask.kKinematicMotionPlanning)
        )

    def test_filter_by_arm1(self):
        names = {i.name for i in list_productions(arm=ArmChoice.kKinovaGen3_7dof)}
        self.assertIn("CornellTech1", names)
        self.assertNotIn("ChemLab1", names)
        self.assertEqual(
            list_productions(arm="ur10e"), list_productions(arm=ArmChoice.kUR10e)
        )

    def test_filter_by_role1(self):
        by_role = list_productions(role=kKinematicMotionPlanner)
        self.assertEqual(by_role, list_productions(role="OfflineMotionPlanner"))
        self.assertTrue(all("OfflineMotionPlanner" in i.role_names for i in by_role))
        self.assertNotIn("ShowMeThisModel", {i.name for i in by_role})

    def test_filter_by_status1(self):
        broken = list_productions(status="broken")
        self.assertEqual({i.name for i in broken}, {"ChemLab3"})
        self.assertNotIn(
            "ChemLab3", {i.name for i in list_productions(include_broken=False)}
        )
        both = list_productions(status=["stable", ProductionStatus.kExperimental])
        self.assertTrue(all(i.status != ProductionStatus.kBroken for i in both))

    def test_filters_combine1(self):
        names = {
            i.name
            for i in list_productions(
                task="dynamic_motion_planning", arm="ur10e", status="stable"
            )
        }
        self.assertEqual(names, {"ChemLab2"})

    def test_bad_filter_value_lists_options1(self):
        with self.assertRaises(ValueError) as cm:
            list_productions(task="flying")
        self.assertIn("kinematic_motion_planning", str(cm.exception))


if __name__ == "__main__":
    unittest.main()
