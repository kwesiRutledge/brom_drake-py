import ast
import importlib
import inspect
import json
import unittest
from importlib import resources as impresources
from pathlib import Path
from unittest import mock

import brom_drake.all
from brom_drake.productions.catalog import (
    CATALOG_SCHEMA_VERSION,
    STARTERS_PACKAGE,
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

    #: What the productions that were stable before there was a process for it still lack.
    #: Remove what you fill in. Do not add to it: a production graduates when it lacks
    #: nothing (see docs/source/features/productions/graduating_productions.rst).
    LACKING = {
        "ShowMeThisModel": {"starter", "metrics", "notes"},
        "ShowMeThisStaticGrasp": {"starter", "metrics", "notes"},
        "AttemptGraspWithStaticWrist": {"starter", "metrics", "docs page", "notes"},
        "AttemptGraspWithPuppeteerWrist": {"starter", "metrics", "docs page", "notes"},
        "ChemLab1": {"metrics", "notes"},
        "ShelfPlanning1": {"metrics", "notes"},
        "ChemLab2": {"metrics", "docs page", "image", "notes"},
        "CornellTech1": {"metrics", "docs page", "image", "notes"},
    }

    def test_stable_entries_are_complete1(self):
        """
        Description
        -----------
        The parts of graduating that a test can check: a starter that reports
        metrics, a docs page, an image and notes on the production's limits.
        """
        for info in list_productions(status="stable"):
            starter = (
                None
                if info.starter is None
                else importlib.import_module(info.starter_module)
            )
            has = {
                "starter": info.starter is not None,
                "metrics": bool(getattr(starter, "SAPHIRA_METRICS", None))
                and callable(getattr(starter, "saphira_metrics", None)),
                "docs page": info.docs_page is not None,
                "image": info.image is not None,
                "notes": bool(info.notes.strip()),
            }
            lacking = {part for part, present in has.items() if not present}
            with self.subTest(name=info.name):
                self.assertEqual(lacking, self.LACKING.get(info.name, set()))
        stable = {info.name for info in list_productions(status="stable")}
        # (Add a production here when it graduates)
        self.assertEqual(
            stable, set(self.LACKING) | {"CircleCalibration1", "CornerTracking1"}
        )

    def test_to_dict_is_json1(self):
        for info in all_productions():
            with self.subTest(name=info.name):
                data = json.loads(json.dumps(info.to_dict()))
                self.assertEqual(data["schema_version"], CATALOG_SCHEMA_VERSION)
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

    #: Roles whose performers a script passes in, so a production that lists
    #: one must say which easy_cast_and_build parameter takes it.
    PASSED_IN_ROLES = {"JointTrajectoryTracker", "OnlineMotionPlanner"}

    def test_role_parameters_match_the_signature_and_roles1(self):
        """Test that every role parameter exists and fills a listed role."""
        for info in all_productions():
            with self.subTest(name=info.name):
                method = getattr(info.production_class, "easy_cast_and_build", None)
                parameters = (
                    {} if method is None else inspect.signature(method).parameters
                )
                for parameter, role_name in info.role_parameters.items():
                    self.assertIn(parameter, parameters)
                    self.assertIn(role_name, info.role_names)
                missing = (set(info.role_names) & self.PASSED_IN_ROLES) - set(
                    info.role_parameters.values()
                )
                self.assertEqual(missing, set(), "listed roles with no parameter")

    def test_role_parameters_of_the_role_productions1(self):
        self.assertEqual(
            get_production_info("CornellTech2").role_parameters,
            {"planner": "OnlineMotionPlanner", "tracker": "JointTrajectoryTracker"},
        )
        self.assertEqual(
            get_production_info("CircleCalibration1").role_parameters,
            {"tracker": "JointTrajectoryTracker"},
        )
        self.assertEqual(get_production_info(ShelfPlanning1).role_parameters, {})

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

    def test_arms_that_are_not_in_arm_choice1(self):
        """
        Description
        -----------
        The tracking productions' arms come from their scenarios. They can be
        searched for, and are in the entry's data.
        """
        for arm, expected in [
            ("ufactory_uf850", {"CircleCalibration1", "CornerTracking1"}),
            ("trossen_widowx_ai", {"CircleCalibration1"}),
        ]:
            self.assertEqual({i.name for i in list_productions(arm=arm)}, expected)
        info = get_production_info("CornerTracking1")
        self.assertEqual(info.to_dict()["arms"], ["ufactory_uf850"])
        self.assertTrue(info.supports_arm("ufactory_uf850"))
        self.assertFalse(info.supports_arm("trossen_widowx_ai"))
        self.assertIn("Arms:          ufactory_uf850", describe_production(info.name))
        with self.assertRaisesRegex(ValueError, "not a known arm.*ur10e.*uf850"):
            list_productions(arm="r2d2")

    def test_arm_names_of_other_entries1(self):
        """An entry that is not registered knows its own arms, and may have none."""
        info = get_production_info("CornerTracking1")
        schema = {"fields": [{"name": "arm", "choices": {"my_arm": "my_arm"}}]}
        with mock.patch.object(ProductionInfo, "scenario_schema", return_value=schema):
            self.assertTrue(info.supports_arm("my_arm"))
        schema = {"fields": [{"name": "arm"}]}
        with mock.patch.object(ProductionInfo, "scenario_schema", return_value=schema):
            self.assertEqual(info.arm_names, [])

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


class ProductionCatalogJsonShapeTest(unittest.TestCase):
    """
    The keys of ``to_dict()`` for schema version 1. Removing or renaming a key
    (or changing what one means) needs a new ``CATALOG_SCHEMA_VERSION``;
    adding a key only needs this list updated.
    """

    SCHEMA_V1_KEYS = {
        "schema_version",
        "role_parameters",
        "id",
        "name",
        "import_path",
        "task",
        "summary",
        "user_provides",
        "roles",
        "arms",
        "hardware",
        "status",
        "notes",
        "accepted_arguments",
        "example",
        "example_url",
        "docs_page",
        "docs_url",
        "image",
        "starter",
        "starter_module",
        "starter_url",
        "scenario",
    }

    def test_schema_version1(self):
        self.assertEqual(CATALOG_SCHEMA_VERSION, 1)

    def test_keys1(self):
        for info in all_productions():
            with self.subTest(name=info.name):
                self.assertEqual(set(info.to_dict()), self.SCHEMA_V1_KEYS)
                self.assertEqual(
                    set(info.to_dict(include_scenario=False)),
                    self.SCHEMA_V1_KEYS - {"scenario"},
                )


class ProductionCatalogStarterTest(unittest.TestCase):
    """
    Starter scripts: short, headless scripts that run as written. The
    "Verify that all examples still run" workflow runs each one.
    """

    #: The productions a first run (such as Saphira's) can start from.
    NEED_STARTERS = {
        "ChemLab1",
        "ShelfPlanning1",
        "ChemLab2",
        "CornellTech1",
        "GraspSelection1",
        "WarehouseLogistics1",
        "HumanoidTabletop1",
        "HumanoidToteSort1",
    }

    def starters(self):
        return [info for info in all_productions() if info.starter is not None]

    def test_productions_that_need_a_starter_have_one1(self):
        for name in self.NEED_STARTERS:
            with self.subTest(name=name):
                self.assertIsNotNone(get_production_info(name).starter)

    def test_every_starter_file_belongs_to_one_entry1(self):
        files = sorted(
            f.name
            for f in impresources.files(STARTERS_PACKAGE).iterdir()
            if f.name.endswith(".py") and f.name != "__init__.py"
        )
        self.assertEqual(sorted(info.starter for info in self.starters()), files)

    def test_starter_text_and_links1(self):
        for info in self.starters():
            with self.subTest(name=info.name):
                text = info.starter_text()
                self.assertIn(info.name, text)
                self.assertTrue(info.starter_url.endswith(info.starter))
                path = REPO_ROOT / info.starter_url.split("/blob/main/")[1]
                self.assertEqual(path.read_text(encoding="utf-8"), text)

    def test_starter_modules_import_and_have_main1(self):
        for info in self.starters():
            with self.subTest(name=info.name):
                module = importlib.import_module(info.starter_module)
                self.assertTrue(callable(module.main))

    def test_starters_are_headless1(self):
        """Each starter builds its production with meshcat_port_number=None."""
        for info in self.starters():
            with self.subTest(name=info.name):
                tree = ast.parse(info.starter_text())
                calls = [
                    node
                    for node in ast.walk(tree)
                    if isinstance(node, ast.Call)
                    and isinstance(node.func, ast.Name)
                    and node.func.id == info.name
                ]
                self.assertEqual(len(calls), 1)
                ports = [k for k in calls[0].keywords if k.arg == "meshcat_port_number"]
                self.assertEqual(len(ports), 1)
                self.assertIsInstance(ports[0].value, ast.Constant)
                self.assertIsNone(ports[0].value.value)

    def test_starters_build_with_watcher1(self):
        for info in self.starters():
            with self.subTest(name=info.name):
                tree = ast.parse(info.starter_text())
                calls = [
                    node
                    for node in ast.walk(tree)
                    if isinstance(node, ast.Call)
                    and isinstance(node.func, ast.Attribute)
                    and node.func.attr == "easy_cast_and_build"
                ]
                self.assertTrue(calls)
                parameters = list(
                    inspect.signature(
                        info.production_class.easy_cast_and_build
                    ).parameters.values()
                )
                watcher = next(p for p in parameters if p.name == "with_watcher")
                positional = [
                    p
                    for p in parameters
                    if p.name != "self"
                    and p.kind
                    in (
                        inspect.Parameter.POSITIONAL_ONLY,
                        inspect.Parameter.POSITIONAL_OR_KEYWORD,
                    )
                ]
                for call in calls:
                    self.assertFalse(
                        any(isinstance(arg, ast.Starred) for arg in call.args)
                    )
                    self.assertFalse(any(k.arg is None for k in call.keywords))
                    values = [k.value for k in call.keywords if k.arg == "with_watcher"]
                    if watcher in positional and len(call.args) > positional.index(
                        watcher
                    ):
                        values.append(call.args[positional.index(watcher)])
                    if values:
                        self.assertEqual(len(values), 1)
                        self.assertIsInstance(values[0], ast.Constant)
                        self.assertIs(values[0].value, True)
                    else:
                        self.assertIs(watcher.default, True)


if __name__ == "__main__":
    unittest.main()
