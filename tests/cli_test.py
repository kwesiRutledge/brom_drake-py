import contextlib
import io
import json
import unittest

from brom_drake.cli import main


def run_cli(*argv):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        code = main(list(argv))
    return code, out.getvalue(), err.getvalue()


class BromCliTest(unittest.TestCase):
    """
    Description
    -----------
    Tests of the ``brom productions`` command.
    """

    def test_list_prints_a_table1(self):
        code, out, _ = run_cli("productions", "list")
        self.assertEqual(code, 0)
        self.assertIn("NAME", out)
        self.assertIn("ShelfPlanning1", out)
        self.assertIn("ChemLab3", out)

    def test_list_filters1(self):
        code, out, _ = run_cli(
            "productions",
            "list",
            "--arm",
            "ur10e",
            "--task",
            "kinematic_motion_planning",
        )
        self.assertEqual(code, 0)
        self.assertIn("ChemLab1", out)
        self.assertNotIn("CornellTech1", out)

    def test_list_hide_broken1(self):
        _, out, _ = run_cli("productions", "list", "--hide-broken")
        self.assertNotIn("ChemLab3", out)

    def test_list_json1(self):
        code, out, _ = run_cli("productions", "list", "--status", "stable", "--json")
        self.assertEqual(code, 0)
        data = json.loads(out)
        self.assertTrue(data)
        self.assertTrue(all(entry["status"] == "stable" for entry in data))
        self.assertNotIn("scenario", data[0])

    def test_list_with_no_matches1(self):
        code, out, err = run_cli("productions", "list", "--role", "NoSuchRole")
        self.assertEqual(code, 1)
        self.assertIn("No productions match", err)

    def test_describe1(self):
        code, out, _ = run_cli("productions", "describe", "ShelfPlanning1")
        self.assertEqual(code, 0)
        self.assertIn("Scenario fields", out)
        self.assertIn("shelf_pose", out)

    def test_describe_json1(self):
        code, out, _ = run_cli("productions", "describe", "ChemLab-Planning2", "--json")
        self.assertEqual(code, 0)
        data = json.loads(out)
        self.assertEqual(data["name"], "ChemLab2")
        self.assertIn("fields", data["scenario"])

    def test_describe_unknown1(self):
        code, _, err = run_cli("productions", "describe", "NotAProduction")
        self.assertEqual(code, 1)
        self.assertIn("Known productions", err)

    def test_bad_choice_exits_with_usage_error1(self):
        with self.assertRaises(SystemExit) as cm:
            run_cli("productions", "list", "--arm", "not_an_arm")
        self.assertEqual(cm.exception.code, 2)

    def test_objects_list1(self):
        code, out, _ = run_cli("objects", "list", "--tag", "ycb")
        self.assertEqual(code, 0)
        self.assertIn("ycb_009_gelatin_box", out)
        self.assertIn("0.097", out)

    def test_objects_list_json1(self):
        code, out, _ = run_cli(
            "objects", "list", "--gripper", "robotiq_2f_85", "--json"
        )
        self.assertEqual(code, 0)
        urls = {entry["object_id"]: entry["url"] for entry in json.loads(out)}
        self.assertEqual(
            urls["ycb_009_gelatin_box"],
            "package://drake_models/ycb/009_gelatin_box.sdf",
        )

    def test_objects_list_with_no_matches1(self):
        code, _, err = run_cli("objects", "list", "--tag", "no_such_tag")
        self.assertEqual(code, 1)
        self.assertIn("No objects match", err)


if __name__ == "__main__":
    unittest.main()
