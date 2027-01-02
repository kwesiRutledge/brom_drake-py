"""
Description
-----------
WarehouseLogistics1's scenario fields: each field's own range, the checks that
compare fields (the start configuration against the arm, the pedestal against
the fixtures, the object against the tote, the placement region against the
shelves, and both against the arm's reach), and building a production from
scenario values.
"""

import unittest

import numpy as np

# Internal Imports
from brom_drake.productions.pick_and_place import WarehouseLogistics1
from brom_drake.productions.pick_and_place.warehouse_logistics1 import SUGAR_BOX_URL
from brom_drake.productions.scenario_presets import ARM_CHOICE_IDS
from brom_drake.productions.types.base.scenario import ScenarioError
from brom_drake.stations.classical import ArmChoice
from brom_drake.utils.pick_and_place.placement_region import PlacementRegion

Scenario = WarehouseLogistics1.Scenario


def problems_for(values):
    """The problems validate reports for these values (empty if valid)."""
    try:
        Scenario.validate(values)
    except ScenarioError as error:
        return error.problems
    return []


class WarehouseLogistics1ScenarioFieldsTest(unittest.TestCase):
    def test_fields1(self):
        """
        The scenario declares the arm, the pedestal, the object and its pose,
        the placement region and the grasp command, plus the start fields of
        its production type.
        """
        names = [field["name"] for field in Scenario.schema()["fields"]]
        self.assertEqual(
            names,
            [
                "start_configuration",
                "start_pose",
                "arm",
                "pedestal_position",
                "pedestal_yaw",
                "path_to_object",
                "X_WorldObject",
                "placement_center",
                "placement_size",
                "placement_faces",
                "placement_yaw_range",
                "grasp_gripper_command",
            ],
        )

    def test_arm_choices_match_arm_choice1(self):
        """
        The arm field's IDs are the values of the arms the production
        supports, and each of those equals its value, so the field's default
        ("ur10e") is the constructor's.
        """
        self.assertEqual(
            set(ARM_CHOICE_IDS),
            {arm.value for arm in WarehouseLogistics1.supported_arms},
        )
        arm_field = next(f for f in Scenario.schema()["fields"] if f["name"] == "arm")
        self.assertEqual(arm_field["choices"], sorted(ARM_CHOICE_IDS))
        for arm in WarehouseLogistics1.supported_arms:
            self.assertEqual(arm, arm.value)
        self.assertEqual(arm_field["default"], ArmChoice.kUR10e)

    def test_defaults_are_valid_for_every_arm1(self):
        """The default scene passes every check, whichever arm is chosen."""
        for arm in ARM_CHOICE_IDS:
            with self.subTest(arm=arm):
                self.assertEqual(problems_for({"arm": arm}), [])

    def test_object_is_required1(self):
        """
        path_to_object is a required constructor argument, so its scenario
        default is None ("keep the object in the caller's script").
        """
        with self.assertRaisesRegex(TypeError, "path_to_object"):
            WarehouseLogistics1(meshcat_port_number=None)
        object_field = next(
            f for f in Scenario.schema()["fields"] if f["name"] == "path_to_object"
        )
        self.assertIsNone(object_field["default"])

    def test_object_choices1(self):
        """The object is a choice ID, and the sugar box is one of them."""
        kwargs = Scenario.constructor_kwargs({"path_to_object": "ycb_004_sugar_box"})
        self.assertEqual(kwargs["path_to_object"], SUGAR_BOX_URL)
        self.assertNotEqual(problems_for({"path_to_object": "/etc/passwd"}), [])


class WarehouseLogistics1ScenarioChecksTest(unittest.TestCase):
    def test_start_configuration_must_fit_the_arm1(self):
        """
        A UR10e scenario with a 7-joint start configuration fails, naming
        both counts; the same configuration is fine for the Gen3 7-DoF.
        """
        values = {"arm": "ur10e", "start_configuration": [0.0] * 7}
        self.assertEqual(
            problems_for(values), ["start_configuration has 7 joints; ur10e has 6."]
        )
        values["arm"] = "kinova_gen3_7dof"
        self.assertEqual(problems_for(values), [])

    def test_start_configuration_within_joint_limits1(self):
        """
        Joint positions are checked against the chosen arm's limits: 4 rad
        is within the UR10e's but outside the Gen3's.
        """
        self.assertEqual(
            problems_for({"arm": "ur10e", "start_configuration": [4.0] + [0.0] * 5}),
            [],
        )
        problems = problems_for(
            {"arm": "kinova_gen3_6dof", "start_configuration": [4.0] + [0.0] * 5}
        )
        self.assertEqual(len(problems), 1)
        self.assertIn("start_configuration[0]", problems[0])
        self.assertIn("joint limits", problems[0])

    def test_placement_region_must_rest_on_a_shelf1(self):
        """
        A placement region floating between the shelves fails; one resting
        on the top or bottom shelf (or within the tolerance of one) passes.
        """
        problems = problems_for({"placement_center": [0.0, 0.55, 0.80]})
        self.assertEqual(len(problems), 1)
        self.assertIn("not on a shelf", problems[0])
        for z_bottom in (0.45, 1.45, 0.955):
            with self.subTest(z_bottom=z_bottom):
                self.assertEqual(
                    problems_for({"placement_center": [0.0, 0.55, z_bottom + 0.06]}),
                    [],
                )

    def test_placement_region_must_fit_under_the_next_shelf1(self):
        """A region taller than the gap to the next shelf fails."""
        problems = problems_for(
            {"placement_center": [0.0, 0.55, 1.25], "placement_size": [0.3, 0.2, 0.6]}
        )
        self.assertEqual(len(problems), 1)
        self.assertIn("underside of the next shelf", problems[0])

    def test_placement_region_must_fit_on_the_shelves1(self):
        """A region that sticks out past the shelves' edge fails."""
        problems = problems_for({"placement_center": [0.45, 0.55, 1.01]})
        self.assertEqual(len(problems), 1)
        self.assertIn("does not fit on the shelves", problems[0])

    def test_pedestal_out_of_reach1(self):
        """
        A pedestal 0.9 m along x is too far from the tote and the region for
        the Gen3 (0.9 m reach) but not for the UR10e (1.3 m).
        """
        values = {"arm": "kinova_gen3_7dof", "pedestal_position": [0.9, 0.0, 0.7]}
        problems = problems_for(values)
        self.assertEqual(len(problems), 2)
        self.assertTrue(problems[0].startswith("X_WorldObject: the object is 1.06 m"))
        self.assertIn("kinova_gen3_7dof reaches 0.9 m", problems[0])
        self.assertTrue(problems[1].startswith("placement_center:"))
        values["arm"] = "ur10e"
        self.assertEqual(problems_for(values), [])

    def test_pedestal_must_not_overlap_the_fixtures1(self):
        """
        A pedestal on top of the conveyor or in the shelf rack fails. Turning
        the pedestal makes its footprint wider, so a pedestal that just
        clears the conveyor unturned overlaps it when turned by 45 degrees.
        """
        for y, fixture in ((-0.45, "conveyor"), (0.45, "shelf rack")):
            with self.subTest(fixture=fixture):
                problems = problems_for({"pedestal_position": [0.0, y, 0.7]})
                self.assertEqual(len(problems), 1)
                self.assertIn(f"overlaps the {fixture}", problems[0])
        clear = {"pedestal_position": [0.0, -0.17, 0.7]}
        self.assertEqual(problems_for(clear), [])
        self.assertNotEqual(problems_for({**clear, "pedestal_yaw": np.pi / 4}), [])

    def test_object_must_start_in_the_tote1(self):
        """An object pose outside the tote fails; one inside passes."""
        outside = {"xyz": [0.5, -0.55, 0.9], "rpy": [0.0, 0.0, 0.0]}
        problems = problems_for({"X_WorldObject": outside})
        self.assertEqual(len(problems), 1)
        self.assertIn("is not inside the tote", problems[0])
        inside = {"xyz": [0.1, -0.5, 0.86], "rpy": [0.0, 0.0, 0.0]}
        self.assertEqual(problems_for({"X_WorldObject": inside}), [])

    def test_yaw_range_must_be_ordered1(self):
        """A yaw range with its minimum above its maximum fails."""
        problems = problems_for({"placement_yaw_range": [1.0, -1.0]})
        self.assertEqual(len(problems), 1)
        self.assertIn("placement_yaw_range", problems[0])

    def test_every_problem_is_reported1(self):
        """Several problems are reported together, not just the first."""
        problems = problems_for(
            {
                "arm": "kinova_gen3_7dof",
                "start_configuration": [0.0] * 6,
                "placement_center": [0.0, 0.55, 0.80],
                "placement_yaw_range": [1.0, -1.0],
            }
        )
        self.assertEqual(len(problems), 3)


class WarehouseLogistics1FromScenarioTest(unittest.TestCase):
    def test_scenario_values_build_the_production1(self):
        """
        constructor_kwargs turns scenario values into constructor arguments
        that build the chosen arm, object and placement region.
        """
        kwargs = Scenario.constructor_kwargs(
            {
                "arm": "kinova_gen3_7dof",
                "path_to_object": "ycb_004_sugar_box",
                "pedestal_yaw": 0.1,
                "placement_center": [0.05, 0.55, 1.01],
                "placement_size": [0.2, 0.2, 0.12],
                "placement_faces": "tote_face",
                "placement_yaw_range": [-0.5, 0.5],
                "grasp_gripper_command": [0.65],
            }
        )
        production = WarehouseLogistics1(meshcat_port_number=None, **kwargs)
        self.assertEqual(production.arm_choice, ArmChoice.kKinovaGen3_7dof)
        self.assertEqual(production.path_to_object, SUGAR_BOX_URL)
        self.assertAlmostEqual(production.pedestal_yaw, 0.1)
        np.testing.assert_allclose(production.grasp_gripper_command, [0.65])

        region = production.placement_region
        lo, hi = region.box
        np.testing.assert_allclose(lo, [-0.05, 0.45, 0.95])
        np.testing.assert_allclose(hi, [0.15, 0.65, 1.07])
        self.assertEqual(region.yaw_range, (-0.5, 0.5))

        # "tote_face" allows only the face the object rests on in the tote
        tote_face = PlacementRegion.face_down(
            PlacementRegion.stable_faces(production.object_geometry),
            production.X_WorldObject.rotation(),
        )
        self.assertEqual(list(region.allowed_faces), [tote_face.index])

    def test_placement_size_alone_rests_on_the_middle_shelf1(self):
        """
        With only placement_size given, the region rests on the middle shelf
        at the default x and y; with no placement arguments, the region is
        the default one.
        """
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL,
            meshcat_port_number=None,
            placement_size=[0.2, 0.2, 0.15],
        )
        lo, hi = production.placement_region.box
        np.testing.assert_allclose(lo, [-0.1, 0.45, production.middle_shelf_height])
        np.testing.assert_allclose(
            hi, [0.1, 0.65, production.middle_shelf_height + 0.15]
        )

        default = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL, meshcat_port_number=None
        ).placement_region
        self.assertIsNone(default.allowed_faces)
        self.assertEqual(default.yaw_range, (-np.pi, np.pi))

    def test_region_and_placement_arguments_are_alternatives1(self):
        """
        Giving placement_region together with a placement_* argument raises
        a ValueError that names both.
        """
        region = PlacementRegion.box_on_shelf([0.0, 0.55, 1.01], [0.3, 0.2, 0.12])
        with self.assertRaisesRegex(ValueError, "placement_region and placement_faces"):
            WarehouseLogistics1(
                path_to_object=SUGAR_BOX_URL,
                meshcat_port_number=None,
                placement_region=region,
                placement_faces="tote_face",
            )


if __name__ == "__main__":
    unittest.main()
