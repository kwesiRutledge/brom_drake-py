"""
Description
-----------
Tests for the shared grasp selection helpers: creating an algorithm's input
from its type hint, and checking its output.
"""

import unittest

from pydrake.all import RigidTransform

from brom_drake.productions.grasping.grasp_selection_algorithm import (
    check_grasp_selection_output,
    create_input_for_grasp_selection_algorithm,
    run_grasp_selection_algorithm,
)
from brom_drake.productions.grasping.object_description import (
    ObjectDescription,
    ObjectGeometry,
)

OBJECT = "package://drake_models/ycb/009_gelatin_box.sdf"


def wants_geometry(geometry: ObjectGeometry):
    return RigidTransform([0.0, 0.0, 0.1])


def wants_description(description: ObjectDescription):
    return [RigidTransform([0.0, 0.0, 0.2]), RigidTransform([0.0, 0.0, 0.1])]


def no_hint(thing):
    return RigidTransform()


def wrong_hint(thing: int):
    return RigidTransform()


class GraspSelectionAlgorithmTest(unittest.TestCase):
    def test_input_follows_type_hint1(self):
        """
        The algorithm receives an ObjectGeometry or an ObjectDescription,
        as its first parameter's hint asks; no hint gives the description.
        """
        self.assertIsInstance(
            create_input_for_grasp_selection_algorithm(wants_geometry, OBJECT),
            ObjectGeometry,
        )
        self.assertIsInstance(
            create_input_for_grasp_selection_algorithm(wants_description, OBJECT),
            ObjectDescription,
        )
        self.assertIsInstance(
            create_input_for_grasp_selection_algorithm(no_hint, OBJECT),
            ObjectDescription,
        )

    def test_wrong_hint_is_rejected1(self):
        with self.assertRaisesRegex(TypeError, "ObjectGeometry or ObjectDescription"):
            create_input_for_grasp_selection_algorithm(wrong_hint, OBJECT)

    def test_output_becomes_a_list1(self):
        """
        One pose becomes a list of one; a sequence keeps its order.
        """
        X = RigidTransform([0.1, 0.0, 0.0])
        self.assertEqual(len(check_grasp_selection_output(X)), 1)

        poses = check_grasp_selection_output(
            (RigidTransform([0.0, 0.0, 0.2]), RigidTransform([0.0, 0.0, 0.1]))
        )
        self.assertEqual([X.translation()[2] for X in poses], [0.2, 0.1])

    def test_bad_output_is_rejected1(self):
        with self.assertRaisesRegex(ValueError, "empty"):
            check_grasp_selection_output([])
        with self.assertRaisesRegex(TypeError, "Element 1"):
            check_grasp_selection_output([RigidTransform(), "not a pose"])

    def test_run1(self):
        """
        Running an algorithm gives its checked output.
        """
        poses = run_grasp_selection_algorithm(wants_description, OBJECT)
        self.assertEqual(len(poses), 2)
        self.assertTrue(poses[-1].IsExactlyEqualTo(RigidTransform([0.0, 0.0, 0.1])))


if __name__ == "__main__":
    unittest.main()
