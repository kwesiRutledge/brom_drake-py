import numpy as np
from pathlib import Path
from pydrake.all import HPolyhedron
import unittest

# Internal Imports
from brom_drake.utils.pick_and_place.placement_region import PlacementRegion
from brom_drake.utils.pick_and_place.target_description import (
    PickAndPlaceTargetDescription,
)


class PickAndPlaceTargetDescriptionTest(unittest.TestCase):
    def test_name1(self):
        """
        Description
        -----------
        This function verifies that we can create a name for the target
        when ONLY the file path (and the other required fields) are given.
        """
        # Setup
        expected_name = "hasan"
        test_path: Path = Path("./outputs/" + expected_name + ".urdf")
        descr0 = PickAndPlaceTargetDescription(
            file_path=test_path,
            placement_region=PlacementRegion.from_positions(
                HPolyhedron.MakeBox(lb=-np.ones((3,)), ub=np.ones((3,)))
            ),
        )

        # Test
        self.assertEqual(expected_name, descr0.name)

    def test_name2(self):
        """
        Description
        -----------
        This function verifies that we can create a name for the target
        when the file path (and the other required fields) are given
        AS WELL AS the optional _name field.
        """
        # Setup
        expected_name = "hasan"
        file_path_name = "rabbit"
        test_path: Path = Path("./outputs/" + file_path_name + ".urdf")
        descr0 = PickAndPlaceTargetDescription(
            file_path=test_path,
            placement_region=PlacementRegion.from_positions(
                HPolyhedron.MakeBox(lb=-np.ones((3,)), ub=np.ones((3,)))
            ),
            _name=expected_name,
        )

        # Test
        self.assertEqual(expected_name, descr0.name)
        self.assertNotEqual(file_path_name, descr0.name)

    def test_goal_region_comes_from_the_placement_region1(self):
        """
        The placement region is the only place the goal is stored:
        goal_region is its positions, follows it if it is replaced, and
        cannot be set on its own.
        """
        region = PlacementRegion.box_on_shelf([0.0, 0.5, 1.0], [0.2, 0.2, 0.1])
        descr0 = PickAndPlaceTargetDescription(
            file_path=Path("./outputs/box.urdf"), placement_region=region
        )
        self.assertIs(descr0.goal_region, region.positions)

        other = PlacementRegion.box_on_shelf([1.0, 0.0, 0.5], [0.1, 0.1, 0.1])
        descr0.placement_region = other
        self.assertIs(descr0.goal_region, other.positions)

        with self.assertRaises(AttributeError):
            descr0.goal_region = region.positions

    def test_from_positions1(self):
        """
        PlacementRegion.from_positions makes a region from positions alone,
        resting on the bottom of the positions unless told otherwise.
        """
        box = HPolyhedron.MakeBox(lb=[-1.0, -1.0, 0.25], ub=[1.0, 1.0, 2.0])
        region = PlacementRegion.from_positions(box)
        self.assertIs(region.positions, box)
        self.assertAlmostEqual(region.support_height, 0.25, places=6)
        self.assertIsNone(region.allowed_faces)

        region = PlacementRegion.from_positions(
            box, support_height=0.2, n_yaw_samples=4
        )
        self.assertEqual(region.support_height, 0.2)
        self.assertEqual(region.n_yaw_samples, 4)


if __name__ == "__main__":
    unittest.main()
