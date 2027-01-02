from importlib import resources as impresources
from pydrake.all import (
    MultibodyPlant,
    Parser,
    RigidTransform,
)
import unittest

# Internal Imports
from brom_drake import robots
from brom_drake.utils.model_instances import add_welded_body, get_first_body_in


class ModelInstancesTest(unittest.TestCase):
    def setUp(self):
        # Create the gripper urdf
        self.gripper_urdf1 = str(
            impresources.files(robots)
            / "models/robotiq/2f_85_gripper-no-mimic/urdf/robotiq_2f_85.urdf"
        )

    def test_get_first_body_in1(self):
        """
        Description
        -----------
        This method tests the get_first_body_in method.
        """
        # Setup
        plant = MultibodyPlant(time_step=0.0)
        gripper_model = Parser(plant).AddModels(self.gripper_urdf1)[0]

        # Algorithm
        first_body = get_first_body_in(plant, gripper_model)

        # Assert
        self.assertEqual(first_body.name(), "robotiq_arg2f_base_link")

    def test_add_welded_body1(self):
        """
        Description
        -----------
        This method tests that add_welded_body adds one body, with no geometry,
        fixed at the given pose.
        """
        plant = MultibodyPlant(time_step=1e-3)
        X_WorldBody = RigidTransform([1.0, 2.0, 3.0])

        model, body = add_welded_body(plant, "crate", X_WorldBody)
        plant.Finalize()

        self.assertEqual(plant.GetModelInstanceName(model), "crate")
        self.assertEqual(body.name(), "crate_body")
        self.assertEqual(len(plant.GetBodyIndices(model)), 1)
        self.assertEqual(plant.num_positions(), 0)
        X_reached = plant.EvalBodyPoseInWorld(plant.CreateDefaultContext(), body)
        self.assertTrue(X_reached.IsExactlyEqualTo(X_WorldBody))


if __name__ == "__main__":
    unittest.main()
