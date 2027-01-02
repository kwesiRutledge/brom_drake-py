import unittest
import xml.etree.ElementTree as ET

from pydrake.all import AddMultibodyPlantSceneGraph, DiagramBuilder, Parser

# Internal imports
from brom_drake.file_manipulation.urdf.shapes import (
    BoxDefinition,
    CylinderDefinition,
    SphereDefinition,
)
from brom_drake.file_manipulation.urdf.simple_writer.urdf_definition import (
    SimpleShapeURDFDefinition,
)


class URDFDefinitionTest(unittest.TestCase):
    def test_add_visual_elements_to1(self):
        """
        Test the add_visual_elements_to() method of the URDFDefinition class.
        :return:
        """
        # Setup
        shape1 = BoxDefinition(
            size=(1.0, 1.0, 1.0),
        )

        # Create the SimpleShapeURDF object
        defn1 = SimpleShapeURDFDefinition(
            name="test1",
            shape=shape1,
        )
        root = ET.Element("robot", {"name": f"{defn1.name}_robot"})
        link = ET.SubElement(root, "link", {"name": defn1.name + "_base_link"})

        self.assertEqual(0, len(link.findall("visual")))

        # Call the method
        defn1.add_visual_elements_to(link)

        print(ET.tostring(root).decode())

        # Check on the elements on the link; there should be:
        # - an element with the visual tag
        # - an element with the box tag exists

        self.assertEqual(1, len(link.findall("visual")))
        self.assertEqual(1, len(link.findall("visual/geometry/box")))

    def test_proximity_properties_reach_drake1(self):
        """
        Test that Drake reads the friction and the hydroelastic setting of a
        definition from its URDF, for every shape.
        """
        for shape in [
            BoxDefinition(size=(0.1, 0.2, 0.3)),
            SphereDefinition(radius=0.1),
            CylinderDefinition(radius=0.1, length=0.3),
        ]:
            for is_hydroelastic in [True, False]:
                with self.subTest(shape=shape, is_hydroelastic=is_hydroelastic):
                    defn = SimpleShapeURDFDefinition(
                        name="shape1",
                        shape=shape,
                        mu_static=0.6,
                        mu_dynamic=0.3,
                        is_hydroelastic=is_hydroelastic,
                    )
                    plant, scene_graph = AddMultibodyPlantSceneGraph(
                        DiagramBuilder(), time_step=1e-3
                    )
                    Parser(plant).AddModelsFromString(
                        ET.tostring(defn.as_urdf(), encoding="unicode"), "urdf"
                    )
                    plant.Finalize()

                    (geometry,) = plant.GetCollisionGeometriesForBody(
                        plant.GetBodyByName(defn.base_link_name)
                    )
                    properties = scene_graph.model_inspector().GetProximityProperties(
                        geometry
                    )
                    friction = properties.GetProperty("material", "coulomb_friction")
                    self.assertEqual(friction.static_friction(), 0.6)
                    self.assertEqual(friction.dynamic_friction(), 0.3)
                    self.assertEqual(
                        properties.HasProperty("hydroelastic", "compliance_type"),
                        is_hydroelastic,
                    )


if __name__ == "__main__":
    unittest.main()
