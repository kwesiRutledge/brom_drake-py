"""
Description
-----------
Tests two details of DrakeReadyURDFConverter: meshes given by absolute
``file://`` paths that share a file name, and Drake's ``drake:`` elements.
"""

import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest import mock

import trimesh
from pydrake.all import AddMultibodyPlantSceneGraph, DiagramBuilder, Parser

from brom_drake.file_manipulation.urdf import DrakeReadyURDFConverter

URDF = """<?xml version="1.0"?>
<robot name="two_boxes" xmlns:drake="http://drake.mit.edu">
  <link name="base">
    <inertial><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
    <visual><geometry><mesh filename="file://{visual}"/></geometry></visual>
    <collision><geometry><mesh filename="file://{collision}"/></geometry></collision>
  </link>
  <link name="lid">
    <inertial><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
    <collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision>
  </link>
  <joint name="hinge" type="revolute">
    <parent link="base"/>
    <child link="lid"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
  <link name="handle">
    <inertial><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
    <collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision>
  </link>
  <joint name="handle_hinge" type="revolute">
    <parent link="lid"/>
    <child link="handle"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
  <drake:collision_filter_group name="box_and_handle">
    <drake:member link="base"/>
    <drake:member link="handle"/>
    <drake:ignored_collision_filter_group name="box_and_handle"/>
  </drake:collision_filter_group>
</robot>
"""


class AbsolutePathsAndDrakeTagsTest(unittest.TestCase):
    def setUp(self):
        self._folder = tempfile.TemporaryDirectory()
        self.folder = Path(self._folder.name)
        self._env = mock.patch.dict(
            "os.environ", {"BROM_DIR": str(self.folder / "brom")}
        )
        self._env.start()

        # Two meshes named base.stl in different folders, of different sizes
        for kind, size in (("visual", 0.4), ("collision", 0.05)):
            (self.folder / kind).mkdir()
            trimesh.creation.box(extents=[size] * 3).export(
                self.folder / kind / "base.stl"
            )
        self.urdf = self.folder / "two_boxes.urdf"
        self.urdf.write_text(
            URDF.format(
                visual=(self.folder / "visual/base.stl").as_posix(),
                collision=(self.folder / "collision/base.stl").as_posix(),
            )
        )

    def tearDown(self):
        self._env.stop()
        self._folder.cleanup()

    def test_meshes_with_the_same_name1(self):
        """Absolute meshes with the same file name convert to different OBJ files."""
        converted = Path(DrakeReadyURDFConverter(str(self.urdf)).convert_urdf())
        link = ET.parse(converted).getroot().find("link")
        visual = link.find("visual/geometry/mesh").get("filename")
        collision = link.find("collision/geometry/mesh").get("filename")
        self.assertNotEqual(visual, collision)

        sizes = {
            name: trimesh.load(converted.parent / name).extents.max()
            for name in (visual, collision)
        }
        self.assertAlmostEqual(sizes[visual], 0.4)
        self.assertAlmostEqual(sizes[collision], 0.05)

    def test_drake_elements_keep_their_prefix1(self):
        """A drake:collision_filter_group still filters collisions after conversion (base and handle are not neighbors, so only the group filters them)."""
        converted = DrakeReadyURDFConverter(str(self.urdf)).convert_urdf()
        builder = DiagramBuilder()
        plant, scene_graph = AddMultibodyPlantSceneGraph(builder, 0.0)
        Parser(plant).AddModels(str(converted))
        plant.Finalize()
        base, handle = (
            plant.GetCollisionGeometriesForBody(plant.GetBodyByName(link))[0]
            for link in ("base", "handle")
        )
        inspector = scene_graph.model_inspector()
        self.assertTrue(inspector.CollisionFiltered(base, handle))


if __name__ == "__main__":
    unittest.main()
