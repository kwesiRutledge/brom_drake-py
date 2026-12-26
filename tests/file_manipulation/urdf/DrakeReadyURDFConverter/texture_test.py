"""
Description:
    Tests that DrakeReadyURDFConverter copies material textures next to the new
    URDF, so a texture given as a package:// path no longer stops Drake from
    loading the converted model.
"""

import tempfile
import unittest
from pathlib import Path
from xml.etree.ElementTree import ElementTree

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pydrake.multibody.parsing import Parser
from pydrake.multibody.plant import MultibodyPlant

from brom_drake.file_manipulation.urdf import DrakeReadyURDFConverter

URDF = """<?xml version="1.0"?>
<robot name="{name}">
  <material name="painted">
    <texture filename="{texture}"/>
  </material>
  <link name="base_link">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <visual>
      <geometry><box size="0.1 0.1 0.1"/></geometry>
      <material name="painted"/>
    </visual>
  </link>
</robot>
"""


def make_package(root: Path, name: str, texture: str) -> Path:
    """A ROS-style package with a URDF whose material uses ``texture``."""
    (root / "urdf").mkdir(parents=True)
    (root / "materials").mkdir()
    (root / "package.xml").write_text(
        "<package><name>texture_test_package</name></package>"
    )
    plt.imsave(root / "materials" / "paint.png", np.zeros((4, 4, 3)))
    urdf = root / "urdf" / f"{name}.urdf"
    urdf.write_text(URDF.format(name=name, texture=texture))
    return urdf


def texture_filenames(urdf: Path):
    return [t.attrib["filename"] for t in ElementTree(file=urdf).iter("texture")]


def loads_in_drake(urdf: Path) -> bool:
    plant = MultibodyPlant(time_step=0.0)
    Parser(plant).AddModels(str(urdf))
    return True


class TextureConversionTest(unittest.TestCase):
    def test_package_texture_is_copied_and_relative(self):
        """Test that a package:// texture is copied and the URDF then loads."""
        with tempfile.TemporaryDirectory() as directory:
            urdf = make_package(
                Path(directory),
                "textured_box",
                "package://texture_test_package/materials/paint.png",
            )
            converted = Path(DrakeReadyURDFConverter(str(urdf)).convert_urdf())

        self.assertEqual(texture_filenames(converted), ["./materials/paint.png"])
        self.assertTrue((converted.parent / "materials" / "paint.png").is_file())
        self.assertTrue(loads_in_drake(converted))

    def test_missing_texture_becomes_a_color(self):
        """Test that a texture that cannot be found becomes grey, so the URDF loads."""
        with tempfile.TemporaryDirectory() as directory:
            urdf = make_package(
                Path(directory),
                "missing_texture_box",
                "package://texture_test_package/materials/not_there.png",
            )
            converted = Path(DrakeReadyURDFConverter(str(urdf)).convert_urdf())

        self.assertEqual(texture_filenames(converted), [])
        colors = [c.attrib["rgba"] for c in ElementTree(file=converted).iter("color")]
        self.assertEqual(colors, ["0.5 0.5 0.5 1.0"])
        self.assertTrue(loads_in_drake(converted))


if __name__ == "__main__":
    unittest.main()
