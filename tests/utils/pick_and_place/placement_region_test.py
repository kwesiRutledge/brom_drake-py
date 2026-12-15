"""
Description
-----------
Tests for PlacementRegion: the sugar box's stable faces, the faces a
top-down grasp rules out, the candidate place poses, and the checks for
whether an object is inside the region and at rest.
"""

import unittest

import numpy as np
from pydrake.all import Box, HPolyhedron, RigidTransform, RotationMatrix

# Internal Imports
from brom_drake.productions.grasping.object_description import (
    ObjectCollisionShape,
    ObjectGeometry,
)
from brom_drake.robots.gripper_geometry import GRIPPER_FINGER_PADS
from brom_drake.robots.gripper_type import GripperType
from brom_drake.utils.pick_and_place import PlacementRegion

SUGAR_BOX_URL = "package://drake_models/ycb/004_sugar_box.sdf"

# How the sugar box stands in WarehouseLogistics1's tote: its +x up.
R_WorldObject_tote = RotationMatrix(
    np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]])
)

# A top-down grasp of the standing box: the gripper's z (approach) along the
# object's -x, its fingers closing along the object's z (the 39 mm thickness).
R_ObjectGripper = RotationMatrix(np.column_stack([[0, -1, 0], [0, 0, 1], [-1, 0, 0]]))
X_ObjectGripper_grasp = RigidTransform(
    R_ObjectGripper, [0.0434 - 0.025, 0.0, 0.0]
) @ RigidTransform([0.0, 0.0, -0.13])

PADS = GRIPPER_FINGER_PADS[GripperType.Robotiq_2f_85]


def default_region(**kwargs) -> PlacementRegion:
    return PlacementRegion.box_on_shelf(
        center=[0.0, 0.55, 1.01], size=[0.30, 0.20, 0.12], **kwargs
    )


class PlacementRegionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.geometry = ObjectGeometry.from_model_file(SUGAR_BOX_URL)
        cls.faces = PlacementRegion.stable_faces(cls.geometry)
        cls.ruled_out = PlacementRegion.faces_ruled_out_by_grasp(
            cls.geometry,
            cls.faces,
            X_ObjectGripper_grasp,
            PADS.p_BaseGraspPoint_open,
            PADS.closing_axis,
        )

    def face_with_normal(self, normal):
        return next(
            f for f in self.faces if np.allclose(f.normal_Object, normal, atol=1e-6)
        )

    def test_sugar_box_has_six_stable_faces1(self):
        """
        The sugar box rests on any of its six faces. Each face's orientation
        turns its normal to world -z, and its rest height is half the box's
        size along that normal.
        """
        self.assertEqual(len(self.faces), 6)
        self.assertEqual([f.index for f in self.faces], list(range(6)))
        normals = sorted(tuple(np.round(f.normal_Object, 6)) for f in self.faces)
        expected = sorted(
            tuple(float(s) * np.eye(3)[axis]) for axis in range(3) for s in (1, -1)
        )
        np.testing.assert_allclose(normals, expected, atol=1e-6)

        half_size = np.array([0.0867, 0.1703, 0.0391]) / 2.0
        for face in self.faces:
            down = face.R_WorldObject.matrix() @ face.normal_Object
            np.testing.assert_allclose(down, [0.0, 0.0, -1.0], atol=1e-9)
            axis = int(np.argmax(np.abs(face.normal_Object)))
            # The model's tiny corner spheres sit 0.5 mm outside the box.
            self.assertAlmostEqual(face.rest_height, half_size[axis], delta=1e-3)

        # Largest faces first
        areas = [f.area for f in self.faces]
        self.assertEqual(areas, sorted(areas, reverse=True))

    def test_a_tipping_face_is_not_stable1(self):
        """
        An L-shaped object (a plate with a post at its +x end) whose center
        of mass is in the post: it rests on its bottom and on its +x side,
        but not on its -x end, where the center of mass is far above the
        narrow face.
        """
        geometry = ObjectGeometry(
            collision_shapes=[
                ObjectCollisionShape("plate", Box(0.4, 0.1, 0.02), RigidTransform()),
                ObjectCollisionShape(
                    "post", Box(0.02, 0.1, 0.4), RigidTransform([0.19, 0.0, 0.2])
                ),
            ]
        )
        faces = PlacementRegion.stable_faces(geometry, p_ObjectCom=[0.19, 0.0, 0.2])
        normals = [tuple(np.round(f.normal_Object, 6) + 0.0) for f in faces]
        self.assertIn((0.0, 0.0, -1.0), normals)
        self.assertIn((1.0, 0.0, 0.0), normals)
        self.assertNotIn((-1.0, 0.0, 0.0), normals)

    def test_face_down1(self):
        """
        In the tote, the standing box rests on its -x face.
        """
        face = PlacementRegion.face_down(self.faces, R_WorldObject_tote)
        np.testing.assert_allclose(face.normal_Object, [-1.0, 0.0, 0.0], atol=1e-9)

    def test_grasp_rules_out_pad_faces_and_the_face_above1(self):
        """
        The top-down pinch touches the two large (+-z) faces, and placing the
        box on its +x face would put the gripper under it. That leaves the
        -x face (as in the tote) and the two end (+-y) faces.
        """
        pad_faces = {
            self.face_with_normal([0, 0, 1]).index,
            self.face_with_normal([0, 0, -1]).index,
        }
        above = self.face_with_normal([1, 0, 0]).index
        self.assertEqual(set(self.ruled_out), pad_faces | {above})
        for index in pad_faces:
            self.assertIn("finger pad", self.ruled_out[index])
        self.assertIn("below", self.ruled_out[above])

    def test_candidates_cover_allowed_faces_and_yaws1(self):
        """
        With the default region, the candidates cover every face the grasp
        allows, across the full yaw range, and none of the faces it rules
        out. The first one is the tote's face, with the gripper turned as
        little as possible (here, not at all).
        """
        region = default_region()
        candidates = list(
            region.candidate_poses(
                self.geometry,
                X_ObjectGripper_grasp,
                faces=self.faces,
                ruled_out=self.ruled_out,
                R_WorldObject_start=R_WorldObject_tote,
                n_positions=2,
            )
        )
        allowed = {f.index for f in self.faces} - set(self.ruled_out)
        self.assertEqual({c.face.index for c in candidates}, allowed)
        for index in allowed:
            yaws = sorted(
                {round(c.yaw, 9) for c in candidates if c.face.index == index}
            )
            self.assertEqual(len(yaws), region.n_yaw_samples)
            self.assertAlmostEqual(yaws[0], -np.pi)
            self.assertGreater(
                yaws[-1], np.pi - 2 * np.pi / region.n_yaw_samples - 1e-9
            )

        first = candidates[0]
        self.assertEqual(first.face.index, self.face_with_normal([-1, 0, 0]).index)
        self.assertTrue(
            first.X_WorldObject.rotation().IsNearlyEqualTo(R_WorldObject_tote, 1e-9)
        )
        np.testing.assert_allclose(first.X_WorldObject.translation()[:2], [0.0, 0.55])

        for c in candidates:
            self.assertTrue(region.contains(c.X_WorldObject))
            rest_z = region.support_height + c.face.rest_height + region.drop_clearance
            self.assertAlmostEqual(c.X_WorldObject.translation()[2], rest_z)

    def test_allowed_faces_and_yaw_range1(self):
        """
        allowed_faces and yaw_range narrow the candidates.
        """
        tote_face = self.face_with_normal([-1, 0, 0]).index
        region = default_region(
            allowed_faces=[tote_face], yaw_range=(0.0, np.pi / 2), n_yaw_samples=3
        )
        candidates = list(
            region.candidate_poses(
                self.geometry, X_ObjectGripper_grasp, ruled_out=self.ruled_out
            )
        )
        self.assertEqual({c.face.index for c in candidates}, {tote_face})
        np.testing.assert_allclose(
            sorted({c.yaw for c in candidates}), [0.0, np.pi / 4, np.pi / 2]
        )

    def test_contains1(self):
        """
        contains() accepts the region's center (with any orientation) and
        rejects a point 1 cm outside it.
        """
        region = default_region()
        center = region.center()
        np.testing.assert_allclose(center, [0.0, 0.55, 1.01])
        self.assertTrue(region.contains(RigidTransform(center)))
        self.assertTrue(
            region.contains(RigidTransform(RotationMatrix.MakeXRotation(1.0), center))
        )
        self.assertFalse(region.contains(RigidTransform(center + [0.16, 0.0, 0.0])))
        self.assertFalse(region.contains(RigidTransform(center + [0.0, 0.0, -0.07])))

    def test_placed1(self):
        """
        placed() rejects an object still sliding faster than rest_speed, or
        not yet still for rest_duration, and accepts one lying on its side
        inside the region.
        """
        region = default_region()
        on_its_side = RigidTransform(
            RotationMatrix.MakeYRotation(np.pi / 2), [0.05, 0.6, 0.98]
        )
        times = np.arange(0.0, 1.0, 0.01)
        sliding = [(t, 0.05) for t in times]
        still = [(t, 0.002) for t in times]
        just_stopped = [(t, 0.05 if t < 0.7 else 0.002) for t in times]

        self.assertFalse(region.placed(on_its_side, sliding))
        self.assertFalse(region.placed(on_its_side, just_stopped))
        self.assertFalse(region.placed(on_its_side, []))
        self.assertFalse(region.placed(on_its_side, still[:10]))  # only 0.09 s
        self.assertTrue(region.placed(on_its_side, still))
        outside = RigidTransform(on_its_side.rotation(), [0.5, 0.6, 0.98])
        self.assertFalse(region.placed(outside, still))

    def test_bounding_box_of_a_general_region1(self):
        """
        bounding_box() works for regions not made by box_on_shelf, and
        center() is inside them.
        """
        box = HPolyhedron.MakeBox([0.0, 0.0, 1.0], [0.2, 0.1, 1.1])
        region = PlacementRegion(positions=box, support_height=1.0)
        lower, upper = region.bounding_box()
        np.testing.assert_allclose(lower, [0.0, 0.0, 1.0], atol=1e-7)
        np.testing.assert_allclose(upper, [0.2, 0.1, 1.1], atol=1e-7)
        self.assertTrue(region.contains(RigidTransform(region.center())))

    def test_invalid_regions1(self):
        """
        A region needs 3D, bounded positions and a valid yaw range.
        """
        with self.assertRaises(ValueError):
            PlacementRegion(
                positions=HPolyhedron.MakeBox([0.0, 0.0], [1.0, 1.0]),
                support_height=0.0,
            )
        with self.assertRaises(ValueError):
            default_region(yaw_range=(1.0, 0.0))
        with self.assertRaises(ValueError):
            default_region(n_yaw_samples=0)
        with self.assertRaises(ValueError):
            PlacementRegion.box_on_shelf([0.0, 0.0, 0.0], [0.1, 0.0, 0.1])


if __name__ == "__main__":
    unittest.main()
