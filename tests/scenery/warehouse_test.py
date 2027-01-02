"""
Tests for brom_drake.scenery.warehouse: the generated concrete texture, the
visual-only scenery pieces, and a render of the dressed scene.
"""

from pathlib import Path
import os
import shutil
import tempfile
import unittest
import zlib

import numpy as np
from pydrake.geometry import RenderLabel, Rgba, Role
from pydrake.math import RigidTransform
from pydrake.multibody.plant import AddMultibodyPlantSceneGraph
from pydrake.systems.analysis import Simulator
from pydrake.systems.framework import DiagramBuilder

from brom_drake.all import (
    CameraSpec,
    RenderSettings,
    WarehouseDressing,
    add_cameras_to_builder,
)
from brom_drake.scenery.warehouse import (
    add_visual_boxes,
    concrete_texture,
    concrete_texture_path,
    write_png,
)


def read_png(path: Path) -> np.ndarray:
    """Reads a PNG that write_png() wrote (8-bit RGB, no filtering)."""
    data = Path(path).read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    pos, idat, width, height = 8, b"", None, None
    while pos < len(data):
        length = int.from_bytes(data[pos : pos + 4], "big")
        kind = data[pos + 4 : pos + 8]
        body = data[pos + 8 : pos + 8 + length]
        if kind == b"IHDR":
            width = int.from_bytes(body[0:4], "big")
            height = int.from_bytes(body[4:8], "big")
        elif kind == b"IDAT":
            idat += body
        pos += 12 + length
    raw = np.frombuffer(zlib.decompress(idat), dtype=np.uint8)
    rows = raw.reshape(height, 1 + width * 3)
    assert np.all(rows[:, 0] == 0)
    return rows[:, 1:].reshape(height, width, 3)


class TextureTest(unittest.TestCase):
    def test_write_png_round_trip1(self):
        rgb = (np.arange(6 * 5 * 3) % 256).astype(np.uint8).reshape(6, 5, 3)
        with tempfile.TemporaryDirectory() as tmp:
            path = write_png(Path(tmp) / "sub" / "a.png", rgb)
            np.testing.assert_array_equal(read_png(path), rgb)
        with self.assertRaises(ValueError):
            write_png("unused.png", np.zeros((4, 4), dtype=np.uint8))
        with self.assertRaises(ValueError):
            write_png("unused.png", np.zeros((4, 4, 3)))  # not uint8

    def test_concrete_texture1(self):
        a = concrete_texture(size=128, seed=3)
        self.assertEqual(a.shape, (128, 128, 3))
        self.assertEqual(a.dtype, np.uint8)
        np.testing.assert_array_equal(a, concrete_texture(size=128, seed=3))
        self.assertFalse(np.array_equal(a, concrete_texture(size=128, seed=4)))
        # A mid grey with some variation, and darker joints along the edges
        self.assertTrue(90 < a.mean() < 160)
        self.assertGreater(a.std(), 3)
        # Joints along the first row and column only, darker than any other
        # row or column, for any seed (the far edges meet the next tile's joints)
        for seed in range(5):
            gray = concrete_texture(size=128, seed=seed).mean(axis=2)
            rows, cols = gray.mean(axis=1), gray.mean(axis=0)
            self.assertLess(rows[0], rows[1:].min() - 10)
            self.assertLess(cols[0], cols[1:].min() - 10)
            self.assertGreater(rows[-1], rows[0] + 10)
            self.assertGreater(cols[-1], cols[0] + 10)
        with self.assertRaises(ValueError):
            concrete_texture(size=8)

    def test_concrete_texture_path1(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = concrete_texture_path(tmp)
            self.assertTrue(path.is_absolute())
            self.assertTrue(path.exists())
            first = path.stat().st_mtime_ns
            # Reused, not rewritten
            self.assertEqual(concrete_texture_path(tmp), path)
            self.assertEqual(path.stat().st_mtime_ns, first)
            self.assertEqual(read_png(path).shape, (512, 512, 3))
            self.assertEqual(list(Path(tmp).glob("*.tmp")), [])

    def test_concrete_texture_path_permissions1(self):
        """The cached texture is readable by others, as a plain write would be."""
        with tempfile.TemporaryDirectory() as tmp:
            umask = os.umask(0o022)
            try:
                path = concrete_texture_path(tmp)
            finally:
                os.umask(umask)
            self.assertEqual(path.stat().st_mode & 0o777, 0o644)

    def test_concrete_texture_path_relative_brom_dir1(self):
        """With a relative BROM_DIR, the path is still absolute (Drake needs it)."""
        with tempfile.TemporaryDirectory() as tmp:
            old_cwd, old_env = os.getcwd(), os.environ.get("BROM_DIR")
            try:
                os.chdir(tmp)
                os.environ["BROM_DIR"] = "relative_brom"
                path = concrete_texture_path()
                self.assertTrue(path.is_absolute())
                self.assertEqual(
                    path.parent, (Path(tmp) / "relative_brom" / "textures").resolve()
                )
            finally:
                os.chdir(old_cwd)
                if old_env is None:
                    os.environ.pop("BROM_DIR", None)
                else:
                    os.environ["BROM_DIR"] = old_env

    def test_concrete_texture_path_keeps_global_random_state1(self):
        """Writing the texture doesn't draw from NumPy's global generator,
        which brom's planners seed."""
        with tempfile.TemporaryDirectory() as tmp:
            np.random.seed(23)
            expected = np.random.rand(3)
            np.random.seed(23)
            concrete_texture_path(tmp)  # not cached yet: writes the file
            np.testing.assert_array_equal(np.random.rand(3), expected)

    def test_concrete_texture_path_in_parallel1(self):
        """
        Several processes that write the texture at the same moment, with the
        same global random seed, all succeed and leave no temporary files.
        """
        import multiprocessing

        n = 8
        with tempfile.TemporaryDirectory() as tmp:
            ctx = multiprocessing.get_context("spawn")
            barrier, results = ctx.Barrier(n), ctx.Queue()
            workers = [
                ctx.Process(target=_texture_path_in, args=(tmp, barrier, results))
                for _ in range(n)
            ]
            for worker in workers:
                worker.start()
            outcomes = [results.get(timeout=120) for _ in range(n)]
            for worker in workers:
                worker.join(timeout=30)
            self.assertEqual([o for o in outcomes if o.startswith("error")], [])
            self.assertEqual(len(set(outcomes)), 1)
            self.assertEqual(read_png(Path(outcomes[0])).shape, (512, 512, 3))
            self.assertEqual(list(Path(tmp).glob("*.tmp")), [])


def _texture_path_in(directory: str, barrier, results) -> None:
    np.random.seed(0)  # every worker with the same global seed
    barrier.wait()  # start writing together
    try:
        results.put(str(concrete_texture_path(directory)))
    except Exception as exc:  # reported to the test instead of lost
        results.put(f"error: {exc!r}")


class DressingTest(unittest.TestCase):
    def _build(self, dressing: WarehouseDressing):
        builder = DiagramBuilder()
        plant, scene_graph = AddMultibodyPlantSceneGraph(builder, time_step=1e-3)
        added = dressing.add_to(plant)
        plant.Finalize()
        return builder, plant, scene_graph, added

    def test_visual_only1(self):
        """Every piece has visual geometry and no collision geometry."""
        _, plant, scene_graph, added = self._build(WarehouseDressing())
        inspector = scene_graph.model_inspector()
        names = [plant.GetModelInstanceName(m) for m in added]
        self.assertEqual(
            names,
            [
                "warehouse_floor",
                "warehouse_rack_uprights",
                "warehouse_rack_beams",
                "warehouse_rack_decks",
                "warehouse_rack_boxes",
                "warehouse_floor_lines",
                "warehouse_wall",
            ],
        )
        for model in added:
            for body_index in plant.GetBodyIndices(model):
                frame_id = plant.GetBodyFrameIdOrThrow(body_index)
                self.assertGreater(
                    len(inspector.GetGeometries(frame_id, Role.kIllustration)), 0
                )
                self.assertGreater(
                    len(inspector.GetGeometries(frame_id, Role.kPerception)), 0
                )
                self.assertEqual(
                    len(inspector.GetGeometries(frame_id, Role.kProximity)), 0
                )
                for geometry_id in inspector.GetGeometries(frame_id, Role.kPerception):
                    label = inspector.GetPerceptionProperties(geometry_id).GetProperty(
                        "label", "id"
                    )
                    self.assertEqual(label, RenderLabel.kDontCare)

    def _geometries(self, plant, scene_graph, body_name, role=Role.kPerception):
        inspector = scene_graph.model_inspector()
        body = plant.GetBodyByName(body_name)
        return inspector, inspector.GetGeometries(
            plant.GetBodyFrameIdOrThrow(body.index()), role
        )

    def test_floor_slabs1(self):
        """
        The floor is a grid of slabs that covers floor_size (rounded up to
        whole slabs), each with the generated texture and a white tint.
        """
        dressing = WarehouseDressing(floor_size=(5.0, 3.0), slab_size=2.0)
        _, plant, scene_graph, _ = self._build(dressing)
        inspector, ids = self._geometries(plant, scene_graph, "warehouse_floor_body")
        self.assertEqual(len(ids), 3 * 2)
        centers = np.array([inspector.GetPoseInFrame(g).translation() for g in ids])
        np.testing.assert_allclose(
            sorted(set(np.round(centers[:, 0], 6))), [-2.0, 0.0, 2.0]
        )
        np.testing.assert_allclose(sorted(set(np.round(centers[:, 1], 6))), [-1.0, 1.0])
        for geometry_id in ids:
            shape = inspector.GetShape(geometry_id)
            self.assertAlmostEqual(shape.width(), 2.0)
            self.assertAlmostEqual(shape.depth(), 2.0)
            props = inspector.GetPerceptionProperties(geometry_id)
            self.assertEqual(
                Path(props.GetProperty("phong", "diffuse_map")), concrete_texture_path()
            )
            self.assertEqual(props.GetProperty("phong", "diffuse"), Rgba(1, 1, 1, 1))

    def test_floor_without_texture1(self):
        """Without the texture, no diffuse map, a concrete grey, or the given color."""
        _, plant, scene_graph, _ = self._build(WarehouseDressing(floor_texture=False))
        inspector, ids = self._geometries(plant, scene_graph, "warehouse_floor_body")
        props = inspector.GetPerceptionProperties(ids[0])
        self.assertFalse(props.HasProperty("phong", "diffuse_map"))
        diffuse = props.GetProperty("phong", "diffuse")
        self.assertLess(diffuse.r(), 0.7)

        _, plant, scene_graph, _ = self._build(
            WarehouseDressing(floor_color=(0.2, 0.3, 0.4, 1.0))
        )
        inspector, ids = self._geometries(plant, scene_graph, "warehouse_floor_body")
        self.assertEqual(
            inspector.GetIllustrationProperties(ids[0]).GetProperty("phong", "diffuse"),
            Rgba(0.2, 0.3, 0.4, 1.0),
        )

    def test_floor_below_ground_and_lines_above1(self):
        """The floor's top is just below z = 0 and the lines sit on top of it."""
        _, plant, scene_graph, _ = self._build(WarehouseDressing())
        context = plant.CreateDefaultContext()
        floor = plant.EvalBodyPoseInWorld(
            context, plant.GetBodyByName("warehouse_floor_body")
        )
        self.assertLess(floor.translation()[2] + 0.0005, 0.0)
        lines = plant.EvalBodyPoseInWorld(
            context, plant.GetBodyByName("warehouse_floor_lines_body")
        )
        self.assertAlmostEqual(lines.translation()[2], 0.0)

    def test_options1(self):
        """Pieces can be left out, and two dressings need different prefixes."""
        _, plant, _, added = self._build(
            WarehouseDressing(rack_center=None, lines_size=None, wall_x=None)
        )
        self.assertEqual(
            [plant.GetModelInstanceName(m) for m in added], ["warehouse_floor"]
        )

        plant, _ = AddMultibodyPlantSceneGraph(DiagramBuilder(), time_step=1e-3)
        WarehouseDressing().add_to(plant)
        with self.assertRaises(Exception):
            WarehouseDressing().add_to(plant)
        WarehouseDressing(name_prefix="second").add_to(plant)

        plant.Finalize()
        with self.assertRaises(RuntimeError):
            WarehouseDressing(name_prefix="third").add_to(plant)

    def test_rack_boxes_fit1(self):
        """Every box rests on a deck, under the next beam, inside the rack."""
        dressing = WarehouseDressing()
        _, plant, scene_graph, _ = self._build(dressing)
        inspector, ids = self._geometries(
            plant, scene_graph, "warehouse_rack_boxes_body", Role.kIllustration
        )
        self.assertGreater(len(ids), 6)
        _, deck_ids = self._geometries(
            plant, scene_graph, "warehouse_rack_decks_body", Role.kIllustration
        )
        deck_tops = sorted(
            inspector.GetPoseInFrame(g).translation()[2]
            + inspector.GetShape(g).height() / 2
            for g in deck_ids
        )
        beams = dressing.rack_beam_heights
        self.assertEqual(len(deck_tops), len(beams) - 1)
        for g in deck_ids:
            # Resting on the beams, and at least as wide as their outer faces
            self.assertGreaterEqual(
                inspector.GetShape(g).width(), dressing.rack_depth + 0.06 - 1e-9
            )
        for geometry_id in ids:
            shape = inspector.GetShape(geometry_id)
            size = np.array([shape.width(), shape.depth(), shape.height()])
            center = inspector.GetPoseInFrame(geometry_id).translation()
            bottom, top = center[2] - size[2] / 2, center[2] + size[2] / 2
            level = int(np.argmin([abs(bottom - d) for d in deck_tops]))
            self.assertAlmostEqual(bottom, deck_tops[level])
            self.assertLess(top, beams[level + 1] - dressing.BEAM_HEIGHT / 2)
            # Inside the uprights' inner faces
            self.assertLessEqual(
                abs(center[0]) + size[0] / 2, dressing.rack_depth / 2 - 0.04 + 1e-9
            )
            self.assertLessEqual(
                abs(center[1]) + size[1] / 2, dressing.rack_length / 2 + 1e-9
            )

    def test_boxes_clear_uprights_for_shallow_racks1(self):
        """Even a shallow rack's boxes stay inside its uprights."""
        for depth in (0.5, 0.6, 0.7):
            for seed in range(5):
                dressing = WarehouseDressing(rack_depth=depth, box_seed=seed)
                _, plant, scene_graph, _ = self._build(dressing)
                inspector, ids = self._geometries(
                    plant, scene_graph, "warehouse_rack_boxes_body", Role.kIllustration
                )
                for g in ids:
                    half = inspector.GetShape(g).width() / 2
                    x = inspector.GetPoseInFrame(g).translation()[0]
                    self.assertLessEqual(abs(x) + half, depth / 2 - 0.04 + 1e-9)

    def test_rack_pose1(self):
        """The rack stands at rack_center, turned by rack_yaw."""
        _, plant, _, _ = self._build(
            WarehouseDressing(rack_center=(0.2, 2.0), rack_yaw=np.pi / 2)
        )
        context = plant.CreateDefaultContext()
        X = plant.EvalBodyPoseInWorld(
            context, plant.GetBodyByName("warehouse_rack_beams_body")
        )
        np.testing.assert_allclose(X.translation(), [0.2, 2.0, 0.0], atol=1e-12)
        np.testing.assert_allclose(
            X.rotation().matrix() @ [0, 1, 0], [-1, 0, 0], atol=1e-12
        )

    def test_lines_and_wall1(self):
        """The lines frame lines_size (x by y), and the wall is 6 m tall."""
        dressing = WarehouseDressing(lines_size=(3.0, 1.0), line_width=0.1)
        _, plant, scene_graph, _ = self._build(dressing)
        inspector, ids = self._geometries(
            plant, scene_graph, "warehouse_floor_lines_body", Role.kIllustration
        )
        corners = []
        for g in ids:
            shape = inspector.GetShape(g)
            c = inspector.GetPoseInFrame(g).translation()
            corners += [
                c[:2] - [shape.width() / 2, shape.depth() / 2],
                c[:2] + [shape.width() / 2, shape.depth() / 2],
            ]
        corners = np.array(corners)
        np.testing.assert_allclose(
            corners.max(axis=0) - corners.min(axis=0), [3.0, 1.0]
        )

        inspector, (wall,) = self._geometries(
            plant, scene_graph, "warehouse_wall_body", Role.kIllustration
        )
        self.assertAlmostEqual(inspector.GetShape(wall).height(), 6.0)
        self.assertAlmostEqual(inspector.GetShape(wall).depth(), 12.0)

        # The wall spans the floor after it is rounded up to whole slabs
        _, plant, scene_graph, _ = self._build(WarehouseDressing(floor_size=(12, 13)))
        inspector, (wall,) = self._geometries(
            plant, scene_graph, "warehouse_wall_body", Role.kIllustration
        )
        self.assertAlmostEqual(inspector.GetShape(wall).depth(), 14.0)

    def test_validation1(self):
        with self.assertRaises(ValueError):
            WarehouseDressing(floor_size=(0.0, 2.0))
        with self.assertRaises(ValueError):
            WarehouseDressing(rack_beam_heights=(1.0, 0.5))
        with self.assertRaises(ValueError):
            WarehouseDressing(rack_beam_heights=(1.0,))
        with self.assertRaises(ValueError):
            WarehouseDressing(lines_size=(0.15, 2.0))
        with self.assertRaises(ValueError):
            WarehouseDressing(rack_beam_heights=(0.15, 0.3))  # no room for boxes
        with self.assertRaises(ValueError):
            WarehouseDressing(rack_beam_heights=(-0.2, 0.9))
        with self.assertRaises(ValueError):
            WarehouseDressing(line_width=0.0)
        with self.assertRaises(ValueError):
            WarehouseDressing(slab_size=0.0)

    def test_add_visual_boxes1(self):
        plant, _ = AddMultibodyPlantSceneGraph(DiagramBuilder(), time_step=1e-3)
        model = add_visual_boxes(
            plant,
            "crate",
            RigidTransform([1.0, 2.0, 0.0]),
            [((0.2, 0.2, 0.2), RigidTransform([0, 0, 0.1]))],
            [0.5, 0.4, 0.3, 1.0],
        )
        with self.assertRaises(ValueError):
            add_visual_boxes(
                plant, "bad", RigidTransform(), [], [1, 1, 1, 1], texture="rel.png"
            )
        plant.Finalize()
        body = plant.GetBodyByName("crate_body", model)
        context = plant.CreateDefaultContext()
        np.testing.assert_allclose(
            plant.EvalBodyPoseInWorld(context, body).translation(), [1.0, 2.0, 0.0]
        )


class DressingRenderTest(unittest.TestCase):
    OUTPUT_DIR = Path("./brom/test_videos/warehouse_dressing")

    def setUp(self):
        shutil.rmtree(self.OUTPUT_DIR, ignore_errors=True)

    def test_renders_textured_floor1(self):
        """
        Description
        -----------
        A camera looking straight down at the floor sees the concrete texture
        (varied greys), not the flat color of an untextured floor.
        """
        import imageio.v2 as imageio

        frames = {}
        for textured in (True, False):
            builder = DiagramBuilder()
            plant, scene_graph = AddMultibodyPlantSceneGraph(builder, time_step=1e-3)
            WarehouseDressing(
                floor_texture=textured, rack_center=None, lines_size=None, wall_x=None
            ).add_to(plant)
            plant.Finalize()
            camera = CameraSpec.looking_at(
                f"floor_{textured}",
                position=[0.0, 0.0, 3.0],
                target=[0.0, 0.01, 0.0],
                width=96,
                height=64,
                fps=10,
            )
            (recorder,) = add_cameras_to_builder(
                builder,
                scene_graph,
                [camera],
                plant=plant,
                output_dir=self.OUTPUT_DIR,
                render_settings=RenderSettings.warehouse(),
            )
            Simulator(builder.Build()).AdvanceTo(0.05)
            reader = imageio.get_reader(str(recorder.save()))
            frames[textured] = np.asarray(reader.get_data(0)).astype(float)
            reader.close()

        textured_gray = frames[True].mean(axis=2)
        flat_gray = frames[False].mean(axis=2)
        self.assertGreater(textured_gray.std(), flat_gray.std() + 2.0)
        self.assertLess(textured_gray.mean(), flat_gray.mean())  # concrete is grey


if __name__ == "__main__":
    unittest.main()
