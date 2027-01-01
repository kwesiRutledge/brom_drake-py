"""
Scenery that makes a simulated work cell look like a warehouse floor in videos.

Everything here is visual only: no collision geometry, no effect on planning
or contact. The pieces are built from boxes and one texture that is generated
in code (so there is no image file to license or ship):

- a concrete floor of square slabs, each textured with
  :py:func:`concrete_texture_path` (written once to ``<BROM_DIR>/textures``),
- a pallet rack with cardboard boxes on its shelves,
- yellow safety lines around the work cell,
- a back wall.

Pair it with :py:meth:`RenderSettings.warehouse()
<brom_drake.systems.video.RenderSettings.warehouse>` for overhead lighting.

Usage
-----

::

    from brom_drake.all import RenderSettings, WarehouseDressing

    # With your own diagram: before plant.Finalize()
    WarehouseDressing().add_to(plant)
    add_cameras_to_builder(builder, scene_graph, cameras, plant=plant,
                           render_settings=RenderSettings.warehouse())

In a production, add it from the production's ``add_fixtures(plant)``, to the
production's own plant only; the docs page on recording videos has an example.
"""

from dataclasses import dataclass
import math
import os
from pathlib import Path
import struct
import tempfile
from typing import List, Optional, Sequence, Tuple, Union
import zlib

import numpy as np
from pydrake.geometry import (
    Box,
    GeometryInstance,
    IllustrationProperties,
    PerceptionProperties,
    RenderLabel,
    Rgba,
)
from pydrake.math import RigidTransform, RotationMatrix
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import ModelInstanceIndex, SpatialInertia

from brom_drake.directories import get_brom_dir

#: A box's size (x, y, z) and its pose in the frame of the piece it belongs to.
BoxSpec = Tuple[Tuple[float, float, float], RigidTransform]

#: The version of the generated concrete texture. Change it when the
#: generator changes, so cached files from an older version are not reused.
CONCRETE_TEXTURE_VERSION = 1


def write_png(path: Union[str, Path], rgb: np.ndarray) -> Path:
    """
    *Description*

    Writes an RGB image to a PNG file, without any imaging library.

    *Parameters*

    path: Union[str, Path]
        Where to write the file. Its folder is created if needed.

    rgb: np.ndarray
        An (height, width, 3) array of ``uint8`` values.

    *Returns*

    path: Path
        The written file.
    """
    rgb = np.asarray(rgb)
    if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8:
        raise ValueError(
            "write_png() needs an (height, width, 3) uint8 array; "
            f"received shape {rgb.shape} and dtype {rgb.dtype}."
        )
    height, width, _ = rgb.shape
    # Each row starts with filter type 0 (none)
    raw = b"".join(b"\x00" + rgb[row].tobytes() for row in range(height))

    def chunk(kind: bytes, data: bytes) -> bytes:
        return (
            struct.pack(">I", len(data))
            + kind
            + data
            + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)
        )

    png = (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(raw, 9))
        + chunk(b"IEND", b"")
    )
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(png)
    return path


def concrete_texture(size: int = 512, seed: int = 0) -> np.ndarray:
    """
    *Description*

    Generates a square, grey, concrete-like texture: smooth blotches at a few
    scales, a fine grain, and darker expansion joints along the edges (so
    tiles of it read as floor slabs).

    *Parameters*

    size: int, optional
        The texture's width and height in pixels. Default is 512.

    seed: int, optional
        The random seed. The same seed always gives the same texture.

    *Returns*

    rgb: np.ndarray
        An (size, size, 3) ``uint8`` array.
    """
    if size < 16:
        raise ValueError(f"concrete_texture() needs size >= 16; received {size}.")
    rng = np.random.default_rng(seed)
    blotches = np.zeros((size, size))
    for cells, weight in ((4, 0.5), (16, 0.3), (64, 0.15)):
        grid = rng.normal(size=(cells + 1, cells + 1))
        # Bilinear interpolation of the coarse grid up to the full size
        t = np.linspace(0.0, cells, size, endpoint=False)
        i0 = np.floor(t).astype(int)
        f = t - i0
        rows = grid[i0] * (1 - f)[:, None] + grid[i0 + 1] * f[:, None]
        blotches += weight * (rows[:, i0] * (1 - f) + rows[:, i0 + 1] * f)
    blotches = (blotches - blotches.min()) / (np.ptp(blotches) + 1e-12)

    gray = 0.50 + 0.12 * (blotches - 0.5) + 0.03 * rng.normal(size=(size, size))
    # Expansion joints along two edges (they meet their neighbours' when tiled)
    joint = max(1, size // 256)
    gray[:joint, :] *= 0.75
    gray[:, :joint] *= 0.75

    rgb = np.stack([gray * 0.98, gray * 0.97, gray * 0.95], axis=-1)
    return (np.clip(rgb, 0.0, 1.0) * 255).astype(np.uint8)


def concrete_texture_path(directory: Optional[Union[str, Path]] = None) -> Path:
    """
    *Description*

    The path of the generated concrete texture, written the first time it is
    asked for and reused afterwards.

    *Parameters*

    directory: Union[str, Path], optional
        The folder to keep it in. Default is ``<BROM_DIR>/textures``.

    *Returns*

    path: Path
        The texture's PNG file (an absolute path, as Drake's renderer needs).
    """
    directory = (
        Path(directory) if directory is not None else get_brom_dir() / "textures"
    )
    path = (directory / f"concrete_v{CONCRETE_TEXTURE_VERSION}.png").resolve()
    if not path.exists():
        # Write to a unique temporary file first and move it into place, so a
        # reader never sees half a file and parallel writers don't collide.
        # (tempfile names don't touch NumPy's global random state, which
        # brom's planners seed.)
        path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(
            prefix=path.stem + ".", suffix=".tmp", dir=path.parent
        )
        os.close(fd)
        # mkstemp makes the file owner-only; give it the usual permissions
        # (as a plain open() would) so others sharing BROM_DIR can read it
        umask = os.umask(0)
        os.umask(umask)
        os.chmod(tmp, 0o666 & ~umask)
        try:
            write_png(tmp, concrete_texture())
            os.replace(tmp, path)
        finally:
            if os.path.exists(tmp):
                os.remove(tmp)
    return path


def add_visual_boxes(
    plant: MultibodyPlant,
    name: str,
    X_WorldPiece: RigidTransform,
    boxes: Sequence[BoxSpec],
    color: Sequence[float],
    texture: Optional[Union[str, Path]] = None,
) -> ModelInstanceIndex:
    """
    *Description*

    Adds a piece of scenery made of boxes, as its own model instance with one
    body welded to the world. The boxes are visual only (illustration and
    perception roles, no collision), and cameras' label images show them as
    ``RenderLabel.kDontCare`` (pixels to ignore), not as objects.

    *Parameters*

    plant: MultibodyPlant
        The plant to add it to. It must not be finalized.

    name: str
        The model instance's name. Its body is ``f"{name}_body"``.

    X_WorldPiece: RigidTransform
        The pose of the piece's frame in the world.

    boxes: Sequence[BoxSpec]
        Each box's size (x, y, z) and pose in the piece's frame.

    color: Sequence[float]
        The boxes' RGBA color. It tints the texture when there is one.

    texture: Union[str, Path], optional
        An image (PNG) to put on every face of each box, stretched to fit the
        face. Give an absolute path. Default is None (plain color).

    *Returns*

    model_index: ModelInstanceIndex
        The piece's model instance.
    """
    if texture is not None and not Path(texture).is_absolute():
        raise ValueError(
            f"add_visual_boxes() needs an absolute texture path; got {texture}."
        )
    model_index = plant.AddModelInstance(name)
    body = plant.AddRigidBody(
        f"{name}_body",
        model_index,
        SpatialInertia.SolidBoxWithMass(1.0, 0.1, 0.1, 0.1),
    )
    plant.WeldFrames(plant.world_frame(), body.body_frame(), X_WorldPiece)
    rgba = Rgba(*color)
    for ii, (size, X_PieceBox) in enumerate(boxes):
        instance = GeometryInstance(X_PieceBox, Box(*size), f"{name}_visual{ii}")
        illustration = IllustrationProperties()
        perception = PerceptionProperties()
        for props in (illustration, perception):
            props.AddProperty("phong", "diffuse", rgba)
            if texture is not None:
                props.AddProperty("phong", "diffuse_map", str(texture))
        perception.AddProperty("label", "id", RenderLabel.kDontCare)
        instance.set_illustration_properties(illustration)
        instance.set_perception_properties(perception)
        plant.RegisterVisualGeometry(body, instance)
    return model_index


@dataclass
class WarehouseDressing:
    """
    *Description*

    Warehouse scenery for a work cell near the world origin: a textured
    concrete floor, a pallet rack with boxes, yellow floor lines around the
    cell, and a back wall. Visual only.

    The defaults suit a robot standing at the origin, facing +x, with its
    work within about a meter: the rack stands behind it and the lines
    frame the cell.

    *Parameters*

    name_prefix: str, optional
        Prefix for the model instances' names (``f"{name_prefix}_floor"``
        and so on). Default is ``"warehouse"``. Use another prefix to add
        a second dressing to the same plant.

    floor_size: Tuple[float, float], optional
        The floor's size (x, y) in meters, centered on the origin. It is
        rounded up to whole slabs. Default is (12, 12).

    slab_size: float, optional
        The side of each square concrete slab, in meters. Each slab carries
        one copy of the texture, with an expansion joint along two of its
        edges, so neighbouring slabs share one joint. Default is 2.0.

    floor_texture: bool, optional
        Whether to texture the floor with concrete. Default is True.

    floor_color: Sequence[float], optional
        The floor's RGBA color. By default (None), white with the texture (so
        the texture shows as it is) and concrete grey without it.

    rack_center: Tuple[float, float], optional
        The rack's center (x, y) on the floor. Default is (-1.6, -0.05),
        behind a robot at the origin facing +x.

    rack_yaw: float, optional
        The rack's rotation about the vertical axis, in radians. At 0 it
        runs along y. Default is 0.

    rack_length: float, optional
        The rack's length in meters. Default is 3.2.

    rack_depth: float, optional
        The rack's depth in meters (between its front and back uprights).
        Default is 0.9.

    rack_beam_heights: Sequence[float], optional
        The heights of the rack's beams' centers, increasing and at least
        0.3 m apart. Each level but the top has a deck on its beams, with
        boxes on it. Default is (0.15, 0.95, 1.75, 2.5).

    box_seed: int, optional
        The seed for the boxes' sizes and gaps. Default is 7.

    lines_center: Tuple[float, float], optional
        The center (x, y) of the rectangle of floor lines. Default is
        (0.2, -0.05).

    lines_size: Tuple[float, float], optional
        The rectangle's size (x, y) in meters, or None for no lines.
        Default is (2.2, 2.1).

    line_width: float, optional
        The lines' width in meters (positive). Default is 0.08.

    wall_x: float, optional
        Where the back wall stands, as a plane of constant x, or None for no
        wall. Default is -2.6.
    """

    name_prefix: str = "warehouse"
    floor_size: Tuple[float, float] = (12.0, 12.0)
    slab_size: float = 2.0
    floor_texture: bool = True
    floor_color: Optional[Sequence[float]] = None
    rack_center: Optional[Tuple[float, float]] = (-1.6, -0.05)
    rack_yaw: float = 0.0
    rack_length: float = 3.2
    rack_depth: float = 0.9
    rack_beam_heights: Sequence[float] = (0.15, 0.95, 1.75, 2.5)
    box_seed: int = 7
    lines_center: Tuple[float, float] = (0.2, -0.05)
    lines_size: Optional[Tuple[float, float]] = (2.2, 2.1)
    line_width: float = 0.08
    wall_x: Optional[float] = -2.6

    #: Colors of the rack's uprights, beams, decks and boxes, the lines and the wall
    upright_color: Sequence[float] = (0.15, 0.32, 0.62, 1.0)
    beam_color: Sequence[float] = (0.93, 0.42, 0.10, 1.0)
    deck_color: Sequence[float] = (0.55, 0.57, 0.60, 1.0)
    box_color: Sequence[float] = (0.66, 0.50, 0.33, 1.0)
    line_color: Sequence[float] = (1.0, 0.85, 0.10, 1.0)
    wall_color: Sequence[float] = (0.55, 0.57, 0.58, 1.0)

    #: The rack's beams are this tall; decks this thick sit on them
    BEAM_HEIGHT = 0.1
    DECK_THICKNESS = 0.02

    def __post_init__(self):
        if min(self.floor_size) <= 0:
            raise ValueError(f"floor_size must be positive; got {self.floor_size}.")
        if self.slab_size <= 0:
            raise ValueError(f"slab_size must be positive; got {self.slab_size}.")
        if self.rack_length <= 0 or self.rack_depth <= 0:
            raise ValueError("rack_length and rack_depth must be positive.")
        beams = tuple(self.rack_beam_heights)
        if (
            len(beams) < 2
            or beams[0] < self.BEAM_HEIGHT / 2.0
            or any(b - a < 0.3 for a, b in zip(beams, beams[1:]))
        ):
            raise ValueError(
                "rack_beam_heights needs at least two heights, the lowest at least "
                f"{self.BEAM_HEIGHT / 2.0} m and each at least 0.3 m above the last; "
                f"got {beams}."
            )
        if self.line_width <= 0:
            raise ValueError(f"line_width must be positive; got {self.line_width}.")
        if self.lines_size is not None and min(self.lines_size) <= 2 * self.line_width:
            raise ValueError("lines_size must be more than twice line_width.")

    def add_to(self, plant: MultibodyPlant) -> List[ModelInstanceIndex]:
        """
        *Description*

        Adds the scenery to ``plant``, which must not be finalized yet.

        *Returns*

        model_indices: List[ModelInstanceIndex]
            The model instances added (floor, rack pieces, lines, wall).
        """
        if plant.is_finalized():
            raise RuntimeError("WarehouseDressing.add_to() needs an unfinalized plant.")
        added = [self._add_floor(plant)]
        if self.rack_center is not None:
            added += self._add_rack(plant)
        if self.lines_size is not None:
            added.append(self._add_lines(plant))
        if self.wall_x is not None:
            added.append(
                add_visual_boxes(
                    plant,
                    f"{self.name_prefix}_wall",
                    RigidTransform([self.wall_x, 0.0, 0.0]),
                    [
                        (
                            (0.1, self._floor_extent()[1], 6.0),
                            RigidTransform([0, 0, 3.0]),
                        )
                    ],
                    self.wall_color,
                )
            )
        return added

    # ------------------------------------------------------------------

    def _slab_counts(self) -> Tuple[int, int]:
        return tuple(
            max(1, math.ceil(size / self.slab_size - 1e-9)) for size in self.floor_size
        )

    def _floor_extent(self) -> Tuple[float, float]:
        """The floor's size (x, y) after rounding up to whole slabs."""
        return tuple(n * self.slab_size for n in self._slab_counts())

    def _add_floor(self, plant: MultibodyPlant) -> ModelInstanceIndex:
        color = self.floor_color
        if color is None:
            color = (
                (1.0, 1.0, 1.0, 1.0) if self.floor_texture else (0.5, 0.5, 0.49, 1.0)
            )
        nx, ny = self._slab_counts()
        thickness = 0.001
        slabs = [
            (
                (self.slab_size, self.slab_size, thickness),
                RigidTransform(
                    [
                        (i - (nx - 1) / 2.0) * self.slab_size,
                        (j - (ny - 1) / 2.0) * self.slab_size,
                        0.0,
                    ]
                ),
            )
            for i in range(nx)
            for j in range(ny)
        ]
        # Its top a hair below z = 0, so it never covers the plant's own ground
        return add_visual_boxes(
            plant,
            f"{self.name_prefix}_floor",
            RigidTransform([0.0, 0.0, -thickness / 2.0 - 1e-4]),
            slabs,
            color,
            texture=concrete_texture_path() if self.floor_texture else None,
        )

    def _add_rack(self, plant: MultibodyPlant) -> List[ModelInstanceIndex]:
        X_WorldRack = RigidTransform(
            RotationMatrix.MakeZRotation(self.rack_yaw), [*self.rack_center, 0.0]
        )
        half_l, half_d = self.rack_length / 2.0, self.rack_depth / 2.0
        beam_h, deck_t = self.BEAM_HEIGHT, self.DECK_THICKNESS
        top = self.rack_beam_heights[-1] + beam_h
        n_bays = max(1, int(round(self.rack_length / 1.6)))
        ys = np.linspace(-half_l, half_l, n_bays + 1)
        uprights = [
            ((0.08, 0.08, top), RigidTransform([x, y, top / 2.0]))
            for x in (-half_d, half_d)
            for y in ys
        ]
        beams = [
            ((0.06, self.rack_length, beam_h), RigidTransform([x, 0.0, h]))
            for x in (-half_d, half_d)
            for h in self.rack_beam_heights
        ]
        # A deck across each level but the top, resting on its two beams
        decks = [
            (
                (self.rack_depth + 0.06, self.rack_length, deck_t),
                RigidTransform([0.0, 0.0, h + beam_h / 2.0 + deck_t / 2.0]),
            )
            for h in self.rack_beam_heights[:-1]
        ]

        rng = np.random.default_rng(self.box_seed)
        boxes = []
        for lower, upper in zip(
            self.rack_beam_heights[:-1], self.rack_beam_heights[1:]
        ):
            deck_top = lower + beam_h / 2.0 + deck_t
            clearance = (upper - beam_h / 2.0) - deck_top
            y = -half_l + 0.1
            while True:
                width = rng.uniform(0.35, 0.6)
                # Inside the uprights' inner faces (0.04 m in from each side)
                depth = min(
                    rng.uniform(0.55, 0.9) * self.rack_depth, self.rack_depth - 0.1
                )
                height = rng.uniform(0.45, 0.85) * clearance
                if y + width > half_l - 0.1:
                    break
                boxes.append(
                    (
                        (depth, width, height),
                        RigidTransform([0.0, y + width / 2.0, deck_top + height / 2.0]),
                    )
                )
                y += width + rng.uniform(0.03, 0.12)

        p = self.name_prefix
        return [
            add_visual_boxes(
                plant, f"{p}_rack_uprights", X_WorldRack, uprights, self.upright_color
            ),
            add_visual_boxes(
                plant, f"{p}_rack_beams", X_WorldRack, beams, self.beam_color
            ),
            add_visual_boxes(
                plant, f"{p}_rack_decks", X_WorldRack, decks, self.deck_color
            ),
            add_visual_boxes(
                plant, f"{p}_rack_boxes", X_WorldRack, boxes, self.box_color
            ),
        ]

    def _add_lines(self, plant: MultibodyPlant) -> ModelInstanceIndex:
        lx, ly = self.lines_size
        w, t = self.line_width, 0.002
        lines = [
            ((lx, w, t), RigidTransform([0.0, (ly - w) / 2.0, t / 2.0])),
            ((lx, w, t), RigidTransform([0.0, -(ly - w) / 2.0, t / 2.0])),
            ((w, ly - 2 * w, t), RigidTransform([(lx - w) / 2.0, 0.0, t / 2.0])),
            ((w, ly - 2 * w, t), RigidTransform([-(lx - w) / 2.0, 0.0, t / 2.0])),
        ]
        return add_visual_boxes(
            plant,
            f"{self.name_prefix}_floor_lines",
            RigidTransform([*self.lines_center, 0.0]),
            lines,
            self.line_color,
        )
