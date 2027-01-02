"""
HumanoidToteSort1: a Unitree G1 humanoid, standing at a steel work cart in a
warehouse, moves a part from one tote to another.

The robot and the task are those of ``HumanoidTabletop1``, which this
production builds on: the G1 stands at the world origin, facing +x, with its
pelvis held in place, and moves one object with its right arm and Dex1-1
gripper. The scene is what changes:

- **Cart**: a steel work cart (a top, four legs and a lower shelf) in place
  of the table.
- **Totes**: a grey pick tote and a blue place tote on the cart, each a floor
  and four thin walls with collision, so the planner steers around them.
- **Part**: a generic part (an orange, a blue or a green block or cylinder,
  ``TOTE_PARTS``, generated with brom's simple URDF writer) starting in
  the pick tote. The placement region is the
  inside of the place tote, marked by a yellow bin label.
- **Warehouse**: ``WarehouseDressing`` (a concrete floor, a pallet rack,
  yellow floor lines and a wall) and other parts waiting in the pick tote,
  all visual only. Record with ``RenderSettings.warehouse()``::

    production = HumanoidToteSort1(meshcat_port_number=None)
    production.add_cameras(render_settings=RenderSettings.warehouse())
    diagram, diagram_context = production.easy_cast_and_build(
        planning_algorithm, grasp_selection_algorithm, with_watcher=False,
        carry_planning_algorithm=carry_planning_algorithm,
    )

The starter script (``brom_drake/productions/starters/humanoid_tote_sort1.py``)
has a top-down grasp and an RRT-Connect planner that complete the task.

One part is moved per run. Sorting several parts, each into the tote for its
kind, needs a queue of picks around the pick-and-place script, which is not
built yet.
"""

from dataclasses import dataclass
from functools import lru_cache
import hashlib
import os
from pathlib import Path
import tempfile
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

import numpy as np
from pydrake.all import (
    Box,
    Cylinder,
    ModelInstanceIndex,
    MultibodyPlant,
    RigidTransform,
    RollPitchYaw,
    RotationMatrix,
)

# Internal Imports
import xml.etree.ElementTree as ET

from brom_drake.directories import get_brom_dir
from brom_drake.file_manipulation.urdf.shapes import BoxDefinition, CylinderDefinition
from brom_drake.file_manipulation.urdf.simple_writer.inertia_definition import (
    InertiaDefinition,
)
from brom_drake.file_manipulation.urdf.simple_writer.urdf_definition import (
    SimpleShapeURDFDefinition,
)
from brom_drake.productions.grasping.object_description import (
    ObjectCollisionShape,
    ObjectGeometry,
)
from brom_drake.productions.ids import ProductionID
from brom_drake.productions.pick_and_place.humanoid_tabletop1 import (
    HUMANOID_TABLETOP1_METRICS,
    HumanoidTabletop1,
)
from brom_drake.productions.types.base.scenario import (
    ChoiceParam,
    PoseParam,
    VectorParam,
    param,
)
from brom_drake.productions.types.pick_and_place.mp_and_grasping import (
    MotionPlanningAndGraspingProduction,
)
from brom_drake.scenery import WarehouseDressing, add_visual_boxes
from brom_drake.stations.classical import ArmChoice
from brom_drake.stations.classical.arm_choice import ARM_SPECS
from brom_drake.systems.video import CameraSpec
from brom_drake.utils.model_files import resolve_model_path
from brom_drake.utils.pick_and_place.placement_region import PlacementRegion


def _box_part(name: str, size, mass: float, rgba) -> SimpleShapeURDFDefinition:
    lx, ly, lz = size
    return SimpleShapeURDFDefinition(
        name=name,
        shape=BoxDefinition(size=tuple(size)),
        color=np.array(rgba),
        mass=mass,
        inertia=InertiaDefinition(
            ixx=mass * (ly**2 + lz**2) / 12.0,
            iyy=mass * (lx**2 + lz**2) / 12.0,
            izz=mass * (lx**2 + ly**2) / 12.0,
        ),
        mu_static=1.0,
        mu_dynamic=1.0,
    )


def _cylinder_part(
    name: str, radius: float, length: float, mass: float, rgba
) -> SimpleShapeURDFDefinition:
    side = mass * (3.0 * radius**2 + length**2) / 12.0
    return SimpleShapeURDFDefinition(
        name=name,
        shape=CylinderDefinition(radius=radius, length=length),
        color=np.array(rgba),
        mass=mass,
        inertia=InertiaDefinition(ixx=side, iyy=side, izz=mass * radius**2 / 2.0),
        mu_static=1.0,
        mu_dynamic=1.0,
    )


#: The parts a scenario may choose (choice ID -> shape definition), generated
#: with brom's simple URDF writer. Each stands upright in its model's frame,
#: narrow enough (4 to 5 cm) for the Dex1-1. ``tote_part_path`` writes one to
#: a URDF file.
TOTE_PARTS: Dict[str, SimpleShapeURDFDefinition] = {
    "orange_block": _box_part(
        "orange_block", (0.045, 0.045, 0.07), 0.15, (0.95, 0.5, 0.1, 1.0)
    ),
    "blue_block": _box_part(
        "blue_block", (0.05, 0.04, 0.06), 0.13, (0.13, 0.42, 0.85, 1.0)
    ),
    "green_cylinder": _cylinder_part(
        "green_cylinder", 0.022, 0.065, 0.11, (0.2, 0.65, 0.35, 1.0)
    ),
}


def tote_part_path(
    part: Union[str, SimpleShapeURDFDefinition], directory: Optional[Path] = None
) -> str:
    """
    *Description*

    Writes a tote part (a choice ID in ``TOTE_PARTS``, or any
    ``SimpleShapeURDFDefinition``) to a URDF file and returns its absolute
    path. The file is ``<directory>/<name>_<hash>.urdf``, by default under
    ``<BROM_DIR>/models/tote_parts``, where the hash is of the URDF's text: a
    file already there is reused, and a changed definition gets a new file.
    The file is written to a temporary name first and then moved into place,
    so processes that share the directory never read a half-written file.
    """
    defn = TOTE_PARTS[part] if isinstance(part, str) else part
    root = defn.as_urdf()
    ET.indent(root, space="\t")
    text = ET.tostring(root, encoding="unicode")
    digest = hashlib.sha256(text.encode()).hexdigest()[:10]
    if directory is None:
        directory = get_brom_dir() / "models" / "tote_parts"
    directory = Path(directory).resolve()
    path = directory / f"{defn.name}_{digest}.urdf"
    if path.exists():
        return str(path)
    directory.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=directory, suffix=".tmp")
    try:
        with os.fdopen(fd, "w") as f:
            f.write('<?xml version="1.0"?>\n' + text + "\n")
        umask = os.umask(0)
        os.umask(umask)
        os.chmod(tmp, 0o666 & ~umask)
        os.replace(tmp, path)
    except BaseException:
        if os.path.exists(tmp):
            os.remove(tmp)
        raise
    return str(path)


@lru_cache(maxsize=None)
def _part_geometry(choice: str) -> ObjectGeometry:
    """A tote part's collision geometry, from its definition (no file needed)."""
    shape = TOTE_PARTS[choice].shape
    if isinstance(shape, BoxDefinition):
        drake_shape = Box(*np.broadcast_to(np.array(shape.size, dtype=float), (3,)))
    else:
        drake_shape = Cylinder(shape.radius, shape.length)
    return ObjectGeometry([ObjectCollisionShape(choice, drake_shape, RigidTransform())])


#: The part moved by default
DEFAULT_TOTE_PART = "orange_block"

#: Saphira's custom metrics for this production: the same as HumanoidTabletop1's
HUMANOID_TOTE_SORT1_METRICS: Dict[str, Dict[str, str]] = dict(
    HUMANOID_TABLETOP1_METRICS
)


def part_reach(geometry) -> float:
    """
    *Description*

    How far (m) an upright part reaches from its origin in x and y, at any
    yaw: the largest horizontal distance of its collision geometry's
    bounding box corners from the origin.
    """
    lo, hi = geometry.world_bounding_box(RigidTransform())
    corners = np.array([[x, y] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])])
    return float(np.max(np.linalg.norm(corners, axis=1)))


def tote_boxes(
    size: Tuple[float, float], height: float, wall: float
) -> List[Tuple[Tuple[float, float, float], RigidTransform]]:
    """
    *Description*

    The boxes of an open tote in its own frame (origin at the center of its
    bottom): a floor and four walls.

    *Parameters*

    size: Tuple[float, float]
        The tote's outer size (x, y).

    height: float
        Its outer height, floor included.

    wall: float
        The thickness of its floor and walls.
    """
    lx, ly = size
    return [
        ((lx, ly, wall), RigidTransform([0.0, 0.0, wall / 2.0])),
        ((lx, wall, height), RigidTransform([0.0, (ly - wall) / 2.0, height / 2.0])),
        ((lx, wall, height), RigidTransform([0.0, -(ly - wall) / 2.0, height / 2.0])),
        ((wall, ly, height), RigidTransform([(lx - wall) / 2.0, 0.0, height / 2.0])),
        ((wall, ly, height), RigidTransform([-(lx - wall) / 2.0, 0.0, height / 2.0])),
    ]


class HumanoidToteSort1(HumanoidTabletop1):
    """
    *Description*

    A Unitree G1 humanoid, standing at a work cart in a warehouse, moves a
    part from the pick tote into the place tote with its right hand.

    The robot, the planning, the script, the success check and the metrics
    are ``HumanoidTabletop1``'s. See the module's docstring for the scene.

    *Attributes*

    The scene's dimensions are class attributes (in meters):

    table_center_xy, table_footprint, table_height
        The cart's center (x, y), its top's size and its top's height.

    pick_tote_center_xy, pick_tote_size
        The pick tote's center (x, y) on the cart and its outer size (x, y).

    place_tote_center_xy, place_tote_size
        The same for the place tote.

    tote_height, tote_wall
        Both totes' outer height and the thickness of their floors and walls.

    placement_region_size
        The default placement region's size (x, y, z), centered in the place
        tote and resting on its floor. The region holds where the part's
        origin may end up, so it is smaller than the tote's inside by at
        least a part's reach from its origin (at any yaw), and a part placed
        in it stays clear of the walls.

    The totes sit where the right hand reaches straight down (about 0.2 to
    0.3 m in front of the pelvis and up to 0.3 m to its right), which is why
    they are small. The ``Scenario``'s ranges keep the part's start and the
    placement region where the starter's grasp reaches them.

    ``pick_xy``, ``shelf_levels`` and ``placement_region_center_xy`` are
    worked out from the totes' attributes when this class is defined, and
    the ``Scenario`` checks against this class's totes. A subclass that
    moves a tote, or changes ``table_height`` or ``tote_wall``, must set
    those three attributes again and declare its own ``Scenario``: a subclass
    of ``HumanoidToteSort1.Scenario`` whose ``check_fields_together`` and
    ranges use the new totes, because the inherited checks read
    ``HumanoidToteSort1``'s attributes.
    """

    table_center_xy: Tuple[float, float] = (0.40, -0.05)
    table_footprint: Tuple[float, float] = (0.50, 0.80)
    table_height: float = 0.68

    pick_tote_center_xy: Tuple[float, float] = (0.24, -0.20)
    pick_tote_size: Tuple[float, float] = (0.17, 0.15)
    place_tote_center_xy: Tuple[float, float] = (0.27, 0.0)
    place_tote_size: Tuple[float, float] = (0.17, 0.17)
    tote_height: float = 0.09
    tote_wall: float = 0.005

    # The part starts in the middle of the pick tote, on its floor
    pick_xy: Tuple[float, float] = pick_tote_center_xy
    # The placement region rests on the place tote's floor
    shelf_levels: Tuple[float, ...] = (table_height + tote_wall,)
    placement_region_center_xy: Tuple[float, float] = place_tote_center_xy
    placement_region_size: Tuple[float, float, float] = (0.09, 0.09, 0.12)

    #: The other parts waiting in the pick tote (scenery, drawn as boxes): the
    #: choice ID of each (a block), and its center (x, y) relative to the pick
    #: tote's center. They sit to either side along x, clear of the fingers,
    #: which close along y.
    other_parts: Tuple[Tuple[str, Tuple[float, float]], ...] = (
        ("blue_block", (-0.054, 0.02)),
        ("blue_block", (0.054, -0.02)),
    )

    @dataclass
    class Scenario(MotionPlanningAndGraspingProduction.Scenario):
        """
        *Description*

        The initial conditions of HumanoidToteSort1 that a caller may change.
        Each field is a keyword argument of the constructor, with the same
        default. The ranges of ``X_WorldObject`` and ``placement_center``
        keep them where the right hand reaches them with the starter's
        top-down grasp. :py:meth:`check_fields_together` also checks that the
        part starts inside the pick tote's walls, on its floor, and that the
        placement region rests on the place tote's floor with room for the
        part (at any yaw) between the region and the walls.
        """

        arm: str = param(
            ChoiceParam(
                {arm.value: arm.value for arm in (ArmChoice.kUnitreeG1RightArm,)}
            ),
            "unitree_g1_right_arm",
            description="The robot: the Unitree G1's right arm, with its Dex1-1.",
            subject="robot",
        )
        start_configuration: list = param(
            VectorParam(
                7,
                ARM_SPECS[ArmChoice.kUnitreeG1RightArm].lower_limits,
                ARM_SPECS[ArmChoice.kUnitreeG1RightArm].upper_limits,
                "rad",
            ),
            description=(
                "The right arm's 7 joint positions at the start, within its "
                "joint limits."
            ),
            subject="robot",
        )
        start_pose: dict = param(
            # In front of the G1 and above the totes' rims
            PoseParam(xyz_min=(0.0, -0.5, 0.80), xyz_max=(0.6, 0.3, 1.3)),
            description=(
                "Pose of the arm's end_effector frame at the start, in the "
                "world frame, above the totes."
            ),
            subject="robot",
        )
        path_to_object: str = param(
            ChoiceParam(TOTE_PARTS),
            description="The part to move (None: the orange block).",
            subject="object",
        )
        X_WorldObject: dict = param(
            # Where the starter's grasp reaches into the pick tote (x beyond
            # 0.27 m is out of reach near its +y and -y walls);
            # check_fields_together keeps the part inside the walls and on
            # the floor
            PoseParam(xyz_min=(0.18, -0.25, 0.69), xyz_max=(0.27, -0.15, 0.80)),
            description=(
                "Pose of the part at the start, upright (roll and pitch 0), "
                "inside the pick tote and resting on its floor, where the "
                "right hand reaches it: x 0.18 to 0.27 m, y -0.25 to -0.15 m "
                "(None: upright in the tote's middle)."
            ),
            subject="object",
        )
        placement_center: list = param(
            # Where the starter's placement reaches into the place tote (the
            # open fingers meet the +y wall beyond y = 0.02 m). In x, and in
            # y for the larger parts, check_fields_together's room for the
            # part is the tighter limit
            VectorParam(3, (0.24, -0.03, 0.70), (0.30, 0.02, 1.0), "m"),
            description=(
                "Center of the placement region, a box that rests on the "
                "place tote's floor, where the right hand reaches it: x 0.24 "
                "to 0.30 m, y -0.03 to 0.02 m, with room for the part between "
                "the region and the walls (None: the tote's middle)."
            ),
        )
        placement_size: list = param(
            # Wider than 0.095 m leaves no room for even the smallest part
            # inside the place tote
            VectorParam(3, (0.05, 0.05, 0.05), (0.095, 0.095, 0.3), "m"),
            description=(
                "Size of the placement region (None: 0.09 x 0.09 m, tall "
                "enough for the part)."
            ),
        )
        placement_yaw_range: list = param(
            # The right wrist turns the part from about -95 to +10 degrees
            # from its grasp; outside that the starter finds no place pose
            VectorParam(2, (-1.65, -1.65), (0.2, 0.2), "rad"),
            description=(
                "The yaw (about world z) the part may rest at, as [min, max], "
                "within -1.65 to 0.2 rad, where the right wrist reaches "
                "(None: any yaw it reaches)."
            ),
        )
        grasp_gripper_command: list = param(
            VectorParam(1, (0.0,), (1.0,)),
            description=(
                "Gripper command that closes the gripper on the part, from 0 "
                "(open) to 1 (closed) (None: 0.9)."
            ),
            subject="robot",
        )

        @classmethod
        def check_fields_together(
            cls, values: Dict[str, Any], problems: List[str]
        ) -> None:
            """
            *Description*

            Checks the part's start against the pick tote and the placement
            region against the place tote, with the scene's dimensions from
            ``HumanoidToteSort1``.
            """
            scene = HumanoidToteSort1
            floor = scene.table_height + scene.tote_wall

            # The part: inside the pick tote's walls, on its floor
            if values["X_WorldObject"] is not None:
                pose = values["X_WorldObject"]
                X = RigidTransform(RollPitchYaw(pose["rpy"]), pose["xyz"])
                if not np.allclose(X.rotation().matrix()[:, 2], [0, 0, 1], atol=1e-6):
                    # The starter grasps from above, and the placement
                    # region's room for the part (part_reach) assumes it
                    # stands as modelled
                    problems.append(
                        "X_WorldObject: the part must start upright (roll and "
                        "pitch 0); only its yaw may change."
                    )
                choice = values["path_to_object"] or DEFAULT_TOTE_PART
                lo, hi = _part_geometry(choice).world_bounding_box(X)
                inner_lo, inner_hi = scene.tote_inside(
                    scene.pick_tote_center_xy, scene.pick_tote_size
                )
                if np.any(lo[:2] < inner_lo - 1e-9) or np.any(hi[:2] > inner_hi + 1e-9):
                    problems.append(
                        "X_WorldObject: the part does not fit inside the pick "
                        "tote's walls."
                    )
                if lo[2] < floor - 1e-3:
                    problems.append(
                        f"X_WorldObject: the part's lowest point (z = {lo[2]:.3f} "
                        f"m) is below the pick tote's floor (z = {floor:.3f} m)."
                    )
                elif lo[2] > floor + 0.02:
                    problems.append(
                        f"X_WorldObject: the part's lowest point (z = {lo[2]:.3f} "
                        f"m) is more than 0.02 m above the pick tote's floor."
                    )

            # The placement region: on the place tote's floor, with room for
            # the part (at any yaw) between the region and the walls
            reach = part_reach(
                _part_geometry(values["path_to_object"] or DEFAULT_TOTE_PART)
            )
            center, size = scene.placement_box_for(
                scene, values["placement_center"], values["placement_size"]
            )
            bottom = center[2] - size[2] / 2.0
            if abs(bottom - floor) > 0.01:
                problems.append(
                    "placement_center: the placement region's bottom is at "
                    f"z = {bottom:.3f} m, not on the place tote's floor "
                    f"(z = {floor:.3f} m, within 0.01 m)."
                )
            inner_lo, inner_hi = scene.tote_inside(
                scene.place_tote_center_xy, scene.place_tote_size
            )
            if np.any(center[:2] - size[:2] / 2.0 - reach < inner_lo - 1e-9) or np.any(
                center[:2] + size[:2] / 2.0 + reach > inner_hi + 1e-9
            ):
                problems.append(
                    "placement_center: the placement region, with room for the "
                    f"part ({reach:.3f} m from its origin), does not fit inside "
                    "the place tote's walls."
                )

            yaw_range = values["placement_yaw_range"]
            if yaw_range is not None and yaw_range[0] > yaw_range[1]:
                problems.append(
                    f"placement_yaw_range: the minimum ({yaw_range[0]}) is "
                    f"greater than the maximum ({yaw_range[1]})."
                )

    def __init__(
        self,
        path_to_object: Optional[Union[str, SimpleShapeURDFDefinition]] = None,
        arm: Union[ArmChoice, str] = ArmChoice.kUnitreeG1RightArm,
        X_WorldObject: Optional[RigidTransform] = None,
        placement_region: Optional[PlacementRegion] = None,
        placement_center: Optional[Sequence[float]] = None,
        placement_size: Optional[Sequence[float]] = None,
        placement_yaw_range: Optional[Sequence[float]] = None,
        placement_faces: Optional[str] = None,
        grasp_gripper_command: Optional[Sequence[float]] = None,
        warehouse_dressing: bool = True,
        time_step: float = 1e-3,
        meshcat_port_number: Optional[int] = 7001,
        **kwargs,
    ):
        """
        *Description*

        Builds the G1's station and works out the scene's poses, as
        ``HumanoidTabletop1`` does, with the totes in place of the table.

        *Parameters*

        path_to_object: str or SimpleShapeURDFDefinition, optional
            The part to move: a URDF/SDF file with one body, a Drake
            ``package://`` URL, or a ``SimpleShapeURDFDefinition`` (such as
            one of ``TOTE_PARTS``), which ``tote_part_path`` writes to a file.
            By default (None), the orange block in ``TOTE_PARTS``.

        warehouse_dressing: bool, optional
            Whether to add the warehouse scenery and the other parts in the
            pick tote (all visual only). Default is True.

        The other parameters are ``HumanoidTabletop1``'s; by default the part
        starts upright in the pick tote's middle and the placement region
        fills the middle of the place tote.
        """
        self.warehouse_dressing = warehouse_dressing
        super().__init__(
            (
                tote_part_path(DEFAULT_TOTE_PART)
                if path_to_object is None
                else (
                    tote_part_path(path_to_object)
                    if isinstance(path_to_object, SimpleShapeURDFDefinition)
                    else path_to_object
                )
            ),
            arm=arm,
            X_WorldObject=X_WorldObject,
            placement_region=placement_region,
            placement_center=placement_center,
            placement_size=placement_size,
            placement_yaw_range=placement_yaw_range,
            placement_faces=placement_faces,
            grasp_gripper_command=grasp_gripper_command,
            time_step=time_step,
            meshcat_port_number=meshcat_port_number,
            **kwargs,
        )
        self.plant.set_name("HumanoidToteSort1_Production_Plant")
        self.scene_graph.set_name("HumanoidToteSort1_Production_SceneGraph")

    # ------------------------------------------------------------------
    # Scene
    # ------------------------------------------------------------------

    @classmethod
    def tote_inside(
        cls, center_xy: Sequence[float], size: Sequence[float]
    ) -> Tuple[np.ndarray, np.ndarray]:
        """The inside of a tote's walls, as the lower and upper (x, y) corners."""
        half = np.array(size) / 2.0 - cls.tote_wall
        return np.array(center_xy) - half, np.array(center_xy) + half

    @property
    def tote_center(self) -> np.ndarray:
        """Where the part starts: ``pick_xy`` on the pick tote's floor."""
        return np.array([*self.pick_xy, self.tote_floor_height])

    @property
    def tote_floor_height(self) -> float:
        """The height of the pick tote's floor, where the part starts."""
        return self.table_height + self.tote_wall

    @staticmethod
    def tote_center_for(scene) -> np.ndarray:
        """Where the part starts, for the production or its class."""
        return np.array([*scene.pick_xy, scene.table_height + scene.tote_wall])

    def add_fixtures(
        self, plant: Optional[MultibodyPlant] = None
    ) -> List[ModelInstanceIndex]:
        """
        *Description*

        Adds the cart and the two totes (with collision) to ``plant``, by
        default the production's plant. In the production's own plant, and
        when ``warehouse_dressing`` is on, also adds the warehouse scenery and
        the other parts in the pick tote (visual only; never in the copy of
        the scene used for collision checks).
        """
        length, width = self.table_footprint
        top_t, leg, z_top = 0.04, 0.04, self.table_height
        cart_boxes = [
            ((length, width, top_t), RigidTransform([0.0, 0.0, z_top - top_t / 2.0]))
        ]
        cart_boxes += [
            (
                (leg, leg, z_top - top_t),
                RigidTransform(
                    [
                        sx * (length / 2.0 - leg),
                        sy * (width / 2.0 - leg),
                        (z_top - top_t) / 2.0,
                    ]
                ),
            )
            for sx in (-1, 1)
            for sy in (-1, 1)
        ]
        cart_boxes.append(
            (
                (length - 2 * leg, width - 2 * leg, 0.02),
                RigidTransform([0.0, 0.0, 0.15]),
            )
        )
        added = [
            self.add_fixture(
                "table",
                RigidTransform([*self.table_center_xy, 0.0]),
                cart_boxes,
                color=[0.30, 0.32, 0.35, 1.0],
                plant=plant,
            ),
            self.add_fixture(
                "pick_tote",
                RigidTransform([*self.pick_tote_center_xy, z_top]),
                tote_boxes(self.pick_tote_size, self.tote_height, self.tote_wall),
                color=[0.66, 0.68, 0.70, 1.0],
                plant=plant,
            ),
            self.add_fixture(
                "place_tote",
                RigidTransform([*self.place_tote_center_xy, z_top]),
                tote_boxes(self.place_tote_size, self.tote_height, self.tote_wall),
                color=[0.14, 0.38, 0.78, 1.0],
                plant=plant,
            ),
        ]
        in_production = plant is None or plant is self.plant
        if in_production and self.warehouse_dressing:
            WarehouseDressing().add_to(self.plant)
            self._add_other_parts()
        return added

    def _add_other_parts(self) -> None:
        """
        The other parts waiting in the pick tote (visual only), leaving out
        any that would overlap the part's start.
        """
        floor = self.tote_floor_height
        lo, hi = self.object_geometry.world_bounding_box(self.X_WorldObject)
        self.drawn_other_parts: List[Dict[str, Any]] = []
        for ii, (choice, offset_xy) in enumerate(self.other_parts):
            p_lo, p_hi = _part_geometry(choice).world_bounding_box(RigidTransform())
            half = (p_hi - p_lo) / 2.0
            xy = np.array(self.pick_tote_center_xy) + offset_xy
            # Leave it out if it would touch the part (3 mm apart at least)
            if np.all(xy - half[:2] < hi[:2] + 0.003) and np.all(
                xy + half[:2] > lo[:2] - 0.003
            ):
                continue
            add_visual_boxes(
                self.plant,
                f"other_part{ii}",
                RigidTransform([*xy, floor + half[2]]),
                [(tuple(2 * half), RigidTransform())],
                tuple(float(c) for c in TOTE_PARTS[choice].color),
            )
            self.drawn_other_parts.append(
                {"part": choice, "offset_xy": [float(v) for v in offset_xy]}
            )

    def add_placement_region_marker(
        self, plant: Optional[MultibodyPlant] = None
    ) -> ModelInstanceIndex:
        """
        *Description*

        Marks the place tote with a yellow label on its +x wall, the one that
        faces away from the G1 (visual only), in place of the base class's
        translucent box. The label marks the tote, wherever the placement
        region is inside it.
        """
        x_front = self.place_tote_center_xy[0] + self.place_tote_size[0] / 2.0
        return self.add_fixture(
            "placement_region",
            RigidTransform(
                [
                    x_front + 0.001,
                    self.place_tote_center_xy[1],
                    self.table_height + 0.6 * self.tote_height,
                ]
            ),
            [((0.002, 0.5 * self.place_tote_size[1], 0.035), RigidTransform())],
            color=[1.0, 0.82, 0.12, 1.0],
            collision=False,
            plant=plant,
        )

    def default_cameras(self) -> List[CameraSpec]:
        """
        *Description*

        The cameras used by ``add_cameras()`` when no cameras are given, at
        1280 x 720 (16:9), three of them tilted a degree or two about their
        view axis, like a handheld camera:

        - ``hero``: from the G1's front right, the robot, cart and rack.
        - ``closeup``: the two totes.
        - ``wide``: the whole cell, from further off to the left.
        - ``front``: facing the G1 across the cart.
        """
        totes = (np.array(self.pick_tote_center_xy) + self.place_tote_center_xy) / 2.0
        top = self.table_height
        return [
            _handheld("hero", [1.35, -1.15, 1.45], [0.15, -0.05, 0.85], 44, 1.5),
            _handheld(
                "closeup",
                [totes[0] + 0.53, totes[1] - 0.48, top + 0.34],
                [totes[0], totes[1], top + 0.06],
                42,
                -2.0,
            ),
            _handheld("wide", [2.4, 0.9, 1.7], [-0.2, -0.2, 0.9], 50, 0.0),
            _handheld("front", [1.45, -0.08, 1.2], [0.15, -0.08, 0.84], 40, 1.0),
        ]

    # ------------------------------------------------------------------
    # Results
    # ------------------------------------------------------------------

    @property
    def id(self) -> ProductionID:
        return ProductionID.kHumanoidToteSort1

    def _edit_metadata(self, metadata: Dict[str, Any]) -> None:
        super()._edit_metadata(metadata)
        metadata.pop("table", None)
        metadata["cart"] = {
            "center_xy": list(self.table_center_xy),
            "footprint": list(self.table_footprint),
            "height": self.table_height,
        }
        metadata["totes"] = {
            "pick": {
                "center_xy": list(self.pick_tote_center_xy),
                "size": list(self.pick_tote_size),
            },
            "place": {
                "center_xy": list(self.place_tote_center_xy),
                "size": list(self.place_tote_size),
            },
            "height": self.tote_height,
            "wall": self.tote_wall,
        }
        metadata["warehouse_dressing"] = self.warehouse_dressing
        metadata["other_parts"] = list(getattr(self, "drawn_other_parts", []))


def _handheld(
    name: str,
    position: Sequence[float],
    target: Sequence[float],
    fov_deg: float,
    roll_deg: float,
) -> CameraSpec:
    """
    A 1280 x 720 camera looking at ``target``, turned ``roll_deg`` about its
    view axis.
    """
    spec = CameraSpec.looking_at(
        name,
        position=position,
        target=target,
        fov_y=np.deg2rad(fov_deg),
        width=1280,
        height=720,
    )
    spec.X_PC = spec.X_PC @ RigidTransform(
        RotationMatrix.MakeZRotation(np.deg2rad(roll_deg))
    )
    return spec
