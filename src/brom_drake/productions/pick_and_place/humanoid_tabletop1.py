"""
HumanoidTabletop1: a Unitree G1 humanoid picks a can up from a table and puts
it down in another spot on the same table.

The G1 stands at the world origin, facing +x, with its pelvis held in place
(``UnitreeG1RightArmStation``). Its right arm (7 joints) moves; every other joint is
locked by the station's joint profile. A table stands in front of it, with the
YCB tomato soup can upright on the table's right side and the placement region
(a box drawn on the table) to its left::

    from brom_drake.productions.all import HumanoidTabletop1

    production = HumanoidTabletop1(meshcat_port_number=None)
    diagram, diagram_context = production.add_cast_and_build(with_watcher=False)

The task works as in ``WarehouseLogistics1``, which this production builds on:
``easy_cast_and_build()`` plans the grasp (from a grasp selection algorithm),
the placement (in the placement region, on the face the can stands on) and
the arm's motion for each phase, and adds the script that runs them. Give
the simulator the production's termination monitor, then check the placement::

    diagram, diagram_context = production.easy_cast_and_build(
        planning_algorithm, grasp_selection_algorithm, with_watcher=False,
        carry_planning_algorithm=carry_planning_algorithm,
    )
    simulator = Simulator(diagram, diagram_context)
    production.add_termination_monitor(simulator)
    simulator.AdvanceTo(production.time_limit)
    production.evaluate_placement(diagram_context)  # placement_success
    production.metrics()  # for Saphira

The starter script (``brom_drake/productions/starters/humanoid_tabletop1.py``)
has a top-down grasp and an RRT-Connect planner that complete the task.
"""

from dataclasses import dataclass
from functools import lru_cache
from types import MappingProxyType
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple, Union

import numpy as np
from pydrake.all import (
    ModelInstanceIndex,
    MultibodyPlant,
    RigidTransform,
    RollPitchYaw,
    RotationMatrix,
)

# Internal Imports
from brom_drake.productions.ids import ProductionID
from brom_drake.productions.grasping.object_description import ObjectGeometry
from brom_drake.productions.pick_and_place.warehouse_logistics1 import (
    PLACEMENT_FACES,
    WarehouseLogistics1,
)
from brom_drake.utils.model_files import resolve_model_path
from brom_drake.productions.types.base.scenario import (
    ChoiceParam,
    PoseParam,
    VectorParam,
    param,
)
from brom_drake.productions.types.pick_and_place.mp_and_grasping import (
    MotionPlanningAndGraspingProduction,
)
from brom_drake.productions.types.pick_and_place.script import (
    PickAndPlaceScriptState,
)
from brom_drake.robots.humanoids import G1_STANDING_PELVIS_HEIGHT
from brom_drake.stations.classical import ArmChoice
from brom_drake.stations.classical.arm_choice import ARM_SPECS
from brom_drake.systems.video import CameraSpec
from brom_drake.utils.pick_and_place.placement_region import PlacementRegion

#: The YCB tomato soup can from Drake's drake_models package (66 mm across,
#: 101 mm tall). Its model's axis is the model's y axis.
SOUP_CAN_URL = "package://drake_models/ycb/005_tomato_soup_can.sdf"

#: The objects a scenario may choose (choice ID -> model URL)
TABLETOP_OBJECT_URLS: Dict[str, str] = {"ycb_005_tomato_soup_can": SOUP_CAN_URL}

#: The soup can stands upright: the model's y axis (the can's axis) along world z
TABLETOP_OBJECT_ORIENTATIONS: Mapping[str, RotationMatrix] = MappingProxyType(
    {SOUP_CAN_URL: RotationMatrix.MakeXRotation(np.pi / 2.0)}
)

#: How far the Dex1-1 closes on the object, from 0 (open) to 1 (closed). At 0.9
#: each finger squeezes the soup can with about 11 N.
DEFAULT_DEX1_GRASP_GRIPPER_COMMAND = [0.9]

#: Saphira's custom metrics for this production (see ``metrics()``): the name of
#: each metric, whether higher or lower is better, and its unit
HUMANOID_TABLETOP1_METRICS: Dict[str, Dict[str, str]] = {
    "Pick and Place: Placement Success": {"better": "higher"},
    "Pick and Place: Distance to Region Center": {"better": "lower", "unit": "m"},
    "Pick and Place: Task Time": {"better": "lower", "unit": "s"},
    "Pick and Place: Planning Time": {"better": "lower", "unit": "s"},
    "Pick and Place: Path Length": {"better": "lower", "unit": "rad"},
    "Pick and Place: Min Path Clearance": {"better": "higher", "unit": "m"},
    "Pick and Place: Carry Tilt": {"better": "lower", "unit": "rad"},
}


@lru_cache(maxsize=None)
def _object_geometry(url: str) -> ObjectGeometry:
    """An object model's geometry, read once."""
    return ObjectGeometry.from_model_file(resolve_model_path(url))


class HumanoidTabletop1(WarehouseLogistics1):
    """
    *Description*

    A Unitree G1 humanoid, standing at a table, picks up a can with its right
    hand and puts it down in the placement region on the same table.

    The world frame is on the floor between the G1's feet, with z up and x
    pointing the way the G1 faces.

    - **Robot**: a ``UnitreeG1RightArmStation`` with its pelvis welded at standing
      height (``G1_STANDING_PELVIS_HEIGHT``) above the origin. The right arm
      moves (``ArmChoice.kUnitreeG1RightArm``); the legs, waist, left arm and
      left gripper are locked. The right hand is a Dex1-1 two-finger gripper.
    - **Table**: a fixed box in front of the G1, its top at ``table_height``.
    - **Object**: a free body standing on the table at ``pick_xy`` (by default
      the YCB tomato soup can, upright).
    - **Placement region**: a box on the table (drawn translucent, with no
      collision geometry) where the object should end up, standing on the
      same face. By default it is 0.22 m to the left of the pick spot.

    Both spots are where the right hand can reach straight down: about 0.2 to
    0.3 m in front of the pelvis and up to 0.3 m to its right.

    *Attributes*

    The scene's dimensions are class attributes (in meters), so a subclass
    can change them:

    table_center_xy, table_footprint, table_height
        The table's center (x, y), its size (along x, along y) and the height
        of its top. A subclass that changes ``table_height`` must set
        ``shelf_levels = (table_height,)`` too (the placement region rests on
        the first of ``shelf_levels``), and should re-declare the
        ``Scenario``'s ranges, which follow this class's table.

    pick_xy
        Where the object stands at the start (its center, in x and y).

    placement_region_center_xy, placement_region_size
        The default placement region's center (x, y) and size (x, y, z), on
        the table top. Its height grows, if needed, to fit the object.

    X_PedestalHome
        The start pose of the arm's ``end_effector`` frame relative to the
        pelvis (the robot's base): pointing down, in front of the right hip.
    """

    supported_arms: Tuple[ArmChoice, ...] = (ArmChoice.kUnitreeG1RightArm,)
    default_pedestal_position: Tuple[float, float, float] = (
        0.0,
        0.0,
        G1_STANDING_PELVIS_HEIGHT,
    )
    object_orientations = TABLETOP_OBJECT_ORIENTATIONS

    table_center_xy: Tuple[float, float] = (0.40, -0.05)
    table_footprint: Tuple[float, float] = (0.50, 0.80)
    table_height: float = 0.68

    pick_xy: Tuple[float, float] = (0.25, -0.22)

    #: How far (m) the placement region must stay from the object's start, for
    #: the Scenario check: about the soup can's radius, so it assumes the can
    #: stands upright (on its side, the can reaches 50.5 mm along its axis)
    start_spot_margin: float = 0.035

    #: Constructor arguments of the base class that this production refuses:
    #: the G1 stands at the world origin with its Dex1-1
    refused_arguments: Tuple[str, ...] = (
        "pedestal_position",
        "pedestal_yaw",
        "gripper_type",
    )

    # The placement region rests on the table top (the base class calls the
    # surface it rests on a shelf)
    shelf_levels: Tuple[float, ...] = (table_height,)
    placement_region_center_xy: Tuple[float, float] = (0.25, 0.0)
    placement_region_size: Tuple[float, float, float] = (0.14, 0.14, 0.12)

    X_PedestalHome: RigidTransform = RigidTransform(
        RollPitchYaw(np.pi, 0.0, 0.0), np.array([0.22, -0.12, 0.08])
    )
    home_ik_seeds: Dict[ArmChoice, Tuple[float, ...]] = {}

    @dataclass
    class Scenario(MotionPlanningAndGraspingProduction.Scenario):
        """
        *Description*

        The initial conditions of HumanoidTabletop1 that a caller may change.
        Each field is a keyword argument of the constructor, with the same
        default. The fields' own ranges keep the start configuration within the
        right arm's joint limits, and the object and the placement region where
        the right hand (with the starter's top-down grasp) reaches them.
        :py:meth:`check_fields_together` also checks that the object starts on
        or above the table top (not inside it), that the placement region
        rests on the table top, within it, and that the region stays
        ``start_spot_margin`` clear of the object's start.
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
            # In front of the G1 and above the table top
            PoseParam(xyz_min=(0.0, -0.5, 0.75), xyz_max=(0.6, 0.3, 1.3)),
            description=(
                "Pose of the arm's end_effector frame at the start, in the "
                "world frame, above the table."
            ),
            subject="robot",
        )
        path_to_object: str = param(
            ChoiceParam(TABLETOP_OBJECT_URLS),
            description="The object to move (None: the YCB tomato soup can).",
            subject="object",
        )
        X_WorldObject: dict = param(
            # Where the right hand reaches straight down over the table (the
            # starter's grasp plans across this box); the height is the
            # object's origin, and check_fields_together keeps the object out
            # of the table
            PoseParam(xyz_min=(0.20, -0.28, 0.69), xyz_max=(0.27, 0.02, 0.80)),
            description=(
                "Pose of the object at the start, on the table where the right "
                "hand reaches it from above: x 0.20 to 0.27 m, y -0.28 to "
                "0.02 m, its lowest point on or above the table top (None: "
                "upright at x = 0.25, y = -0.22, on the table)."
            ),
            subject="object",
        )
        placement_center: list = param(
            VectorParam(3, (0.22, -0.28, 0.70), (0.30, 0.05, 1.0), "m"),
            description=(
                "Center of the placement region, a box whose bottom rests on "
                "the table, where the right hand reaches it from above: x 0.22 "
                "to 0.30 m, y -0.28 to 0.05 m (None: x = 0.25, y = 0.0)."
            ),
        )
        placement_size: list = param(
            VectorParam(3, (0.05, 0.05, 0.05), (0.4, 0.4, 0.3), "m"),
            description=(
                "Size of the placement region (None: 0.14 x 0.14 m, tall "
                "enough for the object)."
            ),
        )
        placement_yaw_range: list = param(
            VectorParam(2, (-np.pi, -np.pi), (np.pi, np.pi), "rad"),
            description=(
                "The yaw (about world z) the object may rest at, as [min, max] "
                "(None: any yaw)."
            ),
        )
        grasp_gripper_command: list = param(
            VectorParam(1, (0.0,), (1.0,)),
            description=(
                "Gripper command that closes the gripper on the object, from 0 "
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

            Checks the fields against each other (see the class docstring),
            with the scene's dimensions from ``HumanoidTabletop1``.
            """
            scene = HumanoidTabletop1
            half = np.array(scene.table_footprint) / 2.0
            center_xy = np.array(scene.table_center_xy)

            def on_table(xy) -> bool:
                return bool(np.all(np.abs(np.asarray(xy) - center_xy) <= half + 1e-9))

            center, size = scene.placement_box_for(
                scene, values["placement_center"], values["placement_size"]
            )
            bottom = center[2] - size[2] / 2.0
            if abs(bottom - scene.table_height) > 0.01:
                problems.append(
                    "placement_center: the placement region's bottom is at "
                    f"z = {bottom:.3f} m, not on the table top "
                    f"(z = {scene.table_height:.2f} m, within 0.01 m)."
                )
            for corner in (center[:2] - size[:2] / 2.0, center[:2] + size[:2] / 2.0):
                if not on_table(corner):
                    problems.append(
                        "placement_center: the placement region does not fit on "
                        "the table."
                    )
                    break

            # The object starts on or above the table top
            if values["X_WorldObject"] is None:
                p_object = np.array(scene.pick_xy)
            else:
                pose = values["X_WorldObject"]
                X_WorldObject = RigidTransform(RollPitchYaw(pose["rpy"]), pose["xyz"])
                url = TABLETOP_OBJECT_URLS[
                    values["path_to_object"] or "ycb_005_tomato_soup_can"
                ]
                lowest = _object_geometry(url).lowest_point_height(X_WorldObject)
                if lowest < scene.table_height - 1e-3:
                    problems.append(
                        f"X_WorldObject: the object's lowest point (z = {lowest:.3f}"
                        f" m) is inside the table (top at z = {scene.table_height:.2f}"
                        " m)."
                    )
                p_object = np.array(pose["xyz"][:2], dtype=float)

            # The region does not cover where the object starts (with room for
            # an upright soup can, see start_spot_margin)
            margin = scene.start_spot_margin
            if np.all(np.abs(p_object - center[:2]) < size[:2] / 2.0 + margin):
                problems.append(
                    "placement_center: the placement region covers the object's "
                    f"start ({p_object[0]:.3f}, {p_object[1]:.3f}), within "
                    f"{margin} m."
                )

            yaw_range = values["placement_yaw_range"]
            if yaw_range is not None and yaw_range[0] > yaw_range[1]:
                problems.append(
                    f"placement_yaw_range: the minimum ({yaw_range[0]}) is "
                    f"greater than the maximum ({yaw_range[1]})."
                )

    @classmethod
    def accepted_arguments(cls) -> List[str]:
        """
        *Description*

        The base class's accepted arguments, without ``refused_arguments``.
        """
        return [
            name
            for name in super().accepted_arguments()
            if name not in cls.refused_arguments
        ]

    def __init__(
        self,
        path_to_object: Optional[str] = None,
        arm: Union[ArmChoice, str] = ArmChoice.kUnitreeG1RightArm,
        X_WorldObject: Optional[RigidTransform] = None,
        placement_region: Optional[PlacementRegion] = None,
        placement_center: Optional[Sequence[float]] = None,
        placement_size: Optional[Sequence[float]] = None,
        placement_yaw_range: Optional[Sequence[float]] = None,
        placement_faces: Optional[str] = None,
        grasp_gripper_command: Optional[Sequence[float]] = None,
        time_step: float = 1e-3,
        meshcat_port_number: Optional[int] = 7001,
        **kwargs,
    ):
        """
        *Description*

        Builds the G1's station and works out the scene's poses. The scene's
        models are added to the plant by ``add_supporting_cast()``.

        *Parameters*

        path_to_object: str, optional
            The object to move: a URDF/SDF file with one body, or a Drake
            ``package://`` URL. By default (None), ``SOUP_CAN_URL`` (the YCB
            tomato soup can, which the tests use).

        arm: ArmChoice or str, optional
            The robot. Only ``ArmChoice.kUnitreeG1RightArm`` (the default).

        X_WorldObject: RigidTransform, optional
            The object's pose at the start. By default (None), at ``pick_xy``
            on the table, resting on its lowest point (the soup can upright).

        placement_region: PlacementRegion, optional
            Where the object should end up. By default (None), a box on the
            table at ``placement_region_center_xy``, where the object stands
            on the face it stood on at the start, at any yaw. Give either this
            or the ``placement_*`` arguments, not both.

        placement_center, placement_size: Sequence[float], optional
            The placement region as a box: its center and size (x, y, z), in
            meters. Its bottom should rest on the table.

        placement_yaw_range: Sequence[float], optional
            The range of yaw about world z, ``[min, max]`` in radians, that
            the object may rest at. By default (None), any yaw.

        placement_faces: str, optional
            Which stable faces the object may rest on: ``"tote_face"``, only
            the face it stands on at the start (the base class calls it the
            tote face; the default, None, means this), or ``"all"``. With
            ``"all"``, the soup can may be planned onto one of its 7.5 degree
            facets, which tilts the carry past the starter's limit. Not a
            Scenario field. Do not give it with ``placement_region``.

        grasp_gripper_command: Sequence[float], optional
            The gripper command that closes the Dex1-1 on the object, from 0
            (open) to 1 (closed). By default (None), ``[0.9]``.

        time_step: float, optional
            The time step of the station's plants, by default 1e-3.

        meshcat_port_number: int, optional
            The port for meshcat visualization, by default 7001.
            Use None to disable meshcat.

        start_configuration, start_pose: optional
            The arm's joint positions, or its ``end_effector`` frame's pose, at
            the start. By default, the configuration that puts the end effector
            at ``X_PedestalHome`` from the pelvis.

        *Raises*

        TypeError
            If given ``pedestal_position``, ``pedestal_yaw`` or
            ``gripper_type`` (``refused_arguments``): the G1 stands at the
            origin (``X_WorldBase``) and carries the Dex1-1.

        ValueError
            If ``placement_faces`` is not one of ``PLACEMENT_FACES``, or is
            given with ``placement_region``.
        """
        refused = [name for name in self.refused_arguments if name in kwargs]
        if refused:
            raise TypeError(
                f"HumanoidTabletop1 does not take {', '.join(refused)}: the G1 "
                "stands at the world origin with its Dex1-1 gripper."
            )
        if placement_faces is not None and placement_region is not None:
            raise ValueError(
                "Give either placement_region or placement_faces, not both."
            )
        if placement_faces is None:
            placement_faces = "tote_face"
        if placement_faces not in PLACEMENT_FACES:
            raise ValueError(
                f"placement_faces must be one of {list(PLACEMENT_FACES)}; "
                f"received {placement_faces!r}."
            )
        self.default_placement_faces = placement_faces
        if placement_region is None:
            kwargs["placement_faces"] = placement_faces
        super().__init__(
            SOUP_CAN_URL if path_to_object is None else path_to_object,
            arm=arm,
            X_WorldObject=X_WorldObject,
            placement_region=placement_region,
            placement_center=placement_center,
            placement_size=placement_size,
            placement_yaw_range=placement_yaw_range,
            grasp_gripper_command=(
                DEFAULT_DEX1_GRASP_GRIPPER_COMMAND
                if grasp_gripper_command is None
                else grasp_gripper_command
            ),
            time_step=time_step,
            meshcat_port_number=meshcat_port_number,
            **kwargs,
        )
        self.plant.set_name("HumanoidTabletop1_Production_Plant")
        self.scene_graph.set_name("HumanoidTabletop1_Production_SceneGraph")

    # ------------------------------------------------------------------
    # Scene
    # ------------------------------------------------------------------

    @property
    def tote_center(self) -> np.ndarray:
        """Where the object stands at the start: ``pick_xy`` on the table top."""
        return np.array([*self.pick_xy, self.table_height])

    @property
    def tote_floor_height(self) -> float:
        """The height of the surface the object starts on (the table top)."""
        return self.table_height

    @staticmethod
    def tote_center_for(scene) -> np.ndarray:
        """Where the object stands at the start, for the production or its class."""
        return np.array([*scene.pick_xy, scene.table_height])

    def default_placement_region(self) -> PlacementRegion:
        """
        *Description*

        The default placement region: a box on the table at
        ``placement_region_center_xy`` (``placement_region_size``, its height
        grown to fit the object), where the object rests on the faces that
        ``placement_faces`` allows (by default, the face it starts on), at
        any yaw.
        """
        lower, upper = super().default_placement_region().box
        return self.make_placement_region(
            (lower + upper) / 2.0, upper - lower, faces=self.default_placement_faces
        )

    def robot_obstacle_body_names(self) -> Tuple[str, ...]:
        """
        *Description*

        The G1's bodies that stay still (all but the right arm's 7 links), so
        the right arm, its gripper and a held object keep clear of the torso,
        head, legs and left arm. Links that a joint connects to the right arm
        (the torso, to the shoulder) are not checked against it.
        """
        moving = set(self.right_arm_link_names)
        bodies = [self.plant.get_body(i) for i in self.plant.GetBodyIndices(self.arm)]
        return tuple(body.name() for body in bodies if body.name() not in moving)

    #: The right arm's links, from the shoulder to the wrist
    right_arm_link_names: Tuple[str, ...] = (
        "right_shoulder_pitch_link",
        "right_shoulder_roll_link",
        "right_shoulder_yaw_link",
        "right_elbow_link",
        "right_wrist_roll_link",
        "right_wrist_pitch_link",
        "right_wrist_yaw_link",
    )

    def add_fixtures(
        self, plant: Optional[MultibodyPlant] = None
    ) -> List[ModelInstanceIndex]:
        """
        *Description*

        Adds the table (a box from the floor to ``table_height``) to ``plant``
        (by default the production's plant).
        """
        length, width = self.table_footprint
        return [
            self.add_fixture(
                "table",
                RigidTransform([*self.table_center_xy, 0.0]),
                [
                    (
                        (length, width, self.table_height),
                        RigidTransform([0.0, 0.0, self.table_height / 2.0]),
                    )
                ],
                color=[0.55, 0.42, 0.30, 1.0],
                plant=plant,
            )
        ]

    def default_cameras(self) -> List[CameraSpec]:
        """
        *Description*

        The cameras used by ``add_cameras()`` when no cameras are given: an
        overview from the G1's front right, and a close-up of the table top.
        """
        table_top = np.array([*self.table_center_xy, self.table_height])
        return [
            CameraSpec.looking_at(
                "overview",
                position=[1.6, -1.3, 1.5],
                target=[0.2, -0.05, 0.85],
                fov_y=np.deg2rad(45),
            ),
            CameraSpec.looking_at(
                "table",
                position=table_top + [0.25, -0.75, 0.45],
                # Between the object's start and the placement region
                target=[
                    *(
                        (
                            self.X_WorldObject.translation()[:2]
                            + self.placement_region_center[:2]
                        )
                        / 2.0
                    ),
                    self.table_height + 0.05,
                ],
                fov_y=np.deg2rad(40),
            ),
        ]

    # ------------------------------------------------------------------
    # Results
    # ------------------------------------------------------------------

    def metrics(self) -> Dict[str, float]:
        """
        *Description*

        The run's metrics, after :py:meth:`evaluate_placement` (see
        ``HUMANOID_TABLETOP1_METRICS`` for which way is better):

        - Placement Success: 1 if the object is at rest in the placement region
          after the script reached kDone, else 0.
        - Distance to Region Center: how far (m) the object's final position is
          from the region's center, in x and y.
        - Task Time: when the script reached kDone (s, simulation time). A run
          whose script never finished (it failed, or the simulation stopped
          early) reports ``time_limit``, the longest a run can take, so such a
          run never looks faster. (A run that reached kDone with the object
          outside the region reports its kDone time; Placement Success tells
          them apart.)
        - Planning Time: how long (s, wall clock) the arm's motions took to plan.
        - Path Length: the arm's planned paths' total length in joint space
          (rad).
        - Min Path Clearance: the smallest clearance (m) of any planned path from
          the scene (the table, and the G1's own body for the right arm),
          measured up to 0.05 m.
        - Carry Tilt: how far (rad) the held object tilts during the carry.

        *Raises*

        ValueError
            If the placement has not been evaluated yet.
        """
        if self.placement_success is None or self.motion_plan is None:
            raise ValueError(
                "Run the production and call evaluate_placement() before metrics()."
            )
        center = self.placement_region_center
        final = self.X_WorldObject_final.translation()
        done_times = [
            t
            for t, state in self.dispenser.state_log
            if state == PickAndPlaceScriptState.kDone
        ]
        task_time = done_times[0] if done_times else self.time_limit
        plan = self.motion_plan
        return {
            "Pick and Place: Placement Success": float(self.placement_success),
            "Pick and Place: Distance to Region Center": float(
                np.linalg.norm(final[:2] - center[:2])
            ),
            "Pick and Place: Task Time": float(task_time),
            "Pick and Place: Planning Time": float(plan.planning_time),
            "Pick and Place: Path Length": plan.path_length,
            "Pick and Place: Min Path Clearance": float(
                min(plan.path_clearance.values())
            ),
            "Pick and Place: Carry Tilt": float(plan.carry_tilt),
        }

    @property
    def id(self) -> ProductionID:
        return ProductionID.kHumanoidTabletop1

    def evaluate_placement(self, diagram_context) -> bool:
        """
        *Description*

        Checks the placement as ``WarehouseLogistics1.evaluate_placement()``
        does, and also records ``metrics()`` in the production's metadata
        file.
        """
        placement_success = super().evaluate_placement(diagram_context)
        self._metadata["metrics"] = self.metrics()
        if self.metadata_path is not None:
            self.save_metadata()
        return placement_success

    def _record_metadata(self):
        WarehouseLogistics1._record_metadata(self)
        # The pedestal is the G1's pelvis here
        self._metadata["pelvis_position"] = self._metadata.pop("pedestal_position")
        self._metadata.pop("pedestal_yaw", None)
        self._metadata["table"] = {
            "center_xy": list(self.table_center_xy),
            "footprint": list(self.table_footprint),
            "height": self.table_height,
        }
        # The base class wrote the file before the lines above
        if self.metadata_path is not None:
            self.save_metadata()
