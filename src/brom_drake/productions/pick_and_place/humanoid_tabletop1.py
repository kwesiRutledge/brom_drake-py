"""
HumanoidTabletop1: a Unitree G1 humanoid picks a can up from a table and puts
it down in another spot on the same table.

The G1 stands at the world origin, facing +x, with its pelvis held in place
(``UnitreeG1Station``). Its right arm (7 joints) moves; every other joint is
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
from brom_drake.productions.pick_and_place.warehouse_logistics1 import (
    WarehouseLogistics1,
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


class HumanoidTabletop1(WarehouseLogistics1):
    """
    *Description*

    A Unitree G1 humanoid, standing at a table, picks up a can with its right
    hand and puts it down in the placement region on the same table.

    The world frame is on the floor between the G1's feet, with z up and x
    pointing the way the G1 faces.

    - **Robot**: a ``UnitreeG1Station`` with its pelvis welded at standing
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
        of its top.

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
        right arm's joint limits and the object's start over the table;
        :py:meth:`check_fields_together` also checks that the placement region
        rests on the table top, within it.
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
            PoseParam(xyz_min=(0.0, -0.5, 0.6), xyz_max=(0.6, 0.3, 1.3)),
            description=(
                "Pose of the arm's end_effector frame at the start, in the "
                "world frame."
            ),
            subject="robot",
        )
        path_to_object: str = param(
            ChoiceParam(TABLETOP_OBJECT_URLS),
            description="The object to move (None: the YCB tomato soup can).",
            subject="object",
        )
        X_WorldObject: dict = param(
            # x and y span the table
            PoseParam(xyz_min=(0.15, -0.45, 0.68), xyz_max=(0.65, 0.35, 0.9)),
            description=(
                "Pose of the object at the start, over the table (None: upright "
                "at x = 0.25, y = -0.22)."
            ),
            subject="object",
        )
        placement_center: list = param(
            VectorParam(3, (0.15, -0.45, 0.68), (0.65, 0.35, 1.0), "m"),
            description=(
                "Center of the placement region, a box whose bottom rests on "
                "the table (None: x = 0.25, y = 0.0)."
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

            yaw_range = values["placement_yaw_range"]
            if yaw_range is not None and yaw_range[0] > yaw_range[1]:
                problems.append(
                    f"placement_yaw_range: the minimum ({yaw_range[0]}) is "
                    f"greater than the maximum ({yaw_range[1]})."
                )

    def __init__(
        self,
        path_to_object: Optional[str] = None,
        arm: Union[ArmChoice, str] = ArmChoice.kUnitreeG1RightArm,
        X_WorldObject: Optional[RigidTransform] = None,
        placement_region: Optional[PlacementRegion] = None,
        placement_center: Optional[Sequence[float]] = None,
        placement_size: Optional[Sequence[float]] = None,
        placement_yaw_range: Optional[Sequence[float]] = None,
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
        """
        if placement_region is None:
            # The object stands on the face it stands on at the start (the base
            # class calls it the tote face)
            kwargs.setdefault("placement_faces", "tote_face")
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
                target=[0.25, -0.11, self.table_height + 0.05],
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
        - Task Time: when the script ended (s, simulation time), in kDone or
          kFailed.
        - Planning Time: how long (s, wall clock) the arm's motions took to plan.
        - Path Length: the arm's planned paths' total length in joint space
          (rad).
        - Min Path Clearance: the smallest clearance (m) of any planned path from
          the scene.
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
        log = self.dispenser.state_log
        plan = self.motion_plan
        return {
            "Pick and Place: Placement Success": float(self.placement_success),
            "Pick and Place: Distance to Region Center": float(
                np.linalg.norm(final[:2] - center[:2])
            ),
            "Pick and Place: Task Time": float(log[-1][0]),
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
        if self.placement_success is not None and self.motion_plan is not None:
            self._metadata["metrics"] = self.metrics()
