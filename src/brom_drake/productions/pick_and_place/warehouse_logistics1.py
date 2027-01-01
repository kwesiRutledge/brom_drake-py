"""
WarehouseLogistics1: a warehouse cell for pick-and-place with a swappable arm.

The scene is the same for every arm. The world frame is on the floor at the
center of the cell, and every arm is welded to the top of the same pedestal,
so the conveyor, tote, object, shelf rack and placement region keep the same
coordinates when the arm changes::

    from brom_drake.productions.all import WarehouseLogistics1
    from brom_drake.productions.pick_and_place.warehouse_logistics1 import SUGAR_BOX_URL
    from brom_drake.stations.classical import ArmChoice

    production = WarehouseLogistics1(
        SUGAR_BOX_URL, arm=ArmChoice.kKinovaGen3_7dof  # or arm="ur10e"
    )
    diagram, diagram_context = production.add_cast_and_build(with_watcher=False)

The grasp comes from a grasp selection algorithm (the same kind GraspSelection1
takes), turned into arm configurations by ``plan_grasp()``::

    grasp_plan = production.plan_grasp(top_down_grasp)
    grasp_plan.q_grasp, grasp_plan.q_lift

Where the object goes comes from the placement region (by default a box on
the middle shelf, where the object may rest on any face the grasp allows, at
any yaw). ``plan_placement()`` chooses a place pose there and the arm
configurations that reach it::

    placement_plan = production.plan_placement()
    placement_plan.X_WorldObject_place, placement_plan.q_place

``easy_cast_and_build()`` does all of this, plans the arm's motion for each
phase, and adds a script that starts each phase when the previous one is
done. Give the simulator the production's termination monitor, so it stops
when the script ends, then check the placement::

    planner = BidirectionalRRTConnectPlanner(
        production.arm, production.plant, production.scene_graph
    )
    diagram, diagram_context = production.easy_cast_and_build(
        with_collision_margin(planner.plan, 0.005),
        top_down_grasp,
        with_watcher=False,
        carry_planning_algorithm=with_collision_margin(
            with_tilt_limit(planner.plan, production), 0.005
        ),
    )
    simulator = Simulator(diagram, diagram_context)
    production.add_termination_monitor(simulator)
    simulator.AdvanceTo(production.time_limit)
    production.evaluate_placement(diagram_context)  # placement_success

The collision check the planner gets only reports overlaps with the scene.
A margin from the scene (``with_collision_margin``) and a limit on how far the
held object tilts during the carry (``with_tilt_limit``) are the planner's
choice, as above.

Scenario files and other callers can set the arm, the pedestal, the object
and its pose and the placement region through ``WarehouseLogistics1.Scenario``,
which also checks the values against each other (for example, the start
configuration against the arm, and the tote and the region against the arm's
reach)::

    kwargs = WarehouseLogistics1.Scenario.constructor_kwargs(
        {"arm": "kinova_gen3_7dof", "placement_faces": "tote_face"}
    )
    production = WarehouseLogistics1(**{"path_to_object": SUGAR_BOX_URL, **kwargs})

``add_cast_and_build()`` builds the scene alone, with the arm holding its
start configuration and the gripper open.
"""

from dataclasses import dataclass, field
from pathlib import Path
from types import MappingProxyType
from typing import Any, Dict, List, Mapping, Optional, Sequence, Set, Tuple, Union

import numpy as np
from pydrake.all import (
    AbstractValue,
    BodyIndex,
    Box,
    ConstantValueSource,
    ConstantVectorSource,
    Context,
    CoulombFriction,
    Diagram,
    EventStatus,
    Frame,
    HPolyhedron,
    ModelInstanceIndex,
    MultibodyPlant,
    Parser,
    RigidBody,
    RigidTransform,
    RollPitchYaw,
    RotationMatrix,
    Simulator,
)

# Internal Imports
from brom_drake.utils.collision_checking import smallest_signed_distance
from brom_drake.control import GripperTarget
from brom_drake.productions.grasping.object_description import ObjectGeometry
from brom_drake.productions.grasping.grasp_selection_algorithm import (
    GraspSelectionAlgorithm,
)
from brom_drake.productions.ids import ProductionID
from brom_drake.productions.pick_and_place.grasp_to_arm import (
    DEFAULT_LIFT_HEIGHT,
    DEFAULT_PRE_GRASP_DISTANCE,
    GraspPlan,
    plan_grasp_for_arm,
)
from brom_drake.productions.pick_and_place.placement_to_arm import (
    PlacementPlan,
    plan_placement_for_arm,
)
from brom_drake.motion_planning.systems.open_loop_dispensers.pick_and_place_dispenser import (
    PickAndPlaceDispenser,
)
from brom_drake.productions.pick_and_place.phase_motions import (
    MotionSpeeds,
    PickAndPlaceMotionPlan,
    PlanningAlgorithm,
    plan_pick_and_place_motions,
)
from brom_drake.productions.pick_and_place.warehouse_logistics1_script import (
    WarehouseLogistics1Script,
)
from brom_drake.productions.types.arm_swappable import ArmSwappableMixin
from brom_drake.productions.types.pick_and_place.conditions import (
    PickAndPlaceConditions,
)
from brom_drake.productions.types.pick_and_place.script import (
    PickAndPlaceScriptState,
)
from brom_drake.watchers.diagram_watcher.diagram_watcher_options import (
    DiagramWatcherOptions,
)
from brom_drake.productions.scenario_presets import (
    ARM_CHOICES,
    DRAKE_YCB_OBJECT_URLS,
)
from brom_drake.productions.types.base.base import BaseProduction
from brom_drake.productions.types.base.scenario import (
    ChoiceParam,
    FloatParam,
    PoseParam,
    VectorParam,
    param,
)
from brom_drake.productions.types.pick_and_place.mp_and_grasping import (
    MotionPlanningAndGraspingProduction,
)
from brom_drake.robots.gripper_geometry import (
    GRIPPER_FINGER_PADS,
    held_object_pose_in_body,
)
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical import ArmChoice
from brom_drake.stations.classical.arm_choice import ARM_SPECS, PEDESTAL_ARMS
from brom_drake.systems.video import CameraSpec
from brom_drake.utils import AddGround
from brom_drake.utils.model_files import resolve_model_path
from brom_drake.utils.model_instances import add_welded_body
from brom_drake.utils.model_instances import summarize_model_instance_with_dict
from brom_drake.utils.pick_and_place.placement_region import PlacementRegion
from brom_drake.utils.pick_and_place.target_description import (
    PickAndPlaceTargetDescription,
)

#: The YCB sugar box from Drake's drake_models package (86.7 x 170.3 x 39.1 mm).
SUGAR_BOX_URL = "package://drake_models/ycb/004_sugar_box.sdf"

#: How far the Robotiq 2F-85 closes on the object, from 0 (open) to 1 (closed). The
#: gripper is a PD controller on its finger positions, so its squeeze grows with how far
#: past the object's faces the command asks the fingers to go. At 0.7 (GraspSelection1's
#: command) the sugar box, 39 mm thick, creeps down through the fingers at about 2 mm/s
#: while it is carried and on Drake 1.60 can leave the grip before the place; from 0.85
#: the closing fingers twist it by up to 0.25 rad. At 0.8 it creeps about half as far and
#: twists about 0.02 rad on all three arms.
DEFAULT_GRASP_GRIPPER_COMMAND = [0.8]

#: Orientation of an object in the tote, for objects that should not rest in
#: their model's own orientation. Other objects keep their model orientation.
#: The sugar box's model lies on a large face, where both of its horizontal
#: sides are wider than the Robotiq 2F-85's 85 mm opening. Here it stands on a
#: long, narrow face, with its 170 mm length along the tote (world x) and its
#: 39 mm thickness across the tote (world y), so a gripper above it can close
#: across the thickness.
DEFAULT_OBJECT_ORIENTATIONS: Dict[str, RotationMatrix] = {
    SUGAR_BOX_URL: RotationMatrix(
        np.array(
            [
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
            ]
        )
    ),
}

#: The objects a scenario may choose (choice ID -> model URL): the sugar box,
#: and the YCB objects GraspSelection1's scenarios offer.
WAREHOUSE_OBJECT_URLS: Dict[str, str] = {
    "ycb_004_sugar_box": SUGAR_BOX_URL,
    **DRAKE_YCB_OBJECT_URLS,
}

#: The ``placement_faces`` choices: every stable face, or only the face the
#: object rests on in the tote.
PLACEMENT_FACES = ("all", "tote_face")

#: How far (m) the placement region's bottom may be from a shelf's top
SHELF_TOLERANCE = 0.01

_FIXTURE_FRICTION = CoulombFriction(static_friction=0.7, dynamic_friction=0.5)

#: The script states a run ends in
TERMINAL_SCRIPT_STATES = (
    PickAndPlaceScriptState.kDone,
    PickAndPlaceScriptState.kFailed,
)


class WarehouseLogistics1(ArmSwappableMixin, MotionPlanningAndGraspingProduction):
    """
    *Description*

    A warehouse cell where an arm on a pedestal moves an object from a tote
    on a conveyor to a shelf. The arm (UR10e or Kinova Gen3) is chosen when the
    production is constructed; the rest of the scene is the same for every arm.

    The world frame is on the floor at the center of the cell, with z up.

    - **Pedestal**: a box from the floor to ``pedestal_position`` (the center
      of its top), turned by ``pedestal_yaw`` about world z. The arm's base is
      welded to its top.
    - **Conveyor**: a fixed box on the -y side of the pedestal, with an open
      **tote** (five thin plates) welded on top.
    - **Object**: a free body resting in the tote (by default the YCB sugar
      box, standing on a long, narrow face).
    - **Shelf rack**: three shelves on the +y side of the pedestal.
    - **Placement region**: where the object should end up, drawn as a
      translucent box (no collision geometry). By default, a box on the
      middle shelf, where the object may rest on any stable face at any yaw.

    The defaults keep the tote and the placement region within the Kinova
    Gen3's 0.9 m reach of the pedestal top, so every arm can reach both.

    *Attributes*

    The dimensions of the scene are class attributes (in meters), so a
    subclass can change them:

    conveyor_center_xy, conveyor_footprint, conveyor_height
        The conveyor's center (x, y), size (along x, along y) and top height.

    tote_size, tote_wall_thickness
        The tote's outer size (x, y, z) and the thickness of its plates.
        The tote is centered on the conveyor.

    shelf_center_xy, shelf_footprint, shelf_levels, shelf_board_thickness, shelf_rack_height
        The shelf rack's center (x, y), size (along x, along y), the heights
        of the tops of its shelves, the shelves' thickness and the height of
        its side and back panels.

    pedestal_footprint
        The pedestal's size (x, y) before it is turned by ``pedestal_yaw``.

    placement_region_center_xy, placement_region_size
        The default placement region's center (x, y) and size (x, y, z). It
        sits on the middle shelf. Its height grows, if needed, to fit the
        object's origin on its tallest stable face (plus the region's
        ``drop_clearance``).

    X_PedestalHome
        The default start pose of the arm's ``end_effector`` frame, relative
        to the top of the pedestal: 0.60 m in front of the arm and 0.35 m
        above its base, pointing down. It is the same for every arm.

    home_ik_seeds
        For each arm, joint positions that inverse kinematics starts from
        (and stays close to) when it solves for the start configuration.
        The UR10e's seed is elbow-up, which keeps its long upper arm away
        from the conveyor and the shelf rack. Arms without a seed use the
        solver's default guesses.
    """

    conveyor_center_xy: Tuple[float, float] = (0.0, -0.55)
    conveyor_footprint: Tuple[float, float] = (2.0, 0.45)
    conveyor_height: float = 0.80

    tote_size: Tuple[float, float, float] = (0.40, 0.30, 0.12)
    tote_wall_thickness: float = 0.01

    shelf_center_xy: Tuple[float, float] = (0.0, 0.60)
    shelf_footprint: Tuple[float, float] = (1.0, 0.40)
    shelf_levels: Tuple[float, ...] = (0.45, 0.95, 1.45)
    shelf_board_thickness: float = 0.02
    shelf_rack_height: float = 1.60

    pedestal_footprint: Tuple[float, float] = (0.30, 0.30)

    placement_region_center_xy: Tuple[float, float] = (0.0, 0.55)
    placement_region_size: Tuple[float, float, float] = (0.30, 0.20, 0.12)

    X_PedestalHome: RigidTransform = RigidTransform(
        RollPitchYaw(np.pi, 0.0, 0.0), np.array([0.60, 0.0, 0.35])
    )

    home_ik_seeds: Dict[ArmChoice, Tuple[float, ...]] = {
        ArmChoice.kUR10e: (0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0),
    }

    #: The orientation of each object at the start, by model URL, for objects
    #: that should not rest in their model's own orientation (see
    #: ``default_object_pose()``). A read-only view: a subclass replaces it.
    object_orientations: Mapping[str, RotationMatrix] = MappingProxyType(
        DEFAULT_OBJECT_ORIENTATIONS
    )

    #: The arms the production can be built with: those that mount on its
    #: pedestal (not the humanoid)
    supported_arms: Tuple[ArmChoice, ...] = PEDESTAL_ARMS

    #: Gap (m) between the object and the tote floor at the start, so it
    #: starts just above the floor and settles onto it.
    object_drop_clearance: float = 1e-3

    @dataclass
    class Scenario(MotionPlanningAndGraspingProduction.Scenario):
        """
        *Description*

        The initial conditions of WarehouseLogistics1 that a caller may
        change. Each field is a keyword argument of the constructor, with the
        same default.

        Besides each field's own range, :py:meth:`check_fields_together`
        checks the fields against each other: the start configuration
        against the chosen arm, the pedestal against the conveyor and the
        shelf rack, the object against the tote, the placement region
        against the shelves, and the object and the placement region against
        the arm's reach from the pedestal.
        """

        arm: str = param(
            ARM_CHOICES,
            "ur10e",
            description="Which arm is mounted on the pedestal.",
            subject="robot",
        )
        start_configuration: list = param(
            VectorParam(None, -2.0 * np.pi, 2.0 * np.pi, "rad"),
            description=(
                "Joint positions of the arm at the start: one per joint of the "
                "chosen arm, within its joint limits."
            ),
        )
        start_pose: dict = param(
            PoseParam(xyz_min=(-1.5, -1.5, 0.0), xyz_max=(1.5, 1.5, 2.5)),
            description=(
                "Pose of the arm's end_effector frame at the start, in the "
                "world frame."
            ),
        )
        pedestal_position: list = param(
            VectorParam(3, (-1.0, -1.0, 0.3), (1.0, 1.0, 1.2), "m"),
            description=(
                "Center of the pedestal's top, where the arm's base is welded "
                "(None: [0.0, 0.0, 0.70])."
            ),
            subject="robot",
        )
        pedestal_yaw: float = param(
            FloatParam(-np.pi, np.pi, "rad"),
            0.0,
            description="Rotation of the pedestal about world z.",
            subject="robot",
        )
        path_to_object: str = param(
            ChoiceParam(WAREHOUSE_OBJECT_URLS),
            description=(
                "The object to move. A required constructor argument, so None "
                "keeps the object in the caller's script."
            ),
            subject="object",
        )
        X_WorldObject: dict = param(
            PoseParam(xyz_min=(-1.0, -1.0, 0.0), xyz_max=(1.0, 1.0, 2.0)),
            description=(
                "Pose of the object at the start, inside the tote (None: "
                "centered in the tote, resting on its floor)."
            ),
            subject="object",
        )
        placement_center: list = param(
            VectorParam(3, (-1.0, 0.0, 0.3), (1.0, 1.0, 1.7), "m"),
            description=(
                "Center of the placement region, a box whose bottom rests on a "
                "shelf (None: on the middle shelf, at x = 0.0, y = 0.55)."
            ),
        )
        placement_size: list = param(
            VectorParam(3, (0.05, 0.05, 0.05), (0.8, 0.4, 0.6), "m"),
            description=(
                "Size of the placement region (None: 0.30 x 0.20 m, tall "
                "enough for the object on any face)."
            ),
        )
        placement_faces: str = param(
            ChoiceParam({faces: faces for faces in PLACEMENT_FACES}),
            "all",
            description=(
                "Which stable faces the object may rest on: all, or only the "
                "face it rests on in the tote."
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
                "(open) to 1 (closed) (None: 0.8)."
            ),
            subject="robot",
        )

        @classmethod
        def check_fields_together(
            cls, values: Dict[str, Any], problems: List[str]
        ) -> None:
            """
            *Description*

            Checks the fields against each other (see the class docstring).
            The scene's dimensions come from ``WarehouseLogistics1``'s class
            attributes.
            """
            scene = WarehouseLogistics1
            arm = ArmChoice(values["arm"])
            spec = ARM_SPECS[arm]

            # The start configuration fits the arm
            q = values["start_configuration"]
            if q is not None:
                if len(q) != spec.num_dofs:
                    problems.append(
                        f"start_configuration has {len(q)} joints; {arm.value} "
                        f"has {spec.num_dofs}."
                    )
                else:
                    for ii, (q_i, lower, upper) in enumerate(
                        zip(q, spec.lower_limits, spec.upper_limits)
                    ):
                        if not lower <= q_i <= upper:
                            problems.append(
                                f"start_configuration[{ii}]: {q_i} rad is outside "
                                f"{arm.value}'s joint limits [{lower}, {upper}]."
                            )

            pedestal = np.array(
                values["pedestal_position"] or scene.default_pedestal_position,
                dtype=float,
            )

            # The pedestal stands clear of the conveyor and the shelf rack
            half_footprint = scene.pedestal_half_extents_xy(values["pedestal_yaw"])
            for name, center_xy, footprint in (
                ("conveyor", scene.conveyor_center_xy, scene.conveyor_footprint),
                ("shelf rack", scene.shelf_center_xy, scene.shelf_footprint),
            ):
                gap = np.abs(pedestal[:2] - np.array(center_xy)) - (
                    half_footprint + np.array(footprint) / 2.0
                )
                if np.all(gap < 0.0):
                    problems.append(
                        f"pedestal_position: the pedestal at "
                        f"({pedestal[0]:.2f}, {pedestal[1]:.2f}) overlaps the "
                        f"{name}."
                    )

            # The object starts in the tote
            tote_center = scene.tote_center_for(scene)
            if values["X_WorldObject"] is None:
                p_object = tote_center
            else:
                p_object = np.array(values["X_WorldObject"]["xyz"], dtype=float)
                inner_half = (
                    np.array(scene.tote_size[:2]) / 2.0 - scene.tote_wall_thickness
                )
                # Up to one tote height above the rim: a tall object may stick out
                z_max = scene.conveyor_height + 2.0 * scene.tote_size[2]
                inside_xy = np.all(np.abs(p_object[:2] - tote_center[:2]) <= inner_half)
                if not (inside_xy and tote_center[2] <= p_object[2] <= z_max):
                    problems.append(
                        "X_WorldObject: the object's origin "
                        f"({_fmt_point(p_object)}) is not inside the tote "
                        f"(x {_fmt_range(tote_center[0], inner_half[0])}, "
                        f"y {_fmt_range(tote_center[1], inner_half[1])}, z "
                        f"{tote_center[2]:.3f} to {z_max:.3f} m)."
                    )

            # The placement region rests on a shelf, under the shelf above
            center, size = scene.placement_box_for(
                scene, values["placement_center"], values["placement_size"]
            )
            bottom, top = center[2] - size[2] / 2.0, center[2] + size[2] / 2.0
            levels = np.array(scene.shelf_levels)
            i_level = int(np.argmin(np.abs(levels - bottom)))
            if abs(levels[i_level] - bottom) > SHELF_TOLERANCE:
                problems.append(
                    "placement_center: the placement region's bottom is at "
                    f"z = {bottom:.3f} m, which is not on a shelf (shelf tops at "
                    + ", ".join(f"{z:.2f}" for z in levels)
                    + f" m, within {SHELF_TOLERANCE} m)."
                )
            elif i_level + 1 < len(levels):
                underside = levels[i_level + 1] - scene.shelf_board_thickness
                if top > underside:
                    problems.append(
                        "placement_size: the placement region's top "
                        f"(z = {top:.3f} m) is above the underside of the next "
                        f"shelf (z = {underside:.3f} m)."
                    )
            shelf_half = np.array(scene.shelf_footprint) / 2.0
            offset = np.abs(center[:2] - np.array(scene.shelf_center_xy))
            if np.any(offset + size[:2] / 2.0 > shelf_half + 1e-9):
                problems.append(
                    "placement_center: the placement region (x "
                    f"{_fmt_range(center[0], size[0] / 2.0)}, y "
                    f"{_fmt_range(center[1], size[1] / 2.0)}) does not fit on the "
                    "shelves (x "
                    f"{_fmt_range(scene.shelf_center_xy[0], shelf_half[0])}, y "
                    f"{_fmt_range(scene.shelf_center_xy[1], shelf_half[1])})."
                )

            # The arm reaches the object and the placement region
            for field, name, point in (
                ("X_WorldObject", "the object", p_object),
                ("placement_center", "the placement region's center", center),
            ):
                distance = float(np.linalg.norm(point - pedestal))
                if distance > spec.reach_m:
                    problems.append(
                        f"{field}: {name} is {distance:.2f} m from the pedestal "
                        f"top; {arm.value} reaches {spec.reach_m} m."
                    )

            yaw_range = values["placement_yaw_range"]
            if yaw_range is not None and yaw_range[0] > yaw_range[1]:
                problems.append(
                    f"placement_yaw_range: the minimum ({yaw_range[0]}) is "
                    f"greater than the maximum ({yaw_range[1]})."
                )

    #: The pedestal's top when ``pedestal_position`` is None
    default_pedestal_position: Tuple[float, float, float] = (0.0, 0.0, 0.70)

    def __init__(
        self,
        path_to_object: str,
        arm: Union[ArmChoice, str] = ArmChoice.kUR10e,
        pedestal_position: Optional[Sequence[float]] = None,
        pedestal_yaw: float = 0.0,
        X_WorldObject: Optional[RigidTransform] = None,
        placement_region: Optional[PlacementRegion] = None,
        placement_center: Optional[Sequence[float]] = None,
        placement_size: Optional[Sequence[float]] = None,
        placement_faces: str = "all",
        placement_yaw_range: Optional[Sequence[float]] = None,
        grasp_gripper_command: Optional[Sequence[float]] = None,
        gripper_type: Optional[GripperType] = None,
        time_step: float = 1e-3,
        meshcat_port_number: Optional[int] = 7001,
        **kwargs,
    ):
        """
        *Description*

        Builds the station for the chosen arm and works out the scene's poses.
        The scene's models are added to the plant by ``add_supporting_cast()``.

        *Parameters*

        path_to_object: str
            The object to move: a URDF/SDF file with one body, or a Drake
            ``package://`` URL, such as ``SUGAR_BOX_URL`` (the YCB sugar box,
            which the tests use).

        arm: ArmChoice or str, optional
            The arm on the pedestal, as an ``ArmChoice`` or its value (e.g.,
            ``"kinova_gen3_7dof"``), by default the UR10e.


        pedestal_position: Sequence[float], optional
            The center of the pedestal's top in the world frame, where the
            arm's base is welded. By default (None), ``[0.0, 0.0, 0.70]``.

        pedestal_yaw: float, optional
            The pedestal's rotation about world z, in radians, by default 0.
            At 0, the arm's base x axis points along world +x, away from both
            the conveyor and the shelf rack.

        X_WorldObject: RigidTransform, optional
            The object's pose at the start. By default (None), the object is
            centered in the tote, resting on its floor (see
            ``object_orientations`` for its orientation).

        placement_region: PlacementRegion, optional
            Where the object should end up. By default (None), a box on the
            middle shelf (see ``default_placement_region()``), where the
            object may rest on any stable face, at any yaw. Give either this
            or the ``placement_*`` arguments below, not both.

        placement_center, placement_size: Sequence[float], optional
            The placement region as a box: its center and size (x, y, z), in
            meters. Its bottom should rest on a shelf. By default (None), the
            default region's center and size; with only ``placement_size``
            given, the box rests on the middle shelf at the default (x, y).

        placement_faces: str, optional
            Which stable faces the object may rest on: ``"all"`` (the
            default), or ``"tote_face"``, only the face it rests on in the
            tote.

        placement_yaw_range: Sequence[float], optional
            The range of yaw about world z, ``[min, max]`` in radians, that
            the object may rest at. By default (None), any yaw.

        grasp_gripper_command: Sequence[float], optional
            The gripper command that closes the gripper on the object, from 0
            (open) to 1 (closed). By default (None), ``[0.8]``
            (``DEFAULT_GRASP_GRIPPER_COMMAND``).

            .. versionchanged:: 1.3.5
                The default was ``[0.7]``, as in GraspSelection1.

        gripper_type: GripperType, optional
            The gripper on the arm. By default (None), the arm's
            ``default_gripper_type`` (the Robotiq 2F-85 for the UR10e and the
            Kinova Gen3).

        time_step: float, optional
            The time step of the station's plants, by default 1e-3.

        meshcat_port_number: int, optional
            The port for meshcat visualization, by default 7001.
            Use None to disable meshcat.

        start_configuration: np.ndarray, optional
            The arm's joint positions at the start (one per joint of the
            chosen arm). By default, the configuration that puts the
            ``end_effector`` frame at ``X_PedestalHome``.

        start_pose: RigidTransform, optional
            The pose of the arm's ``end_effector`` frame at the start, in the
            world frame. An alternative to ``start_configuration``.

        *Raises*

        ValueError
            If ``arm`` names no arm or one that is not in ``supported_arms``,
            the pedestal's top is not above the floor,
            ``start_configuration`` has the wrong number of joints, or both
            ``placement_region`` and a ``placement_*`` argument are given.
        """
        super().__init__(**kwargs)
        if ArmChoice(arm) not in self.supported_arms:
            raise ValueError(
                f"{type(self).__name__} cannot be built with {ArmChoice(arm).value}; "
                "choose one of "
                + ", ".join(choice.value for choice in self.supported_arms)
                + "."
            )

        # Pedestal (the arm's mount)
        if pedestal_position is None:
            pedestal_position = self.default_pedestal_position
        pedestal_position = np.array(pedestal_position, dtype=float)
        if pedestal_position.shape != (3,):
            raise ValueError(
                "pedestal_position must have 3 values (x, y, z); "
                f"received {pedestal_position.size}."
            )
        if pedestal_position[2] <= 0.0:
            raise ValueError(
                "The pedestal's top must be above the floor (z > 0); "
                f"received z = {pedestal_position[2]}."
            )
        self.pedestal_position = pedestal_position
        self.pedestal_yaw = float(pedestal_yaw)

        # Station for the chosen arm, mounted on the pedestal
        self.setup_arm(
            arm,
            gripper_type=gripper_type,
            time_step=time_step,
            meshcat_port_number=meshcat_port_number,
            X_WorldBase=RigidTransform(
                RollPitchYaw(0.0, 0.0, self.pedestal_yaw), self.pedestal_position
            ),
        )
        self.plant.set_name("WarehouseLogistics1_Production_Plant")
        self.scene_graph.set_name("WarehouseLogistics1_Production_SceneGraph")

        if self._start_config is not None:
            n_joints = np.asarray(self._start_config).size
            if n_joints != self.arm_spec.num_dofs:
                raise ValueError(
                    f"start_configuration has {n_joints} joints; "
                    f"{self.arm_choice.value} has {self.arm_spec.num_dofs}."
                )

        # Object
        self.path_to_object = path_to_object
        self.resolved_path_to_object = resolve_model_path(path_to_object)
        self.object_geometry = ObjectGeometry.from_model_file(
            self.resolved_path_to_object
        )
        self.X_WorldObject = (
            self.default_object_pose()
            if X_WorldObject is None
            else RigidTransform(X_WorldObject)
        )
        self.grasp_gripper_command = np.array(
            (
                DEFAULT_GRASP_GRIPPER_COMMAND
                if grasp_gripper_command is None
                else grasp_gripper_command
            ),
            dtype=float,
        )
        self.grasp_plan: Optional[GraspPlan] = None
        self.placement_plan: Optional[PlacementPlan] = None

        # Filled in by easy_cast_and_build() and evaluate_placement()
        self.motion_plan: Optional[PickAndPlaceMotionPlan] = None
        self.script: Optional[WarehouseLogistics1Script] = None
        self.script_fsm = None
        self.conditions: Optional[PickAndPlaceConditions] = None
        self.dispenser: Optional[PickAndPlaceDispenser] = None
        self.placement_success: Optional[bool] = None
        self.X_WorldObject_final: Optional[RigidTransform] = None

        # How long (s) is_finished() waits for the object to come to rest
        # after kDone
        self.max_rest_wait = 3.0

        # The object and its placement region (stored only in the target)
        box_arguments = {
            "placement_center": placement_center,
            "placement_size": placement_size,
            "placement_yaw_range": placement_yaw_range,
        }
        given = [name for name, value in box_arguments.items() if value is not None]
        if placement_faces != "all":
            given.append("placement_faces")
        if placement_region is not None and given:
            raise ValueError(
                "Give either placement_region or the placement_* arguments, not "
                f"both; received placement_region and {', '.join(given)}."
            )
        if placement_region is None:
            placement_region = (
                self.make_placement_region(
                    placement_center,
                    placement_size,
                    placement_faces,
                    placement_yaw_range,
                )
                if given
                else self.default_placement_region()
            )
        self.target = PickAndPlaceTargetDescription(
            file_path=Path(self.resolved_path_to_object),
            placement_region=placement_region,
        )

        # Filled in by add_supporting_cast()
        self.fixture_model_indices: Dict[str, ModelInstanceIndex] = {}
        self.object_model_index: Optional[ModelInstanceIndex] = None
        self.object_body: Optional[RigidBody] = None

        # A copy of the scene for collision checks, built when first needed
        self._collision_scene: Optional[_CollisionScene] = None

    # ------------------------------------------------------------------
    # Poses
    # ------------------------------------------------------------------

    @property
    def X_WorldPedestalTop(self) -> RigidTransform:
        """
        *Description*

        The pose of the center of the pedestal's top (where the arm's base is
        welded), the same for every arm.
        """
        return RigidTransform(self.X_WorldBase)

    @property
    def tote_floor_height(self) -> float:
        """The height of the top of the tote's floor."""
        return self.conveyor_height + self.tote_wall_thickness

    @property
    def tote_center(self) -> np.ndarray:
        """The center of the top of the tote's floor."""
        return self.tote_center_for(self)

    @property
    def middle_shelf_height(self) -> float:
        """The height of the top of the middle shelf."""
        return self.shelf_levels[len(self.shelf_levels) // 2]

    def default_placement_region(self) -> PlacementRegion:
        """
        *Description*

        The default placement region: a box on the middle shelf, centered at
        ``placement_region_center_xy``, ``placement_region_size`` in size. Its
        height grows, if needed, to fit the object's origin on its tallest
        stable face plus the drop clearance. Every face and yaw is allowed.
        """
        size = np.array(self.placement_region_size, dtype=float)
        drop_clearance = PlacementRegion.drop_clearance
        tallest = max(
            face.rest_height
            for face in PlacementRegion.stable_faces(self.object_geometry)
        )
        size[2] = max(size[2], tallest + drop_clearance + 0.01)
        center = np.array(
            [*self.placement_region_center_xy, self.middle_shelf_height + size[2] / 2]
        )
        return PlacementRegion.box_on_shelf(center, size)

    def make_placement_region(
        self,
        center: Optional[Sequence[float]] = None,
        size: Optional[Sequence[float]] = None,
        faces: str = "all",
        yaw_range: Optional[Sequence[float]] = None,
    ) -> PlacementRegion:
        """
        *Description*

        A placement region from the constructor's ``placement_*`` arguments:
        a box with the given center and size, the faces the object may rest
        on and the range of yaw it may rest at. What is not given comes from
        ``default_placement_region()``; with only the size given, the box
        rests on the middle shelf at the default x and y.

        *Raises*

        ValueError
            If ``faces`` is not ``"all"`` or ``"tote_face"``, or the yaw
            range's minimum is greater than its maximum.
        """
        if size is None:
            lo, hi = self.default_placement_region().box
            size = hi - lo
        center, size = self.placement_box_for(self, center, size)

        if faces == "all":
            allowed_faces = None
        elif faces == "tote_face":
            face = PlacementRegion.face_down(
                PlacementRegion.stable_faces(self.object_geometry),
                self.X_WorldObject.rotation(),
            )
            allowed_faces = [face.index]
        else:
            raise ValueError(
                f"placement_faces must be one of {list(PLACEMENT_FACES)}; "
                f"received {faces!r}."
            )

        if yaw_range is None:
            yaw_range = (-np.pi, np.pi)
        yaw_range = (float(yaw_range[0]), float(yaw_range[1]))
        if yaw_range[0] > yaw_range[1]:
            raise ValueError(
                f"placement_yaw_range's minimum ({yaw_range[0]}) is greater than "
                f"its maximum ({yaw_range[1]})."
            )
        return PlacementRegion.box_on_shelf(
            center, size, allowed_faces=allowed_faces, yaw_range=yaw_range
        )

    @staticmethod
    def placement_box_for(
        scene, center: Optional[Sequence[float]], size: Optional[Sequence[float]]
    ) -> Tuple[np.ndarray, np.ndarray]:
        """
        *Description*

        The center and size of a placement box, with what is missing taken
        from the scene: the size from ``placement_region_size``, and the
        center at ``placement_region_center_xy``, with the box resting on the
        middle shelf. ``scene`` is the production or its class.
        """
        size = np.array(
            scene.placement_region_size if size is None else size, dtype=float
        )
        if center is None:
            middle_shelf = scene.shelf_levels[len(scene.shelf_levels) // 2]
            center = [*scene.placement_region_center_xy, middle_shelf + size[2] / 2.0]
        return np.array(center, dtype=float), size

    @staticmethod
    def tote_center_for(scene) -> np.ndarray:
        """
        The center of the top of the tote's floor (see ``tote_center``), for
        the production or its class.
        """
        return np.array(
            [
                *scene.conveyor_center_xy,
                scene.conveyor_height + scene.tote_wall_thickness,
            ]
        )

    @classmethod
    def pedestal_half_extents_xy(cls, yaw: float) -> np.ndarray:
        """
        Half the size (x, y) of the axis-aligned box around the pedestal's
        footprint, when the pedestal is turned by ``yaw`` about world z.
        """
        c, s = abs(np.cos(yaw)), abs(np.sin(yaw))
        fx, fy = np.array(cls.pedestal_footprint) / 2.0
        return np.array([c * fx + s * fy, s * fx + c * fy])

    @property
    def placement_region(self) -> PlacementRegion:
        """Where the object should end up (the target's ``placement_region``)."""
        return self.target.placement_region

    @property
    def placement_region_center(self) -> np.ndarray:
        """The center of the placement region."""
        return self.placement_region.center()

    def placement_region_box(self) -> HPolyhedron:
        """
        *Description*

        The positions of the placement region, as an ``HPolyhedron`` in the
        world frame.
        """
        return self.placement_region.positions

    def default_object_pose(self) -> RigidTransform:
        """
        *Description*

        The object's default start pose: centered in the tote (in x and y),
        with its lowest point ``object_drop_clearance`` above the tote's floor.
        Its orientation comes from ``object_orientations`` (by default
        ``DEFAULT_OBJECT_ORIENTATIONS``), or is the model's own orientation.
        """
        R_WorldObject = self.object_orientations.get(
            self.path_to_object, RotationMatrix()
        )
        X = RigidTransform(R_WorldObject, self.tote_center)
        lift = (
            self.tote_floor_height
            + self.object_drop_clearance
            - self.object_geometry.lowest_point_height(X)
        )
        return RigidTransform(R_WorldObject, self.tote_center + [0.0, 0.0, lift])

    @property
    def start_pose(self) -> RigidTransform:
        """
        *Description*

        The pose of the arm's ``end_effector`` frame at the start: the
        ``start_pose`` given to the constructor, else the forward kinematics
        of ``start_configuration``, else ``X_PedestalHome`` on the pedestal.
        """
        if self._start_pose is not None:
            return self._start_pose
        if self._start_config is not None:
            return self.solve_forward_kinematics_problem_for_arm(self._start_config)
        return self.X_WorldPedestalTop @ self.X_PedestalHome

    @property
    def start_configuration(self) -> np.ndarray:
        """
        *Description*

        The arm's joint positions at the start: the ``start_configuration``
        given to the constructor, else the inverse kinematics solution for
        ``start_pose``, seeded with the arm's ``home_ik_seeds`` entry (solved
        once, then reused).
        """
        if self._start_config is not None:
            return np.array(self._start_config, dtype=float)
        seed = self.home_ik_seeds.get(self.arm_choice)
        return self.configuration_for_pose(
            "start", self.start_pose, q_seed=None if seed is None else np.array(seed)
        )

    # ------------------------------------------------------------------
    # Scene
    # ------------------------------------------------------------------

    def add_supporting_cast(self, hold_arm: bool = True):
        """
        *Description*

        Adds the scene (floor, pedestal, conveyor and tote, object, shelf rack
        and placement region) to the plant, adds and finalizes the station,
        and (if ``hold_arm``) holds the arm at its start configuration with
        the gripper open.

        *Parameters*

        hold_arm: bool, optional
            Whether to connect sources that hold the arm still, by default
            True. ``easy_cast_and_build()`` connects the pick-and-place
            systems instead.
        """
        AddGround(self.plant, z_ground=0.0)
        self.add_fixtures()
        self.add_object()
        self.add_placement_region_marker()

        self.builder.AddSystem(self.station)
        self.station.Finalize()

        self.add_robot_source_system()
        if hold_arm:
            self.add_arm_hold_sources()

        self.initial_condition_manager.add_initial_configuration(
            model_instance_index=self.arm,
            configuration=self.start_configuration,
        )

    def add_fixtures(
        self, plant: Optional[MultibodyPlant] = None
    ) -> List[ModelInstanceIndex]:
        """
        *Description*

        Adds the scene's fixed parts (the pedestal, the conveyor and tote, and
        the shelf rack) to ``plant`` (by default the production's plant), and
        returns their model instances. The collision checks' copy of the scene
        is built with it too, so a subclass with another scene overrides this.
        """
        return [
            self.add_pedestal(plant),
            *self.add_conveyor_and_tote(plant),
            self.add_shelf_rack(plant),
        ]

    def add_fixture(
        self,
        name: str,
        X_WorldFixture: RigidTransform,
        boxes: List[Tuple[Tuple[float, float, float], RigidTransform]],
        color: Sequence[float],
        collision: bool = True,
        plant: Optional[MultibodyPlant] = None,
    ) -> ModelInstanceIndex:
        """
        *Description*

        Adds a fixed part of the scene, made of boxes, as its own model
        instance (named ``name``), with one body welded to the world.

        *Parameters*

        name: str
            The model instance's name. Its body is ``f"{name}_body"``.

        X_WorldFixture: RigidTransform
            The pose of the fixture's frame in the world frame.

        boxes: List[Tuple[Tuple[float, float, float], RigidTransform]]
            Each box's size (x, y, z) and pose in the fixture's frame.

        color: Sequence[float]
            The boxes' RGBA color.

        collision: bool, optional
            Whether the boxes have collision geometry, by default True.

        plant: MultibodyPlant, optional
            The plant to add the fixture to, by default the production's plant.
            (The production also builds a copy of the scene, for collision
            checks, in another plant.)

        *Returns*

        model_index: ModelInstanceIndex
            The fixture's model instance (also saved in
            ``fixture_model_indices[name]``, if it is in the production's plant).
        """
        in_production = plant is None or plant is self.plant
        plant = self.plant if plant is None else plant
        model_index, body = add_welded_body(plant, name, X_WorldFixture)

        for ii, (size, X_FixtureBox) in enumerate(boxes):
            shape = Box(*size)
            plant.RegisterVisualGeometry(
                body, X_FixtureBox, shape, f"{name}_visual{ii}", np.array(color)
            )
            if collision:
                plant.RegisterCollisionGeometry(
                    body,
                    X_FixtureBox,
                    shape,
                    f"{name}_collision{ii}",
                    _FIXTURE_FRICTION,
                )

        if in_production:
            self.fixture_model_indices[name] = model_index
        return model_index

    def add_pedestal(
        self, plant: Optional[MultibodyPlant] = None
    ) -> ModelInstanceIndex:
        """
        *Description*

        Adds the pedestal: a box from the floor to the pedestal's top, turned
        with the pedestal. Its frame is at the center of its top.
        """
        height = self.pedestal_position[2]
        return self.add_fixture(
            "pedestal",
            self.X_WorldPedestalTop,
            [
                (
                    (*self.pedestal_footprint, height),
                    RigidTransform([0.0, 0.0, -height / 2.0]),
                )
            ],
            color=[0.35, 0.37, 0.40, 1.0],
            plant=plant,
        )

    def add_conveyor_and_tote(
        self, plant: Optional[MultibodyPlant] = None
    ) -> Tuple[ModelInstanceIndex, ModelInstanceIndex]:
        """
        *Description*

        Adds the conveyor (a box from the floor to ``conveyor_height``) and
        the open tote on top of it (a floor and four walls). The tote's frame
        is at the center of the bottom of its floor.
        """
        length, width = self.conveyor_footprint
        conveyor = self.add_fixture(
            "conveyor",
            RigidTransform([*self.conveyor_center_xy, 0.0]),
            [
                (
                    (length, width, self.conveyor_height),
                    RigidTransform([0.0, 0.0, self.conveyor_height / 2.0]),
                )
            ],
            color=[0.15, 0.15, 0.17, 1.0],
            plant=plant,
        )

        sx, sy, sz = self.tote_size
        t = self.tote_wall_thickness
        tote = self.add_fixture(
            "tote",
            RigidTransform([*self.conveyor_center_xy, self.conveyor_height]),
            [
                ((sx, sy, t), RigidTransform([0.0, 0.0, t / 2.0])),  # floor
                ((t, sy, sz), RigidTransform([+(sx - t) / 2.0, 0.0, sz / 2.0])),
                ((t, sy, sz), RigidTransform([-(sx - t) / 2.0, 0.0, sz / 2.0])),
                ((sx - 2 * t, t, sz), RigidTransform([0.0, +(sy - t) / 2.0, sz / 2.0])),
                ((sx - 2 * t, t, sz), RigidTransform([0.0, -(sy - t) / 2.0, sz / 2.0])),
            ],
            color=[0.10, 0.35, 0.75, 1.0],
            plant=plant,
        )
        return conveyor, tote

    def add_object(self) -> ModelInstanceIndex:
        """
        *Description*

        Adds the object (a free body). Its pose is set to ``X_WorldObject``
        when the production is built.
        """
        model_indices = Parser(plant=self.plant).AddModels(self.resolved_path_to_object)
        if len(model_indices) != 1:
            raise ValueError(
                f"Expected {self.path_to_object} to contain one model; "
                f"received {len(model_indices)}."
            )
        self.object_model_index = model_indices[0]
        self.object_body = self.plant.get_body(
            self.plant.GetBodyIndices(self.object_model_index)[0]
        )
        self.target.model_instance_index = self.object_model_index

        self.initial_condition_manager.add_initial_pose(
            self.object_model_index, self.X_WorldObject
        )
        return self.object_model_index

    def add_shelf_rack(
        self, plant: Optional[MultibodyPlant] = None
    ) -> ModelInstanceIndex:
        """
        *Description*

        Adds the shelf rack: a shelf at each of ``shelf_levels`` (the height
        of its top), two side panels, and a back panel on the side away from
        the pedestal. Its frame is on the floor, at the center of its footprint.
        """
        width, depth = self.shelf_footprint
        t = self.shelf_board_thickness
        height = self.shelf_rack_height

        boxes = [
            ((width, depth, t), RigidTransform([0.0, 0.0, level - t / 2.0]))
            for level in self.shelf_levels
        ]
        for side in (+1.0, -1.0):
            boxes.append(
                (
                    (t, depth, height),
                    RigidTransform([side * (width + t) / 2.0, 0.0, height / 2.0]),
                )
            )
        boxes.append(
            (
                (width + 2 * t, t, height),
                RigidTransform([0.0, (depth + t) / 2.0, height / 2.0]),
            )
        )

        return self.add_fixture(
            "shelf_rack",
            RigidTransform([*self.shelf_center_xy, 0.0]),
            boxes,
            color=[0.55, 0.40, 0.25, 1.0],
            plant=plant,
        )

    def add_placement_region_marker(
        self, plant: Optional[MultibodyPlant] = None
    ) -> ModelInstanceIndex:
        """
        *Description*

        Draws the placement region as a translucent green box (visual only):
        the region's axis-aligned bounding box.
        """
        lower, upper = self.placement_region.bounding_box()
        return self.add_fixture(
            "placement_region",
            RigidTransform((lower + upper) / 2.0),
            [(tuple(upper - lower), RigidTransform())],
            color=[0.1, 0.8, 0.3, 0.25],
            collision=False,
            plant=plant,
        )

    def add_arm_hold_sources(self):
        """
        *Description*

        Holds the arm at its start configuration and the gripper open, with
        constant sources connected to the station's inputs.
        """
        self.arm_hold_source = self.builder.AddSystem(
            ConstantVectorSource(self.start_configuration)
        )
        self.arm_hold_source.set_name("arm_hold_configuration")
        self.builder.Connect(
            self.arm_hold_source.get_output_port(),
            self.station.GetInputPort("desired_joint_positions"),
        )

        if self.gripper_type == GripperType.NoGripper:
            return

        gripper_target_type_source = self.builder.AddSystem(
            ConstantValueSource(AbstractValue.Make(GripperTarget.kPosition))
        )
        self.builder.Connect(
            gripper_target_type_source.get_output_port(),
            self.station.GetInputPort("gripper_target_type"),
        )
        gripper_target_source = self.builder.AddSystem(
            ConstantVectorSource(np.array([0.0]))  # open
        )
        self.builder.Connect(
            gripper_target_source.get_output_port(),
            self.station.GetInputPort("gripper_target"),
        )

    # ------------------------------------------------------------------
    # Production interface
    # ------------------------------------------------------------------

    def plan_grasp(
        self,
        grasp_selection_algorithm: GraspSelectionAlgorithm,
        lift_height: float = DEFAULT_LIFT_HEIGHT,
        pre_grasp_distance: float = DEFAULT_PRE_GRASP_DISTANCE,
    ) -> GraspPlan:
        """
        *Description*

        Turns the grasp selection algorithm's grasp into arm configurations
        for this production's arm (see
        :py:func:`~brom_drake.productions.pick_and_place.grasp_to_arm.plan_grasp_for_arm`),
        starting from the start configuration, and saves the plan as
        ``grasp_plan``.

        *Parameters*

        grasp_selection_algorithm: GraspSelectionAlgorithm
            Takes the object's ObjectGeometry or ObjectDescription and returns
            the gripper base's pose(s) relative to the object, grasp last.

        lift_height: float, optional
            How far above the grasp the lift pose is, by default 0.15 m.

        pre_grasp_distance: float, optional
            How far back along the gripper's approach axis the automatic
            pre-grasp pose is, if the algorithm returns only the grasp pose,
            by default 0.10 m.

        *Returns*

        grasp_plan: GraspPlan
            The grasp and the arm's configurations for it.

        *Raises*

        RuntimeError
            If the arm cannot reach one of the poses (the message names the
            arm, the pose and its position).
        """
        self.grasp_plan = plan_grasp_for_arm(
            self,
            grasp_selection_algorithm,
            lift_height=lift_height,
            pre_grasp_distance=pre_grasp_distance,
        )
        return self.grasp_plan

    def plan_placement(
        self,
        grasp_plan: Optional[GraspPlan] = None,
        **kwargs,
    ) -> PlacementPlan:
        """
        *Description*

        Chooses where in the placement region to leave the object, and the
        arm configurations (pre-place, place and retreat) that put it there
        with the grasp from ``plan_grasp()`` (see
        :py:func:`~brom_drake.productions.pick_and_place.placement_to_arm.plan_placement_for_arm`).
        Saves the plan as ``placement_plan``.

        *Parameters*

        grasp_plan: GraspPlan, optional
            The grasp, by default the one saved by ``plan_grasp()``.

        **kwargs
            Passed to ``plan_placement_for_arm`` (e.g., ``pre_place_height``,
            ``min_clearance`` or ``n_positions``).

        *Returns*

        placement_plan: PlacementPlan
            The place pose and the arm's configurations.

        *Raises*

        ValueError
            If there is no grasp plan yet.

        RuntimeError
            If no place pose works (the message lists each face and why).
        """
        if grasp_plan is None:
            grasp_plan = self.grasp_plan
        if grasp_plan is None:
            raise ValueError(
                "Plan the grasp first (plan_grasp()), or pass a grasp_plan."
            )
        self.placement_plan = plan_placement_for_arm(self, grasp_plan, **kwargs)
        return self.placement_plan

    def robot_obstacle_body_names(self) -> Tuple[str, ...]:
        """
        *Description*

        The robot's own bodies (in the arm's model) that do not move with the
        arm, so ``scene_clearance()`` treats them as obstacles. None for an arm
        on a pedestal; a humanoid's production names its body (the torso,
        legs, other arm and so on). Collisions between bodies that a joint
        connects are not counted (Drake leaves them out).
        """
        return ()

    @property
    def collision_scene(self) -> "_CollisionScene":
        """
        *Description*

        A finalized copy of the station (no meshcat) with the scene's
        fixtures and the object, for collision checks. It is built the first
        time it is needed.
        """
        if self._collision_scene is None:
            station = self.make_station(meshcat_port_number=None)
            plant = station.plant
            fixtures = self.add_fixtures(plant)
            object_index = Parser(plant=plant).AddModels(self.resolved_path_to_object)[
                0
            ]
            station.Finalize()
            gripper_base = None
            if self.gripper_type in GRIPPER_FINGER_PADS:
                gripper_base = plant.GetFrameByName(
                    GRIPPER_FINGER_PADS[self.gripper_type].base_link, station.gripper
                )
            self._collision_scene = _CollisionScene(
                station=station,
                context=station.CreateDefaultContext(),
                fixtures=set(fixtures),
                object_body=plant.get_body(plant.GetBodyIndices(object_index)[0]),
                gripper_base=gripper_base,
                robot_obstacles={
                    plant.GetBodyByName(name, station.arm).index()
                    for name in self.robot_obstacle_body_names()
                },
            )
        return self._collision_scene

    def gripper_pose(self, q_arm: np.ndarray) -> RigidTransform:
        """
        *Description*

        The pose of the gripper's base frame (``GRIPPER_FINGER_PADS[...].base_link``)
        in the world, with the arm at ``q_arm`` (computed in the copy of the
        scene used for collision checks).

        *Raises*

        ValueError
            If the production has no gripper.
        """
        scene = self.collision_scene
        if scene.gripper_base is None:
            raise ValueError("This production has no gripper.")
        plant: MultibodyPlant = scene.station.plant
        plant_context = plant.GetMyMutableContextFromRoot(scene.context)
        plant.SetPositions(
            plant_context, scene.station.arm, np.asarray(q_arm, dtype=float)
        )
        return scene.gripper_base.CalcPoseInWorld(plant_context)

    def scene_clearance(
        self,
        q_arm: np.ndarray,
        X_WorldObject: Optional[RigidTransform] = None,
        X_GripperObject: Optional[RigidTransform] = None,
        object_is_obstacle: bool = False,
        max_distance: float = 1.0,
    ) -> float:
        """
        *Description*

        The smallest distance between the scene's fixtures (pedestal,
        conveyor, tote and shelf rack), and any of the robot's own bodies that
        ``robot_obstacle_body_names()`` names, and the arm, its gripper (open)
        or the object, with the arm at ``q_arm``. Contact between the gripper
        and a held object is not counted.

        *Parameters*

        q_arm: np.ndarray
            The arm's joint positions.

        X_WorldObject: RigidTransform, optional
            The object's pose. By default (None), the object is left out,
            unless ``X_GripperObject`` is given.

        X_GripperObject: RigidTransform, optional
            The object's pose relative to the gripper's base frame, if the
            gripper holds it: the object then moves with the gripper. Overrides
            ``X_WorldObject``.

        object_is_obstacle: bool, optional
            If True, the object (at ``X_WorldObject``) is an obstacle like the
            fixtures, so the arm and gripper must also keep clear of it. By
            default False: the object is checked against the fixtures only.

        max_distance: float, optional
            Distances above this are not computed (the result is then at
            most ``max_distance``), by default 1 m. A smaller value is faster.

        *Returns*

        clearance: float
            The smallest distance (m); negative if something overlaps.
        """
        scene = self.collision_scene
        station = scene.station
        plant: MultibodyPlant = station.plant
        plant_context = plant.GetMyMutableContextFromRoot(scene.context)
        plant.SetPositions(plant_context, station.arm, np.asarray(q_arm, dtype=float))
        if X_GripperObject is not None:
            X_WorldGripper = scene.gripper_base.CalcPoseInWorld(plant_context)
            X_WorldObject = X_WorldGripper @ X_GripperObject
            object_is_obstacle = False
        if X_WorldObject is None:
            X_WorldObject = RigidTransform([0.0, 0.0, -10.0])  # out of the way
        plant.SetFreeBodyPose(plant_context, scene.object_body, X_WorldObject)

        query_object = station.scene_graph.get_query_output_port().Eval(
            station.scene_graph.GetMyContextFromRoot(scene.context)
        )
        inspector = query_object.inspector()
        object_instance = scene.object_body.model_instance()
        robot = {station.arm}
        if getattr(station, "gripper", None) is not None:
            robot.add(station.gripper)
        obstacles = set(scene.fixtures)
        if object_is_obstacle:
            obstacles.add(object_instance)
            moving = robot
        else:
            moving = robot | {object_instance}

        def is_moving_and_obstacle(geometry_id) -> Tuple[bool, bool]:
            body = plant.GetBodyFromFrameId(inspector.GetFrameId(geometry_id))
            if body.index() in scene.robot_obstacles:
                return False, True
            instance = body.model_instance()
            return instance in moving, instance in obstacles

        def moving_against_obstacle(id_A, id_B) -> bool:
            a_moving, a_obstacle = is_moving_and_obstacle(id_A)
            b_moving, b_obstacle = is_moving_and_obstacle(id_B)
            return (a_moving and b_obstacle) or (b_moving and a_obstacle)

        return smallest_signed_distance(
            query_object, max_distance, counts=moving_against_obstacle
        )

    def easy_cast_and_build(
        self,
        planning_algorithm: PlanningAlgorithm,
        grasp_selection_algorithm: GraspSelectionAlgorithm,
        with_watcher: bool = True,
        watcher_options: Optional[DiagramWatcherOptions] = None,
        speeds: Optional[MotionSpeeds] = None,
        carry_planning_algorithm: Optional[PlanningAlgorithm] = None,
    ) -> Tuple[Diagram, Context]:
        """
        *Description*

        Plans the whole pick-and-place task and builds the production:

        1. Plans the grasp (``plan_grasp()``) and the placement
           (``plan_placement()``).
        2. Adds the scene and the station.
        3. Plans the arm's motion for each phase
           (:py:func:`~brom_drake.productions.pick_and_place.phase_motions.plan_pick_and_place_motions`):
           the planning algorithm for the moves to the pre-grasp and
           pre-place configurations (its paths used as they are), straight
           lines near the object.
        4. Adds the script (``build_script()``), which decides when each
           phase starts, the conditions it checks, and a
           ``PickAndPlaceDispenser`` that plays the active phase's motion.

        Run it with :py:meth:`add_termination_monitor` and
        ``simulator.AdvanceTo(production.time_limit)``, then check the
        placement with :py:meth:`evaluate_placement`.

        *Parameters*

        planning_algorithm: PlanningAlgorithm
            Plans a collision-free path between two configurations, e.g.,
            ``BidirectionalRRTConnectPlanner(production.arm, production.plant,
            production.scene_graph).plan``. It is called after the plant is
            finalized. Its paths are used as they are, which shows how well
            it plans; wrap it in
            :py:func:`~brom_drake.productions.pick_and_place.phase_motions.with_shortcuts`
            for straight lines when they are clear and a shortcut pass. Its
            collision check only reports overlaps with the scene; wrap it in
            :py:func:`~brom_drake.productions.pick_and_place.phase_motions.with_collision_margin`
            to keep a margin.

        grasp_selection_algorithm: GraspSelectionAlgorithm
            Takes the object's ObjectGeometry or ObjectDescription and returns
            the gripper base's pose(s) relative to the object, grasp last.

        with_watcher: bool, optional
            Whether to add a DiagramWatcher, by default True.

        watcher_options: DiagramWatcherOptions, optional
            The watcher's options.

        speeds: MotionSpeeds, optional
            How fast the arm and gripper move, by default ``MotionSpeeds()``.

        carry_planning_algorithm: PlanningAlgorithm, optional
            Plans the carrying move (lift to pre-place configuration). By
            default (None), ``planning_algorithm`` plans it too. To keep the
            held object upright, pass
            ``with_tilt_limit(planning_algorithm, production)``.

        *Returns*

        diagram: Diagram
            The production's diagram.

        diagram_context: Context
            Its context.

        *Raises*

        RuntimeError
            If the arm cannot reach the grasp, no place pose works, or the
            planning algorithm finds no path.
        """
        self.plan_grasp(grasp_selection_algorithm)
        self.plan_placement()

        self.add_supporting_cast(hold_arm=False)

        self.motion_plan = plan_pick_and_place_motions(
            self,
            self.grasp_plan,
            self.placement_plan,
            planning_algorithm,
            speeds=speeds,
            carry_planning_algorithm=carry_planning_algorithm,
        )
        self.script = self.build_script()
        self.add_pick_and_place_systems()

        return self.build_production(
            with_watcher=with_watcher, watcher_options=watcher_options
        )

    def build_script(self) -> WarehouseLogistics1Script:
        """
        *Description*

        The production's script, with each state's timeout set from its
        planned motion (see ``motion_plan``).
        """
        if self.motion_plan is None:
            raise ValueError("Plan the motions first (easy_cast_and_build()).")
        return WarehouseLogistics1Script(durations=self.motion_plan.durations)

    def add_pick_and_place_systems(self):
        """
        *Description*

        Adds the script's FSM, the conditions it checks
        (``PickAndPlaceConditions``) and the ``PickAndPlaceDispenser``, and
        connects them to the station.
        """
        builder = self.builder
        station = self.station
        plant: MultibodyPlant = self.plant
        script: WarehouseLogistics1Script = self.script
        gripper_body_index, X_GripperBodyObject_grasp = held_object_pose_in_body(
            plant,
            station.gripper,
            self.gripper_type,
            self.grasp_plan.X_ObjectGripper_grasp.inverse(),
        )

        self.script_fsm = builder.AddSystem(script.to_networkx_fsm())
        self.script_fsm.set_name("pick_and_place_script")

        self.conditions = builder.AddSystem(
            PickAndPlaceConditions(
                arm_targets={
                    "pre_grasp": self.grasp_plan.q_approach[-2],
                    "grasp": self.grasp_plan.q_grasp,
                    "lift": self.grasp_plan.q_lift,
                    "pre_place": self.placement_plan.q_pre_place,
                    "place": self.placement_plan.q_place,
                    "retreat": self.placement_plan.q_retreat,
                },
                object_body_index=self.object_body.index(),
                gripper_base_body_index=gripper_body_index,
                X_GripperObject_grasp=X_GripperBodyObject_grasp,
                n_gripper_positions=plant.num_positions(station.gripper),
                joint_tolerance=script.joint_tolerance,
                rest_speed=script.rest_speed,
                rest_duration=script.rest_duration,
                gripper_still_speed=script.gripper_still_speed,
                slip_limit=script.slip_limit,
                drop_distance=script.drop_distance,
                drop_angle=script.drop_angle,
            )
        )
        self.conditions.set_name("pick_and_place_conditions")
        builder.Connect(
            station.GetOutputPort(f"{station.arm_port_prefix}_arm_position_measured"),
            self.conditions.GetInputPort("arm_positions"),
        )
        for name in ("gripper_state", "body_poses", "body_spatial_velocities"):
            builder.Connect(
                station.GetOutputPort(name), self.conditions.GetInputPort(name)
            )
        for name in script.condition_ports:
            builder.Connect(
                self.conditions.GetOutputPort(name),
                self.script_fsm.GetInputPort(name),
            )

        self.dispenser = builder.AddSystem(
            PickAndPlaceDispenser(
                {
                    int(state): motion
                    for state, motion in self.motion_plan.motions.items()
                },
                initial_state=int(PickAndPlaceScriptState.kSettling),
            )
        )
        self.dispenser.set_name("pick_and_place_dispenser")
        builder.Connect(
            self.script_fsm.GetOutputPort("fsm_state"),
            self.dispenser.GetInputPort("fsm_state"),
        )
        builder.Connect(
            self.dispenser.GetOutputPort("desired_joint_positions"),
            station.GetInputPort("desired_joint_positions"),
        )
        gripper_target_type_source = builder.AddSystem(
            ConstantValueSource(AbstractValue.Make(GripperTarget.kPosition))
        )
        builder.Connect(
            gripper_target_type_source.get_output_port(),
            station.GetInputPort("gripper_target_type"),
        )
        builder.Connect(
            self.dispenser.GetOutputPort("gripper_target"),
            station.GetInputPort("gripper_target"),
        )

    # ------------------------------------------------------------------
    # Running the task
    # ------------------------------------------------------------------

    def script_state(self, diagram_context: Context) -> PickAndPlaceScriptState:
        """
        *Description*

        The script's state (as last read by the dispenser).
        """
        context = self.dispenser.GetMyContextFromRoot(diagram_context)
        return PickAndPlaceScriptState(
            int(context.get_discrete_state(self.dispenser.state_index).GetAtIndex(0))
        )

    @property
    def failed_state(self) -> Optional[PickAndPlaceScriptState]:
        """
        The state the script failed in (it timed out, or the object left the
        gripper while being carried), if it failed (else None).
        """
        log = self.dispenser.state_log
        if len(log) >= 2 and log[-1][1] == PickAndPlaceScriptState.kFailed:
            return PickAndPlaceScriptState(log[-2][1])
        return None

    @property
    def time_limit(self) -> float:
        """
        *Description*

        The latest simulation time a run of the script can need: the sum of
        the timeouts of every state that can time out, plus
        ``max_rest_wait``. Advance the simulator to this time after
        :py:meth:`add_termination_monitor`, and the simulation stops as soon
        as the script ends.
        """
        return (
            sum(
                self.script.timeout(state)
                for state in PickAndPlaceScriptState
                if state not in TERMINAL_SCRIPT_STATES
            )
            + self.max_rest_wait
        )

    def is_finished(self, diagram_context: Context) -> bool:
        """
        *Description*

        True when a run is over: the script failed (``kFailed``), or it
        reached ``kDone`` and the object is at rest (or ``max_rest_wait``
        seconds have passed since ``kDone``).
        """
        state = self.script_state(diagram_context)
        if state == PickAndPlaceScriptState.kFailed:
            return True
        if state != PickAndPlaceScriptState.kDone:
            return False
        t_done = self.dispenser.state_log[-1][0]
        return (
            self.placement_region.at_rest(self.conditions.speed_history)
            or diagram_context.get_time() >= t_done + self.max_rest_wait
        )

    def add_termination_monitor(self, simulator: Simulator) -> None:
        """
        *Description*

        Gives the simulator a monitor that ends the simulation when the run
        is over (:py:meth:`is_finished`), so ``simulator.AdvanceTo()``
        returns early. This replaces any monitor the simulator already had.

        *Usage*

        ::

            simulator = Simulator(diagram, diagram_context)
            production.add_termination_monitor(simulator)
            simulator.AdvanceTo(production.time_limit)
            production.evaluate_placement(diagram_context)

        *Parameters*

        simulator: Simulator
            A simulator of the production's diagram.
        """
        diagram = simulator.get_system()

        def monitor(diagram_context: Context) -> EventStatus:
            if self.is_finished(diagram_context):
                state = self.script_state(diagram_context)
                return EventStatus.ReachedTermination(
                    diagram, f"The pick-and-place script ended in {state.name}."
                )
            return EventStatus.Succeeded()

        simulator.set_monitor(monitor)

    def evaluate_placement(self, diagram_context: Context) -> bool:
        """
        *Description*

        Checks the placement at the context's time. ``placement_success`` is
        True if the script reached ``kDone`` and the object is at rest
        inside the placement region (``PlacementRegion.placed``). Also sets
        ``X_WorldObject_final``, and records the result, the object's final
        pose and the states the script visited in the production's metadata,
        which it saves (``save_metadata()``) to the file written when the
        production was built.

        *Parameters*

        diagram_context: Context
            The context of the production's diagram, after the simulation.

        *Returns*

        placement_success: bool
        """
        plant_context = self.plant.GetMyContextFromRoot(diagram_context)
        X_WorldObject_final = self.plant.EvalBodyPoseInWorld(
            plant_context, self.object_body
        )
        state = self.script_state(diagram_context)
        self.placement_success = bool(
            state == PickAndPlaceScriptState.kDone
            and self.placement_region.placed(
                X_WorldObject_final, self.conditions.speed_history
            )
        )
        self.X_WorldObject_final = X_WorldObject_final

        self._metadata["placement_success"] = self.placement_success
        self._metadata["final_script_state"] = state.name
        self._metadata["X_WorldObject_final"] = (
            X_WorldObject_final.GetAsMatrix4().tolist()
        )
        self._metadata["script_state_log"] = [
            (t, PickAndPlaceScriptState(s).name) for t, s in self.dispenser.state_log
        ]
        if self.failed_state is not None:
            self._metadata["failed_state"] = self.failed_state.name
        else:
            self._metadata.pop("failed_state", None)
        if self.metadata_path is not None:
            self.save_metadata()
        return self.placement_success

    def default_cameras(self) -> List[CameraSpec]:
        """
        *Description*

        The cameras used by ``add_cameras()`` when no cameras are given: an
        overview of the cell, and close-ups of the tote and of the shelf.
        """
        tote_center = self.tote_center
        region_center = self.placement_region_center
        return [
            CameraSpec.looking_at(
                "cell",
                position=[1.9, -1.6, 1.8],
                target=[0.1, 0.0, 0.8],
                fov_y=np.deg2rad(50),
            ),
            CameraSpec.looking_at(
                "tote",
                position=tote_center + [0.6, -0.6, 0.55],
                target=tote_center,
                fov_y=np.deg2rad(40),
            ),
            # From the side away from the arm's home, so the arm does not
            # block the view of the shelf.
            CameraSpec.looking_at(
                "shelf",
                position=region_center + [-0.9, -1.0, 0.35],
                target=region_center,
                fov_y=np.deg2rad(40),
            ),
        ]

    @property
    def id(self) -> ProductionID:
        return ProductionID.kWarehouseLogistics1

    def _record_metadata(self):
        # The base class's metadata needs a goal configuration, which this
        # production does not have, so record the scene here instead.
        self._metadata["arm"] = self.arm_choice.value
        self._metadata["pedestal_position"] = self.pedestal_position.tolist()
        self._metadata["pedestal_yaw"] = self.pedestal_yaw
        self._metadata["path_to_object"] = str(self.path_to_object)
        self._metadata["X_WorldObject"] = self.X_WorldObject.GetAsMatrix4().tolist()
        self._metadata["start_configuration"] = self.start_configuration.tolist()
        self._metadata["start_pose"] = self.start_pose.GetAsMatrix4().tolist()
        self._metadata["grasp_gripper_command"] = self.grasp_gripper_command.tolist()
        lower, upper = self.placement_region.bounding_box()
        self._metadata["placement_region"] = {
            "bounding_box": [lower.tolist(), upper.tolist()],
            "allowed_faces": (
                None
                if self.placement_region.allowed_faces is None
                else list(self.placement_region.allowed_faces)
            ),
            "yaw_range": list(self.placement_region.yaw_range),
        }
        if self.placement_plan is not None:
            plan = self.placement_plan
            self._metadata["placement_plan"] = {
                "X_WorldObject_place": plan.X_WorldObject_place.GetAsMatrix4().tolist(),
                "face": plan.face.index,
                "face_normal_in_object": plan.face.normal_Object.tolist(),
                "yaw": plan.yaw,
                "q_pre_place": plan.q_pre_place.tolist(),
                "q_place": plan.q_place.tolist(),
                "q_retreat": plan.q_retreat.tolist(),
                "clearance": plan.clearance,
            }
        if self.grasp_plan is not None:
            self._metadata["grasp_plan"] = {
                "X_ObjectGripper_trajectory": [
                    X.GetAsMatrix4().tolist()
                    for X in self.grasp_plan.X_ObjectGripper_trajectory
                ],
                "q_approach": [q.tolist() for q in self.grasp_plan.q_approach],
                "q_lift": self.grasp_plan.q_lift.tolist(),
            }
        if self.motion_plan is not None:
            motion_plan = self.motion_plan
            self._metadata["motion_plan"] = {
                "planning_time": float(motion_plan.planning_time),
                "path_length": motion_plan.path_length,
                "durations": {
                    state.name: float(duration)
                    for state, duration in motion_plan.durations.items()
                },
                "path_clearance": {
                    state.name: float(clearance)
                    for state, clearance in motion_plan.path_clearance.items()
                },
                "carry_tilt": float(motion_plan.carry_tilt),
            }
        self._metadata["robot_model"] = summarize_model_instance_with_dict(
            plant=self.plant,
            model_instance=self.robot_model_index,
        )
        self._edit_metadata(self._metadata)
        return BaseProduction._record_metadata(self)

    def _edit_metadata(self, metadata: Dict[str, Any]) -> None:
        """
        *Description*

        A hook for subclasses: change the scene's metadata (in place) before
        the file is written. This version changes nothing.
        """


@dataclass
class _CollisionScene:
    """A finalized copy of the station and scene, for collision checks."""

    station: Diagram
    context: Context
    fixtures: Set[ModelInstanceIndex]
    object_body: RigidBody
    #: The gripper's base frame (``GRIPPER_FINGER_PADS[...].base_link``)
    gripper_base: Optional[Frame] = None
    #: The robot's bodies that are obstacles (see ``robot_obstacle_body_names()``)
    robot_obstacles: Set[BodyIndex] = field(default_factory=set)


def _fmt_point(p: Sequence[float]) -> str:
    return ", ".join(f"{x:.3f}" for x in p)


def _fmt_range(center: float, half: float) -> str:
    return f"{center - half:.3f} to {center + half:.3f} m"
