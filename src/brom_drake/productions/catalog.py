"""
A searchable catalog of brom_drake's productions.

Each production in brom_drake is described by a :class:`ProductionInfo`:
what task it tests, which arms it can be built with, what the user plugs in,
how mature it is, and where its example and docs live. The catalog answers
questions such as "I have a UR10e and a kinematic motion planner; which
productions can I use?" without building any production::

    from brom_drake.productions.catalog import list_productions
    from brom_drake.stations.classical import ArmChoice

    for info in list_productions(task="kinematic_motion_planning", arm=ArmChoice.kUR10e):
        print(info.name, "-", info.summary)

The same data is used by the ``brom productions`` command, by the generated
Production Catalog page in the docs, and by tools such as Saphira (through
:meth:`ProductionInfo.to_dict`, which is plain JSON).

Facts that the production classes already know are read from them instead of
being repeated here: the ID (``id``), the roles to fill (``suggested_roles``),
the constructor arguments (``accepted_arguments()``) and the scenario fields
(``Scenario.schema()``). The test suite checks that every ``ProductionID`` has
an entry.

To add your own production to the catalog, call :func:`register_production`.
"""

from dataclasses import dataclass, field
from enum import Enum
from importlib import resources as impresources
from typing import Any, Dict, Iterable, List, Optional, Tuple, Type, Union

from brom_drake.productions.debug.grasping.attempt_grasp.with_puppeteer_wrist.production import (
    AttemptGraspWithPuppeteerWrist,
)
from brom_drake.productions.debug.grasping.attempt_grasp.with_static_wrist.production import (
    AttemptGraspWithStaticWrist,
)
from brom_drake.productions.debug.grasping.show_me_this_static_grasp.production import (
    ShowMeThisStaticGrasp,
)
from brom_drake.productions.debug.show_me.show_me_this_model import ShowMeThisModel
from brom_drake.productions.grasping.grasp_selection import GraspSelection1
from brom_drake.productions.ids import ProductionID
from brom_drake.productions.motion_planning.offline.dynamic.chem_lab2 import ChemLab2
from brom_drake.productions.motion_planning.offline.dynamic.cornell_tech1 import (
    CornellTech1,
)
from brom_drake.productions.motion_planning.online.cornell_tech2 import CornellTech2
from brom_drake.productions.motion_planning.offline.kinematic.chem_lab1 import (
    ChemLab1,
)
from brom_drake.productions.motion_planning.offline.kinematic.shelf import (
    ShelfPlanning1,
)
from brom_drake.productions.pick_and_place.chem_lab3 import ChemLab3
from brom_drake.productions.pick_and_place.humanoid_tabletop1 import (
    HumanoidTabletop1,
)
from brom_drake.productions.pick_and_place.humanoid_tote_sort1 import (
    HumanoidToteSort1,
)
from brom_drake.productions.pick_and_place.warehouse_logistics1 import (
    WarehouseLogistics1,
)
from brom_drake.productions.roles.role import Role
from brom_drake.productions.tracking.circle_calibration1 import CircleCalibration1
from brom_drake.productions.tracking.corner_tracking1 import CornerTracking1
from brom_drake.productions.types.base.base import BaseProduction
from brom_drake.productions.types.base.scenario import Scenario as BaseScenario
from brom_drake.stations.classical.arm_choice import ArmChoice

#: Where the repository's files (examples, images) are published.
REPOSITORY_URL = "https://github.com/kwesiRutledge/brom_drake-py"

#: Where the docs are published.
DOCS_URL = "https://kwesirutledge.github.io/brom_drake-py"

#: The version of the JSON that :meth:`ProductionInfo.to_dict` returns (its
#: ``schema_version``). It goes up by one when a field is removed or renamed,
#: or its meaning or type changes; adding a field does not change it.
CATALOG_SCHEMA_VERSION = 1

#: The package that holds the starter scripts (see :attr:`ProductionInfo.starter`).
STARTERS_PACKAGE = "brom_drake.productions.starters"

#: Where the starter scripts are in the repository.
_STARTERS_DIR = "src/brom_drake/productions/starters"


class ProductionTask(Enum):
    """
    *Description*

    The kind of algorithm or question a production is built to test.
    The values are the names used on the command line and in JSON.
    """

    #: Look at a model, a grasp or a scene before simulating anything else.
    kDebugging = "debugging"

    #: Plan a path for an arm, simulated without the arm's dynamics.
    kKinematicMotionPlanning = "kinematic_motion_planning"

    #: Plan a path for an arm, simulated with the arm's full dynamics.
    kDynamicMotionPlanning = "dynamic_motion_planning"

    #: Choose and attempt grasps of an object.
    kGrasping = "grasping"

    #: Pick an object up and place it somewhere else.
    kPickAndPlace = "pick_and_place"

    #: Follow a given joint trajectory with a tracking controller.
    kTrajectoryTracking = "trajectory_tracking"


class ProductionStatus(Enum):
    """
    *Description*

    How far along a production is. The docs page "Graduating a Production" says what a
    production needs to become stable.
    """

    #: Works end to end, is covered by tests, and keeps its arguments working.
    kStable = "stable"

    #: Builds and runs, but its task is incomplete or its API may change.
    kExperimental = "experimental"

    #: Known not to work right now (see the entry's notes).
    kBroken = "broken"


def _class_level_property(cls: Type[BaseProduction], name: str) -> Any:
    """
    Read a property whose value does not depend on the instance (such as
    ``id`` or ``suggested_roles``) without building the production, which
    would load models and may start Meshcat.
    """
    attr = getattr(cls, name)
    if isinstance(attr, property):
        return attr.fget(None)
    return attr


@dataclass(frozen=True)
class ProductionInfo:
    """
    *Description*

    The catalog entry for one production.

    *Attributes*

    production_class: Type[BaseProduction]
        The production's class.

    task: ProductionTask
        What the production tests.

    summary: str
        One sentence that says what the scene is and what it tests.

    user_provides: str
        What the user plugs in to run it (an algorithm, a model file, a
        pose, ...), in plain words.

    arms: Tuple[ArmChoice, ...]
        The arms in ``ArmChoice`` the production can be built with. Empty when the
        production has no arm (for example, a gripper on its own, or a model the
        user gives), or when its scenario's ``arm`` field lists its arms. See
        ``arm_names`` for both.

    hardware: str
        The robot hardware in plain words, for productions whose hardware is
        not one of ``arms`` (or to add detail, such as the gripper).

    status: ProductionStatus
        How far along the production is, by default experimental.

        .. versionchanged:: 1.3.7
            The default was stable. An entry registered by another package without a
            status is now experimental.

    notes: str
        Anything else a user should know before choosing it (for example,
        why it is broken).

    example: str, optional
        The path of an example script, relative to the repository root.

    docs_page: str, optional
        The path of a hand-written docs page, relative to ``docs/source``
        and without the ``.rst`` suffix.

    image: str, optional
        The path of an image or GIF of the production, relative to the
        repository root.

    starter: str, optional
        The file name of a starter script in
        ``brom_drake.productions.starters`` (e.g., ``"shelf_planning1.py"``):
        a short, headless script that runs as written with a built-in
        algorithm, for a first run before the user plugs in their own.
        Unlike :attr:`example`, it is installed with the package; read it
        with :meth:`starter_text`.
    """

    production_class: Type[BaseProduction]
    task: ProductionTask
    summary: str
    user_provides: str
    arms: Tuple[ArmChoice, ...] = ()
    hardware: str = ""
    status: ProductionStatus = ProductionStatus.kExperimental
    notes: str = ""
    example: Optional[str] = None
    docs_page: Optional[str] = None
    image: Optional[str] = None
    starter: Optional[str] = None

    # ------------------------------------------------------------------
    # Facts read from the production class
    # ------------------------------------------------------------------

    @property
    def id(self) -> ProductionID:
        """The production's ``ProductionID``."""
        return _class_level_property(self.production_class, "id")

    @property
    def name(self) -> str:
        """The production's class name (e.g., ``"ShelfPlanning1"``)."""
        return self.production_class.__name__

    @property
    def import_path(self) -> str:
        """Where to import the class from (e.g., ``"brom_drake.all"``)."""
        return "brom_drake.all"

    @property
    def roles(self) -> List[Role]:
        """The roles the user fills (the production's ``suggested_roles``)."""
        return list(_class_level_property(self.production_class, "suggested_roles"))

    @property
    def role_names(self) -> List[str]:
        """The names of :attr:`roles`."""
        return [role.name for role in self.roles]

    @property
    def role_parameters(self) -> Dict[str, str]:
        """
        The ``easy_cast_and_build`` parameters that take a performer, mapped to
        the name of the role each one fills (the production's
        ``role_parameters``). Empty for productions whose performers are not
        passed in.

        .. versionadded:: 1.3.3
        """
        declared = _class_level_property(self.production_class, "role_parameters")
        return {parameter: role.name for parameter, role in declared.items()}

    @property
    def arm_names(self) -> List[str]:
        """
        The IDs of the arms the production can be built with: those of ``arms``,
        or, for a production whose arms are not in ``ArmChoice``, the choices of
        its scenario's ``arm`` field.

        .. versionadded:: 1.3.7
        """
        if self.arms or self.scenario_class is None:
            return [arm.value for arm in self.arms]
        for field in self.scenario_schema()["fields"]:
            if field["name"] == "arm":
                return list(field.get("choices", []))
        return []

    def accepted_arguments(self) -> List[str]:
        """The keyword arguments of the production's constructor."""
        return self.production_class.accepted_arguments()

    @property
    def scenario_class(self) -> Optional[Type[BaseScenario]]:
        """
        The production's ``Scenario`` class, or None if it declares no
        scenario fields.
        """
        scenario_cls = getattr(self.production_class, "Scenario", None)
        if scenario_cls is None or scenario_cls is BaseScenario:
            return None
        if not scenario_cls.param_fields():
            return None
        return scenario_cls

    def scenario_schema(self) -> Optional[Dict[str, Any]]:
        """
        The production's ``Scenario.schema()`` (the initial conditions a
        caller may change), or None if it declares none.
        """
        scenario_cls = self.scenario_class
        return None if scenario_cls is None else scenario_cls.schema()

    # ------------------------------------------------------------------
    # Links
    # ------------------------------------------------------------------

    @property
    def example_url(self) -> Optional[str]:
        """A link to :attr:`example` on GitHub, or None."""
        if self.example is None:
            return None
        return f"{REPOSITORY_URL}/blob/main/{self.example}"

    @property
    def docs_url(self) -> Optional[str]:
        """A link to :attr:`docs_page` on the docs site, or None."""
        if self.docs_page is None:
            return None
        return f"{DOCS_URL}/{self.docs_page}.html"

    @property
    def starter_module(self) -> Optional[str]:
        """
        The starter's module (e.g.,
        ``"brom_drake.productions.starters.shelf_planning1"``), which
        ``python -m`` runs, or None.
        """
        if self.starter is None:
            return None
        return f"{STARTERS_PACKAGE}.{self.starter.removesuffix('.py')}"

    @property
    def starter_url(self) -> Optional[str]:
        """A link to :attr:`starter` on GitHub, or None."""
        if self.starter is None:
            return None
        return f"{REPOSITORY_URL}/blob/main/{_STARTERS_DIR}/{self.starter}"

    def starter_text(self) -> Optional[str]:
        """
        *Description*

        The text of the production's starter script, read from the installed
        package, or None if it has no starter.
        """
        if self.starter is None:
            return None
        return (
            impresources.files(STARTERS_PACKAGE)
            .joinpath(self.starter)
            .read_text(encoding="utf-8")
        )

    # ------------------------------------------------------------------
    # Searching and export
    # ------------------------------------------------------------------

    def supports_arm(self, arm: Union[ArmChoice, str]) -> bool:
        """Whether the production can be built with ``arm``."""
        name = arm.value if isinstance(arm, ArmChoice) else arm
        return name in self.arm_names or _arm_name(arm) in self.arm_names

    def to_dict(self, include_scenario: bool = True) -> Dict[str, Any]:
        """
        *Description*

        The entry as JSON-serializable data, for the ``--json`` output of
        the ``brom productions`` command and for tools such as Saphira.
        ``schema_version`` is :data:`CATALOG_SCHEMA_VERSION`, so readers can
        tell when the shape of this data changes.

        *Parameters*

        include_scenario: bool, optional
            Whether to include ``scenario`` (the ``Scenario.schema()``).
            Default is True.
        """
        out = {
            "schema_version": CATALOG_SCHEMA_VERSION,
            "id": self.id.value,
            "name": self.name,
            "import_path": self.import_path,
            "task": self.task.value,
            "summary": self.summary,
            "user_provides": self.user_provides,
            "roles": self.role_names,
            "role_parameters": self.role_parameters,
            "arms": self.arm_names,
            "hardware": self.hardware,
            "status": self.status.value,
            "notes": self.notes,
            "accepted_arguments": self.accepted_arguments(),
            "example": self.example,
            "example_url": self.example_url,
            "docs_page": self.docs_page,
            "docs_url": self.docs_url,
            "image": self.image,
            "starter": self.starter,
            "starter_module": self.starter_module,
            "starter_url": self.starter_url,
        }
        if include_scenario:
            out["scenario"] = self.scenario_schema()
        return out


# ----------------------------------------------------------------------
# The catalog
# ----------------------------------------------------------------------

_PLANNER_SIGNATURE = (
    "A motion planning function: (q_start, q_goal, is_colliding) -> plan, "
    "passed to easy_cast_and_build()."
)

_KINOVA_GEN3 = (ArmChoice.kKinovaGen3_7dof, ArmChoice.kKinovaGen3_6dof)

_EXAMPLES = "examples/productions"

#: The catalog's entries, keyed by ID. Read it with the functions below.
_REGISTRY: Dict[ProductionID, ProductionInfo] = {}


def register_production(info: ProductionInfo, replace: bool = False) -> None:
    """
    *Description*

    Add a production to the catalog.

    *Parameters*

    info: ProductionInfo
        The production's entry.

    replace: bool, optional
        Whether to replace an existing entry with the same ID.
        Default is False, which raises ``ValueError`` instead.
    """
    production_id = info.id
    if production_id == ProductionID.kNotDefined:
        raise ValueError(
            f"{info.name} has no ProductionID (its id is ProductionID.kNotDefined), "
            "so it cannot be added to the catalog."
        )
    if production_id in _REGISTRY and not replace:
        raise ValueError(
            f"The catalog already has an entry for {production_id.value} "
            f"({_REGISTRY[production_id].name}); pass replace=True to replace it."
        )
    _REGISTRY[production_id] = info


for _info in (
    ProductionInfo(
        production_class=ShowMeThisModel,
        task=ProductionTask.kDebugging,
        status=ProductionStatus.kStable,
        summary=(
            "Load a URDF or SDF model and look at it (and its collision "
            "geometry) in Meshcat, optionally at given joint positions."
        ),
        user_provides="The path to a model file.",
        hardware="Any model you provide.",
        example=f"{_EXAMPLES}/helpful_for_debugging/show_me_this_model/suggested_use1/show.py",
        docs_page="features/productions/debug/show_me_this_model",
        image="promo/productions/debug/show_me_this_model/show_me1.png",
    ),
    ProductionInfo(
        production_class=ShowMeThisStaticGrasp,
        task=ProductionTask.kDebugging,
        status=ProductionStatus.kStable,
        summary=(
            "Show a gripper holding an object at a grasp pose you give, to "
            "check the pose before simulating a grasp."
        ),
        user_provides="Paths to an object model and a gripper model, and the grasp pose.",
        hardware="Any gripper model you provide (no arm).",
        example=f"{_EXAMPLES}/helpful_for_debugging/grasping/demonstrate_static_grasp/suggested_use1/demonstrate.py",
        docs_page="features/productions/debug/show_me_this_static_grasp",
        image="promo/productions/debug/grasping/show_me_this_static_grasp/static1.png",
    ),
    ProductionInfo(
        production_class=AttemptGraspWithStaticWrist,
        task=ProductionTask.kGrasping,
        status=ProductionStatus.kStable,
        summary=(
            "Weld a gripper at a grasp pose, close it, drop the floor away and "
            "see whether it holds the object."
        ),
        user_provides="An object model, the grasp pose and the gripper command.",
        hardware="Robotiq 2F-85 gripper (no arm).",
        example=f"{_EXAMPLES}/helpful_for_debugging/grasping/attempt_grasp/with_static_wrist/suggested_use1/attempt.py",
        image="promo/productions/debug/grasping/attempt_grasp/Attempt_Grasp_Production_Ad_1.gif",
    ),
    ProductionInfo(
        production_class=AttemptGraspWithPuppeteerWrist,
        task=ProductionTask.kGrasping,
        status=ProductionStatus.kStable,
        summary=(
            "Move a free-floating gripper along an approach you give, close it "
            "and see whether it picks up the object."
        ),
        user_provides=(
            "An object model, the grasp pose, the gripper command and "
            "(optionally) a script of approach phases."
        ),
        hardware="Robotiq 2F-85 gripper on a puppeteered wrist (no arm).",
        example=f"{_EXAMPLES}/helpful_for_debugging/grasping/attempt_grasp/with_puppeteer_wrist/suggested_use1/attempt.py",
        image="promo/productions/debug/grasping/attempt_grasp/Attempt_Grasp_Production_Ad_1.gif",
    ),
    ProductionInfo(
        production_class=GraspSelection1,
        task=ProductionTask.kGrasping,
        summary=(
            "Run a grasp selection algorithm on an object and attempt the grasp "
            "it picks with a puppeteered gripper."
        ),
        user_provides="An object description and a grasp selection algorithm.",
        hardware="Robotiq 2F-85 gripper on a puppeteered wrist (no arm).",
        status=ProductionStatus.kExperimental,
        notes="The starting point for grasp selection productions; its API may change.",
        example=f"{_EXAMPLES}/grasping/grasp_selection1/suggested_use1/select_and_attempt.py",
        starter="grasp_selection1.py",
    ),
    ProductionInfo(
        production_class=ChemLab1,
        task=ProductionTask.kKinematicMotionPlanning,
        status=ProductionStatus.kStable,
        summary=(
            "Plan the arm's motion around a chemistry lab bench with a beaker, "
            "then play the plan back kinematically."
        ),
        user_provides=_PLANNER_SIGNATURE,
        arms=(ArmChoice.kUR10e,),
        hardware="UR10e with a Robotiq 2F-85 gripper.",
        example=f"{_EXAMPLES}/motion_planning/offline/chem_lab1/example.py",
        starter="chem_lab1.py",
        docs_page="features/productions/kinematic_motion_planning",
        image="promo/productions/motion_planning/kinematic/Chem-Lab-Demo.gif",
    ),
    ProductionInfo(
        production_class=ShelfPlanning1,
        task=ProductionTask.kKinematicMotionPlanning,
        status=ProductionStatus.kStable,
        summary=(
            "Plan the arm's motion into and out of a shelf, then play the plan "
            "back kinematically."
        ),
        user_provides=_PLANNER_SIGNATURE,
        arms=(ArmChoice.kUR10e,),
        hardware="UR10e with a Robotiq 2F-85 gripper.",
        example=f"{_EXAMPLES}/motion_planning/offline/shelf/shelf1.py",
        starter="shelf_planning1.py",
        docs_page="features/productions/kinematic_motion_planning",
        image="promo/recording_videos/shelf-grid.gif",
    ),
    ProductionInfo(
        production_class=ChemLab2,
        task=ProductionTask.kDynamicMotionPlanning,
        status=ProductionStatus.kStable,
        summary=(
            "Plan the arm's motion in the chemistry lab, then track the plan "
            "with the arm's full dynamics and controller."
        ),
        user_provides=_PLANNER_SIGNATURE,
        arms=(ArmChoice.kUR10e,),
        hardware="UR10e with a Robotiq 2F-85 gripper.",
        example=f"{_EXAMPLES}/motion_planning/offline/chem_lab2/suggested_use1/example.py",
        starter="chem_lab2.py",
    ),
    ProductionInfo(
        production_class=CornellTech1,
        task=ProductionTask.kDynamicMotionPlanning,
        status=ProductionStatus.kStable,
        summary=(
            "Plan the motion of a Kinova Gen3 on a robot cart next to a desk "
            "(modeled on the Cornell Tech workcell), with full dynamics."
        ),
        user_provides=_PLANNER_SIGNATURE,
        arms=_KINOVA_GEN3,
        hardware="Kinova Gen3 (7 or 6 DoF, via arm_variant) with a Robotiq 2F-85 gripper.",
        example=f"{_EXAMPLES}/motion_planning/offline/cornell_tech1/suggested_use1/example.py",
        starter="cornell_tech1.py",
    ),
    ProductionInfo(
        production_class=ChemLab3,
        task=ProductionTask.kPickAndPlace,
        summary="Pick up the beaker in the chemistry lab and place it elsewhere.",
        user_provides=_PLANNER_SIGNATURE,
        arms=(ArmChoice.kUR10e,),
        hardware="UR10e with a Robotiq 2F-85 gripper.",
        status=ProductionStatus.kBroken,
        notes="Not functional right now because of issues with the Chem Lab environment model.",
    ),
    ProductionInfo(
        production_class=WarehouseLogistics1,
        task=ProductionTask.kPickAndPlace,
        summary=(
            "A warehouse cell (conveyor, tote, shelf rack) for pick and place, "
            "with the arm chosen when the production is built."
        ),
        user_provides=(
            "The arm to use (arm=..., or the scenario's arm field), a grasp "
            "selection algorithm and a motion planning algorithm "
            "(easy_cast_and_build)."
        ),
        arms=(ArmChoice.kUR10e,) + _KINOVA_GEN3,
        hardware="Any pedestal arm in ArmChoice (PEDESTAL_ARMS), on the same pedestal.",
        status=ProductionStatus.kExperimental,
        starter="warehouse_logistics1.py",
        notes=(
            "Plans and runs the whole task (grasp, carry, place) and reports "
            "placement_success; tested with a top-down grasp of the sugar box. "
            "Scenario fields set the arm, pedestal, object and placement region, "
            "and are checked against each other (e.g., reach and joint count)."
        ),
    ),
    ProductionInfo(
        production_class=HumanoidTabletop1,
        task=ProductionTask.kPickAndPlace,
        summary=(
            "A Unitree G1 humanoid standing at a table picks up a soup can with "
            "its right hand and puts it down elsewhere on the table."
        ),
        user_provides=(
            "A grasp selection algorithm and a motion planning algorithm "
            "(easy_cast_and_build)."
        ),
        arms=(ArmChoice.kUnitreeG1RightArm,),
        hardware=(
            "Unitree G1 (29 joints) with Dex1-1 grippers: the pelvis is held in "
            "place and only the right arm's 7 joints move."
        ),
        status=ProductionStatus.kExperimental,
        starter="humanoid_tabletop1.py",
        notes=(
            "Plans and runs the whole task (grasp, carry, place) and reports "
            "placement_success and metrics(); tested with a top-down grasp of the "
            "YCB tomato soup can. The legs, waist and left arm are locked by a "
            "joint profile, so whole-body motion is not simulated yet."
        ),
    ),
    ProductionInfo(
        production_class=HumanoidToteSort1,
        task=ProductionTask.kPickAndPlace,
        summary=(
            "A Unitree G1 humanoid at a work cart in a warehouse moves a part "
            "from one tote to another with its right hand."
        ),
        user_provides=(
            "A grasp selection algorithm and a motion planning algorithm "
            "(easy_cast_and_build)."
        ),
        arms=(ArmChoice.kUnitreeG1RightArm,),
        hardware=(
            "Unitree G1 (29 joints) with Dex1-1 grippers: the pelvis is held in "
            "place and only the right arm's 7 joints move."
        ),
        status=ProductionStatus.kExperimental,
        starter="humanoid_tote_sort1.py",
        notes=(
            "HumanoidTabletop1's robot and task with totes in place of the "
            "table and generic parts in place of the soup can, dressed as a "
            "warehouse for videos (visual only). Moves one part per run; "
            "sorting several parts is not built yet."
        ),
    ),
    ProductionInfo(
        production_class=CircleCalibration1,
        task=ProductionTask.kTrajectoryTracking,
        status=ProductionStatus.kStable,
        summary=(
            "Follow a circle, for as many laps as you like. Measures how far the "
            "arm's wrist strays from it."
        ),
        user_provides="A tracking controller, which drives the arm's joints.",
        hardware=(
            "Trossen WidowX AI (built-in gripper locked closed) or UFACTORY 850 "
            "(bare flange), via arm, on a table top."
        ),
        starter="circle_calibration1.py",
        docs_page="features/productions/trajectory_tracking",
        image="promo/productions/tracking/circle_calibration1.gif",
        notes=(
            "Reports the peak and RMS wrist error and the execution metrics "
            "(metrics()). Pass your tracker to easy_cast_and_build (a performer of the "
            "JointTrajectoryTracker role; InverseDynamicsTracker if you pass none). The "
            "UF850's joints have friction (on Drake 1.60 or later), "
            "so its errors are larger, and Settling Time is then the length of the "
            "run unless the tracker makes up for it. Its friction and motor inertia "
            "are not measured values. PositionCommandTracker needs the UF850: its "
            "default servo is unstable on the WidowX AI."
        ),
    ),
    ProductionInfo(
        production_class=CornerTracking1,
        task=ProductionTask.kTrajectoryTracking,
        status=ProductionStatus.kStable,
        summary=(
            "Follow a path with tight corners at process speed, then hold still. "
            "Measures path error, corner overshoot and leftover motion."
        ),
        user_provides=(
            "A tracking controller, or position commands for the arm to follow."
        ),
        hardware="UFACTORY 850 (bare flange) on a table top, torque input.",
        starter="corner_tracking1.py",
        docs_page="features/productions/trajectory_tracking",
        image="promo/productions/tracking/corner_tracking1.gif",
        notes=(
            "Reports the contour and tracking errors, the overshoot in the corners, "
            "the residual motion after the stop, and the execution metrics "
            "(metrics()). Pass your tracker to easy_cast_and_build (a performer of the "
            "JointTrajectoryTracker role; InverseDynamicsTracker if you pass none). "
            "payload_mass adds a payload that the tracker is not told about. Joint "
            "friction needs Drake 1.60 or later. The arm's "
            "friction and motor inertia are not measured values, so compare trackers "
            "with it rather than reading its errors as a real UF850's. The servo "
            "settings matter only to a tracker with a servo, whose default gains are "
            "refused at a time step of 4 ms."
        ),
    ),
    ProductionInfo(
        production_class=CornellTech2,
        task=ProductionTask.kDynamicMotionPlanning,
        summary=(
            "CornellTech1's workcell with an obstacle; an online motion planner "
            "and a joint trajectory tracker drive the Kinova Gen3 together."
        ),
        user_provides=(
            "A performer of OnlineMotionPlanner and/or of JointTrajectoryTracker "
            "(easy_cast_and_build(planner, tracker)); by default RRT-Connect "
            "through OfflinePlannerAdapter, and InverseDynamicsTracker."
        ),
        arms=_KINOVA_GEN3,
        hardware="Kinova Gen3 (7 or 6 DoF, via arm_variant) with a Robotiq 2F-85 gripper, torque input.",
        status=ProductionStatus.kExperimental,
        starter="cornell_tech2.py",
        notes=(
            "Reports planning and execution metrics and the final joint error "
            "(metrics(final_context)). Built for testing ARMOUR's planner and "
            "tracker together; the ideal tracker tests a planner alone."
        ),
    ),
):
    register_production(_info)


# ----------------------------------------------------------------------
# Lookups
# ----------------------------------------------------------------------


def all_productions() -> List[ProductionInfo]:
    """
    *Description*

    Every production in the catalog, in the order they were registered.
    """
    return list(_REGISTRY.values())


def get_production_info(
    production: Union[ProductionID, str, Type[BaseProduction]],
) -> ProductionInfo:
    """
    *Description*

    Look up one production's entry.

    *Parameters*

    production: ProductionID, str or production class
        A ``ProductionID``, a production class, or a string that is either
        an ID value (e.g., ``"ChemLab-Planning1"``) or a class name (e.g.,
        ``"ChemLab1"``). Strings are matched without regard to case.

    *Raises*

    KeyError
        If no production matches, with the names that do exist.
    """
    if isinstance(production, ProductionID):
        if production in _REGISTRY:
            return _REGISTRY[production]
    elif isinstance(production, type):
        for info in _REGISTRY.values():
            if info.production_class is production:
                return info
    else:
        wanted = str(production).strip().lower()
        for info in _REGISTRY.values():
            if wanted in (info.id.value.lower(), info.name.lower()):
                return info

    known = ", ".join(info.name for info in _REGISTRY.values())
    raise KeyError(f"No production named {production!r}. Known productions: {known}.")


def _as_enum(enum_cls, value):
    if value is None or isinstance(value, enum_cls):
        return value
    try:
        return enum_cls(value)
    except ValueError:
        options = ", ".join(member.value for member in enum_cls)
        raise ValueError(
            f"{value!r} is not a valid {enum_cls.__name__}; choose one of: {options}."
        ) from None


def arm_names() -> List[str]:
    """
    *Description*

    The IDs of every arm that some production in the catalog can be built with.

    .. versionadded:: 1.3.7
    """
    names = [arm.value for arm in ArmChoice]
    for info in all_productions():
        names += [name for name in info.arm_names if name not in names]
    return names


def _arm_name(arm: Union[ArmChoice, str]) -> str:
    name = arm.value if isinstance(arm, ArmChoice) else str(arm)
    if name not in arm_names():
        raise ValueError(
            f"{name!r} is not a known arm; choose one of: {', '.join(arm_names())}."
        )
    return name


def _role_name(role: Union[Role, str]) -> str:
    return role.name if isinstance(role, Role) else str(role)


def list_productions(
    task: Optional[Union[ProductionTask, str]] = None,
    arm: Optional[Union[ArmChoice, str]] = None,
    role: Optional[Union[Role, str]] = None,
    status: Optional[Union[ProductionStatus, str, Iterable]] = None,
    include_broken: bool = True,
) -> List[ProductionInfo]:
    """
    *Description*

    The productions that match every filter given.

    *Parameters*

    task: ProductionTask or str, optional
        Only productions that test this task (e.g., ``"dynamic_motion_planning"``).

    arm: ArmChoice or str, optional
        Only productions that can be built with this arm (e.g., ``"ur10e"``).

    role: Role or str, optional
        Only productions that have this role to fill (a ``Role`` or its
        name, e.g., ``"OfflineMotionPlanner"``).

    status: ProductionStatus, str, or a list of them, optional
        Only productions with one of these statuses.

    include_broken: bool, optional
        Whether to include productions whose status is ``broken``.
        Default is True. Ignored when ``status`` is given.

    *Returns*

    productions: List[ProductionInfo]
        The matching entries, in catalog order.
    """
    task = _as_enum(ProductionTask, task)
    arm = None if arm is None else _arm_name(arm)

    if status is None:
        statuses = None
    elif isinstance(status, (str, ProductionStatus)):
        statuses = {_as_enum(ProductionStatus, status)}
    else:
        statuses = {_as_enum(ProductionStatus, s) for s in status}

    out = []
    for info in _REGISTRY.values():
        if task is not None and info.task != task:
            continue
        if arm is not None and arm not in info.arm_names:
            continue
        if role is not None and _role_name(role) not in info.role_names:
            continue
        if statuses is not None:
            if info.status not in statuses:
                continue
        elif not include_broken and info.status == ProductionStatus.kBroken:
            continue
        out.append(info)
    return out


def describe_production(
    production: Union[ProductionID, str, Type[BaseProduction]],
) -> str:
    """
    *Description*

    A plain-text description of one production: what it tests, what you
    plug in, its arms, status, constructor arguments, scenario fields, and
    links to its example, starter and docs. This is what
    ``brom productions describe NAME`` prints.
    """
    info = get_production_info(production)
    lines = [
        f"{info.name} ({info.id.value})",
        "=" * len(f"{info.name} ({info.id.value})"),
        info.summary,
        "",
        f"Task:          {info.task.value}",
        f"Status:        {info.status.value}",
        f"Arms:          {', '.join(info.arm_names) or '(none)'}",
        f"Hardware:      {info.hardware or '-'}",
        f"You provide:   {info.user_provides}",
        f"Roles to fill: {', '.join(info.role_names) or '(none)'}",
    ]
    if info.role_parameters:
        lines.append(
            "Role arguments: "
            + ", ".join(f"{p} ({r})" for p, r in info.role_parameters.items())
        )
    lines += [
        f"Import:        from {info.import_path} import {info.name}",
    ]
    if info.notes:
        lines.append(f"Notes:         {info.notes}")

    lines += ["", "Constructor arguments:"]
    lines += [f"  - {arg}" for arg in info.accepted_arguments()] or ["  (none)"]

    schema = info.scenario_schema()
    lines += ["", "Scenario fields (initial conditions you can change):"]
    if schema is None:
        lines.append("  (none declared)")
    else:
        for entry in schema["fields"]:
            lines.append(f"  - {entry['name']} [{describe_scenario_field(entry)}]")
            if entry.get("description"):
                lines.append(f"      {entry['description']}")
        for group in schema["mutually_exclusive"]:
            lines.append(f"  At most one of: {', '.join(group)}")

    lines += ["", "Example: " + (info.example_url or "(none yet)")]
    if info.starter is not None:
        lines.append(f"Starter: python -m {info.starter_module}  ({info.starter_url})")
    lines.append("Docs:    " + (info.docs_url or "(none yet)"))
    return "\n".join(lines)


def _fmt_number(x: Any) -> str:
    if isinstance(x, (int, float)):
        return f"{x:.4g}"
    if isinstance(x, (list, tuple)):
        return "(" + ", ".join(_fmt_number(v) for v in x) + ")"
    return str(x)


def describe_scenario_field(entry: Dict[str, Any]) -> str:
    """
    *Description*

    A short description of one field of a ``Scenario.schema()``: its type and
    allowed range (e.g., ``"float in [0.5, 1] m"``).
    """
    kind = entry["kind"]
    units = f" {entry['units']}" if entry.get("units") else ""
    if kind == "float":
        return f"float in [{_fmt_number(entry.get('min'))}, {_fmt_number(entry.get('max'))}]{units}"
    if kind == "vector":
        length = entry.get("length")
        size = f"{length} values" if length is not None else "values"
        return (
            f"vector of {size} in [{_fmt_number(entry.get('min'))}, "
            f"{_fmt_number(entry.get('max'))}]{units}"
        )
    if kind == "pose":
        return (
            f"pose, xyz in {_fmt_number(entry.get('xyz_min'))} to "
            f"{_fmt_number(entry.get('xyz_max'))} m"
        )
    if kind == "choice":
        return "one of: " + ", ".join(entry.get("choices", []))
    return kind
