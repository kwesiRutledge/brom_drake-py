"""
Description:
    The base class of the productions in which an arm's wrist follows a path while a
    performer of the JointTrajectoryTracker role drives it, such as CircleCalibration1.
"""

from dataclasses import dataclass
from typing import Callable, ClassVar, Dict, List, Mapping, Optional, Protocol, Tuple

import numpy as np
from pydrake.geometry import Box, Sphere
from pydrake.math import RigidTransform
from pydrake.multibody.plant import CoulombFriction, MultibodyPlant
from pydrake.systems.framework import (
    BasicVector,
    Context,
    Diagram,
    EventStatus,
    LeafSystem,
)

from brom_drake.control.arms.inverse_dynamics_tracker import InverseDynamicsTracker
from brom_drake.metrics import (
    ExecutionMonitor,
    robot_geometry_ids,
    robot_model_instances,
)
from brom_drake.productions.roles.role import Role
from brom_drake.productions.roles.tracking.joint_trajectory_tracker import (
    kJointTrajectoryTracker,
)
from brom_drake.productions.types.base.base import BaseProduction
from brom_drake.productions.types.base.scenario import (
    ChoiceParam,
    FloatParam,
    Scenario as BaseScenario,
    SuggestedSetting,
    VectorParam,
    param,
    time_step_param,
)
from brom_drake.productions.types.tracking.path_reference import PathReference
from brom_drake.stations.classical.classical_arm_station import ClassicalArmStation
from brom_drake.systems.video.camera_spec import CameraSpec
from brom_drake.watchers.diagram_watcher import DiagramWatcherOptions

#: The table top the arm stands on: its size (m) and color
TABLE_SIZE = (0.9, 0.8, 0.04)
TABLE_COLOR = [0.78, 0.74, 0.68, 1.0]

#: The planes a path can lie in, by ID. "horizontal": parallel to the table, with the
#: tool pointing down. "vertical": upright, facing the arm, with the tool pointing forward.
PATH_PLANES = ("horizontal", "vertical")

#: The IDs of the arms that productions of this type use. Each production lists its own.
ARM_IDS = ("trossen_widowx_ai", "ufactory_uf850")

#: Wrist errors at or below this count as settled (m), for the "Settling Time" metric
SETTLING_TOLERANCE = 1e-3


def wrist_error_metric_definitions(prefix: str) -> Dict[str, Dict[str, str]]:
    """
    *Description*

    How to compare the metrics of
    :py:meth:`WristPathTrackingProduction.wrist_error_metrics`, in Saphira's
    SAPHIRA_METRICS format.
    """
    return {
        f"{prefix}: Peak Wrist Error": {"better": "lower", "unit": "m"},
        f"{prefix}: RMS Wrist Error": {"better": "lower", "unit": "m"},
        f"{prefix}: Settling Time": {"better": "lower", "unit": "s"},
        f"{prefix}: Steady-State Wrist Error": {"better": "lower", "unit": "m"},
    }


class PathArm(Protocol):
    """
    *Description*

    What :py:class:`WristPathTrackingProduction` needs to know about an arm.
    ``CircleArm`` has these attributes, among others.
    """

    #: The arm's name, for reports
    name: str
    #: ``make_station(time_step, meshcat_port_number)`` returns the arm's station, not
    #: finalized, with its torque input
    make_station: Callable[[float, Optional[int]], ClassicalArmStation]
    #: The plant time step (s) suggested for this arm
    time_step: float
    #: The frame whose origin follows the path
    wrist_frame_name: str
    #: Where the "angled" default camera sits, in the base frame (m)
    camera_position: Tuple[float, float, float]
    #: What it looks at (m); None for a point between the base and the path
    camera_target: Optional[Tuple[float, float, float]]


class WristErrorMonitor(LeafSystem):
    """
    *Description*

    Every ``period`` seconds, measures how far the wrist is from where the
    reference puts it: the distance between the wrist's position at the measured
    joint positions and at the desired ones (forward kinematics on ``plant``).

    Records, one entry per look: ``times`` (s), ``errors`` (m), and
    ``measured_positions`` and ``desired_positions``, the two wrist positions in the
    world frame (m).
    """

    def __init__(self, plant: MultibodyPlant, wrist_frame_name: str, period=0.01):
        LeafSystem.__init__(self)
        self.plant = plant
        self.context = plant.CreateDefaultContext()
        self.wrist = plant.GetFrameByName(wrist_frame_name)
        n = plant.num_positions()
        self.measured_port = self.DeclareVectorInputPort(
            "measured_position", BasicVector(n)
        )
        self.desired_port = self.DeclareVectorInputPort(
            "desired_position", BasicVector(n)
        )
        self.times: List[float] = []
        self.errors: List[float] = []
        self.measured_positions: List[np.ndarray] = []
        self.desired_positions: List[np.ndarray] = []
        self.DeclareInitializationPublishEvent(self._reset)
        self.DeclarePeriodicPublishEvent(period, 0.0, self._look)

    def _wrist_position(self, q: np.ndarray) -> np.ndarray:
        self.plant.SetPositions(self.context, q)
        return self.plant.CalcPointsPositions(
            self.context, self.wrist, np.zeros(3), self.plant.world_frame()
        ).ravel()

    def _reset(self, context: Context) -> EventStatus:
        self.times, self.errors = [], []
        self.measured_positions, self.desired_positions = [], []
        return EventStatus.Succeeded()

    def _look(self, context: Context) -> EventStatus:
        measured = self._wrist_position(self.measured_port.Eval(context))
        desired = self._wrist_position(self.desired_port.Eval(context))
        self.times.append(context.get_time())
        self.errors.append(float(np.linalg.norm(measured - desired)))
        self.measured_positions.append(measured)
        self.desired_positions.append(desired)
        return EventStatus.Succeeded()


class WristPathTrackingProduction(BaseProduction):
    """
    *Description*

    The base class of the productions in which an arm on a table top moves its wrist
    along a path, from rest to rest, while a performer of the
    ``JointTrajectoryTracker`` role drives it through the station's torque input.

    It builds the scene, refuses paths the arm cannot follow, chooses where the arm
    starts, feeds the path to the tracker and measures the wrist error.

    *Parameters*

    Every production of this type has these. A subclass passes them on
    (``super().__init__(**kwargs)``) and adds what describes its own path.

    arm: str, optional
        Which arm, by its ID in the production's ``arms``. By default, ``default_arm``.
    path_plane: str, optional
        "vertical" (upright, facing the arm, tool pointing forward; the default) or
        "horizontal" (parallel to the table, tool pointing down).
    start_configuration: list of floats, optional
        The arm's joint positions at the start (rad; one per joint). By default (None),
        the path's first point, so the arm starts on the path.
    start_offset: float, optional
        Instead of ``start_configuration``: start every joint this far (rad) from the
        path's first point, clipped to the joint limits, so that the tracker starts
        with an error to close. By default 0.
    time_step: float, optional
        The station's time step, by default 0.001 s.
    meshcat_port_number: int, optional
        The Meshcat port, by default 7001. None disables Meshcat.

    *Subclassing*

    A subclass describes its path, then calls :py:meth:`set_up` at the end of its
    constructor. It provides:

    - ``arms`` and ``default_arm``: the arms it supports, by ID, and which one it uses
      by default. Its ``Scenario`` narrows the ``arm`` field to them. (A subclass of a
      production whose constructor names ``arm`` changes that default as well.)
    - ``path_noun``: what to call the path in messages (e.g., "circle").
    - :py:meth:`path_marks`: points to draw along the path.
    - ``path_center``: about the middle of the path, for the cameras.
    - :py:meth:`make_reference`: the path in the arm's joints, and its timing.
    - :py:meth:`describe_place`: a parameter of the path, in words.
    - ``path_advice`` and :py:meth:`speed_advice`: what to change when the arm cannot
      follow the path.
    - ``id``, a ``Scenario`` (a subclass of this class's, which has the shared
      parameters' fields) and ``metrics()``, as for any production;
      :py:meth:`wrist_error_metrics` gives the metrics common to every path.
    """

    role_parameters = {"tracker": kJointTrajectoryTracker}

    #: The arms the production supports, by ID
    arms: ClassVar[Mapping[str, PathArm]] = {}

    #: The ID of the arm it uses by default
    default_arm: ClassVar[str] = ""

    #: What to call the path in messages and in the names of the scene's geometries
    path_noun: str = "path"

    #: How long to keep simulating after the motion ends, with the arm told to hold the
    #: path's end (s). A subclass with a dwell sets it to the dwell's length. The
    #: whole run counts towards the peak and RMS wrist error and the settling time, so
    #: compare those only between runs with the same settle_time.
    settle_time: float = 0.5

    #: How often to record the wrist error (s)
    monitor_period: float = 0.01

    #: What to change when the arm cannot reach some of the path, or touches something
    path_advice: str = "Move or shrink the path."

    @dataclass
    class Scenario(BaseScenario):
        """
        *Description*

        The parameters that every production of this type shares.
        """

        arm: str = param(
            ChoiceParam({arm_id: arm_id for arm_id in ARM_IDS}),
            description="Which arm follows the path.",
            subject="robot",
        )
        path_plane: str = param(
            ChoiceParam({plane: plane for plane in PATH_PLANES}),
            "vertical",
            description=(
                "horizontal: parallel to the table, tool pointing down. vertical: "
                "facing the arm, tool pointing forward."
            ),
            subject="robot",
        )
        start_configuration: list = param(
            # (The constructor checks how many joints the arm has)
            VectorParam(None, -2.0 * np.pi, 2.0 * np.pi, "rad"),
            description=(
                "Joint positions of the arm at the start. None starts on the path's "
                "first point (or start_offset from it)."
            ),
            subject="robot",
        )
        start_offset: float = param(
            FloatParam(0.0, 0.5, "rad"),
            0.0,
            description=(
                "How far every joint starts from the path's first point, clipped to "
                "the joint limits, so the tracker starts with an error to close. Not "
                "with start_configuration."
            ),
            subject="robot",
        )
        time_step: float = time_step_param()

        @classmethod
        def check_fields_together(cls, values, problems) -> None:
            """
            *Description*

            Checks that at most one of the two ways to choose the start is used.
            """
            if values["start_configuration"] is not None and values["start_offset"]:
                problems.append("give start_configuration or start_offset, not both")

    @classmethod
    def suggested_simulation_settings(cls, scenario=None):
        """
        *Description*

        The time step for one case: the suggested step of the arm it simulates (see
        each entry of ``arms``).
        """
        cls._check_arms()
        arm_id = (scenario or {}).get("arm") or cls.default_arm
        arm = cls.arms.get(arm_id) or cls.arms[cls.default_arm]
        return {
            "time_step": SuggestedSetting(arm.time_step, f"suggested for {arm.name}")
        }

    def __init__(
        self,
        arm: Optional[str] = None,
        path_plane: str = "vertical",
        start_configuration: Optional[np.ndarray] = None,
        start_offset: float = 0.0,
        time_step: float = 1e-3,
        meshcat_port_number: Optional[int] = 7001,
        **kwargs,
    ):
        super().__init__(**kwargs)
        self._check_arms()
        arm = self.default_arm if arm is None else arm
        if arm not in self.arms:
            raise ValueError(
                f'{type(self).__name__} has no arm "{arm}"; choose one of '
                f"{list(self.arms)}."
            )
        if path_plane not in PATH_PLANES:
            raise ValueError(
                f'Unknown path_plane "{path_plane}"; choose one of {list(PATH_PLANES)}.'
            )
        self.arm_id = arm
        self.arm_info = self.arms[arm]
        self.path_plane = str(getattr(path_plane, "value", path_plane))
        self._requested_start = (start_configuration, start_offset)
        self._time_step = time_step
        self._meshcat_port_number = meshcat_port_number

    @classmethod
    def _check_arms(cls):
        if cls.default_arm not in cls.arms:
            raise TypeError(
                f"{cls.__name__} must set arms, and default_arm to one of them."
            )

    def make_station(self) -> ClassicalArmStation:
        """The arm's station, not finalized, with its torque input."""
        return self.arm_info.make_station(self._time_step, self._meshcat_port_number)

    def path_marks(self) -> np.ndarray:
        """Points to draw along the path, in the arm's base frame (m; one per row)."""
        raise NotImplementedError(f"{type(self).__name__} must override path_marks().")

    @property
    def path_center(self) -> np.ndarray:
        """About the middle of the path, in the arm's base frame (m)."""
        return np.mean(self.path_marks(), axis=0)

    def make_reference(self) -> PathReference:
        """
        *Description*

        The path in the arm's joints and its timing. The station is finalized when
        this is called. Raise a ValueError if the arm cannot reach the path.
        """
        raise NotImplementedError(
            f"{type(self).__name__} must override make_reference()."
        )

    def describe_place(self, parameter: float) -> str:
        """The place on the path with this parameter, in words."""
        return f"at {parameter:.3g} along it"

    def speed_advice(self, ratio: float) -> str:
        """What to change when a joint would move at ``ratio`` times its limit."""
        slower = np.ceil(ratio * 1.001 * 100) / 100
        return f"Follow the {self.path_noun} at least {slower:.2f} times slower."

    def set_up(self, station: Optional[ClassicalArmStation] = None):
        """
        *Description*

        Builds the scene and the reference, and chooses where the arm starts.

        *Parameters*

        station: ClassicalArmStation, optional
            The station, if the subclass changed the one from :py:meth:`make_station`.
            It must not be finalized.

        *Raises*

        ValueError
            If the arm cannot follow the path or start there (see the checks below).
        """
        station = self.make_station() if station is None else station

        # The station, with the table top under the arm and the path drawn in
        self.station = station
        self.plant, self.scene_graph = station.plant, station.scene_graph
        self.arm = station.arm
        self.add_table_and_path_marks()
        station.Finalize()
        self.builder.AddSystem(station)

        # The joint trajectory along the path
        self.reference = self.builder.AddSystem(self.make_reference())
        self.reference.set_name(f"{self.path_noun}_reference")
        self.check_joint_limits()
        self.check_path_is_clear()

        # The arm starts at rest: on the path's first point, or away from it
        self.path_start = self.reference.evaluate(0.0)[0]
        self.start_configuration = self.choose_start(*self._requested_start)
        self.check_approach_is_clear()
        self.initial_condition_manager.add_initial_configuration(
            self.arm, self.start_configuration
        )

        self.execution_monitor: Optional[ExecutionMonitor] = None
        self.wrist_error_monitor: Optional[WristErrorMonitor] = None

    def choose_start(
        self, start_configuration: Optional[np.ndarray], start_offset: float
    ) -> np.ndarray:
        """
        *Description*

        The arm's joint positions at the start (see the class's parameters).
        """
        n = len(self.path_start)
        if start_configuration is not None:
            if start_offset:
                raise ValueError("Give start_configuration or start_offset, not both.")
            start = np.asarray(start_configuration, dtype=float)
            if start.shape != (n,):
                raise ValueError(
                    f"start_configuration needs {n} joint positions for the "
                    f"{self.arm_id}; received {start.shape[0] if start.ndim else 1}."
                )
            return start
        plant = self.station.controller_plant
        return np.clip(
            self.path_start + float(start_offset),
            plant.GetPositionLowerLimits(),
            plant.GetPositionUpperLimits(),
        )

    def first_contact(self, context: Context, q: np.ndarray):
        """
        *Description*

        With the arm at q, the names of two bodies (one of them the robot's)
        that overlap, or None if the robot touches nothing.
        """
        plant = self.plant
        plant.SetPositions(context, self.arm, q)
        query = plant.get_geometry_query_input_port().Eval(context)
        for pair in query.ComputeSignedDistancePairwiseClosestPoints(0.0):
            if pair.distance < 0.0 and (
                pair.id_A in self._robot_ids or pair.id_B in self._robot_ids
            ):
                return [
                    plant.GetBodyFromFrameId(query.inspector().GetFrameId(g)).name()
                    for g in (pair.id_A, pair.id_B)
                ]
        return None

    def check_approach_is_clear(self, samples: int = 50):
        """
        *Description*

        Checks the start, and the straight joint-space line from it to the
        path's first point, for contact. The tracker will not follow that line
        exactly, so this narrows the risk of a collision on the way in rather
        than ruling it out; the execution metrics report any that happens.

        *Raises*

        ValueError
            If the arm would touch something, naming the two bodies.
        """
        if np.allclose(self.start_configuration, self.path_start):
            return
        context = self.plant.GetMyMutableContextFromRoot(
            self.station.CreateDefaultContext()
        )
        for s in np.linspace(0.0, 1.0, samples):
            q = (1 - s) * self.start_configuration + s * self.path_start
            names = self.first_contact(context, q)
            if names is not None:
                where = "at the start" if s == 0 else f"{100 * s:.0f}% of the way in"
                raise ValueError(
                    f"The {self.arm_id} cannot start there: {names[0]} and "
                    f"{names[1]} would touch {where} to the {self.path_noun}. Choose "
                    "another start_configuration or a smaller start_offset."
                )

    def check_joint_limits(self, samples: int = 2001, position_tolerance: float = 1e-2):
        """
        *Description*

        Checks that the reference stays within the joints' position and speed limits
        from start to end. Drake does not enforce speed limits, so without this check
        the simulated arm would quietly exceed them.

        *Parameters*

        samples: int, optional
            How many times to check, evenly spaced over the motion.
        position_tolerance: float, optional
            How far past a position limit is still accepted (rad). Inverse kinematics
            keeps its own points inside the limits, but the spline through them can
            swing a few milliradians past, which the simulated arm follows without
            trouble. By default 0.01.

        *Raises*

        ValueError
            If a joint would pass a limit, naming the joint that passes it the most.
        """
        plant = self.station.controller_plant
        names = plant.GetPositionNames(self.station.controller_arm)
        times = np.linspace(0.0, self.reference.duration, samples)
        q, v, _ = (np.array(x) for x in zip(*map(self.reference.evaluate, times)))
        if not (np.all(np.isfinite(q)) and np.all(np.isfinite(v))):
            raise ValueError(
                f"The reference for this {self.path_noun} has joint positions or "
                "velocities that are not finite."
            )

        past = np.maximum(
            plant.GetPositionLowerLimits() - q, q - plant.GetPositionUpperLimits()
        )
        sample, joint = np.unravel_index(np.argmax(past), past.shape)
        if past[sample, joint] > position_tolerance:
            place = self.describe_place(self.reference.place(times[sample]))
            raise ValueError(
                f"The {self.arm_id} cannot follow this {self.path_noun}: "
                f"{names[joint]} would pass its position limit by "
                f"{past[sample, joint]:.3f} rad, {place}. {self.path_advice}"
            )

        limits = plant.GetVelocityUpperLimits()
        ratios = np.abs(v) / limits
        sample, joint = np.unravel_index(np.argmax(ratios), ratios.shape)
        if ratios[sample, joint] > 1.0:
            place = self.describe_place(self.reference.place(times[sample]))
            raise ValueError(
                f"The {self.arm_id} cannot follow this {self.path_noun}: "
                f"{names[joint]} would move at {abs(v[sample, joint]):.3g} rad/s, "
                f"above its limit of {limits[joint]:.3g}, {place}. "
                f"{self.speed_advice(ratios[sample, joint])}"
            )

    def check_path_is_clear(self, samples: int = 145):
        """
        *Description*

        Checks that, all along the path, the arm (with its gripper) stays clear of the
        table and of itself. Drake measures meshes by their convex hulls, so "clear"
        is a little conservative.

        *Raises*

        ValueError
            If the arm would touch something, naming the two bodies.
        """
        plant = self.plant
        context = plant.GetMyMutableContextFromRoot(self.station.CreateDefaultContext())
        joints = self.reference.joints_over_path
        for parameter in np.linspace(joints.start_time(), joints.end_time(), samples):
            names = self.first_contact(context, joints.value(parameter).ravel())
            if names is not None:
                raise ValueError(
                    f"The {self.arm_id} cannot follow this {self.path_noun}: "
                    f"{names[0]} and {names[1]} would touch, "
                    f"{self.describe_place(parameter)}. {self.path_advice}"
                )

    @property
    def _robot_ids(self):
        """The collision geometries of the arm and what is welded onto it."""
        if not hasattr(self, "_robot_ids_cache"):
            self._robot_ids_cache = robot_geometry_ids(
                self.plant, robot_model_instances(self.plant, self.arm)
            )
        return self._robot_ids_cache

    def add_table_and_path_marks(self):
        """
        *Description*

        Adds the table top the arm stands on (with collision geometry, so the
        clearance metrics include it) and small dots along the path (visual only),
        before the station is finalized.
        """
        world = self.plant.world_body()
        X_WorldBase = self.station.X_WorldBase
        X_BaseTable = RigidTransform([0.2, 0.0, -TABLE_SIZE[2] / 2])
        self.plant.RegisterCollisionGeometry(
            world,
            X_WorldBase @ X_BaseTable,
            Box(*TABLE_SIZE),
            f"{self.path_noun}_table",
            CoulombFriction(0.8, 0.6),
        )
        self.plant.RegisterVisualGeometry(
            world,
            X_WorldBase @ X_BaseTable,
            Box(*TABLE_SIZE),
            f"{self.path_noun}_table",
            TABLE_COLOR,
        )
        for k, point in enumerate(self.path_marks()):
            self.plant.RegisterVisualGeometry(
                world,
                X_WorldBase @ RigidTransform(point),
                Sphere(0.004),
                f"{self.path_noun}_mark_{k}",
                [0.11, 0.17, 0.85, 0.8],
            )

    @property
    def suggested_roles(self) -> List[Role]:
        return [kJointTrajectoryTracker]

    def default_cameras(self) -> List[CameraSpec]:
        """
        *Description*

        An angled view of the arm and the path, and a view from above.
        """
        X = self.station.X_WorldBase
        center = X @ np.asarray(self.path_center, dtype=float)
        return [
            CameraSpec.looking_at(
                "angled",
                position=X @ np.array(self.arm_info.camera_position),
                target=(
                    0.5 * (center + X @ np.array([0.0, 0.0, 0.15]))
                    if self.arm_info.camera_target is None
                    else X @ np.array(self.arm_info.camera_target)
                ),
                width=1280,
                height=720,
            ),
            CameraSpec.looking_at(
                "top",
                position=center + np.array([0.0, -0.01, 0.9]),
                target=center,
                width=720,
                height=720,
            ),
        ]

    @property
    def simulation_duration(self) -> float:
        """How long to simulate: the whole path, plus ``settle_time`` (s)."""
        return self.reference.duration + self.settle_time

    def add_supporting_cast(self):
        """
        *Description*

        Adds the monitors behind :py:meth:`metrics`.
        """
        if not hasattr(self, "reference"):
            raise RuntimeError(
                f"{type(self).__name__} must call set_up() in its constructor."
            )
        station, builder = self.station, self.builder
        self.execution_monitor = builder.AddSystem(
            ExecutionMonitor(self.plant, self.arm)
        )
        self.wrist_error_monitor = builder.AddSystem(
            WristErrorMonitor(
                station.controller_plant,
                self.arm_info.wrist_frame_name,
                period=self.monitor_period,
            )
        )
        for monitor in [self.execution_monitor, self.wrist_error_monitor]:
            builder.Connect(
                station.GetOutputPort("measured_arm_position"),
                monitor.GetInputPort("measured_position"),
            )
            builder.Connect(
                self.reference.GetOutputPort("desired_joint_positions"),
                monitor.GetInputPort("desired_position"),
            )
        builder.Connect(
            station.GetOutputPort(f"{station.arm_port_prefix}_arm_torque_commanded"),
            self.execution_monitor.GetInputPort("applied_torque"),
        )
        builder.Connect(
            station.GetOutputPort("query_object"),
            self.execution_monitor.GetInputPort("query_object"),
        )

    def build_production(self, *args, **kwargs) -> Tuple[Diagram, Context]:
        """
        *Description*

        Builds the production, and gives its performers two optional chances to set
        themselves up, if they have these methods:

        - ``prepare(reference)``, before the diagram is built: the whole desired
          trajectory (a ``PathReference``, to be read only), for performers that compute
          something from it in advance, such as ``PositionCommandTracker``;
        - ``bind_plant_context(diagram, context)``, after it is built: for performers
          that write into the simulated plant, such as ``IdealTracker``.
        """
        for performer in self.performers:
            if hasattr(performer, "prepare"):
                performer.prepare(self.reference)
        diagram, context = super().build_production(*args, **kwargs)
        for performer in self.performers:
            if hasattr(performer, "bind_plant_context"):
                performer.bind_plant_context(diagram, context)
        return diagram, context

    def easy_cast_and_build(
        self,
        tracker=None,
        with_watcher: bool = False,
        watcher_options: Optional[DiagramWatcherOptions] = None,
    ) -> Tuple[Diagram, Context]:
        """
        *Description*

        Fills the tracker role and builds the production.

        *Parameters*

        tracker: Performer, optional
            A performer of ``kJointTrajectoryTracker``. By default, the
            ``InverseDynamicsTracker`` on the station's controller plant.
        with_watcher: bool, optional
            Whether to add a DiagramWatcher, by default False.
        """
        if not hasattr(self, "reference"):
            raise RuntimeError(
                f"{type(self).__name__} must call set_up() in its constructor."
            )
        if tracker is None:
            tracker = InverseDynamicsTracker(self.station.controller_plant)
        return self.add_cast_and_build(
            [(kJointTrajectoryTracker, tracker)],
            with_watcher=with_watcher,
            watcher_options=watcher_options,
        )

    def wrist_error_metrics(self, prefix: str) -> Dict[str, float]:
        """
        *Description*

        After a simulation, the wrist error: the distance between the wrist at the
        measured and at the desired joint positions. Empty before one.
        ``wrist_error_metric_definitions(prefix)`` says how to compare them.

        - Peak and RMS Wrist Error: over the whole run (m). With a start offset, the
          peak is mostly the offset itself.
        - Settling Time: when the wrist error last exceeded SETTLING_TOLERANCE (1 mm),
          in seconds from the start; 0 if it never did. If it never settles, this is
          the time of the last sample.
        - Steady-State Wrist Error: the peak wrist error over the last quarter of the
          motion, not counting ``settle_time`` (m), long after any start offset is closed.
        """
        monitor = self.wrist_error_monitor
        if monitor is None or not monitor.errors:
            return {}
        times, errors = np.array(monitor.times), np.array(monitor.errors)
        unsettled = np.nonzero(errors > SETTLING_TOLERANCE)[0]
        metrics = {
            f"{prefix}: Peak Wrist Error": float(np.max(errors)),
            f"{prefix}: RMS Wrist Error": float(np.sqrt(np.mean(errors**2))),
            f"{prefix}: Settling Time": (
                float(times[unsettled[-1]]) if len(unsettled) else 0.0
            ),
        }
        duration = self.reference.duration
        last_quarter = (times >= 0.75 * duration) & (times <= duration)
        if np.any(last_quarter):
            metrics[f"{prefix}: Steady-State Wrist Error"] = float(
                np.max(errors[last_quarter])
            )
        return metrics
