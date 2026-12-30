"""
Description:
    CircleCalibration1: an arm's wrist follows a circle, driven by a performer of
    the JointTrajectoryTracker role, so that trackers can be compared on the same
    motion. The arm is a setting: the Trossen WidowX AI (the default) or the
    UFACTORY 850. Others can be added with their own circle defaults.

Usage: ::

    from pydrake.all import Simulator
    from brom_drake.all import CircleCalibration1

    production = CircleCalibration1(meshcat_port_number=None)
    diagram, context = production.easy_cast_and_build()  # the default tracker
    simulator = Simulator(diagram, context)
    simulator.AdvanceTo(production.simulation_duration)
    print(production.metrics())
"""

from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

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
    METRIC_DEFINITIONS,
    ExecutionMonitor,
    robot_geometry_ids,
    robot_model_instances,
    two_level_metrics,
)
from brom_drake.productions.ids import ProductionID
from brom_drake.productions.roles.role import Role
from brom_drake.productions.roles.tracking.joint_trajectory_tracker import (
    kJointTrajectoryTracker,
)
from brom_drake.productions.tracking.circle_reference import (
    CircleIKError,
    CirclePlane,
    CircleReference,
    CircleSpec,
    solve_circle_ik,
)
from brom_drake.productions.types.base.base import BaseProduction
from brom_drake.productions.types.base.scenario import (
    ChoiceParam,
    FloatParam,
    Scenario as BaseScenario,
    VectorParam,
    param,
    SuggestedSetting,
    time_step_param,
)
from brom_drake.stations.classical.classical_arm_station import ClassicalArmStation
from brom_drake.systems.video.camera_spec import CameraSpec
from brom_drake.stations.classical.trossen_widowx_ai import TrossenWidowXAIStation
from brom_drake.stations.classical.uf850 import UF850Station
from brom_drake.watchers.diagram_watcher import DiagramWatcherOptions


@dataclass(frozen=True)
class CircleArm:
    """
    *Description*

    What CircleCalibration1 needs to know about an arm.

    *Attributes*

    make_station: callable
        ``make_station(time_step, meshcat_port_number)`` returns the arm's
        station, not finalized, with its torque input.
    wrist_frame_name: str
        The frame whose origin follows the circle.
    tool_axis_in_wrist: tuple
        Which way the tool points, in the wrist frame.
    default_centers: dict
        The circle's default center in the base frame (m), for each plane
        (by ``CirclePlane`` value).
    default_radius: float
        The circle's default radius (m).
    q_seed: tuple
        A configuration near the default circle, to start inverse kinematics.
    name: str
        The arm's name, for reports.
    time_step: float
        The plant time step (s) suggested for this arm. See
        :py:meth:`CircleCalibration1.suggested_simulation_settings`.
    center_range: tuple, optional
        The smallest and largest circle center the scenario accepts for this arm, in
        the base frame (m). About the arm's reach; circles inside it can still be
        refused. By default (None), only the scenario's own range applies.
    camera_position: tuple
        Where the "angled" default camera sits, in the base frame (m).
    camera_target: tuple, optional
        What it looks at (m). By default (None), between the base and the circle.
    """

    make_station: Callable[[float, Optional[int]], ClassicalArmStation]
    wrist_frame_name: str
    tool_axis_in_wrist: Tuple[float, float, float]
    default_centers: Dict[str, Tuple[float, float, float]]
    default_radius: float
    q_seed: Tuple[float, ...]
    name: str = "the arm"
    time_step: float = 1e-3
    center_range: Optional[
        Tuple[Tuple[float, float, float], Tuple[float, float, float]]
    ] = None
    camera_position: Tuple[float, float, float] = (0.85, -0.75, 0.55)
    camera_target: Optional[Tuple[float, float, float]] = None


#: The arms CircleCalibration1 can be built with, by scenario ID
CIRCLE_ARMS: Dict[str, CircleArm] = {
    "trossen_widowx_ai": CircleArm(
        make_station=lambda time_step, port: TrossenWidowXAIStation(
            time_step=time_step,
            meshcat_port_number=port,
            use_built_in_arm_controller=False,
        ),
        wrist_frame_name="link_6",
        tool_axis_in_wrist=(1.0, 0.0, 0.0),
        # Checked at radii of 2, 10 and 15 cm (see the tests), as are the UF850's
        default_centers={
            "horizontal": (0.30, 0.0, 0.20),
            "vertical": (0.35, 0.0, 0.30),
        },
        default_radius=0.10,
        q_seed=(0.0, 1.0, 0.8, 0.0, 0.0, 0.0),
        center_range=((0.15, -0.25, 0.10), (0.45, 0.25, 0.45)),
        name="the Trossen WidowX AI",
        # From the Phase 4 time-step sweep: the default tracker's error does not
        # change from 0.1 to 2 ms on this arm.
        time_step=1e-3,
    ),
    "ufactory_uf850": CircleArm(
        make_station=lambda time_step, port: UF850Station(
            time_step=time_step,
            meshcat_port_number=port,
            use_built_in_arm_controller=False,
        ),
        wrist_frame_name="link6",
        tool_axis_in_wrist=(0.0, 0.0, 1.0),
        default_centers={
            "horizontal": (0.45, 0.0, 0.25),
            "vertical": (0.45, 0.0, 0.45),
        },
        default_radius=0.10,
        q_seed=(0.0, -0.3, -1.2, 0.0, -0.6, 0.0),
        center_range=((0.15, -0.25, 0.10), (0.60, 0.25, 0.60)),
        camera_position=(1.25, -1.15, 0.80),
        camera_target=(0.2, 0.0, 0.35),
        name="the UFACTORY 850",
        # The default tracker's wrist error changes by less than 0.1% from 0.25 to
        # 2 ms on this arm (whose joints have friction; see UF850Station).
        time_step=1e-3,
    ),
}

#: The table top the arm stands on: its size (m) and color
TABLE_SIZE = (0.9, 0.8, 0.04)
TABLE_COLOR = [0.78, 0.74, 0.68, 1.0]

#: The production's own metrics, in Saphira's SAPHIRA_METRICS format
CIRCLE_METRIC_DEFINITIONS = {
    "Circle: Peak Wrist Error": {"better": "lower", "unit": "m"},
    "Circle: RMS Wrist Error": {"better": "lower", "unit": "m"},
    "Circle: Settling Time": {"better": "lower", "unit": "s"},
    "Circle: Steady-State Wrist Error": {"better": "lower", "unit": "m"},
}

#: Wrist errors at or below this count as settled (m), for "Circle: Settling Time"
SETTLING_TOLERANCE = 1e-3


class WristErrorMonitor(LeafSystem):
    """
    *Description*

    Every ``period`` seconds, measures how far the wrist is from where the
    reference puts it: the distance between the wrist's position at the measured
    joint positions and at the desired ones (forward kinematics on ``plant``).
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
        self.DeclareInitializationPublishEvent(self._reset)
        self.DeclarePeriodicPublishEvent(period, 0.0, self._look)

    def _wrist_position(self, q: np.ndarray) -> np.ndarray:
        self.plant.SetPositions(self.context, q)
        return self.plant.CalcPointsPositions(
            self.context, self.wrist, np.zeros(3), self.plant.world_frame()
        ).ravel()

    def _reset(self, context: Context) -> EventStatus:
        self.times, self.errors = [], []
        return EventStatus.Succeeded()

    def _look(self, context: Context) -> EventStatus:
        measured = self._wrist_position(self.measured_port.Eval(context))
        desired = self._wrist_position(self.desired_port.Eval(context))
        self.times.append(context.get_time())
        self.errors.append(float(np.linalg.norm(measured - desired)))
        return EventStatus.Succeeded()


class CircleCalibration1(BaseProduction):
    """
    *Description*

    An arm on a table top moves its wrist around a circle, from rest to rest,
    while a performer of the ``JointTrajectoryTracker`` role drives it through
    the station's torque input. The circle (its arm, center, radius, plane,
    period and laps) is set in the ``Scenario``. Inverse kinematics turns the
    circle into a joint trajectory with velocities and accelerations, which the
    production feeds to the tracker.

    After a simulation, :py:meth:`metrics` reports the peak and RMS wrist error
    and the execution metrics of :py:mod:`brom_drake.metrics` (peak joint error,
    peak torque over effort limit, clearance from the table, time in collision).

    *Parameters*

    arm: str, optional
        Which arm, by its ID in ``CIRCLE_ARMS``: "trossen_widowx_ai" (the default)
        or "ufactory_uf850". The UF850's joints have friction (on Drake 1.60 or
        later), which the default tracker does not compensate for, so its wrist
        error is millimeters where the WidowX AI's is micrometers.
    circle_center: list of 3 floats, optional
        The circle's center in the arm's base frame (m), measured at the wrist.
        By default (None), the arm's default for the plane.
    circle_radius: float, optional
        The circle's radius (m). By default (None), the arm's default.
    circle_plane: str, optional
        "vertical" (upright, facing the arm, tool pointing forward; the default)
        or "horizontal" (parallel to the table, tool pointing down).
    circle_period: float, optional
        Seconds per lap at speed, by default 10.
    laps: float, optional
        How many laps to make, by default 1.
    start_configuration: list of floats, optional
        The arm's joint positions at the start (one per joint). By default
        (None), the circle's first point, so the arm starts on the circle.
    start_offset: float, optional
        Instead of ``start_configuration``: start every joint this far (rad)
        from the circle's first point, clipped to the joint limits, so that the
        tracker starts with an error to close. By default 0.
    time_step: float, optional
        The station's time step, by default 0.001 s.
    meshcat_port_number: int, optional
        The Meshcat port, by default 7001. None disables Meshcat.

    *Raises*

    ValueError
        If the arm cannot follow the circle: inverse kinematics fails, a joint would
        pass its position or speed limit, or the arm would touch the table or itself
        somewhere along it. Also if both
        ``start_configuration`` and ``start_offset`` are given, or if the arm
        would touch something at the start or on the straight joint-space line
        from the start to the circle.
    """

    role_parameters = {"tracker": kJointTrajectoryTracker}

    @dataclass
    class Scenario(BaseScenario):
        """
        *Description*

        The circle a caller may change. Each arm's default circles were checked
        by inverse kinematics at the smallest, default and largest radius (within
        its joint position, speed and torque limits, clear of the table).
        :py:meth:`check_fields_together` checks ``circle_center`` against the
        chosen arm's own range. Inside it, the production refuses the circles that
        the arm cannot follow.
        """

        arm: str = param(
            ChoiceParam({arm_id: arm_id for arm_id in CIRCLE_ARMS}),
            "trossen_widowx_ai",
            description="Which arm follows the circle.",
            subject="robot",
        )
        circle_center: list = param(
            # Wide enough for every arm in CIRCLE_ARMS (see check_fields_together)
            VectorParam(3, (0.15, -0.25, 0.10), (0.60, 0.25, 0.60), "m"),
            description=(
                "The circle's center in the arm's base frame, measured at the "
                "wrist. None uses the arm's default for the plane: for the "
                "WidowX AI, 0.30, 0, 0.20 m (horizontal) or 0.35, 0, 0.30 m "
                "(vertical); for the UF850, 0.45, 0, 0.25 m or 0.45, 0, 0.45 m. "
                "x and z may exceed 0.45 m for the UF850 only."
            ),
            subject="robot",
        )
        circle_radius: float = param(
            FloatParam(0.02, 0.15, "m"),
            description=(
                "The circle's radius. None uses the arm's default (0.10 m for "
                "both arms)."
            ),
            subject="robot",
        )
        circle_plane: str = param(
            ChoiceParam({plane.value: plane.value for plane in CirclePlane}),
            "vertical",
            description=(
                "horizontal: parallel to the table, tool pointing down. vertical: "
                "facing the arm, tool pointing forward."
            ),
            subject="robot",
        )
        circle_period: float = param(
            FloatParam(5.0, 60.0, "s"),
            10.0,
            description="Seconds per lap at speed.",
            subject="robot",
        )
        laps: float = param(
            FloatParam(1.0, 5.0),
            1.0,
            description="How many laps to make.",
            subject="robot",
        )
        start_configuration: list = param(
            VectorParam(None, -2.0 * np.pi, 2.0 * np.pi, "rad"),
            description=(
                "Joint positions of the arm at the start. None starts on the "
                "circle's first point (or start_offset from it)."
            ),
            subject="robot",
        )
        start_offset: float = param(
            FloatParam(0.0, 0.5, "rad"),
            0.0,
            description=(
                "How far every joint starts from the circle's first point, "
                "clipped to the joint limits, so the tracker starts with an "
                "error to close. Ignored when start_configuration is given."
            ),
            subject="robot",
        )
        time_step: float = time_step_param()

        @classmethod
        def check_fields_together(cls, values, problems) -> None:
            """
            *Description*

            Checks that the circle's center is in the chosen arm's range
            (``CircleArm.center_range``).
            """
            center, arm = values["circle_center"], CIRCLE_ARMS[values["arm"]]
            if center is None or arm.center_range is None:
                return
            low, high = arm.center_range
            if np.any(np.less(center, low)) or np.any(np.greater(center, high)):
                problems.append(
                    f"circle_center: {list(center)} m is outside the range for "
                    f"{arm.name}, {list(low)} to {list(high)} m."
                )

    @classmethod
    def suggested_simulation_settings(cls, scenario=None):
        """
        *Description*

        The time step for one case: the suggested step of the arm it simulates
        (see each entry of ``CIRCLE_ARMS``).

        .. versionadded:: 1.3.4
        """
        arm_id = (scenario or {}).get("arm") or "trossen_widowx_ai"
        arm = CIRCLE_ARMS.get(arm_id, CIRCLE_ARMS["trossen_widowx_ai"])
        return {
            "time_step": SuggestedSetting(arm.time_step, f"suggested for {arm.name}")
        }

    def __init__(
        self,
        arm: str = "trossen_widowx_ai",
        circle_center: Optional[np.ndarray] = None,
        circle_radius: Optional[float] = None,
        circle_plane: str = "vertical",
        circle_period: float = 10.0,
        laps: float = 1.0,
        start_configuration: Optional[np.ndarray] = None,
        start_offset: float = 0.0,
        time_step: float = 1e-3,
        meshcat_port_number: Optional[int] = 7001,
        **kwargs,
    ):
        super().__init__(**kwargs)
        if arm not in CIRCLE_ARMS:
            raise ValueError(f'Unknown arm "{arm}"; choose one of {list(CIRCLE_ARMS)}.')
        self.arm_id = arm
        self.arm_info = CIRCLE_ARMS[arm]
        plane = CirclePlane(circle_plane)
        if circle_center is None:
            circle_center = self.arm_info.default_centers[plane.value]
        self.circle = CircleSpec(
            center=np.asarray(circle_center, dtype=float),
            radius=float(
                self.arm_info.default_radius if circle_radius is None else circle_radius
            ),
            plane=plane,
            period=float(circle_period),
            laps=float(laps),
        )

        # The station, with the table top under the arm and the circle drawn in
        self.station = self.arm_info.make_station(time_step, meshcat_port_number)
        self.plant, self.scene_graph = self.station.plant, self.station.scene_graph
        self.arm = self.station.arm
        self.add_table_and_circle_marks()
        self.station.Finalize()
        self.builder.AddSystem(self.station)

        # The joint trajectory around the circle
        controller_plant = self.station.controller_plant
        try:
            self.joints_over_angle = solve_circle_ik(
                self.circle,
                controller_plant,
                controller_plant.GetFrameByName(self.arm_info.wrist_frame_name),
                np.asarray(self.arm_info.tool_axis_in_wrist),
                q_seed=np.asarray(self.arm_info.q_seed),
            )
        except CircleIKError as error:
            raise ValueError(f"The {arm} cannot follow this circle: {error}") from error
        self.reference = self.builder.AddSystem(
            CircleReference(self.circle, self.joints_over_angle)
        )
        self.reference.set_name("circle_reference")

        self.check_joint_limits()
        self.check_circle_is_clear()

        # The arm starts at rest: on the circle's first point, or away from it
        self.circle_start = self.joints_over_angle.value(0.0).ravel()
        self.start_configuration = self.choose_start(start_configuration, start_offset)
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
        n = len(self.circle_start)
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
            self.circle_start + float(start_offset),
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
        circle's first point, for contact. The tracker will not follow that line
        exactly, so this narrows the risk of a collision on the way in rather
        than ruling it out; the execution metrics report any that happens.

        *Raises*

        ValueError
            If the arm would touch something, naming the two bodies.
        """
        if np.allclose(self.start_configuration, self.circle_start):
            return
        context = self.plant.GetMyMutableContextFromRoot(
            self.station.CreateDefaultContext()
        )
        for s in np.linspace(0.0, 1.0, samples):
            q = (1 - s) * self.start_configuration + s * self.circle_start
            names = self.first_contact(context, q)
            if names is not None:
                where = "at the start" if s == 0 else f"{100 * s:.0f}% of the way in"
                raise ValueError(
                    f"The {self.arm_id} cannot start there: {names[0]} and "
                    f"{names[1]} would touch {where} to the circle. Choose "
                    "another start_configuration or a smaller start_offset."
                )

    def check_joint_limits(self, samples: int = 361, position_tolerance: float = 1e-2):
        """
        *Description*

        Checks that the reference stays within the joints' position and speed limits
        all the way around the circle. Drake does not enforce speed limits, so
        without this check the simulated arm would quietly exceed them.

        *Parameters*

        samples: int, optional
            How many angles to check, by default one per degree.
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
        angles = np.linspace(0.0, 2.0 * np.pi, samples)
        q = np.array([self.joints_over_angle.value(a).ravel() for a in angles])
        dq = np.array([self.reference.dq_of_angle.value(a).ravel() for a in angles])

        past = np.maximum(
            plant.GetPositionLowerLimits() - q, q - plant.GetPositionUpperLimits()
        )
        sample, joint = np.unravel_index(np.argmax(past), past.shape)
        if past[sample, joint] > position_tolerance:
            raise ValueError(
                f"The {self.arm_id} cannot follow this circle: {names[joint]} would "
                f"pass its position limit by {past[sample, joint]:.3f} rad, "
                f"{np.degrees(angles[sample]):.0f} degrees around it. Move the "
                "center or shrink the radius."
            )

        limits = plant.GetVelocityUpperLimits()
        speeds = np.max(np.abs(dq), axis=0) * self.circle.angular_speed
        joint = np.argmax(speeds / limits)
        if speeds[joint] > limits[joint]:
            shortest = self.circle.period * speeds[joint] / limits[joint]
            raise ValueError(
                f"The {self.arm_id} cannot follow this circle: {names[joint]} would "
                f"move at {speeds[joint]:.3g} rad/s, above its limit of "
                f"{limits[joint]:.3g}. Use a circle_period of at least "
                f"{np.ceil(shortest * 10) / 10:.1f} s, or move the center."
            )

    def check_circle_is_clear(self, samples: int = 145):
        """
        *Description*

        Checks that, all the way around the circle, the arm (with its gripper)
        stays clear of the table and of itself. Drake measures meshes by their
        convex hulls, so "clear" is a little conservative.

        *Raises*

        ValueError
            If the arm would touch something, naming the two bodies.
        """
        plant = self.plant
        context = plant.GetMyMutableContextFromRoot(self.station.CreateDefaultContext())
        for angle in np.linspace(0.0, 2.0 * np.pi, samples):
            names = self.first_contact(
                context, self.joints_over_angle.value(angle).ravel()
            )
            if names is not None:
                raise ValueError(
                    f"The {self.arm_id} cannot follow this circle: {names[0]} "
                    f"and {names[1]} would touch, {np.degrees(angle):.0f} "
                    "degrees around it. Move the center or shrink the radius."
                )

    @property
    def _robot_ids(self):
        """The collision geometries of the arm and what is welded onto it."""
        if not hasattr(self, "_robot_ids_cache"):
            self._robot_ids_cache = robot_geometry_ids(
                self.plant, robot_model_instances(self.plant, self.arm)
            )
        return self._robot_ids_cache

    def add_table_and_circle_marks(self):
        """
        *Description*

        Adds the table top the arm stands on (with collision geometry, so the
        clearance metrics include it) and small dots along the circle (visual
        only), before the station is finalized.
        """
        world = self.plant.world_body()
        X_WorldBase = self.station.X_WorldBase
        X_BaseTable = RigidTransform([0.2, 0.0, -TABLE_SIZE[2] / 2])
        self.plant.RegisterCollisionGeometry(
            world,
            X_WorldBase @ X_BaseTable,
            Box(*TABLE_SIZE),
            "circle_table",
            CoulombFriction(0.8, 0.6),
        )
        self.plant.RegisterVisualGeometry(
            world,
            X_WorldBase @ X_BaseTable,
            Box(*TABLE_SIZE),
            "circle_table",
            TABLE_COLOR,
        )
        for k, angle in enumerate(np.linspace(0, 2 * np.pi, 36, endpoint=False)):
            self.plant.RegisterVisualGeometry(
                world,
                X_WorldBase @ RigidTransform(self.circle.point(angle)),
                Sphere(0.004),
                f"circle_mark_{k}",
                [0.11, 0.17, 0.85, 0.8],
            )

    @property
    def id(self) -> ProductionID:
        return ProductionID.kCircleCalibration1

    @property
    def suggested_roles(self) -> List[Role]:
        return [kJointTrajectoryTracker]

    def default_cameras(self) -> List[CameraSpec]:
        """
        *Description*

        An angled view of the arm and the circle, and a view from above.
        """
        X = self.station.X_WorldBase
        center = X @ np.asarray(self.circle.center, dtype=float)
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
        """How long to simulate: the whole circle, plus half a second to settle (s)."""
        return self.circle.duration + 0.5

    def add_supporting_cast(self):
        """
        *Description*

        Adds the monitors behind :py:meth:`metrics`.
        """
        station, builder = self.station, self.builder
        self.execution_monitor = builder.AddSystem(
            ExecutionMonitor(self.plant, self.arm)
        )
        self.wrist_error_monitor = builder.AddSystem(
            WristErrorMonitor(station.controller_plant, self.arm_info.wrist_frame_name)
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

        Builds the production, then hands the built diagram to any performer that
        writes into the simulated plant (such as ``IdealTracker``).
        """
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
        if tracker is None:
            tracker = InverseDynamicsTracker(self.station.controller_plant)
        return self.add_cast_and_build(
            [(kJointTrajectoryTracker, tracker)],
            with_watcher=with_watcher,
            watcher_options=watcher_options,
        )

    def metrics(self) -> Dict[str, float]:
        """
        *Description*

        After a simulation, the wrist error (the distance between the wrist at
        the measured and at the desired joint positions) and the execution
        metrics of :py:mod:`brom_drake.metrics`. ``CIRCLE_CALIBRATION1_METRICS``
        says how to compare them.

        - Peak and RMS Wrist Error: over the whole run (m). With a start offset,
          the peak is mostly the offset itself.
        - Settling Time: when the wrist error last exceeded SETTLING_TOLERANCE
          (1 mm), in seconds from the start; 0 if it never did. If it never
          settles, this is the time of the last sample, which depends only on the
          length of the run: so it is for the default tracker on the UF850 (on
          Drake 1.60 or later), whose joint friction leaves more than 1 mm of error.
        - Steady-State Wrist Error: the peak wrist error over the last quarter
          of the circle's motion (m), long after any start offset is closed.
        """
        metrics = {}
        monitor = self.wrist_error_monitor
        if monitor is not None and monitor.errors:
            times, errors = np.array(monitor.times), np.array(monitor.errors)
            metrics["Circle: Peak Wrist Error"] = float(np.max(errors))
            metrics["Circle: RMS Wrist Error"] = float(np.sqrt(np.mean(errors**2)))
            unsettled = np.nonzero(errors > SETTLING_TOLERANCE)[0]
            metrics["Circle: Settling Time"] = (
                float(times[unsettled[-1]]) if len(unsettled) else 0.0
            )
            last_quarter = (times >= 0.75 * self.circle.duration) & (
                times <= self.circle.duration
            )
            if np.any(last_quarter):
                metrics["Circle: Steady-State Wrist Error"] = float(
                    np.max(errors[last_quarter])
                )
        metrics.update(two_level_metrics(monitor=self.execution_monitor))
        return metrics


#: How to compare every metric CircleCalibration1 reports (Saphira's format)
CIRCLE_CALIBRATION1_METRICS = {
    **CIRCLE_METRIC_DEFINITIONS,
    **{k: v for k, v in METRIC_DEFINITIONS.items() if k.startswith("Execution:")},
}
