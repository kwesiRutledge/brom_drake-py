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

from dataclasses import dataclass
from typing import Callable, Dict, Optional, Tuple

import numpy as np
from pydrake.trajectories import PiecewisePolynomial

from brom_drake.metrics import METRIC_DEFINITIONS, two_level_metrics
from brom_drake.productions.ids import ProductionID
from brom_drake.productions.tracking.circle_reference import (
    CircleIKError,
    CirclePlane,
    CircleReference,
    CircleSpec,
    solve_circle_ik,
)
from brom_drake.productions.types.base.scenario import (
    ChoiceParam,
    FloatParam,
    Scenario as BaseScenario,
    VectorParam,
    param,
    SuggestedSetting,
    time_step_param,
)

# The first four are here only so that they can still be imported from this module
from brom_drake.productions.types.tracking.wrist_path_tracking import (
    SETTLING_TOLERANCE,  # noqa: F401
    TABLE_COLOR,  # noqa: F401
    TABLE_SIZE,  # noqa: F401
    WristErrorMonitor,  # noqa: F401
    WristPathTrackingProduction,
    wrist_error_metric_definitions,
)
from brom_drake.stations.classical.classical_arm_station import ClassicalArmStation
from brom_drake.stations.classical.trossen_widowx_ai import TrossenWidowXAIStation
from brom_drake.stations.classical.uf850 import UF850Station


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

#: The production's own metrics, in Saphira's SAPHIRA_METRICS format
CIRCLE_METRIC_DEFINITIONS = wrist_error_metric_definitions("Circle")


class CircleCalibration1(WristPathTrackingProduction):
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

    path_noun = "circle"
    path_advice = "Move the center or shrink the radius."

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

        self.set_up(
            arm_id=arm,
            arm_info=self.arm_info,
            station=self.arm_info.make_station(time_step, meshcat_port_number),
            start_configuration=start_configuration,
            start_offset=start_offset,
        )

    def path_marks(self) -> np.ndarray:
        """36 points around the circle, in the arm's base frame (m)."""
        angles = np.linspace(0, 2 * np.pi, 36, endpoint=False)
        return np.array([self.circle.point(angle) for angle in angles])

    @property
    def path_center(self) -> np.ndarray:
        """The circle's center, in the arm's base frame (m)."""
        return self.circle.center

    def make_reference(self) -> CircleReference:
        """
        *Description*

        The joint trajectory around the circle, by inverse kinematics.
        """
        plant = self.station.controller_plant
        try:
            joints_over_angle = solve_circle_ik(
                self.circle,
                plant,
                plant.GetFrameByName(self.arm_info.wrist_frame_name),
                np.asarray(self.arm_info.tool_axis_in_wrist),
                q_seed=np.asarray(self.arm_info.q_seed),
            )
        except CircleIKError as error:
            raise ValueError(
                f"The {self.arm_id} cannot follow this circle: {error}"
            ) from error
        return CircleReference(self.circle, joints_over_angle)

    def describe_place(self, parameter: float) -> str:
        """The place on the circle with this angle (rad), in words."""
        return f"{np.degrees(parameter) % 360:.0f} degrees around it"

    def speed_advice(self, ratio: float) -> str:
        """The shortest lap time that keeps every joint within its speed limit."""
        limits = self.station.controller_plant.GetVelocityUpperLimits()
        rate = self.reference.dq_of_angle  # rad per rad around the circle
        fastest = max(
            np.max(np.abs(rate.value(angle).ravel()) / limits)
            for angle in np.linspace(0.0, 2.0 * np.pi, 721)
        )
        # Rounded up, with a little to spare for the angles in between
        shortest = np.ceil(2.0 * np.pi * fastest * 1.001 * 10) / 10
        return f"Use a circle_period of at least {shortest:.1f} s, or move the center."

    @property
    def joints_over_angle(self) -> PiecewisePolynomial:
        """The joint positions over the angle around the circle, from 0 to 2*pi."""
        return self.reference.joints_over_path

    @property
    def circle_start(self) -> np.ndarray:
        """The joint positions at the circle's first point."""
        return self.path_start

    # In brom_drake 1.3.5 these two steps had the names below. They are still called by
    # those names, so that a subclass that overrides one keeps its override.
    def check_path_is_clear(self, *args, **kwargs):
        """See :py:meth:`WristPathTrackingProduction.check_path_is_clear`."""
        self.check_circle_is_clear(*args, **kwargs)

    def check_circle_is_clear(self, samples: int = 145):
        """See :py:meth:`WristPathTrackingProduction.check_path_is_clear`."""
        super().check_path_is_clear(samples)

    def add_table_and_path_marks(self):
        """See :py:meth:`WristPathTrackingProduction.add_table_and_path_marks`."""
        self.add_table_and_circle_marks()

    def add_table_and_circle_marks(self):
        """See :py:meth:`WristPathTrackingProduction.add_table_and_path_marks`."""
        super().add_table_and_path_marks()

    @property
    def id(self) -> ProductionID:
        return ProductionID.kCircleCalibration1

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
        metrics = self.wrist_error_metrics("Circle")
        metrics.update(two_level_metrics(monitor=self.execution_monitor))
        return metrics


#: How to compare every metric CircleCalibration1 reports (Saphira's format)
CIRCLE_CALIBRATION1_METRICS = {
    **CIRCLE_METRIC_DEFINITIONS,
    **{k: v for k, v in METRIC_DEFINITIONS.items() if k.startswith("Execution:")},
}
