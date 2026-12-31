"""
Description:
    CornerTracking1: a UFACTORY 850's wrist follows a rounded rectangle at process speed,
    as when welding or dispensing, then stops and holds still. A performer of the
    JointTrajectoryTracker role drives the arm, which differs from the tracker's model
    of it: its joints have friction, and it may carry a payload.

Usage: ::

    from pydrake.all import Simulator
    from brom_drake.all import CornerTracking1

    production = CornerTracking1(speed_scale=2.0, meshcat_port_number=None)
    diagram, context = production.easy_cast_and_build()  # the default tracker
    simulator = Simulator(diagram, context)
    simulator.AdvanceTo(production.simulation_duration)
    print(production.metrics())
"""

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple
import warnings

import numpy as np
from pydrake.geometry import Cylinder
from pydrake.math import RigidTransform
from pydrake.multibody.tree import SpatialInertia

from brom_drake.metrics import METRIC_DEFINITIONS, two_level_metrics
from brom_drake.productions.ids import ProductionID
from brom_drake.productions.tracking.corner_path import (
    CornerIKError,
    CornerPathSpec,
    CornerPlane,
    PathDeviation,
    measure_deviation,
    nearest_on_polyline,
    solve_corner_ik,
)
from brom_drake.productions.types.base.scenario import (
    ChoiceParam,
    FloatParam,
    Scenario as BaseScenario,
    SuggestedSetting,
    VectorParam,
    param,
    time_step_param,
)
from brom_drake.productions.types.tracking import (
    PathReference,
    WristPathTrackingProduction,
)
from brom_drake.stations.classical.uf850 import (
    UF850Station,
    drake_simulates_joint_friction,
)
from brom_drake.systems.video.camera_spec import CameraSpec

#: The wrist's speed at ``speed_scale`` 1 (m/s)
PROCESS_SPEED = 0.25

#: How long the wrist takes to reach that speed, and to stop, at ``speed_scale`` 1 (s)
PROCESS_RAMP_TIME = 0.25

#: How long the arm holds still at the end (s)
DWELL_TIME = 1.0

#: The end of the dwell, over which the arm's final position is averaged (s)
FINAL_TIME = 0.1

#: The rectangle's size (m)
RECTANGLE_WIDTH, RECTANGLE_HEIGHT = 0.30, 0.20

#: The rectangle's center in the arm's base frame (m), for each plane. (The same as
#: CircleCalibration1's circles on this arm, but nothing depends on that.)
CENTERS = {"vertical": (0.45, 0.0, 0.45), "horizontal": (0.45, 0.0, 0.25)}

#: A configuration near the path's start, for each plane, to start inverse kinematics
Q_SEEDS = {
    "vertical": (0.0, -0.32, -0.53, 0.0, 1.36, 0.0),
    "horizontal": (-0.22, -0.52, -0.81, 0.0, -0.30, -0.22),
}

#: The payload is a cylinder on the flange: its radius and length (m)
PAYLOAD_RADIUS, PAYLOAD_LENGTH = 0.04, 0.10

#: The production's own metrics, in Saphira's SAPHIRA_METRICS format
CORNER_METRIC_DEFINITIONS = {
    "Corner: Peak Contour Error": {"better": "lower", "unit": "m"},
    "Corner: RMS Contour Error": {"better": "lower", "unit": "m"},
    "Corner: Peak Tracking Error": {"better": "lower", "unit": "m"},
    "Corner: RMS Tracking Error": {"better": "lower", "unit": "m"},
    "Corner: Corner Overshoot": {"better": "lower", "unit": "m"},
    "Corner: Residual Motion": {"better": "lower", "unit": "m"},
    "Corner: Final Position Error": {"better": "lower", "unit": "m"},
}


def _mean_over_distance(
    places: np.ndarray, values: np.ndarray, bin_width: float = 5e-3
) -> float:
    """
    The average of the values over the places visited (m), however long was spent at
    each: the mean of the means in bins. 0 if there are none.
    """
    if len(places) == 0:
        return 0.0
    bins = np.floor(places / bin_width).astype(int)
    return float(np.mean([np.mean(values[bins == b]) for b in np.unique(bins)]))


@dataclass(frozen=True)
class _UF850:
    """What WristPathTrackingProduction needs to know about the arm."""

    wrist_frame_name: str = "link6"
    camera_position: Tuple[float, float, float] = (1.25, -1.15, 0.80)
    camera_target: Tuple[float, float, float] = (0.2, 0.0, 0.35)


class CornerTracking1(WristPathTrackingProduction):
    """
    *Description*

    A UFACTORY 850 on a table top moves its wrist once around a 30 x 20 cm rounded
    rectangle at constant speed, its orientation fixed, then stops and holds still for
    a second. A performer of the ``JointTrajectoryTracker`` role drives it through the
    station's torque input.

    The tracker gets the arm's nominal model, but the simulated arm differs from it:

    - its joints have friction (``friction_scale`` times UFACTORY's values), which the
      default tracker does not compensate for;
    - it carries a payload (``payload_mass``) that is not in the tracker's model.

    With neither, the default tracker follows the path to a fraction of a millimeter.

    After a simulation, :py:meth:`metrics` reports how far the wrist strays from the
    path's shape (contour error) and from where it should be at each moment (tracking
    error), how far it swings out of the corners, how much it still moves after it
    should have stopped, and how far from the path's end it settles.

    The arm's friction and motor inertia are not measured values (see
    ``UF850Station``), so compare trackers with this production; do not read its
    errors as a real UF850's.

    *Parameters*

    path_plane: str, optional
        "vertical" (upright, facing the arm, tool pointing forward; the default) or
        "horizontal" (parallel to the table, tool pointing down).
    speed_scale: float, optional
        How fast to follow the path: 1 (the default) is 0.25 m/s. The whole motion is
        played faster or slower, so accelerations grow with its square.
    corner_radius: float, optional
        The tightest radius in the corners (m), by default 0.02.
    payload_mass: float, optional
        The mass (kg) of a cylinder on the flange, 8 cm wide and 10 cm long, by
        default 0. The tracker is not told about it. It has no collision geometry.
        The UF850 is rated for 5 kg.
    friction_scale: float, optional
        Scales the dry friction of every joint of the simulated arm, by default 1. Has
        no effect on Drake 1.59 and older, which do not simulate joint friction.
    start_configuration: list of floats, optional
        The arm's joint positions at the start. By default (None), the path's start.
    start_offset: float, optional
        Instead of ``start_configuration``: start every joint this far (rad) from the
        path's start, clipped to the joint limits. By default 0.
    servo_position_gain, servo_damping: list of 6 floats, optional
        The gains (N m/rad and N m s/rad) of the arm's own joint servo, for trackers
        that send it position commands (``PositionCommandTracker``, or any performer
        with a ``configure_servo(position_gain, damping, hold_time)`` method). By
        default (None), the tracker keeps its own. With other trackers they have no
        effect, and a warning says so.
    servo_hold_time: float, optional
        How long that servo holds each command (s). By default (None), the tracker
        keeps its own.
    time_step: float, optional
        The station's time step, by default 0.001 s.
    meshcat_port_number: int, optional
        The Meshcat port, by default 7001. None disables Meshcat.

    *Raises*

    ValueError
        If the arm cannot follow the path (a joint would pass its position or speed
        limit, or the arm would touch the table or itself), or cannot start where
        asked. Also for a negative ``payload_mass`` or ``friction_scale``.
    """

    path_noun = "corner_path"
    path_advice = "Use another path_plane."
    settle_time = DWELL_TIME
    monitor_period = 0.002  # at 0.5 m/s, a corner takes about 0.1 s

    @dataclass
    class Scenario(BaseScenario):
        """
        *Description*

        The path, its speed, and how the simulated arm differs from the tracker's
        model of it. The arm can follow the path everywhere in these ranges,
        but how well it does is up to the tracker: a soft servo misses it by centimeters.
        Strong servo gains need the suggested ``time_step`` (1 ms) or a shorter one. A
        servo that would be unstable along the path is refused when the production is
        built; at 4 ms, that includes the default one.
        """

        path_plane: str = param(
            ChoiceParam({plane.value: plane.value for plane in CornerPlane}),
            "vertical",
            description=(
                "horizontal: parallel to the table, tool pointing down. vertical: "
                "facing the arm, tool pointing forward."
            ),
            subject="robot",
        )
        speed_scale: float = param(
            FloatParam(0.2, 2.0),
            1.0,
            description="How fast to follow the path; 1 is 0.25 m/s.",
            subject="robot",
        )
        corner_radius: float = param(
            FloatParam(0.01, 0.05, "m"),
            0.02,
            description="The tightest radius of curvature in the corners.",
            subject="robot",
        )
        payload_mass: float = param(
            FloatParam(0.0, 5.0, "kg"),
            0.0,
            description=(
                "The mass of a cylinder on the arm's flange, which the tracker is "
                "not told about."
            ),
            subject="robot",
        )
        friction_scale: float = param(
            FloatParam(0.0, 3.0),
            1.0,
            description=(
                "Scales the dry friction of the simulated arm's joints; 1 is "
                "UFACTORY's values, 0 is none. Needs Drake 1.60 or later."
            ),
            subject="robot",
        )
        start_configuration: list = param(
            VectorParam(6, (-2.0 * np.pi,) * 6, (2.0 * np.pi,) * 6, "rad"),
            description=(
                "Joint positions of the arm at the start. None starts at the path's "
                "start (or start_offset from it)."
            ),
            subject="robot",
        )
        start_offset: float = param(
            FloatParam(0.0, 0.5, "rad"),
            0.0,
            description=(
                "How far every joint starts from the path's start, clipped to the "
                "joint limits. Ignored when start_configuration is given."
            ),
            subject="robot",
        )
        servo_position_gain: list = param(
            VectorParam(
                6,
                (1000, 1000, 600, 300, 100, 100),
                (2e4, 2e4, 1e4, 3e3, 2e3, 2e3),
                "N m/rad",
            ),
            description=(
                "The position gain of each joint of the arm's own servo, for trackers "
                "that send it position commands. None keeps the tracker's own (by "
                "default 3825, 3825, 2435, 1173, 383 and 383)."
            ),
            subject="robot",
        )
        servo_damping: list = param(
            VectorParam(6, (0.0,) * 6, (800, 800, 400, 120, 100, 100), "N m s/rad"),
            description=(
                "The velocity damping of each joint of that servo. None keeps the "
                "tracker's own (by default 0.05 s times the position gain)."
            ),
            subject="robot",
        )
        servo_hold_time: float = param(
            FloatParam(0.001, 0.02, "s"),
            description=(
                "How long that servo holds each command. None keeps the tracker's own "
                "(by default 0.004 s)."
            ),
            subject="robot",
        )
        time_step: float = time_step_param()

    @classmethod
    def suggested_simulation_settings(cls, scenario=None):
        """
        *Description*

        The time step suggested for the UFACTORY 850.
        """
        return {"time_step": SuggestedSetting(1e-3, "suggested for the UFACTORY 850")}

    def __init__(
        self,
        path_plane: str = "vertical",
        speed_scale: float = 1.0,
        corner_radius: float = 0.02,
        payload_mass: float = 0.0,
        friction_scale: float = 1.0,
        start_configuration: Optional[np.ndarray] = None,
        start_offset: float = 0.0,
        servo_position_gain: Optional[np.ndarray] = None,
        servo_damping: Optional[np.ndarray] = None,
        servo_hold_time: Optional[float] = None,
        time_step: float = 1e-3,
        meshcat_port_number: Optional[int] = 7001,
        **kwargs,
    ):
        super().__init__(**kwargs)
        if not 0 < speed_scale < np.inf:
            raise ValueError(
                f"speed_scale must be positive and finite; received {speed_scale}."
            )
        for name, value in [
            ("payload_mass", payload_mass),
            ("friction_scale", friction_scale),
        ]:
            if not 0 <= value < np.inf:
                raise ValueError(
                    f"{name} must be finite and not negative; received {value}."
                )

        self.payload_mass = float(payload_mass)
        self.friction_scale = float(friction_scale)
        self.speed_scale = float(speed_scale)
        self.servo_settings = {
            name: value
            for name, value in [
                ("position_gain", servo_position_gain),
                ("damping", servo_damping),
                ("hold_time", servo_hold_time),
            ]
            if value is not None
        }
        plane = CornerPlane(path_plane)
        self.path = CornerPathSpec(
            center=np.array(CENTERS[plane.value]),
            plane=plane,
            width=RECTANGLE_WIDTH,
            height=RECTANGLE_HEIGHT,
            corner_radius=float(corner_radius),
            speed=PROCESS_SPEED * self.speed_scale,
            ramp_time=PROCESS_RAMP_TIME / self.speed_scale,
        )

        station = UF850Station(
            time_step=time_step,
            meshcat_port_number=meshcat_port_number,
            use_built_in_arm_controller=False,
        )
        self.scale_friction(station)
        self.add_payload(station)
        self.set_up(
            arm_id="ufactory_uf850",
            arm_info=_UF850(),
            station=station,
            start_configuration=start_configuration,
            start_offset=start_offset,
        )

    def build_production(self, *args, **kwargs):
        """
        *Description*

        Passes the servo settings to the tracker, then builds the production.
        """
        if self.servo_settings:
            configurable = [p for p in self.performers if hasattr(p, "configure_servo")]
            for performer in configurable:
                performer.configure_servo(**self.servo_settings)
            if not configurable:
                warnings.warn(
                    "The servo settings of CornerTracking1 have no effect: no tracker "
                    "in the cast has a joint servo (see PositionCommandTracker).",
                    stacklevel=2,
                )
        return super().build_production(*args, **kwargs)

    def scale_friction(self, station: UF850Station):
        """
        *Description*

        Scales the joints' dry friction in the simulated plant only. The tracker's
        model keeps UFACTORY's values, for trackers that use them.
        """
        if not drake_simulates_joint_friction():
            return  # (the station has already warned)
        plant = station.plant
        for index in plant.GetJointIndices(station.arm):
            joint = plant.get_joint(index)
            if joint.num_velocities() == 1:
                joint.set_default_dry_friction(
                    self.friction_scale * joint.default_dry_friction()
                )

    def add_payload(self, station: UF850Station):
        """
        *Description*

        Welds the payload to the flange, in the simulated plant only.
        """
        if self.payload_mass == 0:
            return
        plant = station.plant
        payload = plant.AddRigidBody(
            "payload",
            plant.AddModelInstance("payload"),
            SpatialInertia.SolidCylinderWithMass(
                self.payload_mass, PAYLOAD_RADIUS, PAYLOAD_LENGTH, [0.0, 0.0, 1.0]
            ),
        )
        plant.RegisterVisualGeometry(
            payload,
            RigidTransform(),
            Cylinder(PAYLOAD_RADIUS, PAYLOAD_LENGTH),
            "payload",
            [0.85, 0.45, 0.10, 1.0],
        )
        plant.WeldFrames(
            plant.GetFrameByName(station.flange_frame_name, station.arm),
            payload.body_frame(),
            RigidTransform([0.0, 0.0, PAYLOAD_LENGTH / 2]),
        )

    def path_marks(self) -> np.ndarray:
        """Points about 1.6 cm apart along the path, in the arm's base frame (m)."""
        distances = np.linspace(0.0, self.path.length, 60, endpoint=False)
        return np.array([self.path.point(s) for s in distances])

    @property
    def path_center(self) -> np.ndarray:
        """The rectangle's center, in the arm's base frame (m)."""
        return self.path.center

    def make_reference(self) -> PathReference:
        """
        *Description*

        The joint trajectory along the path, by inverse kinematics.
        """
        plant = self.station.controller_plant
        try:
            joints = solve_corner_ik(
                self.path,
                plant,
                plant.GetFrameByName(self.arm_info.wrist_frame_name),
                q_seed=np.asarray(Q_SEEDS[self.path.plane.value]),
                base_frame=plant.GetFrameByName("base_link"),
            )
        except CornerIKError as error:
            raise ValueError(
                f"The {self.arm_id} cannot follow this path: {error}"
            ) from error
        return PathReference(joints, self.path.distance, self.path.duration)

    def describe_place(self, parameter: float) -> str:
        """The place on the path at this distance (m), in words."""
        return f"{parameter:.3f} m along it"

    def speed_advice(self, ratio: float) -> str:
        """The largest ``speed_scale`` that keeps every joint within its limit."""
        largest = np.floor(self.speed_scale / ratio * 0.999 * 100) / 100
        return f"Use a speed_scale of at most {largest:.2f}."

    def default_cameras(self) -> List[CameraSpec]:
        """
        *Description*

        An angled view of the arm and the path, and a view facing the path: from the
        front if it is upright, or from above if it is horizontal.
        """
        cameras = super().default_cameras()
        if self.path.plane is CornerPlane.kHorizontal:
            return cameras
        X = self.station.X_WorldBase
        center = X @ self.path.center
        front = CameraSpec.looking_at(
            "front",
            position=X @ (self.path.center + np.array([1.0, 0.0, 0.0])),
            target=center,
            width=720,
            height=720,
        )
        return [camera for camera in cameras if camera.name != "top"] + [front]

    @property
    def id(self) -> ProductionID:
        return ProductionID.kCornerTracking1

    def metrics(self) -> Dict[str, float]:
        """
        *Description*

        After a simulation, how well the wrist followed the path, and the execution
        metrics of :py:mod:`brom_drake.metrics`. ``CORNER_TRACKING1_METRICS`` says how
        to compare them. All of these are in meters:

        - Peak and RMS Contour Error: how far apart the path and the wrist's motion
          are, whenever the wrist got there. This is the error that a weld or a bead
          shows; being late does not count. Both look from both sides: how far the
          wrist strays from the path, and how far the path is from anywhere the wrist
          went, whichever is worse.
        - Peak and RMS Tracking Error: the wrist's distance from where it should be at
          that moment, during the motion. Being late counts here.
        - Corner Overshoot: how far the wrist swings outward in a corner or on the
          first half of the side after it, beyond the offsets it has on the sides
          before and after. A steady offset (such as sagging under a payload) counts
          very little, but one that changes along a side does: with the default
          tracker, friction alone gives 2 to 4 mm at any speed. So compare it between
          speeds, or with ``friction_scale=0``.
        - Residual Motion: during the dwell, how far the wrist still moves from where
          it settles, by swinging or by creeping. Arriving late does not count.
        - Final Position Error: how far from the path's end the wrist settles (its
          average position over the last 0.1 s).

        How to read them together:

        - Quote the tracking error next to the contour error, which cannot tell going
          back and forth, or around twice, from following the path once.
        - A tracker that corrects its sag during the dwell has more residual motion and
          a smaller final position error than one that does not.
        - Overshoot and residual motion mean little if the contour error shows that
          the wrist did not go all the way around.
        - With a start offset, the contour and tracking errors include the approach.
        - Errors below about 0.2 mm depend on the time step.
        """
        metrics = {}
        monitor = self.wrist_error_monitor
        if monitor is not None and monitor.errors:
            times, errors = np.array(monitor.times), np.array(monitor.errors)
            X_BaseWorld = self.station.X_WorldBase.inverse()
            points = np.array([X_BaseWorld @ p for p in monitor.measured_positions])
            moving = times <= self.path.duration
            deviation = measure_deviation(self.path, points)
            metrics = {
                "Corner: Peak Contour Error": float(
                    max(np.max(deviation.from_path), np.max(deviation.from_motion))
                ),
                "Corner: RMS Contour Error": self.rms_contour_error(deviation, points),
                "Corner: Peak Tracking Error": float(np.max(errors[moving])),
                "Corner: RMS Tracking Error": float(
                    np.sqrt(np.mean(errors[moving] ** 2))
                ),
                "Corner: Corner Overshoot": self.corner_overshoot(deviation, times),
            }
            if not np.all(moving):
                metrics.update(self.dwell_metrics(times[~moving], points[~moving]))
        metrics.update(two_level_metrics(monitor=self.execution_monitor))
        return metrics

    @staticmethod
    def rms_contour_error(deviation: PathDeviation, points: np.ndarray) -> float:
        """
        *Description*

        The larger of two RMS distances (m): of the path from the wrist's motion, over
        points evenly spaced along the path, and of the wrist from the path, weighted
        by how far it moved (so that standing still, as in the dwell, counts little).
        """
        moved = np.linalg.norm(np.diff(points, axis=0), axis=1)
        weights = np.append(moved, 0.0) + np.append(0.0, moved)
        squares = [np.mean(deviation.from_motion**2)]
        if np.sum(weights) > 0:
            squares.append(np.average(deviation.from_path**2, weights=weights))
        return float(np.sqrt(max(squares)))

    def corner_overshoot(self, deviation: PathDeviation, times: np.ndarray) -> float:
        """
        *Description*

        The largest swing outward (m) in a corner or on the first half of the side
        after it, beyond the offset expected there. Each side's offset is measured on
        its second half. Part of the way through a corner, a constant offset shows as
        a mix of the offsets on the sides before and after it.
        """
        place, outward = deviation.distances, deviation.outward
        # Leave out the approach, whose nearest points can be anywhere on the path
        first_middle = 0.5 * self.path.corners[0, 0]
        reached = [self.path.distance(t)[0] >= first_middle for t in times]

        starts = np.append(0.0, self.path.corners[:, 1])
        ends = np.append(self.path.corners[:, 0], self.path.length)
        middles = 0.5 * (starts + ends)
        offsets = [
            _mean_over_distance(place[on_side], outward[on_side])
            for on_side in (
                reached & (place >= middle) & (place <= end)
                for middle, end in zip(middles, ends)
            )
        ]

        overshoot = 0.0
        for k, corner_start in enumerate(self.path.corners[:, 0]):
            window = reached & (place >= corner_start) & (place < middles[k + 1])
            if np.any(window):
                turned = np.clip(
                    deviation.headings[window] - k * np.pi / 2, 0.0, np.pi / 2
                )
                expected = np.cos(turned) * offsets[k] + np.sin(turned) * offsets[k + 1]
                overshoot = max(overshoot, float(np.max(outward[window] - expected)))
        return overshoot

    def dwell_metrics(self, times: np.ndarray, points: np.ndarray) -> Dict[str, float]:
        """
        *Description*

        The metrics of the dwell, from the times (s) and the wrist's positions in the
        arm's base frame (m) during it.
        """
        goal = self.path.point(self.path.length)
        settled = np.mean(points[times >= times[-1] - FINAL_TIME], axis=0)
        # The second half of the path, moved to end where the wrist settles: a wrist that
        # is only late stays on it, and one that swings leaves it (or passes its end).
        # (On the whole path, passing the end would look like starting another lap.)
        places = np.linspace(0.5 * self.path.length, self.path.length, 601)
        last_half = np.array([self.path.point(s) for s in places]) + settled - goal
        nearest, _ = nearest_on_polyline(points, last_half)
        return {
            "Corner: Residual Motion": float(
                np.max(np.linalg.norm(points - nearest, axis=1))
            ),
            "Corner: Final Position Error": float(np.linalg.norm(settled - goal)),
        }


#: How to compare every metric CornerTracking1 reports (Saphira's format)
CORNER_TRACKING1_METRICS = {
    **CORNER_METRIC_DEFINITIONS,
    **{k: v for k, v in METRIC_DEFINITIONS.items() if k.startswith("Execution:")},
}
