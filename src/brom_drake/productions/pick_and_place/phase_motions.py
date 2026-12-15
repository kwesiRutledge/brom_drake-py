"""
Plans the arm's motion for each state of a pick-and-place script.

The grasp plan and the placement plan give the key configurations
(pre-grasp, grasp, lift, pre-place, place, retreat). ``plan_pick_and_place_motions``
joins them:

- the two long moves (start to pre-grasp, and lift to pre-place with the
  object in the gripper) are straight lines in joint space when those are
  clear of the scene; otherwise they use the planning algorithm you pass in
  (e.g., ``BidirectionalRRTConnectPlanner.plan``), then a shortcut pass;
- the short moves near the object (grasp, lift, place, retreat) are straight
  lines in joint space;
- the gripper closes and opens while the arm holds still.

Each path is timed so that every joint starts and stops at rest at each
waypoint (a smoothstep per segment), so the arm stays on the checked
straight segments between waypoints.
"""

import time
from dataclasses import dataclass, field
from typing import Callable, Dict, Optional, Protocol

import numpy as np
from pydrake.all import PiecewisePolynomial, RigidTransform

# Internal Imports
from brom_drake.motion_planning.systems.open_loop_dispensers.pick_and_place_dispenser import (
    PhaseMotion,
)
from brom_drake.motion_planning.systems.prototypical_planner import (
    planning_result_to_array,
)
from brom_drake.productions.pick_and_place.grasp_to_arm import GraspPlan
from brom_drake.productions.pick_and_place.placement_to_arm import PlacementPlan
from brom_drake.productions.types.pick_and_place.script import (
    PickAndPlaceScriptState,
)

#: A planning algorithm: (q_start, q_goal, collision check) -> plan, where
#: the collision check returns True for a configuration in collision.
PlanningAlgorithm = Callable[
    [np.ndarray, np.ndarray, Callable[[np.ndarray], bool]], object
]

S = PickAndPlaceScriptState


class MotionPlanningProduction(Protocol):
    """Interface needed by ``plan_pick_and_place_motions``."""

    X_WorldObject: RigidTransform

    @property
    def start_configuration(self) -> np.ndarray: ...

    def scene_clearance(
        self,
        q_arm: np.ndarray,
        X_WorldObject: Optional[RigidTransform] = None,
        X_GripperObject: Optional[RigidTransform] = None,
        object_is_obstacle: bool = False,
        max_distance: float = 1.0,
    ) -> float: ...


@dataclass
class MotionSpeeds:
    """
    *Description*

    How fast the arm moves (rad/s, the fastest joint's average speed over a
    segment) and how long the gripper takes to close or open.

    *Attributes*

    free: float
        For the move to the pre-grasp configuration, by default 0.6.

    held: float
        For the move to the pre-place configuration with the object in the
        gripper, by default 0.4 (slower, so the object does not slip).

    near_object: float
        For the short straight moves near the object, by default 0.2.

    gripper_time: float
        How long (s) the gripper command takes to close or open, by default 0.6.

    min_segment_time: float
        The shortest time (s) for a segment, by default 0.3.
    """

    free: float = 0.6
    held: float = 0.4
    near_object: float = 0.2
    gripper_time: float = 0.6
    min_segment_time: float = 0.3


@dataclass
class PickAndPlaceMotionPlan:
    """
    *Description*

    The motion of each state of a pick-and-place script.

    *Attributes*

    motions: Dict[PickAndPlaceScriptState, PhaseMotion]
        The motion for each state that moves (and ``kSettling``, which holds
        the start configuration).

    paths: Dict[PickAndPlaceScriptState, np.ndarray]
        The waypoints (one per row) of each state's arm motion.

    planning_time: float
        How long (s) planning took.

    path_clearance: Dict[PickAndPlaceScriptState, float]
        For each long move, the smallest clearance from the scene along its
        path (checked every ``check_step`` radians).

    used_planner: Dict[PickAndPlaceScriptState, bool]
        For each long move, whether it needed the planning algorithm (False
        if the straight line was clear).
    """

    motions: Dict[PickAndPlaceScriptState, PhaseMotion]
    paths: Dict[PickAndPlaceScriptState, np.ndarray]
    planning_time: float
    path_clearance: Dict[PickAndPlaceScriptState, float] = field(default_factory=dict)
    used_planner: Dict[PickAndPlaceScriptState, bool] = field(default_factory=dict)

    @property
    def durations(self) -> Dict[PickAndPlaceScriptState, float]:
        """The duration (s) of each state's motion."""
        return {state: motion.duration for state, motion in self.motions.items()}

    @property
    def path_length(self) -> float:
        """The total length of the arm's paths in joint space (rad)."""
        return float(
            sum(
                np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))
                for path in self.paths.values()
            )
        )


def plan_pick_and_place_motions(
    production: MotionPlanningProduction,
    grasp_plan: GraspPlan,
    placement_plan: PlacementPlan,
    planning_algorithm: PlanningAlgorithm,
    speeds: Optional[MotionSpeeds] = None,
    collision_margin: float = 0.005,
    check_step: float = 0.02,
    shortcut_iterations: int = 200,
    seed: int = 0,
    try_straight_line: bool = True,
) -> PickAndPlaceMotionPlan:
    """
    *Description*

    Plans the arm's motion for each state of a pick-and-place script
    (see the module's description).

    For the move to the pre-grasp configuration, the object (at rest at the
    production's ``X_WorldObject``) is an obstacle. For the move to the
    pre-place configuration, the object moves with the gripper, held as the
    grasp holds it, and must keep clear of the scene.

    *Parameters*

    production: MotionPlanningProduction
        A production such as ``WarehouseLogistics1``.

    grasp_plan: GraspPlan
        The grasp's configurations.

    placement_plan: PlacementPlan
        The placement's configurations.

    planning_algorithm: PlanningAlgorithm
        Plans the two long moves, e.g., ``BidirectionalRRTConnectPlanner.plan``.
        Its collision check returns True when a configuration is closer than
        ``collision_margin`` to the scene.

    speeds: MotionSpeeds, optional
        How fast to move, by default ``MotionSpeeds()``.

    collision_margin: float, optional
        The smallest clearance (m) allowed along the long moves, by default 5 mm.

    check_step: float, optional
        How finely (rad, the largest joint change) the shortcut pass checks
        a segment, by default 0.02.

    shortcut_iterations: int, optional
        How many shortcuts to try per long move, by default 200.

    seed: int, optional
        The seed for the shortcut pass, by default 0.

    try_straight_line: bool, optional
        Whether to use a straight line for a long move when it is clear (checked
        every ``check_step`` radians), by default True. If False, the planning
        algorithm plans both long moves.

    *Returns*

    plan: PickAndPlaceMotionPlan
        The motions.

    *Raises*

    RuntimeError
        If the planning algorithm finds no path for a move (the message
        names the move).
    """
    t_begin = time.time()
    speeds = MotionSpeeds() if speeds is None else speeds
    rng = np.random.default_rng(seed)
    grasp_command = float(np.asarray(grasp_plan.grasp_gripper_command).ravel()[0])
    X_GripperObject = grasp_plan.X_ObjectGripper_grasp.inverse()
    max_distance = collision_margin + 0.05

    def free_clearance(q: np.ndarray) -> float:
        return production.scene_clearance(
            q,
            X_WorldObject=production.X_WorldObject,
            object_is_obstacle=True,
            max_distance=max_distance,
        )

    def held_clearance(q: np.ndarray) -> float:
        return production.scene_clearance(
            q, X_GripperObject=X_GripperObject, max_distance=max_distance
        )

    used_planner = {}

    def plan_long_move(
        state, name: str, q_start: np.ndarray, q_goal: np.ndarray, clearance_fn
    ) -> np.ndarray:
        def in_collision(q: np.ndarray) -> bool:
            return clearance_fn(q) < collision_margin

        used_planner[state] = False
        if try_straight_line and _segment_is_free(
            q_start, q_goal, in_collision, check_step
        ):
            return np.vstack([q_start, q_goal])
        used_planner[state] = True
        try:
            result = planning_algorithm(
                np.array(q_start), np.array(q_goal), in_collision
            )
            path = planning_result_to_array(result)
        except RuntimeError as error:
            raise RuntimeError(f"The planner found no path for {name}.") from error
        path = (
            np.vstack([q_start, path[1:-1], q_goal])
            if len(path) >= 2
            else np.vstack([q_start, q_goal])
        )
        return _shortcut(path, in_collision, check_step, shortcut_iterations, rng)

    q_start = np.asarray(production.start_configuration, dtype=float)
    q_approach = [np.asarray(q, dtype=float) for q in grasp_plan.q_approach]
    q_pre_grasp, q_grasp = q_approach[-2], q_approach[-1]

    to_first_approach = plan_long_move(
        S.kPreGrasp,
        "the move to the pre-grasp configuration",
        q_start,
        q_approach[0],
        free_clearance,
    )
    paths = {
        S.kPreGrasp: (
            np.vstack([to_first_approach, *q_approach[1:-1]])
            if len(q_approach) > 2
            else to_first_approach
        ),
        S.kGrasp: np.vstack([q_pre_grasp, q_grasp]),
        S.kPostGrasp: np.vstack([q_grasp, grasp_plan.q_lift]),
        S.kPrePlace: plan_long_move(
            S.kPrePlace,
            "the move to the pre-place configuration",
            grasp_plan.q_lift,
            placement_plan.q_pre_place,
            held_clearance,
        ),
        S.kPlace: np.vstack([placement_plan.q_pre_place, placement_plan.q_place]),
        S.kPostPlace: np.vstack([placement_plan.q_place, placement_plan.q_retreat]),
    }

    path_speeds = {
        S.kPreGrasp: speeds.free,
        S.kGrasp: speeds.near_object,
        S.kPostGrasp: speeds.near_object,
        S.kPrePlace: speeds.held,
        S.kPlace: speeds.near_object,
        S.kPostPlace: speeds.near_object,
    }
    path_grippers = {
        S.kPreGrasp: 0.0,
        S.kGrasp: 0.0,
        S.kPostGrasp: grasp_command,
        S.kPrePlace: grasp_command,
        S.kPlace: grasp_command,
        S.kPostPlace: 0.0,
    }

    motions = {S.kSettling: PhaseMotion.hold(q_start, 0.0)}
    for state, path in paths.items():
        motions[state] = PhaseMotion(
            q_trajectory=_timed_path(path, path_speeds[state], speeds.min_segment_time),
            gripper_trajectory=_constant(path_grippers[state]),
        )
    motions[S.kGraspClosing] = PhaseMotion(
        q_trajectory=_held(q_grasp, speeds.gripper_time),
        gripper_trajectory=_ramp(0.0, grasp_command, speeds.gripper_time),
    )
    motions[S.kReleasing] = PhaseMotion(
        q_trajectory=_held(placement_plan.q_place, speeds.gripper_time),
        gripper_trajectory=_ramp(grasp_command, 0.0, speeds.gripper_time),
    )

    path_clearance = {
        S.kPreGrasp: _path_clearance(paths[S.kPreGrasp], free_clearance, check_step),
        S.kPrePlace: _path_clearance(paths[S.kPrePlace], held_clearance, check_step),
    }

    return PickAndPlaceMotionPlan(
        motions=motions,
        paths=paths,
        planning_time=time.time() - t_begin,
        path_clearance=path_clearance,
        used_planner=used_planner,
    )


# ----------------------------------------------------------------------
# Helpers
# ----------------------------------------------------------------------


def _segment_points(a: np.ndarray, b: np.ndarray, step: float) -> np.ndarray:
    n = max(1, int(np.ceil(np.max(np.abs(b - a)) / step)))
    return a + np.linspace(0.0, 1.0, n + 1)[:, None] * (b - a)


def _segment_is_free(a, b, in_collision, step) -> bool:
    return not any(in_collision(q) for q in _segment_points(a, b, step)[1:-1])


def _shortcut(
    path: np.ndarray,
    in_collision: Callable[[np.ndarray], bool],
    step: float,
    iterations: int,
    rng: np.random.Generator,
) -> np.ndarray:
    """Randomly replaces runs of waypoints with straight segments that are free."""
    path = [np.array(q) for q in path]
    for _ in range(iterations):
        if len(path) <= 2:
            break
        i, j = sorted(rng.choice(len(path), size=2, replace=False))
        if j - i < 2:
            continue
        if _segment_is_free(path[i], path[j], in_collision, step):
            path = path[: i + 1] + path[j:]
    return np.array(path)


def _path_clearance(path: np.ndarray, clearance_fn, step: float) -> float:
    return float(
        min(
            clearance_fn(q)
            for a, b in zip(path[:-1], path[1:])
            for q in _segment_points(a, b, step)
        )
    )


def _timed_path(
    path: np.ndarray, speed: float, min_segment_time: float
) -> PiecewisePolynomial:
    """
    Times a path so the arm stops at every waypoint: each segment is a cubic
    with zero velocity at both ends (a smoothstep along the straight
    segment, peak speed 1.5x the average), taking ``max|dq| / speed``
    seconds (at least ``min_segment_time``).
    """
    if len(path) == 1:
        path = np.vstack([path, path])
    times = [0.0]
    for a, b in zip(path[:-1], path[1:]):
        times.append(
            times[-1] + max(min_segment_time, float(np.max(np.abs(b - a))) / speed)
        )
    return PiecewisePolynomial.CubicHermite(
        times, np.asarray(path, dtype=float).T, np.zeros((path.shape[1], len(times)))
    )


def _held(q: np.ndarray, duration: float) -> PiecewisePolynomial:
    q = np.asarray(q, dtype=float).reshape(-1, 1)
    return PiecewisePolynomial.FirstOrderHold([0.0, duration], np.hstack([q, q]))


def _constant(value: float) -> PiecewisePolynomial:
    return PiecewisePolynomial.ZeroOrderHold([0.0, 1e-3], np.array([[value, value]]))


def _ramp(start: float, end: float, duration: float) -> PiecewisePolynomial:
    """From ``start`` to ``end`` over ``duration`` (a smoothstep)."""
    return PiecewisePolynomial.CubicHermite(
        [0.0, duration], np.array([[start, end]]), np.zeros((1, 2))
    )
