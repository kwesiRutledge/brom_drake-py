"""
Plans the arm's motion for each state of a pick-and-place script.

The grasp plan and the placement plan give the key configurations
(pre-grasp, grasp, lift, pre-place, place, retreat). ``plan_pick_and_place_motions``
joins them:

- the two long moves (start to pre-grasp, and lift to pre-place with the
  object in the gripper) use the planning algorithm you pass in
  (e.g., ``BidirectionalRRTConnectPlanner.plan``), and its path is kept as
  it is, so the motion shows how well the planner did. To trade that for
  shorter, more reliable motions, wrap the algorithm in
  ``with_shortcuts`` (a straight line when it is clear, otherwise the
  algorithm's path with a shortcut pass), or use
  ``rrt_connect_with_shortcuts``;
- the short moves near the object (grasp, lift, place, retreat) are straight
  lines in joint space;
- the gripper closes and opens while the arm holds still.

Each path is timed so that every joint starts and stops at rest at each
waypoint (a smoothstep per segment), so the arm stays on the checked
straight segments between waypoints. Before timing, waypoints on a straight
line between their neighbours are merged (``merge_collinear_waypoints``), so
the arm stops only where the path turns.
"""

import time
from dataclasses import dataclass, field
from typing import Callable, Dict, Optional, Protocol

import numpy as np
from pydrake.all import PiecewisePolynomial, RigidTransform

# Internal Imports
from brom_drake.motion_planning.algorithms.rrt.bidirectional_connect import (
    BidirectionalRRTConnectPlanner,
    BidirectionalRRTConnectPlannerConfig,
    BiRRTConnectSamplingProbabilities,
)
from brom_drake.motion_planning.paths import merge_collinear_waypoints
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

    def gripper_pose(self, q_arm: np.ndarray) -> RigidTransform: ...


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
        The waypoints (one per row) of each state's arm motion, as planned
        (for the long moves, the planning algorithm's own path).

    planning_time: float
        How long (s) planning took.

    path_clearance: Dict[PickAndPlaceScriptState, float]
        For each long move, the smallest clearance from the scene along its
        path (checked every ``check_step`` radians).

    timed_paths: Dict[PickAndPlaceScriptState, np.ndarray]
        The waypoints the arm stops at: each path with its collinear
        waypoints merged.

    carry_tilt: float
        The largest angle (rad) the held object tilts during the carrying
        move (``kPrePlace``), from its orientation at the lift (checked every
        ``check_step`` radians).
    """

    motions: Dict[PickAndPlaceScriptState, PhaseMotion]
    paths: Dict[PickAndPlaceScriptState, np.ndarray]
    planning_time: float
    path_clearance: Dict[PickAndPlaceScriptState, float] = field(default_factory=dict)
    timed_paths: Dict[PickAndPlaceScriptState, np.ndarray] = field(default_factory=dict)
    carry_tilt: float = 0.0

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
    merge_tolerance: float = 1e-8,
    max_object_tilt: Optional[float] = np.deg2rad(5.0),
    carry_planning_algorithm: Optional[PlanningAlgorithm] = None,
) -> PickAndPlaceMotionPlan:
    """
    *Description*

    Plans the arm's motion for each state of a pick-and-place script
    (see the module's description).

    For the move to the pre-grasp configuration, the object (at rest at the
    production's ``X_WorldObject``) is an obstacle. For the move to the
    pre-place configuration, the object moves with the gripper, held as the
    grasp holds it, and must keep clear of the scene and stay within
    ``max_object_tilt`` of its orientation at the lift (a box held by
    friction slips out of a gripper that tilts it).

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
        ``collision_margin`` to the scene (and, for the carrying move, when
        the object tilts more than ``max_object_tilt``). Its path is used as
        it is; wrap it in ``with_shortcuts`` for straight lines and a
        shortcut pass.

    speeds: MotionSpeeds, optional
        How fast to move, by default ``MotionSpeeds()``.

    collision_margin: float, optional
        The smallest clearance (m) allowed along the long moves, by default 5 mm.

    check_step: float, optional
        How finely (rad, the largest joint change) ``path_clearance`` is
        checked along each long move, by default 0.02.

    merge_tolerance: float, optional
        The ``tolerance`` (rad) of ``merge_collinear_waypoints``, used on each
        path before it is timed, by default 1e-8 (only waypoints on one line
        up to rounding error are merged, so the path keeps its shape). A
        larger value means fewer stops, but the timed path moves away from
        the checked one, and ``path_clearance`` does not see the change.

    max_object_tilt: float, optional
        The largest angle (rad) the held object may tilt during the carrying
        move, by default 5 degrees; None for no limit. The tilt is the
        angle between the world's vertical as seen from the gripper (and so
        from the held object) and the same direction at the lift: turning
        about the vertical is not tilting, whichever way the object lies.
        (With a top-down grasp of the sugar box, RRT-Connect carries that
        tilted it 10 to 15 degrees let it slip out of the gripper.)

    carry_planning_algorithm: PlanningAlgorithm, optional
        Plans the carrying move (lift to pre-place configuration) instead of
        ``planning_algorithm``, e.g., a planner suited to keeping the object
        upright. By default (None), ``planning_algorithm`` plans both long
        moves.

    *Returns*

    plan: PickAndPlaceMotionPlan
        The motions.

    *Raises*

    RuntimeError
        If the planning algorithm finds no path for a move (the message
        names the move).

    ValueError
        If the pre-place configuration itself tilts the object more than
        ``max_object_tilt`` (no carrying move could then reach it).
    """
    t_begin = time.time()
    speeds = MotionSpeeds() if speeds is None else speeds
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

    up_at_lift = _vertical_in_gripper(production, grasp_plan.q_lift)

    def carry_tilt(q: np.ndarray) -> float:
        up = _vertical_in_gripper(production, q)
        return float(np.arccos(np.clip(up @ up_at_lift, -1.0, 1.0)))

    if max_object_tilt is not None:
        goal_tilt = carry_tilt(placement_plan.q_pre_place)
        if goal_tilt > max_object_tilt:
            raise ValueError(
                f"The pre-place configuration tilts the object "
                f"{np.degrees(goal_tilt):.1f} degrees from its orientation at "
                f"the lift, more than max_object_tilt "
                f"({np.degrees(max_object_tilt):.1f} degrees). Raise "
                f"max_object_tilt, or pass None for no limit."
            )

    def held_is_invalid(q: np.ndarray) -> bool:
        if held_clearance(q) < collision_margin:
            return True
        return max_object_tilt is not None and carry_tilt(q) > max_object_tilt

    def free_is_invalid(q: np.ndarray) -> bool:
        return free_clearance(q) < collision_margin

    def plan_long_move(
        name: str,
        q_start: np.ndarray,
        q_goal: np.ndarray,
        in_collision: Callable[[np.ndarray], bool],
        algorithm: PlanningAlgorithm,
    ) -> np.ndarray:
        try:
            result = algorithm(np.array(q_start), np.array(q_goal), in_collision)
            path = planning_result_to_array(result)
        except RuntimeError as error:
            raise RuntimeError(f"The planner found no path for {name}.") from error
        return (
            np.vstack([q_start, path[1:-1], q_goal])
            if len(path) >= 2
            else np.vstack([q_start, q_goal])
        )

    q_start = np.asarray(production.start_configuration, dtype=float)
    q_approach = [np.asarray(q, dtype=float) for q in grasp_plan.q_approach]
    q_pre_grasp, q_grasp = q_approach[-2], q_approach[-1]

    to_first_approach = plan_long_move(
        "the move to the pre-grasp configuration",
        q_start,
        q_approach[0],
        free_is_invalid,
        planning_algorithm,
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
            "the move to the pre-place configuration",
            grasp_plan.q_lift,
            placement_plan.q_pre_place,
            held_is_invalid,
            carry_planning_algorithm or planning_algorithm,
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

    timed_paths = {
        state: merge_collinear_waypoints(path, merge_tolerance)
        for state, path in paths.items()
    }
    motions = {S.kSettling: PhaseMotion.hold(q_start, 0.0)}
    for state, path in timed_paths.items():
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
        timed_paths=timed_paths,
        carry_tilt=max(
            carry_tilt(q)
            for a, b in zip(paths[S.kPrePlace][:-1], paths[S.kPrePlace][1:])
            for q in _segment_points(a, b, check_step)
        ),
    )


def with_shortcuts(
    planning_algorithm: PlanningAlgorithm,
    try_straight_line: bool = True,
    shortcut_iterations: int = 200,
    check_step: float = 0.02,
    seed: int = 0,
) -> PlanningAlgorithm:
    """
    *Description*

    Wraps a planning algorithm so that it returns shorter paths: a straight
    line in joint space when that line is clear, otherwise the algorithm's
    path after a shortcut pass (runs of waypoints replaced by clear straight
    segments).

    This makes pick-and-place runs faster and more likely to succeed, but
    the motion no longer shows how well the algorithm itself did, so
    ``plan_pick_and_place_motions`` does not do it unless you ask::

        planner = BidirectionalRRTConnectPlanner(arm, plant, scene_graph)
        production.easy_cast_and_build(with_shortcuts(planner.plan), grasp_fn)

    *Parameters*

    planning_algorithm: PlanningAlgorithm
        The algorithm to wrap, e.g., ``BidirectionalRRTConnectPlanner.plan``.

    try_straight_line: bool, optional
        Whether to return the straight line, without calling the algorithm,
        when it is clear, by default True.

    shortcut_iterations: int, optional
        How many shortcuts to try on the algorithm's path, by default 200
        (0 keeps its path as it is).

    check_step: float, optional
        How finely (rad, the largest joint change) a straight segment is
        checked for collisions, by default 0.02.

    seed: int, optional
        The seed for the shortcut pass, by default 0.

    *Returns*

    planning_algorithm: PlanningAlgorithm
        The wrapped algorithm. It returns the path as an array (one waypoint
        per row) and has an attribute ``calls``, a list with one entry per
        call: True if the wrapped algorithm was called, False if the
        straight line was used.
    """
    rng = np.random.default_rng(seed)
    calls = []

    def plan(q_start, q_goal, in_collision):
        q_start, q_goal = np.asarray(q_start), np.asarray(q_goal)
        if try_straight_line and _segment_is_free(
            q_start, q_goal, in_collision, check_step
        ):
            calls.append(False)
            return np.vstack([q_start, q_goal])
        calls.append(True)
        path = planning_result_to_array(
            planning_algorithm(q_start, q_goal, in_collision)
        )
        if shortcut_iterations > 0:
            path = _shortcut(path, in_collision, check_step, shortcut_iterations, rng)
        return path

    plan.calls = calls
    return plan


def rrt_connect_with_shortcuts(
    production,
    sample_opposite_tree: float = 0.5,
    random_seed: int = 23,
    **shortcut_options,
) -> PlanningAlgorithm:
    """
    *Description*

    A planning algorithm made for getting pick-and-place runs to work, not
    for measuring a planner: RRT-Connect, biased strongly toward connecting
    its two trees (and so toward the goal), wrapped in ``with_shortcuts``.

    *Parameters*

    production:
        A production with ``arm``, ``plant`` and ``scene_graph`` (e.g.,
        ``WarehouseLogistics1``), its plant finalized.

    sample_opposite_tree: float, optional
        How often RRT-Connect steers toward the other tree instead of a
        random configuration, by default 0.5 (RRT-Connect's own default is
        0.1).

    random_seed: int, optional
        RRT-Connect's seed, by default 23.

    shortcut_options:
        Passed to ``with_shortcuts`` (``try_straight_line``,
        ``shortcut_iterations``, ``check_step``, ``seed``).

    *Returns*

    planning_algorithm: PlanningAlgorithm
        Pass it to ``easy_cast_and_build`` or ``plan_pick_and_place_motions``.
    """
    planner = BidirectionalRRTConnectPlanner(
        production.arm,
        production.plant,
        production.scene_graph,
        config=BidirectionalRRTConnectPlannerConfig(
            probabilities=BiRRTConnectSamplingProbabilities(
                sample_opposite_tree=sample_opposite_tree
            ),
            random_seed=random_seed,
        ),
    )
    return with_shortcuts(planner.plan, **shortcut_options)


# ----------------------------------------------------------------------
# Helpers
# ----------------------------------------------------------------------


def _vertical_in_gripper(
    production: MotionPlanningProduction, q_arm: np.ndarray
) -> np.ndarray:
    """The world's +z axis in the gripper's frame, with the arm at ``q_arm``."""
    return production.gripper_pose(q_arm).rotation().matrix()[2, :]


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
