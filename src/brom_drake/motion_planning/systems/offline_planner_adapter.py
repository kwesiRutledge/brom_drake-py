"""
Description:
    Lets an offline planning algorithm (e.g., RRT-Connect) fill the OnlineMotionPlanner
    role: it plans once, times the path, then plays the timed path to the tracker.
"""

from typing import Callable, Tuple

import numpy as np
from pydrake.common.value import AbstractValue
from pydrake.multibody.optimization import CalcGridPointsOptions, Toppra
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import ModelInstanceIndex
from pydrake.trajectories import (
    CompositeTrajectory,
    PathParameterizedTrajectory,
    PiecewisePolynomial,
    Trajectory,
)
from pydrake.systems.framework import BasicVector, Context, LeafSystem, State

from brom_drake.motion_planning.systems.prototypical_planner import (
    planning_result_to_array,
)
from brom_drake.utils.constants import MotionPlanningResult

DEFAULT_VELOCITY_LIMIT = 1.0  # rad/s, used where the plant has no finite limit
DEFAULT_ACCELERATION_LIMIT = 2.0  # rad/s^2, used where the plant has no finite limit

MAX_TIMING_ATTEMPTS = 5
LIMIT_TOLERANCE = 1e-3  # relative

PlanningAlgorithm = Callable[
    [np.ndarray, np.ndarray, Callable[[np.ndarray], bool]], MotionPlanningResult
]


def straight_line_planner(
    q_start: np.ndarray, q_goal: np.ndarray, collision_check=None
) -> np.ndarray:
    """
    *Description*

    A "planner" that goes straight from the start to the goal in joint space. It
    ignores obstacles, so it is only a default for scenes without any.
    """
    return np.vstack([q_start, q_goal])


def time_path(
    waypoints: np.ndarray,
    plant: MultibodyPlant,
    velocity_limits: np.ndarray,
    acceleration_limits: np.ndarray,
    start_time: float = 0.0,
) -> Trajectory:
    """
    *Description*

    Turns waypoints (one configuration per row) into the fastest trajectory that
    passes through all of them, starts and ends at rest, and keeps every joint within
    its velocity and acceleration limits (Drake's TOPPRA). Between waypoints, the path
    is a shape-preserving cubic, so each joint stays between its values at the two
    waypoints and never overshoots.

    *Parameters*

    waypoints: np.ndarray
        A (number of waypoints) x n array.
    plant: MultibodyPlant
        A plant whose positions are exactly the n joints (e.g., a station's
        controller plant).
    velocity_limits, acceleration_limits: np.ndarray
        Symmetric limits for each joint (size n).
    start_time: float, optional
        When the trajectory starts. Lets timed legs be joined end to end in a
        Drake CompositeTrajectory.
    """
    # Repeated waypoints do not move the arm; drop them so the path parameter grows.
    keep = np.concatenate(
        [[True], np.linalg.norm(np.diff(waypoints, axis=0), axis=1) > 1e-9]
    )
    waypoints = waypoints[keep]
    if len(waypoints) == 1:
        return PiecewisePolynomial(waypoints[0].reshape(-1, 1))

    # Parametrize the path by distance travelled, from 0 to 1
    distances = np.concatenate(
        [[0.0], np.cumsum(np.linalg.norm(np.diff(waypoints, axis=0), axis=1))]
    )
    path = PiecewisePolynomial.CubicShapePreserving(
        distances / distances[-1], waypoints.T, zero_end_point_derivatives=True
    )

    # TOPPRA only enforces the limits at its grid points, and can exceed them in
    # between. Check the result densely and, if needed, re-solve with tighter limits.
    grid = Toppra.CalcGridPoints(path, CalcGridPointsOptions())
    scale = 1.0
    for _ in range(MAX_TIMING_ATTEMPTS):
        toppra = Toppra(path, plant, grid)
        toppra.AddJointVelocityLimit(-scale * velocity_limits, scale * velocity_limits)
        toppra.AddJointAccelerationLimit(
            -scale * acceleration_limits, scale * acceleration_limits
        )
        time_scaling = toppra.SolvePathParameterization()
        if time_scaling is None:
            raise RuntimeError("TOPPRA could not time the path within the limits.")
        time_scaling.shiftRight(start_time)
        trajectory = PathParameterizedTrajectory(path, time_scaling)

        times = np.linspace(start_time, trajectory.end_time(), 20 * len(grid))
        overshoot = max(
            np.max(np.abs(trajectory.EvalDerivative(t, 1).ravel()) / velocity_limits)
            for t in times
        )
        overshoot = max(
            overshoot,
            max(
                np.max(
                    np.abs(trajectory.EvalDerivative(t, 2).ravel())
                    / acceleration_limits
                )
                for t in times
            ),
        )
        if overshoot <= 1.0 + LIMIT_TOLERANCE:
            return trajectory
        scale *= 0.98 / overshoot
    raise RuntimeError("Could not time the path within the joint limits.")


class OfflinePlannerAdapter(LeafSystem):
    """
    *Description*

    A performer of the OnlineMotionPlanner role that wraps any offline planning
    algorithm. When the simulation starts, it plans from the arm's measured position
    through each of the upcoming goals in order (one planning call per goal), times
    each leg within the joint limits (see :py:func:`time_path`), and then sends the
    timed legs to the tracker. The arm comes to rest at every goal. It never
    replans. If any leg fails, it holds the arm where it started and reports it on
    "planning_succeeded".

    The goals arrive on the abstract "goal_configurations" port as a
    (number of goals) x n array, next goal first; a single goal may be a vector.

    *Parameters*

    plant: MultibodyPlant
        A plant whose positions are exactly the arm's joints (e.g., a station's
        controller plant). Used for timing and for the default joint limits.
    planning_algorithm: callable, optional
        Called as ``planning_algorithm(q_start, q_goal, collision_check)``; returns
        any result that :py:func:`planning_result_to_array` accepts (e.g., an RRT
        planner's ``plan`` method). Defaults to :py:func:`straight_line_planner`.
    collision_check: callable, optional
        ``collision_check(q)`` is True when q is in collision. It is passed to the
        planning algorithm. Defaults to "never in collision".
    velocity_limits, acceleration_limits: np.ndarray, optional
        Symmetric limits for each joint. Default to the plant's limits; joints with
        no finite limit use DEFAULT_VELOCITY_LIMIT and DEFAULT_ACCELERATION_LIMIT.
    """

    def __init__(
        self,
        plant: MultibodyPlant,
        planning_algorithm: PlanningAlgorithm = None,
        collision_check: Callable[[np.ndarray], bool] = None,
        velocity_limits: np.ndarray = None,
        acceleration_limits: np.ndarray = None,
    ):
        LeafSystem.__init__(self)
        if plant.num_positions() != plant.num_velocities():
            raise ValueError(
                "OfflinePlannerAdapter needs a plant whose positions are the arm's joints "
                f"(found {plant.num_positions()} positions and {plant.num_velocities()} velocities)."
            )
        n = plant.num_positions()
        self.plant = plant
        self.n = n
        self.planning_algorithm = planning_algorithm or straight_line_planner
        self.collision_check = collision_check or (lambda q: False)
        self.velocity_limits = self._finite_limits(
            velocity_limits, plant.GetVelocityUpperLimits(), DEFAULT_VELOCITY_LIMIT
        )
        self.acceleration_limits = self._finite_limits(
            acceleration_limits,
            plant.GetAccelerationUpperLimits(),
            DEFAULT_ACCELERATION_LIMIT,
        )

        # Input ports. The measured position is where the first leg starts. The
        # measured velocity is unused (the adapter plans once, from rest), but the
        # role requires the port. The goals are an abstract port because their
        # number can change: a (number of goals) x n array, next goal first.
        self.position_port = self.DeclareVectorInputPort(
            "arm_joint_position", BasicVector(n)
        )
        self.DeclareVectorInputPort("arm_joint_velocity", BasicVector(n))
        self.goal_port = self.DeclareAbstractInputPort(
            "goal_configurations", AbstractValue.Make(np.zeros((1, n)))
        )

        # State: one abstract value holding (timed trajectory, whether planning
        # succeeded, the time it was planned at). It starts as a placeholder that
        # holds all zeros; the initialization event below replaces it with the real
        # plan when the simulator is initialized, so planning happens exactly once.
        self.plan_index = self.DeclareAbstractState(
            AbstractValue.Make((PiecewisePolynomial(np.zeros((n, 1))), False, 0.0))
        )
        self.DeclareInitializationUnrestrictedUpdateEvent(self._plan)

        # Output ports: the stored trajectory and its first two time derivatives,
        # evaluated at the current time. Each depends only on the stored plan and the
        # time (not on any input), so a tracker can read them without creating an
        # algebraic loop through the arm's measured state.
        depends_on = {self.abstract_state_ticket(self.plan_index), self.time_ticket()}
        self.DeclareVectorOutputPort(
            "desired_joint_positions",
            BasicVector(n),
            self.calc_desired_joint_positions,
            depends_on,
        )
        self.DeclareVectorOutputPort(
            "desired_joint_velocities",
            BasicVector(n),
            self.calc_desired_joint_velocities,
            depends_on,
        )
        self.DeclareVectorOutputPort(
            "desired_joint_accelerations",
            BasicVector(n),
            self.calc_desired_joint_accelerations,
            depends_on,
        )

        # Not part of the role: lets a production or a metric see if planning failed
        self.DeclareAbstractOutputPort(
            "planning_succeeded",
            lambda: AbstractValue.Make(False),
            lambda context, output: output.set_value(self._plan_of(context)[1]),
            {self.abstract_state_ticket(self.plan_index)},
        )

    def calc_desired_joint_positions(self, context: Context, output: BasicVector):
        """The planned joint positions at the current time."""
        output.SetFromVector(self.evaluate(context, derivative=0))

    def calc_desired_joint_velocities(self, context: Context, output: BasicVector):
        """The planned joint velocities (first time derivative) at the current time."""
        output.SetFromVector(self.evaluate(context, derivative=1))

    def calc_desired_joint_accelerations(self, context: Context, output: BasicVector):
        """The planned joint accelerations (second time derivative) at the current time."""
        output.SetFromVector(self.evaluate(context, derivative=2))

    @staticmethod
    def _finite_limits(given, from_plant, default) -> np.ndarray:
        limits = np.array(given if given is not None else from_plant, dtype=float)
        limits = np.abs(limits) * np.ones(len(from_plant))
        limits[~np.isfinite(limits)] = default
        return limits

    def _plan_of(self, context: Context) -> Tuple[Trajectory, bool, float]:
        return context.get_abstract_state(self.plan_index).get_value()

    def _plan(self, context: Context, state: State):
        q_start = self.position_port.Eval(context)
        goals = self.goal_port.Eval(context)
        trajectory, succeeded = self.plan_and_time(q_start, goals)
        # The trajectory's time 0 is the time it was planned at
        state.get_mutable_abstract_state(self.plan_index).set_value(
            (trajectory, succeeded, context.get_time())
        )

    def plan_and_time(
        self, q_start: np.ndarray, goals: np.ndarray
    ) -> Tuple[Trajectory, bool]:
        """
        *Description*

        Plans from q_start through each goal in order (rows of ``goals``) and times
        each leg. If any step fails, the trajectory holds q_start and the flag is
        False.
        """
        goals = np.asarray(goals, dtype=float).reshape(-1, self.n)
        q_start = np.asarray(q_start, dtype=float)
        try:
            legs, q_from = [], q_start
            for q_goal in goals:
                result = self.planning_algorithm(q_from, q_goal, self.collision_check)
                waypoints = planning_result_to_array(result)
                leg = time_path(
                    np.asarray(waypoints, dtype=float).reshape(-1, self.n),
                    self.plant,
                    self.velocity_limits,
                    self.acceleration_limits,
                    start_time=legs[-1].end_time() if legs else 0.0,
                )
                # A leg that does not move (goal already reached) is a constant
                # with no duration; leave it out.
                if np.isfinite(leg.end_time()):
                    legs.append(leg)
                q_from = q_goal
            if not legs:
                return PiecewisePolynomial(q_from.reshape(-1, 1)), True
            # Each leg starts when the one before it ends
            return CompositeTrajectory(legs), True
        except RuntimeError:
            return PiecewisePolynomial(np.asarray(q_start).reshape(-1, 1)), False

    def evaluate(self, context: Context, derivative: int) -> np.ndarray:
        """
        *Description*

        The timed path (or one of its derivatives) at the context's time. Before the
        path starts it is at its start; after it ends, it holds the goal at rest.
        """
        trajectory, _, start_time = self._plan_of(context)
        t = np.clip(
            context.get_time() - start_time,
            trajectory.start_time(),
            trajectory.end_time(),
        )
        if derivative == 0:
            return trajectory.value(t).ravel()
        if trajectory.end_time() <= trajectory.start_time():
            return np.zeros(self.n)
        return np.asarray(trajectory.EvalDerivative(t, derivative)).ravel()


def create_performer(
    plant: MultibodyPlant,
    arm_model: ModelInstanceIndex = None,
    **config,
) -> OfflinePlannerAdapter:
    """
    *Description*

    The factory that brom_drake registers for the OnlineMotionPlanner role. ``plant``
    must hold only the arm (e.g., a station's controller plant); ``config`` is passed
    to :py:class:`OfflinePlannerAdapter`. Without a ``planning_algorithm`` it goes
    straight to each goal and ignores obstacles.
    """
    return OfflinePlannerAdapter(plant, **config)


create_performer.fills_role = "OnlineMotionPlanner"
