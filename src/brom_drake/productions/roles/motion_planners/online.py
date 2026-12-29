"""
Description:
    This file defines the online motion planning role that can be used in Brom Productions.
"""

from typing import Any

import numpy as np

from brom_drake.productions.roles.role import Role
from brom_drake.productions.roles.role_port_assignment import (
    PairingType,
    RolePortAssignment,
)

# The high-level planner of a (planner -> tracker -> robot) hierarchy. While the
# simulation runs, it reads the arm's state and the upcoming goals, and sends the tracker
# (see kJointTrajectoryTracker) a desired joint trajectory. A performer may plan once
# at the start (see OfflinePlannerAdapter) or replan as it goes (e.g., ARMOUR's planner).
# Every plan it sends must end at rest, so the arm can always stop safely.
#
# Performer ports (n is the number of joints in the arm):
# - "arm_joint_position" (input): The measured joint positions, q (size n).
# - "arm_joint_velocity" (input): The measured joint velocities (size n).
# - "goal_configurations" (abstract input): The upcoming goals, as a
#   (number of goals) x n array of joint positions, next goal first. A planner that
#   handles one goal at a time works through them in order.
# - "tracking_error_bounds" (input, optional): How far the tracker can stray from the
#   desired trajectory: n position bounds, then n velocity bounds (size 2n). Planners
#   that keep that margin from obstacles read it; others leave the port out.
# - "desired_joint_positions" (output): The desired joint positions, q_d(t) (size n).
# - "desired_joint_velocities" (output): The time derivative of q_d(t) (size n).
# - "desired_joint_accelerations" (output): The second time derivative of q_d(t) (size n).
#
# A performer that keeps a list of brom_drake.metrics.PlanningRecord in a
# "planning_records" attribute gets planning metrics (solve time, missed deadlines,
# fail-safe stops, planned clearance, final speed).
#
# A performer that replans as the arm moves can have an
# "expected_duration(q_start, goals)" method, returning how long (s) it expects to
# need to reach every goal (goals as above). Productions that choose how long to
# simulate use it, since such a planner's first plan does not reach the goals.
#
# Obstacles are not a port: a performer's factory gets the plant (and scene graph)
# that holds them.
#
# The diagram must contain output ports (or single-output systems) named
# "measured_arm_position", "measured_arm_velocity" and "goal_configurations", and an
# input port (or single-input system) for each "desired_joint_..." output. When the
# tracker is also a role, the production adds a PassThrough named after each
# "desired_joint_..." port; the planner and the tracker then connect to it in
# whichever order the production adds them.
kOnlineMotionPlanner = Role(
    name="OnlineMotionPlanner",
    description="Sends a tracker a desired joint trajectory through the upcoming goals, while the robot moves.",
    port_assignments=[
        RolePortAssignment(
            external_target_name="measured_arm_position",
            performer_port_name="arm_joint_position",
            pairing_type=PairingType.kInput,
        ),
        RolePortAssignment(
            external_target_name="measured_arm_velocity",
            performer_port_name="arm_joint_velocity",
            pairing_type=PairingType.kInput,
        ),
        RolePortAssignment(
            external_target_name="goal_configurations",
            performer_port_name="goal_configurations",
            pairing_type=PairingType.kInput,
        ),
        RolePortAssignment(
            external_target_name="tracking_error_bounds",
            performer_port_name="tracking_error_bounds",
            pairing_type=PairingType.kInput,
            is_required=False,
        ),
        RolePortAssignment(
            external_target_name="desired_joint_positions",
            performer_port_name="desired_joint_positions",
            pairing_type=PairingType.kOutput,
        ),
        RolePortAssignment(
            external_target_name="desired_joint_velocities",
            performer_port_name="desired_joint_velocities",
            pairing_type=PairingType.kOutput,
        ),
        RolePortAssignment(
            external_target_name="desired_joint_accelerations",
            performer_port_name="desired_joint_accelerations",
            pairing_type=PairingType.kOutput,
        ),
    ],
)


def simulation_duration_for(
    planner: Any, q_start: np.ndarray, goals: np.ndarray, settle_time: float = 1.0
) -> float:
    """
    *Description*

    How long a production with a ``kOnlineMotionPlanner`` performer should simulate:
    until the planner's last plan ends, or for as long as the planner says it needs
    (its optional ``expected_duration(q_start, goals)`` method), whichever is later,
    plus ``settle_time``. Productions that cast an online planner call this from
    their ``simulation_duration``, so they all decide the same way.

    Call it after ``simulator.Initialize()``: planners make their first plan then.

    *Parameters*

    planner:
        The performer of ``kOnlineMotionPlanner``, which keeps a list of
        ``brom_drake.metrics.PlanningRecord`` in ``planning_records``.
    q_start: np.ndarray
        The arm's start configuration (size n).
    goals: np.ndarray
        The goals, as a (number of goals) x n array (a single goal may be size n).
    settle_time: float, optional
        Extra time (s) for the arm to settle, by default 1 s.

    *Raises*

    RuntimeError
        If the planner has no planning records yet.

    .. versionadded:: 1.3.5
    """
    records = getattr(planner, "planning_records", None)
    if not records:
        raise RuntimeError(
            "No plan yet: call simulator.Initialize() before simulation_duration."
        )
    ends = [
        r.time + r.trajectory.end_time() - r.trajectory.start_time()
        for r in records
        if r.trajectory is not None and np.isfinite(r.trajectory.end_time())
    ]
    duration = max(ends) if ends else 0.0
    expected_duration = getattr(planner, "expected_duration", None)
    if callable(expected_duration):
        goals = np.atleast_2d(np.asarray(goals, dtype=float))
        duration = max(
            duration, float(expected_duration(np.asarray(q_start, dtype=float), goals))
        )
    return duration + settle_time
