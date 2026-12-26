"""
Description:
    Planning-level metrics: how the planner did, apart from how well the arm then
    followed its plans.
"""

from dataclasses import dataclass
from typing import Callable, Dict, List, Optional

import numpy as np
from pydrake.trajectories import Trajectory


@dataclass
class PlanningRecord:
    """
    *Description*

    One planning call by a performer of the OnlineMotionPlanner role. Performers that
    keep a list of these in a ``planning_records`` attribute get planning metrics.

    *Attributes*

    time: float
        The simulation time the plan was made at (s).
    solve_time: float
        How long the call took, in wall-clock seconds.
    succeeded: bool
        Whether it produced a plan.
    deadline: float, optional
        The wall-clock time the planner had for the call (s); for planners that
        replan on a period. None if it had no deadline.
    fail_safe_stop: bool
        Whether the planner fell back to stopping the arm (e.g., ARMOUR's braking
        maneuver when no new plan is found in time).
    trajectory: Trajectory, optional
        The plan, in the planner's own time (starting at ``time``), if any.
    """

    time: float
    solve_time: float
    succeeded: bool
    deadline: Optional[float] = None
    fail_safe_stop: bool = False
    trajectory: Optional[Trajectory] = None

    @property
    def missed_deadline(self) -> bool:
        return self.deadline is not None and self.solve_time > self.deadline


def sample_times(trajectory: Trajectory, sample_period: float) -> np.ndarray:
    """Times from the trajectory's start to its end, at most sample_period apart."""
    start, end = trajectory.start_time(), trajectory.end_time()
    if not (np.isfinite(start) and np.isfinite(end)) or end <= start:
        return np.array([0.0 if not np.isfinite(start) else start])
    return np.linspace(start, end, int(np.ceil((end - start) / sample_period)) + 1)


def planning_metrics(
    records: List[PlanningRecord],
    clearance: Callable[[np.ndarray], float] = None,
    sample_period: float = 0.02,
) -> Dict[str, float]:
    """
    *Description*

    Summarizes a planner's records. Metric names start with "Planning:" (see
    :py:data:`brom_drake.metrics.METRIC_DEFINITIONS` for units and which way is
    better). Metrics that need something missing are left out: no records, no
    metrics; no trajectories or no ``clearance``, no "Planned Clearance".

    - Plans, Failed Plans, Missed Deadlines, Fail-safe Stops: counts.
    - Mean Solve Time, Max Solve Time: wall-clock seconds per call.
    - Final Speed: the fastest any joint moves at the end of any plan (rad/s).
      Every plan should end at rest, so this should be 0.
    - Planned Clearance: the robot's smallest clearance along any plan (m),
      sampled every ``sample_period`` seconds.
    """
    if not records:
        return {}

    solve_times = np.array([record.solve_time for record in records])
    metrics = {
        "Planning: Plans": len(records),
        "Planning: Failed Plans": sum(not record.succeeded for record in records),
        "Planning: Mean Solve Time": float(np.mean(solve_times)),
        "Planning: Max Solve Time": float(np.max(solve_times)),
        "Planning: Missed Deadlines": sum(record.missed_deadline for record in records),
        "Planning: Fail-safe Stops": sum(record.fail_safe_stop for record in records),
    }

    trajectories = [r.trajectory for r in records if r.trajectory is not None]
    if trajectories:
        final_speeds = []
        for trajectory in trajectories:
            end = trajectory.end_time()
            if np.isfinite(end) and end > trajectory.start_time():
                final_speeds.append(
                    np.max(np.abs(trajectory.EvalDerivative(end, 1).ravel()))
                )
            else:
                final_speeds.append(0.0)  # a trajectory that holds still
        metrics["Planning: Final Speed"] = float(np.max(final_speeds))

    if trajectories and clearance is not None:
        metrics["Planning: Planned Clearance"] = float(
            min(
                clearance(trajectory.value(t).ravel())
                for trajectory in trajectories
                for t in sample_times(trajectory, sample_period)
            )
        )
    return metrics
