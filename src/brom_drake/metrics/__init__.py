"""
Description:
    Metrics at two levels for productions with a planner and a tracker, so that a
    report says which part failed: planning (how the planner did) and execution (what
    the arm actually did). The names and comparison rules match Saphira's custom
    metrics, so a production script can return them from ``saphira_metrics``.
"""

from typing import Callable, Dict

import numpy as np

from brom_drake.metrics.clearance import (
    DEFAULT_MAX_DISTANCE,
    clearance_from_query,
    make_clearance_function,
    robot_geometry_ids,
    robot_model_instances,
)
from brom_drake.metrics.execution import ExecutionMonitor
from brom_drake.metrics.planning import PlanningRecord, planning_metrics

# How to compare each metric (Saphira's SAPHIRA_METRICS format): which way is
# better, and its unit.
METRIC_DEFINITIONS = {
    "Planning: Plans": {},  # neither more nor fewer is better
    "Planning: Failed Plans": {"better": "lower"},
    "Planning: Mean Solve Time": {"better": "lower", "unit": "s"},
    "Planning: Max Solve Time": {"better": "lower", "unit": "s"},
    "Planning: Missed Deadlines": {"better": "lower"},
    "Planning: Fail-safe Stops": {"better": "lower"},
    "Planning: Final Speed": {"better": "lower", "unit": "rad/s"},
    "Planning: Planned Clearance": {"better": "higher", "unit": "m"},
    "Execution: Peak Joint Error": {"better": "lower", "unit": "rad"},
    "Execution: Peak Error / Bound": {"better": "lower"},
    "Execution: Peak Torque / Effort Limit": {"better": "lower"},
    "Execution: Actual Clearance": {"better": "higher", "unit": "m"},
    "Execution: Time in Collision": {"better": "lower", "unit": "s"},
}


def two_level_metrics(
    planner=None,
    monitor: ExecutionMonitor = None,
    clearance: Callable[[np.ndarray], float] = None,
) -> Dict[str, float]:
    """
    *Description*

    Both levels' metrics in one dict. ``planner`` is any performer of the
    OnlineMotionPlanner role; it gets planning metrics if it keeps a
    ``planning_records`` list (as OfflinePlannerAdapter does). ``clearance`` (see
    :py:func:`make_clearance_function`) adds "Planning: Planned Clearance".
    """
    metrics = {}
    records = getattr(planner, "planning_records", None)
    if records:
        metrics.update(planning_metrics(records, clearance=clearance))
    if monitor is not None:
        metrics.update(monitor.metrics())
    return metrics


__all__ = [
    "DEFAULT_MAX_DISTANCE",
    "ExecutionMonitor",
    "METRIC_DEFINITIONS",
    "PlanningRecord",
    "clearance_from_query",
    "make_clearance_function",
    "planning_metrics",
    "robot_geometry_ids",
    "robot_model_instances",
    "two_level_metrics",
]
