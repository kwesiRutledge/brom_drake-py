"""
Description:
    Execution-level metrics: what the arm actually did while a tracker followed the
    planner's trajectory.
"""

from typing import Dict, Iterable

import numpy as np
from pydrake.common.value import AbstractValue
from pydrake.geometry import QueryObject
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import ModelInstanceIndex
from pydrake.systems.framework import BasicVector, Context, EventStatus, LeafSystem

from brom_drake.metrics.clearance import (
    DEFAULT_MAX_DISTANCE,
    clearance_from_query,
    robot_geometry_ids,
    robot_model_instances,
)


class ExecutionMonitor(LeafSystem):
    """
    *Description*

    Watches a simulation every ``period`` seconds and keeps the worst values seen,
    for :py:meth:`metrics`. It changes nothing in the simulation.

    *Input ports* (n is the number of joints in the arm)

    - "measured_position" (size n): the arm's joint positions, e.g. the station's
      "measured_arm_position".
    - "desired_position" (size n): what the planner asked for, e.g. the system named
      "desired_joint_positions".
    - "applied_torque" (size n, optional): the arm's torques, e.g. the station's
      "<arm>_arm_torque_commanded".
    - "tracking_error_bounds" (size 2n, optional): the tracker's position bounds,
      then velocity bounds; only the position bounds are used.
    - "query_object" (optional): the station's "query_object", for clearance.

    Optional ports may be left unconnected; their metrics are then left out.

    *Parameters*

    plant: MultibodyPlant
        The simulated plant (for effort limits and the robot's geometries).
    arm_model: ModelInstanceIndex
        The arm. Its actuators' effort limits scale the torques.
    robot_models: list of ModelInstanceIndex, optional
        The model instances that are "the robot" for clearance. Defaults to the arm
        and what is welded onto it, such as its gripper.
    period: float
        How often to look (s).
    max_distance: float
        Clearances beyond this (m) are reported as this.
    """

    def __init__(
        self,
        plant: MultibodyPlant,
        arm_model: ModelInstanceIndex,
        robot_models: Iterable[ModelInstanceIndex] = None,
        period: float = 0.01,
        max_distance: float = DEFAULT_MAX_DISTANCE,
    ):
        LeafSystem.__init__(self)
        n = plant.num_positions(arm_model)
        self.n = n
        self.period = period
        self.max_distance = max_distance
        self.robot_ids = robot_geometry_ids(
            plant, robot_models or robot_model_instances(plant, arm_model)
        )
        self.effort_limits = np.array(
            [
                plant.get_joint_actuator(index).effort_limit()
                for index in plant.GetJointActuatorIndices(arm_model)
            ]
        )

        self.measured_port = self.DeclareVectorInputPort(
            "measured_position", BasicVector(n)
        )
        self.desired_port = self.DeclareVectorInputPort(
            "desired_position", BasicVector(n)
        )
        self.torque_port = self.DeclareVectorInputPort("applied_torque", BasicVector(n))
        self.bounds_port = self.DeclareVectorInputPort(
            "tracking_error_bounds", BasicVector(2 * n)
        )
        self.query_port = self.DeclareAbstractInputPort(
            "query_object", AbstractValue.Make(QueryObject())
        )

        self.reset()
        self.DeclareInitializationPublishEvent(self._reset_event)
        self.DeclarePeriodicPublishEvent(period, 0.0, self._look)

    def reset(self):
        """Forgets everything seen so far (done when a simulator is initialized)."""
        self.samples = 0
        self.peak_joint_error = 0.0
        self.peak_error_over_bound = None
        self.peak_torque_over_limit = None
        self.min_clearance = None
        self.samples_in_collision = 0
        #: The measured joint positions at the last look (None before the first)
        self.last_measured_position = None

    def _reset_event(self, context: Context) -> EventStatus:
        self.reset()
        return EventStatus.Succeeded()

    def _look(self, context: Context) -> EventStatus:
        self.samples += 1
        measured = self.measured_port.Eval(context)
        self.last_measured_position = np.array(measured)
        error = np.abs(measured - self.desired_port.Eval(context))
        self.peak_joint_error = max(self.peak_joint_error, float(np.max(error)))

        if self.bounds_port.HasValue(context):
            bounds = self.bounds_port.Eval(context)[: self.n]
            ratio = float(np.max(error / np.maximum(bounds, 1e-12)))
            self.peak_error_over_bound = max(self.peak_error_over_bound or 0.0, ratio)

        if self.torque_port.HasValue(context) and len(self.effort_limits) == self.n:
            torque = np.abs(self.torque_port.Eval(context))
            ratio = float(np.max(torque / self.effort_limits))
            self.peak_torque_over_limit = max(self.peak_torque_over_limit or 0.0, ratio)

        if self.query_port.HasValue(context):
            query = self.query_port.Eval(context)
            clearance = clearance_from_query(query, self.robot_ids, self.max_distance)
            if self.min_clearance is None or clearance < self.min_clearance:
                self.min_clearance = clearance
            if clearance < 0.0:
                self.samples_in_collision += 1
        return EventStatus.Succeeded()

    def metrics(self) -> Dict[str, float]:
        """
        *Description*

        The worst values seen. Metric names start with "Execution:" (see
        :py:data:`brom_drake.metrics.METRIC_DEFINITIONS`).

        - Peak Joint Error: the largest |q - q_d| of any joint (rad).
        - Peak Error / Bound: the largest |q - q_d| over the tracker's position bound
          (above 1 means the tracker broke its bound).
        - Peak Torque / Effort Limit: the largest |torque| over the actuator's effort
          limit (above 1 means the torque could not be applied on the real arm).
        - Actual Clearance: the robot's smallest clearance (m); negative in collision.
        - Time in Collision: how long the robot overlapped something (s).
        """
        if self.samples == 0:
            return {}
        metrics = {"Execution: Peak Joint Error": self.peak_joint_error}
        if self.peak_error_over_bound is not None:
            metrics["Execution: Peak Error / Bound"] = self.peak_error_over_bound
        if self.peak_torque_over_limit is not None:
            metrics["Execution: Peak Torque / Effort Limit"] = (
                self.peak_torque_over_limit
            )
        if self.min_clearance is not None:
            metrics["Execution: Actual Clearance"] = self.min_clearance
            metrics["Execution: Time in Collision"] = (
                self.samples_in_collision * self.period
            )
        return metrics
