"""
Description:
    A system that plays a path, given in an arm's joints, to a tracker.
"""

from typing import Callable, Optional, Tuple

import numpy as np
from pydrake.systems.framework import BasicVector, Context, LeafSystem
from pydrake.trajectories import PiecewisePolynomial


class PathReference(LeafSystem):
    """
    *Description*

    Plays a path to a tracker: outputs the desired joint positions, velocities and
    accelerations at the current time, from the joint positions over the path's
    parameter (such as an angle or a distance) and the parameter over time.

    A production also scores the arm against its reference, so treat it as read-only.

    *Parameters*

    joints_over_path: PiecewisePolynomial
        The joint positions over the path's parameter, twice differentiable.
    parameter: callable
        ``parameter(t)`` returns the parameter at time t and its first two time
        derivatives. It should hold the path's ends, at rest, before the start and
        after ``duration``.
    duration: float
        How long the motion takes (s), without any dwell after it.
    period: float, optional
        For a closed path that may be followed more than once: how much the parameter
        grows in one lap, which is the length of ``joints_over_path``. By default
        (None), the path is followed once.
    """

    def __init__(
        self,
        joints_over_path: PiecewisePolynomial,
        parameter: Callable[[float], Tuple[float, float, float]],
        duration: float,
        period: Optional[float] = None,
    ):
        LeafSystem.__init__(self)
        length = joints_over_path.end_time() - joints_over_path.start_time()
        if period is not None and not np.isclose(period, length):
            raise ValueError(
                f"The period ({period}) must be the length of joints_over_path "
                f"({length})."
            )
        self.joints_over_path = joints_over_path
        self.parameter = parameter
        self.duration = duration
        self.period = period
        self.first_derivative = joints_over_path.derivative(1)
        self.second_derivative = joints_over_path.derivative(2)
        n = joints_over_path.rows()
        for name, calc in [
            ("desired_joint_positions", self.calc_positions),
            ("desired_joint_velocities", self.calc_velocities),
            ("desired_joint_accelerations", self.calc_accelerations),
        ]:
            self.DeclareVectorOutputPort(
                name, BasicVector(n), calc, {self.time_ticket()}
            )

    def place(self, t: float) -> float:
        """The parameter at time t, within one lap for a closed path."""
        return self._within_a_lap(self.parameter(t)[0])

    def _within_a_lap(self, s: float) -> float:
        if self.period is None:
            return s
        start = self.joints_over_path.start_time()
        return start + np.mod(s - start, self.period)

    def evaluate(self, t: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """The desired joint positions, velocities and accelerations at time t."""
        s, speed, acceleration = self.parameter(t)
        s = self._within_a_lap(s)
        q = self.joints_over_path.value(s).ravel()
        dq_ds = self.first_derivative.value(s).ravel()
        ddq_ds = self.second_derivative.value(s).ravel()
        return q, dq_ds * speed, ddq_ds * speed**2 + dq_ds * acceleration

    def calc_positions(self, context: Context, output: BasicVector):
        output.SetFromVector(self.evaluate(context.get_time())[0])

    def calc_velocities(self, context: Context, output: BasicVector):
        output.SetFromVector(self.evaluate(context.get_time())[1])

    def calc_accelerations(self, context: Context, output: BasicVector):
        output.SetFromVector(self.evaluate(context.get_time())[2])
