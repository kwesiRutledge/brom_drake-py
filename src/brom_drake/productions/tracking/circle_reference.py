"""
Description:
    A circle for an arm's wrist to follow, turned into a joint trajectory by inverse
    kinematics, and a system that plays it to a tracker (with velocities and
    accelerations), starting and ending at rest.
"""

from dataclasses import dataclass
from enum import Enum
from typing import Optional

import numpy as np
from pydrake.math import RigidTransform
from pydrake.multibody.inverse_kinematics import InverseKinematics
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import Frame
from pydrake.solvers import Solve
from pydrake.systems.framework import BasicVector, Context, LeafSystem
from pydrake.trajectories import PiecewisePolynomial


class CirclePlane(str, Enum):
    """
    *Description*

    The plane a circle lies in, and which way the tool points while following it.
    """

    #: Parallel to the floor, with the tool pointing down
    kHorizontal = "horizontal"

    #: Upright, facing the arm (in the plane through the center normal to the
    #: base's x-axis), with the tool pointing forward along x
    kVertical = "vertical"

    @property
    def axes(self):
        """The two in-plane directions and the tool direction, in the base frame."""
        if self is CirclePlane.kHorizontal:
            return np.array([1.0, 0, 0]), np.array([0, 1.0, 0]), np.array([0, 0, -1.0])
        return np.array([0, 1.0, 0]), np.array([0, 0, 1.0]), np.array([1.0, 0, 0])


@dataclass(frozen=True)
class CircleSpec:
    """
    *Description*

    A circle for the wrist to follow.

    *Attributes*

    center: np.ndarray
        The circle's center in the arm's base frame (m).
    radius: float
        The circle's radius (m).
    plane: CirclePlane
        The plane it lies in, which also sets where the tool points.
    period: float
        How long one lap takes once at speed (s).
    laps: float
        How many laps to make.
    ramp_time: float
        How long the arm takes to speed up from rest at the start, and to slow to
        rest at the end (s).
    """

    center: np.ndarray
    radius: float
    plane: CirclePlane = CirclePlane.kHorizontal
    period: float = 10.0
    laps: float = 1.0
    ramp_time: float = 1.0

    def point(self, angle: float) -> np.ndarray:
        """The point on the circle at ``angle`` (rad), in the base frame."""
        e1, e2, _ = self.plane.axes
        return np.asarray(self.center, dtype=float) + self.radius * (
            np.cos(angle) * e1 + np.sin(angle) * e2
        )

    @property
    def angular_speed(self) -> float:
        return 2.0 * np.pi / self.period

    @property
    def duration(self) -> float:
        """How long the whole motion takes, from rest to rest (s)."""
        total_angle = 2.0 * np.pi * self.laps
        omega = self.angular_speed
        if total_angle < omega * self.ramp_time:
            raise ValueError(
                "The circle is too short for its ramps: make more laps, a longer "
                "period or a shorter ramp_time."
            )
        # Each ramp covers half the angle it would at full speed
        return self.ramp_time + total_angle / omega

    def angle(self, t: float) -> np.ndarray:
        """
        *Description*

        The angle along the circle at time t, and its first two derivatives. The
        speed rises smoothly from 0 over ``ramp_time``, stays at
        ``angular_speed``, then falls smoothly to 0, so the motion starts and ends
        at rest with no jump in acceleration.
        """
        omega, tau, T = self.angular_speed, self.ramp_time, self.duration
        t = float(np.clip(t, 0.0, T))
        if t < tau:  # speeding up: speed = omega * (3u^2 - 2u^3)
            u = t / tau
            return np.array(
                [
                    omega * tau * (u**3 - u**4 / 2),
                    omega * (3 * u**2 - 2 * u**3),
                    omega / tau * (6 * u - 6 * u**2),
                ]
            )
        if t > T - tau:  # slowing down, the mirror image
            angle_end = 2.0 * np.pi * self.laps
            mirrored = self.angle(T - t)
            return np.array([angle_end - mirrored[0], mirrored[1], -mirrored[2]])
        return np.array([omega * tau / 2 + omega * (t - tau), omega, 0.0])


class CircleIKError(RuntimeError):
    """Raised when inverse kinematics cannot put the wrist on some point of the circle."""


def solve_circle_ik(
    circle: CircleSpec,
    plant: MultibodyPlant,
    wrist_frame: Frame,
    tool_axis_in_wrist: np.ndarray,
    q_seed: np.ndarray,
    base_frame: Optional[Frame] = None,
    num_points: int = 72,
    position_tolerance: float = 1e-4,
    tool_angle_tolerance: float = np.deg2rad(1.0),
) -> PiecewisePolynomial:
    """
    *Description*

    Finds joint positions that put the wrist on ``num_points`` evenly spaced
    points of the circle with the tool pointing as the plane requires (rotation
    about the tool axis is free), each seeded with the previous solution and kept
    close to it so the arm does not jump between solutions. Returns a periodic
    cubic spline of the joint positions over the angle, from 0 to 2*pi.

    *Parameters*

    plant: MultibodyPlant
        A plant whose positions are exactly the arm's joints (e.g., a station's
        controller plant), finalized.
    wrist_frame: Frame
        The frame whose origin follows the circle.
    tool_axis_in_wrist: np.ndarray
        Which way the tool points, in the wrist frame.
    q_seed: np.ndarray
        A configuration near the first point.
    base_frame: Frame, optional
        The arm's base frame, in which the circle is given. Defaults to the world.

    *Raises*

    CircleIKError
        If some point cannot be reached within the tolerances.
    """
    base_frame = base_frame or plant.world_frame()
    _, _, tool_direction = circle.plane.axes
    angles = np.linspace(0.0, 2.0 * np.pi, num_points + 1)
    q_previous = np.asarray(q_seed, dtype=float)
    solutions = []
    for k, angle in enumerate(angles[:-1]):
        target = circle.point(angle)
        ik = InverseKinematics(plant)
        ik.AddPositionConstraint(
            wrist_frame,
            np.zeros(3),
            base_frame,
            target - position_tolerance,
            target + position_tolerance,
        )
        ik.AddAngleBetweenVectorsConstraint(
            base_frame,
            tool_direction,
            wrist_frame,
            np.asarray(tool_axis_in_wrist, dtype=float),
            0.0,
            tool_angle_tolerance,
        )
        q = ik.q()
        ik.prog().AddQuadraticErrorCost(np.eye(len(q_previous)), q_previous, q)
        ik.prog().SetInitialGuess(q, q_previous)
        result = Solve(ik.prog())
        if not result.is_success():
            raise CircleIKError(
                f"Could not reach the circle's point {k} at {np.round(target, 4)} m "
                f"(radius {circle.radius} m, center {np.round(circle.center, 4)} m), "
                f"starting from joint positions {np.round(q_previous, 2)} rad."
            )
        q_previous = result.GetSolution(q)
        solutions.append(q_previous)

    solutions.append(solutions[0])  # periodic: the lap ends where it began
    if np.max(np.abs(np.diff(np.array(solutions), axis=0))) > 0.5:
        raise CircleIKError(
            "The inverse kinematics solutions jump between neighbouring points of "
            "the circle (more than 0.5 rad), so the arm cannot follow it smoothly."
        )
    return PiecewisePolynomial.CubicWithContinuousSecondDerivatives(
        angles, np.array(solutions).T, periodic_end_condition=True
    )


class CircleReference(LeafSystem):
    """
    *Description*

    Plays a circle to a tracker: outputs the desired joint positions, velocities
    and accelerations at the current time, from the joint positions over the
    angle (see :py:func:`solve_circle_ik`) and the angle over time (see
    :py:meth:`CircleSpec.angle`). Before the start and after the end, it holds the
    circle's first point at rest.
    """

    def __init__(self, circle: CircleSpec, joints_over_angle: PiecewisePolynomial):
        LeafSystem.__init__(self)
        self.circle = circle
        self.q_of_angle = joints_over_angle
        self.dq_of_angle = joints_over_angle.derivative(1)
        self.ddq_of_angle = joints_over_angle.derivative(2)
        n = joints_over_angle.rows()
        for name, calc in [
            ("desired_joint_positions", self.calc_positions),
            ("desired_joint_velocities", self.calc_velocities),
            ("desired_joint_accelerations", self.calc_accelerations),
        ]:
            self.DeclareVectorOutputPort(
                name, BasicVector(n), calc, {self.time_ticket()}
            )

    def evaluate(self, t: float):
        """The desired joint positions, velocities and accelerations at time t."""
        angle, speed, acceleration = self.circle.angle(t)
        lap_angle = np.mod(angle, 2.0 * np.pi)
        q = self.q_of_angle.value(lap_angle).ravel()
        dq_da = self.dq_of_angle.value(lap_angle).ravel()
        ddq_da = self.ddq_of_angle.value(lap_angle).ravel()
        return q, dq_da * speed, ddq_da * speed**2 + dq_da * acceleration

    def calc_positions(self, context: Context, output: BasicVector):
        output.SetFromVector(self.evaluate(context.get_time())[0])

    def calc_velocities(self, context: Context, output: BasicVector):
        output.SetFromVector(self.evaluate(context.get_time())[1])

    def calc_accelerations(self, context: Context, output: BasicVector):
        output.SetFromVector(self.evaluate(context.get_time())[2])
