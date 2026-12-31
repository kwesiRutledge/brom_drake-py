"""
Turns a grasp selection algorithm's output into arm configurations.

A grasp selection algorithm gives poses of the gripper's base relative to the
object, which do not depend on the arm. ``plan_grasp_for_arm`` places them in
the world (using the object's pose) and solves inverse kinematics for each one
on a production's arm, so the same grasp works for every arm::

    plan = plan_grasp_for_arm(production, top_down_grasp)
    plan.q_approach[-1]   # the arm's configuration at the grasp
    plan.q_lift           # ... and after lifting the object
"""

from dataclasses import dataclass
from typing import List, Optional, Protocol

import numpy as np
from numpy.typing import ArrayLike
from pydrake.math import RigidTransform

# Internal Imports
from brom_drake.productions.grasping.grasp_selection_algorithm import (
    GraspSelectionAlgorithm,
    run_grasp_selection_algorithm,
)
from brom_drake.robots.gripper_geometry import GRIPPER_FINGER_PADS
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical import ArmChoice, ArmSpec

#: How far (m) back along the gripper's approach axis the automatic pre-grasp
#: pose is, when the algorithm returns only the grasp pose.
DEFAULT_PRE_GRASP_DISTANCE = 0.10

#: How far (m) the lift pose is above the grasp pose.
DEFAULT_LIFT_HEIGHT = 0.15


class GraspPlanningProduction(Protocol):
    """Interface needed by ``plan_grasp_for_arm``.

    ``ArmSwappableMixin`` supplies the arm fields and IK method after
    ``setup_arm()``, while the production supplies the object pose and path,
    start configuration, and gripper command.
    """

    arm_choice: ArmChoice
    arm_spec: ArmSpec
    gripper_type: GripperType
    path_to_object: str
    X_WorldObject: RigidTransform

    @property
    def grasp_gripper_command(self) -> ArrayLike: ...

    @property
    def start_configuration(self) -> np.ndarray: ...

    def solve_pose_ik_problem(
        self,
        X_WorldTarget: RigidTransform,
        frame_name: str = "end_effector",
        q_seed: Optional[np.ndarray] = None,
    ) -> np.ndarray: ...


@dataclass
class GraspPlan:
    """
    *Description*

    A grasp, and the arm configurations that carry it out.

    *Attributes*

    X_ObjectGripper_trajectory: List[RigidTransform]
        The poses of the gripper's base relative to the object, from the
        grasp selection algorithm (plus the automatic pre-grasp pose, if the
        algorithm gave only the grasp pose). The last one is the grasp.

    X_WorldGripper_trajectory: List[RigidTransform]
        The same poses in the world frame.

    q_approach: List[np.ndarray]
        The arm's configuration for each pose; the last one is the grasp.

    X_WorldGripper_lift: RigidTransform
        The gripper's pose after lifting the object: the grasp pose, raised
        by the lift height.

    q_lift: np.ndarray
        The arm's configuration at the lift pose.

    grasp_gripper_command: np.ndarray
        The gripper command that closes the gripper on the object.

    gripper_frame_name: str
        The frame of the gripper the poses refer to (its base).
    """

    X_ObjectGripper_trajectory: List[RigidTransform]
    X_WorldGripper_trajectory: List[RigidTransform]
    q_approach: List[np.ndarray]
    X_WorldGripper_lift: RigidTransform
    q_lift: np.ndarray
    grasp_gripper_command: np.ndarray
    gripper_frame_name: str

    @property
    def X_ObjectGripper_grasp(self) -> RigidTransform:
        """The grasp pose of the gripper's base, relative to the object."""
        return self.X_ObjectGripper_trajectory[-1]

    @property
    def X_WorldGripper_grasp(self) -> RigidTransform:
        """The grasp pose of the gripper's base, in the world frame."""
        return self.X_WorldGripper_trajectory[-1]

    @property
    def q_grasp(self) -> np.ndarray:
        """The arm's configuration at the grasp."""
        return self.q_approach[-1]


def plan_grasp_for_arm(
    production: GraspPlanningProduction,
    grasp_selection_algorithm: GraspSelectionAlgorithm,
    lift_height: float = DEFAULT_LIFT_HEIGHT,
    pre_grasp_distance: float = DEFAULT_PRE_GRASP_DISTANCE,
    X_WorldObject: Optional[RigidTransform] = None,
    q_seed: Optional[np.ndarray] = None,
) -> GraspPlan:
    """
    *Description*

    Runs the grasp selection algorithm on the production's object and solves
    inverse kinematics for each pose of the gripper's base on the
    production's arm:

    1. The algorithm gives ``X_ObjectGripper`` poses, with the grasp last. If
       it gives only the grasp pose, a pre-grasp pose ``pre_grasp_distance``
       back along the gripper's approach axis (its z axis) is added first.
    2. Each pose is placed in the world:
       ``X_WorldGripper = X_WorldObject @ X_ObjectGripper``.
    3. Each pose is solved in order, seeded with the previous solution, so
       the arm does not jump between joint solutions on the way in.
    4. A lift pose ``lift_height`` above the grasp (same orientation) is
       solved last.

    The poses refer to the gripper's base frame (``GRIPPER_FINGER_PADS[...].base_link``),
    the same frame GraspSelection1 uses, so a grasp tested there works here.
    Inverse kinematics ignores collisions.

    *Parameters*

    production: GraspPlanningProduction
        A production providing the ``GraspPlanningProduction`` interface,
        such as ``WarehouseLogistics1``. ``ArmSwappableMixin`` provides the
        arm-specific fields and IK method once ``setup_arm()`` has been called.

    grasp_selection_algorithm: GraspSelectionAlgorithm
        Takes the object's ObjectGeometry or ObjectDescription and returns the
        gripper's pose(s) relative to the object, grasp last.

    lift_height: float, optional
        How far above the grasp the lift pose is, by default 0.15 m.

    pre_grasp_distance: float, optional
        How far back along the approach axis the automatic pre-grasp pose is,
        by default 0.10 m. Used only if the algorithm returns one pose.

    X_WorldObject: RigidTransform, optional
        The object's pose. By default, the production's ``X_WorldObject``.

    q_seed: np.ndarray, optional
        The seed for the first pose, by default the production's start
        configuration.

    *Returns*

    plan: GraspPlan
        The grasp and its arm configurations.

    *Raises*

    ValueError
        If the production's arm has no gripper with finger pads.

    RuntimeError
        If the arm cannot reach one of the poses. The message names the arm,
        the pose and its position, e.g., "kinova_gen3_6dof cannot reach
        grasp pose 1 of 2 at [0.000, -0.550, 1.002]".
    """
    if production.gripper_type not in GRIPPER_FINGER_PADS:
        raise ValueError(
            f"Planning a grasp needs a gripper with finger pads; the production's "
            f"gripper is {production.gripper_type}."
        )
    gripper_frame_name = GRIPPER_FINGER_PADS[production.gripper_type].base_link
    arm_name = production.arm_choice.value

    # 1. Poses relative to the object
    X_ObjectGripper_trajectory = run_grasp_selection_algorithm(
        grasp_selection_algorithm, production.path_to_object
    )
    if len(X_ObjectGripper_trajectory) == 1:
        X_ObjectGrasp = X_ObjectGripper_trajectory[0]
        X_ObjectGripper_trajectory = [
            X_ObjectGrasp @ RigidTransform([0.0, 0.0, -pre_grasp_distance]),
            X_ObjectGrasp,
        ]

    # 2. Poses in the world
    if X_WorldObject is None:
        X_WorldObject = production.X_WorldObject
    X_WorldGripper_trajectory = [
        X_WorldObject @ X_ObjectGripper
        for X_ObjectGripper in X_ObjectGripper_trajectory
    ]

    # 3. Each approach pose, seeded with the previous solution
    seed = production.start_configuration if q_seed is None else np.array(q_seed)
    n_poses = len(X_WorldGripper_trajectory)

    def solve(X_WorldGripper: RigidTransform, what: str, seeds) -> np.ndarray:
        # Keep the solution closest to the first seed. A seed that the local
        # solver cannot follow can make it fall back to a random guess, which
        # may be a distant (and colliding) posture.
        solutions = []
        for candidate in seeds:
            try:
                solutions.append(
                    production.solve_pose_ik_problem(
                        X_WorldGripper, frame_name=gripper_frame_name, q_seed=candidate
                    )
                )
            except RuntimeError as error:
                last_error = error
        if not solutions:
            p = X_WorldGripper.translation()
            raise RuntimeError(
                f"{arm_name} cannot reach {what} at "
                f"[{p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}]."
            ) from last_error
        return min(solutions, key=lambda q: np.linalg.norm(q - seeds[0]))

    q_approach = []
    for ii, X_WorldGripper in enumerate(X_WorldGripper_trajectory):
        # The first pose may be turned about the approach axis relative to the
        # seed (e.g., the start pose); also try the seed with the wrist turned
        # half a turn either way.
        seeds = [seed] if ii > 0 else _wrist_turned_seeds(production, seed)
        q = solve(X_WorldGripper, f"grasp pose {ii + 1} of {n_poses}", seeds)
        q_approach.append(q)
        seed = q

    # 4. Lift
    X_WorldGrasp = X_WorldGripper_trajectory[-1]
    X_WorldGripper_lift = RigidTransform(
        X_WorldGrasp.rotation(),
        X_WorldGrasp.translation() + np.array([0.0, 0.0, lift_height]),
    )
    q_lift = solve(X_WorldGripper_lift, "the lift pose", [seed])

    return GraspPlan(
        X_ObjectGripper_trajectory=X_ObjectGripper_trajectory,
        X_WorldGripper_trajectory=X_WorldGripper_trajectory,
        q_approach=q_approach,
        X_WorldGripper_lift=X_WorldGripper_lift,
        q_lift=q_lift,
        grasp_gripper_command=np.array(production.grasp_gripper_command, dtype=float),
        gripper_frame_name=gripper_frame_name,
    )


def _wrist_turned_seeds(
    production: GraspPlanningProduction, seed: np.ndarray
) -> List[np.ndarray]:
    """
    ``seed``, then ``seed`` with its last joint turned by +pi and by -pi
    (each only if it stays within the arm's joint limits).
    """
    seeds = [np.array(seed, dtype=float)]
    lower = production.arm_spec.lower_limits[-1]
    upper = production.arm_spec.upper_limits[-1]
    for turn in (np.pi, -np.pi):
        turned = seeds[0].copy()
        turned[-1] += turn
        if lower <= turned[-1] <= upper:
            seeds.append(turned)
    return seeds
