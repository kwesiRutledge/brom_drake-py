"""
Chooses where in a placement region to leave the object, and the arm
configurations that put it there.

The grasp stays fixed while the object is carried, so a place pose of the
object fixes the gripper's pose too:
``X_WorldGripper_place = X_WorldObject_place @ X_ObjectGripper_grasp``.
``plan_placement_for_arm`` tries the region's candidate place poses in order
and keeps the first one where the arm reaches the pre-place, place and
retreat poses without coming too close to the scene::

    grasp_plan = production.plan_grasp(top_down_grasp)
    placement_plan = plan_placement_for_arm(production, grasp_plan)
    placement_plan.q_pre_place, placement_plan.q_place, placement_plan.q_retreat
"""

from collections import Counter
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Protocol

import numpy as np
from pydrake.all import RigidTransform

# Internal Imports
from brom_drake.productions.grasping.object_description import ObjectGeometry
from brom_drake.productions.pick_and_place.grasp_to_arm import (
    GraspPlan,
    _wrist_turned_seeds,
)
from brom_drake.robots.gripper_geometry import GRIPPER_FINGER_PADS
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical import ArmChoice, ArmSpec
from brom_drake.utils.pick_and_place.placement_region import (
    PlacementRegion,
    RestingFace,
)

#: How far (m) above the place pose the pre-place pose is. It is kept short
#: because shelves leave little room above an object: in WarehouseLogistics1,
#: an upright sugar box, the gripper and the arm's wrist leave about 7 cm
#: below the shelf above.
DEFAULT_PRE_PLACE_HEIGHT = 0.06

#: How far (m) the gripper backs away from the object, along its approach
#: axis, after releasing it.
DEFAULT_RETREAT_DISTANCE = 0.06

#: The smallest distance (m) allowed between the arm, gripper or held object
#: and the scene, at the pre-place, place and retreat configurations.
DEFAULT_MIN_CLEARANCE = 0.005

#: The largest change (rad) of any joint allowed between the pre-place,
#: place and retreat configurations. Those moves are short, straight-line
#: moves, so a bigger change means inverse kinematics jumped to another
#: solution.
DEFAULT_MAX_JOINT_STEP = 1.0

#: How many positions in the region to try (its center first).
DEFAULT_N_POSITIONS = 4


class PlacementPlanningProduction(Protocol):
    """Interface needed by ``plan_placement_for_arm``.

    ``ArmSwappableMixin`` supplies the arm fields and kinematics; the
    production supplies the object, the region and the clearance check.
    """

    arm_choice: ArmChoice
    arm_spec: ArmSpec
    gripper_type: GripperType
    object_geometry: ObjectGeometry
    X_WorldObject: RigidTransform
    X_WorldBase: RigidTransform
    placement_region: PlacementRegion

    def solve_pose_ik_problem(
        self,
        X_WorldTarget: RigidTransform,
        frame_name: str = "end_effector",
        q_seed: Optional[np.ndarray] = None,
    ) -> np.ndarray: ...

    @property
    def start_configuration(self) -> np.ndarray: ...

    def solve_forward_kinematics_problem_for_arm(
        self, q_arm: np.ndarray, frame_name: str = "end_effector"
    ) -> RigidTransform: ...

    def scene_clearance(
        self, q_arm: np.ndarray, X_WorldObject: Optional[RigidTransform] = None
    ) -> float: ...


@dataclass
class PlacementPlan:
    """
    *Description*

    Where the object is placed, and the arm configurations that place it.

    *Attributes*

    X_WorldObject_place: RigidTransform
        The object's pose when the gripper releases it (``drop_clearance``
        above the surface).

    face: RestingFace
        The face the object is placed on.

    yaw: float
        The yaw (about world z) of the object on that face, relative to the
        face's zero-yaw orientation.

    X_WorldGripper_pre_place, X_WorldGripper_place, X_WorldGripper_retreat: RigidTransform
        The gripper base's poses: above the place pose, at it, and backed
        away from it along the gripper's approach axis after the release.

    q_pre_place, q_place, q_retreat: np.ndarray
        The arm's configurations for those poses.

    clearance: float
        The smallest distance between the arm, gripper or object and the
        scene, over the three configurations.

    ruled_out: Dict[int, str]
        The faces the grasp rules out, and why.

    failures: Dict[int, Dict[str, int]]
        For each face tried before this one succeeded, how many place poses
        failed for each reason ("reach", "swing" or "collision").
    """

    X_WorldObject_place: RigidTransform
    face: RestingFace
    yaw: float
    X_WorldGripper_pre_place: RigidTransform
    X_WorldGripper_place: RigidTransform
    X_WorldGripper_retreat: RigidTransform
    q_pre_place: np.ndarray
    q_place: np.ndarray
    q_retreat: np.ndarray
    clearance: float
    ruled_out: Dict[int, str] = field(default_factory=dict)
    failures: Dict[int, Dict[str, int]] = field(default_factory=dict)


def plan_placement_for_arm(
    production: PlacementPlanningProduction,
    grasp_plan: GraspPlan,
    region: Optional[PlacementRegion] = None,
    pre_place_height: float = DEFAULT_PRE_PLACE_HEIGHT,
    retreat_distance: float = DEFAULT_RETREAT_DISTANCE,
    min_clearance: float = DEFAULT_MIN_CLEARANCE,
    max_joint_step: float = DEFAULT_MAX_JOINT_STEP,
    n_positions: int = DEFAULT_N_POSITIONS,
    seed: int = 0,
) -> PlacementPlan:
    """
    *Description*

    Chooses a place pose in the region and solves the arm's configurations
    for it:

    1. Faces the grasp rules out (one a finger pad touches, or one that puts
       the gripper's base below the object's center) are skipped.
    2. The region's candidate place poses are tried in order: the face the
       object sits on at the start first, then by how far the gripper must
       turn (see ``PlacementRegion.candidate_poses``).
    3. For each, the gripper's place pose is
       ``X_WorldObject_place @ X_ObjectGripper_grasp``. Inverse kinematics is
       solved for the pre-place pose (``pre_place_height`` above it), seeded
       from the lift configuration turned toward the region, then for the
       place and retreat poses, each seeded with the one before.
    4. The first candidate whose three configurations are close to each other
       (no joint changes by more than ``max_joint_step``) and keep the arm,
       gripper and held object at least ``min_clearance`` from the scene is
       kept.

    *Parameters*

    production: PlacementPlanningProduction
        A production such as ``WarehouseLogistics1``.

    grasp_plan: GraspPlan
        The grasp (from ``plan_grasp_for_arm``). Its lift configuration
        seeds the pre-place configuration.

    region: PlacementRegion, optional
        The region, by default the production's ``placement_region``.

    pre_place_height: float, optional
        How far above the place pose the pre-place pose is, by default 0.06 m.

    retreat_distance: float, optional
        How far the gripper backs away after the release, by default 0.06 m.

    min_clearance: float, optional
        The smallest distance allowed from the scene, by default 5 mm.

    max_joint_step: float, optional
        The largest joint change allowed between the three configurations,
        by default 1 rad.

    n_positions: int, optional
        How many positions in the region to try, by default 4.

    seed: int, optional
        The seed for the region's position samples, by default 0.

    *Returns*

    plan: PlacementPlan
        The place pose and the arm's configurations.

    *Raises*

    RuntimeError
        If no place pose works. The message lists each face and why it
        failed (grasp, reach, swing or collision).
    """
    if region is None:
        region = production.placement_region
    pads = GRIPPER_FINGER_PADS[production.gripper_type]
    X_ObjectGripper_grasp = grasp_plan.X_ObjectGripper_grasp
    X_GripperObject = X_ObjectGripper_grasp.inverse()
    geometry = production.object_geometry
    arm_name = production.arm_choice.value

    faces = region.stable_faces(geometry)
    ruled_out = region.faces_ruled_out_by_grasp(
        geometry,
        faces,
        X_ObjectGripper_grasp,
        pads.p_BaseGraspPoint_open,
        pads.closing_axis,
    )

    def solve(
        X_WorldGripper: RigidTransform, seeds: List[np.ndarray]
    ) -> List[np.ndarray]:
        # Every seed's solution, closest to the first seed first.
        solutions = []
        for candidate in seeds:
            try:
                solutions.append(
                    production.solve_pose_ik_problem(
                        X_WorldGripper, frame_name=pads.base_link, q_seed=candidate
                    )
                )
            except RuntimeError:
                pass
        return sorted(solutions, key=lambda q: np.linalg.norm(q - seeds[0]))

    failures: Dict[int, Counter] = {}
    candidates = region.candidate_poses(
        geometry,
        X_ObjectGripper_grasp,
        faces=faces,
        ruled_out=ruled_out,
        R_WorldObject_start=production.X_WorldObject.rotation(),
        n_positions=n_positions,
        seed=seed,
    )
    for candidate in candidates:
        face_failures = failures.setdefault(candidate.face.index, Counter())
        X_WorldGripper_place = candidate.X_WorldObject @ X_ObjectGripper_grasp
        X_WorldGripper_pre_place = RigidTransform(
            X_WorldGripper_place.rotation(),
            X_WorldGripper_place.translation() + [0.0, 0.0, pre_place_height],
        )
        X_WorldGripper_retreat = X_WorldGripper_place @ RigidTransform(
            [0.0, 0.0, -retreat_distance]
        )

        # Inverse kinematics. A seed the solver cannot follow can make it fall
        # back to a random guess, so the pre-place solutions that collide are
        # dropped before the one closest to the first seed is kept.
        X_WorldObject_pre_place = X_WorldGripper_pre_place @ X_GripperObject
        pre_place_solutions = solve(
            X_WorldGripper_pre_place,
            _seeds_toward(production, grasp_plan, X_WorldGripper_pre_place),
        )
        clear = [
            q
            for q in pre_place_solutions
            if production.scene_clearance(q, X_WorldObject_pre_place) >= min_clearance
        ]
        if not clear:
            face_failures["reach" if not pre_place_solutions else "collision"] += 1
            continue
        q_pre_place = clear[0]
        place_solutions = solve(X_WorldGripper_place, [q_pre_place])
        retreat_solutions = (
            solve(X_WorldGripper_retreat, [place_solutions[0]])
            if place_solutions
            else []
        )
        if not retreat_solutions:
            face_failures["reach"] += 1
            continue
        q_place, q_retreat = place_solutions[0], retreat_solutions[0]

        steps = [
            np.max(np.abs(q_place - q_pre_place)),
            np.max(np.abs(q_retreat - q_place)),
        ]
        if max(steps) > max_joint_step:
            face_failures["swing"] += 1
            continue

        # Collisions: the object is held at the pre-place and place poses,
        # and left at the place pose when the gripper retreats.
        clearance = min(
            production.scene_clearance(q_pre_place, X_WorldObject_pre_place),
            production.scene_clearance(q_place, candidate.X_WorldObject),
            production.scene_clearance(q_retreat, candidate.X_WorldObject),
        )
        if clearance < min_clearance:
            face_failures["collision"] += 1
            continue

        return PlacementPlan(
            X_WorldObject_place=candidate.X_WorldObject,
            face=candidate.face,
            yaw=candidate.yaw,
            X_WorldGripper_pre_place=X_WorldGripper_pre_place,
            X_WorldGripper_place=X_WorldGripper_place,
            X_WorldGripper_retreat=X_WorldGripper_retreat,
            q_pre_place=q_pre_place,
            q_place=q_place,
            q_retreat=q_retreat,
            clearance=clearance,
            ruled_out=ruled_out,
            failures={index: dict(c) for index, c in failures.items() if c},
        )

    raise RuntimeError(
        _no_place_pose_message(arm_name, faces, region, ruled_out, failures)
    )


def _seeds_toward(
    production: PlacementPlanningProduction,
    grasp_plan: GraspPlan,
    X_WorldGripper_target: RigidTransform,
) -> List[np.ndarray]:
    """
    Seeds for the pre-place configuration: the lift configuration with its
    first (base) joint turned toward the target (and that seed with the wrist
    turned half a turn either way), the start configuration turned the same
    way (with the same wrist turns), then the lift configuration itself. A
    turned seed whose first joint ends up outside its limits is skipped (see
    ``turned_first_joint()``).
    """
    X_BaseWorld = production.X_WorldBase.inverse()
    p_lift = X_BaseWorld.multiply(grasp_plan.X_WorldGripper_lift.translation())
    p_target = X_BaseWorld.multiply(X_WorldGripper_target.translation())
    turn = np.arctan2(p_target[1], p_target[0]) - np.arctan2(p_lift[1], p_lift[0])

    p_start = X_BaseWorld.multiply(
        production.solve_forward_kinematics_problem_for_arm(
            production.start_configuration
        ).translation()
    )
    turn_from_start = np.arctan2(p_target[1], p_target[0]) - np.arctan2(
        p_start[1], p_start[0]
    )

    lower = production.arm_spec.lower_limits[0]
    upper = production.arm_spec.upper_limits[0]

    seeds = []
    for q, angle in (
        (grasp_plan.q_lift, turn),
        (production.start_configuration, turn_from_start),
    ):
        q_turned = turned_first_joint(q, angle, lower, upper)
        if q_turned is not None:
            seeds += _wrist_turned_seeds(production, q_turned)
    return seeds + [np.array(grasp_plan.q_lift, dtype=float)]


def turned_first_joint(
    q: np.ndarray, angle: float, lower: float, upper: float
) -> Optional[np.ndarray]:
    """
    *Description*

    ``q`` with its first joint turned by ``angle`` (wrapped to [-pi, pi)), then
    by a whole turn if that brings it back within ``[lower, upper]``. None if
    it is still outside them, which can happen when the joint turns less than
    a full turn (the Unitree G1's shoulder pitch): the seed is then skipped.
    """
    q = np.array(q, dtype=float)
    q[0] += (angle + np.pi) % (2.0 * np.pi) - np.pi
    if q[0] > upper:
        q[0] -= 2.0 * np.pi
    elif q[0] < lower:
        q[0] += 2.0 * np.pi
    if not lower <= q[0] <= upper:
        return None
    return q


def _no_place_pose_message(
    arm_name: str,
    faces: List[RestingFace],
    region: PlacementRegion,
    ruled_out: Dict[int, str],
    failures: Dict[int, Counter],
) -> str:
    lines = [f"{arm_name} found no place pose in the placement region. Faces:"]
    for face in faces:
        n = (np.round(face.normal_Object, 3) + 0.0).tolist()  # no "-0.0"
        if face.index in ruled_out:
            reason = f"grasp: {ruled_out[face.index]}"
        elif (
            region.allowed_faces is not None and face.index not in region.allowed_faces
        ):
            reason = "not allowed by the region"
        elif face.index in failures and failures[face.index]:
            counts = failures[face.index]
            reason = ", ".join(f"{why}: {counts[why]}" for why in sorted(counts))
            reason += " place poses failed"
        else:
            reason = "no place pose fits inside the region"
        lines.append(f"  face {face.index} (normal {n} in the object frame): {reason}")
    return "\n".join(lines)
