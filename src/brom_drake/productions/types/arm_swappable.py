"""
A mixin for productions that let the user choose the arm when the production
is constructed (see ``brom_drake.stations.classical.ArmChoice``).

``ArmSwappableMixin`` holds the code that depends on the arm, in one place:
building the station, inverse kinematics and forward kinematics. Mix it in
before the production's base class, so its methods take precedence::

    class MyProduction(ArmSwappableMixin, MotionPlanningAndGraspingProduction):
        def __init__(self, arm=ArmChoice.kUR10e, **kwargs):
            super().__init__(**kwargs)
            self.setup_arm(arm, ...)
"""

from typing import Optional, Union

import numpy as np
from pydrake.all import (
    Frame,
    InverseKinematics,
    MultibodyPlant,
    RigidTransform,
    Solve,
)

# Internal Imports
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical import (
    ARM_SPECS,
    ArmChoice,
    ArmSpec,
    ClassicalArmStation,
    make_station,
)


class ArmSwappableMixin:
    """
    *Description*

    Station creation, inverse kinematics and forward kinematics for a
    production whose arm is chosen at construction time.

    Call ``setup_arm()`` in the production's constructor, after the base
    class's constructor. It builds the station for the chosen arm and sets the
    attributes that productions share: ``station``, ``arm``,
    ``robot_model_idx_``, ``plant`` and ``scene_graph``.

    *Kinematics*

    ``solve_pose_ik_problem()`` and ``solve_forward_kinematics_problem_for_arm()``
    use their own finalized copy of the station (``kinematics_station``), built
    with the same arm, gripper and mount pose. So they work before the
    production's plant is finalized, and objects in the scene do not change
    their answers. Inverse kinematics ignores collisions.

    *Attributes*

    n_ik_initial_guesses: int
        How many initial guesses inverse kinematics tries before giving up
        (the seed, if any, then the default configuration, then random
        configurations within the joint limits), by default 50.

    ik_position_tolerance: float
        How far (in meters, along each world axis) the target frame's origin
        may be from the target position, by default 1e-4.

    ik_orientation_tolerance: float
        How far (in radians) the target frame's orientation may be from the
        target orientation, by default 1e-3.

    ik_random_seed: int
        The seed for the random initial guesses, by default 0, so that
        inverse kinematics gives the same answer every time.
    """

    n_ik_initial_guesses: int = 50
    ik_position_tolerance: float = 1e-4
    ik_orientation_tolerance: float = 1e-3
    ik_random_seed: int = 0

    def setup_arm(
        self,
        arm: Union[ArmChoice, str],
        gripper_type: Optional[GripperType] = None,
        time_step: float = 1e-3,
        meshcat_port_number: Optional[int] = 7001,
        X_WorldBase: Optional[RigidTransform] = None,
    ) -> ClassicalArmStation:
        """
        *Description*

        Builds the station for the chosen arm (not finalized, so the production
        can still add its scene to the plant) and records the arm's details.

        *Parameters*

        arm: ArmChoice or str
            The arm to use, as an ``ArmChoice`` or its value (e.g., ``"ur10e"``).

        gripper_type: GripperType, optional
            The gripper to mount on the arm. By default (None), the arm's
            ``default_gripper_type`` (the Robotiq 2F-85, or the Dex1-1 for the
            Unitree G1).

        time_step: float, optional
            The time step of the station's plants, by default 1e-3.

        meshcat_port_number: int, optional
            The port for meshcat visualization, by default 7001.
            Use None to disable meshcat.

        X_WorldBase: RigidTransform, optional
            The pose of the arm's base in the world frame (e.g., the top of a
            pedestal). By default (None), the station's default: the world
            origin, or for the Unitree G1 its pelvis at standing height above
            it. ``self.X_WorldBase`` is then the station's pose.

        *Returns*

        station: ClassicalArmStation
            The station, also saved as ``self.station``.

        *Raises*

        ValueError
            If ``arm`` is a string that names no ``ArmChoice``.
        """
        self.arm_choice = ArmChoice(arm)
        self.arm_spec: ArmSpec = ARM_SPECS[self.arm_choice]
        self.gripper_type = (
            self.arm_spec.default_gripper_type if gripper_type is None else gripper_type
        )
        self.time_step = time_step
        self.meshcat_port_number = meshcat_port_number
        # None lets the station choose (the G1 stands on the world origin);
        # afterwards, the station's pose is the production's
        self.X_WorldBase = None if X_WorldBase is None else RigidTransform(X_WorldBase)

        self.station = self.make_station(meshcat_port_number=meshcat_port_number)
        self.X_WorldBase = RigidTransform(self.station.X_WorldBase)
        self.arm = self.station.arm
        self.robot_model_idx_ = self.arm
        self.plant, self.scene_graph = self.station.plant, self.station.scene_graph

        # Built on first use by the kinematics methods
        self._kinematics_station: Optional[ClassicalArmStation] = None

        return self.station

    def make_station(
        self, meshcat_port_number: Optional[int] = None
    ) -> ClassicalArmStation:
        """
        *Description*

        Builds a new (unfinalized) station for the production's arm, with the
        production's gripper, time step and mount pose.

        *Parameters*

        meshcat_port_number: int, optional
            The port for meshcat visualization, by default None (no meshcat).
        """
        return make_station(
            self.arm_choice,
            time_step=self.time_step,
            meshcat_port_number=meshcat_port_number,
            gripper_type=self.gripper_type,
            X_WorldBase=self.X_WorldBase,
        )

    @property
    def kinematics_station(self) -> ClassicalArmStation:
        """
        *Description*

        A finalized copy of the production's station (same arm, gripper and
        mount pose, no meshcat), used for inverse and forward kinematics.
        It is built the first time it is needed.
        """
        if self._kinematics_station is None:
            station = self.make_station(meshcat_port_number=None)
            station.Finalize()
            self._kinematics_station = station
        return self._kinematics_station

    def find_frame(self, frame_name: str) -> Frame:
        """
        *Description*

        Finds a frame of the arm or of the gripper in the kinematics station's
        plant (e.g., ``"end_effector"`` on the arm, or ``"robotiq_arg2f_base_link"``
        on the gripper).

        *Raises*

        ValueError
            If neither the arm nor the gripper has a frame with that name.
        """
        station = self.kinematics_station
        plant: MultibodyPlant = station.plant
        instances = [station.arm]
        if getattr(station, "gripper", None) is not None:
            instances.append(station.gripper)

        for instance in instances:
            if plant.HasFrameNamed(frame_name, instance):
                return plant.GetFrameByName(frame_name, instance)

        raise ValueError(
            f"Neither the arm ({self.arm_choice.value}) nor its gripper has a "
            f"frame named '{frame_name}'."
        )

    def solve_pose_ik_problem(
        self,
        X_WorldTarget: RigidTransform,
        frame_name: str = "end_effector",
        q_seed: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        """
        *Description*

        Finds arm joint positions that put the frame ``frame_name`` at the pose
        ``X_WorldTarget`` (within ``ik_position_tolerance`` and
        ``ik_orientation_tolerance``), ignoring collisions.

        The solver is local, so one initial guess can fail where another
        succeeds. It tries up to ``n_ik_initial_guesses`` guesses: ``q_seed``
        (if given), the default configuration, and then random configurations
        within the joint limits (seeded by ``ik_random_seed``, so the answer
        repeats). It returns the first solution that, checked with forward
        kinematics, is within both tolerances of the target.

        When ``q_seed`` is given, the solver also prefers solutions close to it,
        and each revolute joint of the answer is turned by whole turns
        (within its limits) to be as close to the seed as possible. Seeding
        each solve with the previous solution keeps a sequence of nearby poses
        from jumping between different joint solutions.

        *Parameters*

        X_WorldTarget: RigidTransform
            The desired pose of the frame in the world frame.

        frame_name: str, optional
            A frame on the arm or the gripper, by default "end_effector"
            (between the gripper's fingertips). Use "robotiq_arg2f_base_link"
            for the gripper's base, the frame that grasps are given in.

        q_seed: np.ndarray, optional
            Arm joint positions to try first and to stay close to.

        *Returns*

        q_arm: np.ndarray
            The arm's joint positions (``arm_spec.num_dofs`` values).

        *Raises*

        ValueError
            If the frame is not found, or ``q_seed`` has the wrong length.

        RuntimeError
            If no initial guess leads to a solution within the tolerances.
        """
        station = self.kinematics_station
        plant: MultibodyPlant = station.plant
        arm = station.arm
        frame = self.find_frame(frame_name)
        n_dofs = self.arm_spec.num_dofs

        if q_seed is not None:
            q_seed = np.asarray(q_seed, dtype=float)
            if q_seed.shape != (n_dofs,):
                raise ValueError(
                    f"q_seed has {q_seed.size} values; {self.arm_choice.value} "
                    f"has {n_dofs} joints."
                )

        # Define the problem: the frame's pose must be within tolerance of the target
        ik_problem = InverseKinematics(plant)
        # Constrain to half of each tolerance: the solver may end slightly outside
        # its constraints (e.g., when the seed cost pulls it to their edge), and
        # every solution is checked against the full tolerances before it is returned.
        tolerance = np.full((3, 1), 0.5 * self.ik_position_tolerance)
        ik_problem.AddPositionConstraint(
            plant.world_frame(),
            X_WorldTarget.translation(),
            frame,
            -tolerance,
            tolerance,
        )
        # Orientation: points 1 m along the frame's x and z axes must be near their
        # targets too. (Drake's orientation constraint bounds the angle's cosine,
        # which is flat near zero, so solvers overshoot small angle tolerances.)
        # Rotating by theta moves each point by about theta meters relative to the
        # origin, so these boxes keep the angle within ik_orientation_tolerance.
        lever_arm = 1.0
        axis_tolerance = np.full(
            (3, 1), 0.25 * self.ik_orientation_tolerance * lever_arm
        )
        for axis in [np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0])]:
            p_FrameQ = lever_arm * axis
            ik_problem.AddPositionConstraint(
                frame,
                p_FrameQ,
                plant.world_frame(),
                (X_WorldTarget @ p_FrameQ).reshape((3, 1)) - axis_tolerance,
                (X_WorldTarget @ p_FrameQ).reshape((3, 1)) + axis_tolerance,
            )
        program = ik_problem.prog()

        # Prefer solutions close to the seed
        q_all = ik_problem.q()
        guess_context = plant.CreateDefaultContext()
        if q_seed is not None:
            plant.SetPositions(guess_context, arm, q_seed)
            arm_indices = plant.GetPositionsFromArray(
                arm, np.arange(plant.num_positions(), dtype=float)
            ).astype(int)
            q_arm_vars = q_all[arm_indices]
            program.AddQuadraticErrorCost(np.eye(n_dofs), q_seed, q_arm_vars)

        # Initial guesses: the seed, the default configuration, then random ones
        guesses = []
        if q_seed is not None:
            guesses.append(plant.GetPositions(guess_context))
        default_context = plant.CreateDefaultContext()
        guesses.append(plant.GetPositions(default_context))

        rng = np.random.default_rng(self.ik_random_seed)
        lower = plant.GetPositionsFromArray(arm, plant.GetPositionLowerLimits())
        upper = plant.GetPositionsFromArray(arm, plant.GetPositionUpperLimits())
        while len(guesses) < self.n_ik_initial_guesses:
            plant.SetPositions(default_context, arm, rng.uniform(lower, upper))
            guesses.append(plant.GetPositions(default_context))

        last_result, n_outside_tolerance = None, 0
        for guess in guesses[: self.n_ik_initial_guesses]:
            last_result = Solve(program, guess)
            if not last_result.is_success():
                continue
            q_arm = plant.GetPositionsFromArray(arm, last_result.get_x_val())
            if self._reaches(q_arm, X_WorldTarget, frame_name):
                if q_seed is not None:
                    q_arm = self._turned_toward(q_arm, q_seed, lower, upper)
                return q_arm
            n_outside_tolerance += 1

        raise RuntimeError(
            f"{self.arm_choice.value} could not reach the pose\n{X_WorldTarget}\n"
            f"with frame '{frame_name}' after {self.n_ik_initial_guesses} "
            f"initial guesses ({n_outside_tolerance} solver solutions were outside "
            f"the tolerances; last solver result: "
            f"{last_result.get_solution_result() if last_result else None})."
        )

    def _turned_toward(
        self,
        q_arm: np.ndarray,
        q_seed: np.ndarray,
        lower: np.ndarray,
        upper: np.ndarray,
    ) -> np.ndarray:
        """
        *Description*

        The configuration equivalent to ``q_arm`` that is closest to
        ``q_seed``: each revolute joint is turned by the whole number of turns
        (multiples of 2 pi) that brings it nearest the seed, while staying
        within its limits. This gives the same pose, so a solver answer that
        is a full turn away from the seed (possible on arms with +/- 2 pi
        joints, such as the UR10e) does not make the arm swing a full turn.
        """
        plant: MultibodyPlant = self.kinematics_station.plant
        arm = self.kinematics_station.arm
        is_revolute = np.zeros(plant.num_positions())
        for joint_index in plant.GetJointIndices(arm):
            joint = plant.get_joint(joint_index)
            if joint.type_name() == "revolute":
                is_revolute[joint.position_start()] = 1.0
        is_revolute = plant.GetPositionsFromArray(arm, is_revolute).astype(bool)

        q = np.array(q_arm, dtype=float)
        for ii in np.flatnonzero(is_revolute):
            turned = q[ii] + 2.0 * np.pi * np.round(
                (q_seed[ii] - q[ii]) / (2.0 * np.pi)
            )
            if lower[ii] <= turned <= upper[ii]:
                q[ii] = turned
        return q

    def _reaches(
        self, q_arm: np.ndarray, X_WorldTarget: RigidTransform, frame_name: str
    ) -> bool:
        """
        *Description*

        Whether the arm at ``q_arm`` puts the frame within the inverse
        kinematics tolerances of ``X_WorldTarget``, checked with forward kinematics.
        """
        X_reached = self.solve_forward_kinematics_problem_for_arm(q_arm, frame_name)
        position_error = np.abs(X_reached.translation() - X_WorldTarget.translation())
        angle_error = (
            X_reached.rotation()
            .InvertAndCompose(X_WorldTarget.rotation())
            .ToAngleAxis()
            .angle()
        )
        slack = 1e-9
        return bool(
            np.all(position_error <= self.ik_position_tolerance + slack)
            and angle_error <= self.ik_orientation_tolerance + slack
        )

    def solve_forward_kinematics_problem_for_arm(
        self,
        q_arm: np.ndarray,
        frame_name: str = "end_effector",
    ) -> RigidTransform:
        """
        *Description*

        Computes the pose, in the world frame, of the frame ``frame_name``
        (on the arm or the gripper) when the arm is at ``q_arm``.

        *Parameters*

        q_arm: np.ndarray
            The arm's joint positions (``arm_spec.num_dofs`` values).

        frame_name: str, optional
            A frame on the arm or the gripper, by default "end_effector".

        *Returns*

        X_WorldFrame: RigidTransform
            The frame's pose in the world frame.
        """
        station = self.kinematics_station
        plant: MultibodyPlant = station.plant
        frame = self.find_frame(frame_name)

        q_arm = np.asarray(q_arm, dtype=float)
        if q_arm.shape != (self.arm_spec.num_dofs,):
            raise ValueError(
                f"q_arm has {q_arm.size} values; {self.arm_choice.value} "
                f"has {self.arm_spec.num_dofs} joints."
            )

        context = plant.CreateDefaultContext()
        plant.SetPositions(context, station.arm, q_arm)
        return frame.CalcPoseInWorld(context)
