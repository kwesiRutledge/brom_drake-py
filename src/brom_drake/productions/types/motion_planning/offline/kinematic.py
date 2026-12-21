from dataclasses import dataclass
import os
from typing import Callable, List, Optional, Tuple
from brom_drake.watchers.diagram_watcher.diagram_watcher_options import (
    DiagramWatcherOptions,
)

import networkx as nx
import numpy as np
from pydrake.all import (
    RotationMatrix,
    Quaternion,
    RollPitchYaw,
    Solve,
    SolutionResult,
    InverseKinematics,
    ModelInstanceIndex,
)
from pydrake.common.value import AbstractValue
from pydrake.math import RigidTransform
from pydrake.multibody.parsing import Parser
from pydrake.multibody.plant import MultibodyPlant
from pydrake.systems.framework import Diagram, Context
from pydrake.systems.primitives import ConstantVectorSource, ConstantValueSource

# Internal Imports
from brom_drake.motion_planning.systems.async_planner import (
    AsyncPlannerSystem,
    AsyncPlanningConfig,
)
from brom_drake.motion_planning.systems.prototypical_planner import (
    PrototypicalPlannerSystem,
)
from brom_drake.productions.types import BaseProduction
from brom_drake.productions.types.base.scenario import (
    PoseParam,
    Scenario as BaseScenario,
    VectorParam,
    param,
)
from brom_drake.productions.roles.all import kKinematicMotionPlanner, Role
from brom_drake.file_manipulation.urdf.shapes.sphere import SphereDefinition
from brom_drake.file_manipulation.urdf.simple_writer.urdf_definition import (
    SimpleShapeURDFDefinition,
)
from brom_drake.utils import Performer, MotionPlan
from brom_drake.utils.collision_checking import (
    DEFAULT_PLANNER_COLLISION_THRESHOLD,
    CollisionCheckMethod,
)
from brom_drake.utils.metadata_recording import create_summary_for_LeafSystem
from brom_drake.utils.model_instances import summarize_model_instance_with_dict


class KinematicMotionPlanningProduction(BaseProduction):
    """
    *Description*

    This class defines a basic kinematic motion planning production.

    It includes the ability to define start and goal configurations or poses,
    and to add them to the plant as visual elements.

    .. important::

        This production assumes that either the start pose or configuration is defined.
        (One can be inferred from the other using inverse kinematics, if needed.)
        Similarly, either the goal pose or configuration must be defined.

    *Parameters*

    start_configuration: np.ndarray, optional
        The starting configuration of the robot, by default None.

    start_pose: RigidTransform, optional
        The starting pose of the robot, by default None.

    goal_configuration: np.ndarray, optional
        The goal configuration of the robot, by default None.

    goal_pose: RigidTransform, optional
        The goal pose of the robot, by default None.
    """

    @dataclass
    class Scenario(BaseScenario):
        """
        *Description*

        The initial conditions of a kinematic motion planning production
        that a caller may
        change (see :py:class:`~brom_drake.productions.types.base.scenario.Scenario`).
        Each field is a keyword argument of the constructor; a configuration
        and a pose are alternatives, so at most one of each pair may be set.

        The bounds here are loose because they cannot depend on the arm.
        A concrete production should re-declare these fields with its arm's
        joint count and limits and its own workspace.
        """

        mutually_exclusive = (
            ("start_configuration", "start_pose"),
            ("goal_configuration", "goal_pose"),
        )

        start_configuration: list = param(
            VectorParam(None, -2.0 * np.pi, 2.0 * np.pi, "rad"),
            description="Joint positions of the arm at the start.",
            subject="robot",
        )
        start_pose: dict = param(
            PoseParam(xyz_min=(-2.0, -2.0, -0.5), xyz_max=(2.0, 2.0, 2.5)),
            description=(
                "Pose of the robot's target frame (for example its gripper) at "
                "the start, in the world frame."
            ),
            subject="robot",
        )

        goal_configuration: list = param(
            VectorParam(None, -2.0 * np.pi, 2.0 * np.pi, "rad"),
            description="Joint positions of the arm at the goal.",
            subject="robot",
        )
        goal_pose: dict = param(
            PoseParam(xyz_min=(-2.0, -2.0, -0.5), xyz_max=(2.0, 2.0, 2.5)),
            description=(
                "Pose of the robot's target frame (for example its gripper) at "
                "the goal, in the world frame."
            ),
            subject="robot",
        )

    def __init__(
        self,
        start_configuration: np.ndarray = None,
        start_pose: RigidTransform = None,
        goal_configuration: np.ndarray = None,
        goal_pose: RigidTransform = None,
        **kwargs,
    ):
        super().__init__(**kwargs)
        # Note the following objects will exist:
        # - self.plant
        # - self.scene_graph

        # Start and Goal Configurations
        self._start_config = start_configuration
        self._goal_config = goal_configuration

        # Start and Goal Poses
        self._start_pose = start_pose
        self._goal_pose = goal_pose

        # Create placeholder for the robot model index
        self.robot_model_idx_ = None

    def add_supporting_cast(self):
        """
        *Description*

        Create illustrations for the start and goal poses to the builder.

        .. important::

            The child classes of this base class should add their
            own logic to their own add_supporting_cast() method, and
            then call this method via super().add_supporting_cast().

            This method is only meant to add the start and goal visualizations
            to the plant.

        .. warning::

            We recommend that the plant NOT be finalized before calling this method.
            This is because this method adds visual elements to the plant.


        *Usage*

        To demonstrate how to use this method in a child class, see the
        following example: ::

            class MyKinematicMotionPlanningProduction(KinematicMotionPlanningProduction):
                # Some code here...

                def add_supporting_cast(self):
                    # First, call the parent class's method to add start and goal visuals
                    super().add_supporting_cast()

                    # Then, add the robot and anything else
                    self.add_robot_to_plant(self.plant)

                    # Finally, finalize the plant
                    self.plant.Finalize()

                    # Create systems which share the pose where the start and goal
                    # are located.
                    self.add_start_and_goal_sources_to_builder()



        """
        # Add visual elements for the start and goal poses
        self.add_start_and_goal_to_plant(self.plant)

    def add_robot_source_system(self):
        """
        *Description*

        This method adds a source for providing the motion planner
        with the model index for the robot that we are trying to control.
        """
        # Setup

        # Create AbstractValueSource
        robot_source_system = ConstantValueSource(
            AbstractValue.Make(self.robot_model_idx_)
        )
        robot_source_system.set_name("robot_model_index_source")

        self.builder.AddSystem(robot_source_system)

    def add_start_and_goal_to_plant(self, plant: MultibodyPlant):
        """
        *Description*

        Add 3D visualizations of the pose where the start and goal
        are for the current production.

        .. tip::

            Feel free to overwrite this if you have specific sizes of the start and goal in mind,
            or if you want to add more than just spheres, etc.

        *Parameters*

        plant: pydrake.multibody.plant.MultibodyPlant
            The plant to add the start and goal to.
        """

        # Create a sphere for the start
        start_sphere_defn = SimpleShapeURDFDefinition(
            name="start_sphere",
            shape=SphereDefinition(radius=0.1),
            create_collision=False,
            color=np.array([0, 0.3, 0.8, 0.3]),
        )
        start_sphere_urdf_location = (
            self._brom_dir / "models" / "spheres" / "start.urdf"
        )
        os.makedirs(start_sphere_urdf_location.parent, exist_ok=True)

        start_sphere_defn.write_to_file(start_sphere_urdf_location)

        # Load the start sphere into the plant and rigidly attach it at the start_pose
        start_sphere_model_idx = Parser(plant).AddModels(
            str(start_sphere_urdf_location)
        )[0]
        plant.WeldFrames(
            plant.world_frame(),
            plant.GetFrameByName("start_sphere_base_link", start_sphere_model_idx),
            self.start_pose,
        )

        # Create a sphere for the goal
        goal_sphere_defn = SimpleShapeURDFDefinition(
            name="end_sphere",
            shape=SphereDefinition(radius=0.1),
            create_collision=False,
            color=np.array([0, 0.8, 0.3, 0.3]),
        )
        goal_sphere_urdf_location = self._brom_dir / "models" / "spheres" / "end.urdf"
        os.makedirs(goal_sphere_urdf_location.parent, exist_ok=True)

        str(goal_sphere_defn.write_to_file(goal_sphere_urdf_location))
        # Load the start sphere into the plant and rigidly attach it at the start_pose
        goal_sphere_model_idx = Parser(plant).AddModels(str(goal_sphere_urdf_location))[
            0
        ]
        plant.WeldFrames(
            plant.world_frame(),
            plant.GetFrameByName(
                f"{goal_sphere_defn.name}_base_link", goal_sphere_model_idx
            ),
            self.goal_pose,
        )

    def add_start_and_goal_sources_to_builder(self):
        """
        *Description*

        This method will add the start and goal sources to the builder.

        .. warning::

            The plant must be finalized before calling this method.
        """
        # Input Processing
        assert (
            self.plant.is_finalized()
        ), "Plant must be finalized before adding start and goal sources."

        # Add the start and goal poses to the builder
        self.add_start_source_system()
        self.add_goal_source_system()

    def add_start_source_system(self):
        """
        *Description*

        Add a source system for the start pose.
        This will be a ConstantVectorSource that outputs the start configuration
        in the diagram.
        """
        # Setup

        # Adds a source system for the start pose to the builder
        start_source_system = ConstantVectorSource(self.start_configuration)
        start_source_system.set_name("start_configuration")

        self.builder.AddSystem(start_source_system)

    def add_goal_source_system(self):
        """
        *Description*

        Add a source system for the goal pose.

        This will be a ConstantVectorSource that outputs the goal configuration
        in the diagram.
        """
        # Setup

        # Adds a source system for the goal pose to the builder
        goal_source_system = ConstantVectorSource(self.goal_configuration)
        goal_source_system.set_name("goal_configuration")

        self.builder.AddSystem(goal_source_system)

    def add_main_cast(
        self,
        cast: List[Tuple[Role, Performer]] = [],
    ):
        """
        *Description*

        This small modification to the normal add_main_cast()
        function includes a call to create the optional inputs if needed.

        *Parameters*

        cast: List[Tuple[Role, Performer]], optional
            The cast to add to the production, by default [].
        """
        # Setup

        # Default
        super().add_main_cast(cast=cast)

        # Create optional outputs, if needed
        for role_ii, performer_ii in cast:
            self.create_optional_outputs_if_necessary(role_ii, performer_ii)

    def create_optional_outputs_if_necessary(
        self,
        role: Role,  # This role will always be the Motion Planner, won't it?
        performer: Performer,
    ):
        """
        Description
        -----------
        This method checks to see if all optional outputs were connected
        for the given role. If all of them were, then we do nothing.
        If any of the optional outputs were NOT connected,
        then we add a dummy value to replace it.

        Requirements
        ------------
        This method should only be called after the full production has
        been built. Otherwise, this may have unexpected behavior.

        :return:
        """
        # Setup

        # Iterate through all OPTIONAL OUTPUTS
        # for assignment_ii in role.port_assignments:
        #     # Should we investigate this port?
        #     investigate_this_assignment = assignment_ii.pairing_type == PairingType.kOutput
        #     investigate_this_assignment = investigate_this_assignment and \
        #                                   (not assignment_ii.is_required)
        #
        #     if not investigate_this_assignment:
        #         continue # Skip this assignment value if it doesn't satisfy this
        #
        #     # Otherwise, check to see if we have the desired output port
        #     if performer.HasOutputPort(assignment_ii.performer_port_name):
        #         continue # If performer has the output port, then we should have already connected it; skip.
        #
        #     # If performer DOES NOT HAVE

        # TODO(kwesi): Maybe move above, general code to somewhere else?
        if role.name != "OfflineMotionPlanner":
            raise ValueError(
                f'Expected role for OfflineMotionPlanning Production to be "OfflineMotionPlanner";'
                + f"received {role.name}"
            )

        # Check to see if performer has the LAST assignment in the motion planning role
        last_assignment = role.port_assignments[-1]
        if last_assignment.performer_port_name != "plan_is_ready":
            raise ValueError(
                f'Expected last port assignment to be "plan_is_ready" assignment, but'
                + f'received an assignment with performer_port_name "{last_assignment.performer_port_name}"'
            )

        if performer.HasOutputPort(last_assignment.performer_port_name):
            return  # Do nothing; performer should already be connected

        # If the performer does not have plan_is_ready port, then
        # let's create a dummy value and connect it to the right place.
        plan_ready_source = ConstantValueSource(
            AbstractValue.Make(True),
        )
        self.builder.AddSystem(plan_ready_source)

        # Find system we want to connect it to
        systems_list = last_assignment.find_any_matching_input_targets(self.builder)
        assert len(systems_list) == 1, (
            f'Expected 1 system to have port "{last_assignment.external_target_name}",'
            + f" but found {len(systems_list)} systems with that output port."
        )
        # TODO(kwesi): Perhaps move more of these error assertions to a separate file?

        self.builder.Connect(
            plan_ready_source.get_output_port(),
            systems_list[0].GetInputPort(last_assignment.external_target_name),
        )

    def define_pose_ik_problem(
        self,
        pose_WorldTarget: RigidTransform,
        target_frame_name: str,
        eps0: float = 2.5e-2,
        orientation_cost_scaling: float = 0.25,
    ) -> InverseKinematics:
        """
        Description
        -----------
        Sets up the inverse kinematics problem for reaching a target pose
        with one frame of the plant. The translation of the target is enforced
        as a hard constraint (within a box of half-width ``eps0`` around the
        target translation), while the target orientation is only added as a
        soft cost. The problem does not include any collision avoidance.

        :param pose_WorldTarget: The desired pose of the target frame, expressed in the world frame.
        :param target_frame_name: The name of the plant frame that should reach the pose.
        :param eps0: Half-width (in meters) of the box, along each world axis,
            that the target frame's origin must lie in.
        :param orientation_cost_scaling: The weight of the orientation cost.
        :return: The (unsolved) inverse kinematics problem.
        """
        # Setup

        # Create IK Problem
        ik_problem = InverseKinematics(self.plant)

        # Add Pose Target
        ik_problem.AddPositionConstraint(
            self.plant.world_frame(),
            pose_WorldTarget.translation(),
            self.plant.GetFrameByName(target_frame_name),
            (-np.ones((3,)) * eps0).reshape((-1, 1)),
            (+np.ones((3,)) * eps0).reshape((-1, 1)),
        )

        # TODO(kwesi): Add OrientationCosntraint
        # ik_problem.AddOrientationConstraint(
        #     self.plant.world_frame(),
        #     RotationMatrix(Quaternion(input_pose_vec[3:]).rotation()),
        #     self.plant.GetFrameByName("ft_frame"),
        #     RotationMatrix.Identity(),
        #     0.25,
        # )

        ik_problem.AddOrientationCost(
            self.plant.world_frame(),
            pose_WorldTarget.rotation(),
            self.plant.GetFrameByName(target_frame_name),
            RotationMatrix.Identity(),
            orientation_cost_scaling,
        )

        return ik_problem

    def easy_cast_and_build(
        self,
        planning_algorithm: Callable[
            [np.ndarray, np.ndarray, Callable[[np.ndarray], bool]],
            Tuple[MotionPlan, bool],
        ],
        with_watcher: bool = True,
        async_planning: Optional[AsyncPlanningConfig] = None,
        watcher_options: Optional[DiagramWatcherOptions] = None,
        collision_threshold: float = DEFAULT_PLANNER_COLLISION_THRESHOLD,
        collision_check_method: CollisionCheckMethod = CollisionCheckMethod.PENETRATION,
    ) -> Tuple[Diagram, Context]:
        """
        Description
        -----------
        This function is used to easily cast and build the production.
        It adds the supporting cast, wraps ``planning_algorithm`` in a planner
        system that fills the motion planner role, and builds the production.
        :param planning_algorithm: The algorithm that we will use to
            plan the motion. It is called with the start configuration, the goal
            configuration and a collision-checking function ``q -> bool`` that
            returns True when the configuration ``q`` is in collision. It may
            return a ``(plan, goal_node_index)`` tuple, a ``networkx.DiGraph``
            or a numpy array of configurations (see
            ``PrototypicalPlannerSystem.planning_result_to_array``). A
            ``goal_node_index`` of -1 raises a ``RuntimeError`` when the plan is
            used.
        :param with_watcher: A Boolean that determines whether to add a watcher
            to the diagram. Defaults to True.
        :param watcher_options: Watcher configuration; None preserves the default settings.
        :param collision_threshold: Collision threshold in meters (default 1 cm).
            It is interpreted according to ``collision_check_method``.
        :param collision_check_method: Penetration depth (default) or signed distance.
        :param async_planning: If given, plan in the background while the simulation
            runs (see AsyncPlanningConfig): planning starts at plan_start_time from the
            robot's configuration at that time, and the plan is released after
            planning_latency seconds of simulation time. If None (default), plan
            immediately, pausing the simulation while planning.
        :return: The built diagram and its context, to be used to create the
            ``Simulator``.
        """
        # Setup

        # Add all elements to the builder
        self.add_supporting_cast()
        print("added supporting cast")

        # Create a planner from the algorithm
        # (AsyncPlannerSystem plans in the background while the simulation runs,
        # starting from the robot's configuration at async_planning.plan_start_time)
        planner_kwargs = dict(
            robot_model_idx=self.robot_model_index,
            collision_threshold=collision_threshold,
            collision_check_method=collision_check_method,
        )
        if async_planning is None:
            prototypical_planner = PrototypicalPlannerSystem(
                self.plant, self.scene_graph, planning_algorithm, **planner_kwargs
            )
        else:
            prototypical_planner = AsyncPlannerSystem(
                self.plant,
                self.scene_graph,
                planning_algorithm,
                config=async_planning,
                **planner_kwargs,
            )

        # Cast the production using the prototypical planner
        planner_role = self.suggested_roles[0]

        # Fulfill each role-performer pair in the casting_call list
        self.fill_role(planner_role, prototypical_planner)
        print("filled role")

        self.create_optional_outputs_if_necessary(planner_role, prototypical_planner)

        # Build
        return self.build_production(
            with_watcher=with_watcher, watcher_options=watcher_options
        )

    @property
    def goal_configuration(self) -> np.ndarray:
        """
        Get the goal configuration. If the production was given a goal
        configuration, it is returned directly. Otherwise, if it was given a goal
        pose, the configuration is computed with solve_pose_ik_problem
        (which ignores obstacles, so the result may be in collision).
        If neither was defined, a NotImplementedError is raised.

        :return: The goal joint configuration of the robot.
        :raises NotImplementedError: If neither a goal configuration nor a goal pose is defined.
        """
        if self._goal_config is not None:
            return self._goal_config
        elif self._goal_pose is not None:
            # Use the goal pose to get the goal configuration
            # Using the IK solver (potentially buggy because default ik problem ignores obstacles)
            return self.configuration_for_pose("goal", self._goal_pose)
        else:
            raise NotImplementedError(
                "This function should be implemented by the subclass."
            )

    @property
    def goal_pose(self) -> RigidTransform:
        """
        Get the goal pose. If the production was given a goal pose, it is
        returned directly. A goal pose is NOT computed from a goal configuration,
        because that requires forward kinematics for your specific scene.

        :return: The goal pose of the robot's target frame.
        :raises NotImplementedError: If no goal pose was given (including when
            only a goal configuration was given); subclasses may override this property.
        """
        if self._goal_pose is not None:
            return self._goal_pose
        elif self._goal_config is not None:
            # The user would need to define a forward kinematics function,
            # to convert the goal configuration to a goal pose.
            raise NotImplementedError(
                "It looks like you are trying to get the goal pose from the goal configuration.\n"
                + "This is not implemented (yet!) because it would require solving the forward kinematics"
                + "problem for your specific scene.\n"
                + "Please implement your own goal_pose() function with a custom forward kinamtics function"
                + " (see ChemLab2's forward kinematics function) to convert the goal configuration to a goal pose."
            )
            # TODO(kwesi): Is there a way to do this without knowing about the user's robot?
        else:
            raise NotImplementedError(
                "This function should be implemented by the subclass."
            )

    def _record_metadata(self):
        # Update metadata dictionary with information about the start and goal poses and configurations.
        # Use the backing fields directly so metadata recording does not trigger property accessors
        # that may raise NotImplementedError when a subclass intentionally leaves a value unset.
        self._metadata["start_configuration"] = (
            self._start_config.tolist() if self._start_config is not None else None
        )
        self._metadata["goal_configuration"] = (
            self._goal_config.tolist() if self._goal_config is not None else None
        )
        self._metadata["start_pose"] = (
            self._start_pose.GetAsMatrix4().tolist()
            if self._start_pose is not None
            else None
        )
        self._metadata["goal_pose"] = (
            self._goal_pose.GetAsMatrix4().tolist()
            if self._goal_pose is not None
            else None
        )

        # Save information about the robot's model
        self._metadata["robot_model"] = summarize_model_instance_with_dict(
            plant=self.plant,
            model_instance=self.robot_model_index,
        )

        # Record metadata about the plant
        if "leaf_systems" not in self._metadata:
            self._metadata["leaf_systems"] = {}

        self._metadata["leaf_systems"][self.plant.get_name()] = (
            create_summary_for_LeafSystem(self.plant)
        )

        return super()._record_metadata()

    @property
    def robot_model_index(self) -> ModelInstanceIndex:
        """
        Get the robot model index. This should be defined by the subclass.
        :return:
        """
        if self.robot_model_idx_ is not None:
            return self.robot_model_idx_
        else:
            raise NotImplementedError(
                "This function should be implemented by the subclass."
            )

    @property
    def start_configuration(self) -> np.ndarray:
        """
        Get the start configuration. If the production was given a start
        configuration, it is returned directly. Otherwise, if it was given a start
        pose, the configuration is computed with solve_pose_ik_problem
        (which ignores obstacles, so the result may be in collision).
        If neither was defined, a NotImplementedError is raised.

        :return: The start joint configuration of the robot.
        :raises NotImplementedError: If neither a start configuration nor a start pose is defined.
        """
        if self._start_config is not None:
            return self._start_config
        elif self._start_pose is not None:
            # Use the start pose to get the start configuration
            # Using the IK solver (potentially buggy because default ik problem ignores obstacles)
            return self.configuration_for_pose("start", self._start_pose)
        else:
            raise NotImplementedError(
                "This function should be implemented by the subclass."
            )

    @property
    def start_pose(self) -> RigidTransform:
        """
        Get the start pose. If the production was given a start pose, it is
        returned directly. A start pose is NOT computed from a start configuration,
        because that requires forward kinematics for your specific scene.

        :return: The start pose of the robot's target frame.
        :raises NotImplementedError: If no start pose was given (including when
            only a start configuration was given); subclasses may override this property.
        """
        if self._start_pose is not None:
            return self._start_pose
        elif self._start_config is not None:
            # The user would need to define a forward kinematics function,
            # to convert the start configuration to a start pose.
            raise NotImplementedError(
                "It looks like you are trying to get the start pose from the start configuration.\n"
                + "This is not implemented (yet!) because it would require solving the forward kinematics"
                + "problem for your specific scene.\n"
                + "Please implement your own start_pose() function with a custom forward kinamtics function"
                + " (see ChemLab2's forward kinematics function) to convert the start configuration to a start pose."
            )
            # TODO(kwesi): Is there a way to do this without knowing about the user's robot?
        else:
            raise NotImplementedError(
                "This function should be implemented by the subclass."
            )

    @property
    def suggested_roles(self):
        return [kKinematicMotionPlanner]

    def solve_pose_ik_problem(
        self,
        pose_WorldTarget: RigidTransform,
        frame_name: str = "ft_frame",
        robot_joint_names: list = None,
    ) -> np.ndarray:
        """
        Description
        -----------
        Solves an inverse kinematics problem (see define_pose_ik_problem)
        for the given pose and returns the resulting joint configuration of the robot.
        Obstacles are ignored, so the returned configuration may be in collision.

        :param pose_WorldTarget: The desired pose of the target frame, expressed in the world frame.
        :param frame_name: The name of the plant frame that should reach the pose
            (default ``"ft_frame"``).
        :param robot_joint_names: The position names (with model instance prefix)
            to extract from the IK solution. If None, all position names of the
            production's robot model instance are used.
        :return: The joint positions of the robot, in the order they appear in the plant.
        :raises AssertionError: If the plant is not defined or the solver
            does not find a solution.
        """
        # Input Processing
        assert (
            self.plant is not None
        ), "Plant must be defined before solving IK problem!"

        # Setup

        # Define Problem
        ik_problem = self.define_pose_ik_problem(
            pose_WorldTarget,
            frame_name,
        )

        # Solve problem
        ik_program = ik_problem.prog()
        ik_result = Solve(ik_program)

        assert (
            ik_result.get_solution_result() == SolutionResult.kSolutionFound
        ), f"Solution result was {ik_result.get_solution_result()}; need SolutionResult.kSolutionFound to make RRT Plan!"

        q_solution = ik_result.get_x_val()
        # print(f"solved ik problem: {q_solution}")

        # Extract only the positions that correspond to our robot's joints
        if robot_joint_names is None:
            robot_joint_names = self.plant.GetPositionNames(
                self.robot_model_index, add_model_instance_prefix=True
            )

        all_joint_names = self.plant.GetPositionNames()
        q_out_list = []
        for ii, joint_name in enumerate(all_joint_names):
            if joint_name in robot_joint_names:
                q_out_list.append(q_solution[ii])

        # print(f"q_out_list: {q_out_list}")

        return np.array(q_out_list)
