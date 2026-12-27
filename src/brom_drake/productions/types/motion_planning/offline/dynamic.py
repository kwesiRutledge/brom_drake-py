from dataclasses import dataclass
import os
from typing import Callable, List, Optional, Tuple
from brom_drake.productions.types.base.supporting_cast import (
    apply_models_in_supporting_cast,
)
from brom_drake.watchers.diagram_watcher.diagram_watcher_options import (
    DiagramWatcherOptions,
)
from brom_drake.watchers.port_watcher.port_watcher_options import FigureNamingConvention

import networkx as nx
import numpy as np
from pydrake.all import (
    RotationMatrix,
    Quaternion,
    RollPitchYaw,
    Solve,
    SolutionResult,
    SpatialVelocity,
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
from brom_drake.productions.roles.role import Role
from brom_drake.productions.roles.motion_planners.kinematic import (
    kKinematicMotionPlanner,
)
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


class OfflineDynamicMotionPlanningProduction(BaseProduction):
    """
    *Description*

    This base class is used for defining productions where we perform
    offline motion planning WITH dynamics taken into account.

    *Parameters*

    start_configuration: np.ndarray, optional
        The starting configuration of the robot, by default None.

    start_pose: RigidTransform, optional
        The starting pose of the robot, by default None.

    goal_configuration: np.ndarray, optional
        The goal configuration of the robot, by default None.

    goal_pose: RigidTransform, optional
        The goal pose of the robot, by default None.

    *Attributes*

    initial_condition_manager: InitialConditionManager
        The production's initial state: the robot's start configuration and the
        objects' poses. Record object poses with
        ``self.initial_condition_manager.add_initial_pose(model, pose)``.

    models_in_supporting_cast: list of (ModelInstanceIndex, RigidTransform)
        Objects and their initial poses.

        .. deprecated:: 1.3.2
            Use ``self.initial_condition_manager.add_initial_pose(model, pose)``
            instead. Entries left in this list are moved into the initial
            condition manager when the production is built, with a
            ``DeprecationWarning``.

    *Usage*

    To use this class, simply subclass it and implement the required
    properties and methods. A good example of this should be found in
    the ChemLab2Production class.

    A partial example of how to use this class is shown below: ::

        class MyDynamicMotionPlanningProduction(OfflineDynamicMotionPlanningProduction):
            def __init__(
                self,
                start_configuration: np.ndarray = None,
                start_pose: RigidTransform = None,
                goal_configuration: np.ndarray = None,
                goal_pose: RigidTransform = None,
                **kwargs
            ):
                super().__init__(**kwargs)
                # Your custom initialization code here

                # Save the start and goal configurations/poses (required)

                # Do other stuff

            def add_supporting_cast(self):
                # Add visual elements for the start and goal poses
                self.add_start_and_goal_to_plant(self.plant)

                # Your custom code to add the supporting cast


    """

    @dataclass
    class Scenario(BaseScenario):
        """
        *Description*

        The initial conditions of a dynamic motion planning production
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
        # Note the following objects will exist after the super() call:
        # - self.plant
        # - self.scene_graph

        # Start and Goal Configurations
        self._start_config = start_configuration
        self._goal_config = goal_configuration

        # Start and Goal Poses
        self._start_pose = start_pose
        self._goal_pose = goal_pose

        # If the performer does not have plan_is_ready port, then
        # let's create a dummy value and connect it to the right place.
        plan_ready_source = ConstantValueSource(
            AbstractValue.Make(True),
        )
        self.plan_ready_source = self.builder.AddSystem(plan_ready_source)

        # Create placeholder for the robot model index
        self.robot_model_idx_ = None

        # Deprecated: record object poses with
        # self.initial_condition_manager.add_initial_pose instead.
        self.models_in_supporting_cast = []

    def add_supporting_cast(self):
        """
        *Description*

        This method will add the start and goal poses to the builder.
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

        Add the start and goal to this plant.

        .. note::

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

        goal_sphere_defn.write_to_file(goal_sphere_urdf_location)

        # Load the goal sphere into the plant and rigidly attach it at the goal_pose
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

            This method should only be called AFTER the plant has been finalized.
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
        Add a source system for the start pose.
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

        TODO(kwesi): Consider moving this to the base class? Don't we only need to fill one role? (Motion Planner?)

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

    def build_production(
        self,
        with_watcher: bool = True,
        watcher_options: Optional[DiagramWatcherOptions] = None,
        figure_naming_convention: FigureNamingConvention = FigureNamingConvention.kFlat,
    ) -> Tuple[Diagram, Context]:
        """
        *Description*

        This method builds the production.
        It assumes that all components have been added to the builder.

        *Parameters*

        with_watcher: bool, optional
            A Boolean that determines whether to add a watcher to the diagram.
            Default is True.

        watcher_options: DiagramWatcherOptions, optional
            Watcher configuration; None preserves the default settings.

        figure_naming_convention: FigureNamingConvention, optional
            Figure naming when watcher_options is None; defaults to kFlat.

        *Returns*

        diagram: Diagram
            The built diagram.

        diagram_context: Context
            The context for the built diagram.
            This is the context that the watcher (if any) will use.
        """
        # Setup

        # Call the parent method
        diagram, diagram_context = super().build_production(
            with_watcher=with_watcher,
            watcher_options=watcher_options,
            figure_naming_convention=figure_naming_convention,
        )

        # Deprecated: object poses now go to self.initial_condition_manager
        apply_models_in_supporting_cast(self, diagram_context)

        return diagram, diagram_context

    def create_optional_outputs_if_necessary(
        self,
        role: Role,  # This role will always be the Motion Planner, won't it?
        performer: Performer,
    ):
        """
        *Description*

        This method checks to see if all optional outputs were connected
        for the given role. If all of them were, then we do nothing.
        If any of the optional outputs were NOT connected,
        then we add a dummy value to replace it.

        .. important::

            This method should only be called after the full production has
            been built. Otherwise, this may have unexpected behavior.

        *Parameters*

        role: Role
            The role to add to the builder.

        performer: Performer
            The performer that fulfills the role.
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

        # Find system we want to connect it to
        systems_list = last_assignment.find_any_matching_input_targets(self.builder)
        assert len(systems_list) == 1, (
            f'Expected 1 system to have port "{last_assignment.external_target_name}",'
            + f" but found {len(systems_list)} systems with that output port."
        )
        # TODO(kwesi): Perhaps move more of these error assertions to a separate file?

        self.builder.Connect(
            self.plan_ready_source.get_output_port(),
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
        *Description*

        Sets up the inverse kinematics problem for the start pose
        input to this function.

        *Parameters*

        pose_WorldTarget: RigidTransform
            The desired target pose of the end effector in the world frame.

        target_frame_name: str
            The name of the target frame on the robot.

        eps0: float, optional
            The position tolerance for the IK problem, by default 2.5e-2.

        orientation_cost_scaling: float, optional
            The scaling factor for the orientation cost, by default 0.25.

        *Returns*

        ik_problem: InverseKinematics
            The defined inverse kinematics problem.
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
        *Description*

        This function is used to easily cast and build the production.

        *Parameters*

        planning_algorithm: Callable[[np.ndarray, np.ndarray, Callable[[np.ndarray], bool]], Tuple[MotionPlan, bool]]
            The algorithm that we will use to plan the motion.

        with_watcher: bool, optional
            A Boolean that determines whether to add a watcher to the diagram.
            Default is True.

        watcher_options: DiagramWatcherOptions, optional
            Watcher configuration; None preserves the default settings.

        collision_threshold: float, optional
            Collision threshold in meters (default 1 cm).

        collision_check_method: CollisionCheckMethod or str, optional
            Penetration depth (default) or signed distance.

        async_planning: AsyncPlanningConfig, optional
            If given, plan in the background while the simulation runs: planning
            starts at plan_start_time from the robot's configuration at that time,
            and the plan is released after planning_latency seconds of simulation
            time. If None (default), plan immediately, pausing the simulation.

        *Returns*

        diagram: Diagram
            The built diagram.

        diagram_context: Context
            The context for the built diagram.
        """
        # Setup

        # Add all elements to the builder
        self.add_supporting_cast()
        # print("added supporting cast")

        # Create a planner from the algorithm
        # (AsyncPlannerSystem plans in the background while the simulation runs,
        # starting from the robot's configuration at async_planning.plan_start_time)
        planner_kwargs = dict(
            robot_model_idx=self.robot_model_index,
            collision_threshold=collision_threshold,
            collision_check_method=collision_check_method,
        )
        planner_kwargs["controller_plant"] = self.station.controller_plant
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
        diagram, diagram_context = self.build_production(
            with_watcher=with_watcher, watcher_options=watcher_options
        )

        # Assign prototypical planner's context
        prototypical_planner.set_internal_root_context(diagram_context)

        return diagram, diagram_context

    def fill_role(
        self,
        role: Role,
        system: Performer,
    ):
        """
        *Description*

        This method should be implemented by the subclass. It should add the
        system to the role.

        *Parameters*

        role: Role
            The role that we are filling in the production.

        system: Performer
            The performer that fulfills the role.
        """
        # Setup
        builder = self.builder

        # Call the member method of the role object
        role.connect_performer_ports_to(builder, system)

        # # Create a system for setting the arms into the proper initial configuration
        # initialize_robots_system = TriggerModelInitializationSystem(
        #     plant_and_model_idcs=[
        #         (self.plant, self.station.arm),
        #         (self.station.controller_plant, self.station.controller_arm),
        #     ]
        # )
        # initialize_robots_system = builder.AddSystem(initialize_robots_system)

        # # Connect the initialize_robots_system to the plant and other systems
        # builder.Connect(
        #     system.GetOutputPort("motion_plan"),
        #     initialize_robots_system.GetInputPort("plan"),
        # )

        # self.builder.Connect(
        #     self.plan_ready_source.get_output_port(),
        #     initialize_robots_system.GetInputPort("trigger_initialize"),
        # )

        # Save the performer
        self.performers.append(system)

    @property
    def goal_configuration(self) -> np.ndarray:
        """
        *Description*

        Get the goal pose. This should be defined by the subclass.

        *Returns*

        q_goal: np.ndarray
            The goal configuration of the robot.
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
        *Description*

        Get the goal pose. This should be defined by the subclass.

        *Returns*

        pose_WorldGoal: RigidTransform
            The goal pose of the robot.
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
        # Update metadata dictionary with information about the start and goal poses and configurations
        self._metadata["start_configuration"] = (
            self.start_configuration.tolist()
            if self._start_config is not None
            else None
        )
        self._metadata["goal_configuration"] = (
            self.goal_configuration.tolist() if self._goal_config is not None else None
        )
        self._metadata["start_pose"] = (
            self.start_pose.GetAsMatrix4().tolist()
            if self._start_pose is not None
            else None
        )
        self._metadata["goal_pose"] = (
            self.goal_pose.GetAsMatrix4().tolist()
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
        *Description*

        Get the robot model index. This should be defined by the subclass.

        *Returns*

        robot_model_index: ModelInstanceIndex
            The model instance index of the robot.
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
        *Description*

        This function returns the start and goal poses as a single array.

        *Returns*

        q_start: np.ndarray
            The start configuration of the robot.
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
        *Description*

        Get the start pose. This should be defined by the subclass.

        *Returns*

        pose_WorldStart: RigidTransform
            The start pose of the robot.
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
    def suggested_roles(self) -> List[Role]:
        """
        *Description*

        This method suggests the roles that should be filled
        in this production.

        *Returns*

        roles: List[Role]
            The list of roles that should be filled in this production.
        """
        return [kKinematicMotionPlanner]

    def solve_pose_ik_problem(
        self,
        pose_WorldTarget: RigidTransform,
        frame_name: str = "ft_frame",
        robot_joint_names: list = None,
    ) -> np.ndarray:
        """
        *Description*

        This function solves the inverse kinematics problem
        for the given target pose.

        *Parameters*

        pose_WorldTarget: RigidTransform
            The desired target pose of the end effector in the world frame.

        frame_name: str, optional
            The name of the target frame on the robot, by default "ft_frame".

        robot_joint_names: list, optional
            The list of joint names that correspond to the robot's joints.
            If None, then all joints in the plant will be considered, by default None.

        *Returns*

        q_out_list: np.ndarray
            The joint configuration that achieves the desired pose.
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
