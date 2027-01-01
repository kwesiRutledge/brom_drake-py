import networkx as nx
import numpy as np
from pydrake.common.eigen_geometry import Quaternion
from pydrake.common.value import AbstractValue
from pydrake.geometry import SceneGraph
from pydrake.math import RotationMatrix
from pydrake.multibody.inverse_kinematics import InverseKinematics
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import ModelInstanceIndex
from pydrake.solvers import Solve, SolutionResult
from pydrake.systems.framework import LeafSystem, BasicVector, Context
from typing import Callable, Tuple

# Internal Imports
from brom_drake.utils.collision_checking import (
    DEFAULT_PLANNER_COLLISION_THRESHOLD,
    CollisionCheckMethod,
    find_collisions,
)
from brom_drake.utils.constants import MotionPlan, MotionPlanningResult


class PrototypicalPlannerSystem(LeafSystem):
    """
    Description
    -----------
    A Drake ``LeafSystem`` that wraps a planning algorithm so that it can fill a
    motion planning role in a Brom production.

    ``planning_algorithm`` is called as ``planning_algorithm(q_start, q_goal,
    is_in_collision)``, where ``is_in_collision(q)`` returns True if there is a
    collision when the robot is at configuration ``q``. It may return:

    - a numpy array of configurations, one per row, from start to goal;
    - a ``networkx.DiGraph`` tree whose nodes store a configuration in ``"q"``,
      with the start at node 0 and the goal as the last node added; or
    - a ``(plan, goal_node_index)`` tuple, where ``plan`` is an array or such a
      tree. An index of -1 means "no path" and raises ``RuntimeError``.

    **Ports**

    - Inputs ``start_configuration`` and ``goal_configuration``: one value per
      actuated joint of the robot.
    - Input ``robot_model_index``: not read when ``robot_model_idx`` is given to
      the constructor, as it must be.
    - Output ``motion_plan``: the plan as an array, one configuration per row.
    - Output ``plan_is_ready``: True once a plan has been computed. Reading this
      port does not start planning.

    **Usage**

    Pass ``robot_model_idx`` (leaving it as None raises ``TypeError``). After
    building the diagram, give the system the root context, which planning
    needs:

    .. code-block:: python

        planner = PrototypicalPlannerSystem(
            plant, scene_graph, planning_algorithm, robot_model_idx=robot
        )
        # ... add the planner to the diagram, connect its inputs and build it
        planner.set_internal_root_context(diagram_context)

    Planning runs the first time ``motion_plan`` is evaluated, and the
    simulation waits until it finishes. The plan is then cached: later changes
    to the start or goal inputs do not cause replanning.

    **Collision checking**

    Every unfiltered geometry pair in the scene is checked, not only pairs that
    involve the robot. With the default ``collision_check_method``
    (penetration), a pair collides if it penetrates deeper than
    ``collision_threshold`` (default 0.01 m). With ``"signed_distance"``, a pair
    collides if its signed distance is below the threshold.
    """

    def __init__(
        self,
        plant: MultibodyPlant,
        scene_graph: SceneGraph,
        planning_algorithm: Callable[
            [np.ndarray, np.ndarray, Callable[[np.ndarray], bool]],
            Tuple[MotionPlan, int],
        ],
        robot_model_idx: ModelInstanceIndex = None,
        collision_threshold: float = DEFAULT_PLANNER_COLLISION_THRESHOLD,
        collision_check_method: CollisionCheckMethod = CollisionCheckMethod.PENETRATION,
        **kwargs,
    ):
        """
        Description
        -----------
        Constructor for the PrototypicalPlannerSystem.

        Arguments
        ---------
        plant : MultibodyPlant
            The plant that we are working with.
        scene_graph : SceneGraph
            The scene graph that we are working with.
        planning_algorithm : Callable[[np.ndarray, np.ndarray, Callable[[np.ndarray], bool]], Tuple[MotionPlan, int]]
            The planning algorithm that we are using.
            Note that the planning algorithm receives:
            1. The start configuration
            2. The goal configuration
            3. A collision checking function
            and it produces:
            1. The plan (can be an RRT tree or a numpy array of the list of configurations to visit)
            2. An optional index of the goal node within the plan. (Not needed if the plan is a numpy array)
        robot_model_idx : ModelInstanceIndex
            The robot model index that we are working with.
        collision_threshold : float
            Threshold in meters, interpreted according to collision_check_method.
            Defaults to 1e-2.
        collision_check_method : CollisionCheckMethod or str
            Collision criterion, defaulting to penetration depth.
        """
        LeafSystem.__init__(self)

        # Setup
        self.plant, self.scene_graph = plant, scene_graph
        self.planning_algorithm = planning_algorithm
        self.robot_model_idx = robot_model_idx
        self.collision_threshold = collision_threshold
        self.collision_check_method = CollisionCheckMethod(collision_check_method)

        # Define Input Ports
        self.root_context = (
            None  # NOTE: This should be assigned by the user before calling!
        )
        self.plan = None
        self.create_input_ports()

        # Define Output Ports
        self.create_output_ports()

    def check_collision_in_config(
        self,
        q_model: np.ndarray,
    ) -> bool:
        """
        Description
        -----------
        This function checks for collisions in the robot's environment.

        Arguments
        ---------
        q_model : np.ndarray
            The model configuration that we are checking for collisions.
        """
        # Input Processing
        if self.root_context is None:
            raise ValueError("Plant context is not initialized yet!")

        return self.check_collision_in_config_with_context(q_model, self.root_context)

    def check_collision_in_config_with_context(
        self,
        q_model: np.ndarray,
        root_context: Context,
    ) -> bool:
        """
        Description
        -----------
        Checks for collisions with the robot at configuration q_model, using the
        given root (diagram) context. The robot's configuration in root_context is
        restored before returning.

        Arguments
        ---------
        q_model : np.ndarray
            The model configuration that we are checking for collisions.
        root_context : Context
            The diagram context to check collisions in. This may be the live
            simulation context or a private copy of it.
        """
        if self.robot_model_idx is None:
            raise ValueError("Robot model index is not set yet!")

        # Setup
        plant_context = self.plant.GetMyMutableContextFromRoot(root_context)
        q_init = self.plant.GetPositions(plant_context, self.robot_model_idx)

        # Set the configuration
        self.plant.SetPositions(plant_context, self.robot_model_idx, q_model)

        collisions = find_collisions(
            self.scene_graph,
            root_context,
            threshold=self.collision_threshold,
            method=self.collision_check_method,
        )
        collision_detected = len(collisions) > 0

        # Restore the robot's configuration
        self.plant.SetPositions(plant_context, self.robot_model_idx, q_init)
        return collision_detected

    def compute_plan_if_not_available(self, context: Context, output: AbstractValue):
        """
        Description
        -----------
        This function computes the plan if it is not available.

        Arguments
        ---------
        context : Context
            The context that we are working with.
        output : AbstractValue
            The output that will be produced by the output port
        """
        # Print
        if self.plan is None:
            # Compute plan
            q_start = self.GetInputPort("start_configuration").Eval(context)
            q_goal = self.GetInputPort("goal_configuration").Eval(context)
            if self.robot_model_idx is None:
                self.robot_model_idx = (
                    self.GetInputPort("robot_model_index")
                    .EvalAbstract(context)
                    .get_value()
                )

            if self.root_context is None:
                raise ValueError("Plant context is not initialized yet!")

            self.root_context = self.root_context

            # Plan and extract path
            planning_result = self.planning_algorithm(
                q_start, q_goal, self.check_collision_in_config
            )

            self.plan = self.planning_result_to_array(planning_result)

        output.SetFrom(AbstractValue.Make(self.plan))

    def create_input_ports(self):
        """
        Description:
            This function creates the input ports for the RRT planner.
        """
        # Setup
        N = len(self.plant.GetActuatedJointIndices(self.robot_model_idx))

        # Define outputs
        self.DeclareVectorInputPort(
            "start_configuration",
            BasicVector(np.zeros((N,))),
        )
        self.DeclareVectorInputPort(
            "goal_configuration",
            BasicVector(np.zeros((N,))),
        )
        self.DeclareAbstractInputPort(
            "robot_model_index", AbstractValue.Make(ModelInstanceIndex(-1))
        )

    def create_output_ports(self):
        """
        Description:
            This function creates the output ports for the RRT planner.
        """
        # Setup

        # Create output for plan
        sample_plan = np.zeros((0, self.n_actuated_dof))
        self.DeclareAbstractOutputPort(
            "motion_plan",
            lambda: AbstractValue.Make(sample_plan),
            self.compute_plan_if_not_available,
        )

        # Create output for plan readiness
        self.DeclareAbstractOutputPort(
            "plan_is_ready",
            lambda: AbstractValue.Make(False),
            self.GetPlanIsReady,
        )

    def define_pose_ik_problem(
        self,
        input_pose_vec: np.ndarray,
        eps0: float = 2.5e-2,
    ) -> InverseKinematics:
        """
        Description
        -----------
        Sets up the inverse kinematics problem for the start pose
        input to theis function.
        :return:
        """
        # Setup
        plant_context = self.plant.GetMyMutableContextFromRoot(self.root_context)

        # Create IK Problem
        ik_problem = InverseKinematics(self.plant)

        # Add Pose Target
        ik_problem.AddPositionConstraint(
            self.plant.world_frame(),
            input_pose_vec[:3],
            self.plant.GetFrameByName("ft_frame"),
            (-np.ones((3,)) * eps0).reshape((-1, 1)),
            (+np.ones((3,)) * eps0).reshape((-1, 1)),
        )

        # Add Orientation Cost (not a hard constraint to help with feasibility)
        ik_problem.AddOrientationCost(
            self.plant.world_frame(),
            RotationMatrix(Quaternion(input_pose_vec[3:]).rotation()),
            self.plant.GetFrameByName("ft_frame"),
            RotationMatrix.Identity(),
            0.25,
        )

        return ik_problem

    @property
    def n_actuated_dof(self) -> int:
        """
        Description
        -----------
        This method uses the plant and the robot model idx
        to identify the numer of degrees of freedom we have for control.
        :return:
        """
        return self.plant.num_actuated_dofs()

    def GetPlanIsReady(self, context, output: AbstractValue):
        """
        Description:
            This function checks if the plan is ready.
        """
        output.SetFrom(AbstractValue.Make(self.plan is not None))

    def planning_result_to_array(
        self, planning_result: MotionPlanningResult
    ) -> np.ndarray:
        """
        Description
        -----------
        This function converts the planning result to an array
        (see :py:func:`planning_result_to_array`).

        Arguments
        ---------
        planning_result : MotionPlanningResult
            The plan that we are converting to an array.
        """
        return planning_result_to_array(planning_result)

    def set_internal_root_context(self, root_context_in: Context):
        self.root_context = root_context_in


def planning_result_to_array(planning_result: MotionPlanningResult) -> np.ndarray:
    """
    *Description*

    Converts a planning algorithm's result to an array of configurations
    (one per row), from the start to the goal. The result may be an array,
    a tree (nx.DiGraph, with the goal as its last node), or a (tree, goal
    node index) pair as returned by the RRT planners.

    *Raises*

    RuntimeError
        If the planner reports that it found no path (goal node index -1).
    """
    # Input Processing
    if isinstance(planning_result, tuple):
        plan_in, goal_node_index = planning_result

        if goal_node_index == -1:
            raise RuntimeError(
                "No path found! Try increasing the number of iterations or checking your problem!"
            )

    elif isinstance(planning_result, np.ndarray):
        plan_in = planning_result
        goal_node_index = (
            -1
        )  # Assume that the last configuration is the one we're trying to get to!

    elif isinstance(planning_result, nx.DiGraph):
        plan_in = planning_result
        all_node_ids = [int(node) for node in plan_in.nodes]
        goal_node_index = all_node_ids[
            -1
        ]  # Assume that the last configuration is the one we're trying to get to!

    else:
        raise ValueError(f'Unknown planning result type: "{type(planning_result)}"!')

    # Setup

    if type(plan_in) == np.ndarray:
        return plan_in
    elif type(plan_in) == nx.DiGraph:
        path = nx.shortest_path(
            plan_in,
            source=0,
            target=goal_node_index,
        )
        return np.array([plan_in.nodes[node]["q"] for node in path])
    else:
        raise ValueError(f'Unknown plan type: "{type(plan_in)}"!')
