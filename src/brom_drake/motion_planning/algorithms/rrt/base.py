"""
base.py
"""

from dataclasses import dataclass
from typing import Tuple, Callable

import networkx as nx
import numpy as np
from pydrake.geometry import SceneGraph
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import ModelInstanceIndex

# Internal Imports
from brom_drake.motion_planning.algorithms.motion_planner import MotionPlanner


@dataclass
class BaseRRTPlannerConfig:
    """
    Settings for :py:class:`BaseRRTPlanner`. Distances are Euclidean norms in
    joint space.

    :param random_seed: Seed given to NumPy's global random generator when the
        planner is constructed (not at each call to ``plan``).
    :param steering_step_size: Largest distance from an existing node to the new
        node added from it.
    :param prob_sample_goal: Probability that an iteration grows the tree towards
        the goal instead of towards a random configuration.
    :param max_iterations: Maximum number of iterations. An iteration whose new
        configuration is in collision adds no node but still counts.
    :param convergence_threshold: Planning succeeds when a newly added node is
        closer than this to the goal.
    """

    random_seed: int = 23
    steering_step_size: float = 0.05
    prob_sample_goal: float = 0.25
    max_iterations: int = int(1e4)
    convergence_threshold: float = 1e-3


class BaseRRTPlanner(MotionPlanner):
    """
    A single-tree RRT planner that grows a tree from the start configuration
    towards the goal, one step per iteration.

    Random configurations are drawn uniformly within the robot's joint limits,
    During tree growth, only new nodes are collision-checked; the start
    configuration and the motion between two nodes are not. After a goal is
    found, every node is checked again before the planner returns.

    The ``plan`` method can be given to a kinematic motion planning production,
    which then supplies its own collision check:

    .. code-block:: python

        planner = BaseRRTPlanner(
            production.arm,
            production.plant,
            production.scene_graph,
        )
        diagram, diagram_context = production.easy_cast_and_build(planner.plan)

    To call ``plan`` yourself without a ``collision_check_fcn``, first set
    ``planner.root_context`` to the context of the built diagram.

    :param robot_model_idx: Model instance of the robot to plan for.
    :param plant: Plant containing the robot. It must be finalized before
        planning.
    :param scene_graph: Scene graph used for collision checking.
    :param config: Planner settings. Defaults to ``BaseRRTPlannerConfig()``.
    """

    def __init__(
        self,
        robot_model_idx: ModelInstanceIndex,
        plant: MultibodyPlant,
        scene_graph: SceneGraph,
        config: BaseRRTPlannerConfig = None,
    ):
        # Input Processing

        # Setup
        # self.dim_q = plant.num_actuated_dofs(robot_model_idx)

        self.config = config
        if self.config is None:
            self.config = BaseRRTPlannerConfig()

        # Use the parent class constructor
        super().__init__(
            robot_model_idx,
            plant,
            scene_graph,
            random_seed=self.config.random_seed,
        )

    def find_nearest_node(
        self, rrt: nx.DiGraph, q_random: np.ndarray
    ) -> Tuple[nx.classes.reportviews.NodeView, int]:
        """
        Description:
            This function finds the nearest node in the RRT to the random configuration.
        """
        nearest_node = None
        min_distance = float("inf")

        for node in rrt.nodes:
            distance = np.linalg.norm(rrt.nodes[node]["q"] - q_random)
            if distance < min_distance:
                min_distance = distance
                nearest_node_idx = node
                nearest_node = rrt.nodes[node]

        return nearest_node, nearest_node_idx

    def plan(
        self,
        q_start: np.ndarray,
        q_goal: np.ndarray,
        collision_check_fcn: Callable[[np.ndarray], bool] = None,
    ) -> Tuple[nx.DiGraph, bool]:
        """
        Description:
            This function executes the RRT planning algorithm.

        :param q_start: Start configuration, as a NumPy array with one value per
            actuated joint of the robot.
        :param q_goal: Goal configuration, in the same form as ``q_start``.
        :param collision_check_fcn: Function that returns True when a
            configuration is in collision. If None, ``check_collision_in_config``
            is used: it treats geometries closer than ``collision_threshold``
            (1 cm by default) as colliding, and leaves the robot in
            ``root_context`` at the last configuration checked.
        :return: A tuple ``(rrt, goal_node_index)``. ``rrt`` is a
            ``networkx.DiGraph`` whose nodes store a configuration in ``"q"``,
            with node 0 at the start and edges pointing from parent to child.
            ``goal_node_index`` is the node that reached the goal, or -1 if
            ``max_iterations`` ran out. Test for failure with
            ``goal_node_index == -1``; -1 is truthy, so ``not goal_node_index``
            does not detect it.
        :raises ValueError: If ``q_start`` or ``q_goal`` has the wrong length, if
            the plant is not finalized, or if the default collision check is used
            before ``root_context`` is set.
        """
        # Input Processing
        q_start = q_start.flatten()
        q_goal = q_goal.flatten()
        if q_start.shape[0] != self.dim_q or q_goal.shape[0] != self.dim_q:
            raise ValueError(
                f"Start configuration shape ({q_start.shape}) and goal configuration "
                + f"shape ({q_goal.shape}) must match the dimension of the robot ({self.dim_q})."
            )

        if collision_check_fcn is None:
            collision_check_fcn = self.check_collision_in_config

        # Setup
        rrt = nx.DiGraph()
        rrt.add_node(0, q=q_start)  # Make this graph contain all configurations
        prob_sample_goal = self.config.prob_sample_goal

        # RRT Planner
        for iteration in range(self.config.max_iterations):
            # Sample random configuration OR goal
            if np.random.rand() < prob_sample_goal:
                q_random = q_goal.copy()
            else:
                q_random = self.sample_random_configuration()

            # Find nearest node in the tree
            nearest_node, nearest_node_idx = self.find_nearest_node(rrt, q_random)

            # Steer from nearest node to random configuration
            q_new = self.steer(nearest_node["q"], q_random)

            # Check for collisions
            if collision_check_fcn(q_new):
                continue

            # Add new node to the tree
            rrt.add_node(rrt.number_of_nodes(), q=q_new)
            rrt.add_edge(nearest_node_idx, rrt.number_of_nodes() - 1)

            # Check if we have reached the goal
            if np.linalg.norm(q_new - q_goal) < self.config.convergence_threshold:
                print(f"Goal reached after {iteration} iterations!")
                print(f"Check all points in path: {rrt.nodes}")
                for node in rrt.nodes:
                    print(f"Node {node}: {rrt.nodes[node]}")
                    collision_check_value = collision_check_fcn(rrt.nodes[node]["q"])
                    if collision_check_value:
                        print(
                            f"Collision check node: {collision_check_fcn(rrt.nodes[node]['q'])}"
                        )
                return rrt, rrt.number_of_nodes() - 1

        # If we exit the loop without finding a path to the goal,
        # return the RRT and indicate failure
        print("Max iterations reached without finding a path to the goal.")
        return rrt, -1

    def steer(self, nearest_node, q_random: np.ndarray) -> np.ndarray:
        """
        Description
        -----------
        This function steers from the nearest node towards the random configuration.
        """
        # Setup
        step_size = self.config.steering_step_size
        q_nearest = nearest_node

        # Calculate the direction vector
        direction = q_random - q_nearest
        distance = np.linalg.norm(direction)

        # Either:
        # 1. Move a full step towards the random configuration
        # 2. Or, if the distance is less than the step size, return the random configuration
        if distance < step_size:
            return q_random

        return q_nearest + step_size * (direction / distance)
