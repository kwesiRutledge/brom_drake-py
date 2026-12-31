"""
motion_planner.py
Description:

        This file defines the MotionPlanner class.
        This class is used to plan motion for a robot.
"""

import numpy as np
from pydrake.geometry import SceneGraph
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import ModelInstanceIndex

from brom_drake.utils.collision_checking import CollisionCheckMethod, find_collisions


class MotionPlanner:
    """
    *Description*

    The base class of brom_drake's RRT planners. It provides joint limits,
    random sampling and collision checking for one robot, but has no ``plan``
    method of its own; subclasses define that.

    Collision checks need the context of the built diagram, which the
    constructor does not take. Set ``root_context`` before calling
    ``check_collision_in_config``:

    .. code-block:: python

        planner = MotionPlanner(robot_model_idx, plant, scene_graph)
        planner.root_context = diagram.CreateDefaultContext()
        in_collision = planner.check_collision_in_config(q)

    :param robot_model_idx: Model instance of the robot.
    :param plant: Plant containing the robot.
    :param scene_graph: Scene graph used for collision checking.
    :param random_seed: Passed to ``np.random.seed`` by the constructor, which
        reseeds NumPy's global random generator. Defaults to 23.
    :param collision_threshold: Safety margin in meters. A configuration counts
        as colliding when the signed distance between any checked pair of
        geometries is less than this. Defaults to 1e-2.
    """

    def __init__(
        self,
        robot_model_idx: ModelInstanceIndex,
        plant: MultibodyPlant,
        scene_graph: SceneGraph,
        random_seed: int = 23,
        collision_threshold: float = 1e-2,
    ):
        """
        Description:
            This function initializes the motion planner.

        Arguments:
            collision_threshold: Safety margin in meters. A configuration counts as
                colliding when any pair of geometries is closer than this
                (signed distance). Defaults to 1e-2.
        """
        # Input Processing
        self.robot_model_idx = robot_model_idx
        self.plant = plant
        self.scene_graph = scene_graph
        self.collision_threshold = collision_threshold

        # Setup
        self.root_context = None  # Usually, the diagram context that we can use to extract the plant's context

        # Set the random seed
        self.random_seed = random_seed
        np.random.seed(self.random_seed)

    @property
    def dim_q(self) -> int:
        """
        *Description*

        The number of actuated degrees of freedom of the robot.

        :raises ValueError: If the plant has not been finalized.
        """
        if not self.plant.is_finalized():
            raise ValueError(
                "Plant has not been finalized yet! Can not compute num_actuated_dofs()."
            )

        return self.plant.num_actuated_dofs(self.robot_model_idx)

    def check_collision_in_config(
        self,
        q_model: np.ndarray,
    ) -> bool:
        """
        Description:
            This function checks for collisions in the robot's environment.

        The robot is moved to ``q_model`` in ``root_context`` and is left
        there afterwards. Every pair of geometries that the scene graph does
        not filter out is checked, including pairs that do not involve the
        robot.

        :param q_model: Positions of the robot model, as passed to
            ``MultibodyPlant.SetPositions``.
        :return: True if any pair is closer than ``collision_threshold``.
        :raises ValueError: If ``root_context`` has not been set.
        """
        # Input Processing
        if self.root_context is None:
            raise ValueError("Plant context is not initialized yet!")

        # Set the configuration
        plant_context = self.plant.GetMyMutableContextFromRoot(self.root_context)
        self.plant.SetPositions(plant_context, self.robot_model_idx, q_model)

        # Any pair closer than collision_threshold counts as a collision
        collisions = find_collisions(
            self.scene_graph,
            self.root_context,
            threshold=self.collision_threshold,
            method=CollisionCheckMethod.SIGNED_DISTANCE,
        )
        return len(collisions) > 0

    @property
    def joint_limits(self) -> np.ndarray:
        """
        Description:
            This function retrieves the joint limits of the robot.

        The result has one row, ``[lower, upper]``, for each joint of the model
        that can rotate or translate, whether or not it has an actuator. It can
        therefore have more rows than ``dim_q``. Only the first limit of each
        joint is used, and a joint without limits gives ``-inf`` or ``inf``.
        """
        # Setup
        joint_indicies = self.plant.GetJointIndices(self.robot_model_idx)

        joint_limits = np.zeros((0, 2))
        for ii, joint_index in enumerate(joint_indicies):
            # Check to see if joint is actuated; if not, then ignore
            joint_ii = self.plant.get_joint(joint_index)
            joint_can_move = joint_ii.can_rotate() or joint_ii.can_translate()
            if not joint_can_move:
                continue

            lower_limits = self.plant.get_joint(joint_index).position_lower_limits()
            if len(lower_limits) == 0:
                lower_limits = [-np.inf]

            upper_limits = self.plant.get_joint(joint_index).position_upper_limits()
            if len(upper_limits) == 0:
                upper_limits = [np.inf]

            # Append limits to the joint_limits array
            joint_limits = np.vstack((joint_limits, [lower_limits[0], upper_limits[0]]))

        return joint_limits

    def sample_random_configuration(self) -> np.ndarray:
        """
        Description
        -----------
        This function samples a random configuration within the joint limits.

        Returns one uniformly drawn value per row of ``joint_limits``, using
        NumPy's global random generator.

        Raises ``OverflowError`` if any of those joints has an infinite limit.
        """
        return np.random.uniform(self.joint_limits[:, 0], self.joint_limits[:, 1])
