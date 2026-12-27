"""
Description:
    How far the robot is from everything else in the scene (its clearance), from
    Drake's signed distance queries. Used by the planning and execution metrics.
"""

from typing import Callable, Iterable, List, Set

import numpy as np
from pydrake.geometry import GeometryId, QueryObject
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import ModelInstanceIndex
from pydrake.systems.framework import Diagram

from brom_drake.utils.collision_checking import smallest_signed_distance
from brom_drake.utils.model_instances import get_all_bodies_in

DEFAULT_MAX_DISTANCE = 0.5  # m; clearances beyond this are reported as this


def robot_model_instances(
    plant: MultibodyPlant, arm_model: ModelInstanceIndex
) -> List[ModelInstanceIndex]:
    """
    *Description*

    The arm and every model instance welded onto it (e.g., its gripper), which is
    what "the robot" means for clearance by default. Bodies welded to the world with
    the arm's base (e.g., the table or obstacles) are not part of it.
    """
    models = [arm_model]
    world = plant.world_body().index()
    for body_index in plant.GetBodyIndices(arm_model):
        welded = plant.GetBodiesWeldedTo(plant.get_body(body_index))
        if any(body.index() == world for body in welded):
            continue
        for body in welded:
            if body.model_instance() not in models:
                models.append(body.model_instance())
    return models


def robot_geometry_ids(
    plant: MultibodyPlant, model_instances: Iterable[ModelInstanceIndex]
) -> Set[GeometryId]:
    """
    *Description*

    The collision geometries of every body in the given model instances (e.g., the
    arm and its gripper).
    """
    ids = set()
    for model in model_instances:
        for body in get_all_bodies_in(plant, model):
            ids |= set(plant.GetCollisionGeometriesForBody(body))
    return ids


def clearance_from_query(
    query: QueryObject,
    robot_ids: Set[GeometryId],
    max_distance: float = DEFAULT_MAX_DISTANCE,
) -> float:
    """
    *Description*

    The smallest signed distance between a robot geometry and a geometry that is not
    the robot's: negative when they overlap (a collision). The robot's own parts
    against each other (self-collision) are left out, as are pairs the plant filters
    out (e.g., bodies joined by a joint). Drake treats a mesh as its convex hull here.

    *Returns*

    clearance: float
        In meters; ``max_distance`` if nothing is closer than that.
    """
    return smallest_signed_distance(
        query,
        max_distance,
        counts=lambda id_A, id_B: (id_A in robot_ids) != (id_B in robot_ids),
    )


def make_clearance_function(
    diagram: Diagram,
    plant: MultibodyPlant,
    arm_model: ModelInstanceIndex,
    robot_models: Iterable[ModelInstanceIndex] = None,
    max_distance: float = DEFAULT_MAX_DISTANCE,
) -> Callable[[np.ndarray], float]:
    """
    *Description*

    Makes ``clearance(q)``: the robot's clearance (see :py:func:`clearance_from_query`)
    with the arm's joints at q and everything else as in a default context of
    ``diagram``. For checking planned trajectories before or after a simulation.

    *Parameters*

    diagram: Diagram
        A built diagram that holds the plant and its scene graph (e.g., a station).
    plant: MultibodyPlant
        The plant in that diagram.
    arm_model: ModelInstanceIndex
        The arm whose joints q sets.
    robot_models: list of ModelInstanceIndex, optional
        The model instances that are "the robot". Defaults to the arm and what is
        welded onto it (see :py:func:`robot_model_instances`).
    """
    context = diagram.CreateDefaultContext()
    # (The diagram need not be the root: it may since have joined a larger one.)
    plant_context = diagram.GetMutableSubsystemContext(plant, context)
    robot_ids = robot_geometry_ids(
        plant, robot_models or robot_model_instances(plant, arm_model)
    )

    def clearance(q: np.ndarray) -> float:
        plant.SetPositions(plant_context, arm_model, q)
        query = plant.get_geometry_query_input_port().Eval(plant_context)
        return clearance_from_query(query, robot_ids, max_distance)

    return clearance
