"""
Grasp selection algorithms: the functions a user supplies to choose a grasp.

A grasp selection algorithm takes an :py:class:`ObjectGeometry` or an
:py:class:`ObjectDescription` of the object (according to the type hint of its
first parameter) and returns the poses of the gripper's base frame with
respect to the object frame: one pose (the grasp), or a sequence of poses that
ends with the grasp.

The helpers here create the algorithm's input and check its output, so every
production that takes such an algorithm (e.g., GraspSelection1 and
WarehouseLogistics1) treats it the same way.
"""

import inspect
from typing import Callable, List, Union

from pydrake.math import RigidTransform

from .object_description import ObjectDescription, ObjectGeometry

GraspSelectionOutput = Union[List[RigidTransform], RigidTransform]
GraspSelectionAlgorithm = Union[
    Callable[[ObjectGeometry], GraspSelectionOutput],
    Callable[[ObjectDescription], GraspSelectionOutput],
]


def create_input_for_grasp_selection_algorithm(
    grasp_selection_algorithm: GraspSelectionAlgorithm,
    path_to_object: str,
) -> Union[ObjectGeometry, ObjectDescription]:
    """
    *Description*

    Creates the input that the grasp selection algorithm asks for with the
    type hint of its first parameter.

    *Parameters*

    grasp_selection_algorithm: GraspSelectionAlgorithm
        The algorithm that will receive the input.

    path_to_object: str
        The object's URDF/SDF file, or a Drake ``package://`` URL.

    *Returns*

    algorithm_input: ObjectGeometry or ObjectDescription
        The object's geometry if the algorithm's first parameter is hinted as
        ObjectGeometry. Otherwise, the object's description.

    *Raises*

    TypeError
        If the first parameter is hinted as something else.
    """
    parameters = list(
        inspect.signature(grasp_selection_algorithm, eval_str=True).parameters.values()
    )
    requested_type = (
        parameters[0].annotation if len(parameters) > 0 else inspect.Parameter.empty
    )

    if requested_type not in (
        ObjectGeometry,
        ObjectDescription,
        inspect.Parameter.empty,
    ):
        raise TypeError(
            "The first parameter of the grasp selection algorithm must be hinted as "
            + f"ObjectGeometry or ObjectDescription (or have no hint); received {requested_type}."
        )

    description = ObjectDescription.from_model_file(path_to_object)
    if requested_type is ObjectGeometry:
        return description.geometry

    return description


def check_grasp_selection_output(
    algorithm_output: GraspSelectionOutput,
) -> List[RigidTransform]:
    """
    *Description*

    Turns a grasp selection algorithm's output into a list of poses of the
    gripper's base with respect to the object (the last one is the grasp),
    checking it on the way.

    *Parameters*

    algorithm_output: GraspSelectionOutput
        A single RigidTransform, or a sequence of them.

    *Returns*

    X_ObjectGripper_trajectory: List[RigidTransform]
        The poses, with the grasp pose last.

    *Raises*

    ValueError
        If the output is empty.

    TypeError
        If an element is not a RigidTransform.
    """
    if isinstance(algorithm_output, RigidTransform):
        X_ObjectGripper_trajectory = [algorithm_output]
    else:
        X_ObjectGripper_trajectory = list(algorithm_output)

    if len(X_ObjectGripper_trajectory) == 0:
        raise ValueError(
            "The grasp selection algorithm returned an empty trajectory! "
            + "It should return at least one RigidTransform."
        )

    for ii, X_i in enumerate(X_ObjectGripper_trajectory):
        if not isinstance(X_i, RigidTransform):
            raise TypeError(
                f"Element {ii} of the grasp selection algorithm's output has type {type(X_i)}; "
                + "expected RigidTransform."
            )

    return X_ObjectGripper_trajectory


def run_grasp_selection_algorithm(
    grasp_selection_algorithm: GraspSelectionAlgorithm,
    path_to_object: str,
) -> List[RigidTransform]:
    """
    *Description*

    Runs the grasp selection algorithm on the object and returns its checked
    output (see :py:func:`check_grasp_selection_output`).

    *Parameters*

    grasp_selection_algorithm: GraspSelectionAlgorithm
        The algorithm.

    path_to_object: str
        The object's URDF/SDF file, or a Drake ``package://`` URL.

    *Returns*

    X_ObjectGripper_trajectory: List[RigidTransform]
        The poses of the gripper's base with respect to the object, with the
        grasp pose last.
    """
    algorithm_input = create_input_for_grasp_selection_algorithm(
        grasp_selection_algorithm, path_to_object
    )
    return check_grasp_selection_output(grasp_selection_algorithm(algorithm_input))
