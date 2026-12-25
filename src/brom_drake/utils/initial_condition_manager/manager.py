from dataclasses import dataclass, field
import numpy as np
from pydrake.all import (
    Context,
    Frame,
    ModelInstanceIndex,
    MultibodyPlant,
    RigidTransform,
)
from typing import List

# Internal Imports
from brom_drake.utils.initial_condition_manager.initial_condition import (
    InitialCondition,
)


@dataclass
class InitialConditionManager:
    """
    Collects initial configurations and poses for the model instances of a
    ``MultibodyPlant`` and applies them all at once.

    The ``add_*`` methods only record a condition. Nothing changes in the plant
    until a ``set_all_*`` method is called. A production's ``build_production``
    method calls :py:meth:`set_all_initial_conditions` on its
    ``initial_condition_manager`` (without a context), if it has a plant.

    Record conditions with one of these methods:

    - ``add_initial_configuration(model_instance_index, configuration)``:
      positions of a model instance. ``configuration`` must have
      ``plant.num_positions(model_instance_index)`` entries; this is not
      checked until it is applied.
    - ``add_initial_pose(model_instance_index, pose_wrt_parent)``: pose of the
      first body of a model instance (as listed by ``plant.GetBodyIndices``).
      It is meant for a floating base body, where it is the pose in the world
      frame. For a body that is, for example, welded to the world, setting the
      default pose does not affect the initial state.
    - ``add_initial_condition(ic_tuple)``: an ``InitialCondition``. Use this to
      choose a ``target_body_index`` other than the default of 0.

    Within each ``set_all_*`` pass, entries are applied in the order they were
    added.

    .. code-block:: python

        manager = InitialConditionManager()
        manager.add_initial_configuration(robot_model, q0)
        manager.add_initial_pose(object_model, X_WObject)

        plant.Finalize()
        manager.set_all_initial_conditions(plant)
    """

    _ic_tuples: List[InitialCondition] = field(default_factory=list)

    def add_initial_condition(self, ic_tuple: InitialCondition):
        self._ic_tuples.append(ic_tuple)

    def add_initial_configuration(
        self, model_instance_index: ModelInstanceIndex, configuration: np.ndarray
    ):
        ic_tuple = InitialCondition(
            model_instance_index=model_instance_index, configuration=configuration
        )
        self._ic_tuples.append(ic_tuple)

    def add_initial_pose(
        self, model_instance_index: ModelInstanceIndex, pose_wrt_parent: RigidTransform
    ):
        ic_tuple = InitialCondition(
            model_instance_index=model_instance_index, pose_wrt_parent=pose_wrt_parent
        )
        self._ic_tuples.append(ic_tuple)

    def set_all_initial_conditions(
        self, plant: MultibodyPlant, diagram_context: Context = None
    ):
        """
        *Description*

        Set all initial conditions (both the pose and configuration)
        for the given plant.

        All configurations are applied first, then all poses. For a floating
        base body, a recorded pose therefore replaces the pose entries of a
        recorded configuration.

        :param plant: The plant to modify. It must be finalized if any
            configuration was recorded.
        :param diagram_context: Optional context of the root diagram containing
            ``plant``. If given, it is updated along with the plant's defaults.
        :raises RuntimeError: If a configuration was recorded and the plant is
            not finalized.
        :raises ValueError: If a configuration has the wrong length.
        """
        self.set_all_initial_configurations(plant, diagram_context=diagram_context)
        self.set_all_initial_poses(plant, diagram_context=diagram_context)

    def set_all_initial_configurations(
        self, plant: MultibodyPlant, diagram_context: Context = None
    ):
        """
        Set all known initial configurations for the given plant.

        Each configuration becomes the plant's default positions for its model
        instance. If ``diagram_context`` is given, the positions are also written
        into that context.

        :param plant: The finalized plant to modify.
        :param diagram_context: Optional context of the root diagram containing
            ``plant``.
        :raises RuntimeError: If a configuration was recorded and the plant is
            not finalized.
        :raises ValueError: If a configuration has the wrong length.
        """
        for ic_tuple in self._ic_tuples:
            ic_tuple.set_initial_configuration(plant, diagram_context=diagram_context)

    def set_all_initial_poses(
        self, plant: MultibodyPlant, diagram_context: Context = None
    ):
        """
        Set all known initial poses for the given plant.

        Each pose is recorded as the default floating base pose of its target
        body. If ``diagram_context`` is given, the pose is also written into that
        context and the body's spatial velocity is set to zero. The body must
        then be a free body.

        :param plant: The plant to modify.
        :param diagram_context: Optional context of the root diagram containing
            ``plant``. The plant must be finalized to use it.
        :raises RuntimeError: If ``diagram_context`` is given and a target body
            is not a free body.
        """
        for ic_tuple in self._ic_tuples:
            ic_tuple.set_initial_pose(plant, diagram_context=diagram_context)
