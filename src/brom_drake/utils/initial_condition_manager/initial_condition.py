from dataclasses import dataclass
from typing import Optional

import numpy as np
from pydrake.all import (
    Body,
    Context,
    ModelInstanceIndex,
    MultibodyPlant,
    RigidTransform,
    SpatialVelocity,
)


class InitialConditionError(ValueError):
    """An initial condition that does not fit the plant (size, limits, body)."""


@dataclass
class InitialCondition:
    """
    *Description*

    One initial condition for a model instance of a ``MultibodyPlant``: its
    positions (and optionally velocities), or the pose of one of its bodies.

    *Attributes*

    model_instance_index: ModelInstanceIndex
        The model instance this condition is for.
    pose_wrt_parent: RigidTransform, optional
        The pose of the target body in the world frame. The body must be a
        floating base body.
    configuration: np.ndarray, optional
        The model instance's positions, ``plant.num_positions(model)`` entries.
    target_body_index: int
        Which of the model instance's bodies (as listed by
        ``plant.GetBodyIndices``) the pose is for, if ``body_name`` is not given.
    velocities: np.ndarray, optional
        The model instance's velocities, ``plant.num_velocities(model)`` entries.
        A plant has no default velocities, so these only reach a context (see
        :py:meth:`set_initial_configuration`); without them, velocities are zero.
    body_name: str, optional
        The name of the body the pose is for.
    """

    model_instance_index: ModelInstanceIndex
    pose_wrt_parent: RigidTransform = None
    configuration: np.ndarray = None
    target_body_index: int = 0
    velocities: Optional[np.ndarray] = None
    body_name: Optional[str] = None

    def can_apply(self, plant: MultibodyPlant) -> bool:
        """
        Whether the condition can be written into ``plant`` now: positions need a
        finalized plant; a pose can be set at any time.
        """
        return (
            self.configuration is None and self.velocities is None
        ) or plant.is_finalized()

    def model_name(self, plant: MultibodyPlant) -> str:
        return plant.GetModelInstanceName(self.model_instance_index)

    def target_body(self, plant: MultibodyPlant) -> Body:
        """The body that ``pose_wrt_parent`` is for."""
        if self.body_name is not None:
            return plant.GetBodyByName(self.body_name, self.model_instance_index)
        attached_bodies = plant.GetBodyIndices(self.model_instance_index)
        return plant.get_body(attached_bodies[self.target_body_index])

    def check_sizes(self, plant: MultibodyPlant):
        """
        :raises InitialConditionError: If the positions or velocities have the
            wrong number of entries. (The plant must be finalized.)
        """
        model = self.model_instance_index
        for name, values, expected in [
            ("Configuration", self.configuration, plant.num_positions(model)),
            ("Velocities", self.velocities, plant.num_velocities(model)),
        ]:
            if values is not None and len(values) != expected:
                raise InitialConditionError(
                    f"{name} size {len(values)} does not match the "
                    f"{expected} of model instance '{self.model_name(plant)}'."
                )

    def set_initial_configuration(
        self, plant: MultibodyPlant, diagram_context: Context = None
    ):
        """
        *Description*

        Makes the configuration the plant's default positions for the model
        instance. If ``diagram_context`` (the root diagram's context) is given,
        also writes the positions, and the velocities if any, into it.

        :raises RuntimeError: If there is a configuration and the plant is not
            finalized.
        :raises InitialConditionError: If the configuration or velocities have
            the wrong size.

        .. versionchanged:: 1.3.2
            Also writes ``velocities`` into the context, and no longer prints.
        """
        if self.configuration is None and self.velocities is None:
            return

        if not plant.is_finalized():
            raise RuntimeError(
                "Plant is not yet finalized! Finalize before calling set_initial_configuration()!"
            )
        self.check_sizes(plant)

        if self.configuration is not None:
            plant.SetDefaultPositions(self.model_instance_index, self.configuration)

        if diagram_context is not None:
            plant_context = plant.GetMyMutableContextFromRoot(diagram_context)
            if self.configuration is not None:
                plant.SetPositions(
                    plant_context, self.model_instance_index, self.configuration
                )
            if self.velocities is not None:
                plant.SetVelocities(
                    plant_context, self.model_instance_index, self.velocities
                )

    def set_initial_pose(self, plant: MultibodyPlant, diagram_context: Context = None):
        """
        *Description*

        Makes the pose the target body's default pose. If ``diagram_context``
        (the root diagram's context) is given, also writes it into that context
        with zero spatial velocity.

        :raises InitialConditionError: If the plant is finalized and the target
            body is not a floating base body (for example, it is welded to the
            world), so the pose would have no effect.

        .. versionchanged:: 1.3.2
            A pose on a body that is not a floating base body raises, instead of
            silently doing nothing.
        """
        if self.pose_wrt_parent is None:
            return

        body = self.target_body(plant)
        if plant.is_finalized() and not body.is_floating_base_body():
            raise InitialConditionError(
                f"Body '{body.name()}' of model instance '{self.model_name(plant)}' "
                "is not a floating base body, so an initial pose would have no "
                "effect. (Is it welded?)"
            )
        plant.SetDefaultFloatingBaseBodyPose(body, self.pose_wrt_parent)

        if diagram_context is not None:
            plant_context = plant.GetMyMutableContextFromRoot(diagram_context)
            plant.SetFreeBodyPose(plant_context, body, self.pose_wrt_parent)
            plant.SetFreeBodySpatialVelocity(
                plant_context, body, SpatialVelocity.Zero()
            )
