from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np
from pydrake.all import (
    Context,
    Diagram,
    ModelInstanceIndex,
    MultibodyPlant,
    RigidTransform,
    RollPitchYaw,
)

from brom_drake.utils.initial_condition_manager.initial_condition import (
    InitialCondition,
    InitialConditionError,
)

LIMIT_TOLERANCE = 1e-9


@dataclass
class InitialConditionManager:
    """
    *Description*

    The one place that holds a production's initial state: the positions (and
    velocities) of its model instances, such as an arm or a gripper, and the
    poses of its free bodies, such as an object on a table.

    A condition is written into the plant **as soon as it is recorded**, so
    anything that reads the plant before the production is built (a collision
    check, an inverse kinematics solve, a planner) sees the initial state the
    Scenario asked for:

    - A pose becomes the body's default pose right away, even before
      ``plant.Finalize()``.
    - Positions become the model instance's default positions once the plant is
      finalized (Drake does not allow it before). Until then they wait; call
      :py:meth:`apply_pending` after finalizing, or let ``build_production`` do
      it.
    - Velocities reach the context when the production is built
      (:py:meth:`apply_to_context`); a plant has no default velocities.

    When positions are written, they are checked against the joint limits
    (:py:meth:`check_limits`). :py:meth:`find_collisions` lists what overlaps in
    the initial state, and :py:meth:`report` describes the initial state for
    logs (a production saves it in its build metadata).

    A production's manager is attached to its plant when ``self.plant`` is set.
    Outside a production, give the plant when creating the manager or call
    :py:meth:`attach`. Without a plant, conditions are only recorded.

    .. code-block:: python

        manager = InitialConditionManager(plant)
        manager.add_initial_pose(object_model, X_WObject)  # set now
        plant.Finalize()
        manager.add_initial_configuration(robot_model, q0)  # set now
        manager.add_initial_configuration(gripper_model, q_open)
        print(manager.report())

    Later conditions for the same model instance (or body) replace earlier ones.

    .. versionchanged:: 1.3.2
        Conditions are written into the plant when recorded, instead of only when
        the production is built. A configuration outside the joint limits, or a
        pose on a body that is not a floating base body, now raises
        :py:class:`InitialConditionError`. Velocities, :py:meth:`find_collisions`
        and :py:meth:`report` are new, and nothing is printed any more.
    """

    plant: Optional[MultibodyPlant] = None
    _ic_tuples: List[InitialCondition] = field(default_factory=list)
    _pending: List[InitialCondition] = field(default_factory=list)

    # ---------- recording ----------

    def attach(self, plant: Optional[MultibodyPlant]):
        """Attaches the manager to ``plant`` and writes anything it can."""
        self.plant = plant
        self._pending = list(self._ic_tuples)
        self.apply_pending()

    def add_initial_condition(self, ic_tuple: InitialCondition):
        """Records ``ic_tuple`` and writes it into the plant if it can."""
        self._ic_tuples.append(ic_tuple)
        self._pending.append(ic_tuple)
        self.apply_pending()

    def add_initial_configuration(
        self,
        model_instance_index: ModelInstanceIndex,
        configuration: np.ndarray,
        velocities: Optional[np.ndarray] = None,
    ):
        """
        Records the positions (and optionally velocities) of a model instance.

        :raises InitialConditionError: If the plant is finalized and the
            configuration has the wrong size or is outside the joint limits.
        """
        self.add_initial_condition(
            InitialCondition(
                model_instance_index=model_instance_index,
                configuration=np.asarray(configuration, dtype=float).copy(),
                velocities=(
                    None
                    if velocities is None
                    else np.asarray(velocities, dtype=float).copy()
                ),
            )
        )

    def add_initial_pose(
        self,
        model_instance_index: ModelInstanceIndex,
        pose_wrt_parent: RigidTransform,
        body_name: Optional[str] = None,
    ):
        """
        Records the world pose of a free body: ``body_name``, or by default the
        model instance's first body.

        :raises InitialConditionError: If the plant is finalized and the body is
            not a floating base body.
        """
        self.add_initial_condition(
            InitialCondition(
                model_instance_index=model_instance_index,
                pose_wrt_parent=pose_wrt_parent,
                body_name=body_name,
            )
        )

    @property
    def initial_conditions(self) -> List[InitialCondition]:
        """Every recorded condition, in the order recorded."""
        return list(self._ic_tuples)

    # ---------- writing into the plant ----------

    def apply_pending(self, plant: Optional[MultibodyPlant] = None) -> int:
        """
        Writes every recorded condition that has not been written yet and now
        can be (positions need a finalized plant). Returns how many were written.
        """
        plant = plant or self.plant
        if plant is None:
            return 0
        written, waiting = [], []
        for ic_tuple in self._pending:
            (written if ic_tuple.can_apply(plant) else waiting).append(ic_tuple)
        self._pending = waiting
        for ic_tuple in written:
            self._write(ic_tuple, plant)
        return len(written)

    def _write(self, ic_tuple: InitialCondition, plant: MultibodyPlant):
        if ic_tuple.configuration is not None:
            ic_tuple.check_sizes(plant)
            self.check_limits(plant, [ic_tuple])
        ic_tuple.set_initial_configuration(plant)
        ic_tuple.set_initial_pose(plant)

    def set_all_initial_conditions(
        self, plant: MultibodyPlant, diagram_context: Context = None
    ):
        """
        *Description*

        Writes every recorded condition into ``plant`` (again), and into
        ``diagram_context`` if given. ``build_production`` calls this.

        All configurations are written first, then all poses. For a floating
        base body, a recorded pose therefore replaces the pose entries of a
        recorded configuration.

        :param plant: The plant to modify. It must be finalized if any
            configuration was recorded.
        :param diagram_context: Optional context of the root diagram containing
            ``plant``.
        :raises RuntimeError: If a configuration was recorded and the plant is
            not finalized.
        :raises InitialConditionError: If a condition does not fit the plant.
        """
        self.set_all_initial_configurations(plant, diagram_context=diagram_context)
        self.set_all_initial_poses(plant, diagram_context=diagram_context)
        self._pending = []

    def set_all_initial_configurations(
        self, plant: MultibodyPlant, diagram_context: Context = None
    ):
        """Writes every recorded configuration (and velocities)."""
        configured = [ic for ic in self._ic_tuples if ic.configuration is not None]
        if configured and not plant.is_finalized():
            raise RuntimeError(
                "Plant is not yet finalized! Finalize before calling set_initial_configuration()!"
            )
        for ic_tuple in configured:
            ic_tuple.check_sizes(plant)
        self.check_limits(plant, configured)
        for ic_tuple in self._ic_tuples:
            ic_tuple.set_initial_configuration(plant, diagram_context=diagram_context)

    def set_all_initial_poses(
        self, plant: MultibodyPlant, diagram_context: Context = None
    ):
        """Writes every recorded pose."""
        for ic_tuple in self._ic_tuples:
            ic_tuple.set_initial_pose(plant, diagram_context=diagram_context)

    def apply_to_context(
        self, diagram_context: Context, plant: Optional[MultibodyPlant] = None
    ):
        """
        Writes every recorded condition, velocities included, into the context
        of the root diagram that contains the plant.
        """
        self.set_all_initial_conditions(plant or self.plant, diagram_context)

    # ---------- checking and reporting ----------

    def check_limits(
        self,
        plant: Optional[MultibodyPlant] = None,
        conditions: Optional[List[InitialCondition]] = None,
    ):
        """
        *Description*

        Checks recorded positions and velocities against the plant's limits.

        :raises InitialConditionError: Naming each joint outside its limits.
        """
        plant = plant or self.plant
        conditions = self._ic_tuples if conditions is None else conditions
        problems = []
        for ic_tuple in conditions:
            model = ic_tuple.model_instance_index
            for kind, values, lower, upper in [
                (
                    "position",
                    ic_tuple.configuration,
                    plant.GetPositionLowerLimits(),
                    plant.GetPositionUpperLimits(),
                ),
                (
                    "velocity",
                    ic_tuple.velocities,
                    plant.GetVelocityLowerLimits(),
                    plant.GetVelocityUpperLimits(),
                ),
            ]:
                if values is None:
                    continue
                if kind == "position":
                    lo = plant.GetPositionsFromArray(model, lower)
                    hi = plant.GetPositionsFromArray(model, upper)
                else:
                    lo = plant.GetVelocitiesFromArray(model, lower)
                    hi = plant.GetVelocitiesFromArray(model, upper)
                for i in np.flatnonzero(
                    (values < lo - LIMIT_TOLERANCE) | (values > hi + LIMIT_TOLERANCE)
                ):
                    problems.append(
                        f"{ic_tuple.model_name(plant)} {kind} {i}: {values[i]:.4g} "
                        f"is outside [{lo[i]:.4g}, {hi[i]:.4g}]"
                    )
        if problems:
            raise InitialConditionError(
                "Initial state outside the joint limits: " + "; ".join(problems)
            )

    def find_collisions(
        self,
        diagram: Diagram,
        diagram_context: Context,
        plant: Optional[MultibodyPlant] = None,
        threshold: float = 0.0,
    ) -> List[Tuple[str, str, float]]:
        """
        *Description*

        Lists the pairs of bodies that overlap by more than ``threshold`` (m) in
        ``diagram_context``, deepest first. Call it on a context that holds the
        initial state, such as the one a production returns when built.

        *Returns*

        A list of ``(body A, body B, depth)``, with body names written as
        ``model::body``. Empty if nothing overlaps.
        """
        plant = plant or self.plant
        plant_context = plant.GetMyContextFromRoot(diagram_context)
        query_object = plant.get_geometry_query_input_port().Eval(plant_context)
        inspector = query_object.inspector()

        def body_name(geometry_id) -> str:
            body = plant.GetBodyFromFrameId(inspector.GetFrameId(geometry_id))
            if body is None:
                return inspector.GetName(geometry_id)
            return f"{plant.GetModelInstanceName(body.model_instance())}::{body.name()}"

        pairs = [
            (body_name(p.id_A), body_name(p.id_B), float(p.depth))
            for p in query_object.ComputePointPairPenetration()
            if p.depth > threshold
        ]
        return sorted(pairs, key=lambda pair: -pair[2])

    def report(self, plant: Optional[MultibodyPlant] = None) -> Dict[str, Dict]:
        """
        *Description*

        Describes the recorded initial state with plain Python types, so it can
        be saved as JSON. Later conditions replace earlier ones.

        *Returns*

        ``{"configurations": {model: {"positions": [...], "velocities": [...]}},
        "poses": {"model::body": {"translation": [...], "rpy": [...]}}}``.
        Velocities are listed only when recorded.
        """
        plant = plant or self.plant
        configurations, poses = {}, {}
        for ic_tuple in self._ic_tuples:
            name = (
                ic_tuple.model_name(plant)
                if plant is not None
                else str(int(ic_tuple.model_instance_index))
            )
            if ic_tuple.configuration is not None or ic_tuple.velocities is not None:
                entry = configurations.setdefault(name, {})
                if ic_tuple.configuration is not None:
                    entry["positions"] = ic_tuple.configuration.tolist()
                if ic_tuple.velocities is not None:
                    entry["velocities"] = ic_tuple.velocities.tolist()
            if ic_tuple.pose_wrt_parent is not None:
                body = (
                    ic_tuple.target_body(plant).name()
                    if plant is not None
                    else ic_tuple.body_name or str(ic_tuple.target_body_index)
                )
                pose = ic_tuple.pose_wrt_parent
                poses[f"{name}::{body}"] = {
                    "translation": np.asarray(pose.translation()).tolist(),
                    "rpy": RollPitchYaw(pose.rotation()).vector().tolist(),
                }
        return {"configurations": configurations, "poses": poses}
