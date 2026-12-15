from dataclasses import dataclass
from enum import IntEnum
import networkx as nx
import numpy as np
from typing import Dict, List, Optional, Sequence

# Internal Imports
from brom_drake.systems.network_fsm import (
    NetworkXFSM,
    FSMOutputDefinition,
    FSMTransitionCondition,
    FSMTransitionConditionType,
)
from brom_drake.utils.pick_and_place.phase import PickAndPlacePhase
from brom_drake.utils.pick_and_place.target_description import (
    PickAndPlaceTargetDescription,
)


@dataclass
class Script:
    """
    **Description**

    This class defines the "script" or the sequence of events that is meant to happen in the
    Pick and Place (or Motion Planning and Grasping) task.

    **Assumptions**

    We assume that the robot will try to grasp each of the targets in the order that they
    appear in the list below. (i.e., pick up target 0, then target 1, etc.)
    """

    grasping_targets: List[PickAndPlaceTargetDescription]
    time_outs: List[
        float
    ]  # The amount of time given for the robot to reach each of the targets
    initial_settling_time: float  # The time after initialization before the robot begins planning or moving

    def to_networkx_graph(self) -> nx.DiGraph:
        # Setup
        graph = nx.DiGraph()

        # Create initial state
        graph.add_node("init")

        # Collect the names of all of the targets
        target_names = []
        for target_name_ii in self.grasping_targets:
            name_candidate_ii = target_name_ii.name
            if name_candidate_ii in target_names:
                raise NotImplementedError(
                    f'Unsure of how to add a second object with name "{name_candidate_ii}" to the list of targets for the MotionPlanningAndGraspingProductionScript.'
                )

            target_names.append(name_candidate_ii)

        n_targets = len(target_names)

        # For each target name, we're going to create the following PickAndPlace states.
        pick_and_place_phases = [
            PickAndPlacePhase.kPreGrasp,
            PickAndPlacePhase.kGrasp,
            PickAndPlacePhase.kPostGrasp,
            PickAndPlacePhase.kPrePlace,
            PickAndPlacePhase.kPlace,
            PickAndPlacePhase.kPostPlace,
        ]
        for ii, target_name_ii in enumerate(target_names):
            target_ii: PickAndPlaceTargetDescription = self.grasping_targets[ii]

            # Check the value of the model instance index
            assert (
                target_ii.model_instance_index is not None
            ), f"The provided target does not have a model instance index defined yet. Please define one before calling to_networkx_graph()!"

            for phase_jj in pick_and_place_phases:
                graph.add_node(
                    target_ii.name_for_pick_and_place_phase(phase_jj),
                    outputs=[
                        FSMOutputDefinition(
                            f"model_target", target_ii.model_instance_index
                        ),
                    ],
                )

        # Add edges

        return graph

    def to_networkx_fsm(self) -> NetworkXFSM:
        pass


class PickAndPlaceScriptState(IntEnum):
    """
    *Description*

    The states of a :py:class:`PickAndPlaceScript`. The six pick-and-place
    phases each have a state; closing and opening the gripper are separate
    states (``kGraspClosing`` and ``kReleasing``) because NetworkXFSM's
    timers count from the start of a state. ``kDone`` and ``kFailed`` are
    terminal.
    """

    kSettling = 0
    kPreGrasp = 1
    kGrasp = 2
    kGraspClosing = 3
    kPostGrasp = 4
    kPrePlace = 5
    kPlace = 6
    kReleasing = 7
    kPostPlace = 8
    kDone = 9
    kFailed = 10

    @property
    def phase(self) -> Optional[PickAndPlacePhase]:
        """The pick-and-place phase this state belongs to (None for the others)."""
        return _STATE_PHASES.get(self)

    @property
    def phase_output(self) -> float:
        """The value of the script's ``phase`` output in this state (0 outside the phases)."""
        phase = self.phase
        return 0.0 if phase is None else float(phase.value)


_STATE_PHASES = {
    PickAndPlaceScriptState.kPreGrasp: PickAndPlacePhase.kPreGrasp,
    PickAndPlaceScriptState.kGrasp: PickAndPlacePhase.kGrasp,
    PickAndPlaceScriptState.kGraspClosing: PickAndPlacePhase.kGrasp,
    PickAndPlaceScriptState.kPostGrasp: PickAndPlacePhase.kPostGrasp,
    PickAndPlaceScriptState.kPrePlace: PickAndPlacePhase.kPrePlace,
    PickAndPlaceScriptState.kPlace: PickAndPlacePhase.kPlace,
    PickAndPlaceScriptState.kReleasing: PickAndPlacePhase.kPlace,
    PickAndPlaceScriptState.kPostPlace: PickAndPlacePhase.kPostPlace,
}


#: The priorities of a PickAndPlaceScript's edges (lower numbers are taken first)
FAILURE_PRIORITY = 0
CONDITION_PRIORITY = 1
TIMEOUT_PRIORITY = 2


@dataclass
class ScriptEdge:
    """
    *Description*

    An edge of a :py:class:`PickAndPlaceScript`: the script moves from
    ``src`` to ``dst`` when every condition port is True (and, if
    ``wait`` is set, at least ``wait`` seconds after ``src`` started).

    *Attributes*

    src, dst: PickAndPlaceScriptState
        The states the edge leaves and enters.

    condition_ports: Sequence[str]
        Names of boolean input ports that must all be True (see
        :py:class:`~brom_drake.productions.types.pick_and_place.conditions.PickAndPlaceConditions`).

    wait: float, optional
        Seconds since ``src`` started that must also have passed.
    """

    src: PickAndPlaceScriptState
    dst: PickAndPlaceScriptState
    condition_ports: Sequence[str]
    wait: Optional[float] = None


@dataclass
class PickAndPlaceScript:
    """
    *Description*

    The sequence of a single-object pick-and-place task, as a state machine
    that a :py:class:`~brom_drake.systems.network_fsm.NetworkXFSM` runs.
    Each state starts when its edge's conditions hold; those conditions are
    computed outside the FSM (by ``PickAndPlaceConditions``) and arrive as
    boolean inputs. Every non-terminal state also has a timeout edge to
    ``kFailed``. While the object is carried (``kPostGrasp``, ``kPrePlace``
    and ``kPlace``), a failure edge also leads to ``kFailed`` as soon as the
    object is no longer in the gripper (see ``failure_edges()``).

    If several edges hold in the same step, the FSM takes the one with the
    lowest priority: failure edges (``FAILURE_PRIORITY``, 0) before the
    condition edges (``CONDITION_PRIORITY``, 1), and those before the
    timeouts (``TIMEOUT_PRIORITY``, 2). Two states can be joined by several
    edges (a timeout and a failure edge both lead to ``kFailed``), so the
    graph is an ``nx.MultiDiGraph``.

    Subclasses (one per production) choose the conditions by overriding
    ``edges()`` and ``failure_edges()``.

    *Attributes*

    durations: Dict[PickAndPlaceScriptState, float]
        The planned duration (s) of each state's motion. A state's timeout is
        ``timeout_factor`` times its duration, plus its edge's ``wait``, and
        at least ``min_timeout``.

    settling_timeout: float, optional
        How long (s) to wait for the object to settle before failing, by
        default 5 s.

    gripper_settle_time: float, optional
        How long (s) after the gripper starts closing or opening before the
        script checks that it has stopped, by default 0.5 s. Each gripper
        state's ``wait`` is this plus its planned duration.

    timeout_factor: float, optional
        By default 2.

    min_timeout: float, optional
        By default 2 s.
    """

    durations: Dict[PickAndPlaceScriptState, float]
    settling_timeout: float = 5.0
    gripper_settle_time: float = 0.5
    timeout_factor: float = 2.0
    min_timeout: float = 2.0

    def edges(self) -> List[ScriptEdge]:
        """
        *Description*

        The condition edges, from ``kSettling`` to ``kDone``. The default
        uses the ports of ``PickAndPlaceConditions``.
        """
        S = PickAndPlaceScriptState
        closing_wait = (
            self.durations.get(S.kGraspClosing, 0.0) + self.gripper_settle_time
        )
        releasing_wait = (
            self.durations.get(S.kReleasing, 0.0) + self.gripper_settle_time
        )
        return [
            ScriptEdge(S.kSettling, S.kPreGrasp, ["object_settled"]),
            ScriptEdge(S.kPreGrasp, S.kGrasp, ["reached_pre_grasp"]),
            ScriptEdge(S.kGrasp, S.kGraspClosing, ["reached_grasp"]),
            ScriptEdge(S.kGraspClosing, S.kPostGrasp, ["gripper_still"], closing_wait),
            ScriptEdge(S.kPostGrasp, S.kPrePlace, ["reached_lift", "object_held"]),
            ScriptEdge(S.kPrePlace, S.kPlace, ["reached_pre_place"]),
            ScriptEdge(S.kPlace, S.kReleasing, ["reached_place"]),
            ScriptEdge(S.kReleasing, S.kPostPlace, ["gripper_still"], releasing_wait),
            ScriptEdge(S.kPostPlace, S.kDone, ["reached_retreat"]),
        ]

    def failure_edges(self) -> List[ScriptEdge]:
        """
        *Description*

        The edges to ``kFailed`` that fire on a condition rather than a
        timeout. By default the run fails if the object leaves the gripper
        while it is carried: the ``object_dropped`` port of
        ``PickAndPlaceConditions``, checked in ``kPostGrasp``, ``kPrePlace``
        and ``kPlace``.
        """
        S = PickAndPlaceScriptState
        return [
            ScriptEdge(state, S.kFailed, ["object_dropped"])
            for state in (S.kPostGrasp, S.kPrePlace, S.kPlace)
        ]

    def timeout(self, state: PickAndPlaceScriptState) -> float:
        """The time (s) after which ``state`` fails."""
        if state == PickAndPlaceScriptState.kSettling:
            return self.settling_timeout
        wait = max(
            (edge.wait or 0.0 for edge in self.edges() if edge.src == state),
            default=0.0,
        )
        return max(
            self.min_timeout,
            self.timeout_factor * self.durations.get(state, 0.0) + wait,
        )

    @property
    def condition_ports(self) -> List[str]:
        """Every condition port the edges use, in order."""
        names = []
        for edge in self.edges() + self.failure_edges():
            for name in edge.condition_ports:
                if name not in names:
                    names.append(name)
        return names

    def to_networkx_graph(self) -> nx.MultiDiGraph:
        """
        *Description*

        The script as a graph for NetworkXFSM. Each node outputs ``phase``
        (the ``PickAndPlacePhase`` value, or 0 outside the phases). Each edge
        has a ``priority`` (see the class description).
        """
        graph = nx.MultiDiGraph()
        for state in PickAndPlaceScriptState:
            graph.add_node(
                state.value,
                outputs=[FSMOutputDefinition("phase", np.array([state.phase_output]))],
            )

        edges = [(edge, CONDITION_PRIORITY) for edge in self.edges()]
        edges += [(edge, FAILURE_PRIORITY) for edge in self.failure_edges()]
        for edge, priority in edges:
            conditions = [
                FSMTransitionCondition(
                    input_port_name=name,
                    condition_type=FSMTransitionConditionType.kEqual,
                    condition_value=True,
                )
                for name in edge.condition_ports
            ]
            if edge.wait is not None and edge.wait > 0.0:
                conditions.append(
                    FSMTransitionCondition.ForAfterThisManySeconds(float(edge.wait))
                )
            graph.add_edge(
                edge.src.value,
                edge.dst.value,
                conditions=conditions,
                priority=priority,
            )

        for state in PickAndPlaceScriptState:
            if state in (
                PickAndPlaceScriptState.kDone,
                PickAndPlaceScriptState.kFailed,
            ):
                continue
            graph.add_edge(
                state.value,
                PickAndPlaceScriptState.kFailed.value,
                conditions=[
                    FSMTransitionCondition.ForAfterThisManySeconds(
                        float(self.timeout(state))
                    )
                ],
                priority=TIMEOUT_PRIORITY,
            )
        return graph

    def to_networkx_fsm(self) -> NetworkXFSM:
        """The script as a NetworkXFSM system."""
        return NetworkXFSM(self.to_networkx_graph())
