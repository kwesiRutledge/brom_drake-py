"""
Description:
    CornellTech2: CornellTech1's scene, with the Kinova Gen3 driven by two roles,
    an online motion planner and a joint trajectory tracker, so that planners and
    trackers can be tested together (e.g., ARMOUR's planner with ARMOUR's tracker).

Usage: ::

    from pydrake.all import Simulator
    from brom_drake.all import CornellTech2

    production = CornellTech2(meshcat_port_number=None)
    diagram, context = production.easy_cast_and_build()  # RRT-Connect + default tracker
    simulator = Simulator(diagram, context)
    simulator.Initialize()  # plans
    simulator.AdvanceTo(production.simulation_duration)
    print(production.metrics())
"""

from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np
from pydrake.all import (
    AbstractValue,
    Box,
    ConstantValueSource,
    ConstantVectorSource,
    Context,
    CoulombFriction,
    Diagram,
    PassThrough,
    RigidTransform,
)

from brom_drake.control import GripperTarget
from brom_drake.control.arms.inverse_dynamics_tracker import InverseDynamicsTracker
from brom_drake.metrics import (
    METRIC_DEFINITIONS,
    ExecutionMonitor,
    make_clearance_function,
    two_level_metrics,
)
from brom_drake.motion_planning.algorithms.rrt.bidirectional_connect import (
    BidirectionalRRTConnectPlanner,
    BidirectionalRRTConnectPlannerConfig,
)
from brom_drake.motion_planning.systems.offline_planner_adapter import (
    OfflinePlannerAdapter,
)
from brom_drake.productions.ids import ProductionID
from brom_drake.productions.motion_planning.offline.dynamic.cornell_tech1 import (
    CornellTech1,
)
from brom_drake.productions.roles.motion_planners.online import kOnlineMotionPlanner
from brom_drake.productions.roles.role import Role
from brom_drake.productions.roles.tracking.joint_trajectory_tracker import (
    kJointTrajectoryTracker,
)
from brom_drake.productions.types.base.base import BaseProduction
from brom_drake.productions.types.base.scenario import (
    VectorParam,
    param,
    SuggestedSetting,
)
from brom_drake.robots.gripper_type import GripperType
from brom_drake.stations.classical import KinovaGen3Station
from brom_drake.utils import AddGround, Performer
from brom_drake.utils.collision_checking import DEFAULT_PLANNER_COLLISION_THRESHOLD
from brom_drake.watchers.diagram_watcher import DiagramWatcherOptions

#: The obstacle box's default center (m, world frame) and size (m): a pole on the
#: floor in front of the cart. It blocks the straight joint-space path from the
#: start to the goal (which swings the arm up and over the front of the cart), so
#: the planner must find another way; the start and the goal stay clear.
DEFAULT_OBSTACLE_CENTER = (-0.25, -0.60, 0.48)
DEFAULT_OBSTACLE_SIZE = (0.08, 0.08, 1.64)
OBSTACLE_COLOR = [0.85, 0.33, 0.10, 0.9]

#: How long to keep simulating after the planned trajectory ends (s)
SETTLE_TIME = 1.0

#: CornellTech2's own metric, in Saphira's SAPHIRA_METRICS format
GOAL_METRIC_DEFINITIONS = {
    "Goal: Final Joint Error": {"better": "lower", "unit": "rad"},
}

#: How to compare every metric CornellTech2 reports (Saphira's format)
CORNELL_TECH2_METRICS = {**GOAL_METRIC_DEFINITIONS, **METRIC_DEFINITIONS}


def make_collision_check(
    station: KinovaGen3Station,
    threshold: float = DEFAULT_PLANNER_COLLISION_THRESHOLD,
) -> Callable[[np.ndarray], bool]:
    """
    *Description*

    ``collision_check(q)``: True when, with the arm at q, anything in the
    station's scene penetrates something else by more than ``threshold`` (m).
    It uses a private context of the (finalized) station, so the simulation is
    never touched; free bodies sit at their default poses. (This is the same
    test as ``find_collisions`` with the penetration method.)
    """
    plant = station.plant
    plant_context = station.GetMutableSubsystemContext(
        plant, station.CreateDefaultContext()
    )

    def collision_check(q: np.ndarray) -> bool:
        plant.SetPositions(plant_context, station.arm, q)
        query = plant.get_geometry_query_input_port().Eval(plant_context)
        return any(
            pair.depth > threshold for pair in query.ComputePointPairPenetration()
        )

    return collision_check


class CornellTech2(CornellTech1):
    """
    *Description*

    CornellTech1's workcell (the Kinova Gen3 on the robot cart, the desk with
    its monitors, the beaker), plus a box obstacle: by default a pole on the
    floor in front of the cart that blocks the straight joint-space path from
    the start to the goal. Instead of one offline planner and the station's built-in
    controller, two roles drive the arm through the station's torque input:

    - ``kOnlineMotionPlanner``: reads the arm's state and the goal and sends a
      desired joint trajectory. By default, ``OfflinePlannerAdapter`` around
      bidirectional RRT-Connect (plans once, then plays the timed path).
    - ``kJointTrajectoryTracker``: turns that trajectory into joint torques. By
      default, ``InverseDynamicsTracker``.

    The arm must move from the start (above the cart's front-right corner) to
    the goal (above the beaker on the desk), around the obstacle. Each case is a
    choice of one performer per role; for example, the ideal tracker tests a
    planner alone. :py:meth:`metrics` reports both levels (planning and
    execution) and how close the arm ends to the goal.

    *Parameters*

    obstacle_center: list of 3 floats, optional
        The obstacle box's center in the world frame (m). None uses the default,
        a pole in front of the cart at (-0.25, -0.60, 0.48).
    obstacle_size: list of 3 floats, optional
        The obstacle box's size (m). None uses the default, 0.08 x 0.08 x 1.64
        (from the floor to 1.3 m above the cart).
    time_step, meshcat_port_number, pose_WorldBeaker, pose_WorldCart,
    pose_WorldDesk, gripper_type, arm_variant, start_configuration, start_pose,
    goal_configuration, goal_pose:
        As for :py:class:`CornellTech1`.

    *Raises*

    TypeError
        If ``plan_execution_speed`` is given. It does not apply here: the online
        planner times its own trajectory.
    """

    role_parameters = {
        "planner": kOnlineMotionPlanner,
        "tracker": kJointTrajectoryTracker,
    }

    @dataclass
    class Scenario(CornellTech1.Scenario):
        """
        *Description*

        CornellTech1's initial conditions, plus the obstacle box.
        """

        obstacle_center: list = param(
            VectorParam(3, (-1.0, -1.0, -0.3), (0.6, 0.6, 1.4), "m"),
            description=(
                "Center of the obstacle box in the world frame. None: a pole on "
                "the floor in front of the cart, at (-0.25, -0.60, 0.48)."
            ),
        )
        obstacle_size: list = param(
            VectorParam(3, (0.02, 0.02, 0.02), (0.6, 0.6, 1.8), "m"),
            description="Size of the obstacle box. None: 0.08 x 0.08 x 1.64 m.",
        )

    #: The plant time step (s) suggested for the Kinova Gen3. From the Phase 4
    #: time-step sweep: the default tracker's error does not change from 0.1 to
    #: 2 ms.
    SUGGESTED_TIME_STEP = 1e-3

    @classmethod
    def suggested_simulation_settings(cls, scenario=None):
        """
        *Description*

        The time step for one case on the Kinova Gen3: 1 ms.

        .. versionadded:: 1.3.4
        """
        return {
            "time_step": SuggestedSetting(
                cls.SUGGESTED_TIME_STEP, "suggested for the Kinova Gen3"
            )
        }

    def __init__(
        self,
        obstacle_center: Optional[np.ndarray] = None,
        obstacle_size: Optional[np.ndarray] = None,
        **kwargs,
    ):
        if "plan_execution_speed" in kwargs:
            raise TypeError(
                "CornellTech2 does not take plan_execution_speed: the online "
                "planner times its own trajectory. To change how fast the arm "
                "moves, give a planner that times its plan differently."
            )
        super().__init__(**kwargs)
        self.obstacle_center = np.asarray(
            DEFAULT_OBSTACLE_CENTER if obstacle_center is None else obstacle_center,
            dtype=float,
        )
        self.obstacle_size = np.asarray(
            DEFAULT_OBSTACLE_SIZE if obstacle_size is None else obstacle_size,
            dtype=float,
        )
        self.plant.set_name("CornellTech2_Production_Plant")
        self.scene_graph.set_name("CornellTech2_Production_SceneGraph")
        self._scene_ready = False
        self.planner: Optional[Performer] = None
        self.tracker: Optional[Performer] = None
        self.execution_monitor: Optional[ExecutionMonitor] = None

    def make_station(self) -> KinovaGen3Station:
        """The Kinova Gen3 station, taking torques (no built-in arm controller)."""
        return KinovaGen3Station(
            time_step=self.time_step,
            meshcat_port_number=self.meshcat_port_number,
            gripper_type=self.gripper_type,
            variant=self.arm_variant,
            use_built_in_arm_controller=False,
        )

    @property
    def id(self) -> ProductionID:
        return ProductionID.kCornellTech2

    @property
    def suggested_roles(self) -> List[Role]:
        return [kOnlineMotionPlanner, kJointTrajectoryTracker]

    # ------------------------------------------------------------------
    # The scene

    def prepare_scene(self):
        """
        *Description*

        Adds the workcell and the obstacle and finalizes the station, once. The
        default performers need the finalized plants, so
        :py:meth:`easy_cast_and_build` calls this before creating them.
        """
        if self._scene_ready:
            return
        self.add_cart()
        self.add_desk()
        self.add_beaker()
        self.add_obstacle()
        self.add_start_and_goal_to_plant(self.plant)  # markers (no collision)
        AddGround(self.plant, z_ground=-self.cart_height)
        self.station.Finalize()
        self._scene_ready = True

    def add_obstacle(self):
        """Welds the obstacle box to the world, with collision geometry."""
        world = self.plant.world_body()
        X_WorldObstacle = RigidTransform(self.obstacle_center)
        shape = Box(*self.obstacle_size)
        self.plant.RegisterCollisionGeometry(
            world, X_WorldObstacle, shape, "obstacle_box", CoulombFriction(0.5, 0.5)
        )
        self.plant.RegisterVisualGeometry(
            world, X_WorldObstacle, shape, "obstacle_box", OBSTACLE_COLOR
        )

    def add_supporting_cast(self):
        """
        *Description*

        The workcell, the station, the start and goal markers and sources, and
        the systems the two roles connect through:

        - a PassThrough named after each ``desired_joint_...`` port, between the
          planner's outputs and the tracker's inputs;
        - "goal_configurations", the goal as a 1 x n array;
        - the gripper held open;
        - an ExecutionMonitor (for :py:meth:`metrics`).
        """
        BaseProduction.add_supporting_cast(self)
        self.prepare_scene()
        self.builder.AddSystem(self.station)
        self.add_robot_source_system()
        self.add_start_and_goal_sources_to_builder()
        self.add_role_connections()
        self.add_execution_monitor()
        self.initial_condition_manager.add_initial_configuration(
            model_instance_index=self.arm,
            configuration=self.start_configuration,
        )

    def add_role_connections(self):
        n = self.station.controller_plant.num_positions()
        for name in [
            "desired_joint_positions",
            "desired_joint_velocities",
            "desired_joint_accelerations",
        ]:
            self.builder.AddNamedSystem(name, PassThrough(n))

        goals = self.builder.AddSystem(
            ConstantValueSource(
                AbstractValue.Make(np.asarray(self.goal_configuration).reshape(1, -1))
            )
        )
        goals.set_name("goal_configurations")

        if self.gripper_type != GripperType.NoGripper:
            target_type = self.builder.AddSystem(
                ConstantValueSource(AbstractValue.Make(GripperTarget.kPosition))
            )
            self.builder.Connect(
                target_type.get_output_port(),
                self.station.GetInputPort("gripper_target_type"),
            )
            target = self.builder.AddSystem(ConstantVectorSource(np.array([0.0])))
            self.builder.Connect(
                target.get_output_port(), self.station.GetInputPort("gripper_target")
            )

    def add_execution_monitor(self):
        station, builder = self.station, self.builder
        monitor = builder.AddSystem(ExecutionMonitor(self.plant, self.arm))
        desired = [
            system
            for system in builder.GetSystems()
            if system.get_name() == "desired_joint_positions"
        ][0]
        builder.Connect(
            station.GetOutputPort("measured_arm_position"),
            monitor.GetInputPort("measured_position"),
        )
        builder.Connect(
            desired.get_output_port(), monitor.GetInputPort("desired_position")
        )
        builder.Connect(
            station.GetOutputPort(f"{station.arm_port_prefix}_arm_torque_commanded"),
            monitor.GetInputPort("applied_torque"),
        )
        builder.Connect(
            station.GetOutputPort("query_object"), monitor.GetInputPort("query_object")
        )
        self.execution_monitor = monitor

    # ------------------------------------------------------------------
    # Casting and building

    def add_main_cast(self, cast: List[Tuple[Role, Performer]] = []):
        """Fills the roles (without the offline planner's optional outputs)."""
        BaseProduction.add_main_cast(self, cast=cast)
        for role, performer in cast:
            if role.name == kOnlineMotionPlanner.name:
                self.planner = performer
            elif role.name == kJointTrajectoryTracker.name:
                self.tracker = performer

    def add_cast_and_build(
        self,
        cast: List[Tuple[Role, Performer]] = [],
        with_watcher: bool = False,
        watcher_options: Optional[DiagramWatcherOptions] = None,
    ) -> Tuple[Diagram, Context]:
        diagram, context = BaseProduction.add_cast_and_build(
            self,
            main_cast_members=cast,
            with_watcher=with_watcher,
            watcher_options=watcher_options,
        )
        for _, performer in cast:  # e.g., IdealTracker writes into the plant
            if hasattr(performer, "bind_plant_context"):
                performer.bind_plant_context(diagram, context)
        return diagram, context

    def build_production(self, *args, **kwargs) -> Tuple[Diagram, Context]:
        """
        Builds the diagram. (The beaker's pose and the arm's start are already in
        the plant, through the initial condition manager.)
        """
        return BaseProduction.build_production(self, *args, **kwargs)

    def default_planner(self) -> OfflinePlannerAdapter:
        """
        *Description*

        ``OfflinePlannerAdapter`` around bidirectional RRT-Connect, checking
        collisions in the scene (with CornellTech1's 1 cm threshold).
        """
        self.prepare_scene()
        rrt = BidirectionalRRTConnectPlanner(
            self.arm,
            self.plant,
            self.scene_graph,
            config=BidirectionalRRTConnectPlannerConfig(steering_step_size=0.2),
        )
        return OfflinePlannerAdapter(
            self.station.controller_plant,
            planning_algorithm=rrt.plan,
            collision_check=make_collision_check(self.station),
        )

    def easy_cast_and_build(
        self,
        planner: Optional[Performer] = None,
        tracker: Optional[Performer] = None,
        with_watcher: bool = False,
        watcher_options: Optional[DiagramWatcherOptions] = None,
    ) -> Tuple[Diagram, Context]:
        """
        *Description*

        Fills both roles and builds the production.

        *Parameters*

        planner: Performer, optional
            A performer of ``kOnlineMotionPlanner``. By default,
            :py:meth:`default_planner` (RRT-Connect through the adapter).
        tracker: Performer, optional
            A performer of ``kJointTrajectoryTracker``. By default,
            ``InverseDynamicsTracker`` on the station's controller plant.
            Performers that need the finalized plants (most do) can be made after
            calling :py:meth:`prepare_scene`.
        with_watcher: bool, optional
            Whether to add a DiagramWatcher, by default False.
        """
        self.prepare_scene()
        if planner is None:
            planner = self.default_planner()
        if tracker is None:
            tracker = InverseDynamicsTracker(self.station.controller_plant)
        return self.add_cast_and_build(
            [(kOnlineMotionPlanner, planner), (kJointTrajectoryTracker, tracker)],
            with_watcher=with_watcher,
            watcher_options=watcher_options,
        )

    # ------------------------------------------------------------------
    # After a simulation

    @property
    def simulation_duration(self) -> float:
        """
        *Description*

        How long to simulate: until the planner's last plan ends, plus one
        second to settle. Needs the plan, so call it after
        ``simulator.Initialize()`` (the default planner plans then).

        A planner that replans as the arm moves only knows its first plan by
        then. If it has an ``expected_duration(q_start, goals)`` method (see
        ``kOnlineMotionPlanner``), the simulation lasts at least that long,
        plus the settling second.

        .. versionchanged:: 1.3.5
           Asks replanning planners how long they expect to need.
        """
        records = getattr(self.planner, "planning_records", None)
        if not records:
            raise RuntimeError(
                "No plan yet: call simulator.Initialize() before simulation_duration."
            )
        ends = [
            r.time + r.trajectory.end_time() - r.trajectory.start_time()
            for r in records
            if r.trajectory is not None and np.isfinite(r.trajectory.end_time())
        ]
        duration = max(ends) if ends else 0.0
        expected_duration = getattr(self.planner, "expected_duration", None)
        if callable(expected_duration):
            goals = np.asarray(self.goal_configuration, dtype=float).reshape(1, -1)
            duration = max(
                duration,
                float(expected_duration(np.asarray(self.start_configuration), goals)),
            )
        return duration + SETTLE_TIME

    def metrics(self, final_context: Optional[Context] = None) -> Dict[str, float]:
        """
        *Description*

        After a simulation: both levels of :py:mod:`brom_drake.metrics` (planning
        from the planner's records, with planned clearance; execution from the
        monitor) and "Goal: Final Joint Error", the largest joint's distance
        from the goal at the end (rad). The arm's final position comes from
        ``final_context`` (the simulator's context) if given, else from the
        monitor's last sample. ``CORNELL_TECH2_METRICS`` says how to compare them.
        """
        clearance = make_clearance_function(self.station, self.plant, self.arm)
        metrics = two_level_metrics(self.planner, self.execution_monitor, clearance)
        q_final = None
        if final_context is not None:
            q_final = self.plant.GetPositions(
                self.plant.GetMyContextFromRoot(final_context), self.arm
            )
        elif self.execution_monitor is not None:
            q_final = self.execution_monitor.last_measured_position
        if q_final is not None:
            metrics["Goal: Final Joint Error"] = float(
                np.max(np.abs(q_final - np.asarray(self.goal_configuration)))
            )
        return metrics
