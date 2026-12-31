"""
Description
-----------
Full runs of WarehouseLogistics1: with a top-down grasp of the sugar box,
every arm's script ends in kDone with the box at rest in the placement
region (placement_success). An obstacle the plan does not know about, which
blocks the arm on its way to the pre-grasp configuration, makes the script
fail in kPreGrasp. Opening the gripper partway through the carry drops the
box, and makes the script fail in kPrePlace. A production built from scenario
values places the box in the region those values describe.
"""

import json
import unittest

import numpy as np
from pydrake.all import PiecewisePolynomial, RigidTransform, Simulator

# Internal Imports
from brom_drake.productions.pick_and_place.warehouse_logistics1 import SUGAR_BOX_URL
from brom_drake.productions.pick_and_place import (
    WarehouseLogistics1,
    rrt_connect_with_shortcuts,
    with_collision_margin,
    with_tilt_limit,
)
from brom_drake.productions.types.pick_and_place import PickAndPlaceScriptState
from brom_drake.stations.classical import ArmChoice
from brom_drake.stations.classical import PEDESTAL_ARMS
from brom_drake.utils.pick_and_place.placement_region import PlacementRegion

from grasp_to_arm_test import top_down_grasp

S = PickAndPlaceScriptState


def build_and_run(production: WarehouseLogistics1):
    # These tests check the script and the placement, not the planner, so
    # they use straight lines and shortcuts (with raw RRT-Connect paths, the
    # carrying move has 100+ stop-and-go waypoints), a 5 mm margin from the
    # scene, and a 5 degree tilt limit for the carry.
    planner = rrt_connect_with_shortcuts(production)
    diagram, diagram_context = production.easy_cast_and_build(
        with_collision_margin(planner),
        top_down_grasp,
        with_watcher=False,
        carry_planning_algorithm=with_collision_margin(
            with_tilt_limit(planner, production)
        ),
    )
    simulator = Simulator(diagram, diagram_context)
    production.add_termination_monitor(simulator)
    simulator.AdvanceTo(production.time_limit)
    success = production.evaluate_placement(diagram_context)
    return success, diagram_context


class BlockedWarehouseLogistics1(WarehouseLogistics1):
    """
    Adds a plate over the tote to the simulated scene only (not to the copy
    the plans are checked in), where the gripper must pass to reach the
    pre-grasp configuration.
    """

    def add_placement_region_marker(self, plant=None):
        index = super().add_placement_region_marker(plant)
        if plant is None or plant is self.plant:
            self.add_fixture(
                "blocker",
                RigidTransform([*self.conveyor_center_xy, 1.0]),
                [((0.4, 0.3, 0.02), RigidTransform())],
                color=[0.8, 0.1, 0.1, 1.0],
            )
        return index


class DroppingWarehouseLogistics1(WarehouseLogistics1):
    """
    Opens the gripper partway through the carrying move (kPrePlace), so that
    the box falls out while the arm goes on to the shelf.
    """

    #: When (s after kPrePlace starts) the gripper starts to open
    t_open = 1.0

    def add_pick_and_place_systems(self):
        motion = self.motion_plan.motions[S.kPrePlace]
        closed = float(motion.gripper_at(0.0)[0])
        assert self.t_open + 0.3 < motion.duration
        motion.gripper_trajectory = PiecewisePolynomial.FirstOrderHold(
            [0.0, self.t_open, self.t_open + 0.3], np.array([[closed, closed, 0.0]])
        )
        super().add_pick_and_place_systems()


class WarehouseLogistics1RunTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.runs = {}
        for arm in PEDESTAL_ARMS:
            production = WarehouseLogistics1(
                path_to_object=SUGAR_BOX_URL, arm=arm, meshcat_port_number=None
            )
            success, context = build_and_run(production)
            cls.runs[arm] = (production, success, context)

    def test_every_arm_places_the_box1(self):
        """
        Every arm's script ends in kDone, and the box comes to rest inside
        the placement region.
        """
        for arm, (production, success, context) in self.runs.items():
            with self.subTest(arm=arm):
                self.assertTrue(success)
                self.assertEqual(production.script_state(context), S.kDone)
                self.assertIsNone(production.failed_state)
                self.assertTrue(
                    production.placement_region.contains(production.X_WorldObject_final)
                )
                # It was set down upright, as planned
                self.assertTrue(
                    production.X_WorldObject_final.rotation().IsNearlyEqualTo(
                        production.placement_plan.X_WorldObject_place.rotation(), 0.05
                    )
                )

    def test_simulation_stops_when_the_run_is_over1(self):
        """
        The termination monitor stops the simulation once the box is at rest
        after kDone: well before the time limit, and within max_rest_wait of
        kDone.
        """
        for arm, (production, _, context) in self.runs.items():
            with self.subTest(arm=arm):
                t_done = production.dispenser.state_log[-1][0]
                t_end = context.get_time()
                self.assertTrue(production.is_finished(context))
                self.assertLess(t_end, production.time_limit)
                self.assertGreaterEqual(t_end, t_done)
                self.assertLessEqual(t_end, t_done + production.max_rest_wait + 0.01)

    def test_every_state_is_visited_in_order1(self):
        """
        The script visits every state once, in order, and each state lasts
        less than its timeout.
        """
        for arm, (production, _, _) in self.runs.items():
            with self.subTest(arm=arm):
                log = production.dispenser.state_log
                self.assertEqual([s for _, s in log], [s for s in S if s != S.kFailed])
                for (t0, state), (t1, _) in zip(log[:-1], log[1:]):
                    self.assertLess(t1 - t0, production.script.timeout(S(state)))

    def test_metadata_records_the_result1(self):
        """
        The metadata records the result and the states the script visited.
        """
        for arm, (production, _, _) in self.runs.items():
            with self.subTest(arm=arm):
                metadata = production._metadata
                self.assertTrue(metadata["placement_success"])
                self.assertEqual(metadata["final_script_state"], "kDone")
                self.assertEqual(metadata["script_state_log"][-1][1], "kDone")
                self.assertNotIn("failed_state", metadata)

    def test_metadata_file_records_the_plan_and_the_result1(self):
        """
        The metadata file, saved again by evaluate_placement, records the
        motion plan's planning time and the run's result.
        """
        for arm, (production, _, _) in self.runs.items():
            with self.subTest(arm=arm):
                saved = json.loads(production.metadata_path.read_text())
                motion_plan = saved["motion_plan"]
                self.assertAlmostEqual(
                    motion_plan["planning_time"],
                    production.motion_plan.planning_time,
                )
                self.assertGreater(motion_plan["planning_time"], 0.0)
                self.assertIn("kPrePlace", motion_plan["durations"])
                self.assertTrue(saved["placement_success"])
                self.assertEqual(saved["script_state_log"][-1][1], "kDone")

    def test_script_graph1(self):
        """
        The script's FSM has a condition edge out of each state from
        kSettling to kPostPlace, and a timeout edge out of each of them,
        whichever arm runs it.
        """
        for arm, (production, _, _) in self.runs.items():
            with self.subTest(arm=arm):
                graph = production.script.to_networkx_graph()
                priorities = sorted(d["priority"] for _, _, d in graph.edges(data=True))
                # 3 drop edges (priority 0), 9 condition edges (1), 9 timeouts (2)
                self.assertEqual(priorities, [0] * 3 + [1] * 9 + [2] * 9)


class WarehouseLogistics1BlockedRunTest(unittest.TestCase):
    def test_blocked_arm_fails_in_pre_grasp1(self):
        """
        When the arm cannot reach the pre-grasp configuration, the script
        times out in kPreGrasp, ends in kFailed, and the placement fails.
        """
        production = BlockedWarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL, arm=ArmChoice.kUR10e, meshcat_port_number=None
        )
        success, context = build_and_run(production)
        self.assertFalse(success)
        self.assertEqual(production.script_state(context), S.kFailed)
        self.assertEqual(production.failed_state, S.kPreGrasp)
        # The monitor stopped the simulation when the script failed
        t_failed = production.dispenser.state_log[-1][0]
        self.assertLess(context.get_time() - t_failed, 0.01)
        self.assertEqual(production._metadata["failed_state"], "kPreGrasp")
        t_pre_grasp = production.dispenser.state_log[1][0]
        t_failed = production.dispenser.state_log[-1][0]
        self.assertAlmostEqual(
            t_failed - t_pre_grasp, production.script.timeout(S.kPreGrasp), delta=0.01
        )


class WarehouseLogistics1DroppedRunTest(unittest.TestCase):
    def test_dropped_box_fails_in_pre_place1(self):
        """
        When the box falls out of the gripper during the carry, the script
        goes to kFailed from kPrePlace as soon as the box has left the
        gripper (long before kPrePlace's timeout), and the placement fails.
        """
        production = DroppingWarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL, arm=ArmChoice.kUR10e, meshcat_port_number=None
        )
        success, context = build_and_run(production)
        self.assertFalse(success)
        self.assertEqual(production.script_state(context), S.kFailed)
        self.assertEqual(production.failed_state, S.kPrePlace)
        self.assertEqual(production._metadata["failed_state"], "kPrePlace")

        # It failed because of the drop: after the gripper opened, and before
        # the carry would have ended (let alone timed out)
        log = production.dispenser.state_log
        self.assertEqual(
            [s for _, s in log],
            [s for s in S if s <= S.kPrePlace] + [S.kFailed],
        )
        t_pre_place, t_failed = log[-2][0], log[-1][0]
        self.assertGreater(t_failed - t_pre_place, production.t_open)
        self.assertLess(
            t_failed - t_pre_place,
            production.motion_plan.motions[S.kPrePlace].duration,
        )
        # The monitor stopped the simulation when the script failed
        self.assertLess(context.get_time() - t_failed, 0.01)
        # The box is not on the shelf
        self.assertFalse(
            production.placement_region.contains(production.X_WorldObject_final)
        )


class WarehouseLogistics1ScenarioRunTest(unittest.TestCase):
    def test_scenario_values_run_to_done1(self):
        """
        A production built from scenario values (a smaller placement region,
        moved along x, where the box may rest only on the face it stands on
        in the tote) ends in kDone, with the box at rest in that region, on
        that face.
        """
        kwargs = WarehouseLogistics1.Scenario.constructor_kwargs(
            {
                "arm": "ur10e",
                "placement_center": [0.05, 0.55, 1.01],
                "placement_size": [0.2, 0.2, 0.12],
                "placement_faces": "tote_face",
            }
        )
        production = WarehouseLogistics1(
            path_to_object=SUGAR_BOX_URL, meshcat_port_number=None, **kwargs
        )
        success, context = build_and_run(production)
        self.assertTrue(success)
        self.assertEqual(production.script_state(context), S.kDone)

        region = production.placement_region
        self.assertTrue(region.contains(production.X_WorldObject_final))
        resting_face = PlacementRegion.face_down(
            PlacementRegion.stable_faces(production.object_geometry),
            production.X_WorldObject_final.rotation(),
        )
        self.assertEqual([resting_face.index], list(region.allowed_faces))


if __name__ == "__main__":
    unittest.main()
