"""
Description
-----------
Tests for plan_pick_and_place_motions: for every arm, each state's motion
joins the right key configurations, stops at its ends, and keeps the arm
(and, while carried, the object) clear of the scene; the planning algorithm
is used when asked, and its failures name the move.
"""

import dataclasses
import unittest

import networkx as nx
import numpy as np

# Internal Imports
from brom_drake.productions.pick_and_place.warehouse_logistics1 import SUGAR_BOX_URL
from brom_drake.motion_planning.algorithms.rrt.bidirectional_connect import (
    BidirectionalRRTConnectPlanner,
    BidirectionalRRTConnectPlannerConfig,
    BiRRTConnectSamplingProbabilities,
)
from brom_drake.motion_planning.systems.prototypical_planner import (
    planning_result_to_array,
)
from brom_drake.productions.pick_and_place import (
    SceneCollisionCheck,
    WarehouseLogistics1,
    held_object_tilt,
    plan_pick_and_place_motions,
    rrt_connect_with_shortcuts,
    with_collision_margin,
    with_shortcuts,
    with_tilt_limit,
)
from brom_drake.productions.types.pick_and_place import PickAndPlaceScriptState
from brom_drake.stations.classical import ArmChoice
from brom_drake.stations.classical import PEDESTAL_ARMS

from grasp_to_arm_test import top_down_grasp

S = PickAndPlaceScriptState
MARGIN = 0.005
MAX_TILT = np.deg2rad(5.0)


def planned_production(arm):
    production = WarehouseLogistics1(
        path_to_object=SUGAR_BOX_URL, arm=arm, meshcat_port_number=None
    )
    grasp_plan = production.plan_grasp(top_down_grasp)
    placement_plan = production.plan_placement()
    production.add_supporting_cast(hold_arm=False)  # finalizes the plant
    return production, grasp_plan, placement_plan


def unused_planner(q_start, q_goal, in_collision):
    raise AssertionError("The planner should not be needed.")


def straight_line(q_start, q_goal, in_collision):
    return np.vstack([q_start, q_goal])


def recording_checks(checks):
    """A straight-line planner that records each collision check it gets."""

    def plan(q_start, q_goal, in_collision):
        checks.append(in_collision)
        return np.vstack([q_start, q_goal])

    return plan


def careful(production, planning_algorithm):
    """
    The planning algorithms a careful user passes: a margin from the scene
    for both long moves, and a tilt limit for the carry.
    """
    return dict(
        planning_algorithm=with_collision_margin(planning_algorithm, MARGIN),
        carry_planning_algorithm=with_collision_margin(
            with_tilt_limit(planning_algorithm, production, MAX_TILT), MARGIN
        ),
    )


class PlanMotionsForEveryArmTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.runs, cls.calls = {}, {}
        for arm in PEDESTAL_ARMS:
            production, grasp_plan, placement_plan = planned_production(arm)
            planner = rrt_connect_with_shortcuts(production)
            plan = plan_pick_and_place_motions(
                production, grasp_plan, placement_plan, **careful(production, planner)
            )
            cls.runs[arm] = (production, grasp_plan, placement_plan, plan)
            cls.calls[arm] = planner.calls

    def test_paths_join_the_key_configurations1(self):
        """
        Each state's path starts where the previous one ends, from the start
        configuration to the retreat configuration, through every key
        configuration.
        """
        for arm, (production, grasp, placement, plan) in self.runs.items():
            with self.subTest(arm=arm):
                expected = [
                    (S.kPreGrasp, production.start_configuration, grasp.q_approach[-2]),
                    (S.kGrasp, grasp.q_approach[-2], grasp.q_grasp),
                    (S.kPostGrasp, grasp.q_grasp, grasp.q_lift),
                    (S.kPrePlace, grasp.q_lift, placement.q_pre_place),
                    (S.kPlace, placement.q_pre_place, placement.q_place),
                    (S.kPostPlace, placement.q_place, placement.q_retreat),
                ]
                for state, q_from, q_to in expected:
                    np.testing.assert_allclose(plan.paths[state][0], q_from)
                    np.testing.assert_allclose(plan.paths[state][-1], q_to)

    def test_motions_stop_at_their_ends1(self):
        """
        Each motion starts and ends at its path's ends, at rest, with the
        gripper open before the grasp and after the release, and closed in
        between.
        """
        closed = {S.kPostGrasp, S.kPrePlace, S.kPlace}
        for arm, (_, grasp, _, plan) in self.runs.items():
            command = grasp.grasp_gripper_command[0]
            for state, path in plan.paths.items():
                with self.subTest(arm=arm, state=state):
                    motion = plan.motions[state]
                    q_traj = motion.q_trajectory
                    np.testing.assert_allclose(motion.q_at(0.0), path[0])
                    np.testing.assert_allclose(motion.q_at(motion.duration), path[-1])
                    velocity = q_traj.derivative(1)
                    end = q_traj.end_time()
                    np.testing.assert_allclose(
                        velocity.value(0.0).ravel(), 0.0, atol=1e-9
                    )
                    np.testing.assert_allclose(
                        velocity.value(end).ravel(), 0.0, atol=1e-9
                    )
                    self.assertGreater(motion.duration, 0.0)
                    expected = command if state in closed else 0.0
                    np.testing.assert_allclose(
                        motion.gripper_at(0.0), [expected], atol=1e-12
                    )

            closing = plan.motions[S.kGraspClosing]
            np.testing.assert_allclose(closing.gripper_at(0.0), [0.0], atol=1e-12)
            np.testing.assert_allclose(closing.gripper_at(closing.duration), [command])
            releasing = plan.motions[S.kReleasing]
            np.testing.assert_allclose(
                releasing.gripper_at(releasing.duration), [0.0], atol=1e-12
            )

    def test_long_moves_are_clear1(self):
        """
        With rrt_connect_with_shortcuts, wrapped in a margin and (for the
        carry) a tilt limit, both long moves keep the arm (and the carried
        object) at least the margin from the scene, and the carry keeps the
        object within the tilt limit. In the default scene
        both long moves are straight lines for every arm (RRT-Connect is
        never called).
        """
        for arm, (_, _, _, plan) in self.runs.items():
            with self.subTest(arm=arm):
                self.assertEqual(self.calls[arm], [False, False])
                for state in (S.kPreGrasp, S.kPrePlace):
                    self.assertGreaterEqual(plan.path_clearance[state], MARGIN)
                self.assertLessEqual(plan.carry_tilt, MAX_TILT + 1e-9)
                self.assertGreater(plan.path_length, 0.0)


class PlanMotionsWithAPlannerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.production, cls.grasp_plan, cls.placement_plan = planned_production(
            ArmChoice.kUR10e
        )

    def test_planner_plans_the_long_moves1(self):
        """
        RRT-Connect (fixed seed) plans the move to the pre-grasp
        configuration and a goal-biased RRT-Connect, given as the carry
        planner, plans the carrying move. Their paths are kept as they are
        (no straight lines, no shortcut pass), and with a margin and a tilt
        limit asked for, keep clear of the scene and keep the object within
        the tilt limit.
        """
        raw_paths = {}

        def recording(name, planner):
            def plan(q_start, q_goal, in_collision):
                result = planner.plan(q_start, q_goal, in_collision)
                raw_paths[name] = planning_result_to_array(result)
                return result

            return plan

        plan = plan_pick_and_place_motions(
            self.production,
            self.grasp_plan,
            self.placement_plan,
            with_collision_margin(recording("free", self.rrt_connect()), MARGIN),
            carry_planning_algorithm=with_collision_margin(
                with_tilt_limit(
                    recording("carry", self.rrt_connect(0.5)),
                    self.production,
                    MAX_TILT,
                ),
                MARGIN,
            ),
        )
        self.assertEqual(set(raw_paths), {"free", "carry"})
        for state in (S.kPreGrasp, S.kPrePlace):
            self.assertGreaterEqual(plan.path_clearance[state], MARGIN)
        self.assertLessEqual(plan.carry_tilt, MAX_TILT + 1e-9)
        # The paths are exactly the planners' paths
        for state, name in ((S.kPreGrasp, "free"), (S.kPrePlace, "carry")):
            np.testing.assert_allclose(plan.paths[state], raw_paths[name], atol=1e-12)
        # The arm stops only where the path turns: the timed path keeps the
        # ends and a subset of the planner's waypoints, but far fewer of them
        for state in (S.kPreGrasp, S.kPrePlace):
            path, timed = plan.paths[state], plan.timed_paths[state]
            np.testing.assert_array_equal(timed[[0, -1]], path[[0, -1]])
            self.assertTrue(all(any((q == path).all(axis=1)) for q in timed))
        self.assertLess(
            len(plan.timed_paths[S.kPreGrasp]), len(plan.paths[S.kPreGrasp]) / 2
        )

    def test_shortcut_pass_is_optional1(self):
        """
        with_shortcuts(try_straight_line=False) still calls the planner, and
        its shortcut pass gives paths no longer than the planner's own that
        still keep clear of the scene.
        """
        raw = plan_pick_and_place_motions(
            self.production,
            self.grasp_plan,
            self.placement_plan,
            with_collision_margin(self.rrt_connect(0.5).plan, MARGIN),
        )
        planner = with_shortcuts(self.rrt_connect(0.5).plan, try_straight_line=False)
        shortcut = plan_pick_and_place_motions(
            self.production,
            self.grasp_plan,
            self.placement_plan,
            with_collision_margin(planner, MARGIN),
        )
        self.assertEqual(planner.calls, [True, True])
        for state in (S.kPreGrasp, S.kPrePlace):
            self.assertLessEqual(len(shortcut.paths[state]), len(raw.paths[state]))
            self.assertGreaterEqual(shortcut.path_clearance[state], MARGIN)
        self.assertLessEqual(shortcut.path_length, raw.path_length)

    def rrt_connect(self, sample_opposite_tree: float = 0.1):
        """
        RRT-Connect with a fixed seed, steering toward the other tree with
        probability sample_opposite_tree (its default is 0.1).
        """
        production = self.production
        return BidirectionalRRTConnectPlanner(
            production.arm,
            production.plant,
            production.scene_graph,
            config=BidirectionalRRTConnectPlannerConfig(
                random_seed=23,
                probabilities=BiRRTConnectSamplingProbabilities(
                    sample_opposite_tree=sample_opposite_tree
                ),
            ),
        )

    def test_planner_failure_names_the_move1(self):
        """
        If the planner finds no path, the error names the move.
        """

        def failing_planner(q_start, q_goal, in_collision):
            graph = nx.DiGraph()
            graph.add_node(0, q=q_start)
            return graph, -1

        with self.assertRaisesRegex(RuntimeError, "pre-grasp configuration"):
            plan_pick_and_place_motions(
                self.production,
                self.grasp_plan,
                self.placement_plan,
                failing_planner,
            )

    def test_collision_check_sees_the_held_object1(self):
        """
        The collision check given to the planner for the carrying move counts
        the held object, and reports only overlaps: at the grasp, the held
        object is 1 mm above the tote's floor, which is clear (but not with
        a 5 mm margin). The open fingers straddle the resting object with
        1.5 cm to spare, so the first move's check is clear there too.
        """
        checks = []
        plan_pick_and_place_motions(
            self.production,
            self.grasp_plan,
            self.placement_plan,
            recording_checks(checks),
        )
        free_check, held_check = checks
        for check in checks:
            self.assertIsInstance(check, SceneCollisionCheck)
            self.assertEqual(check.margin, 0.0)
            self.assertEqual(check.constraints, ())
        self.assertFalse(free_check.holds_object)
        self.assertTrue(held_check.holds_object)

        q_grasp = self.grasp_plan.q_grasp
        self.assertAlmostEqual(held_check.clearance(q_grasp), 0.001, delta=5e-4)
        self.assertFalse(held_check(q_grasp))
        self.assertTrue(held_check.with_margin(MARGIN)(q_grasp))
        self.assertFalse(free_check(q_grasp))
        self.assertFalse(held_check(self.grasp_plan.q_lift))

    def test_collision_margin_is_the_planners1(self):
        """
        with_collision_margin gives the planner a check that also rejects
        configurations closer than the margin, and needs a
        SceneCollisionCheck to do it.
        """
        checks = []
        plan_pick_and_place_motions(
            self.production,
            self.grasp_plan,
            self.placement_plan,
            with_collision_margin(recording_checks(checks), MARGIN),
        )
        self.assertEqual([check.margin for check in checks], [MARGIN, MARGIN])
        self.assertTrue(checks[1](self.grasp_plan.q_grasp))

        with self.assertRaisesRegex(TypeError, "SceneCollisionCheck"):
            with_collision_margin(straight_line)(
                self.grasp_plan.q_lift, self.grasp_plan.q_lift, lambda q: False
            )

    def test_tilt_limit_is_the_planners1(self):
        """
        Without with_tilt_limit, the carrying move's check accepts a
        configuration that tilts the held object 30 degrees. With it, the
        check rejects that configuration, but accepts rolling the last
        wrist joint (which turns the object about the vertical, tilting it
        less than 0.1 degrees).
        """
        q_lift = np.array(self.grasp_plan.q_lift)
        q_turned, q_tilted = q_lift.copy(), q_lift.copy()
        q_turned[-1] += 0.5
        q_tilted[-2] += np.deg2rad(30.0)
        self.assertAlmostEqual(
            held_object_tilt(self.production, q_tilted, q_lift),
            np.deg2rad(30.0),
            delta=np.deg2rad(1.0),
        )
        self.assertAlmostEqual(
            held_object_tilt(self.production, q_turned, q_lift), 0.0, delta=1e-3
        )

        checks = []
        plan_pick_and_place_motions(
            self.production,
            self.grasp_plan,
            self.placement_plan,
            straight_line,
            carry_planning_algorithm=recording_checks(checks),
        )
        plan_pick_and_place_motions(
            self.production,
            self.grasp_plan,
            self.placement_plan,
            straight_line,
            carry_planning_algorithm=with_tilt_limit(
                recording_checks(checks), self.production, MAX_TILT
            ),
        )
        unlimited_check, limited_check = checks
        self.assertFalse(unlimited_check(q_tilted))
        self.assertTrue(limited_check(q_tilted))
        self.assertFalse(limited_check(q_turned))
        # It is still a SceneCollisionCheck, so a margin can be added on top
        self.assertIsInstance(limited_check, SceneCollisionCheck)

    def test_carry_planner_plans_only_the_carry1(self):
        """
        A carry planning algorithm plans the carrying move only; the main
        planning algorithm still plans the move to the pre-grasp
        configuration.
        """
        calls = []

        def planner(name):
            def plan(q_start, q_goal, in_collision):
                calls.append((name, q_goal))
                return np.vstack([q_start, q_goal])

            return plan

        plan_pick_and_place_motions(
            self.production,
            self.grasp_plan,
            self.placement_plan,
            planner("main"),
            carry_planning_algorithm=planner("carry"),
        )
        self.assertEqual([name for name, _ in calls], ["main", "carry"])
        np.testing.assert_array_equal(calls[1][1], self.placement_plan.q_pre_place)

    def test_tilted_pre_place_raises1(self):
        """
        with_tilt_limit raises a ValueError, before planning, when the goal
        itself tilts the object beyond the limit. Without it, the production
        plans the move.
        """
        q_tilted = np.array(self.grasp_plan.q_lift)
        q_tilted[-2] += np.deg2rad(30.0)
        placement = dataclasses.replace(self.placement_plan, q_pre_place=q_tilted)
        with self.assertRaisesRegex(ValueError, "max_tilt"):
            plan_pick_and_place_motions(
                self.production,
                self.grasp_plan,
                placement,
                straight_line,
                carry_planning_algorithm=with_tilt_limit(
                    unused_planner, self.production
                ),
            )
        plan = plan_pick_and_place_motions(
            self.production, self.grasp_plan, placement, straight_line
        )
        self.assertGreater(plan.carry_tilt, np.deg2rad(25.0))


if __name__ == "__main__":
    unittest.main()
