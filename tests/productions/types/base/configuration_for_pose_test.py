"""
Description
-----------
This module tests BaseProduction.configuration_for_pose: the start and goal
configurations that productions compute from poses are solved once, and
solved again only when the pose changes.
"""

import numpy as np
from pydrake.all import RigidTransform
import unittest
from unittest.mock import Mock

# Internal Imports
from brom_drake.productions.types import (
    KinematicMotionPlanningProduction,
    MotionPlanningAndGraspingProduction,
    OfflineDynamicMotionPlanningProduction,
)

X_Start = RigidTransform([0.5, 0.0, 0.4])
X_Goal = RigidTransform([0.0, 0.5, 0.4])


def make_productions():
    """
    Each production base class whose start (and goal) configuration can be
    computed from a pose, paired with the names of those configurations.
    The IK solver is replaced by a mock that counts its calls.
    """
    productions = [
        (
            OfflineDynamicMotionPlanningProduction(
                start_pose=X_Start, goal_pose=X_Goal
            ),
            ["start", "goal"],
        ),
        (
            KinematicMotionPlanningProduction(start_pose=X_Start, goal_pose=X_Goal),
            ["start", "goal"],
        ),
        # The pick-and-place base takes only a start pose
        (MotionPlanningAndGraspingProduction(start_pose=X_Start), ["start"]),
    ]
    for production, _ in productions:
        production.solve_pose_ik_problem = Mock(
            side_effect=lambda pose: np.array(pose.translation())
        )
    return productions


def configuration(production, name: str) -> np.ndarray:
    return getattr(production, f"{name}_configuration")


class ConfigurationForPoseTest(unittest.TestCase):
    def test_solves_once1(self):
        """
        This test verifies that reading a configuration computed from a pose
        several times solves inverse kinematics once per configuration.
        """
        for production, names in make_productions():
            with self.subTest(production=type(production).__name__):
                for _ in range(3):
                    for name in names:
                        configuration(production, name)
                self.assertEqual(
                    production.solve_pose_ik_problem.call_count, len(names)
                )
                np.testing.assert_array_equal(
                    production.start_configuration, X_Start.translation()
                )

    def test_returns_copies1(self):
        """
        This test verifies that changing a returned configuration does not
        change the saved one.
        """
        for production, _ in make_productions():
            with self.subTest(production=type(production).__name__):
                q = production.start_configuration
                q[:] = 99.0
                np.testing.assert_array_equal(
                    production.start_configuration, X_Start.translation()
                )

    def test_new_pose_is_solved_again1(self):
        """
        This test verifies that a configuration is solved again when its pose
        changes, and that the new answer is then saved.
        """
        X_NewStart = RigidTransform([0.3, -0.2, 0.6])
        for production, _ in make_productions():
            with self.subTest(production=type(production).__name__):
                production.start_configuration
                production._start_pose = X_NewStart
                np.testing.assert_array_equal(
                    production.start_configuration, X_NewStart.translation()
                )
                production.start_configuration
                self.assertEqual(production.solve_pose_ik_problem.call_count, 2)

    def test_backing_fields_unchanged1(self):
        """
        This test verifies that the saved answer is kept apart from
        _start_config and _goal_config, which record whether the user gave a
        configuration (the dynamic production's metadata depends on it).
        """
        for production, names in make_productions():
            with self.subTest(production=type(production).__name__):
                for name in names:
                    configuration(production, name)
                self.assertIsNone(production._start_config)
                self.assertIsNone(production._goal_config)

    def test_given_configuration_needs_no_solve1(self):
        """
        This test verifies that a configuration given directly is returned
        without solving inverse kinematics.
        """
        q_start = np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
        production = OfflineDynamicMotionPlanningProduction(
            start_configuration=q_start, goal_pose=X_Goal
        )
        production.solve_pose_ik_problem = Mock()
        np.testing.assert_array_equal(production.start_configuration, q_start)
        production.solve_pose_ik_problem.assert_not_called()

    def test_seed_is_passed_on1(self):
        """
        This test verifies that a seed is passed to the solver, that no seed
        argument is passed when there is none (the base class's solver takes
        no seed), and that a changed seed is solved again.
        """
        production = MotionPlanningAndGraspingProduction()
        production.solve_pose_ik_problem = Mock(
            side_effect=lambda pose, **kwargs: np.array(pose.translation())
        )
        seed = np.array([0.1, 0.2, 0.3])

        production.configuration_for_pose("home", X_Start)
        self.assertEqual(production.solve_pose_ik_problem.call_args.kwargs, {})

        production.configuration_for_pose("home", X_Start, q_seed=seed)
        np.testing.assert_array_equal(
            production.solve_pose_ik_problem.call_args.kwargs["q_seed"], seed
        )

        # Same pose and seed: reused
        production.configuration_for_pose("home", X_Start, q_seed=seed.copy())
        self.assertEqual(production.solve_pose_ik_problem.call_count, 2)

        # Changed seed: solved again
        production.configuration_for_pose("home", X_Start, q_seed=seed + 1.0)
        self.assertEqual(production.solve_pose_ik_problem.call_count, 3)


if __name__ == "__main__":
    unittest.main()
