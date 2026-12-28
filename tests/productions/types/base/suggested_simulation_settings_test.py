"""
Description
-----------
Tests the simulation settings productions suggest for each case: the time step
that suits the robot and the performers cast, which callers such as Saphira
apply without being asked.
"""

import unittest

from brom_drake.all import (
    ChemLab1,
    CircleCalibration1,
    CornellTech1,
    CornellTech2,
    ShelfPlanning1,
)
from brom_drake.productions.types.base import BaseProduction, SuggestedSetting
from brom_drake.productions.types.base.scenario import (
    TIME_STEP_RANGE,
    suggest_time_step,
)

TRACKER = "JointTrajectoryTracker"


class SuggestTimeStepTest(unittest.TestCase):
    def test_the_default_without_a_performer_that_needs_less(self):
        setting = suggest_time_step(1e-3, {"armour": 2.5e-4}, None, "the arm")
        self.assertEqual(setting, SuggestedSetting(1e-3, "suggested for the arm"))
        setting = suggest_time_step(
            1e-3, {"armour": 2.5e-4}, {TRACKER: "other"}, "the arm"
        )
        self.assertEqual(setting.value, 1e-3)

    def test_the_smallest_step_a_cast_performer_needs(self):
        steps = {"armour": 2.5e-4, "planner_x": 5e-4}
        setting = suggest_time_step(
            1e-3,
            steps,
            {TRACKER: "armour", "OnlineMotionPlanner": "planner_x"},
            "the arm",
        )
        self.assertEqual(
            setting, SuggestedSetting(2.5e-4, "suggested for armour on the arm")
        )

    def test_a_performer_that_allows_more_does_not_raise_the_step(self):
        setting = suggest_time_step(
            1e-3, {"armour": 2e-3}, {TRACKER: "armour"}, "the arm"
        )
        self.assertEqual(setting.value, 1e-3)

    def test_to_dict(self):
        self.assertEqual(
            SuggestedSetting(1e-3, "why").to_dict(), {"value": 1e-3, "reason": "why"}
        )


class ProductionSuggestionsTest(unittest.TestCase):
    def test_the_base_production_suggests_nothing(self):
        self.assertEqual(BaseProduction.suggested_simulation_settings(), {})
        self.assertEqual(
            ChemLab1.suggested_simulation_settings({"time_step": 2e-3}), {}
        )

    def test_cornell_tech2_needs_a_quarter_millisecond_for_armour(self):
        default = CornellTech2.suggested_simulation_settings()["time_step"]
        self.assertEqual(default.value, 1e-3)
        armour = CornellTech2.suggested_simulation_settings(
            performers={TRACKER: "armour"}
        )["time_step"]
        self.assertEqual(armour.value, 2.5e-4)
        self.assertIn("armour", armour.reason)
        self.assertIn("Kinova Gen3", armour.reason)

    def test_circle_calibration_keeps_a_millisecond_on_the_widowx_ai(self):
        for performers in (None, {TRACKER: "armour"}, {TRACKER: "inverse_dynamics"}):
            with self.subTest(performers=performers):
                setting = CircleCalibration1.suggested_simulation_settings(
                    {"arm": "trossen_widowx_ai"}, performers
                )["time_step"]
                self.assertEqual(setting.value, 1e-3)
                self.assertIn("WidowX AI", setting.reason)

    def test_suggestions_stay_inside_the_time_step_range(self):
        for production in (CircleCalibration1, CornellTech2):
            for performers in (None, {TRACKER: "armour"}):
                with self.subTest(
                    production=production.__name__, performers=performers
                ):
                    value = production.suggested_simulation_settings(None, performers)[
                        "time_step"
                    ].value
                    self.assertGreaterEqual(value, TIME_STEP_RANGE[0])
                    self.assertLessEqual(value, TIME_STEP_RANGE[1])

    def test_time_step_is_a_simulation_field_with_the_constructor_default(self):
        for production in (
            ChemLab1,
            ShelfPlanning1,
            CornellTech1,
            CornellTech2,
            CircleCalibration1,
        ):
            with self.subTest(production=production.__name__):
                self.assertEqual(
                    production.Scenario.subject_of("time_step"), "simulation"
                )
                self.assertEqual(production.Scenario().time_step, 1e-3)


if __name__ == "__main__":
    unittest.main()
