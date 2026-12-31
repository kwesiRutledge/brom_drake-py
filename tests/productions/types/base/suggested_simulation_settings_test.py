"""
Description
-----------
Tests the simulation settings productions suggest for each case: the time step
that suits the robot, which callers such as Saphira apply without being asked.
brom_drake knows only its own performers, so its suggestions depend on the
robot alone.
"""

import inspect
import unittest

from brom_drake.all import (
    ChemLab1,
    CircleCalibration1,
    CornellTech1,
    CornellTech2,
    ShelfPlanning1,
)
from brom_drake.productions.types.base import BaseProduction, SuggestedSetting
from brom_drake.productions.types.base.scenario import TIME_STEP_RANGE


class SuggestedSettingTest(unittest.TestCase):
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

    def test_suggestions_take_only_the_scenario(self):
        """Test that no suggestion depends on a performer from another package."""
        for production in (BaseProduction, CircleCalibration1, CornellTech2):
            with self.subTest(production=production.__name__):
                parameters = inspect.signature(
                    production.suggested_simulation_settings
                ).parameters
                self.assertEqual(list(parameters), ["scenario"])

    def test_cornell_tech2_suggests_a_millisecond_on_the_gen3(self):
        setting = CornellTech2.suggested_simulation_settings()["time_step"]
        self.assertEqual(
            setting, SuggestedSetting(1e-3, "suggested for the Kinova Gen3")
        )

    def test_circle_calibration_suggests_the_arms_step(self):
        self.assertEqual(
            CircleCalibration1.suggested_simulation_settings({"arm": "ufactory_uf850"})[
                "time_step"
            ],
            SuggestedSetting(1e-3, "suggested for the UFACTORY 850"),
        )
        setting = CircleCalibration1.suggested_simulation_settings(
            {"arm": "trossen_widowx_ai"}
        )["time_step"]
        self.assertEqual(
            setting, SuggestedSetting(1e-3, "suggested for the Trossen WidowX AI")
        )
        # No arm given: the default arm's
        self.assertEqual(
            CircleCalibration1.suggested_simulation_settings()["time_step"], setting
        )

    def test_suggestions_stay_inside_the_time_step_range(self):
        for production in (CircleCalibration1, CornellTech2):
            with self.subTest(production=production.__name__):
                value = production.suggested_simulation_settings()["time_step"].value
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
