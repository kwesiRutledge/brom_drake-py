"""
Description
-----------
Tests the motors' (reflected) inertia that every classical station can set: which
stations set it by default, and how the values are checked.
"""

import unittest

import numpy as np
from pydrake.all import MultibodyPlant

from brom_drake.stations.classical import (
    KinovaGen3Station,
    TrossenWidowXAIStation,
    UF850Station,
    UR10eStation,
)
from brom_drake.stations.classical.classical_arm_station import set_reflected_inertia
from brom_drake.stations.classical.kinova_gen3 import DEFAULT_GEN3_REFLECTED_INERTIA
from brom_drake.stations.classical.uf850 import DEFAULT_UF850_REFLECTED_INERTIA


def reflected_inertias(plant, arm):
    """The reflected inertia of each joint of a finalized plant's arm, by joint name."""
    actuators = [
        plant.get_joint_actuator(i) for i in plant.GetJointActuatorIndices(arm)
    ]
    return {a.joint().name(): a.default_reflected_inertia() for a in actuators}


class ReflectedInertiaTest(unittest.TestCase):
    def test_defaults(self):
        """Test each station's default, in both of its plants."""
        for station_class, expected in [
            (KinovaGen3Station, np.full(7, DEFAULT_GEN3_REFLECTED_INERTIA)),
            (UF850Station, np.full(6, DEFAULT_UF850_REFLECTED_INERTIA)),
            (TrossenWidowXAIStation, np.zeros(6)),
            (UR10eStation, np.zeros(6)),
        ]:
            with self.subTest(station=station_class.__name__):
                station = station_class(meshcat_port_number=None)
                station.Finalize()
                for plant, arm in [
                    (station.plant, station.arm),
                    (station.controller_plant, station.controller_arm),
                ]:
                    np.testing.assert_allclose(
                        list(reflected_inertias(plant, arm).values()), expected
                    )

    def test_one_value_per_joint(self):
        """Test that each value goes to its own joint, by name, in both plants."""
        values = [0.6, 0.5, 0.4, 0.3, 0.2, 0.1]
        station = UF850Station(meshcat_port_number=None, reflected_inertia=values)
        np.testing.assert_allclose(station.reflected_inertia, values)
        station.Finalize()
        for plant, arm in [
            (station.plant, station.arm),
            (station.controller_plant, station.controller_arm),
        ]:
            self.assertEqual(
                reflected_inertias(plant, arm),
                {f"joint{i + 1}": value for i, value in enumerate(values)},
            )

    def test_mass_matrix_includes_it(self):
        """Test that the inertia lands on the diagonal of the mass matrix."""
        mass_matrices = []
        for inertia in [0.0, 0.25]:
            station = UF850Station(meshcat_port_number=None, reflected_inertia=inertia)
            station.Finalize()
            plant = station.controller_plant
            mass_matrices.append(plant.CalcMassMatrix(plant.CreateDefaultContext()))
        np.testing.assert_allclose(
            mass_matrices[1] - mass_matrices[0], 0.25 * np.eye(6), atol=1e-12
        )

    def test_rejects_bad_values(self):
        """Test the errors for wrong counts, and negative or non-finite values."""
        for bad in [[0.1, 0.1], 7 * [0.1], [], -0.1, np.nan, np.inf]:
            with self.subTest(reflected_inertia=bad):
                with self.assertRaisesRegex(ValueError, "reflected_inertia"):
                    UF850Station(meshcat_port_number=None, reflected_inertia=bad)

    def test_rejects_an_arm_without_actuators(self):
        """Test that the inertia is never dropped without an error."""
        plant = MultibodyPlant(1e-3)
        arm = plant.AddModelInstance("no_motors")
        with self.assertRaisesRegex(ValueError, "no_motors.*no actuators"):
            set_reflected_inertia(plant, arm, 0.1)


if __name__ == "__main__":
    unittest.main()
