"""The Kinova Gen3 station's motor (reflected) inertia."""

import unittest

import numpy as np

from brom_drake.stations.classical.kinova_gen3 import (
    DEFAULT_GEN3_REFLECTED_INERTIA,
    KinovaGen3Station,
    KinovaGen3Variant,
)


def reflected_inertias(plant, arm):
    # Works before the plant is finalized, on every supported Drake
    actuators = [plant.get_joint_actuator(i) for i in plant.GetJointActuatorIndices()]
    actuators = [a for a in actuators if a.model_instance() == arm]
    actuators.sort(key=lambda a: int(a.joint().index()))
    return np.array([a.default_reflected_inertia() for a in actuators])


class ReflectedInertiaTest(unittest.TestCase):
    def test_default_is_set_in_both_plants(self):
        station = KinovaGen3Station(meshcat_port_number=None)
        for plant, arm in (
            (station.plant, station.arm),
            (station.controller_plant, station.controller_arm),
        ):
            np.testing.assert_allclose(
                reflected_inertias(plant, arm),
                np.full(7, DEFAULT_GEN3_REFLECTED_INERTIA),
            )

    def test_one_value_per_joint(self):
        values = [0.2, 0.2, 0.15, 0.15, 0.05, 0.05]
        station = KinovaGen3Station(
            meshcat_port_number=None,
            variant=KinovaGen3Variant.kSixDof,
            reflected_inertia=values,
        )
        np.testing.assert_allclose(
            reflected_inertias(station.plant, station.arm), values
        )

    def test_zero_turns_it_off(self):
        station = KinovaGen3Station(meshcat_port_number=None, reflected_inertia=0.0)
        np.testing.assert_allclose(
            reflected_inertias(station.plant, station.arm), np.zeros(7)
        )

    def test_raises_the_smallest_mass_matrix_eigenvalue(self):
        def smallest_eigenvalue(reflected_inertia):
            station = KinovaGen3Station(
                meshcat_port_number=None, reflected_inertia=reflected_inertia
            )
            station.Finalize()
            plant, arm = station.controller_plant, station.controller_arm
            context = plant.CreateDefaultContext()
            plant.SetPositions(context, arm, [0.0, 0.3, 0.0, 1.2, 0.0, 0.6, 0.0])
            M = plant.CalcMassMatrix(context)  # includes the reflected inertia
            return np.linalg.eigvalsh(M).min()

        self.assertLess(smallest_eigenvalue(0.0), 1e-3)
        self.assertGreater(smallest_eigenvalue(DEFAULT_GEN3_REFLECTED_INERTIA), 0.05)

    def test_rejects_bad_values(self):
        with self.assertRaises(ValueError):
            KinovaGen3Station(meshcat_port_number=None, reflected_inertia=[0.1, 0.1])
        with self.assertRaises(ValueError):
            KinovaGen3Station(meshcat_port_number=None, reflected_inertia=-0.1)


if __name__ == "__main__":
    unittest.main()
