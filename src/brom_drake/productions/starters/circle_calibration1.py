"""
A starter script for the CircleCalibration1 production (an arm's wrist follows a
circle, driven by a joint trajectory tracker).

It builds CircleCalibration1 without Meshcat, tracks the circle with brom_drake's
default tracker (InverseDynamicsTracker) and prints the metrics. To test your own
tracker, replace ``make_tracker`` below: it must return a performer of the
JointTrajectoryTracker role (see brom_drake.all.kJointTrajectoryTracker).
The arm is a Trossen WidowX AI; pass arm="ufactory_uf850" for a UFACTORY 850.
Change the circle with CircleCalibration1's arguments (circle_radius,
circle_center, circle_plane, circle_period, laps).
"""

from pydrake.all import Simulator

from brom_drake.all import (
    CIRCLE_CALIBRATION1_METRICS,
    CircleCalibration1,
    InverseDynamicsTracker,
)

# Saphira reports and compares these on every pull request (see its custom metrics
# guide): how to compare each metric, and the function that returns them.
SAPHIRA_METRICS = CIRCLE_CALIBRATION1_METRICS


def saphira_metrics(production: CircleCalibration1) -> dict:
    return production.metrics()


def make_tracker(production: CircleCalibration1):
    """
    Replace this with your own tracker. It gets the station's controller plant
    (the arm's nominal model); the default tracker lets the first run pass.
    """
    return InverseDynamicsTracker(production.station.controller_plant)


def main():
    production = CircleCalibration1(meshcat_port_number=None)  # headless
    diagram, diagram_context = production.easy_cast_and_build(
        make_tracker(production),
        with_watcher=True,
    )

    simulator = Simulator(diagram, diagram_context)
    simulator.Initialize()
    simulator.AdvanceTo(production.simulation_duration)

    for name, value in production.metrics().items():
        print(f"{name}: {value:.6g}")
    return production


if __name__ == "__main__":
    main()
