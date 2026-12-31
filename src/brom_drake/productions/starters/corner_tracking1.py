"""
A starter script for the CornerTracking1 production (a UFACTORY 850's wrist follows a
rounded rectangle at process speed, then holds still, driven by a joint trajectory
tracker).

It builds CornerTracking1 without Meshcat, follows the path with brom_drake's default
tracker (InverseDynamicsTracker) and prints the metrics. To test your own tracker,
replace ``make_tracker`` below: it must return a performer of the
JointTrajectoryTracker role (see brom_drake.all.kJointTrajectoryTracker).
Make the task harder with CornerTracking1's arguments (speed_scale, corner_radius,
payload_mass, friction_scale).
"""

from pydrake.all import Simulator

from brom_drake.all import (
    CORNER_TRACKING1_METRICS,
    CornerTracking1,
    InverseDynamicsTracker,
)

# Saphira reports and compares these on every pull request (see its custom metrics
# guide): how to compare each metric, and the function that returns them.
SAPHIRA_METRICS = CORNER_TRACKING1_METRICS


def saphira_metrics(production: CornerTracking1) -> dict:
    return production.metrics()


def make_tracker(production: CornerTracking1):
    """
    Replace this with your own tracker. It gets the station's controller plant (the
    arm's nominal model, without the payload); the default tracker lets the first run
    pass.
    """
    return InverseDynamicsTracker(production.station.controller_plant)


def main():
    production = CornerTracking1(meshcat_port_number=None)  # headless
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
