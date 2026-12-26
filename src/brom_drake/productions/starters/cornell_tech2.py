"""
A starter script for the CornellTech2 production (CornellTech1's workcell with an
obstacle, where an online motion planner and a joint trajectory tracker drive a
Kinova Gen3 together).

It builds CornellTech2 without Meshcat, with brom_drake's defaults for both roles
(RRT-Connect through OfflinePlannerAdapter, and InverseDynamicsTracker), simulates
until the plan is done and prints the metrics. To test your own planner or
tracker, replace ``make_planner`` or ``make_tracker`` below: they must return
performers of the OnlineMotionPlanner and JointTrajectoryTracker roles (see
brom_drake.all.kOnlineMotionPlanner and kJointTrajectoryTracker).
"""

from pydrake.all import Simulator

from brom_drake.all import CORNELL_TECH2_METRICS, CornellTech2

# Saphira reports and compares these on every pull request (see its custom metrics
# guide): how to compare each metric, and the function that returns them.
SAPHIRA_METRICS = CORNELL_TECH2_METRICS


def saphira_metrics(production: CornellTech2) -> dict:
    return production.metrics()


def make_planner(production: CornellTech2):
    """Replace this with your own online planner (None uses the default)."""
    return None


def make_tracker(production: CornellTech2):
    """Replace this with your own tracker (None uses the default)."""
    return None


def main():
    production = CornellTech2(meshcat_port_number=None)  # headless
    production.prepare_scene()  # so performers can use the finalized plants
    diagram, diagram_context = production.easy_cast_and_build(
        make_planner(production),
        make_tracker(production),
        with_watcher=True,
    )

    simulator = Simulator(diagram, diagram_context)
    simulator.Initialize()  # the default planner plans here
    simulator.AdvanceTo(production.simulation_duration)

    for name, value in production.metrics(simulator.get_context()).items():
        print(f"{name}: {value:.6g}")
    return production


if __name__ == "__main__":
    main()
