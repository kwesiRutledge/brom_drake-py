"""
A starter script for the CornellTech1 production (dynamic motion planning
with a Kinova Gen3 on a robot cart).

It builds CornellTech1 without Meshcat, plans with brom_drake's built-in
bidirectional RRT-Connect planner, and tracks the plan with the arm's full
dynamics to its end. To test your own planner, replace ``make_planner``
below: it must return a function ``(q_start, q_goal, is_colliding) -> plan``.
Pass ``arm_variant=KinovaGen3Variant.kSixDof`` to CornellTech1 for the 6-DoF arm.
"""

from pydrake.all import Simulator

from brom_drake.all import (
    BidirectionalRRTConnectPlanner,
    BidirectionalRRTConnectPlannerConfig,
    CornellTech1,
)


def make_planner(production: CornellTech1):
    """
    Replace this with your own planner. Return a function
    ``(q_start, q_goal, is_colliding) -> plan``; the built-in RRT-Connect
    planner below lets the first run pass before you do.
    """
    planner = BidirectionalRRTConnectPlanner(
        production.arm,
        production.plant,
        production.scene_graph,
        config=BidirectionalRRTConnectPlannerConfig(steering_step_size=0.2),
    )
    return planner.plan


def main():
    production = CornellTech1(meshcat_port_number=None)  # headless
    diagram, diagram_context = production.easy_cast_and_build(
        make_planner(production),
        with_watcher=True,
    )

    simulator = Simulator(diagram, diagram_context)
    simulator.Initialize()
    simulator.AdvanceTo(0.05)  # the plan is made at the start of the simulation
    planned_trajectory = production.plan_dispenser.planned_trajectory
    simulator.AdvanceTo(planned_trajectory.end_time() + 1.0)


if __name__ == "__main__":
    main()
