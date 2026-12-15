"""
A starter script for the ChemLab1 production (kinematic motion planning).

It builds ChemLab1 without Meshcat, plans with brom_drake's built-in
RRT-Connect planner, and plays the plan back to its end. To test your own
planner, replace ``make_planner`` below: it must return a function
``(q_start, q_goal, is_colliding) -> plan``.
"""

from pydrake.all import Simulator

from brom_drake.all import ChemLab1, RRTConnectPlanner, RRTConnectPlannerConfig


def make_planner(production: ChemLab1):
    """
    Replace this with your own planner. Return a function
    ``(q_start, q_goal, is_colliding) -> plan``; the built-in RRT-Connect
    planner below lets the first run pass before you do.
    """
    planner = RRTConnectPlanner(
        production.arm,
        production.plant,
        production.scene_graph,
        config=RRTConnectPlannerConfig(
            steering_step_size=0.1,
            prob_sample_goal=0.30,
            max_iterations=int(1e5),
            convergence_threshold=1e-3,
        ),
    )
    return planner.plan


def main():
    production = ChemLab1(meshcat_port_number=None)  # headless
    diagram, diagram_context = production.easy_cast_and_build(
        make_planner(production),
        with_watcher=True,
    )

    simulator = Simulator(diagram, diagram_context)
    simulator.Initialize()
    simulator.AdvanceTo(0.1)  # the plan is made at the start of the simulation
    planned_trajectory = production.plan_dispenser.planned_trajectory
    simulator.AdvanceTo(planned_trajectory.end_time() + 1.0)


if __name__ == "__main__":
    main()
