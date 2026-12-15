"""
A starter script for the ShelfPlanning1 production (kinematic motion planning).

It builds ShelfPlanning1 without Meshcat, plans with brom_drake's built-in
RRT-Connect planner, and plays the plan back to its end. To test your own
planner, replace ``make_planner`` below: it must return a function
``(q_start, q_goal, is_colliding) -> plan``.
"""

import numpy as np
from pydrake.all import RigidTransform, RollPitchYaw, Simulator

from brom_drake.all import RRTConnectPlanner, RRTConnectPlannerConfig, ShelfPlanning1


def make_planner(production: ShelfPlanning1):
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
            steering_step_size=0.01,
            prob_sample_goal=0.05,
            max_iterations=int(1e5),
            convergence_threshold=1e-3,
        ),
    )
    return planner.plan


def main():
    # A goal in front of the shelf's middle opening
    goal_pose = RigidTransform(
        RollPitchYaw(np.pi / 2.0, np.pi / 2.0, 0.0).ToQuaternion(),
        np.array([0.0, 1.0, 1.05]),
    )
    production = ShelfPlanning1(
        meshcat_port_number=None,  # headless
        goal_pose=goal_pose,
    )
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
