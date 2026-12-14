Kinematic Motion Planning
=========================

.. image:: ../../_static/images/productions/motion_planning/kinematic/Chem-Lab-Demo.gif
    :alt: A robot arm moving in a simulated chemistry lab environment, avoiding obstacles while reaching for a target object.
    :width: 60%
    :align: center

Summary
-------

Brom contains several :py:class:`~brom_drake.productions.types.motion_planning.offline.kinematic.KinematicMotionPlanningProduction` Productions. 
For each of these Productions, you can provide your favorite motion planning algorithm and the scene will automatically include your algorithm into the Production and simulate how that algorithm would perform in the scenario.

Example Usage
-------------

Consider the following example: 

.. code-block:: python

    # Create the production
    production = ChemLab1()

    # Create a planner object which will be used to plan the motion
    config = RRTConnectPlannerConfig(
        steering_step_size=0.1,
        prob_sample_goal=0.30,
        max_iterations=int(1e4),
        convergence_threshold=1e-3,
    )
    planner2 = RRTConnectPlanner(
        production.arm,
        production.plant,
        production.scene_graph,
        config=config,
    )

    # To build the production, we only need to provide a planning function
    # (can come from anywhere, not just a RRTConnectPlanner object)
    diagram, diagram_context = production.easy_cast_and_build(
        planner2.plan,
        with_watcher=True,
    )

    print("Simulating...")

    # Simulate the diagram
    simulator = Simulator(diagram, diagram_context)
    simulator.set_target_realtime_rate(1.0)

    # Run simulation
    simulator.Initialize()
    simulator.AdvanceTo(0.1)
    planned_trajectory = production.plan_dispenser.planned_trajectory
    print(f"Expected end time of trajectory: {planned_trajectory.end_time()}")
    
    # return
    simulator.AdvanceTo(planned_trajectory.end_time()+1.0)

This is all that is needed to build and then run our motion planning algorithm (that is :code:`planner2.plan`)
in the scene depicted in the .gif above. For the most part, you can swap in ANY of the :code:`Production` s that are built on top of the 
:py:class:`~brom_drake.productions.types.motion_planning.offline.kinematic.KinematicMotionPlanningProduction` class in this way. 
Feel free to play around with more examples in the :code:`examples/motion_planning/offline/chem_lab1` directory to get a better sense of how they work!

How It Works
------------

In this section, we will first describe how a user should interact with the production (i.e., how you should work with each production). 
Then, we will describe what is happening internally with each production.

How should I use each KinematicMotionPlanning :code:`Production`?
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The recommended method for using the motion planning :code:`Productions` is to instantiate the Production and then insert your algorithm using the :code:`easy_cast_and_build` method.

For example:

.. code-block:: python

    production = ShelfPlanning1()

    # Define your other stuff here...

    # To build the production, we only need to provide a planning function
    diagram, diagram_context = production.easy_cast_and_build(
        plan_function,
        with_watcher=True,
    )

The kinematic, dynamic, and motion-planning-and-grasping productions also
accept :code:`collision_threshold` and :code:`collision_check_method` when
building. For example, to use the same 1 mm penetration criterion as
:code:`find_collisions`:

.. code-block:: python

    from brom_drake.utils.collision_checking import CollisionCheckMethod, find_collisions

    diagram, context = production.easy_cast_and_build(
        plan_function,
        collision_threshold=1e-3,
        collision_check_method=CollisionCheckMethod.PENETRATION,
    )
    planner = production.performers[0]
    collisions = find_collisions(
        production.scene_graph, context,
        threshold=planner.collision_threshold,
        method=planner.collision_check_method,
    )

The planner systems retain their historical default of 1 cm penetration,
whereas :code:`find_collisions` defaults to 1 mm penetration. Separately,
:code:`MotionPlanner` defaults to a 1 cm **signed-distance margin**, which
also counts nearby, non-penetrating geometries. These defaults remain different
for backwards compatibility. With penetration checking, a collision requires
overlap deeper than the threshold; signed-distance checking instead reports
pairs closer than the threshold. Matching both settings is necessary for
consistent results.

RRT planners check sampled configurations, not the entire segments between
them, so matching thresholds alone does not guarantee a collision-free path.

The :code:`plan_function` value is a function that:

- Receives as input
    - q_start: An initial joint configuration from which the plan must start,
    - q_goal: The goal joint configuration from which the robot must go, and
    - collision_checking_algorithm: The collision checking algorithm will be used as follows collision_checking_algorithm(q)=in_collision_or_not. It returns a boolean which describes whether or not a given configuration is in collision with the environment.
- Returns as output one of the following (see :code:`PrototypicalPlannerSystem.planning_result_to_array`):
    - A tuple :code:`(plan, goal_node_index)`, where :code:`plan` is a :code:`networkx.DiGraph` or numpy array and :code:`goal_node_index` is an integer. The built-in RRT planners return this form. If :code:`goal_node_index` is :code:`-1`, no path was found and a :code:`RuntimeError` is raised.
    - A :code:`networkx.DiGraph` alone. The path runs from node :code:`0` to the node with the last id in :code:`plan.nodes`.
    - A numpy array alone, which is used directly as the sequence of configurations.

When :code:`plan` is a :code:`networkx.DiGraph`, node :code:`0` must be the start configuration, and every node must store its joint configuration in the :code:`"q"` attribute. Brom extracts the shortest path from node :code:`0` to the goal node and converts it to an array of configurations.

You can make the :code:`plan_function` using any library you want. It doesn't need to be made using drake components at all, if you don't want it to be. 

Planning While the Simulation Runs
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

By default, :code:`easy_cast_and_build` plans immediately and the simulation is paused while your algorithm runs.
To model a robot whose planner takes time to respond, pass an
:py:class:`~brom_drake.motion_planning.systems.async_planner.AsyncPlanningConfig`
as :code:`async_planning`:

.. code-block:: python

    from brom_drake.motion_planning.systems.async_planner import AsyncPlanningConfig

    diagram, diagram_context = production.easy_cast_and_build(
        plan_function,
        async_planning=AsyncPlanningConfig(
            plan_start_time=1.0,
            planning_latency=0.5,
        ),
    )

With this option, the planner is an
:py:class:`~brom_drake.motion_planning.systems.async_planner.AsyncPlannerSystem`:

- At simulation time :code:`plan_start_time`, :code:`plan_function` starts on a background thread, using a private copy of the simulation context for its collision checks.
  The live simulation is never modified by the planner.
- Until the plan is released, the robot is commanded to hold its start configuration.
- At exactly :code:`plan_start_time + planning_latency` of simulation time, the plan is released, regardless of how long the planner actually took on your computer.
  If the planner has not finished by then, the simulation waits for it, so results are repeatable.
- If the planner raises an exception, a :code:`RuntimeError` is raised when the plan is released.
  You can also set :code:`max_wall_wait_s` to raise a :code:`RuntimeError` if the planner takes longer than that many real seconds.

:code:`plan_start_time` must be non-negative, :code:`planning_latency` must be positive, and :code:`drift_tolerance` must be non-negative; otherwise a :code:`ValueError` is raised.
If the robot has moved further than :code:`drift_tolerance` from its configuration at :code:`plan_start_time` when the plan is released, a warning is logged, because the plan starts from where the robot was.
See ``tests/motion_planning/systems/async_planner_test.py`` for runnable examples.
