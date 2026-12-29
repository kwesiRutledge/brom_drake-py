Performers From Other Packages
==============================

A performer is any ``LeafSystem`` or ``Diagram`` with the ports that a role
asks for. Performers do not have to live in brom_drake: any installed package
can provide them, and brom_drake can list them by role.

Declaring a performer
---------------------

A package declares each performer as an entry point in the group
``brom_drake.performers.<role name>``. The entry point names a factory: a
callable that returns the performer. For example, in ``pyproject.toml``:

.. code-block:: toml

    [project.entry-points."brom_drake.performers.JointTrajectoryTracker"]
    armour = "my_trackers.armour:create_performer"

The role is part of the group's name, so the performers of a role can be listed
without importing any of their code. The package should document the arguments
its factory takes.

Finding and loading performers
------------------------------

.. code-block:: python

    from brom_drake.all import (
        find_missing_role_ports,
        find_performers,
        kJointTrajectoryTracker,
        load_performer_factory,
    )

    # List them (nothing is imported)
    for info in find_performers(kJointTrajectoryTracker):
        print(info.name, info.distribution, info.version)

    # Load one (this runs the package's code), create it, and check its ports
    factory = load_performer_factory(kJointTrajectoryTracker, "armour")
    tracker = factory(plant, arm_model)  # the arguments its package documents
    assert find_missing_role_ports(kJointTrajectoryTracker, tracker) == []

    production.fill_role(kJointTrajectoryTracker, tracker)

``load_performer_factory`` refuses a name that no installed package declares,
and a name that two installed packages declare.

.. warning::

    Loading a factory imports the package that declares it. Only load
    performers from packages you trust.

Planners and trackers together
------------------------------

A production can leave both levels of a (planner -> tracker -> robot) hierarchy
open: the ``OnlineMotionPlanner`` role reads a list of upcoming goals (the
``goal_configurations`` port, one row per goal) and sends a desired joint
trajectory, and the
``JointTrajectoryTracker`` role turns it into arm torques. brom_drake declares one
performer for each:

* ``OnlineMotionPlanner``: ``offline_planner_adapter``
  (:py:class:`~brom_drake.motion_planning.systems.OfflinePlannerAdapter`) plans once
  with any offline planning algorithm (e.g., an RRT planner's ``plan`` method),
  through each goal in order, times each leg within the joint limits (stopping at
  every goal), and plays them.
* ``JointTrajectoryTracker``: ``inverse_dynamics``
  (:py:class:`~brom_drake.control.InverseDynamicsTracker`).

:py:class:`~brom_drake.control.IdealTracker` also fills the tracker role, with no
tracking error, which is useful for testing a planner on its own.

To connect the two roles, the production adds a ``PassThrough`` named after each
``desired_joint_...`` port. The roles then connect through it in whichever order
the production fills them:

.. code-block:: python

    from pydrake.all import PassThrough

    for name in ["desired_joint_positions", "desired_joint_velocities",
                 "desired_joint_accelerations"]:
        builder.AddNamedSystem(name, PassThrough(n_joints))

    kJointTrajectoryTracker.connect_performer_ports_to(builder, tracker)
    kOnlineMotionPlanner.connect_performer_ports_to(builder, planner)

How long to simulate
--------------------

A planner that plans once knows its whole plan as soon as the simulator is
initialized; one that replans as the arm moves only knows its first plan then.
Such a planner can have an ``expected_duration(q_start, goals)`` method that says
how long (s) it expects to need. Productions that cast an online planner decide how
long to simulate with
:py:func:`~brom_drake.productions.roles.motion_planners.simulation_duration_for`:
until the last plan ends or for as long as the planner expects, whichever is later,
plus time to settle.

.. code-block:: python

    from brom_drake.productions.roles.all import simulation_duration_for

    simulator.Initialize()
    duration = simulation_duration_for(planner, q_start, goals)
    simulator.AdvanceTo(duration)

Metrics at two levels
---------------------

:py:mod:`brom_drake.metrics` reports a planner-and-tracker run at two levels, so a
failure points at the part that caused it:

* **Planning** (from the planner's ``planning_records``): plans, failed plans, solve
  time, missed deadlines, fail-safe stops, the speed at the end of each plan (every
  plan should end at rest), and the clearance along the plans.
* **Execution** (from an :py:class:`~brom_drake.metrics.ExecutionMonitor` in the
  diagram): peak joint error, peak error over the tracker's bound, peak torque over
  each actuator's effort limit, actual clearance, and time in collision.

The names and comparison rules follow Saphira's custom metrics, so a production
script can hand them straight to Saphira:

.. code-block:: python

    from brom_drake.metrics import METRIC_DEFINITIONS, two_level_metrics

    SAPHIRA_METRICS = METRIC_DEFINITIONS

    def saphira_metrics(production):
        return two_level_metrics(production.planner, production.execution_monitor)

Here ``production.planner`` and ``production.execution_monitor`` stand for wherever
the production keeps its planner and its monitor.
