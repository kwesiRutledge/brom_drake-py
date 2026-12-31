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
``JointTrajectoryTracker`` role turns it into arm torques. brom_drake declares
performers for each:

* ``OnlineMotionPlanner``: ``offline_planner_adapter``
  (:py:class:`~brom_drake.motion_planning.systems.OfflinePlannerAdapter`) plans once
  with any offline planning algorithm (e.g., an RRT planner's ``plan`` method),
  through each goal in order, times each leg within the joint limits (stopping at
  every goal), and plays them.
* ``JointTrajectoryTracker``: ``inverse_dynamics``
  (:py:class:`~brom_drake.control.InverseDynamicsTracker`); ``position_command``
  (:py:class:`~brom_drake.control.PositionCommandTracker`), which sends joint positions
  to a simulated servo; and ``shaped_position_command``, which changes those positions
  to make up for the servo (see `Commanding positions instead of torques`_).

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

Knowing the whole trajectory in advance
---------------------------------------

The ``JointTrajectoryTracker`` role gives a performer the desired joint positions,
velocities and accelerations at the current time only. A performer that computes
something from the whole trajectory before the run can also have a
``prepare(reference)`` method. Productions that know the trajectory in advance
(``CircleCalibration1`` and ``CornerTracking1``) call it once, before they build the
diagram. ``reference.duration`` is how long the motion takes (s), and
``reference.evaluate(t)`` returns the positions, velocities and accelerations at any
time, holding the end after ``duration``. The production also scores the arm against
the reference, so a performer must not change it.

Not every production knows the trajectory in advance: in ``CornellTech2``, a planner
makes it during the run, and ``prepare`` is never called. A performer that cannot work
without it should say so when the simulation starts.

Commanding positions instead of torques
---------------------------------------

Many real robots are sent joint positions, which their own servos follow.
:py:class:`~brom_drake.control.PositionCommandTracker` is a performer that works this
way: a simulated :py:class:`~brom_drake.control.arms.JointServo` turns the commands into
torques, and trails them as real servos do. Its ``shaper`` can change the commands to
make up for that:

.. code-block:: python

    from brom_drake.all import (
        CornerTracking1, JointTrajectoryTable, PositionCommandTracker
    )

    def lead_by_the_lag(trajectory, servo):
        """Asks early for each position, by the time the servo will trail."""
        return JointTrajectoryTable(
            trajectory.times, trajectory.positions + servo.lag * trajectory.velocities
        )

    production = CornerTracking1(meshcat_port_number=None)
    plant = production.station.controller_plant
    production.easy_cast_and_build(PositionCommandTracker(plant, shaper=lead_by_the_lag))

brom_drake has one shaper to compare others with,
:py:class:`~brom_drake.control.InverseServoShaper`. It works out the torque that the
desired motion needs from the servo's model of the arm, including inertia and friction,
and commands the positions with which the servo applies it:

.. code-block:: python

    from brom_drake.all import (
        CornerTracking1, InverseServoShaper, PositionCommandTracker
    )

    production = CornerTracking1(meshcat_port_number=None)
    plant = production.station.controller_plant
    production.easy_cast_and_build(
        PositionCommandTracker(plant, shaper=InverseServoShaper())
    )

It uses no measurements, so it is only as good as the model. With the default scenario,
the model is exact and there is almost no error left. Compare shapers where the model is
wrong, too: ``payload_mass`` and ``friction_scale`` change the arm but not the model that
the tracker gets. With ``friction_scale=0``, this shaper makes up for friction that is not
there, and overshoots the corners.

``CornerTracking1`` has settings for the servo (``servo_position_gain``,
``servo_damping`` and ``servo_hold_time``), so they can be varied like any other scenario
field. It passes the ones that are set to every performer in the cast that has a
``configure_servo(position_gain, damping, hold_time)`` method (each a keyword argument,
given only if set), before it calls ``prepare``.

The commands can also come from a program that runs elsewhere, through CSV files:

.. code-block:: python

    # 1. Save the desired trajectory, sampled as often as the servo reads commands
    JointTrajectoryTable.from_reference(production.reference, 0.004).save("desired.csv")
    # 2. The other program reads desired.csv and writes commands.csv
    # 3. Replay its commands, in a new production
    production = CornerTracking1(meshcat_port_number=None)
    production.easy_cast_and_build(
        PositionCommandTracker(
            production.station.controller_plant,
            commands=JointTrajectoryTable.load("commands.csv"),
        )
    )

The files have a header row (``time_s``, ``position_1_rad``, ``position_2_rad``, ...).
Commands may also have velocities and accelerations, which the servo does not use. The
arm is scored against the desired trajectory, not against the commands.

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
