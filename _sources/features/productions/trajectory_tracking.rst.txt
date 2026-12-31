Trajectory Tracking
===================

.. image:: /generated/production_catalog/images/corner_tracking1.gif
    :alt: A white UFACTORY 850 arm on a table moves its wrist around a rounded rectangle marked with blue dots.
    :width: 49%

.. image:: /generated/production_catalog/images/circle_calibration1.gif
    :alt: A black Trossen WidowX AI arm on a table moves its wrist around a circle marked with blue dots.
    :width: 49%

*Both in real time, with their default settings. Test how well a tracker makes an arm follow a path.*

Two productions move an arm's wrist along a path that is known in advance, while your
tracker drives the joints:

.. list-table::
   :header-rows: 1
   :widths: 20 40 40

   * -
     - ``CornerTracking1``
     - ``CircleCalibration1``
   * - Path
     - A 30 x 20 cm rounded rectangle, once around, then a stop
     - A circle, for as many laps as you like
   * - Speed
     - 0.25 m/s, like a process such as dispensing; scale it with ``speed_scale``
     - 10 s per lap; set it with ``circle_period``
   * - Arms
     - UFACTORY 850
     - Trossen WidowX AI (default) or UFACTORY 850
   * - What makes it hard
     - Joint friction, and a payload that the tracker is not told about
       (``payload_mass``, 0 by default)
     - Joint friction on the UFACTORY 850; nothing on the WidowX AI
   * - Use it to
     - Compare trackers on a hard task: errors along the path and in time, overshoot in
       the corners, motion after the stop
     - Check that a tracker works. On the WidowX AI, which has no joint friction, also
       how fast it closes a starting error (``start_offset``)

Testing your tracker
--------------------

A tracker is a performer of the ``JointTrajectoryTracker`` role: a Drake system that turns
the measured and desired joint motion into joint torques (see
:doc:`performers_from_other_packages`). Give it to ``easy_cast_and_build``:

.. code-block:: python

    from pydrake.all import Simulator
    from brom_drake.all import CornerTracking1, InverseDynamicsTracker

    production = CornerTracking1(meshcat_port_number=None)  # headless
    tracker = InverseDynamicsTracker(production.station.controller_plant)  # yours here
    diagram, context = production.easy_cast_and_build(tracker)

    simulator = Simulator(diagram, context)
    simulator.AdvanceTo(production.simulation_duration)
    for name, value in production.metrics().items():
        print(f"{name}: {value:.3g}")

The wrist's errors are in meters, and each production's ``metrics()`` describes them:
:py:meth:`CornerTracking1.metrics
<brom_drake.productions.tracking.corner_tracking1.CornerTracking1.metrics>`,
:py:meth:`CircleCalibration1.metrics
<brom_drake.productions.tracking.circle_calibration1.CircleCalibration1.metrics>`.
The ``Execution:`` metrics are the same in every production:
:py:meth:`ExecutionMonitor.metrics <brom_drake.metrics.execution.ExecutionMonitor.metrics>`
gives their units (the joint error is in radians).

``production.station.controller_plant`` is the arm's nominal model, joint friction
included. ``payload_mass`` and ``friction_scale`` change the simulated arm, not that model.

Both productions share these arguments, so you can change the production and keep the rest
of a script:

- ``arm``: which arm, by its ID. The defaults differ, so pass ``arm="ufactory_uf850"`` to
  use the same arm in both. (``PositionCommandTracker`` needs it: its default servo is
  unstable on the WidowX AI.)
- ``path_plane``: ``"vertical"`` or ``"horizontal"``.
- ``start_configuration`` or ``start_offset``: where the arm starts, if not on the path.
- ``time_step`` and ``meshcat_port_number``.

Things to know
--------------

- **Joint friction needs Drake 1.60 or later.** Older versions ignore it, and the
  UFACTORY 850 then follows its paths much more closely.
- **The UFACTORY 850's friction and motor inertia are not measured values.** Compare
  trackers with these productions; do not read the errors as a real arm's.
- **A path that the arm cannot follow is refused** when the production is built, with a
  message that says where and what to change.

Adding a path
-------------

:py:class:`~brom_drake.productions.types.tracking.wrist_path_tracking.WristPathTrackingProduction` is the
parent class of both. It has the shared arguments, builds the scene, checks the path and
measures the wrist error; a subclass describes its path. Its documentation lists what a
subclass provides.
