Productions
============

Finding a Production
--------------------

The :doc:`Production Catalog </generated/production_catalog/index>` lists every
production in brom_drake with the task it tests, the arms it can use, the role
you fill and its status, and links to a page for each one. You can search the
same catalog from the command line:

.. code-block:: shell

   brom productions list --task kinematic_motion_planning --arm ur10e
   brom productions describe ShelfPlanning1

.. toctree::
   :maxdepth: 1

   /generated/production_catalog/index

Guides
------

Longer walkthroughs of a few productions:

.. toctree::
   :maxdepth: 1
   :glob:

   debug/show_me_this_model
   kinematic_motion_planning
   trajectory_tracking
   debug/show_me_this_static_grasp

Writing Productions
-------------------

.. toctree::
   :maxdepth: 1

   objects_to_grasp
   scenarios
   performers_from_other_packages
   graduating_productions

What is a Production?
---------------------

The short answer
^^^^^^^^^^^^^^^^

A Production is a partially built Drake diagram that is waiting for your code (aka the "star", or the "lead actor") to start the show.

We use the term Production to evoke the language of the theatre. You can add a cast to your production (most cast members will not need to be specified). The only cast member you need to add is **the algorithm you want to test**.

Once you add this cast member (and the supporting cast), then simulate the scene (using Drake's normal Simulator object) and enjoy the show!

The long answer
^^^^^^^^^^^^^^^

Brom's :code:`Productions` were created after noticing a frustrating part of robot simulation: In most cases, we start to use a robot simulation to test a *specific algorithm*.

For example, we might want to test a new motion planning algorithm. In order to test that algorithm, however, we are asked to build a ton of OTHER things in the simulated world, including:

- A robot model,
- A set of objects to populate the world,
- A joint controller, and
- A finite state machine to start and begin tracking the motion plan.

Then the :code:`Production` will wait for you to add your planning algorithm using the :code:`fill_role` method. From there, you can simulate the scene!

In more concrete terms, by doing the following operations you can simulate the scene:

1. Create your Production (e.g., :code:`production = ChemLab1()`)
2. Add the supporting cast (e.g., :code:`production.add_supporting_cast()`)
3. Add YOUR roles (e.g., use :code:`production.add_main_cast()` or :code:`production.fill_role()`)
4. Build the production (e.g., use :code:`diagram, diagram_context = production.build_production()`)
5. Create a Drake simulator for the production (e.g., use :code:`simulator = Simulator(diagram, diagram_context)`)
6. Use your own approach to run the simulator (one way is to use :code:`simulator.AdvanceTo(desired_end_time)`)

.. note::

   Steps 2 to 4 can be done in one call with
   :code:`add_cast_and_build()`,
   which adds the supporting cast, fills each :code:`(role, performer)` pair given in
   :code:`main_cast_members`, and then builds the production. Do not call
   :code:`add_supporting_cast()` yourself before this method, because it calls
   :code:`add_supporting_cast()` internally.
   Both :code:`build_production()` and :code:`add_cast_and_build()` return the built
   :code:`Diagram` and its :code:`Context`, and add a :code:`DiagramWatcher` by default
   (pass :code:`with_watcher=False` to skip it).

To see every production you can use, open the
:doc:`Production Catalog </generated/production_catalog/index>`. Each production
also has runnable scripts in the
`examples directory <https://github.com/kwesiRutledge/brom_drake-py/tree/main/examples/productions>`_.