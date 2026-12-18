DiagramWatcher
==============

.. image:: ../_static/images/watcher/BromWatcher0.gif
    :alt: DiagramWatcher Animation
    :align: center

*Easily "watch" all of the systems in your Drake simulation using the* 
:py:class:`DiagramWatcher<brom_drake.watchers.diagram_watcher.diagram_watcher.DiagramWatcher>`
*!*

Summary
-------

The :py:class:`DiagramWatcher<brom_drake.watchers.diagram_watcher.diagram_watcher.DiagramWatcher>` is a class that can be used to easily log and plot data in a Drake simulation.

Example Usage
-------------

A full example is shown in the :code:`examples/watcher` directory of the repository, but a partial example snippet is:


.. code-block:: python

    def main():

        # Building Diagram
        time_step = 1e-3
        builder = DiagramBuilder()

        # Add your systems here...

        # Add Watcher and Build
        watcher, diagram, diagram_context = add_watcher_and_build(
            builder,
            plot_arrangement=PortFigureArrangement.OnePlotPerDim,
            figure_naming_convention=FigureNamingConvention.kHierarchical,
            file_format="svg",
        )

That's it! Whenever the program ends, the DiagramWatcher will:

- Save the raw data of the signals produced by your simulation over time in the DiagramWatcher's :code:`raw_data` directory, and
- Plot the signal data in figures, for all of the signals that the DiagramWatcher can find\*.

\*By "all of the signals that the DiagramWatcher can find", we do not mean all of the signals in your simulation. 

The DiagramWatcher will only log signals in the diagram that:

- Come from :code:`kVectorValued` output ports,
- Come from :code:`AbstractValue` output ports whose underlying type is
  + :code:`RigidTransform`,
  + :code:`bool`, or
  + :code:`list[T]` where :code:`T` is one of the above types (i.e., :code:`RigidTransform`, :code:`bool`, etc.).

To learn more about this type, read about the `PortDataType`_ and `OutputPort`_ objects in Drake's documentation.

.. _PortDataType: https://drake.mit.edu/pydrake/pydrake.systems.framework.html?highlight=vectorvalued#pydrake.systems.framework.PortDataType
.. _OutputPort: https://drake.mit.edu/pydrake/pydrake.systems.framework.html#pydrake.systems.framework.OutputPort

Easily Log Your Diagram's Signals
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

It is recommended that you use the convenience function :py:func:`~brom_drake.watchers.diagram_watcher.add_watcher.add_watcher_and_build` to add a
:py:class:`DiagramWatcher<brom_drake.watchers.diagram_watcher.diagram_watcher.DiagramWatcher>` to your diagram.

.. code-block:: python

    # Drake imports
    from pydrake.all import (
        DiagramBuilder, Simulator,
    )
    # All your other imports

    from brom_drake.all import add_watcher_and_build

    # Create a diagram builder
    builder = DiagramBuilder()

    # Add and connect your systems...

    # Add the watcher and build the diagram
    watcher, diagram, diagram_context = add_watcher_and_build(builder)

    # Set up simulation
    simulator = Simulator(diagram, diagram_context)
    simulator.set_target_realtime_rate(1.0)
    simulator.set_publish_every_time_step(False)

    # Run simulation
    simulator.Initialize()
    simulator.AdvanceTo(15.0)

What will happen whenever you use this function is that:

- The :py:class:`DiagramWatcher<brom_drake.watchers.diagram_watcher.diagram_watcher.DiagramWatcher>` will be created.
    - It will search through all systems that the :code:`DiagramBuilder` has added.
    - For each system, the watcher will add a :code:`VectorLogger` to each output port that is a :code:`kVectorValued` port.
    - The :py:class:`DiagramWatcher<brom_drake.watchers.diagram_watcher.diagram_watcher.DiagramWatcher>` will connect all loggers to all targeted ports (in the above case, we will target all available output ports).
- After the simulation is run and the script completes, the watcher will save all data traces for each port in .png files (or the format given by :code:`file_format`). These plots will be in the :code:`plots` subdirectory of the watcher directory (see :ref:`diagram-watcher-output-location`).

.. _diagram-watcher-output-location:

Where the Watcher Saves Its Output
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

By default, the watcher saves its output under :code:`./brom/watcher` (relative to the directory you run your script from).
If the :code:`BROM_DIR` environment variable is set to a non-empty value, then the default is :code:`$BROM_DIR/watcher` instead.
Passing the :code:`watcher_dir` argument replaces this parent directory.

Each DiagramWatcher creates its own new, uniquely named subdirectory inside that parent directory
(named from the current timestamp and process ID, e.g., :code:`20260101-120000-123456-4242-xxxxxxxx`).
This subdirectory is the one that contains:

- :code:`plots/`: the figures of each watched port,
- :code:`raw_data/`: the raw signal data of each watched port (saved as :code:`.npy` files by default), and
- :code:`activity_summary.log`: a log of what the DiagramWatcher did.

.. note::

   The parent directory is created if it does not exist, but it is never emptied.
   Output from earlier runs, or from other watchers sharing the same parent directory, is left in place.
   The path of the current run's directory is available from the watcher's :code:`plot_dir` and
   :code:`raw_data_dir` properties (their parent directory is the run's directory).

The plots and raw data are written when the DiagramWatcher object is destroyed (for example, when the script ends or
when you delete all references to the watcher), and only if the watcher has been given the built diagram and its context.
:py:func:`~brom_drake.watchers.diagram_watcher.add_watcher.add_watcher_and_build` does this for you; if you use
:py:func:`~brom_drake.watchers.diagram_watcher.add_watcher.add_watcher` instead, then nothing is saved unless you
build the diagram yourself and set the watcher's :code:`diagram` and :code:`diagram_context` attributes.

File Names Inside the Output Directory
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

For a watched output port named :code:`y` on a system named :code:`zoh`, a 3-dimensional vector,
the ``plots/`` and ``raw_data/`` directories contain the following files
(the plot extension follows :code:`file_format`):

.. list-table::
   :header-rows: 1

   * - Options
     - Plot files
   * - :code:`OnePlotPerPort`, :code:`kFlat` (defaults)
     - :code:`plots/system_zoh_port_y.png`
   * - :code:`OnePlotPerPort`, :code:`kHierarchical`
     - :code:`plots/system_zoh/port_y.png`
   * - :code:`OnePlotPerDim`, :code:`kFlat`
     - :code:`plots/system_zoh_port_y_dim0.png`, :code:`..._dim1.png`, :code:`..._dim2.png`
   * - :code:`OnePlotPerDim`, :code:`kHierarchical`
     - :code:`plots/system_zoh/port_y/dim0.png`, :code:`dim1.png`, :code:`dim2.png`

The raw data of a port is always saved in the hierarchical layout, even when
:code:`figure_naming_convention` is :code:`kFlat`:
:code:`raw_data/system_zoh/port_y/y_data.npy` and :code:`raw_data/system_zoh/port_y/y_times.npy`.
The times file is a 1-D array with one entry per logged sample, and the data file is a 2-D array
with one row per dimension and one column per sample (here, shape ``(3, n_samples)``).
If a port produces several logged components (such as a list of values), the component name is added
to these paths, after the port name (for example, :code:`system_zoh/port_y/<component>/...`).
Characters before the last ``/`` in a system name are dropped, and spaces become underscores.

Turning Plots or Raw Data Off
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

For more control than the keyword arguments give you, pass a
:py:class:`~brom_drake.watchers.diagram_watcher.diagram_watcher_options.DiagramWatcherOptions`
as :code:`options` to :py:func:`~brom_drake.watchers.diagram_watcher.add_watcher.add_watcher_and_build`
(or :py:func:`~brom_drake.watchers.diagram_watcher.add_watcher.add_watcher`).
When :code:`options` is given, it replaces :code:`plot_arrangement`, :code:`figure_naming_convention` and :code:`file_format`
(those arguments are only used to build a default set of options), although an explicit :code:`watcher_dir` still overrides
:code:`options.base_directory`.

.. code-block:: python

    from brom_drake.watchers.diagram_watcher import DiagramWatcherOptions
    from brom_drake.watchers.port_watcher.port_watcher_options import (
        PortWatcherPlottingOptions,
    )

    # Keep the raw data, but skip the plots
    options = DiagramWatcherOptions(
        plotting_options=PortWatcherPlottingOptions(save_to_file=False),
    )
    watcher, diagram, diagram_context = add_watcher_and_build(builder, options=options)

The fields of :py:class:`~brom_drake.watchers.diagram_watcher.diagram_watcher_options.DiagramWatcherOptions` are:

- :code:`base_directory`: the parent directory described in :ref:`diagram-watcher-output-location`.
- :code:`plotting_options`: a :code:`PortWatcherPlottingOptions` with :code:`plot_arrangement`,
  :code:`figure_naming_convention`, :code:`file_format` (default :code:`"png"`), :code:`plot_dpi` (default :code:`300`)
  and :code:`save_to_file` (default :code:`True`). With :code:`save_to_file=False`, no plots are saved,
  but the raw data still is.
- :code:`raw_data_options`: a :code:`PortWatcherRawDataOptions`. With its :code:`save_to_file` set to :code:`False`,
  the raw data is not saved.
- :code:`hide_messages`: a :code:`SuppressDiagramWatcherRules`. If its :code:`during_port_watcher_connection` is :code:`True`,
  the watcher records nothing in its log about ports to which it failed to attach a watcher.

Watching Specific Systems
^^^^^^^^^^^^^^^^^^^^^^^^^

If you only want to watch a specific system, then you can do so by passing in information to the "targets" argument:

.. code-block:: python

    watcher, _, _ = add_watcher_and_build(
        builder,
        targets=[
            ("system_name", "port_name"),
            "system_name2",
        ],
    )

The above code tells the watcher to watch the port named port_name on the system named system_name. (If you don't know your system's name in Drake, then you can usually find it by using the :code:`get_name()` method.)

A target can be a system name (all of that system's output ports are considered), or a tuple of
a system (its name, or its index in :code:`builder.GetSystems()`) and the output port(s) to watch
(a port index, a port name, or a list of indices and names).

Systems that are never watched
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Some systems are excluded from watching, whether or not you pass :code:`targets`:
:code:`SceneGraph`, :code:`VectorLogSink`, :code:`ConstantVectorSource` and :code:`RgbdSensor`
(the last so that the watcher's loggers do not force a camera render at every time step).
They are skipped when :code:`targets` is :code:`None`, and naming one of them in :code:`targets`
raises a :py:class:`~brom_drake.watchers.diagram_watcher.errors.SystemIsNotFoundInDiagramError`.
A port index that does not exist on the system raises a
:py:class:`~brom_drake.watchers.diagram_watcher.errors.PortIsNotFoundInDiagramError`.

Ports whose data type is not supported (see the list above) are skipped without an error,
so they will not have plots or raw data.