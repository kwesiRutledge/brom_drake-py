"""
PortWatcherOptions.py
Description:

    This class defines the options used when making a PortWatcher object.
"""

from enum import Enum, IntEnum
from typing import NamedTuple

# Internal Imports
from brom_drake.directories import (
    DEFAULT_PLOT_DIR,
    DEFAULT_RAW_DATA_DIR,
    DEFAULT_WATCHER_DIR,
)
from brom_drake.watchers.port_watcher.file_naming_convention import (
    PathOrganizationConvention,
)
from .port_figure_arrangement import PortFigureArrangement


class FigureNamingConvention(IntEnum):
    """
    **Description**

    This enum is used to define the naming convention for the figures.

    With one figure per dimension, the figure for dimension 0 of the port
    ``state`` on the system ``plant`` is saved in the ``plots`` directory as:

    - ``kFlat``: ``system_plant_port_state_dim0.png``
    - ``kHierarchical``: ``system_plant/port_state/dim0.png``

    With one figure per port, the ``dim0`` part is omitted.
    """

    kFlat = 0  # e.g. "plant_generalized_output_dim_0.png"
    kHierarchical = 1  # e.g. "system_plant/port_generalized_output/dim_0.png"


class PortWatcherPlottingOptions(NamedTuple):
    """
    **Description**

    Options for the figures that a
    :py:class:`~brom_drake.watchers.port_watcher.port_watcher.PortWatcher`
    saves in its ``plots`` directory.

    :param plot_arrangement: ``OnePlotPerPort`` (default) saves one figure with a
        subplot for each dimension. ``OnePlotPerDim`` saves a separate figure for
        each dimension, but only for vector-valued ports: no figure is saved for
        abstract-valued ports (for example, ``RigidTransform`` or ``bool``).
    :type plot_arrangement: PortFigureArrangement
    :param plot_dpi: Resolution of the saved figures, in dots per inch.
    :type plot_dpi: int
    :param save_to_file: If False, no figures are saved, and calling
        ``PortWatcher.save_all_figures`` raises an ``AssertionError``.
    :type save_to_file: bool
    :param file_format: File extension of the figures, without the dot. It must be
        a format that Matplotlib can save, such as ``"png"`` or ``"pdf"``.
    :type file_format: str
    :param figure_naming_convention: How figure files are named. See
        :py:class:`~brom_drake.watchers.port_watcher.port_watcher_options.FigureNamingConvention`.
    :type figure_naming_convention: FigureNamingConvention
    """

    plot_arrangement: PortFigureArrangement = PortFigureArrangement.OnePlotPerPort
    plot_dpi: int = 300
    save_to_file: bool = True
    file_format: str = "png"
    figure_naming_convention: FigureNamingConvention = FigureNamingConvention.kFlat


class PortWatcherRawDataOptions(NamedTuple):
    """
    **Description**

    Options for the raw signal data (values and sample times) that a
    :py:class:`~brom_drake.watchers.port_watcher.port_watcher.PortWatcher`
    saves in its ``raw_data`` directory.

    :param save_to_file: If False, a
        :py:class:`~brom_drake.watchers.diagram_watcher.diagram_watcher.DiagramWatcher`
        skips saving raw data. A direct call to ``PortWatcher.save_raw_data``
        writes the files regardless of this value.
    :type save_to_file: bool
    :param file_format: Extension used in the file names. It does not change the
        file contents, which are always written with ``numpy.save``. Any value
        other than ``"npy"`` gets ``.npy`` appended (for example, ``"csv"``
        produces ``*.csv.npy`` files, not CSV).
    :type file_format: str
    :param file_organization_convention: ``kHierarchical`` (default) nests files
        in a directory per system and port. ``kFlat`` puts them all directly in
        ``raw_data``. This is independent of the figure naming convention.
    :type file_organization_convention: PathOrganizationConvention
    """

    save_to_file: bool = True
    file_format: str = "npy"
    file_organization_convention: PathOrganizationConvention = (
        PathOrganizationConvention.kHierarchical
    )


class PortWatcherOptions(NamedTuple):
    """
    **Description**

    The options of a single
    :py:class:`~brom_drake.watchers.port_watcher.port_watcher.PortWatcher`.

    When using a
    :py:class:`~brom_drake.watchers.diagram_watcher.diagram_watcher.DiagramWatcher`,
    set the ``plotting_options`` and ``raw_data_options`` of its
    :py:class:`~brom_drake.watchers.diagram_watcher.diagram_watcher_options.DiagramWatcherOptions`
    instead; they are passed to every ``PortWatcher`` that it creates.

    :param plotting: Options for the saved figures.
    :type plotting: PortWatcherPlottingOptions
    :param raw_data: Options for the saved raw data.
    :type raw_data: PortWatcherRawDataOptions
    """

    plotting: PortWatcherPlottingOptions = PortWatcherPlottingOptions()
    raw_data: PortWatcherRawDataOptions = PortWatcherRawDataOptions()
