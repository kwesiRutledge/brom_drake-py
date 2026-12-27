"""
Description
-----------
Support for ``models_in_supporting_cast``, the list of ``(model, pose)`` pairs
that productions used to fill for their objects' initial poses. Productions now
record those with ``initial_condition_manager.add_initial_pose``.

.. deprecated:: 1.3.2
    ``models_in_supporting_cast`` is deprecated. This module only keeps it
    working until it is removed.
"""

import warnings

from pydrake.all import Context


def apply_models_in_supporting_cast(production, diagram_context: Context):
    """
    *Description*

    Moves any ``(model, pose)`` pairs left in
    ``production.models_in_supporting_cast`` into its initial condition manager
    (with a ``DeprecationWarning``) and writes them into ``diagram_context``.

    .. deprecated:: 1.3.2
        Exists only to support ``models_in_supporting_cast``. Record object
        poses with ``initial_condition_manager.add_initial_pose`` instead.
    """
    entries = getattr(production, "models_in_supporting_cast", [])
    if not entries:
        return
    warnings.warn(
        "models_in_supporting_cast is deprecated since brom_drake 1.3.2; record object poses with "
        "initial_condition_manager.add_initial_pose(model, pose) instead.",
        DeprecationWarning,
        stacklevel=3,
    )
    manager = production.initial_condition_manager
    for model, pose in entries:
        manager.add_initial_pose(model, pose)
    entries.clear()
    manager.apply_to_context(diagram_context, production.plant)
