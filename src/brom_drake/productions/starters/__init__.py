"""
Starter scripts: one short, headless script per production that runs as
written, for a first run (for example, a first Saphira run) before you plug
in your own algorithm.

Each starter builds its production without Meshcat, fills the production's
role with a built-in algorithm (an RRT-Connect planner, or a simple top-down
grasp), and simulates to the end. Replace the function marked
``Replace this with your own ...`` to test your algorithm instead.

The catalog names each production's starter
(:attr:`brom_drake.productions.catalog.ProductionInfo.starter`), and
:meth:`~brom_drake.productions.catalog.ProductionInfo.starter_text` returns
its text, so tools can offer it to copy. Run one with, for example::

    python -m brom_drake.productions.starters.shelf_planning1
"""
