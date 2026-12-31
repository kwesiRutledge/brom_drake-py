"""
Writes the Production Catalog pages of the docs from
``brom_drake.productions.catalog``.

The pages are generated (like the API reference), so they stay in step with
the code: adding a production to the catalog adds it to the docs. Output::

    <source_dir>/generated/production_catalog/index.rst       (the catalog)
    <source_dir>/generated/production_catalog/<Name>.rst      (one per production)
    <source_dir>/generated/production_catalog/images/...      (copied from promo/)

``generate_docs.py`` calls :func:`write_production_catalog`; it can also be
run on its own::

    python3 generate_production_catalog.py --source-dir source
"""

import shutil
from pathlib import Path
from typing import Dict, List, Optional

from brom_drake.productions.catalog import (
    ProductionInfo,
    ProductionStatus,
    ProductionTask,
    all_productions,
    describe_scenario_field,
    list_productions,
)
from brom_drake.stations.classical.arm_choice import ArmChoice

#: The repository root (docs/..).
REPO_ROOT = Path(__file__).resolve().parent.parent

#: Where the pages go, relative to the Sphinx source directory.
CATALOG_SUBDIR = Path("generated") / "production_catalog"

TASK_TITLES: Dict[ProductionTask, str] = {
    ProductionTask.kDebugging: "Debugging",
    ProductionTask.kKinematicMotionPlanning: "Kinematic motion planning",
    ProductionTask.kDynamicMotionPlanning: "Dynamic motion planning",
    ProductionTask.kGrasping: "Grasping",
    ProductionTask.kPickAndPlace: "Pick and place",
    ProductionTask.kTrajectoryTracking: "Trajectory tracking",
}

STATUS_LABELS: Dict[ProductionStatus, str] = {
    ProductionStatus.kStable: "stable",
    ProductionStatus.kExperimental: "experimental",
    ProductionStatus.kBroken: "broken",
}

# A text box above the table that hides rows not containing what is typed.
FILTER_HTML = """\
.. raw:: html

   <p>
     <label for="brom-catalog-filter">Filter the table (try <code>ur10e</code>,
     <code>grasping</code> or <code>OfflineMotionPlanner</code>):</label><br>
     <input id="brom-catalog-filter" type="search" placeholder="Type an arm, task, role or name"
            style="width: 100%; max-width: 28rem; padding: 0.3rem 0.5rem; margin-top: 0.3rem;">
   </p>
   <style>
     /* Small enough that all five columns fit in the theme's content width. */
     table.brom-production-catalog { font-size: 0.82em; }
   </style>
   <script>
   document.addEventListener("DOMContentLoaded", function () {
     var box = document.getElementById("brom-catalog-filter");
     var table = document.querySelector("table.brom-production-catalog");
     if (!box || !table) { return; }
     box.addEventListener("input", function () {
       var words = box.value.toLowerCase().split(/\\s+/).filter(Boolean);
       table.querySelectorAll("tbody tr").forEach(function (row) {
         var text = row.textContent.toLowerCase();
         var show = words.every(function (w) { return text.indexOf(w) !== -1; });
         row.style.display = show ? "" : "none";
       });
     });
   });
   </script>
"""


def _heading(text: str, char: str) -> str:
    return f"{text}\n{char * len(text)}\n"


def _cell(text: str) -> str:
    """Text that is safe inside a list-table cell (one line, no stray markup)."""
    # An em dash, not "-": a lone "-" in a list-table cell is read as a bullet.
    return " ".join(text.split()).replace("|", "\\|") or "\u2014"


def _arms(info: ProductionInfo) -> str:
    arms = [arm.value for arm in info.arms]
    if not arms and info.scenario_class is not None:
        # The arms that are not in ArmChoice, from the production's own choices
        fields = {field["name"]: field for field in info.scenario_schema()["fields"]}
        arms = fields.get("arm", {}).get("choices", [])
    return ", ".join(arms) or "\u2014"


def _roles(info: ProductionInfo) -> str:
    return ", ".join(info.role_names) or "\u2014"


def _copy_image(info: ProductionInfo, images_dir: Path) -> Optional[str]:
    """Copy the entry's image next to the pages and return its path from them."""
    if info.image is None:
        return None
    source = REPO_ROOT / info.image
    if not source.is_file():
        print(f"- Warning: image for {info.name} not found at {source}")
        return None
    destination = images_dir / source.name
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source, destination)
    return f"images/{source.name}"


def _usage_snippet(info: ProductionInfo) -> List[str]:
    """A short code block showing how the production is cast and built."""
    lines = [".. code-block:: python", ""]
    run = ["simulator.AdvanceTo(10.0)"]
    body = [f"from {info.import_path} import {info.name}", ""]
    if (
        "OfflineMotionPlanner" in info.role_names
        and info.task != ProductionTask.kPickAndPlace
    ):
        body += [
            "def my_planner(q_start, q_goal, is_colliding):",
            "    ...  # your algorithm: return a plan from q_start to q_goal",
            "",
            f"production = {info.name}(meshcat_port_number=None)",
            "diagram, diagram_context = production.easy_cast_and_build(my_planner)",
        ]
    elif info.role_parameters:
        arguments = ", ".join(f"{name}=..." for name in info.role_parameters)
        body += [
            f"production = {info.name}(meshcat_port_number=None)",
            f"# Pass your own performers ({arguments}), or none for the defaults",
            "diagram, diagram_context = production.easy_cast_and_build()",
        ]
        if hasattr(info.production_class, "simulation_duration"):
            run = [
                "simulator.Initialize()",
                "simulator.AdvanceTo(production.simulation_duration)",
            ]
    else:
        body += [
            f"production = {info.name}(...)  # see the arguments below",
            "diagram, diagram_context = production.add_cast_and_build()",
        ]
    body += [
        "",
        "from pydrake.all import Simulator",
        "simulator = Simulator(diagram, diagram_context)",
        *run,
    ]
    lines += ["   " + line if line else "" for line in body]
    return lines + [""]


def _scenario_table(info: ProductionInfo) -> List[str]:
    schema = info.scenario_schema()
    if schema is None:
        return [
            "This production does not declare a ``Scenario``, so tools such as "
            "Saphira cannot vary its initial conditions yet.",
            "",
        ]

    lines = [
        "These are the initial conditions a caller may change (see "
        ":doc:`/features/productions/scenarios`). Each is also a keyword "
        "argument of the constructor.",
        "",
        ".. list-table::",
        "   :header-rows: 1",
        "   :widths: 20 35 45",
        "",
        "   * - Field",
        "     - Type and range",
        "     - Description",
    ]
    for entry in schema["fields"]:
        lines += [
            f"   * - ``{entry['name']}``",
            f"     - {_cell(describe_scenario_field(entry))}",
            f"     - {_cell(entry.get('description', ''))}",
        ]
    lines.append("")
    for group in schema["mutually_exclusive"]:
        names = ", ".join(f"``{name}``" for name in group)
        lines.append(f"At most one of {names} may be set.")
        lines.append("")
    return lines


def _production_page(info: ProductionInfo, image: Optional[str]) -> str:
    lines = [_heading(info.name, "=")]

    if info.status != ProductionStatus.kStable:
        admonition = "warning" if info.status == ProductionStatus.kBroken else "note"
        lines += [
            f".. {admonition}::",
            "",
            f"   This production is **{STATUS_LABELS[info.status]}**. {info.notes}",
            "",
        ]

    if image is not None:
        lines += [
            f".. image:: {image}",
            f"   :alt: {info.name}",
            "   :width: 70%",
            "   :align: center",
            "",
        ]

    lines += [info.summary, ""]

    lines += [
        f":ID: ``{info.id.value}``",
        f":Task: {TASK_TITLES[info.task]}",
        f":Status: {STATUS_LABELS[info.status]}",
        f":Arms: {_arms(info)}",
        f":Hardware: {_cell(info.hardware)}",
        f":You provide: {_cell(info.user_provides)}",
        f":Roles to fill: {_roles(info)}",
        f":API reference: :py:class:`{info.production_class.__module__}.{info.name}`",
    ]
    if info.notes and info.status == ProductionStatus.kStable:
        lines.append(f":Notes: {_cell(info.notes)}")
    lines.append("")

    lines += [_heading("How to use it", "-")]
    lines += _usage_snippet(info)
    if info.docs_page is not None:
        lines += [f"For a longer walkthrough, see :doc:`/{info.docs_page}`.", ""]

    lines += [_heading("Constructor arguments", "-")]
    args = info.accepted_arguments()
    lines += [f"- ``{arg}``" for arg in args] if args else ["(none)"]
    lines.append("")

    lines += [_heading("Scenario fields", "-")]
    lines += _scenario_table(info)

    lines += [_heading("Example", "-")]
    if info.example is None:
        lines += [
            "There is no example script for this production yet.",
            "",
        ]
    else:
        lines += [
            f"From `{info.example} <{info.example_url}>`_:",
            "",
            f".. literalinclude:: /../../{info.example}",
            "   :language: python",
            "",
        ]

    if info.starter is not None:
        lines += [_heading("Starter script", "-")]
        lines += [
            "A short, headless script that runs as written with a built-in "
            "algorithm. Copy it, then replace the function it marks with your own. "
            f"Run it with ``python -m {info.starter_module}``.",
            "",
            f".. literalinclude:: /../../src/brom_drake/productions/starters/{info.starter}",
            "   :language: python",
            "",
        ]

    return "\n".join(lines)


def _catalog_table(infos: List[ProductionInfo]) -> List[str]:
    lines = [
        ".. list-table::",
        "   :header-rows: 1",
        "   :class: brom-production-catalog",
        "   :widths: auto",
        "",
        "   * - Production",
        "     - Status",
        "     - Task",
        "     - Roles to fill",
        "     - Arms",
    ]
    for info in infos:
        lines += [
            f"   * - :doc:`{info.name}`",
            f"     - {STATUS_LABELS[info.status]}",
            f"     - {TASK_TITLES[info.task]}",
            f"     - {_roles(info)}",
            f"     - {_arms(info)}",
        ]
    return lines + [""]


def _catalog_index(infos: List[ProductionInfo]) -> str:
    lines = [
        _heading("Production Catalog", "="),
        "Every production in brom_drake, with the task it tests, the arms it can "
        "use, the role you fill and how far along it is. Pick one whose task and "
        "arm match what you want to test, then open its page for a runnable "
        "snippet, its arguments and the initial conditions you can vary.",
        "",
        "The same catalog is available from the command line:",
        "",
        ".. code-block:: shell",
        "",
        "   brom productions list --task kinematic_motion_planning --arm ur10e",
        "   brom productions describe ShelfPlanning1",
        "",
        "and from Python, through :py:mod:`brom_drake.productions.catalog`:",
        "",
        ".. code-block:: python",
        "",
        "   from brom_drake.productions.catalog import list_productions",
        "",
        '   for info in list_productions(role="OfflineMotionPlanner", arm="ur10e"):',
        "       print(info.name, info.summary)",
        "",
        _heading("All productions", "-"),
        FILTER_HTML,
    ]
    lines += _catalog_table(infos)

    lines += [_heading("By task", "-")]
    for task in ProductionTask:
        matching = [i for i in infos if i.task == task]
        if not matching:
            continue
        lines += [_heading(TASK_TITLES[task], "^")]
        lines += [f"- :doc:`{i.name}`: {_cell(i.summary)}" for i in matching]
        lines.append("")

    lines += [_heading("By arm", "-")]
    for arm in ArmChoice:
        matching = list_productions(arm=arm)
        names = ", ".join(f":doc:`{i.name}`" for i in matching) or "(none yet)"
        lines += [f"- ``{arm.value}``: {names}"]
    no_arm = [i for i in infos if not i.arms]
    if no_arm:
        names = ", ".join(f":doc:`{i.name}`" for i in no_arm)
        lines += [f"- None of these (see the Hardware on each page): {names}"]
    lines.append("")

    lines += [
        ".. toctree::",
        "   :hidden:",
        "",
    ]
    lines += [f"   {info.name}" for info in infos]
    lines.append("")
    return "\n".join(lines)


def write_production_catalog(source_dir: Path) -> Path:
    """
    *Description*

    Write the catalog pages under ``<source_dir>/generated/production_catalog``,
    replacing any earlier ones.

    *Returns*

    catalog_dir: Path
        The directory the pages were written to.
    """
    catalog_dir = Path(source_dir) / CATALOG_SUBDIR
    if catalog_dir.exists():
        shutil.rmtree(catalog_dir)
    catalog_dir.mkdir(parents=True)

    infos = all_productions()
    for info in infos:
        image = _copy_image(info, catalog_dir / "images")
        (catalog_dir / f"{info.name}.rst").write_text(_production_page(info, image))

    (catalog_dir / "index.rst").write_text(_catalog_index(infos))
    print(f"- Wrote the Production Catalog ({len(infos)} productions) to {catalog_dir}")
    return catalog_dir


def main(source_dir: Path = Path("source")):
    write_production_catalog(source_dir)


if __name__ == "__main__":
    # Imported here so that the tests can import this module without typer,
    # which is only in the "dev" extra.
    import typer

    typer.run(main)
