"""
The ``brom`` command.

Find a production that fits what you want to test::

    brom productions list
    brom productions list --task kinematic_motion_planning --arm ur10e
    brom productions list --role OfflineMotionPlanner --status stable
    brom productions describe ShelfPlanning1
    brom productions describe ChemLab-Planning2 --json

Find an object for a production to grasp::

    brom objects list
    brom objects list --tag industrial

The same command runs as ``python -m brom_drake``. Add ``--json`` to any
subcommand for machine-readable output (used, for example, by Saphira).
"""

import argparse
import json
import sys
from typing import List, Optional, Sequence


def _enum_values(enum_cls) -> List[str]:
    return [member.value for member in enum_cls]


def _build_parser() -> argparse.ArgumentParser:
    # Imported here, not at module level, so that importing brom_drake.cli
    # (e.g., to read its docstring) does not load Drake.
    from brom_drake.productions.catalog import (
        ProductionStatus,
        ProductionTask,
        arm_names,
    )

    parser = argparse.ArgumentParser(
        prog="brom",
        description="Tools for brom_drake. Use 'brom productions' to find a production "
        "and 'brom objects' to find an object for it.",
    )
    commands = parser.add_subparsers(dest="command", required=True)

    productions = commands.add_parser(
        "productions",
        help="Find and describe the productions brom_drake provides.",
        description="Find and describe the productions brom_drake provides.",
    )
    actions = productions.add_subparsers(dest="action", required=True)

    list_parser = actions.add_parser(
        "list",
        help="List productions, optionally filtered by task, arm, role or status.",
        description="List productions that match every filter given.",
    )
    list_parser.add_argument(
        "--task",
        choices=_enum_values(ProductionTask),
        help="What the production tests.",
    )
    list_parser.add_argument(
        "--arm", choices=arm_names(), help="An arm the production can use."
    )
    list_parser.add_argument(
        "--role",
        help="A role you want to fill, e.g. OfflineMotionPlanner.",
    )
    list_parser.add_argument(
        "--status",
        choices=_enum_values(ProductionStatus),
        action="append",
        help="Only these statuses (repeat to allow several).",
    )
    list_parser.add_argument(
        "--hide-broken",
        action="store_true",
        help="Leave out productions whose status is 'broken'.",
    )
    list_parser.add_argument(
        "--json", action="store_true", help="Print JSON instead of a table."
    )

    describe_parser = actions.add_parser(
        "describe",
        help="Describe one production: what you provide, arguments, scenario fields, links.",
        description="Describe one production.",
    )
    describe_parser.add_argument(
        "name", help="A production's class name or ID (e.g. ShelfPlanning1)."
    )
    describe_parser.add_argument(
        "--json", action="store_true", help="Print JSON instead of text."
    )

    objects = commands.add_parser(
        "objects",
        help="Find objects for productions to grasp.",
        description="Find objects for productions to grasp.",
    )
    object_actions = objects.add_subparsers(dest="action", required=True)
    list_objects_parser = object_actions.add_parser(
        "list",
        help="List objects, optionally filtered by tag or gripper.",
        description="List objects from Drake's models and installed object packages.",
    )
    list_objects_parser.add_argument("--tag", help="Only this tag, e.g. industrial.")
    list_objects_parser.add_argument(
        "--gripper", help="Only objects this gripper can hold, e.g. robotiq_2f_85."
    )
    list_objects_parser.add_argument(
        "--json", action="store_true", help="Print JSON instead of a table."
    )
    return parser


def _format_table(rows: Sequence[Sequence[str]], headers: Sequence[str]) -> str:
    widths = [len(h) for h in headers]
    for row in rows:
        widths = [max(w, len(cell)) for w, cell in zip(widths, row)]

    def line(cells):
        return "  ".join(cell.ljust(w) for cell, w in zip(cells, widths)).rstrip()

    out = [line(headers), line(["-" * w for w in widths])]
    out += [line(row) for row in rows]
    return "\n".join(out)


def _list(args) -> int:
    from brom_drake.productions.catalog import list_productions

    infos = list_productions(
        task=args.task,
        arm=args.arm,
        role=args.role,
        status=args.status,
        include_broken=not args.hide_broken,
    )

    if args.json:
        print(
            json.dumps(
                [info.to_dict(include_scenario=False) for info in infos], indent=2
            )
        )
        return 0

    if not infos:
        print("No productions match those filters.", file=sys.stderr)
        return 1

    rows = [
        [
            info.name,
            info.task.value,
            ", ".join(info.arm_names) or "-",
            ", ".join(info.role_names) or "-",
            info.status.value,
        ]
        for info in infos
    ]
    print(_format_table(rows, ["NAME", "TASK", "ARMS", "ROLES TO FILL", "STATUS"]))
    print("\nRun 'brom productions describe NAME' for details.")
    return 0


def _describe(args) -> int:
    from brom_drake.productions.catalog import describe_production, get_production_info

    try:
        info = get_production_info(args.name)
    except KeyError as error:
        print(error.args[0], file=sys.stderr)
        return 1

    if args.json:
        print(json.dumps(info.to_dict(), indent=2))
    else:
        print(describe_production(info.production_class))
    return 0


def _list_objects(args) -> int:
    from brom_drake.utils.object_packages import find_objects

    infos = find_objects(tag=args.tag, gripper=args.gripper)
    if args.json:
        print(json.dumps([info.to_dict() for info in infos], indent=2))
        return 0
    if not infos:
        print("No objects match those filters.", file=sys.stderr)
        return 1

    rows = [
        [
            info.object_id,
            info.name,
            "-" if info.mass_kg is None else f"{info.mass_kg:g}",
            ", ".join(info.tags) or "-",
            info.distribution,
        ]
        for info in infos
    ]
    print(_format_table(rows, ["ID", "OBJECT", "MASS (KG)", "TAGS", "PACKAGE"]))
    print("\nUse one with path_to_object=object_url(ID).")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    """
    *Description*

    Run the ``brom`` command with ``argv`` (default: ``sys.argv[1:]``) and
    return its exit code.
    """
    args = _build_parser().parse_args(argv)
    if args.command == "productions":
        if args.action == "list":
            return _list(args)
        if args.action == "describe":
            return _describe(args)
    if args.command == "objects":
        return _list_objects(args)
    return 2  # argparse already rejects anything else


if __name__ == "__main__":
    sys.exit(main())
