"""
Description:
    Finds performers (systems that can fill a Role) that other installed packages provide.

    A package declares its performers as Python entry points, in one group per role:
    ``brom_drake.performers.<role name>``. Each entry point names a factory: a callable
    that returns a ``LeafSystem`` (or ``Diagram``) with the role's ports. For example,
    in the package's ``pyproject.toml``: ::

        [project.entry-points."brom_drake.performers.JointTrajectoryTracker"]
        armour = "my_trackers.armour:create_performer"

    The role is in the group's name, so the performers of a role can be listed without
    importing any of their code. Code runs only when a factory is loaded.
"""

from dataclasses import dataclass
from importlib.metadata import EntryPoint, entry_points
from typing import Any, Callable, List, Optional, Union

from brom_drake.productions.roles.role import Role
from brom_drake.productions.roles.role_port_assignment import PairingType

PERFORMER_GROUP_PREFIX = "brom_drake.performers."


def performer_group(role: Union[Role, str]) -> str:
    """
    *Description*

    Returns the entry point group where packages declare performers for ``role``.

    *Parameters*

    role: Role or str
        The role, or its name (e.g., ``"JointTrajectoryTracker"``).

    *Returns*

    group: str
        For example, ``"brom_drake.performers.JointTrajectoryTracker"``.
    """
    role_name = role.name if isinstance(role, Role) else role
    if (
        not isinstance(role_name, str)
        or role_name.strip() != role_name
        or not role_name
    ):
        raise ValueError(f"Expected a Role or a role name; received {role!r}.")
    return PERFORMER_GROUP_PREFIX + role_name


@dataclass(frozen=True)
class PerformerInfo:
    """
    *Description*

    Describes one performer that an installed package declares, without loading it.

    *Parameters*

    name: str
        The entry point's name, which identifies the performer within its role.

    role_name: str
        The name of the role that the performer fills.

    value: str
        Where the factory is, as ``"module:attribute"``.

    distribution: str, optional
        The name of the installed package that declares the performer.

    version: str, optional
        The version of that package.
    """

    name: str
    role_name: str
    value: str
    distribution: Optional[str] = None
    version: Optional[str] = None

    def load(self) -> Callable[..., Any]:
        """
        *Description*

        Imports the performer's module and returns its factory. This runs the
        package's code.

        *Returns*

        factory: Callable
            Calling it (with the arguments its package documents) creates the performer.
        """
        factory = EntryPoint(
            name=self.name, value=self.value, group=performer_group(self.role_name)
        ).load()
        if not callable(factory):
            raise TypeError(
                f'Performer "{self.name}" for role "{self.role_name}" points to '
                + f"{self.value}, which is not callable."
            )
        return factory


def find_performers(role: Union[Role, str]) -> List[PerformerInfo]:
    """
    *Description*

    Lists the performers that installed packages declare for ``role``, sorted by name.
    Nothing is imported.

    *Parameters*

    role: Role or str
        The role, or its name.

    *Returns*

    performers: List[PerformerInfo]
        One entry for each performer. If two packages use the same name, both are listed.
    """
    group = performer_group(role)
    role_name = group[len(PERFORMER_GROUP_PREFIX) :]

    performers = []
    for entry_point in entry_points(group=group):
        distribution = entry_point.dist
        performers.append(
            PerformerInfo(
                name=entry_point.name,
                role_name=role_name,
                value=entry_point.value,
                distribution=None if distribution is None else distribution.name,
                version=None if distribution is None else distribution.version,
            )
        )
    return sorted(performers, key=lambda p: (p.name, p.distribution or ""))


def load_performer_factory(role: Union[Role, str], name: str) -> Callable[..., Any]:
    """
    *Description*

    Loads the factory of the performer called ``name`` for ``role``.

    *Parameters*

    role: Role or str
        The role, or its name.

    name: str
        The performer's name, as listed by ``find_performers``.

    *Returns*

    factory: Callable
        Calling it creates the performer.
    """
    matches = [p for p in find_performers(role) if p.name == name]
    if len(matches) == 0:
        available = [p.name for p in find_performers(role)]
        raise ValueError(
            f'No installed package declares a performer named "{name}" for role '
            + f'"{performer_group(role)[len(PERFORMER_GROUP_PREFIX):]}". '
            + f"Available performers: {available}"
        )
    if len(matches) > 1:
        packages = [p.distribution for p in matches]
        raise ValueError(
            f'Several installed packages declare a performer named "{name}": {packages}. '
            + "Uninstall all but one of them."
        )
    return matches[0].load()


def find_missing_role_ports(role: Role, performer) -> List[str]:
    """
    *Description*

    Lists the ports that ``role`` requires but ``performer`` does not have, so that a
    performer from another package can be checked before it is added to a diagram.

    *Parameters*

    role: Role
        The role to check against.

    performer: LeafSystem or Diagram
        The system that should fill the role.

    *Returns*

    missing_ports: List[str]
        For example, ``["input port 'desired_joint_accelerations'"]``. Empty if the
        performer has every required port.
    """
    missing = []
    for assignment in role.port_assignments:
        if not assignment.is_required:
            continue
        port_name = assignment.performer_port_name
        if assignment.pairing_type == PairingType.kInput:
            if not performer.HasInputPort(port_name):
                missing.append(f"input port '{port_name}'")
        elif not performer.HasOutputPort(port_name):
            missing.append(f"output port '{port_name}'")
    return missing
