"""
Description:
    Finds models of objects to grasp, both in Drake's models and in other installed
    packages (e.g., brom-drake-objects).

    A package offers its objects through a Python entry point in the group
    ``brom_drake.objects``. The entry point names a function that takes no arguments and
    returns a dictionary: ::

        {
            "package_name": "my_objects",       # the name in package:// URLs
            "package_dir": "/path/to/my_objects",
            "objects": {
                "my_part": {                    # the object's ID
                    "model": "models/my_part.sdf",  # relative to package_dir
                    "name": "My part",
                    "mass_kg": 0.2,             # this and the rest are optional
                    "size_m": [0.1, 0.05, 0.05],
                    "tags": ["industrial"],
                    "grippers": ["robotiq_2f_85"],
                }
            },
        }
"""

import re
import warnings
from dataclasses import asdict, dataclass
from enum import Enum
from functools import lru_cache
from importlib.metadata import entry_points
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Tuple, Union

OBJECTS_GROUP = "brom_drake.objects"

#: Object IDs double as scenario choice IDs, so this is CHOICE_ID_PATTERN (importing it
#: from brom_drake.productions.types.base.scenario would be circular)
OBJECT_ID_PATTERN = re.compile(r"^[a-z0-9][a-z0-9_]{0,63}$")

#: Names that Drake's own PackageMap already uses
_RESERVED_PACKAGE_NAMES = ("drake", "drake_models")

_PACKAGE_NAME_PATTERN = re.compile(r"[A-Za-z0-9_.-]+")


@dataclass(frozen=True)
class ObjectInfo:
    """
    *Description*

    Describes one object that a production can use as its manipuland.

    *Attributes*

    object_id: str
        The object's ID, e.g. ``"pill_bottle"``.

    url: str
        A ``package://`` URL of the model, which productions accept as ``path_to_object``.

    name: str
        What the object is, for people.

    mass_kg: float, optional
        The object's mass.

    size_m: Tuple[float, float, float], optional
        The length, width and height (m) of the object's bounding box in its model's
        orientation.

    tags: Tuple[str, ...]
        For example, ``("industrial", "tape")``.

    grippers: Tuple[str, ...]
        The grippers (names of ``GripperType``, in lowercase) that can close around the
        object, coming from above, in its model's orientation.

    distribution: str
        The installed package that provides the object. Drake's own models are listed by
        ``"brom_drake"``.
    """

    object_id: str
    url: str
    name: str
    mass_kg: Optional[float] = None
    size_m: Optional[Tuple[float, float, float]] = None
    tags: Tuple[str, ...] = ()
    grippers: Tuple[str, ...] = ()
    distribution: str = "brom_drake"

    def to_dict(self) -> Dict[str, Any]:
        """The object's description with JSON types."""
        return {
            k: list(v) if isinstance(v, tuple) else v for k, v in asdict(self).items()
        }


# YCB objects in Drake's drake_models package, which is downloaded on first use. See
# DRAKE_YCB_OBJECT_URLS in brom_drake.productions.scenario_presets for why only these.
_DRAKE_OBJECTS: Tuple[ObjectInfo, ...] = tuple(
    ObjectInfo(
        object_id=object_id,
        url=f"package://drake_models/ycb/{file_name}",
        name=name,
        mass_kg=mass_kg,
        tags=("ycb", "food"),
        grippers=("robotiq_2f_85",),
    )
    for object_id, file_name, name, mass_kg in (
        (
            "ycb_005_tomato_soup_can",
            "005_tomato_soup_can.sdf",
            "Tomato soup can",
            0.349,
        ),
        ("ycb_009_gelatin_box", "009_gelatin_box.sdf", "Gelatin box", 0.097),
        (
            "ycb_010_potted_meat_can",
            "010_potted_meat_can.sdf",
            "Potted meat can",
            0.370,
        ),
    )
)


def _read_package(
    package: Mapping[str, Any], distribution: str
) -> Tuple[str, str, List[ObjectInfo]]:
    """Checks what an entry point returned. Raises if it does not follow the format."""
    package_name = package["package_name"]
    if not _PACKAGE_NAME_PATTERN.fullmatch(package_name):
        raise ValueError(f"package_name {package_name!r} is not a valid package name")
    if package_name in _RESERVED_PACKAGE_NAMES:
        raise ValueError(f"package_name {package_name!r} is one of Drake's own")
    package_dir = Path(package["package_dir"]).resolve()
    if not package_dir.is_dir():
        raise ValueError(f"package_dir {str(package_dir)!r} is not a folder")

    objects = []
    for object_id, entry in package["objects"].items():
        if not OBJECT_ID_PATTERN.fullmatch(object_id):
            raise ValueError(
                f"object ID {object_id!r} may only use lowercase letters, digits and "
                "underscores"
            )
        model = (package_dir / entry["model"]).resolve()
        if not model.is_relative_to(package_dir) or not model.is_file():
            raise ValueError(
                f"{object_id}'s model {entry['model']!r} is not in the package"
            )
        for field in ("tags", "grippers"):
            if isinstance(entry.get(field), str):
                # tuple("tape") would quietly become ("t", "a", "p", "e")
                raise TypeError(f"{object_id}'s {field} must be a list of strings")
        size = entry.get("size_m")
        objects.append(
            ObjectInfo(
                object_id=object_id,
                url=f"package://{package_name}/{model.relative_to(package_dir).as_posix()}",
                name=entry.get("name", object_id),
                mass_kg=entry.get("mass_kg"),
                size_m=None if size is None else tuple(size),
                tags=tuple(entry.get("tags", ())),
                grippers=tuple(entry.get("grippers", ())),
                distribution=distribution,
            )
        )
    return package_name, str(package_dir), objects


@lru_cache(maxsize=None)
def _installed_packages() -> Tuple[Tuple[str, str, Tuple[ObjectInfo, ...]], ...]:
    """
    (package name, folder, objects) of every installed object package. A package that
    cannot be read is left out with a warning, so that it cannot break brom_drake.
    """
    packages = []
    for entry_point in sorted(
        entry_points(group=OBJECTS_GROUP), key=lambda e: (e.name, e.value)
    ):
        distribution = (
            entry_point.name if entry_point.dist is None else entry_point.dist.name
        )
        try:
            name, folder, objects = _read_package(entry_point.load()(), distribution)
            if name in [package[0] for package in packages]:
                raise ValueError(f"another package already uses the name {name!r}")
        except Exception as error:
            warnings.warn(
                f"Ignoring the objects of the installed package {distribution!r}: "
                f"{type(error).__name__}: {error}",
                stacklevel=2,
            )
            continue
        packages.append((name, folder, tuple(objects)))
    return tuple(packages)


def object_package_dirs() -> Dict[str, str]:
    """
    *Description*

    The folder of each installed object package, by its name in ``package://`` URLs.
    """
    return {name: folder for name, folder, _ in _installed_packages()}


def _gripper_name(gripper: Any) -> Optional[str]:
    """``GripperType.Robotiq_2f_85`` -> ``"robotiq_2f_85"``; names are kept."""
    return gripper.name.lower() if isinstance(gripper, Enum) else gripper


def find_objects(
    tag: Optional[str] = None, gripper: Union[str, Enum, None] = None
) -> List[ObjectInfo]:
    """
    *Description*

    Lists the objects that productions can use as manipulands: some of Drake's YCB
    objects, and the objects of every installed object package
    (``pip install "brom-drake[objects]"`` installs one).

    *Parameters*

    tag: str, optional
        List only objects with this tag, e.g. ``"industrial"``.

    gripper: str or GripperType, optional
        List only objects that this gripper can close around.

    *Returns*

    objects: List[ObjectInfo]
        Sorted by ID. If two packages use the same ID, both are listed.

    *Usage*

    For example, ::

        for info in find_objects(tag="tape"):
            print(info.object_id, info.mass_kg)
    """
    gripper = _gripper_name(gripper)
    objects = list(_DRAKE_OBJECTS)
    for _, _, package_objects in _installed_packages():
        objects.extend(package_objects)
    return sorted(
        (
            info
            for info in objects
            if (tag is None or tag in info.tags)
            and (gripper is None or gripper in info.grippers)
        ),
        key=lambda info: (info.object_id, info.distribution),
    )


def find_object(object_id: str) -> ObjectInfo:
    """
    *Description*

    Finds the object called ``object_id``.

    *Parameters*

    object_id: str
        The object's ID, as listed by ``find_objects``.

    *Returns*

    info: ObjectInfo
        The object's description.
    """
    objects = find_objects()
    matches = [info for info in objects if info.object_id == object_id]
    if len(matches) > 1:
        packages = [info.distribution for info in matches]
        raise ValueError(
            f"Several installed packages provide an object called {object_id!r}: "
            f"{packages}. Uninstall all but one of them."
        )
    if not matches:
        message = (
            f"No object is called {object_id!r}. Available objects: "
            f"{[info.object_id for info in objects]}."
        )
        if not _installed_packages():
            message += ' For more objects, run: pip install "brom-drake[objects]"'
        raise ValueError(message)
    return matches[0]


def object_url(object_id: str) -> str:
    """
    *Description*

    The URL of an object's model, to pass to a production as ``path_to_object``.

    *Parameters*

    object_id: str
        The object's ID, as listed by ``find_objects``.

    *Returns*

    url: str
        For example, ``"package://drake_models/ycb/009_gelatin_box.sdf"``.

    *Usage*

    For example, ::

        production = GraspSelection1(
            path_to_object=object_url("pill_bottle"),
            gripper_choice=GripperType.Robotiq_2f_85,
            grasp_gripper_command=np.array([0.9]),
        )
    """
    return find_object(object_id).url


def object_choices(gripper: Union[str, Enum, None] = None) -> Dict[str, str]:
    """
    *Description*

    Object ID -> model URL, for a Scenario's ``ChoiceParam``. An ID that two packages use
    is left out, because it does not say which object is meant.

    *Parameters*

    gripper: str or GripperType, optional
        List only objects that this gripper can close around.
    """
    objects = find_objects(gripper=gripper)
    ids = [info.object_id for info in find_objects()]
    return {i.object_id: i.url for i in objects if ids.count(i.object_id) == 1}
