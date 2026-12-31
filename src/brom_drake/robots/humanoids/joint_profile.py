"""
Joint profiles: one robot model, with only some of its joints free to move.

A humanoid has dozens of joints, but a demo or a test often needs only a few of
them (for example, one arm). A ``JointProfile`` names the joints that move
(``active_joints``) and the angle at which every other joint is held
(``nominal_positions``, 0 by default). ``write_profile_urdfs()`` turns the robot's
URDF into a URDF in which every other joint is ``fixed`` at its nominal angle, so
Drake sees a robot with only the profile's joints, and every tool that works on an
arm's joints (inverse kinematics, planners, controllers) works on them unchanged.

The model on disk stays the same for every profile, so moving from one arm to
the whole body is a new profile, not a new robot: the links, their names and
their poses at the nominal angles are the same in every profile's URDF.

A profile can also *detach* subtrees of the robot (``detached_links``), such as
a gripper at the end of an arm. Each detached subtree is written as a URDF of its
own, so that a station can add it as a separate model and weld it where the URDF
attached it (``ProfileModels.attachments``), as stations do with grippers.
Joints inside a detached subtree keep their type: they are not locked.

Usage::

    from brom_drake.robots.humanoids import JointProfile, write_profile_urdfs

    profile = JointProfile(
        name="right_arm",
        active_joints=("right_shoulder_pitch_joint", ...),
        nominal_positions={"left_elbow_joint": 0.3},
        detached_links=("right_dex1_base_link",),
    )
    models = write_profile_urdfs("g1.urdf", profile)
    models.body_urdf                                  # the robot without its gripper
    models.detached_urdfs["right_dex1_base_link"]     # the gripper
    models.attachments["right_dex1_base_link"]        # (parent link, X_ParentChild)
"""

import copy
import hashlib
import json
import math
import re
import warnings
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from types import MappingProxyType
from typing import Dict, List, Mapping, Optional, Sequence, Tuple, Union

import numpy as np
from pydrake.math import RigidTransform, RollPitchYaw, RotationMatrix
from pydrake.common.eigen_geometry import AngleAxis

from brom_drake.directories import get_brom_dir

# Keep Drake's extension elements (e.g., <drake:collision_filter_group>) under
# their "drake:" prefix when writing; otherwise ElementTree writes "ns0:...",
# which Drake silently ignores.
DRAKE_NAMESPACE = "http://drake.mit.edu"
ET.register_namespace("drake", DRAKE_NAMESPACE)

#: Joint types that a profile can lock. Planar and floating joints are left as
#: they are, free, whatever the profile says.
MOVABLE_JOINT_TYPES = ("revolute", "continuous", "prismatic")

#: What a profile's name may be: it names a folder and files
PROFILE_NAME_PATTERN = re.compile(r"^[A-Za-z0-9_]+$")

#: The part of the brom directory that profile URDFs are written to
PROFILE_MODELS_DIRECTORY = Path("models") / "joint_profiles"


@dataclass(frozen=True, eq=False)
class JointProfile:
    """
    *Description*

    Which joints of a robot move, and where the others are held.

    *Attributes*

    name: str
        The profile's name (e.g., ``"right_arm"``). It names the folder the
        profile's URDFs are written to, so use letters, digits and underscores.

    active_joints: Tuple[str, ...]
        The joints that stay free to move, in any order. Every other movable
        joint (revolute, continuous or prismatic) outside the detached subtrees is
        locked. The written URDF keeps the robot's own joint order, so the joints'
        positions come in that order, not in this one.

    nominal_positions: Mapping[str, float]
        The position (rad or m) at which a locked joint is held. Joints that are
        not listed are held at 0. Every value must be within the joint's limits.

    detached_links: Tuple[str, ...]
        The root links of subtrees to write as separate URDFs (e.g., a gripper's
        base link). The joint that attaches each one must be ``fixed``.

    description: str
        One sentence about what the profile is for.
    """

    name: str
    active_joints: Tuple[str, ...]
    nominal_positions: Mapping[str, float] = field(default_factory=dict)
    detached_links: Tuple[str, ...] = ()
    description: str = ""

    def __post_init__(self):
        if not isinstance(self.name, str) or not PROFILE_NAME_PATTERN.fullmatch(
            self.name
        ):
            raise ValueError(
                f"A joint profile's name names a folder, so it must be letters, "
                f'digits and underscores; received "{self.name}".'
            )
        for field_name in ("active_joints", "detached_links"):
            if isinstance(getattr(self, field_name), str):
                raise TypeError(
                    f"{field_name} must be a sequence of names, not one string "
                    f'("{getattr(self, field_name)}").'
                )
        # Store tuples and a read-only mapping, so a profile cannot change after
        # it is made and can be hashed and compared
        object.__setattr__(self, "active_joints", tuple(self.active_joints))
        object.__setattr__(self, "detached_links", tuple(self.detached_links))
        object.__setattr__(
            self,
            "nominal_positions",
            MappingProxyType(
                {
                    name: float(value)
                    for name, value in sorted(dict(self.nominal_positions).items())
                }
            ),
        )
        for joint_name, value in self.nominal_positions.items():
            if not math.isfinite(value):
                raise ValueError(
                    f'Joint profile "{self.name}" holds "{joint_name}" at {value}; '
                    "nominal positions must be finite."
                )
        if len(set(self.active_joints)) != len(self.active_joints):
            raise ValueError(
                f'Joint profile "{self.name}" lists an active joint twice: '
                f"{list(self.active_joints)}."
            )
        overlap = set(self.active_joints) & set(self.nominal_positions)
        if overlap:
            raise ValueError(
                f'Joint profile "{self.name}" gives a nominal position to active '
                f"joints {sorted(overlap)}; only locked joints are held at one."
            )

    def __reduce__(self):
        # MappingProxyType cannot be pickled or deep-copied, so rebuild the
        # profile from plain data
        return (
            JointProfile,
            (
                self.name,
                self.active_joints,
                dict(self.nominal_positions),
                self.detached_links,
                self.description,
            ),
        )

    def __hash__(self) -> int:
        return hash(
            (
                self.name,
                self.active_joints,
                tuple(self.nominal_positions.items()),
                self.detached_links,
                self.description,
            )
        )

    def __eq__(self, other) -> bool:
        if not isinstance(other, JointProfile):
            return NotImplemented
        return (
            self.as_dict() == other.as_dict() and self.description == other.description
        )

    def as_dict(self) -> dict:
        """The profile as plain data (used to name its folder of URDFs)."""
        return {
            "name": self.name,
            "active_joints": list(self.active_joints),
            "nominal_positions": dict(self.nominal_positions),
            "detached_links": list(self.detached_links),
        }


@dataclass(frozen=True)
class ProfileModels:
    """
    *Description*

    The URDFs that ``write_profile_urdfs()`` wrote for a profile.

    *Attributes*

    body_urdf: Path
        The robot, without its detached subtrees, with only the profile's active
        joints free.

    detached_urdfs: Dict[str, Path]
        Each detached subtree's URDF, keyed by its root link.

    attachments: Dict[str, Tuple[str, RigidTransform]]
        For each detached subtree (keyed by its root link): the link of the body
        it was attached to, and the pose of the subtree's root in that link.

    active_joints: Tuple[str, ...]
        The body's free joints, in depth-first order from the root link, each
        link's child joints in the order the URDF lists them. This is the order
        of their positions in Drake (a test checks it), which can differ from
        the order in which the URDF lists the joints.

    locked_joints: Dict[str, float]
        Each locked joint and the position it is held at.
    """

    body_urdf: Path
    detached_urdfs: Dict[str, Path]
    attachments: Dict[str, Tuple[str, RigidTransform]]
    active_joints: Tuple[str, ...]
    locked_joints: Dict[str, float]


def _floats(text: Optional[str], default: Sequence[float]) -> np.ndarray:
    if text is None or text.strip() == "":
        return np.array(default, dtype=float)
    return np.array([float(value) for value in text.split()], dtype=float)


def _format(values: Sequence[float]) -> str:
    return " ".join(f"{float(value):.12g}" for value in values)


def origin_transform(element: ET.Element) -> RigidTransform:
    """
    *Description*

    The pose given by an element's ``<origin xyz=... rpy=...>`` child (the
    identity if it has none).
    """
    origin = element.find("origin")
    if origin is None:
        return RigidTransform()
    xyz = _floats(origin.get("xyz"), (0.0, 0.0, 0.0))
    rpy = _floats(origin.get("rpy"), (0.0, 0.0, 0.0))
    return RigidTransform(RollPitchYaw(rpy), xyz)


def _set_origin(element: ET.Element, X: RigidTransform):
    origin = element.find("origin")
    if origin is None:
        origin = ET.SubElement(element, "origin")
    origin.set("xyz", _format(X.translation()))
    origin.set("rpy", _format(RollPitchYaw(X.rotation()).vector()))


def joint_motion(joint: ET.Element, position: float) -> RigidTransform:
    """
    *Description*

    The pose of a joint's child frame in its joint frame when the joint is at
    ``position``: a rotation about the joint's axis (revolute and continuous
    joints) or a translation along it (prismatic joints).
    """
    axis = _floats(
        joint.find("axis").get("xyz") if joint.find("axis") is not None else None,
        (1.0, 0.0, 0.0),
    )
    norm = np.linalg.norm(axis)
    if not np.isfinite(norm) or norm == 0.0:
        raise ValueError(f'Joint "{joint.get("name")}" has a zero-length axis.')
    axis = axis / norm
    if joint.get("type") == "prismatic":
        return RigidTransform(axis * position)
    return RigidTransform(RotationMatrix(AngleAxis(position, axis)))


def _limits(joint: ET.Element) -> Optional[Tuple[float, float]]:
    if joint.get("type") == "continuous":
        return None
    limit = joint.find("limit")
    if limit is None or limit.get("lower") is None or limit.get("upper") is None:
        return None
    return float(limit.get("lower")), float(limit.get("upper"))


def _subtree_links(root_link: str, joints: Sequence[ET.Element]) -> List[str]:
    """The links of the subtree rooted at ``root_link``, root first."""
    children: Dict[str, List[str]] = {}
    for joint in joints:
        children.setdefault(joint.find("parent").get("link"), []).append(
            joint.find("child").get("link")
        )
    links, frontier = [], [root_link]
    while frontier:
        link = frontier.pop(0)
        links.append(link)
        frontier.extend(children.get(link, []))
    return links


def _depth_first_joints(root_link: str, joints: Sequence[ET.Element]) -> List[str]:
    """
    The names of the joints below ``root_link``, depth first, each link's child
    joints in the order the URDF lists them (the order Drake gives their
    positions).
    """
    children: Dict[str, List[ET.Element]] = {}
    for joint in joints:
        children.setdefault(joint.find("parent").get("link"), []).append(joint)
    order: List[str] = []

    def visit(link: str):
        for joint in children.get(link, []):
            order.append(joint.get("name"))
            visit(joint.find("child").get("link"))

    visit(root_link)
    return order


def _absolute_mesh_paths(element: ET.Element, model_dir: Path):
    """
    Points every relative file path (meshes, textures) at the source model's
    folder, as ``file://`` and the absolute path. (``DrakeReadyURDFConverter``
    writes the meshes it converts next to the converted URDF only for
    ``file://`` paths; for a plain absolute path it would write them into the
    source model's folder. The path is not percent-encoded, because the
    converter reads it as it is.)
    """
    for item in element.iter():
        filename = item.get("filename")
        if filename is None or "://" in filename:
            continue
        path = Path(filename)
        if not path.is_absolute():
            item.set("filename", "file://" + (model_dir / path).resolve().as_posix())


def _named_links(element: ET.Element) -> set:
    """The links that an element (or anything inside it) names."""
    return {
        item.get(attribute)
        for item in element.iter()
        for attribute in ("link", "reference")
        if item.get(attribute)
    }


def _digest(source: Path, profile: JointProfile) -> str:
    """A short hash of a source URDF's bytes and a profile."""
    digest = hashlib.sha256()
    digest.update(source.read_bytes())
    digest.update(json.dumps(profile.as_dict(), sort_keys=True).encode())
    return digest.hexdigest()[:12]


def profile_output_directory(
    source_urdf: Union[str, Path], profile: JointProfile
) -> Path:
    """
    *Description*

    The folder that ``write_profile_urdfs()`` writes a profile's URDFs to, in
    the brom directory. Its name includes a hash of the source URDF and of the
    profile, so a changed model or profile gets a new folder.
    """
    source = Path(source_urdf).resolve()
    return (
        get_brom_dir()
        / PROFILE_MODELS_DIRECTORY
        / source.stem
        / f"{profile.name}_{_digest(source, profile)}"
    )


def write_profile_urdfs(
    source_urdf: Union[str, Path],
    profile: JointProfile,
    output_dir: Optional[Union[str, Path]] = None,
) -> ProfileModels:
    """
    *Description*

    Writes the URDFs of a robot under a joint profile: the body, with every
    movable joint that the profile does not list as active turned into a
    ``fixed`` joint at its nominal position, and one URDF per detached subtree.
    Mesh paths become absolute ``file://`` URIs, so the written files can live
    anywhere.

    The written body has the same links as the source (minus the detached
    subtrees), and each link has the same pose as in the source with its joints
    at the profile's nominal positions. Other elements are copied with the joints
    and links they name: a ``<transmission>`` goes with its joints (and is left
    out when they are locked), a collision filter group goes with the body unless
    it names a detached link, and everything else (e.g., ``<gazebo>``) stays with
    the body.

    *Parameters*

    source_urdf: str or Path
        The robot's URDF.

    profile: JointProfile
        The profile to apply.

    output_dir: str or Path, optional
        Where to write the URDFs. By default, a folder in the brom directory that
        is named after the source and the profile
        (see :py:func:`profile_output_directory`).

    *Returns*

    models: ProfileModels
        The written files, the detached subtrees' attachments, and the joints
        that are active and locked.

    *Raises*

    ValueError
        If the profile names a joint or link that the URDF does not have, an
        active joint that cannot move, a nominal position outside its joint's
        limits, or a detached subtree attached by a joint that is not fixed.
    """
    source = Path(source_urdf).resolve()
    model_dir = source.parent
    tree = ET.parse(source)
    robot = tree.getroot()

    joints = robot.findall("joint")
    joints_by_name = {joint.get("name"): joint for joint in joints}
    links_by_name = {link.get("name"): link for link in robot.findall("link")}

    # Detached subtrees
    detached: Dict[str, List[str]] = {}
    attachments: Dict[str, Tuple[str, RigidTransform]] = {}
    for root_link in profile.detached_links:
        if root_link not in links_by_name:
            raise ValueError(
                f'Joint profile "{profile.name}" detaches link "{root_link}", which '
                f"{source.name} does not have."
            )
        attaching = [j for j in joints if j.find("child").get("link") == root_link]
        if not attaching:
            raise ValueError(
                f'Joint profile "{profile.name}" detaches link "{root_link}", which '
                f"is the robot's root; only a subtree below the root can be detached."
            )
        if attaching[0].get("type") != "fixed":
            raise ValueError(
                f'Joint profile "{profile.name}" detaches link "{root_link}", but '
                f"the joint that attaches it is not a fixed joint."
            )
        attachments[root_link] = (
            attaching[0].find("parent").get("link"),
            origin_transform(attaching[0]),
        )
        detached[root_link] = _subtree_links(root_link, joints)

    detached_links = {link for links in detached.values() for link in links}
    body_joints = [
        joint
        for joint in joints
        if joint.find("child").get("link") not in detached_links
    ]
    body_movable = [
        joint.get("name")
        for joint in body_joints
        if joint.get("type") in MOVABLE_JOINT_TYPES
    ]

    # Check the profile against the model
    for name in profile.active_joints:
        if name not in joints_by_name:
            raise ValueError(
                f'Joint profile "{profile.name}" lists active joint "{name}", which '
                f"{source.name} does not have."
            )
        if name not in body_movable:
            raise ValueError(
                f'Joint profile "{profile.name}" lists active joint "{name}", which '
                f"is fixed or inside a detached subtree."
            )
    for name, position in profile.nominal_positions.items():
        if name not in body_movable:
            raise ValueError(
                f'Joint profile "{profile.name}" holds "{name}" at a nominal '
                f"position, but {source.name} has no movable joint of that name "
                f"outside the detached subtrees."
            )
        limits = _limits(joints_by_name[name])
        if limits is not None and not (limits[0] <= position <= limits[1]):
            raise ValueError(
                f'Joint profile "{profile.name}" holds "{name}" at {position}, '
                f"outside its limits [{limits[0]}, {limits[1]}]."
            )

    # Lock every inactive joint of the body at its nominal position
    locked: Dict[str, float] = {}
    for joint in body_joints:
        name = joint.get("name")
        if name not in body_movable or name in profile.active_joints:
            continue
        position = float(profile.nominal_positions.get(name, 0.0))
        X_ParentChild = origin_transform(joint) @ joint_motion(joint, position)
        joint.set("type", "fixed")
        for tag in ("axis", "limit", "dynamics", "mimic", "safety_controller"):
            for child in joint.findall(tag):
                joint.remove(child)
        _set_origin(joint, X_ParentChild)
        locked[name] = position

    # Write the files
    if output_dir is None:
        output_dir = profile_output_directory(source, profile)
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    # DrakeReadyURDFConverter names its output after the file, so the file names
    # carry the hash too: two variants never share a converted folder.
    digest = _digest(source, profile)

    free_joints = {
        joint.get("name") for joint in joints if joint.get("type") != "fixed"
    }
    detached_urdfs: Dict[str, Path] = {}
    detached_parts: Dict[str, ET.Element] = {}
    for root_link, links in detached.items():
        part = ET.Element("robot", {"name": root_link})
        for material in robot.findall("material"):
            part.append(material)
        for link in links:
            part.append(links_by_name[link])
        for joint in joints:
            if joint.find("child").get("link") in links[1:]:
                part.append(joint)
        detached_parts[root_link] = part

    body = ET.Element("robot", {"name": f"{robot.get('name')}_{profile.name}"})
    for material in robot.findall("material"):
        body.append(material)
    for link in robot.findall("link"):
        if link.get("name") not in detached_links:
            body.append(link)
    for joint in body_joints:
        body.append(joint)

    # Everything else (transmissions, frames, collision filter groups, simulator
    # settings) goes with the joints and links it names
    part_links = {root_link: set(links) for root_link, links in detached.items()}
    for element in robot:
        if element.tag in ("material", "link", "joint") or not isinstance(
            element.tag, str
        ):
            continue
        if element.tag == "transmission":
            joint_names = {joint.get("name") for joint in element.findall("joint")}
            if not joint_names <= free_joints:
                continue  # a transmission of a locked joint has nothing to drive
            owner = next(
                (
                    part
                    for root_link, part in detached_parts.items()
                    if joint_names & {j.get("name") for j in part.findall("joint")}
                ),
                body,
            )
            owner.append(element)
            continue

        named = _named_links(element)
        if element.tag.endswith("collision_filter_group"):
            # Each model gets the group, with only its own members
            for owner, owned in [(body, set(links_by_name) - detached_links)] + [
                (detached_parts[root], links) for root, links in part_links.items()
            ]:
                group = copy.deepcopy(element)
                for member in list(group):
                    if member.get("link") and member.get("link") not in owned:
                        group.remove(member)
                if any(member.get("link") for member in group):
                    owner.append(group)
            continue

        owners = [root for root, links in part_links.items() if named & links]
        if not owners and not named & detached_links:
            body.append(element)
        elif len(owners) == 1 and named <= part_links[owners[0]]:
            detached_parts[owners[0]].append(element)
        else:
            warnings.warn(
                f'Joint profile "{profile.name}": left out a <{element.tag}> element '
                f"that names links in more than one of the written models "
                f"({sorted(named)})."
            )

    for root_link, part in detached_parts.items():
        _absolute_mesh_paths(part, model_dir)
        path = output_dir / f"{root_link}_{digest}.urdf"
        ET.ElementTree(part).write(path, encoding="utf-8", xml_declaration=True)
        detached_urdfs[root_link] = path

    _absolute_mesh_paths(body, model_dir)
    body_path = output_dir / f"{source.stem}_{profile.name}_{digest}.urdf"
    ET.ElementTree(body).write(body_path, encoding="utf-8", xml_declaration=True)

    child_links = {joint.find("child").get("link") for joint in body_joints}
    root_link = next(
        link.get("name")
        for link in robot.findall("link")
        if link.get("name") not in child_links | detached_links
    )
    return ProfileModels(
        body_urdf=body_path,
        detached_urdfs=detached_urdfs,
        attachments=attachments,
        active_joints=tuple(
            name
            for name in _depth_first_joints(root_link, body_joints)
            if name in profile.active_joints
        ),
        locked_joints=locked,
    )
