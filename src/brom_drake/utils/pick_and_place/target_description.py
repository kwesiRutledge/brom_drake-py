from dataclasses import dataclass
from pathlib import Path

from pydrake.all import ModelInstanceIndex
from pydrake.geometry.optimization import HPolyhedron

# Internal Imports
from brom_drake.utils.pick_and_place.phase import PickAndPlacePhase
from brom_drake.utils.pick_and_place.placement_region import PlacementRegion


@dataclass
class PickAndPlaceTargetDescription:
    """
    *Description*

    An object to pick up, and where it should be placed.

    *Attributes*

    file_path: Path
        The object's model file.

    placement_region: PlacementRegion
        Where the object may end up: positions for its origin, plus the faces
        and yaws it may rest in. It is the only place the goal is stored;
        ``goal_region`` reads its positions. If you only have positions, use
        ``PlacementRegion.from_positions(goal_region)``.

    model_instance_index: ModelInstanceIndex, optional
        The object's model instance, once it is added to a plant.

    _name: str, optional
        A name for the object. By default, the file name without extension.
    """

    file_path: Path
    placement_region: PlacementRegion
    model_instance_index: ModelInstanceIndex = None
    _name: str = None

    @property
    def goal_region(self) -> HPolyhedron:
        """The positions the object's origin may end at (``placement_region.positions``)."""
        return self.placement_region.positions

    @property
    def name(self) -> str:
        # If a name was provided, then provide that instead.
        if self._name is not None:
            return self._name

        # If a name was not provided, then extract a name from the file_path.
        file_name = self.file_path.name
        return file_name[: file_name.find(".")]

    def name_for_pick_and_place_phase(self, phase: PickAndPlacePhase) -> str:
        return self.name + "_" + phase.to_str()
