"""Visual-only scenery for productions' videos (no collision, no effect on planning)."""

from brom_drake.scenery.warehouse import (
    WarehouseDressing,
    add_visual_boxes,
    concrete_texture_path,
)

__all__ = [
    "WarehouseDressing",
    "add_visual_boxes",
    "concrete_texture_path",
]
