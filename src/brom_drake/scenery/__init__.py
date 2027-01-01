"""Visual-only scenery for productions' videos (no collision, no effect on planning)."""

from brom_drake.scenery.warehouse import (
    WarehouseDressing,
    add_visual_boxes,
    concrete_texture,
    concrete_texture_path,
    write_png,
)

__all__ = [
    "WarehouseDressing",
    "add_visual_boxes",
    "concrete_texture",
    "concrete_texture_path",
    "write_png",
]
