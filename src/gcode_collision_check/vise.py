"""Parametric generic vise (two jaws + base) and auto-clamping a stock box in it.

The jaws clamp along X: the left jaw's inner face sits at ``left_jaw_inner_x``,
the right one ``opening`` mm further in +X. Jaws are centered on Y=0.
"""

from __future__ import annotations

from dataclasses import dataclass

import trimesh

from gcode_collision_check.types import StockBox

JAW_WIDTH = 70.0  # Y extent
JAW_HEIGHT = 50.0  # Z extent
JAW_THICKNESS = 15.0  # X extent
BASE_HEIGHT = 20.0
BASE_MARGIN_X = 5.0  # base sticks out past each jaw's outer face
BASE_MARGIN_Y = 5.0  # base sticks out past the jaws front and back

DEFAULT_OPENING = 60.0
DEFAULT_LEFT_JAW_INNER_X = -40.0
DEFAULT_JAW_TOP_Z = 20.0


def build_vise_parts(
    opening: float = DEFAULT_OPENING,
    left_jaw_inner_x: float = DEFAULT_LEFT_JAW_INNER_X,
    jaw_top_z: float = DEFAULT_JAW_TOP_Z,
    jaw_width: float = JAW_WIDTH,
) -> dict[str, trimesh.Trimesh]:
    """Build the vise as separately named meshes, so collisions report which part was hit."""
    if opening <= 0:
        raise ValueError(f"vise opening must be positive (got {opening})")

    right_jaw_inner_x = left_jaw_inner_x + opening
    jaw_center_z = jaw_top_z - JAW_HEIGHT / 2
    base_top_z = jaw_top_z - JAW_HEIGHT

    left_jaw = trimesh.creation.box(extents=(JAW_THICKNESS, jaw_width, JAW_HEIGHT))
    left_jaw.apply_translation([left_jaw_inner_x - JAW_THICKNESS / 2, 0, jaw_center_z])

    right_jaw = trimesh.creation.box(extents=(JAW_THICKNESS, jaw_width, JAW_HEIGHT))
    right_jaw.apply_translation([right_jaw_inner_x + JAW_THICKNESS / 2, 0, jaw_center_z])

    base_size_x = opening + 2 * (JAW_THICKNESS + BASE_MARGIN_X)
    base_size_y = jaw_width + 2 * BASE_MARGIN_Y
    base = trimesh.creation.box(extents=(base_size_x, base_size_y, BASE_HEIGHT))
    base.apply_translation(
        [(left_jaw_inner_x + right_jaw_inner_x) / 2, 0, base_top_z - BASE_HEIGHT / 2]
    )

    return {"vise_jaw_left": left_jaw, "vise_jaw_right": right_jaw, "vise_base": base}


def build_vise(**kwargs) -> trimesh.Trimesh:
    """The whole vise as one mesh (for STL export)."""
    return trimesh.util.concatenate(list(build_vise_parts(**kwargs).values()))


@dataclass
class ClampSetup:
    """A generated vise holding a stock box, plus where the program zero lands."""

    parts: dict[str, trimesh.Trimesh]
    program_origin: tuple[float, float, float]  # machine-frame position of program (0, 0, 0)
    opening: float


def auto_clamp(stock: StockBox, protrusion: float = 2.0) -> ClampSetup:
    """Clamp ``stock`` across its X size, centered, top ``protrusion`` mm above the jaws.

    The vise is built with its jaw tops at machine Z=0 and the opening centered
    on X=0, Y=0; the returned origin moves the program so the stock sits there.
    """
    opening = stock.x_max - stock.x_min
    jaw_width = max(JAW_WIDTH, stock.y_max - stock.y_min)
    parts = build_vise_parts(
        opening=opening, left_jaw_inner_x=-opening / 2, jaw_top_z=0.0, jaw_width=jaw_width
    )
    origin = (
        -opening / 2 - stock.x_min,
        -(stock.y_min + stock.y_max) / 2,
        protrusion - stock.z_max,
    )
    return ClampSetup(parts, origin, opening)
