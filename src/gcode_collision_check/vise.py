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


# Measured on examples/mira/sverak_base.stl + sverak_clamp.stl, loaded at their shared origin.
# The fixed jaw (part of the base) is on -X; the movable jaw opens towards +X.
STL_VISE_FIXED_FACE_X = -76.675  # clamping face of the fixed jaw (faces +X)
STL_VISE_JAW_FACE_X = -26.675  # clamping face of the movable jaw (faces -X)
STL_VISE_JAW_TOP_Z = 43.5  # top of both jaws
STL_VISE_DEFAULT_OPENING = STL_VISE_JAW_FACE_X - STL_VISE_FIXED_FACE_X  # 50 mm
STL_VISE_MAX_OPENING = STL_VISE_DEFAULT_OPENING + 20.0  # jaw back (-3.675) hits the base at 16.325


def clamp_stl_vise(
    base_path: str,
    jaw_path: str,
    width: float,
    default_opening: float = STL_VISE_DEFAULT_OPENING,
    max_opening: float = STL_VISE_MAX_OPENING,
) -> dict[str, trimesh.Trimesh]:
    """Load a two-part STL vise and slide the movable jaw so the gap equals ``width``.

    Both STLs share one origin and model the vise ``default_opening`` mm open;
    the movable jaw sits on the +X side of the fixed one, so opening wider moves it in +X.
    """
    if width <= 0:
        raise ValueError(f"part width must be positive (got {width})")
    if width > max_opening:
        raise ValueError(f"part width {width:g} mm exceeds the vise's maximum opening {max_opening:g} mm")
    base = trimesh.load(base_path, force="mesh")
    jaw = trimesh.load(jaw_path, force="mesh")
    jaw.apply_translation([width - default_opening, 0, 0])
    return {"vise_base": base, "vise_jaw": jaw}


def stl_vise_origin(
    stock: StockBox, width: float, protrusion: float = 2.0
) -> tuple[float, float, float]:
    """Program origin that centers ``stock`` between jaws opened to ``width``, top above the jaws."""
    gap_center_x = STL_VISE_FIXED_FACE_X + width / 2
    return (
        gap_center_x - (stock.x_min + stock.x_max) / 2,
        -(stock.y_min + stock.y_max) / 2,
        STL_VISE_JAW_TOP_Z + protrusion - stock.z_max,
    )
