from pathlib import Path

import pytest
from click.testing import CliRunner

from gcode_collision_check.cli import main
from gcode_collision_check.parser.gcode_parser import parse_workpiece
from gcode_collision_check.types import StockBox
from gcode_collision_check.vise import auto_clamp, build_vise, build_vise_parts

_HEADER = """\
N13 G17 G710 G90 G94
N14 WORKPIECE(,"",,"BOX",112,0,-6,,50,0,0,-70)
N15 G0 X25 Y-35 Z10
"""


def test_default_vise_matches_examples_stl():
    assert build_vise().bounds.tolist() == [[-60, -40, -50], [40, 40, 20]]


def test_vise_parts_are_named_and_opening_applied():
    parts = build_vise_parts(opening=50, left_jaw_inner_x=-25, jaw_top_z=0)
    assert set(parts) == {"vise_jaw_left", "vise_jaw_right", "vise_base"}
    assert parts["vise_jaw_left"].bounds[1][0] == pytest.approx(-25)
    assert parts["vise_jaw_right"].bounds[0][0] == pytest.approx(25)
    assert parts["vise_jaw_right"].bounds[1][2] == pytest.approx(0)


def test_parse_workpiece_box():
    stock = parse_workpiece(_HEADER)
    assert stock == StockBox(0, 50, -70, 0, -6, 0)


def test_parse_workpiece_missing_returns_none():
    assert parse_workpiece("G0 X0 Y0\n") is None
    assert parse_workpiece('WORKPIECE(,"",,"CYLINDER",112,0,-6,,50)') is None


def test_auto_clamp_centers_stock_and_sets_protrusion():
    setup = auto_clamp(StockBox(0, 50, -70, 0, -6, 0), protrusion=2)
    assert setup.opening == 50
    assert setup.program_origin == (-25, 35, 2)
    # stock corner (0, -70) lands on the left jaw face, centered in Y
    assert setup.parts["vise_jaw_left"].bounds[1][0] == pytest.approx(-25)


def _run(tmp_path, body, *extra):
    path = tmp_path / "part.mpf"
    path.write_text(_HEADER + body)
    return CliRunner().invoke(
        main,
        ["verify", str(path), "--auto-clamp", "--tool-diameter", "3", "--tool-shank-diameter", "3", *extra],
    )


def test_cli_auto_clamp_safe_inside_stock(tmp_path):
    result = _run(tmp_path, "N16 G1 Z-3 F100\nN17 G1 X40\n")
    assert result.exit_code == 0, result.output
    assert "AUTO-CLAMP" in result.output
    assert "origin -25,35,2" in result.output


def test_cli_auto_clamp_detects_jaw_collision(tmp_path):
    # past the stock's +X edge, below the jaw tops -> right jaw
    result = _run(tmp_path, "N16 G1 Z-3 F100\nN17 G1 X60\n")
    assert result.exit_code == 1
    assert "vise_jaw_right" in result.output


def test_cli_auto_clamp_rejects_origin(tmp_path):
    result = _run(tmp_path, "", "--origin", "0,0,0")
    assert result.exit_code != 0
    assert "--auto-clamp" in result.output


def test_cli_auto_clamp_without_workpiece_errors(tmp_path):
    path = tmp_path / "part.nc"
    path.write_text("G0 X0 Y0 Z10\n")
    result = CliRunner().invoke(main, ["verify", str(path), "--auto-clamp"])
    assert result.exit_code != 0
    assert "WORKPIECE" in result.output


def _write_box_stl(path, x_min, x_max):
    import trimesh

    box = trimesh.creation.box(extents=(x_max - x_min, 20, 20))
    box.apply_translation([(x_min + x_max) / 2, 0, 0])
    box.export(path)
    return str(path)


def test_stl_vise_jaw_slides_to_part_width(tmp_path):
    from gcode_collision_check.vise import clamp_stl_vise

    base = _write_box_stl(tmp_path / "base.stl", -60, -50)  # fixed jaw face at X=-50
    jaw = _write_box_stl(tmp_path / "jaw.stl", 0, 10)  # movable jaw face at X=0
    parts = clamp_stl_vise(base, jaw, width=70, default_opening=50)
    assert set(parts) == {"vise_base", "vise_jaw"}
    assert parts["vise_base"].bounds[1][0] == pytest.approx(-50)
    assert parts["vise_jaw"].bounds[0][0] == pytest.approx(20)  # gap 20 - (-50) = 70


def test_stl_vise_default_width_keeps_jaw(tmp_path):
    from gcode_collision_check.vise import clamp_stl_vise

    jaw = _write_box_stl(tmp_path / "jaw.stl", 0, 10)
    parts = clamp_stl_vise(_write_box_stl(tmp_path / "base.stl", -60, -50), jaw, width=50, default_opening=50)
    assert parts["vise_jaw"].bounds[0][0] == pytest.approx(0)


def test_stl_vise_rejects_width_over_max_opening(tmp_path):
    from gcode_collision_check.vise import clamp_stl_vise

    base = _write_box_stl(tmp_path / "base.stl", -60, -50)
    jaw = _write_box_stl(tmp_path / "jaw.stl", 0, 10)
    with pytest.raises(ValueError, match="maximum opening"):
        clamp_stl_vise(base, jaw, width=71, default_opening=50, max_opening=70)


def test_cli_vise_width_from_workpiece(tmp_path):
    base = _write_box_stl(tmp_path / "base.stl", -60, -50)
    jaw = _write_box_stl(tmp_path / "jaw.stl", 0, 10)
    nc = tmp_path / "p.mpf"
    nc.write_text(_HEADER.replace(",50,0,0,-70)", ",60,0,0,-70)") + "N16 M30\n")
    result = CliRunner().invoke(
        main, ["verify", str(nc), "--vise-base", base, "--vise-jaw", jaw, "--origin", "0,0,100"]
    )
    assert "jaw opened to part width 60 mm" in result.output


def test_cli_vise_needs_both_parts(tmp_path):
    nc = tmp_path / "p.mpf"
    nc.write_text(_HEADER + "N16 M30\n")
    base = _write_box_stl(tmp_path / "base.stl", -60, -50)
    result = CliRunner().invoke(main, ["verify", str(nc), "--vise-base", base])
    assert result.exit_code != 0
    assert "must be given together" in result.output


def test_stl_vise_origin_centers_stock_between_jaws():
    from gcode_collision_check.vise import (
        STL_VISE_FIXED_FACE_X,
        STL_VISE_JAW_TOP_Z,
        stl_vise_origin,
    )

    x, y, z = stl_vise_origin(StockBox(0, 50, -70, 0, -6, 0), width=50, protrusion=2)
    assert x == pytest.approx(STL_VISE_FIXED_FACE_X)  # stock x_min on the fixed jaw face
    assert x + 25 == pytest.approx(-51.675)  # stock center midway between -76.675 and -26.675
    assert y == pytest.approx(35)  # stock centered on Y=0
    assert z == pytest.approx(STL_VISE_JAW_TOP_Z + 2)  # stock top 2 mm above the jaws


_MIRA = Path(__file__).parent.parent / "examples" / "mira"


def _run_mira(tmp_path, body, *extra):
    path = tmp_path / "part.mpf"
    path.write_text(_HEADER + body)
    return CliRunner().invoke(
        main,
        [
            "verify", str(path), "--auto-clamp",
            "--vise-base", str(_MIRA / "sverak_base.stl"),
            "--vise-jaw", str(_MIRA / "sverak_clamp.stl"),
            "--tool-diameter", "3", "--tool-shank-diameter", "3", *extra,
        ],
    )


def test_cli_auto_clamp_stl_vise_centers_stock(tmp_path):
    result = _run_mira(tmp_path, "N16 G1 Z-3 F100\nN17 G1 X40\n")
    assert result.exit_code == 0, result.output
    assert "AUTO-CLAMP: jaw opened to part width 50 mm" in result.output
    assert "origin -76.675,35,45.5" in result.output


@pytest.mark.parametrize("x, part", [(60, "vise_jaw"), (-10, "vise_base")])
def test_cli_auto_clamp_stl_vise_detects_jaw_collision(tmp_path, x, part):
    # past the stock's X edge, below the jaw tops -> movable (+X) or fixed (-X) jaw
    result = _run_mira(tmp_path, f"N16 G1 Z-3 F100\nN17 G1 X{x}\n")
    assert result.exit_code == 1, result.output
    assert part in result.output


def test_cli_auto_clamp_stl_vise_rejects_too_wide_part(tmp_path):
    path = tmp_path / "part.mpf"
    path.write_text(_HEADER.replace(",50,0,0,-70)", ",80,0,0,-70)") + "N16 M30\n")
    result = CliRunner().invoke(
        main,
        [
            "verify", str(path), "--auto-clamp",
            "--vise-base", str(_MIRA / "sverak_base.stl"),
            "--vise-jaw", str(_MIRA / "sverak_clamp.stl"),
        ],
    )
    assert result.exit_code != 0
    assert "maximum opening" in result.output
