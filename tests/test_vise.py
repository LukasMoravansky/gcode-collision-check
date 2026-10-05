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
