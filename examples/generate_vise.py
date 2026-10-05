"""Generates a generic parametric vise STL (two jaws + base).

With no arguments it writes examples/vise.stl, whose coordinates line up with
examples/crash.nc and examples/safe.nc: X=0 (the programs' machining origin)
sits inside the jaw opening, off-center towards the right jaw -- mirroring how
a part is often clamped off-center in a real vise rather than dead in the middle.

    python examples/generate_vise.py --opening 50 --output local/vise_50.stl

Changing --opening keeps the left jaw where it is and moves the right one.
"""

import argparse
from pathlib import Path

from gcode_collision_check.vise import DEFAULT_OPENING, build_vise

OUTPUT_PATH = Path(__file__).parent / "vise.stl"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--opening", type=float, default=DEFAULT_OPENING, help="gap between the jaws, mm")
    parser.add_argument("--output", type=Path, default=OUTPUT_PATH, help="STL path to write")
    args = parser.parse_args()

    vise = build_vise(opening=args.opening)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    vise.export(args.output)
    print(f"wrote {args.output} ({len(vise.vertices)} vertices, {len(vise.faces)} faces)")
    print(f"bounds: {vise.bounds.tolist()}")


if __name__ == "__main__":
    main()
