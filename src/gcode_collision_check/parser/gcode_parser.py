"""Generic RS-274 (Fanuc-style) G-code parser: text -> list[GCodeSegment].

MVP limitations:
- Arc centers are resolved from I/J/K words only (no R-format arcs).
- G28 (home) is treated as a plain rapid to the given coordinates -- there is
  no modeling of a separate machine-home position.
- Canned cycles always retract to the R-plane after the cycle (G99-style),
  regardless of G98/G99.

Siemens drilling cycles (CYCLE81/82/83, one-shot or modal via ``MCALL``) are
supported as plain drill motions: rapid to RFP+SDIS, feed to DP, rapid back
to RTP. CYCLE83's pecks are not modeled -- they stay inside the same bore.
"""

from __future__ import annotations

import re
from dataclasses import dataclass

from gcode_collision_check.parser.arc_linearizer import GCodeSegment, expand_canned_cycle
from gcode_collision_check.parser.modal_state import MM_PER_INCH, GCodeWord, ModalState, Vector3
from gcode_collision_check.types import StockBox

_WORD_RE = re.compile(r"([A-Za-z])\s*(-?\d+\.\d+|-?\.\d+|-?\d+)")

_LINEAR_CODES = {0, 1}
_ARC_CODES = {2, 3}
_CANNED_CYCLE_CODES = {73, 81, 82, 83, 84, 85, 86, 87, 88, 89}
_MOTION_CODES = _LINEAR_CODES | _ARC_CODES | _CANNED_CYCLE_CODES | {28}

_SIEMENS_CALL_RE = re.compile(r"(\bMCALL\s+)?\b(CYCLE\d+)\s*\(([^)]*)\)", re.IGNORECASE)
_MCALL_RE = re.compile(r"\bMCALL\b", re.IGNORECASE)
_WORKPIECE_RE = re.compile(r"\bWORKPIECE\s*\(([^)]*)\)", re.IGNORECASE)
_SIEMENS_DRILL_CYCLES = {"CYCLE81", "CYCLE82", "CYCLE83"}
_SIEMENS_NON_MOTION_CYCLES = {"CYCLE832"}  # high-speed settings, no tool motion

_ARC_OFFSET_LETTERS = {
    "G17": (("I", "x"), ("J", "y")),
    "G18": (("I", "x"), ("K", "z")),
    "G19": (("J", "y"), ("K", "z")),
}


def strip_comment(line: str) -> str:
    line = re.sub(r"\([^)]*\)", "", line)
    line = line.split(";", 1)[0]
    return line.strip()


def tokenize_line(line: str) -> list[GCodeWord]:
    text = strip_comment(line)
    if not text or text == "%":
        return []
    words = []
    for letter, value in _WORD_RE.findall(text):
        letter = letter.upper()
        if letter == "N":
            continue  # line numbers, not motion-relevant
        words.append(GCodeWord(letter, float(value)))
    return words


@dataclass
class SiemensDrillCycle:
    """Siemens CYCLE81/82/83 reduced to the Z levels that matter for collisions."""

    name: str
    retract_z: float  # RTP
    approach_z: float  # RFP + SDIS, where the feed starts
    depth_z: float  # DP (or RFP - DPR)


def parse_siemens_cycle(name: str, args: str, line_no: int) -> SiemensDrillCycle | None:
    """Parse ``CYCLE8x(RTP, RFP, SDIS, DP, DPR, ...)``; None for non-motion cycles."""
    name = name.upper()
    if name in _SIEMENS_NON_MOTION_CYCLES:
        return None
    if name not in _SIEMENS_DRILL_CYCLES:
        raise ValueError(f"line {line_no}: unsupported Siemens cycle {name}")

    params = [p.strip() for p in args.split(",")]

    def param(index: int) -> float | None:
        return float(params[index]) if index < len(params) and params[index] else None

    rtp, rfp, sdis, dp, dpr = (param(i) for i in range(5))
    if rtp is None or rfp is None:
        raise ValueError(f"line {line_no}: {name} needs RTP and RFP")
    if dp is None and dpr is None:
        raise ValueError(f"line {line_no}: {name} needs DP or DPR")
    depth = dp if dp is not None else rfp - abs(dpr)
    return SiemensDrillCycle(name, rtp, rfp + (sdis or 0.0), depth)


def parse_workpiece(text: str) -> StockBox | None:
    """Read the stock box from a Siemens ``WORKPIECE(..., "BOX", code, ZA, ZI, ZB, XA, YA, XI, YI)``.

    Returns None if the program has no BOX workpiece. ZI is taken as an
    absolute Z (which equals the incremental reading whenever ZA is 0) and the
    values are assumed to be mm.
    """
    match = _WORKPIECE_RE.search(text)
    if match is None:
        return None
    params = [p.strip().strip('"').upper() for p in match.group(1).split(",")]
    if "BOX" not in params:
        return None
    values = params[params.index("BOX") + 1:]
    try:
        _, za, zi, _, xa, ya, xi, yi = values[:8]
        za, zi, xa, ya, xi, yi = (float(v) for v in (za, zi, xa, ya, xi, yi))
    except ValueError:
        return None
    return StockBox(min(xa, xi), max(xa, xi), min(ya, yi), max(ya, yi), min(za, zi), max(za, zi))


def _find(words: list[GCodeWord], letter: str) -> float | None:
    for word in words:
        if word.letter.upper() == letter:
            return word.value
    return None


def _arc_center(start: Vector3, plane: str, words: list[GCodeWord]) -> Vector3:
    (letter_a, axis_a), (letter_b, axis_b) = _ARC_OFFSET_LETTERS[plane]
    offset_a = _find(words, letter_a)
    offset_b = _find(words, letter_b)
    center = Vector3(start.x, start.y, start.z)
    setattr(center, axis_a, getattr(start, axis_a) + (offset_a if offset_a is not None else 0.0))
    setattr(center, axis_b, getattr(start, axis_b) + (offset_b if offset_b is not None else 0.0))
    return center


def parse_program(text: str, tool_table: dict[int, float] | None = None) -> list[GCodeSegment]:
    """Parse G-code text into a flat list of motion segments.

    Canned cycles are expanded into their constituent rapid/feed moves here;
    arcs are returned as single G2/G3 segments (linearize with
    ``arc_linearizer.linearize_arc`` downstream).
    """
    state = ModalState()
    segments: list[GCodeSegment] = []
    modal_cycle: SiemensDrillCycle | None = None

    for line_no, raw_line in enumerate(text.splitlines(), start=1):
        code_text = raw_line.split(";", 1)[0]
        one_shot_cycle = None
        call = _SIEMENS_CALL_RE.search(code_text)
        if call:
            cycle = parse_siemens_cycle(call.group(2), call.group(3), line_no)
            if call.group(1):
                modal_cycle = cycle
            else:
                one_shot_cycle = cycle
            code_text = code_text[: call.start()] + code_text[call.end():]
        elif _MCALL_RE.search(code_text):
            modal_cycle = None  # bare MCALL cancels the modal call
            code_text = _MCALL_RE.sub("", code_text)

        words = tokenize_line(code_text)
        if not words and one_shot_cycle is None:
            continue

        motion_word = next(
            (w for w in words if w.letter == "G" and int(w.value) in _MOTION_CODES), None
        )
        has_axis_words = any(w.letter in ("X", "Y", "Z") for w in words)
        r_word = _find(words, "R")
        z_word = _find(words, "Z")
        q_word = _find(words, "Q")
        f_word = _find(words, "F")

        start = Vector3(state.position.x, state.position.y, state.position.z)
        plane, wcs = state.plane, state.coord_system
        state.update(words, tool_table=tool_table)
        end = Vector3(state.position.x, state.position.y, state.position.z)
        tlc_offset = state.tlc_offset
        raw_text = raw_line.strip()

        if motion_word is not None:
            code = int(motion_word.value)
        elif has_axis_words and state.motion_mode in ("G0", "G1"):
            code = int(state.motion_mode[1:])  # modal G0/G1 continues on axis-only lines
        else:
            code = None

        if code in _LINEAR_CODES or code == 28:
            motion_mode = "G1" if code == 1 else "G0"
            segments.append(
                GCodeSegment(
                    line_no, raw_text, motion_mode, start, end,
                    plane=plane, feed=f_word, wcs=wcs, tlc_offset=tlc_offset,
                )
            )
        elif code in _ARC_CODES:
            center = _arc_center(start, plane, words)
            segments.append(
                GCodeSegment(
                    line_no, raw_text, f"G{code}", start, end,
                    plane=plane, arc_center=center, feed=f_word, wcs=wcs, tlc_offset=tlc_offset,
                )
            )
        elif code in _CANNED_CYCLE_CODES:
            r_plane = r_word if r_word is not None else start.z
            z_depth = z_word if z_word is not None else start.z
            cycle_start = Vector3(end.x, end.y, start.z)
            cycle_end = Vector3(end.x, end.y, r_plane)
            cycle = GCodeSegment(
                line_no, raw_text, f"G{code}", cycle_start, cycle_end,
                plane=plane, r_plane=r_plane, z_depth=z_depth, q_peck=q_word,
                feed=f_word, wcs=wcs, tlc_offset=tlc_offset,
            )
            segments.extend(_in_context(expand_canned_cycle(cycle), wcs, tlc_offset))
            state.position.z = r_plane  # simplified retract (see module docstring)

        drill = one_shot_cycle or (modal_cycle if has_axis_words else None)
        if drill is not None:
            drill_segments = _expand_siemens_drill(drill, line_no, raw_text, state, f_word)
            segments.extend(_in_context(drill_segments, wcs, tlc_offset))

    return segments


def _in_context(segments: list[GCodeSegment], wcs: str, tlc_offset: float) -> list[GCodeSegment]:
    """Stamp the active WCS / TLC onto segments produced by cycle expansion."""
    for segment in segments:
        segment.wcs = wcs
        segment.tlc_offset = tlc_offset
    return segments


def _expand_siemens_drill(
    cycle: SiemensDrillCycle, line_no: int, raw_text: str, state: ModalState, feed: float | None
) -> list[GCodeSegment]:
    """Drill at the current XY: rapid to RFP+SDIS, feed to depth, rapid to RTP."""
    scale = MM_PER_INCH if state.units == "G20" else 1.0
    retract_z = cycle.retract_z * scale
    approach_z = cycle.approach_z * scale
    depth_z = cycle.depth_z * scale
    pos = state.position
    drill = GCodeSegment(
        line_no, raw_text, "G81", Vector3(pos.x, pos.y, pos.z), Vector3(pos.x, pos.y, approach_z),
        plane=state.plane, r_plane=approach_z, z_depth=depth_z, feed=feed,
    )
    segments = expand_canned_cycle(drill)
    if retract_z > approach_z:
        segments.append(
            GCodeSegment(
                line_no, raw_text, "G0",
                Vector3(pos.x, pos.y, approach_z), Vector3(pos.x, pos.y, retract_z),
                plane=state.plane,
            )
        )
    state.position.z = max(retract_z, approach_z)
    return segments
