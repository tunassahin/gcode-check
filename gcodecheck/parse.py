"""Read G-code into a list of moves, the way a controller's interpreter would.

Supported: G0/G1 lines, G2/G3 arcs in the XY plane (I/J centre or R radius),
G4 dwell (P ms, P with a decimal point s, S s), G17-G19 plane selection, G20/G21
inch/mm, G90/G91 absolute and relative, G90.1/G91.1 arc centres, G92 set position,
G28 home, M82/M83 absolute/relative extrusion, F feed (mm/min or in/min, modal), E
extrusion, comments in ; and ( ) and N line numbers with *checksums. Anything else is
kept as an "unsupported" note, not an error: a check should read a file the
controller can run. The hole positions of canned cycles are visited without the
drilling strokes; lines with macro variables, expressions, probing or offset setting
are skipped.

Positions are always stored in millimetres in machine (absolute) coordinates.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field

WORD = re.compile(r"([A-Za-z])\s*([-+]?(?:\d+\.?\d*|\.\d+))")
COMMENT = re.compile(r"\([^)]*(?:\)|$)|;.*")          # whichever starts first; a ( ) may contain a ;
MESSAGE = re.compile(r"(^|[^A-Za-z])M11[78](?!\d).*", re.I)         # M117/M118: the rest is text for the display
NAMED = re.compile(r"\s*([A-Za-z_]{3,}[A-Za-z_0-9]*)")              # START_PRINT BED=60: a firmware macro, not words
IGNORED_G = {17, 21, 20, 90, 91, 92, 28, 0, 1, 2, 3, 4, 18, 19, 94, 40, 49, 80, 54, 55, 56, 57, 58, 59, 64, 61, 98, 99, 90.1, 91.1}
CYCLES = {73, 76, 81, 82, 83, 84, 85, 86, 87, 88, 89}
FEED_LIKE = {5, 5.1, 33, 34}                 # curves and spindle-synchronised cuts: taken as a straight cut
SKIPPED = {5.2, 5.3, 10, 12, 13, 29, 30, 31, 33.1, 38.2, 38.3, 38.4, 38.5, 52}      # their X/Y/Z are not a move
MILL_M = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 30, 48, 49, 60, 98, 99}       # may share a line with a move; other M codes own their words
KNOWN_M = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 30, 82, 83, 84, 104, 105, 106, 107, 109, 140, 190, 117, 220, 221, 201, 203, 204, 205, 400, 18, 17}


MAX_NUMBER = 1e7          # 10 km in mm: no machine, feed or dwell needs more, so a larger number is damage


@dataclass
class Move:
    kind: str                     # "rapid", "feed", "arc", "dwell"
    line: int
    start: tuple[float, float, float]
    end: tuple[float, float, float]
    feed: float = 0.0             # mm/min (0 = none set)
    e: float = 0.0                # extrusion during the move, mm of filament
    center: tuple[float, float] | None = None
    cw: bool = False
    dwell: float = 0.0            # seconds

    @property
    def length(self) -> float:
        if self.kind == "arc":
            return arc_length(self)
        if self.kind == "dwell":
            return 0.0
        return math.dist(self.start, self.end)


@dataclass
class Issue:
    kind: str
    line: int
    message: str


@dataclass
class Program:
    moves: list[Move] = field(default_factory=list)
    issues: list[Issue] = field(default_factory=list)
    units: set[str] = field(default_factory=set)
    lines: int = 0
    tools: set[int] = field(default_factory=set)


def sweep(m: Move) -> float:
    """Signed swept angle of an arc in radians: negative for clockwise (G2)."""
    cx, cy = m.center
    a0 = math.atan2(m.start[1] - cy, m.start[0] - cx)
    a1 = math.atan2(m.end[1] - cy, m.end[0] - cx)
    d = a1 - a0
    if m.cw:
        while d >= -1e-12:
            d -= 2 * math.pi
        if d < -2 * math.pi + 1e-12 and not _same_xy(m.start, m.end):
            d += 2 * math.pi
    else:
        while d <= 1e-12:
            d += 2 * math.pi
        if d > 2 * math.pi - 1e-12 and not _same_xy(m.start, m.end):
            d -= 2 * math.pi
    return d


def _same_xy(a, b) -> bool:
    return abs(a[0] - b[0]) < 1e-9 and abs(a[1] - b[1]) < 1e-9


def arc_length(m: Move) -> float:
    r = math.hypot(m.start[0] - m.center[0], m.start[1] - m.center[1])
    planar = abs(sweep(m)) * r
    return math.hypot(planar, m.end[2] - m.start[2])     # helix


def parse(text: str) -> Program:
    prog = Program()
    pos = [0.0, 0.0, 0.0]
    offset = [0.0, 0.0, 0.0]          # G92: machine = program + offset
    e_pos = e_off = 0.0
    scale = 1.0                        # 25.4 after G20
    absolute = True
    e_absolute = True
    centers_absolute = False           # G90.1: I and J are positions, not offsets from the start
    motion = None                      # modal G0/G1/G2/G3, or a canned cycle's number
    cycle_r = None                     # retract plane of the canned cycle, machine Z
    feed = 0.0
    plane = 17
    warned_feed = False
    unsupported: dict[str, int] = {}

    for lineno, raw in enumerate(text.splitlines(), 1):
        prog.lines = lineno
        s = MESSAGE.sub(r"\1", COMMENT.sub(" ", raw))
        if s.lstrip().startswith("$"):             # a Grbl setting or command, not G-code
            continue
        name = NAMED.match(s)
        if name:
            if not name.group(1).upper().startswith("EXCLUDE_OBJECT"):       # labels only, nothing moves
                unsupported.setdefault(name.group(1).upper(), lineno)
            continue
        if "#" in s or "[" in s:
            unsupported.setdefault("macro", lineno)
            continue
        s = s.split("*", 1)[0]                     # RepRap checksum
        words = [(L.upper(), float(v)) for L, v in WORD.findall(s)]
        if not words:
            continue
        broken = next((L for L, v in words if L != "N" and not abs(v) <= MAX_NUMBER), None)
        if broken:
            prog.issues.append(Issue("number", lineno, f"The number after {broken} is too large to be real; line skipped."))
            continue
        w: dict[str, float] = {}
        gs, ms = [], []
        for L, v in words:
            if L == "G":
                gs.append(v)
            elif L == "M":
                ms.append(int(v))
            elif L == "N":
                continue
            else:
                w[L] = v
        g_words = {round(g, 3) for g in gs}
        if ms and not gs and not set(ms) <= MILL_M:       # M201 X500 Y500: settings, not coordinates
            w = {}
        if "T" in w:
            prog.tools.add(int(w["T"]))

        for g in gs:
            gi = int(round(g)) if abs(g - round(g)) < 1e-9 else None
            if gi in (20, 21):
                scale = 25.4 if gi == 20 else 1.0
                prog.units.add("inch" if gi == 20 else "mm")
            elif gi == 90:
                absolute = True
            elif gi == 91:
                absolute = False
            elif gi in (17, 18, 19):
                plane = gi
            elif gi == 80:
                motion = None
            elif round(g, 3) in (90.1, 91.1):
                centers_absolute = round(g, 3) == 90.1
            elif round(g, 3) not in IGNORED_G:
                unsupported[f"G{g:g}"] = unsupported.get(f"G{g:g}", lineno)
        for m in ms:
            if m == 82:
                e_absolute = True
            elif m == 83:
                e_absolute = False
            elif m not in KNOWN_M:
                unsupported[f"M{m}"] = unsupported.get(f"M{m}", lineno)

        if "F" in w:
            feed = w["F"] * scale
        gis = {int(round(g)) for g in gs if abs(g - round(g)) < 1e-9}

        if 92 in gis:                              # set position, no motion
            for i, ax in enumerate("XYZ"):
                if ax in w:
                    offset[i] = pos[i] - w[ax] * scale
            if "E" in w:
                e_off = e_pos - w["E"]
            if not any(a in w for a in "XYZE"):
                offset = list(pos)
                e_off = e_pos
            continue
        if 4 in gis:
            if "P" in w:                            # P500 is ms; "P0.5" can only be seconds
                t = w["P"] if re.search(r"P\s*[-+]?\d*\.", s, re.I) else w["P"] / 1000
            else:
                t = w.get("S", 0.0)
            prog.moves.append(Move("dwell", lineno, tuple(pos), tuple(pos), dwell=max(t, 0.0)))
            continue
        if 28 in gis:                               # home: go to machine zero on the named axes
            bare = set(re.findall(r"([XYZ])(?![\s]*[-+.\d])", s.upper()))     # "G28 Z" as well as "G28 Z0"
            axes = [i for i, ax in enumerate("XYZ") if ax in w or ax in bare] or [0, 1, 2]
            end = list(pos)
            for i in axes:
                end[i] = 0.0
            prog.moves.append(Move("rapid", lineno, tuple(pos), tuple(end)))
            pos = end
            for i in axes:
                offset[i] = 0.0
            continue

        moves_named = [g for g in (0, 1, 2, 3) if g in gis]
        for g in moves_named:
            motion = g
        for g in sorted(gis & CYCLES):
            motion = g
            cycle_r = None
        if not moves_named and g_words & SKIPPED:
            continue
        if not any(a in w for a in "XYZEIJR"):
            continue
        if motion is None and not g_words & FEED_LIKE:
            if any(a in w for a in "XYZ"):
                prog.issues.append(Issue("no-motion-mode", lineno, "Coordinates without G0/G1/G2/G3 before them; ignored."))
            continue

        if motion in CYCLES:                       # over the holes at the current height (or R if that is higher)
            if "R" in w:
                cycle_r = w["R"] * scale + (offset[2] if absolute else pos[2])
            if not ("X" in w or "Y" in w):
                continue
            w.pop("Z", None)
            w.pop("E", None)
            if cycle_r is not None and pos[2] < cycle_r:
                up = [pos[0], pos[1], cycle_r]
                prog.moves.append(Move("rapid", lineno, tuple(pos), tuple(up)))
                pos = up

        end = list(pos)
        for i, ax in enumerate("XYZ"):
            if ax in w:
                v = w[ax] * scale
                end[i] = v + offset[i] if absolute else pos[i] + v
        de = 0.0
        if "E" in w:
            if e_absolute:
                new = w["E"] + e_off
                de, e_pos = new - e_pos, new
            else:
                de = w["E"]
                e_pos += de

        if not moves_named and g_words & FEED_LIKE:
            mv = Move("feed", lineno, tuple(pos), tuple(end), feed, e=de)
        elif motion == 0 or motion in CYCLES:
            mv = Move("rapid", lineno, tuple(pos), tuple(end), e=de)
        elif motion == 1:
            mv = Move("feed", lineno, tuple(pos), tuple(end), feed, e=de)
        else:
            if plane != 17:
                prog.issues.append(Issue("plane", lineno, f"Arc in the G{plane} plane: only XY (G17) arcs are checked; treated as a straight line."))
                mv = Move("feed", lineno, tuple(pos), tuple(end), feed, e=de)
            else:
                if centers_absolute:
                    for i, c in enumerate("IJ"):
                        if c in w:
                            w[c] = (w[c] * scale + offset[i] - pos[i]) / scale
                mv = _arc(prog, lineno, pos, end, w, scale, motion == 2, feed, de)
        if mv.kind != "rapid" and feed <= 0 and not warned_feed:
            prog.issues.append(Issue("no-feed", lineno, "Cutting move before any F word: the controller will stop or use its default."))
            warned_feed = True
        if mv.length > 0 or mv.e != 0:
            prog.moves.append(mv)
        pos = end

    for code, line in unsupported.items():
        prog.issues.append(Issue("unsupported", line, _why(code)))
    if len(prog.units) > 1:
        prog.issues.append(Issue("mixed-units", 0, "The file switches between inches and millimetres."))
    prog.issues.sort(key=lambda i: i.line)
    return prog


def _why(code: str) -> str:
    if code == "macro":
        return "Macro variables and [ ] expressions are not evaluated; lines with them are skipped (first on this line)."
    if NAMED.match(code):
        return f"{code} is a firmware macro: whatever it does is not in the file (first on this line)."
    g = float(code[1:]) if code[0] == "G" else -1
    if g in CYCLES:
        return f"{code} is a canned cycle: the hole positions are visited, the drilling strokes are not simulated (first on this line)."
    if g in SKIPPED:
        return f"{code} is not interpreted; lines with it are skipped (first on this line)."
    return f"{code} is not interpreted (first on this line)."


def _arc(prog, lineno, pos, end, w, scale, cw, feed, de) -> Move:
    sx, sy = pos[0], pos[1]
    ex, ey = end[0], end[1]
    if "R" in w:
        r = w["R"] * scale
        dx, dy = ex - sx, ey - sy
        d = math.hypot(dx, dy)
        if d == 0:
            prog.issues.append(Issue("arc-radius", lineno, "R arc with the same start and end point is undefined."))
            return Move("feed", lineno, tuple(pos), tuple(end), feed, e=de)
        if d > 2 * abs(r) + 1e-6:
            prog.issues.append(Issue("arc-radius", lineno, f"R = {abs(r):.4g} mm is too small for a {d:.4g} mm chord."))
            return Move("feed", lineno, tuple(pos), tuple(end), feed, e=de)
        h = math.sqrt(max(r * r - d * d / 4, 0.0))
        # centre to the right of the chord for CW with R > 0, left for CCW; negative R: the long way
        side = (-1 if cw else 1) * (1 if r > 0 else -1)
        mx, my = (sx + ex) / 2, (sy + ey) / 2
        cx, cy = mx - side * h * dy / d, my + side * h * dx / d
    else:
        cx, cy = sx + w.get("I", 0.0) * scale, sy + w.get("J", 0.0) * scale
        r0, r1 = math.hypot(sx - cx, sy - cy), math.hypot(ex - cx, ey - cy)
        if r0 == 0:
            prog.issues.append(Issue("arc-radius", lineno, "Arc centre is on the start point."))
            return Move("feed", lineno, tuple(pos), tuple(end), feed, e=de)
        if abs(r0 - r1) > max(0.005, 0.001 * r0):
            prog.issues.append(Issue("arc-radius", lineno,
                                     f"Start and end are {r0:.4f} and {r1:.4f} mm from the centre; the controller may reject the arc."))
    return Move("arc", lineno, tuple(pos), tuple(end), feed, e=de, center=(cx, cy), cw=cw)
