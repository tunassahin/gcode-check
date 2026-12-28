"""Read G-code into a list of moves, the way a controller's interpreter would.

Supported: G0/G1 lines, G2/G3 arcs in the XY plane (I/J centre or R radius),
G4 dwell (P ms, P with a decimal point s, S s), G17-G19 plane selection, G20/G21
inch/mm, G90/G91 absolute and relative, G90.1/G91.1 arc centres, G92 set position,
G28 home, M2/M30 program end, M82/M83 absolute/relative extrusion, F feed (mm/min or in/min, modal), E
extrusion, comments in ; and ( ) and N line numbers with *checksums. Anything else is
kept as an "unsupported" note, not an error: a check should read a file the
controller can run. A line that no controller can read in full is reported and
skipped. The hole positions of canned cycles are visited without the drilling strokes;
lines with macro variables, expressions, probing or offset setting are skipped.

Mills and printers disagree on a few words. With printer=True, numbers after G28 are
ignored and homing clears G92, M2 and M30 don't end the program, and a space ends a
number. Otherwise the file is read as Grbl and LinuxCNC do.

Positions are always stored in millimetres in machine (absolute) coordinates.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field

WORD = re.compile(r"([A-Za-z])\s*([-+]?(?:[0-9]+\.?[0-9]*|\.[0-9]+))")
COMMENT = re.compile(r"\([^)]*(?:\)|$)|;.*")          # whichever starts first; a ( ) may contain a ;
MESSAGE = re.compile(r"(^|[^A-Za-z])M11[78](?!\d).*", re.I)         # M117/M118: the rest is text for the display
NAMED = re.compile(r"\s*([A-Za-z_]{3,}[A-Za-z_0-9]*)")              # START_PRINT BED=60: a firmware macro, not words
IGNORED_G = {17, 21, 20, 90, 91, 92, 28, 0, 1, 2, 3, 4, 18, 19, 94, 40, 49, 80, 54, 55, 56, 57, 58, 59, 64, 61, 98, 99, 90.1, 91.1}
CYCLES = {73, 76, 81, 82, 83, 84, 85, 86, 87, 88, 89}
FEED_LIKE = {5, 5.1, 33, 34}                 # curves and spindle-synchronised cuts: taken as a straight cut
SKIPPED = {5.2, 5.3, 10, 12, 13, 29, 30, 31, 28.1, 30.1, 33.1, 38.2, 38.3, 38.4, 38.5,
           43.1, 43.2, 51, 52, 65, 66, 68}      # their X/Y/Z are not a move
MILL_M = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 30, 48, 49, 60, 98, 99}       # may share a line with a move; other M codes own their words
KNOWN_M = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 30, 82, 83, 84, 104, 105, 106, 107, 109, 140, 190, 117, 220, 221, 201, 203, 204, 205, 400, 18, 17}


POWER = re.compile(r"[XYZIJKR][-+.0-9]+(?:e[-+]?[0-9]+|E[-+]0[0-9])(?![.0-9])")      # X1e-05; but X5E-10 is a retract
FLOW = re.compile(r"\s*(?:N[0-9]+\s*)?O\s*(?:[0-9]+|<[^>]*>)\s*(?:sub|endsub|call|return|do|while|endwhile|if|elseif|else|endif|"
                  r"repeat|endrepeat|break|continue)(?![a-z])", re.I)      # LinuxCNC: o100 if [#1 GT 0]
STOP_M = {0, 6, 60, 109, 190, 400, 600}       # the axes stand still: operator, tool change, heating
TEXT_M = {0, 1, 30, 98}                       # printers allow a message or a file name after these
FULL_TURN_EPS = 5e-7                          # rad; Grbl takes an arc that ends this close to its start as a full turn
MAX_TURNS = 1000                              # P of an arc, L of a canned cycle: more is damage
MAX_NUMBER = 1e7          # 10 km in mm: no machine, feed or dwell needs more, so a larger number is damage


@dataclass
class Move:
    kind: str                     # "rapid", "feed", "arc", "dwell", "stop" (M0, tool change)
    line: int
    start: tuple[float, float, float]
    end: tuple[float, float, float]
    feed: float = 0.0             # mm/min (0 = none set)
    e: float = 0.0                # extrusion during the move, mm of filament
    center: tuple[float, float] | None = None
    cw: bool = False
    dwell: float = 0.0            # seconds
    turns: int = 1                # P of an arc: 1 = up to one turn, 2 = one full turn more, ...

    @property
    def length(self) -> float:
        if self.kind == "arc":
            return arc_length(self)
        if self.kind in ("dwell", "stop"):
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
    """Signed swept angle of an arc in radians: negative for clockwise (G2). Never zero."""
    cx, cy = m.center
    ax, ay = m.start[0] - cx, m.start[1] - cy
    bx, by = m.end[0] - cx, m.end[1] - cy
    d = math.atan2(ax * by - ay * bx, ax * bx + ay * by)
    extra = 2 * math.pi * (m.turns - 1)
    if m.cw:
        return (d - 2 * math.pi if d >= -FULL_TURN_EPS else d) - extra
    return (d + 2 * math.pi if d <= FULL_TURN_EPS else d) + extra


def arc_length(m: Move) -> float:
    r = math.hypot(m.start[0] - m.center[0], m.start[1] - m.center[1])
    planar = abs(sweep(m)) * r
    return math.hypot(planar, m.end[2] - m.start[2])     # helix


def parse(text: str, printer: bool = False) -> Program:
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
    to_r = False                       # G99: after a hole stay at R; G98 goes back up
    stop = ended = after_end = slashed = False
    read = 0                           # lines with something on them for the controller
    feed = 0.0
    plane = 17
    warned_feed = False
    unsupported: dict[str, int] = {}

    def bad(why: str) -> None:
        prog.issues.append(Issue("unreadable", lineno, f"{why}; line skipped."))

    lines = re.split(r"\r\n|\r|\n", text.strip("\ufeff\x1a"))
    if lines[-1] == "":
        lines.pop()
    for lineno, raw in enumerate(lines, 1):
        prog.lines = lineno
        s = MESSAGE.sub(r"\1", COMMENT.sub(" ", raw))
        if ended:
            if not after_end and re.search(r"[GXYZ]\s*[-+.0-9]", s, re.I):
                after_end = True
                prog.issues.append(Issue("after-end", lineno, "The program has already ended (M2 or M30): nothing from this line on is run."))
            continue
        if stop:
            prog.moves.append(Move("stop", lineno - 1, tuple(pos), tuple(pos)))
            stop = False
        if s.lstrip().startswith("$"):             # a Grbl setting or command, not G-code
            read += 1
            continue
        if not MESSAGE.search(raw) and any(c[0] == "(" and c[-1] != ")" for c in COMMENT.findall(raw)):
            bad("A ( is never closed")
            read += 1
            continue
        s = s.strip().lstrip("%")
        if s.startswith("/"):
            s = re.sub(r"^/[1-9]?", "", s)
            if not slashed:
                slashed = True
                prog.issues.append(Issue("block-delete", lineno, "Lines that start with / run or not, depending on a switch on the machine. They are read as if they run (first on this line)."))
        read += bool(s.strip())
        if FLOW.match(s):
            unsupported.setdefault("flow", lineno)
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
        if re.search(r"M\s*[0-9]", s, re.I):
            s = re.sub(r'"[^"]*"', " ", s)          # M98 P"x10.g"
        power = POWER.search(s)
        if power:
            bad(f'"{power.group(0)[:20]}" is a number with an exponent, which G-code does not have')
            continue
        if not printer:
            s = re.sub(r"\s+", "", s)               # Grbl and LinuxCNC drop spaces, even inside a number
        words = [(L.upper(), float(v)) for L, v in WORD.findall(s)]
        rest = "".join(WORD.sub(" ", re.sub(r"\$-?[0-9]+", " ", s)).split())            # M3 $1: the second spindle
        if not words and not rest:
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
        gis = {int(round(g)) for g in gs if abs(g - round(g)) < 1e-9}
        if ms and not gs and (not set(ms) <= MILL_M or rest and set(ms) & TEXT_M):   # M201 X500 Y500: settings, not coordinates
            w = {}
        elif rest and not (rest.isascii() and rest.isalpha() and gs and not gis & {0, 1, 2, 3}):       # "G28 X Y" is fine
            bad(f'"{rest[:20]}" can\'t be read')
            continue
        else:
            letters = [L for L, _ in words if L not in "GMNT"]
            twice = next((L for L in letters if letters.count(L) > 1), None)
            if twice:
                bad(f"{twice} is given twice")
                continue
        if "T" in w:
            prog.tools.add(int(w["T"]))

        for g in gs:
            gi = int(round(g)) if abs(g - round(g)) < 1e-9 else None
            if gi in (20, 21):
                if gi == 20 and not prog.units and any(m.length > 0 for m in prog.moves):
                    prog.units.add("mm")
                scale = 25.4 if gi == 20 else 1.0
                prog.units.add("inch" if gi == 20 else "mm")
            elif gi == 90:
                absolute = True
            elif gi == 91:
                absolute = False
            elif gi in (17, 18, 19):
                plane = gi
            elif gi in (98, 99):
                to_r = gi == 99
            elif gi == 80:
                motion = None
            elif round(g, 3) in (90.1, 91.1):
                centers_absolute = round(g, 3) == 90.1
            elif round(g, 3) not in IGNORED_G:
                unsupported[f"G{g:g}"] = unsupported.get(f"G{g:g}", lineno)
        for m in ms:
            stop = stop or m in STOP_M
            ended = ended or (m in (2, 30) and not printer and "flow" not in unsupported)      # it may sit in a branch
            if m == 82:
                e_absolute = True
            elif m == 83:
                e_absolute = False
            elif m not in KNOWN_M:
                unsupported[f"M{m}"] = unsupported.get(f"M{m}", lineno)

        if "F" in w:
            feed = w["F"] * scale
        owner, cut = next((g for g in (92, 28) if g in gis), None), next((g for g in (1, 2, 3) if g in gis), None)
        if owner and cut:
            prog.issues.append(Issue("unreadable", lineno, f"G{owner} and G{cut} on one line both need the axis words; read as G{owner}."))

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
                t = w["P"] if re.search(r"P\s*[-+]?[0-9]*\.", s, re.I) else w["P"] / 1000
            else:
                t = w.get("S", w.get("X", 0.0))     # G4 X2: a Fanuc dwell of 2 s
            prog.moves.append(Move("dwell", lineno, tuple(pos), tuple(pos), dwell=max(t, 0.0)))
            if not ("P" in w or "S" in w or gis & {0, 1, 2, 3}):
                continue
            w.pop("P", None)                       # the rest of the line still moves the tool, after the dwell
        if 28 in gis:                               # home: go to machine zero on the named axes
            bare = set(re.findall(r"([XYZ])(?!\s*[-+.0-9])", s.upper()))     # "G28 Z" as well as "G28 Z0"
            axes = [i for i, ax in enumerate("XYZ") if ax in w or ax in bare] or [0, 1, 2]
            if not printer:                         # G28 X5: through X5 first, then home
                via = list(pos)
                for i, ax in enumerate("XYZ"):
                    if ax in w:
                        v = w[ax] * scale
                        via[i] = v + offset[i] if absolute else pos[i] + v
                if via != pos:
                    prog.moves.append(Move("rapid", lineno, tuple(pos), tuple(via)))
                    pos = via
            end = list(pos)
            for i in axes:
                end[i] = 0.0
            prog.moves.append(Move("rapid", lineno, tuple(pos), tuple(end)))
            pos = end
            if printer:
                for i in axes:
                    offset[i] = 0.0
            continue

        moves_named = [g for g in (0, 1, 2, 3) if g in gis]
        for g in moves_named:
            motion = g
        for g in sorted(gis & CYCLES):
            motion = g
            cycle_r = None
            cycle_top = pos[2]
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
            repeat = w.get("L", w.get("K", 1.0))
            if repeat != int(repeat) or not 0 <= repeat <= MAX_TURNS:
                bad(f"A canned cycle can't be repeated {repeat:g} times")
                continue
            w.pop("Z", None)
            w.pop("E", None)
            if cycle_r is not None and pos[2] < cycle_r:
                up = [pos[0], pos[1], cycle_r]
                prog.moves.append(Move("rapid", lineno, tuple(pos), tuple(up)))
                pos = up
            for k in range(int(repeat) if not absolute else min(int(repeat), 1)):      # G90: again at the same place
                hole = list(pos)
                for i, ax in enumerate("XY"):
                    if ax in w:
                        v = w[ax] * scale
                        hole[i] = v + offset[i] if absolute else pos[i] + v
                back = cycle_r if to_r and cycle_r is not None else pos[2] if cycle_r is None else max(cycle_top, cycle_r)
                for q in (hole, [hole[0], hole[1], back]):
                    if q != pos:
                        prog.moves.append(Move("rapid", lineno, tuple(pos), tuple(q)))
                        pos = q
            continue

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
        elif motion == 0:
            mv = Move("rapid", lineno, tuple(pos), tuple(end), e=de)
        elif motion == 1:
            mv = Move("feed", lineno, tuple(pos), tuple(end), feed, e=de)
        else:
            if plane != 17:
                prog.issues.append(Issue("plane", lineno, f"Arc in the G{plane} plane: only XY (G17) arcs are checked; treated as a straight line."))
                mv = Move("feed", lineno, tuple(pos), tuple(end), feed, e=de)
            else:
                if centers_absolute and "R" not in w:
                    if not ("I" in w and "J" in w):
                        prog.issues.append(Issue("arc-radius", lineno, "With G90.1 an arc needs both I and J."))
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
    if not read:
        prog.issues.append(Issue("empty", 0, "There is no G-code in this file."))
    if len(prog.units) > 1:
        prog.issues.append(Issue("mixed-units", 0, "The file mixes inches and millimetres (moves before the first G20 count as millimetres)."))
    prog.issues.sort(key=lambda i: i.line)
    return prog


def _why(code: str) -> str:
    if code == "macro":
        return "Macro variables and [ ] expressions are not evaluated; lines with them are skipped (first on this line)."
    if code == "flow":
        return "O-words (subroutines, loops and branches) are not followed: the lines are read once, from top to bottom (first on this line)."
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
    turns = w.get("P", 1.0)
    if turns != int(turns) or not 1 <= turns <= MAX_TURNS:
        prog.issues.append(Issue("arc-turns", lineno, f"P{turns:g} on an arc: the number of turns must be a whole number from 1 to {MAX_TURNS}. Read as 1."))
        turns = 1
    if "R" in w:
        if "I" in w or "J" in w:
            prog.issues.append(Issue("arc-radius", lineno, "The arc has both a radius and a centre; read with R."))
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
        if abs(r0 - r1) > max(0.005, min(0.5, 0.001 * r0)):
            prog.issues.append(Issue("arc-radius", lineno,
                                     f"Start and end are {r0:.4f} and {r1:.4f} mm from the centre; the controller may reject the arc."))
    return Move("arc", lineno, tuple(pos), tuple(end), feed, e=de, center=(cx, cy), cw=cw, turns=int(turns))
