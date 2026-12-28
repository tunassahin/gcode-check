"""Checks and a summary on top of the parser and the planner."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from .parse import Issue, Program, parse
from .parse import sweep
from .plan import Machine, Plan, plan


@dataclass(frozen=True)
class Envelope:
    """Travel limits in machine coordinates, mm. None = not checked."""
    x: tuple[float, float] | None = None
    y: tuple[float, float] | None = None
    z: tuple[float, float] | None = None


@dataclass
class Report:
    program: Program
    plan: Plan
    issues: list[Issue]
    bbox_cut: tuple[float, float, float, float, float, float] | None
    bbox_all: tuple[float, float, float, float, float, float] | None
    extrusion: float = 0.0           # mm of filament, net
    layers: int = 0                  # distinct Z heights with extrusion
    arcs: int = 0
    counts: dict[str, int] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return not self.issues


def _points(m, tol):
    """Points that bound the move: ends, plus an arc's extremes on the X and Y axes."""
    if m.kind != "arc":
        return [m.start, m.end]
    cx, cy = m.center
    r = math.hypot(m.start[0] - cx, m.start[1] - cy)
    a0, th = math.atan2(m.start[1] - cy, m.start[0] - cx), sweep(m)
    pts = [m.start, m.end]
    first = min(abs(th), 2 * math.pi)           # later turns only repeat the first
    lo, hi = sorted((a0, a0 + math.copysign(first, th)))
    for k in range(math.ceil(lo / (math.pi / 2)), math.floor(hi / (math.pi / 2)) + 1):       # every multiple of 90 deg
        a = k * math.pi / 2
        f = (a - a0) / th
        if 0 < f < 1:
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a), m.start[2] + f * (m.end[2] - m.start[2])))
    return pts


def _bbox(pts):
    if not pts:
        return None
    xs, ys, zs = zip(*pts)
    return (min(xs), min(ys), min(zs), max(xs), max(ys), max(zs))


def check(text: str, machine: Machine = Machine(), envelope: Envelope = Envelope(),
          stock_top: float | None = 0.0) -> Report:
    """stock_top: Z of the top of the stock for "rapid into material" (None to skip,
    for 3D printers where Z = 0 is the bed; the file is then read as printers do)."""
    prog = parse(text, printer=stock_top is None)
    pl = plan(prog, machine)
    issues = list(prog.issues)
    cut_pts, all_pts = [], []
    extrusion, layer_z, arcs = 0.0, set(), 0
    counts: dict[str, int] = {}
    over_feed = False
    for m in prog.moves:
        counts[m.kind] = counts.get(m.kind, 0) + 1
        if m.kind in ("dwell", "stop"):
            continue
        pts = _points(m, machine.arc_tolerance)
        all_pts += pts
        if m.kind != "rapid":
            cut_pts += pts
        if m.kind == "arc":
            arcs += 1
        extrusion += m.e
        if m.e > 0 and m.length > 0:
            layer_z.add(round(m.end[2], 3))
        if m.kind != "rapid" and m.feed > machine.max_feed and not over_feed:
            issues.append(Issue("feed-limit", m.line, f"F{m.feed:g} is above the machine's {machine.max_feed:g} mm/min; it will be capped."))
            over_feed = True
        if (stock_top is not None and m.kind == "rapid" and min(m.start[2], m.end[2]) < stock_top - 1e-9
                and math.hypot(m.end[0] - m.start[0], m.end[1] - m.start[1]) > 1e-9):
            issues.append(Issue("rapid-in-material", m.line,
                                f"Rapid sideways move at Z = {min(m.start[2], m.end[2]):.3f}, below the stock top (Z = {stock_top:g})."))
        for ax, lim in zip("XYZ", (envelope.x, envelope.y, envelope.z)):
            if lim is None:
                continue
            i = "XYZ".index(ax)
            vals = [p[i] for p in pts]
            if min(vals) < lim[0] - 1e-9 or max(vals) > lim[1] + 1e-9:
                issues.append(Issue("out-of-bounds", m.line,
                                    f"{ax} goes to {min(vals) if min(vals) < lim[0] else max(vals):.3f}, outside {lim[0]:g} .. {lim[1]:g}."))
    issues.sort(key=lambda i: i.line)
    return Report(prog, pl, issues, _bbox(cut_pts), _bbox(all_pts), extrusion, len(layer_z), arcs, counts)
