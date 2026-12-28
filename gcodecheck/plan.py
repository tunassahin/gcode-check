"""Estimate how long a program takes, the way a motion controller plans it.

The naive estimate (length / feed) assumes the machine is always at full speed.
Real controllers accelerate, slow down for corners and stop where the path
reverses. This module follows Grbl's planner:

  * arcs are cut into chords whose sagitta is at most `arc_tolerance` (0.002 mm);
  * each straight segment has a nominal speed (its feed, or the rapid rate,
    capped at `max_feed`);
  * the speed allowed through a junction comes from the junction-deviation model,
        v^2 = a * delta * sin(theta/2) / (1 - sin(theta/2)),
    where theta is the angle between the incoming and outgoing directions
    (pi = straight on) and delta the junction deviation;
  * a backward and a forward pass make every segment reachable with acceleration a;
  * each segment is a trapezoid (or a triangle when it is too short to reach speed).

The machine stops at the start, at the end, at every dwell, M0 and tool change and around extrusion-
only moves (retracts), which are timed at their feed without acceleration.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from .parse import Move, Program, sweep


@dataclass(frozen=True)
class Machine:
    accel: float = 500.0             # mm/s^2
    junction_deviation: float = 0.01 # mm
    rapid: float = 3000.0            # mm/min
    max_feed: float = 6000.0         # mm/min
    arc_tolerance: float = 0.002     # mm
    default_feed: float = 0.0        # mm/min used when a program forgets F (0 = skip the move)

    def __post_init__(self):
        for name in ("accel", "rapid", "max_feed", "arc_tolerance"):
            if not 0 < getattr(self, name) < math.inf:
                raise ValueError(f"{name} must be a positive number")
        for name in ("junction_deviation", "default_feed"):
            if not 0 <= getattr(self, name) < math.inf:
                raise ValueError(f"{name} can't be negative")


@dataclass
class Segment:
    move: int                        # index into Program.moves
    length: float
    unit: tuple[float, float, float]
    v_nom: float                     # mm/s
    v_entry: float = 0.0
    v_exit: float = 0.0
    time: float = 0.0
    stop_after: bool = False


@dataclass
class Plan:
    segments: list[Segment] = field(default_factory=list)
    time: float = 0.0                # s, with acceleration
    naive: float = 0.0               # s, length / feed (+ dwells and retracts)
    dwell: float = 0.0               # s
    extrude_only: float = 0.0        # s
    feed_length: float = 0.0         # mm
    rapid_length: float = 0.0        # mm

    @property
    def time_by_move(self) -> dict[int, float]:
        out: dict[int, float] = {}
        for s in self.segments:
            out[s.move] = out.get(s.move, 0.0) + s.time
        return out


MAX_CHORDS = 3000         # per turn; at the default 0.002 mm a full circle reaches this at a radius of 3.6 m
MAX_ARC_CHORDS = 100000   # per arc, however many turns


def chords(m: Move, tol: float) -> list[tuple[float, float, float]]:
    """End points of the chords approximating an arc (helix), excluding the start."""
    cx, cy = m.center
    r = math.hypot(m.start[0] - cx, m.start[1] - cy)
    th = sweep(m)
    if tol >= r:
        n = max(1, math.ceil(abs(th) / (math.pi / 2)))
    else:
        step = 2 * math.acos(1 - tol / r)
        n = min(MAX_CHORDS * m.turns, MAX_ARC_CHORDS, max(1, math.ceil(abs(th) / step)))
    a0 = math.atan2(m.start[1] - cy, m.start[0] - cx)
    z0, z1 = m.start[2], m.end[2]
    pts = []
    for k in range(1, n + 1):
        if k == n:
            pts.append(m.end)
        else:
            a = a0 + th * k / n
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a), z0 + (z1 - z0) * k / n))
    return pts


def junction_speed(u0, u1, accel: float, delta: float) -> float:
    """Max speed (mm/s) through the corner between unit directions u0 and u1."""
    cos_t = -(u0[0] * u1[0] + u0[1] * u1[1] + u0[2] * u1[2])   # cos of the angle between -u0 and u1
    if cos_t > 0.999999:            # full reversal
        return 0.0
    if cos_t < -0.999999:           # straight on
        return math.inf
    sin_half = math.sqrt(0.5 * (1 - cos_t))
    return math.sqrt(accel * delta * sin_half / (1 - sin_half))


def segment_time(L: float, v0: float, v1: float, vmax: float, a: float) -> float:
    """Trapezoidal (or triangular) profile from v0 to v1 over length L."""
    d_acc = (vmax * vmax - v0 * v0) / (2 * a)
    d_dec = (vmax * vmax - v1 * v1) / (2 * a)
    if d_acc + d_dec <= L:
        return (vmax - v0) / a + (vmax - v1) / a + (L - d_acc - d_dec) / vmax
    vp = math.sqrt(max((2 * a * L + v0 * v0 + v1 * v1) / 2, max(v0, v1) ** 2))
    return (vp - v0) / a + (vp - v1) / a


def segment_peak(L: float, v0: float, v1: float, vmax: float, a: float) -> float:
    vp = math.sqrt(max((2 * a * L + v0 * v0 + v1 * v1) / 2, max(v0, v1) ** 2))
    return min(vmax, vp)


def plan(prog: Program, machine: Machine = Machine()) -> Plan:
    a, mc = machine.accel, machine
    out = Plan()
    segs = out.segments
    for idx, m in enumerate(prog.moves):
        if m.kind in ("dwell", "stop"):
            out.dwell += m.dwell
            out.naive += m.dwell
            if segs:
                segs[-1].stop_after = True
            continue
        if m.kind == "rapid":
            v = min(mc.rapid, mc.max_feed) / 60
            out.rapid_length += m.length
        else:
            f = m.feed if m.feed > 0 else mc.default_feed
            if f <= 0:
                continue
            v = min(f, mc.max_feed) / 60
            out.feed_length += m.length
        out.naive += m.length / v if m.length > 0 else 0.0
        if m.length == 0:                       # extrusion only (retract / prime)
            t = abs(m.e) / v
            out.extrude_only += t
            out.naive += t
            if segs:
                segs[-1].stop_after = True
            continue
        pts = chords(m, mc.arc_tolerance) if m.kind == "arc" else [m.end]
        p = m.start
        for q in pts:
            L = math.dist(p, q)
            if L > 1e-12:
                segs.append(Segment(idx, L, tuple((q[i] - p[i]) / L for i in range(3)), v))
            p = q

    n = len(segs)
    if n == 0:
        out.time = out.dwell + out.extrude_only
        return out
    # junction limits: vj[i] is the speed allowed between segment i-1 and i
    vj = [0.0] * (n + 1)
    for i in range(1, n):
        s0, s1 = segs[i - 1], segs[i]
        if s0.stop_after:
            continue
        vj[i] = min(junction_speed(s0.unit, s1.unit, a, mc.junction_deviation), s0.v_nom, s1.v_nom)
    # backward pass: decelerate in time for every limit
    for i in range(n - 1, -1, -1):
        vj[i] = min(vj[i], math.sqrt(vj[i + 1] ** 2 + 2 * a * segs[i].length))
    # forward pass: only reachable speeds
    for i in range(n):
        vj[i + 1] = min(vj[i + 1], math.sqrt(vj[i] ** 2 + 2 * a * segs[i].length))
    for i, s in enumerate(segs):
        s.v_entry, s.v_exit = vj[i], vj[i + 1]
        s.time = segment_time(s.length, s.v_entry, s.v_exit, s.v_nom, a)
    out.time = sum(s.time for s in segs) + out.dwell + out.extrude_only
    return out


def speed_profile(p: Plan, accel: float) -> list[tuple[float, float]]:
    """(distance along the path, speed) corner points of the planned profile, mm and mm/s."""
    pts, s0 = [(0.0, 0.0)], 0.0
    for s in p.segments:
        vp = segment_peak(s.length, s.v_entry, s.v_exit, s.v_nom, accel)
        da = max(0.0, (vp * vp - s.v_entry ** 2) / (2 * accel))
        dd = max(0.0, (vp * vp - s.v_exit ** 2) / (2 * accel))
        pts.append((s0, s.v_entry))
        pts.append((s0 + min(da, s.length), vp))
        pts.append((s0 + max(s.length - dd, 0.0), vp))
        pts.append((s0 + s.length, s.v_exit))
        s0 += s.length
    return pts
