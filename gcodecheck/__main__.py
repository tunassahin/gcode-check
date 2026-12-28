"""Command line:  python -m gcodecheck part.nc [--accel 500] [--jd 0.01] [--rapid 3000] [--max-feed 6000]
                                    [--x 0 300 --y 0 200 --z -50 0] [--printer] [--json]

Exit code 0 when nothing was found, 1 when there are issues, 2 when the file
cannot be read or an option makes no sense.
"""

from __future__ import annotations

import argparse
import json
import sys

from .check import Envelope, check
from .plan import Machine


def hms(t: float) -> str:
    t = round(t)
    return f"{t // 3600}:{t % 3600 // 60:02d}:{t % 60:02d}"


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="python -m gcodecheck", description="Check and time a G-code program.")
    p.add_argument("file")
    p.add_argument("--accel", type=float, default=500.0, help="mm/s^2")
    p.add_argument("--jd", type=float, default=0.01, help="junction deviation, mm")
    p.add_argument("--rapid", type=float, default=3000.0, help="mm/min")
    p.add_argument("--max-feed", type=float, default=6000.0, help="mm/min")
    for ax in "xyz":
        p.add_argument(f"--{ax}", type=float, nargs=2, metavar=("MIN", "MAX"))
    p.add_argument("--printer", action="store_true", help="3D printer: no stock-top check; G28, M30 and spaces as printers read them")
    p.add_argument("--json", action="store_true")
    a = p.parse_args(argv)
    try:
        text = open(a.file, encoding="utf-8", errors="replace").read()
    except OSError as e:
        print(e, file=sys.stderr)
        return 2
    try:
        mc = Machine(a.accel, a.jd, a.rapid, a.max_feed)
    except ValueError as e:
        p.error(str(e))
    for ax in "xyz":
        lim = getattr(a, ax)
        if lim and not lim[0] <= lim[1]:
            p.error(f"--{ax}: MIN is above MAX")
    r = check(text, mc, Envelope(*(tuple(v) if v else None for v in (a.x, a.y, a.z))),
              None if a.printer else 0.0)
    pl = r.plan
    if a.json:
        print(json.dumps({"time_s": pl.time, "naive_s": pl.naive, "feed_mm": pl.feed_length,
                          "rapid_mm": pl.rapid_length, "bbox_cut": r.bbox_cut, "arcs": r.arcs,
                          "extrusion_mm": r.extrusion, "layers": r.layers,
                          "issues": [i.__dict__ for i in r.issues]}, indent=2))
    else:
        print(f"{r.program.lines} lines, {sum(n for k, n in r.counts.items() if k != "stop")} moves ({r.arcs} arcs)")
        print(f"time     {hms(pl.time)}  (length/feed alone: {hms(pl.naive)}, +{100 * (pl.time / pl.naive - 1):.0f} %)"
              if pl.naive else f"time     {hms(pl.time)}")
        print(f"cutting  {pl.feed_length:.1f} mm, rapids {pl.rapid_length:.1f} mm, dwell {pl.dwell:.1f} s")
        if r.bbox_cut:
            b = r.bbox_cut
            print(f"extent   X {b[0]:.3f} .. {b[3]:.3f}  Y {b[1]:.3f} .. {b[4]:.3f}  Z {b[2]:.3f} .. {b[5]:.3f}")
        if r.extrusion:
            print(f"filament {r.extrusion:.1f} mm over {r.layers} layers")
        for i in r.issues:
            print(f"line {i.line}: [{i.kind}] {i.message}")
        if not r.issues:
            print("no issues")
    return 1 if r.issues else 0


if __name__ == "__main__":
    sys.exit(main())
