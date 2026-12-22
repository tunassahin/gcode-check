"""Worked example: how long do the two example programs really take?

    python example.py
"""

from pathlib import Path

from gcodecheck import Envelope, Machine, check

EX = Path(__file__).resolve().parent / "examples"


def mmss(t):
    return f"{int(t // 60)}:{t % 60:04.1f}"


print("bracket.nc on a small router (rapid 3000 mm/min):")
print("  accel    junction dev.   planned    naive   difference")
text = (EX / "bracket.nc").read_text()
for accel in (100, 250, 500, 1000, 2000):
    r = check(text, Machine(accel=accel, junction_deviation=0.01, rapid=3000, max_feed=6000),
              Envelope((0, 300), (0, 200), (-20, 50)))
    p = r.plan
    print(f"  {accel:5d}        0.01 mm     {mmss(p.time):>7s}  {mmss(p.naive):>7s}   +{100 * (p.time / p.naive - 1):4.1f} %")
print(f"  cutting {p.feed_length:.0f} mm, rapids {p.rapid_length:.0f} mm, {r.arcs} arcs, dwell {p.dwell:.1f} s, issues: {len(r.issues)}")

print("\ncube.gcode on a bed-slinger printer (junction deviation 0.013 mm):")
text = (EX / "cube.gcode").read_text()
for accel in (500, 1000, 3000):
    r = check(text, Machine(accel=accel, junction_deviation=0.013, rapid=9000, max_feed=12000), stock_top=None)
    p = r.plan
    print(f"  accel {accel:5d}: planned {mmss(p.time):>8s}, naive {mmss(p.naive):>8s}, +{100 * (p.time / p.naive - 1):4.1f} %"
          f" (retracts {p.extrude_only:.0f} s)")
print(f"  {r.layers} layers, {r.extrusion / 1000:.2f} m of filament, issues: {len(r.issues)}")

print("\ngear.nc on a laser (6000 mm/min, curves as 0.2 mm segments):")
text = (EX / "gear.nc").read_text()
for accel in (500, 1000, 2000, 5000):
    p = check(text, Machine(accel=accel, junction_deviation=0.01, rapid=6000, max_feed=6000)).plan
    print(f"  accel {accel:5d}: planned {p.time:5.1f} s, naive {p.naive:4.1f} s, x{p.time / p.naive:.2f}")
