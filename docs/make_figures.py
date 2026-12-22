"""Regenerate docs/gcode.png:  python docs/make_figures.py"""

import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from gcodecheck import Machine, check, speed_profile  # noqa: E402

mc = Machine(accel=500, junction_deviation=0.01, rapid=6000, max_feed=6000)
r = check((ROOT / "examples" / "gear.nc").read_text(), mc)
p = r.plan

fig, (a, b) = plt.subplots(1, 2, figsize=(12, 4.8), gridspec_kw={"width_ratios": [1, 1.45]})

# toolpath coloured by the planned peak speed of each segment
lines, speeds = [], []
pos = None
cut = [s for s in p.segments if r.program.moves[s.move].kind != "rapid"]
for s in cut:
    m = r.program.moves[s.move]
    start = m.start if pos is None or s.move != pos[0] else pos[1]
    end = tuple(start[i] + s.unit[i] * s.length for i in range(3))
    lines.append([start[:2], end[:2]])
    speeds.append(min(s.v_nom, max(s.v_entry, s.v_exit, (s.v_entry + s.v_exit) / 2)) * 60)
    pos = (s.move, end)
lc = LineCollection(lines, cmap="plasma", linewidths=2.2)
lc.set_array(speeds)
lc.set_clim(0, 6000)
a.add_collection(lc)
a.set_xlim(76, 124)
a.set_ylim(76, 124)
a.set_aspect("equal")
a.set_xlabel("X [mm]")
a.set_ylabel("Y [mm]")
a.set_title("Gear outline, 0.2 mm segments, coloured by planned speed", fontsize=10.5)
cb = fig.colorbar(lc, ax=a, fraction=0.046, pad=0.03)
cb.set_label("mm/min")

from copy import copy  # noqa: E402
pc = copy(p)
pc.segments = cut
prof = speed_profile(pc, mc.accel)
xs = [d for d, _ in prof]
vs = [v * 60 for _, v in prof]
b.plot(xs, vs, color="#c0392b", lw=1.6, label=f"planned (a = {mc.accel:g} mm/s², δ = {mc.junction_deviation} mm)")
b.axhline(6000, color="#7f8c8d", ls="--", lw=1.2, label="programmed feed F6000 (naive estimate)")
b.set_xlim(0, 40)
b.set_ylim(0, 6600)
b.set_xlabel("Distance along the path [mm]")
b.set_ylabel("Speed [mm/min]")
b.set_title(f"First 40 mm of cutting. Whole part: {p.time:.1f} s planned vs {p.naive:.1f} s naive",
            fontsize=10.5)
b.legend(frameon=False, fontsize=9, loc="upper right")
b.grid(alpha=0.25)

fig.tight_layout()
out = Path(__file__).with_name("gcode.png")
fig.savefig(out, dpi=110)
print("wrote", out)
