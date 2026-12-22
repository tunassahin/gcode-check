"""Write the example programs:  python examples/make_examples.py

bracket.nc  — a 160 x 90 mm plate with R10 corners, cut out of 6 mm stock with a
              6 mm end mill in three depth passes, plus four drilled holes (with
              a dwell at the bottom) and a 40 x 20 mm pocket cleared in zig-zags.
cube.gcode  — a 20 mm calibration cube for a 3D printer: 0.2 mm layers, two
              perimeters, relative extrusion, a retract between perimeters.
gear.nc     — a 20-tooth spur gear outline for a laser, curves exported as 0.2 mm
              straight segments (as many CAM programs do).
"""

import math
from pathlib import Path

HERE = Path(__file__).resolve().parent


def bracket() -> str:
    W, H, R, tool = 160.0, 90.0, 10.0, 6.0
    o = tool / 2                                    # cut outside the part
    x0, y0 = 20.0, 20.0                             # part origin on the machine
    L = ["(bracket, 6 mm stock, T1 = 6 mm flat end mill)", "G21 G90 G17 G94", "T1 M6", "S12000 M3",
         "G0 Z5"]
    # outline: start mid bottom edge, climb (CW) around the outside
    for depth in (-2.0, -4.0, -6.2):
        L.append(f"G0 X{x0 + W / 2:.3f} Y{y0 - o:.3f}")
        L.append(f"G1 Z{depth:.3f} F300")
        r = R + o
        L += [f"G1 X{x0 + R:.3f} F1200",
              f"G2 X{x0 - o:.3f} Y{y0 + R:.3f} I0 J{r:.3f}",
              f"G1 Y{y0 + H - R:.3f}",
              f"G2 X{x0 + R:.3f} Y{y0 + H + o:.3f} I{r:.3f} J0",
              f"G1 X{x0 + W - R:.3f}",
              f"G2 X{x0 + W + o:.3f} Y{y0 + H - R:.3f} I0 J{-r:.3f}",
              f"G1 Y{y0 + R:.3f}",
              f"G2 X{x0 + W - R:.3f} Y{y0 - o:.3f} I{-r:.3f} J0",
              f"G1 X{x0 + W / 2:.3f}",
              "G0 Z5"]
    # holes: plunge, dwell, retract
    for hx, hy in ((15, 15), (145, 15), (15, 75), (145, 75)):
        L += [f"G0 X{x0 + hx:.3f} Y{y0 + hy:.3f}", "G1 Z-6.5 F150", "G4 P500", "G0 Z5"]
    # pocket 40 x 20, 3 mm deep, zig-zag with 50 % stepover
    px, py, pw, ph = x0 + 60 + o, y0 + 35 + o, 40 - tool, 20 - tool
    L += [f"G0 X{px:.3f} Y{py:.3f}", "G1 Z-3 F200"]
    y, k = py, 0
    while y < py + ph - 1e-9:
        L.append(f"G1 X{px + pw if k % 2 == 0 else px:.3f} F1000")
        y = min(y + tool / 2, py + ph)
        L.append(f"G1 Y{y:.3f}")
        k += 1
    L.append(f"G1 X{px + pw if k % 2 == 0 else px:.3f}")
    L += ["G0 Z5", "M5", "G0 X0 Y0", "M30"]
    return "\n".join(L) + "\n"


def cube() -> str:
    side, layer, width, fil = 20.0, 0.2, 0.45, 1.75
    e_per_mm = layer * width / (math.pi * (fil / 2) ** 2)
    L = ["; 20 mm calibration cube", "G21 G90", "M83 ; relative extrusion", "M104 S210", "M140 S60",
         "M190 S60", "M109 S210", "G28", "G92 E0", "G1 Z0.3 F600", "G1 X10 Y10 F6000"]
    x0, y0 = 100.0, 100.0
    for n in range(100):
        z = layer * (n + 1)
        L.append(f"G1 Z{z:.2f} F600")
        for loop in range(2):
            inset = width / 2 + loop * width
            a, b = x0 + inset, x0 + side - inset
            c, d = y0 + inset, y0 + side - inset
            L.append(f"G0 X{a:.3f} Y{c:.3f} F9000")
            L.append("G1 E0.8 F2400 ; unretract")
            px, py = a, c
            for (x, y) in ((b, c), (b, d), (a, d), (a, c)):
                L.append(f"G1 X{x:.3f} Y{y:.3f} E{math.hypot(x - px, y - py) * e_per_mm:.5f} F{1800 if n else 900}")
                px, py = x, y
            L.append("G1 E-0.8 F2400 ; retract")
    L += ["G0 Z30 F600", "M104 S0", "M140 S0", "M84"]
    return "\n".join(L) + "\n"


def gear() -> str:
    """A 20-tooth, module 2 spur gear outline as a laser would cut it: involute
    flanks exported by CAM as 0.2 mm straight segments, at 6000 mm/min."""
    z, m, alpha = 20, 2.0, math.radians(20)
    rp, rb = z * m / 2, z * m / 2 * math.cos(alpha)
    ra, rf = rp + m, rp - 1.25 * m
    inv = lambda a: math.tan(a) - a
    half = math.pi / (2 * z) + inv(alpha)                 # half tooth angle at the base circle
    pts = []
    for k in range(z):
        c = 2 * math.pi * k / z
        flank = []
        r = max(rb, rf)
        while r <= ra + 1e-9:
            phi = inv(math.acos(min(1.0, rb / r)))
            flank.append((r, phi))
            r += 0.2
        left = [(r, c - half + phi) for r, phi in flank]
        right = [(r, c + half - phi) for r, phi in reversed(flank)]
        pts += [(rf, c - half - 0.04)] + left + right + [(rf, c + half + 0.04)]
    xy = [(100 + r * math.cos(a), 100 + r * math.sin(a)) for r, a in pts]
    L = ["; spur gear z=20 m=2, laser, 0.2 mm segments", "G21 G90", f"G0 X{xy[0][0]:.4f} Y{xy[0][1]:.4f}", "M3 S1000"]
    L.append(f"G1 X{xy[1][0]:.4f} Y{xy[1][1]:.4f} F6000")
    L += [f"G1 X{x:.4f} Y{y:.4f}" for x, y in xy[2:] + xy[:1]]
    L += ["M5", "G0 X0 Y0"]
    return "\n".join(L) + "\n"


if __name__ == "__main__":
    (HERE / "bracket.nc").write_text(bracket())
    (HERE / "cube.gcode").write_text(cube())
    (HERE / "gear.nc").write_text(gear())
    print("wrote bracket.nc, cube.gcode and gear.nc")
