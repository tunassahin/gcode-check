# gcode-check

![tests](https://github.com/tunassahin/gcode-check/actions/workflows/tests.yml/badge.svg)

Reads a G-code program before the machine does. It finds mistakes that waste stock or crash a tool, and it estimates the run time with acceleration and corners included, because length ÷ feed can be far off. It works for CNC mills and routers, lasers and 3D printers, and has no dependencies.

Try it in the browser at [tunasahin.com/projects/gcode-check](https://tunasahin.com/projects/gcode-check/): drop a file and the page reads, checks and times it locally (nothing is uploaded), with the toolpath drawn and the issues marked.

![gear toolpath coloured by planned speed, and the speed profile](docs/gcode.png)

*A 20-tooth gear outline for a laser, exported as 0.2 mm straight segments (as many CAM programs do). Programmed at 6000 mm/min, the machine never gets above about 2600: every tiny corner is a junction it has to slow down for. Planned: 14.6 s. Length ÷ feed: 5.5 s.*

## The worked example

`python example.py` times the three programs in [`examples/`](examples) on different machines:

| Program | Machine | Planned | Length ÷ feed | Ratio |
|---|---|---|---|---|
| gear outline, 0.2 mm segments, F6000 | laser, a = 500 mm/s² | 14.6 s | 5.5 s | **×2.66** |
| | a = 1000 | 11.1 s | | ×2.03 |
| | a = 5000 | 6.7 s | | ×1.23 |
| 20 mm cube, 100 layers, 2 perimeters | printer, a = 500 | 9:40 | 8:46 | +10 % |
| | a = 3000 | 8:56 | | +2 % |
| 160 × 90 mm plate, 3 passes, 4 holes, pocket | router, a = 100 | 2:23 | 2:14 | +7 % |
| | a = 500 | 2:16 | | +1 % |

Acceleration hardly matters for long straight cuts. The time goes into short segments and corners. If the same gear were exported as G2/G3 arcs, the machine would run through tangent junctions and wouldn't have to slow down at every one.

## What it checks

| Issue | When |
|---|---|
| `no-feed` | a cutting move before any F word |
| `arc-radius` | an I/J arc whose end is not on its circle, an R too small for its chord, or both R and I/J |
| `arc-turns` | a P on an arc that is not a whole number of turns |
| `rapid-in-material` | a sideways G0 below the stock top (Z = 0 by default) |
| `out-of-bounds` | any point of a move it interprets (arc extremes included) outside the machine's travel |
| `feed-limit` | F above the machine's maximum |
| `plane` | a G18/G19 arc (only XY arcs are interpreted) |
| `mixed-units` | a file that switches between G20 and G21, or moves before its first G20 |
| `unreadable`, `number` | a line that can't be read in full: `X-`, `X1,50`, `X2..5`, X given twice, a `(` that is never closed, a number too large to be real. The line is skipped |
| `empty` | no G-code in the file |
| `after-end` | moves after M2 or M30, which the machine never runs |
| `block-delete` | lines that start with `/`: a switch on the machine decides whether they run |
| `no-motion-mode`, `unsupported` | coordinates with no motion mode; G/M codes it does not interpret |

It reads G0–G3 (I/J and R arcs, helices), G4 (`P500` is ms, `P0.5` and `S` are seconds), G17–G19, G20/G21, G90/G91, G90.1/G91.1, G92, G28 (with or without axis values), M0, M2/M30, M82/M83, P turns on arcs, F and E, comments in `;` and `( )`, N line numbers and `*` checksums. The file is read as Grbl and LinuxCNC read it; with `--printer`, as printer firmware does (numbers after G28 are ignored, M30 doesn't end the program, a space ends a number). It reports the cut and rapid lengths, the extent of the cutting moves, arcs, dwells, filament used and the number of printed layers.

## How the time is estimated

The planner follows Grbl's: arcs become chords with at most 0.002 mm sagitta (up to a radius of 3.6 m); the speed through each junction comes from the junction-deviation model, v² = a·δ·sin(θ/2)/(1 − sin(θ/2)); a backward and a forward pass make every speed reachable with acceleration a; each segment is then a trapezoid or a triangle. The machine stops at the ends, at dwells, at M0 and tool changes, and around extrusion-only moves (retracts).

## Verification (tests)

- A long line takes exactly L/v + v/a, a short one 2√(L/a); a dwell adds its time and stops the machine.
- A line cut into ten collinear pieces takes the same time as one line; a reversal costs a full stop.
- On 25 random paths with dwells, the planner agrees within 0.2 % with an independent brute-force profile that samples the speed limits on a fine grid and sweeps the acceleration limit forwards and backwards.
- Junction speed grows monotonically as the corner opens and matches the formula at 90°.
- A full G2 circle has length 2πr, R-form arcs equal their I/J twins (both directions, both signs of R), helices have the right length.
- Inch + relative mode gives the same path as millimetres + absolute; G92 moves the origin, and G28 passes through the point on its line first, as Grbl and LinuxCNC do; absolute and relative extrusion with resets give the right amounts.
- Printer settings with axis letters (`M201 X500`), display messages (`M117 …`), a `;` inside `( )`, probing, tool-length and offset lines are not mistaken for moves.
- A number too large to be real is reported and its line skipped, and so is a line that can't be read in full. None of 1,500 files with random damage crashed the check.
- On the 692 G-code files in LinuxCNC's own samples and tests, 13 have a line called unreadable. Those use polar coordinates or joint words, or are test files with deliberate mistakes.
- The extremes and the length of 2,000 random arcs of up to four turns match a densely sampled path.
- Each issue is triggered by a minimal program, and the three example programs come out clean.

## Usage

```bash
pip install -r requirements.txt
python example.py
python -m gcodecheck examples/bracket.nc --x 0 300 --y 0 200 --z -20 50
python -m gcodecheck examples/cube.gcode --printer --accel 1000 --rapid 9000 --max-feed 12000
pytest                         # 48 tests, < 1 s
python docs/make_figures.py    # regenerate the figure
python examples/make_examples.py
```

The exit code is 0 when nothing was found, 1 when there are issues and 2 when the file cannot be read or an option makes no sense, so the check can run in a script before a job is sent.

## Limits

- One acceleration for all axes; real machines have one per axis (a slow Z, for example) and printers add jerk or input shaping. The estimate has not yet been compared with a real machine's clock.
- Only XY arcs are interpreted. Canned cycles (G73, G76, G81–G89) are reported and their hole positions visited, repeats (L) and the G98/G99 height included, without the drilling strokes. Tool radius compensation (G41/G42) is reported, not applied; lines with macro variables, `[ ]` expressions, probing (G38) or offset setting (G10) are reported and skipped; work offsets (G54–G59) and the cancel codes G40/G49/G80 are accepted but not applied.
- `G4 P2` is read as 2 ms, as most printer firmware does; Grbl and LinuxCNC read it as 2 s. Write `P2.0` or `S2` to be clear.
- G28 goes to machine zero here; the stored home position of a real machine is not in the file. Subroutines, loops and branches (O-words) are reported, not followed.
- A file cut off exactly at the end of a line looks complete.
- There is no collision model of the tool holder, clamps or stock.

MIT licence.
