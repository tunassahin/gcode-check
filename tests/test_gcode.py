import math
import random

import pytest

from gcodecheck import Envelope, Machine, check, junction_speed, parse, plan, segment_time, speed_profile

M = Machine(accel=500.0, junction_deviation=0.01, rapid=3000.0, max_feed=6000.0)


# --- parser -------------------------------------------------------------------------

def test_comments_line_numbers_and_checksums_are_ignored():
    p = parse("N10 G21 G90 ; set up\nN20 (go) G1 X10 F600 *57\nG1 Y5 ; (x)\n")
    assert [m.end for m in p.moves] == [(10.0, 0.0, 0.0), (10.0, 5.0, 0.0)]
    assert not p.issues


def test_relative_and_inch_give_the_same_path():
    a = parse("G21 G90\nG1 X25.4 Y12.7 F600\nG1 X50.8\n")
    b = parse("G20 G91\nG1 X1 Y0.5 F23.62204724\nG1 X1\n")
    flat = lambda p: [c for m in p.moves for c in m.end]
    assert flat(a) == pytest.approx(flat(b))
    assert b.moves[0].feed == pytest.approx(600, rel=1e-8)


def test_g92_shifts_the_program_origin():
    p = parse("G1 X10 F600\nG92 X0\nG1 X5\n")
    assert p.moves[-1].end == (15.0, 0.0, 0.0)


def test_g28_goes_home():
    p = parse("G0 X10 Y10 Z5\nG28 Z\nG28\n")
    assert p.moves[1].end == (10.0, 10.0, 0.0) and p.moves[2].end == (0.0, 0.0, 0.0)


def test_full_circle_arc_length():
    p = parse("G0 X10 Y0\nG2 X10 Y0 I-10 J0 F600\n")
    arc = p.moves[-1]
    assert arc.kind == "arc" and arc.length == pytest.approx(2 * math.pi * 10)


def test_r_form_equals_ij_form():
    for cw, sign in ((True, 1), (False, 1), (True, -1), (False, -1)):
        g = "G2" if cw else "G3"
        a = parse(f"G0 X0 Y0\n{g} X10 Y0 R{sign * 7} F600\n").moves[-1]
        # build the IJ arc from the R arc's centre and compare
        cx, cy = a.center
        b = parse(f"G0 X0 Y0\n{g} X10 Y0 I{cx} J{cy} F600\n").moves[-1]
        assert a.length == pytest.approx(b.length)
        assert (a.length > math.pi * 7) == (sign < 0)       # negative R takes the long way


def test_quarter_arc_direction():
    cw = parse("G0 X0 Y10\nG2 X10 Y0 I0 J-10 F600\n").moves[-1]
    ccw = parse("G0 X0 Y10\nG3 X10 Y0 I0 J-10 F600\n").moves[-1]
    assert cw.length == pytest.approx(math.pi * 10 / 2)
    assert ccw.length == pytest.approx(3 * math.pi * 10 / 2)


def test_helix_length():
    arc = parse("G0 X5 Y0\nG3 X5 Y0 Z-3 I-5 J0 F300\n").moves[-1]
    assert arc.length == pytest.approx(math.hypot(2 * math.pi * 5, 3))


def test_extrusion_absolute_relative_and_reset():
    a = parse("M82\nG1 X10 E1 F1200\nG1 X20 E2.5\nG92 E0\nG1 X30 E0.5\n")
    assert [m.e for m in a.moves] == pytest.approx([1, 1.5, 0.5])
    b = parse("M83\nG1 X10 E1 F1200\nG1 X20 E1.5\nG1 E-0.8\n")
    assert [m.e for m in b.moves] == pytest.approx([1, 1.5, -0.8])


# --- issues -------------------------------------------------------------------------

def kinds(text, **kw):
    return [i.kind for i in check(text, M, **kw).issues]


def test_issue_detection():
    assert kinds("G1 X10\n") == ["no-feed"]
    assert kinds("G0 X0 Y10\nG2 X10 Y0 I0 J-9 F600\n") == ["arc-radius"]
    assert kinds("G0 X0 Y0\nG2 X10 Y0 R2 F600\n") == ["arc-radius"]
    assert kinds("G0 Z-1\nG0 X10\n") == ["rapid-in-material"]
    assert kinds("G0 Z-1\nG0 X10\n", stock_top=None) == []
    assert kinds("G1 X10 F9000\n") == ["feed-limit"]
    assert kinds("G1 X300 F600\n", envelope=Envelope(x=(0, 200))) == ["out-of-bounds"]
    assert kinds("G0 X0 Y0\nG2 X0 Y0 I0 J-50 F600\n", envelope=Envelope(y=(-80, 80))) == ["out-of-bounds"]
    assert kinds("G18\nG2 X10 Z0 I5 F600\n") == ["plane"]
    assert kinds("G20\nG1 X1 F10\nG21\n") == ["mixed-units"]
    assert kinds("G1 X1 F100\nG68 X0\nM999\n") == ["unsupported", "unsupported"]
    assert kinds("X10 Y10\n") == ["no-motion-mode"]


def test_clean_program_has_no_issues():
    assert kinds("G21 G90 G17\nG0 Z5\nG0 X0 Y0\nG1 Z-1 F200\nG1 X10 F600\nG3 X20 Y0 I5 J0\nG0 Z5\nM5\nM30\n") == []


# --- planner ------------------------------------------------------------------------

def test_long_line_is_a_trapezoid():
    v, a, L = 6000 / 60, 500.0, 200.0
    p = plan(parse(f"G1 X{L} F6000\n"), M)
    assert p.time == pytest.approx(L / v + v / a)           # accelerate + cruise + decelerate
    assert p.naive == pytest.approx(L / v)


def test_short_line_is_a_triangle():
    a, L = 500.0, 2.0
    p = plan(parse(f"G1 X{L} F6000\n"), M)
    assert p.time == pytest.approx(2 * math.sqrt(L / a))


def test_collinear_pieces_cost_nothing():
    one = plan(parse("G1 X100 F3000\n"), M).time
    ten = plan(parse("G1 F3000\n" + "".join(f"G1 X{10 * k}\n" for k in range(1, 11))), M).time
    assert ten == pytest.approx(one)


def test_reversal_stops_the_machine():
    back = plan(parse("G1 X50 F3000\nG1 X0\n"), M).time
    single = plan(parse("G1 X50 F3000\n"), M).time
    assert back == pytest.approx(2 * single)


def test_dwell_stops_and_adds_time():
    p = plan(parse("G1 X50 F3000\nG4 P1500\nG1 X100\n"), M)
    q = plan(parse("G1 X50 F3000\n"), M)
    assert p.time == pytest.approx(2 * q.time + 1.5)
    assert p.naive == pytest.approx(2 * q.naive + 1.5)


def test_junction_speed_grows_as_the_corner_opens():
    a, d = 500.0, 0.01
    speeds = [junction_speed((1, 0, 0), (math.cos(t), math.sin(t), 0), a, d) for t in (2.5, 1.6, 0.8, 0.2)]
    assert speeds == sorted(speeds)
    # 90 degrees: sin(theta/2) with theta = 90 deg between -u0 and u1
    s = math.sin(math.radians(45))
    assert junction_speed((1, 0, 0), (0, 1, 0), a, d) == pytest.approx(math.sqrt(a * d * s / (1 - s)))
    assert junction_speed((1, 0, 0), (-1, 0, 0), a, d) == 0
    assert junction_speed((1, 0, 0), (1, 0, 0), a, d) == math.inf


def test_segment_time_limits():
    assert segment_time(100, 50, 50, 50, 500) == pytest.approx(2.0)          # pure cruise
    assert segment_time(10, 0, 100, 1e9, 500) == pytest.approx(math.sqrt(2 * 10 / 500), rel=1e-6)


def reference_time(prog, mc, pieces=400):
    """An independent check: speed limits sampled on a fine grid along the path,
    forward/backward acceleration sweeps on the grid, t = sum 2 ds / (v0 + v1)."""
    p = plan(prog, mc)
    segs = p.segments
    ds, vmax = [], []        # per node: limit; per piece: length
    limits = [0.0]
    for i, s in enumerate(segs):
        for k in range(pieces):
            ds.append(s.length / pieces)
            last = k == pieces - 1
            if not last:
                limits.append(s.v_nom)
            elif i == len(segs) - 1 or s.stop_after:
                limits.append(0.0)
            else:
                n = segs[i + 1]
                limits.append(min(junction_speed(s.unit, n.unit, mc.accel, mc.junction_deviation), s.v_nom, n.v_nom))
            vmax.append(s.v_nom)
    v = limits[:]
    for i in range(len(ds) - 1, -1, -1):
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * mc.accel * ds[i]))
    for i in range(len(ds)):
        v[i + 1] = min(v[i + 1], math.sqrt(v[i] ** 2 + 2 * mc.accel * ds[i]))
    t = sum(2 * d / (v[i] + v[i + 1]) for i, d in enumerate(ds))
    return t + p.dwell + p.extrude_only, p.time


def test_planner_matches_a_brute_force_profile_on_random_paths():
    rng = random.Random(4)
    for _ in range(25):
        lines = ["G90 G21"]
        for _ in range(rng.randint(2, 12)):
            lines.append(f"G1 X{rng.uniform(-40, 40):.3f} Y{rng.uniform(-40, 40):.3f} F{rng.choice([600, 1500, 3000, 6000])}")
            if rng.random() < 0.2:
                lines.append("G4 P200")
        ref, t = reference_time(parse("\n".join(lines)), M)
        assert t == pytest.approx(ref, rel=2e-3)


def test_arcs_are_slower_than_naive_at_high_feed():
    p = plan(parse("G0 X5 Y0\nG3 X5 Y0 I-5 J0 F6000\n"), M)
    assert p.time > p.naive * 1.2       # 5 mm radius at 100 mm/s: the chords' corners limit the speed


def test_speed_profile_never_exceeds_the_feed():
    p = plan(parse("G1 X10 F3000\nG1 Y10\nG1 X0 F6000\nG1 Y0\n"), M)
    prof = speed_profile(p, M.accel)
    assert prof[-1][1] == pytest.approx(0) and max(v for _, v in prof) <= 100 + 1e-9
    assert prof[-1][0] == pytest.approx(40)


def test_report_summary():
    r = check("G0 X0 Y0 Z5\nG1 Z-1 F300\nG1 X20 F600\nG2 X20 Y0 I-10 J0\nG0 Z5\n", M)
    assert r.bbox_cut == pytest.approx((0, -10, -1, 20, 10, 5), abs=1e-3)
    assert r.arcs == 1 and r.counts == {"rapid": 2, "feed": 2, "arc": 1}
    assert r.plan.feed_length == pytest.approx(6 + 20 + 2 * math.pi * 10)


def test_examples_run_clean():
    from pathlib import Path
    ex = Path(__file__).resolve().parent.parent / "examples"
    r = check((ex / "bracket.nc").read_text(), M, envelope=Envelope((0, 300), (0, 200), (-20, 50)))
    assert r.ok, r.issues
    r = check((ex / "cube.gcode").read_text(), Machine(accel=1000, rapid=9000, max_feed=12000), stock_top=None)
    assert r.ok, r.issues
    assert r.layers == 100 and r.extrusion > 0
    r = check((ex / "gear.nc").read_text(), Machine(accel=500, rapid=6000, max_feed=6000))
    assert r.ok and r.plan.time > 2 * r.plan.naive      # the tooth corners dominate


# --- what real files contain besides plain moves ---------------------------------------

def kinds(text, **kw):
    return [i.kind for i in check(text, M, **kw).issues]


def test_a_semicolon_inside_parentheses_does_not_end_the_line():
    assert [m.end[0] for m in parse("(a; b) G1 X10 F100\n").moves] == [10.0]
    assert parse("G1 F100 (never closed X10\n").moves == []


def test_printer_settings_with_axis_letters_are_not_moves():
    r = check("M201 X500 Y500 Z100 E5000\nM203 X200 Y200\nG28\nG1 X10 F600\nM205 X8 Y8\nM117 Layer X40\n", M)
    assert r.issues == []
    assert r.program.moves[-1].end == (10.0, 0.0, 0.0)
    assert parse("G1 F100\nM8 X3\n").moves[-1].end[0] == 3.0          # a mill's M8 may share the line


def test_macros_and_expressions_are_reported_and_skipped():
    r = check("G0 Z5\n#1=5\nG1 X[#1+2] Y5 F100\n", M)
    assert [(i.kind, i.line) for i in r.issues] == [("unsupported", 2)]
    assert r.program.moves[-1].end == (0.0, 0.0, 5.0)
    r = check("START_PRINT BED_TEMP=60\nEXCLUDE_OBJECT_START NAME=a1\nG1 X1 F100\n", M)
    assert [i.message.split()[0] for i in r.issues] == ["START_PRINT"]


def test_canned_cycle_visits_the_holes_above_the_stock():
    r = check("G0 Z5\nG0 X0 Y0\nG98 G81 X10 Y10 Z-5 R2 F100\nX20\nG80\nG0 X0\n", M)
    assert [i.kind for i in r.issues] == ["unsupported"]              # not "rapid-in-material"
    assert [m.end for m in r.program.moves[1:]] == [(10.0, 10.0, 5.0), (20.0, 10.0, 5.0), (0.0, 10.0, 5.0)]
    low = parse("G1 Z-1 F100\nG81 X10 Z-5 R2\n")                      # below R: up to R first
    assert [m.end for m in low.moves[1:]] == [(0.0, 0.0, 2.0), (10.0, 0.0, 2.0)]


def test_g80_cancels_the_motion_mode():
    assert kinds("G0 X1 Z5\nG80\nX5\n") == ["no-motion-mode"]


def test_probing_and_offset_lines_do_not_move_the_tool():
    r = check("G0 X50 Y50 Z5\nG38.2 Z-20 F50\nG10 L20 P1 X0 Y0 Z0\nG0 X40\n", M)
    assert [i.kind for i in r.issues] == ["unsupported", "unsupported"]
    assert r.program.moves[-1].start == (50.0, 50.0, 5.0)


def test_dwell_with_a_decimal_point_is_in_seconds():
    assert [m.dwell for m in parse("G4 P500\nG4 P0.5\nG4 S2\n").moves] == [0.5, 0.5, 2.0]


def test_absolute_arc_centres():
    a = parse("G0 X10\nG90.1\nG3 X-10 Y0 I0 J0 F100\n")
    b = parse("G0 X10\nG3 X-10 Y0 I-10 J0 F100\n")
    assert a.issues == [] and a.moves[-1].center == b.moves[-1].center == (0.0, 0.0)


def test_a_number_that_cannot_be_real_is_reported_and_skipped():
    for bad in ("9" * 400, "99999999999999", "-20000000"):
        r = check(f"G21 G90\nG1 X10 F600\nG1 X{bad}\nG2 X20 Y0 I{bad} J0\nM{bad}\nG1 X20")
        assert [(i.kind, i.line) for i in r.issues] == [("number", 3), ("number", 4), ("number", 5)]
        assert r.plan.feed_length == pytest.approx(20)


def test_a_huge_arc_does_not_make_millions_of_chords():
    r = check("G21 G90\nG2 X10 Y0 I9999999 J0 F600\n")
    assert len(r.plan.segments) <= 3000
