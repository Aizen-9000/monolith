#!/usr/bin/env python3
"""Direct tests for p12-gantry-sim Stage 2 simulator (SPEC Sections 3.1-3.5).

Every expected number below is calculated by hand and shown in the comment
next to the check. Expected values are not computed by calling the code under
test.

Run: python tests/sim/test_sim.py
"""

import ast
import dataclasses
import math
import sys
from fractions import Fraction
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim import model, params, scan, target
from sim import sensor as sensor_mod
from sim import truth

S = Fraction(25, 10000)      # 0.0025 mm per step
BX = Fraction(80, 1000)      # 0.080 mm
BY = Fraction(60, 1000)      # 0.060 mm
V_ST = Fraction(1600)        # 1600 steps/s
A_ST = Fraction(4000)        # 4000 steps/s^2


def eq(actual, expected, label=""):
    if actual != expected:
        raise AssertionError(f"{label}\n  expected: {expected!r}\n  actual:   {actual!r}")


def close(actual, expected, tol=1e-12, label=""):
    if abs(actual - expected) > tol:
        raise AssertionError(f"{label}\n  expected: {expected!r} +/- {tol}\n  actual:   {actual!r}")


def make_rising(D, cadence_us=625, start_us=0, start_count=0, direction=1, times=None):
    """RisingEdge list for a line move of D steps, numbered 1..D from its start."""
    if times is None:
        times = [start_us + (j + 1) * cadence_us for j in range(D)]
    rising = []
    count = start_count
    for j in range(D):
        count += direction
        rising.append(scan.RisingEdge(times[j], count, direction))
    return rising


def make_axis_edges(directions, start_us=1000, cadence_us=1000):
    """EDGES tuples (seq, time_us, signal, level, direction) for STEP pulses.

    STEP rising edge carries direction +1/-1; STEP low and DIR edges carry
    direction 0. A DIR edge is inserted when the commanded direction changes.
    """
    edges = []
    seq = 0
    t = start_us
    cur_dir = 0
    for d in directions:
        if d != cur_dir:
            # DIR level 0 = positive direction, 1 = negative direction.
            edges.append((seq, t, "DIR", 1 if d < 0 else 0, 0))
            seq += 1
            cur_dir = d
        edges.append((seq, t, "STEP", 1, d))
        seq += 1
        edges.append((seq, t + cadence_us // 2, "STEP", 0, 0))
        seq += 1
        t += cadence_us
    return edges


# ---------------------------------------------------------------------------
# (a) Play steady state = -b/2 * sigma in both directions.
# ---------------------------------------------------------------------------
def test_play_steady_state():
    b = BX
    # b/2 = 0.080/2 = 0.040 mm.
    half = Fraction(40, 1000)
    # Positive direction from the origin q0 = 0. q = g - b/2 when
    # g - q0 > b/2, that is g > 0.040. Several approach distances g = d.
    for d in (Fraction(41, 1000), Fraction(80, 1000), Fraction(160, 1000),
              Fraction(500, 1000), Fraction(1)):
        q = model.play_update(d, b, Fraction(0))
        # Hand: q = d - 0.040 = d - b/2 * (+1).
        eq(q, d - half, f"positive approach d={d}")
    # Negative direction. Start settled at g1 = 1.000 with q1 = 1.000 - 0.040
    # = 0.960. Move down to g2 = g1 - dist; steady state needs dist > b =
    # 0.080 (e = g2 - q1 = -dist + 0.040 < -0.040). Then q = g2 + b/2.
    g1 = Fraction(1)
    q1 = g1 - half                      # 0.960
    for dist in (Fraction(81, 1000), Fraction(160, 1000), Fraction(500, 1000),
                 Fraction(1)):
        g2 = g1 - dist
        q2 = model.play_update(g2, b, q1)
        # Hand: q2 = g2 + 0.040 = g2 - b/2 * (-1), sigma = -1.
        eq(q2, g2 + half, f"negative approach dist={dist}")
        # Offset from the guide coordinate is exactly -b/2 * sigma.
        eq(q2 - g2, -half * (-1), f"offset negative dist={dist}")
        eq(q1 - g1, -half * (+1), "offset positive")


# ---------------------------------------------------------------------------
# (b) No jump of b at reversal; true position continuous across the DIR edge.
# ---------------------------------------------------------------------------
def test_play_continuity_at_reversal():
    # 40 steps +X then 40 steps -X, zero periodic table, T = 20 C:
    # k_x(20) = +400e-6, step = 1.0004 * 0.0025 = 0.002501 mm.
    directions = [1] * 40 + [-1] * 40
    edges = make_axis_edges(directions)
    traj = model.edge_stream_to_carriage(edges, "x", params.ZERO_TABLES)
    eq(len(traj), 80, "rising edge count")
    q = [r["q_mech"] for r in traj]
    g = [1.0004 * 0.0025 * r["count"] for r in traj]
    step = 1.0004 * 0.0025  # 0.002501 mm
    # After 40 positive steps: g = 0.002501*40 = 0.100040;
    # q = g - 0.040 = 0.060040.
    close(q[39], 0.060040, label="q after 40 + steps")
    # First negative step (step 41, n=39, g = 0.002501*39 = 0.097539):
    # e = 0.097539 - 0.060040 = 0.037499, inside [-0.040, +0.040], so q holds.
    close(q[40], 0.060040, label="q held on first - step")
    # Continuity: every consecutive change is at most one step (0.002501).
    # A jump of b = 0.080 would be far larger.
    max_jump = max(abs(q[i + 1] - q[i]) for i in range(79))
    if max_jump > step + 1e-12:
        raise AssertionError(f"jump at reversal: {max_jump} > step {step}")
    # Take-up ends at n = 8 (step 72): g = 0.002501*8 = 0.020008;
    # e = 0.020008 - 0.060040 = -0.040032 < -0.040, so q = 0.020008 + 0.040
    # = 0.060008. At n = 9 (step 71) e = 0.022509 - 0.060040 = -0.037531,
    # so q still holds at 0.060040.
    close(q[70], 0.060040, label="q at step 71 (n=9)")
    close(q[71], 0.060008, label="q at step 72 (n=8)")
    # Final step n = 0: q = g + b/2 = 0 + 0.040 = 0.040 (sigma = -1).
    close(q[79], 0.040000, label="q at step 80 (n=0)")
    # Steady-state offsets equal -b/2 sigma at the samples.
    close(q[39] - g[39], -0.040, label="offset at end of + travel")
    close(q[79] - g[79], +0.040, label="offset at end of - travel")
    # The DIR edge changes direction only; carriage position at the DIR edge
    # equals the position just before it (no position event on a DIR edge).
    eq([r["time_us"] for r in traj][40] - [r["time_us"] for r in traj][39],
       1000, "DIR edge inserts no rising-step position event")


# ---------------------------------------------------------------------------
# (c) Periodic index and table.
# ---------------------------------------------------------------------------
def test_periodic_index():
    eq(model.periodic_index(0), 0, "index 0")
    eq(model.periodic_index(1), 1, "index 1")
    eq(model.periodic_index(3199), 3199, "index 3199")
    eq(model.periodic_index(3200), 0, "index 3200")
    eq(model.periodic_index(-1), 3199, "index -1")
    eq(model.periodic_index(-3200), 0, "index -3200")
    eq(model.periodic_index(-3201), 3199, "index -3201")
    eq(model.periodic_index(3200 * 1000 + 5), 5, "index large")
    px = model.periodic_table("x")
    py = model.periodic_table("y")
    eq(len(px), 3200, "table length")
    # Hand values:
    # p_x[0] = 0.012 sin(0.3) + 0.008 sin(1.1)
    #        = 0.012*0.2955202066613396 + 0.008*0.8912073600614354
    #        = 0.003546242479936075 + 0.007129658880491483
    #        = 0.010675901360427557 mm.
    close(px[0], 0.010675901360427557, label="p_x[0]")
    # p_x[1] = 0.012 sin(2 pi/3200 + 0.3) + 0.008 sin(2 pi/64 + 1.1)
    #        = 0.012*0.2974736495 + 0.008*0.8912073601
    #        = 0.0035696838 + 0.0071296589 = 0.0110197544 mm.
    close(px[1], 0.011019754396996371, label="p_x[1]")
    # p_x[3199] = 0.012 sin(-2 pi/3200 + 0.3) + 0.008 sin(-2 pi/64 + 1.1)
    #           = 0.012*0.2935624357 + 0.008*0.8906319780
    #           = 0.0035227492 + 0.0071250558 = 0.0102633721 mm.
    close(px[3199], 0.010263372139497004, label="p_x[3199]")
    # p_y[0] = 0.010 sin(1.7) + 0.007 sin(-0.4)
    #        = 0.010*0.9916648104524686 + 0.007*(-0.3894183423086505)
    #        = 0.0099166481045 - 0.0027259283962 = 0.0071907197084 mm.
    close(py[0], 0.007190719708364132, label="p_y[0]")
    close(py[1], 0.007833255181577417, label="p_y[1]")
    close(py[3199], 0.006574398183967841, label="p_y[3199]")
    # Wrap: p[n] == p[n mod 3200] for negative, zero, and large n.
    for n in (-5000, -3201, -3200, -1, 0, 1, 3199, 3200, 3201, 999999):
        idx = model.periodic_index(n)
        eq(idx, n % 3200, f"index of {n}")
        eq(px[idx], px[n % 3200], f"p_x wrap {n}")
        eq(py[idx], py[n % 3200], f"p_y wrap {n}")
    eq(px[model.periodic_index(3200)], px[0], "p_x[3200] == p_x[0]")
    eq(px[model.periodic_index(-1)], px[3199], "p_x[-1] == p_x[3199]")
    eq(px[model.periodic_index(-1)] < px[0], True, "3199 differs from 0")


# ---------------------------------------------------------------------------
# (d) Scale and thermal x_true at T0 and T0 + 10 K.
# ---------------------------------------------------------------------------
def test_scale_thermal():
    p = params.ZERO_TABLES
    # k_x(20) = +400e-6; k_x(30) = 400e-6 + 14e-6*(30-20) = 540e-6.
    eq(model.scale_k("x", 20, p), Fraction(400, 1000000), "k_x(20)")
    eq(model.scale_k("x", 30, p), Fraction(540, 1000000), "k_x(30)")
    eq(model.scale_k("x", 25, p), Fraction(470, 1000000), "k_x(25)")
    # k_y(20) = -250e-6; k_y(30) = -250e-6 + 140e-6 = -110e-6.
    eq(model.scale_k("y", 20, p), Fraction(-250, 1000000), "k_y(20)")
    eq(model.scale_k("y", 30, p), Fraction(-110, 1000000), "k_y(30)")
    # n = 4000 steps -> x_cmd = y_cmd = 4000*0.0025 = 10.0 mm.
    # T = 20 C: g_x = 1.0004*10 = 10.004; g_y = 0.99975*10 = 9.9975.
    close(model.guide(4000, "x", p, 20), 10.004, label="g_x(20)")
    close(model.guide(4000, "y", p, 20), 9.9975, label="g_y(20)")
    # T = 30 C: g_x = 1.00054*10 = 10.0054; g_y = 0.99989*10 = 9.9989.
    close(model.guide(4000, "x", p, 30), 10.0054, label="g_x(30)")
    close(model.guide(4000, "y", p, 30), 9.9989, label="g_y(30)")
    # Settled play: +X gives q_x = g_x - 0.040; -Y gives q_y = g_y + 0.030.
    # Skew: x = q_x - sin(1e-3) q_y, y = cos(1e-3) q_y;
    # sin(1e-3) = 0.0009999998333333417, cos(1e-3) = 0.9999995000000417.
    # T = 20: q_x = 9.964, q_y = 10.0275.
    #   x = 9.964 - 0.0009999998333333417*10.0275 = 9.953972501671250
    #   y = 0.9999995000000417*10.0275 = 10.027494986250417.
    qx20 = 10.004 - 0.040
    qy20 = 9.9975 + 0.030
    close(qx20, 9.964, label="q_x(20)")
    close(qy20, 10.0275, label="q_y(20)")
    xc, yc = model.carriage_position(qx20, qy20, p)
    close(xc, 9.95397250167125, label="x_true carriage T=20")
    close(yc, 10.027494986250417, label="y_true carriage T=20")
    # T = 30: q_x = 10.0054 - 0.040 = 9.9654; q_y = 9.9989 + 0.030 = 10.0289.
    #   x = 9.9654 - 0.0009999998333333417*10.0289 = 9.955371101671483
    #   y = 0.9999995000000417*10.0289 = 10.028894985550416.
    qx30 = 10.0054 - 0.040
    qy30 = 9.9989 + 0.030
    close(qx30, 9.9654, label="q_x(30)")
    close(qy30, 10.0289, label="q_y(30)")
    xc30, yc30 = model.carriage_position(qx30, qy30, p)
    close(xc30, 9.955371101671483, label="x_true carriage T=30")
    close(yc30, 10.028894985550416, label="y_true carriage T=30")
    # Sensor position adds d_x = +0.30, d_y = +0.20 mm.
    xs, ys = model.sensor_position(xc, yc, p)
    close(xs, 9.95397250167125 + 0.30, label="x_true sensor T=20")
    close(ys, 10.027494986250417 + 0.20, label="y_true sensor T=20")


# ---------------------------------------------------------------------------
# (e) Exact sine/cosine skew vs first-order matrix, sign for positive epsilon.
# ---------------------------------------------------------------------------
def test_skew_exact():
    eps = Fraction(1, 1000)
    u, w = 10.0, 5.0
    x, y = model.apply_skew(u, w, eps)
    # sin(1e-3) = 0.0009999998333333417, cos(1e-3) = 0.9999995000000417.
    # x = 10 - 0.0009999998333333417*5 = 9.995000000833333.
    # y = 0.9999995000000417*5 = 4.999997500000209.
    close(x, 9.995000000833333, label="exact x")
    close(y, 4.999997500000209, label="exact y")
    # First-order matrix (u - epsilon*w, w): x1 = 10 - 0.001*5 = 9.995.
    x1, y1 = u - 0.001 * w, w
    close(x1, 9.995, label="first-order x")
    eq(y1, 5.0, "first-order y")
    # The exact x is larger than the first-order x by
    # (0.001 - sin(0.001))*5 = 1.66666658e-10*5 = 8.3333e-10 mm.
    close(x - x1, 8.333334022836425e-10, tol=1e-18, label="exact - first order")
    # Sign for positive epsilon: Y leans toward negative X, so for w = +5 the
    # exact x is below u = 10, and y is below w = 5.
    eq(x < u, True, "positive epsilon shifts x below u")
    eq(y < w, True, "cosine reduces y")
    eq(x != x1, True, "truth is exact matrix, not first-order")


# ---------------------------------------------------------------------------
# (f) v*delta_t shifts X only, Y unchanged.
# ---------------------------------------------------------------------------
def test_timing_shift():
    p = params.ZERO_TABLES
    u_mech, w_mech = 5.0, 3.0
    # delta_t = 1.5 ms = 0.0015 s. v = +4.0 mm/s -> v*delta_t = 0.006 mm.
    x0, y0 = model.carriage_position(u_mech, w_mech, p, v_x=0)
    xp, yp = model.carriage_position(u_mech, w_mech, p, v_x=4.0)
    xn, yn = model.carriage_position(u_mech, w_mech, p, v_x=-4.0)
    # w is unchanged, so delta x = delta u = +0.006 exactly; cos(eps)
    # multiplies only w, so delta y = 0 exactly.
    close(xp - x0, 0.006, tol=1e-15, label="+v shift X")
    eq(yp, y0, "+v leaves Y unchanged")
    close(xn - x0, -0.006, tol=1e-15, label="-v shift X")
    eq(yn, y0, "-v leaves Y unchanged")
    # Hand values: x0 = 5 - 0.0009999998333333417*3 = 4.9970000005;
    # xp = x0 + 0.006 = 5.0030000005; y0 = 0.9999995000000417*3 = 2.999998500000125.
    close(x0, 4.9970000005, tol=1e-9, label="x0")
    close(xp, 5.0030000005, tol=1e-9, label="xp")
    close(y0, 2.999998500000125, label="y0")


# ---------------------------------------------------------------------------
# (g) Seed policy: same seed bit-identical, different seed changes only noise.
# ---------------------------------------------------------------------------
def test_seed_policy():
    # Stream seeds (SHA-256 first 8 bytes, top bit cleared):
    # "1234:sensor_noise" -> 7986755349302172171
    # "1234:residual_x"   -> 412393454517567050
    # "1235:sensor_noise" -> 3070764268250146270
    eq(truth.stream_seed(1234, "sensor_noise"), 7986755349302172171, "seed sensor_noise")
    eq(truth.stream_seed(1234, "residual_x"), 412393454517567050, "seed residual_x")
    eq(truth.stream_seed(1235, "sensor_noise"), 3070764268250146270, "seed 1235")
    # Same seed and label: bit-identical stream.
    a = truth.stream_rng(1234, "sensor_noise")
    b = truth.stream_rng(1234, "sensor_noise")
    va = a.normal(0.0, 0.01, 8)
    vb = b.normal(0.0, 0.01, 8)
    eq(va.tobytes() == vb.tobytes(), True, "same seed bit-identical")
    # Different label: independent stream.
    c = truth.stream_rng(1234, "residual_x")
    vc = c.normal(0.0, 0.01, 8)
    eq(va.tobytes() == vc.tobytes(), False, "different label differs")
    # Different base seed changes only noise: at a fixed true sensor position
    # the clean convolved value is identical, the noisy reading differs.
    s1 = truth.make_sensor(1234)
    s2 = truth.make_sensor(1234)
    s3 = truth.make_sensor(1235)
    pos = (11.2, 14.0)
    clean = s1.clean(*pos)
    eq(s2.clean(*pos), clean, "clean value same seed")
    eq(s3.clean(*pos), clean, "clean value other seed")
    r1 = s1.read(*pos)
    r2 = s2.read(*pos)
    r3 = s3.read(*pos)
    eq(r1 == r2, True, "same seed identical reading")
    eq(r1 != r3, True, "different seed differs")
    eq(r1 != clean and r3 != clean, True, "reading has noise")
    # Deterministic repeat of a whole read sequence: two fresh sensors with
    # the same base seed give identical readings.
    s4 = truth.make_sensor(1234)
    s5 = truth.make_sensor(1234)
    seq1 = [s4.read(10.0 + 0.25 * i, 12.0) for i in range(5)]
    seq2 = [s5.read(10.0 + 0.25 * i, 12.0) for i in range(5)]
    eq(seq1, seq2, "repeat sequence identical")
    eq(seq1[0] != seq1[1], True, "successive readings draw fresh noise")


# ---------------------------------------------------------------------------
# (h) Hand-made short move: reconstructed true positions vs hand values.
# ---------------------------------------------------------------------------
def test_hand_made_short_move():
    # 20 steps +X then 20 steps -X, 1000 us per step, zero tables, T = 20 C.
    # Step = 1.0004*0.0025 = 0.002501 mm; b_x = 0.080, b_x/2 = 0.040.
    # g(n) = 0.002501 n.
    # n = 1..15: g = 0.002501..0.037515 <= 0.040 -> q stays 0.
    # n = 16: g = 0.040016 > 0.040 -> q = 0.040016 - 0.040 = 0.000016.
    # n = 17: g = 0.042517 -> q = 0.002517.
    # n = 18: g = 0.045018 -> q = 0.005018.
    # n = 19: g = 0.047519 -> q = 0.007519.
    # n = 20: g = 0.050020 -> q = 0.010020.
    # Reverse n = 19..0: e = g - 0.010020 is at most 0.047519 - 0.010020 =
    # 0.037499 and at least 0 - 0.010020 = -0.010020, inside [-0.040, 0.040],
    # so q stays 0.010020 for all 20 reverse steps.
    directions = [1] * 20 + [-1] * 20
    edges = make_axis_edges(directions)
    traj = model.edge_stream_to_carriage(edges, "x", params.ZERO_TABLES)
    eq(len(traj), 40, "rising edge count")
    eq([r["count"] for r in traj], list(range(1, 21)) + list(range(19, -1, -1)),
       "reconstructed counts")
    expected_q = ([0.0] * 15 + [0.000016, 0.002517, 0.005018, 0.007519, 0.010020]
                  + [0.010020] * 20)
    eq(len(expected_q), 40, "expected list length")
    for i, (rec, exp) in enumerate(zip(traj, expected_q)):
        close(rec["q_mech"], exp, label=f"q at step {i + 1}")
    # True carriage over time for the same stream, Y at origin w = 0.
    # At step 10 (0-based index 9, count 10) the central difference sees
    # counts 9 and 11 over 2000 us: v_x = 0.0025*(11-9)/(0.002 s) = 2.5 mm/s.
    # Timing shift = 2.5*0.0015 = 0.00375 mm; q = 0 -> x = 0.00375, y = 0.
    # At the last step (index 39, endpoint) v_x = 0; q = 0.010020 -> x =
    # 0.010020, y = 0.
    tc = model.edge_stream_to_true_carriage(edges, [], params.ZERO_TABLES)
    eq(len(tc), 40, "true carriage event count")
    close(tc[9]["x_carriage"], 0.00375, label="x carriage at step 10")
    eq(tc[9]["y_carriage"], 0.0, "y carriage at step 10")
    close(tc[39]["x_carriage"], 0.010020, label="x carriage at last step")
    eq(tc[39]["y_carriage"], 0.0, "y carriage at last step")
    # Direct carriage formula with v_x = 2.5 mm/s at q = 0.010020:
    # x = 0.010020 + 0.00375 = 0.013770, y = 0.
    x, y = model.carriage_position(0.010020, 0.0, params.ZERO_TABLES, v_x=Fraction(5, 2))
    close(x, 0.01377, tol=1e-12, label="x carriage with v_x = 2.5")
    eq(y, 0.0, "y carriage with v_x = 2.5")


def test_sensor_finite_spot():
    # Vertical edge of rectangle 1 is at x = 10.3, y = 14.0.
    # At x = 10.1, y = 14.0: distance from the edge is 0.2 mm = 2 sigma.
    # x fraction = Phi((13.7-10.1)/0.1) - Phi((10.3-10.1)/0.1)
    #            = Phi(36) - Phi(2) = 1 - 0.9772498680518209
    #            = 0.0227501319481791.
    # y fraction = Phi(38) - Phi(-36) = 1.
    # convolved value = 1.0 * 0.0227501319481791 * 1 = 0.022750131948.
    close(sensor_mod.spot_value(10.1, 14.0, 0.10), 0.022750131948178653,
          tol=1e-12, label="spot value 0.2 mm from edge")
    eq(target.target_value(10.1, 14.0), 0.0, "point value 0.2 mm from edge")
    # At x = 10.3 (the edge): x fraction = Phi(34) - Phi(0) = 1 - 0.5 = 0.5;
    # convolved value = 0.5; point value at the closed boundary is 1.0.
    close(sensor_mod.spot_value(10.3, 14.0, 0.10), 0.5, tol=1e-12,
          label="half-contrast at edge")
    eq(target.target_value(10.3, 14.0), 1.0, "point value at edge")
    # Far outside: value 0.
    eq(sensor_mod.spot_value(20.0, 20.0, 0.10), 0.0, "outside target")
    # Second rectangle value 0.5 inside at (16.0, 14.0), far from its edges.
    close(sensor_mod.spot_value(16.0, 14.0, 0.10), 0.5, tol=1e-12,
          label="second rectangle value 0.5")
    # Spot smoothing: near the edge the value is between 0 and 1.
    v = sensor_mod.spot_value(10.25, 14.0, 0.10)
    close(v, 1.0 - sensor_mod.norm_cdf((10.3 - 10.25) / 0.10), tol=1e-12,
          label="smoothed value")


def test_observation_truth_split():
    p = params.ZERO_TABLES
    rng_x = truth.stream_rng(p.seed, "residual_x")
    rng_y = truth.stream_rng(p.seed, "residual_y")
    sensor = truth.make_sensor(p.seed)
    obs, tr = truth.sample_point(4000, 4000, 9.964, 10.0275, 4.0, 20,
                                 sensor, rng_x, rng_y, p)
    eq(set(obs.keys()), {"n_x", "n_y", "x_cmd", "y_cmd", "v_x", "reading", "temperature"},
       "observation keys")
    for key in ("x_true_carriage", "y_true_carriage", "x_true_sensor",
                "y_true_sensor", "clean_value", "r_x", "r_y", "noise"):
        eq(key in obs, False, f"observation must not have {key}")
        eq(key in tr, True, f"truth must have {key}")
    close(obs["x_cmd"], 10.0, label="x_cmd")
    close(obs["y_cmd"], 10.0, label="y_cmd")
    # True sensor position = carriage + d: carriage from (d) T = 20,
    # x = 9.95397250167125 + r_x - sin(eps)*(0.030 + r_y)... r_x, r_y are
    # small; check the deterministic part within 5 sigma_r = 0.005 mm.
    close(tr["x_true_sensor"], 9.95397250167125 + 0.30, tol=0.01,
          label="x_true_sensor near hand value")
    close(tr["y_true_sensor"], 10.027494986250417 + 0.20, tol=0.01,
          label="y_true_sensor near hand value")
    close(obs["reading"] - tr["clean_value"], tr["noise"], tol=1e-15,
          label="reading = clean + noise")


# ---------------------------------------------------------------------------
# Params: frozen, defaults, and importer list.
# ---------------------------------------------------------------------------
def test_params_defaults_and_frozen():
    p = params.DEFAULTS
    eq(p.s, Fraction(25, 10000), "s")
    eq(p.n_rev, 3200, "N_rev")
    eq(p.n_elec, 64, "N_elec")
    eq(p.k_x0, Fraction(400, 1000000), "k_x0")
    eq(p.k_y0, Fraction(-250, 1000000), "k_y0")
    eq(p.alpha, Fraction(14, 1000000), "alpha")
    eq(p.T0, Fraction(20), "T0")
    eq(p.T_base, Fraction(20), "T baseline")
    eq(p.T_hot, Fraction(25), "T hot")
    eq(p.epsilon, Fraction(1, 1000), "epsilon")
    eq(p.b_x, Fraction(80, 1000), "b_x")
    eq(p.b_y, Fraction(60, 1000), "b_y")
    eq(p.delta_t, Fraction(15, 10000), "delta_t")
    eq(p.d_x, Fraction(30, 100), "d_x")
    eq(p.d_y, Fraction(20, 100), "d_y")
    eq(p.sigma_r, Fraction(1, 1000), "sigma_r")
    eq(p.sigma_spot, Fraction(1, 10), "sigma_spot")
    eq(p.sigma_sensor, Fraction(1, 100), "sigma_sensor")
    eq(p.n_xmax, 56000, "n_xmax")
    eq(p.n_ymax, 56000, "n_ymax")
    eq(p.seed, 1234, "seed")
    try:
        p.s = Fraction(1)
    except dataclasses.FrozenInstanceError:
        pass
    else:
        raise AssertionError("SimParams is not frozen")
    # Zero tables: every entry 0.
    zx = model.periodic_table("x", params.ZERO_TABLES)
    zy = model.periodic_table("y", params.ZERO_TABLES)
    eq(max(abs(v) for v in zx), 0.0, "zero x table")
    eq(max(abs(v) for v in zy), 0.0, "zero y table")


def test_params_importers():
    """List every sim module that imports sim.params; only truth-side modules may."""
    sim_dir = ROOT / "sim"
    importers = set()
    for path in sorted(sim_dir.glob("*.py")):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom):
                module = node.module or ""
                if module == "params" and node.level >= 1:
                    importers.add(path.stem)
                elif module == "sim.params":
                    importers.add(path.stem)
                elif module == "" and node.level >= 1:
                    # from . import params
                    for alias in node.names:
                        if alias.name == "params":
                            importers.add(path.stem)
            elif isinstance(node, ast.Import):
                for alias in node.names:
                    if alias.name in ("sim.params", "sim"):
                        importers.add(path.stem)
    # Expected importer list: truth-side modules only.
    eq(importers, {"model", "truth", "scan_sim"},
       "modules importing sim.params")
    # Estimator-facing simulator modules must not import params.
    for name in ("scan", "target", "sensor"):
        eq(name in importers, False, f"{name} must not import params")


# ---------------------------------------------------------------------------
# Section 3.5 scan: lead-in/out counts, constant-speed rules, lead-in rule.
# ---------------------------------------------------------------------------
def test_lead_in_out_counts():
    # Baseline: v_st = 1600 steps/s, a_st = 4000 steps/s^2, s = 0.0025 mm,
    # b_x = 0.080 mm.
    # n_acc = 1600^2/(2*4000) = 2560000/8000 = 320.
    # b/s = 0.080/0.0025 = 32.
    # n_in = ceil(320 + 32) = 352; n_out = ceil(320) = 320;
    # n_edge = max(352, 320) = 352; 352 * 0.0025 = 0.88 mm.
    n_acc, n_in, n_out, n_edge = scan.lead_in_out(V_ST, A_ST, S, BX)
    eq(n_acc, Fraction(320), "n_acc")
    eq(n_in, 352, "n_in")
    eq(n_out, 320, "n_out")
    eq(n_edge, 352, "n_edge")
    eq(Fraction(n_edge) * S, Fraction(88, 100), "n_edge in mm")
    # Non-integer example: v_st = 1000, a_st = 3000.
    # n_acc = 1000000/6000 = 500/3 = 166.6667.
    # n_in = ceil(500/3 + 32) = ceil(596/3) = ceil(198.6667) = 199.
    # n_out = ceil(500/3) = 167. n_edge = max(199, 167) = 199.
    n_acc2, n_in2, n_out2, n_edge2 = scan.lead_in_out(1000, 3000, S, BX)
    eq(n_acc2, Fraction(500, 3), "alt n_acc")
    eq(n_in2, 199, "alt n_in")
    eq(n_out2, 167, "alt n_out")
    eq(n_edge2, 199, "alt n_edge")


def test_lead_in_boundary_352_351():
    # Baseline required first-trigger step count = n_acc + b/s = 320 + 32 = 352.
    eq(scan.lead_in_required(V_ST, A_ST, S, BX), Fraction(352), "required count")
    eq(scan.lead_in_error(352, V_ST, A_ST, S, BX), None, "352 accepted")
    err351 = scan.lead_in_error(351, V_ST, A_ST, S, BX)
    eq(err351 is not None, True, "351 rejected")
    for token in ("LEAD-IN", "351", "352", "n_acc + b/s", "no sample stored"):
        eq(token in err351, True, f"error text has {token!r}: {err351}")
    # Edge stream: 8000-step +X line move, 625 us per step (4 mm/s).
    rising = make_rising(8000, cadence_us=625)
    # First trigger at step 352: accepted, lead-in exact boundary.
    res = scan.evaluate_line(rising, [352, 600, 1000], V_ST, A_ST, S, BX)
    eq(res.error, None, "line at 352 accepted")
    eq(len(res.samples), 3, "three samples stored")
    eq(res.samples[0].step_index, 352, "first sample step index")
    eq(res.samples[0].count, 352, "first sample count")
    eq(res.samples[0].time_us, 625 * 352, "first sample time")
    # v_x = s*(count[353]-count[351])/(t[353]-t[351])
    #     = 0.0025*(354-352)/(0.00125 s) = 0.005/0.00125 = 4 mm/s.
    eq(res.samples[0].v_x, Fraction(4), "v_x at 625 us per step")
    # First trigger at step 351: lead-in fails, no sample stored.
    res351 = scan.evaluate_line(rising, [351, 600], V_ST, A_ST, S, BX)
    eq(res351.samples, (), "no samples at 351")
    eq(res351.error is not None, True, "error at 351")
    for token in ("LEAD-IN", "351", "352", "no sample stored"):
        eq(token in res351.error, True, f"351 error text has {token!r}")
    # Two-line scan: line 0 valid (first trigger 352), line 1 first trigger
    # 351. The whole scan fails and NO sample is stored from any line.
    res2 = scan.evaluate_scan(
        [(rising, [352, 600], 1), (rising, [351, 600], 1)], V_ST, A_ST, S, BX)
    eq(res2.samples, (), "scan at 351 stores no sample")
    eq(res2.error is not None, True, "scan error")
    eq("line 1" in res2.error and "LEAD-IN" in res2.error, True,
       f"scan error names line 1 and lead-in: {res2.error}")


def test_constant_speed_plan_rule_boundary():
    # n_acc = floor(1600^2/(2*4000)) = floor(320) = 320.
    # D = 8000; plan range [n_acc+1, D-n_acc] = [321, 7680].
    D = 8000
    eq(scan.plan_rule_ok(400, 399, 401, D, V_ST, A_ST), True, "interior accepted")
    # Trigger at n_acc = 320: n_k and n_prev = 319 are below 321 -> plan rejects.
    eq(scan.plan_rule_ok(320, 319, 321, D, V_ST, A_ST), False, "index n_acc rejected")
    # Trigger at n_acc + 1 = 321: n_prev = 320 is below 321 -> plan rejects.
    eq(scan.plan_rule_ok(321, 320, 322, D, V_ST, A_ST), False, "index n_acc+1 rejected")
    # Trigger at n_acc + 2 = 322: neighbours 321, 322, 323 in range -> accepted.
    eq(scan.plan_rule_ok(322, 321, 323, D, V_ST, A_ST), True, "index n_acc+2 accepted")
    # Upper boundary: 7679 has neighbours 7678, 7680 -> accepted;
    # 7680 has neighbour 7681 > 7680 -> rejected.
    eq(scan.plan_rule_ok(7679, 7678, 7680, D, V_ST, A_ST), True, "upper interior")
    eq(scan.plan_rule_ok(7680, 7679, 7681, D, V_ST, A_ST), False, "upper boundary +1")
    # Direct rule checks with equal adjacent intervals (edge rule accepts).
    # Hand: interval 1 = 1000000 - 999375 = 625 us; interval 2 =
    # 1000625 - 1000000 = 625 us; difference 0 <= 2 us.
    # Trigger at index n_acc = 320 (neighbours 319, 321): plan rejects,
    # edge accepts -> inconsistency with a report.
    chk320 = scan.constant_speed_check(320, 319, 321, D,
                                       999375, 1000000, 1000625, V_ST, A_ST)
    eq((chk320.plan_ok, chk320.edge_ok, chk320.accepted, chk320.inconsistency),
       (False, True, False, True), "n_acc: plan rejects, edge accepts")
    eq("INCONSISTENCY" in chk320.error, True, f"n_acc error: {chk320.error}")
    # Trigger at index n_acc + 1 = 321 (neighbours 320, 322): 320 < 321, so
    # the plan rejects. This check kills the "range start n_acc" mutant,
    # which would accept 321 because 320, 321, 322 would be in [320, 7680].
    chk321 = scan.constant_speed_check(321, 320, 322, D,
                                       1000000, 1000625, 1001250, V_ST, A_ST)
    eq((chk321.plan_ok, chk321.edge_ok, chk321.accepted, chk321.inconsistency),
       (False, True, False, True), "n_acc+1: plan rejects, edge accepts")
    eq("INCONSISTENCY" in chk321.error, True, f"n_acc+1 error: {chk321.error}")
    # Trigger at index n_acc + 2 = 322 (neighbours 321, 323): both rules
    # accept. v_x at 625 us per step: 0.0025*(323-321)/(0.00125 s)
    # = 0.005/0.00125 = 4 mm/s.
    chk322 = scan.constant_speed_check(322, 321, 323, D,
                                       1000625, 1001250, 1001875, V_ST, A_ST)
    eq((chk322.plan_ok, chk322.edge_ok, chk322.accepted, chk322.inconsistency),
       (True, True, True, False), "n_acc+2: both accept")
    # Through the edge stream: a trigger at 322 can only be reached after a
    # valid lead-in first trigger (>= 352), so the stream test uses the lead-in
    # boundary 352 as the first trigger. 352 and 400 accepted; v_x at 625 us
    # per step is 4 mm/s.
    rising = make_rising(D, cadence_us=625)
    r_ok = scan.evaluate_line(rising, [352, 400], V_ST, A_ST, S, BX)
    eq(r_ok.error, None, "352 and 400 accepted")
    eq(len(r_ok.samples), 2, "two samples")
    eq(r_ok.samples[1].v_x, Fraction(4), "v_x at 625 us per step")
    # Upper boundary through the stream: 7679 accepted; 7680 plan rejects,
    # edge accepts -> inconsistency.
    r7679 = scan.evaluate_line(rising, [7679], V_ST, A_ST, S, BX)
    eq(r7679.error, None, "7679 accepted")
    r7680 = scan.evaluate_line(rising, [7680], V_ST, A_ST, S, BX)
    eq(r7680.samples, (), "7680 rejected")
    eq(r7680.inconsistency, True, "7680 is an inconsistency")


def test_constant_speed_edge_rule_boundary():
    # Adjacent edge intervals around the trigger at step 401 (0-based k=400):
    # base times 400000, 401000, 402000 us -> intervals 1000, 1000, diff 0.
    eq(scan.edge_rule_ok(400000, 401000, 402000), True, "diff 0 accepted")
    # Times 400000, 401002, 402000: intervals 1002, 998, diff 4 -> reject.
    eq(scan.edge_rule_ok(400000, 401002, 402000), False, "diff 4 rejected")
    # Times 400000, 401000, 402002: intervals 1000, 1002, diff 2 -> accepted
    # (limit is at most 2 us).
    eq(scan.edge_rule_ok(400000, 401000, 402002), True, "diff 2 accepted")
    # Times 400000, 401000, 402003: intervals 1000, 1003, diff 3 -> rejected.
    # This check kills the "edge rule widened to 3 us" mutant.
    eq(scan.edge_rule_ok(400000, 401000, 402003), False, "diff 3 rejected")
    # Same through the edge stream. Trigger at step 401, D = 8000.
    D = 8000
    def times_with(delta_at_400):
        t = [1000 * (j + 1) for j in range(D)]
        t[400] = 401000 + delta_at_400
        return t
    # Intervals at k=400: (t400-t399) = 1000+delta, (t401-t400) = 1000-delta.
    # delta = 1 -> diff 2 -> accepted.
    t1 = times_with(1)
    r1 = scan.evaluate_line(make_rising(D, times=t1), [401], V_ST, A_ST, S, BX)
    eq(r1.error, None, "delta 1 accepted")
    eq(len(r1.samples), 1, "delta 1 one sample")
    # delta = 0 -> diff 0 -> accepted.
    r0 = scan.evaluate_line(make_rising(D, times=times_with(0)), [401],
                            V_ST, A_ST, S, BX)
    eq(r0.error, None, "delta 0 accepted")
    # For diff 3: change t[401] instead. t[400] = 401000, t[401] = 402003:
    # intervals 1000, 1003 -> diff 3 -> edge rejects, plan accepts ->
    # inconsistency.
    t3 = [1000 * (j + 1) for j in range(D)]
    t3[401] = 402003
    r3 = scan.evaluate_line(make_rising(D, times=t3), [401], V_ST, A_ST, S, BX)
    eq(r3.samples, (), "diff 3 rejected")
    eq(r3.inconsistency, True, "diff 3 inconsistency")
    eq("INCONSISTENCY" in r3.error, True, f"diff 3 error: {r3.error}")


def test_constant_speed_rules_disagree():
    # Both accept: plan ok (400, 399, 401 in [321, 7680]); intervals
    # 500000->500625 (625 us) and 500625->501250 (625 us): diff 0.
    chk = scan.constant_speed_check(400, 399, 401, 8000,
                                    500000, 500625, 501250, V_ST, A_ST)
    eq((chk.plan_ok, chk.edge_ok, chk.accepted, chk.inconsistency),
       (True, True, True, False), "both accept")
    eq(chk.error, None, "both accept no error")
    # Plan accepts, edge rejects: intervals 625 and 628 (diff 3).
    chk = scan.constant_speed_check(400, 399, 401, 8000,
                                    500000, 500625, 501253, V_ST, A_ST)
    eq((chk.plan_ok, chk.edge_ok, chk.accepted, chk.inconsistency),
       (True, False, False, True), "plan accepts edge rejects")
    eq("INCONSISTENCY" in chk.error, True, f"error: {chk.error}")
    # Plan rejects, edge accepts: index n_acc = 320, equal intervals.
    chk = scan.constant_speed_check(320, 319, 321, 8000,
                                    500000, 500625, 501250, V_ST, A_ST)
    eq((chk.plan_ok, chk.edge_ok, chk.accepted, chk.inconsistency),
       (False, True, False, True), "plan rejects edge accepts")
    eq("INCONSISTENCY" in chk.error, True, f"error: {chk.error}")
    # Both reject: plan rejects at n_acc and edge rejects (diff 3) -> plain
    # rejection, not an inconsistency.
    chk = scan.constant_speed_check(320, 319, 321, 8000,
                                    500000, 500625, 501253, V_ST, A_ST)
    eq((chk.plan_ok, chk.edge_ok, chk.accepted, chk.inconsistency),
       (False, False, False, False), "both reject")
    eq("TRIGGER REJECTED" in chk.error, True, f"error: {chk.error}")


def test_negative_direction_line():
    # Serpentine -X line: 8000 steps, counts decrease from 5000, 625 us/step.
    rising = make_rising(8000, cadence_us=625, start_count=5000, direction=-1)
    res = scan.evaluate_line(rising, [352, 400], V_ST, A_ST, S, BX, direction=-1)
    eq(res.error, None, "-X line accepted")
    eq(len(res.samples), 2, "-X samples")
    eq(res.samples[0].count, 5000 - 352, "-X count at trigger 352")
    # v_x = 0.0025*(count[353]-count[351])/(0.00125 s)
    #     = 0.0025*(-2)/0.00125 = -4 mm/s (signed).
    eq(res.samples[0].v_x, Fraction(-4), "signed v_x for -X line")
    # Opposite direction request rejects the same trigger.
    res_bad = scan.evaluate_line(rising, [352], V_ST, A_ST, S, BX, direction=1)
    eq(res_bad.samples, (), "direction mismatch rejected")
    eq("direction" in res_bad.error, True, f"direction error: {res_bad.error}")


def test_edge_stream_validation():
    good = make_axis_edges([1, 1])
    rising = scan.rising_step_edges(good)
    eq([(r.count, r.direction) for r in rising], [(1, 1), (2, 1)], "valid stream")
    # Missing STEP low: two STEP high edges with no low between.
    bad = [(0, 0, "STEP", 1, 1), (1, 1000, "STEP", 1, 1)]
    try:
        scan.rising_step_edges(bad)
    except scan.ScanError:
        pass
    else:
        raise AssertionError("two STEP highs must be rejected")
    # Nonmonotone time.
    bad = [(0, 1000, "STEP", 1, 1), (1, 900, "STEP", 0, 0)]
    try:
        scan.rising_step_edges(bad)
    except scan.ScanError:
        pass
    else:
        raise AssertionError("nonmonotone time must be rejected")
    # Nonconsecutive seq.
    bad = [(0, 1000, "STEP", 1, 1), (2, 1200, "STEP", 0, 0)]
    try:
        scan.rising_step_edges(bad)
    except scan.ScanError:
        pass
    else:
        raise AssertionError("seq gap must be rejected")
    # STEP low without high.
    bad = [(0, 1000, "STEP", 0, 0)]
    try:
        scan.rising_step_edges(bad)
    except scan.ScanError:
        pass
    else:
        raise AssertionError("STEP low without high must be rejected")
    # DIR edge with nonzero direction field.
    bad = [(0, 1000, "DIR", 0, 1)]
    try:
        scan.rising_step_edges(bad)
    except scan.ScanError:
        pass
    else:
        raise AssertionError("DIR with nonzero direction must be rejected")


TESTS = [
    test_play_steady_state,
    test_play_continuity_at_reversal,
    test_periodic_index,
    test_scale_thermal,
    test_skew_exact,
    test_timing_shift,
    test_seed_policy,
    test_hand_made_short_move,
    test_sensor_finite_spot,
    test_observation_truth_split,
    test_params_defaults_and_frozen,
    test_params_importers,
    test_lead_in_out_counts,
    test_lead_in_boundary_352_351,
    test_constant_speed_plan_rule_boundary,
    test_constant_speed_edge_rule_boundary,
    test_constant_speed_rules_disagree,
    test_negative_direction_line,
    test_edge_stream_validation,
]


def main():
    failures = 0
    for test in TESTS:
        try:
            test()
        except Exception as exc:
            failures += 1
            print(f"FAIL {test.__name__}: {exc}")
        else:
            print(f"PASS {test.__name__}")
    print(f"SUMMARY {len(TESTS) - failures}/{len(TESTS)} passed")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
