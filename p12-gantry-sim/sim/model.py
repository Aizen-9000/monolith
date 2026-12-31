"""True position model (SPEC Sections 3.2 and 3.3).

Truth-side module. It imports sim.params, which is allowed only for truth-side
modules. All parameters are ASSUMED.

Model, for commanded counts n_x, n_y from the successful-home origin:
    x_cmd = n_x s, y_cmd = n_y s
    k_x(T) = k_x0 + alpha (T - T0), k_y(T) = k_y0 + alpha (T - T0)
    g_x = (1 + k_x(T)) x_cmd + p_x[n_x mod 3200]
    g_y = (1 + k_y(T)) y_cmd + p_y[n_y mod 3200]
    u_mech = play_x(g_x, b_x), w_mech = play_y(g_y, b_y)
    u = u_mech + v_x delta_t + r_x
    w = w_mech + r_y
    x_true_carriage = u - sin(epsilon) w
    y_true_carriage = cos(epsilon) w
    x_true_sensor = x_true_carriage + d_x
    y_true_sensor = y_true_carriage + d_y
"""

import math
from fractions import Fraction

from . import params as _params


def periodic_index(n: int, n_rev: int = 3200) -> int:
    """Nonnegative remainder of count n in 0..n_rev-1, also for negative n."""
    return n % n_rev


def periodic_table(axis: str, p=_params.DEFAULTS):
    """Return the length-3200 periodic displacement table for axis 'x' or 'y'."""
    if axis == "x":
        a1, ph1 = float(p.p_x_lead_amp), float(p.p_x_lead_phase)
        a2, ph2 = float(p.p_x_elec_amp), float(p.p_x_elec_phase)
    elif axis == "y":
        a1, ph1 = float(p.p_y_lead_amp), float(p.p_y_lead_phase)
        a2, ph2 = float(p.p_y_elec_amp), float(p.p_y_elec_phase)
    else:
        raise ValueError(f"unknown axis {axis!r}")
    two_pi = 2.0 * math.pi
    return [
        a1 * math.sin(two_pi * n / p.n_rev + ph1)
        + a2 * math.sin(two_pi * n / p.n_elec + ph2)
        for n in range(p.n_rev)
    ]


def scale_k(axis: str, T, p=_params.DEFAULTS) -> Fraction:
    """k_axis(T) = k0 + alpha (T - T0), exact rational arithmetic."""
    k0 = p.k_x0 if axis == "x" else p.k_y0
    return k0 + p.alpha * (Fraction(T) - p.T0)


def guide(n: int, axis: str, p=_params.DEFAULTS, T=None, table=None) -> float:
    """Guide coordinate g = (1 + k(T)) n s + p[n mod 3200] in mm."""
    if T is None:
        T = p.T_base
    k = scale_k(axis, T, p)
    base = (1 + k) * Fraction(n) * p.s
    if table is None:
        table = periodic_table(axis, p)
    idx = periodic_index(n, p.n_rev)
    return float(base) + table[idx]


def play_update(g, b, q_prev):
    """Continuous play operator (SPEC Section 3.3); returns new output q.

    e = g - q_prev
    e >  b/2 -> q = g - b/2   (after positive travel)
    e < -b/2 -> q = g + b/2   (after negative travel)
    otherwise q = q_prev      (holds during reversal take-up)
    """
    half = b / 2
    e = g - q_prev
    if e > half:
        return g - half
    if e < -half:
        return g + half
    return q_prev


def apply_skew(u, w, epsilon):
    """Exact p09 skew matrix: (u - sin(epsilon) w, cos(epsilon) w)."""
    eps = float(epsilon)
    return u - math.sin(eps) * w, math.cos(eps) * w


def carriage_position(u_mech, w_mech, p=_params.DEFAULTS, v_x=0, r_x=0, r_y=0):
    """True carriage position from guide play outputs, timing term, residual, skew."""
    u = u_mech + v_x * float(p.delta_t) + r_x
    w = w_mech + r_y
    x, y = apply_skew(u, w, p.epsilon)
    return float(x), float(y)


def sensor_position(x_carriage, y_carriage, p=_params.DEFAULTS):
    """True sensor position: carriage position plus known constant offset d."""
    return x_carriage + float(p.d_x), y_carriage + float(p.d_y)


def central_speed_s_mm(counts, times_us, k, s):
    """v_x = s (n_{k+1} - n_{k-1}) / (t_{k+1} - t_{k-1}) in mm/s, t in s.

    Returns Fraction, or None when no both-side neighbours exist.
    """
    if k <= 0 or k >= len(counts) - 1:
        return None
    dt_us = times_us[k + 1] - times_us[k - 1]
    return Fraction(s) * (counts[k + 1] - counts[k - 1]) * 1_000_000 / dt_us


def edge_stream_to_carriage(edges, axis: str, p=_params.DEFAULTS, T=None, table=None):
    """Map one axis EDGES-format stream to mechanical carriage position over time.

    edges: iterable of (seq, time_us, signal, level, direction), as printed by
    the host (`EDGE <seq> <time_us> <signal> <level> <direction>`).

    Each STEP rising edge (direction +1 or -1) changes the count. At every
    STEP rising edge the guide coordinate g(n) and the play output q are
    evaluated from the previous play state. The initial state is the carriage
    at rest at the post-home origin: q = g(0).

    Returns a list of dicts: seq, time_us, count, q_mech in time order.
    """
    if T is None:
        T = p.T_base
    if table is None:
        table = periodic_table(axis, p)
    b = p.b_x if axis == "x" else p.b_y
    q = guide(0, axis, p, T, table)
    count = 0
    out = []
    for seq, t_us, signal, level, direction in edges:
        if signal == "STEP" and level == 1:
            if direction not in (1, -1):
                raise ValueError(f"STEP rising edge needs direction +1/-1, got {direction}")
            count += direction
            g = guide(count, axis, p, T, table)
            q = play_update(g, b, q)
            out.append({"seq": seq, "time_us": t_us, "count": count, "q_mech": q})
    return out


def edge_stream_to_true_carriage(edges_x, edges_y, p=_params.DEFAULTS, T=None, tables=None):
    """Map both axis edge streams to true carriage position over time.

    Returns a list of dicts in time order, one per STEP rising edge of either
    axis: time_us, axis ('x' or 'y'), count_x, count_y, x_carriage, y_carriage.
    The X timing term uses v_x from the central difference of the adjacent X
    rising edges (zero where no both-side neighbours exist). Residuals are
    zero in this deterministic trajectory.
    """
    if T is None:
        T = p.T_base
    tx = tables[0] if tables else periodic_table("x", p)
    ty = tables[1] if tables else periodic_table("y", p)
    xs = edge_stream_to_carriage(edges_x, "x", p, T, tx)
    ys = edge_stream_to_carriage(edges_y, "y", p, T, ty)
    x_times = [r["time_us"] for r in xs]
    x_counts = [r["count"] for r in xs]
    events = [(r["time_us"], 0, r) for r in xs] + [(r["time_us"], 1, r) for r in ys]
    events.sort(key=lambda e: (e[0], e[1]))
    state = {"x": xs[0]["q_mech"] if xs else guide(0, "x", p, T, tx),
             "y": ys[0]["q_mech"] if ys else guide(0, "y", p, T, ty),
             "cx": 0, "cy": 0, "vx": 0}
    x_by_index = {id(r): i for i, r in enumerate(xs)}
    out = []
    for t_us, which, rec in events:
        if which == 0:
            state["x"] = rec["q_mech"]
            state["cx"] = rec["count"]
            v = central_speed_s_mm(x_counts, x_times, x_by_index[id(rec)], p.s)
            state["vx"] = v if v is not None else 0
        else:
            state["y"] = rec["q_mech"]
            state["cy"] = rec["count"]
        xc, yc = carriage_position(state["x"], state["y"], p, v_x=state["vx"])
        out.append({"time_us": t_us, "axis": "x" if which == 0 else "y",
                    "count_x": state["cx"], "count_y": state["cy"],
                    "x_carriage": xc, "y_carriage": yc})
    return out
