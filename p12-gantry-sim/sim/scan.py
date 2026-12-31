"""Edge-stream scan reconstruction (SPEC Section 3.5).

Estimator-facing module: it does NOT import sim.params. All scan parameters
(v_st, a_st, s, b) are passed in explicitly as exact rational numbers.

It implements:
- EDGES edge-stream validation and commanded-count reconstruction;
- lead-in/lead-out counts with exact Fraction arithmetic;
- the constant-speed rule: plan rule and 2 us adjacent-interval edge rule,
  with an inconsistency report when the two rules disagree;
- the lead-in assertion: before any sample is stored, the first trigger's step
  count from the start of its line move must be at least n_acc + b/s with
  exact arithmetic; otherwise the whole scan is rejected with a clear error
  and no sample is stored.
"""

from dataclasses import dataclass
from fractions import Fraction
from typing import Optional

US = 1_000_000  # microseconds per second
EDGE_INTERVAL_LIMIT_US = 2  # SPEC Section 3.5 edge rule


class ScanError(Exception):
    """Scan-level failure."""


class LeadInError(ScanError):
    """First trigger step count is below n_acc + b/s."""


class ConstantSpeedInconsistency(ScanError):
    """Plan rule and edge rule disagree."""


@dataclass(frozen=True)
class RisingEdge:
    """One STEP rising edge with its commanded count after the step."""
    time_us: int
    count: int
    direction: int


def ceil_fraction(value) -> int:
    """Exact ceiling of a Fraction."""
    value = Fraction(value)
    num, den = value.numerator, value.denominator
    return -((-num) // den)


def floor_fraction(value) -> int:
    """Exact floor of a Fraction."""
    value = Fraction(value)
    return value.numerator // value.denominator


def lead_in_out(v_st, a_st, s, b):
    """Return (n_acc, n_in, n_out, n_edge) with exact rational arithmetic.

    n_acc = v_st^2 / (2 a_st)        (Fraction, rounds upward only at ceil)
    n_in  = ceil(n_acc + b/s)
    n_out = ceil(n_acc)
    n_edge = max(n_in, n_out)
    Units: v_st steps/s, a_st steps/s^2, s mm/step, b mm.
    """
    v_st = Fraction(v_st)
    a_st = Fraction(a_st)
    s = Fraction(s)
    b = Fraction(b)
    n_acc = v_st * v_st / (2 * a_st)
    n_in = ceil_fraction(n_acc + b / s)
    n_out = ceil_fraction(n_acc)
    n_edge = max(n_in, n_out)
    return n_acc, n_in, n_out, n_edge


def format_count(value):
    """Integer text for a Fraction that is whole; else numerator/denominator."""
    value = Fraction(value)
    if value.denominator == 1:
        return str(value.numerator)
    return f"{value.numerator}/{value.denominator}"


def lead_in_required(v_st, a_st, s, b) -> Fraction:
    """Required first-trigger step count n_acc + b/s, exact Fraction."""
    v_st = Fraction(v_st)
    a_st = Fraction(a_st)
    n_acc = v_st * v_st / (2 * a_st)
    return n_acc + Fraction(b) / Fraction(s)


def lead_in_error(first_trigger_step_index: int, v_st, a_st, s, b) -> Optional[str]:
    """Lead-in assertion. Returns None when accepted, else a clear error text.

    The first trigger's step count is an integer count. For an integer count,
    `count >= n_acc + b/s` (exact Fraction) is the same as `count >= n_in`,
    because n_in = ceil(n_acc + b/s). The planner's n_in is used for the check,
    so a planner that drops b/s from n_in fails this assertion as well.
    """
    v_st = Fraction(v_st)
    a_st = Fraction(a_st)
    s = Fraction(s)
    b = Fraction(b)
    n_acc, n_in, n_out, n_edge = lead_in_out(v_st, a_st, s, b)
    n_acc_exact = v_st * v_st / (2 * a_st)
    required_exact = n_acc_exact + b / s
    actual = int(first_trigger_step_index)
    if actual >= n_in:
        return None
    return (
        "LEAD-IN FAIL: first trigger step count from the start of its line move "
        f"is {actual}, below required n_acc + b/s = "
        f"{format_count(n_acc_exact)} + {format_count(b / s)} = "
        f"{format_count(required_exact)} (n_in = {n_in}); "
        "scan rejected, no sample stored"
    )


def plan_rule_ok(n_k, n_prev, n_next, D, v_st, a_st) -> bool:
    """Plan rule: n_k and both neighbours lie in [n_acc+1, D-n_acc].

    n_acc = floor(v_st^2 / (2 a_st)) from commanded parameters only.
    Indices are step counts from the start of the line move (1..D).
    """
    v_st = Fraction(v_st)
    a_st = Fraction(a_st)
    n_acc = floor_fraction(v_st * v_st / (2 * a_st))
    lo = n_acc + 1
    hi = D - n_acc
    return lo <= n_k <= hi and lo <= n_prev <= hi and lo <= n_next <= hi


def edge_rule_ok(t_prev: int, t_k: int, t_next: int, limit_us: int = EDGE_INTERVAL_LIMIT_US) -> bool:
    """Edge rule: adjacent rising-edge intervals differ by at most 2 us."""
    return abs((t_k - t_prev) - (t_next - t_k)) <= limit_us


@dataclass(frozen=True)
class TriggerCheck:
    """Result of the two constant-speed rules for one trigger."""
    plan_ok: bool
    edge_ok: bool
    accepted: bool
    inconsistency: bool
    error: Optional[str]


def constant_speed_check(n_k, n_prev, n_next, D, t_prev, t_k, t_next, v_st, a_st):
    """Apply the plan rule and the edge rule.

    - both accept: accepted, no error;
    - both reject: trigger rejected (not accepted), plain rejection error;
    - rules disagree: trigger rejected, scan fails with inconsistency report.
    """
    plan_ok = plan_rule_ok(n_k, n_prev, n_next, D, v_st, a_st)
    edge_ok = edge_rule_ok(t_prev, t_k, t_next)
    if plan_ok and edge_ok:
        return TriggerCheck(True, True, True, False, None)
    if plan_ok != edge_ok:
        return TriggerCheck(
            plan_ok, edge_ok, False, True,
            "INCONSISTENCY: constant-speed rules disagree at step index "
            f"{n_k} (plan_rule_ok={plan_ok}, edge_rule_ok={edge_ok}, "
            f"edge intervals {t_k - t_prev} us and {t_next - t_k} us); "
            "scan failed with inconsistency report",
        )
    return TriggerCheck(
        plan_ok, edge_ok, False, False,
        f"TRIGGER REJECTED: constant-speed rules reject step index {n_k} "
        f"(plan_rule_ok=False, edge_rule_ok=False)",
    )


def rising_step_edges(edges):
    """Validate one axis edge stream and return the STEP rising edges.

    edges: iterable of (seq, time_us, signal, level, direction). Rejects
    inconsistent DIR/STEP levels, missing steps (two STEP highs without a low,
    or two lows without a high), nonconsecutive seq, and nonmonotone times.
    """
    edges = list(edges)
    rising = []
    count = 0
    step_level = 0
    last_seq = None
    last_time = None
    for seq, time_us, signal, level, direction in edges:
        if last_seq is not None and seq != last_seq + 1:
            raise ScanError(f"nonconsecutive EDGE seq {seq} after {last_seq}")
        if last_time is not None and time_us < last_time:
            raise ScanError(f"nonmonotone EDGE time {time_us} after {last_time}")
        last_seq, last_time = seq, time_us
        if signal == "STEP":
            if level not in (0, 1):
                raise ScanError(f"bad STEP level {level}")
            if direction not in (-1, 0, 1):
                raise ScanError(f"bad STEP direction {direction}")
            if level == 1:
                if step_level != 0:
                    raise ScanError("STEP high without preceding low (missing step)")
                if direction not in (1, -1):
                    raise ScanError(f"STEP rising edge with direction {direction}")
                step_level = 1
                count += direction
                rising.append(RisingEdge(time_us, count, direction))
            else:
                if step_level != 1:
                    raise ScanError("STEP low without preceding high")
                step_level = 0
        elif signal == "DIR":
            if level not in (0, 1) or direction != 0:
                raise ScanError(f"bad DIR edge level={level} direction={direction}")
        else:
            raise ScanError(f"unknown signal {signal!r}")
    return rising


@dataclass(frozen=True)
class TriggerSample:
    """Accepted trigger reconstructed from the edge stream (estimator input)."""
    point_index: int         # index into the line grid_points list
    step_index: int          # step count from the start of the line move
    count: int               # absolute commanded count at the trigger
    time_us: int             # trigger virtual time
    v_x: Fraction            # signed measured commanded speed, mm/s
    direction: int           # planned commanded direction sign


@dataclass(frozen=True)
class ScanResult:
    """Scan-level result. samples is empty whenever error is not None."""
    samples: tuple = ()
    error: Optional[str] = None
    inconsistency: bool = False


def _v_x(s, rising, k):
    """Signed measured commanded speed in mm/s at 0-based rising index k."""
    dt_us = rising[k + 1].time_us - rising[k - 1].time_us
    dcount = rising[k + 1].count - rising[k - 1].count
    return Fraction(s) * dcount * US / dt_us


def evaluate_trigger(rising, k, v_st, a_st, direction=1):
    """Evaluate the trigger at 0-based rising index k.

    Returns TriggerCheck. Missing neighbour or wrong direction is a plain
    rejection.
    """
    D = len(rising)
    if k < 1 or k > D - 2:
        return TriggerCheck(False, False, False, False,
                            f"TRIGGER REJECTED: step index {k + 1} has no adjacent rising edges")
    if rising[k].direction != direction:
        return TriggerCheck(False, False, False, False,
                            f"TRIGGER REJECTED: step index {k + 1} direction "
                            f"{rising[k].direction} does not match requested {direction}")
    n_k = k + 1  # step count from the start of the line move (1..D)
    n_prev = n_k - 1
    n_next = n_k + 1
    return constant_speed_check(
        n_k, n_prev, n_next, D,
        rising[k - 1].time_us, rising[k].time_us, rising[k + 1].time_us,
        v_st, a_st,
    )


def evaluate_line(rising, grid_step_indices, v_st, a_st, s, b, direction=1):
    """Evaluate one line move.

    rising: RisingEdge list for the line move only (STEP rising edges in
    order); grid_step_indices: trigger step counts from the start of the line
    move, in grid order. Returns ScanResult with samples only when every
    trigger passes and the lead-in assertion passes.
    """
    v_st = Fraction(v_st)
    a_st = Fraction(a_st)
    s = Fraction(s)
    b = Fraction(b)
    if not grid_step_indices:
        return ScanResult((), "scan line has no grid points", False)
    lead_err = lead_in_error(grid_step_indices[0], v_st, a_st, s, b)
    if lead_err is not None:
        return ScanResult((), lead_err, False)
    samples = []
    for point_index, step_index in enumerate(grid_step_indices):
        k = step_index - 1
        chk = evaluate_trigger(rising, k, v_st, a_st, direction)
        if not chk.accepted:
            return ScanResult((), f"point {point_index}: {chk.error}", chk.inconsistency)
        samples.append(TriggerSample(
            point_index=point_index,
            step_index=step_index,
            count=rising[k].count,
            time_us=rising[k].time_us,
            v_x=_v_x(s, rising, k),
            direction=direction,
        ))
    return ScanResult(tuple(samples), None, False)


def evaluate_scan(lines, v_st, a_st, s, b):
    """Evaluate all line moves of a scan.

    lines: iterable of (rising, grid_step_indices, direction).

    Before any sample is stored, the lead-in assertion is checked for every
    line's first trigger. If any line fails the lead-in assertion, or any
    trigger is rejected (including an inconsistency), the whole scan fails and
    no sample is returned.
    """
    v_st = Fraction(v_st)
    a_st = Fraction(a_st)
    s = Fraction(s)
    b = Fraction(b)
    lines = list(lines)
    # Lead-in assertion first: no sample is stored before it passes.
    for line_index, (rising, grid_step_indices, direction) in enumerate(lines):
        if not grid_step_indices:
            return ScanResult((), f"line {line_index}: scan line has no grid points", False)
        lead_err = lead_in_error(grid_step_indices[0], v_st, a_st, s, b)
        if lead_err is not None:
            return ScanResult((), f"line {line_index}: {lead_err}", False)
    all_samples = []
    for line_index, (rising, grid_step_indices, direction) in enumerate(lines):
        result = evaluate_line(rising, grid_step_indices, v_st, a_st, s, b, direction)
        if result.error is not None:
            return ScanResult((), f"line {line_index}: {result.error}", result.inconsistency)
        all_samples.extend(result.samples)
    return ScanResult(tuple(all_samples), None, False)
