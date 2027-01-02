"""Position-triggered scan runner for the gantry client (SPEC 3.5, 4.2, C11).

The planner uses the baseline grid and exact lead-in/lead-out rules from
`sim.scan`.  Every move is sent as one p01 `MOVE`; virtual time is advanced
through the axis supervisor, and each `EDGES` dump is reconstructed from the
actual STEP/DIR stream.  A scan is accepted only when every grid point has
exactly one accepted trigger, the constant-speed and lead-in rules pass, both
axes are IDLE with no blocking fault, and the edge stream has no gaps.

`ScanResult` contains only estimator-visible observations.  The scoring truth
records and base seed are kept in a separate truth-side run record under the
opaque `result_id`; scoring tools call `sim.truth.score_scan(result_id)`.
"""

from dataclasses import dataclass
from fractions import Fraction
from typing import Optional

from sim import scan as _sim_scan
from sim import scan_sim as _scan_sim

from .protocol import ScanFatalError
from .supervisor import (
    BLOCKING_FAULTS,
    SCAN_ADVANCE_CHUNK_US,
    DEFAULT_SCENARIO,
    EdgeStreamError,
)

FAULT_HOMING_FAILED = 0x08


class ScanFailure(Exception):
    """The scan was rejected; carries the reason and completed line count."""

    def __init__(self, reason: str, completed_lines: Optional[int] = None):
        super().__init__(reason)
        self.reason = reason
        self.completed_lines = completed_lines


class HomingBlocked(ScanFailure):
    """HOME failed; the scan is blocked and produces no map."""


class ScanInternalError(Exception):
    """Internal scan consistency assertion failed; should be unreachable."""


@dataclass(frozen=True)
class ScanSpec:
    """Baseline scan plan and geometry (SPEC 3.5). ASSUMED values."""

    mode: str = "unidirectional"
    v_steps_s: int = 1600
    a_steps_s2: int = 4000
    s_mm: Fraction = Fraction(25, 10000)
    x0_steps: int = 3200
    y0_steps: int = 3200
    m_x_steps: int = 200
    m_y_steps: int = 200
    n_x: int = 23
    n_y: int = 25
    x_limit_steps: int = 8000
    y_limit_steps: int = 8000
    b_x_mm: Fraction = Fraction(80, 1000)
    b_y_mm: Fraction = Fraction(60, 1000)
    temperature: Fraction = Fraction(20)
    seed: int = 1234
    line_speed_steps_s: int = 1600
    pulse_us: int = 10
    microstep: int = 16


DEFAULT_SPEC = ScanSpec()


@dataclass
class ScanResult:
    """Estimator-visible scan result; contains no truth fields or base seed."""

    result_id: str
    samples: tuple
    metadata: dict
    status: dict
    constant_speed_ok: bool = True
    edge_stream_ok: bool = True


def _set(core_link, name: str, value) -> None:
    name = name.upper()
    reply = core_link.request(f"SET {name} {value}")
    if getattr(reply, "payload", None) != f"{name} {value}":
        raise ScanFailure(f"SET {name} {value} failed: {reply!r}")


def _relative_rising(dump, expected_direction: Optional[int], label: str):
    """Convert one complete move dump to relative RisingEdge records."""
    if dump.step_level != 0:
        raise ScanFailure(f"{label}: move ended with STEP high")
    rising = []
    count = 0
    for time_us, direction in dump.rising:
        if expected_direction is not None and direction != expected_direction:
            raise ScanFailure(
                f"{label}: STEP direction {direction}, expected "
                f"{expected_direction}"
            )
        count += direction
        rising.append(_sim_scan.RisingEdge(time_us, count, direction))
    return rising


def _apply_edges(dump, axis, start_abs, expected_delta, q_state, abs_counts,
                 guide_values, half_b, expected_direction=None, label=""):
    """Validate and integrate one move's edges into the play state."""
    rising = _relative_rising(dump, expected_direction, label)
    if len(rising) != abs(expected_delta):
        raise ScanFailure(
            f"{label}: emitted {len(rising)} steps, expected "
            f"{abs(expected_delta)}"
        )
    q = q_state[axis]
    q_after = []
    for edge in rising:
        abs_count = start_abs + edge.count
        g = guide_values[abs_count]
        e = g - q
        if e > half_b:
            q = g - half_b
        elif e < -half_b:
            q = g + half_b
        q_after.append(q)
    q_state[axis] = q
    abs_counts[axis] = start_abs + expected_delta
    return rising, q_after


def run_scan(gantry, spec: Optional[ScanSpec] = None, scenario=None,
             scenarios=None, homing_chunk_cap_us: int = 100,
             homing_checkpoint_us: int = 100):
    """Run one scan; return an estimator-visible ScanResult.

    Every rejection is one ScanFailure with `reason` and `completed_lines`.
    EdgeStreamError and ScanFatalError are wrapped here, so a failed scan
    never returns a result.
    """
    progress = {"completed_lines": 0}
    try:
        return _run_scan(
            gantry, spec=spec, scenario=scenario, scenarios=scenarios,
            homing_chunk_cap_us=homing_chunk_cap_us,
            homing_checkpoint_us=homing_checkpoint_us,
            progress=progress,
        )
    except ScanFailure as exc:
        if exc.completed_lines is None:
            exc.completed_lines = progress["completed_lines"]
        raise
    except (EdgeStreamError, ScanFatalError) as exc:
        reason = f"{type(exc).__name__}: {exc}"
        raise ScanFailure(reason, progress["completed_lines"]) from exc


def _run_scan(gantry, spec, scenario, scenarios, homing_chunk_cap_us,
              homing_checkpoint_us, progress):
    if spec is None:
        spec = DEFAULT_SPEC
    if spec.mode not in ("unidirectional", "serpentine"):
        raise ScanFailure(f"unknown scan mode {spec.mode!r}")
    if scenario is None:
        scenario = DEFAULT_SCENARIO
    if scenarios is None:
        scenarios = {"x": scenario, "y": scenario}
    else:
        scenarios = {
            "x": scenarios.get("x", scenario),
            "y": scenarios.get("y", scenario),
        }
    s = spec.s_mm
    v_st = spec.v_steps_s
    a_st = spec.a_steps_s2
    T = spec.temperature

    # 1. HOME both axes through the supervised simulated switches.
    for axis in ("x", "y"):
        result = gantry.home_supervised(
            axis, scenario=scenarios[axis],
            chunk_cap_us=homing_chunk_cap_us,
            checkpoint_us=homing_checkpoint_us,
        )
        if not result.ok:
            raise HomingBlocked(
                f"HOME failed on axis {axis}: {result.error}; no map produced"
            )

    # 2. Core scan parameters (SPEC 3.5 step 2).
    for axis in ("x", "y"):
        link = gantry.links[axis]
        _set(link, "SPEED", v_st)
        _set(link, "ACCEL", a_st)
        _set(link, "MICROSTEP", spec.microstep)
        _set(link, "PULSE", spec.pulse_us)
        _set(link, "DIRINV", 0)
        _set(link, "LIMITEN", 1)

    grid_x = [spec.x0_steps + i * spec.m_x_steps for i in range(spec.n_x)]
    grid_y = [spec.y0_steps + j * spec.m_y_steps for j in range(spec.n_y)]
    n_acc, n_in, n_out, n_edge = _sim_scan.lead_in_out(v_st, a_st, s, spec.b_x_mm)
    line_start_count = grid_x[0] - n_edge
    line_end_count = grid_x[-1] + n_edge
    line_steps = line_end_count - line_start_count
    if line_start_count < 0 or line_end_count > spec.x_limit_steps:
        raise ScanFailure(
            f"X scan line [{line_start_count}, {line_end_count}] exceeds "
            f"the scenario limit 0..{spec.x_limit_steps}"
        )
    if grid_y[0] < 0 or grid_y[-1] > spec.y_limit_steps:
        raise ScanFailure(
            f"Y grid 0..{grid_y[-1]} exceeds scenario limit "
            f"0..{spec.y_limit_steps}"
        )

    ctx = _scan_sim.prepare_scan(spec, line_end_count, grid_y[-1])
    guide_x = ctx.guide_x
    guide_y = ctx.guide_y
    half_b = ctx.half_b
    metadata = {
        "mode": spec.mode,
        "temperature": float(T),
        "x0_mm": float(Fraction(spec.x0_steps) * s),
        "y0_mm": float(Fraction(spec.y0_steps) * s),
        "m_x_mm": float(Fraction(spec.m_x_steps) * s),
        "m_y_mm": float(Fraction(spec.m_y_steps) * s),
        "s_mm": float(s),
        "d_x_mm": ctx.d_x_mm,
        "d_y_mm": ctx.d_y_mm,
        "scan_speed_mm_s": float(Fraction(v_st) * s),
        "line_speed_mm_s": float(Fraction(spec.line_speed_steps_s) * s),
        "n_x": spec.n_x,
        "n_y": spec.n_y,
    }
    q_state = {"x": guide_x[0], "y": guide_y[0]}
    abs_counts = {"x": 0, "y": 0}
    samples = []
    truth_records = []
    seen_points = set()

    def do_move(axis, delta, label):
        link = gantry.links[axis]
        reply = link.request(f"MOVE {delta}")
        if getattr(reply, "payload", None) != f"MOVE {delta}":
            raise ScanFailure(f"{label}: MOVE {delta} failed: {reply!r}")
        sup = gantry.supervisor(axis)
        status = sup.wait_idle(SCAN_ADVANCE_CHUNK_US)
        if status.state != "IDLE":
            raise ScanFailure(
                f"{label}: axis {axis} state {status.state} after move, "
                f"faults=0x{status.faults:02x}"
            )
        if status.faults & BLOCKING_FAULTS:
            raise ScanFailure(
                f"{label}: axis {axis} blocking fault "
                f"0x{status.faults:02x}"
            )
        dump = sup.edges_dump()
        return status, dump

    for line_index in range(spec.n_y):
        y_count = grid_y[line_index]
        y_delta = y_count - abs_counts["y"]
        if y_delta <= 0:
            raise ScanFailure("Y line moves must be positive")
        _status, dump = do_move("y", y_delta, f"Y line {line_index}")
        _apply_edges(
            dump, "y", abs_counts["y"], y_delta, q_state, abs_counts,
            guide_y, half_b["y"], expected_direction=1,
            label=f"Y line {line_index}",
        )

        if spec.mode == "serpentine" and line_index > 0:
            direction = 1 if line_index % 2 == 0 else -1
        else:
            direction = 1

        if spec.mode == "unidirectional":
            if line_index == 0:
                delta = line_start_count - abs_counts["x"]
                if delta > 0:
                    _st, dump = do_move("x", delta, "X position line 0")
                    _apply_edges(
                        dump, "x", abs_counts["x"], delta, q_state,
                        abs_counts, guide_x, half_b["x"],
                        expected_direction=1, label="X position line 0",
                    )
                elif delta < 0:
                    _st, dump = do_move("x", delta, "X position line 0")
                    _apply_edges(
                        dump, "x", abs_counts["x"], delta, q_state,
                        abs_counts, guide_x, half_b["x"],
                        expected_direction=-1, label="X position line 0",
                    )
            else:
                delta = line_start_count - abs_counts["x"]
                _st, dump = do_move("x", delta, f"X return line {line_index}")
                _apply_edges(
                    dump, "x", abs_counts["x"], delta, q_state, abs_counts,
                    guide_x, half_b["x"], expected_direction=-1,
                    label=f"X return line {line_index}",
                )
        else:
            if line_index == 0:
                delta = line_start_count - abs_counts["x"]
                if delta > 0:
                    _st, dump = do_move("x", delta, "X serpentine start")
                    _apply_edges(
                        dump, "x", abs_counts["x"], delta, q_state,
                        abs_counts, guide_x, half_b["x"],
                        expected_direction=1, label="X serpentine start",
                    )
                elif delta < 0:
                    _st, dump = do_move("x", delta, "X serpentine start")
                    _apply_edges(
                        dump, "x", abs_counts["x"], delta, q_state,
                        abs_counts, guide_x, half_b["x"],
                        expected_direction=-1, label="X serpentine start",
                    )

        scan_delta = line_steps if direction > 0 else -line_steps
        _st, dump = do_move("x", scan_delta, f"X scan line {line_index}")
        rising, q_after = _apply_edges(
            dump, "x", abs_counts["x"], scan_delta, q_state, abs_counts,
            guide_x, half_b["x"], expected_direction=direction,
            label=f"X scan line {line_index}",
        )
        if direction > 0:
            traversal_counts = list(grid_x)
            step_indices = [c - line_start_count for c in grid_x]
        else:
            traversal_counts = list(reversed(grid_x))
            step_indices = [line_end_count - c for c in traversal_counts]
        line_check = _sim_scan.evaluate_line(
            rising, step_indices, v_st, a_st, s, spec.b_x_mm,
            direction=direction,
        )
        if line_check.error is not None:
            raise ScanFailure(f"line {line_index}: {line_check.error}")
        # Internal consistency: should be unreachable; evaluate_line returns
        # exactly one accepted trigger per grid point, or an error.
        if len(line_check.samples) != spec.n_x:
            raise ScanInternalError(
                f"line {line_index}: internal line sample count "
                f"{len(line_check.samples)}, expected {spec.n_x}"
            )
        for trig in line_check.samples:
            if direction > 0:
                point_index = trig.point_index
            else:
                point_index = spec.n_x - 1 - trig.point_index
            n_x = grid_x[point_index]
            # Internal consistency: should be unreachable; every grid point is
            # visited exactly once.
            point_key = (line_index, point_index)
            if point_key in seen_points:
                raise ScanInternalError(
                    f"line {line_index}: duplicate sample at "
                    f"point_index {point_index}"
                )
            seen_points.add(point_key)
            # Internal consistency: should be unreachable; the trigger count
            # reconstructed from the edge stream must equal the grid count.
            move_start_count = (line_start_count if direction > 0
                                else line_end_count)
            abs_trigger_count = move_start_count + trig.count
            if abs_trigger_count != n_x:
                raise ScanInternalError(
                    f"line {line_index} point {point_index}: internal trigger "
                    f"count {abs_trigger_count}, expected {n_x}"
                )
            qx = q_after[trig.step_index - 1]
            qy = q_state["y"]
            v_x = float(trig.v_x)
            obs, tr = ctx.sample(n_x, y_count, qx, qy, v_x)
            sample_id = len(samples)
            samples.append({
                "sample_id": sample_id,
                "line_index": line_index,
                "point_index": point_index,
                "n_x": obs["n_x"],
                "n_y": obs["n_y"],
                "x_cmd": obs["x_cmd"],
                "y_cmd": obs["y_cmd"],
                "sigma_x": direction,
                "sigma_y": 1,
                "v_x": obs["v_x"],
                "trigger_time_us": trig.time_us,
                "line_speed": float(Fraction(spec.line_speed_steps_s) * s),
                "reading": obs["reading"],
                "metadata": dict(metadata),
            })
            truth_records.append({
                "sample_id": sample_id,
                "line_index": line_index,
                "point_index": point_index,
                "x_true_carriage": tr["x_true_carriage"],
                "y_true_carriage": tr["y_true_carriage"],
                "x_true_sensor": tr["x_true_sensor"],
                "y_true_sensor": tr["y_true_sensor"],
                "clean_value": tr["clean_value"],
                "no_noise_reading": tr["no_noise_reading"],
                "r_x": tr["r_x"],
                "r_y": tr["r_y"],
                "noise": tr["noise"],
            })
        progress["completed_lines"] = line_index + 1

    # Internal consistency: should be unreachable; n_y lines each with n_x
    # accepted triggers give exactly n_x * n_y samples.
    expected_samples = spec.n_x * spec.n_y
    if len(samples) != expected_samples:
        raise ScanInternalError(
            f"internal sample count {len(samples)}, expected "
            f"{expected_samples}"
        )
    status_x = gantry.status("x")
    status_y = gantry.status("y")
    for axis, status in (("x", status_x), ("y", status_y)):
        if status.state != "IDLE" or (status.faults & BLOCKING_FAULTS):
            raise ScanFailure(
                f"final axis {axis} status not clean: state={status.state} "
                f"faults=0x{status.faults:02x}"
            )
    # Internal consistency: should be unreachable; the planner and edge
    # integration leave each axis at its planned final count.
    if status_x.pos != line_end_count:
        raise ScanInternalError(
            f"final X pos {status_x.pos_text}, expected {line_end_count}"
        )
    if status_y.pos != grid_y[-1]:
        raise ScanInternalError(
            f"final Y pos {status_y.pos_text}, expected {grid_y[-1]}"
        )
    result_id = ctx.record(truth_records)
    result = ScanResult(
        result_id=result_id,
        samples=tuple(samples),
        metadata=metadata,
        status={"x": status_x, "y": status_y},
        constant_speed_ok=True,
        edge_stream_ok=True,
    )
    return result
