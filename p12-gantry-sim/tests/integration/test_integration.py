#!/usr/bin/env python3
"""Stage 3 integration tests: supervisor, homing and scan (SPEC C7, C11).

Run from the project root with the host built:
    python tests/integration/test_integration.py
"""

import sys
import time
from dataclasses import replace
from fractions import Fraction
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from client.axis_link import AxisLink  # noqa: E402
from client.gantry import Gantry  # noqa: E402
from client.protocol import (  # noqa: E402
    ErrReply,
    OkReply,
    ScanFatalError,
    StatusReply,
)
import client.scan as scan_module  # noqa: E402
from client.scan import (  # noqa: E402
    HomingBlocked,
    ScanFailure,
    ScanInternalError,
    ScanSpec,
    run_scan,
)
from client.supervisor import (  # noqa: E402
    AxisSupervisor,
    EdgeDump,
    EdgeStreamError,
    HomingResult,
    HomingScenario,
    SupervisorError,
)
from sim import scan as sim_scan  # noqa: E402
from sim.truth import score_scan  # noqa: E402

FAST_HOMING_PARAMS = (
    ("PULSE", 1),
    ("DIRSETUP", 1),
    ("DIRHOLD", 1),
    ("ACCEL", 100000),
    ("HOMESPEED", 1000),
    ("HOMEBACKOFF", 10),
)

TRUTH_KEYS = {
    "x_true_carriage", "y_true_carriage",
    "x_true_sensor", "y_true_sensor",
    "clean_value", "no_noise_reading", "r_x", "r_y", "noise",
}


def eq(actual, expected, label=""):
    if actual != expected:
        raise AssertionError(
            f"{label}\n  expected: {expected!r}\n  actual:   {actual!r}"
        )


def expect_error(fn, exc_type, label=""):
    try:
        fn()
    except exc_type:
        return
    except Exception as exc:
        raise AssertionError(
            f"{label}: expected {exc_type.__name__}, got "
            f"{type(exc).__name__}: {exc}"
        )
    raise AssertionError(f"{label}: expected {exc_type.__name__}, no error raised")


def make_gantry():
    return Gantry(trailing_wait=0.0)


def configure_fast_homing(gantry, axes=("x", "y")):
    for axis in axes:
        for name, value in FAST_HOMING_PARAMS:
            gantry.set(axis, name, value)


def test_supervisor_advance_edges_limit():
    link = AxisLink(trailing_wait=0.0)
    try:
        sup = AxisSupervisor(link)

        # ADVANCE chunks never exceed the cap and add up to the request.
        start_log = len(link.log)
        eq(sup.advance(250, chunk_cap_us=100), 250, "advance total")
        eq(sup.now_us, 250, "supervisor clock")
        cmds = [cmd for cmd, _reply in link.log[start_log:]]
        eq(cmds, ["ADVANCE 100", "ADVANCE 100", "ADVANCE 50"],
           "ADVANCE chunking")

        # LIMIT / GET LIMIT logical level under both polarities.
        for pol in (0, 1):
            reply = link.request(f"SET LIMITPOL {pol}")
            eq(isinstance(reply, OkReply), True, f"LIMITPOL {pol} type")
            eq(reply.payload, f"LIMITPOL {pol}", f"LIMITPOL {pol} payload")
            sup.limit(1)
            eq(sup.get_limit(), 1, f"pol={pol} LIMIT 1 readback")
            sup.limit(0)
            eq(sup.get_limit(), 0, f"pol={pol} LIMIT 0 readback")

        # Empty EDGES dump.
        dump = sup.edges_dump()
        eq(len(dump.edges), 0, "empty EDGES count")
        eq((dump.seq_next, dump.pos, dump.steps), (0, None, 0),
           "empty EDGES fields")

        # Move under FORCEVALID, advance to IDLE, replay edges against STATUS.
        reply = link.request("FORCEVALID")
        eq(isinstance(reply, OkReply), True, "FORCEVALID type")
        eq(reply.payload, "FORCEVALID 0", "FORCEVALID payload")
        sup.limit(0)
        reply = link.request("MOVE 3")
        eq(reply.payload, "MOVE 3", "MOVE 3 reply")
        status = sup.wait_idle()
        eq(status.state, "IDLE", "wait_idle state")
        eq(status.pos, 3, "MOVE 3 position")
        dump = sup.edges_dump()
        if len(dump.edges) == 0:
            raise AssertionError("MOVE 3 produced no edges")
        eq(len(dump.rising), 3, "three STEP rising edges")
        eq([direction for _t, direction in dump.rising], [1, 1, 1],
           "edge directions")
        eq(dump.pos, 3, "EDGES pos matches STATUS")
        eq(dump.steps, status.steps, "EDGES steps matches STATUS")
        eq(dump.seq_next, len(dump.edges), "seq_next")
        eq(dump.step_level, 0, "complete pulse stream ends low")
        dump2 = sup.edges_dump()
        eq(len(dump2.edges), 0, "second EDGES dump empty")
        eq(dump2.seq_next, dump.seq_next, "seq_next preserved across dumps")
    finally:
        link.close()


def test_supervisor_limit_both_polarities():
    for pol in (0, 1):
        link = AxisLink(trailing_wait=0.0)
        try:
            sup = AxisSupervisor(link)
            reply = link.request(f"SET LIMITPOL {pol}")
            eq(reply.payload, f"LIMITPOL {pol}", f"pol={pol} SET LIMITPOL")
            reply = link.request("FORCEVALID")
            eq(reply.payload, "FORCEVALID 0", f"pol={pol} FORCEVALID")
            sup.limit(1)
            eq(sup.get_limit(), 1, f"pol={pol} limit asserted logical")
            reply = link.request("MOVE 5")
            eq(reply.payload, "MOVE 5", f"pol={pol} MOVE accepted")
            status = sup.wait_idle()
            eq(status.state, "FAULT", f"pol={pol} limit stops move")
            eq(status.faults & 0x02, 0x02, f"pol={pol} LIMIT_HIT fault")
            eq(status.pos, 0, f"pol={pol} no steps with limit asserted")
            sup.limit(0)
            eq(sup.get_limit(), 0, f"pol={pol} limit released logical")
            reply = link.request("CLEARFAULT")
            eq(reply.payload, "", f"pol={pol} CLEARFAULT reply")
            reply = link.request("STATUS")
            eq(reply.faults & 0x02, 0, f"pol={pol} fault cleared")
        finally:
            link.close()


def test_supervisor_rejects_edge_gap():
    code = (
        "import sys\n"
        "for line in sys.stdin:\n"
        "    if line.strip().upper() == 'EDGES':\n"
        "        sys.stdout.write('EDGE 0 10 STEP 1 +1\\n')\n"
        "        sys.stdout.write('EDGE 2 20 STEP 0 0\\n')\n"
        "        sys.stdout.write('OK EDGES 2 now_us=20 seq_next=2 step=0 '\n"
        "                         'dir=0 dirinv=0 pos=INVALID steps=0\\n')\n"
        "        sys.stdout.flush()\n"
    )
    link = AxisLink(cmd=[sys.executable, "-u", "-c", code],
                    trailing_wait=0.0)
    try:
        sup = AxisSupervisor(link)
        expect_error(sup.edges_dump, EdgeStreamError,
                     "supervisor rejects discontinuous EDGE seq")
    finally:
        link.close()


REAL_DEFAULT_HOMING_PARAMS = (
    ("PULSE", 10),
    ("ACCEL", 400),
    ("HOMEBACKOFF", 50),
    ("HOMESPEED", 1000),
)


def _home_snapshot(chunk_cap_us, homing_params=FAST_HOMING_PARAMS):
    gantry = make_gantry()
    try:
        for name, value in homing_params:
            gantry.set("x", name, value)
        result = gantry.home_supervised(
            "x", scenario=HomingScenario(), chunk_cap_us=chunk_cap_us
        )
        advances = []
        for cmd, _reply in gantry.links["x"].log:
            if cmd.startswith("ADVANCE "):
                advances.append(int(cmd.split()[1]))
        return {
            "ok": result.ok,
            "approach": result.approach_steps,
            "backoff": result.backoff_steps,
            "final_machine_mm": result.final_machine_mm,
            "state": result.status.state if result.status else None,
            "pos": result.status.pos if result.status else None,
            "pos_text": result.status.pos_text if result.status else None,
            "faults": result.status.faults if result.status else None,
            "steps": result.status.steps if result.status else None,
            "elapsed_us": result.elapsed_us,
            "max_advance": max(advances) if advances else 0,
            "n_advances": len(advances),
        }
    finally:
        gantry.close()


def _assert_chunk_invariance(snap100, snap10, prefix=""):
    for label, snap in (("cap=100", snap100), ("cap=10", snap10)):
        eq(snap["ok"], True, f"{prefix}{label} homing success")
        eq(snap["state"], "IDLE", f"{prefix}{label} final state")
        eq(snap["pos"], 0, f"{prefix}{label} final pos")
        eq(snap["pos_text"], "0", f"{prefix}{label} final pos text")
        eq(snap["faults"], 0, f"{prefix}{label} final faults")
        if snap["approach"] <= 0 or snap["backoff"] <= 0:
            raise AssertionError(
                f"{prefix}{label}: missing approach/backoff steps"
            )
    if snap100["max_advance"] > 100:
        raise AssertionError(
            f"{prefix}cap=100 exceeded: {snap100['max_advance']}"
        )
    if snap10["max_advance"] > 10:
        raise AssertionError(
            f"{prefix}cap=10 exceeded: {snap10['max_advance']}"
        )
    if snap10["n_advances"] <= snap100["n_advances"]:
        raise AssertionError("cap=10 did not use smaller ADVANCE chunks")
    keys = ("ok", "approach", "backoff", "final_machine_mm",
            "state", "pos", "pos_text", "faults", "steps", "elapsed_us")
    for key in keys:
        eq(snap10[key], snap100[key], f"{prefix}chunk invariance: {key}")


def test_homing_chunk_cap_invariance():
    snap100 = _home_snapshot(100)
    snap10 = _home_snapshot(10)
    _assert_chunk_invariance(snap100, snap10)


def test_homing_chunk_cap_invariance_real_defaults_slow():
    t0 = time.perf_counter()
    snap100 = _home_snapshot(100, REAL_DEFAULT_HOMING_PARAMS)
    t1 = time.perf_counter()
    snap10 = _home_snapshot(10, REAL_DEFAULT_HOMING_PARAMS)
    t2 = time.perf_counter()
    print(
        f"RUNTIME real-default homing chunk 100 us: {t1 - t0:.2f} s; "
        f"chunk 10 us: {t2 - t1:.2f} s"
    )
    _assert_chunk_invariance(snap100, snap10, "real-default ")


def test_home_limit_failure_blocks_scan():
    gantry = make_gantry()
    try:
        configure_fast_homing(gantry, axes=("x", "y"))
        scenario = HomingScenario(
            switch_mm=Fraction(-1000),
            release_mm=Fraction(-999),
        )
        result = gantry.home_supervised(
            "x", scenario=scenario, chunk_cap_us=100
        )
        eq(result.ok, False, "HOME with unreachable switch fails")
        eq(result.status.state, "FAULT", "HOME failure state")
        eq(result.status.faults & 0x08, 0x08, "HOMING_FAILED set")
        eq(result.status.pos, None, "failed HOME leaves pos INVALID")
        eq(result.approach_steps, 70000, "HOMELIMIT approach steps")
        eq(result.backoff_steps, 0, "no back-off on HOMELIMIT failure")
        eq(gantry.is_homed("x"), False, "homed flag stays false")
        expect_error(lambda: gantry.scan(scenario=scenario), HomingBlocked,
                     "scan blocked by failed HOME")
        eq(hasattr(gantry, "last_truth"), False,
           "gantry has no truth side channel")
    finally:
        gantry.close()


def test_y_home_failure_blocks_scan():
    gantry = make_gantry()
    try:
        configure_fast_homing(gantry, axes=("x", "y"))
        bad = HomingScenario(
            switch_mm=Fraction(-1000),
            release_mm=Fraction(-999),
        )
        expect_error(
            lambda: gantry.scan(scenarios={"x": HomingScenario(), "y": bad}),
            HomingBlocked,
            "scan blocked by failed Y HOME",
        )
        eq(gantry.is_homed("x"), True, "X HOME succeeded")
        eq(gantry.is_homed("y"), False, "Y homed flag stays false")
    finally:
        gantry.close()


def _run_scan_case(mode):
    gantry = make_gantry()
    try:
        configure_fast_homing(gantry)
        result = gantry.scan(ScanSpec(mode=mode))
        status_x_after = gantry.status("x")
        status_y_after = gantry.status("y")
        truth_records = score_scan(result.result_id).truth_records
        return result, truth_records, status_x_after, status_y_after
    finally:
        gantry.close()


def test_scan_baseline_and_serpentine():
    grid_x = [3200 + i * 200 for i in range(23)]
    grid_y = [3200 + j * 200 for j in range(25)]
    expected_points = {(x, y) for x in grid_x for y in grid_y}
    for mode in ("unidirectional", "serpentine"):
        result, truth_records, sx, sy = _run_scan_case(mode)
        eq(len(result.samples), 575, f"{mode} sample count")
        eq(len(truth_records), 575, f"{mode} truth count")
        eq(result.constant_speed_ok, True, f"{mode} constant speed")
        eq(result.edge_stream_ok, True, f"{mode} edge stream")
        eq(result.metadata["mode"], mode, f"{mode} metadata mode")
        eq(sx.raw, result.status["x"].raw, f"{mode} X status agrees")
        eq(sy.raw, result.status["y"].raw, f"{mode} Y status agrees")
        eq((sx.state, sy.state), ("IDLE", "IDLE"), f"{mode} final states")
        eq((sx.pos, sy.pos), (7952, 8000), f"{mode} final positions")
        points = set()
        per_line = {}
        for sample in result.samples:
            if TRUTH_KEYS.intersection(sample.keys()):
                raise AssertionError(
                    f"{mode}: observation contains truth keys: "
                    f"{TRUTH_KEYS.intersection(sample.keys())}"
                )
            eq(sample["sigma_y"], 1, f"{mode} Y sign")
            line = sample["line_index"]
            if mode == "unidirectional":
                eq(sample["sigma_x"], 1, f"{mode} X sign")
                if not (sample["v_x"] > 0 and abs(sample["v_x"] - 4.0) < 0.05):
                    raise AssertionError(
                        f"{mode}: bad measured v_x {sample['v_x']}"
                    )
            else:
                expected_sign = 1 if line % 2 == 0 else -1
                eq(sample["sigma_x"], expected_sign,
                   f"serpentine line {line} X sign")
                if not (sample["v_x"] * expected_sign > 0
                        and abs(abs(sample["v_x"]) - 4.0) < 0.05):
                    raise AssertionError(
                        f"serpentine line {line}: bad measured v_x "
                        f"{sample['v_x']}"
                    )
            points.add((sample["n_x"], sample["n_y"]))
            per_line.setdefault(line, []).append(sample["point_index"])
            eq(sample["n_x"], grid_x[sample["point_index"]],
               f"{mode} n_x grid")
            eq(sample["n_y"], grid_y[line], f"{mode} n_y grid")
        eq(points, expected_points, f"{mode} every grid point once")
        for line in range(25):
            eq(sorted(per_line[line]), list(range(23)),
               f"{mode} line {line} points")
        for record in truth_records:
            for key in ("x_true_carriage", "y_true_carriage",
                        "x_true_sensor", "y_true_sensor", "clean_value"):
                if key not in record:
                    raise AssertionError(f"truth record missing {key}")


def test_supervisor_home_rejects_large_checkpoint_and_chunk():
    link = AxisLink(trailing_wait=0.0)
    try:
        sup = AxisSupervisor(link)
        bad_cases = (
            ("checkpoint_us=101", {"checkpoint_us": 101}),
            ("chunk_cap_us=101", {"chunk_cap_us": 101}),
            ("checkpoint_us=0", {"checkpoint_us": 0}),
            ("chunk_cap_us=0", {"chunk_cap_us": 0}),
            ("checkpoint_us=True", {"checkpoint_us": True}),
            ("chunk_cap_us=-1", {"chunk_cap_us": -1}),
        )
        for label, kwargs in bad_cases:
            before = len(link.log)
            expect_error(
                lambda kwargs=kwargs: sup.home(HomingScenario(), **kwargs),
                SupervisorError,
                label,
            )
            eq(len(link.log), before, f"{label}: no command sent")
    finally:
        link.close()
    gantry = make_gantry()
    try:
        configure_fast_homing(gantry, axes=("x",))
        expect_error(
            lambda: gantry.home_supervised("x", chunk_cap_us=101),
            SupervisorError,
            "gantry chunk cap > 100",
        )
        expect_error(
            lambda: gantry.home_supervised("x", checkpoint_us=101),
            SupervisorError,
            "gantry checkpoint > 100",
        )
        eq(gantry.is_homed("x"), False, "rejected HOME leaves homed false")
    finally:
        gantry.close()


class EdgeGapAfterMove:
    """Wraps one link; corrupts the 4th EDGES dump after the first MOVE."""

    def __init__(self, inner):
        self.inner = inner
        self.after_move = False
        self.edges_after_move = 0
        self.log = inner.log

    def request(self, text, timeout=None):
        if text.startswith("MOVE "):
            self.after_move = True
        reply = self.inner.request(text, timeout)
        if text == "EDGES" and self.after_move:
            self.edges_after_move += 1
            if self.edges_after_move == 4:
                edges = self.inner.edges
                edges[-1] = replace(edges[-1], seq=edges[-1].seq + 7)
        return reply

    def close(self):
        return self.inner.close()

    def __getattr__(self, name):
        return getattr(self.inner, name)


class FatalOnMove:
    """Wraps one link; raises ScanFatalError on the 3rd MOVE."""

    def __init__(self, inner):
        self.inner = inner
        self.moves = 0
        self.log = inner.log

    def request(self, text, timeout=None):
        if text.startswith("MOVE "):
            self.moves += 1
            if self.moves == 3:
                raise ScanFatalError("EDGE LOST 4")
        return self.inner.request(text, timeout)

    def close(self):
        return self.inner.close()

    def __getattr__(self, name):
        return getattr(self.inner, name)


def test_scan_wraps_edge_stream_error():
    gantry = make_gantry()
    try:
        configure_fast_homing(gantry)
        gantry.links["x"] = EdgeGapAfterMove(gantry.links["x"])
        try:
            gantry.scan(ScanSpec(mode="unidirectional"))
        except ScanFailure as exc:
            eq(type(exc), ScanFailure, "EdgeStreamError wrapped as ScanFailure")
            eq(exc.completed_lines, 1, "EdgeStreamError completed lines")
            if "EdgeStreamError" not in exc.reason:
                raise AssertionError(f"reason lost type: {exc.reason!r}")
        else:
            raise AssertionError("edge stream error was accepted as a result")
    finally:
        gantry.close()


def test_scan_wraps_scan_fatal_error():
    gantry = make_gantry()
    try:
        configure_fast_homing(gantry)
        gantry.links["x"] = FatalOnMove(gantry.links["x"])
        try:
            gantry.scan(ScanSpec(mode="unidirectional"))
        except ScanFailure as exc:
            eq(type(exc), ScanFailure, "ScanFatalError wrapped as ScanFailure")
            eq(exc.completed_lines, 1, "ScanFatalError completed lines")
            if "ScanFatalError" not in exc.reason:
                raise AssertionError(f"reason lost type: {exc.reason!r}")
        else:
            raise AssertionError("scan-fatal error was accepted as a result")
    finally:
        gantry.close()


# ---------------------------------------------------------------------------
# Scan rejection rows (fake gantry, small grid, one line)
# ---------------------------------------------------------------------------

SMALL_SCAN_SPEC = ScanSpec(n_x=2, n_y=1)


def make_status(state="IDLE", pos=0, steps=0, faults=0):
    pos_text = "INVALID" if pos is None else str(pos)
    raw = (
        f"STATUS state={state} pos={pos_text} steps={steps} "
        f"last_interval_us=0 late=0 late_max=0 faults=0x{faults:02x}"
    )
    return StatusReply(state, pos, pos_text, steps, 0, 0, 0, faults, raw)


def make_edge_dump(count, direction=1, step_level=0, times=None):
    rising = []
    for i in range(count):
        t = (i + 1) * 1000 if times is None else times[i]
        rising.append((t, direction))
    now_us = 0 if not rising else rising[-1][0]
    return EdgeDump((), tuple(rising), now_us, 0, None, count, step_level, 0)


def perturbed_times(count, index, delta_us):
    times = [(i + 1) * 1000 for i in range(count)]
    times[index] += delta_us
    return times


class FakeScanLink:
    def __init__(self, fail=None):
        self.fail = fail
        self.log = []

    def request(self, text, timeout=None):
        self.log.append((text, None))
        if self.fail is not None:
            reply = self.fail(text)
            if reply is not None:
                return reply
        if text.startswith("SET "):
            parts = text.split()
            payload = f"{parts[1]} {parts[2]}"
            return OkReply(payload, "OK " + payload)
        if text.startswith("MOVE "):
            return OkReply(text, "OK " + text)
        raise AssertionError(f"unexpected fake link command {text!r}")

    def close(self):
        pass


class FakeScanSupervisor:
    def __init__(self, dumps, wait_statuses=()):
        self.dumps = list(dumps)
        self.wait_statuses = list(wait_statuses)

    def wait_idle(self, chunk_cap_us=1_000_000):
        if self.wait_statuses:
            return self.wait_statuses.pop(0)
        return make_status()

    def edges_dump(self):
        if not self.dumps:
            raise AssertionError("no fake edge dump left")
        return self.dumps.pop(0)


class FakeScanGantry:
    def __init__(self, x_dumps=(), y_dumps=(), x_wait=(), y_wait=(),
                 links=None, final_x=None, final_y=None):
        self.links = links or {"x": FakeScanLink(), "y": FakeScanLink()}
        self._sups = {
            "x": FakeScanSupervisor(x_dumps, x_wait),
            "y": FakeScanSupervisor(y_dumps, y_wait),
        }
        self._final = {
            "x": final_x if final_x is not None else make_status(pos=0),
            "y": final_y if final_y is not None else make_status(pos=0),
        }

    def home_supervised(self, axis, scenario=None, chunk_cap_us=100,
                        checkpoint_us=100):
        return HomingResult(True, make_status(), 0, 0, Fraction(0), 0, 0, 0,
                            None)

    def supervisor(self, axis):
        return self._sups[axis]

    def status(self, axis):
        return self._final[axis]

    def close(self):
        pass


def small_scan_geometry(spec):
    grid_x = [spec.x0_steps + i * spec.m_x_steps for i in range(spec.n_x)]
    grid_y = [spec.y0_steps + j * spec.m_y_steps for j in range(spec.n_y)]
    _n_acc, _n_in, _n_out, n_edge = sim_scan.lead_in_out(
        spec.v_steps_s, spec.a_steps_s2, spec.s_mm, spec.b_x_mm
    )
    line_start = grid_x[0] - n_edge
    line_end = grid_x[-1] + n_edge
    return {
        "grid_x": grid_x,
        "grid_y": grid_y,
        "line_start": line_start,
        "line_end": line_end,
        "line_steps": line_end - line_start,
    }


def small_scan_gantry(spec=None, x_scan_dump=None, y_dump=None,
                      x_pos_dump=None, x_wait=(), y_wait=(),
                      links=None, final_x=None, final_y=None):
    if spec is None:
        spec = SMALL_SCAN_SPEC
    geom = small_scan_geometry(spec)
    if y_dump is None:
        y_dump = make_edge_dump(geom["grid_y"][0], direction=1)
    if x_pos_dump is None:
        x_pos_dump = make_edge_dump(geom["line_start"], direction=1)
    if x_scan_dump is None:
        x_scan_dump = make_edge_dump(geom["line_steps"], direction=1)
    if final_x is None:
        final_x = make_status(pos=geom["line_end"])
    if final_y is None:
        final_y = make_status(pos=geom["grid_y"][-1])
    gantry = FakeScanGantry(
        x_dumps=[x_pos_dump, x_scan_dump], y_dumps=[y_dump],
        x_wait=x_wait, y_wait=y_wait, links=links,
        final_x=final_x, final_y=final_y,
    )
    return gantry, spec, geom


def expect_scan_failure(gantry, spec, needle, label):
    try:
        run_scan(gantry, spec=spec)
    except ScanFailure as exc:
        if needle not in exc.reason:
            raise AssertionError(
                f"{label}: reason missing {needle!r}: {exc.reason!r}"
            )
        return exc
    raise AssertionError(f"{label}: expected ScanFailure, no error raised")


def test_scan_rejects_unknown_mode():
    spec = ScanSpec(mode="diagonal", n_x=2, n_y=1)
    gantry, spec, _ = small_scan_gantry(spec=spec)
    expect_scan_failure(gantry, spec, "unknown scan mode", "unknown mode")


def test_scan_rejects_set_failure():
    def fail_set(text):
        if text.startswith("SET SPEED "):
            return ErrReply("RANGE", "SPEED", "ERR RANGE SPEED")
        return None

    links = {"x": FakeScanLink(fail_set), "y": FakeScanLink()}
    gantry, spec, _ = small_scan_gantry(links=links)
    expect_scan_failure(gantry, spec, "SET SPEED", "SET failure")


def test_scan_rejects_x_line_limits():
    gantry, spec, _ = small_scan_gantry(
        spec=ScanSpec(n_x=2, n_y=1, x_limit_steps=3700)
    )
    expect_scan_failure(gantry, spec, "exceeds", "X upper limit")
    gantry, spec, _ = small_scan_gantry(
        spec=ScanSpec(n_x=2, n_y=1, x0_steps=100)
    )
    expect_scan_failure(gantry, spec, "exceeds", "X lower limit")


def test_scan_rejects_y_grid_limits():
    gantry, spec, _ = small_scan_gantry(
        spec=ScanSpec(n_x=2, n_y=1, y_limit_steps=3100)
    )
    expect_scan_failure(gantry, spec, "Y grid", "Y upper limit")
    gantry, spec, _ = small_scan_gantry(
        spec=ScanSpec(n_x=2, n_y=1, y0_steps=-1)
    )
    expect_scan_failure(gantry, spec, "Y grid", "Y lower limit")


def test_scan_rejects_move_failure():
    def fail_move(text):
        if text.startswith("MOVE "):
            return ErrReply("RANGE", "MOVE", "ERR RANGE MOVE")
        return None

    links = {"x": FakeScanLink(), "y": FakeScanLink(fail_move)}
    gantry, spec, _ = small_scan_gantry(links=links)
    expect_scan_failure(gantry, spec, "MOVE", "MOVE rejected")


def test_scan_rejects_non_idle_axis():
    wait = [make_status(state="FAULT", pos=None, faults=0x02)]
    gantry, spec, _ = small_scan_gantry(y_wait=wait)
    expect_scan_failure(gantry, spec, "state FAULT", "FAULT after move")


def test_scan_rejects_blocking_fault():
    wait = [make_status(state="IDLE", pos=0, faults=0x02)]
    gantry, spec, _ = small_scan_gantry(y_wait=wait)
    expect_scan_failure(gantry, spec, "blocking fault",
                        "blocking fault while IDLE")


def test_scan_rejects_step_high_at_move_end():
    geom = small_scan_geometry(SMALL_SCAN_SPEC)
    gantry, spec, _ = small_scan_gantry(
        x_scan_dump=make_edge_dump(geom["line_steps"], step_level=1)
    )
    expect_scan_failure(gantry, spec, "ended with STEP high",
                        "STEP high at move end")


def test_scan_rejects_wrong_step_direction():
    geom = small_scan_geometry(SMALL_SCAN_SPEC)
    gantry, spec, _ = small_scan_gantry(
        x_scan_dump=make_edge_dump(geom["line_steps"], direction=-1)
    )
    expect_scan_failure(gantry, spec, "STEP direction -1, expected 1",
                        "wrong STEP direction")


def test_scan_rejects_step_count_mismatch():
    geom = small_scan_geometry(SMALL_SCAN_SPEC)
    gantry, spec, _ = small_scan_gantry(
        x_scan_dump=make_edge_dump(geom["line_steps"] - 1)
    )
    needle = (
        f"emitted {geom['line_steps'] - 1} steps, "
        f"expected {geom['line_steps']}"
    )
    expect_scan_failure(gantry, spec, needle, "step count mismatch")


def test_scan_rejects_line_constant_speed_error():
    geom = small_scan_geometry(SMALL_SCAN_SPEC)
    times = perturbed_times(geom["line_steps"], 350, 10)
    gantry, spec, _ = small_scan_gantry(
        x_scan_dump=make_edge_dump(geom["line_steps"], times=times)
    )
    expect_scan_failure(gantry, spec, "INCONSISTENCY",
                        "constant-speed inconsistency")


def test_scan_rejects_nonpositive_y_delta():
    gantry, spec, _ = small_scan_gantry(
        spec=ScanSpec(n_x=2, n_y=1, y0_steps=0)
    )
    expect_scan_failure(gantry, spec, "Y line moves must be positive",
                        "zero Y delta")


def test_scan_rejects_final_axis_status():
    geom = small_scan_geometry(SMALL_SCAN_SPEC)
    bad = make_status(state="FAULT", pos=None, faults=0x02)
    gantry, spec, _ = small_scan_gantry(final_x=bad)
    expect_scan_failure(gantry, spec, "final axis x status not clean",
                        "final axis FAULT")
    bad_fault = make_status(state="IDLE", pos=geom["line_end"], faults=0x02)
    gantry, spec, _ = small_scan_gantry(final_x=bad_fault)
    expect_scan_failure(gantry, spec, "final axis x status not clean",
                        "final axis blocking fault")


def expect_internal_error(gantry, spec, needle, label):
    try:
        run_scan(gantry, spec=spec)
    except ScanInternalError as exc:
        if needle not in str(exc):
            raise AssertionError(
                f"{label}: message missing {needle!r}: {exc!r}"
            )
        return exc
    raise AssertionError(
        f"{label}: expected ScanInternalError, no error raised"
    )


def test_scan_internal_line_sample_count():
    gantry, spec, _ = small_scan_gantry()
    original = sim_scan.evaluate_line

    def short_line(*args, **kwargs):
        result = original(*args, **kwargs)
        if result.error is not None:
            return result
        return sim_scan.ScanResult(result.samples[:-1], None, False)

    scan_module._sim_scan.evaluate_line = short_line
    try:
        expect_internal_error(gantry, spec, "internal line sample count",
                              "line sample count invariant")
    finally:
        scan_module._sim_scan.evaluate_line = original


def test_scan_internal_trigger_count():
    gantry, spec, _ = small_scan_gantry()
    original = sim_scan.evaluate_line

    def wrong_count_line(*args, **kwargs):
        result = original(*args, **kwargs)
        if result.error is not None:
            return result
        samples = list(result.samples)
        samples[0] = replace(samples[0], count=samples[0].count + 1)
        return sim_scan.ScanResult(tuple(samples), None, False)

    scan_module._sim_scan.evaluate_line = wrong_count_line
    try:
        expect_internal_error(gantry, spec, "internal trigger count",
                              "trigger count invariant")
    finally:
        scan_module._sim_scan.evaluate_line = original


def test_scan_internal_duplicate_sample():
    gantry, spec, _ = small_scan_gantry()
    original = sim_scan.evaluate_line

    def duplicate_line(*args, **kwargs):
        result = original(*args, **kwargs)
        if result.error is not None:
            return result
        samples = list(result.samples)
        samples[1] = replace(samples[1], point_index=samples[0].point_index)
        return sim_scan.ScanResult(tuple(samples), None, False)

    scan_module._sim_scan.evaluate_line = duplicate_line
    try:
        expect_internal_error(gantry, spec, "duplicate sample",
                              "duplicate sample invariant")
    finally:
        scan_module._sim_scan.evaluate_line = original


class MutableNySpec:
    """Spec wrapper whose n_y can change after the line loop is planned."""

    def __init__(self, base):
        self._base = base
        self._n_y = base.n_y

    def __getattr__(self, name):
        return getattr(self._base, name)

    @property
    def n_y(self):
        return self._n_y


def test_scan_internal_total_sample_count():
    base_spec = ScanSpec(n_x=2, n_y=2)
    geom = small_scan_geometry(base_spec)
    y0 = make_edge_dump(geom["grid_y"][0], direction=1)
    y1 = make_edge_dump(geom["grid_y"][1] - geom["grid_y"][0], direction=1)
    x_start = make_edge_dump(geom["line_start"], direction=1)
    x_forward = make_edge_dump(geom["line_steps"], direction=1)
    x_return = make_edge_dump(geom["line_steps"], direction=-1)
    gantry = FakeScanGantry(
        x_dumps=[x_start, x_forward, x_return, x_forward],
        y_dumps=[y0, y1],
        final_x=make_status(pos=geom["line_end"]),
        final_y=make_status(pos=geom["grid_y"][-1]),
    )
    mutable_spec = MutableNySpec(base_spec)
    original = sim_scan.evaluate_line
    calls = {"n": 0}

    def flip_after_last_line(*args, **kwargs):
        result = original(*args, **kwargs)
        calls["n"] += 1
        if calls["n"] == base_spec.n_y:
            mutable_spec._n_y = base_spec.n_y + 1
        return result

    scan_module._sim_scan.evaluate_line = flip_after_last_line
    try:
        expect_internal_error(gantry, mutable_spec, "internal sample count",
                              "total sample count invariant")
    finally:
        scan_module._sim_scan.evaluate_line = original


def test_scan_internal_final_x_position_mismatch():
    geom = small_scan_geometry(SMALL_SCAN_SPEC)
    gantry, spec, _ = small_scan_gantry(
        final_x=make_status(pos=geom["line_end"] + 1)
    )
    expect_internal_error(gantry, spec, "final X pos",
                          "final X pos mismatch")


def test_scan_internal_final_y_position_mismatch():
    geom = small_scan_geometry(SMALL_SCAN_SPEC)
    gantry, spec, _ = small_scan_gantry(
        final_y=make_status(pos=geom["grid_y"][-1] + 1)
    )
    expect_internal_error(gantry, spec, "final Y pos",
                          "final Y pos mismatch")


TESTS = [
    test_supervisor_advance_edges_limit,
    test_supervisor_limit_both_polarities,
    test_supervisor_rejects_edge_gap,
    test_homing_chunk_cap_invariance,
    test_home_limit_failure_blocks_scan,
    test_y_home_failure_blocks_scan,
    test_scan_baseline_and_serpentine,
    test_supervisor_home_rejects_large_checkpoint_and_chunk,
    test_scan_wraps_edge_stream_error,
    test_scan_wraps_scan_fatal_error,
    test_scan_rejects_unknown_mode,
    test_scan_rejects_set_failure,
    test_scan_rejects_x_line_limits,
    test_scan_rejects_y_grid_limits,
    test_scan_rejects_move_failure,
    test_scan_rejects_non_idle_axis,
    test_scan_rejects_blocking_fault,
    test_scan_rejects_step_high_at_move_end,
    test_scan_rejects_wrong_step_direction,
    test_scan_rejects_step_count_mismatch,
    test_scan_rejects_line_constant_speed_error,
    test_scan_rejects_nonpositive_y_delta,
    test_scan_rejects_final_axis_status,
    test_scan_internal_line_sample_count,
    test_scan_internal_trigger_count,
    test_scan_internal_duplicate_sample,
    test_scan_internal_total_sample_count,
    test_scan_internal_final_x_position_mismatch,
    test_scan_internal_final_y_position_mismatch,
]

SLOW_TESTS = [
    test_homing_chunk_cap_invariance_real_defaults_slow,
]


def main():
    tests = list(TESTS)
    if "--slow" in sys.argv[1:]:
        tests += SLOW_TESTS
    failures = 0
    for test in tests:
        try:
            test()
        except Exception as exc:
            failures += 1
            print(f"FAIL {test.__name__}: {exc}")
        else:
            print(f"PASS {test.__name__}")
    print(f"SUMMARY {len(tests) - failures}/{len(tests)} passed")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
