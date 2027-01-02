#!/usr/bin/env python3
"""Client tests for p12-gantry-sim Stage 3a (SPEC Sections 4.1-4.3, C6, C7).

Parser fixtures use the byte-chunk cases of Section 4.3 with hand-written
expected values.  Link, guard, and keep-alive tests run against the real host
program (host/gantry_host.exe).
"""

import sys
import threading
import time
from fractions import Fraction
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from client.axis_link import (  # noqa: E402
    AxisLink,
    HostExitedError,
    LinkClosedError,
    LinkTimeout,
)
from client.gantry import Gantry, NotHomedError  # noqa: E402
from client.keepalive import KeepAlive  # noqa: E402
from client.supervisor import HomingScenario  # noqa: E402
from client.protocol import (  # noqa: E402
    DesynchronisedError,
    EdgeEvent,
    EdgeLost,
    ErrReply,
    FatalReport,
    MalformedReplyError,
    Notice,
    OkReply,
    ReplyParser,
    ScanFatalError,
    StatusReply,
    TruncatedLineError,
    UnsolicitedReplyError,
)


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


def pending_parser():
    parser = ReplyParser()
    parser.begin_request()
    return parser


# ---------------------------------------------------------------------------
# Parser fixtures (SPEC 4.3, C6)
# ---------------------------------------------------------------------------

def test_ok_fixtures():
    p = pending_parser()
    events = p.feed(b"OK MOVE 1000\n")
    eq(len(events), 1, "OK MOVE event count")
    eq(isinstance(events[0], OkReply), True, "OK MOVE type")
    eq(events[0].payload, "MOVE 1000", "OK MOVE payload")
    eq(p.pending, False, "OK MOVE clears pending")

    p = pending_parser()
    events = p.feed(b"OK\n")
    eq(len(events), 1, "OK event count")
    eq(events[0].payload, "", "OK empty payload")

    p = pending_parser()
    events = p.feed(b"OK MOVE 1000\r\n")
    eq(len(events), 1, "CRLF event count")
    eq(events[0].payload, "MOVE 1000", "CRLF payload")

    # Chunk split across read() calls: no partial reply after first chunk.
    p = pending_parser()
    first = p.feed(b"OK MOV")
    eq(first, [], "split chunk first part")
    eq(p.pending, True, "split chunk keeps pending")
    second = p.feed(b"E 1000\n")
    eq(len(second), 1, "split chunk completes once")
    eq(second[0].payload, "MOVE 1000", "split chunk payload")
    eq(p.pending, False, "split chunk clears pending")


def test_notice_fixtures():
    p = pending_parser()
    events = p.feed(b"WARN position assumed 0, not homed\nOK FORCEVALID 0\n")
    eq(len(events), 2, "WARN + OK event count")
    eq(isinstance(events[0], Notice), True, "WARN event is Notice")
    eq(events[0].kind, "WARN", "WARN kind")
    eq(events[0].text, "position assumed 0, not homed", "WARN text")
    eq(isinstance(events[1], OkReply), True, "FORCEVALID reply is OK")
    eq(events[1].payload, "FORCEVALID 0", "FORCEVALID payload")
    eq(p.pending, False, "OK clears pending after WARN")

    # A WARN or NOTE never pops a pending request.
    p = pending_parser()
    events = p.feed(b"WARN something\n")
    eq(len(events), 1, "WARN only")
    eq(isinstance(events[0], Notice), True, "WARN only Notice")
    eq(p.pending, True, "WARN does not pop pending")

    p = pending_parser()
    events = p.feed(b"NOTE a\nNOTE b\nOK BANNER\n")
    eq(len(events), 3, "two NOTEs + OK")
    eq([type(e) for e in events[:2]], [Notice, Notice], "NOTE types")
    eq([e.kind for e in events[:2]], ["NOTE", "NOTE"], "NOTE kinds")
    eq(isinstance(events[2], OkReply), True, "BANNER reply is OK")
    eq(events[2].payload, "BANNER", "BANNER payload")
    eq(len(p.notices), 2, "both NOTEs recorded for diagnostics")
    eq(p.pending, False, "OK clears pending after NOTEs")


def test_edge_dump_fixtures():
    p = pending_parser()
    seen = []
    p.edge_observer = seen.append
    events = p.feed(b"EDGE 0 10 STEP 1 +1\n")
    eq(len(events), 1, "EDGE event count")
    eq(isinstance(events[0], EdgeEvent), True, "EDGE type")
    edge = events[0]
    eq((edge.seq, edge.time_us, edge.signal, edge.level, edge.direction),
       (0, 10, "STEP", 1, 1), "EDGE fields")
    eq(len(seen), 1, "edge observer called")
    eq(seen[0].seq, 0, "observer seq")
    eq(p.pending, True, "EDGE does not pop pending")
    events = p.feed(
        b"OK EDGES 1 now_us=10 seq_next=1 step=1 dir=0 dirinv=0 "
        b"pos=INVALID steps=0\n"
    )
    eq(len(events), 1, "OK EDGES event count")
    eq(isinstance(events[0], OkReply), True, "OK EDGES type")
    eq(events[0].payload,
       "EDGES 1 now_us=10 seq_next=1 step=1 dir=0 dirinv=0 "
       "pos=INVALID steps=0", "OK EDGES payload")
    eq(p.pending, False, "OK EDGES clears pending")

    # Non-rising edges have direction 0; falling/dir lines parse.
    p = pending_parser()
    events = p.feed(b"EDGE 1 20 STEP 0 0\nEDGE 0 30 DIR 1 0\n")
    eq([e.direction for e in events], [0, 0], "non-rising directions")
    eq([e.signal for e in events], ["STEP", "DIR"], "edge signals")


def test_notices_inside_edges_dump():
    p = pending_parser()
    events = p.feed(
        b"EDGE 0 10 STEP 1 +1\n"
        b"NOTE edge dump note\n"
        b"WARN edge dump warning\n"
        b"EDGE 1 20 STEP 0 0\n"
        b"OK EDGES 2 now_us=20 seq_next=2 step=0 dir=0 dirinv=0 "
        b"pos=INVALID steps=0\n"
    )
    eq([type(e) for e in events],
       [EdgeEvent, Notice, Notice, EdgeEvent, OkReply],
       "NOTE and WARN inside EDGES dump event order")
    eq([e.kind for e in events if isinstance(e, Notice)],
       ["NOTE", "WARN"], "NOTE/WARN kinds inside EDGES dump")
    eq([e.text for e in events if isinstance(e, Notice)],
       ["edge dump note", "edge dump warning"],
       "NOTE/WARN texts inside EDGES dump")
    eq(len(p.notices), 2, "notices recorded for diagnostics")
    eq(len(p.edges), 2, "both EDGE lines parsed around notices")
    eq(len(events), 5, "all EDGES dump events returned")
    eq(p.pending, False, "OK EDGES clears pending after notices")
    eq(p.desynchronised, False, "notices inside EDGES dump keep sync")


def test_err_fixtures():
    p = pending_parser()
    events = p.feed(b"ERR RANGE SPEED\n")
    eq(len(events), 1, "ERR event count")
    eq(isinstance(events[0], ErrReply), True, "ERR type")
    eq((events[0].code, events[0].detail), ("RANGE", "SPEED"), "ERR fields")
    eq(p.pending, False, "ERR clears pending")

    p = pending_parser()
    events = p.feed(
        b"ERR RUNIDLE TIMEOUT elapsed_us=10 now_us=10 state=HOMING\n"
    )
    eq(isinstance(events[0], ErrReply), True, "ERR RUNIDLE type")
    eq(events[0].code, "RUNIDLE", "ERR RUNIDLE code")
    eq(events[0].detail, "TIMEOUT elapsed_us=10 now_us=10 state=HOMING",
       "ERR RUNIDLE detail")
    eq(isinstance(events[0], StatusReply), False, "ERR is not a STATUS")

    p = pending_parser()
    events = p.feed(b"ERR POSITION\n")
    eq((events[0].code, events[0].detail), ("POSITION", None), "ERR no detail")


def test_status_fixtures():
    p = pending_parser()
    events = p.feed(
        b"STATUS state=IDLE pos=0 steps=0 last_interval_us=0 late=0 "
        b"late_max=0 faults=0x00\n"
    )
    eq(len(events), 1, "STATUS event count")
    st = events[0]
    eq(isinstance(st, StatusReply), True, "STATUS type")
    eq((st.state, st.pos, st.pos_text, st.steps, st.last_interval_us,
        st.late, st.late_max, st.faults),
       ("IDLE", 0, "0", 0, 0, 0, 0, 0x00), "STATUS pos=0 fields")
    eq(st.valid_position, True, "pos=0 is valid")
    eq(p.pending, False, "STATUS clears pending")

    p = pending_parser()
    st = p.feed(
        b"STATUS state=FAULT pos=INVALID steps=50 last_interval_us=70711 "
        b"late=3 late_max=9 faults=0x01\n"
    )[0]
    eq((st.state, st.pos, st.pos_text, st.steps, st.last_interval_us,
        st.late, st.late_max, st.faults),
       ("FAULT", None, "INVALID", 50, 70711, 3, 9, 0x01),
       "STATUS pos=INVALID fields")
    eq(st.valid_position, False, "INVALID is not valid")

    p = pending_parser()
    st = p.feed(
        b"STATUS state=CRUISE pos=-2147483648 steps=18446744073709551615 "
        b"last_interval_us=4294967295 late=4294967295 late_max=4294967295 "
        b"faults=0xaf\n"
    )[0]
    eq((st.pos, st.steps, st.faults),
       (-2147483648, 18446744073709551615, 0xAF), "STATUS boundary values")


def test_status_malformed_fixtures():
    bad_status = [
        ("missing fields", b"STATUS state=IDLE pos=0\n"),
        ("missing faults",
         b"STATUS state=IDLE pos=0 steps=0 last_interval_us=0 late=0 "
         b"late_max=0\n"),
        ("one-digit fault mask",
         b"STATUS state=IDLE pos=0 steps=0 last_interval_us=0 late=0 "
         b"late_max=0 faults=0x0\n"),
        ("upper-case fault mask",
         b"STATUS state=IDLE pos=0 steps=0 last_interval_us=0 late=0 "
         b"late_max=0 faults=0x0A\n"),
        ("reordered fields",
         b"STATUS state=IDLE steps=0 pos=0 last_interval_us=0 late=0 "
         b"late_max=0 faults=0x00\n"),
        ("extra field",
         b"STATUS state=IDLE pos=0 steps=0 last_interval_us=0 late=0 "
         b"late_max=0 faults=0x00 extra=1\n"),
        ("duplicated field",
         b"STATUS state=IDLE state=IDLE pos=0 steps=0 last_interval_us=0 "
         b"late=0 late_max=0 faults=0x00\n"),
        ("pos out of int32",
         b"STATUS state=IDLE pos=2147483648 steps=0 last_interval_us=0 "
         b"late=0 late_max=0 faults=0x00\n"),
    ]
    for label, line in bad_status:
        p = pending_parser()
        expect_error(lambda p=p, line=line: p.feed(line),
                     MalformedReplyError, label)
        eq(p.desynchronised, True, f"{label}: desynchronised")


def test_malformed_line_fixtures():
    bad_lines = [
        ("OKX", b"OKX\n"),
        ("ERR without code", b"ERR\n"),
        ("blank line", b"\n"),
        ("CR only line", b"\r\n"),
        ("garbage", b"garbage\n"),
        ("NUL byte", b"OK\x00X\n"),
        ("tab control char", b"OK\tX\n"),
        ("OK whitespace payload", b"OK   \n"),
        ("lower-case err code", b"ERR range\n"),
        ("overlong line", b"A" * 4097 + b"\n"),
        ("bad EDGE", b"EDGE 0 10 STEP 1 x\n"),
        ("bad EDGE LOST", b"EDGE LOST x\n"),
    ]
    for label, data in bad_lines:
        p = pending_parser()
        expect_error(lambda p=p, data=data: p.feed(data),
                     MalformedReplyError, label)
        eq(p.desynchronised, True, f"{label}: desynchronised")
        eq(p.pending, False, f"{label}: pending dropped")

    # Exactly 4096 content bytes is not overlong; it is only an unknown line.
    line = b"X" * 4096 + b"\n"
    p = pending_parser()
    expect_error(lambda: p.feed(line), MalformedReplyError, "4096 bytes")
    try:
        p2 = pending_parser()
        p2.feed(line)
    except MalformedReplyError as exc:
        if "overlong" in str(exc):
            raise AssertionError("4096 bytes wrongly called overlong")


def test_truncated_line_fixtures():
    p = pending_parser()
    eq(p.feed(b"STAT"), [], "partial STAT yields no event")
    expect_error(p.eof, TruncatedLineError, "STAT then EOF")
    eq(p.desynchronised, True, "truncated line desynchronises")

    p = pending_parser()
    eq(p.feed(b"OK"), [], "partial OK yields no event")
    expect_error(p.eof, TruncatedLineError, "OK without LF then EOF")
    eq(p.desynchronised, True, "OK without LF desynchronises")

    p = pending_parser()
    eq(p.eof(), [], "clean EOF yields no events")
    eq(p.desynchronised, False, "clean EOF is not a truncation")


def test_fatal_and_edge_lost_fixtures():
    p = ReplyParser()
    events = p.feed(b"FATAL EDGES_OVERFLOW 3\n")
    eq(len(events), 1, "FATAL event count")
    eq(isinstance(events[0], FatalReport), True, "FATAL type")
    eq(events[0].kind, "FATAL", "FATAL kind")
    eq(events[0].count, 3, "FATAL count")
    eq(events[0].is_fatal, True, "FATAL is fatal")
    eq(p.scan_fatal, True, "FATAL sets scan_fatal")

    # Any line starting with FATAL is scan-fatal, not a terminal reply.
    p = parser = pending_parser()
    events = p.feed(b"OK MOVE 5\nFATAL EDGES_OVERFLOW 1\n")
    eq([type(e) for e in events], [OkReply, FatalReport], "reply then FATAL")
    eq(p.pending, False, "OK cleared pending; FATAL did not need pending")
    eq(p.scan_fatal, True, "FATAL after reply sets scan_fatal")
    eq(parser.notices, [], "FATAL is not a notice")

    p = ReplyParser()
    events = p.feed(b"FATAL unexpected report\n")
    eq(isinstance(events[0], FatalReport), True, "other FATAL type")
    eq(events[0].count, None, "other FATAL count")
    eq(p.scan_fatal, True, "other FATAL sets scan_fatal")

    p = ReplyParser()
    events = p.feed(b"EDGE LOST 5\n")
    eq(isinstance(events[0], EdgeLost), True, "EDGE LOST type")
    eq(events[0].count, 5, "EDGE LOST count")
    eq(events[0].is_fatal, True, "EDGE LOST n>0 is fatal")
    eq(p.scan_fatal, True, "EDGE LOST n>0 sets scan_fatal")

    p = ReplyParser()
    events = p.feed(b"EDGE LOST 0\n")
    eq(events[0].count, 0, "EDGE LOST 0 count")
    eq(events[0].is_fatal, False, "EDGE LOST 0 is not fatal")
    eq(p.scan_fatal, False, "EDGE LOST 0 does not set scan_fatal")

    p = pending_parser()
    events = p.feed(
        b"EDGE LOST 5\n"
        b"OK EDGES 0 now_us=0 seq_next=0 step=0 dir=0 dirinv=0 "
        b"pos=INVALID steps=0\n"
    )
    eq([type(e) for e in events], [EdgeLost, OkReply], "EDGE LOST then OK EDGES")
    eq(p.scan_fatal, True, "EDGE LOST in dump sets scan_fatal")
    eq(p.pending, False, "OK EDGES clears pending")


def test_unsolicited_reply_and_desync():
    p = ReplyParser()
    expect_error(lambda: p.feed(b"OK MOVE 1\n"), UnsolicitedReplyError,
                 "terminal reply with no pending request")
    eq(p.desynchronised, True, "unsolicited reply desynchronises")

    p = pending_parser()
    expect_error(lambda: p.feed(b"garbage\n"), MalformedReplyError,
                 "malformed line while pending")
    expect_error(lambda: p.feed(b"OK\n"), DesynchronisedError,
                 "feed after desynchronise")
    expect_error(p.begin_request, DesynchronisedError,
                 "begin_request after desynchronise")


# ---------------------------------------------------------------------------
# Axis link (real host program)
# ---------------------------------------------------------------------------

def test_axis_link_real_host():
    link = AxisLink()
    try:
        st = link.request("STATUS")
        eq(isinstance(st, StatusReply), True, "STATUS type")
        eq((st.state, st.pos, st.pos_text, st.steps, st.last_interval_us,
            st.late, st.late_max, st.faults),
           ("IDLE", None, "INVALID", 0, 0, 0, 0, 0x00), "host STATUS fields")

        err = link.request("MOVE 1")
        eq(isinstance(err, ErrReply), True, "MOVE 1 refused")
        eq((err.code, err.detail), ("POSITION", None), "ERR POSITION")

        ok = link.request("SET SPEED 250")
        eq(isinstance(ok, OkReply), True, "SET SPEED type")
        eq(ok.payload, "SPEED 250", "SET SPEED payload")
        ok = link.request("GET SPEED")
        eq(ok.payload, "SPEED 250", "GET SPEED payload")

        # FORCEVALID: WARN is skipped, OK FORCEVALID 0 is the terminal reply.
        ok = link.request("FORCEVALID")
        eq(isinstance(ok, OkReply), True, "FORCEVALID type")
        eq(ok.payload, "FORCEVALID 0", "FORCEVALID payload")
        eq(len(link._parser.notices), 1, "WARN recorded")
    finally:
        link.close()
    link.close()  # idempotent
    expect_error(lambda: link.request("STATUS"), LinkClosedError,
                 "request after close")


def test_axis_link_timeout_and_no_deadlock():
    # A helper process that never replies: reads one line, then sleeps.
    code = "import sys, time\nsys.stdin.readline()\ntime.sleep(60)\n"
    link = AxisLink(cmd=[sys.executable, "-u", "-c", code])
    try:
        t0 = time.monotonic()
        expect_error(lambda: link.request("STATUS", timeout=0.3),
                     LinkTimeout, "no reply within timeout")
        elapsed = time.monotonic() - t0
        if elapsed > 3.0:
            raise AssertionError(f"timeout took too long: {elapsed:.2f} s")
        expect_error(lambda: link.request("STATUS", timeout=0.3),
                     DesynchronisedError, "request after timeout")
    finally:
        t0 = time.monotonic()
        link.close()
        if time.monotonic() - t0 > 5.0:
            raise AssertionError("close hung on a silent host")

    # Host that replies once and exits: next request fails at once.
    code = (
        "import sys\n"
        "sys.stdin.readline()\n"
        "sys.stdout.write('OK X\\n'); sys.stdout.flush()\n"
    )
    link = AxisLink(cmd=[sys.executable, "-u", "-c", code])
    try:
        reply = link.request("FOO", timeout=2.0)
        eq(isinstance(reply, OkReply), True, "reply from exiting host")
        eq(reply.payload, "X", "reply payload from exiting host")
        time.sleep(0.1)
        t0 = time.monotonic()
        expect_error(lambda: link.request("STATUS", timeout=2.0),
                     HostExitedError, "host exited")
        if time.monotonic() - t0 > 2.0:
            raise AssertionError("request hung after host exit")
    finally:
        link.close()

    # Host that exits with a partial line: truncated-line error, no deadlock.
    code = (
        "import sys\n"
        "sys.stdin.readline()\n"
        "sys.stdout.write('OK'); sys.stdout.flush()\n"
    )
    link = AxisLink(cmd=[sys.executable, "-u", "-c", code])
    try:
        expect_error(lambda: link.request("FOO", timeout=2.0),
                     TruncatedLineError, "host exited with partial line")
    finally:
        link.close()


def test_trailing_fatal_fails_same_request():
    cases = (
        ("FATAL", "FATAL EDGES_OVERFLOW 17"),
        ("EDGE LOST", "EDGE LOST 4"),
    )
    for label, trailing in cases:
        code = (
            "import sys\n"
            "sys.stdin.readline()\n"
            f"sys.stdout.write('OK MOVE 5\\n{trailing}\\n')\n"
            "sys.stdout.flush()\n"
        )
        link = AxisLink(cmd=[sys.executable, "-u", "-c", code], timeout=2.0)
        try:
            expect_error(lambda link=link: link.request("MOVE 5"),
                         ScanFatalError, f"{label}: same request must fail")
            eq(isinstance(link.fatal_error, ScanFatalError), True,
               f"{label}: fatal_error is readable")
            expect_error(link.check_scan_fatal, ScanFatalError,
                         f"{label}: scan-loop check raises")
        finally:
            link.close()


def test_idle_terminal_not_accepted_as_next_reply():
    # The host prints a terminal line before it reads any command.  An edge
    # observer blocks the reader so "OK EARLY" is already in the pipe when
    # the next request begins.
    code = (
        "import sys, time\n"
        "sys.stdout.write('EDGE 0 10 STEP 1 +1\\n'); sys.stdout.flush()\n"
        "time.sleep(0.15)\n"
        "sys.stdout.write('OK EARLY\\n'); sys.stdout.flush()\n"
        "time.sleep(0.3)\n"
        "line = sys.stdin.readline()\n"
        "sys.stdout.write('OK LATE\\n'); sys.stdout.flush()\n"
    )
    link = AxisLink(cmd=[sys.executable, "-u", "-c", code], timeout=2.0)
    release = threading.Event()

    def observer(_edge):
        release.wait(2.0)

    link.edge_observer = observer
    timer = None
    try:
        time.sleep(0.35)  # reader is blocked in observer; OK EARLY in pipe
        timer = threading.Timer(0.05, release.set)
        timer.start()
        expect_error(lambda: link.request("PING", timeout=1.5),
                     DesynchronisedError,
                     "idle OK EARLY must not reply to PING")
    finally:
        release.set()
        if timer is not None:
            timer.cancel()
        link.close()


def test_caller_timeout_desynchronises():
    # A host that never reads stdin: a large command blocks the worker write,
    # so only the caller-side timeout can fire.
    code = "import time\ntime.sleep(30)\n"
    link = AxisLink(cmd=[sys.executable, "-u", "-c", code], timeout=0.2)
    try:
        t0 = time.monotonic()
        expect_error(lambda: link.request("X" * 200000, timeout=0.2),
                     LinkTimeout, "caller-side timeout on blocked write")
        elapsed = time.monotonic() - t0
        if elapsed > 3.0:
            raise AssertionError(f"caller timeout took too long: {elapsed:.2f} s")
        eq(link._parser.desynchronised, True,
           "caller timeout marks the link desynchronised")
        expect_error(lambda: link.request("STATUS", timeout=0.2),
                     DesynchronisedError, "request after caller timeout")
    finally:
        t0 = time.monotonic()
        link.close()
        if time.monotonic() - t0 > 5.0:
            raise AssertionError("close hung after blocked write")


def test_gate_timeout_desynchronises():
    link = AxisLink(timeout=1.0)
    holding = threading.Event()
    release = threading.Event()

    def hold_gate():
        with link.exclusive():
            holding.set()
            release.wait(2.0)

    holder = threading.Thread(target=hold_gate)
    holder.start()
    try:
        if not holding.wait(1.0):
            raise AssertionError("gate holder did not start")
        t0 = time.monotonic()
        expect_error(lambda: link.request("STATUS", timeout=0.15),
                     LinkTimeout, "gate acquisition timeout")
        if time.monotonic() - t0 > 1.0:
            raise AssertionError("gate timeout took too long")
        eq(link._parser.desynchronised, True,
           "gate timeout marks the link desynchronised")
    finally:
        release.set()
        holder.join(timeout=2.0)
        link.close()


# ---------------------------------------------------------------------------
# Gantry guards (real host program)
# ---------------------------------------------------------------------------

def test_gantry_move_before_home_refused():
    g = Gantry()
    try:
        expect_error(lambda: g.move("x", 5), NotHomedError, "MOVE before HOME")
        eq(g.links["x"].log, [], "no byte sent to X")
        eq(g.links["y"].log, [], "no byte sent to Y")
        expect_error(lambda: g.move("y", 0), NotHomedError, "MOVE 0 before HOME")
        eq(g.links["x"].log, [], "still no byte sent to X")
        eq(g.links["y"].log, [], "still no byte sent to Y")

        st = g.status("x")
        eq((st.state, st.pos, st.pos_text), ("IDLE", None, "INVALID"),
           "fresh host status")
    finally:
        g.close()


FAST_HOMING_PARAMS = (
    ("PULSE", 1),
    ("DIRSETUP", 1),
    ("DIRHOLD", 1),
    ("ACCEL", 100000),
    ("HOMESPEED", 1000),
    ("HOMEBACKOFF", 10),
)
UNREACHABLE_HOMING = HomingScenario(
    switch_mm=Fraction(-1000),
    release_mm=Fraction(-999),
)


def prepare_fast_homing(gantry, axis):
    for name, value in FAST_HOMING_PARAMS:
        gantry.set(axis, name, value)


class HomeProbe:
    """Records the homed flag at the moment HOME is sent to the link."""

    def __init__(self, inner, gantry, axis):
        self.inner = inner
        self.gantry = gantry
        self.axis = axis
        self.homed_at_home = []
        self.log = inner.log

    def request(self, text, timeout=None):
        if text == "HOME":
            self.homed_at_home.append(self.gantry.is_homed(self.axis))
        return self.inner.request(text, timeout)

    def close(self):
        return self.inner.close()

    def __getattr__(self, name):
        return getattr(self.inner, name)


class StopDuringHomeProbe:
    """Sends STOP through the gantry when homing asserts the limit."""

    def __init__(self, inner, gantry, axis):
        self.inner = inner
        self.gantry = gantry
        self.axis = axis
        self.stop_sent = False
        self.log = inner.log

    def request(self, text, timeout=None):
        if text == "LIMIT 1" and not self.stop_sent:
            self.stop_sent = True
            self.gantry.stop(self.axis)
        return self.inner.request(text, timeout)

    def close(self):
        return self.inner.close()

    def __getattr__(self, name):
        return getattr(self.inner, name)


def test_gantry_home_move_and_flag_cleared():
    g = Gantry(trailing_wait=0.0)
    try:
        eq(hasattr(Gantry, "home"), False, "legacy Gantry.home removed")
        prepare_fast_homing(g, "x")
        probe = HomeProbe(g.links["x"], g, "x")
        g.links["x"] = probe
        eq(g.is_homed("x"), False, "not homed at start")
        result = g.home_supervised("x", scenario=HomingScenario())
        eq(result.ok, True, "home_supervised success")
        eq(probe.homed_at_home, [False],
           "homed flag cleared before HOME sent")
        st = result.status
        eq(isinstance(st, StatusReply), True, "home returns status")
        eq((st.state, st.pos, st.pos_text), ("IDLE", 0, "0"), "home status")
        eq(st.faults & 0x08, 0, "no HOMING_FAILED")
        eq(g.is_homed("x"), True, "homed after success")
        eq(g.is_homed("y"), False, "Y unaffected")

        # Host run of this home sequence: 20 steps for homing + 3 for MOVE.
        eq(st.steps, 20, "homing used 20 steps")
        st = g.move("x", 3)
        eq((st.state, st.pos, st.steps), ("IDLE", 3, 23), "MOVE 3 from home")
        expect_error(lambda: g.move("y", 3), NotHomedError, "Y not homed")

        # Starting a HOME clears the homed flag before HOME is sent.
        result = g.home_supervised("x", scenario=UNREACHABLE_HOMING)
        eq(probe.homed_at_home, [False, False],
           "homed flag cleared before second HOME sent")
        eq(result.ok, False, "failed HOME result not ok")
        st = result.status
        eq(st.state, "FAULT", "failed HOME ends in FAULT")
        eq(st.faults & 0x08, 0x08, "failed HOME sets HOMING_FAILED")
        eq(st.pos, None, "failed HOME leaves position invalid")
        eq(g.is_homed("x"), False, "failed HOME leaves homed false")
        log_len = len(probe.log)
        expect_error(lambda: g.move("x", 1), NotHomedError,
                     "MOVE after failed HOME")
        eq(len(probe.log), log_len, "MOVE after failure sent nothing")
    finally:
        g.close()


def test_gantry_supervised_home_stop_leaves_not_homed():
    g = Gantry(trailing_wait=0.0)
    try:
        prepare_fast_homing(g, "x")
        probe = StopDuringHomeProbe(g.links["x"], g, "x")
        g.links["x"] = probe
        result = g.home_supervised("x", scenario=HomingScenario())
        eq(probe.stop_sent, True, "STOP sent during supervised HOME")
        eq(result.ok, False, "STOP during HOME is not a successful home")
        eq(g.is_homed("x"), False, "STOP during HOME leaves homed false")
        expect_error(lambda: g.move("x", 1), NotHomedError,
                     "MOVE after STOP during HOME")
    finally:
        g.close()


def test_gantry_stop_clears_homed():
    g = Gantry(trailing_wait=0.0)
    try:
        prepare_fast_homing(g, "x")
        result = g.home_supervised("x", scenario=HomingScenario())
        eq(result.ok, True, "home before STOP")
        eq(g.is_homed("x"), True, "homed before STOP")
        g.stop("x")
        eq(g.is_homed("x"), False, "STOP leaves homed false")
        expect_error(lambda: g.move("x", 1), NotHomedError, "MOVE after STOP")
    finally:
        g.close()


def test_gantry_bench_override():
    g = Gantry()
    try:
        expect_error(lambda: g.move("x", 2), NotHomedError, "MOVE before override")
        eq(g.links["x"].log, [], "no byte sent before override")

        reply = g.force_valid("x")
        eq(isinstance(reply, OkReply), True, "FORCEVALID type")
        eq(reply.payload, "FORCEVALID 0", "FORCEVALID payload")
        eq(g.is_bench_valid("x"), True, "bench_valid set")
        eq(g.is_homed("x"), False, "bench override does not set homed")
        eq(g.bench_log, [("x", "position assumed 0, not homed")],
           "bench override logged")
        pairs = g.links["x"].log
        eq(pairs[-1][0], "FORCEVALID", "FORCEVALID logged with its OK reply")
        eq(isinstance(pairs[-1][1], OkReply), True, "WARN was not the reply")
        eq(pairs[-1][1].payload, "FORCEVALID 0", "paired reply payload")

        st = g.move("x", 2)
        eq((st.state, st.pos), ("IDLE", 2), "MOVE allowed by bench override")
        eq(g.is_homed("x"), False, "still not homed after bench MOVE")
        expect_error(lambda: g.move("y", 2), NotHomedError, "Y has no override")
    finally:
        g.close()


def test_gantry_forcevalid_refused():
    g = Gantry()
    try:
        link = g.links["x"]
        link.request("FORCEVALID")
        link.request("LIMIT 1")
        link.request("MOVE 5")
        link.request("RUNIDLE 60000000")  # LIMIT_HIT fault
        reply = g.force_valid("x")
        eq(isinstance(reply, ErrReply), True, "FORCEVALID refused")
        eq(reply.code, "FAULT", "FORCEVALID refusal code")
        eq(g.is_bench_valid("x"), False, "refused FORCEVALID sets no override")
        expect_error(lambda: g.move("x", 1), NotHomedError,
                     "MOVE after refused FORCEVALID")
    finally:
        g.close()


# ---------------------------------------------------------------------------
# Keepalive (real host program)
# ---------------------------------------------------------------------------

EXPECTED_KEEPALIVE_REPLIES = {
    "KEEPALIVE": ("OK", "KEEPALIVE"),
    "SET SPEED 250": ("OK", "SPEED 250"),
    "GET SPEED": ("OK", "SPEED 250"),
}


def test_keepalive_no_interleave():
    link = AxisLink()
    ka = KeepAlive(link, interval=0.01)
    try:
        ka.start()
        # Simulate an outstanding command: keepalives fall due while the
        # request/response lock is held, and must wait behind it.
        with link.exclusive():
            time.sleep(0.08)
        for _ in range(20):
            r = link.request("SET SPEED 250")
            eq(isinstance(r, OkReply), True, "SET SPEED type")
            eq(r.payload, "SPEED 250", "SET SPEED payload")
            r = link.request("GET SPEED")
            eq(isinstance(r, OkReply), True, "GET SPEED type")
            eq(r.payload, "SPEED 250", "GET SPEED payload")
            r = link.request("STATUS")
            eq(isinstance(r, StatusReply), True, "STATUS type")
            eq(r.state, "IDLE", "STATUS state")
        time.sleep(0.05)
        ka.stop()
        eq(ka.errors, [], "keepalive errors")
        if ka.sent < 1:
            raise AssertionError(f"keepalive was not sent: sent={ka.sent}")
        keepalive_replies = 0
        for command, reply in link.log:
            if command == "STATUS":
                eq(isinstance(reply, StatusReply), True, "STATUS reply type")
                eq((reply.state, reply.pos), ("IDLE", None),
                   "STATUS paired with its own reply")
            elif command in EXPECTED_KEEPALIVE_REPLIES:
                kind, payload = EXPECTED_KEEPALIVE_REPLIES[command]
                eq(isinstance(reply, OkReply), True, f"{command} reply type")
                eq((kind, reply.payload), (kind, payload),
                   f"{command} paired with its own reply")
                if command == "KEEPALIVE":
                    keepalive_replies += 1
            else:
                raise AssertionError(f"unexpected command in log: {command!r}")
        eq(keepalive_replies, ka.sent, "every keepalive got OK KEEPALIVE")
        eq(link._parser.desynchronised, False, "link not desynchronised")
    finally:
        ka.stop()
        link.close()


def test_keepalive_delayed_command():
    # The host delays its SLOW reply by 200 ms.  Keepalives fall due every
    # 50 ms and must wait behind that command; every command/reply pair in
    # the link log must match.
    code = (
        "import sys, time\n"
        "for line in sys.stdin:\n"
        "    cmd = line.strip()\n"
        "    if cmd == 'SLOW':\n"
        "        time.sleep(0.2)\n"
        "        sys.stdout.write('OK SLOW\\n')\n"
        "    elif cmd == 'PING':\n"
        "        sys.stdout.write('OK PING\\n')\n"
        "    elif cmd == 'KEEPALIVE':\n"
        "        sys.stdout.write('OK KEEPALIVE\\n')\n"
        "    else:\n"
        "        sys.stdout.write('ERR SYNTAX\\n')\n"
        "    sys.stdout.flush()\n"
    )
    link = AxisLink(cmd=[sys.executable, "-u", "-c", code], timeout=2.0)
    ka = KeepAlive(link, interval=0.05)
    try:
        ka.start()
        reply = link.request("SLOW")
        eq(isinstance(reply, OkReply), True, "SLOW reply type")
        eq(reply.payload, "SLOW", "SLOW reply payload")
        for _ in range(6):
            reply = link.request("PING")
            eq(isinstance(reply, OkReply), True, "PING reply type")
            eq(reply.payload, "PING", "PING reply payload")
        time.sleep(0.12)
        ka.stop()
        eq(ka.errors, [], "keepalive errors")
        if ka.sent < 1:
            raise AssertionError(f"keepalive was not sent: sent={ka.sent}")
        expected = {
            "SLOW": "SLOW",
            "PING": "PING",
            "KEEPALIVE": "KEEPALIVE",
        }
        keepalive_replies = 0
        for command, reply in link.log:
            eq(isinstance(reply, OkReply), True,
               f"{command!r} reply type")
            if command not in expected:
                raise AssertionError(f"unexpected command in log: {command!r}")
            eq(reply.payload, expected[command],
               f"{command!r} paired with its own reply")
            if command == "KEEPALIVE":
                keepalive_replies += 1
        eq(keepalive_replies, ka.sent,
           "every keepalive got OK KEEPALIVE")
        eq(link._parser.desynchronised, False, "link not desynchronised")
    finally:
        ka.stop()
        link.close()


def test_keepalive_stop():
    link = AxisLink()
    ka = KeepAlive(link, interval=0.02)
    try:
        ka.start()
        time.sleep(0.13)
        count = ka.sent
        if count < 2:
            raise AssertionError(f"keepalive interval too slow: sent={count}")
        ka.stop()
        stopped_at = ka.sent
        time.sleep(0.08)
        eq(ka.sent, stopped_at, "no keepalive after stop")
        eq(ka.errors, [], "keepalive errors")
        reply = link.request("KEEPALIVE")
        eq(isinstance(reply, OkReply), True, "manual KEEPALIVE type")
        eq(reply.payload, "KEEPALIVE", "manual KEEPALIVE payload")
    finally:
        ka.stop()
        link.close()


TESTS = [
    test_ok_fixtures,
    test_notice_fixtures,
    test_edge_dump_fixtures,
    test_notices_inside_edges_dump,
    test_err_fixtures,
    test_status_fixtures,
    test_status_malformed_fixtures,
    test_malformed_line_fixtures,
    test_truncated_line_fixtures,
    test_fatal_and_edge_lost_fixtures,
    test_unsolicited_reply_and_desync,
    test_axis_link_real_host,
    test_axis_link_timeout_and_no_deadlock,
    test_trailing_fatal_fails_same_request,
    test_idle_terminal_not_accepted_as_next_reply,
    test_caller_timeout_desynchronises,
    test_gate_timeout_desynchronises,
    test_gantry_move_before_home_refused,
    test_gantry_home_move_and_flag_cleared,
    test_gantry_supervised_home_stop_leaves_not_homed,
    test_gantry_stop_clears_homed,
    test_gantry_bench_override,
    test_gantry_forcevalid_refused,
    test_keepalive_no_interleave,
    test_keepalive_delayed_command,
    test_keepalive_stop,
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
