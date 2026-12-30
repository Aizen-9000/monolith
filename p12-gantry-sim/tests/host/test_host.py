#!/usr/bin/env python3
"""Host acceptance tests for p12-gantry-sim Stage 1 (SPEC Sections 2.6 and C7)."""

import hashlib
import os
import queue
import re
import shutil
import subprocess
import sys
import tempfile
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
P01 = ROOT.parent / "p01-motion"
HOST_DIR = ROOT / "host"


def host_exe():
    env = os.environ.get("HOST_BIN")
    if env:
        return Path(env)
    exe = HOST_DIR / ("gantry_host.exe" if os.name == "nt" else "gantry_host")
    return exe


class Host:
    def __init__(self):
        self.proc = subprocess.Popen(
            [str(host_exe())],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            bufsize=0,
        )

    def send_raw(self, data):
        self.proc.stdin.write(data)
        self.proc.stdin.flush()

    def read_line(self):
        raw = self.proc.stdout.readline()
        if not raw:
            raise AssertionError("unexpected EOF from host")
        if not raw.endswith(b"\n"):
            raise AssertionError(f"reply not LF terminated: {raw!r}")
        if raw.endswith(b"\r\n"):
            raise AssertionError(f"reply uses CRLF: {raw!r}")
        return raw[:-1].decode("ascii")

    def read_until_terminal(self):
        lines = []
        while True:
            line = self.read_line()
            lines.append(line)
            if line.startswith("OK") or line.startswith("ERR") or line.startswith("STATUS"):
                return lines

    def cmd(self, text, eol="\n"):
        self.send_raw(text.encode("ascii") + eol.encode("ascii"))
        return self.read_until_terminal()

    def cmd1(self, text):
        lines = self.cmd(text)
        if len(lines) != 1:
            raise AssertionError(f"{text!r}: expected 1 line, got {lines!r}")
        return lines[0]

    def close(self):
        try:
            self.proc.stdin.close()
        except Exception:
            pass
        try:
            self.proc.wait(timeout=5)
        except Exception:
            self.proc.kill()
            self.proc.wait()


def eq(actual, expected, label=""):
    if actual != expected:
        raise AssertionError(f"{label}\n  expected: {expected!r}\n  actual:   {actual!r}")


def parse_edges(lines):
    edges = []
    terminal = lines[-1]
    for line in lines[:-1]:
        if not line.startswith("EDGE "):
            raise AssertionError(f"unexpected non-EDGE line: {line!r}")
        parts = line.split(" ")
        eq(len(parts), 6, f"EDGE field count: {line!r}")
        seq = int(parts[1])
        time_us = int(parts[2])
        signal = parts[3]
        level = int(parts[4])
        direction = int(parts[5])
        edges.append((seq, time_us, signal, level, direction))
    m = re.fullmatch(
        r"OK EDGES (\d+) now_us=(\d+) seq_next=(\d+) step=([01]) dir=([01]) "
        r"dirinv=([01]) pos=(-?\d+|INVALID) steps=(\d+)",
        terminal,
    )
    if not m:
        raise AssertionError(f"bad OK EDGES line: {terminal!r}")
    return edges, {
        "count": int(m.group(1)),
        "now_us": int(m.group(2)),
        "seq_next": int(m.group(3)),
        "step": int(m.group(4)),
        "dir": int(m.group(5)),
        "dirinv": int(m.group(6)),
        "pos": m.group(7),
        "steps": int(m.group(8)),
        "raw": terminal,
    }


def status_fields(line):
    m = re.fullmatch(
        r"STATUS state=(IDLE|ACCEL|CRUISE|DECEL|HOMING|FAULT) "
        r"pos=(-?\d+|INVALID) steps=(\d+) last_interval_us=(\d+) late=(\d+) "
        r"late_max=(\d+) faults=0x([0-9a-f]{2})",
        line,
    )
    if not m:
        raise AssertionError(f"bad STATUS line: {line!r}")
    return {
        "state": m.group(1),
        "pos": m.group(2),
        "steps": int(m.group(3)),
        "last_interval_us": int(m.group(4)),
        "late": int(m.group(5)),
        "late_max": int(m.group(6)),
        "faults": m.group(7),
    }


EXPECTED_P01_HASHES = {
    "src/stepper_core.c": "b98f103742c9908b7c8d317a2f030431a978de5508f7bd3f71c9fe57a3a67172",
    "src/mock_hal.c": "edf97c217e233cdffa0ff2991401380c962169a9726ad96f4f1e544e8d4bf2ae",
    "include/stepper_core.h": "9b0f3ea8d26e82aab65d943a7b34f2a8a49a39de35171f3a5633415209352009",
    "include/stepper_hal.h": "3511a15e4e1a46a301062b83620b43f8a607fbe74d59674ecbe6ed2f49e50e48",
    "include/mock_hal.h": "858f91a9c7388b28ab9c9bd24a2ea28a88b483e821d90bcc0db2aeb00c7c5fcb",
}


def test_build_provenance():
    build_text = (HOST_DIR / "BUILD.md").read_text(encoding="utf-8")
    for needed in [
        "../p01-motion/src/stepper_core.c",
        "../p01-motion/src/mock_hal.c",
        "-std=c99",
        "-Wall",
        "-Wextra",
        "-Wpedantic",
        "-Wconversion",
        "-O2",
    ]:
        if needed not in build_text:
            raise AssertionError(f"BUILD.md missing {needed!r}")
    for name in ["stepper_core.c", "mock_hal.c", "stepper_core.h",
                 "stepper_hal.h", "mock_hal.h"]:
        if (HOST_DIR / name).exists():
            raise AssertionError(f"copied core file in host/: {name}")
    for rel, expected in EXPECTED_P01_HASHES.items():
        digest = hashlib.sha256((P01 / rel).read_bytes()).hexdigest()
        eq(digest, expected, f"SHA-256 changed for {rel}")
    if not host_exe().exists():
        raise AssertionError(f"host binary not built: {host_exe()}")


DIRECT_HELPER_SOURCE = r"""
#include "stepper_core.h"
#include "mock_hal.h"
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
int main(void)
{
    stepper_core_t core;
    char line[256];
    char reply[256];
#ifdef _WIN32
    (void)_setmode(_fileno(stdout), _O_BINARY);
    (void)_setmode(_fileno(stdin), _O_BINARY);
#endif
    mock_hal_reset();
    stepper_core_init(&core);
    stepper_core_abort(&core);
    while (fgets(line, sizeof(line), stdin) != NULL) {
        size_t n = strlen(line);
        if (n > 0U && line[n - 1U] == '\n') line[--n] = '\0';
        if (n > 0U && line[n - 1U] == '\r') line[--n] = '\0';
        stepper_core_command(&core, line, reply, sizeof(reply));
        printf("%s\n", reply);
        (void)fflush(stdout);
    }
    return 0;
}
"""


def test_direct_core_equivalence():
    commands = [
        "STATUS",
        "MOVE 0",
        "MOVE 10",
        "GET SPEED",
        "SET SPEED 250",
        "GET SPEED",
        "SET SPEED 0",
        "SET SPEED 999999999999999999999999",
        "SET BOGUS 1",
        "SET",
        "GET BOGUS",
        "PROFILE",
        "SET LIMITPOL 1",
        "GET LIMITPOL",
        "SET LIMITPOL 0",
        "SET DIRINV 1",
        "GET DIRINV",
        "RESET",
        "GET DIRINV",
        "STATUS",
        "MOVE 0",
        "CLEARFAULT",
        "STATUS",
        "HOME",
        "STOP",
        "STATUS",
        "CLERFAULT",
        "STATUS extra",
    ]
    cc = os.environ.get("CC", "gcc")
    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        src = td_path / "direct_helper.c"
        src.write_text(DIRECT_HELPER_SOURCE, encoding="utf-8")
        exe = td_path / ("direct_helper.exe" if os.name == "nt" else "direct_helper")
        build = subprocess.run(
            [
                cc, "-std=c99", "-O2",
                f"-I{P01 / 'include'}", str(src),
                str(P01 / "src" / "stepper_core.c"),
                str(P01 / "src" / "mock_hal.c"),
                "-o", str(exe),
            ],
            capture_output=True, text=True,
        )
        if build.returncode != 0:
            raise AssertionError(f"helper build failed:\n{build.stdout}\n{build.stderr}")
        payload = "".join(c + "\n" for c in commands).encode("ascii")
        ref = subprocess.run(
            [str(exe)], input=payload, capture_output=True, check=True
        )
        ref_lines = ref.stdout.decode("ascii").splitlines()
        h = Host()
        try:
            host_lines = [h.cmd1(c) for c in commands]
        finally:
            h.close()
        eq(len(host_lines), len(commands), "reply count")
        for c, got, want in zip(commands, host_lines, ref_lines):
            eq(got, want, f"direct core difference for {c!r}")


def test_startup_and_position():
    h = Host()
    try:
        eq(h.cmd1("STATUS"),
           "STATUS state=IDLE pos=INVALID steps=0 last_interval_us=0 "
           "late=0 late_max=0 faults=0x00")
        eq(h.cmd1("MOVE 0"), "ERR POSITION")
        eq(h.cmd1("MOVE 1"), "ERR POSITION")
        st = status_fields(h.cmd1("STATUS"))
        eq(st["pos"], "INVALID")
        eq(st["faults"], "01")
        lines = h.cmd("FORCEVALID")
        eq(lines, ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
        eq(h.cmd1("MOVE 0"), "OK MOVE 0")
        st = status_fields(h.cmd1("STATUS"))
        eq(st["pos"], "0")
        eq(st["faults"], "01")
    finally:
        h.close()


def test_advance():
    h = Host()
    try:
        eq(h.cmd1("ADVANCE 0"), "OK ADVANCE now_us=0")
        eq(h.cmd1("ADVANCE 12345"), "OK ADVANCE now_us=12345")
        eq(h.cmd1("ADVANCE 4294967295"), "OK ADVANCE now_us=4294979640")
        eq(h.cmd1("ADVANCE 1"), "OK ADVANCE now_us=4294979641")
        for bad in ["ADVANCE", "ADVANCE -1", "ADVANCE abc", "ADVANCE 1 2",
                    "ADVANCE 12x", "ADVANCE +1"]:
            eq(h.cmd1(bad), "ERR SYNTAX", bad)
        eq(h.cmd1("ADVANCE 4294967296"), "ERR RANGE")
        eq(h.cmd1("ADVANCE 999999999999999999999999999999"), "ERR RANGE")
    finally:
        h.close()

    h = Host()
    try:
        eq(h.cmd("FORCEVALID"), ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
        eq(h.cmd1("MOVE 1"), "OK MOVE 1")
        eq(h.cmd1("ADVANCE 200000"), "OK ADVANCE now_us=200000")
        st = status_fields(h.cmd1("STATUS"))
        eq(st["state"], "IDLE")
        eq(st["pos"], "1")
        eq(st["steps"], 1)
        lines = h.cmd("EDGES")
        eq(lines[0].startswith("EDGE "), True, "movement produced edges")
    finally:
        h.close()


def test_runidle():
    h = Host()
    try:
        eq(h.cmd1("RUNIDLE"), "OK RUNIDLE elapsed_us=0 now_us=0 state=IDLE")
        eq(h.cmd1("RUNIDLE 0"), "OK RUNIDLE elapsed_us=0 now_us=0 state=IDLE")
        eq(h.cmd1("RUNIDLE 1 2"), "ERR SYNTAX")
        eq(h.cmd1("RUNIDLE -1"), "ERR SYNTAX")
        eq(h.cmd1("RUNIDLE abc"), "ERR SYNTAX")
        eq(h.cmd1("RUNIDLE 4294967296"), "ERR RANGE")
    finally:
        h.close()

    # Timeout preserves motion; zero timeout while active times out.
    h = Host()
    try:
        eq(h.cmd("FORCEVALID"), ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
        eq(h.cmd1("MOVE 100"), "OK MOVE 100")
        eq(h.cmd1("RUNIDLE 0"),
           "ERR RUNIDLE TIMEOUT elapsed_us=0 now_us=0 state=ACCEL")
        eq(h.cmd1("RUNIDLE 1000"),
           "ERR RUNIDLE TIMEOUT elapsed_us=1000 now_us=1000 state=ACCEL")
        st = status_fields(h.cmd1("STATUS"))
        eq(st["state"], "ACCEL")
        lines = h.cmd("RUNIDLE 100000000")
        eq(len(lines), 1)
        m = re.fullmatch(
            r"OK RUNIDLE elapsed_us=(\d+) now_us=(\d+) state=IDLE", lines[0]
        )
        if not m:
            raise AssertionError(f"bad RUNIDLE success line: {lines[0]!r}")
        eq(int(m.group(1)), int(m.group(2)) - 1000)
        st = status_fields(h.cmd1("STATUS"))
        eq(st["state"], "IDLE")
        eq(st["pos"], "100")
        eq(st["steps"], 100)
    finally:
        h.close()

    # FAULT terminal state is success; advancing from FAULT does not clear it.
    h = Host()
    try:
        eq(h.cmd("FORCEVALID"), ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
        eq(h.cmd1("LIMIT 1"), "OK LIMIT 1")
        eq(h.cmd1("MOVE 5"), "OK MOVE 5")
        lines = h.cmd("RUNIDLE")
        eq(len(lines), 1)
        m = re.fullmatch(
            r"OK RUNIDLE elapsed_us=(\d+) now_us=(\d+) state=FAULT", lines[0]
        )
        if not m:
            raise AssertionError(f"bad RUNIDLE FAULT line: {lines[0]!r}")
        now = int(m.group(2))
        eq(h.cmd1("RUNIDLE"),
           f"OK RUNIDLE elapsed_us=0 now_us={now} state=FAULT")
        eq(h.cmd1("ADVANCE 100"), f"OK ADVANCE now_us={now + 100}")
        st = status_fields(h.cmd1("STATUS"))
        eq(st["state"], "FAULT")
        eq(st["faults"], "02")
    finally:
        h.close()

    # Default 120 s limit.
    h = Host()
    try:
        eq(h.cmd1("SET ACCEL 1"), "OK ACCEL 1")
        eq(h.cmd("FORCEVALID"), ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
        eq(h.cmd1("MOVE 100000"), "OK MOVE 100000")
        eq(h.cmd1("RUNIDLE"),
           "ERR RUNIDLE TIMEOUT elapsed_us=120000000 now_us=120000000 state=ACCEL")
    finally:
        h.close()


PROBE_SOURCE_TEMPLATE = r"""
#define main host_program_main_hidden
#include "host_main.c"
#undef main
#include <stdio.h>
int main(void)
{
    mock_hal_reset();
    stepper_core_init(&g_core);
    stepper_core_abort(&g_core);

    g_limit_logical[0] = 1U; g_limit_logical[1] = 0U;
    g_core.limit_pol = 0U; host_write_limit_raw();
    printf("pol0 L1 raw=0x%x\n", (unsigned)mock_hal_limit_raw_mask());
    g_limit_logical[0] = 0U; g_limit_logical[1] = 0U;
    g_core.limit_pol = 0U; host_write_limit_raw();
    printf("pol0 L0 raw=0x%x\n", (unsigned)mock_hal_limit_raw_mask());
    g_limit_logical[0] = 1U; g_limit_logical[1] = 0U;
    g_core.limit_pol = 1U; host_write_limit_raw();
    printf("pol1 L1 raw=0x%x\n", (unsigned)mock_hal_limit_raw_mask());
    g_limit_logical[0] = 0U; g_limit_logical[1] = 0U;
    g_core.limit_pol = 1U; host_write_limit_raw();
    printf("pol1 L0 raw=0x%x\n", (unsigned)mock_hal_limit_raw_mask());

    mock_hal_reset();
    stepper_core_init(&g_core);
    stepper_core_abort(&g_core);
    g_core.state = 1U; /* ACCEL with no pending callback */
    host_cmd_runidle(1, NULL);
    return 0;
}
"""


def test_limit_channel1_and_stalled_probe():
    """White-box probe: channel 1 raw stays deasserted; STALLED branch works."""
    cc = os.environ.get("CC", "gcc")
    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        src = td_path / "probe.c"
        src.write_text(PROBE_SOURCE_TEMPLATE, encoding="utf-8")
        exe = td_path / ("probe.exe" if os.name == "nt" else "probe")
        build = subprocess.run(
            [
                cc, "-std=c99", "-Wall", "-Wextra", "-Wpedantic", "-Wconversion", "-O2",
                f"-I{P01 / 'include'}", f"-I{HOST_DIR}",
                str(src),
                str(P01 / "src" / "stepper_core.c"),
                str(P01 / "src" / "mock_hal.c"),
                "-o", str(exe),
            ],
            capture_output=True, text=True,
        )
        if build.returncode != 0:
            raise AssertionError(f"probe build failed:\n{build.stdout}\n{build.stderr}")
        out = subprocess.run([str(exe)], capture_output=True, check=True).stdout
        lines = out.decode("ascii").splitlines()
        eq(lines, [
            "pol0 L1 raw=0x2",
            "pol0 L0 raw=0x3",
            "pol1 L1 raw=0x1",
            "pol1 L0 raw=0x0",
            "ERR RUNIDLE STALLED elapsed_us=0 now_us=0 state=ACCEL",
        ])


def test_edges_edge_cases():
    h = Host()
    try:
        eq(h.cmd1("EDGES"),
           "OK EDGES 0 now_us=0 seq_next=0 step=0 dir=0 dirinv=0 "
           "pos=INVALID steps=0")
        eq(h.cmd1("EDGES 1"), "ERR SYNTAX")
        eq(h.cmd1("ADVANCE 55"), "OK ADVANCE now_us=55")
        eq(h.cmd("FORCEVALID"), ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
        eq(h.cmd1("MOVE 2"), "OK MOVE 2")
        eq(h.cmd1("RUNIDLE 100000000").startswith("OK RUNIDLE "), True)
        before_status = h.cmd1("STATUS")
        lines = h.cmd("EDGES")
        edges, term = parse_edges(lines)
        eq(term["count"], len(edges), "EDGE count")
        eq(term["count"] > 0, True, "nonempty dump")
        eq(term["seq_next"], len(edges), "seq_next")
        if term["now_us"] < 55:
            raise AssertionError("now moved backwards")
        eq(term["pos"], "2")
        eq(term["steps"], 2)
        seqs = [e[0] for e in edges]
        eq(seqs, list(range(0, len(edges))), "edge sequence numbers")
        times = [e[1] for e in edges]
        eq(times, sorted(times), "edge times monotone")
        rising = [e for e in edges if e[2] == "STEP" and e[3] == 1]
        falling = [e for e in edges if e[2] == "STEP" and e[3] == 0]
        eq(len(rising), 2, "two STEP rises")
        eq(len(falling), 2, "two STEP falls")
        eq([e[4] for e in rising], [1, 1], "positive directions")
        eq([e[4] for e in falling], [0, 0], "falling direction 0")
        eq(all(e[4] == 0 for e in edges if e[2] == "DIR"), True, "DIR direction 0")
        eq(h.cmd1("STATUS"), before_status)
        eq(h.cmd1("EDGES"),
           f"OK EDGES 0 now_us={term['now_us']} seq_next={len(edges)} "
           f"step={term['step']} dir={term['dir']} dirinv={term['dirinv']} "
           f"pos={term['pos']} steps={term['steps']}")

        # Reverse move and DIRINV change while idle.
        eq(h.cmd1("SET DIRINV 1"), "OK DIRINV 1")
        eq(h.cmd1("MOVE -3"), "OK MOVE -3")
        lines = h.cmd("RUNIDLE 100000000")
        eq(lines[-1].startswith("OK RUNIDLE "), True)
        lines = h.cmd("EDGES")
        edges2, term2 = parse_edges(lines)
        eq(term2["seq_next"], term["seq_next"] + len(edges2))
        eq(term2["dirinv"], 1)
        eq([e[0] for e in edges2],
           list(range(term["seq_next"], term["seq_next"] + len(edges2))))
        rises = [e for e in edges2 if e[2] == "STEP" and e[3] == 1]
        eq(len(rises), 3)
        eq([e[4] for e in rises], [-1, -1, -1], "negative directions")
        eq(all(e[4] == 0 for e in edges2 if not (e[2] == "STEP" and e[3] == 1)),
           True, "non-rising direction 0")
        st = status_fields(h.cmd1("STATUS"))
        eq(st["pos"], "-1")
        eq(st["steps"], 5)
    finally:
        h.close()


def test_edge_replay_100_moves():
    h = Host()
    try:
        eq(h.cmd("FORCEVALID"), ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
        expected_pos = 0
        expected_steps = 0
        replay_pos = 0
        replay_steps = 0
        next_seq = 0
        last_time = -1
        dirinv = 0
        total_edges = 0
        for i in range(100):
            if i % 17 == 10:
                dirinv ^= 1
                eq(h.cmd1(f"SET DIRINV {dirinv}"), f"OK DIRINV {dirinv}")
            delta = (1 + (i % 5)) * (-1 if (i % 3 == 1) else 1)
            eq(h.cmd1(f"MOVE {delta}"), f"OK MOVE {delta}")
            rid = h.cmd("RUNIDLE 100000000")
            if not rid[-1].startswith("OK RUNIDLE ") or not rid[-1].endswith("state=IDLE"):
                raise AssertionError(f"move {i} did not finish: {rid!r}")
            expected_pos += delta
            expected_steps += abs(delta)
            lines = h.cmd("EDGES")
            edges, term = parse_edges(lines)
            eq(term["count"], len(edges), "edge count")
            eq(term["seq_next"], next_seq + len(edges), "seq_next continuity")
            for (seq, t, signal, level, direction) in edges:
                eq(seq, next_seq, "global edge seq")
                if t < last_time:
                    raise AssertionError(f"edge time decreased: {t} < {last_time}")
                last_time = t
                next_seq += 1
                total_edges += 1
                if signal == "STEP" and level == 1:
                    if direction not in (1, -1):
                        raise AssertionError(f"bad rise direction {direction}")
                    replay_pos += direction
                    replay_steps += 1
                else:
                    eq(direction, 0, "direction field must be 0")
        eq(total_edges > 0, True, "edges recorded")
        st = status_fields(h.cmd1("STATUS"))
        eq(st["state"], "IDLE")
        eq(int(st["pos"]), expected_pos, "final status pos")
        eq(int(st["pos"]), replay_pos, "replayed pos")
        eq(st["steps"], expected_steps, "final status steps")
        eq(replay_steps, expected_steps, "replayed steps")
    finally:
        h.close()


def test_local_commands():
    h = Host()
    try:
        eq(h.cmd("BANNER"), [
            "NOTE LIMITPOL=0 HEARTBEAT_MS=2000",
            "NOTE LIMITPOL=0 is not fail-safe for a broken normally-closed wire",
            "OK BANNER",
        ])
        eq(h.cmd1("BANNER 1"), "ERR SYNTAX")
        eq(h.cmd1("GET HEARTBEAT"), "OK HEARTBEAT 2000")
        eq(h.cmd1("GET HEARTBEAT 1"), "ERR SYNTAX")
        eq(h.cmd1("SET HEARTBEAT 100"), "OK HEARTBEAT 100")
        eq(h.cmd1("GET HEARTBEAT"), "OK HEARTBEAT 100")
        eq(h.cmd1("SET HEARTBEAT 0"), "OK HEARTBEAT 0")
        eq(h.cmd1("SET HEARTBEAT 3600000"), "OK HEARTBEAT 3600000")
        eq(h.cmd1("GET HEARTBEAT"), "OK HEARTBEAT 3600000")
        eq(h.cmd1("SET HEARTBEAT 3600001"), "ERR RANGE")
        eq(h.cmd1("GET HEARTBEAT"), "OK HEARTBEAT 3600000")
        for bad in ["SET HEARTBEAT", "SET HEARTBEAT 1 2", "SET HEARTBEAT -1",
                    "SET HEARTBEAT +5", "SET HEARTBEAT abc",
                    "SET HEARTBEAT 99999999999999999999999999"]:
            eq(h.cmd1(bad), "ERR SYNTAX", bad)
        eq(h.cmd1("KEEPALIVE"), "OK KEEPALIVE")
        eq(h.cmd1("KEEPALIVE 1"), "ERR SYNTAX")
        eq(h.cmd1("SET HEARTBEAT 1234"), "OK HEARTBEAT 1234")
        eq(h.cmd1("RESET"), "OK RESET")
        eq(h.cmd1("GET HEARTBEAT"), "OK HEARTBEAT 1234")
        st = status_fields(h.cmd1("STATUS"))
        eq(st["faults"], "00")
        eq(st["pos"], "INVALID")

        eq(h.cmd1("SET LIMITPOL 1"), "OK LIMITPOL 1")
        eq(h.cmd("BANNER"), [
            "NOTE LIMITPOL=1 HEARTBEAT_MS=1234",
            "OK BANNER",
        ])
        eq(h.cmd1("SET LIMITPOL 0"), "OK LIMITPOL 0")

        # Local commands accepted while moving; heartbeat never stops a move.
        eq(h.cmd("FORCEVALID"), ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
        eq(h.cmd1("SET HEARTBEAT 1"), "OK HEARTBEAT 1")
        eq(h.cmd1("MOVE 100"), "OK MOVE 100")
        eq(h.cmd1("SET HEARTBEAT 2"), "OK HEARTBEAT 2")
        eq(h.cmd1("GET HEARTBEAT"), "OK HEARTBEAT 2")
        eq(h.cmd1("KEEPALIVE"), "OK KEEPALIVE")
        eq(h.cmd("BANNER")[-1], "OK BANNER")
        lines = h.cmd("RUNIDLE 100000000")
        eq(lines[-1].endswith("state=IDLE"), True, f"move stopped: {lines!r}")
        st = status_fields(h.cmd1("STATUS"))
        eq(st["state"], "IDLE")
        eq(st["pos"], "100")
        eq(st["faults"], "00")

        # Lower-case local commands and whitespace.
        eq(h.cmd1("  get   heartbeat  "), "OK HEARTBEAT 2")
        eq(h.cmd1("keepalive"), "OK KEEPALIVE")
    finally:
        h.close()


def test_forcevalid():
    h = Host()
    try:
        eq(h.cmd("FORCEVALID"),
           ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
        st = status_fields(h.cmd1("STATUS"))
        eq(st["pos"], "0")
        eq(st["faults"], "00")
    finally:
        h.close()

    h = Host()
    try:
        eq(h.cmd1("FORCEVALID 1"), "ERR SYNTAX")
        st = status_fields(h.cmd1("STATUS"))
        eq(st["pos"], "INVALID")
        eq(st["faults"], "00")
    finally:
        h.close()

    # Informational fault remains; position is zeroed.
    h = Host()
    try:
        eq(h.cmd1("MOVE 1"), "ERR POSITION")
        eq(h.cmd("FORCEVALID"),
           ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
        st = status_fields(h.cmd1("STATUS"))
        eq(st["pos"], "0")
        eq(st["faults"], "01")
        eq(h.cmd1("MOVE 3"), "OK MOVE 3")
        eq(h.cmd("RUNIDLE 100000000")[-1].endswith("state=IDLE"), True)
        eq(status_fields(h.cmd1("STATUS"))["pos"], "3")
        eq(h.cmd("FORCEVALID"),
           ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
        st = status_fields(h.cmd1("STATUS"))
        eq(st["pos"], "0")
        eq(st["faults"], "01")
    finally:
        h.close()

    # Busy refusal does not set MOVE_REJECTED and does not zero position.
    h = Host()
    try:
        eq(h.cmd("FORCEVALID"), ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
        eq(h.cmd1("MOVE 100"), "OK MOVE 100")
        eq(h.cmd1("FORCEVALID"), "ERR BUSY")
        st = status_fields(h.cmd1("STATUS"))
        eq(st["state"], "ACCEL")
        eq(st["faults"], "00")
        eq(h.cmd("RUNIDLE 100000000")[-1].endswith("state=IDLE"), True)
        eq(status_fields(h.cmd1("STATUS"))["pos"], "100")
    finally:
        h.close()

    # Blocking-fault refusal does not set MOVE_REJECTED.
    h = Host()
    try:
        eq(h.cmd("FORCEVALID"), ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
        eq(h.cmd1("LIMIT 1"), "OK LIMIT 1")
        eq(h.cmd1("MOVE 5"), "OK MOVE 5")
        lines = h.cmd("RUNIDLE")
        eq(lines[-1].endswith("state=FAULT"), True)
        eq(h.cmd1("FORCEVALID"), "ERR FAULT")
        st = status_fields(h.cmd1("STATUS"))
        eq(st["faults"], "02")
        eq(st["pos"], "0")
    finally:
        h.close()


def test_limit_both_polarities():
    for pol in (0, 1):
        h = Host()
        try:
            eq(h.cmd1(f"SET LIMITPOL {pol}"), f"OK LIMITPOL {pol}")
            eq(h.cmd1("GET LIMIT"), "OK LIMIT 0")
            eq(h.cmd1("LIMIT 1"), "OK LIMIT 1")
            eq(h.cmd1("GET LIMIT"), "OK LIMIT 1")
            # Polarity change must rewrite raw channels from stored logical state.
            eq(h.cmd1(f"SET LIMITPOL {1 - pol}"), f"OK LIMITPOL {1 - pol}")
            eq(h.cmd1("GET LIMIT"), "OK LIMIT 1")
            eq(h.cmd1(f"SET LIMITPOL {pol}"), f"OK LIMITPOL {pol}")
            eq(h.cmd("FORCEVALID"),
               ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
            eq(h.cmd1("MOVE 5"), "OK MOVE 5")
            lines = h.cmd("RUNIDLE")
            eq(lines[-1].endswith("state=FAULT"), True, f"pol={pol}: {lines!r}")
            st = status_fields(h.cmd1("STATUS"))
            eq(st["faults"], "02", f"pol={pol} LIMIT_HIT")
            eq(h.cmd1("LIMIT 0"), "OK LIMIT 0")
            eq(h.cmd1("GET LIMIT"), "OK LIMIT 0")
            eq(h.cmd1("CLEARFAULT"), "OK")
            eq(h.cmd1("MOVE 2"), "OK MOVE 2")
            lines = h.cmd("RUNIDLE 100000000")
            eq(lines[-1].endswith("state=IDLE"), True, f"pol={pol}: {lines!r}")
            st = status_fields(h.cmd1("STATUS"))
            eq(st["faults"], "00")
            eq(st["pos"], "2")
            for bad in ["LIMIT", "LIMIT 2", "LIMIT 0 0", "LIMIT -1", "GET LIMIT 1"]:
                eq(h.cmd1(bad), "ERR SYNTAX", f"pol={pol} {bad}")
        finally:
            h.close()

    # Debounced transition during a move, both polarities.
    for pol in (0, 1):
        h = Host()
        try:
            eq(h.cmd1(f"SET LIMITPOL {pol}"), f"OK LIMITPOL {pol}")
            eq(h.cmd("FORCEVALID"), ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
            eq(h.cmd1("MOVE 500"), "OK MOVE 500")
            eq(h.cmd1("ADVANCE 1000000").startswith("OK ADVANCE "), True)
            eq(h.cmd1("LIMIT 1"), "OK LIMIT 1")
            lines = h.cmd("RUNIDLE 100000000")
            eq(lines[-1].endswith("state=FAULT"), True, f"pol={pol}: {lines!r}")
            st = status_fields(h.cmd1("STATUS"))
            eq(st["faults"], "02", f"pol={pol} transition LIMIT_HIT")
            pos = int(st["pos"])
            if not (0 < pos < 500):
                raise AssertionError(f"pol={pol}: unexpected pos after limit {pos}")
        finally:
            h.close()


def test_line_framing():
    h = Host()
    try:
        eq(h.cmd1(""), "ERR SYNTAX")
        eq(h.cmd1("   \t  "), "ERR SYNTAX")
        eq(h.cmd("STATUS", eol="\r\n")[0],
           "STATUS state=IDLE pos=INVALID steps=0 last_interval_us=0 "
           "late=0 late_max=0 faults=0x00")
        eq(h.cmd1("  GET   SPEED  "), "OK SPEED 200")
        eq(h.cmd1("get speed"), "OK SPEED 200")
    finally:
        h.close()

    h = Host()
    try:
        eq(h.cmd("banner"), [
            "NOTE LIMITPOL=0 HEARTBEAT_MS=2000",
            "NOTE LIMITPOL=0 is not fail-safe for a broken normally-closed wire",
            "OK BANNER",
        ])
        eq(h.cmd1("get heartbeat"), "OK HEARTBEAT 2000")
        eq(h.cmd1("set heartbeat 100"), "OK HEARTBEAT 100")
        eq(h.cmd1("limit 1"), "OK LIMIT 1")
        eq(h.cmd1("get limit"), "OK LIMIT 1")
        eq(h.cmd1("advance 0"), "OK ADVANCE now_us=0")
        eq(h.cmd1("keepalive"), "OK KEEPALIVE")
        eq(h.cmd1("runidle"), "OK RUNIDLE elapsed_us=0 now_us=0 state=IDLE")
        eq(h.cmd("forcevalid"), ["WARN position assumed 0, not homed", "OK FORCEVALID 0"])
        eq(h.cmd1("edges"),
           "OK EDGES 0 now_us=0 seq_next=0 step=0 dir=0 dirinv=0 pos=0 steps=0")
        # Exactly 64 bytes content accepted (with LF and with CRLF).
        line64 = "GET SPEED" + " " * (64 - len("GET SPEED"))
        eq(len(line64), 64)
        eq(h.cmd1(line64), "OK SPEED 200")
        eq(h.cmd(line64, eol="\r\n"), ["OK SPEED 200"])
        # 65 bytes content consumed and rejected once.
        line65 = "GET SPEED" + " " * (65 - len("GET SPEED"))
        eq(h.cmd1(line65), "ERR SYNTAX")
        eq(h.cmd1("STATUS").startswith("STATUS "), True)
    finally:
        h.close()

    # Line without terminator at EOF produces no reply.
    h = Host()
    try:
        h.send_raw(b"STATUS")
        h.proc.stdin.close()
        rest = h.proc.stdout.read()
        eq(rest, b"", "unterminated final line must produce no reply")
    finally:
        h.close()


def _make_patched_mock_hal(td_path):
    """Build a mock HAL variant with a tiny edge limit and overflow accessors."""
    orig_h = (P01 / "include" / "mock_hal.h").read_text(encoding="utf-8")
    orig_c = (P01 / "src" / "mock_hal.c").read_text(encoding="utf-8")
    patched_h = orig_h.replace(
        "#endif\n", "bool mock_hal_overflow(void);\nsize_t mock_hal_lost_count(void);\n#endif\n", 1
    )
    patched_c = orig_c.replace(
        "static bool mock_overflow;\n",
        "static bool mock_overflow;\nstatic size_t mock_lost_count;\n", 1
    )
    patched_c = patched_c.replace(
        "    mock_overflow = false;\n",
        "    mock_overflow = false;\n    mock_lost_count = 0U;\n", 1
    )
    patched_c = patched_c.replace(
        "    if (!mock_record) {\n        return;\n    }\n    if (mock_edge_count_value == mock_edge_capacity) {",
        "    if (!mock_record) {\n        if (mock_overflow) {\n            mock_lost_count++;\n        }\n        return;\n    }\n    if (mock_edge_count_value >= MOCK_EDGE_LIMIT) {\n        mock_overflow = true;\n        mock_record = false;\n        mock_lost_count++;\n        return;\n    }\n    if (mock_edge_count_value == mock_edge_capacity) {",
        1
    )
    patched_c = patched_c.replace(
        "void mock_hal_clear_edges(void)\n{\n    mock_edge_count_value = 0U;\n    mock_op_count_value = 0U;\n}",
        "void mock_hal_clear_edges(void)\n{\n    mock_edge_count_value = 0U;\n    mock_op_count_value = 0U;\n    mock_overflow = false;\n    mock_record = true;\n    mock_lost_count = 0U;\n}",
        1
    )
    patched_c += "\nbool mock_hal_overflow(void) { return mock_overflow; }\n"
    patched_c += "size_t mock_hal_lost_count(void) { return mock_lost_count; }\n"
    (td_path / "mock_hal.h").write_text(patched_h, encoding="utf-8")
    (td_path / "mock_hal.c").write_text(patched_c, encoding="utf-8")


def test_edges_overflow():
    """Overflow keeps the reply, adds FATAL, and is cleared only by EDGES."""
    cc = os.environ.get("CC", "gcc")
    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        _make_patched_mock_hal(td_path)
        src = td_path / "probe.c"  # reuse host_main via include
        # compile host against patched mock HAL
        exe = td_path / ("host_ovf.exe" if os.name == "nt" else "host_ovf")
        build = subprocess.run(
            [
                cc, "-std=c99", "-Wall", "-Wextra", "-Wpedantic", "-Wconversion", "-O2",
                "-DMOCK_EDGE_LIMIT=4",
                f"-I{td_path}", f"-I{P01 / 'include'}", f"-I{HOST_DIR}",
                str(HOST_DIR / "host_main.c"),
                str(P01 / "src" / "stepper_core.c"),
                str(td_path / "mock_hal.c"),
                "-o", str(exe),
            ],
            capture_output=True, text=True,
        )
        if build.returncode != 0:
            raise AssertionError(f"overflow host build failed:\n{build.stdout}\n{build.stderr}")
        # run host
        proc = subprocess.Popen(
            [str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0
        )
        lines_q = queue.Queue()

        def reader():
            while True:
                line = proc.stdout.readline()
                if not line:
                    lines_q.put(None)
                    return
                lines_q.put(line.decode("ascii").rstrip("\n"))

        threading.Thread(target=reader, daemon=True).start()

        def next_line():
            try:
                line = lines_q.get(timeout=3.0)
            except queue.Empty:
                raise AssertionError("timed out waiting for host output")
            if line is None:
                raise AssertionError("unexpected EOF from host")
            return line

        def cmd(text, fatal=False):
            proc.stdin.write((text + "\n").encode("ascii"))
            proc.stdin.flush()
            out = []
            while True:
                line = next_line()
                out.append(line)
                if line.startswith("OK") or line.startswith("ERR") or line.startswith("STATUS"):
                    break
            if fatal:
                out.append(next_line())
            return out

        def fatal_count(line):
            m = re.fullmatch(r"FATAL EDGES_OVERFLOW (\d+)", line)
            if not m:
                raise AssertionError(f"bad FATAL line: {line!r}")
            n = int(m.group(1))
            if n < 1:
                raise AssertionError(f"FATAL count must be >= 1: {line!r}")
            return n

        try:
            eq(cmd("FORCEVALID")[-1], "OK FORCEVALID 0")
            eq(cmd("MOVE 10"), ["OK MOVE 10"])
            rid = cmd("RUNIDLE 100000000", fatal=True)
            eq(len(rid), 2, f"RUNIDLE lines: {rid!r}")
            eq(rid[0].startswith("OK RUNIDLE ") and rid[0].endswith(" state=IDLE"),
               True, f"RUNIDLE reply: {rid!r}")
            last_lost = fatal_count(rid[1])

            # Flag stays set: a MOVE keeps its normal reply, gets the FATAL
            # line, and is still accepted by the core.
            mv = cmd("MOVE 5", fatal=True)
            eq(len(mv), 2, f"MOVE lines: {mv!r}")
            eq(mv[0], "OK MOVE 5")
            last_lost = fatal_count(mv[1])
            rid2 = cmd("RUNIDLE 100000000", fatal=True)
            eq(len(rid2), 2, f"RUNIDLE 2 lines: {rid2!r}")
            eq(rid2[0].startswith("OK RUNIDLE ") and rid2[0].endswith(" state=IDLE"),
               True, f"RUNIDLE 2 reply: {rid2!r}")
            last_lost = fatal_count(rid2[1])
            st = cmd("STATUS", fatal=True)
            eq(len(st), 2, f"STATUS lines: {st!r}")
            f = status_fields(st[0])
            eq(f["state"], "IDLE", "state after accepted MOVE")
            eq(f["pos"], "15", "position after accepted MOVE")
            last_lost = fatal_count(st[1])

            # EDGES dump begins with the missing-count line, clears the flag,
            # and has no FATAL line after its OK reply.
            lines = cmd("EDGES")
            eq(lines[0], f"EDGE LOST {last_lost}", f"first line: {lines!r}")
            eq(lines[-1].startswith("OK EDGES "), True, f"terminal: {lines!r}")
            eq(any(l.startswith("FATAL") for l in lines), False,
               f"FATAL after EDGES: {lines!r}")
            # after dump, normal command works again with no FATAL line
            st2 = cmd("STATUS")
            eq(len(st2), 1, f"STATUS after EDGES: {st2!r}")
            eq(st2[0].startswith("STATUS "), True)
        finally:
            try:
                proc.stdin.close()
            except Exception:
                pass
            proc.wait(timeout=5)


TESTS = [
    test_build_provenance,
    test_direct_core_equivalence,
    test_startup_and_position,
    test_advance,
    test_runidle,
    test_limit_channel1_and_stalled_probe,
    test_edges_overflow,
    test_edges_edge_cases,
    test_edge_replay_100_moves,
    test_local_commands,
    test_forcevalid,
    test_limit_both_polarities,
    test_line_framing,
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
