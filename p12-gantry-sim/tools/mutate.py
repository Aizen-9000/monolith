#!/usr/bin/env python3
"""Deliberate mutation runner for p12-gantry-sim (SPEC Section 6, C12).

What it does
------------
1. Copies this project to a temporary directory (the original tree is never
   modified).
2. Checks that the unmodified copy passes the test suites
   (tests/sim/test_sim.py and tests/client/test_client.py). If a baseline
   fails, the runner stops and exits 2.
3. For each mutation below, makes a fresh copy, applies one small deliberate
   source change, and runs the test file that must catch it. A mutation is
   KILLED when at least one test fails, and SURVIVES when all tests pass.
4. Prints a table: mutation, failing tests, first failing assertion.
5. Deletes the temporary directory and exits 0 only when every mutation is
   killed; exits 1 if any mutation survives.

The mutations are the C12 rows that apply to the code written so far:
Stage 2 (`sim/`, `tests/sim/`) and Stage 3a (`client/`, `tests/client/`).
Each mutation text must match exactly once in its file; a stale entry is
reported as a setup error and counts as a survival until fixed.

Run from anywhere:
    python tools/mutate.py
"""

import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PYTHON = sys.executable
SIM_TESTS = "tests/sim/test_sim.py"
CLIENT_TESTS = "tests/client/test_client.py"
BASELINE_SUITES = (SIM_TESTS, CLIENT_TESTS)

# ---------------------------------------------------------------------------
# Mutation definitions: (name, test file, relative file, exact old, new text)
# ---------------------------------------------------------------------------

PLAY_BLOCK = """    if e > half:
        return g - half
    if e < -half:
        return g + half
    return q_prev
"""

SPOT_BLOCK = """    total = 0.0
    for (x0, x1), (y0, y1), v in rects:
        fx = axis_fraction(x0, x1, x, sigma_spot)
        fy = axis_fraction(y0, y1, y, sigma_spot)
        total += v * fx * fy
    return total
"""


def _load_mutations():
    """Return the list of (name, test file, relative file, old, new).

    C12 wording -> this code.

    Stage 2 (sim):
    - backlash sign flipped: +b/2 and -b/2 branches in play_update swapped;
    - skew sign flipped: -sin(epsilon) w becomes +sin(epsilon) w;
    - delta_t sign flipped: +v_x delta_t becomes -v_x delta_t;
    - periodic index off by one: n mod 3200 becomes (n - 1) mod 3200;
    - periodic index not wrapped: plain index n;
    - timing term added to Y: w_mech + v_x delta_t + r_y;
    - backlash applied instantly at reversal: algebraic sign rule instead of
      the continuous play operator;
    - finite spot removed: point sampling instead of Gaussian-spot convolution;
    - plan constant-speed rule off by one: range start n_acc instead of
      n_acc + 1;
    - edge constant-speed rule widened to 3 us;
    - lead-in b/s dropped from n_in: n_in = ceil(n_acc).

    Stage 3a (client, C6):
    - WARN/NOTE treated as a terminal reply: notice branch consumes pending
      and returns OkReply;
    - a truncated line accepted at EOF: eof() feeds a synthetic LF instead of
      raising TruncatedLineError;
    - a missing STATUS field accepted: missing trailing faults gets 0x00;
    - a one-digit fault mask accepted: 0x[0-9a-f]{2} becomes 0x[0-9a-f]{1,2};
    - FATAL ignored: FATAL branch returns a Notice, not a FatalReport;
    - EDGE LOST ignored: EdgeLost.is_fatal always False;
    - HOME-before-MOVE guard disabled: interlock condition replaced by False;
    - a keep-alive interleaved with a command: KEEPALIVE bypasses the
      request/response lock and request queue.
    """
    return [
        ("backlash sign flipped", SIM_TESTS, "sim/model.py", PLAY_BLOCK, """    if e > half:
        return g + half
    if e < -half:
        return g - half
    return q_prev
"""),
        ("skew sign flipped", SIM_TESTS, "sim/model.py",
         "return u - math.sin(eps) * w, math.cos(eps) * w",
         "return u + math.sin(eps) * w, math.cos(eps) * w"),
        ("delta_t sign flipped", SIM_TESTS, "sim/model.py",
         "u = u_mech + v_x * float(p.delta_t) + r_x",
         "u = u_mech - v_x * float(p.delta_t) + r_x"),
        ("periodic index off by one", SIM_TESTS, "sim/model.py",
         "return n % n_rev", "return (n - 1) % n_rev"),
        ("periodic index not wrapped", SIM_TESTS, "sim/model.py",
         "return n % n_rev", "return n"),
        ("timing term added to Y", SIM_TESTS, "sim/model.py",
         "    u = u_mech + v_x * float(p.delta_t) + r_x\n    w = w_mech + r_y",
         "    u = u_mech + v_x * float(p.delta_t) + r_x\n"
         "    w = w_mech + v_x * float(p.delta_t) + r_y"),
        ("backlash applied instantly at reversal", SIM_TESTS, "sim/model.py",
         PLAY_BLOCK, """    if e > 0:
        return g - half
    return g + half
"""),
        ("finite spot removed", SIM_TESTS, "sim/sensor.py", SPOT_BLOCK,
         "    return sum(v for (x0, x1), (y0, y1), v in rects "
         "if x0 <= x <= x1 and y0 <= y <= y1)\n"),
        ("plan rule off by one (range start n_acc)", SIM_TESTS, "sim/scan.py",
         "lo = n_acc + 1", "lo = n_acc"),
        ("edge rule widened to 3 us", SIM_TESTS, "sim/scan.py",
         "EDGE_INTERVAL_LIMIT_US = 2", "EDGE_INTERVAL_LIMIT_US = 3"),
        ("b/s dropped from n_in", SIM_TESTS, "sim/scan.py",
         "n_in = ceil_fraction(n_acc + b / s)", "n_in = ceil_fraction(n_acc)"),
        # -- Stage 3a: client protocol and guards (C6) --------------------
        ("WARN/NOTE treated as terminal reply", CLIENT_TESTS,
         "client/protocol.py",
         """        if keyword in ("WARN", "NOTE"):
            notice = Notice(keyword, rest if sep else "", text)
            self.notices.append(notice)
            return notice
""",
         """        if keyword in ("WARN", "NOTE"):
            if not self.pending:
                raise UnsolicitedReplyError(
                    f"terminal reply with no pending request: {text!r}"
                )
            self.pending = False
            return OkReply(rest if sep else keyword, text)
"""),
        ("truncated line accepted at EOF", CLIENT_TESTS, "client/protocol.py",
         """        if self._buf:
            self.desynchronised = True
            self.pending = False
            raise TruncatedLineError(
                f"truncated line at EOF: {bytes(self._buf)!r}"
            )
""",
         """        if self._buf:
            return self.feed(b"\\n")
"""),
        ("missing STATUS field accepted", CLIENT_TESTS, "client/protocol.py",
         """        if tuple(seen) != STATUS_FIELDS:
            raise MalformedReplyError(f"STATUS fields wrong or missing: {text!r}")
        return _build_status(values, text)
""",
         """        if tuple(seen) not in (STATUS_FIELDS, STATUS_FIELDS[:-1]):
            raise MalformedReplyError(f"STATUS fields wrong or missing: {text!r}")
        if "faults" not in values:
            values["faults"] = "0x00"
        return _build_status(values, text)
"""),
        ("one-digit fault mask accepted", CLIENT_TESTS, "client/protocol.py",
         '_FAULTS_RE = re.compile(r"0x[0-9a-f]{2}")',
         '_FAULTS_RE = re.compile(r"0x[0-9a-f]{1,2}")'),
        ("FATAL ignored", CLIENT_TESTS, "client/protocol.py",
         """            report = FatalReport("FATAL", count, text)
            self.fatal_reports.append(report)
            self.scan_fatal = True
            return report
""",
         """            notice = Notice("NOTE", rest if sep else "", text)
            self.notices.append(notice)
            return notice
"""),
        ("EDGE LOST ignored", CLIENT_TESTS, "client/protocol.py",
         """    def is_fatal(self) -> bool:
        return self.count > 0
""",
         """    def is_fatal(self) -> bool:
        return False
"""),
        ("HOME-before-MOVE guard disabled", CLIENT_TESTS, "client/gantry.py",
         "        if not (self._homed[axis] or self._bench_valid[axis]):",
         "        if False:"),
        ("keep-alive interleaved with a command", CLIENT_TESTS,
         "client/axis_link.py",
         """        req = _Request(text, t)
        with self._gate:
""",
         """        req = _Request(text, t)
        if text == "KEEPALIVE":
            self._proc.stdin.write(b"KEEPALIVE\\n")
            self._proc.stdin.flush()
            return OkReply("KEEPALIVE", "OK KEEPALIVE")
        with self._gate:
"""),
    ]


def _ignore(_dir, names):
    """Skip caches and local editor state when copying the project."""
    skip = {"__pycache__", ".freebuff", ".pytest_cache"}
    return [n for n in names if n in skip or n.endswith(".pyc")]


def _run_tests(project: Path, test_rel: str):
    """Run one test file in `project`; return (code, stdout, stderr)."""
    proc = subprocess.run(
        [PYTHON, str(project / test_rel)],
        cwd=str(project),
        capture_output=True,
        text=True,
    )
    return proc.returncode, proc.stdout, proc.stderr


def _parse_failures(stdout: str):
    """Return (failing test names, full FAIL lines) from the test output."""
    lines = [line for line in stdout.splitlines() if line.startswith("FAIL ")]
    names = [line.split(":", 1)[0][len("FAIL "):] for line in lines]
    return names, lines


def main():
    mutations = _load_mutations()
    tmp = Path(tempfile.mkdtemp(prefix="p12_mutate_"))
    try:
        base = tmp / "base"
        shutil.copytree(ROOT, base, ignore=_ignore)
        for suite in BASELINE_SUITES:
            rc, out, err = _run_tests(base, suite)
            if rc != 0:
                print(f"BASELINE FAILED: {suite}; mutations not run")
                print(out)
                print(err)
                return 2
            last = out.strip().splitlines()[-1] if out.strip() else ""
            print(f"Baseline (unmodified copy) {suite}: exit={rc} {last}")
        print()

        rows = []
        survived = 0
        for name, test_rel, rel, old, new in mutations:
            mutant = tmp / "mutant"
            if mutant.exists():
                shutil.rmtree(mutant)
            shutil.copytree(base, mutant)
            path = mutant / rel
            text = path.read_text(encoding="utf-8")
            count = text.count(old)
            if count != 1:
                survived += 1
                rows.append((name, "SETUP ERROR",
                             f"old text matches {count} times in {rel}"))
                continue
            path.write_text(text.replace(old, new), encoding="utf-8")
            rc, out, err = _run_tests(mutant, test_rel)
            names, fail_lines = _parse_failures(out)
            if rc != 0 and names:
                rows.append((name, ", ".join(names), fail_lines[0]))
            else:
                survived += 1
                rows.append((name, "SURVIVED", "(no test failed)"))

        # Table: mutation | failing tests | first failing assertion.
        # Cells are printed in full; the first failing assertion is never cut.
        headers = ("Mutation", "Failing tests", "First failing assertion")
        widths = [len(h) for h in headers]
        for row in rows:
            for i, cell in enumerate(row):
                widths[i] = max(widths[i], len(cell))
        line = " | ".join(h.ljust(widths[i]) for i, h in enumerate(headers))
        print(line)
        print("-+-".join("-" * w for w in widths))
        for row in rows:
            print(" | ".join(cell.ljust(widths[i])
                             for i, cell in enumerate(row)))
        print()
        print(f"MUTATION SUMMARY {len(mutations) - survived}/{len(mutations)} killed")
        return 1 if survived else 0
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
