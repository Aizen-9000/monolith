#!/usr/bin/env python3
"""Deliberate mutation runner for p12-gantry-sim (SPEC Section 6, C12).

What it does
------------
1. Copies this project to a temporary directory (the original tree is never
   modified).
2. Checks that the unmodified copy passes tests/sim/test_sim.py. If the
   baseline fails, the runner stops and exits 2.
3. For each mutation below, makes a fresh copy, applies one small deliberate
   source change, and runs tests/sim/test_sim.py. A mutation is KILLED when at
   least one test fails, and SURVIVES when all tests pass.
4. Prints a table: mutation, failing tests, first failing assertion.
5. Deletes the temporary directory and exits 0 only when every mutation is
   killed; exits 1 if any mutation survives.

The mutations are the C12 rows that apply to the code written so far
(Stage 2: sim/ and tests/sim/). Each mutation text must match exactly once in
its file; a stale entry is reported as a setup error and counts as a survival
until fixed.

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
TEST_REL = Path("tests/sim/test_sim.py")

# ---------------------------------------------------------------------------
# Mutation definitions: (name, relative file, exact old text, exact new text)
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
    """Return the list of (name, Path, old, new) mutations.

    C12 wording -> this code:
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
    """
    return [
        ("backlash sign flipped", "sim/model.py", PLAY_BLOCK, """    if e > half:
        return g + half
    if e < -half:
        return g - half
    return q_prev
"""),
        ("skew sign flipped", "sim/model.py",
         "return u - math.sin(eps) * w, math.cos(eps) * w",
         "return u + math.sin(eps) * w, math.cos(eps) * w"),
        ("delta_t sign flipped", "sim/model.py",
         "u = u_mech + v_x * float(p.delta_t) + r_x",
         "u = u_mech - v_x * float(p.delta_t) + r_x"),
        ("periodic index off by one", "sim/model.py",
         "return n % n_rev", "return (n - 1) % n_rev"),
        ("periodic index not wrapped", "sim/model.py",
         "return n % n_rev", "return n"),
        ("timing term added to Y", "sim/model.py",
         "    u = u_mech + v_x * float(p.delta_t) + r_x\n    w = w_mech + r_y",
         "    u = u_mech + v_x * float(p.delta_t) + r_x\n"
         "    w = w_mech + v_x * float(p.delta_t) + r_y"),
        ("backlash applied instantly at reversal", "sim/model.py", PLAY_BLOCK,
         """    if e > 0:
        return g - half
    return g + half
"""),
        ("finite spot removed", "sim/sensor.py", SPOT_BLOCK,
         "    return sum(v for (x0, x1), (y0, y1), v in rects "
         "if x0 <= x <= x1 and y0 <= y <= y1)\n"),
        ("plan rule off by one (range start n_acc)", "sim/scan.py",
         "lo = n_acc + 1", "lo = n_acc"),
        ("edge rule widened to 3 us", "sim/scan.py",
         "EDGE_INTERVAL_LIMIT_US = 2", "EDGE_INTERVAL_LIMIT_US = 3"),
        ("b/s dropped from n_in", "sim/scan.py",
         "n_in = ceil_fraction(n_acc + b / s)", "n_in = ceil_fraction(n_acc)"),
    ]


def _ignore(_dir, names):
    """Skip caches and local editor state when copying the project."""
    skip = {"__pycache__", ".freebuff", ".pytest_cache"}
    return [n for n in names if n in skip or n.endswith(".pyc")]


def _run_tests(project: Path):
    """Run the Stage 2 simulator tests in `project`; return (code, stdout, stderr)."""
    proc = subprocess.run(
        [PYTHON, str(project / TEST_REL)],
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
        rc, out, err = _run_tests(base)
        if rc != 0:
            print("BASELINE FAILED; mutations not run")
            print(out)
            print(err)
            return 2
        baseline_line = out.strip().splitlines()[-1] if out.strip() else ""
        print(f"Baseline (unmodified copy): exit={rc} {baseline_line}")
        print()

        rows = []
        survived = 0
        for name, rel, old, new in mutations:
            mutant = tmp / "mutant"
            if mutant.exists():
                shutil.rmtree(mutant)
            shutil.copytree(base, mutant)
            path = mutant / rel
            text = path.read_text(encoding="utf-8")
            count = text.count(old)
            if count != 1:
                survived += 1
                rows.append((name, "SETUP ERROR", f"old text matches {count} times in {rel}"))
                continue
            path.write_text(text.replace(old, new), encoding="utf-8")
            rc, out, err = _run_tests(mutant)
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
