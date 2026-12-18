#!/usr/bin/env python3
"""Run the Python and C decoders on stream.bin and compare event lists."""

import collections
import subprocess
import sys
from pathlib import Path

import spec_decoder

HERE = Path(__file__).resolve().parent
STREAM = HERE / "stream.bin"
EXE = HERE / "cross_check_c.exe"


def status_counts(lines):
    counts = collections.Counter()
    for line in lines:
        parts = line.split()
        if len(parts) >= 2:
            counts[parts[1]] += 1
    return counts


def main() -> int:
    data = STREAM.read_bytes()
    py_events = [ev.format() for ev in spec_decoder.decode_stream(data)]

    proc = subprocess.run(
        [str(EXE)],
        input=data,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    if proc.returncode != 0:
        print(f"c_decoder_exit={proc.returncode}")
        print(proc.stderr.decode("utf-8", errors="replace"))
        return 1

    c_events = proc.stdout.decode("ascii").splitlines()

    print(f"stream_bytes={len(data)}")
    print(f"python_events={len(py_events)}")
    print(f"c_events={len(c_events)}")

    py_counts = status_counts(py_events)
    c_counts = status_counts(c_events)
    statuses = sorted(set(py_counts) | set(c_counts))
    print("status_counts_python=" + " ".join(f"{s}:{py_counts.get(s, 0)}" for s in statuses))
    print("status_counts_c=" + " ".join(f"{s}:{c_counts.get(s, 0)}" for s in statuses))

    mismatches = []
    for i in range(max(len(py_events), len(c_events))):
        py_line = py_events[i] if i < len(py_events) else "<missing>"
        c_line = c_events[i] if i < len(c_events) else "<missing>"
        if py_line != c_line:
            mismatches.append((i, py_line, c_line))

    print(f"mismatches={len(mismatches)}")
    for i, py_line, c_line in mismatches[:20]:
        print(f"MISMATCH index={i}")
        print(f"  python: {py_line}")
        print(f"  c     : {c_line}")

    return 0 if not mismatches else 2


if __name__ == "__main__":
    sys.exit(main())
