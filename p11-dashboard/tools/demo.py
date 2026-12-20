#!/usr/bin/env python3
"""Live demo: pace sim_sender.exe into dashboard_gui.py on a real display.

Bytes are moved with binary pipes (no text conversion), so it is safe on
Windows. Press the dashboard window close button to stop early.
"""

import argparse
import os
import subprocess
import sys
import tempfile
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIM = os.path.join(ROOT, "sim_sender.exe")
GUI = os.path.join(ROOT, "dashboard_gui.py")
PACKET_BYTES = 22


def feed_paced(stream, stdin, duration, rate):
    total = len(stream)
    if total == 0:
        try:
            stdin.close()
        except OSError:
            pass
        return None
    start = time.perf_counter()
    pos = 0
    try:
        while pos < total:
            sent = pos // PACKET_BYTES
            elapsed = time.perf_counter() - start
            due = int(elapsed * rate)
            if sent >= due:
                next_due = (sent + 1) / rate
                delay = start + next_due - time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
                continue
            n = min(PACKET_BYTES, total - pos)
            stdin.write(stream[pos:pos + n])
            stdin.flush()
            pos += n
        stdin.close()
    except (BrokenPipeError, OSError, ValueError) as exc:
        return exc
    return None


def main(argv=None):
    parser = argparse.ArgumentParser(description="Live dashboard demo")
    parser.add_argument("--pps", type=int, default=100,
                        help="packets per second (default: 100)")
    parser.add_argument("--duration", type=float, default=60.0,
                        help="seconds of stream to send (default: 60)")
    parser.add_argument("--corrupt", type=float, default=0.0,
                        help="corruption probability per packet")
    parser.add_argument("--drop", type=float, default=0.0,
                        help="dropped-byte probability per packet")
    parser.add_argument("--skip", type=float, default=0.0,
                        help="skipped-packet probability")
    parser.add_argument("--seed", type=int, default=42,
                        help="sender seed (default: 42)")
    args = parser.parse_args(argv)

    if args.pps <= 0 or args.duration <= 0:
        print("error: --pps and --duration must be > 0", file=sys.stderr)
        return 2
    count = int(round(args.pps * args.duration))
    sender_cmd = [
        SIM, "--pps", str(args.pps), "--count", str(count),
        "--seed", str(args.seed),
        "--corrupt", str(args.corrupt),
        "--drop", str(args.drop),
        "--skip", str(args.skip),
    ]
    with tempfile.TemporaryFile() as err_file:
        sender = subprocess.run(
            sender_cmd, stdout=subprocess.PIPE, stderr=err_file, check=True
        )
    stream = sender.stdout
    if not stream:
        print("error: sender produced no data", file=sys.stderr)
        return 1

    gui_cmd = [
        sys.executable, GUI, "--source", "stdin",
        "--exit-on-eof",
    ]
    dash = subprocess.Popen(gui_cmd, stdin=subprocess.PIPE)
    feed_errors = []

    def feeder():
        feed_errors.append(
            feed_paced(stream, dash.stdin, args.duration, args.pps)
        )

    thread = threading.Thread(target=feeder, daemon=True)
    thread.start()
    print(
        f"demo: pps={args.pps} count={count} duration={args.duration:.1f}s "
        f"corrupt={args.corrupt} drop={args.drop} skip={args.skip} "
        f"seed={args.seed}",
        flush=True,
    )
    try:
        rc = dash.wait()
    except KeyboardInterrupt:
        dash.terminate()
        rc = dash.wait()
    thread.join(timeout=2.0)
    if rc != 0:
        print(f"dashboard return code: {rc}", file=sys.stderr)
        return rc if rc > 0 else 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
