#!/usr/bin/env python3
"""Measure dashboard display rate, CPU, arrival, lag, pps error, render time.

Uses psutil in this measurement script only.
"""

import json
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time

import psutil

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIM = os.path.join(ROOT, "sim_sender.exe")
GUI = os.path.join(ROOT, "dashboard_gui.py")
PACKET_BYTES = 22
DURATION = 60.0
REQUESTED_REFRESH = 30.0
STEP_DURATION = 30.0
STEP_RATES = (3000, 4000, 6000)
# Pass thresholds used by the step test:
# - lag: time from feeder last write to dashboard last decoded packet
# - refresh: achieved refresh rate at least 90 % of requested 30 Hz
LAG_LIMIT_S = 0.5
REFRESH_MIN_HZ = REQUESTED_REFRESH * 0.9


def run_sender(rate, duration, faults, manifest_path=None):
    count = int(round(rate * duration))
    cmd = [
        SIM, "--pps", str(rate), "--count", str(count),
        "--seed", "123" if faults else "42",
    ]
    if faults:
        cmd += ["--corrupt", "0.02", "--drop", "0.005", "--skip", "0.02"]
    if manifest_path:
        cmd += ["--manifest", manifest_path]
    res = subprocess.run(cmd, stdout=subprocess.PIPE,
                         stderr=subprocess.PIPE, check=True)
    return res.stdout, count, res.stderr.decode().strip()


def parse_manifest(path):
    rows = []
    with open(path, "r") as fh:
        for line in fh:
            p = line.split()
            if len(p) != 7:
                raise ValueError(f"bad manifest line: {line!r}")
            rows.append({
                "seq": int(p[0]),
                "timestamp_us": int(p[1]),
                "x": int(p[2]),
                "y": int(p[3]),
                "adc": int(p[4]),
                "fate": p[5],
            })
    return rows


def feed_paced(stream, stdin, duration, rate, write_log=None):
    """Write stream at real-time pace. Return (error, last_write_wall).

    Packets are due on the absolute schedule floor(elapsed * rate). A write
    never contains more than one packet interval (one 22-byte packet), and
    no packet is written before it is due.

    If write_log is a list, append (time.perf_counter(), cumulative_bytes)
    after each write, plus an initial (start_time, 0) entry.
    """
    total = len(stream)
    start = time.perf_counter()
    if write_log is not None:
        write_log.append((time.perf_counter(), 0))
    pos = 0
    last_write = None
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
            if write_log is not None:
                write_log.append((time.perf_counter(), pos))
            last_write = time.perf_counter()
        stdin.close()
    except Exception as exc:  # dashboard exited early
        return exc, last_write
    return None, last_write


def run_dashboard(stream, duration, pps_window=None, write_log=None,
                  rate=None):
    if rate is None:
        rate = (len(stream) / (PACKET_BYTES * duration)
                if duration > 0 else 1.0)
    cmd = [
        sys.executable, GUI, "--source", "stdin", "--offscreen",
        "--exit-on-eof", "--refresh", str(REQUESTED_REFRESH),
        "--window", "10",
    ]
    if pps_window is not None:
        cmd += ["--pps-window", str(pps_window)]
    dash = subprocess.Popen(cmd, stdin=subprocess.PIPE,
                            stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE)
    proc = psutil.Process(dash.pid)
    start = time.perf_counter()
    base_cpu = proc.cpu_times()
    last_cpu = base_cpu
    feed_result = []
    write_time = []

    def feed():
        err, last_write = feed_paced(stream, dash.stdin, duration, rate,
                                     write_log=write_log)
        feed_result.append(err)
        write_time.append(last_write)

    out_chunks = []
    err_chunks = []

    def drain(pipe, chunks):
        chunks.append(pipe.read())

    out_thread = threading.Thread(target=drain,
                                  args=(dash.stdout, out_chunks), daemon=True)
    err_thread = threading.Thread(target=drain,
                                  args=(dash.stderr, err_chunks), daemon=True)
    out_thread.start()
    err_thread.start()
    feeder = threading.Thread(target=feed, daemon=True)
    feeder.start()
    while dash.poll() is None:
        try:
            last_cpu = proc.cpu_times()
        except psutil.Error:
            break
        if time.perf_counter() - start > duration + 60.0:
            dash.kill()
            break
        time.sleep(0.05)
    end = time.perf_counter()
    wall = end - start
    feeder.join(timeout=5.0)
    dash.wait()
    out_thread.join(timeout=5.0)
    err_thread.join(timeout=5.0)
    out = b"".join(out_chunks)
    err = b"".join(err_chunks)
    cpu_time = ((last_cpu.user + last_cpu.system)
                - (base_cpu.user + base_cpu.system))
    cpu_percent = (100.0 * cpu_time / wall) if wall > 0 else 0.0
    summary = None
    for line in out.decode(errors="replace").splitlines():
        if line.startswith("SUMMARY_JSON "):
            summary = json.loads(line[len("SUMMARY_JSON "):])
    last_write = write_time[0] if write_time else None
    lag = None
    if summary is not None and last_write is not None:
        last_decode = summary.get("last_decode_wall")
        if last_decode is not None:
            lag = last_decode - last_write
    return {
        "summary": summary,
        "wall": wall,
        "cpu_percent": cpu_percent,
        "feed_error": feed_result[0] if feed_result else "no feed result",
        "stderr": err.decode(errors="replace").strip(),
        "returncode": dash.returncode,
        "last_write_wall": last_write,
        "lag": lag,
    }


def pps_errors(summary, set_rate):
    samples = summary.get("pps_samples") or []
    if not samples:
        return None, None, 0
    errors = [abs(x - set_rate) for x in samples]
    return sum(errors) / len(errors), max(errors), len(samples)


def lag_ok(lag):
    return lag is not None and 0.0 <= lag <= LAG_LIMIT_S


def refresh_ok(summary):
    return summary["refresh_hz"] >= REFRESH_MIN_HZ


def print_extra_metrics(result, set_rate):
    summary = result["summary"]
    lag = result["lag"]
    mean_err, max_err, n_samples = pps_errors(summary, set_rate)
    print(f"end-of-run lag: {lag:.6f} s " if lag is not None
          else "end-of-run lag: NONE ")
    print(f"  (feeder_last_write={result['last_write_wall']:.6f} "
          f"dashboard_last_decode={summary.get('last_decode_wall'):.6f} "
          f"perf_counter seconds, limit={LAG_LIMIT_S:.2f} s "
          f"pass={lag_ok(lag)})")
    if mean_err is None:
        print("displayed pps error: NO SAMPLES")
    else:
        print(f"displayed pps error vs {set_rate} pps: "
              f"mean_abs={mean_err:.2f} pps max_abs={max_err:.2f} pps "
              f"samples={n_samples}")
    print(f"render time per refresh: mean={summary['render_mean'] * 1000:.3f} ms "
          f"p95={summary['render_p95'] * 1000:.3f} ms "
          f"max={summary['render_max'] * 1000:.3f} ms "
          f"samples={summary['render_samples']}")
    print(f"refresh pass: achieved={summary['refresh_hz']:.2f} Hz "
          f"required>={REFRESH_MIN_HZ:.2f} Hz "
          f"pass={refresh_ok(summary)}")


def print_clean_report(rate, count, sender_stats, result):
    summary = result["summary"]
    print(f"=== clean rate={rate} pps, {DURATION:.0f} s ===")
    print(f"sender: count={count} stats=[{sender_stats}]")
    if summary is None:
        print("dashboard: NO SUMMARY")
        print(f"stderr=[{result['stderr']}]")
        return False
    emitted = count
    ok = summary["ok"]
    arrived = ok == emitted
    counts = summary["counts"]
    print("dashboard counts: "
          + " ".join(f"{k}={v}" for k, v in counts.items()))
    print(f"packets arrived: {'YES' if arrived else 'NO'} "
          f"(OK={ok} sender_emitted={emitted})")
    print(f"display refresh: requested={REQUESTED_REFRESH:.1f} Hz "
          f"achieved={summary['refresh_hz']:.2f} Hz "
          f"refreshes={summary['refreshes']} "
          f"elapsed={summary['elapsed']:.2f} s")
    print_extra_metrics(result, rate)
    print(f"dashboard CPU: {result['cpu_percent']:.2f} % "
          f"(psutil, process lifetime, wall={result['wall']:.2f} s)")
    print(f"pacing feed_error={result['feed_error']} "
          f"returncode={result['returncode']}")
    return arrived and lag_ok(result["lag"]) and refresh_ok(summary)


def print_fault_report(rate, duration, rows, result):
    summary = result["summary"]
    print(f"=== faults rate={rate} pps, {duration:.0f} s ===")
    if summary is None:
        print("dashboard: NO SUMMARY")
        print(f"stderr=[{result['stderr']}]")
        return False
    fate_counts = {}
    accepted_idx = []
    for idx, row in enumerate(rows):
        fate_counts[row["fate"]] = fate_counts.get(row["fate"], 0) + 1
        if row["fate"] == "accepted":
            accepted_idx.append(idx)
    skipped = fate_counts.get("skipped", 0)
    emitted = len(rows) - skipped
    accepted = len(accepted_idx)
    leading = accepted_idx[0] if accepted_idx else len(rows)
    trailing = (len(rows) - 1 - accepted_idx[-1]) if accepted_idx else 0
    expected_gap = (accepted_idx[-1] - accepted_idx[0] + 1 - accepted
                    if accepted_idx else 0)
    last_manifest = rows[accepted_idx[-1]] if accepted_idx else None
    lost = emitted - accepted
    counts = summary["counts"]
    print("manifest fates: "
          + " ".join(f"{k}={v}" for k, v in sorted(fate_counts.items())))
    print("dashboard counts: "
          + " ".join(f"{k}={v}" for k, v in counts.items()))
    ok_match = summary["ok"] == accepted
    gap_match = summary["seq_gaps"] == expected_gap
    total_match = (summary["seq_gaps"] + leading + trailing
                   == skipped + lost)
    last = summary["last_sample"]
    last_match = (
        last is not None and last_manifest is not None
        and last["seq"] == last_manifest["seq"]
        and last["timestamp_us"] == last_manifest["timestamp_us"]
    )
    print(f"reconcile accepted: decoder_OK={summary['ok']} "
          f"manifest_accepted={accepted} match={ok_match}")
    print(f"reconcile gaps: seq_gaps={summary['seq_gaps']} "
          f"expected_gap={expected_gap} match={gap_match} | "
          f"gaps+leading+trailing={summary['seq_gaps'] + leading + trailing} "
          f"skipped+lost={skipped}+{lost}={skipped + lost} "
          f"match={total_match}")
    print(f"reconcile last sample: match={last_match}")
    print(f"display refresh: requested={REQUESTED_REFRESH:.1f} Hz "
          f"achieved={summary['refresh_hz']:.2f} Hz "
          f"refreshes={summary['refreshes']} "
          f"elapsed={summary['elapsed']:.2f} s")
    print(f"render time per refresh: mean={summary['render_mean'] * 1000:.3f} ms "
          f"p95={summary['render_p95'] * 1000:.3f} ms "
          f"max={summary['render_max'] * 1000:.3f} ms "
          f"samples={summary['render_samples']}")
    print(f"dashboard CPU: {result['cpu_percent']:.2f} % "
          f"(psutil, process lifetime, wall={result['wall']:.2f} s)")
    print(f"pacing feed_error={result['feed_error']} "
          f"returncode={result['returncode']}")
    return ok_match and gap_match and total_match and last_match


def print_step_report(rate, count, result):
    summary = result["summary"]
    print(f"=== step rate={rate} pps, {STEP_DURATION:.0f} s ===")
    if summary is None:
        print("dashboard: NO SUMMARY")
        print(f"stderr=[{result['stderr']}]")
        return False
    arrived = summary["ok"] == count
    lag = result["lag"]
    mean_err, max_err, n_samples = pps_errors(summary, rate)
    render_ms = summary["render_mean"] * 1000.0
    passed = arrived and lag_ok(lag) and refresh_ok(summary)
    print(f"packets arrived: {'YES' if arrived else 'NO'} "
          f"(OK={summary['ok']} sender_emitted={count})")
    print(f"end-of-run lag: {lag:.6f} s " if lag is not None
          else "end-of-run lag: NONE ")
    print(f"dashboard CPU: {result['cpu_percent']:.2f} % "
          f"(psutil, process lifetime, wall={result['wall']:.2f} s)")
    print(f"render time per refresh: mean={render_ms:.3f} ms "
          f"p95={summary['render_p95'] * 1000:.3f} ms "
          f"max={summary['render_max'] * 1000:.3f} ms "
          f"samples={summary['render_samples']}")
    print(f"display refresh: achieved={summary['refresh_hz']:.2f} Hz "
          f"required>={REFRESH_MIN_HZ:.2f} Hz "
          f"refreshes={summary['refreshes']} "
          f"elapsed={summary['elapsed']:.2f} s")
    if mean_err is not None:
        print(f"displayed pps error vs {rate} pps: "
              f"mean_abs={mean_err:.2f} pps max_abs={max_err:.2f} pps "
              f"samples={n_samples}")
    print(f"pacing feed_error={result['feed_error']} "
          f"returncode={result['returncode']}")
    print(
        f"step pass: arrived={arrived} "
        f"lag_pass={lag_ok(lag)} refresh_pass={refresh_ok(summary)} "
        f"overall={'PASS' if passed else 'FAIL'}"
    )
    return passed


def main():
    all_ok = True
    for rate in (100, 500, 2000):
        stream, count, sender_stats = run_sender(rate, DURATION, False)
        result = run_dashboard(stream, DURATION, rate=rate)
        ok = print_clean_report(rate, count, sender_stats, result)
        all_ok = all_ok and ok
        print()

    tmp = tempfile.mkdtemp(prefix="measure_gui_")
    manifest_path = os.path.join(tmp, "manifest.txt")
    stream, count, sender_stats = run_sender(
        500, DURATION, True, manifest_path=manifest_path
    )
    rows = parse_manifest(manifest_path)
    result = run_dashboard(stream, DURATION, rate=500)
    shutil.rmtree(tmp, ignore_errors=True)
    print(f"sender: count={count} stats=[{sender_stats}]")
    ok = print_fault_report(500, DURATION, rows, result)
    all_ok = all_ok and ok
    print()
    print(f"all_clean_and_fault_checks_pass={all_ok}")
    print()

    print("=== step test ===")
    limit_rate = None
    for rate in STEP_RATES:
        stream, count, sender_stats = run_sender(rate, STEP_DURATION, False)
        result = run_dashboard(stream, STEP_DURATION, rate=rate)
        passed = print_step_report(rate, count, result)
        print()
        if not passed:
            limit_rate = rate
            break
    if limit_rate is None:
        print("step test: all rates passed")
    else:
        print(f"step test: first failing rate = {limit_rate} pps")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
