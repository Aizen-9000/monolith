#!/usr/bin/env python3
"""Per-second pps analysis: CSVs and fixed-instant displayed pps errors."""

import argparse
import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from measure_gui import (  # noqa: E402
    PACKET_BYTES,
    pps_errors,
    run_dashboard,
    run_sender,
)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DOCS = os.path.join(ROOT, "docs")

COLUMN_DEFINITIONS = (
    "column definitions:",
    "  second = whole seconds since the feeder's pacing start",
    "  displayed_pps_fixed = displayed pps from the first GUI refresh at or "
    "after the start of that second (fixed-instant sample)",
    "  displayed_pps_min = minimum displayed pps observed during that second",
    "  displayed_pps_max = maximum displayed pps observed during that second",
    "  true_decoded_packets = accepted (OK) packets decoded in that second",
    "  feeder_bytes = bytes written by the pacing feeder in that second "
    "(last second includes the endpoint write)",
    "  max_read_gap_s = longest gap between reader-thread reads in that second",
)


def print_column_definitions():
    for line in COLUMN_DEFINITIONS:
        print(line)


def feeder_bytes_between(log, a, b):
    total = 0
    prev = 0
    for ts, pos in log:
        delta = pos - prev
        prev = pos
        if a <= ts < b:
            total += delta
    return total


def build_rows(summary, write_log, rate, duration=None):
    t0 = summary["reader_t0_monotonic"]
    ok_by_sec = {int(k): v
                 for k, v in summary.get("reader_ok_by_second", {}).items()}
    gap_by_sec = {int(k): v for k, v in
                  summary.get("reader_max_read_gap_by_second", {}).items()}
    pps_by_sec = {
        int(sec): (low, high)
        for sec, low, high in summary.get("pps_by_second", [])
    }
    fixed_by_sec = {
        int(sec): val
        for sec, val in summary.get("pps_fixed_by_second", [])
    }
    if duration is not None:
        max_second = max(0, int(duration) - 1)
    else:
        seconds = (set(ok_by_sec) | set(gap_by_sec) | set(pps_by_sec)
                   | set(fixed_by_sec))
        if write_log:
            seconds.add(int(write_log[-1][0] - write_log[0][0]))
        if not seconds:
            return []
        max_second = max(seconds)
    feed_t0 = write_log[0][0] if write_log else t0
    total_bytes = write_log[-1][1] if write_log else 0
    rows = []
    cumulative_bytes = 0
    for sec in range(max_second + 1):
        if sec == max_second and duration is not None:
            feeder_bytes = total_bytes - cumulative_bytes
        else:
            feeder_bytes = feeder_bytes_between(
                write_log, feed_t0 + sec, feed_t0 + sec + 1
            )
        cumulative_bytes += feeder_bytes
        low_high = pps_by_sec.get(sec)
        fixed = fixed_by_sec.get(sec)
        if fixed is None and low_high is not None:
            fixed = low_high[0]
        rows.append({
            "second": sec,
            "displayed_pps_fixed": fixed,
            "displayed_pps_min": low_high[0] if low_high else None,
            "displayed_pps_max": low_high[1] if low_high else None,
            "true_decoded_packets": ok_by_sec.get(sec, 0),
            "feeder_bytes": feeder_bytes,
            "max_read_gap_s": gap_by_sec.get(sec, 0.0),
        })
    return rows


def write_csv(path, rows):
    with open(path, "w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow([
            "second", "displayed_pps_fixed", "displayed_pps_min",
            "displayed_pps_max", "true_decoded_packets", "feeder_bytes",
            "max_read_gap_s",
        ])
        for row in rows:
            writer.writerow([
                row["second"],
                "" if row["displayed_pps_fixed"] is None
                else f"{row['displayed_pps_fixed']:.2f}",
                "" if row["displayed_pps_min"] is None
                else f"{row['displayed_pps_min']:.2f}",
                "" if row["displayed_pps_max"] is None
                else f"{row['displayed_pps_max']:.2f}",
                row["true_decoded_packets"],
                row["feeder_bytes"],
                f"{row['max_read_gap_s']:.6f}",
            ])


def fmt_row(row):
    def pps(value):
        return "NA" if value is None else f"{value:.2f}"

    return (f"second={row['second']:2d} "
            f"fixed={pps(row['displayed_pps_fixed']):>8} "
            f"min={pps(row['displayed_pps_min']):>8} "
            f"max={pps(row['displayed_pps_max']):>8} "
            f"true_decoded={row['true_decoded_packets']:5d} "
            f"feeder_bytes={row['feeder_bytes']:6d} "
            f"max_read_gap_s={row['max_read_gap_s']:.6f}")


def fixed_pps_error(rows, rate, window, duration):
    start = window + 2.0
    end = duration - window
    values = [
        row["displayed_pps_fixed"]
        for row in rows
        if row["displayed_pps_fixed"] is not None
        and row["second"] >= start and row["second"] < end
    ]
    if not values:
        return None, None, 0
    errors = [abs(value - rate) for value in values]
    return sum(errors) / len(errors), max(errors), len(values)


def print_feeder_rows(rows, rate):
    target = rate * PACKET_BYTES
    print(f"feeder per-second bytes: target={target} "
          f"tolerance=+/-{PACKET_BYTES} bytes")
    bad = []
    for row in rows:
        delta = row["feeder_bytes"] - target
        ok = abs(delta) <= PACKET_BYTES
        if not ok:
            bad.append(row)
        print(f"second={row['second']:2d} "
              f"feeder_bytes={row['feeder_bytes']:6d} "
              f"target={target:6d} delta={delta:+6d} "
              f"within_tolerance={ok}")
    if bad:
        print("FEEDER_OUT_OF_RANGE seconds: "
              + ", ".join(str(row["second"]) for row in bad))
    else:
        print("feeder_pacing_all_seconds_within_tolerance=True")


def run_one(rate, duration, pps_window, show_feeder=False):
    stream, count, sender_stats = run_sender(rate, duration, False)
    write_log = []
    result = run_dashboard(stream, duration, pps_window=pps_window,
                           write_log=write_log, rate=rate)
    summary = result["summary"]
    if summary is None:
        print(f"=== rate={rate} pps pps_window={pps_window} ===")
        print("dashboard: NO SUMMARY "
              f"returncode={result['returncode']} wall={result['wall']:.2f} "
              f"feed_error={result['feed_error']}")
        print(f"stderr=[{result['stderr']}]")
        return None
    rows = build_rows(summary, write_log, rate, duration=duration)
    csv_path = os.path.join(DOCS, f"pps_{rate}_w{pps_window:g}.csv")
    os.makedirs(DOCS, exist_ok=True)
    write_csv(csv_path, rows)
    mean_err, max_err, n_samples = pps_errors(summary, rate)
    print(f"=== rate={rate} pps duration={duration:.0f}s "
          f"pps_window={pps_window:g}s ===")
    print(f"sender: count={count} stats=[{sender_stats}]")
    print(f"dashboard: OK={summary['ok']} seq_gaps={summary['seq_gaps']} "
          f"reader_status={summary['reader_status']} "
          f"feed_error={result['feed_error']} returncode={result['returncode']}")
    print(f"csv: {os.path.relpath(csv_path, ROOT)} rows={len(rows)}")
    fixed_mean, fixed_max, fixed_n = fixed_pps_error(
        rows, rate, pps_window, duration
    )
    if fixed_mean is None:
        print(f"displayed pps error vs {rate} pps excluding first "
              f"{pps_window + 2:g}s and last {pps_window:g}s: NO SAMPLES")
    else:
        print(f"displayed pps error vs {rate} pps excluding first "
              f"{pps_window + 2:g}s and last {pps_window:g}s "
              f"(fixed-instant rows): mean_abs={fixed_mean:.2f} pps "
              f"max_abs={fixed_max:.2f} pps samples={fixed_n}")
    if mean_err is None:
        print("displayed pps error: NO SAMPLES")
    else:
        print(f"displayed pps error vs {rate} pps (pps_samples after first "
              f"window): mean_abs={mean_err:.2f} pps "
              f"max_abs={max_err:.2f} pps samples={n_samples}")
    all_vals = [r["displayed_pps_fixed"] for r in rows
                if r["displayed_pps_fixed"] is not None]
    if all_vals:
        errs = [abs(v - rate) for v in all_vals]
        print(f"displayed pps error vs {rate} pps (all per-second fixed "
              f"rows): mean_abs={sum(errs) / len(errs):.2f} pps "
              f"max_abs={max(errs):.2f} pps rows={len(all_vals)}")
    if show_feeder:
        print_feeder_rows(rows, rate)
    limit = 0.10 * rate
    spike_idx = [i for i, row in enumerate(rows)
                 if row["displayed_pps_fixed"] is not None
                 and abs(row["displayed_pps_fixed"] - rate) > limit]
    print(f"seconds with |displayed_pps_fixed - {rate}| > 10% "
          f"({limit:.1f} pps): {len(spike_idx)}")
    for i in spike_idx:
        row = rows[i]
        print("SPIKE " + fmt_row(row))
        for j in range(max(0, i - 1), min(len(rows), i + 2)):
            if j != i:
                print("  near " + fmt_row(rows[j]))
    print()
    return {"rows": rows, "summary": summary, "result": result,
            "csv_path": csv_path, "spike_idx": spike_idx}


def main(argv=None):
    parser = argparse.ArgumentParser(description="pps spike analysis")
    parser.add_argument("--rates", type=int, nargs="+", default=[2000, 3000])
    parser.add_argument("--windows", type=float, nargs="+",
                        default=[1.0, 5.0])
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--show-feeder", action="store_true",
                        help="print per-second feeder bytes and range check")
    args = parser.parse_args(argv)
    print_column_definitions()
    print()
    for window in args.windows:
        for rate in args.rates:
            run_one(rate, args.duration, window,
                    show_feeder=args.show_feeder)
    return 0


if __name__ == "__main__":
    sys.exit(main())
