#!/usr/bin/env python3
"""Stage 4 dashboard GUI and headless mode (pyqtgraph + PySide6).

All decoding and statistics come from dashboard_core.py. The reader thread
owns core updates; the GUI copies snapshots through the core's bounded
buffers under a lock and paints outside the lock.
"""

from __future__ import annotations

import argparse
import bisect
import json
import os
import sys
import threading
import time

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QApplication,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QVBoxLayout,
    QWidget,
)

from dashboard_core import (
    DashboardCore,
    STATUSES,
    StdinSource,
    TcpSource,
)

pg.setConfigOptions(antialias=False)

MAXLEN = 30000


class SharedState:
    """Core plus a lock for safe handover between reader and display."""

    def __init__(self, core):
        self.core = core
        self.lock = threading.Lock()
        self._stats_lock = threading.Lock()
        self._reader_done = False
        self.reader_error = None
        self.last_decode_wall = None
        self.t0 = time.monotonic()
        self._last_read_t = None
        self._ok_by_second = {}
        self._max_read_gap_by_second = {}

    def feed_bytes(self, data):
        with self.lock:
            before = self.core.counts.get("OK", 0)
            self.core.feed_bytes(data)
            after = self.core.counts.get("OK", 0)
            if after != before:
                self.last_decode_wall = time.perf_counter()
        decoded = after - before
        if decoded:
            now = time.monotonic()
            sec = int(now - self.t0)
            with self._stats_lock:
                self._ok_by_second[sec] = (
                    self._ok_by_second.get(sec, 0) + decoded
                )

    def record_read(self):
        """Record the time between consecutive reads in the reader thread."""
        sec = int(time.monotonic() - self.t0)
        now = time.perf_counter()
        with self._stats_lock:
            if self._last_read_t is not None:
                gap = now - self._last_read_t
                if gap > self._max_read_gap_by_second.get(sec, 0.0):
                    self._max_read_gap_by_second[sec] = gap
            self._last_read_t = now

    def reader_stats(self):
        with self._stats_lock:
            return {
                "t0": self.t0,
                "ok_by_second": dict(self._ok_by_second),
                "max_read_gap_by_second": dict(
                    self._max_read_gap_by_second
                ),
            }

    def set_error(self, exc):
        with self.lock:
            self.reader_error = str(exc)

    def mark_done(self):
        with self.lock:
            self._reader_done = True

    @property
    def reader_done(self):
        with self.lock:
            return self._reader_done

    def snapshot(self):
        with self.lock:
            core = self.core
            last = None
            if core.last_sample is not None:
                sample = core.last_sample
                last = {
                    "seq": sample.seq,
                    "timestamp_us": sample.timestamp_us,
                    "x": sample.x,
                    "y": sample.y,
                    "adc": sample.adc,
                }
            return {
                "counts": dict(core.counts),
                "seq_gaps": core.seq_gaps,
                "time_us": core.time_us,
                "pps": core.pps(),
                "last_sample": last,
                "time": list(core.time_buf),
                "x": list(core.x_buf),
                "y": list(core.y_buf),
                "adc": list(core.adc_buf),
                "reader_error": self.reader_error,
                "reader_done": self._reader_done,
                "last_decode_wall": self.last_decode_wall,
            }


def reader_status_text(reader_error, reader_done):
    if reader_error is not None:
        return f"reader error: {reader_error}"
    if reader_done:
        return "input ended"
    return "reading"


def start_reader_thread(state, read_fn, stop_event, cap=4096, idle_sleep=0.0):
    """Read bytes and decode them in a background thread."""

    def run():
        try:
            while not stop_event.is_set():
                chunk = read_fn(cap)
                state.record_read()
                if chunk is None:
                    break
                if not chunk:
                    if idle_sleep > 0:
                        time.sleep(idle_sleep)
                    continue
                state.feed_bytes(chunk)
        except Exception as exc:  # keep the GUI alive on source errors
            state.set_error(exc)
        finally:
            state.mark_done()

    thread = threading.Thread(target=run, daemon=True, name="reader")
    thread.start()
    return thread


class DashboardWindow(QMainWindow):
    """Live window with three plots and a status panel."""

    def __init__(self, state, window_s=10.0, refresh_hz=30.0,
                 exit_on_eof=False):
        super().__init__()
        self.state = state
        self.window_s = float(window_s)
        self.refresh_hz = float(refresh_hz)
        self.exit_on_eof = exit_on_eof
        self.pps_window_s = float(state.core.window_s)
        self.displayed_counts = {}
        self.displayed_pps = 0.0
        self.displayed_seq_gaps = 0
        self.displayed_last_sample = None
        self.refresh_count = 0
        self.start_time = time.perf_counter()
        self.render_times = []
        self.pps_samples = []
        self.pps_by_second = {}
        self.pps_fixed_by_second = {}
        self._last_pps_sample = None

        self.setWindowTitle("Sensor Dashboard")

        central = QWidget()
        self.setCentralWidget(central)
        outer = QHBoxLayout(central)

        plot_col = QVBoxLayout()
        outer.addLayout(plot_col, 3)
        self.plots = {}
        self.curves = {}
        colors = {"x": "#33aaff", "y": "#33cc66", "adc": "#ff9933"}
        for name in ("x", "y", "adc"):
            plot = pg.PlotWidget(title=name)
            plot.setLabel("bottom", "Time (s)")
            plot.setLabel("left", name)
            plot.showGrid(x=True, y=True, alpha=0.3)
            curve = plot.plot(pen=pg.mkPen(color=colors[name], width=1))
            plot_col.addWidget(plot, 1)
            self.plots[name] = plot
            self.curves[name] = curve

        status_box = QGroupBox("Status")
        grid = QGridLayout(status_box)
        outer.addWidget(status_box, 1)
        self.pps_label = QLabel("0.00")
        self.seq_gaps_label = QLabel("0")
        grid.addWidget(QLabel("Packets per second"), 0, 0)
        grid.addWidget(self.pps_label, 0, 1)
        grid.addWidget(QLabel("Total sequence gaps"), 1, 0)
        grid.addWidget(self.seq_gaps_label, 1, 1)

        self.count_labels = {}
        row = 2
        for status in STATUSES:
            grid.addWidget(QLabel(status), row, 0)
            label = QLabel("0")
            grid.addWidget(label, row, 1)
            self.count_labels[status] = label
            row += 1

        self.last_sample_label = QLabel("none")
        self.last_sample_label.setWordWrap(True)
        self.last_sample_label.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        grid.addWidget(QLabel("Last decoded sample"), row, 0, 1, 2)
        row += 1
        grid.addWidget(self.last_sample_label, row, 0, 1, 2)
        row += 1
        grid.addWidget(QLabel("Input status"), row, 0, 1, 2)
        row += 1
        self.status_label = QLabel("reading")
        self.status_label.setWordWrap(True)
        grid.addWidget(self.status_label, row, 0, 1, 2)
        grid.setRowStretch(row + 1, 1)
        status_box.setMinimumWidth(280)
        status_box.setMaximumWidth(360)

        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.PreciseTimer)
        interval_ms = max(1, int(round(1000.0 / self.refresh_hz)))
        self.timer.setInterval(interval_ms)
        self.timer.timeout.connect(self.refresh)
        self.timer.start()

        self._eof_timer = QTimer(self)
        self._eof_timer.setInterval(50)
        self._eof_timer.timeout.connect(self._check_eof)
        if self.exit_on_eof:
            self._eof_timer.start()

    def refresh(self):
        render_start = time.perf_counter()
        snap = self.state.snapshot()
        counts = snap["counts"]
        times = snap["time"]
        now_t = times[-1] if times else 0.0
        cutoff = max(0.0, now_t - self.window_s)
        start_idx = bisect.bisect_left(times, cutoff)

        t_arr = np.asarray(times[start_idx:], dtype=float)
        for name in ("x", "y", "adc"):
            values = np.asarray(snap[name][start_idx:], dtype=float)
            self.curves[name].setData(t_arr, values)
        if t_arr.size:
            left = float(t_arr[0]) if now_t <= self.window_s else cutoff
            right = max(float(t_arr[-1]), left + 1e-6)
            for plot in self.plots.values():
                plot.setXRange(left, right, padding=0.0)

        for status in STATUSES:
            self.count_labels[status].setText(str(counts.get(status, 0)))
        self.pps_label.setText(f"{snap['pps']:.2f}")
        self.seq_gaps_label.setText(str(snap["seq_gaps"]))
        last = snap["last_sample"]
        if last is None:
            self.last_sample_label.setText("none")
        else:
            self.last_sample_label.setText(
                f"seq={last['seq']} timestamp_us={last['timestamp_us']}\n"
                f"x={last['x']} y={last['y']} adc={last['adc']}"
            )
        self.status_label.setText(
            reader_status_text(snap["reader_error"], snap["reader_done"])
        )
        self.displayed_counts = dict(counts)
        self.displayed_pps = snap["pps"]
        self.displayed_seq_gaps = snap["seq_gaps"]
        self.displayed_last_sample = last
        sec = int(time.monotonic() - self.state.t0)
        if sec not in self.pps_fixed_by_second:
            self.pps_fixed_by_second[sec] = self.displayed_pps
        pps_stat = self.pps_by_second.get(sec)
        if pps_stat is None:
            self.pps_by_second[sec] = [
                self.displayed_pps, self.displayed_pps
            ]
        else:
            if self.displayed_pps < pps_stat[0]:
                pps_stat[0] = self.displayed_pps
            if self.displayed_pps > pps_stat[1]:
                pps_stat[1] = self.displayed_pps
        self.refresh_count += 1
        self.render_times.append(time.perf_counter() - render_start)
        now = time.perf_counter()
        if now - self.start_time >= self.pps_window_s and (
            self._last_pps_sample is None
            or now - self._last_pps_sample >= 1.0
        ):
            self.pps_samples.append(self.displayed_pps)
            self._last_pps_sample = now

    def _check_eof(self):
        if self.state.reader_done:
            self._eof_timer.stop()
            self.refresh()
            self.timer.stop()
            self.close()

    def summary(self):
        snap = self.state.snapshot()
        stats = self.state.reader_stats()
        elapsed = time.perf_counter() - self.start_time
        refreshes = self.refresh_count
        render = self.render_times
        if render:
            render_mean = sum(render) / len(render)
            render_p95 = float(np.percentile(render, 95))
            render_max = max(render)
        else:
            render_mean = render_p95 = render_max = 0.0
        status = reader_status_text(snap["reader_error"],
                                    snap["reader_done"])
        return {
            "counts": snap["counts"],
            "ok": snap["counts"].get("OK", 0),
            "seq_gaps": snap["seq_gaps"],
            "pps": snap["pps"],
            "pps_window": self.pps_window_s,
            "last_sample": snap["last_sample"],
            "refreshes": refreshes,
            "elapsed": elapsed,
            "refresh_hz": (refreshes / elapsed) if elapsed > 0 else 0.0,
            "last_decode_wall": snap["last_decode_wall"],
            "reader_status": status,
            "reader_error": snap["reader_error"],
            "pps_samples": list(self.pps_samples),
            "pps_by_second": [
                [sec, vals[0], vals[1]]
                for sec, vals in sorted(self.pps_by_second.items())
            ],
            "pps_fixed_by_second": [
                [sec, val]
                for sec, val in sorted(self.pps_fixed_by_second.items())
            ],
            "reader_t0_monotonic": stats["t0"],
            "reader_ok_by_second": {
                str(k): v for k, v in sorted(stats["ok_by_second"].items())
            },
            "reader_max_read_gap_by_second": {
                str(k): v for k, v in sorted(
                    stats["max_read_gap_by_second"].items()
                )
            },
            "render_mean": render_mean,
            "render_p95": render_p95,
            "render_max": render_max,
            "render_samples": len(render),
        }


def format_stats_line(snap, elapsed):
    counts = snap["counts"]
    status_text = " ".join(f"{s}={counts.get(s, 0)}" for s in STATUSES)
    last = snap["last_sample"]
    if last is None:
        last_text = "none"
    else:
        last_text = (
            f"seq={last['seq']} timestamp_us={last['timestamp_us']} "
            f"x={last['x']} y={last['y']} adc={last['adc']}"
        )
    return (
        f"t={elapsed:.1f}s pps={snap['pps']:.2f} "
        f"seq_gaps={snap['seq_gaps']} {status_text} last=({last_text})"
    )


def make_source(spec):
    if spec == "stdin":
        return StdinSource(), 0.0
    if spec.startswith("tcp:"):
        rest = spec[4:]
        if ":" not in rest:
            raise ValueError("tcp source needs tcp:HOST:PORT")
        host, port_text = rest.rsplit(":", 1)
        if not host:
            host = "127.0.0.1"
        port = int(port_text)
        return TcpSource(port=port, host=host), 0.001
    raise ValueError(f"unknown source: {spec}")


def run_headless(state, stop_event, reader, start_time):
    next_tick = start_time + 1.0
    while not state.reader_done:
        now = time.perf_counter()
        if now >= next_tick:
            print(format_stats_line(state.snapshot(), now - start_time),
                  flush=True)
            next_tick += 1.0
        else:
            time.sleep(min(0.05, max(0.0, next_tick - now)))
    reader.join(timeout=1.0)
    now = time.perf_counter()
    snap = state.snapshot()
    print(format_stats_line(snap, now - start_time), flush=True)
    elapsed = now - start_time
    summary = {
        "counts": snap["counts"],
        "ok": snap["counts"].get("OK", 0),
        "seq_gaps": snap["seq_gaps"],
        "pps": snap["pps"],
        "last_sample": snap["last_sample"],
        "refreshes": 0,
        "elapsed": elapsed,
        "refresh_hz": 0.0,
        "reader_status": reader_status_text(snap["reader_error"],
                                            snap["reader_done"]),
        "reader_error": snap["reader_error"],
    }
    print("SUMMARY_JSON " + json.dumps(summary, sort_keys=True), flush=True)


def parse_args(argv):
    parser = argparse.ArgumentParser(description="Sensor dashboard GUI")
    parser.add_argument("--source", default="stdin",
                        help="stdin or tcp:HOST:PORT (default: stdin)")
    parser.add_argument("--window", type=float, default=10.0,
                        help="plot window in seconds (default: 10)")
    parser.add_argument("--pps-window", type=float, default=1.0,
                        help="pps sliding window in seconds (default: 1.0)")
    parser.add_argument("--refresh", type=float, default=30.0,
                        help="display refresh rate in Hz (default: 30)")
    parser.add_argument("--no-gui", action="store_true",
                        help="headless mode: print stats once per second")
    parser.add_argument("--offscreen", action="store_true",
                        help="use the Qt offscreen platform")
    parser.add_argument("--exit-on-eof", action="store_true",
                        help="close the GUI when the input stream ends")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    if args.window <= 0 or args.refresh <= 0 or args.pps_window <= 0:
        print("error: --window, --refresh and --pps-window must be > 0",
              file=sys.stderr)
        return 2
    try:
        source, idle_sleep = make_source(args.source)
    except (ValueError, OSError) as exc:
        print(f"error: cannot open source: {exc}", file=sys.stderr)
        return 2

    state = SharedState(DashboardCore(maxlen=MAXLEN,
                                      window_s=args.pps_window))
    stop_event = threading.Event()
    reader = start_reader_thread(state, source.read, stop_event,
                                 idle_sleep=idle_sleep)
    close_source = getattr(source, "close", None)

    if args.no_gui:
        run_headless(state, stop_event, reader, time.perf_counter())
        stop_event.set()
        if close_source is not None:
            close_source()
        reader.join(timeout=1.0)
        return 0

    if args.offscreen:
        os.environ["QT_QPA_PLATFORM"] = "offscreen"
        if os.name == "nt":
            os.environ.setdefault(
                "QT_QPA_FONTDIR",
                os.path.join(os.environ.get("WINDIR", "C:/Windows"),
                             "Fonts"),
            )
    app = QApplication.instance() or QApplication(sys.argv[:1])
    window = DashboardWindow(state, window_s=args.window,
                             refresh_hz=args.refresh,
                             exit_on_eof=args.exit_on_eof)
    window.show()
    rc = app.exec()
    stop_event.set()
    if close_source is not None:
        close_source()
    reader.join(timeout=1.0)
    print("SUMMARY_JSON " + json.dumps(window.summary(), sort_keys=True),
          flush=True)
    return rc


if __name__ == "__main__":
    sys.exit(main())
