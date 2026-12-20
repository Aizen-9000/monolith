#!/usr/bin/env python3
"""Offscreen GUI test for dashboard_gui.py."""

import importlib.util
import io
import os
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
if os.name == "nt":
    os.environ.setdefault(
        "QT_QPA_FONTDIR",
        os.path.join(os.environ.get("WINDIR", "C:/Windows"), "Fonts"),
    )

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from PySide6.QtWidgets import QApplication  # noqa: E402

from dashboard_core import DashboardCore, StdinSource, STATUSES  # noqa: E402

GUI_PATH = os.environ.get(
    "DASHBOARD_GUI_PATH", os.path.join(ROOT, "dashboard_gui.py")
)
_spec = importlib.util.spec_from_file_location("dashboard_gui", GUI_PATH)
dashboard_gui = importlib.util.module_from_spec(_spec)
sys.modules["dashboard_gui"] = dashboard_gui
_spec.loader.exec_module(dashboard_gui)

from dashboard_gui import (  # noqa: E402
    DashboardWindow,
    SharedState,
    start_reader_thread,
)

SIM = os.path.join(ROOT, "sim_sender.exe")
SCREENSHOT = os.path.join(ROOT, "docs", "dashboard.png")
IS_MUTANT = os.environ.get("TEST_GUI_MUTANT") == "1"


def fixed_clock():
    return 5.0


def field_values(text):
    return {
        name: int(value)
        for name, value in re.findall(
            r"(seq|timestamp_us|x|y|adc)=(-?\d+)", text
        )
    }


class GuiTests(unittest.TestCase):
    def test_offscreen_status_counts_and_screenshot(self):
        data = subprocess.run(
            [SIM, "--count", "400", "--seed", "123",
             "--corrupt", "0.02", "--drop", "0.005", "--skip", "0.02"],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=True,
        ).stdout
        app = QApplication.instance() or QApplication(["test_gui"])
        core = DashboardCore(maxlen=30000, clock=fixed_clock)
        state = SharedState(core)
        stop_event = threading.Event()
        reader = start_reader_thread(
            state, StdinSource(io.BytesIO(data)).read, stop_event
        )
        window = DashboardWindow(state, window_s=10.0, refresh_hz=30.0,
                                 exit_on_eof=False)
        window.resize(1200, 850)
        window.show()

        deadline = time.time() + 10.0
        while time.time() < deadline:
            app.processEvents()
            if state.reader_done and window.refresh_count > 0:
                break
            time.sleep(0.01)
        reader.join(timeout=2.0)
        app.processEvents()
        window.timer.stop()
        app.processEvents()
        window.refresh()
        app.processEvents()

        self.assertTrue(state.reader_done)
        self.assertGreater(core.counts["OK"], 0)
        self.assertGreater(
            sum(v for k, v in core.counts.items() if k != "OK"), 0
        )

        # Read the text of every on-screen status widget and compare each
        # against the core value.
        for status in STATUSES:
            label = window.count_labels[status]
            self.assertFalse(label.isHidden(),
                             f"{status} count label is hidden")
            self.assertEqual(label.text(), str(core.counts[status]),
                             f"{status} count label mismatch")
        self.assertEqual(window.seq_gaps_label.text(), str(core.seq_gaps))
        self.assertEqual(window.pps_label.text(), f"{core.pps():.2f}")
        self.assertGreater(float(window.pps_label.text()), 0.0)

        last = core.last_sample
        self.assertIsNotNone(last)
        shown = field_values(window.last_sample_label.text())
        self.assertEqual(shown, {
            "seq": last.seq,
            "timestamp_us": last.timestamp_us,
            "x": last.x,
            "y": last.y,
            "adc": last.adc,
        })
        status_label = window.status_label
        self.assertFalse(status_label.isHidden())
        self.assertEqual(status_label.text(), "input ended")

        os.makedirs(os.path.dirname(SCREENSHOT), exist_ok=True)
        app.processEvents()
        saved = window.grab().save(SCREENSHOT)
        self.assertTrue(saved, "screenshot save failed")
        self.assertGreater(os.path.getsize(SCREENSHOT), 0)
        print(f"saved screenshot: {SCREENSHOT} "
              f"({os.path.getsize(SCREENSHOT)} bytes)")

        window.close()
        app.processEvents()
        stop_event.set()
        reader.join(timeout=1.0)

    def test_reader_status_and_summary_on_eof(self):
        app = QApplication.instance() or QApplication(["test_gui"])
        core = DashboardCore(maxlen=100, clock=fixed_clock)
        state = SharedState(core)
        stop_event = threading.Event()
        reader = start_reader_thread(
            state, StdinSource(io.BytesIO(b"")).read, stop_event
        )
        window = DashboardWindow(state, window_s=10.0, refresh_hz=30.0,
                                 exit_on_eof=False)
        reader.join(timeout=2.0)
        app.processEvents()
        window.timer.stop()
        window.refresh()
        app.processEvents()
        self.assertEqual(window.status_label.text(), "input ended")
        summary = window.summary()
        self.assertEqual(summary["reader_status"], "input ended")
        self.assertIsNone(summary["reader_error"])
        window.close()
        app.processEvents()

    def test_reader_error_is_shown_and_in_summary(self):
        app = QApplication.instance() or QApplication(["test_gui"])
        core = DashboardCore(maxlen=100, clock=fixed_clock)
        state = SharedState(core)
        stop_event = threading.Event()

        def failing_read(cap):
            raise RuntimeError("boom")

        reader = start_reader_thread(state, failing_read, stop_event)
        window = DashboardWindow(state, window_s=10.0, refresh_hz=30.0,
                                 exit_on_eof=False)
        reader.join(timeout=2.0)
        app.processEvents()
        window.timer.stop()
        window.refresh()
        app.processEvents()
        self.assertEqual(window.status_label.text(), "reader error: boom")
        summary = window.summary()
        self.assertEqual(summary["reader_status"], "reader error: boom")
        self.assertEqual(summary["reader_error"], "boom")
        window.close()
        app.processEvents()

    @unittest.skipIf(IS_MUTANT, "mutation check runs only from the base test")
    def test_mutations_are_detected(self):
        with open(GUI_PATH, "r", encoding="utf-8") as fh:
            source = fh.read()
        mutations = {
            "ok_plus_one": (
                'self.count_labels[status].setText(str(counts.get(status, 0)))',
                'self.count_labels[status].setText(str(counts.get(status, 0)'
                ' + (1 if status == "OK" else 0)))',
            ),
            "bad_crc_plus_one": (
                'self.count_labels[status].setText(str(counts.get(status, 0)))',
                'self.count_labels[status].setText(str(counts.get(status, 0)'
                ' + (1 if status == "BAD_CRC" else 0)))',
            ),
            "seq_gaps_plus_one": (
                'self.seq_gaps_label.setText(str(snap["seq_gaps"]))',
                'self.seq_gaps_label.setText(str(snap["seq_gaps"] + 1))',
            ),
            "pps_label_zero": (
                'self.pps_label.setText(f"{snap[\'pps\']:.2f}")',
                'self.pps_label.setText("0.00")',
            ),
            "last_x_wrong_field": (
                "self.last_sample_label.setText(\n"
                "                f\"seq={last['seq']} "
                "timestamp_us={last['timestamp_us']}\\n\"\n"
                "                f\"x={last['x']} y={last['y']} "
                "adc={last['adc']}\"\n"
                "            )",
                "self.last_sample_label.setText(\n"
                "                f\"seq={last['seq']} "
                "timestamp_us={last['timestamp_us']}\\n\"\n"
                "                f\"x={last['y']} y={last['y']} "
                "adc={last['adc']}\"\n"
                "            )",
            ),
        }
        tmp = tempfile.mkdtemp(prefix="test_gui_mut_")
        try:
            for name, (old, new) in mutations.items():
                count = source.count(old)
                self.assertEqual(
                    count, 1, f"mutation {name}: target text count={count}"
                )
                mutated_path = os.path.join(tmp, f"dashboard_gui_{name}.py")
                with open(mutated_path, "w", encoding="utf-8") as fh:
                    fh.write(source.replace(old, new))
                env = os.environ.copy()
                env["DASHBOARD_GUI_PATH"] = mutated_path
                env["TEST_GUI_MUTANT"] = "1"
                run = subprocess.run(
                    [sys.executable, os.path.abspath(__file__),
                     "GuiTests.test_offscreen_status_counts_and_screenshot"],
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                    env=env, cwd=ROOT,
                )
                output = run.stdout.decode(errors="replace")
                self.assertNotEqual(
                    run.returncode, 0,
                    f"mutation {name} was not detected:\n{output}",
                )
                self.assertIn(
                    "FAIL", output,
                    f"mutation {name} failed without a test failure:\n{output}",
                )
                print(f"mutation {name}: test failed as expected "
                      f"(exit {run.returncode})")
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
        self.assertFalse(os.path.exists(tmp), "temporary copy not deleted")


if __name__ == "__main__":
    unittest.main(verbosity=2)
