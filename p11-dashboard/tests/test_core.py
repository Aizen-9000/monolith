#!/usr/bin/env python3
"""Unit tests for dashboard_core.py (Stage 3, no GUI)."""

import binascii
import io
import os
import socket
import subprocess
import sys
import threading
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import dashboard_core  # noqa: E402
from dashboard_core import (  # noqa: E402
    DashboardCore,
    StdinSource,
    TcpSource,
    pump,
)

SIM = os.path.join(ROOT, "sim_sender.exe")


def encode_sample(seq, timestamp_us=0, x=0, y=0, adc=0):
    """Build one valid 22-byte wire frame for decoder tests."""
    body = bytearray()
    body.append(0x01)
    body.append(seq & 0xFF)
    for value in (timestamp_us, x, y, adc):
        body.extend((value & 0xFFFFFFFF).to_bytes(4, "little"))
    crc = binascii.crc_hqx(bytes(body), 0xFFFF)
    raw = bytes(body) + crc.to_bytes(2, "little")
    out = bytearray()
    out.append(0)
    code_idx = 0
    code = 1
    for b in raw:
        if b == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
    out[code_idx] = code
    out.append(0)
    return bytes(out)


class FakeClock:
    def __init__(self, t=0.0):
        self.t = t

    def __call__(self):
        return self.t


_FAULT_STREAM = None


def fault_stream():
    """Synthetic fault stream from sim_sender.exe (fixed seed)."""
    global _FAULT_STREAM
    if _FAULT_STREAM is None:
        res = subprocess.run(
            [SIM, "--count", "400", "--seed", "123",
             "--corrupt", "0.02", "--drop", "0.005", "--skip", "0.02"],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=True,
        )
        _FAULT_STREAM = res.stdout
    return _FAULT_STREAM


class CoreTests(unittest.TestCase):
    def test_seq_255_to_0_gap_0(self):
        core = DashboardCore(maxlen=16)
        core.feed_bytes(encode_sample(255, 1000, 1, 2, 3))
        core.feed_bytes(encode_sample(0, 2000, 1, 2, 3))
        self.assertEqual(core.counts["OK"], 2)
        self.assertEqual(core.seq_gaps, 0)

    def test_seq_jump_3_gap_2(self):
        core = DashboardCore(maxlen=16)
        core.feed_bytes(encode_sample(10, 1000, 1, 2, 3))
        core.feed_bytes(encode_sample(13, 2000, 1, 2, 3))
        self.assertEqual(core.counts["OK"], 2)
        self.assertEqual(core.seq_gaps, 2)

    def test_time_axis_monotonic_across_wrap(self):
        core = DashboardCore(maxlen=64)
        core.feed_bytes(encode_sample(0, 0xFFFFFFF0, 1, 2, 3))
        core.feed_bytes(encode_sample(1, 0x00000010, 1, 2, 3))
        self.assertEqual(core.time_us, 32)
        self.assertEqual(list(core.time_buf), [0.0, 32 / 1e6])
        self.assertEqual(core.last_sample.timestamp_us, 0x00000010)

        # Longer run: 50 packets stepping 1000 us over the 2^32 wrap.
        core2 = DashboardCore(maxlen=64)
        start = 4294963200
        seq = 0
        for i in range(50):
            ts = (start + i * 1000) & 0xFFFFFFFF
            core2.feed_bytes(encode_sample(seq, ts, 1, 2, 3))
            seq = (seq + 1) & 0xFF
        times = list(core2.time_buf)
        self.assertEqual(len(times), 50)
        self.assertEqual(core2.time_us, 49000)
        self.assertTrue(all(times[i] >= times[i - 1] for i in range(1, len(times))))
        self.assertEqual(times[-1], 49000 / 1e6)

    def test_pps_mix_accepted_and_rejected_exact(self):
        clock = FakeClock(0.0)
        core = DashboardCore(maxlen=16, clock=clock, window_s=1.0)
        good1 = encode_sample(0, 1000, 1, 2, 3)
        good2 = encode_sample(2, 3000, 4, 5, 6)
        rejected = b"\x02\x00"
        clock.t = 0.0
        core.feed_bytes(good1)
        clock.t = 0.25
        core.feed_bytes(rejected)
        clock.t = 0.5
        core.feed_bytes(good2)
        clock.t = 0.75
        core.feed_bytes(rejected)
        clock.t = 0.9
        self.assertEqual(core.counts["OK"], 2)
        self.assertEqual(core.counts["BAD_COBS"], 2)
        self.assertEqual(core.pps(), 2.0)

    def test_pps_window_boundary_exact(self):
        clock = FakeClock(10.0)
        core = DashboardCore(maxlen=16, clock=clock, window_s=1.0)
        clock.t = 8.999
        core.feed_bytes(encode_sample(0, 1000, 1, 2, 3))
        clock.t = 9.0
        core.feed_bytes(encode_sample(1, 2000, 1, 2, 3))
        clock.t = 9.001
        core.feed_bytes(encode_sample(2, 3000, 1, 2, 3))
        clock.t = 10.0
        self.assertEqual(core.pps(), 1.0)
        self.assertEqual(list(core._accept_clock), [9.001])

    def test_pps_empty_single_and_partial_window_exact(self):
        empty_core = DashboardCore(maxlen=16, clock=FakeClock(5.0),
                                   window_s=1.0)
        self.assertEqual(empty_core.pps(), 0.0)

        clock = FakeClock(0.0)
        single_core = DashboardCore(maxlen=16, clock=clock, window_s=1.0)
        single_core.feed_bytes(encode_sample(0, 1000, 1, 2, 3))
        clock.t = 0.5
        self.assertEqual(single_core.pps(), 1.0)

        # Less than one window elapsed: divisor is full window_s (2.0),
        # not elapsed time (0.5).
        clock2 = FakeClock(10.0)
        partial_core = DashboardCore(maxlen=16, clock=clock2, window_s=2.0)
        partial_core.feed_bytes(encode_sample(0, 1000, 1, 2, 3))
        clock2.t = 10.5
        self.assertEqual(partial_core.pps(), 0.5)

    def test_pps_fake_clock_within_2_percent(self):
        # Tolerance test only; the exact pps tests above are authoritative.
        clock = FakeClock()
        core = DashboardCore(maxlen=16, clock=clock, window_s=1.0)
        frame = encode_sample(0, 0, 1, 2, 3)
        for i in range(1000):
            clock.t = i * 0.01
            core.feed_bytes(frame)
        clock.t = 10.0
        pps = core.pps()
        self.assertLessEqual(abs(pps - 100.0), 2.0, f"pps={pps}")
        # After the window passes with no packets, pps drops to 0.
        clock.t = 12.0
        self.assertEqual(core.pps(), 0.0)

    def test_buffers_bounded_after_1_million_samples(self):
        maxlen = 32
        core = DashboardCore(maxlen=maxlen)
        frame = encode_sample(0, 0, 1, 2, 3)
        feed_bytes = core.feed_bytes
        for _ in range(1_000_000):
            feed_bytes(frame)
        self.assertEqual(core.counts["OK"], 1_000_000)
        for buf in (core.time_buf, core.x_buf, core.y_buf, core.adc_buf):
            self.assertLessEqual(len(buf), maxlen)
            self.assertEqual(len(buf), maxlen)

    def test_stdin_and_tcp_sources_give_identical_statistics(self):
        data = fault_stream()
        static_clock = FakeClock(1.0)

        stdin_core = DashboardCore(maxlen=100, window_s=1.0,
                                   clock=static_clock)
        stdin_src = StdinSource(io.BytesIO(data))
        pump(stdin_core, stdin_src.read, cap=1024)

        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        port = server.getsockname()[1]

        def serve():
            conn, _ = server.accept()
            try:
                conn.sendall(data)
            finally:
                conn.close()
                server.close()

        thread = threading.Thread(target=serve, daemon=True)
        thread.start()
        tcp_src = TcpSource(port=port)
        tcp_core = DashboardCore(maxlen=100, window_s=1.0,
                                 clock=static_clock)
        try:
            pump(tcp_core, tcp_src.read, cap=1024, idle_sleep=0.001)
        finally:
            tcp_src.close()
            thread.join(timeout=5)

        self.assertEqual(stdin_core.counts, tcp_core.counts)
        self.assertEqual(stdin_core.seq_gaps, tcp_core.seq_gaps)
        self.assertEqual(stdin_core.time_us, tcp_core.time_us)
        self.assertEqual(stdin_core.pps(), tcp_core.pps())
        for attr in ("time_buf", "x_buf", "y_buf", "adc_buf"):
            self.assertEqual(list(getattr(stdin_core, attr)),
                             list(getattr(tcp_core, attr)))
        s1 = stdin_core.last_sample
        s2 = tcp_core.last_sample
        self.assertEqual(
            (s1.seq, s1.timestamp_us, s1.x, s1.y, s1.adc),
            (s2.seq, s2.timestamp_us, s2.x, s2.y, s2.adc),
        )
        self.assertGreater(stdin_core.counts["OK"], 0)

    def test_core_counts_match_direct_decoder(self):
        data = fault_stream()
        core = DashboardCore(maxlen=100)
        pump(core, StdinSource(io.BytesIO(data)).read, cap=1024)

        counts = {status: 0 for status in dashboard_core.STATUSES}
        events = dashboard_core.spec_decoder.decode_stream(data)
        for event in events:
            self.assertIn(event.status, counts)
            counts[event.status] += 1

        self.assertEqual(core.counts, counts)
        self.assertEqual(sum(core.counts.values()), len(events))
        self.assertGreater(sum(v for k, v in counts.items() if k != "OK"), 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
