#!/usr/bin/env python3
"""Stage 3 dashboard core: byte sources and decoder statistics (no GUI).

The decoder is imported unchanged from
../p02-serial-protocol/spec_decoder.py. All testing uses simulated data.
"""

from __future__ import annotations

import importlib.util
import os
import select
import socket
import sys
import time
from collections import deque


def _load_spec_decoder():
    here = os.path.dirname(os.path.abspath(__file__))
    path = os.path.normpath(
        os.path.join(here, "..", "p02-serial-protocol", "spec_decoder.py")
    )
    spec = importlib.util.spec_from_file_location("p02_spec_decoder", path)
    if spec is None or spec.loader is None:
        raise ImportError(f"cannot load decoder from {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


spec_decoder = _load_spec_decoder()
Decoder = spec_decoder.Decoder
OK = spec_decoder.OK
STATUSES = spec_decoder.STATUSES


class StdinSource:
    """Read bytes from a binary stream (default: sys.stdin.buffer).

    read(cap) returns up to cap bytes, or None at end of stream / error.
    """

    def __init__(self, stream=None):
        self.stream = sys.stdin.buffer if stream is None else stream

    def read(self, cap):
        if cap <= 0:
            return b""
        read1 = getattr(self.stream, "read1", None)
        try:
            data = read1(cap) if read1 is not None else self.stream.read(cap)
        except BlockingIOError:
            return b""
        except (OSError, ValueError):
            return None
        if not data:
            return None
        return data


class TcpSource:
    """Read bytes from a localhost TCP socket without blocking forever.

    read(cap) returns up to cap bytes, b"" when no data is ready now, or
    None at end of stream / error.
    """

    def __init__(self, port, host="127.0.0.1", connect_timeout=5.0):
        self.host = host
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            self.sock.settimeout(connect_timeout)
            self.sock.connect((host, port))
            self.sock.setblocking(False)
        except OSError:
            self.sock.close()
            self.sock = None
            raise

    def read(self, cap):
        if self.sock is None:
            return None
        if cap <= 0:
            return b""
        try:
            ready, _, _ = select.select([self.sock], [], [], 0.0)
            if not ready:
                return b""
            data = self.sock.recv(cap)
        except (BlockingIOError, InterruptedError):
            return b""
        except (OSError, ValueError):
            return None
        if not data:
            return None
        return data

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None


class DashboardCore:
    """Decoder wrapper that keeps counters, gaps, time axis, and buffers."""

    def __init__(self, maxlen=10000, window_s=1.0, clock=None):
        if maxlen <= 0:
            raise ValueError("maxlen must be > 0")
        if window_s <= 0:
            raise ValueError("window_s must be > 0")
        self.maxlen = maxlen
        self.window_s = window_s
        self.clock = time.monotonic if clock is None else clock
        self.decoder = Decoder()
        self.counts = {status: 0 for status in STATUSES}
        self.seq_gaps = 0
        self.time_us = 0
        self.last_sample = None
        self._prev_seq = None
        self._prev_ts = None
        self._accept_clock = deque()
        self.time_buf = deque(maxlen=maxlen)
        self.x_buf = deque(maxlen=maxlen)
        self.y_buf = deque(maxlen=maxlen)
        self.adc_buf = deque(maxlen=maxlen)

    def feed_byte(self, byte):
        event = self.decoder.feed(byte)
        if event is None:
            return None
        if event.status not in self.counts:
            self.counts[event.status] = 0
        self.counts[event.status] += 1
        if event.status == OK:
            if self._prev_seq is not None:
                self.seq_gaps += (event.seq - self._prev_seq - 1) & 0xFF
            self._prev_seq = event.seq
            if self._prev_ts is None:
                self.time_us = 0
            else:
                self.time_us += (event.timestamp_us - self._prev_ts) & 0xFFFFFFFF
            self._prev_ts = event.timestamp_us
            self.time_buf.append(self.time_us / 1e6)
            self.x_buf.append(event.x)
            self.y_buf.append(event.y)
            self.adc_buf.append(event.adc)
            self.last_sample = event
            self._accept_clock.append(self.clock())
        return event

    def feed_bytes(self, data):
        for byte in data:
            self.feed_byte(byte)

    def pps(self):
        now = self.clock()
        cutoff = now - self.window_s
        while self._accept_clock and self._accept_clock[0] <= cutoff:
            self._accept_clock.popleft()
        return len(self._accept_clock) / self.window_s

    def reset(self):
        self.__init__(maxlen=self.maxlen, window_s=self.window_s,
                      clock=self.clock)


def pump(core, read_fn, cap=4096, idle_sleep=0.0):
    """Feed bytes from read_fn into core until read_fn returns None."""
    while True:
        chunk = read_fn(cap)
        if chunk is None:
            break
        if not chunk:
            if idle_sleep > 0:
                time.sleep(idle_sleep)
            continue
        core.feed_bytes(chunk)
