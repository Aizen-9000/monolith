"""Axis link: one axis host process behind the shared reply parser (SPEC 4.1).

The link starts the host program as a subprocess with pipes, writes complete
ASCII lines ending in LF, and reads stdout in a separate reader thread.  A
worker thread takes requests from a request queue, writes one command, and
waits for its terminal reply with a wall-clock timeout.  The request/response
lock (`_gate`) guarantees that one request and its reply never interleave with
another command or with a keepalive.  A keepalive waits behind an outstanding
request and is sent as soon as the lock is free.

If the host exits, the reader thread records the EOF and the waiting request
fails at once; shutdown never waits for a dead process.
"""

import os
import queue
import subprocess
import sys
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

from .protocol import (
    DesynchronisedError,
    EdgeEvent,
    EdgeLost,
    FatalReport,
    ProtocolError,
    ReplyParser,
    ScanFatalError,
    TERMINAL_TYPES,
)

ROOT = Path(__file__).resolve().parents[1]
HOST_EXE = ROOT / "host" / ("gantry_host.exe" if os.name == "nt" else "gantry_host")


class LinkError(Exception):
    """Base class for axis link transport failures."""


class LinkTimeout(LinkError):
    """No terminal reply arrived within the request timeout."""


class HostExitedError(LinkError):
    """The host closed its output before the pending request was answered."""


class LinkClosedError(LinkError):
    """The link was closed locally."""


def default_host_exe() -> Path:
    env = os.environ.get("HOST_BIN")
    if env:
        return Path(env)
    return HOST_EXE


@dataclass
class _Request:
    text: str
    timeout: float
    done: threading.Event = field(default_factory=threading.Event)
    reply: object = None
    error: Optional[BaseException] = None


def _finish(req: _Request, reply=None, error=None) -> None:
    req.reply = reply
    req.error = error
    req.done.set()


class AxisLink:
    """One axis host subprocess with a serialized request queue."""

    def __init__(self, exe=None, timeout: float = 5.0, cmd=None) -> None:
        if cmd is not None:
            argv = [str(part) for part in cmd]
        else:
            argv = [str(Path(exe) if exe else default_host_exe())]
        self.argv = argv
        self.timeout = float(timeout)
        self._proc = subprocess.Popen(
            argv,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            bufsize=0,
        )
        self._stdout_fd = self._proc.stdout.fileno()
        self._parser = ReplyParser()
        self._parser.edge_observer = self._observe_edge
        self._gate = threading.Lock()
        self._state_lock = threading.Lock()
        self._events: "queue.Queue" = queue.Queue()
        self._requests: "queue.Queue" = queue.Queue()
        self._closed = False
        self.log = []
        self.edges = []
        self.edge_observer = None
        self.fatal_error = None
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._worker = threading.Thread(target=self._work_loop, daemon=True)
        self._reader.start()
        self._worker.start()

    # -- public API --------------------------------------------------------
    def request(self, text: str, timeout: Optional[float] = None):
        """Send one command line and return its terminal reply event."""
        if not text or "\n" in text or "\r" in text:
            raise ValueError("command must be one nonempty line without CR/LF")
        if self._closed:
            raise LinkClosedError("link is closed")
        t = self.timeout if timeout is None else float(timeout)
        req = _Request(text, t)
        with self._gate:
            if self._closed:
                raise LinkClosedError("link is closed")
            self._requests.put(req)
            if not req.done.wait(t + 1.0):
                raise LinkTimeout(f"no reply to {text!r} within {t} s")
        if req.error is not None:
            raise req.error
        return req.reply

    @contextmanager
    def exclusive(self):
        """Hold the request/response lock (test hook: simulate a busy link)."""
        with self._gate:
            yield

    def close(self) -> None:
        with self._state_lock:
            if self._closed:
                return
            self._closed = True
        self._requests.put(None)
        self._events.put(("eof", LinkClosedError("link closed")))
        try:
            self._proc.stdin.close()
        except (OSError, ValueError):
            pass
        self._worker.join(timeout=1.5)
        while True:
            try:
                req = self._requests.get_nowait()
            except queue.Empty:
                break
            if req is not None:
                _finish(req, error=LinkClosedError("link closed"))
        try:
            self._proc.wait(timeout=1.5)
        except subprocess.TimeoutExpired:
            try:
                self._proc.kill()
                self._proc.wait(timeout=1.5)
            except (OSError, subprocess.TimeoutExpired):
                pass
        self._reader.join(timeout=1.5)
        try:
            self._proc.stdout.close()
        except (OSError, ValueError):
            pass

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False

    # -- internals ---------------------------------------------------------
    def _observe_edge(self, event: EdgeEvent) -> None:
        with self._state_lock:
            self.edges.append(event)
        observer = self.edge_observer
        if observer is not None:
            observer(event)

    def _read_loop(self) -> None:
        try:
            while True:
                try:
                    chunk = os.read(self._stdout_fd, 4096)
                except OSError:
                    chunk = b""
                if not chunk:
                    break
                try:
                    events = self._parser.feed(chunk)
                except ProtocolError as exc:
                    self._events.put(("error", exc))
                    return
                for event in events:
                    if isinstance(event, (FatalReport, EdgeLost)):
                        if event.is_fatal and self.fatal_error is None:
                            self.fatal_error = ScanFatalError(
                                f"scan-fatal report received: {event.raw}"
                            )
                        self._events.put(("event", event))
                    elif isinstance(event, TERMINAL_TYPES):
                        self._events.put(("event", event))
        except Exception as exc:  # pragma: no cover - defensive
            self._events.put(("error", LinkError(f"reader failed: {exc}")))
            return
        try:
            self._parser.eof()
        except ProtocolError as exc:
            self._events.put(("error", exc))
        else:
            self._events.put(
                ("eof", HostExitedError("host exited before a reply arrived"))
            )

    def _work_loop(self) -> None:
        while True:
            req = self._requests.get()
            if req is None:
                return
            if self._closed:
                _finish(req, error=LinkClosedError("link is closed"))
                continue
            try:
                self._execute(req)
            except Exception as exc:  # pragma: no cover - defensive
                _finish(req, error=LinkError(f"request failed: {exc}"))

    def _execute(self, req: _Request) -> None:
        with self._state_lock:
            if self._closed:
                _finish(req, error=LinkClosedError("link is closed"))
                return
            if self._parser.desynchronised:
                _finish(
                    req,
                    error=DesynchronisedError(
                        "link is desynchronised; restart the subprocess"
                    ),
                )
                return
            if self._parser.scan_fatal:
                _finish(
                    req,
                    error=ScanFatalError(
                        "link has a scan-fatal report; the scan must abort"
                    ),
                )
                return
            try:
                self._parser.begin_request()
            except ProtocolError as exc:
                _finish(req, error=exc)
                return
            try:
                self._proc.stdin.write((req.text + "\n").encode("ascii"))
                self._proc.stdin.flush()
            except (OSError, ValueError) as exc:
                self._parser.pending = False
                _finish(req, error=HostExitedError(f"host stdin closed: {exc}"))
                return

        deadline = time.monotonic() + req.timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                self._timed_out(req)
                return
            try:
                kind, payload = self._events.get(timeout=remaining)
            except queue.Empty:
                self._timed_out(req)
                return
            if kind == "event":
                event = payload
                if isinstance(event, TERMINAL_TYPES):
                    self.log.append((req.text, event))
                    _finish(req, reply=event)
                    return
                if isinstance(event, (FatalReport, EdgeLost)) and event.is_fatal:
                    self._parser.pending = False
                    _finish(
                        req,
                        error=ScanFatalError(
                            f"scan-fatal report received: {event.raw}"
                        ),
                    )
                    return
                continue
            if kind == "error":
                self._parser.pending = False
                _finish(req, error=payload)
                return
            # kind == "eof"
            self._parser.pending = False
            _finish(req, error=payload)
            return

    def _timed_out(self, req: _Request) -> None:
        self._parser.pending = False
        self._parser.desynchronised = True
        _finish(
            req,
            error=LinkTimeout(
                f"no reply to {req.text!r} within {req.timeout} s "
                "(link is now desynchronised; restart it)"
            ),
        )
