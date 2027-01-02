"""Axis link: one axis host process behind the shared reply parser (SPEC 4.1).

The link starts the host program as a subprocess with pipes, writes complete
ASCII lines ending in LF, and reads stdout in a separate reader thread.  A
worker thread takes requests from a request queue, writes one command, and
waits for its terminal reply with a wall-clock timeout.  The request/response
lock (`_gate`) guarantees that one request and its reply never interleave with
another command or with a keepalive.  A keepalive waits behind an outstanding
request and is sent as soon as the lock is free.

The worker waits a short bounded time (TRAILING_FATAL_WAIT) after a terminal
reply for a trailing FATAL or EDGE LOST n>0 line from the same command.  If one
arrives, that request fails with ScanFatalError.  The link records the fatal
error in `fatal_error`, which is readable by the scan loop, and
`check_scan_fatal()` raises it on demand.

Before a new command is written, the worker asks the reader to sweep all output
that is already available while no request is pending.  Idle terminal lines are
rejected there, so they can never be accepted as the next request's reply.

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

# A trailing FATAL/EDGE LOST line is printed immediately after the terminal
# reply (host/host_main.c).  A local pipe delivers it in the same read or the
# next read; 10 ms is far above that latency and small against a request
# timeout.
TRAILING_FATAL_WAIT = 0.01

# Bound on waiting for the reader to sweep pre-request idle output.  The normal
# case (no data pending) returns at once.
IDLE_DRAIN_TIMEOUT = 0.2

_WIN_KERNEL32 = None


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

    def __init__(self, exe=None, timeout: float = 5.0, cmd=None,
                 trailing_wait: Optional[float] = None) -> None:
        if cmd is not None:
            argv = [str(part) for part in cmd]
        else:
            argv = [str(Path(exe) if exe else default_host_exe())]
        self.argv = argv
        self.timeout = float(timeout)
        self.trailing_wait = (
            TRAILING_FATAL_WAIT if trailing_wait is None else float(trailing_wait)
        )
        self._proc = subprocess.Popen(
            argv,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            bufsize=0,
        )
        self._stdout_fd = self._proc.stdout.fileno()
        self._parser = ReplyParser()
        self._parser.edge_observer = self._observe_edge
        self._parser_lock = threading.Lock()
        self._unparsed = 0
        self._gate = threading.Lock()
        self._state_lock = threading.Lock()
        self._events: "queue.Queue" = queue.Queue()
        self._requests: "queue.Queue" = queue.Queue()
        self._wake = threading.Event()
        self._reader_cond = threading.Condition()
        self._sweep_requested = 0
        self._sweep_completed = 0
        self._reader_done = False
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
    def check_scan_fatal(self) -> None:
        """Raise ScanFatalError if this link has seen a scan-fatal report.

        The scan loop calls this between requests and before using scan data.
        It returns None when the link has no scan-fatal report.
        """
        with self._state_lock:
            fatal = self.fatal_error
        if fatal is not None:
            raise fatal
        if self._parser.scan_fatal:
            raise ScanFatalError(
                "link has a scan-fatal report; the scan must abort"
            )

    def request(self, text: str, timeout: Optional[float] = None):
        """Send one command line and return its terminal reply event."""
        if not text or "\n" in text or "\r" in text:
            raise ValueError("command must be one nonempty line without CR/LF")
        if self._closed:
            raise LinkClosedError("link is closed")
        t = self.timeout if timeout is None else float(timeout)
        req = _Request(text, t)
        if not self._gate.acquire(timeout=t):
            self._timed_out(req)
            raise LinkTimeout(
                f"no request lock for {text!r} within {t} s "
                "(link is now desynchronised; restart it)"
            )
        try:
            if self._closed:
                raise LinkClosedError("link is closed")
            if self._parser.desynchronised:
                raise DesynchronisedError(
                    "link is desynchronised; restart the subprocess"
                )
            self._requests.put(req)
            if not req.done.wait(t + 1.0):
                self._timed_out(req)
                raise LinkTimeout(
                    f"no reply to {text!r} within {t} s "
                    "(link is now desynchronised; restart it)"
                )
        finally:
            self._gate.release()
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
        self._wake.set()
        # A worker blocked in a write to a host that stopped reading cannot
        # finish on its own; kill the host if the worker does not stop soon.
        self._worker.join(timeout=0.3)
        if self._worker.is_alive():
            try:
                self._proc.kill()
            except OSError:
                pass
        try:
            self._proc.stdin.close()
        except (OSError, ValueError):
            pass
        self._worker.join(timeout=1.0)
        while True:
            try:
                req = self._requests.get_nowait()
            except queue.Empty:
                break
            if req is not None:
                _finish(req, error=LinkClosedError("link closed"))
        try:
            self._proc.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            try:
                self._proc.kill()
                self._proc.wait(timeout=1.0)
            except (OSError, subprocess.TimeoutExpired):
                pass
        self._reader.join(timeout=1.0)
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

    def _peek_stdout(self):
        """Return (ok, available_bytes); ok False on closed/broken pipe.

        Only the reader thread calls this, so no read is pending on the pipe
        handle while PeekNamedPipe runs.
        """
        if os.name == "nt":
            global _WIN_KERNEL32
            import ctypes
            import msvcrt
            from ctypes import wintypes
            if _WIN_KERNEL32 is None:
                kernel32 = ctypes.windll.kernel32
                kernel32.PeekNamedPipe.argtypes = [
                    wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD,
                    ctypes.c_void_p, ctypes.POINTER(wintypes.DWORD),
                    ctypes.c_void_p,
                ]
                kernel32.PeekNamedPipe.restype = wintypes.BOOL
                _WIN_KERNEL32 = kernel32
            handle = msvcrt.get_osfhandle(self._stdout_fd)
            avail = wintypes.DWORD(0)
            ok = _WIN_KERNEL32.PeekNamedPipe(
                wintypes.HANDLE(handle), None, 0, None,
                ctypes.byref(avail), None,
            )
            return bool(ok), int(avail.value)
        import select
        ready, _, _ = select.select([self._stdout_fd], [], [], 0)
        return True, (4096 if ready else 0)

    def _dispatch_events(self, events) -> None:
        for event in events:
            if isinstance(event, (FatalReport, EdgeLost)):
                if event.is_fatal:
                    with self._state_lock:
                        if self.fatal_error is None:
                            self.fatal_error = ScanFatalError(
                                f"scan-fatal report received: {event.raw}"
                            )
                self._events.put(("event", event))
            elif isinstance(event, TERMINAL_TYPES):
                self._events.put(("event", event))

    def _signal_eof(self) -> None:
        try:
            with self._parser_lock:
                self._parser.eof()
        except ProtocolError as exc:
            self._events.put(("error", exc))
        else:
            self._events.put(
                ("eof", HostExitedError("host exited before a reply arrived"))
            )

    def _drain_idle(self) -> None:
        """Have the reader sweep already-available output while idle.

        Called by the worker before it sets the pending flag and writes a
        command.  Any terminal line already in the pipe is processed with no
        request pending and is rejected as unsolicited; it is never accepted
        as the next request's reply.
        """
        with self._reader_cond:
            self._sweep_requested += 1
            target = self._sweep_requested
        self._wake.set()
        deadline = time.monotonic() + IDLE_DRAIN_TIMEOUT
        with self._reader_cond:
            while self._sweep_completed < target and not self._reader_done:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return
                self._reader_cond.wait(timeout=remaining)

    def _read_loop(self) -> None:
        try:
            while True:
                self._wake.clear()
                while True:
                    ok, avail = self._peek_stdout()
                    if not ok:
                        self._signal_eof()
                        return
                    if avail <= 0:
                        break
                    try:
                        chunk = os.read(self._stdout_fd, min(avail, 4096))
                    except OSError:
                        chunk = b""
                    if not chunk:
                        self._signal_eof()
                        return
                    self._unparsed += 1
                    try:
                        with self._parser_lock:
                            events = self._parser.feed(chunk)
                    except ProtocolError as exc:
                        self._events.put(("error", exc))
                        return
                    finally:
                        self._unparsed -= 1
                    self._dispatch_events(events)
                with self._reader_cond:
                    self._sweep_completed = self._sweep_requested
                    self._reader_cond.notify_all()
                self._wake.wait(0.005)
        except Exception as exc:  # pragma: no cover - defensive
            self._events.put(("error", LinkError(f"reader failed: {exc}")))
        finally:
            with self._reader_cond:
                self._reader_done = True
                self._reader_cond.notify_all()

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
        self._drain_idle()
        with self._parser_lock:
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
        self._wake.set()

        deadline = time.monotonic() + req.timeout
        terminal = None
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
                    terminal = event
                    break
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
        self._complete_terminal(req, terminal)

    def _trailing_fatal(self, req: _Request) -> Optional[BaseException]:
        """Wait a short bounded time for a trailing FATAL/EDGE LOST line."""
        deadline = time.monotonic() + self.trailing_wait
        while True:
            try:
                kind, payload = self._events.get_nowait()
            except queue.Empty:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                try:
                    kind, payload = self._events.get(timeout=remaining)
                except queue.Empty:
                    return None
            if kind == "event":
                event = payload
                if isinstance(event, (FatalReport, EdgeLost)) and event.is_fatal:
                    return ScanFatalError(
                        f"scan-fatal report received: {event.raw}"
                    )
                continue
            if kind == "error":
                return payload
            # Host exited after its terminal reply: keep the reply.
            return None

    def _complete_terminal(self, req: _Request, terminal) -> None:
        failure = self._trailing_fatal(req)
        if failure is not None:
            self._parser.pending = False
            _finish(req, error=failure)
            return
        _finish(req, reply=terminal)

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
