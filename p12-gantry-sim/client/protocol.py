"""Shared line-protocol reply parser (SPEC Section 4.1, fixtures 4.3, C6).

One parser implementation is used by every axis link.  It turns arbitrary
byte chunks from one axis host into classified events:

- terminal replies: OkReply, ErrReply, StatusReply;
- notices: Notice (WARN, NOTE); ignored for reply matching and recorded;
- edge dump lines: EdgeEvent and EdgeLost (EDGE LOST <n>);
- scan-fatal reports: FatalReport (FATAL ...) and EdgeLost with n > 0.

Malformed lines, overlong lines, truncated lines at EOF, and terminal replies
with no pending request raise a ProtocolError subclass.  A malformed or
truncated line sets `desynchronised`; the caller must discard pending work and
restart the subprocess.  The parser never parses a partial line: bytes are
buffered until LF.
"""

import re
from dataclasses import dataclass
from typing import Callable, List, Optional

MAX_LINE_BYTES = 4096
STATUS_STATES = ("IDLE", "ACCEL", "CRUISE", "DECEL", "HOMING", "FAULT")
STATUS_FIELDS = (
    "state", "pos", "steps", "last_interval_us", "late", "late_max", "faults",
)
INT32_MIN = -(2 ** 31)
INT32_MAX = 2 ** 31 - 1
UINT32_MAX = 2 ** 32 - 1
UINT64_MAX = 2 ** 64 - 1

_ERR_RE = re.compile(r"ERR ([A-Z][A-Z0-9_]*)(?: ([!-~](?:[ -~]*[!-~])?))?")
_EDGE_RE = re.compile(r"EDGE ([0-9]+) ([0-9]+) (STEP|DIR) ([01]) (\S+)")
_EDGE_LOST_RE = re.compile(r"EDGE LOST ([0-9]+)")
_FATAL_OVERFLOW_RE = re.compile(r"FATAL EDGES_OVERFLOW ([0-9]+)")
_UNSIGNED_RE = re.compile(r"[0-9]+")
_SIGNED_RE = re.compile(r"-?[0-9]+")
_FAULTS_RE = re.compile(r"0x[0-9a-f]{2}")


class ProtocolError(Exception):
    """Base class for protocol failures on an axis link."""


class MalformedReplyError(ProtocolError):
    """A complete line violates the reply grammar or line rules."""


class TruncatedLineError(ProtocolError):
    """EOF arrived with a nonempty partial line in the buffer."""


class UnsolicitedReplyError(ProtocolError):
    """A terminal reply arrived with no pending request."""


class DesynchronisedError(ProtocolError):
    """The link is desynchronised and must be restarted."""


class ScanFatalError(ProtocolError):
    """A scan-fatal report (FATAL or EDGE LOST n>0) was received."""


@dataclass(frozen=True)
class OkReply:
    payload: str
    raw: str


@dataclass(frozen=True)
class ErrReply:
    code: str
    detail: Optional[str]
    raw: str


@dataclass(frozen=True)
class StatusReply:
    state: str
    pos: Optional[int]
    pos_text: str
    steps: int
    last_interval_us: int
    late: int
    late_max: int
    faults: int
    raw: str

    @property
    def valid_position(self) -> bool:
        return self.pos is not None


TERMINAL_TYPES = (OkReply, ErrReply, StatusReply)


@dataclass(frozen=True)
class Notice:
    kind: str
    text: str
    raw: str


@dataclass(frozen=True)
class EdgeEvent:
    seq: int
    time_us: int
    signal: str
    level: int
    direction: int
    raw: str


@dataclass(frozen=True)
class EdgeLost:
    count: int
    raw: str

    @property
    def is_fatal(self) -> bool:
        return self.count > 0


@dataclass(frozen=True)
class FatalReport:
    kind: str
    count: Optional[int]
    raw: str
    is_fatal: bool = True


def _uint(text: str, maximum: int, name: str, raw: str) -> int:
    if _UNSIGNED_RE.fullmatch(text) is None:
        raise MalformedReplyError(f"bad {name} value {text!r} in {raw!r}")
    value = int(text)
    if value > maximum:
        raise MalformedReplyError(f"{name} out of range in {raw!r}")
    return value


def _build_status(values, raw: str) -> StatusReply:
    state = values["state"]
    if state not in STATUS_STATES:
        raise MalformedReplyError(f"bad STATUS state {state!r} in {raw!r}")
    pos_text = values["pos"]
    if pos_text == "INVALID":
        pos = None
    else:
        if _SIGNED_RE.fullmatch(pos_text) is None:
            raise MalformedReplyError(f"bad STATUS pos {pos_text!r} in {raw!r}")
        pos = int(pos_text)
        if pos < INT32_MIN or pos > INT32_MAX:
            raise MalformedReplyError(f"STATUS pos out of int32 range in {raw!r}")
    steps = _uint(values["steps"], UINT64_MAX, "steps", raw)
    last_interval_us = _uint(
        values["last_interval_us"], UINT32_MAX, "last_interval_us", raw
    )
    late = _uint(values["late"], UINT32_MAX, "late", raw)
    late_max = _uint(values["late_max"], UINT32_MAX, "late_max", raw)
    faults_text = values["faults"]
    if _FAULTS_RE.fullmatch(faults_text) is None:
        raise MalformedReplyError(
            f"bad STATUS faults mask {faults_text!r} in {raw!r}"
        )
    faults = int(faults_text[2:], 16)
    return StatusReply(
        state=state,
        pos=pos,
        pos_text=pos_text,
        steps=steps,
        last_interval_us=last_interval_us,
        late=late,
        late_max=late_max,
        faults=faults,
        raw=raw,
    )


class ReplyParser:
    """Bytes in, classified line events out; never parses a partial line."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.pending = False
        self.desynchronised = False
        self.scan_fatal = False
        self.notices: List[Notice] = []
        self.edges: List[EdgeEvent] = []
        self.edge_lost: List[EdgeLost] = []
        self.fatal_reports: List[FatalReport] = []
        self.edge_observer: Optional[Callable[[EdgeEvent], None]] = None

    # -- request state -----------------------------------------------------
    def begin_request(self) -> None:
        if self.desynchronised:
            raise DesynchronisedError(
                "link is desynchronised; restart the subprocess"
            )
        if self.pending:
            raise ProtocolError("a request is already pending")
        self.pending = True

    # -- byte stream -------------------------------------------------------
    def has_buffered(self) -> bool:
        """True when a partial line is still in the parser buffer."""
        return bool(self._buf)

    def feed(self, data: bytes) -> list:
        """Consume a byte chunk and return the events it completes, in order."""
        if self.desynchronised:
            raise DesynchronisedError(
                "link is desynchronised; restart the subprocess"
            )
        if not isinstance(data, (bytes, bytearray)):
            raise TypeError("feed expects bytes")
        self._buf.extend(data)
        events = []
        while True:
            idx = self._buf.find(b"\n")
            if idx < 0:
                if len(self._buf) > MAX_LINE_BYTES + 1:
                    self.desynchronised = True
                    self.pending = False
                    raise MalformedReplyError(
                        f"overlong line: more than {MAX_LINE_BYTES} bytes "
                        "without LF"
                    )
                break
            raw_bytes = bytes(self._buf[:idx])
            del self._buf[: idx + 1]
            try:
                event = self._process_line(raw_bytes)
            except ProtocolError:
                self.desynchronised = True
                self.pending = False
                raise
            events.append(event)
        return events

    def eof(self) -> list:
        """Signal end of stream.  A nonempty partial line is a truncation."""
        if self.desynchronised:
            raise DesynchronisedError(
                "link is desynchronised; restart the subprocess"
            )
        if self._buf:
            self.desynchronised = True
            self.pending = False
            raise TruncatedLineError(
                f"truncated line at EOF: {bytes(self._buf)!r}"
            )
        return []

    # -- line classification -----------------------------------------------
    def _process_line(self, raw_bytes: bytes):
        if raw_bytes.endswith(b"\r"):
            content_bytes = raw_bytes[:-1]
        else:
            content_bytes = raw_bytes
        if len(content_bytes) > MAX_LINE_BYTES:
            raise MalformedReplyError(
                f"overlong line ({len(content_bytes)} bytes, "
                f"limit {MAX_LINE_BYTES})"
            )
        for byte in content_bytes:
            if byte < 0x20 or byte > 0x7E:
                raise MalformedReplyError(
                    f"non-printable byte 0x{byte:02x} in line {bytes(raw_bytes)!r}"
                )
        if not content_bytes:
            raise MalformedReplyError("empty line")
        text = content_bytes.decode("ascii")
        keyword, sep, rest = text.partition(" ")

        if keyword in ("WARN", "NOTE"):
            notice = Notice(keyword, rest if sep else "", text)
            self.notices.append(notice)
            return notice
        if keyword == "FATAL":
            count = None
            m = _FATAL_OVERFLOW_RE.fullmatch(text)
            if m is not None:
                count = int(m.group(1))
            report = FatalReport("FATAL", count, text)
            self.fatal_reports.append(report)
            self.scan_fatal = True
            return report
        if keyword == "EDGE":
            return self._process_edge(text)
        if keyword in ("OK", "ERR", "STATUS"):
            event = self._parse_terminal(keyword, sep, rest, text)
            if not self.pending:
                raise UnsolicitedReplyError(
                    f"terminal reply with no pending request: {text!r}"
                )
            self.pending = False
            return event
        raise MalformedReplyError(f"unexpected line {text!r}")

    def _process_edge(self, text: str):
        if text.startswith("EDGE LOST"):
            m = _EDGE_LOST_RE.fullmatch(text)
            if m is None:
                raise MalformedReplyError(f"malformed EDGE LOST line: {text!r}")
            count = int(m.group(1))
            if count > UINT64_MAX:
                raise MalformedReplyError(f"EDGE LOST count out of range: {text!r}")
            event = EdgeLost(count, text)
            self.edge_lost.append(event)
            if event.is_fatal:
                self.scan_fatal = True
            return event
        m = _EDGE_RE.fullmatch(text)
        if m is None:
            raise MalformedReplyError(f"malformed EDGE line: {text!r}")
        seq = int(m.group(1))
        time_us = int(m.group(2))
        signal = m.group(3)
        level = int(m.group(4))
        direction_text = m.group(5)
        if seq > UINT64_MAX or time_us > UINT64_MAX:
            raise MalformedReplyError(f"EDGE number out of range: {text!r}")
        if direction_text not in ("+1", "-1", "1", "0"):
            raise MalformedReplyError(f"bad EDGE direction: {text!r}")
        direction = int(direction_text)
        if direction != 0 and not (signal == "STEP" and level == 1):
            raise MalformedReplyError(
                f"EDGE direction set on non-rising step: {text!r}"
            )
        event = EdgeEvent(seq, time_us, signal, level, direction, text)
        self.edges.append(event)
        if self.edge_observer is not None:
            self.edge_observer(event)
        return event

    def _parse_terminal(self, keyword: str, sep: str, rest: str, text: str):
        if keyword == "OK":
            if not sep:
                return OkReply("", text)
            if rest.strip() == "":
                raise MalformedReplyError(
                    f"OK reply with whitespace-only payload: {text!r}"
                )
            return OkReply(rest, text)
        if keyword == "ERR":
            if not sep:
                raise MalformedReplyError(f"ERR reply without code: {text!r}")
            m = _ERR_RE.fullmatch(text)
            if m is None:
                raise MalformedReplyError(f"malformed ERR reply: {text!r}")
            return ErrReply(m.group(1), m.group(2), text)
        if keyword == "STATUS":
            return self._parse_status(text)
        raise MalformedReplyError(f"unexpected line {text!r}")

    def _parse_status(self, text: str) -> StatusReply:
        parts = text.split(" ")
        if parts[0] != "STATUS":
            raise MalformedReplyError(f"malformed STATUS reply: {text!r}")
        seen = []
        values = {}
        for item in parts[1:]:
            if "=" not in item:
                raise MalformedReplyError(
                    f"malformed STATUS field {item!r} in {text!r}"
                )
            key, value = item.split("=", 1)
            if key in values:
                raise MalformedReplyError(
                    f"duplicated STATUS field {key!r} in {text!r}"
                )
            seen.append(key)
            values[key] = value
        if tuple(seen) != STATUS_FIELDS:
            raise MalformedReplyError(f"STATUS fields wrong or missing: {text!r}")
        return _build_status(values, text)
