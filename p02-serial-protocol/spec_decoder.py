#!/usr/bin/env python3
"""Independent Python decoder written from SPEC.md only (Phase A)."""

from __future__ import annotations

import argparse
import binascii
import os
import sys
from dataclasses import dataclass
from typing import List, Optional, Tuple

RAW_LEN = 20
BODY_LEN = 18
COBS_BUF_LEN = 21
TYPE_SAMPLE = 0x01

NONE = "NONE"
OK = "OK"
BAD_COBS = "BAD_COBS"
BAD_LENGTH = "BAD_LENGTH"
BAD_TYPE = "BAD_TYPE"
BAD_CRC = "BAD_CRC"
OVERFLOW = "OVERFLOW"

STATUSES = (OK, BAD_COBS, BAD_LENGTH, BAD_TYPE, BAD_CRC, OVERFLOW)

AMBIGUITIES = [
    "Event byte offset is 0-based and identifies the byte that triggered the status: the 0x00 delimiter for frame-validation statuses, or the 22nd non-zero byte for OVERFLOW. SPEC.md does not define an event offset.",
    "A frame may buffer exactly 21 non-zero bytes. The 22nd non-zero byte triggers OVERFLOW and enters RESYNC; the following 0x00 exits RESYNC without producing an event. SPEC.md says '21-byte COBS buffer limit' but not the exact trigger byte.",
    "When a frame fails several acceptance rules, the first failing rule in SPEC.md order is reported: BAD_COBS, then BAD_LENGTH, then BAD_TYPE, then BAD_CRC. SPEC.md lists the rules but not a status precedence.",
    "COBS implicit 0x00 restoration: after a code < 0xFF, a 0x00 is restored only if more encoded bytes remain. A final code < 0xFF restores no trailing 0x00; a 0xFF block never restores one. This follows SPEC.md's 'except at the very end' wording.",
    "An encoded data byte of 0x00 is treated as BAD_COBS in the COBS decoder. In byte-at-a-time operation a 0x00 is always a delimiter, so this only applies if COBS decoding is called directly. SPEC.md says valid encoded bodies contain no 0x00.",
    "Empty frames (0x00 with zero buffered bytes) are ignored and produce no event and no error count, per SPEC.md section 5.",
    "The 0x00 that terminates RESYNC is consumed as a resynchronization delimiter and produces no event; SPEC.md does not say whether it should be counted.",
    "OK event fields are seq, timestamp_us, x, y, and adc. Signed x/y/adc are decoded as little-endian two's complement.",
    "test_vectors.txt contains one kind='cobs' row. It is not a 20-byte sample packet; when fed to the packet decoder it is expected to produce BAD_LENGTH. The kind='sample' rows are the packet vectors checked for OK.",
    "CRC uses binascii.crc_hqx(data, 0xFFFF), which is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no final XOR), as allowed by the task.",
]


@dataclass
class Event:
    offset: int
    status: str
    seq: Optional[int] = None
    timestamp_us: Optional[int] = None
    x: Optional[int] = None
    y: Optional[int] = None
    adc: Optional[int] = None

    def format(self) -> str:
        if self.status == OK:
            return (
                f"{self.offset} {self.status} seq={self.seq} "
                f"timestamp_us={self.timestamp_us} x={self.x} y={self.y} adc={self.adc}"
            )
        return f"{self.offset} {self.status}"


def cobs_decode(encoded: bytes) -> Optional[bytes]:
    """Decode one COBS body (no 0x00 delimiter)."""
    out = bytearray()
    r = 0
    n = len(encoded)
    while r < n:
        code = encoded[r]
        r += 1
        if code == 0:
            return None
        data_len = code - 1
        if data_len > n - r:
            return None
        for _ in range(data_len):
            b = encoded[r]
            r += 1
            if b == 0:
                return None
            out.append(b)
        if code < 0xFF and r < n:
            out.append(0)
    return bytes(out)


class Decoder:
    """Byte-at-a-time receiver state machine from SPEC.md."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.resync = False
        self.offset = 0

    def feed(self, byte: int) -> Optional[Event]:
        offset = self.offset
        self.offset += 1

        if self.resync:
            if byte == 0:
                self.buf.clear()
                self.resync = False
            return None

        if byte != 0:
            if len(self.buf) < COBS_BUF_LEN:
                self.buf.append(byte)
                return None
            self.buf.clear()
            self.resync = True
            return Event(offset, OVERFLOW)

        if len(self.buf) == 0:
            return None

        frame = bytes(self.buf)
        self.buf.clear()

        raw = cobs_decode(frame)
        if raw is None:
            return Event(offset, BAD_COBS)
        if len(raw) != RAW_LEN:
            return Event(offset, BAD_LENGTH)
        if raw[0] != TYPE_SAMPLE:
            return Event(offset, BAD_TYPE)

        expected_crc = binascii.crc_hqx(raw[:BODY_LEN], 0xFFFF)
        actual_crc = raw[18] | (raw[19] << 8)
        if expected_crc != actual_crc:
            return Event(offset, BAD_CRC)

        return Event(
            offset,
            OK,
            seq=raw[1],
            timestamp_us=int.from_bytes(raw[2:6], "little"),
            x=int.from_bytes(raw[6:10], "little", signed=True),
            y=int.from_bytes(raw[10:14], "little", signed=True),
            adc=int.from_bytes(raw[14:18], "little", signed=True),
        )


def decode_stream(data: bytes) -> List[Event]:
    dec = Decoder()
    events: List[Event] = []
    for b in data:
        ev = dec.feed(b)
        if ev is not None:
            events.append(ev)
    return events


def load_vectors(path: str):
    rows = []
    with open(path, "r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = [p.strip() for p in line.split("|")]
            if len(parts) != 6:
                raise ValueError(f"expected 6 columns: {line!r}")
            label, kind, fields, crc, raw, wire = parts
            field_values = [int(t) for t in fields.split()]
            if len(field_values) != 6:
                raise ValueError(f"expected 6 field values: {line!r}")
            rows.append(
                (
                    label,
                    kind,
                    field_values,
                    int(crc, 16),
                    bytes(int(t, 16) for t in raw.split()),
                    bytes(int(t, 16) for t in wire.split()),
                )
            )
    return rows


def verify_vectors(path: str) -> int:
    rows = load_vectors(path)

    print("AMBIGUITIES AND CHOICES:")
    for item in AMBIGUITIES:
        print(f" - {item}")
    print()
    print("VECTOR VERIFICATION:")

    failures = 0
    for label, kind, fields, crc, raw, wire in rows:
        events = decode_stream(wire)
        if kind == "sample":
            expected = (fields[1], fields[2], fields[3], fields[4], fields[5])
            got = None
            if len(events) == 1 and events[0].status == OK:
                ev = events[0]
                got = (ev.seq, ev.timestamp_us, ev.x, ev.y, ev.adc)
            ok = (
                len(events) == 1
                and events[0].status == OK
                and events[0].offset == len(wire) - 1
                and got == expected
            )
            if events:
                ev = events[0]
                detail = (
                    f"status={ev.status} offset={ev.offset} "
                    f"seq={ev.seq} timestamp_us={ev.timestamp_us} "
                    f"x={ev.x} y={ev.y} adc={ev.adc}"
                )
            else:
                detail = "status=NO_EVENT"
            print(f"{label}: {'PASS' if ok else 'FAIL'} {detail}")
            if not ok:
                failures += 1
        else:
            ok = (
                len(events) == 1
                and events[0].status == BAD_LENGTH
                and events[0].offset == len(wire) - 1
            )
            if events:
                detail = f"status={events[0].status} offset={events[0].offset}"
            else:
                detail = "status=NO_EVENT"
            print(
                f"{label}: {'PASS' if ok else 'FAIL'} {detail} "
                f"(COBS-only vector; expected BAD_LENGTH from packet decoder)"
            )
            if not ok:
                failures += 1

    print(f"vector_failures={failures}")
    return 1 if failures else 0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--stream", help="decode a binary stream and print events")
    args = parser.parse_args()

    if args.stream:
        with open(args.stream, "rb") as fh:
            data = fh.read()
        for ev in decode_stream(data):
            print(ev.format())
        return 0

    here = os.path.dirname(os.path.abspath(__file__))
    return verify_vectors(os.path.join(here, "test_vectors.txt"))


if __name__ == "__main__":
    sys.exit(main())
