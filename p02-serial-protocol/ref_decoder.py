"""Independent Python reference decoder for SPEC.md.

Uses only the Python standard library and implements CRC-16/CCITT-FALSE,
COBS decoding, little-endian unpacking, and the byte-at-a-time state machine
directly from SPEC.md without sharing any code with the C implementation.
"""

from dataclasses import dataclass
from enum import Enum
import struct
from typing import Optional, Tuple


PKT_TYPE_SAMPLE = 0x01
RAW_BODY_LEN = 18
RAW_PKT_LEN = 20
COBS_LEN = 21


@dataclass(frozen=True)
class Sample:
    type: int
    seq: int
    timestamp_us: int
    x: int
    y: int
    adc: int


class DecodeStatus(Enum):
    NONE = "NONE"
    OK = "OK"
    ERROR = "ERROR"


class _RxState(Enum):
    COLLECTING = 0
    RESYNC = 1


def crc16_ccitt_false(data: bytes) -> int:
    """Compute CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, MSB-first)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def cobs_decode(encoded: bytes) -> bytes:
    """Decode one COBS block (without trailing 0x00 delimiter).

    Raises ValueError if the COBS structure is invalid.
    """
    out = bytearray()
    idx = 0
    n = len(encoded)

    while idx < n:
        code = encoded[idx]
        idx += 1
        if code == 0:
            raise ValueError("unexpected 0x00 inside COBS block")

        data_len = code - 1
        if idx + data_len > n:
            raise ValueError("truncated COBS block")

        chunk = encoded[idx : idx + data_len]
        if 0 in chunk:
            raise ValueError("unexpected 0x00 in COBS payload")
        out.extend(chunk)
        idx += data_len

        if code < 0xFF and idx < n:
            out.append(0)

    return bytes(out)


class SerialDecoder:
    """Byte-at-a-time reference decoder state machine matching SPEC.md."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._state = _RxState.COLLECTING
        self.packet_count = 0
        self.error_count = 0

    def feed(self, byte: int) -> Tuple[DecodeStatus, Optional[Sample]]:
        """Feed one byte (0..255) and return (status, Sample | None)."""
        if not 0 <= byte <= 255:
            raise ValueError(f"byte out of range: {byte}")

        if self._state == _RxState.RESYNC:
            if byte == 0:
                self._buf.clear()
                self._state = _RxState.COLLECTING
            return (DecodeStatus.NONE, None)

        if byte != 0:
            if len(self._buf) < COBS_LEN:
                self._buf.append(byte)
                return (DecodeStatus.NONE, None)
            self._buf.clear()
            self._state = _RxState.RESYNC
            self.error_count += 1
            return (DecodeStatus.ERROR, None)

        # Delimiter 0x00 arrived while COLLECTING.
        if not self._buf:
            return (DecodeStatus.NONE, None)

        frame = bytes(self._buf)
        self._buf.clear()

        try:
            raw = cobs_decode(frame)
        except ValueError:
            self.error_count += 1
            return (DecodeStatus.ERROR, None)

        if len(raw) != RAW_PKT_LEN:
            self.error_count += 1
            return (DecodeStatus.ERROR, None)

        expected_crc = crc16_ccitt_false(raw[:RAW_BODY_LEN])
        pkt_type, seq, ts, x, y, adc, actual_crc = struct.unpack("<BBIiiiH", raw)

        if expected_crc != actual_crc:
            self.error_count += 1
            return (DecodeStatus.ERROR, None)

        self.packet_count += 1
        return (DecodeStatus.OK, Sample(pkt_type, seq, ts, x, y, adc))
