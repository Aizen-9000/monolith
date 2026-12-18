#!/usr/bin/env python3
"""Generate a deterministic mixed binary stream for Phase B cross-checking."""

import binascii
import random
import sys

SEED = 0xC0B5
RAW_LEN = 20
TYPE_SAMPLE = 0x01


def cobs_encode(data: bytes) -> bytes:
    out = bytearray()
    out.append(0)
    code_idx = 0
    code = 1
    for b in data:
        if b == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1
    out[code_idx] = code
    return bytes(out)


def make_raw_sample(rng: random.Random, seq: int) -> bytearray:
    raw = bytearray(RAW_LEN)
    raw[0] = TYPE_SAMPLE
    raw[1] = seq & 0xFF
    raw[2:6] = rng.getrandbits(32).to_bytes(4, "little")
    raw[6:10] = rng.randint(-2**31, 2**31 - 1).to_bytes(4, "little", signed=True)
    raw[10:14] = rng.randint(-2**31, 2**31 - 1).to_bytes(4, "little", signed=True)
    raw[14:18] = rng.randint(-2**31, 2**31 - 1).to_bytes(4, "little", signed=True)
    crc = binascii.crc_hqx(bytes(raw[:18]), 0xFFFF)
    raw[18:20] = crc.to_bytes(2, "little")
    return raw


def make_frame(rng: random.Random, seq: int):
    raw = make_raw_sample(rng, seq)
    body = cobs_encode(bytes(raw))
    assert len(body) == 21, len(body)
    return body + b"\x00"


class Builder:
    def __init__(self) -> None:
        self.rng = random.Random(SEED)
        self.parts = []
        self.counts = {}
        self.total = 0
        self.seq = 0

    def add(self, name: str, data: bytes) -> None:
        self.parts.append(data)
        self.counts[name] = self.counts.get(name, 0) + 1
        self.total += len(data)

    def next_frame(self) -> bytes:
        frame = make_frame(self.rng, self.seq)
        self.seq = (self.seq + 1) & 0xFF
        return frame


def main() -> int:
    b = Builder()
    rng = b.rng

    # 1. Stream starts mid-frame, then good frames.
    first = b.next_frame()
    b.add("mid_frame_start", first[10:])
    for _ in range(3):
        b.add("valid", b.next_frame())

    # 2. Partial frame, then silence (0x00 bytes), then good frames.
    partial = b.next_frame()
    b.add("partial_frame", partial[:12])
    b.add("silence_zeros", b"\x00" * 7)
    for _ in range(2):
        b.add("valid", b.next_frame())

    # 3. Dropped delimiter: two frames concatenated without the first 0x00.
    b.add("dropped_delimiter", b.next_frame()[:-1] + b.next_frame())
    for _ in range(2):
        b.add("valid", b.next_frame())

    # 4. A non-zero body byte corrupted to 0x00 (injected delimiter).
    f = bytearray(b.next_frame())
    idx = rng.randrange(0, 21)
    f[idx] = 0x00
    b.add("corrupted_to_zero", bytes(f))
    for _ in range(2):
        b.add("valid", b.next_frame())

    # 5. Frames with 1, 2, and 3 random corrupted bytes.
    for ncorr in (1, 2, 3):
        for _ in range(5):
            f = bytearray(b.next_frame())
            for _ in range(ncorr):
                pos = rng.randrange(len(f))
                f[pos] ^= 1 << rng.randrange(8)
            b.add(f"corrupt_{ncorr}", bytes(f))

    # 6. Frames with 1, 2, and 3 dropped bytes.
    for ndrop in (1, 2, 3):
        for _ in range(5):
            f = bytearray(b.next_frame())
            for _ in range(ndrop):
                del f[rng.randrange(len(f))]
            b.add(f"dropped_{ndrop}", bytes(f))

    # 7. Random garbage.
    for _ in range(20):
        ln = rng.randrange(1, 50)
        b.add("garbage", bytes(rng.randrange(256) for _ in range(ln)))

    # 8. Empty frames and consecutive 0x00 bytes.
    for _ in range(20):
        ln = rng.randrange(1, 11)
        b.add("zero_run", b"\x00" * ln)

    # 9. Runs of 25..300 non-zero bytes with no delimiter.
    for ln in (25, 26, 30, 50, 100, 200, 254, 255, 256, 300):
        b.add("nonzero_run", bytes(rng.randrange(1, 256) for _ in range(ln)))
        b.add("zero_run", b"\x00")
        for _ in range(2):
            b.add("valid", b.next_frame())

    # 10. Valid COBS bodies that decode to wrong raw lengths (19, 21, 0 bytes).
    for raw_len, name in ((19, "wrong_len_19"), (21, "wrong_len_21"), (0, "wrong_len_0")):
        for _ in range(200):
            raw = bytes(rng.randrange(256) for _ in range(raw_len))
            b.add(name, cobs_encode(raw) + b"\x00")

    # 11. Wrong type byte with a valid CRC (100 each of 0x00, 0x02, 0xFF).
    wrong_types = (0x00, 0x02, 0xFF)
    for i in range(300):
        raw = make_raw_sample(rng, b.seq)
        b.seq = (b.seq + 1) & 0xFF
        raw[0] = wrong_types[i % 3]
        crc = binascii.crc_hqx(bytes(raw[:18]), 0xFFFF)
        raw[18:20] = crc.to_bytes(2, "little")
        body = cobs_encode(bytes(raw))
        assert len(body) == 21, len(body)
        b.add("wrong_type_crc_ok", body + b"\x00")

    # 12. Fill to at least 200,000 bytes with a mix.
    while b.total < 200000:
        r = rng.random()
        if r < 0.70:
            b.add("valid", b.next_frame())
        elif r < 0.85:
            f = bytearray(b.next_frame())
            for _ in range(rng.randrange(1, 4)):
                f[rng.randrange(len(f))] ^= 1 << rng.randrange(8)
            b.add("corrupt_fill", bytes(f))
        elif r < 0.95:
            ln = rng.randrange(1, 40)
            b.add("garbage_fill", bytes(rng.randrange(256) for _ in range(ln)))
        else:
            b.add("zero_fill", b"\x00" * rng.randrange(1, 8))

    # End with a few good frames.
    for _ in range(3):
        b.add("valid", b.next_frame())

    data = b"".join(b.parts)
    with open("stream.bin", "wb") as fh:
        fh.write(data)

    print(f"seed={SEED}")
    print(f"total_bytes={len(data)}")
    for name in sorted(b.counts):
        print(f"{name}={b.counts[name]}")
    print(f"rolling_seq_final={b.seq}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
