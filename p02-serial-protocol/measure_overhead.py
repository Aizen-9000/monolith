"""Measure wire overhead of the 20-byte binary protocol against text formats."""

import binascii
import random
import struct
from statistics import mean

from cobs import cobs as cobs_codec

N = 10000
LINK_BAUD = 115200
BITS_PER_BYTE = 10
LINK_BYTES_PER_SECOND = LINK_BAUD / BITS_PER_BYTE  # 11520.0


def make_samples(n: int = N):
    rng = random.Random(0xC0FFEE42)
    samples = []
    for i in range(n):
        samples.append(
            {
                "ts": i * 1000,
                "x": rng.randint(-100000, 100000),
                "y": rng.randint(-100000, 100000),
                "adc": rng.randint(-8388608, 8388607),
            }
        )
    return samples


def binary_frame(s: dict, seq: int) -> bytes:
    body = struct.pack("<BBIiii", 1, seq & 0xFF, s["ts"], s["x"], s["y"], s["adc"])
    crc = binascii.crc_hqx(body, 0xFFFF)
    raw = body + struct.pack("<H", crc)
    return cobs_codec.encode(raw) + b"\x00"


def fmt_csv(s: dict) -> bytes:
    # CSV text exactly as specified: decimal fields, comma separated, newline.
    return f"{s['ts']},{s['x']},{s['y']},{s['adc']}\n".encode("ascii")


def fmt_compact_no_spaces(s: dict) -> bytes:
    # Compact text with no spaces at all (no trailing newline).
    return f"{s['ts']},{s['x']},{s['y']},{s['adc']}".encode("ascii")


def fmt_hex_fields(s: dict) -> bytes:
    # Same fields, but each field written in hexadecimal.
    return f"{s['ts']:x},{s['x']:x},{s['y']:x},{s['adc']:x}\n".encode("ascii")


def stats(lengths):
    return min(lengths), mean(lengths), max(lengths)


def main() -> None:
    samples = make_samples(N)

    binary_lengths = [len(binary_frame(s, i)) for i, s in enumerate(samples)]
    b_min, b_mean, b_max = stats(binary_lengths)
    assert b_min == b_max == 22, (b_min, b_mean, b_max)

    csv_lengths = [len(fmt_csv(s)) for s in samples]
    compact_lengths = [len(fmt_compact_no_spaces(s)) for s in samples]
    hex_lengths = [len(fmt_hex_fields(s)) for s in samples]

    csv_min, csv_mean, csv_max = stats(csv_lengths)
    compact_min, compact_mean, compact_max = stats(compact_lengths)
    hex_min, hex_mean, hex_max = stats(hex_lengths)

    def pct_saved(text_mean):
        return (text_mean - b_mean) / text_mean * 100.0

    print(f"N = {N} samples")
    print(f"binary wire bytes/sample: min={b_min}, mean={b_mean:.6f}, max={b_max}")
    print()
    print("Text format: CSV text \"timestamp_us,x,y,adc\\n\" (decimal)")
    print(f"  bytes/sample: min={csv_min}, mean={csv_mean:.6f}, max={csv_max}")
    print(f"  percentage saved by binary: {pct_saved(csv_mean):.6f}%")
    print()
    print("Text format: compact text with no spaces (decimal, no newline)")
    print(f"  bytes/sample: min={compact_min}, mean={compact_mean:.6f}, max={compact_max}")
    print(f"  percentage saved by binary: {pct_saved(compact_mean):.6f}%")
    print()
    print("Text format: hex fields (hexadecimal, with newline)")
    print(f"  bytes/sample: min={hex_min}, mean={hex_mean:.6f}, max={hex_max}")
    print(f"  percentage saved by binary: {pct_saved(hex_mean):.6f}%")
    print()

    print("Maximum sustainable sample rate on 115200 baud 8N1 link:")
    print(f"  link bytes/second = {LINK_BAUD} baud / {BITS_PER_BYTE} bits/byte = {LINK_BYTES_PER_SECOND:.1f} bytes/s")
    for name, text_mean in (
        ("binary", b_mean),
        ("CSV text", csv_mean),
        ("compact no spaces", compact_mean),
        ("hex fields", hex_mean),
    ):
        rate = LINK_BYTES_PER_SECOND / text_mean
        print(
            f"  {name}: {LINK_BYTES_PER_SECOND:.1f} bytes/s / {text_mean:.6f} bytes/sample "
            f"= {rate:.6f} samples/s"
        )


if __name__ == "__main__":
    main()
