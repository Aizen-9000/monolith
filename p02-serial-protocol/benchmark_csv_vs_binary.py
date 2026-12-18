"""Stage 5 benchmark: measures actual wire bytes/sample of COBS binary vs CSV text."""

from pathlib import Path
import random
import subprocess
import sys
import tempfile
from typing import Callable, List, Tuple

from ref_decoder import Sample, crc16_ccitt_false
from test_cross_check import CLI_EXE, build_c_cli, c_encode_samples


ROOT = Path(__file__).resolve().parent


def make_12bit_stream(n: int = 10000) -> List[Sample]:
    """10 seconds @ 1 kHz: 12-bit signed x/y (-2048..2047) and 12-bit ADC (0..4095)."""
    rng = random.Random(1001)
    return [
        Sample(
            type=1,
            seq=i & 0xFF,
            timestamp_us=i * 1000,
            x=rng.randint(-2048, 2047),
            y=rng.randint(-2048, 2047),
            adc=rng.randint(0, 4095),
        )
        for i in range(n)
    ]


def make_24bit_30min_stream(n: int = 10000) -> List[Sample]:
    """Stream at t=30 min (10-digit us): 16-bit x/y and 24-bit signed ADC."""
    rng = random.Random(1002)
    base_us = 30 * 60 * 1_000_000
    return [
        Sample(
            type=1,
            seq=i & 0xFF,
            timestamp_us=base_us + i * 1000,
            x=rng.randint(-32768, 32767),
            y=rng.randint(-32768, 32767),
            adc=rng.randint(-8388608, 8388607),
        )
        for i in range(n)
    ]


def make_full_i32_stream(n: int = 10000) -> List[Sample]:
    """Uniform random across full u32 timestamp and full i32 x/y/adc ranges."""
    rng = random.Random(1003)
    return [
        Sample(
            type=1,
            seq=i & 0xFF,
            timestamp_us=rng.randint(0, 0xFFFFFFFF),
            x=rng.randint(-0x80000000, 0x7FFFFFFF),
            y=rng.randint(-0x80000000, 0x7FFFFFFF),
            adc=rng.randint(-0x80000000, 0x7FFFFFFF),
        )
        for i in range(n)
    ]


def fmt_csv_4(s: Sample) -> bytes:
    return f"{s.timestamp_us},{s.x},{s.y},{s.adc}\n".encode("ascii")


def fmt_csv_6(s: Sample) -> bytes:
    return f"{s.type},{s.seq},{s.timestamp_us},{s.x},{s.y},{s.adc}\n".encode("ascii")


def fmt_csv_6_crc(s: Sample) -> bytes:
    body = f"{s.type},{s.seq},{s.timestamp_us},{s.x},{s.y},{s.adc}".encode("ascii")
    crc = crc16_ccitt_false(body)
    return body + f"*{crc:04X}\n".encode("ascii")


def measure_csv(samples: List[Sample], formatter: Callable[[Sample], bytes]) -> Tuple[int, float, int, int]:
    lengths = [len(formatter(s)) for s in samples]
    total = sum(lengths)
    return total, total / len(samples), min(lengths), max(lengths)


def main() -> int:
    if not CLI_EXE.exists():
        build_c_cli()

    scenarios = [
        ("12-bit MCU @ 1kHz (t=0..10s)", make_12bit_stream(10000)),
        ("24-bit ADC @ t=30min (10-digit ts)", make_24bit_30min_stream(10000)),
        ("Full u32/i32 random range", make_full_i32_stream(10000)),
    ]

    with tempfile.TemporaryDirectory(dir=ROOT) as tmp_str:
        tmp = Path(tmp_str)

        for name, samples in scenarios:
            bin_bytes = c_encode_samples(samples, tmp)
            bin_total = len(bin_bytes)
            bin_avg = bin_total / len(samples)

            c4_tot, c4_avg, c4_min, c4_max = measure_csv(samples, fmt_csv_4)
            c6_tot, c6_avg, c6_min, c6_max = measure_csv(samples, fmt_csv_6)
            cc_tot, cc_avg, cc_min, cc_max = measure_csv(samples, fmt_csv_6_crc)

            print(f"\n=== {name} (N={len(samples)}) ===")
            print(
                f"  Binary COBS (all fields + CRC16) : "
                f"total={bin_total:,} B | avg={bin_avg:.2f} B/sample | min=22 max=22 | "
                f"115200baud={11520/bin_avg:.0f} Hz | 921600baud={92160/bin_avg:.0f} Hz"
            )
            print(
                f"  CSV 4-field (ts,x,y,adc)         : "
                f"total={c4_tot:,} B | avg={c4_avg:.2f} B/sample | min={c4_min} max={c4_max} | "
                f"ratio={c4_avg/bin_avg:.2f}x | 115200baud={11520/c4_avg:.0f} Hz"
            )
            print(
                f"  CSV 6-field (type,seq,ts,x,y,adc): "
                f"total={c6_tot:,} B | avg={c6_avg:.2f} B/sample | min={c6_min} max={c6_max} | "
                f"ratio={c6_avg/bin_avg:.2f}x | 115200baud={11520/c6_avg:.0f} Hz"
            )
            print(
                f"  CSV 6-field + *CRC16             : "
                f"total={cc_tot:,} B | avg={cc_avg:.2f} B/sample | min={cc_min} max={cc_max} | "
                f"ratio={cc_avg/bin_avg:.2f}x | 115200baud={11520/cc_avg:.0f} Hz"
            )

        # Single-sample extremes
        best = Sample(1, 0, 0, 0, 0, 0)
        worst = Sample(1, 255, 0xFFFFFFFF, -2147483648, -2147483648, -2147483648)
        best_bin = len(c_encode_samples([best], tmp))
        worst_bin = len(c_encode_samples([worst], tmp))

        print("\n=== Single-Sample Extremes ===")
        print(
            f"  Best-case (all zeros) : binary={best_bin} B | "
            f"csv4={len(fmt_csv_4(best))} B | csv6={len(fmt_csv_6(best))} B | "
            f"csv6+crc={len(fmt_csv_6_crc(best))} B"
        )
        print(
            f"  Worst-case (max digits): binary={worst_bin} B | "
            f"csv4={len(fmt_csv_4(worst))} B | csv6={len(fmt_csv_6(worst))} B | "
            f"csv6+crc={len(fmt_csv_6_crc(worst))} B"
        )

    return 0


if __name__ == "__main__":
    sys.exit(main())
