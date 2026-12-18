#!/usr/bin/env python3
"""Differential test for codec_cli.c against independent Python references."""

from __future__ import annotations

import argparse
import binascii
import collections
from dataclasses import dataclass
import random
import struct
import subprocess
import sys
from pathlib import Path
from typing import List, Tuple

from cobs import cobs as cobs_ref

HERE = Path(__file__).resolve().parent
DEFAULT_CLI = HERE / "codec_cli.exe"
DEFAULT_SEED = 0xC0DEC0DE

COBS_RANDOM_PER_CLASS = 1000
MAX_INPUT_LEN = 600
BOUNDARY_LENGTHS = (253, 254, 255, 256, 507, 508)
BOUNDARY_MODES = ("zero_heavy", "zero_free", "mixed")
I32_MIN = -(1 << 31)
I32_MAX = (1 << 31) - 1
SAMPLE_CASES = 5000
CRC_CASES = 5000
COBS_REFERENCE_TAG = "cobs-python"


@dataclass(frozen=True)
class Case:
    category: str
    case_id: str
    command: str
    expected: str


def hex_command(name: str, data: bytes) -> str:
    if not data:
        return name
    return f"{name} {data.hex()}"


def ref_decode_hex(encoded: bytes) -> str:
    try:
        decoded = cobs_ref.decode(encoded)
    except cobs_ref.DecodeError:
        return "FAIL"
    return decoded.hex()


def ref_sample_frame(seq: int, ts: int, x: int, y: int, adc: int) -> bytes:
    body = struct.pack("<BBIiii", 0x01, seq, ts, x, y, adc)
    crc = binascii.crc_hqx(body, 0xFFFF)
    raw = body + struct.pack("<H", crc)
    frame = cobs_ref.encode(raw) + b"\x00"
    if len(frame) != 22:
        raise AssertionError(f"reference sample frame length {len(frame)} != 22")
    return frame


def make_random_cobs_bytes(rng: random.Random, length: int, zero_prob: float) -> bytes:
    out = bytearray(length)
    for i in range(length):
        if rng.random() < zero_prob:
            out[i] = 0x00
        else:
            out[i] = rng.randrange(1, 256)
    return bytes(out)


def make_boundary_vector(mode: str, length: int) -> bytes:
    if mode == "zero_heavy":
        return bytes(0x7F if (i % 8) == 0 else 0x00 for i in range(length))
    if mode == "zero_free":
        return bytes([0x01]) * length
    return bytes(0x00 if (i % 3) == 0 else ((i % 251) + 1) for i in range(length))


def build_cobs_raw_vectors(seed: int) -> Tuple[List[Tuple[str, bytes, str]], collections.Counter]:
    rng = random.Random(seed)
    vectors: List[Tuple[str, bytes, str]] = []
    groups: collections.Counter = collections.Counter()
    zero_probs = {
        "zero_heavy": 0.85,
        "zero_free": 0.0,
        "mixed": 0.5,
    }

    for mode in ("zero_heavy", "zero_free", "mixed"):
        for i in range(COBS_RANDOM_PER_CLASS):
            length = rng.randint(0, MAX_INPUT_LEN)
            data = make_random_cobs_bytes(rng, length, zero_probs[mode])
            vectors.append((f"random/{mode}/{i}/len={length}", data, mode))
            groups[mode] += 1

    for mode in BOUNDARY_MODES:
        for length in BOUNDARY_LENGTHS:
            vectors.append((f"boundary/{mode}/len={length}", make_boundary_vector(mode, length), "boundary"))
            groups["boundary"] += 1

    for value in range(256):
        vectors.append((f"single_byte/{value:02x}", bytes([value]), "single_byte"))
        groups["single_byte"] += 1

    vectors.append(("empty", b"", "empty"))
    groups["empty"] += 1

    return vectors, groups


def build_cases(seed: int) -> Tuple[List[Case], collections.Counter]:
    cases: List[Case] = []
    raw_vectors, raw_groups = build_cobs_raw_vectors(seed)

    for vector_id, data, _group in raw_vectors:
        cases.append(
            Case(
                "cobs_enc",
                f"enc/{vector_id}",
                hex_command("cobs_enc", data),
                cobs_ref.encode(data).hex(),
            )
        )

        cases.append(
            Case(
                "cobs_dec_raw",
                f"dec_raw/{vector_id}",
                hex_command("cobs_dec", data),
                ref_decode_hex(data),
            )
        )

        encoded = cobs_ref.encode(data)
        cases.append(
            Case(
                "cobs_dec_encoded",
                f"dec_encoded/{vector_id}",
                hex_command("cobs_dec", encoded),
                ref_decode_hex(encoded),
            )
        )

    special_blocks = {
        "ff_254_ones_plus_01": bytes([0xFF]) + bytes([0x01]) * 254 + bytes([0x01]),
        "ff_254_ones_plus_02_05": bytes([0xFF]) + bytes([0x01]) * 254 + bytes([0x02, 0x05]),
    }
    for name, encoded in special_blocks.items():
        cases.append(
            Case(
                "cobs_dec_special",
                f"special/{name}",
                hex_command("cobs_dec", encoded),
                ref_decode_hex(encoded),
            )
        )

    sample_rng = random.Random(seed + 1)
    explicit_samples = [
        (0x00, 0xFFFFFFFF, I32_MIN, I32_MAX, I32_MIN),
        (0xFF, 0xFFFFFFFF, I32_MAX, I32_MIN, I32_MAX),
        (0x7F, 0x00000000, 0, -1, 1),
        (0x80, 0x80000000, -1, 0, I32_MIN),
        (0x01, 0xFFFFFFFE, I32_MAX, I32_MAX, I32_MAX),
        (0xFE, 0x00000001, I32_MIN, I32_MIN, I32_MIN),
    ]

    def pick_i32() -> int:
        choice = sample_rng.randrange(8)
        if choice == 0:
            return I32_MIN
        if choice == 1:
            return I32_MAX
        if choice == 2:
            return -1
        if choice == 3:
            return 0
        return sample_rng.randint(I32_MIN, I32_MAX)

    for i in range(SAMPLE_CASES):
        if i < len(explicit_samples):
            seq, ts, x, y, adc = explicit_samples[i]
        else:
            seq = sample_rng.randrange(256)
            ts = sample_rng.choice(
                (0, 0xFFFFFFFF, 0x80000000, sample_rng.randrange(1 << 32))
            )
            x = pick_i32()
            y = pick_i32()
            adc = pick_i32()

        expected_frame = ref_sample_frame(seq, ts, x, y, adc)
        cases.append(
            Case(
                "sample",
                f"sample/{i}/seq={seq}/ts={ts}/x={x}/y={y}/adc={adc}",
                f"sample {seq} {ts} {x} {y} {adc}",
                expected_frame.hex(),
            )
        )

    crc_rng = random.Random(seed + 2)
    crc_lengths = [0, MAX_INPUT_LEN]
    for i in range(CRC_CASES):
        if i < len(crc_lengths):
            length = crc_lengths[i]
        else:
            length = crc_rng.randint(0, MAX_INPUT_LEN)
        data = bytes(crc_rng.randrange(256) for _ in range(length))
        expected_crc = f"{binascii.crc_hqx(data, 0xFFFF):04x}"
        cases.append(
            Case(
                "crc",
                f"crc/{i}/len={length}",
                hex_command("crc", data),
                expected_crc,
            )
        )

    for prev in range(256):
        for curr in range(256):
            expected_gap = str((curr - prev - 1) & 0xFF)
            cases.append(
                Case(
                    "gap",
                    f"gap/{prev}/{curr}",
                    f"gap {prev} {curr}",
                    expected_gap,
                )
            )

    return cases, raw_groups


def run_cli(cli_path: Path, commands: List[str]) -> List[str]:
    payload = ("\n".join(commands) + "\n").encode("ascii")
    proc = subprocess.run(
        [str(cli_path)],
        input=payload,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    if proc.returncode != 0:
        raise RuntimeError(
            f"CLI exited with status {proc.returncode}: "
            f"{proc.stderr.decode('utf-8', errors='replace')}"
        )

    stdout_text = proc.stdout.decode("ascii")
    lines = stdout_text.splitlines()
    if len(lines) != len(commands):
        raise RuntimeError(
            f"CLI output line count mismatch: expected {len(commands)}, got {len(lines)}; "
            f"stderr={proc.stderr.decode('utf-8', errors='replace')!r}"
        )
    return lines


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--cli",
        type=Path,
        default=DEFAULT_CLI,
        help="path to codec_cli executable (default: codec_cli.exe next to this script)",
    )
    args = parser.parse_args()

    cli_path = args.cli if args.cli.is_absolute() else (Path.cwd() / args.cli).resolve()
    if not cli_path.is_file():
        print(f"ERROR: CLI executable not found: {cli_path}")
        return 1

    cases, raw_groups = build_cases(DEFAULT_SEED)
    commands = [case.command for case in cases]
    actual = run_cli(cli_path, commands)

    category_counts = collections.Counter(case.category for case in cases)
    category_order = [
        "cobs_enc",
        "cobs_dec_encoded",
        "cobs_dec_raw",
        "cobs_dec_special",
        "sample",
        "crc",
        "gap",
    ]
    category_mismatches: collections.Counter = collections.Counter()
    mismatches: List[Tuple[Case, str]] = []

    for case, got in zip(cases, actual):
        if got != case.expected:
            mismatches.append((case, got))
            category_mismatches[case.category] += 1

    print(f"seed=0x{DEFAULT_SEED:08x}")
    print(f"reference={COBS_REFERENCE_TAG} (pip package)")
    print(f"cli={cli_path}")
    print(f"raw_vectors_total={sum(raw_groups.values())}")
    for group in ("zero_heavy", "zero_free", "mixed", "boundary", "single_byte", "empty"):
        print(f"raw_vectors_{group}={raw_groups.get(group, 0)}")
    for category in category_order:
        print(f"category_{category}_cases={category_counts.get(category, 0)}")
        print(f"category_{category}_mismatches={category_mismatches.get(category, 0)}")
    print(f"total_cases={len(cases)}")
    print(f"total_mismatches={len(mismatches)}")

    for index, (case, got) in enumerate(mismatches, 1):
        print(f"MISMATCH {index}: category={case.category} case={case.case_id}")
        print(f"  command={case.command}")
        print(f"  expected={case.expected}")
        print(f"  got={got}")

    return 0 if not mismatches else 2


if __name__ == "__main__":
    sys.exit(main())
