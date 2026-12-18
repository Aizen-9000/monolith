"""Stage 3 cross-check test: verifies C and Python decoders agree identically."""

from pathlib import Path
import random
import subprocess
import sys
import tempfile
from typing import List, Tuple

from ref_decoder import DecodeStatus, Sample, SerialDecoder, crc16_ccitt_false


ROOT = Path(__file__).resolve().parent
CLANG = Path(r"C:\Program Files\LLVM\bin\clang.exe")
VCVARS64 = Path(
    r"C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
)
CLI_EXE = ROOT / "c_codec_cli.exe"


def build_c_cli() -> None:
    clang_args = (
        f'"{CLANG}" -fuse-ld=link -std=c99 -Wall -Wextra -Werror -Wpedantic -Wconversion '
        f'-D_CRT_SECURE_NO_WARNINGS '
        f'"{ROOT / "serial_proto.c"}" "{ROOT / "c_codec_cli.c"}" -o "{CLI_EXE}"'
    )
    if VCVARS64.exists():
        cmd_str = f'cmd.exe /c "call "{VCVARS64}" >nul && {clang_args}"'
        res = subprocess.run(cmd_str, cwd=ROOT, capture_output=True, text=True)
    else:
        res = subprocess.run(clang_args, cwd=ROOT, capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"C build failed:\n{res.stdout}\n{res.stderr}")


def c_encode_samples(samples: List[Sample], workdir: Path) -> bytes:
    txt_path = workdir / "samples.txt"
    bin_path = workdir / "encoded.bin"
    lines = [
        f"{s.type} {s.seq} {s.timestamp_us} {s.x} {s.y} {s.adc}"
        for s in samples
    ]
    txt_path.write_text("\n".join(lines) + "\n", encoding="ascii")

    res = subprocess.run(
        [str(CLI_EXE), "encode", str(txt_path), str(bin_path)],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        raise RuntimeError(f"c_codec_cli encode failed:\n{res.stderr}")
    return bin_path.read_bytes()


def c_decode_stream(data: bytes, workdir: Path) -> Tuple[List[Tuple[str, object]], Tuple[int, int]]:
    bin_path = workdir / "stream.bin"
    bin_path.write_bytes(data)

    res = subprocess.run(
        [str(CLI_EXE), "decode", str(bin_path)],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        raise RuntimeError(f"c_codec_cli decode failed:\n{res.stderr}")

    events: List[Tuple[str, object]] = []
    summary = None
    for line in res.stdout.strip().splitlines():
        parts = line.split()
        if parts[0] == "OK":
            sample = Sample(
                type=int(parts[1]),
                seq=int(parts[2]),
                timestamp_us=int(parts[3]),
                x=int(parts[4]),
                y=int(parts[5]),
                adc=int(parts[6]),
            )
            events.append(("OK", sample))
        elif parts[0] == "ERR":
            events.append(("ERR", None))
        elif parts[0] == "SUMMARY":
            summary = (int(parts[1]), int(parts[2]))
        else:
            raise AssertionError(f"Unexpected C CLI line: {line}")

    assert summary is not None, "Missing SUMMARY line from C CLI"
    return events, summary


def py_decode_stream(data: bytes) -> Tuple[List[Tuple[str, object]], Tuple[int, int]]:
    dec = SerialDecoder()
    events: List[Tuple[str, object]] = []
    for byte in data:
        status, sample = dec.feed(byte)
        if status == DecodeStatus.OK:
            events.append(("OK", sample))
        elif status == DecodeStatus.ERROR:
            events.append(("ERR", None))
    return events, (dec.packet_count, dec.error_count)


def make_test_samples() -> List[Sample]:
    rng = random.Random(20261216)
    samples = [
        # All zeros (heavy COBS 0x00 stuffing case)
        Sample(0x01, 0, 0, 0, 0, 0),
        # All 0xFF / -1 (zero 0x00 bytes in payload)
        Sample(0x01, 255, 0xFFFFFFFF, -1, -1, -1),
        # Signed and unsigned extremes
        Sample(0x01, 1, 0x80000000, -2147483648, 2147483647, -123456),
        Sample(0x01, 2, 123456789, 0, -2147483648, 2147483647),
        # Non-default packet types
        Sample(0x00, 3, 42, -10, 10, 512),
        Sample(0xFF, 4, 0x01020304, 1000, -1000, 0),
    ]
    for i in range(500):
        samples.append(
            Sample(
                type=0x01 if (i % 10 != 0) else rng.randint(0, 255),
                seq=(i + 5) & 0xFF,
                timestamp_us=rng.randint(0, 0xFFFFFFFF),
                x=rng.randint(-0x80000000, 0x7FFFFFFF),
                y=rng.randint(-0x80000000, 0x7FFFFFFF),
                adc=rng.randint(-0x80000000, 0x7FFFFFFF),
            )
        )
    return samples


def main() -> int:
    # 1. Standard CRC-16/CCITT-FALSE check value
    crc_check = crc16_ccitt_false(b"123456789")
    assert crc_check == 0x29B1, f"Expected 0x29B1, got 0x{crc_check:04X}"
    print(f"[PASS] Python CRC-16/CCITT-FALSE('123456789') = 0x{crc_check:04X}")

    build_c_cli()
    print("[PASS] Built c_codec_cli.exe with strict C99 flags")

    samples = make_test_samples()

    with tempfile.TemporaryDirectory(dir=ROOT) as tmp_str:
        tmp = Path(tmp_str)

        # 2. Clean stream: C encode -> C decode == Python decode == original samples
        encoded_stream = c_encode_samples(samples, tmp)
        assert len(encoded_stream) == len(samples) * 22

        c_events, c_sum = c_decode_stream(encoded_stream, tmp)
        py_events, py_sum = py_decode_stream(encoded_stream)

        assert c_events == py_events, "Clean stream mismatch between C and Python!"
        assert c_sum == py_sum == (len(samples), 0)
        decoded_samples = [ev[1] for ev in py_events]
        assert decoded_samples == samples
        print(f"[PASS] Clean stream: {len(samples)} samples matched identically across C & Python")

        # 3. Torture / fault-injection stream: both decoders must agree on every OK & ERR
        rng = random.Random(9999)
        f0 = encoded_stream[0:22]
        f1 = encoded_stream[22:44]
        f2 = encoded_stream[44:66]
        f3 = encoded_stream[66:88]
        f4 = encoded_stream[88:110]

        noisy_stream = bytearray()
        # Leading empty delimiters
        noisy_stream.extend(b"\x00\x00\x00")
        # Valid f0
        noisy_stream.extend(f0)
        # Bit flip inside f1 payload (CRC error)
        bad_f1 = bytearray(f1)
        bad_f1[10] ^= 0x5A
        noisy_stream.extend(bad_f1)
        # Valid f2 immediately recovers
        noisy_stream.extend(f2)
        # Corrupt a non-zero byte into 0x00 inside f3 (splits into two bad fragments)
        split_f3 = bytearray(f3)
        split_f3[7] = 0x00
        noisy_stream.extend(split_f3)
        # Corrupt delimiter of f4 into non-zero so f4 merges into long non-zero burst -> RESYNC
        merged_f4 = bytearray(f4)
        merged_f4[21] = 0xAA
        noisy_stream.extend(merged_f4)
        noisy_stream.extend(bytes([0x11] * 30))  # stays in RESYNC
        noisy_stream.append(0x00)  # delimiter exits RESYNC
        # Dropped byte in f0 followed by valid f1
        noisy_stream.extend(f0[:10] + f0[11:])
        noisy_stream.extend(f1)
        # Random garbage bytes (including 0x00s) then valid tail of 20 frames
        noisy_stream.extend(bytes(rng.randint(0, 255) for _ in range(150)))
        noisy_stream.append(0x00)
        noisy_stream.extend(encoded_stream[110 : 110 + 20 * 22])

        c_noisy_ev, c_noisy_sum = c_decode_stream(bytes(noisy_stream), tmp)
        py_noisy_ev, py_noisy_sum = py_decode_stream(bytes(noisy_stream))

        assert c_noisy_ev == py_noisy_ev, "Noisy stream event mismatch between C and Python!"
        assert c_noisy_sum == py_noisy_sum, f"Summary mismatch: C={c_noisy_sum}, Py={py_noisy_sum}"
        assert c_noisy_sum[0] >= 23, f"Expected recovery of valid frames, got {c_noisy_sum}"
        assert c_noisy_sum[1] > 0, "Expected corrupted frames to register errors"
        print(
            f"[PASS] Fault/resync stream: C and Python agreed 100% "
            f"(packets={c_noisy_sum[0]}, errors={c_noisy_sum[1]})"
        )

    return 0


if __name__ == "__main__":
    sys.exit(main())
