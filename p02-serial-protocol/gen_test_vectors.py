"""Generates test_vectors.txt with verified CRC-16 and COBS wire frames."""

from pathlib import Path
import struct

from ref_decoder import cobs_decode, crc16_ccitt_false


ROOT = Path(__file__).resolve().parent


def cobs_encode(data: bytes) -> bytes:
    out = bytearray([0])
    code_idx = 0
    code = 1
    for i, b in enumerate(data):
        if b == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF and i + 1 < len(data):
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1
    out[code_idx] = code
    return bytes(out)


def pack_sample_vector(pkt_type: int, seq: int, ts: int, x: int, y: int, adc: int):
    body = struct.pack("<BBIiii", pkt_type, seq, ts, x, y, adc)
    crc = crc16_ccitt_false(body)
    raw = body + struct.pack("<H", crc)
    cobs = cobs_encode(raw)
    assert 0 not in cobs
    assert cobs_decode(cobs) == raw
    wire = cobs + b"\x00"
    return crc, raw, wire


def find_crc_with_zero():
    for seq in range(256):
        crc, raw, wire = pack_sample_vector(1, seq, 1000, 10, 20, 30)
        if (crc & 0xFF) == 0 or ((crc >> 8) & 0xFF) == 0:
            return (1, seq, 1000, 10, 20, 30, crc, raw, wire)
    raise RuntimeError("No CRC with 0x00 byte found")


def find_packet_no_zeros():
    for seq in range(1, 256):
        ts = 0x11223344
        x = 0x11223344
        y = 0x55667788
        adc = 0x12345678
        crc, raw, wire = pack_sample_vector(1, seq, ts, x, y, adc)
        if 0 not in raw:
            return (1, seq, ts, x, y, adc, crc, raw, wire)
    raise RuntimeError("No all-nonzero packet found")


def find_crc_with_zero_high():
    for seq in range(256):
        crc, raw, wire = pack_sample_vector(1, seq, 1000, 10, 20, 30)
        if (crc >> 8) == 0:
            return (1, seq, 1000, 10, 20, 30, crc, raw, wire)
    raise RuntimeError("No CRC with 0x00 high byte found")


def fmt_hex(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data)


def main() -> None:
    lines = []

    # 1. SPEC.md Section 8 worked test vector
    crc, raw, wire = pack_sample_vector(1, 5, 0x01020304, -1, 0, 1024)
    lines.append(
        f"spec_sec8 | sample | 1 5 {0x01020304} -1 0 1024 | 0x{crc:04X} | {fmt_hex(raw)} | {fmt_hex(wire)}"
    )

    # 2. SPEC.md Section 5 small 4-byte COBS example
    small_raw = bytes([0x11, 0x00, 0x22, 0x33])
    small_wire = cobs_encode(small_raw) + b"\x00"
    lines.append(
        f"cobs_4byte | cobs | 0 0 0 0 0 0 | 0x0000 | {fmt_hex(small_raw)} | {fmt_hex(small_wire)}"
    )

    # 3. CRC containing a 0x00 byte
    t, s, ts, x, y, adc, crc, raw, wire = find_crc_with_zero()
    lines.append(
        f"crc_zero_byte | sample | {t} {s} {ts} {x} {y} {adc} | 0x{crc:04X} | {fmt_hex(raw)} | {fmt_hex(wire)}"
    )

    # 4. All-zero payload (type=0x01, seq=0, ts=0, x=0, y=0, adc=0)
    crc, raw, wire = pack_sample_vector(1, 0, 0, 0, 0, 0)
    lines.append(
        f"all_zero_payload | sample | 1 0 0 0 0 0 | 0x{crc:04X} | {fmt_hex(raw)} | {fmt_hex(wire)}"
    )

    # 5. Extreme values
    crc, raw, wire = pack_sample_vector(1, 255, 0xFFFFFFFF, -2147483648, 0, 2147483647)
    lines.append(
        f"extreme_values | sample | 1 255 {0xFFFFFFFF} -2147483648 0 2147483647 | 0x{crc:04X} | {fmt_hex(raw)} | {fmt_hex(wire)}"
    )

    # 6. Packet with zero 0x00 bytes anywhere in the 20 raw bytes
    t, s, ts, x, y, adc, crc, raw, wire = find_packet_no_zeros()
    lines.append(
        f"no_zero_bytes | sample | {t} {s} {ts} {x} {y} {adc} | 0x{crc:04X} | {fmt_hex(raw)} | {fmt_hex(wire)}"
    )

    # 7. Last raw byte is 0x00 (CRC high byte is 0x00)
    t, s, ts, x, y, adc, crc, raw, wire = find_crc_with_zero_high()
    assert raw[-1] == 0
    lines.append(
        f"trailing_zero | sample | {t} {s} {ts} {x} {y} {adc} | 0x{crc:04X} | {fmt_hex(raw)} | {fmt_hex(wire)}"
    )

    out_path = ROOT / "test_vectors.txt"
    out_path.write_text("\n".join(lines) + "\n", encoding="ascii")
    print(f"Wrote {len(lines)} vectors to {out_path.name}:")
    for line in lines:
        print(" ", line)


if __name__ == "__main__":
    main()
