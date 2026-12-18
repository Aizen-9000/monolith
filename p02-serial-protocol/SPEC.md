# Binary Serial Protocol Specification (`SPEC.md`)

## 1. Overview

This document specifies a lightweight, fixed-size binary serial protocol for streaming real-time sensor samples from a microcontroller to a PC over a byte-oriented link (such as UART or USB-CDC).

Each sample packet carries:
- Packet type (`type`)
- Rolling sequence number (`seq`)
- Microsecond timestamp (`timestamp_us`)
- Three 32-bit signed readings (`x`, `y`, `adc`)
- A 16-bit integrity check (`crc16`)

Packets are encoded with **Consistent Overhead Byte Stuffing (COBS)** and terminated with a **`0x00` delimiter byte**.

---

## 2. Byte Order (Endianness)

All multi-byte integer fields (`u16`, `u32`, `i32`) are transmitted in **little-endian** byte order (least-significant byte first), matching common microcontrollers (ARM Cortex-M, RISC-V, AVR) and x86/x86-64 PCs.

Signed integers (`i32`) use standard **two's complement** representation.

---

## 3. Unencoded Packet Layout (20 Bytes)

Before COBS encoding, each sensor sample packet has a fixed size of **20 bytes**:

| Byte Offset | Size (Bytes) | Field Name     | Type   | Description |
|-------------|--------------|----------------|--------|-------------|
| `0`         | `1`          | `type`         | `u8`   | Packet type identifier. Must be `0x01` for a sensor sample packet. |
| `1`         | `1`          | `seq`          | `u8`   | Rolling sequence counter (`0` to `255`, wrapping modulo `256`). Incremented by `1` per transmitted sample so the receiver can detect lost packets. |
| `2..5`      | `4`          | `timestamp_us` | `u32`  | Microcontroller timestamp in microseconds (little-endian). Wraps at $2^{32}\ \mu\text{s} \approx 71.6\text{ minutes}$. |
| `6..9`      | `4`          | `x`            | `i32`  | X-axis sample value (little-endian, two's complement). |
| `10..13`    | `4`          | `y`            | `i32`  | Y-axis sample value (little-endian, two's complement). |
| `14..17`    | `4`          | `adc`          | `i32`  | Raw or scaled ADC reading (little-endian, two's complement). |
| `18..19`    | `2`          | `crc16`        | `u16`  | CRC-16/CCITT-FALSE computed over bytes `0..17` (little-endian). |

---

## 4. Integrity Check & Acceptance Rules

### CRC-16 (CCITT-FALSE) Parameters
Bytes `0..17` (18 bytes total: `type`, `seq`, `timestamp_us`, `x`, `y`, `adc`) are protected by **CRC-16/CCITT-FALSE**:
- **Width:** 16 bits
- **Polynomial:** `0x1021` ($x^{16} + x^{12} + x^5 + 1$)
- **Initial value (`init`):** `0xFFFF`
- **Reflect input (`refin`):** `false` (process each byte MSB-first)
- **Reflect output (`refout`):** `false`
- **Final XOR (`xorout`):** `0x0000`
- **Standard check value:** CRC of ASCII `"123456789"` = `0x29B1`
- **Wire encoding:** Little-endian (`crc & 0xFF` at byte `18`, `(crc >> 8) & 0xFF` at byte `19`)

### CRC-16 Detection Limits
- **Guaranteed detection:** CRC-16/CCITT-FALSE detects all single-bit errors and all error bursts up to 16 bits long.
- **Residual false-acceptance risk:** A random or multi-bit corruption that happens to produce the same 16-bit remainder (while also landing on a valid 20-byte COBS frame with `type == 0x01`) slips through undetected with probability about **1 in 65,536** ($2^{-16}$).

### Receiver Acceptance Rules
When a `0x00` delimiter ends a non-empty received frame, the receiver decodes it and accepts the packet **only if all** of the following conditions hold:
1. COBS decoding succeeds with valid block structure.
2. The decoded packet length is **exactly 20 bytes**.
3. Byte `0` (`type`) is **`0x01`**.
4. The `CRC-16/CCITT-FALSE` computed over decoded bytes `0..17` equals the transmitted little-endian `crc16` in bytes `18..19`.

Otherwise, the frame is **dropped** (and counted as a framing/integrity error).

---

## 5. Framing: COBS + `0x00` Delimiter

### How COBS Works in Plain Language
If `0x00` were used directly as an end-of-packet marker on raw binary bytes, any `0x00` inside `timestamp_us`, `x`, `y`, `adc`, `seq`, or `crc16` would look like an early end of packet.

**COBS (Consistent Overhead Byte Stuffing)** avoids this by encoding the 20-byte packet so that `0x00` cannot appear anywhere inside a valid encoded body:
1. The encoder places a 1-byte **code byte** at the start of the frame. A code byte $c \in [1, 254]$ means "$c - 1$ non-zero data bytes follow, and then restore an implicit `0x00` byte" (except at the very end of the packet, where no trailing `0x00` is restored).
2. Each `0x00` byte in the raw 20-byte packet is replaced by the distance (the next code byte) to the following `0x00` or the end of the packet.
3. For packets longer than 254 bytes without a zero, code byte `0xFF` (`255`) means "254 non-zero bytes follow, with no implicit `0x00` after them." Because our packet is 20 bytes, every code byte in a valid sample frame is in `0x01..0x15` (1 to 21).
4. After COBS encoding finishes, the sender appends a **`0x00` delimiter byte** at the end to mark the frame boundary.

### Small 4-Byte COBS Example (Byte-by-Byte)
Consider a 4-byte raw input containing one zero byte:

`11 00 22 33`

Encoding step by step:
- **Byte 0 (`11`)** is non-zero, and the next `0x00` is at byte 1. Distance from the start code byte to that `0x00` is `2` steps, so the first code byte is **`02`**, followed by **`11`**. At decode time, `02` restores 1 data byte (`11`) plus an implicit `00`.
- **Byte 1 (`00`)** triggers the start of a new block. Ahead are two non-zero bytes (`22`, `33`) followed by the end of the packet (distance `3`). So the `00` slot is replaced by code byte **`03`**, followed by **`22 33`**. At decode time, `03` reaches the end of the encoded block, so it copies `22 33` with no trailing `00`.
- **COBS-encoded bytes (5 bytes):** `02 11 03 22 33`
- **With `0x00` delimiter (6 bytes on the wire):** `02 11 03 22 33 00`

### Wire Format of a Framed Sample Packet

```
[ interleaved COBS code and data bytes ][ 0x00 delimiter ]
|<------------- 21 bytes (no 0x00s) ------>|<--- 1 byte --->|
|<---------------------- 22 bytes total -------------------->|
```

> **Empty frames:** If consecutive `0x00` bytes arrive (e.g., idle padding or an optional leading `0x00` to flush line noise before the first packet), a `0x00` received with `0` buffered bytes is ignored as an empty frame.

---

## 6. Why COBS?

1. **Fixed, minimal overhead (+1 byte for 20-byte packets):**
   - With byte-stuffing schemes like SLIP or HDLC, every delimiter or escape byte in the payload adds an escape byte, which can double the packet size if the payload is full of `0x00` bytes.
   - With COBS, worst-case overhead is $\lceil N / 254 \rceil$ bytes. For a 20-byte packet ($\le 254$ bytes), COBS adds exactly 1 overhead byte regardless of how many `0x00` bytes appear in the payload.
2. **Deterministic wire size and zero dynamic allocation:**
   - Every valid sample frame is 22 bytes on the wire, making baud-rate headroom, timing, and static C99 buffers predictable with no `malloc`.
3. **Clean frame boundary separation:**
   - Because valid COBS-encoded bytes contain no `0x00`, uncorrupted payload bytes cannot mimic the frame delimiter—unlike magic-header schemes (`0xAA 0x55 ...`) where raw sensor values can happen to match the header bytes.
4. **Simple implementation:**
   - Encoding and decoding use only small counters and byte loops, with no lookup tables required.

---

## 7. Total Bytes Per Sample

| Component | Size (Bytes) | Notes |
|-----------|--------------|-------|
| Header (`type` + `seq`) | `2` | `1 + 1` bytes |
| Payload (`timestamp_us`, `x`, `y`, `adc`) | `16` | `4 + 4 + 4 + 4` bytes |
| Integrity check (`crc16`) | `2` | Little-endian CRC-16/CCITT-FALSE |
| **Raw packet subtotal** | **`20`** | |
| COBS overhead | `1` | 1 byte for packets of `1..254` bytes |
| Frame delimiter (`0x00`) | `1` | Marks end of frame |
| **Total wire bytes per sample** | **`22`** | **22 bytes/sample** |

At `115200` baud (10 bits per byte with 8N1 framing = 11,520 bytes/s), 22 bytes/sample supports up to ~523 samples/sec; at `921600` baud (~92,160 bytes/s), it supports ~4,189 samples/sec.

---

## 8. Worked Test Vector (Complete 22-Byte Sample Frame)

Concrete sample fields:
- `type` = `0x01` (`1`)
- `seq` = `0x05` (`5`)
- `timestamp_us` = `0x01020304` (`16,909,060` us)
- `x` = `-1` (`0xFFFFFFFF`)
- `y` = `0` (`0x00000000`)
- `adc` = `1024` (`0x00000400`)

Field-by-field layout (bytes `0..17`):
- Offset `0` (`type`): `01`
- Offset `1` (`seq`): `05`
- Offset `2..5` (`timestamp_us`, little-endian): `04 03 02 01`
- Offset `6..9` (`x`, little-endian): `FF FF FF FF`
- Offset `10..13` (`y`, little-endian): `00 00 00 00`
- Offset `14..17` (`adc`, little-endian): `00 04 00 00`

CRC-16/CCITT-FALSE over bytes `0..17`:
- `crc16` = **`0x8FA6`** (stored little-endian at offsets `18..19`: `A6 8F`)

Complete 20 raw bytes (hex):
```
01 05 04 03 02 01 FF FF FF FF 00 00 00 00 00 04 00 00 A6 8F
```

COBS-encoded body (21 bytes, hex):
```
0B 01 05 04 03 02 01 FF FF FF FF 01 01 01 01 02 04 01 03 A6 8F
```
*(Code `0B` covers the 10 non-zero bytes `01..FF` before the `00` at offset 10; four `01` codes represent the four consecutive `00` bytes at offsets 11..14; `02` covers `04` before the `00` at offset 16; `01` represents the `00` at offset 17; `03` covers the final two bytes `A6 8F`.)*

Final wire frame with `0x00` delimiter (22 bytes, hex):
```
0B 01 05 04 03 02 01 FF FF FF FF 01 01 01 01 02 04 01 03 A6 8F 00
```

---

## 9. Error Handling, Resynchronization, and Rollover

### Resynchronization Scenarios
1. **Non-zero payload/COBS byte corrupted to another non-zero value:**
   - The `0x00` delimiter arrives on time, and the corrupted frame fails COBS, `type`, or CRC-16 checks and is dropped (except for the ~1-in-65,536 residual chance of a matching CRC on a valid 20-byte `type == 0x01` frame). The next frame begins aligned after the `0x00`.
2. **Corrupted byte that becomes `0x00`:**
   - An injected `0x00` inside a frame **splits one frame into two invalid fragments** (each shorter than 20 decoded bytes). Both fragments fail validation and are dropped, losing that single frame. Once the real `0x00` delimiter passes, the next frame starts aligned.
3. **Dropped delimiter or `0x00` delimiter corrupted into non-zero:**
   - A dropped or corrupted delimiter **merges two consecutive frames** into one combined byte run, **losing both frames**. Either the receiver hits its 21-byte COBS buffer limit and enters a resync state (discarding bytes until the next `0x00`), or the merged buffer fails length/COBS/CRC checks when the second frame's `0x00` arrives. Once that `0x00` arrives, the receiver resets to `0` buffered bytes for the third frame.
   - **Worst-case impact per bad delimiter:** **two lost frames**.
4. **Dropped payload bytes, extra noise, or mid-stream connect:**
   - Any partial or merged bytes before the next intact `0x00` fail length/COBS/CRC checks (or buffer overflow resync) and are dropped. After an intact `0x00` delimiter, the receiver is aligned at byte 0 of the following frame.

### Counter Rollover Rules
- **`seq` (`u8`) rollover:** `seq` wraps modulo `256` (`255 -> 0`). After accepting consecutive valid packets with sequence numbers `prev_seq` and `curr_seq`, the receiver detects missed packets via `(curr_seq - prev_seq - 1) & 0xFF`. Any gap that is an exact multiple of `256` (such as `256` or `512` consecutive lost packets) produces the same `seq` difference as zero loss and is **undetectable** from `seq` alone.
- **`timestamp_us` (`u32`) rollover:** `timestamp_us` wraps at $2^{32}\ \mu\text{s} = 4{,}294{,}967{,}296\ \mu\text{s} \approx 71.6\text{ minutes}$. To measure elapsed time across wraparound, the receiver **must** use unsigned wraparound-safe modular subtraction:
  - In C: `(uint32_t)(t_curr - t_prev)`
  - In Python: `(t_curr - t_prev) & 0xFFFFFFFF`
  This remains accurate as long as the true elapsed time between the two samples is less than $2^{32}\ \mu\text{s}$ (~71.6 minutes).
