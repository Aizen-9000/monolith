# Dashboard Specification (`DASHBOARD_SPEC.md`)

## 1. Purpose

This dashboard reads the binary sample stream defined in
`../p02-serial-protocol/SPEC.md` and shows live plots and link health. The
protocol is not changed. The dashboard only receives, decodes, and counts.

## 2. Language, Decoder, and Data Source

### 2.1 Language

The dashboard is written in **Python 3**.

### 2.2 Decoder

The dashboard reuses the decoder in `../p02-serial-protocol/spec_decoder.py`
**unchanged**. No new decoder is written. For each input byte it calls
`Decoder.feed(byte)` and uses the returned `Event`:

- `Event.status == "OK"` -> accepted packet, fields in `Event`.
- Any other `Event.status` (`BAD_COBS`, `BAD_LENGTH`, `BAD_TYPE`, `BAD_CRC`,
  `OVERFLOW`) -> error counter for that status goes up by 1.

`Decoder.feed` returns `None` when no event is produced (partial frame,
empty frame, or resync byte). The dashboard counts nothing for `None`.

The spec decoder is the reference used in tests. The dashboard does not
import `serial_proto.c`.

### 2.3 Plotting library

The plotting library is not chosen in this stage. Stage 4 picks it by
measurement. The usual candidates are **pyqtgraph** and **matplotlib**.

### 2.4 Data source

The dashboard reads bytes from one **byte input function**:

```python
# Returns up to `cap` bytes. Returns b"" when no data is ready now
# (non-blocking), or None on end of stream / error.
read_fn(cap: int) -> bytes | None
```

The rest of the dashboard calls only this function. To move to a real serial
port later (for example a COM port or `/dev/ttyACM0`), replace only this
function with a read on the serial port. No decoder, counter, or UI code
changes.

Two source implementations are required:

| Source | Description |
|--------|-------------|
| `stdin` pipe (default) | Reads from standard input. Bytes come from a file, a pipe, or `sim_sender`. |
| localhost TCP socket | Connects to `127.0.0.1:<port>` and reads from the socket without blocking forever. |

### 2.5 Test data is synthetic

No hardware exists yet. **All testing uses simulated data** from
`sim_sender.c`. Real serial port behavior is not tested until hardware
exists.

## 3. What the Dashboard Shows

The dashboard refreshes at a fixed UI rate (for example 10 to 30 frames per
second). Counters use data received since start. A reset command clears them.

### 3.1 Live plots against time

Three plots, one per signal: **x**, **y**, **adc**.

- **X axis:** time in seconds. Time comes from the decoded `timestamp_us`
  field (section 5), not from the PC clock.
- **Y axis:** the signed 32-bit sample value.
- **Window:** the last N seconds (default 10 s, configurable). Older points
  move out of the window.
- **Data points:** each accepted (`OK`) packet adds one point
  `(time, x)`, `(time, y)`, `(time, adc)`.

### 3.2 Packets per second

`pps` counts only accepted packets (`Event.status == "OK"`) whose accept time
falls in the sliding window `(now - window_s, now]`: the window start is
exclusive and the window end is inclusive, so a packet exactly at
`now - window_s` has left the window. The default window length is
`window_s = 1.0` s (configurable). Rejected frames never count toward `pps`.
The divisor is always the full configured `window_s`, even before a full
window has elapsed since start (for example, one accepted packet 0.25 s after
start with `window_s = 2.0` gives `pps = 0.5`, not `4.0`). The dashboard also
shows the total accepted packet count since start.

If a frame rate including rejected frames is useful, it is a separate quantity
`fps` = number of all decoder events (accepted and rejected) in the same
`(now - window_s, now]` window, divided by `window_s`. It does not affect
`pps`.

### 3.3 Counters

Six counters, incremented from the status of each `Event` from
`Decoder.feed`:

| Counter | Event status |
|---------|--------------|
| `OK` | `OK` |
| `BAD_COBS` | `BAD_COBS` |
| `BAD_LENGTH` | `BAD_LENGTH` |
| `BAD_TYPE` | `BAD_TYPE` |
| `BAD_CRC` | `BAD_CRC` |
| `OVERFLOW` | `OVERFLOW` |

Notes:
- `None` from `Decoder.feed` is not counted.
- Counters count **events**, not lost frames. One bad frame can produce one
  error event or more. For example, a corrupted byte that becomes `0x00`
  splits a frame into two rejected fragments, which gives two error events.

### 3.4 Sequence gaps

A running total `seq_gaps` counts missed packets between consecutive accepted
packets. The rule is in section 4.

### 3.5 Last decoded sample

The dashboard shows the fields of the most recent accepted packet:

- `seq` (0 to 255)
- `timestamp_us` (raw `u32`)
- `x`, `y`, `adc` (signed 32-bit)
- link state: `never` (no packet yet), `live`, or `stale` (no accepted packet
  for more than a timeout, for example 2 s)

## 4. Sequence Gap Rule and Reconciliation with Errors

### 4.1 Rule

Gap detection uses only **accepted** packets. Rejected frames never change
the reference sequence number.

1. On the first accepted packet, store `prev_seq = seq`. Add 0 gaps.
2. On each later accepted packet:
   - `gap = (curr_seq - prev_seq - 1) & 0xFF`.
   - Add `gap` to `seq_gaps`.
   - Set `prev_seq = curr_seq`.

Wraparound at 256:

- `prev_seq = 254`, `curr_seq = 1`: `(1 - 254 - 1) & 0xFF = 2`.
  Two packets were missed: 255 and 0. Correct.
- `prev_seq = 255`, `curr_seq = 0`: `(0 - 255 - 1) & 0xFF = 0`.
  Consecutive, no gap. Correct.
- `prev_seq = 250`, `curr_seq = 3`: `(3 - 250 - 1) & 0xFF = 8`.
  Missed 251..2 (8 packets). Correct.

Limit, from the protocol spec: a gap that is an exact multiple of 256
(256, 512, ...) lost packets gives `gap = 0` and is not detectable from
`seq`. The dashboard does not claim to detect those gaps.

### 4.2 Relationship with error counts

A rejected packet is not accepted, so it does not update `prev_seq`. When
the next packet is accepted, its `gap` includes the rejected packet. For
example, if packet 7 fails CRC and packet 8 is accepted, packet 8 gives
`gap = (8 - 6 - 1) = 1`. This is correct.

In general, for a stream with no gap of 256 or more:

```
seq_gaps = packets lost to rejection
         + packets lost to dropped bytes
         + packets lost to merged frames
         + packets deliberately skipped by the sender
```

How each cause shows up in the counters:

| Cause | Error events | Packets lost | `seq_gaps` goes up by |
|-------|--------------|--------------|-----------------------|
| One frame rejected for a bad byte (stays non-zero) | 1 | 1 | 1 |
| Corrupted byte becomes `0x00` (splits one frame) | 2 | 1 | 1 |
| Dropped byte inside a frame | 1 (length/COBS/CRC) | 1 | 1 |
| Dropped or corrupted `0x00` delimiter (merges two frames) | 1 (OVERFLOW or length/COBS/CRC) | 2 | 2 |
| Deliberately skipped packet (`p3`) | 0 | 1 | 1 |

So `seq_gaps` can be larger than the error event count. It is never smaller
than the number of lost frames. A frame that is rejected can also hit
`OVERFLOW` and produce one event for the merged pair (losing 2 frames), or
produce 2 events for a split frame (losing 1 frame).

This gives the Stage 2 fault-injection test its check: the sender knows how
many packets it generated and how many it skipped. `seq_gaps` must equal
`packets_generated - packets_skipped - packets_accepted`. The error counters
must match the events counted by the decoder, and each accepted packet must
match a generated packet.

### 4.3 When the rule is only approximate

The equality in section 4.2 is exact only when no gap is hidden by the
8-bit sequence number. It is only approximate in these cases:

- **A loss of exactly 256 packets** (or 512, 768, ...): the gap is 0 instead
  of 256, so `seq_gaps` is smaller than the real loss by 256 per hidden gap.
- **Packets lost before the first accepted packet:** there is no `prev_seq`
  yet, so these losses are not counted in `seq_gaps`.
- **A duplicate `seq` value** (the same packet accepted twice): the rule
  gives `gap = 255`. This adds 255 to `seq_gaps` with no real loss.

For the Stage 2 tests, the sender keeps each gap below 256 and never sends a
duplicate `seq`, so the equality must hold exactly (difference 0).

## 5. Timestamp Wraparound Rule

`timestamp_us` is a 32-bit unsigned counter that wraps at
`2^32 = 4,294,967,296 us` (about 71.6 minutes).

- **Plot time axis:** the dashboard keeps a 64-bit accumulated time `t_us`.
  On each accepted packet:
  - On the first accepted packet: `t_us = 0`, `prev_ts = timestamp_us`.
  - On each later accepted packet:
    `dt = (timestamp_us - prev_ts) & 0xFFFFFFFF` (unsigned modular
    subtraction). `t_us += dt`. `prev_ts = timestamp_us`.
- The plot uses `t_sec = t_us / 1e6`. This is continuous across the wrap (for
  example `0xFFFFFFFF` to `0x00000010` gives `dt = 17 us`).
- **Limit:** this rule gives the correct interval only if less than
  `2^32 us` (about 71.6 minutes) passes between two accepted packets. If a
  longer pause happens, the result is wrong. This matches the limit in the
  protocol spec.
- The last decoded sample field shows the raw `timestamp_us` value, not the
  accumulated time.

## 6. Success Criteria

Every criterion has a test method and a numeric pass/fail threshold. A run
that misses the threshold fails. All criteria use simulated data. No criterion
needs hardware. A test of a real serial port is out of scope until hardware
exists; when added, it would be marked "Hardware needed: yes".

| # | Criterion | Test method | Pass threshold | Hardware needed |
|---|-----------|-------------|----------------|-----------------|
| 1 | Clean stream decode | Feed a fault-free stream from `sim_sender` (fixed seed, `p1 = p2 = p3 = 0`) through the dashboard decoder path. | `OK == packets sent`; each of the 5 error counters `== 0`; `seq_gaps == 0`. | No |
| 2 | Values match | Compare every accepted packet with the values `sim_sender` generated (same seed, same options) and saved to a reference file. | Mismatches on `seq`, `timestamp_us`, `x`, `y`, `adc` `== 0`; 100% match. | No |
| 3 | Error counts match the decoder | Run a stream with faults on through the dashboard counters and through `spec_decoder.py` `decode_stream`. Compare event counts per status. | Difference per status (`OK`, `BAD_COBS`, `BAD_LENGTH`, `BAD_TYPE`, `BAD_CRC`, `OVERFLOW`) `== 0`. | No |
| 4 | Gap reconciliation | Run with faults on and a fixed seed. Count generated `G`, skipped `S`, accepted `A`. | `|seq_gaps - (G - S - A)| == 0` (each gap below 256, no duplicate `seq`). | No |
| 5 | Gaps from skips only | Run with `p1 = p2 = 0`, `p3 > 0`, known count of skipped packets `S`. | `|seq_gaps - S| == 0`. | No |
| 6 | Sequence rollover | Run 600 packets with `p1 = p2 = p3 = 0`. | `seq_gaps == 0`; `OK == 600`. | No |
| 7 | Timestamp wraparound | Send packets with `timestamp_us` starting near `0xFFFFF000`, stepping over `2^32` by fixed interval `I`. | Number of `dt != I` `== 0`; number of plot time steps `!= I` `== 0`. | No |
| 8 | Packets per second | `sim_sender` at 100 packets/s, `p1 = p2 = p3 = 0`. Measure `pps` over a 5-second window after 1 second of start-up. | `|pps - 100| <= 2.0` for every refresh in the window. | No |
| 9 | Source swap | Run the same stream file through the stdin source and the localhost TCP socket source. Compare all results. | Number of differing counters, `seq_gaps` values, last samples, and plot time series points `== 0`. Code check: only the byte input function is replaced. | No |
| 10 | Bounded memory | Use a `collections.deque` with fixed `maxlen` per plot. Feed 10x `maxlen` points, then read buffer lengths. | Number of buffers with length `> maxlen` `== 0`; every buffer length `<= maxlen`. | No |
