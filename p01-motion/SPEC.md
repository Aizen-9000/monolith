# Stepper Motion Core Specification

| Item | Value |
| --- | --- |
| Project | `p01-motion` |
| Language | C99 |
| Target | RP2040 (ARM Cortex-M0+, no floating-point unit) |
| Motor driver | Allegro A4988 |
| Document status | Specification only. No implementation is defined here. |

Normative words such as MUST, MUST NOT, SHOULD, and MAY are used in the usual
RFC 2119 sense.

## Scope

This document specifies a single-axis stepper motion core. The core generates
STEP and DIR signals for an A4988-compatible driver, computes trapezoidal and
triangular motion profiles, maintains an exact signed position counter, performs
limit-switch homing, exposes runtime parameters through a text command
interface, and reports telemetry and faults.

Out of scope: multi-axis interpolation, queued moves, on-the-fly retargeting,
S-curve profiles, encoder feedback, closed-loop stall detection, and
microstep-to-physical-angle conversion.

---

## 1. Hardware abstraction

The core accesses hardware only through the following functions. No code above
this interface may read or write GPIO, timer, or A4988 registers directly.

| Function | Purpose |
| --- | --- |
| `hal_step_write(bool level)` | Set the STEP pin to the requested logic level. |
| `hal_dir_write(bool level)` | Set the DIR pin to the requested logic level. |
| `hal_limit_read(void)` | Return non-zero when the limit switch is asserted. |
| `hal_time_us(void)` | Return a free-running unsigned 32-bit microsecond timer. |
| `hal_schedule_us(uint32_t delay_us, void (*callback)(uint32_t now_us))` | Schedule a one-shot callback for the timer tick `now_us + delay_us`. If that tick has already passed, invoke as soon as possible. Scheduling a new event replaces any pending event. |
| `hal_cancel_schedule(void)` | Cancel the pending one-shot callback, if any. |
| `hal_microstep_write(uint8_t microsteps)` | Set MS1, MS2, and MS3 for 1, 2, 4, 8, or 16 microsteps per full step. |

The hardware abstraction layer (HAL) contract is:

- The timer is a 1 microsecond tick counter, monotonic modulo 2^32
  microseconds. The core measures elapsed time as
  `(uint32_t)(now_us - earlier_us)`; unsigned wrap is intentional.
- Scheduling an integer delay of `N` microseconds targets timer tick
  `now_us + N`. The HAL MUST schedule that tick, not merely "not before" it.
  A callback may still run later if interrupts are delayed; that latency is
  jitter, not timer rounding, and is outside the deterministic timing model.
- A scheduled callback is one-shot. The core must schedule the next event from
  inside the callback or from a later command.
- The core never busy-waits. STEP pulses and subsequent step events are driven
  by scheduled callbacks.
- `hal_step_write` and `hal_dir_write` are the only motion outputs. The core
  itself decides pulse polarity and pulse duration.
- The HAL MUST NOT change STEP or DIR on its own.
- Callback execution time is outside the core's control. The core treats late
  callbacks as timing overruns and reports the pulse-too-short fault when a
  minimum pulse or minimum interval cannot be honoured.

All logic above the HAL is hardware-independent C99. It contains no target
register access, no operating-system calls, and no dynamic memory allocation.
It can be compiled unmodified on a PC against a mock HAL that supplies virtual
microseconds, records every STEP and DIR edge, and injects limit-switch states.
This is the primary test configuration before hardware exists.

---

## 2. Integer-only arithmetic

The RP2040 has no floating-point unit. The core MUST NOT use `float`, `double`,
long double, or any libm function. All motion arithmetic is integer or
fixed-point.

### 2.1 Representation

| Quantity | Representation |
| --- | --- |
| Position | `int32_t`, signed steps (microsteps as emitted) |
| Cumulative step count | `uint64_t` |
| Speed, acceleration | `uint32_t` in steps/s and steps/s^2 |
| Time and interval | `uint64_t` in microseconds internally; `uint32_t` on the HAL boundary |
| Fractional time | Q16.16 fixed point (16 integer bits, 16 fractional bits) |
| Products and radicands | `uint64_t`; 64-bit software routines are acceptable |

### 2.2 Step-interval algorithm

The core uses the **time-position integer square-root (ISQRT) profile with
Q16.16 fixed-point time**.

For a move of `D` steps with acceleration `a` (steps/s^2), maximum speed
`vmax` (steps/s), and step index `n` counted from 1, the ideal continuous-time
step times are:

- Acceleration phase: `T(n) = sqrt(2 * n / a)` seconds.
- Deceleration phase: `T(n) = T_total - sqrt(2 * (D - n) / a)` seconds.
- Cruise phase: `T(n) = t_acc + (n - s_acc) / vmax` seconds, where
  `t_acc = vmax / a` and `s_acc = vmax^2 / (2 * a)`.
- Triangular total time: `T_total = 2 * sqrt(D / a)` seconds.
- Trapezoidal total time: `T_total = D / vmax + vmax / a` seconds.

The target time of step `n` is `T(n)`, with `T(0) = 0`. Times are converted to
microseconds by multiplying by 1,000,000. Each absolute target time is rounded
once to the nearest whole microsecond, which is the RP2040 timer tick. The core
schedules the STEP rising edge for step `n` at that absolute target tick
(modulo 2^32), by passing `(uint32_t)(target_tick - now_us)` to
`hal_schedule_us`. It MUST NOT compute the next event by adding a rounded
interval to the previous scheduled tick. The effective interval between
consecutive rising edges is therefore
`round(T(n) * 1e6) - round(T(n-1) * 1e6)`.

`T(n)` is evaluated with a 64-bit restoring (digit-by-digit) integer square
root that produces a Q16.16 microsecond result directly. The implementation
MUST NOT form `radicand << 32` in 64-bit arithmetic; the fractional bits are
produced by the ISQRT iteration itself. All products are checked against the
move-size limit in Section 3 so that radicands fit in 64 bits.

Absolute-time scheduling bounds cumulative error: an error in one edge does
not shift later edges, and a biased rounding direction cannot accumulate over
the length of a move. A relative-interval implementation is forbidden because
its worst-case cumulative error grows linearly with the number of steps.

### 2.3 Timing error budget and evidence

The figures below are **analytic worst-case bounds under the HAL contract in
Section 1**, not measured maxima over all intervals. The exhaustive sweep in
Section 8 is the required evidence to replace them with measured values.

| Error source | Per edge | Per interval | Basis |
| --- | ---: | ---: | --- |
| ISQRT and Q16.16 representation | <= 1 LSB = 0.000015 us | <= 2 LSB = 0.000031 us | Analytic |
| Rounding absolute edge time to the 1 us timer tick | +/- 0.5 us | +/- 1.0 us | Analytic; includes the RP2040 1 us timer tick rounding. An interval is the difference of two edge times. |
| Exact-tick HAL scheduling | 0 | 0 | Required by Section 1. Late callbacks are interrupt jitter and are untested until hardware exists. |
| **Deterministic worst case** | **<= 0.51 us** | **<= 1.01 us** | Analytic sum |

The rounding term is the Pico 1 microsecond timer quantization: each scheduled
edge can be off by up to +/- 0.5 microsecond, and the difference of two edges
can therefore be off by up to +/- 1.0 microsecond.

Cumulative total-move-time error: with absolute scheduling, the final edge
error is bounded by the single-edge bound, **<= 0.51 microsecond**, independent
of the number of steps. If the implementation instead accumulated rounded
intervals, a biased error of 0.5 microsecond per step would grow to 0.5 second
after 1,000,000 steps; that implementation is forbidden by Section 2.2.

If the HAL only promised "not before" and could fire one tick late
independently for each edge, the per-edge error range would become -0.5 to
+1.5 microseconds and the per-interval bound would become about 2.0
microseconds (0.8 percent at 250 microseconds). That still meets the 1 percent
limit at the maximum rate, but with little margin. The exact-tick contract is
retained to keep the bound at 1.01 microseconds. A HAL that can be later than
one tick, or interrupt latency and USB traffic, can exceed 1 percent and is
untested until hardware exists.

Maximum step rate and relative error: the maximum allowed rate is 4000 steps/s
(Section 6.1), giving a shortest ideal interval of 250 microseconds. The
analytic per-interval relative error there is at most 1.01 / 250 = **0.404
percent**, below 1 percent. At 100 steps/s (10,000 microseconds) it is at most
0.0101 percent.

---

## 3. Trapezoidal profile

### 3.1 Inputs and preconditions

A move is requested with a signed relative target:

- `MOVE <signed_steps>`
- `|signed_steps|` MUST be at most 1,000,000.
- The resulting position MUST fit in `int32_t`.
- A move starts from rest and ends at rest. There is no queued move and no
  on-the-fly retargeting.
- `vmax` is the runtime `SPEED` parameter and `a` is the runtime `ACCEL`
  parameter.

Let `D = |signed_steps|`. If `D` is zero, the zero-length rule below applies.

### 3.2 Profile selection

Compute `n_acc = floor(vmax^2 / (2 * a))` and `n_dec = n_acc`.

- If `D <= n_acc + n_dec`, the move is a **triangle**:
  - `n_acc = floor(D / 2)`
  - `n_dec = D - n_acc`
  - `T_total = 2 * sqrt(D / a)`
- Otherwise the move is a **trapezoid**:
  - `T_total = D / vmax + vmax / a`
  - The cruise phase occupies the steps between the acceleration and
    deceleration phases.

Short moves therefore become triangles automatically. The peak speed of a
triangle is below `vmax`; the peak speed of a trapezoid equals `vmax`.

Step times are computed using the equations in Section 2.2. The number of STEP
pulses emitted is exactly `D`. The final step interval is computed from the
deceleration equation so that the continuous-time profile reaches zero speed at
the end of the move.

### 3.3 Zero-length moves

`MOVE 0` is accepted.

- Reply: `OK MOVE 0`.
- No STEP pulses are emitted.
- DIR is not changed.
- The position counter is not changed.
- The last-step-interval telemetry is not changed.
- No fault flag is set.
- The state remains or returns to `IDLE`.

### 3.4 Direction reversals

The logical direction of a move is the sign of `signed_steps`; positive means
increasing position. The physical DIR pin level is the logical direction XOR
the `DIRINV` parameter.

- DIR is changed only while the core is `IDLE`.
- If the new move has the same logical direction as the previous move, DIR is
  left unchanged.
- If the new move has the opposite logical direction, DIR is written, then the
  core waits at least `DIRSETUP` microseconds before the first STEP rising
  edge.
- DIR remains stable for the whole move and for at least `DIRHOLD`
  microseconds after the last STEP rising edge.
- A reversal requested while a move or homing operation is active is rejected
  with `ERR BUSY` and sets the `MOVE_REJECTED` fault. The active move continues
  unchanged.

### 3.5 New target received during a move

While the core is not `IDLE`, any `MOVE` command is rejected.

- Reply: `ERR BUSY`.
- Fault: `MOVE_REJECTED` is set.
- The active move continues to its original target without modification.
- No queue is created and no partial retargeting is performed.

The only command that may interrupt an active move is `STOP`.

- `STOP` abandons the remaining target and decelerates from the current profile
  speed to zero using the configured `ACCEL` value.
- If the core is already idle, `STOP` replies `OK IDLE`.
- If the core is moving, `STOP` replies `OK STOPPING` and the state becomes
  `IDLE` after the deceleration completes.
- Steps already emitted are not undone, and the position counter retains them.
- A new `MOVE` is accepted only after the core reaches `IDLE`.

### 3.6 Move rejection

A `MOVE` is rejected with `ERR RANGE` and sets `MOVE_REJECTED` if:

- the target magnitude exceeds 1,000,000 steps, or
- the resulting position would overflow `int32_t`.

A `MOVE` is rejected with `ERR FAULT` and sets `MOVE_REJECTED` if a blocking
fault is active (see Section 7).

---

## 4. Position counter and homing

### 4.1 Position counter

- The position counter is a signed `int32_t` measured in emitted steps
  (microsteps at the current microstep setting).
- It increments by 1 for each STEP rising edge in the positive direction and
  decrements by 1 for each STEP rising edge in the negative direction.
- The counter is exact. It is never rounded, scaled, or recomputed from speed.
- The cumulative `step_count` telemetry is a `uint64_t` and increments on every
  emitted STEP rising edge, regardless of direction.
- Before a move starts, the core computes the result in `int64_t` and rejects
  the move if the result is outside `int32_t`.
- A change of `MICROSTEP` is allowed only while `IDLE`. It does not rescale the
  position counter; the counter continues to represent the number of emitted
  STEP pulses. Homing is recommended after a microstep change if physical
  coordinates must be re-established.
- In dry-run mode, the position counter and step count advance exactly as if
  STEP pulses had been emitted, but no STEP or DIR pin writes occur.

### 4.2 Homing sequence

`HOME` uses the runtime parameters `HOMEDIR` (+1 or -1), `HOMESPEED`,
`HOMEBACKOFF`, and `HOMELIMIT`.

Preconditions:

- The core MUST be `IDLE`.
- A blocking fault (`LIMIT_HIT`, `PULSE_TOO_SHORT`, or `HOMING_FAILED`) MUST be
  cleared with `CLEARFAULT` before homing.
- `MOVE_REJECTED` is informational and does not block homing.

The homing sequence is:

1. **Initial switch check.** If the limit switch is already asserted, move away
   from the switch in the direction opposite to `HOMEDIR` at `HOMESPEED` for at
   most `HOMEBACKOFF` steps, stopping as soon as the switch deasserts. If the
   switch is still asserted after `HOMEBACKOFF` steps, homing fails with
   `HOMING_FAILED`.
2. **Approach.** Move toward the switch in the `HOMEDIR` direction at
   `HOMESPEED`, using the normal trapezoidal generator with the configured
   `ACCEL` for a gentle ramp. The switch is sampled on every step. A trigger is
   recognised only after two consecutive asserted samples. On trigger, the
   current pulse is completed, no further approach steps are emitted, and the
   core proceeds to back-off.
3. **Back-off.** Reverse direction and move `HOMEBACKOFF` steps away from the
   switch at `HOMESPEED`, using the normal trapezoidal generator. If the switch
   is still asserted after the back-off completes, homing fails with
   `HOMING_FAILED`.
4. **Set zero.** On successful completion, set `position_steps = 0`. The
   cumulative `step_count` is not reset.

The zero position is therefore the backed-off position, not the switch
trigger position. `HOME` replies immediately with `OK HOMING`; completion is
observed through `STATUS` (state returns to `IDLE`) and the fault flags.

### 4.3 Switch never triggers

`HOMELIMIT` is the maximum number of approach steps allowed in step 2. Its
accepted range is 70,000 to 1,000,000 steps: at least 10,000 steps more than
the 60,000-step nominal full travel. The default is 100,000 steps.

- If the approach reaches `HOMELIMIT` steps without a recognised trigger, the
  core stops immediately, sets `HOMING_FAILED`, and remains in `FAULT`.
- The position counter retains the exact number of steps actually emitted. It
  is not zeroed.
- The core does not retry automatically. The operator must issue `CLEARFAULT`
  and then `HOME` again.
- The same failure occurs if the switch remains asserted after the initial
  back-off or after the final back-off.

### 4.4 Limit hit during a normal move

If `LIMITEN` is 1 and the limit switch is asserted during a non-homing move,
the core stops after completing the current pulse, sets `LIMIT_HIT`, and
abandons the remaining target. The position counter retains all emitted steps.
No new motion is accepted until `CLEARFAULT` is issued.

A limit assertion during homing approach is the expected trigger and MUST NOT
set `LIMIT_HIT`.

---

## 5. A4988 step and direction timing

The values below are taken from the Allegro MicroSystems **A4988 datasheet,
Rev. 8, dated 5 April 2022**, from **Figure 1, "Logic Interface Timing
Diagram", and its accompanying timing table on page 6** (of the 20-page
revision). The table's column heading is "Typ."; the datasheet text describes
`tA` and `tB` as minimum pulse widths. This specification treats all four
values as minimums.

| Parameter | Symbol | Datasheet value | Core minimum | Core default |
| --- | --- | --- | --- | --- |
| STEP minimum HIGH pulse width | `tA` | 1 microsecond | `PULSE`, at least 1 microsecond | 2 microseconds |
| STEP minimum LOW pulse width | `tB` | 1 microsecond | `PULSE`, at least 1 microsecond | 2 microseconds |
| Setup time, input change to STEP rising edge | `tC` | 200 nanoseconds | `DIRSETUP`, at least 1 microsecond | 2 microseconds |
| Hold time, STEP rising edge to input change | `tD` | 200 nanoseconds | `DIRHOLD`, at least 1 microsecond | 2 microseconds |

The HAL timer resolution is 1 microsecond, so the 200 nanosecond setup and hold
requirements cannot be represented as a smaller delay. Any non-zero programmed
delay is at least 1 microsecond, which is greater than 200 nanoseconds and
therefore satisfies the datasheet minimum.

The core enforces:

- STEP HIGH time at least `PULSE` and at least 1 microsecond.
- STEP LOW time at least `PULSE` and at least 1 microsecond.
- DIR stable for at least `DIRSETUP` microseconds before the first STEP rising
  edge of a move.
- DIR stable for at least `DIRHOLD` microseconds after the last STEP rising
  edge of a move.

If a different datasheet revision is used, these values MUST be re-verified
against that revision before hardware validation.

---

## 6. Runtime parameters and command interface

All parameters are held in RAM and are settable at runtime through the command
interface. No recompilation is required. Defaults are restored by `RESET` or by
power-on.

### 6.1 Parameter table

| Name | Default | Minimum | Maximum | Notes |
| --- | ---: | ---: | ---: | --- |
| `SPEED` | 200 | 1 | 4000 | steps/s |
| `ACCEL` | 400 | 1 | 100000 | steps/s^2 |
| `PULSE` | 2 | 1 | 1000 | STEP HIGH and LOW time, microseconds |
| `DIRSETUP` | 2 | 1 | 1000 | DIR setup time, microseconds |
| `DIRHOLD` | 2 | 1 | 1000 | DIR hold time, microseconds |
| `DIRINV` | 0 | 0 | 1 | 0 = normal, 1 = invert DIR pin |
| `MICROSTEP` | 16 | 1 | 16 | One of 1, 2, 4, 8, 16 |
| `DRYRUN` | 0 | 0 | 1 | 1 = no pin writes; timing and counters still run |
| `HOMESPEED` | 100 | 1 | 1000 | steps/s |
| `HOMEBACKOFF` | 50 | 0 | 100000 | steps |
| `HOMELIMIT` | 100000 | 70000 | 1000000 | maximum approach steps; must exceed the 60,000-step nominal full travel by at least 10,000 steps |
| `HOMEDIR` | -1 | -1 | +1 | -1 or +1 |
| `LIMITEN` | 1 | 0 | 1 | 1 = stop on limit during normal moves |

The defaults are deliberately conservative: low speed, gentle acceleration,
short pulses, and 16 microsteps.

`HOMELIMIT` has a numeric floor of 70,000 steps because the nominal full travel
is 60,000 steps and a 10,000-step margin is required. The default of 100,000
steps provides a 40,000-step margin. A smaller value is rejected; the core does
not accept a value and then rely on a separate "unsafe" heuristic.

### 6.2 Safety constraints

Acceptance is defined exactly by the numeric ranges and discrete sets in
Section 6.1 plus the cross-constraints below. A `SET` command is rejected with
`ERR RANGE <PARAM>` and the parameter is left unchanged if any of the following
is true:

- The value is outside the table range.
- `MICROSTEP` is not exactly 1, 2, 4, 8, or 16.
- `DIRINV`, `DRYRUN`, `LIMITEN`, or `HOMEDIR` is not one of its allowed
  discrete values.
- The value is not a valid decimal integer or overflows the parser.
- The new `SPEED` would make `1,000,000 / SPEED < 2 * PULSE + 1`, so that a
  STEP pulse could not fit between rising edges.
- The new `PULSE` would make `1,000,000 / SPEED < 2 * PULSE + 1` with the
  current `SPEED`, or the same condition for `HOMESPEED`.
- The new `HOMESPEED` would make `1,000,000 / HOMESPEED < 2 * PULSE + 1`.

All `SET` commands are rejected with `ERR BUSY` while a move or homing
operation is active. Parameter changes take effect at the next move or homing
operation. `MICROSTEP` is applied immediately while idle, but does not rescale
the position counter.

A `MOVE` command is rejected with `ERR RANGE` if its magnitude exceeds
1,000,000 steps or if the resulting position would overflow `int32_t`.

### 6.3 Command syntax

Commands are ASCII lines. Parsing is case-insensitive. Tokens are separated by
one or more spaces or tabs. Numeric values are decimal integers with an
optional leading `+` or `-`. A line ends with `\n` or `\r\n`. The maximum line
length is 64 bytes, excluding the terminator. Each command produces exactly one
reply line terminated by `\n`. Motion is asynchronous: a command that starts
motion replies after validation and start, not after completion. Completion and
progress are observed with `STATUS`.

| Command | Reply | Notes |
| --- | --- | --- |
| `MOVE <signed_steps>` | `OK MOVE <signed_steps>` | Accepted. |
| `MOVE <signed_steps>` | `ERR BUSY` | A move or homing operation is active. Sets `MOVE_REJECTED`. |
| `MOVE <signed_steps>` | `ERR RANGE` | Magnitude or position overflow. Sets `MOVE_REJECTED`. |
| `MOVE <signed_steps>` | `ERR FAULT` | Blocking fault active. Sets `MOVE_REJECTED`. |
| `STOP` | `OK STOPPING` | Decelerate to zero and abandon the target. |
| `STOP` | `OK IDLE` | Already idle. |
| `HOME` | `OK HOMING` | Homing started. |
| `HOME` | `ERR BUSY` | A move or homing operation is active. Sets `MOVE_REJECTED`. |
| `HOME` | `ERR FAULT` | Blocking fault active. Sets `MOVE_REJECTED`. |
| `SET <PARAM> <value>` | `OK <PARAM> <value>` | Accepted. |
| `SET <PARAM> <value>` | `ERR RANGE <PARAM>` | Value rejected; old value retained. |
| `SET <PARAM> <value>` | `ERR BUSY` | Motion active; no change. |
| `SET <PARAM> <value>` | `ERR UNKNOWN` | Unknown parameter. |
| `GET <PARAM>` | `OK <PARAM> <value>` | Current value. |
| `GET <PARAM>` | `ERR UNKNOWN` | Unknown parameter. |
| `STATUS` | `STATUS state=<state> pos=<n> steps=<n> last_interval_us=<n> faults=0x<hex>` | Telemetry snapshot. |
| `CLEARFAULT` | `OK` | Clear all fault flags when idle. |
| `CLEARFAULT` | `ERR BUSY` | Motion active. |
| `RESET` | `OK RESET` | Restore defaults, position 0, step count 0, faults cleared. |
| `RESET` | `ERR BUSY` | Motion active. |
| any unknown command | `ERR UNKNOWN` | No state change. |
| malformed command | `ERR SYNTAX` | No state change. |

State values are `IDLE`, `ACCEL`, `CRUISE`, `DECEL`, `HOMING`, and `FAULT`.

Fault bits in the `STATUS` reply are:

| Bit | Mask | Name |
| --- | ---: | --- |
| 0 | 0x01 | `MOVE_REJECTED` |
| 1 | 0x02 | `LIMIT_HIT` |
| 2 | 0x04 | `PULSE_TOO_SHORT` |
| 3 | 0x08 | `HOMING_FAILED` |

Example replies:

- `MOVE 1000` -> `OK MOVE 1000`
- `MOVE -1000` -> `OK MOVE -1000`
- `MOVE 0` -> `OK MOVE 0`
- `SET SPEED 250` -> `OK SPEED 250`
- `SET SPEED 0` -> `ERR RANGE SPEED`
- `GET SPEED` -> `OK SPEED 250`
- `STATUS` -> `STATUS state=IDLE pos=0 steps=1234 last_interval_us=0 faults=0x00`
- `CLEARFAULT` -> `OK`

---

## 7. Telemetry

The core reports the following values through `STATUS`:

| Field | Type | Meaning |
| --- | --- | --- |
| `state` | enumeration | `IDLE`, `ACCEL`, `CRUISE`, `DECEL`, `HOMING`, or `FAULT` |
| `pos` | signed 32-bit | Exact signed position in emitted steps |
| `steps` | unsigned 64-bit | Cumulative STEP rising edges since reset |
| `last_interval_us` | unsigned 32-bit | Time between the last two STEP rising edges; 0 if fewer than two edges since reset |
| `faults` | unsigned 8-bit | Fault bit mask from Section 6.3 |

Fault behaviour:

- `MOVE_REJECTED` is set when a `MOVE` or `HOME` is rejected because of
  `ERR BUSY`, `ERR RANGE`, or `ERR FAULT`. It is informational and does not by
  itself block motion.
- `LIMIT_HIT` is set when the limit switch is asserted during a non-homing move
  with `LIMITEN = 1`. It stops motion and is blocking.
- `PULSE_TOO_SHORT` is set if the core detects that an actual STEP HIGH or LOW
  time is shorter than `PULSE` or shorter than 1 microsecond, or that a timer
  callback arrived too late to honour the minimum interval. It is blocking.
- `HOMING_FAILED` is set when the approach reaches `HOMELIMIT` without a
  trigger, when the switch remains asserted after an initial or final
  back-off, or when the back-off cannot release the switch. It is blocking.

Blocking faults (`LIMIT_HIT`, `PULSE_TOO_SHORT`, `HOMING_FAILED`) stop all
motion and prevent new `MOVE` or `HOME` commands until `CLEARFAULT` is issued.
`CLEARFAULT` clears all four flags and returns the state to `IDLE` when no
motion is active. It does not modify the position counter or step count.

`last_interval_us` is updated on every STEP rising edge. In dry-run mode, the
same telemetry is updated as if STEP edges had been emitted, but no pins are
toggled.

---

## 8. Measurable success criteria

Each criterion is tested on a PC with the mock HAL and simulated timer. The
reference profile used for comparison may be computed with floating point in
the test harness; the core itself remains integer-only.

| No. | Criterion | Number | Test method and pass condition |
| ---: | --- | --- | --- |
| 1 | Total steps emitted equals the target | 10,000 random accepted moves plus boundary targets 0, 1, 2, 3, 7, 100, 1,000, 10,000 | Mock counts STEP rising edges. For every accepted move, count must equal the target magnitude exactly. `MOVE 0` must produce zero edges. Pass: 100 percent exact. |
| 2 | Per-interval error is under 1 percent at named speeds | Speeds 100, 250, 500, 1,000, 2,000, 4,000 steps/s (ideal cruise intervals 10,000, 4,000, 2,000, 1,000, 500, 250 microseconds); accelerations 100, 1,000, 10,000, 100,000 steps/s^2; 1,000 random triangle and trapezoid moves per speed | Compare every emitted interval with the reference time-position profile. Require maximum relative error < 1.0 percent and RMS relative error < 0.5 percent at every named speed. The worst analytic point is 4,000 steps/s: 1.01 / 250 = 0.404 percent. Pass: all runs. |
| 3 | Full-range exhaustive interval sweep | Every integer `SPEED` from 1 to 4,000, every integer `ACCEL` from 1 to 100,000, every move length `D` from 1 to 1,000,000, and every step `n` from 1 to `D`; this is a long-running offline sweep | For every reachable interval, record measured absolute and relative error against the ideal. Report the overall maximum and the 100 worst cases. Pass: measured maximum absolute <= 1.01 microseconds and measured maximum relative < 1.0 percent. Until this sweep completes, 1.01 microseconds is only the analytic bound, not a measured claim. |
| 4 | Cumulative total move time error | Move lengths 1, 100, 10,000, 1,000,000 steps at speeds 100, 1,000, 2,000, 4,000 steps/s and accelerations 100, 1,000, 100,000 steps/s^2 | Compare the actual last STEP rising edge time with ideal `T(D)`. Require absolute error <= 1.0 microsecond for every move and no growth with move length. A relative-interval implementation fails this test by construction. Pass: all runs. |
| 5 | Peak speed and acceleration within tolerance | Same 1,000 runs as criterion 2 | Estimate speed from `1e6 / interval`; estimate acceleration over a 10-step moving average. Require peak speed <= `SPEED * 1.01 + 1` step/s. For moves of at least 10 steps, require peak acceleration <= `ACCEL * 1.05`. For moves shorter than 10 steps, check peak speed only. Pass: all runs. |
| 6 | No STEP pulse shorter than the minimum | 1,000,000 random moves, including `PULSE = 1`, `SPEED = 4,000`, and direction reversals | Mock records every edge with microsecond timestamps. Require every STEP HIGH and LOW time >= `PULSE` and >= 1 microsecond. Require every DIR setup >= `DIRSETUP` and every DIR hold >= `DIRHOLD`. Pass: zero violations. |
| 7 | Position counter exact after 1,000,000 random moves | 1,000,000 random commands using a deterministic seed, including accepted moves, zero moves, rejected moves, `STOP`, and homing | Maintain an independent `int64_t` reference position and `uint64_t` reference step count. Compare with the core after every accepted move. Require exact equality, no `int32_t` overflow, and no drift. Pass: 100 percent exact. |
| 8 | Every out-of-limit parameter is rejected | Every parameter at `min-1`, `min`, `max`, and `max+1` using the numeric limits in Section 6.1; all invalid discrete values; non-numeric and overflowing values; all cross-constraint violations; 10,000 random invalid commands | Each must reply with the correct `ERR RANGE` or `ERR SYNTAX`, leave the previous parameter value unchanged, start no motion, and produce no STEP edges. Pass: 100 percent rejected. |
| 9 | Homing failure is bounded | 100 runs with a switch that never asserts, using `HOMELIMIT` at its default 100,000 and at its minimum 70,000 | Require the core to stop within `HOMELIMIT + 1` approach steps, set `HOMING_FAILED`, retain the exact emitted position, and refuse further motion until `CLEARFAULT`. Pass: all runs. |

---

## 9. Test environment and limitations

All testing before hardware exists uses a simulated timer and mock pins. The
simulated timer has no interrupt latency, USB traffic, DMA activity, or other
scheduling jitter; the interval and cumulative criteria in Section 8 are
deterministic-timer criteria.

- The simulated timer supplies virtual microseconds and invokes scheduled
  callbacks deterministically.
- The mock pins record every STEP and DIR write with timestamps, so pulse
  widths, direction setup and hold times, interval errors, peak speed, and peak
  acceleration can be measured.
- The mock limit input can be held inactive, asserted at a chosen step, or held
  asserted to exercise homing failure.
- The mock timer can inject late callbacks to verify `PULSE_TOO_SHORT`
  detection.
- Tests are deterministic and repeatable on a PC.

The following are **not tested** until real hardware exists:

- Real timer jitter, interrupt latency, and scheduler overrun.
- Interrupt latency from USB traffic, DMA, flash access, and other sources,
  which can widen intervals beyond the deterministic bounds and can trigger
  `PULSE_TOO_SHORT`.
- Electrical pulse shape, driver input thresholds, and A4988 timing margins.
- Motor stalls, missed steps, resonance, and mechanical backlash.
- Limit-switch bounce, noise, and electrical debounce behaviour.
- A4988 current limiting, thermal behaviour, and microstep accuracy.
- Achievable real-world speed and acceleration.

The core's correctness claims in this specification apply only to the
simulated environment. Real timing, stalls, and resonance remain unverified
until hardware validation is performed.
