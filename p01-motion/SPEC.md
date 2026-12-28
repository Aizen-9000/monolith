# Stepper Motion Core Specification

| Item | Value |
| --- | --- |
| Project | `p01-motion` |
| Language | C99 |
| Target | RP2040 (ARM Cortex-M0+, no floating-point unit) |
| Motor driver | Allegro A4988 |
| Document status | Implemented and verified; see Section 8. |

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
| `hal_limit_read(void)` | Return the raw electrical level(s) of the limit input channel(s): bit `i` is `1` when physical channel `i` is electrically high and `0` when low. The core applies `LIMITPOL`; the HAL MUST NOT apply polarity. |
| `hal_time_us(void)` | Return a free-running unsigned 32-bit microsecond timer. |
| `hal_schedule_us(uint32_t delay_us, void (*callback)(uint32_t now_us))` | Schedule a one-shot callback for the timer tick `now_us + delay_us`. If that tick has already passed, invoke as soon as possible. Scheduling a new event replaces any pending event. The callback argument is the actual dispatch time. |
| `hal_schedule_kind_us(uint8_t kind, uint32_t delay_us, void (*callback)(uint32_t now_us))` | Schedule a one-shot callback tagged with `HAL_CB_DIR`, `HAL_CB_STEP_RISE`, `HAL_CB_STEP_FALL`, or `HAL_CB_SAMPLE` for callback-kind-specific latency injection and profiling. Scheduling replaces any pending event. |
| `hal_cancel_schedule(void)` | Cancel the pending one-shot callback, if any. |
| `hal_microstep_write(uint8_t microsteps)` | Set MS1, MS2, and MS3 for 1, 2, 4, 8, or 16 microsteps per full step. |

The hardware abstraction layer (HAL) contract is:

- The timer is a 1 microsecond tick counter, monotonic modulo 2^32
  microseconds. The core measures elapsed time as
  `(uint32_t)(now_us - earlier_us)`; unsigned wrap is intentional.
- Scheduling an integer delay of `N` microseconds targets timer tick
  `now_us + N`. The HAL MUST schedule that tick, not merely "not before" it.
  A callback may still run later if interrupts are delayed; that latency is
  reported according to Section 2.4 and is deterministic only when injected by
  the mock HAL.
- A scheduled callback is one-shot. The core must schedule the next event from
  inside the callback or from a later command. Callback lateness is measured
  against the scheduled target; see Section 2.4.
- The core never busy-waits. STEP pulses and subsequent step events are driven
  by scheduled callbacks.
- `hal_step_write` and `hal_dir_write` are the only motion outputs. The core
  itself decides pulse polarity and pulse duration.
- The HAL MUST NOT change STEP or DIR on its own.
- Callback execution time is outside the core's control. A late callback is
  reported and counted as specified in Section 2.4; only a real pulse-width,
  minimum-interval, or DIR setup/hold violation sets the blocking
  `PULSE_TOO_SHORT` fault.
- The RP2040 firmware allocates a two-entry alarm pool. The Pico SDK invokes an
  alarm callback before returning the fired entry to the pool's free list, so a
  callback that schedules its successor cannot rely on reusing the firing entry;
  one entry is insufficient. If the pool is unavailable, the firmware refuses
  `MOVE` and `HOME` with `ERR ALARM` and disables the driver (Section 6.4).

When an output is written, the pin-write order is normative:

- **STEP rising edge.** The core MUST write STEP high first with
  `hal_step_write(true)`, then read `t = hal_time_us()`. That post-write
  timestamp is the pulse origin and the timestamp used to schedule the STEP
  falling edge at `t + max(PULSE, 1)`. The rising-edge write is the counted
  edge; the profile target tick still controls when the rising callback is
  scheduled.
- **DIR write.** The core MUST write DIR first with `hal_dir_write(level)`,
  then read `t = hal_time_us()`. That post-write timestamp is the origin for
  the `DIRSETUP` delay and for scheduling the first STEP rising edge of the
  move.
- **STEP falling edge.** The core writes STEP low immediately with
  `hal_step_write(false)` and needs no post-write timestamp to schedule an
  event.

The post-write timestamp is used for pulse-width and DIR setup/hold
measurement and for scheduling the next event. It is **not** used as the
callback dispatch time for lateness; lateness uses the dispatch time at
callback entry before any pin write (Section 2.4). Profile times `T(n)` in
Section 2.2 remain the scheduled times. With zero injected callback latency
and zero modeled pin-write delay, the existing zero-latency timing results do
not change.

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

The target ticks `T(n)` remain the **scheduled** times even when a callback is
late. After a DIR write, the origin for the first scheduled STEP rising edge is
the DIR post-write timestamp plus `DIRSETUP` (Section 1). After a STEP rising
write, the STEP falling edge is scheduled from the STEP post-write timestamp
plus `max(PULSE, 1)`. The next STEP rising edge remains scheduled from the
profile target `T(n+1)`, not from an accumulated rounded interval. With zero
injected latency and zero modeled write delay, these rules reproduce the
existing timing results.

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
| Exact-tick HAL scheduling | 0 | 0 | Required by Section 1. Zero-latency baseline. Deterministic latency injection is tested under the `LATETHRESH` rules; real interrupt jitter remains untested until hardware exists. |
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
retained to keep the bound at 1.01 microseconds with zero injected callback
latency and zero modeled write delay. A HAL that can be later than one tick, or
real interrupt latency and USB traffic, can exceed 1 percent and is untested in
hardware. The mock HAL injects deterministic callback latency to verify
`LATE_CALLBACK`, `late`, `late_max`, and pulse-width safety (Section 8,
criteria 10 and 11); injected latency is not a substitute for hardware timing
measurement.

Maximum step rate and relative error: the maximum allowed rate is 4000 steps/s
(Section 6.1), giving a shortest ideal interval of 250 microseconds. The
analytic per-interval relative error there is at most 1.01 / 250 = **0.404
percent**, below 1 percent. At 100 steps/s (10,000 microseconds) it is at most
0.0101 percent.

### 2.4 Callback lateness

For every callback invoked by the timer, the **dispatch time** is the time at
callback entry before any pin write. The **scheduled target** is the tick
passed to `hal_schedule_us`. Define signed lateness as
`(int32_t)(actual_dispatch_time_us - scheduled_target_us)`, using modulo-2^32
arithmetic. Negative lateness means early and is not late.

A callback is late when its lateness is **strictly greater** than the configured
`LATETHRESH` in microseconds. Lateness equal to `LATETHRESH` is not late.
`LATETHRESH = 0` flags any positive lateness.

Every late callback:

- sets `LATE_CALLBACK` (`0x10`),
- increments the 32-bit `late` counter, saturating at `UINT32_MAX`, and
- updates `late_max` with the largest positive lateness observed.

`late_max` is an unsigned 32-bit value in microseconds, initialized to `0` at
reset. It tracks the largest positive lateness seen on any scheduled callback
since reset, whether or not that callback exceeded `LATETHRESH`; early
callbacks never reduce it. It saturates at `UINT32_MAX`.

`LATE_CALLBACK` is **informational** and is not in the blocking fault mask
`0x0E`. A late callback never stops motion by itself:

- A late STEP-rise callback still writes STEP high, counts the step, and
  completes its pulse to at least `PULSE`; it emits no extra step.
- A late DIR callback still writes DIR and continues normally.
- A late callback during homing or STOP deceleration does not abort or change
  that operation unless a real pulse-width, minimum-interval, or DIR
  setup/hold violation also occurs.

`PULSE_TOO_SHORT` and real pulse-width or DIR setup/hold violations remain
blocking faults exactly as in Section 7. Every late callback increments `late`
even when other fault flags are set in the same callback, and flags may
combine; no priority ordering is required. `CLEARFAULT` clears the
`LATE_CALLBACK` bit but preserves `late` and `late_max`. `RESET` clears both.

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
- If the new move has the opposite logical direction, DIR is written first,
  then the post-write `hal_time_us()` timestamp is read (Section 1). The core
  waits at least `DIRSETUP` microseconds from that post-write time before the
  first STEP rising edge.
- DIR remains stable for the whole move and for at least `DIRHOLD`
  microseconds after the actual post-write timestamp of the last STEP rising
  edge.
- A late DIR callback still writes DIR, increments `late`, sets the
  informational `LATE_CALLBACK` flag, and continues normally.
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

A `MOVE` is rejected with `ERR POSITION` and sets `MOVE_REJECTED` if the
position is invalid (Section 4.1). `MOVE 0` is also rejected with `ERR POSITION`
while the position is invalid.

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
- The core maintains a `position_valid` flag. Core initialization sets it to
  true on both host and firmware; the carriage position is then only as good as
  the operator's manual placement. A firmware that cannot guarantee the
  carriage is at the assumed position must call the core abort routine during
  boot, before accepting commands, to mark the position invalid. The flag is
  set true again only after a successful `HOME`.
- Toggling `DRYRUN` (`0` to `1` or `1` to `0`) sets `position_valid` to false.
  Until a successful `HOME`, `MOVE` (including `MOVE 0`) returns `ERR POSITION`.
- Accepting a `HOME` command clears `position_valid` immediately, even if the
  position was valid before the command, and keeps it invalid for the entire
  homing operation. A failed `HOME` or a `STOP` during `HOME` leaves the
  position invalid. Only successful completion of `HOME` sets
  `position_valid` to true again and zeroes the position counter.
- An abort cancels the pending callback, stops motion, enters `IDLE`, clears
  faults, drives STEP low if it was high, and sets `position_valid` to false.
  The last position value is retained only as invalid data.
- While the position is invalid, `STATUS` reports `pos=INVALID`; `MOVE`
  (including `MOVE 0`) is rejected with `ERR POSITION` and sets
  `MOVE_REJECTED`; `HOME` remains available and revalidates the position on
  successful completion. A failed `HOME` leaves the position invalid.
- `CLEARFAULT` and `RESET` preserve `position_valid`. If the position was
  invalid, `STATUS` continues to report `pos=INVALID` and `MOVE` continues to
  return `ERR POSITION` until a successful `HOME`. `RESET` still restores the
  internal position counter to zero and restores all other defaults.

### 4.2 Homing sequence

`HOME` uses the runtime parameters `HOMEDIR` (+1 or -1), `HOMESPEED`,
`HOMEBACKOFF`, and `HOMELIMIT`.

Preconditions:

- The core MUST be `IDLE`.
- A blocking fault (`LIMIT_HIT`, `PULSE_TOO_SHORT`, or `HOMING_FAILED`) MUST be
  cleared with `CLEARFAULT` before homing.
- `MOVE_REJECTED` and `LATE_CALLBACK` are informational and do not block
  homing.
- Position validity is not required. If the position is invalid, `HOME` remains
  available (subject to the idle and blocking-fault preconditions) and
  revalidates the position on successful completion.

The homing sequence is:

1. **Initial switch check.** If the debounced limit state (Sections 4.5 and
   4.6) is already asserted, move away from the switch in the direction
   opposite to `HOMEDIR` at `HOMESPEED` for at most `HOMEBACKOFF` steps,
   stopping as soon as the debounced state deasserts. If the debounced state is
   still asserted after `HOMEBACKOFF` steps, homing fails with `HOMING_FAILED`.
2. **Approach.** Move toward the switch in the `HOMEDIR` direction at
   `HOMESPEED`, using the normal trapezoidal generator with the configured
   `ACCEL` for a gentle ramp. The limit sample is processed once per STEP
   falling edge through the shared debounce filter (Section 4.5). On a
   debounced asserted trigger, the current pulse is completed, no further
   approach steps are emitted, and the core proceeds to back-off.
3. **Back-off.** Reverse direction and move `HOMEBACKOFF` steps away from the
   switch at `HOMESPEED`, using the normal trapezoidal generator. If the
   debounced state is still asserted after the back-off completes, homing
   fails with `HOMING_FAILED`.
4. **Set zero and validate.** `position_valid` is cleared when homing starts
   (Section 4.1). On successful completion, set `position_steps = 0` and mark
   the position valid. The cumulative `step_count` is not reset. A failed
   `HOME` or a `STOP` during `HOME` leaves the position invalid.

The zero position is therefore the backed-off position, not the switch
trigger position. `HOME` replies immediately with `OK HOMING`; completion is
observed through `STATUS` (state returns to `IDLE`) and the fault flags.

### 4.3 Switch never triggers

`HOMELIMIT` is the maximum number of approach steps allowed in step 2. Its
accepted range is 70,000 to 1,000,000 steps. The nominal full travel is 150 mm
= 60,000 steps; the 70,000-step floor adds a 10,000-step margin. The default is
70,000 steps, the smallest accepted value.

- If the approach reaches `HOMELIMIT` steps without a recognised trigger, the
  core stops immediately, sets `HOMING_FAILED`, and remains in `FAULT`.
- The position counter retains the exact number of steps actually emitted. It
  is not zeroed.
- The core does not retry automatically. The operator must issue `CLEARFAULT`
  and then `HOME` again.
- The same failure occurs if the switch remains asserted after the initial
  back-off or after the final back-off.

At the default `ACCEL` of 400 steps/s^2, the default `HOMESPEED` of 1000
steps/s bounds a 70,000-step failed approach to `70000 / 1000 + 1000 / 400 =
72.5 s` for the trapezoidal profile. Including up to two default 50-step
triangular back-off phases (`2 * sqrt(50 / 400) = 0.71 s` each), a failed
homing operation is bounded below 74 s. The previous default of 100 steps/s
took 700.25 s for the approach alone.

### 4.4 Limit hit during a normal move

If `LIMITEN` is 1 and the debounced limit state is asserted during a non-homing
move, the core stops after completing the current pulse, sets `LIMIT_HIT`, and
abandons the remaining target. The position counter retains all emitted steps.
No new motion is accepted until `CLEARFAULT` is issued.

A limit assertion during homing approach is the expected trigger and MUST NOT
set `LIMIT_HIT`.

### 4.5 Limit input debounce

Every limit observation uses one shared debounce filter: the initial homing
check, homing release, approach and back-off, normal-move `LIMITEN`, and homing
failure checks. Raw `hal_limit_read()` results MUST NOT directly trigger,
release, or fail any operation.

A limit decision is accepted only after two consecutive raw samples taken at
distinct `hal_time_us()` values agree. A sample taken at the same timestamp as
the preceding stored sample is ignored. The filter stores the most recent
distinct-timestamp sample plus the currently accepted debounced state; the
debounced state is `unknown` until the first pair of consecutive distinct-time
samples agree. After that, a new pair of consecutive agreeing samples accepts
a transition to the new state.

Filter initialisation for a `MOVE` or `HOME` command is:

1. At command acceptance, take sample S1 at `t1 = hal_time_us()` after applying
   `LIMITPOL` (Section 4.6).
2. Take sample S2 in the callback that precedes the first STEP rising edge:
   - if a DIR write is required, in the DIR-setup callback after the DIR write,
     using its post-write time;
   - if no DIR write is required, in the first STEP-rise callback before
     writing STEP high, using its dispatch time.
3. S1 and S2 must have distinct timestamps. If `t2 == t1`, ignore S2 and
   schedule a one-shot sample callback at `t1 + 1 us` to obtain a distinct
   second sample before the first STEP rising edge. This is start-up
   initialisation and is not a pause during active motion.
4. If the two samples disagree, the filter remains `unknown` and further
   one-shot samples at consecutive distinct times are scheduled until two
   consecutive samples agree; the first STEP rising edge is held off until the
   filter has an accepted state. No busy-wait is allowed.

Once motion has started, one raw sample is taken per STEP falling edge. Motion
does not pause while a confirming sample is pending; if a sample creates a new
candidate state, motion continues until a second agreeing distinct-time sample
accepts it. The sample time for a falling-edge sample is the falling callback's
dispatch time. On accepting an asserted state during a normal move with
`LIMITEN = 1`, the core stops after the current pulse and sets `LIMIT_HIT`; it
does not emit another rising edge. If the debounced state is already asserted
during initialisation at command acceptance and `LIMITEN = 1`, no STEP edge is
emitted and the core sets `LIMIT_HIT` and enters `FAULT`.

The shared filter is reset to `unknown` when a new `MOVE` or `HOME` command is
accepted and whenever `LIMITPOL` changes value. It is not reset between phases
of one `HOME` operation; the same filter state carries from release to
approach to back-off. A homing trigger or release is a debounced-state
transition; the two-sample rule in this section replaces the former
approach-only consecutive-sample rule.

### 4.6 Limit input polarity and fail-safe wiring

`LIMITPOL` selects the asserted electrical level for all limit inputs:

- `LIMITPOL = 0` (default): active-low. An electrically low input is asserted.
  This is the normal wiring for a normally-open switch to ground with a
  pull-up.
- `LIMITPOL = 1`: active-high. An electrically high input is asserted. This is
  the fail-safe wiring for a normally-closed switch to ground with a pull-up:
  actuating the switch or breaking the wire opens the circuit, the input is
  pulled high, and the core sees it as asserted.

The HAL returns raw electrical levels per channel. The core applies polarity
per channel before debounce. If `raw` is encoded as `1` when the electrical
input is low and `0` when high, `logical_asserted = raw XOR LIMITPOL`.
Equivalently, if `raw_high` is `1` when the electrical input is high, then
`logical_asserted = (!raw_high) XOR LIMITPOL`. Any asserted channel wins; no
channel may mask another asserted channel.

`LIMITPOL` is settable only while idle, is preserved across `CLEARFAULT`, and
is restored to `0` by `RESET`. Changing its value resets the debounce filter to
`unknown`. Polarity remains in the core for the mock and RP2040 builds; no HAL
polarity setter is required.

Fail-safe requirement: with `LIMITPOL = 1`, a disconnected (floating-high)
normally-closed input MUST be treated as asserted. `HOME` must therefore take
the initial-switch-check path and either release safely or fail with
`HOMING_FAILED`; it MUST NOT silently treat the broken wire as clear. If the
input cannot deassert during release or back-off, homing must fail. A broken
wire must never allow a normal move with `LIMITEN = 1` to proceed as if clear.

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
| STEP minimum HIGH pulse width | `tA` | 1 microsecond | `PULSE`, at least 1 microsecond | 10 microseconds |
| STEP minimum LOW pulse width | `tB` | 1 microsecond | `PULSE`, at least 1 microsecond | 10 microseconds |
| Setup time, input change to STEP rising edge | `tC` | 200 nanoseconds | `DIRSETUP`, at least 1 microsecond | 2 microseconds |
| Hold time, STEP rising edge to input change | `tD` | 200 nanoseconds | `DIRHOLD`, at least 1 microsecond | 2 microseconds |

The HAL timer resolution is 1 microsecond, so the 200 nanosecond setup and hold
requirements cannot be represented as a smaller delay. Any non-zero programmed
delay is at least 1 microsecond, which is greater than 200 nanoseconds and
therefore satisfies the datasheet minimum. The A4988 minimum for `tA` and `tB`
is **1 microsecond** (Figure 1 and its timing table, page 6); the default
`PULSE` is 10 microseconds to provide margin. `PULSE` may be set to the core
minimum of 1 microsecond only when the `SPEED`/`HOMESPEED` cross-constraint in
Section 6.2 permits it.

The core enforces:

- STEP HIGH time at least `PULSE` and at least 1 microsecond. The high pulse
  starts at the STEP rising write and is measured from the STEP post-write
  timestamp; the falling-edge schedule is traced from that post-write value
  (Section 1), not from the scheduled target.
- STEP LOW time at least `PULSE` and at least 1 microsecond. The falling edge
  writes low immediately and needs no post-write timestamp.
- DIR stable for at least `DIRSETUP` microseconds before the first STEP rising
  edge of a move, measured from the DIR post-write timestamp.
- DIR stable for at least `DIRHOLD` microseconds after the last STEP rising
  edge of a move, measured from the STEP rising post-write timestamp.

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
| `PULSE` | 10 | 1 | 1000 | STEP HIGH and LOW time, microseconds; A4988 `tA`/`tB` minimum is 1 microsecond |
| `DIRSETUP` | 2 | 1 | 1000 | DIR setup time, microseconds |
| `DIRHOLD` | 2 | 1 | 1000 | DIR hold time, microseconds |
| `DIRINV` | 0 | 0 | 1 | 0 = normal, 1 = invert DIR pin |
| `MICROSTEP` | 16 | 1 | 16 | One of 1, 2, 4, 8, 16 |
| `DRYRUN` | 0 | 0 | 1 | 1 = no pin writes; timing and counters still run |
| `HOMESPEED` | 1000 | 1 | 1000 | steps/s |
| `HOMEBACKOFF` | 50 | 0 | 100000 | steps |
| `HOMELIMIT` | 70000 | 70000 | 1000000 | maximum approach steps; nominal 150 mm travel is 60,000 steps, plus a 10,000-step margin |
| `HOMEDIR` | -1 | -1 | +1 | -1 or +1 |
| `LIMITEN` | 1 | 0 | 1 | 1 = stop on limit during normal moves |
| `LATETHRESH` | 10 | 0 | 1000000 | Maximum allowed callback lateness, microseconds; 0 flags any positive lateness |
| `LIMITPOL` | 0 | 0 | 1 | 0 = active-low, 1 = active-high (normally-closed fail-safe) |

The defaults are deliberately conservative: low speed, gentle acceleration,
short pulses, and 16 microsteps.

`HOMELIMIT` has a numeric floor of 70,000 steps because the nominal 150 mm
full travel is 60,000 steps and a 10,000-step margin is required. The default
is 70,000 steps; the maximum is 1,000,000 steps. A smaller value is rejected;
the core does not accept a value and then rely on a separate "unsafe" heuristic.

### 6.2 Safety constraints

Acceptance is defined exactly by the numeric ranges and discrete sets in
Section 6.1 plus the cross-constraints below. A `SET` command is rejected with
`ERR RANGE <PARAM>` and the parameter is left unchanged if any of the following
is true:

- The value is outside the table range.
- `MICROSTEP` is not exactly 1, 2, 4, 8, or 16.
- `DIRINV`, `DRYRUN`, `LIMITEN`, `LIMITPOL`, or `HOMEDIR` is not one of its
  allowed discrete values.
- The value is not a valid decimal integer or overflows the parser.
- The new `SPEED` would make `1,000,000 / SPEED < 2 * PULSE + 1`, so that a
  STEP pulse could not fit between rising edges.
- The new `PULSE` would make `1,000,000 / SPEED < 2 * PULSE + 1` with the
  current `SPEED`, or the same condition for `HOMESPEED`.
- The new `HOMESPEED` would make `1,000,000 / HOMESPEED < 2 * PULSE + 1`.

All `SET` commands are rejected with `ERR BUSY` while a move or homing
operation is active. Parameter changes take effect at the next move or homing
operation. `MICROSTEP` is applied immediately while idle, but does not rescale
the position counter. Toggling `DRYRUN` (`0` to `1` or `1` to `0`) invalidates
the position (Section 4.1). `LIMITPOL` is applied immediately when accepted
while idle and resets the debounce filter to `unknown`; `LATETHRESH` applies to
subsequent scheduled callbacks without resetting the counter or `late_max`.

A `MOVE` command is rejected with `ERR POSITION` if the position is invalid,
or with `ERR RANGE` if its magnitude exceeds 1,000,000 steps or if the
resulting position would overflow `int32_t`.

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
| `MOVE <signed_steps>` | `ERR POSITION` | Position is invalid (Section 4.1). Sets `MOVE_REJECTED`. |
| `MOVE <signed_steps>` | `ERR FAULT` | Blocking fault active. Sets `MOVE_REJECTED`. |
| `STOP` | `OK STOPPING` | Decelerate to zero and abandon the target. |
| `STOP` | `OK IDLE` | Already idle. |
| `HOME` | `OK HOMING` | Homing started. |
| `HOME` | `ERR BUSY` | A move or homing operation is active. Sets `MOVE_REJECTED`. |
| `HOME` | `ERR FAULT` | Blocking fault active. Sets `MOVE_REJECTED`. |
| any line whose leading token is `MOVE` or `HOME`, including `MOVE 0` | `ERR ALARM` | Firmware-only: alarm pool unavailable. Lexical refusal of any line beginning with `MOVE` or `HOME` before core parsing; does not set `MOVE_REJECTED` and leaves core fault bits unchanged. |
| `SET <PARAM> <value>` | `OK <PARAM> <value>` | Accepted. |
| `SET <PARAM> <value>` | `ERR RANGE <PARAM>` | Value rejected; old value retained. |
| `SET <PARAM> <value>` | `ERR BUSY` | Motion active; no change. |
| `SET <PARAM> <value>` | `ERR UNKNOWN` | Unknown parameter. |
| `GET <PARAM>` | `OK <PARAM> <value>` | Current value. |
| `GET <PARAM>` | `ERR UNKNOWN` | Unknown parameter. |
| `STATUS` | `STATUS state=<state> pos=<n> steps=<n> last_interval_us=<n> late=<n> late_max=<n> faults=0x<hex>` | Telemetry snapshot. `<hex>` is exactly two lower-case hexadecimal digits. `pos=` is `INVALID` when the position is invalid. |
| `CLEARFAULT` | `OK` | Clear all fault flags when idle. Preserves `late`, `late_max`, and position validity. |
| `CLEARFAULT` | `ERR BUSY` | Motion active. |
| `RESET` | `OK RESET` | Restore defaults, position 0, step count 0, `late` 0, `late_max` 0, faults cleared. Preserves position validity; an invalid position remains `pos=INVALID` until successful `HOME`. |
| `RESET` | `ERR BUSY` | Motion active. |
| any unknown command | `ERR UNKNOWN` | No state change. |
| malformed command | `ERR SYNTAX` | No state change. |

State values are `IDLE`, `ACCEL`, `CRUISE`, `DECEL`, `HOMING`, and `FAULT`.

The new parameter commands use the same syntax and error rules as all other
parameters:

| Command | Reply | Notes |
| --- | --- | --- |
| `SET LATETHRESH <v>` | `OK LATETHRESH <v>` | Accepted when `0 <= v <= 1000000` and idle. |
| `SET LATETHRESH <v>` | `ERR RANGE LATETHRESH` | Out of range or invalid integer; old value retained. |
| `SET LATETHRESH <v>` | `ERR BUSY` | Motion active; no change. |
| `GET LATETHRESH` | `OK LATETHRESH <value>` | Current value, default `10`. |
| `SET LIMITPOL <v>` | `OK LIMITPOL <v>` | Accepted only when `v` is exactly `0` or `1` and idle. Changes the value only on acceptance and resets the debounce filter to `unknown`. |
| `SET LIMITPOL <v>` | `ERR RANGE LIMITPOL` | Invalid value; old value retained. |
| `SET LIMITPOL <v>` | `ERR BUSY` | Motion active; no change. |
| `GET LIMITPOL` | `OK LIMITPOL <value>` | Current value, default `0`. |

Fault bits in the `STATUS` reply are:

| Bit | Mask | Name | Class |
| --- | ---: | --- | --- |
| 0 | 0x01 | `MOVE_REJECTED` | Informational |
| 1 | 0x02 | `LIMIT_HIT` | Blocking |
| 2 | 0x04 | `PULSE_TOO_SHORT` | Blocking |
| 3 | 0x08 | `HOMING_FAILED` | Blocking |
| 4 | 0x10 | `LATE_CALLBACK` | Informational |

The blocking fault mask is **`0x0E`** (`LIMIT_HIT | PULSE_TOO_SHORT |
HOMING_FAILED`). The informational fault mask is `0x11` (`MOVE_REJECTED |
LATE_CALLBACK`).

Example replies:

- `MOVE 1000` -> `OK MOVE 1000`
- `MOVE -1000` -> `OK MOVE -1000`
- `MOVE 0` -> `OK MOVE 0`
- `SET SPEED 250` -> `OK SPEED 250`
- `SET SPEED 0` -> `ERR RANGE SPEED`
- `GET SPEED` -> `OK SPEED 250`
- `SET LATETHRESH 25` -> `OK LATETHRESH 25`
- `GET LATETHRESH` -> `OK LATETHRESH 25`
- `SET LIMITPOL 1` -> `OK LIMITPOL 1`
- `GET LIMITPOL` -> `OK LIMITPOL 1`
- `STATUS` -> `STATUS state=IDLE pos=0 steps=1234 last_interval_us=0 late=0 late_max=0 faults=0x00`
- `MOVE 1` with invalid position -> `ERR POSITION`
- `STATUS` with invalid position -> `STATUS state=IDLE pos=INVALID steps=1234 last_interval_us=0 late=0 late_max=0 faults=0x01`
- `CLEARFAULT` -> `OK`

### 6.4 Firmware command extensions, heartbeat, and driver policy

The commands and policies in this subsection belong to the RP2040 firmware
(`pico/main.c`) rather than the portable core parser. They are absent from the
host-core protocol tests; verification status is listed in Section 9.

At boot, after core initialization, the firmware calls `stepper_core_abort()`
before accepting commands. The position is therefore invalid at startup:
`STATUS` reports `pos=INVALID`, `MOVE` (including `MOVE 0`) returns
`ERR POSITION`, and a successful `HOME` or the bench-only `FORCEVALID` command
is required to make the position valid again.

#### Alarm-pool availability

Any line whose leading command token is `MOVE` or `HOME` (case-insensitive,
after optional leading whitespace), including `MOVE 0` and malformed lines
beginning with those tokens, is refused with `ERR ALARM` and the driver is
disabled if the firmware alarm pool is unavailable. The firmware allocates a
two-entry alarm pool. The Pico SDK invokes an alarm callback before it returns
the fired alarm entry to the pool's free list, so a callback that schedules its
successor cannot rely on reusing the entry that fired; one entry is
insufficient.

`ERR ALARM` is a firmware-level refusal: it does not invoke the core command
parser, does not set `MOVE_REJECTED`, and leaves core fault bits unchanged
(Section 6.3 records this firmware-only reply).

- Host-tested (`test_alarm_pool`): a one-entry pool fails to complete a move
  with a scheduling failure, while a two-entry pool completes it with zero
  scheduling failures.
- Firmware-only/untested: the lexical `ERR ALARM` refusal for any line led by
  `MOVE` or `HOME` (including `MOVE 0`) and the driver-disable path when the
  firmware alarm pool is unavailable.

#### First-alarm scheduling failure

After `stepper_core_apply_command()` accepts a `MOVE` or `HOME` that requires a
first alarm (`STEPPER_RESULT_OK_MOVE` or `STEPPER_RESULT_OK_HOMING`), the
firmware checks whether an alarm is scheduled. If `hal_alarm_scheduled()` is
false, the firmware calls `stepper_core_abort()` under the core lock, releases
the lock, disables the driver, and replies `ERR ALARM` instead of the core
reply. The abort cancels any pending callback, stops motion, enters `IDLE`,
clears faults, drives STEP low if it was high, and marks the position invalid
(Section 4.1). `MOVE 0` returns `STEPPER_RESULT_OK_MOVE_ZERO` and schedules no
alarm, so this first-alarm check does not reject it (but the alarm-pool
refusal above still applies when the pool is unavailable).

- Host-tested building blocks: `test_alarm_pool` proves a one-entry pool fails
  to complete a move with a scheduling failure while a two-entry pool completes
  it with zero scheduling failures; `test_abort_position` covers core abort
  effects (position invalidation, `MOVE` including `MOVE 0` refused with
  `ERR POSITION`, `HOME` revalidation, and `RESET` preserving invalidity).
- Firmware-only/untested: the post-apply `hal_alarm_scheduled()` check, core
  abort under the core lock, driver disable, and `ERR ALARM` reply when the
  first alarm cannot be scheduled.

#### Firmware-local commands

| Command | Reply | Notes |
| --- | --- | --- |
| `KEEPALIVE` | `OK KEEPALIVE` | Resets the firmware inactivity/heartbeat timer. Extra tokens reply `ERR SYNTAX`. |
| `SET HEARTBEAT <ms>` | `OK HEARTBEAT <ms>` | `0 <= ms <= 3600000`; default `2000` ms. `0` disables heartbeat timeout. Out-of-range replies `ERR RANGE`; invalid syntax replies `ERR SYNTAX`. The setting is firmware RAM state and is not restored by core `RESET`. |
| `GET HEARTBEAT` | `OK HEARTBEAT <ms>` | Current heartbeat setting. |
| `BANNER` | `OK BANNER` | Repeats the current boot-banner facts as `NOTE` lines before the reply. Extra tokens reply `ERR SYNTAX`. |
| `FORCEVALID` | `OK FORCEVALID 0` | Firmware-only bench-testing command; untested on a board. The firmware dispatches to `stepper_core_force_valid()`, which accepts only when `IDLE` with no blocking fault (`0x0E`), sets the position counter to `0`, marks the position valid, and leaves faults and all parameters unchanged. On acceptance the firmware prints `WARN position assumed 0, not homed` on its own line before this reply; extra tokens reply `ERR SYNTAX`, active motion replies `ERR BUSY`, and a blocking fault replies `ERR FAULT`. |
| `PROFILE` | `PROFILE steps=<n> alarms=<n> late_alarms=<n> ...` | Firmware maintenance command; no arguments; requires `IDLE`; runs a 200-step dry-run at `SPEED` 4000, `ACCEL` 100000, `PULSE` 2, and `LIMITEN` 0, restores the saved core state, and reports `next_*`, `callback_*`, and `critical_*` timing statistics. Errors: `ERR SYNTAX`, `ERR BUSY`, `ERR PROFILE`, `ERR PROFILE DISCONNECT`, `ERR PROFILE TIMEOUT`. |

The connect banner prints the current boot-banner facts as `NOTE` lines:
`NOTE LIMITPOL=<value> HEARTBEAT_MS=<ms>` and, when `LIMITPOL=0`,
`NOTE LIMITPOL=0 is not fail-safe for a broken normally-closed wire`. The
`BANNER` command repeats those current-value `NOTE` lines followed by
`OK BANNER`.

Clients MUST ignore any line starting with `WARN` or `NOTE` and parse only lines
starting with `OK`, `ERR`, or `STATUS`. Warnings and notes are separate
informational lines (first-connect/reconnect banners and `BANNER` use `NOTE`)
and are not command replies.

Firmware-only/untested: boot position invalidation, the first-connect/reconnect
banner, `BANNER`, and the firmware dispatch and warning line for `FORCEVALID`.
The core decision `stepper_core_force_valid()` is host-tested by
`test_force_valid`.

Heartbeat behavior:

- Heartbeat supervision is active only while USB is connected and the driver is
  enabled. If `heartbeat_ms` is nonzero and no full input line has been received
  for `heartbeat_ms` milliseconds while the driver is enabled, the firmware
  dispatches `STOP`, applies the driver policy, prints the `STOP` reply, and
  suppresses repeated heartbeats until another input line arrives. Any received
  line, including `KEEPALIVE`, resets the inactivity timer.
- When the driver is disabled, the firmware does not dispatch heartbeat `STOP`;
  elapsed inactivity is ignored until the driver is enabled again, and the line
  that starts the motion refreshes the activity timer.
- `SET HEARTBEAT 0` disables timeout stops; the maximum is 3,600,000 ms (one
  hour); the default is 2,000 ms. The setting is firmware RAM state and is not
  persisted across reboot.
- A manual terminal session must send `KEEPALIVE` at least once per heartbeat
  interval during moves that last longer than the heartbeat timeout, or send
  `SET HEARTBEAT 0` to disable the timeout. Otherwise the firmware will issue
  `STOP` while the move is in progress.
- Firmware-only/untested: `KEEPALIVE`, `SET/GET HEARTBEAT`, heartbeat `STOP`,
  and USB-disconnect handling have no host-side test.

USB-disconnect abort:

- On a transition from connected to disconnected, the firmware disables the
  driver, calls `stepper_core_abort()` under the core lock, drains pending USB
  input, clears the partial input line, and ignores input until reconnect.
  Disconnect during the motion enable delay also aborts before the command is
  applied.
- Abort behavior follows Section 4.1: state becomes `IDLE`, faults clear,
  position becomes invalid (`STATUS pos=INVALID`, `MOVE` returns `ERR POSITION`),
  and a successful `HOME` is required to revalidate the position.

#### Watchdog

The RP2040 firmware enables the hardware watchdog at boot with a 3000 ms
timeout. `write_stdout_line()` kicks the watchdog before and after every output
line, and the bounded USB-input drain calls `watchdog_kick()` on each
iteration; the drain consumes at most 64 characters per call. The main loop
also kicks the watchdog on every iteration.

The watchdog can be compiled out with `-DP01_MOTION_WATCHDOG=0`; the default is
`P01_MOTION_WATCHDOG=1`. When compiled out, the watchdog is not enabled and
`watchdog_kick()` does not call `watchdog_update()`.

The connect sequence runs on the first USB connection and on every
reconnection, in this order: clear the partial line buffer (`len = 0`),
discarding any partial input received before the connection transition; print
`NOTE reset by watchdog` once before the connect banner if the first connection
follows a watchdog reset and the watchdog is enabled, and do not repeat it on
later reconnects; then print the connect banner with the current boot-banner
facts described above. When the watchdog is compiled out, the reset-cause check
is also compiled out and this note is not emitted. The disconnect path also
clears the partial line buffer.

- Firmware-only/untested: the 3000 ms watchdog timeout, kick placement before
  and after every output line, bounded drain, connect/reconnect line-buffer
  clearing, `NOTE reset by watchdog` line, and `P01_MOTION_WATCHDOG=0`
  compile-out option have no host-side test.

#### Driver enable policy

- The driver is disabled at initialization and whenever the core is `IDLE` or a
  blocking fault (`LIMIT_HIT`, `PULSE_TOO_SHORT`, `HOMING_FAILED`; mask `0x0E`)
  is present.
- The driver is enabled only for a `MOVE` or `HOME` command that has passed parse
  and motion preflight validation. Malformed, out-of-range, busy,
  blocking-fault, invalid-position, and zero-length `MOVE` commands do not
  enable the driver.
- Before an accepted motion is applied while the driver is disabled, the
  firmware enables the driver and waits `1000 us` (enable/wake delay), aborting
  if USB disconnects during the wait. The delay is not repeated when the driver
  is already enabled.
- When a motion callback finishes without scheduling a successor, the HAL drives
  STEP low and disables the driver. After every command the firmware enforces
  the same idle/blocking-fault policy.
- Informational faults (`MOVE_REJECTED`, `LATE_CALLBACK`) never disable a moving
  driver. A rejected `MOVE` while another move is active sets `MOVE_REJECTED`
  but leaves the running driver enabled.
- Host-tested: the `state`/`faults` decision table and motion preflight behavior
  are covered by `test_driver_policy`; invalid-position rejection and
  driver-disable behavior are additionally covered by `test_abort_position`.
- Firmware-only/untested: the 1000 us wake delay, physical ENABLE pin behavior,
  USB-disconnect abort, and heartbeat `STOP` path.

---

## 7. Telemetry

The core reports the following values through `STATUS`:

| Field | Type | Meaning |
| --- | --- | --- |
| `state` | enumeration | `IDLE`, `ACCEL`, `CRUISE`, `DECEL`, `HOMING`, or `FAULT` |
| `pos` | signed 32-bit or `INVALID` | Exact signed position in emitted steps, or `INVALID` when the position is invalid |
| `steps` | unsigned 64-bit | Cumulative STEP rising edges since reset |
| `last_interval_us` | unsigned 32-bit | Difference between the actual post-write timestamps of the last two STEP rising edges; 0 if fewer than two edges since reset |
| `late` | unsigned 32-bit | Number of scheduled callbacks whose lateness was strictly greater than `LATETHRESH` since reset; saturates at `UINT32_MAX` |
| `late_max` | unsigned 32-bit | Largest positive lateness observed on any scheduled callback since reset, in microseconds; 0 if none; saturates at `UINT32_MAX` |
| `faults` | unsigned 8-bit | Fault bit mask from Section 6.3 |

Fault behaviour:

- `MOVE_REJECTED` is set when a `MOVE` or `HOME` is rejected because of
  `ERR BUSY`, `ERR RANGE`, or `ERR FAULT`, or when a `MOVE` is rejected because
  of `ERR POSITION`. It is informational and does not by itself block motion.
- `LIMIT_HIT` is set when the debounced limit state is asserted during a
  non-homing move with `LIMITEN = 1`. It stops motion and is blocking.
- `PULSE_TOO_SHORT` is set if the core detects that an actual STEP HIGH or LOW
  time is shorter than `PULSE` or shorter than 1 microsecond, or that a real
  timer overrun or DIR setup/hold violation prevents honouring a timing
  minimum. It is blocking.
- `HOMING_FAILED` is set when the approach reaches `HOMELIMIT` without a
  debounced trigger, when the debounced state remains asserted after an initial
  or final back-off, or when the back-off cannot release the switch. It is
  blocking.
- `LATE_CALLBACK` is set when any scheduled callback runs later than its
  scheduled target by strictly more than `LATETHRESH` microseconds; `late`
  increments and `late_max` updates for each such callback. It is
  **informational**: it never stops motion by itself, and late STEP-rise, DIR,
  homing, and STOP callbacks continue normally unless a real timing violation
  also occurs. A late STEP-rise callback still writes STEP high, counts the
  step, and completes its pulse; no extra step is emitted.

Blocking faults (`LIMIT_HIT`, `PULSE_TOO_SHORT`, `HOMING_FAILED`, mask `0x0E`)
stop all motion and prevent new `MOVE` or `HOME` commands until `CLEARFAULT` is
issued. Informational faults (`MOVE_REJECTED`, `LATE_CALLBACK`, mask `0x11`) do
not by themselves block motion. `CLEARFAULT` clears all five fault flags
(including `LATE_CALLBACK`) and returns the state to `IDLE` when no motion is
active. It preserves `late`, `late_max`, position, position validity, step
count, `LIMITPOL`, and `LATETHRESH`; `RESET` clears `late` and `late_max` and
restores defaults, but preserves an invalid position flag so `STATUS` remains
`pos=INVALID` until successful `HOME`.
Flags may combine in one callback; no priority ordering is required, and a late
callback increments `late` even if another flag is set in the same callback.

`last_interval_us` is updated on every STEP rising edge using the actual
post-write timestamps. In dry-run mode, the same telemetry is updated as if
STEP edges had been emitted, but no pins are toggled.

---

## 8. Measurable success criteria

Each criterion is tested on a PC with the mock HAL and simulated timer. The
reference profile used for comparison may be computed with floating point in
the test harness; the core itself remains integer-only.

| No. | Criterion | Number | Test method and pass condition |
| ---: | --- | --- | --- |
| 1 | Total steps emitted equals the target | 10,000 random accepted moves plus boundary targets 0, 1, 2, 3, 7, 100, 1,000, 10,000 | Mock counts STEP rising edges. For every accepted move, count must equal the target magnitude exactly. `MOVE 0` must produce zero edges. Pass: 100 percent exact. |
| 2 | Per-interval error is under 1 percent at named speeds | Speeds 100, 250, 500, 1,000, 2,000, 4,000 steps/s (ideal cruise intervals 10,000, 4,000, 2,000, 1,000, 500, 250 microseconds); accelerations 100, 1,000, 10,000, 100,000 steps/s^2; 1,000 random triangle and trapezoid moves per speed | Zero injected callback latency and zero modeled write delay only. Compare every emitted interval with the reference time-position profile. Require maximum relative error < 1.0 percent and RMS relative error < 0.5 percent at every named speed. The worst analytic point is 4,000 steps/s: 1.01 / 250 = 0.404 percent. Pass: all runs. |
| 3 | Full-range exhaustive interval sweep | Every integer `SPEED` from 1 to 4,000, every integer `ACCEL` from 1 to 100,000, every move length `D` from 1 to 1,000,000, and every step `n` from 1 to `D`; this is a long-running offline sweep | For every reachable interval, record measured absolute and relative error against the ideal. Report the overall maximum and the 100 worst cases. Pass: measured maximum absolute <= 1.01 microseconds and measured maximum relative < 1.0 percent. Until this sweep completes, 1.01 microseconds is only the analytic bound, not a measured claim. |
| 4 | Cumulative total move time error | Move lengths 1, 100, 10,000, 1,000,000 steps at speeds 100, 1,000, 2,000, 4,000 steps/s and accelerations 100, 1,000, 100,000 steps/s^2 | Zero injected callback latency and zero modeled write delay only. Compare the actual last STEP rising edge time with ideal `T(D)`. Require absolute error <= 1.0 microsecond for every move and no growth with move length. A relative-interval implementation fails this test by construction. Pass: all runs. |
| 5 | Peak speed and acceleration within tolerance | Same 1,000 runs as criterion 2 | Estimate speed from `1e6 / interval`; estimate acceleration over a 10-step moving average. Require peak speed <= `SPEED * 1.01 + 1` step/s. For moves of at least 10 steps, require peak acceleration <= `ACCEL * 1.05`. For moves shorter than 10 steps, check peak speed only. Pass: all runs. |
| 6 | No STEP pulse shorter than the minimum | 1,000,000 random moves, including `PULSE = 1`, `SPEED = 4,000`, and direction reversals, plus latency runs from criterion 11 | Mock records every edge with microsecond timestamps. Require every STEP HIGH and LOW time >= `PULSE` and >= 1 microsecond. Require every DIR setup >= `DIRSETUP` and every DIR hold >= `DIRHOLD`. Pass: zero violations. |
| 7 | Position counter exact after 1,000,000 random moves | 1,000,000 random commands using a deterministic seed, including accepted moves, zero moves, rejected moves, `STOP`, and homing, plus latency runs from criterion 11 | Maintain an independent `int64_t` reference position and `uint64_t` reference step count. Compare with the core after every accepted move and at the end of each latency run. Require exact equality, no `int32_t` overflow, and no drift. Pass: 100 percent exact. |
| 8 | Every out-of-limit parameter is rejected | Every parameter at `min-1`, `min`, `max`, and `max+1` using the numeric limits in Section 6.1, including `LATETHRESH` and `LIMITPOL`; all invalid discrete values; non-numeric and overflowing values; all cross-constraint violations; 10,000 random invalid commands | Each must reply with the correct `ERR RANGE` or `ERR SYNTAX`, leave the previous parameter value unchanged, start no motion, and produce no STEP edges. Pass: 100 percent rejected. |
| 9 | Homing failure is bounded | 100 runs with a switch that never asserts, using `HOMELIMIT` at its default/minimum 70,000 and at 100,000, in each `LIMITPOL` mode | Require the core to stop within `HOMELIMIT + 1` approach steps, set `HOMING_FAILED`, retain the exact emitted position, and refuse further motion until `CLEARFAULT`. Pass: all runs. |
| 10 | Limit debounce and fail-safe polarity | Bounce sequences shorter than two distinct-time samples and stable transitions across two samples, in initial homing checks, release, approach, back-off, normal moves, and homing failure checks; both `LIMITPOL` modes; normally-closed open and broken-wire conditions; multi-channel masking | A single raw sample must not trigger, release, or fail motion. A transition is accepted only after two consecutive raw samples at distinct `hal_time_us()` values agree. Changing `LIMITPOL` resets the filter to unknown. `LIMITPOL = 1` must treat an open or floating-high normally-closed input as asserted and `HOME` must fail or release safely; one channel must not mask another. Pass: zero false decisions and every accepted transition matches the debounced state. |
| 11 | Injected callback latency | Deterministic latency injected on DIR, STEP-rise, and STEP-fall callbacks at `0`, `1`, `LATETHRESH`, `LATETHRESH + 1`, `PULSE`, one pulse width, one step interval, and one value larger than a step interval, for short and long moves, STOP deceleration, and homing | With lateness `<= LATETHRESH`: exact final position and step count, no STEP pulse shorter than `PULSE` or 1 microsecond, DIR setup/hold at least their parameters, `late` unchanged, `late_max` records the largest positive lateness, and `LATE_CALLBACK` not set by that callback. With lateness `> LATETHRESH`: `LATE_CALLBACK` set, `late` incremented once per late callback, `late_max` records the largest lateness, and motion/homing/STOP outcome is unchanged unless a real pulse-width or interval violation also sets blocking `PULSE_TOO_SHORT`. Recovery after `CLEARFAULT` works, with `late` and `late_max` preserved. Assert exact position and step count; do not apply the timing tolerances of criteria 2 and 4 to latency runs. Pass: all injected runs. |

---

## 9. Test environment and limitations

All testing before hardware exists uses a simulated timer and mock pins. In the
zero-latency baseline, the simulated timer has no interrupt latency, USB
traffic, DMA activity, or other scheduling jitter; the interval and cumulative
criteria in Section 8 are deterministic-timer criteria. Latency runs inject
deterministic callback latency and are separate from the baseline.

- The simulated timer supplies virtual microseconds and invokes scheduled
  callbacks deterministically. The mock default injected callback latency is 0.
- The mock pins record every STEP and DIR write with timestamps, so pulse
  widths, direction setup and hold times, interval errors, peak speed, and peak
  acceleration can be measured.
- The mock HAL MUST support deterministic callback-latency injection for the
  callback kinds DIR, STEP rise, and STEP fall, as one-shot, repeating, or
  every-callback latency. It advances its clock to `target + latency` before
  invoking the callback, exposes the actual dispatch time through
  `hal_time_us()`, and applies optional modeled pin-write delay separately from
  callback dispatch latency.
- The mock pins and timer MUST keep an ordered log of pin writes and
  `hal_time_us()` reads so a test can assert that STEP-rise and DIR callbacks
  perform the write before the post-write time read (Section 1).
- The mock limit inputs provide raw per-channel setters for both electrical
  levels. `mock_hal_set_limit(bool asserted)` remains a logical setter that
  behaves as active-low (`LIMITPOL = 0`) so existing tests keep their meaning;
  new polarity tests use the raw per-channel setters.
- The mock limit input can be held inactive, asserted at a chosen step, held
  asserted to exercise homing failure, or toggled to exercise debounce and
  broken-wire fail-safe conditions.
- The mock timer can inject late callbacks to verify `LATE_CALLBACK`, `late`,
  `late_max`, and independent `PULSE_TOO_SHORT` detection.
- Tests are deterministic and repeatable on a PC.

Verification status of the post-review behaviour:

| Behaviour | Status |
| --- | --- |
| `HOMELIMIT` default 70,000, range 70,000 to 1,000,000, and bounded homing | Host-tested: `test_stage2`, `test_compliance`, `test_abort_position` |
| Position validity: abort makes position `INVALID`, `STATUS pos=INVALID`, `MOVE` returns `ERR POSITION`, `HOME` revalidates, `RESET` preserves invalidity | Host-tested: `test_abort_position` |
| Position validity: toggling `DRYRUN` (`0` to `1` or `1` to `0`) invalidates position | Host-tested: `test_position_validity` (`test_dryrun_toggle_invalidates`) |
| Position validity: `HOME` start invalidates; failed `HOME` or `STOP` during `HOME` leaves position invalid; successful `HOME` revalidates | Host-tested: `test_position_validity` (`test_home_failure_invalidates`, `test_stop_during_home_invalidates`, `test_successful_home_validates`) |
| `ERR ALARM` for any line led by `MOVE` or `HOME` (including `MOVE 0`) when the alarm pool is unavailable, and driver disable | Firmware-only/untested; alarm-pool capacity host-tested by `test_alarm_pool` (one entry fails, two entries pass) |
| Core abort, driver disable, and `ERR ALARM` when the first alarm cannot be scheduled after an accepted `MOVE` or `HOME` | Firmware-only/untested; building blocks host-tested by `test_alarm_pool` (pool capacity) and `test_abort_position` (core abort effects) |
| Watchdog (3000 ms, kicked before and after every output line and in the bounded drain), `NOTE reset by watchdog`, compile-out `-DP01_MOTION_WATCHDOG=0` | Firmware-only/untested; no host test |
| Line buffer cleared on USB connect and reconnect | Firmware-only/untested; no host test |
| `KEEPALIVE`, `SET/GET HEARTBEAT`, `BANNER`, first-connect/reconnect banner, heartbeat `STOP`, USB-disconnect abort | Firmware-only/untested; no host test |
| Boot position invalidation and `FORCEVALID` | Firmware-only/untested: boot abort and firmware command dispatch; core `stepper_core_force_valid()` decision host-tested by `test_force_valid` |
| Driver enable policy (decision table and motion preflight) | Host-tested: `test_driver_policy`; invalid-position rejection also `test_abort_position` |
| 1000 us driver enable/wake delay | Firmware-only/untested |
| `PROFILE` command | Firmware-only/untested |
| New `STATUS` fields | None; existing fields remain as listed in Section 7 |

`tests/stage3_runner.c` and `tests/reference_stage3.py` remain zero-latency
only: their reference timing model assumes exact scheduled ticks and does not
model injected dispatch latency or modeled pin-write delay. Latency runs assert
exact counts, pulse floors, direction timing, telemetry, and fault behaviour,
not the reference-profile timing tolerances. A comment in those files MUST
state this reason.

Latency runs are added to `tests/test_pulse_stress.c`,
`tests/test_position_stress.c`, `tests/test_stop_decel.c`, and
`tests/test_compliance.c`. Their existing zero-latency baselines and golden
values remain in place; only changes required by other amendments to this
specification may alter those zero-latency goldens.

The following are **not tested** until real hardware exists:

- Real timer jitter, interrupt latency, and scheduler overrun.
- Interrupt latency from USB traffic, DMA, flash access, and other sources,
  which can widen intervals beyond the deterministic bounds and can trigger
  `PULSE_TOO_SHORT`.
- Electrical pulse shape, driver input thresholds, and A4988 timing margins.
- Motor stalls, missed steps, resonance, and mechanical backlash.
- Limit-switch bounce, noise, and electrical debounce behaviour. The two-sample
  filter is a deterministic logic test, not a claim about real bounce
  duration.
- A4988 current limiting, thermal behaviour, and microstep accuracy.
- Achievable real-world speed and acceleration.

The core's correctness claims in this specification apply only to the
simulated environment. Real timing, stalls, and resonance remain unverified
until hardware validation is performed.

---

## 10. Test and golden impact by amendment

This section lists the existing host tests and golden values affected by each
amendment and the new tests required. New golden values must be derived in the
test comments as required by the test plan (hand arithmetic or the reference
script); they must not be copied from code output.

| Amendment | Existing tests or goldens changed | New tests required |
| --- | --- | --- |
| (a) Post-write timing | No zero-latency golden changes: `test_extremes.c`, `test_timing_sweep.c`, `test_position_stress.c`, `test_dir_setup.c`, and `stage3_runner.c` keep their timing results. `test_pulse_floor.c` may need a white-box harness adjustment for write-first callbacks; no golden change. | Ordered write-then-time-read log assertion for DIR and STEP rise; modeled pin-write-delay check showing STEP fall needs no post-write read. |
| (b) Late callbacks and telemetry | `test_protocol.c`: all three exact `STATUS` reply strings gain `late=0 late_max=0`. `test_compliance.c::test_late_callback`: old expectation that injected lateness alone necessarily sets `PULSE_TOO_SHORT` and stops motion is replaced by informational `LATE_CALLBACK`, `late`, `late_max`, and independent real-violation checks; expected fault masks and step counts change. `test_stage2.c` parameter/default tables gain `LATETHRESH` checks when updated in Stage 3. | Late counter increment, saturation at `UINT32_MAX`, `late_max`, threshold below/at/above/zero/maximum, strict `>` comparison, `CLEARFAULT` preservation, `RESET` clearing, flags combining with `PULSE_TOO_SHORT`, late STEP-rise/DIR/homing/STOP behavior. |
| (c) Limit debounce | `test_compliance.c`: homing success `61` steps and dry-run homing success `61`; homing release failure `5` steps if confirmation changes it; homing failure bounded-run steps `70000`/`100000` and dry-run `70000`; normal limit-hit and limit-disabled expectations if confirmation delays stop. `test_stage2.c`: homing failure `-70000`/`70000U`, post-clear `-69999`, zero-backoff immediate fault/0 steps, and the `run_homing_with_limit_profile` trigger/release step profile. `test_position_stress.c`: homing success delta `151` and final goldens `5554518` steps and `13816216803` ticks if the debounce filter changes homing totals; homing-failure delta `70000` reviewed. `tools/run_mutations.py` `limit ignored` and `homing back-off` anchors move when the filter replaces raw reads. | Single glitch rejected, two-sample acceptance, initial-state rule, distinct-timestamp rule, polarity change resets to unknown, motion not paused during pending confirmation, debounce in normal move and all homing phases. |
| (d) Limit polarity | Existing tests at default `LIMITPOL = 0` using `mock_hal_set_limit` keep their behavior; no goldens change from polarity alone. Debounce changes from (c) still apply. `test_stage2.c` and `test_param_matrix.c` parameter tables gain `LIMITPOL`. | `LIMITPOL` 0 and 1 for limit-hit and homing, invalid values, idle-only SET, preserved across `CLEARFAULT`, restored by `RESET`, broken/floating-high normally-closed input fails or releases safely, multi-channel no-masking. |
| (e) Default `PULSE = 10` | `test_compliance.c`: reset expectation `GET PULSE` changes `OK PULSE 2` to `OK PULSE 10`. `test_stage2.c`: `default_value("PULSE")` changes `2` to `10`; parameter-rejection expected `GET PULSE 2` changes to `10` in two places. Timing tests that set `PULSE` explicitly (`test_dir_setup.c`, `test_extremes.c`, `test_timing_sweep.c`, `stage3_runner.c`, `test_pulse_stress.c`, `test_pulse_variation.c`, `test_range_sweep.c`) keep their values. | Default `PULSE` check and explicit `PULSE = 1` case; existing `PULSE = 1` white-box/stress coverage retained. |
| (f) Mock latency injection and matrix | No existing zero-latency baseline or golden changes except those required by (b)-(e). `test_compliance.c::test_late_callback` is adapted to the new injection API and D2-D7 behavior. `tests/stage3_runner.c` and `tests/reference_stage3.py` receive zero-latency-only comments; their behavior and reference values do not change. | Dedicated latency tests plus latency runs in `test_pulse_stress.c`, `test_position_stress.c`, `test_stop_decel.c`, and `test_compliance.c`; matrix `0`, `1`, `LATETHRESH`, `LATETHRESH + 1`, `PULSE`, one pulse width, one step interval, and one value larger than a step interval; exact position/step count, pulse floor, DIR setup/hold, `late`, `late_max`, informational flag, STOP, homing, and recovery. |
| (g) Alarm pool, driver policy, position validity, firmware safety | `test_stage2.c` and `test_compliance.c` expect `HOMELIMIT` default `70000`; `test_stage2.c` uses the 70,000 to 1,000,000 range; `test_abort_position.c` adds abort/position-invalid coverage with `RESET` preserving invalidity. | `test_alarm_pool.c` proves one pool entry fails and two pass; `test_driver_policy.c` covers driver-disable decisions and motion preflight; `test_abort_position.c` covers abort, `STATUS pos=INVALID`, `ERR POSITION`, `HOME` revalidation, and `RESET`; `test_position_validity.c` covers `DRYRUN` toggling, `HOME` start/failure/`STOP` invalidation, and successful `HOME` validation. Firmware-local `ERR ALARM` for leading `MOVE`/`HOME` including `MOVE 0`, first-alarm scheduling-failure abort, watchdog/kick/compile-out/`NOTE reset by watchdog`, connect/reconnect line-buffer clearing, `KEEPALIVE`, `SET/GET HEARTBEAT`, heartbeat `STOP`, USB-disconnect abort, 1000 us wake delay, and `PROFILE` remain firmware-only/untested. |

The following existing tests are expected to keep their zero-latency timing
goldens unless an amendment above explicitly changes a count: `test_isqrt.c`,
`test_dir_setup.c`, `test_extremes.c`, `test_timing_sweep.c`,
`test_pulse_floor.c`, `test_pulse_variation.c`, and `test_range_sweep.c`.
