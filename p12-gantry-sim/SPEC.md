# Software Rehearsal of the Two-Axis Gantry

| Item | Value |
| --- | --- |
| Project | `p12-gantry-sim` |
| Status | Specification only; no code exists yet |
| Source of truth for motion | `../p01-motion/SPEC.md` |
| Source of truth for errors and metrology | `../p09-error-budget/main.tex` |
| Runtime for simulator, client, and estimators | Python 3, standard library plus NumPy only |
| Runtime for the host program | C99, built from the unchanged p01 core and mock HAL |

Normative words such as MUST, MUST NOT, SHOULD, and MAY are used in the usual
RFC 2119 sense.

## 0. Scope, status, and claim

This project is a software rehearsal of the whole instrument with no hardware.
It has four parts:

- **A. Host program.** A PC program that runs the p01 single-axis motion core
  behind the p01 line protocol, using the core's own parser and formatter.
- **B. Gantry simulator.** A Python model that consumes the host's STEP and DIR
  edge stream and applies the p09 error model to obtain true carriage and sensor
  positions, samples a synthetic target at position-triggered points, and stores
  observations separately from scoring truth.
- **C. Host client.** One implementation of the line-protocol rules, including
  reply parsing, warning and note handling, homing interlock, optional
  keepalives, and a small high-level API.
- **D. Calibration and correction.** Estimators that recover the p09 parameters
  from synthetic caliper, indicator, and edge-scan data, and the correction and
  resampling pipeline that uses those estimates.

**Everything in this project is simulated.** All parameter values in this
document are assumed design values, not measurements. Agreement between the
simulated model and the estimators shows only that the pipeline is
self-consistent. It does not show that a real gantry, motor, screw, sensor,
limit switch, or USB link behaves like this model. No timing, accuracy, or
safety claim in this document applies to hardware. In particular, callback
latency, stalls, resonance, microstep non-uniformity, bearing play, thermal
behaviour, and sensor behaviour remain unverified until measured on a real
machine.

The p01 specification remains authoritative for all core behaviour, protocol
syntax, defaults, faults, homing, and timing. The p09 document remains
authoritative for the error model, error-budget aggregation, reference
instruments, calibration intent, and resampling rationale. Where those
documents are silent or ambiguous, this specification adds a rule, lists the
underlying ambiguity in Section 8, and records its accepted resolution in
Section 9. It does not change either source document.

## 1. Shared architecture and conventions

### 1.1 Two axes, two single-axis protocols

The p01 core is single-axis and its protocol has no axis token. The gantry has
two axes. Therefore:

- One host process runs one p01 core and represents one axis.
- A scan uses two host processes, one for X and one for Y, normally started by
  the same high-level client.
- Axis names exist only above the host protocol. The bytes on each host's input
  and output are the p01 protocol or the host-only extensions defined here.
- No axis prefix, combined STATUS line, or two-core host process is defined.

A single-axis host process is called an **axis host**. The high-level object
owning two axis hosts, the simulator, and the scan sequence is the **gantry
client**.

### 1.2 Units and signs

- Microsteps, counts, and all core positions are integers.
- Physical simulation uses millimetres and seconds for scale, tables, backlash,
  skew, timing, target coordinates, and reference readings, except where a
  column explicitly says micrometres, micrometres per kelvin, microseconds, or
  microradians.
- The nominal microstep length is `s = 0.0025 mm` (2.5 um).
- Positive X and positive Y are the increasing-count directions after homing,
  with `DIRINV = 0` in the baseline simulation.
- The X axis is the reference axis for skew. Positive skew angle `epsilon`
  means that the Y guide leans toward negative X.
- A signed speed takes the sign of the commanded motion; `sigma` is `+1` for a
  last commanded motion in the positive axis direction and `-1` for negative.
- A timer value printed by the host is the unsigned 64-bit virtual mock clock
  in microseconds. Core `STATUS` timing remains the p01 32-bit fields.

### 1.3 Determinism and seed policy

All simulation randomness comes from NumPy `Generator(PCG64)` streams derived
from a base seed and a fixed stream label or integer stream id. The default seed
is `1234`. Stream labels MUST be independent for at least: X residual, Y
residual, sensor noise, caliper noise and quantization, indicator noise and
quantization, block squareness, temperature log, and each test scenario. A
simulation MUST NOT depend on Python hash randomisation, wall-clock time,
process scheduling, floating-point reduction order, or dictionary insertion
order. The same seed and command sequence MUST produce identical observations
and estimates.

### 1.4 Observation/truth firewall

The simulator maintains two data paths:

- **Estimator input:** raw readings, commanded coordinates, commanded signs and
  speeds, known machine constants, and reference-instrument readings. It contains
  no true position, no true parameter, no noise realisation, and no scoring
  residual.
- **Scoring truth:** true carriage and sensor positions, clean target values,
  true readings without noise, and true parameters. It is written to a separate
  file and read only by scoring tests.

No module under the estimator or correction packages may import the truth
generator or read a truth file. The estimators receive no object that has truth
attributes. This rule is tested statically and at runtime (Section 6).

## 2. Part A: the host program

### 2.1 Build and linked code

The host is a C99 executable built by linking, without copying or editing:

- `../p01-motion/src/stepper_core.c`
- `../p01-motion/src/mock_hal.c`
- the p01 headers `stepper_core.h`, `stepper_hal.h`, and `mock_hal.h`
- one new host main file.

The build MUST fail if a local copy of a core source or header is substituted.
No motion profile, command parser, parameter validation, parameter table, fault
handling, homing sequence, position counter, or reply formatter is reimplemented
in the host main. For p01 commands the host MUST call the core's parser, apply
path, and formatter (`stepper_core_parse_command`, `stepper_core_apply_command`,
`stepper_core_format_reply`, or the equivalent wrapper that calls exactly those
functions) and print the returned line. The host may read public core fields
for annotation, emulation, and logging, but MUST NOT compute a second copy of
core decisions.

The mock HAL supplies the virtual clock, pin recording, limit inputs, and
microstep recording. Its default injected callback latency and modelled
pin-write delay remain zero. The host does not add latency injection commands.

### 2.2 Startup, line framing, and dispatch

At startup, in order, the host:

1. calls `mock_hal_reset()`;
2. calls `stepper_core_init()`;
3. calls `stepper_core_abort()` so that the PC host mirrors firmware boot
   position invalidation;
4. sets its local heartbeat value to `2000` ms and logical limit channel 0 to
   deasserted;
5. writes nothing until a command arrives.

Thus a fresh host reports `pos=INVALID` until a successful `HOME` or a
`FORCEVALID` bench action. There is no automatic connect banner and no automatic
`NOTE` output at startup.

Input is ASCII, one command per line, ending in LF or CRLF. Leading and trailing
spaces and tabs around tokens are allowed; token separation is one or more
spaces or tabs. Command names and parameter names are case-insensitive.
Local-command numbers are unsigned decimal digits only. The maximum input line
is 64 bytes excluding the terminator. An empty or whitespace-only line replies
`ERR SYNTAX`. A line longer than 64 bytes is consumed through its terminator and
replies `ERR SYNTAX` once. A line without a terminator at end of input is not a
command.

Each accepted input line produces exactly one terminal reply line beginning
`OK`, `ERR`, or `STATUS`, except that `EDGES` first emits zero or more `EDGE`
lines and then its terminal `OK EDGES` line, and that warning and note lines
precede the terminal line where specified. Replies use LF only and are flushed
after the terminal line.

Line classes: a line starting with `WARN` or `NOTE` is advisory and clients may
ignore it. A line starting with `FATAL` is a scan-fatal error report. Clients
MUST treat any line starting with `FATAL` as fatal to the scan: abort the scan
and never use data from it. A line starting with `FATAL` is not a terminal
reply; the terminal reply line is unchanged.

The host first tests for a host-recognised command by leading token. It handles
the local and host-only commands below. Otherwise it passes the original line,
without its terminator, to the p01 core. Local-command recognition is exact on
the leading token family: `SET HEARTBEAT`, `GET HEARTBEAT`, `KEEPALIVE`,
`BANNER`, `FORCEVALID`, `ADVANCE`, `RUNIDLE`, `EDGES`, `LIMIT`, and
`GET LIMIT`. A malformed member of one of those families is answered locally;
it is not passed to the core as an unknown command.

### 2.3 Host-only commands

These commands are not firmware commands. They MUST be marked host-only in
help text and tests.

#### 2.3.1 `ADVANCE <us>`

Advances virtual time by the requested number of microseconds and runs every
callback due through the new time. Fields: exactly two tokens; `<us>` is an
unsigned decimal integer in `0..4294967295`. The reply is

```
OK ADVANCE now_us=<u64>
```

where the value is `mock_hal_now_us64()` after advancing. Errors: malformed
arity or number `ERR SYNTAX`; greater than 4,294,967,295 `ERR RANGE`. Advancing
by zero is accepted and runs no callbacks later than the current tick. Callbacks
scheduled during an advance and due within the target are also run. Time is
never moved backwards.

#### 2.3.2 `RUNIDLE [max_us]`

Runs virtual time forward until the core is `IDLE` or `FAULT`, or until the
virtual-time limit is reached. With one token the default limit is
`120000000` us (120 s). With an argument, `<max_us>` is an unsigned decimal
integer in `0..4294967295`; extra tokens are `ERR SYNTAX`. The loop is:

- record `start_us` and `deadline = start_us + max_us`;
- while state is neither `IDLE` nor `FAULT`:
  - if a callback is pending and its actual dispatch time is at most `deadline`,
    advance to that dispatch time;
  - if a callback is pending and its dispatch time is beyond `deadline`, advance
    to `deadline` and stop as timeout;
  - if no callback is pending, stop immediately as stalled;
- return success as soon as the state is `IDLE` or `FAULT`.

Success replies

```
OK RUNIDLE elapsed_us=<u64> now_us=<u64> state=<STATE>
```

even when the terminal state is `FAULT`; the caller inspects `STATUS` for the
fault bits. A limit hit while still moving or homing replies

```
ERR RUNIDLE TIMEOUT elapsed_us=<u64> now_us=<u64> state=<STATE>
```

and leaves the core, its pending callback, and the virtual clock at the elapsed
limit; the operation can be continued. An active core with no pending callback
replies `ERR RUNIDLE STALLED elapsed_us=<u64> now_us=<u64> state=<STATE>` and
does not advance. `RUNIDLE` with `max_us = 0` succeeds if already idle or
faulted and otherwise times out without advancing. Invalid syntax is
`ERR SYNTAX`; out-of-range limit is `ERR RANGE`.

`<STATE>` is one of `IDLE`, `ACCEL`, `CRUISE`, `DECEL`, `HOMING`, `FAULT`.
Advancing from `FAULT` does not clear the fault.

#### 2.3.3 `EDGES`

`EDGES` takes no arguments and dumps all recorded STEP and DIR edges since the
previous dump, clears the mock edge buffer, and leaves virtual time, core state,
parameters, and pins unchanged. `EDGES 1` or any extra token is `ERR SYNTAX`.

For every recorded mock edge, in recording order, the host prints

```
EDGE <seq> <time_us> <signal> <level> <direction>
```

where:

- `<seq>` is an unsigned decimal global sequence number, starting at 0 for the
  first edge printed by this host process and increasing by 1 per printed edge;
- `<time_us>` is the unsigned 64-bit edge timestamp;
- `<signal>` is `STEP` or `DIR`;
- `<level>` is `0` or `1`, the new logic level;
- `<direction>` is `+1` or `-1` only for a STEP rising edge, giving the logical
  commanded direction at that timestamp, and is `0` for every other edge,
  including STEP falling and every DIR edge.

After the edge lines, and only then, the host prints the terminal line

```
OK EDGES <count> now_us=<u64> seq_next=<u64> step=<0|1> dir=<0|1> dirinv=<0|1> pos=<int|INVALID> steps=<u64>
```

where `<count>` equals the number of `EDGE` lines in this dump, `seq_next` is
the sequence number the next edge will receive, the three levels are the current
physical pin levels and current core `DIRINV`, and the last two fields are the
core's current position and cumulative step count. An empty dump prints only
the `OK EDGES 0 ...` line.

If one or more edge records were lost since the previous dump, the host prints
one `EDGE LOST <n>` line first, before any `EDGE` line, where `<n>` is the
number of edge records lost since the last dump. The dump then continues
normally and clears the lost state.

The direction field makes integration independent of later `DIRINV` changes:
the simulator adds `+1` or `-1` to its commanded count for each STEP line with
`level=1` and the corresponding direction, and changes nothing on a falling
edge. DIR edges are retained for setup/hold and diagnostic checks. The host
computes the direction field from the physical DIR level and the `DIRINV` value
in effect at the edge timestamp, tracking accepted `SET DIRINV` and `RESET`
changes as time-stamped harness annotations.

A valid EDGE stream has nondecreasing timestamps, consecutive sequence numbers,
no rising edge without a known DIR level (the startup level is physical low), and
one STEP high and one STEP low per pulse. The simulator rejects a stream that
violates these conditions or is missing a sequence range.

The mock HAL cannot report an allocation failure to the host. Callers MUST flush
with `EDGES` before 500,000 recorded edges accumulate since the previous dump;
the baseline scan and calibration sequences flush after every move or homing
phase. This limit is a host-protocol requirement, not a core requirement.

When the host detects that edge recording overflowed, it does not replace the
command's normal reply. The command has already been executed, so the host
still prints the normal terminal reply, and immediately after it prints

```
FATAL EDGES_OVERFLOW <n>
```

where `<n>` is the number of edge records lost since the last dump. The host
keeps the overflow flag set, so each later command reply is also followed by
this `FATAL` line, until an `EDGES` dump clears the flag. The `EDGES` dump
itself does not print a `FATAL` line after its terminal reply.

#### 2.3.4 `LIMIT <0|1>` and `GET LIMIT`

The p01 protocol has no command for moving a simulated limit switch, and `HOME`
cannot complete without one. These host-only commands drive mock limit channel
0, the axis switch, and keep channel 1 deasserted. `<0|1>` is logical switch
state, `0` released and `1` asserted, independent of `LIMITPOL`.

The host maintains the two logical channel states and writes raw mock levels so
that the core's own polarity rule sees the requested logical state. When a
`SET LIMITPOL` command is accepted or `RESET` changes polarity, the host
rewrites the raw channels from the stored logical states without changing them.
`LIMIT 1` replies `OK LIMIT 1`; `LIMIT 0` replies `OK LIMIT 0`; extra tokens or
a value other than exactly 0 or 1 replies `ERR SYNTAX`. `GET LIMIT` replies
`OK LIMIT <0|1>` with the current logical channel-0 state. `GET LIMIT 1` is
`ERR SYNTAX`.

This is a host test fixture, not a firmware command and not a claim about switch
bounce. The host does not debounce; the p01 core's debounce is exercised.

### 2.4 Emulated firmware-local commands

The host emulates the command-level state and replies of these p01 firmware
commands. Each local command is accepted even while motion is active unless
stated otherwise, because the p01 firmware handles them outside the core lock.
The host state is RAM only.

#### `KEEPALIVE`

Exactly one token. Reply `OK KEEPALIVE`. Extra tokens reply `ERR SYNTAX`. The
host records that a complete input line was received at the current virtual
time, but no timeout action follows. There is no visible effect on motion.

#### `SET HEARTBEAT <ms>` and `GET HEARTBEAT`

`SET HEARTBEAT` requires exactly three tokens. `<ms>` is unsigned decimal digits
only and must be in `0..3600000`. Acceptance replies `OK HEARTBEAT <ms>` and
stores the value. Out of range replies `ERR RANGE`; malformed arity, a sign, a
non-digit, or overflow replies `ERR SYNTAX`. `HEARTBEAT` is not a core
parameter: core `RESET` does not change it, and `GET`/`SET HEARTBEAT` do not
appear in the core parameter list. `GET HEARTBEAT` requires exactly two tokens
and replies `OK HEARTBEAT <ms>` or `ERR SYNTAX`.

The default is 2000 ms for a newly started host process. No heartbeat `STOP` is
generated at any value. `SET HEARTBEAT 0` only stores zero.

#### `BANNER`

Exactly one token. The host emits the current boot-banner facts as `NOTE` lines,
then `OK BANNER`. Using the current core `LIMITPOL` and current host heartbeat:

```
NOTE LIMITPOL=<0|1> HEARTBEAT_MS=<ms>
```

and, when `LIMITPOL` is 0, one more line

```
NOTE LIMITPOL=0 is not fail-safe for a broken normally-closed wire
```

followed by `OK BANNER`. Extra tokens are `ERR SYNTAX`. `BANNER` does not print a
banner on startup and does not emulate a USB reconnect.

#### `FORCEVALID`

Exactly one token. The host dispatches to `stepper_core_force_valid()`, not to a
new parser branch that changes position itself. On success the host prints

```
WARN position assumed 0, not homed
OK FORCEVALID 0
```

and leaves faults and all parameters as the core left them. `ERR BUSY` and
`ERR FAULT` map from the core's busy and blocking-fault refusals; `ERR SYNTAX`
is used for extra tokens. A refused `FORCEVALID` MUST NOT set `MOVE_REJECTED`.
The core's success and refusal decisions, position zeroing, and validation flag
come from the linked function. `FORCEVALID` is accepted only while idle with no
blocking fault; informational faults may remain set.

### 2.5 Firmware behaviour deliberately not emulated

The host MUST NOT emulate, and tests MUST NOT claim to cover, any of the
following. The corresponding host inputs or conditions do not exist:

- heartbeat inactivity timeout and the automatic `STOP` it would dispatch;
- USB connection, disconnection, reconnect, USB input draining, partial-line
  clearing on connect, or aborts caused by disconnect;
- the 1000 us driver enable/wake delay, physical ENABLE pin, and driver-enable
  policy after each command;
- the RP2040 watchdog, its kick points, watchdog reset notes, or the
  `P01_MOTION_WATCHDOG=0` compile option;
- alarm-pool allocation, `ERR ALARM` lexical refusal, first-alarm scheduling
  failure, and the driver-disable path;
- automatic connect/reconnect banners and `NOTE reset by watchdog`;
- the firmware `PROFILE` command.

`PROFILE` therefore receives the core's `ERR UNKNOWN`. `ERR ALARM` is never
produced by the host. `KEEPALIVE`, heartbeat settings, banners, and
`FORCEVALID` exercise only command syntax and host/client plumbing, not the
firmware safety mechanisms behind them. `FORCEVALID` exercises the linked core
decision but not the firmware boot sequence.

The host-only `ADVANCE`, `RUNIDLE`, `EDGES`, `LIMIT`, and `GET LIMIT` commands
are not firmware commands and will not exist on a board.

### 2.6 Host acceptance checks

A host test suite MUST verify at least:

1. The build links the unchanged p01 files by hash or by a build rule that
   compiles the sibling paths directly, with no copied source.
2. For a fixed sequence of core commands, host replies equal replies produced by
   calling the p01 core parser/apply/formatter directly; the host adds no
   parameter validation or formatting of its own.
3. Startup gives `STATUS ... pos=INVALID`; `MOVE 0` gives `ERR POSITION` until a
   successful `HOME` or `FORCEVALID`.
4. `ADVANCE`, `RUNIDLE`, and `EDGES` meet the exact formats and edge cases in
   Section 2.3, including a `RUNIDLE` timeout that does not cancel motion. The
   overflow test build changes the compile-time constant `MOCK_EDGE_LIMIT` in
   the test copy of the mock HAL to a small value (`4`) and exercises the same
   recording, overflow-flag, and `FATAL` code path as the full-size 500,000-edge
   limit.
5. Replaying 100 accepted moves from `EDGES` STEP-rise annotations gives the
   same final position and step count as `STATUS`, with monotone times and
   consecutive sequence numbers, including reversed moves and a `DIRINV`
   change while idle.
6. Local commands have the exact replies above, survive core `RESET` where
   specified, and produce no core fault or motion side effect. Heartbeat
   settings never stop a move.
7. `FORCEVALID` emits the warning before its `OK`, produces `ERR BUSY` or
   `ERR FAULT` without setting `MOVE_REJECTED`, and uses the linked core
   decision.
8. `LIMIT` with both polarities drives the core's debounced input correctly and
   leaves channel 1 deasserted.

## 3. Part B: gantry simulator

### 3.1 Simulated parameters and defaults

Every row in this table is **ASSUMED** and simulated. None is measured. Values
given by p09 as design assumptions are still assumptions here. The estimator
tests use these true values unless a scenario explicitly changes them. The
defaults are chosen large enough to be measurable in the simulation and are not
predictions of real hardware.

| Parameter | Default | Meaning / basis |
| --- | ---: | --- |
| `s` | 0.0025 mm | Nominal microstep; p09 design value, assumed |
| `N_rev` | 3200 | Microsteps per screw revolution; p09 design value, assumed |
| `N_elec` | 64 | Microsteps per four-full-step electrical cycle; assumed |
| `k_x0` | +400e-6 | X scale error at `T0`; assumed |
| `k_y0` | -250e-6 | Y scale error at `T0`; assumed |
| `alpha` | +14e-6 /K | Shared screw/scale thermal coefficient; assumed, within p09's 11-17 range |
| `T0` | 20.0 C | Reference temperature for `k0`; assumed |
| `T` baseline | 20.0 C | Nominal scan temperature; assumed |
| `T` hot | 25.0 C | Thermal-test temperature; assumed |
| `epsilon` | +1.0 mrad | X-Y squareness, positive means Y leans toward -X; assumed |
| `b_x` | 0.080 mm | X total lost motion; assumed |
| `b_y` | 0.060 mm | Y total lost motion; assumed |
| `delta_t` | +1.5 ms | Net X sampling delay; assumed, sign may be either in reality |
| `d_x`, `d_y` | +0.30 mm, +0.20 mm | Known constant sensor offset from carriage datum; assumed, not estimated |
| `sigma_r` | 1.0 um per axis | Standard deviation of seeded Gaussian position residual; assumed independent per evaluation |
| `sigma_spot` | 0.10 mm | Standard deviation of isotropic Gaussian sensor spot; assumed |
| `sigma_sensor` | 0.01 | Sensor reading noise, full-scale units; assumed |
| `n_xmax`, `n_ymax` | 56000 | Software travel limit for calibration, 140 mm; assumed |
| `target` | Section 3.4 | Synthetic 0..1 target; assumed |
| seed | 1234 | Base PCG64 seed; assumed |

The periodic tables are zero-mean tables of carriage displacement in mm,
indexed by nonnegative count modulo 3200. The default tables are defined by

```
p_x[n] = 0.012 sin(2*pi*n/3200 + 0.3) + 0.008 sin(2*pi*n/64 + 1.1)  mm
p_y[n] = 0.010 sin(2*pi*n/3200 + 1.7) + 0.007 sin(2*pi*n/64 - 0.4) mm
```

for integer `n`. Both have period 3200 because 64 divides 3200, have zero mean
over 3200 entries, and contain components above the assumed 5 um indicator
accuracy as p09 requires for a demonstrable table. Their peak values are 20 um
and 17 um. Periods 3200 and 64 are assumed; p09 also mentions a possible 2 mm
thread period, which the baseline does not add because its table description
names only the lead and electrical components.

The default scale values `k_x0 = +400 ppm` and `k_y0 = -250 ppm` are modest
assumed lead errors, not claims about any screw. `alpha` is the same for both
axes because p09 writes `k_x(T) = k_x0 + alpha (T-T0)` and says "likewise" for
Y; a per-axis thermal coefficient is not defined in this baseline (Section 9,
decision 7).

### 3.2 True position model

For commanded counts `n_x`, `n_y` measured from the successful-home origin:

```
x_cmd = n_x * s
y_cmd = n_y * s
k_x(T) = k_x0 + alpha * (T - T0)
k_y(T) = k_y0 + alpha * (T - T0)
```

The mechanical guide coordinates before skew are

```
g_x = (1 + k_x(T)) x_cmd + p_x[n_x mod 3200]
g_y = (1 + k_y(T)) y_cmd + p_y[n_y mod 3200]

u_mech = backlash_x(g_x, b_x)
w_mech = backlash_y(g_y, b_y)
```

where `backlash_axis` is the continuous play operator in Section 3.3. At a
sample, the p09 timing term and residual are applied to the guide coordinate:

```
u = u_mech + v_x * delta_t + r_x
w = w_mech + r_y
```

and the exact p09 skew matrix is used:

```
x_true_carriage = u - sin(epsilon) * w
y_true_carriage = cos(epsilon) * w
```

The approximate matrix `(u - epsilon*w, w)` is a first-order estimator
linearisation only, not the truth model. The difference at 1 mrad is negligible
for pass/fail thresholds but the exact form removes ambiguity.

The sensor is not rotated by skew. Its true position is

```
x_true_sensor = x_true_carriage + d_x
y_true_sensor = y_true_carriage + d_y
```

`p_x[...]` and `p_y[...]` are added, not subtracted, and their index is the
nonnegative remainder in `0..3199`, including for negative integer counts. The
timing term applies to X only because the p09 baseline scan moves along X; no Y
timing term exists in the model. `v_x` is the signed commanded speed at the
sample. `r_x` and `r_y` are independent zero-mean Gaussian draws with standard
deviation `sigma_r` once per evaluated observation. `r` is never corrected and
is part of the residual after calibration.

`sigma` for the algebraic p09 expression is the sign of the current commanded
motion after the play operator has settled. After the scan lead-in specified
below, the play output equals the p09 steady-state value
`-b/2 * sigma`, so the two descriptions agree exactly at every sample. At a
reversal the play operator gives the physical transition that the algebraic
formula omits.

### 3.3 Backlash trajectory and homing origin

The p09 equations give the steady-state offset for a known last direction. They
do not define the transient at a reversal: applying `-b/2 * sigma` algebraically
would jump the carriage by `b` at the instant DIR changes. For a time-resolved
edge stream the simulator uses the standard one-dimensional play operator.
With input `g`, output `q`, and previous output `q_prev`:

```
e = g - q_prev
if e >  b/2: q = g - b/2
if e < -b/2: q = g + b/2
otherwise:   q = q_prev
```

`q` therefore follows `g` with offsets `-b/2` after positive travel and `+b/2`
after negative travel, holds during reversal take-up, and is continuous. At a
sample reached after more than `b` of travel in one direction it is numerically
identical to the p09 algebraic term. Tests MUST check both the continuity at a
reversal and this steady-state equality. The integrator initialises each axis
with the carriage at rest and `q` equal to the zero-backlash guide coordinate
at the post-home origin; the first commanded direction then establishes the
offset without an unphysical jump.

During homing, before a successful `HOME`, the p09 scan model is not defined
because counts are not measured from a validated home. The simulator uses the
nominal `s` per STEP with no scan error model to move a machine-coordinate
carriage and trip the switch. After a successful `HOME`, the scan frame starts
at the actual carriage position at the end of back-off, and counts are reset to
zero there. The model's `p[0] - b/2 sigma` at count zero is allowed to be
nonzero: the true coordinate origin is the model datum, not the home switch
contact. Homing repeatability is not added to the baseline. A constant home
offset scenario is defined only as a violated-assumption test in Section 6.

The simulated limit switch is at a fixed machine coordinate below the post-home
origin. The supervisor reads true carriage position from the edge stream,
asserts `LIMIT 1` when the carriage reaches the switch coordinate, and
deasserts it when the carriage leaves the release coordinate. Switch travel
and bounce are assumed ideal; homing repeatability is excluded. The supervisor
advances the host in small virtual-time chunks (at most 100 us) while homing so
that a switch change is delivered before the next few control samples. The
switch location and initial machine position are assumptions of the simulation
scenario and are not p09 error-model parameters.

### 3.4 Synthetic target and sensor

The target is a dimensionless reflectance-like field on the true sensor
coordinate plane. It is piecewise constant with sharp straight edges; the
sharpness is in the target, not in the sensor output. The default target is

- value 0 outside the regions below;
- value 1.0 in `[10.3, 13.7] x [10.4, 17.8]` mm;
- value 0.5 in `[15.1, 17.6] x [11.2, 16.9]` mm.

The scan grid of Section 3.5 covers the target. A vertical edge of the first
rectangle at `x = 10.3` mm, crossed at `y = 14.0` mm well away from horizontal
edges, is the default edge for timing tests.

The sensor model is a normalised isotropic Gaussian spot of standard deviation
`sigma_spot`, followed by additive noise:

```
reading(x_s, y_s) = integral target(x_s+xi, y_s+eta) G(xi,eta; sigma_spot) dxi deta
                    + N(0, sigma_sensor)
```

For each axis-aligned rectangle the convolution is exact using normal CDF
differences along each axis; the background is zero. The effective spot
diameter used by the resampling threshold is `4 * sigma_spot = 0.40 mm`. Sensor
noise is independent for every reading and comes from the dedicated seeded
stream. Repeated readings at one point differ only by this noise (and any
position change). The sensor has no time-response filter: the net delay is
represented only by the `v_x delta_t` term, as in p09. A negative `delta_t` is
allowed and shifts the sample backwards.

The finite spot makes edge locations less sharp than the target: an ideal step
is smoothed symmetrically. For the symmetric spot and equal background and
foreground, the half-contrast crossing is the true edge location. Sensor noise,
not spot asymmetry, sets the edge-localisation noise.

### 3.5 Scan definition and position-triggered sampling

A scan is coordinated by the high-level client. Its baseline parameters are
assumed values:

| Scan parameter | Baseline value |
| --- | ---: |
| X scan speed `v` | +4.0 mm/s (1600 microsteps/s) |
| Acceleration `a` | 10 mm/s^2 (4000 microsteps/s^2) |
| Grid X origin `x0 = n_x0 s` | 8.0 mm (3200 steps) |
| Grid Y origin `y0 = n_y0 s` | 8.0 mm (3200 steps) |
| Sample spacing `m_x s` | 0.5 mm (200 steps) |
| Line spacing `m_y s` | 0.5 mm (200 steps) |
| Scenario X software limit | 20.0 mm (8000 steps) |
| Scenario Y software limit | 20.0 mm (8000 steps) |
| Number of X points | 23, at 8.0..19.0 mm |
| Number of Y lines | 25, at 8.0..20.0 mm |
| Direction mode | unidirectional +X baseline; serpentine comparison |

The p09 lead-in and lead-out in counts are

```
n_acc = v_st^2 / (2 a_st)
n_in  = ceil(n_acc + b/s)
n_out = ceil(n_acc)
n_edge = max(n_in, n_out)
```

Here `v_st` is the commanded cruise speed in steps/s, `a_st` is the commanded
acceleration in steps/s^2, `s` is the nominal step length in mm per step, and
`b` is the total lost motion in mm (`b_x` for X, `b_y` for Y). Compute these
values with exact rational arithmetic and round upward only at the `ceil`.
For the X baseline, `v_st = 1600` steps/s, `a_st = 4000` steps/s^2,
`b_x = 0.080` mm, and `s = 0.0025` mm:

```
n_acc = 1600^2 / (2 * 4000) = 320 steps
b_x/s = 0.080 / 0.0025 = 32 steps
n_in  = ceil(320 + 32) = 352 steps
n_out = ceil(320) = 320 steps
n_edge = max(352, 320) = 352 steps = 0.88 mm
```

The same baseline in millimetres gives the same counts: `v = 4.0` mm/s and
`a = 10` mm/s^2 give `v^2/(2a) = 0.8` mm, so `n_acc = 0.8 / 0.0025 = 320`,
`n_in = ceil((0.8 + 0.08) / 0.0025) = 352`, and
`n_out = ceil(0.8 / 0.0025) = 320`. Use one unit system only; do not convert
`n_acc` to millimetres and divide by `s` again.

with the equivalent Y calculation when Y reversal is being tested. A line move
starts `n_edge` before the first grid count and ends `n_edge` after the last,
contains the entire acceleration before the first trigger and deceleration after
the last trigger, and therefore reaches constant speed before sampling. The
scan move is a single p01 `MOVE`; it starts and ends at rest. This is a
trapezoidal move whose cruise contains all samples. Reaching constant speed
before the first sample is checked, not assumed, by the constant-speed rule
below; a trigger that fails that rule is rejected and the test fails rather
than storing a sample.

For the baseline unidirectional scan:

1. The client homes both axes and establishes X and Y zero.
2. It sets the p01 core parameters (speed, acceleration, microstep 16, pulses,
   `DIRINV = 0`, limits enabled as appropriate), and moves Y in the positive
   direction to the first line at `y0`, approaching in +Y for more than `b_y`.
   Every subsequent line move is also in +Y, so `sigma_y = +1` at all samples.
3. On the first line, X moves to the line start in the negative direction, then
   the scan move runs in +X. On later lines, the carriage returns from the end
   of the previous line to the common start in the negative direction, then the
   scan move is again +X. The return is a separate p01 move. Thus each scan
   starts after a reversal and its lead-in takes up X backlash. Any first-line
   path that does not include a reversal is acceptable only if the same
   `n_edge > b_x/s` lead-in and subsequent lead-out are present and the first
   sample still occurs in constant speed.
4. Each line issues the X scan `MOVE`, waits for `IDLE`, and processes its edge
   segment. Trigger counts are `n_x0 + i m_x` for `i = 0..22`.

For the serpentine comparison, lines alternate +X and -X, starting with +X; no
return move is made between lines. Y still always approaches in +Y. Each line
has its own lead-in and lead-out at the end from which it starts. The direction
sign in the model and the timing term follow the actual line direction.

The simulator derives samples from the edge stream, not from an assumed ideal
clock:

- Reconstruct commanded X count versus time by applying each STEP rising edge's
  direction field. Reject a scan segment with inconsistent DIR/STEP levels,
  missing steps, or nonmonotone times.
- A position trigger occurs at the STEP rising edge that makes the count equal
  the requested grid count for that line, while moving in the requested
  direction. Triggers are accepted only during the specified line traversal,
  not during returns, Y moves, homing, or another line.
- The commanded speed at a trigger is obtained from the actual edge stream by a
  central difference over the adjacent STEP rising edges:
  `v_x = s * (n_{k+1} - n_{k-1}) / (t_{k+1} - t_{k-1})`, with `s` in mm and
  `t` in s, giving mm/s. The speed is signed. This measured commanded speed,
  not the nominal `SPEED` division, is used in `v_x delta_t`.
- A trigger and its neighbours are in the constant-speed part only when two
  rules both accept them. Plan rule: let `D` be the total step count of the
  line move and `n_acc = floor(v_st^2 / (2 a_st))` from the commanded
  parameters. The trigger index `n_k` and its neighbours `n_{k-1}`, `n_{k+1}`
  must all lie in `[n_acc + 1, D - n_acc]`, using only commanded parameters
  and edge indices; because both neighbours must also lie in that interval,
  the effective accepted range for the trigger is
  `n_acc + 2 <= n_k <= D - n_acc - 1`. Edge rule: the two adjacent edge intervals
  `t_k - t_{k-1}` and `t_{k+1} - t_k` must differ by at most 2 us. The 2 us
  limit is the rounding of two 1 us timer ticks; p01's measured worst interval
  error is below 1 us. If either rule rejects the trigger, the trigger is
  rejected. If the two rules disagree, the scan fails with an inconsistency
  report.
- Lead-in rule: before any sample is stored, the first trigger's step count
  from the start of its line move must be at least `n_acc + b/s`, where `b` is
  the total lost motion for that axis (`b_x` for X, `b_y` for Y). Compute
  `n_acc + b/s` with exact rational arithmetic from the commanded `v_st`,
  `a_st`, `s`, and `b`. If the first trigger fails this rule, reject the whole
  scan with a clear error that states the rule, the first trigger's step
  count, and the required count. Store no sample.
- The commanded coordinates are `(n_x s, n_y s)` at the trigger, with `n_y`
  fixed for the line. The last commanded signs are known from the scan plan
  (baseline `sigma_x=+1`, serpentine alternating; `sigma_y=+1`).
- The simulator evaluates the true carriage position from the current play
  state at the trigger, adds `v_x delta_t` and fresh residuals, applies skew,
  adds `d`, and evaluates the sensor model at that true sensor position. The
  sensor target is therefore sampled at the true position associated with the
  commanded trigger, including the net delay term. This is the p09 first-order
  definition; the simulator does not separately integrate a delayed carriage
  trajectory.
- If the same grid point is crossed more than once during a line due to a
  retry, each crossing is a separate candidate; the scan planner keeps only the
  crossing in the designated pass. Ambiguous multiple samples for one point are
  a scan error.

Y positions are not triggered by X samples; they are the fixed line counts.
There is no sample at a Y-only move. Sampled positions on the grid are the p09
lattice points, so commanded-position quantization is zero at these points.

The client stores for every sample, in the estimator-visible file:

- sample id, line index, point index;
- absolute commanded counts `n_x`, `n_y` and commanded `x_cmd`, `y_cmd`;
- planned commanded direction signs and measured signed `v_x`;
- trigger virtual time and line-scan speed setting;
- raw sensor reading;
- scan metadata: temperature, grid origin/spacing, mode, `m_x`, `m_y`, `s`,
  known `d`, scan speed, and line speed.

The scoring file separately stores true carriage position, true sensor position,
clean convolved target value, and the no-noise reading. Observations contain no
true position, true parameter, residual, or noise draw. The raw map before
correction places each reading at commanded grid plus `d`; nothing in the
estimator sees where it truly was.

A scan is accepted only when every designated grid point has exactly one
trigger, all requirements on speed/lead-in hold, both axes report idle with no
blocking fault, and the edge stream has no gaps. Failed lines are recorded with
their error and are not silently replaced by interpolated data.

Direct tests cover these rules. The constant-speed test must accept a trigger
that both rules accept, reject a trigger that the plan rule rejects, reject a
trigger that the edge rule rejects, and fail the scan with an inconsistency
report when the two rules disagree: the plan rule accepts but the edge rule
rejects, or the plan rule rejects but the edge rule accepts. The lead-in test
must reject the scan with a clear error and store no sample when the first
trigger's step count from the start of the line move is `n_acc + b/s - 1`
(351 steps for the X baseline), and must accept the scan when that count is
`n_acc + b/s` (352 steps for the X baseline). For the baseline, the lead-in
rule fires before the plan rule on the first trigger (352 > 321): the first
trigger must be at least `n_acc + b/s` = 352 steps from the start of the line
move, while the plan rule's lower bound is 321. The plan-rule boundary at
`n_acc` = 320 and `n_acc + 1` = 321 is therefore tested directly through
`constant_speed_check`, not through a whole line.

### 3.6 Sensor and instrument defaults for calibration data

The baseline external instrument model used by the calibration-data generator
is:

| Instrument | Assumed value | Use |
| --- | ---: | --- |
| Caliper resolution | 0.01 mm | Quantize every caliper reading |
| Caliper accuracy | plus/minus 0.03 mm | Zero-mean Gaussian with standard deviation 0.03 mm, added per reading |
| Indicator graduation | 0.001 mm | Quantize every indicator reading |
| Indicator accuracy | plus/minus 5 um | Zero-mean Gaussian with standard deviation 0.005 mm, added per reading |
| Reference-block squareness | 20 urad assumed | Fixed zero-mean Gaussian angle error per calibration dataset for the epsilon measurement |
| Temperature log | 0.05 K assumed | Zero-mean Gaussian noise on logged temperature |
| Indicator hysteresis and preload | not modelled in baseline | Assumed zero; a limitation, not a measured claim |

Quantization is performed at the instrument resolution after adding noise. For
the Gaussian baseline, accuracy is interpreted as one standard deviation, which
is conservative compared with treating plus/minus as a hard bound.

Two instrument-error configurations use this model. In the Gaussian baseline,
the caliper and indicator additive errors are the zero-mean Gaussian errors in
the table. In the bounded-uniform configuration, only those two additive errors
are replaced by independent per-reading draws from `Uniform(-0.03, +0.03) mm`
for the caliper and `Uniform(-0.005, +0.005) mm` for the indicator, added before
the same quantization; the reference-block angle and temperature-log errors
remain Gaussian. In this configuration the stated plus/minus accuracy is a hard
bound. Both configurations use the same true defaults, calibration procedures,
sample counts, and seed policy with separately labeled error streams, and every
report MUST name the configuration used. C1 and C2 are run and reported for both
configurations. The C1 acceptance limits and every C2 pass condition apply
separately to each configuration; the C1 expected-accuracy column and the
expected-scatter paragraphs of Section 5.3 describe the Gaussian baseline only.
All other criteria use the Gaussian baseline unless the criterion explicitly
says otherwise.

Repeated measurements average down the independent noise, but not the fixed
block-angle error within one dataset. The instrument readings are generated from
true carriage positions, not from the sensor offset, because a caliper or
indicator touches the carriage or a block, not the scanning sensor. The sensor
is used only for the edge-delay experiment, exactly as p09 specifies.

## 4. Part C: host client

### 4.1 Transport and reply parser

The protocol implementation exists once in a shared module and is used by every
axis link. It has no per-axis or per-experiment copy.

An axis link starts the axis host as a subprocess with pipes, writes complete
ASCII lines terminated by LF, and reads stdout in a separate thread. The reader
buffers arbitrary byte fragments until LF; a line split across `read()` calls is
not truncated. It accepts an optional trailing CR before LF. It never parses a
partial line. EOF with a nonempty partial buffer is a truncated-line error, not
a reply.

The reader classifies complete lines:

- Lines beginning exactly `WARN` or `NOTE` are notices. They are ignored for
  reply matching, recorded for diagnostics, and never terminate a request.
- Lines beginning with `OK`, `ERR`, or `STATUS` are terminal replies. They must
  match the grammar below or raise a malformed-reply error.
- Lines beginning `EDGE ` are simulation edge events. They are delivered to an
  attached edge observer, if one exists, and otherwise retained for diagnostics;
  they are not replies and do not satisfy a pending command. `OK EDGES ...` is
  the terminal reply to the `EDGES` command. The client MUST also treat an
  `EDGE LOST <n>` line with `n > 0` as scan-fatal.
- Empty lines, lines beginning with any other text, lines containing NUL or
  another non-printable control character, and overlong lines (more than 4096
  bytes) are malformed. A malformed line raises a protocol error for the
  pending request and the link enters a desynchronised state; the caller must
  discard pending work and restart the subprocess rather than guess which reply
  belongs to which command.
- A terminal reply with no pending request is a protocol error unless it is a
  documented unsolicited notice. The baseline uses one outstanding request at a
  time.

Terminal grammar:

- `OK` or `OK <nonempty payload>` with ordinary printable ASCII; trailing
  whitespace-only payload is malformed.
- `ERR <CODE>` or `ERR <CODE> <detail>`, where `<CODE>` is an upper-case
  identifier with underscores. The client treats any well-formed `ERR` as a
  command-level refusal and exposes the code and detail; it does not parse an
  `ERR` as a status or an edge.
- `STATUS` has exactly these fields in this order: `state` (one of `IDLE`,
  `ACCEL`, `CRUISE`, `DECEL`, `HOMING`, `FAULT`), `pos` (signed decimal int32
  or `INVALID`), `steps` (unsigned 64-bit decimal), `last_interval_us` (unsigned
  32-bit), `late` (unsigned 32-bit), `late_max` (unsigned 32-bit), and `faults`
  (exactly `0x` followed by two lower-case hexadecimal digits). No missing,
  reordered, duplicated, or extra field is accepted.

The client uses a request/response lock around each axis link so a keepalive
cannot overtake or interleave with another command. Every request has a
configurable wall-clock timeout for testing the client itself; simulation
completion is controlled by virtual time and MUST NOT depend on wall-clock
time. A timeout is a client transport error and does not imply the core stopped.

### 4.2 API and protocol rules

The high-level gantry client owns two axis links and a simulator sample source.
Its public operations are:

- `home(axis=None)`: issue `HOME` to one or both axes, drive virtual time and
  simulated limits to completion, and mark an axis homed only when `STATUS`
  reports `IDLE`, `pos=0`, a valid position, and no `HOMING_FAILED`. Starting a
  `HOME` immediately clears the client's homed flag for that axis. `STOP` during
  homing, a failed homing, or a disconnect leaves it false.
- `move(axis, signed_steps, wait=True)`: require a prior successful home, or the
  explicit bench override below. Send the p01 `MOVE` with no client rewriting.
  Return the reply and, when waiting, the final status. A rejection is surfaced,
  not converted into success.
- `status(axis)`: send `STATUS` and return the parsed structure. `pos=INVALID`
  is preserved rather than converted to a number.
- `set(name, value)` / `get(name)`: send the p01 commands and return parsed
  parameter results. The client does not duplicate the parameter ranges.
- `scan(spec)`: home, position, run the requested lines through both axis
  hosts, feed flushed edges to the simulator, and return the estimator-visible
  observation block plus paths. It never returns scoring truth in the same
  object.
- `force_valid(axis)`: the documented bench override. It sends `FORCEVALID`,
  ignores the leading `WARN` notice, and, only on `OK FORCEVALID 0`, permits
  motion without a home by setting a separate `bench_valid` flag. It does not
  set `homed` and logs that the position is assumed, not homed. Merely setting a
  constructor flag cannot bypass the interlock.

`MOVE 0` is still a move for the client interlock. A rejected `MOVE` does not
change the homed flag. `RESET` invalidates the core position but does not clear
an already successful home in the core's validity rule; the client SHOULD
rehome after reset and MUST rely on the core's `ERR POSITION`, not on its own
cached boolean alone. `HOME` is allowed when position is invalid. If the host
returns `ERR POSITION` while the cached flag is true, the client clears the flag.

Optional keepalives are sent on a timer at the requested interval. A keepalive
is queued behind any outstanding request and sent as soon as the link is free.
Because the host does not implement a timeout, the only observable effects are
the `OK KEEPALIVE` reply and reset of the host's local inactivity timestamp.
The client does not stop motion or change heartbeat settings on its own.

The virtual-time driver is part of the scan/homing supervisor, not hidden in
the protocol parser. It sends `ADVANCE`, `EDGES`, `LIMIT`, and `GET LIMIT` only
through the same axis link and parser. To allow a keepalive between chunks,
long operations use bounded `ADVANCE` chunks rather than a single blocking
`RUNIDLE`. `RUNIDLE` remains available for simple tests and tools.

### 4.3 Client parser fixtures

The fixed fixture set MUST contain at least the following. A fixture consists
of byte chunks, not necessarily complete lines, and the expected event or
error.

| Input event | Expected result |
| --- | --- |
| `OK MOVE 1000\n` | one OK reply, payload `MOVE 1000` |
| `OK\n` | one OK reply with empty payload |
| `OK MOVE 1000\r\n` | same as LF form |
| chunk `OK MOV` then later `E 1000\n` | exactly one complete OK reply |
| `WARN position assumed 0, not homed\nOK FORCEVALID 0\n` | ignore WARN, one OK reply |
| two `NOTE` lines then `OK BANNER\n` | ignore both notes, one OK reply |
| `EDGE 0 10 STEP 1 +1\nOK EDGES 1 ...\n` | edge event then OK reply |
| `ERR RANGE SPEED\n` | one command error, code `RANGE`, detail `SPEED` |
| `ERR RUNIDLE TIMEOUT elapsed_us=10 now_us=10 state=HOMING\n` | command error, no status |
| valid `STATUS ... pos=0 ... faults=0x00\n` | parsed status, integer pos |
| valid `STATUS ... pos=INVALID ... faults=0x01\n` | parsed status, invalid pos |
| `STATUS state=IDLE pos=0\n` | malformed reply |
| STATUS with `faults=0x0` or `0x0A` | malformed reply |
| `OKX\n` | malformed reply, not an OK |
| `ERR\n` | malformed reply |
| blank line `\n` | malformed reply |
| `garbage\n` | malformed reply |
| line containing NUL | malformed reply |
| more than 4096 bytes without LF followed by LF | malformed reply |
| chunk `STAT` then EOF | truncated-line error, no reply |
| complete `OK` without trailing LF then EOF | truncated-line error, not OK |
| malformed line while a request is pending | protocol error for that request, desynchronise |
| terminal reply with no pending request | unsolicited-reply protocol error |

Tests also check that `WARN`, `NOTE`, and `EDGE` never pop a pending request,
that the malformed case cannot hang, and that CRLF is the only accepted
non-LF terminator.

### 4.4 Behaviour not exercisable until a board exists

The following client behaviours remain untested against this host and are
explicitly out of scope for host-only success claims:

- real serial/USB open, enumeration, reconnect, and disconnect handling;
- USB input draining and clearing of partial lines on connect or disconnect;
- heartbeat timeout `STOP` races, suppression of repeated heartbeat stops, and
  whether a keepalive arrives before a real timeout;
- the 1000 us driver enable/wake delay and driver enable/disable transitions;
- alarm-pool refusal (`ERR ALARM`), first-alarm scheduling failure, and abort;
- watchdog resets and connect/reconnect notices;
- real command latency, OS scheduling, and wall-clock timeouts during motion;
- physical limit bounce and electrical polarity outside the mocked logical
  input;
- boot banner order on a real connect and the firmware-only `PROFILE` command.

The host exercises parser grammar, HOME-before-MOVE state, warning and note
skipping, edge delivery, virtual-time chunking, and optional keepalive outbound
traffic only.

## 5. Part D: calibration, correction, and resampling

### 5.1 Data access rule

Calibration and correction estimators may use only:

- commanded counts and positions;
- temperatures and the reference temperature logged by the calibration run;
- caliper or indicator readings, with their assumed noise already applied by
  the data generator;
- p01 parameter values set for a run;
- synthetic sensor readings and commanded trigger coordinates for the p09 edge
  scan that defines `delta_t`;
- known design constants `s`, `N_rev`, `N_elec`, `d`, and the scan plan.

An estimator MUST NOT receive true parameters, true positions, true target
values, residual draws, noise-free readings, the base seed, or a scoring file.
The timing edge scan is the one procedure that uses the synthetic sensor rather
than a caliper or indicator, because p09 defines `delta_t` by forward and reverse
edge scans with the sensor. It uses only raw sensor readings and commanded
positions, never the true edge coordinate. Every other estimator uses data that
a caliper or 0.001 mm indicator experiment could produce.

Each calibration procedure is repeated at least 10 times as p09 requires. The
reported result is the mean and sample standard deviation of the estimates or,
for a table, the mean and standard deviation of the pointwise error over 3200
entries. No estimator chooses a result by looking at truth or selects a seed.

### 5.2 Calibration order

The baseline order is:

1. measure `b_x` and `b_y` by indicator reversal;
2. estimate the periodic tables `p_x`, `p_y` from indicator microstep windows,
   with linear scale/mean removed;
3. estimate `k_x0`, `k_y0` from full-travel caliper displacement after removing
   the estimated periodic difference; a same-direction approach cancels
   backlash;
4. estimate `epsilon` from an indicator line along the reference face, using
   the estimated Y scale, periodic, and backlash terms to obtain `w`;
5. estimate `delta_t` from forward/reverse sensor edge scans at several speeds,
   using the estimated X scale and periodic table to reduce distortion;
6. estimate `alpha` from indicator drift at a fixed far-end position while the
   temperature changes, at the calibrated reference temperature.

This is the accepted calibration order: p09 describes the measurements but does
not state their order or how to remove one term while measuring another. The
periodic table and scale are mildly coupled because a linear trend is removed
from table data while the caliper supplies the absolute scale; one alternating
refinement is allowed, with the final values reported only after convergence of
the subtracted terms.

### 5.3 Estimators

All angles and lengths below are computed in floating point in Python. True
simulation values are fixed at the defaults of Section 3.1 unless a violation
scenario states otherwise.

#### 5.3.1 Backlash, `b_x` and `b_y`

**Data.** Five commanded positions per axis spread along travel, e.g. 8000,
16000, 24000, 32000, and 40000 microsteps. At each position, ten reversal
cycles per axis. In one cycle the carriage arrives at the position moving in the
negative direction and the indicator is read; it is moved farther negative by
more than `b` (200 steps is assumed sufficient), then returned to the same
commanded position moving in the positive direction and read again. Approaching
from the positive direction is the baseline for other measurements; this cycle
is the deliberate exception.

**Estimator.** For each pair, `d_i = reading_negative - reading_positive`. The
estimate is the mean of all 50 differences; the sign is NOT taken as an
absolute value, so a negative result is reported as a sign failure. The
indicator scale has no effect because both readings are on the same indicator.
At the same commanded count, scale, periodic, and skew terms cancel; the
physical play difference is `b`. Residual and indicator noise remain.

**Expected accuracy and tolerance.** With 5 um indicator noise on each reading
and 1 um residual per axis, a single difference has about 7.2 um standard
deviation and 50 differences give about 1.0 um standard error. Expected
single-dataset standard deviation is about 1 um. Acceptance over 100 seeds:
mean absolute error at most 2 um and sample standard deviation at most 2 um for
each axis.

#### 5.3.2 Periodic tables, `p_x` and `p_y`

**Data.** For each axis at the reference temperature, two kinds of indicator
experiment are generated.

- *Fine scan.* At two starting positions separated by half a revolution,
  command 384 microsteps in the positive direction one microstep at a time,
  reading the indicator at every count (0..384). Six 64-step periods occupy
  0.96 mm, inside the assumed 1 mm indicator range. Repeat each scan 10 times.
- *Coarse windows.* Over one revolution, start windows at counts
  0, 400, 800, ..., 2800 (1 mm spacing, 400 microsteps). In each window,
  command counts from the window start through start+400 one microstep at a
  time and read the indicator at every count. The 1 mm window exactly fits the
  assumed indicator range; the endpoints of neighboring windows are the same
  count. Resetting or repositioning the indicator between windows changes only
  an unknown additive constant. Repeat each window 10 times.

Each scan is at a fixed approach direction, positive, with a lead-in greater
than `b`. Readings include indicator quantization and noise and the Gaussian
residual. There is no true coordinate in the data.

**Estimator.** Alternate two fits twice.

- Initial fine table: in each fine scan, remove a least-squares straight line in
  count (scale and mean). Fold the residual into 64 phases `n mod 64` and
  average all scans and periods. Subtract the phase means; the fine table has
  zero mean.
- Coarse table: from each window reading subtract the current fine table at the
  same count. Within a window, retain the local curve; the window's unknown
  offset is left free. Join adjacent windows by adding the constant that makes
  the shared endpoint equal, anchoring the first window at zero. Concatenate
  counts 0..3199. Remove a least-squares straight line over the whole revolution
  (this removes scale and the global mean, but not local curvature) and then
  subtract the mean. This is the coarse table.
- Refine fine: from the original fine scans subtract the current coarse table,
  remove a straight line and mean, fold by `mod 64`, and average again.
- Refine coarse once more using the refined fine table, the same joining, and
  the same linear detrending. The stored table is `p_hat = p_hat_c + p_hat_f`,
  with its mean subtracted from the coarse part so the total has zero mean.
  Window-to-window join offsets are retained as a diagnostic because their
  uncertainty grows with the number of windows.

The residual straight-line removal means a constant and a linear ramp are not
representable in `p`; this matches the p09 statement that scale and mean are
removed. Components below the indicator uncertainty are not claimed; averaging
is what makes the assumed 7-12 um amplitudes recoverable in simulation.

**Expected accuracy and tolerance.** With 10 repeats and 5 um indicator noise,
the pointwise standard error near the anchor is about 1.6 um before window
joining and grows with join distance. Expected table RMSE is about 2-3 um and
the worst point about several micrometres. Acceptance over 100 seeds per axis:
mean pointwise RMSE at most 4.0 um, standard deviation of per-seed RMSE at most
1.5 um, mean maximum absolute error at most 10 um, and standard deviation of
per-seed maximum at most 3 um. A table with a shift, a missing `mod 3200`, or an
off-by-one index fails a direct index and recovery test.

#### 5.3.3 Scale errors, `k_x0` and `k_y0`

**Data.** At the logged reference temperature `T0`, approach a start count in
the positive direction, then traverse a commanded increment `L = 40000`
microsteps (100 mm nominal) in the positive direction. Measure the carriage
displacement with the caliper against a fixed frame reference. The start and
end are static; no timing term applies. Repeat 10 times with a fresh positive
approach. Choose start and end counts inside the software travel limits, e.g.
start at 4000 and end at 44000, and keep the approach direction positive so
backlash cancels between endpoints. Record the temperature, commanded counts,
and caliper readings; the true displacement is never supplied to the estimator.

**Estimator.** For each repeat, the caliper displacement is the end reading
minus the start reading. Subtract the estimated periodic difference
`p_hat[n_end mod 3200] - p_hat[start mod 3200]`. If the start and end last
directions ever differ, also subtract the corresponding
`-b_hat/2 (sigma_end - sigma_start)`. Then

```
k_hat = (mean(displacement) - L_cmd - (p_hat[end] - p_hat[start])
        + backlash_correction) / L_cmd
```

with `L_cmd = L * s` (or equivalently all lengths in microsteps). Use the mean
displacement over repeats and divide by the exact commanded length. The
estimator does not use the true end coordinate.

**Expected accuracy and tolerance.** The caliper noise on a difference is
`sqrt(2) * 0.03 mm`; with 10 repeats the standard error of the displacement is
about 13.4 um, or 134 ppm of 100 mm. The periodic-table subtraction contributes
roughly 30-60 ppm depending on endpoint error. Expected single-dataset standard
deviation is about 100-140 ppm. Acceptance over 100 seeds: mean absolute error
at most 80 ppm and sample standard deviation at most 120 ppm for each axis. The
assumed caliper accuracy alone limits a one-shot full-travel scale measurement to
about 300 ppm, as p09 states.

#### 5.3.4 Squareness, `epsilon`

**Data.** A reference block with a flat face nominally perpendicular to X is
fixed to the frame. An indicator on the carriage touches the face. Move Y in
the positive direction from about 4000 to 44000 microsteps (100 mm), approaching
through a lead-in and reading at 21 evenly spaced positions (every 2000 steps).
Repeat the Y traverse 10 times. At each point the indicator measures X
displacement; the unknown initial reading is an intercept. The true X motion of
the carriage for pure Y travel is `-sin(epsilon) * w`. The true Y guide
coordinate `w` includes Y scale, periodic table, backlash, and residual, none of
which is supplied. The estimated Y model gives `w_hat` from commanded counts
and the already estimated `k_y0`, `p_y`, `b_y`. The reference-block squareness
error is drawn as an assumed 20 urad Gaussian angle for the dataset.

**Estimator.** For each cycle, fit a straight line of indicator reading against
`w_hat`. Let its slope be `m`. The carriage X displacement per unit Y is
`-sin(epsilon)`, so

```
epsilon_hat = -arcsin(m)
```

using the mean slope over the 10 cycles. An intercept is fitted and discarded.
If the measured Y residual is not small compared with the other terms, report
it; the straightness residual is not folded into `epsilon`. The reference-block
angle error is indistinguishable from machine squareness in this experiment and
is included in the reported uncertainty, not subtracted by a truth lookup.

**Expected accuracy and tolerance.** With 5 um indicator noise, 21 points over
100 mm, and 10 cycles, the slope noise is about 12-15 urad standard error. The
fixed 20 urad block error dominates. Expected single-dataset standard deviation
is about 20-25 urad. Acceptance over 100 seeds: mean absolute error at most
30 urad and sample standard deviation at most 40 urad. The assumed indicator
alone limits a one-shot angle to about 50 urad over 100 mm, as p09 states.

#### 5.3.5 Net delay, `delta_t`

**Data.** Use the synthetic sensor and the vertical target edge at `x = 10.3` mm
crossed at a fixed Y away from horizontal edges. Run forward and reverse X
scans at four constant speed magnitudes: 2, 4, 6, and 8 mm/s, all within the
p01 speed limit. For each speed and direction, perform 10 passes, each with a
lead-in and lead-out long enough for acceleration and backlash. Readings are
position-triggered at commanded counts spaced 20 microsteps (0.05 mm) over a
window around the edge. Record raw sensor readings and commanded positions;
do not record the true edge position. At each pass, estimate the commanded edge
coordinate `x_edge_cmd` as the half-contrast crossing of the raw reading
profile. Estimate the two plateau levels from readings far from the edge; for a
symmetric spot the half-contrast crossing equals the true edge location modulo
noise.

**Estimator.** Let `sigma_s` be the sign of the pass and `n` the microstep
nearest the crossing. Form the calibrated edge coordinate

```
q = (1 + k_x_hat(T)) x_edge_cmd + p_x_hat[n mod 3200]
    - (b_x_hat/2) sigma_s + d_x
```

Here `d_x` is a known constant and cancels between opposite directions; its
inclusion documents the sensor reference. For each speed magnitude `V`, average
the 10 forward and 10 reverse `q` values, then set

```
Delta_app(V) = mean(q_forward) - mean(q_reverse)
```

and fit a straight line `Delta_app(V) = b_fit - 2 V delta_t_hat` by ordinary
least squares over the four positive magnitudes `V`. The intercept is a
speed-fit backlash estimate and is reported separately from the reversal
indicator estimate. Then `delta_t_hat = -slope / 2`. The estimate is rejected
if the fit residual is inconsistent with the per-pass noise or if fewer than
three distinct speeds are available. The sign is never taken as absolute.
The absolute edge location and `d_x` cancel; the corrected q removes the known
scale and periodic distortion at the measured crossing. P09's raw-commanded
version is retained only as a diagnostic, because ignoring p09's own periodic
table would turn periodic displacement into an intercept bias.

**Expected accuracy and tolerance.** At the assumed spot and sensor noise, a
single edge crossing has a few micrometres of location noise; averaging 10
passes at each of four speeds gives roughly 0.05-0.10 ms standard error in
`delta_t` and well under 2 um in the intercept. Acceptance over 100 seeds: mean
absolute error in `delta_t` at most 0.08 ms, sample standard deviation at most
0.12 ms, and the `b_fit` intercept within 2 um mean error of the true `b_x`.
`delta_t` is allowed to be negative in principle; no sign constraint is imposed
by the estimator.

#### 5.3.6 Thermal coefficient, `alpha`

**Data.** At a fixed commanded position near the far end of X (about 40000
microsteps, 100 mm), approached in +X, log the indicator reading and temperature
while the machine moves from cold to steady state. The baseline levels are 20.0,
20.5, 21.0, ..., 25.0 C (11 levels), repeated in 10 independent warm cycles. At
each level wait for the assumed settling and take one indicator reading and one
logged temperature with the assumed 0.05 K log noise. The commanded position,
indicator reading, and logged temperature are the only data. The reference
temperature `T0 = 20.0 C` comes from the scale calibration. The indicator stand
and frame expansion are part of the effective coefficient; the simulation does
not separate screw and frame, matching p09's statement that this test cannot
separate them.

**Estimator.** For each cycle, regress indicator reading against logged
temperature `T`. The slope `m` is in mm/K. The carriage position at fixed
command changes as `(1 + k(T)) x_cmd`; the constant periodic, backlash, and
mean terms do not change with temperature in this model. Thus

```
alpha_hat = mean(m) / x_cmd
```

where `x_cmd = 100 mm`. If the sign is opposite to the expected positive thermal
expansion, report it rather than force it positive. The fit is accepted only if
the residual falls relative to the no-thermal model and `alpha_hat` is within a
stated plausible material range plus tolerance; otherwise the material-range
value or a diagnostic is reported, and the failure is not hidden.

**Expected accuracy and tolerance.** The assumed 5 um indicator noise over 11
temperature levels and 10 cycles gives about 2-3e-6 /K standard error. The
5 K excursion produces about 7 um at 100 mm, close to the indicator limit as
p09 notes. Acceptance over 100 seeds: mean absolute error at most 3.5e-6 /K and
sample standard deviation at most 4.0e-6 /K. The same estimated `alpha` is used
for both axes; estimating a separate Y coefficient is not defined in this
baseline.

### 5.4 Correction pipeline

Given calibrated values `k_x0_hat`, `k_y0_hat`, `alpha_hat`, `b_x_hat`,
`b_y_hat`, `epsilon_hat`, `delta_t_hat`, `p_x_hat`, `p_y_hat`, and the known
`d_x`, `d_y`, `s`, `N_rev`, `T0`, each estimator-visible observation is mapped
as follows. The temperature is the logged temperature for the reading; the
commanded signs and speed come from the scan plan and edge stream, not truth.

```
kx = k_x0_hat + alpha_hat (T - T0)
ky = k_y0_hat + alpha_hat (T - T0)
x_cmd = n_x s
y_cmd = n_y s

u_hat = (1 + kx) x_cmd + p_x_hat[n_x mod 3200]
        - (b_x_hat/2) sigma_x + v_x delta_t_hat
w_hat = (1 + ky) y_cmd + p_y_hat[n_y mod 3200]
        - (b_y_hat/2) sigma_y

x_est = u_hat - sin(epsilon_hat) w_hat
y_est = cos(epsilon_hat) w_hat
x_map = x_est + d_x
y_map = y_est + d_y
```

The exact sine and cosine are used in correction, matching the truth model; the
linearised `-epsilon*w` is permitted only inside estimators that fit an angle.
The residual `r`, the sensor noise, and any unmodelled effect are not corrected.
The raw reading is always stored beside `(x_map, y_map)`. Before correction the
baseline map coordinate is `(x_cmd + d_x, y_cmd + d_y)`, so comparing before and
after uses the same sensor offset. A calibration residual is reported; it is not
folded into a fudge factor.

For the timing term, `v_x` is the edge-derived signed commanded speed at the
trigger, as in Part B. For Y lines there is no timing term. The signs are known
from the commanded path: `+1` for the baseline +X scan and +Y approaches; the
serpentine scan alternates X. A user must not supply a true direction from the
truth file.

### 5.5 Resampling

After correction, compute for every reading the displacement from its assigned
regular grid node:

```
delta_i = sqrt((x_map_i - x_grid_i)^2 + (y_map_i - y_grid_i)^2)
delta_max = max_i delta_i
```

The comparison lengths are the smaller of the commanded sample spacing
`m_x s` and the effective spot size `4 sigma_spot`. With the baseline values
that is `min(0.5 mm, 0.40 mm) = 0.40 mm`. The working threshold is
`threshold = f * min(m_x s, 4 sigma_spot)` with `f = 0.1`, giving 0.040 mm.
Resampling is applied when `delta_max > threshold`, or when a test forces it.
The threshold decision uses only corrected estimates, never truth.

When resampling is not applied, the output is the raw readings with their
estimated true coordinates beside them. When it is applied:

- Each scan line is assumed straight and parallel to X. Its Y coordinate is the
  mean of its readings' `y_map` values (including `d_y`); this averages the
  independent Y residual rather than treating per-reading jitter as line wobble.
- Along each line, linearly interpolate the raw reading values onto a common
  uniform X grid in estimated true sensor coordinates. The grid spacing is
  `h_x = m_x s` (0.5 mm baseline), with nodes on multiples of `h_x` from the
  home datum. A node is kept only if it lies inside every line's covered
  `x_map` interval.
- Across lines, at each common X node, linearly interpolate onto uniform Y grid
  nodes with spacing `h_y = m_y s`, kept only inside the intersection of the
  line Y coverage. No extrapolation is performed at either stage.
- Discard nodes outside the measured region; do not fill them by edge
  replication. Report the coverage mask, the resampled grid, the raw readings,
  and the estimated coordinates together.
- Report the interpolation limitation: linear interpolation low-pass filters
  sharp features, underestimates narrow peaks, and makes neighbouring noise
  correlated. A midpoint between two independent equal-noise readings has half
  the variance, not half the standard deviation. The resampled map is never the
  sole output.

The grid origin and spacing follow decision 10 because p09 says only "regular
grid in true coordinates"; anchoring at the home datum and using the nominal
sample and line spacings makes the resampled grid reproducible. A different
spacing or anchor requires an explicit scan option; it does not change the
baseline.

### 5.6 P09 error-budget predictions

For the baseline scan region (8..19 mm in X, 8..20 mm in Y), before correction
at `T = T0`, the worst-case linear sum of the modelled coordinate errors at the
worst point is:

| Contribution | X worst (um) | Y worst (um) |
| --- | ---: | ---: |
| Scale at 19-20 mm | 7.6 | 5.0 |
| Peak periodic table | 20.0 | 17.0 |
| Backlash half-width | 40.0 | 30.0 |
| Timing `v delta_t` at 4 mm/s | 6.0 | 0 |
| Skew `epsilon * y` | 20.0 | 0.01 |
| Residual, 3 sigma | 3.0 | 3.0 |
| **Worst-case sum W** | **97** | **55** |

The geometric radial worst-case prediction is
`sqrt(97^2 + 55^2) = 112 um`. These are p09's linear-sum headline style, not an
RSS result. After correction, using the calibration tolerances above as
planning half-widths (80 ppm scale, 10 um table maximum, 2 um backlash,
0.08 ms delay, 30 urad skew, 4e-6/K thermal over 5 K, 3 um residual), the
planning worst-case is about `W_after_x = 17 um`, `W_after_y = 16 um`, radial
`23 um`.

For RSS, p09 permits root-sum-square only for terms with a stated distribution
assumption (sensor noise and off-lattice quantization). For map-coordinate error
on the microstep lattice, quantization is zero and sensor noise does not move
the carriage; a literal p09 RSS total for coordinates is therefore zero and is
not a useful comparison with a coordinate map. To obtain a secondary prediction
for comparing simulated coordinate RMS, this specification defines an explicitly
labelled **extended RSS diagnostic** over the simulated stochastic and
calibration-error terms, treating them as independent zero-mean: residual and
calibration estimate errors. Before correction, the modelled systematic
magnitudes are included as their RMS values over the scan region for this
diagnostic only; this is not a p09-authorized confidence bound. The resulting
planning numbers are:

- before correction: `R_x ~44 um`, `R_y ~31 um`, radial `~54 um`;
- after correction: `R_x ~4.7 um`, `R_y ~4.5 um`, radial `~6.5 um`.

Sensor noise and finite spot belong to the reading-value budget, not the
coordinate-mapping budget; they are reported separately as reading noise and
edge-localisation uncertainty. Quantization contributes zero at scan grid
points and is not added to the map. The use of an extended RSS is flagged in
Section 8 because it extends p09's literal rule.

The measured map error in the simulation is scored as the coordinate error
between `(x_map, y_map)` and the true sensor position `(x_true_sensor,
y_true_sensor)`. It excludes reading noise and resampling interpolation error;
those are tested separately. Homing repeatability is excluded from the
baseline and is added only as the zero-offset violation scenario.

## 6. Measurable acceptance criteria

Every criterion below has a number and a test method. All are simulation-only
measurements of self-consistency.

The tolerances and bounds in Section 6 are frozen. A run that misses any
tolerance or bound MUST be investigated and reported; it MUST NOT be silently
rerun, dropped, or reclassified as a pass. A tolerance or threshold may be
changed only with a written reason in the Section 12 change log, which MUST
record the old and new value and the affected criterion. Until such an entry
exists, the values in this section remain normative.

### C1. Parameter recovery over at least 100 seeds

For each calibration estimator, generate 100 independent calibration datasets
with fixed true defaults and independent measurement-noise/residual streams.
Report, for each axis/parameter, the mean signed error, mean absolute error,
sample standard deviation, and per-seed errors. Run C1 separately for the
Gaussian baseline and bounded-uniform configurations of Section 3.6, using 100
datasets for each and reporting separate result tables. For both configurations,
the "Bias/mean tolerance" and "Sample SD tolerance" columns are pass conditions.
The "Expected single-dataset accuracy" column describes the Gaussian baseline
only and is not a pass condition for the bounded-uniform configuration. A pass
requires all applicable rows of the following table.

| Parameter | Bias/mean tolerance | Sample SD tolerance | Expected single-dataset accuracy |
| --- | ---: | ---: | ---: |
| `k_x0`, `k_y0` | mean abs error <= 80 ppm | <= 120 ppm | about 95-140 ppm |
| `b_x`, `b_y` | mean abs error <= 2 um | <= 2 um | about 1 um |
| `epsilon` | mean abs error <= 30 urad | <= 40 urad | about 20-25 urad |
| `p_x`, `p_y` table | mean RMSE <= 4.0 um | RMSE SD <= 1.5 um; max-abs mean <= 10 um, SD <= 3 um | RMSE about 2-3 um |
| `delta_t` | mean abs error <= 0.08 ms | <= 0.12 ms | about 0.05-0.10 ms |
| `alpha` | mean abs error <= 3.5e-6 /K | <= 4.0e-6 /K | about 3e-6 /K |
| `b_fit` from edge intercept | mean abs error <= 2 um | <= 2 um | sub-micrometre to 1 um |

The test must fail if an estimator returns the true value by accessing truth.
It may use the same seed list for all estimators, but each estimator's noise
stream is labeled separately.

### C2. Map error before and after correction

Run the baseline 23 x 25 point map at `T=T0` for 100 seeds with the true values
of Section 3.1. For every reading compute the coordinate error to true sensor
position. Before correction use commanded grid plus `d`; after correction use
Section 5.4. Score before and after on the same readings. Run C2 separately for
the Gaussian baseline and bounded-uniform configurations of Section 3.6, using
calibration estimates produced under the matching configuration and reporting
separate result tables. Every numerical pass condition in the C2 table applies
separately to both configurations. The extended-RSS planning prediction is the
same for both because it uses the frozen calibration-tolerance half-widths; the
35 percent comparison is evaluated against that prediction for each
configuration.

| Metric | Pass condition |
| --- | ---: |
| Before radial RMS (mean over seeds) | 45..65 um |
| Before per-axis maximum <= W_before | X <= 97 um, Y <= 55 um |
| Before radial maximum <= W_before_rad | <= 112 um |
| After radial RMS (mean over seeds) | <= 7.0 um |
| After per-axis RMS | <= 5.0 um each |
| After radial maximum | <= 23 um |
| After per-axis maximum | X <= 17 um, Y <= 16 um |
| After/before RMS ratio | <= 0.16 |
| Extended RSS after, radial | <= 6.5 um planning prediction, empirical within 35 percent |

The test computes W and the extended RSS from the declared parameters and
tolerances, not from a hidden true-coordinate lookup. The observed before RMS
must not exceed the worst-case prediction. A corrected map that is no better
than the uncorrected one fails even if both are below a loose absolute bound.
The test also runs a separate section with the calibrated correction on data
generated from an independent validation seed and verifies no calibration data
leakage.

### C3. Thermal correction

At `T = 25 C` and the true `alpha = 14e-6/K`, evaluate the far-end displacement
near 100 mm. For 100 seeds, the error with thermal correction must be at most
2.5 um RMS over the travel points and at most 5 um maximum, while the
uncorrected thermal error at that point must be at least 5 um. Run the map of
C2 at 25 C after correction: radial RMS at most 7.5 um and maximum at most
25 um. This shows that the thermal term improves the map and does not merely
fit a constant.

### C4. Failure when backlash depends on speed

Replace the simulator's constant backlash with an explicitly violated
speed-dependent law, e.g. `b_x(V) = 0.080 mm + 0.003 mm/(mm/s) * |V|`, keeping
all other defaults. The constant-backlash estimators MUST fail in the expected
way, not be silently accepted:

- the edge fit's `Delta_app(V)` becomes inconsistent with the constant-`b`,
  constant-`delta_t` model; with the linear law above it is accidentally
  absorbed into a wrong slope, so the recovered `delta_t` error must exceed the
  C1 `delta_t` tolerance by a clear margin (expected error about 1.5 ms), and
  the edge-fit residual diagnostic must be reported;
- the indicator reversal estimate at quasi-static speed and the edge intercept
  differ by more than the combined C1 tolerances, and a speed sweep of the
  reversal estimate must show a nonzero trend;
- a map corrected with the constant estimate must have after-correction radial
  maximum greater than the C2 after bound and the validation report must say the
  constant-backlash assumption failed.

A test that only checks the parameter table for finite numbers, or that uses
truth to decide the failure, does not count. The known limitation that a linear
speed dependence can be confused with `delta_t` in one speed fit is part of the
expected failure: the independent indicator check and map validation must catch
it.

### C5. Failure with a nonzero start offset

Add a constant home/start offset of `+0.100 mm` to true carriage X, with unchanged
scale, periodic, backlash, skew, and timing parameters. The estimators that
measure differences (scale, backlash, periodic, skew, timing, thermal) must
remain within C1 where the offset cancels, except that absolute map coordinates
must not be silently shifted into a fictitious `k` or `b`. The corrected map
must show:

- relative error after subtracting the mean map offset remains within the C2
  after RMS limit (the pattern is still mapped);
- absolute radial RMS is at least 90 um and absolute maximum is at least
  100 um, so the C2 absolute after-correction criterion fails and the failure is
  reported as an unmodelled home offset;
- parameter biases do not exceed the C1 limits by more than a combined
  tolerance, so the offset is not absorbed into a calibration parameter.

This is the expected failure for an omitted term; the system must not claim an
absolute map is accurate when the homing datum has shifted.

### C6. Client protocol parsing fixtures

Run the byte-chunk fixtures of Section 4.3. Pass requires every expected event,
error, status field, note/warning skip, edge delivery, malformed-line rejection,
truncation rejection, and desynchronisation outcome exactly. A mutation that
treats `WARN` or `NOTE` as a reply, accepts a missing-status field, accepts a
one-digit fault mask, or treats EOF without LF as a complete reply MUST fail
this test.

### C7. Host protocol and emulation tests

Run the checks of Section 2.6. In addition, the host-only commands are tested
with exact output lines: `ADVANCE` including zero and maximum, `RUNIDLE` idle,
fault, timeout, and stalled, `EDGES` empty and nonempty with sequence and
direction fields, and both limit polarities. Local commands are tested for
syntax, range, persistence across core `RESET`, warning-before-`OK` for
`FORCEVALID`, and absence of heartbeat timeout. A pass requires 100 percent
exact replies and no motion side effect from a rejected local command.

### C8. Determinism with a fixed seed

With fixed seed `1234`, run the full map, calibration, and correction pipeline
twice in fresh processes. The estimator-visible observation file (numbers in
canonical order), selected edge timestamps, estimated parameter tables, and map
outputs MUST be bit-identical. Re-running with a different seed MUST change the
noise realisations and per-seed estimates while leaving fixed true parameters
and grid geometry unchanged. Sorting, hash order, or a reduction-order change
must not change the result. A test that uses unseeded random or wall-clock time
fails.

### C9. No estimator may read truth

Static tests build the import graph and fail if any module in the estimator or
correction path imports `sim.truth`, opens a truth path, or reads a config
attribute holding true parameters. Runtime tests pass an observation object
whose truth-named attributes raise on access, and separately mutate truth-file
values; all estimates must be identical under the mutation. The calibration
generator may use truth, but only its raw measurement output is handed to the
estimator. The truth writer's files are not in the estimator working data path.
An injected estimator line that accesses `true_x`, `true_y`, `true_params`, or
the base seed MUST be caught.

### C10. Resampling behaviour

For a forced-resampling configuration (`f = 0.01` gives a 4 um threshold under
the baseline spacings), verify that:

- resampling is triggered by the corrected estimated displacement, using only
  observations;
- linear interpolation reproduces an affine field within 1e-9 mm at interior
  nodes and never extrapolates beyond the common coverage;
- nodes outside the intersection are dropped and reported in the mask;
- the raw readings and estimated coordinates are still present in the output;
- when `delta_max <= threshold`, the raw/coord output is used and no resampled
  grid is fabricated;
- a known narrow peak is smoothed and boundary values are not replicated.

### C11. Host/client/scan integration

With two axis hosts and a fixed seed, home both axes through simulated limit
switches, run the baseline scan, and verify every grid point has exactly one
sample, every sample is in the constant-speed portion, the Y sign is +1, the
unidirectional X sign is +1, the edge stream has no gaps, and the client's
reported status agrees with the final host status. Repeat with the serpentine
mode and verify that X signs alternate at the correct lines and that Y still
approaches positively. A HOME failure (`HOMELIMIT` reached with the switch never
asserted) must remain a blocking failure and must not produce a map.

Homing MUST also be tested for co-simulation chunk-size dependence. With the
same seed, initial machine position, switch geometry, homing parameters, and
limit polarity, run homing twice with the supervisor's `ADVANCE` chunk cap set
to 100 us and to 10 us (Section 3.3). The homing success/failure outcome, the
approach and back-off STEP counts, the final core status (`IDLE` or `FAULT`,
`pos`, and faults), the cumulative `step_count`, and the final true
machine-carriage coordinate at the end of back-off MUST be identical. A test
that only checks that both runs eventually succeed is insufficient.

### C12. Deliberate mutation plan

The project MUST include an automated mutation runner. Each mutant is a small
deliberate source change; the listed test MUST fail. The runner reports the
mutant, the failing test, and the first failing assertion. A mutant that is not
killed is a specification/test gap.

| Mutation | Location | Test that must catch it |
| --- | --- | --- |
| Backlash sign flipped: `-b/2 sigma` becomes `+b/2 sigma` | Truth model or correction | Direct steady-state model test at both signs; reversal dataset; C1 `b` sign; C2 before/after error worsens |
| Skew sign flipped: `-sin(epsilon)w` becomes `+sin(epsilon)w` | Truth model or correction | Direct target/truth test with positive epsilon; C1 epsilon sign; C2 after error grows |
| Estimator reads true coordinates or true parameters | Any estimator | C9 truth firewall and sentinel/mutation tests |
| `delta_t` sign flipped: `+v delta_t` becomes `-v delta_t`, or `dt = +slope/2` | Truth, correction, or edge fit | Edge `Delta_app(V)` test; C1 `delta_t` sign; C2 timing term |
| Periodic index off by one: `n mod 3200` becomes `(n-1) mod 3200` or `n mod 3199` | Truth model or estimator | Impulse-table index test at n=0, 1, 3199, 3200; C1 table RMSE and max; scan sample error |
| Periodic index is not wrapped at 3200 (plain index) | Truth or estimator | Negative and large-count table tests; `n=3200` equals `n=0`; C1 |
| Thermal sign flipped or alpha omitted | Truth, correction, thermal estimator | C3; far-end warm/cold direction; C1 alpha sign |
| Scale uses `x_cmd` without `(1+k)` or flips k sign | Truth or correction | C1 scale sign; C2 before/after; direct formula test |
| Timing term added to Y, or omitted from X | Truth/correction | Y invariance test with nonzero X speed; C1 edge fit; C2 timing |
| Backlash applied instantaneously at reversal, no play continuity | Simulator | Continuous-play reversal test: no jump of b at DIR change; steady-state equality at samples |
| Plan constant-speed rule off by one: range start `n_acc` instead of `n_acc + 1` | Scan check | Constant-speed test: a trigger at `n_acc` steps from the start of the line move is rejected |
| Edge constant-speed rule widened to 3 us, or removed | Scan check | Constant-speed test: adjacent edge intervals that differ by 2 us are accepted; a difference of 3 us is rejected |
| Lead-in `b/s` dropped from `n_in`: `n_in = ceil(n_acc)` | Scan planner or scan check | Lead-in test: first trigger at `n_acc + b/s - 1` = 351 steps is rejected with a clear error and no sample is stored; 352 steps is accepted |
| Sensor finite spot removed (point sampling) | Sensor model | Spot-width edge test: target step output must be smoothed; edge-localisation residual; C4/C1 noise model |
| Calibration window offsets not joined, or mean not removed | Table estimator | C1 table mean/step diagnostics; C11? table index and boundary test |
| Resampling extrapolates or drops raw readings | Resampler | C10; finite coverage and raw-retention assertions |
| Client treats WARN or NOTE as a terminal reply | Parser | C6 fixed fixtures; BANNER and FORCEVALID multi-line tests |
| Client accepts truncated line at EOF | Reader | C6 `STAT`/`OK` EOF fixtures |
| HOME-before-MOVE guard disabled or bypassed by a flag only | Client | Move without home must raise before sending; bench override must require successful `FORCEVALID` |
| Host `EDGES` clears before printing or omits direction | Host | C7 edge replay vs `STATUS`; monotone sequence and direction test |
| Host `RUNIDLE` returns success at timeout or cancels motion | Host | C7 timeout test: `ERR RUNIDLE TIMEOUT`, core still active, pending callback preserved |
| `LIMITPOL` raw handling lets channel 1 mask channel 0 | Host fixture / core path | C7 both-polarity test; channel 1 must stay deasserted |
| Determinism uses unseeded RNG or wall-clock | Simulator/instrument generator | C8 repeat hash and different-seed test |
| Caliper 0.03 mm or indicator 5 um uncertainty omitted | Calibration data generator | C1 expected scatter and C2 before/after budget comparison; single-seed noise test |
| Edge fit ignores estimated periodic/scale correction | Timing estimator | C1 timing; a periodic-rich edge location differs from raw-commanded fit |
| Verbatim copied core logic in host | Host build | C7 build hash and direct core-reply comparison; code review/test import binding |

### C13. Claim limitations record

The test report MUST state in its summary, for every pass: "Simulation only;
self-consistency, not hardware validation." It MUST list the unmodelled terms
(sensor hysteresis, bearing play, straightness, lost steps, homing repeatability
outside C5, corrected-command quantization, real timing jitter, USB, watchdog,
driver enable, and electrical effects). A pass of C1-C12 MUST NOT be represented
as a measured gantry accuracy, a measured parameter, or a timing guarantee.

## 7. Project workflow (normative sequence, not code)

A normal run is: start two axis hosts; start the client; home both axes with
simulated limits; load the default true parameter set into the simulator (never
into an estimator); run a calibration experiment set; estimate parameters from
observations only; run the baseline map at a new seed; correct and optionally
resample; score the map against the separate truth file; compare against the
worst-case and extended-RSS predictions; run the mutation suite. The same
workflow with a changed seed is a repeat. A normal map run must not feed true
coordinates into correction, rescoring, or a parameter heuristic.

## 8. Ambiguities found in the source documents

The following are unresolved or silent points in p01 and p09. Section 9 records
the accepted resolution of each point; those resolutions are normative here and
do not change the source.

1. **Two axes versus one p01 protocol.** p01 defines one core and no axis
   prefix. This specification uses one host process per axis; p09 never defines
   how a two-axis controller multiplexes single-axis commands.
2. **Host boot position and local-command state.** p01 says core init sets
   position valid but firmware aborts at boot. It does not say which a host
   emulator should do. It also does not specify exact host handling of overlong
   lines, host-only commands, or whether `SET HEARTBEAT`, `KEEPALIVE`, and
   `BANNER` are accepted while busy.
3. **No host command for limit inputs.** p01 supplies mock limit setters, but
   the line protocol has no command to change a switch. Simulation cannot
   complete `HOME` without an extension. The raw-channel behavior for a
   polarity change also needs a harness rule.
4. **Continuous backlash versus steady-state equation.** p09's `-b/2 sigma`
   term is a steady-state expression for a chosen last direction; it does not
   define the transient at a reversal and would produce a discontinuity. The
   correspondence with a physical play operator, the initial state after homing,
   and the true coordinate origin are not specified.
5. **Exact versus first-order skew and timing.** p09 gives both an exact matrix
   and a first-order approximation, and applies `v Delta_t` only to X. It does
   not state which is truth, how `v` is obtained from discrete STEP edges, or
   whether the delay is a position term at the trigger or a delayed trajectory
   sample.
6. **All error-table values are assumptions.** The p09 budget table has
   placeholders for lead, periodic, backlash, skew, Abbe, sensor, and homing
   terms. Any numeric simulation default is necessarily invented and must stay
   labelled ASSUMED. There is no measured target accuracy for the instrument.
7. **Periodic table construction.** p09 specifies period 3200 and a 64-step
   electrical cycle but does not give the baseline table, its zero-mean
   convention, handling of negative counts, how the coarse window and fine
   microstep measurements are separated and joined, or how the table's scale
   trend is removed without circularity.
8. **Scale procedure contamination.** The p09 scale procedure measures a long
   travel from home and divides by commanded length. The same model says an
   endpoint contains periodic and backlash terms; the text does not say to
   subtract them or whether they average out. The starting direction after home
   is not explicitly tied to the back-off direction.
9. **Squareness measurement contamination.** The p09 indicator face test uses
   Y travel, so the Y periodic, scale, and backlash terms affect the reading.
   It mentions reference-block squareness only as an uncertainty, without a
   numeric default or a statement of whether the block angle is subtracted or
   included in the reported result.
10. **`Delta_t` reference and data.** p09 defines `Delta_t` by sensor edge scans,
    not by the caliper or indicator experiments, and does not say whether the
    calibrated periodic table and scale should be removed from commanded edge
    positions before the two-speed fit. The sensor, target edge, scan speeds,
    and edge-localisation uncertainty are undefined until the sensor is chosen.
11. **Thermal coefficient interpretation.** p09 writes one `alpha` and says
    "likewise" for Y, while the error budget refers to screw, frame, and rods
    separately. It is unclear whether `alpha` is shared, per-axis, or an
    effective combined coefficient, and how the indicator stand/frame expansion
    enters. The acceptance sentence for `alpha` is also ambiguous.
12. **RSS applicability.** p09 restricts RSS to terms with stated distribution
    assumptions (sensor noise and off-lattice quantization). For coordinate-map
    error on the lattice, both are absent or zero, so a literal RSS total cannot
    be compared with a coordinate RMS. An RSS over all terms needs an explicit
    independence/distribution assumption not present in p09.
13. **Resampling details.** p09 says "regular grid in true coordinates" but does
    not define grid spacing, origin, how a line's Y coordinate is chosen when
    each reading has residual, or the exact residual-displacement measure used
    for the `f=0.1` criterion. The spot size is also sensor-dependent.
14. **Sensor and target are unspecified.** p09 states the sensor is undecided
    and leaves target pattern, spot profile, noise, offset, and the relationship
    between finite spot and sample spacing open. Every numeric sensor and target
    value here is an assumption.
15. **Reference uncertainty semantics.** "Accuracy plus/minus 0.03 mm" and
    "5 um" are not identified as Gaussian standard deviations or hard bounds;
    p09 also mentions caliper resolution, indicator graduation, indicator
    hysteresis, and a reference block certificate. Whether to model resolution,
    hysteresis, preload, and block angle, and how, is open.
16. **Truth firewalling.** p09 says calibration uses an external reference and
    is not circular, but it does not define a software boundary preventing an
    estimator from reading the simulator's true parameters or scoring
    coordinates.
17. **Position-trigger mechanism.** p01 has no sample-trigger pin or protocol
    event. The trigger points and their relation to core edges, the exact speed
    sample, and whether the timing delay is evaluated as a trajectory or a
    position offset are not in p01 or p09.
18. **Host/client error handling.** p01 defines command replies but not host
    line-buffer overflow, `EDGES` memory limits, client treatment of malformed
    or truncated lines, EOF without LF, unsolicited replies, or the association
    of warning and note lines with a pending command.
19. **Homing in the simulation.** p09 excludes homing repeatability from
    relative accuracy and adds it to absolute accuracy, but gives no value. How
    a simulated limit switch interacts with the model's count origin, and
    whether the switch uses truth or ideal nominal motion, is unspecified.
20. **Commanded-position quantization after correction.** p09 discusses the
    plus/minus 1.25 um floor for off-lattice corrected targets. p01 can only
    issue integer microsteps, and resampling operates on recorded readings; how
    to represent quantization of a corrected move command in this rehearsal is
    not defined. The baseline leaves it out and keeps only the sign/rounding
    diagnostic at the grid.

## 9. Accepted decisions

The decisions below resolve the ambiguities in Section 8 and are normative for
this specification. Items 1-5, 7, and 9-11, 13, and 14 accept the rules stated in
the referenced sections. Items 6, 8, and 12 include the clarifications recorded
below.

1. **Process topology — accepted.** Two single-axis host processes are used, one
   per axis (Section 1.1). No two-axis protocol and no one-process, two-core host
   are defined.
2. **Boot and bench validity — accepted.** The host calls `stepper_core_abort()`
   at startup, and `FORCEVALID` is the only bench bypass (Sections 2.2, 2.4, and
   4.2).
3. **Limit extension — accepted.** Host-only `LIMIT`/`GET LIMIT` commands are
   added, and the logical channel state is preserved across `LIMITPOL` changes
   (Section 2.3.4).
4. **Backlash trajectory — accepted.** The continuous play operator is used for
   edge-time truth, and the p09 algebraic term is only its settled steady state.
   The home origin is the post-home model datum, and homing repeatability is
   excluded from the baseline (Section 3.3).
5. **Skew and timing — accepted.** The truth model uses exact sine and cosine,
   estimators use the first-order form where stated, the timing term is X-only
   `v delta_t`, and `v_x` is the signed speed derived from the edge stream at the
   trigger (Sections 3.2, 3.5, and 5.3.5).
6. **Assumed dataset — accepted with clarification.** The defaults of Section
   3.1 are kept unchanged. They are chosen large enough to be measurable in the
   simulation and are not predictions of real hardware; none is measured.
7. **Calibration sequence and corrections — accepted.** The baseline sequence is
   the one in Section 5.2. The scale, squareness, and delay fits subtract the
   estimated periodic and backlash terms, and one shared `alpha` is used for both
   axes.
8. **Instrument uncertainty — accepted with a second configuration.** The
   Gaussian baseline of Section 3.6 remains unchanged, including quantization
   and the 20 urad reference-block error. A second bounded-uniform configuration
   replaces the caliper and indicator additive errors with independent uniform
   draws bounded by `+/-0.03 mm` and `+/-5 um` before the same quantization; the
   reference-block angle and temperature-log errors remain Gaussian. C1 and C2
   are run and reported separately for both configurations. The C1 acceptance
   limits and every C2 pass condition apply separately to each configuration;
   the C1 expected-accuracy column and the Section 5.3 expected scatter values
   describe the Gaussian baseline only.
9. **Error-budget RSS — accepted.** The extended RSS diagnostic of Section 5.6 is
   accepted and explicitly labelled as an extension to p09. A literal p09 RSS is
   not used as a coordinate-map acceptance total at lattice points.
10. **Resampling — accepted.** The baseline uses grid spacing `m_x s` and `m_y s`,
    home-datum anchoring, mean line Y, and `f=0.1` with the `4 sigma_spot`
    definition (Section 5.5). Forced resampling remains a test option.
11. **Host exact conventions — accepted.** The `RUNIDLE` default 120 s, timeout
    `ERR RUNIDLE TIMEOUT ...`, overlong-input `ERR SYNTAX`, `EDGES` 500,000-edge
    flush limit, and host-only command error strings of Section 2 are accepted.
12. **Acceptance schedule and frozen tolerances — accepted.** C1, C2, and C3 use
    100 seeds, and the tolerance values in Section 6 are kept as written. The
    tolerances are frozen: a run that misses one MUST be investigated and
    reported, and a threshold may be changed only with a written reason in the
    Section 12 change log (Section 6).
13. **Truth access enforcement — accepted.** The import/API firewall and separate
    truth files are mandatory project structure, not only test discipline
    (Sections 1.4, 5.1, and 6 C9).
14. **Sensor realism — accepted.** The finite-spot Gaussian convolution and iid
    sensor noise, with the target of Section 3.4, are sufficient for this
    rehearsal. No sensor-dependent spot, correlated noise, or different target is
    added to the baseline.

## 10. Proposed file layout

```
p12-gantry-sim/
  SPEC.md
  host/
    host_main.c
    Makefile                      # links ../p01-motion/src unchanged
  client/
    __init__.py
    protocol.py                   # one reply parser/reader
    axis_link.py                  # subprocess I/O and request queue
    gantry.py                     # home, move, status, set/get, scan, bench bypass
    keepalive.py
  sim/
    __init__.py
    params.py                     # all ASSUMED defaults, explicitly labelled
    model.py                      # true error model and play operator
    target.py                     # synthetic target
    sensor.py                     # finite-spot convolution and noise
    scan.py                       # grid, triggers, edge reconstruction, observations
    calibration_data.py           # caliper/indicator/edge-scan experiments
    truth.py                      # truth generation and scoring writer only
  estimators/
    __init__.py
    backlash.py
    periodic.py
    scale.py
    skew.py
    timing.py
    thermal.py
  correction/
    __init__.py
    correction.py
    resample.py
  tools/
    run_scan.py
    calibrate.py
    validate.py
    mutate.py
    check_truth_firewall.py
  tests/
    host/
    client/
    sim/
    estimators/
    integration/
    fixtures/
  data/                           # generated, ignored; observations and truth separated
```

The `data/` tree, if written, MUST use separate paths such as
`data/*/observations/` and `data/*/truth/`; estimator tools receive only the
former. The file layout is a proposal; no code files are created by this
specification.

## 11. Required future firmware work

The p01 protocol and core have no sample-trigger mechanism: there is no command,
pin, or protocol event that requests a sample at a commanded position, and no
hardware trigger latency or resolution is defined. The sample points in this
simulation are therefore derived from the recorded STEP/DIR edges as specified
in Section 3.5, not from a firmware sample trigger. Before a real instrument can
perform the position-triggered scan, future p01 firmware work MUST define and
expose a deterministic sample-trigger mechanism synchronized to the motion
trajectory, including trigger timing, direction handling, latency, resolution,
and reporting of missed or duplicate triggers, and extend the protocol so a
host can use it. Until that work exists, this project validates only the
simulated edge-derived sampling pipeline and makes no claim that p01 hardware
can acquire these samples.

## 12. Change log

The change log is the only place where a frozen tolerance may be changed. Any
entry that changes a tolerance MUST state the reason, the old and new values,
and the affected criterion.

| Date | Change | Reason |
| --- | --- | --- |
| 2026-12-29 | Recorded the accepted Section 9 decisions; added the bounded-uniform instrument configuration (Section 3.6); required C1/C2 reporting for both configurations; froze Section 6 tolerances; added the homing chunk-size invariance test (C11); added corrected-command quantization to C13; added Required future firmware work (Section 11). No tolerance value changed. | Project owner decisions on Section 9 and requested additions. |
