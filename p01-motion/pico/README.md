# p01-motion RP2040 Firmware

This directory contains the RP2040 firmware wrapper for the stepper core in
`../src/stepper_core.c`. Build instructions and the exact SDK/toolchain paths
used for this project are in [BUILD.md](BUILD.md).

## Hardware safety

- **`ENABLE` is actively driven and active-low by default.** `PIN_ENABLE` is
  controlled by the HAL rather than being tied permanently to an external
  circuit. At boot the HAL configures the pin as an SIO output, writes the
  inactive latch level, and only then enables the output driver. The driver is
  enabled shortly before an accepted `MOVE` or `HOME` command and disabled when
  a processed command or heartbeat `STOP` leaves the core idle or blocking-
  faulted, at the end of `PROFILE`, and during an abort.
- **Fit an external pull-up on `ENABLE`.** An A4988 `ENABLE` input is
  active-low, so the pull-up holds the driver disabled while the RP2040 is in
  reset or before firmware configures the pin. Firmware drives the pin inactive
  at boot, but cannot protect that interval while the MCU is unpowered or held
  in reset.
- **Wait before the first step.** When motion starts with the driver currently
  disabled, firmware enables the driver and waits at least 1000 microseconds
  before dispatching the command to the core. The wait is aborted if USB
  disconnects.
- **Limit inputs use internal pull-ups.** `PIN_LIMIT_A` and `PIN_LIMIT_B` are
  inputs with pull-ups enabled; the switches are expected to pull them low when
  asserted.
- **No software guarantee replaces driver protection.** Verify the A4988
  current limit, supply decoupling, microstepping pins, and wiring on the
  actual board. Do not rely on firmware alone to keep the driver disabled
  during power sequencing.

## USB disconnect and command input

- A CDC USB disconnect immediately disables the driver, cancels any pending
  step timer, drives `STEP` low, aborts active motion, and clears fault flags
  while preserving runtime parameters. The position is marked invalid
  (`STATUS` reports `pos=INVALID`); `MOVE` replies `ERR POSITION` until a
  `HOME` completes successfully. Any partially received command line and
  buffered USB input are discarded.
- USB input is ignored and drained while disconnected. After reconnection, the
  input line starts empty. The driver remains disabled until the next valid
  motion command.
- `hal_cancel_schedule()` always leaves `STEP` low, including when called by
  the core or by the abort path.

## Heartbeat timeout

The firmware provides local heartbeat commands in addition to the core command
interface:

| Command | Reply | Description |
| --- | --- | --- |
| `KEEPALIVE` | `OK KEEPALIVE` | Refresh the inactivity timer without changing motion state. |
| `SET HEARTBEAT <ms>` | `OK HEARTBEAT <ms>` | Set the inactivity timeout. `0` disables it; default is `2000` ms. Maximum is `3600000` ms. |
| `GET HEARTBEAT` | `OK HEARTBEAT <ms>` | Read the current timeout. |

The heartbeat timer resets whenever a complete input line is received,
including `KEEPALIVE`. If the timeout is non-zero, the driver is enabled, and
no new line arrives within the timeout, firmware sends `STOP` to the core once
and prints the core reply. A new input line clears the sent state. Invalid
heartbeat values reply with `ERR SYNTAX` or `ERR RANGE` and leave the previous
value unchanged. These local commands are handled by the firmware and are not
passed to the core.

## Critical-section locking and profiling

The HAL protects every core access with a lock that masks only the alarm IRQ
used by the scheduler, using the NVIC interrupt enable/disable registers. This
avoids blocking unrelated interrupts while keeping the timer callback from
racing core state. `hal_core_lock()`/`hal_core_unlock()` are idempotent for
nested use; the alarm IRQ is restored only by the outermost unlock.

`PROFILE` runs a dry-run move while recording timer and lock statistics. Its
reply includes the original interval and callback fields plus:

- `critical_min_us`, `critical_mean_us`, `critical_max_us`: duration of the
  masked core critical sections.
- `critical_samples`: number of measured critical sections.

A profile is aborted with `ERR PROFILE DISCONNECT` if USB disconnects while it
is running, or `ERR PROFILE TIMEOUT` if it does not complete in time. The saved
core state is restored before returning.

## RAM execution of the step path

The linker override in [linker/default_text_excludes.incl](linker/default_text_excludes.incl)
keeps the stepper core and its timing-related SDK support out of flash `.text`
and places them in RAM. This includes the core, alarm pool/time code, hardware
timer code, divider helpers, int64 helpers, and memory-operation helpers. The
HAL timer callback, scheduling, pin writes, core lock/unlock, and driver
control functions are also marked for RAM execution.

The intent is that flash stalls cannot block the timer ISR and the step pulse
callback chain. Command parsing, static validation, and reply formatting now
run in the main loop outside `hal_core_lock()`. The masked region contains only
parsed-command application to core state and the first schedule update. The
longest masked path is therefore command application (MOVE/STOP profile math
and scheduling), not tokenization or `snprintf`. On real hardware, measure the
longest masked section with the `PROFILE` critical statistics and account for
flash/USB interrupt latency before assuming a particular step rate is safe.

## Behaviour summary

- Before dispatching an accepted `MOVE`/`HOME`, the firmware enables the
  driver if it is disabled and waits at least 1 ms. Malformed or rejected
  commands never enable it; a command rejected while already moving does not
  interrupt that motion.
- The driver is disabled when a processed command or heartbeat `STOP` leaves
  the core idle or blocking-faulted. Informational faults never disable a
  running move.
- `SET`/`GET`/`STATUS`/`CLEARFAULT` and other commands retain the core
  protocol and validation rules. `MOVE`/`HOME` must be issued while the core is
  idle as required by the core.
- The A4988 timing limits, pulse widths, limit switches, and real-world speed
  limits remain hardware-dependent; the PC mock tests validate the deterministic
  core, not electrical timing.
