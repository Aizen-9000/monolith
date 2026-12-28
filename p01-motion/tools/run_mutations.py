#!/usr/bin/env python3
"""Mutation-test the p01-motion stepper core.

Run from p01-motion with:

    python tools/run_mutations.py

The script copies src/, include/, and tests/ into a temporary directory,
applies each of the twenty-seven review mutations to a fresh copy, builds every test
program and the stage-3 runner with

    -std=c99 -Wall -Wextra -Wpedantic -Wconversion -O2

runs every C test program plus tests/reference_stage3.py, and prints a table
of mutations versus failing programs. It exits nonzero if any mutation is not
caught and always removes its temporary directory before exiting.

The compiler defaults to gcc and can be overridden with the CC environment
variable.
"""

import os
import shlex
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Sequence, Tuple


PROJECT_ROOT = Path(__file__).resolve().parent.parent
CFLAGS = ["-std=c99", "-Wall", "-Wextra", "-Wpedantic", "-Wconversion", "-O2"]
BUILD_TIMEOUT_S = 120
TEST_TIMEOUT_S = 180


@dataclass(frozen=True)
class Replacement:
    relative_path: str
    old: str
    new: str
    count: int


@dataclass(frozen=True)
class Mutation:
    name: str
    replacements: Tuple[Replacement, ...]


MUTATIONS: Tuple[Mutation, ...] = (
    Mutation(
        "pulse minimum",
        (
            Replacement(
                "src/stepper_core.c",
                "    return (core->pulse < 1U) ? 1U : core->pulse;",
                "    return core->pulse;",
                1,
            ),
            Replacement(
                "src/stepper_core.c",
                "if ((low_time < pulse_min) || (low_time < 1U)) {",
                "if (low_time < pulse_min) {",
                1,
            ),
            Replacement(
                "src/stepper_core.c",
                "if ((high_time < pulse_min) || (high_time < 1U)) {",
                "if (high_time < pulse_min) {",
                1,
            ),
        ),
    ),
    Mutation(
        "DIR setup",
        (
            Replacement(
                "src/stepper_core.c",
                "core->move_start_us = post_write + core->dir_setup;",
                "core->move_start_us = post_write;",
                2,
            ),
        ),
    ),
    Mutation(
        "position sign",
        (
            Replacement(
                "src/stepper_core.c",
                "((core->move_dir > 0) ? 1 : -1)",
                "((core->move_dir > 0) ? -1 : 1)",
                1,
            ),
        ),
    ),
    Mutation(
        "isqrt off by one",
        (
            Replacement(
                "src/stepper_core.c",
                "    return root;\n}",
                "    return root + 1ULL;\n}",
                1,
            ),
        ),
    ),
    Mutation(
        "accumulated intervals",
        (
            Replacement(
                "src/stepper_core.c",
                """    uint64_t t_q16 = profile_time_q16(core, step);
    uint64_t rounded_us = (t_q16 + 32768ULL) >> 16;
    uint32_t target_tick = core->move_start_us + (uint32_t)rounded_us;""",
                """    uint64_t t_q16 = profile_time_q16(core, step) -
                     profile_time_q16(core, step - 1U);
    uint64_t rounded_us = (t_q16 + 32768ULL) >> 16;
    uint32_t target_tick =
        ((step == 1U) ? core->move_start_us : core->prev_rise_us) +
        (uint32_t)rounded_us;""",
                1,
            ),
        ),
    ),
    Mutation(
        "acceleration phase length",
        (
            Replacement(
                "src/stepper_core.c",
                """    uint64_t n_acc_cap = ((uint64_t)vmax * (uint64_t)vmax) /
                         (2ULL * (uint64_t)accel);""",
                """    uint64_t n_acc_cap = ((uint64_t)vmax * (uint64_t)vmax) /
                         ((uint64_t)accel);""",
                1,
            ),
        ),
    ),
    Mutation(
        "timer wrap",
        (
            Replacement(
                "src/stepper_core.c",
                """    int32_t diff = (int32_t)(target_tick - now);
    uint32_t delay = (diff > 0) ? (uint32_t)diff : 0U;""",
                """    int32_t diff = (int32_t)(target_tick - now);
    uint32_t delay = (target_tick > now) ? (uint32_t)diff : 0U;""",
                1,
            ),
        ),
    ),
    Mutation(
        "speed limit",
        (
            Replacement(
                "src/stepper_core.c",
                "    case P_SPEED:\n        return (value >= 1) && (value <= 4000);",
                "    case P_SPEED:\n        return (value >= 1);",
                1,
            ),
            Replacement(
                "src/stepper_core.c",
                """    case P_SPEED:
        if ((value < 1) || (value > 4000)) {
            return false;
        }""",
                """    case P_SPEED:
        if (value < 1) {
            return false;
        }""",
                1,
            ),
        ),
    ),
    Mutation(
        "homing back-off",
        (
            Replacement(
                "src/stepper_core.c",
                """                begin_profile(core, (int8_t)(-core->home_dir),
                              core->home_backoff, core->home_speed,
                              core->accel, (uint8_t)PM_HOME_BACKOFF, false);""",
                """                begin_profile(core, (int8_t)(-core->home_dir),
                              1U, core->home_speed,
                              core->accel, (uint8_t)PM_HOME_BACKOFF, false);""",
                1,
            ),
        ),
    ),
    Mutation(
        "limit ignored",
        (
            Replacement(
                "src/stepper_core.c",
                """    if ((core->limit_en != 0U) && limit_is_asserted(core)) {
        enter_fault(core, (uint8_t)STEPPER_FAULT_LIMIT_HIT);
        return;
    }
""",
                "",
                1,
            ),
        ),
    ),
    Mutation(
        "STOP at 2x accel",
        (
            Replacement(
                "src/stepper_core.c",
                """    radicand = (2ULL * (uint64_t)remaining * 1000000000000ULL) /
               (uint64_t)core->move_accel;""",
                """    radicand = (2ULL * (uint64_t)remaining * 1000000000000ULL) /
               (2ULL * (uint64_t)core->move_accel);""",
                1,
            ),
            Replacement(
                "src/stepper_core.c",
                """    distance = (v0_q16 * v0_q16) /
               (2ULL * (uint64_t)core->move_accel * (1ULL << 32));""",
                """    distance = (v0_q16 * v0_q16) /
               (4ULL * (uint64_t)core->move_accel * (1ULL << 32));""",
                1,
            ),
            Replacement(
                "src/stepper_core.c",
                """    core->decel_t_total_q16 = (v0_q16 * 1000000ULL) /
                              (uint64_t)core->move_accel;""",
                """    core->decel_t_total_q16 = (v0_q16 * 1000000ULL) /
                              (2ULL * (uint64_t)core->move_accel);""",
                1,
            ),
        ),
    ),
    Mutation(
        "new target ignores speed",
        (
            Replacement(
                "src/stepper_core.c",
                """        begin_profile(core, (command->value > 0) ? (int8_t)1 : (int8_t)-1,
                      (command->value > 0) ? (uint32_t)command->value
                                           : (uint32_t)(-command->value),
                      core->speed, core->accel, (uint8_t)PM_NORMAL, true);""",
                """        begin_profile(core, (command->value > 0) ? (int8_t)1 : (int8_t)-1,
                      (command->value > 0) ? (uint32_t)command->value
                                           : (uint32_t)(-command->value),
                      200U, core->accel, (uint8_t)PM_NORMAL, true);""",
                1,
            ),
        ),
    ),
    Mutation(
        "late detection removed",
        (
            Replacement(
                "src/stepper_core.c",
                """    lateness = (int32_t)(now_us - core->event_target_us);
    if (lateness > 0) {
        uint32_t positive = (uint32_t)lateness;

        if (positive > core->late_max) {
            core->late_max = positive;
        }
        if (positive > core->late_thresh) {
            core->faults = (uint8_t)(core->faults |
                                     STEPPER_FAULT_LATE_CALLBACK);
            if (core->late_count < UINT32_MAX) {
                core->late_count++;
            }
        }
    }""",
                """    lateness = (int32_t)(now_us - core->event_target_us);
    (void)lateness;""",
                1,
            ),
        ),
    ),
    Mutation(
        "late comparison > changed to >=",
        (
            Replacement(
                "src/stepper_core.c",
                "        if (positive > core->late_thresh) {",
                "        if (positive >= core->late_thresh) {",
                1,
            ),
        ),
    ),
    Mutation(
        "late counter not incremented",
        (
            Replacement(
                "src/stepper_core.c",
                """            if (core->late_count < UINT32_MAX) {
                core->late_count++;
            }""",
                """            if (core->late_count < UINT32_MAX) {
                (void)core->late_count;
            }""",
                1,
            ),
        ),
    ),
    Mutation(
        "late counter not saturating",
        (
            Replacement(
                "src/stepper_core.c",
                """            if (core->late_count < UINT32_MAX) {
                core->late_count++;
            }""",
                """            core->late_count++;""",
                1,
            ),
        ),
    ),
    Mutation(
        "late cleared by CLEARFAULT",
        (
            Replacement(
                "src/stepper_core.c",
                """        hal_cancel_schedule();
        core->faults = 0U;""",
                """        hal_cancel_schedule();
        core->faults = 0U;
        core->late_count = 0U;
        core->late_max = 0U;""",
                1,
            ),
        ),
    ),
    Mutation(
        "LATE_CALLBACK added to blocking mask",
        (
            Replacement(
                "src/stepper_core.c",
                """    return (core->faults & (STEPPER_FAULT_LIMIT_HIT |
                            STEPPER_FAULT_PULSE_TOO_SHORT |
                            STEPPER_FAULT_HOMING_FAILED)) != 0U;""",
                """    return (core->faults & (STEPPER_FAULT_LIMIT_HIT |
                            STEPPER_FAULT_PULSE_TOO_SHORT |
                            STEPPER_FAULT_HOMING_FAILED |
                            STEPPER_FAULT_LATE_CALLBACK)) != 0U;""",
                1,
            ),
        ),
    ),
    Mutation(
        "STEP fall scheduled from callback-entry time (old behaviour)",
        (
            Replacement(
                "src/stepper_core.c",
                "    schedule_event_at(core, write_ts + pulse_min, (uint8_t)EV_STEP_FALL);",
                "    schedule_event_at(core, now + pulse_min, (uint8_t)EV_STEP_FALL);",
                1,
            ),
        ),
    ),
    Mutation(
        "debounce disabled",
        (
            Replacement(
                "src/stepper_core.c",
                """    if (timestamp_us == core->limit_sample_us) {
        return false;
    }
    asserted = limit_read_asserted(core);
    if ((asserted ? 1U : 0U) == core->limit_sample_state) {
        core->limit_deb_state = (uint8_t)(asserted ? LIM_ASSERTED : LIM_INACTIVE);
    }""",
                """    asserted = limit_read_asserted(core);
    core->limit_deb_state = (uint8_t)(asserted ? LIM_ASSERTED : LIM_INACTIVE);""",
                1,
            ),
        ),
    ),
    Mutation(
        "LIMITPOL ignored",
        (
            Replacement(
                "src/stepper_core.c",
                """    if (core->limit_pol != 0U) {
        logical = raw_high;
    } else {
        logical = (~raw_high) & HAL_LIMIT_CHANNEL_MASK;
    }""",
                """    (void)core;
    logical = (~raw_high) & HAL_LIMIT_CHANNEL_MASK;""",
                1,
            ),
        ),
    ),
    Mutation(
        "default PULSE left at 2",
        (
            Replacement(
                "src/stepper_core.c",
                "    core->pulse = 10U;",
                "    core->pulse = 2U;",
                1,
            ),
        ),
    ),
    Mutation(
        "FORCEVALID ignores busy/fault decision",
        (
            Replacement(
                "src/stepper_core.c",
                """    if (has_blocking_fault(core)) {
        return STEPPER_RESULT_ERR_FAULT;
    }
    if (core->state != (uint8_t)ST_IDLE) {
        return STEPPER_RESULT_ERR_BUSY;
    }
""",
                "",
                1,
            ),
        ),
    ),
    Mutation(
        "FORCEVALID does not reset position",
        (
            Replacement(
                "src/stepper_core.c",
                """    core->position = 0;
    core->position_valid = true;
    return STEPPER_RESULT_OK_FORCEVALID;""",
                """    core->position_valid = true;
    return STEPPER_RESULT_OK_FORCEVALID;""",
                1,
            ),
        ),
    ),
    Mutation(
        "HOME does not invalidate position",
        (
            Replacement(
                "src/stepper_core.c",
                """        core->position_valid = false;
        core->homing_active = true;""",
                """        core->homing_active = true;""",
                1,
            ),
        ),
    ),
    Mutation(
        "HOME failure leaves position valid",
        (
            Replacement(
                "src/stepper_core.c",
                """static void enter_fault(stepper_core_t *core, uint8_t fault)
{
    core->faults = (uint8_t)(core->faults | fault);""",
                """static void enter_fault(stepper_core_t *core, uint8_t fault)
{
    core->faults = (uint8_t)(core->faults | fault);
    if (fault == (uint8_t)STEPPER_FAULT_HOMING_FAILED) {
        core->position_valid = true;
    }""",
                1,
            ),
        ),
    ),
    Mutation(
        "DRYRUN toggle does not invalidate",
        (
            Replacement(
                "src/stepper_core.c",
                """        if ((uint8_t)value != core->dry_run) {
            core->position_valid = false;
        }
        core->dry_run = (uint8_t)value;""",
                """        core->dry_run = (uint8_t)value;""",
                1,
            ),
        ),
    ),
)


def read_text(path: Path) -> str:
    with open(path, "r", encoding="utf-8", newline="") as handle:
        return handle.read().replace("\r\n", "\n").replace("\r", "\n")


def write_text(path: Path, text: str) -> None:
    with open(path, "w", encoding="utf-8", newline="\n") as handle:
        handle.write(text)


def apply_mutation(work: Path, mutation: Mutation) -> None:
    for replacement in mutation.replacements:
        path = work / replacement.relative_path
        text = read_text(path)
        found = text.count(replacement.old)
        if found != replacement.count:
            raise RuntimeError(
                f"{mutation.name}: {replacement.relative_path} expected "
                f"{replacement.count} occurrence(s), found {found}"
            )
        write_text(path, text.replace(replacement.old, replacement.new))


def compiler_command() -> List[str]:
    return shlex.split(os.environ.get("CC", "gcc"))


def build_program(work: Path, source: Path, output: Path) -> Tuple[bool, str]:
    command = compiler_command() + CFLAGS + [
        "-I", str(work / "include"),
        str(work / "src" / "stepper_core.c"),
        str(work / "src" / "mock_hal.c"),
        str(source),
        "-o", str(output),
        "-lm",
    ]
    completed = subprocess.run(
        command,
        cwd=str(work),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=BUILD_TIMEOUT_S,
    )
    return completed.returncode == 0, completed.stdout


def run_program(
    work: Path, command: Sequence[str], env: dict
) -> bool:
    try:
        completed = subprocess.run(
            command,
            cwd=str(work),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=TEST_TIMEOUT_S,
            env=env,
        )
    except subprocess.TimeoutExpired:
        return False
    return completed.returncode == 0


def test_programs(work: Path) -> List[Path]:
    return sorted((work / "tests").glob("test_*.c"))


def run_suite(work: Path) -> Tuple[List[str], List[str]]:
    build_dir = work / "build"
    build_dir.mkdir()
    suffix = ".exe" if os.name == "nt" else ""
    tests = test_programs(work)
    programs: List[Tuple[str, Path]] = []
    build_failures: List[str] = []

    for source in tests:
        name = source.stem
        output = build_dir / (name + suffix)
        ok, output_text = build_program(work, source, output)
        if ok:
            programs.append((name, output))
        else:
            build_failures.append(f"{name}: {output_text.strip()}")

    runner_source = work / "tests" / "stage3_runner.c"
    runner_output = build_dir / ("stage3_runner" + suffix)
    runner_ok = False
    if runner_source.exists():
        runner_ok, output_text = build_program(work, runner_source, runner_output)
        if not runner_ok:
            build_failures.append(
                f"stage3_runner: {output_text.strip()}"
            )

    env = os.environ.copy()
    env["STAGE3_RUNNER"] = str(runner_output)
    failing: List[str] = []

    for name, program in programs:
        if not run_program(work, [str(program)], env):
            failing.append(name)

    reference = work / "tests" / "reference_stage3.py"
    if reference.exists():
        if runner_ok and not run_program(
            work, [sys.executable, str(reference)], env
        ):
            failing.append("reference_stage3.py")

    return failing, build_failures


def print_table(results: Iterable[Tuple[str, List[str], List[str]]]) -> bool:
    rows = []
    all_caught = True
    for name, failing, build_failures in results:
        if build_failures:
            detail = "BUILD FAILED: " + " | ".join(build_failures)
            all_caught = False
        elif failing:
            detail = ", ".join(failing)
        else:
            detail = "(none)"
            all_caught = False
        rows.append((name, detail))

    name_width = max(len("Mutation"), *(len(name) for name, _ in rows))
    detail_width = max(
        len("Failing programs"), *(len(detail) for _, detail in rows)
    )
    print(f"{'Mutation'.ljust(name_width)} | Failing programs")
    print(f"{'-' * name_width}-+-{'-' * detail_width}")
    for name, detail in rows:
        print(f"{name.ljust(name_width)} | {detail}")
    return all_caught


def main() -> int:
    temp_root = Path(tempfile.mkdtemp(prefix="p01_motion_mutations_"))
    try:
        base = temp_root / "base"
        base.mkdir()
        for directory in ("src", "include", "tests"):
            shutil.copytree(PROJECT_ROOT / directory, base / directory)

        results: List[Tuple[str, List[str], List[str]]] = []
        for index, mutation in enumerate(MUTATIONS):
            work = temp_root / f"run_{index:02d}"
            shutil.copytree(base, work)
            try:
                apply_mutation(work, mutation)
            except RuntimeError as error:
                results.append((mutation.name, [], [str(error)]))
                continue
            failing, build_failures = run_suite(work)
            results.append((mutation.name, failing, build_failures))

        all_caught = print_table(results)
        return 0 if all_caught else 1
    finally:
        shutil.rmtree(temp_root, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
