#include "mock_hal.h"
#include "stepper_core.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

enum {
    T_IDLE = 0,
    T_FAULT = 5
};

static stepper_core_t core;
static char reply[256];
static int checks;
static int failures;

static void check(int condition, const char *test, const char *detail)
{
    checks++;
    if (!condition) {
        failures++;
        printf("FAIL [%s] %s\n", test, detail);
    }
}

static int send_expect(const char *line, const char *expected,
                       const char *test)
{
    stepper_core_command(&core, line, reply, sizeof(reply));
    checks++;
    if (strcmp(reply, expected) != 0) {
        failures++;
        printf("FAIL [%s] cmd='%s' got='%s' expected='%s'\n",
               test, line, reply, expected);
        return 0;
    }
    return 1;
}

static int set_ok(const char *name, long long value)
{
    char line[96];
    char expected[96];

    (void)snprintf(line, sizeof(line), "SET %s %lld", name, value);
    (void)snprintf(expected, sizeof(expected), "OK %s %lld", name, value);
    return send_expect(line, expected, "setup");
}

static void reset_all(void)
{
    mock_hal_reset();
    stepper_core_init(&core);
    mock_hal_clear_edges();
}

static int run_events(void)
{
    uint64_t events = 0U;

    while (((core.state == 1U) || (core.state == 2U) ||
            (core.state == 3U) || (core.state == 4U)) &&
           mock_hal_has_pending() && (events < 5000000ULL)) {
        mock_hal_advance_next();
        events++;
    }
    return core.state == T_IDLE;
}

/* LATETHRESH=10: injected delays 15/11/3000 are strictly above and delay 10
   is at the threshold. Delays 15/11 flag only LATE_CALLBACK (late=1,
   late_max=delay) and finish exactly; delay 3000 at speed 4000/PULSE 2 also
   makes the next low gap too short, so faults combine with PULSE_TOO_SHORT. */
static void test_late_callback(void)
{
    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)send_expect("MOVE 20", "OK MOVE 20", "late callback");
    mock_hal_inject_kind_latency_next(MOCK_CB_DIR, 15U);
    check(run_events(), "late dir callback", "move did not finish");
    check(core.state == T_IDLE, "late dir callback", "not IDLE");
    check(core.faults == STEPPER_FAULT_LATE_CALLBACK,
          "late dir callback", "wrong fault bits");
    check(core.late_count == 1U, "late dir callback", "late count");
    check(core.late_max == 15U, "late dir callback", "late max");
    check(core.position == 20, "late dir callback", "wrong position");
    check(core.step_count == 20U, "late dir callback", "wrong steps");
    (void)send_expect("MOVE 1", "OK MOVE 1", "late dir callback");
    check(run_events(), "late dir callback", "move after late did not finish");
    check(core.state == T_IDLE, "late dir callback", "not IDLE after late");
    check(core.faults == STEPPER_FAULT_LATE_CALLBACK,
          "late dir callback", "late fault not informational");
    check(core.late_count == 1U, "late dir callback", "late count changed");
    check(core.late_max == 15U, "late dir callback", "late max changed");
    check(core.position == 21, "late dir callback", "wrong post-late position");
    check(core.step_count == 21U, "late dir callback", "wrong post-late steps");
    (void)send_expect("CLEARFAULT", "OK", "late dir callback");
    check(core.faults == 0U, "late dir callback", "clear left faults");
    check(core.late_count == 1U, "late dir callback", "clear changed late");
    check(core.late_max == 15U, "late dir callback", "clear changed late max");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)send_expect("MOVE 20", "OK MOVE 20", "late callback");
    mock_hal_inject_kind_latency_next(MOCK_CB_STEP_RISE, 11U);
    check(run_events(), "late step rise", "move did not finish");
    check(core.state == T_IDLE, "late step rise", "not IDLE");
    check(core.faults == STEPPER_FAULT_LATE_CALLBACK,
          "late step rise", "wrong fault bits");
    check(core.late_count == 1U, "late step rise", "late count");
    check(core.late_max == 11U, "late step rise", "late max");
    check(core.position == 20, "late step rise", "wrong position");
    check(core.step_count == 20U, "late step rise", "wrong steps");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)send_expect("MOVE 20", "OK MOVE 20", "late callback");
    mock_hal_inject_kind_latency_next(MOCK_CB_STEP_FALL, 11U);
    check(run_events(), "late step fall", "move did not finish");
    check(core.state == T_IDLE, "late step fall", "not IDLE");
    check(core.faults == STEPPER_FAULT_LATE_CALLBACK,
          "late step fall", "wrong fault bits");
    check(core.late_count == 1U, "late step fall", "late count");
    check(core.late_max == 11U, "late step fall", "late max");
    check(core.position == 20, "late step fall", "wrong position");
    check(core.step_count == 20U, "late step fall", "wrong steps");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)send_expect("MOVE 20", "OK MOVE 20", "late callback");
    mock_hal_inject_kind_latency_next(MOCK_CB_STEP_RISE, 10U);
    check(run_events(), "late threshold equal", "move did not finish");
    check(core.faults == 0U, "late threshold equal", "flagged equal");
    check(core.late_count == 0U, "late threshold equal", "late count");
    check(core.late_max == 10U, "late threshold equal", "late max");

    reset_all();
    (void)set_ok("SPEED", 4000);
    (void)set_ok("ACCEL", 100000);
    (void)set_ok("PULSE", 2);
    (void)send_expect("MOVE 100", "OK MOVE 100", "late real violation");
    mock_hal_inject_kind_latency_next(MOCK_CB_STEP_RISE, 3000U);
    check(!run_events(), "late real violation", "move did not fault");
    check(core.state == T_FAULT, "late real violation", "state not FAULT");
    check((core.faults & (STEPPER_FAULT_LATE_CALLBACK |
                          STEPPER_FAULT_PULSE_TOO_SHORT)) ==
              (STEPPER_FAULT_LATE_CALLBACK | STEPPER_FAULT_PULSE_TOO_SHORT),
          "late real violation", "missing combined fault bits");
    check(core.late_count == 1U, "late real violation", "late count");
    check(core.late_max == 3000U, "late real violation", "late max");
    (void)send_expect("MOVE 1", "ERR FAULT", "late real violation");
    (void)send_expect("CLEARFAULT", "OK", "late real violation");
    check(core.state == T_IDLE, "late real violation", "clear did not idle");
    check(core.late_count == 1U, "late real violation",
          "clear changed late count");
    check(core.late_max == 3000U, "late real violation",
          "clear changed late max");
    (void)send_expect("RESET", "OK RESET", "late real violation");
    check(core.late_count == 0U, "late real violation", "reset left late");
    check(core.late_max == 0U, "late real violation", "reset left late max");
    (void)send_expect("GET PULSE", "OK PULSE 10", "late real violation");
}

static void test_limit_hit(void)
{
    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("LIMITEN", 1);
    mock_hal_set_limit(false);
    mock_hal_clear_edges();
    (void)send_expect("MOVE 10000", "OK MOVE 10000", "limit hit");
    mock_hal_advance_us(500000U);
    mock_hal_set_limit(true);
    check(!run_events(), "limit hit", "move did not fault");
    check(core.state == T_FAULT, "limit hit", "state not FAULT");
    check(core.faults == STEPPER_FAULT_LIMIT_HIT, "limit hit",
          "wrong faults");
    check(core.position > 0, "limit hit", "no steps before limit");
    check(core.position < 10000, "limit hit", "did not abandon target");
    check(core.step_count == (uint64_t)core.position, "limit hit",
          "position/step count mismatch");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("LIMITEN", 0);
    mock_hal_set_limit(true);
    mock_hal_clear_edges();
    (void)send_expect("MOVE 100", "OK MOVE 100", "limit disabled");
    check(run_events(), "limit disabled", "move did not finish");
    check(core.faults == 0U, "limit disabled", "fault with LIMITEN=0");
    check(core.position == 100, "limit disabled", "wrong position");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("LIMITEN", 1);
    mock_hal_set_limit(false);
    mock_hal_clear_edges();
    (void)send_expect("MOVE -10000", "OK MOVE -10000", "limit hit negative");
    mock_hal_advance_us(500000U);
    mock_hal_set_limit(true);
    check(!run_events(), "limit hit negative", "move did not fault");
    check(core.state == T_FAULT, "limit hit negative", "state not FAULT");
    check(core.faults == STEPPER_FAULT_LIMIT_HIT, "limit hit negative",
          "wrong faults");
    check(core.position < 0, "limit hit negative", "no negative steps");
    check(core.position > -10000, "limit hit negative",
          "did not abandon negative target");
    check(core.step_count == (uint64_t)(-core.position),
          "limit hit negative", "position/step count mismatch");
}

static void test_busy_commands(void)
{
    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)send_expect("MOVE 10000", "OK MOVE 10000", "busy commands");
    mock_hal_advance_us(500000U);
    (void)send_expect("SET SPEED 200", "ERR BUSY", "busy commands");
    (void)send_expect("GET SPEED", "OK SPEED 1000", "busy commands");
    (void)send_expect("RESET", "ERR BUSY", "busy commands");
    (void)send_expect("CLEARFAULT", "ERR BUSY", "busy commands");
    check(core.state != T_IDLE, "busy commands", "move stopped by rejected cmd");
    (void)send_expect("STOP", "OK STOPPING", "busy commands");
    check(run_events(), "busy commands", "stop did not finish");

    reset_all();
    (void)send_expect("STOP", "OK IDLE", "busy commands");
}

static void test_reset_microstep(void)
{
    reset_all();
    (void)set_ok("SPEED", 4000);
    (void)set_ok("ACCEL", 100000);
    (void)set_ok("PULSE", 1);
    (void)set_ok("DIRSETUP", 1);
    (void)set_ok("DIRHOLD", 1);
    (void)set_ok("DIRINV", 1);
    (void)set_ok("MICROSTEP", 4);
    (void)set_ok("DRYRUN", 0);
    (void)set_ok("HOMESPEED", 500);
    (void)set_ok("HOMEBACKOFF", 10);
    (void)set_ok("HOMELIMIT", 70000);
    (void)set_ok("HOMEDIR", 1);
    (void)set_ok("LIMITEN", 0);
    check(mock_hal_microstep() == 4U, "microstep", "not applied immediately");
    (void)send_expect("MOVE 10", "OK MOVE 10", "reset");
    check(run_events(), "reset", "setup move did not finish");
    check(core.position == 10, "reset", "setup position");
    (void)send_expect("MOVE 1000001", "ERR RANGE", "reset");
    check((core.faults & STEPPER_FAULT_MOVE_REJECTED) != 0U, "reset",
          "setup fault missing");
    (void)send_expect("RESET", "OK RESET", "reset");
    check(core.state == T_IDLE, "reset", "not idle");
    check(core.position == 0, "reset", "position not zero");
    check(core.step_count == 0U, "reset", "step count not zero");
    check(core.last_interval_us == 0U, "reset", "interval not zero");
    check(core.faults == 0U, "reset", "faults not cleared");
    check(mock_hal_microstep() == 16U, "reset", "microstep not default");
    (void)send_expect("GET SPEED", "OK SPEED 200", "reset");
    (void)send_expect("GET ACCEL", "OK ACCEL 400", "reset");
    (void)send_expect("GET PULSE", "OK PULSE 10", "reset");
    (void)send_expect("GET DIRSETUP", "OK DIRSETUP 2", "reset");
    (void)send_expect("GET DIRHOLD", "OK DIRHOLD 2", "reset");
    (void)send_expect("GET DIRINV", "OK DIRINV 0", "reset");
    (void)send_expect("GET MICROSTEP", "OK MICROSTEP 16", "reset");
    (void)send_expect("GET DRYRUN", "OK DRYRUN 0", "reset");
    (void)send_expect("GET HOMESPEED", "OK HOMESPEED 1000", "reset");
    (void)send_expect("GET HOMEBACKOFF", "OK HOMEBACKOFF 50", "reset");
    (void)send_expect("GET HOMELIMIT", "OK HOMELIMIT 70000", "reset");
    (void)send_expect("GET HOMEDIR", "OK HOMEDIR -1", "reset");
    (void)send_expect("GET LIMITEN", "OK LIMITEN 1", "reset");

    reset_all();
    (void)set_ok("MICROSTEP", 4);
    (void)send_expect("MOVE 5", "OK MOVE 5", "microstep");
    check(run_events(), "microstep", "move did not finish");
    check(core.position == 5, "microstep", "position rescaled");
    (void)set_ok("MICROSTEP", 8);
    check(core.position == 5, "microstep", "position rescaled on change");
    check(mock_hal_microstep() == 8U, "microstep", "not applied");
}

static void test_dir_invert(void)
{
    reset_all();
    (void)set_ok("DIRINV", 1);
    mock_hal_clear_edges();
    (void)send_expect("MOVE 5", "OK MOVE 5", "dir invert");
    check(run_events(), "dir invert", "positive move did not finish");
    check(mock_hal_dir_edges() == 0U, "dir invert",
          "positive move wrote inverted DIR");
    check(core.position == 5, "dir invert", "positive position");

    reset_all();
    (void)set_ok("DIRINV", 1);
    mock_hal_clear_edges();
    (void)send_expect("MOVE -5", "OK MOVE -5", "dir invert");
    check(run_events(), "dir invert", "negative move did not finish");
    check(mock_hal_dir_edges() == 1U, "dir invert",
          "negative move did not set DIR");
    check(mock_hal_dir_level() == 1U, "dir invert", "wrong inverted DIR level");
    check(core.position == -5, "dir invert", "negative position");
}

static void test_homing_failure_runs(void)
{
    int i;
    int failures_before = failures;

    for (i = 0; i < 100; ++i) {
        uint32_t limit = ((i % 2) == 0) ? 100000U : 70000U;
        uint64_t events = 0U;

        mock_hal_reset();
        stepper_core_init(&core);
        mock_hal_set_record(false);
        (void)set_ok("HOMESPEED", 1000);
        (void)set_ok("PULSE", 1);
        (void)set_ok("HOMELIMIT", (long long)limit);
        mock_hal_set_limit(false);
        (void)send_expect("HOME", "OK HOMING", "homing runs");
        while ((core.state != T_IDLE) && (core.state != T_FAULT) &&
               mock_hal_has_pending() && (events < 1000000ULL)) {
            mock_hal_advance_next();
            events++;
        }
        check(core.state == T_FAULT, "homing runs", "did not fault");
        check(core.faults == STEPPER_FAULT_HOMING_FAILED, "homing runs",
              "wrong fault");
        check(core.position == -(int32_t)limit, "homing runs",
              "position not retained");
        check(core.step_count == (uint64_t)limit, "homing runs",
              "step count not bounded");
    }
    check(failures == failures_before, "homing runs", "one or more runs failed");
}

static void test_homing_extra(void)
{
    reset_all();
    (void)set_ok("HOMESPEED", 1000);
    (void)set_ok("PULSE", 1);
    (void)set_ok("HOMEBACKOFF", 5);
    (void)set_ok("HOMELIMIT", 70000);
    (void)set_ok("HOMEDIR", -1);
    mock_hal_set_limit(true);
    (void)send_expect("HOME", "OK HOMING", "homing release fail");
    check(!run_events(), "homing release fail", "did not fault");
    check(core.state == T_FAULT, "homing release fail", "not FAULT");
    check(core.faults == STEPPER_FAULT_HOMING_FAILED,
          "homing release fail", "wrong fault");
    check(core.position == 5, "homing release fail", "wrong release position");
    check(core.step_count == 5U, "homing release fail", "wrong release steps");

    reset_all();
    (void)set_ok("HOMESPEED", 1000);
    (void)set_ok("PULSE", 1);
    (void)set_ok("HOMEBACKOFF", 5);
    (void)set_ok("HOMELIMIT", 1000000);
    (void)set_ok("HOMEDIR", 1);
    mock_hal_set_limit(false);
    (void)send_expect("HOME", "OK HOMING", "homing positive max");
    check(!run_events(), "homing positive max", "did not fault");
    check(core.state == T_FAULT, "homing positive max", "not FAULT");
    check(core.faults == STEPPER_FAULT_HOMING_FAILED,
          "homing positive max", "wrong fault");
    check(core.position == 1000000, "homing positive max",
          "wrong positive position");
    check(core.step_count == 1000000U, "homing positive max",
          "wrong positive step count");

    reset_all();
    (void)set_ok("SPEED", 4000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 1);
    (void)set_ok("HOMESPEED", 1000);
    (void)set_ok("HOMEBACKOFF", 20);
    (void)set_ok("HOMELIMIT", 70000);
    (void)set_ok("HOMEDIR", 1);
    mock_hal_set_limit(true);
    mock_hal_clear_edges();
    (void)send_expect("HOME", "OK HOMING", "homing positive success");
    {
        uint64_t guard = 0U;
        bool released = false;
        bool triggered = false;
        bool released_backoff = false;

        while ((core.state == 1U || core.state == 2U || core.state == 3U ||
                core.state == 4U) && mock_hal_has_pending() &&
               (guard < 2000000ULL)) {
            uint64_t r;
            mock_hal_advance_next();
            guard++;
            r = mock_hal_step_rise_count();
            if (!released && r >= 5U) {
                mock_hal_set_limit(false);
                released = true;
            }
            if (released && !triggered && r >= 40U) {
                mock_hal_set_limit(true);
                triggered = true;
            }
            if (triggered && !released_backoff && r >= 45U) {
                mock_hal_set_limit(false);
                released_backoff = true;
            }
        }
        check(guard < 2000000U, "homing positive success", "event guard");
    }
    check(core.state == T_IDLE, "homing positive success", "not idle");
    check(core.faults == 0U, "homing positive success", "fault set");
    check(core.position == 0, "homing positive success", "position not zero");
    check(core.step_count == mock_hal_step_rise_count(),
          "homing positive success", "step count mismatch");
    check(core.step_count == 61U, "homing positive success",
          "unexpected homing total steps");
}

static void test_dryrun_extra(void)
{
    reset_all();
    (void)set_ok("SPEED", 4000);
    (void)set_ok("ACCEL", 100000);
    (void)set_ok("PULSE", 1);
    (void)set_ok("DIRINV", 1);
    (void)set_ok("DRYRUN", 1);
    check(stepper_core_force_valid(&core) == STEPPER_RESULT_OK_FORCEVALID,
          "dryrun", "revalidation failed");
    mock_hal_clear_edges();
    (void)send_expect("MOVE 100", "OK MOVE 100", "dryrun");
    check(run_events(), "dryrun", "move did not finish");
    check(core.position == 100, "dryrun", "position");
    check(core.step_count == 100U, "dryrun", "steps");
    check(core.last_interval_us != 0U, "dryrun", "interval telemetry");
    check(mock_hal_edge_count() == 0U, "dryrun", "pin edges emitted");

    reset_all();
    (void)set_ok("PULSE", 1);
    (void)set_ok("DRYRUN", 1);
    (void)set_ok("HOMESPEED", 1000);
    (void)set_ok("HOMEBACKOFF", 10);
    (void)set_ok("HOMELIMIT", 70000);
    mock_hal_set_limit(false);
    mock_hal_clear_edges();
    (void)send_expect("HOME", "OK HOMING", "dryrun homing fail");
    check(!run_events(), "dryrun homing fail", "did not fault");
    check(core.state == T_FAULT, "dryrun homing fail", "not FAULT");
    check(core.faults == STEPPER_FAULT_HOMING_FAILED,
          "dryrun homing fail", "wrong fault");
    check(core.position == -70000, "dryrun homing fail", "position");
    check(core.step_count == 70000U, "dryrun homing fail", "steps");
    check(mock_hal_edge_count() == 0U, "dryrun homing fail", "pin edges");

    reset_all();
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 1);
    (void)set_ok("DRYRUN", 1);
    (void)set_ok("HOMESPEED", 1000);
    (void)set_ok("HOMEBACKOFF", 20);
    (void)set_ok("HOMELIMIT", 70000);
    (void)set_ok("HOMEDIR", 1);
    mock_hal_set_limit(true);
    mock_hal_clear_edges();
    (void)send_expect("HOME", "OK HOMING", "dryrun homing success");
    {
        uint64_t guard = 0U;
        bool released = false;
        bool triggered = false;
        bool released_backoff = false;

        while ((core.state == 1U || core.state == 2U || core.state == 3U ||
                core.state == 4U) && mock_hal_has_pending() &&
               (guard < 2000000ULL)) {
            uint64_t r;
            mock_hal_advance_next();
            guard++;
            r = core.step_count;
            if (!released && r >= 5U) {
                mock_hal_set_limit(false);
                released = true;
            }
            if (released && !triggered && r >= 40U) {
                mock_hal_set_limit(true);
                triggered = true;
            }
            if (triggered && !released_backoff && r >= 45U) {
                mock_hal_set_limit(false);
                released_backoff = true;
            }
        }
    }
    check(core.state == T_IDLE, "dryrun homing success", "not idle");
    check(core.faults == 0U, "dryrun homing success", "fault");
    check(core.position == 0, "dryrun homing success", "position");
    check(core.step_count == 61U, "dryrun homing success", "steps");
    check(mock_hal_edge_count() == 0U, "dryrun homing success", "pin edges");

    reset_all();
    (void)set_ok("SPEED", 4000);
    (void)set_ok("ACCEL", 100000);
    (void)set_ok("PULSE", 1);
    (void)set_ok("DIRINV", 1);
    (void)set_ok("DRYRUN", 1);
    check(stepper_core_force_valid(&core) == STEPPER_RESULT_OK_FORCEVALID,
          "dryrun stop", "revalidation failed");
    mock_hal_clear_edges();
    (void)send_expect("MOVE 100", "OK MOVE 100", "dryrun stop");
    while ((core.state != T_IDLE) && mock_hal_has_pending() &&
           (core.step_count < 20U)) {
        mock_hal_advance_next();
    }
    (void)send_expect("STOP", "OK STOPPING", "dryrun stop");
    check(run_events(), "dryrun stop", "did not idle");
    check(core.position > 0, "dryrun stop", "no steps emitted");
    check(core.position < 100, "dryrun stop", "target not abandoned");
    check(core.step_count == (uint64_t)core.position, "dryrun stop",
          "position/step count mismatch");
    check(mock_hal_edge_count() == 0U, "dryrun stop", "pin edges");
}

static void test_broken_wire_homing_fails_safe(void)
{
    reset_all();
    (void)set_ok("HOMESPEED", 1000);
    (void)set_ok("HOMEBACKOFF", 5);
    (void)set_ok("HOMELIMIT", 70000);
    (void)set_ok("HOMEDIR", -1);
    (void)set_ok("LIMITPOL", 1);
    mock_hal_set_limit_raw(0U, true);
    mock_hal_set_limit_raw(1U, true);
    mock_hal_clear_edges();
    (void)send_expect("HOME", "OK HOMING", "broken wire homing");
    check(!run_events(), "broken wire homing", "did not fault");
    check(core.state == T_FAULT, "broken wire homing", "not FAULT");
    check(core.faults == STEPPER_FAULT_HOMING_FAILED,
          "broken wire homing", "wrong fault");
    check(core.step_count == 5U, "broken wire homing",
          "unsafe release or approach travel");
    check(core.position == 5, "broken wire homing", "wrong release position");
    check(mock_hal_edge_count() > 0U, "broken wire homing",
          "no release motion observed");
}

int main(void)
{
    test_late_callback();
    test_limit_hit();
    test_busy_commands();
    test_reset_microstep();
    test_dir_invert();
    test_homing_failure_runs();
    test_homing_extra();
    test_dryrun_extra();
    test_broken_wire_homing_fails_safe();
    printf("compliance checks=%d failures=%d\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
