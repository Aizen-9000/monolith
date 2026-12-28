#include "mock_hal.h"
#include "stepper_core.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static stepper_core_t core;
static int checks;
static int failures;

static void check(int condition, const char *detail)
{
    checks++;
    if (!condition) {
        failures++;
        printf("FAIL [position_validity] %s\n", detail);
    }
}

static void command(const char *line, const char *expected)
{
    char reply[256];

    stepper_core_command(&core, line, reply, sizeof(reply));
    checks++;
    if (strcmp(reply, expected) != 0) {
        failures++;
        printf("FAIL [position_validity] cmd='%s' got='%s' expected='%s'\n",
               line, reply, expected);
    }
}

static void reset_all(void)
{
    mock_hal_reset();
    stepper_core_init(&core);
    mock_hal_clear_edges();
}

static bool is_motion(void)
{
    return (core.state == 1U) || (core.state == 2U) || (core.state == 3U) ||
           (core.state == 4U);
}

static void run_until_idle(void)
{
    uint64_t guard = 0U;

    while (is_motion() && mock_hal_has_pending() && (guard < 2000000ULL)) {
        mock_hal_advance_next();
        guard++;
    }
    check(guard < 2000000ULL, "event guard exceeded");
    check(!is_motion(), "motion did not return to IDLE");
}

static void advance_home_success(void)
{
    uint64_t guard = 0U;
    uint64_t start_steps = core.step_count;
    bool released = false;
    bool triggered = false;
    bool released_backoff = false;

    while (is_motion() && mock_hal_has_pending() && (guard < 2000000ULL)) {
        uint64_t progressed;

        mock_hal_advance_next();
        guard++;
        progressed = core.step_count - start_steps;
        if (!released && (progressed >= 5U)) {
            mock_hal_set_limit(false);
            released = true;
        }
        if (released && !triggered && (progressed >= 40U)) {
            mock_hal_set_limit(true);
            triggered = true;
        }
        if (triggered && !released_backoff && (progressed >= 45U)) {
            mock_hal_set_limit(false);
            released_backoff = true;
        }
    }
    check(guard < 2000000ULL, "successful homing guard exceeded");
}

static void make_valid_position(void)
{
    reset_all();
    check(core.position_valid, "fresh core starts valid for test setup");
    command("SET SPEED 1000", "OK SPEED 1000");
    command("SET ACCEL 10000", "OK ACCEL 10000");
    command("SET PULSE 1", "OK PULSE 1");
    command("MOVE 2", "OK MOVE 2");
    run_until_idle();
    check(core.position_valid, "move keeps valid position");
    check(core.position == 2, "setup move position");
}

static void test_home_failure_invalidates(void)
{
    make_valid_position();
    command("SET HOMESPEED 1000", "OK HOMESPEED 1000");
    command("SET HOMEBACKOFF 20", "OK HOMEBACKOFF 20");
    command("SET HOMELIMIT 70000", "OK HOMELIMIT 70000");
    command("SET HOMEDIR 1", "OK HOMEDIR 1");
    mock_hal_set_limit(false);

    command("HOME", "OK HOMING");
    check(!core.position_valid, "HOME start invalidates valid position");
    run_until_idle();
    check(core.state == 5U, "failed HOME enters FAULT");
    check((core.faults & STEPPER_FAULT_HOMING_FAILED) != 0U,
          "failed HOME sets HOMING_FAILED");
    check(!core.position_valid, "failed HOME leaves position invalid");

    command("MOVE 1", "ERR POSITION");
    check(!core.position_valid, "rejected MOVE keeps invalid position");
    command("CLEARFAULT", "OK");
    check(core.state == 0U, "CLEARFAULT returns to IDLE");
    check(core.faults == 0U, "CLEARFAULT clears faults");
    check(!core.position_valid, "CLEARFAULT preserves invalid position");
    command("MOVE 1", "ERR POSITION");
    check(!core.position_valid, "MOVE rejected after failed HOME");
    check(!is_motion(), "rejected MOVE does not start motion");
}

static void test_stop_during_home_invalidates(void)
{
    uint64_t guard = 0U;

    make_valid_position();
    command("SET HOMESPEED 1000", "OK HOMESPEED 1000");
    command("SET HOMEBACKOFF 20", "OK HOMEBACKOFF 20");
    command("SET HOMELIMIT 70000", "OK HOMELIMIT 70000");
    command("SET HOMEDIR 1", "OK HOMEDIR 1");
    mock_hal_set_limit(false);
    command("HOME", "OK HOMING");
    check(!core.position_valid, "HOME start invalidates before STOP");

    while (is_motion() && (core.step_count < 7U) &&
           mock_hal_has_pending() && (guard < 100000ULL)) {
        mock_hal_advance_next();
        guard++;
    }
    check(guard < 100000ULL, "STOP during HOME setup guard exceeded");
    check(core.step_count >= 7U, "homing progressed before STOP");
    command("STOP", "OK STOPPING");
    run_until_idle();
    check(core.state == 0U, "STOP during HOME returns to IDLE");
    check((core.faults & (STEPPER_FAULT_LIMIT_HIT |
                          STEPPER_FAULT_PULSE_TOO_SHORT |
                          STEPPER_FAULT_HOMING_FAILED)) == 0U,
          "STOP during HOME sets no blocking fault");
    check(!core.position_valid, "STOP during HOME leaves position invalid");
    command("MOVE 1", "ERR POSITION");
    check(!core.position_valid, "MOVE rejected after STOP during HOME");
}

static void test_successful_home_validates(void)
{
    reset_all();
    command("SET ACCEL 10000", "OK ACCEL 10000");
    command("SET PULSE 1", "OK PULSE 1");
    command("SET HOMESPEED 1000", "OK HOMESPEED 1000");
    command("SET HOMEBACKOFF 20", "OK HOMEBACKOFF 20");
    command("SET HOMELIMIT 70000", "OK HOMELIMIT 70000");
    command("SET HOMEDIR 1", "OK HOMEDIR 1");
    mock_hal_set_limit(true);

    command("HOME", "OK HOMING");
    check(!core.position_valid, "HOME start invalidates even when already valid");
    advance_home_success();
    check(core.state == 0U, "successful HOME returns to IDLE");
    check(core.faults == 0U, "successful HOME has no faults");
    check(core.position_valid, "successful HOME validates position");
    check(core.position == 0, "successful HOME zeroes position");
    command("MOVE 1", "OK MOVE 1");
    run_until_idle();
    check(core.position_valid, "MOVE after successful HOME keeps valid");
    check(core.position == 1, "MOVE after successful HOME completes");
}

static void test_dryrun_toggle_invalidates(void)
{
    reset_all();
    check(core.position_valid, "fresh core starts valid for toggle test");
    command("SET DRYRUN 1", "OK DRYRUN 1");
    check(!core.position_valid, "DRYRUN 0->1 invalidates position");
    command("MOVE 1", "ERR POSITION");
    check(!core.position_valid, "MOVE rejected after DRYRUN 0->1");

    check(stepper_core_force_valid(&core) == STEPPER_RESULT_OK_FORCEVALID,
          "force_valid prepares DRYRUN 1->0 test");
    check(core.position_valid, "force_valid marks position valid");
    check(core.position == 0, "force_valid zeroes position");
    command("SET DRYRUN 0", "OK DRYRUN 0");
    check(!core.position_valid, "DRYRUN 1->0 invalidates position");
    command("MOVE 1", "ERR POSITION");
    check(!core.position_valid, "MOVE rejected after DRYRUN 1->0");
}

int main(void)
{
    test_home_failure_invalidates();
    test_stop_during_home_invalidates();
    test_successful_home_validates();
    test_dryrun_toggle_invalidates();

    printf("position_validity checks=%d failures=%d\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
