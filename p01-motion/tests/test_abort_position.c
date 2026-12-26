#include "mock_hal.h"
#include "stepper_core.h"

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
        printf("FAIL [abort_position] %s\n", detail);
    }
}

static void command(const char *line, const char *expected)
{
    char reply[256];

    stepper_core_command(&core, line, reply, sizeof(reply));
    checks++;
    if (strcmp(reply, expected) != 0) {
        failures++;
        printf("FAIL [abort_position] cmd='%s' got='%s' expected='%s'\n",
               line, reply, expected);
    }
}

static void reset_all(void)
{
    mock_hal_reset();
    stepper_core_init(&core);
    mock_hal_clear_edges();
}

static void run_until_idle(void)
{
    uint64_t guard = 0U;

    while ((core.state == 1U || core.state == 2U || core.state == 3U ||
            core.state == 4U) && mock_hal_has_pending() &&
           guard < 1000000ULL) {
        mock_hal_advance_next();
        guard++;
    }
}

static size_t count_step_rises(void)
{
    const mock_edge_t *edges = mock_hal_edges();
    size_t count = 0U;
    size_t i;
    size_t n = mock_hal_edge_count();

    for (i = 0U; i < n; ++i) {
        if ((edges[i].pin == 0U) && (edges[i].level == 1U)) {
            count++;
        }
    }
    return count;
}

int main(void)
{
    char reply[256];
    int32_t saved_position;
    uint64_t saved_steps;
    uint64_t guard = 0U;
    int limit_triggered = 0;

    reset_all();
    command("SET SPEED 500", "OK SPEED 500");
    command("SET ACCEL 10000", "OK ACCEL 10000");
    command("SET PULSE 2", "OK PULSE 2");
    command("SET HOMESPEED 1000", "OK HOMESPEED 1000");
    command("SET HOMEBACKOFF 20", "OK HOMEBACKOFF 20");
    command("SET HOMEDIR 1", "OK HOMEDIR 1");
    command("SET HOMELIMIT 80000", "OK HOMELIMIT 80000");
    command("MOVE 100", "OK MOVE 100");
    while (!core.step_high && mock_hal_has_pending() && (guard < 1000ULL)) {
        mock_hal_advance_next();
        guard++;
    }
    check(core.step_high, "move reached a high STEP pulse");
    check(mock_hal_step_level() == 1U, "STEP pin is high before abort");
    saved_position = core.position;
    saved_steps = core.step_count;

    stepper_core_abort(&core);
    check(core.state == 0U, "abort leaves core idle");
    check(!core.position_valid, "abort invalidates position");
    check(core.faults == 0U, "abort clears faults");
    check(!mock_hal_has_pending(), "abort cancels pending callback");
    check(mock_hal_step_level() == 0U, "abort drives STEP low");
    check(core.position == saved_position, "abort retains position value");
    check(core.step_count == saved_steps, "abort retains step count");
    check(core.speed == 500U, "abort retains SPEED");
    check(core.accel == 10000U, "abort retains ACCEL");
    check(core.pulse == 2U, "abort retains PULSE");
    check(core.home_speed == 1000U, "abort retains HOMESPEED");
    check(core.home_backoff == 20U, "abort retains HOMEBACKOFF");
    check(core.home_dir == 1, "abort retains HOMEDIR");
    check(core.home_limit == 80000U, "abort retains HOMELIMIT");

    stepper_core_command(&core, "STATUS", reply, sizeof(reply));
    check(strstr(reply, "state=IDLE") != NULL, "STATUS reports idle");
    check(strstr(reply, "pos=INVALID") != NULL,
          "STATUS marks position INVALID");
    check(strstr(reply, "faults=0x00") != NULL, "STATUS reports cleared faults");

    check(!stepper_core_motion_preflight(&core, "MOVE 1"),
          "invalid position fails MOVE preflight");
    check(stepper_core_motion_preflight(&core, "HOME"),
          "invalid position allows HOME preflight");
    command("MOVE 1", "ERR POSITION");
    check((core.faults & STEPPER_FAULT_MOVE_REJECTED) != 0U,
          "ERR POSITION sets MOVE_REJECTED");
    check(core.state == 0U, "rejected move leaves core idle");
    check(stepper_core_driver_should_disable(core.state, core.faults),
          "rejected move leaves driver disabled");
    command("MOVE 0", "ERR POSITION");
    check(core.position_valid == false, "zero move still refused while invalid");

    command("HOME", "OK HOMING");
    while ((core.state == 4U) && mock_hal_has_pending() &&
           (guard < 2000000ULL)) {
        size_t rises;

        mock_hal_advance_next();
        guard++;
        rises = count_step_rises();
        if ((limit_triggered == 0) && (rises >= 10U)) {
            mock_hal_set_limit(true);
            limit_triggered = 1;
        }
        if ((limit_triggered != 0) && (rises >= 15U)) {
            mock_hal_set_limit(false);
        }
    }
    check(guard < 2000000ULL, "homing guard not exceeded");
    check(core.state == 0U, "HOME completes after invalid position");
    check(core.position_valid, "successful HOME validates position");
    check(core.position == 0, "successful HOME zeroes position");
    check((core.faults & 0x0EU) == 0U, "successful HOME has no blocking fault");
    check(stepper_core_motion_preflight(&core, "MOVE 1"),
          "MOVE preflight succeeds after HOME");
    command("MOVE 1", "OK MOVE 1");
    run_until_idle();
    check(core.state == 0U, "post-HOME move completes");
    check(core.position == 1, "post-HOME move position");

    reset_all();
    command("SET SPEED 777", "OK SPEED 777");
    command("SET HOMELIMIT 90000", "OK HOMELIMIT 90000");
    core.faults = STEPPER_FAULT_LIMIT_HIT;
    core.state = 5U;
    stepper_core_abort(&core);
    check(core.state == 0U, "abort from fault state leaves idle");
    check(core.faults == 0U, "abort from fault state clears faults");
    check(!core.position_valid, "idle abort invalidates position");
    check(core.speed == 777U, "idle abort retains SPEED");
    check(core.home_limit == 90000U, "idle abort retains HOMELIMIT");
    command("MOVE 1", "ERR POSITION");
    check(!stepper_core_motion_preflight(&core, "MOVE 1"),
          "MOVE stays refused after idle abort");
    command("RESET", "OK RESET");
    check(core.speed == 200U, "RESET restores default SPEED");
    check(core.home_limit == 70000U, "RESET restores default HOMELIMIT");
    check(!core.position_valid, "RESET preserves invalid position");
    stepper_core_command(&core, "STATUS", reply, sizeof(reply));
    check(strstr(reply, "pos=INVALID") != NULL,
          "RESET STATUS still marks position INVALID");
    command("MOVE 1", "ERR POSITION");
    check(stepper_core_motion_preflight(&core, "HOME"),
          "HOME remains available after RESET");

    printf("abort_position checks=%d failures=%d\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
