#include "mock_hal.h"
#include "stepper_core.h"

#include <stddef.h>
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
        printf("FAIL [force_valid] %s\n", detail);
    }
}

static void command(const char *line, const char *expected)
{
    char reply[256];

    stepper_core_command(&core, line, reply, sizeof(reply));
    checks++;
    if (strcmp(reply, expected) != 0) {
        failures++;
        printf("FAIL [force_valid] cmd='%s' got='%s' expected='%s'\n",
               line, reply, expected);
    }
}

static void reset_all(void)
{
    mock_hal_reset();
    stepper_core_init(&core);
    mock_hal_clear_edges();
}

static void set_params(void)
{
    core.speed = 500U;
    core.accel = 10000U;
    core.pulse = 2U;
    core.dir_setup = 20U;
    core.dir_hold = 30U;
    core.dir_inv = 1U;
    core.microstep = 4U;
    core.dry_run = 1U;
    core.home_speed = 1000U;
    core.home_backoff = 20U;
    core.home_limit = 80000U;
    core.home_dir = 1;
    core.limit_en = 0U;
    core.late_thresh = 25U;
    core.limit_pol = 1U;
}

static void check_params_unchanged(const stepper_core_t *before,
                                   const char *context)
{
    checks++;
    if (memcmp(before, &core, offsetof(stepper_core_t, position)) != 0) {
        failures++;
        printf("FAIL [force_valid] %s changed parameters\n", context);
    }
}

int main(void)
{
    static const uint8_t blocking_faults[] = {
        STEPPER_FAULT_LIMIT_HIT,
        STEPPER_FAULT_PULSE_TOO_SHORT,
        STEPPER_FAULT_HOMING_FAILED
    };
    stepper_core_t before;
    stepper_core_result_code_t result;
    char reply[256];
    uint64_t guard;
    size_t i;

    reset_all();
    set_params();
    core.position = 12345;
    core.position_valid = false;
    core.step_count = 6789U;
    core.faults = STEPPER_FAULT_MOVE_REJECTED;
    core.state = 0U;
    before = core;

    result = stepper_core_force_valid(&core);
    check(result == STEPPER_RESULT_OK_FORCEVALID,
          "idle with no blocking fault accepted");
    check(core.position == 0, "accepted call resets position to 0");
    check(core.position_valid, "accepted call marks position valid");
    check(core.faults == before.faults,
          "accepted call leaves faults unchanged");
    check(core.step_count == before.step_count,
          "accepted call leaves step count unchanged");
    check(core.state == 0U, "accepted call leaves core idle");
    check_params_unchanged(&before, "accepted call");
    stepper_core_command(&core, "STATUS", reply, sizeof(reply));
    check(strstr(reply, "pos=0 ") != NULL,
          "STATUS reports pos=0 after acceptance");
    check(strstr(reply, "pos=INVALID") == NULL,
          "STATUS does not report INVALID after acceptance");
    check(strstr(reply, "faults=0x01") != NULL,
          "STATUS preserves informational fault after acceptance");
    check(stepper_core_motion_preflight(&core, "MOVE 1"),
          "MOVE preflight passes after acceptance");

    reset_all();
    command("MOVE 100", "OK MOVE 100");
    guard = 0U;
    while ((core.position == 0) && mock_hal_has_pending() &&
           (guard < 100000ULL)) {
        mock_hal_advance_next();
        guard++;
    }
    check(guard < 100000ULL, "moving setup guard not exceeded");
    check(core.state != 0U, "core is moving for busy test");
    check(core.position != 0, "moving position is nonzero before busy test");
    before = core;

    result = stepper_core_force_valid(&core);
    check(result == STEPPER_RESULT_ERR_BUSY, "moving motion refused");
    check(core.position == before.position,
          "moving refusal leaves position unchanged");
    check(core.position_valid == before.position_valid,
          "moving refusal leaves position validity unchanged");
    check(core.faults == before.faults,
          "moving refusal leaves faults unchanged");
    check(core.state == before.state, "moving refusal leaves state unchanged");
    check_params_unchanged(&before, "moving refusal");
    stepper_core_abort(&core);

    for (i = 0U; i < (sizeof(blocking_faults) / sizeof(blocking_faults[0]));
         ++i) {
        reset_all();
        set_params();
        core.position = 4321;
        core.position_valid = false;
        core.state = 5U;
        core.faults = blocking_faults[i];
        before = core;

        result = stepper_core_force_valid(&core);
        check(result == STEPPER_RESULT_ERR_FAULT, "blocking fault refused");
        check(core.position == before.position,
              "blocking fault refusal leaves position unchanged");
        check(core.position_valid == before.position_valid,
              "blocking fault refusal leaves validity unchanged");
        check(core.faults == before.faults,
              "blocking fault refusal leaves faults unchanged");
        check(core.state == before.state,
              "blocking fault refusal leaves state unchanged");
        check_params_unchanged(&before, "blocking fault refusal");
    }

    printf("force_valid checks=%d failures=%d\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
