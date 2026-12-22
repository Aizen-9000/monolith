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
        printf("FAIL [extremes] %s\n", detail);
    }
}

static void set_param(const char *name, uint32_t value)
{
    char line[64];
    char reply[128];

    (void)snprintf(line, sizeof(line), "SET %s %lu", name,
                   (unsigned long)value);
    stepper_core_command(&core, line, reply, sizeof(reply));
    checks++;
    if (strncmp(reply, "OK ", 3U) != 0) {
        failures++;
        printf("FAIL [extremes] %s -> %s\n", line, reply);
    }
}

static int run_long_move(uint32_t dist)
{
    char line[64];
    char reply[128];
    uint64_t guard = 0U;

    (void)snprintf(line, sizeof(line), "MOVE %lu", (unsigned long)dist);
    stepper_core_command(&core, line, reply, sizeof(reply));
    checks++;
    if (strncmp(reply, "OK MOVE ", 8U) != 0) {
        failures++;
        printf("FAIL [extremes] %s -> %s\n", line, reply);
        return 0;
    }
    while ((core.state != 0U) && mock_hal_has_pending() &&
           (guard < 10000000ULL)) {
        mock_hal_advance_next();
        guard++;
    }
    return (core.state == 0U) && (guard < 10000000ULL);
}

static void reset_for_long_move(uint32_t speed, uint32_t accel)
{
    mock_hal_reset();
    stepper_core_init(&core);
    mock_hal_set_record(false);
    set_param("SPEED", speed);
    set_param("ACCEL", accel);
    set_param("PULSE", 1U);
    set_param("DIRINV", 1U);
}

int main(void)
{
    reset_for_long_move(1U, 1U);
    check(run_long_move(100000U), "wrap move did not finish");
    check(core.position == 100000, "wrap position");
    check(core.step_count == 100000U, "wrap step count");
    check(core.faults == 0U, "wrap faults");
    check(mock_hal_last_step_rise_us64() == 100000500000ULL,
          "wrap last rise time");
    check(core.last_interval_us == 1000000U, "wrap last interval");

    reset_for_long_move(4000U, 1U);
    check(run_long_move(1000000U), "long triangle did not finish");
    check(core.position == 1000000, "long triangle position");
    check(core.step_count == 1000000U, "long triangle step count");
    check(core.faults == 0U, "long triangle faults");
    check(mock_hal_last_step_rise_us64() == 2000000000ULL,
          "long triangle last rise time");
    check(core.last_interval_us == 1414214U, "long triangle last interval");

    reset_for_long_move(4000U, 1U);
    check(run_long_move(1U), "one-step triangle did not finish");
    check(core.position == 1, "one-step triangle position");
    check(core.step_count == 1U, "one-step triangle step count");
    check(mock_hal_last_step_rise_us64() == 2000000ULL,
          "one-step triangle first rise");

    printf("extremes checks=%d failures=%d\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
