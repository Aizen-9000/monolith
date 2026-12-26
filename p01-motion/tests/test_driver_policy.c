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
        printf("FAIL [driver_policy] %s\n", detail);
    }
}

static void expect_preflight(const char *line, int expected, const char *detail)
{
    int actual = stepper_core_motion_preflight(&core, line) ? 1 : 0;

    check(actual == expected, detail);
}

static void command(const char *line, const char *expected)
{
    char reply[256];

    stepper_core_command(&core, line, reply, sizeof(reply));
    checks++;
    if (strcmp(reply, expected) != 0) {
        failures++;
        printf("FAIL [driver_policy] cmd='%s' got='%s' expected='%s'\n",
               line, reply, expected);
    }
}

static void reset_all(void)
{
    mock_hal_reset();
    stepper_core_init(&core);
    mock_hal_clear_edges();
}

int main(void)
{
    char long_line[80];
    stepper_core_t before;

    check(stepper_core_driver_should_disable(0U, 0U),
          "idle with no faults disables driver");
    check(stepper_core_driver_should_disable(0U, STEPPER_FAULT_MOVE_REJECTED),
          "idle with move-rejected fault disables driver");
    check(!stepper_core_driver_should_disable(1U, 0U),
          "accelerating with no faults keeps driver");
    check(!stepper_core_driver_should_disable(2U, 0U),
          "cruising with no faults keeps driver");
    check(!stepper_core_driver_should_disable(3U, 0U),
          "decelerating with no faults keeps driver");
    check(!stepper_core_driver_should_disable(4U, 0U),
          "homing with no faults keeps driver");
    check(!stepper_core_driver_should_disable(1U,
                                              STEPPER_FAULT_MOVE_REJECTED),
          "move-rejected never disables moving driver");
    check(!stepper_core_driver_should_disable(1U,
                                              STEPPER_FAULT_LATE_CALLBACK),
          "late callback never disables moving driver");
    check(!stepper_core_driver_should_disable(
              1U, STEPPER_FAULT_MOVE_REJECTED | STEPPER_FAULT_LATE_CALLBACK),
          "informational faults never disable moving driver");
    check(stepper_core_driver_should_disable(1U, STEPPER_FAULT_LIMIT_HIT),
          "limit hit disables moving driver");
    check(stepper_core_driver_should_disable(1U,
                                              STEPPER_FAULT_PULSE_TOO_SHORT),
          "pulse too short disables moving driver");
    check(stepper_core_driver_should_disable(1U,
                                              STEPPER_FAULT_HOMING_FAILED),
          "homing failed disables moving driver");
    check(stepper_core_driver_should_disable(1U, 0x0EU),
          "blocking fault mask 0x0E disables moving driver");

    reset_all();
    expect_preflight("MOVE 5", 1, "valid move preflight");
    expect_preflight("  move\t-2\r\n", 1, "case and whitespace move preflight");
    expect_preflight("HOME", 1, "valid home preflight");
    expect_preflight("  home  ", 1, "spaced home preflight");
    expect_preflight("MOVE 0", 0, "zero move needs no driver");
    expect_preflight("MOVE", 0, "missing move argument preflight");
    expect_preflight("MOVE 1 2", 0, "extra move argument preflight");
    expect_preflight("MOVE abc", 0, "non-numeric move preflight");
    expect_preflight("MOVE 1000001", 0, "out-of-range move preflight");
    expect_preflight("MOVE -1000001", 0, "negative out-of-range move preflight");
    expect_preflight("HOME 1", 0, "extra home argument preflight");
    expect_preflight("HOME x", 0, "bad home token preflight");
    expect_preflight("STOP", 0, "non-motion preflight");
    expect_preflight("", 0, "empty preflight");
    (void)snprintf(long_line, sizeof(long_line), "MOVE %060d", 1);
    expect_preflight(long_line, 0, "overlong move preflight");

    reset_all();
    core.position = INT32_MAX;
    expect_preflight("MOVE 1", 0, "position overflow preflight");
    reset_all();

    before = core;
    (void)stepper_core_motion_preflight(&core, "MOVE 7");
    check(memcmp(&before, &core, sizeof(core)) == 0,
          "preflight has no side effects");

    reset_all();
    expect_preflight("MOVE abc", 0, "malformed move refused before enable");
    command("MOVE abc", "ERR RANGE");
    check(core.state == 0U, "malformed move leaves core idle");
    check((core.faults & STEPPER_FAULT_MOVE_REJECTED) != 0U,
          "malformed move records move-rejected");
    check(stepper_core_driver_should_disable(core.state, core.faults),
          "malformed move leaves driver disabled");

    reset_all();
    expect_preflight("HOME 1", 0, "malformed home refused before enable");
    command("HOME 1", "ERR SYNTAX");
    check(core.state == 0U, "malformed home leaves core idle");
    check(stepper_core_driver_should_disable(core.state, core.faults),
          "malformed home leaves driver disabled");

    reset_all();
    expect_preflight("MOVE 20", 1, "move accepted for driver enable");
    command("MOVE 20", "OK MOVE 20");
    check(core.state != 0U, "move starts asynchronously");
    expect_preflight("MOVE 1", 0, "busy move refused before enable");
    expect_preflight("HOME", 0, "busy home refused before enable");
    command("MOVE 1", "ERR BUSY");
    check((core.faults & STEPPER_FAULT_MOVE_REJECTED) != 0U,
          "busy move records move-rejected");
    check(!stepper_core_driver_should_disable(core.state, core.faults),
          "busy rejection does not disable running move");

    core.faults = (uint8_t)(core.faults | STEPPER_FAULT_LATE_CALLBACK);
    check(!stepper_core_driver_should_disable(core.state, core.faults),
          "late callback does not disable running move");
    core.faults = (uint8_t)(core.faults | STEPPER_FAULT_PULSE_TOO_SHORT);
    check(stepper_core_driver_should_disable(core.state, core.faults),
          "blocking fault does disable running move");

    reset_all();
    command("HOME", "OK HOMING");
    expect_preflight("MOVE 1", 0, "move while homing refused before enable");
    expect_preflight("HOME", 0, "home while homing refused before enable");
    check(!stepper_core_driver_should_disable(core.state, core.faults),
          "homing keeps driver enabled");

    printf("driver_policy checks=%d failures=%d\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
