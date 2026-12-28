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
        printf("FAIL [protocol] %s\n", detail);
    }
}

static void command(const char *line, const char *expected)
{
    char reply[256];

    stepper_core_command(&core, line, reply, sizeof(reply));
    checks++;
    if (strcmp(reply, expected) != 0) {
        failures++;
        printf("FAIL [protocol] got='%s' expected='%s'\n", reply, expected);
    }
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

static void reset_all(void)
{
    mock_hal_reset();
    stepper_core_init(&core);
    mock_hal_clear_edges();
}

int main(void)
{
    char line[128];
    char expected[160];
    char reply[256];
    uint64_t r1 = 0U;
    uint64_t r2 = 0U;

    reset_all();
    mock_hal_clear_edges();
    command("MOVE 1", "OK MOVE 1");
    check(core.state != 0U, "MOVE starts asynchronously");
    run_until_idle();
    check(core.position == 1, "first move position");
    check(core.step_count == 1U, "first move steps");
    check(core.last_interval_us == 0U, "single edge interval zero");

    mock_hal_clear_edges();
    command("MOVE 2", "OK MOVE 2");
    run_until_idle();
    check(core.position == 3, "second move position");
    check(core.step_count == 3U, "second move steps");
    {
        const mock_edge_t *edges = mock_hal_edges();
        size_t count = mock_hal_edge_count();
        size_t i;
        int found = 0;

        for (i = 0U; i < count; ++i) {
            if (edges[i].pin == 0U && edges[i].level != 0U) {
                if (found == 1) {
                    r2 = edges[i].time_us;
                } else {
                    r1 = edges[i].time_us;
                }
                found++;
            }
        }
        check(found == 2, "two recorded rises");
        check(core.last_interval_us == (uint32_t)(r2 - r1),
              "telemetry last_interval");
    }
    (void)snprintf(expected, sizeof(expected),
                   "STATUS state=IDLE pos=3 steps=3 last_interval_us=%lu "
                   "late=0 late_max=0 faults=0x00", (unsigned long)core.last_interval_us);
    stepper_core_command(&core, "STATUS", reply, sizeof(reply));
    check(strcmp(reply, expected) == 0, "STATUS exact format");

    command("MOVE 0", "OK MOVE 0");
    check(core.state == 0U, "MOVE 0 idle");
    check(core.position == 3, "MOVE 0 preserves position");
    check(core.step_count == 3U, "MOVE 0 preserves steps");
    check(core.last_interval_us == (uint32_t)(r2 - r1),
          "MOVE 0 preserves last_interval");

    command("MOVE 1000001", "ERR RANGE");
    stepper_core_command(&core, "STATUS", reply, sizeof(reply));
    (void)snprintf(expected, sizeof(expected),
                   "STATUS state=IDLE pos=3 steps=3 last_interval_us=%lu "
                   "late=0 late_max=0 faults=0x01", (unsigned long)core.last_interval_us);
    check(strcmp(reply, expected) == 0, "STATUS fault hex format");
    command("CLEARFAULT", "OK");
    check(core.faults == 0U, "CLEARFAULT clears informational fault");
    check(core.position == 3, "CLEARFAULT preserves position");

    mock_hal_clear_edges();
    command("  mOvE\t-1  ", "OK MOVE -1");
    run_until_idle();
    check(core.position == 2, "case-insensitive tab move");
    check(mock_hal_edge_count() == 3U, "reversal recorded DIR edge and STEP edges");
    check(mock_hal_step_level() == 0U, "pins end low");

    reset_all();
    command("SET SPEED 1000\r\n", "OK SPEED 1000");
    command("SET\tACCEL\t10000\r\n", "OK ACCEL 10000");
    command("get speed", "OK SPEED 1000");
    command("GET\tSPEED", "OK SPEED 1000");
    command("StAtUs", "STATUS state=IDLE pos=0 steps=0 "
            "last_interval_us=0 late=0 late_max=0 faults=0x00");
    command("MOVE", "ERR SYNTAX");
    command("MOVE 1 2", "ERR SYNTAX");
    command("SET SPEED", "ERR SYNTAX");
    command("SET SPEED 100 extra", "ERR SYNTAX");
    command("GET SPEED extra", "ERR SYNTAX");
    command("STATUS extra", "ERR SYNTAX");
    command("CLEARFAULT extra", "ERR SYNTAX");
    command("RESET extra", "ERR SYNTAX");
    command("HOME extra", "ERR SYNTAX");
    command("STOP extra", "ERR SYNTAX");
    command("", "ERR SYNTAX");
    command("   \t  ", "ERR SYNTAX");
    command("BOGUS", "ERR UNKNOWN");
    command("bogus 1 2", "ERR UNKNOWN");
    check(core.state == 0U, "syntax/unknown no motion");
    check(mock_hal_edge_count() == 0U, "syntax/unknown no edges");

    (void)snprintf(line, sizeof(line), "MOVE %058d1", 0);
    check(strlen(line) == 64U, "line builder length 64");
    command(line, "OK MOVE 1");
    run_until_idle();
    check(core.position == 1, "64-byte line accepted");

    (void)snprintf(line, sizeof(line), "MOVE %059d1", 0);
    check(strlen(line) == 65U, "line builder length 65");
    command(line, "ERR SYNTAX");
    check(core.position == 1, "65-byte line rejected without state change");

    reset_all();
    command("SET SPEED 4000", "OK SPEED 4000");
    command("SET ACCEL 100000", "OK ACCEL 100000");
    command("SET PULSE 1", "OK PULSE 1");
    command("SET DRYRUN 1", "OK DRYRUN 1");
    check(stepper_core_force_valid(&core) == STEPPER_RESULT_OK_FORCEVALID,
          "dry-run revalidation");
    mock_hal_clear_edges();
    command("MOVE 2", "OK MOVE 2");
    run_until_idle();
    check(core.position == 2, "dry-run position");
    check(core.step_count == 2U, "dry-run steps");
    check(core.last_interval_us != 0U, "dry-run interval telemetry");
    check(mock_hal_edge_count() == 0U, "dry-run no pin edges");
    check(mock_hal_step_level() == 0U, "dry-run STEP low");
    check(mock_hal_dir_level() == 0U, "dry-run DIR unchanged");
    command("MOVE -2", "OK MOVE -2");
    run_until_idle();
    check(core.position == 0, "dry-run negative position");
    check(mock_hal_edge_count() == 0U, "dry-run reversal no pin edges");
    check(mock_hal_dir_level() == 0U, "dry-run reversal DIR unchanged");
    command("RESET", "OK RESET");
    command("GET DRYRUN", "OK DRYRUN 0");
    command("GET POS", "ERR UNKNOWN");
    check(core.last_interval_us == 0U, "RESET clears interval");
    check(core.position == 0, "RESET clears position");
    check(core.step_count == 0U, "RESET clears step count");

    printf("protocol checks=%d failures=%d\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
