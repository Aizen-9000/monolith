#include "mock_hal.h"
#include "stepper_core.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

enum {
    TEST_IDLE = 0
};

static stepper_core_t core;
static char reply[256];
static int checks;
static int failures;

static void check(int condition, const char *detail)
{
    checks++;
    if (!condition) {
        failures++;
        printf("FAIL [dir_setup] %s\n", detail);
    }
}

static int send_expect(const char *line, const char *expected)
{
    stepper_core_command(&core, line, reply, sizeof(reply));
    checks++;
    if (strcmp(reply, expected) != 0) {
        failures++;
        printf("FAIL [dir_setup] cmd='%s' got='%s' expected='%s'\n",
               line, reply, expected);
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
    return send_expect(line, expected);
}

static void reset_all(void)
{
    mock_hal_reset();
    stepper_core_init(&core);
    mock_hal_clear_edges();
}

static int run_until_idle(void)
{
    uint64_t guard = 0U;

    while ((core.state == 1U || core.state == 2U || core.state == 3U ||
            core.state == 4U) && mock_hal_has_pending() &&
           (guard < 10000000ULL)) {
        mock_hal_advance_next();
        guard++;
    }
    return core.state == (uint8_t)TEST_IDLE;
}

static int first_dir_edge(uint64_t *time_us, uint8_t *level)
{
    size_t i;
    const mock_edge_t *edges = mock_hal_edges();
    size_t n = mock_hal_edge_count();

    for (i = 0U; i < n; ++i) {
        if (edges[i].pin == 1U) {
            *time_us = edges[i].time_us;
            *level = edges[i].level;
            return 1;
        }
    }
    return 0;
}

static int first_step_rise_after(uint64_t start, uint64_t *time_us)
{
    size_t i;
    const mock_edge_t *edges = mock_hal_edges();
    size_t n = mock_hal_edge_count();

    for (i = 0U; i < n; ++i) {
        if ((edges[i].pin == 0U) && (edges[i].level == 1U) &&
            (edges[i].time_us > start)) {
            *time_us = edges[i].time_us;
            return 1;
        }
    }
    return 0;
}

typedef struct reversal_result {
    uint64_t dir_time;
    uint64_t first_rise;
    uint64_t now_before;
    uint32_t move_start;
} reversal_result_t;

static reversal_result_t run_reversal(uint32_t dir_setup)
{
    reversal_result_t result;
    uint64_t t1_us = (uint64_t)llround(sqrt(2.0 / 10000.0) * 1000000.0);
    uint32_t expected_start;

    (void)memset(&result, 0, sizeof(result));
    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("DIRHOLD", 1);
    (void)set_ok("DIRSETUP", 1);
    (void)set_ok("DIRINV", 0);
    (void)send_expect("MOVE 100", "OK MOVE 100");
    check(run_until_idle(), "first move did not finish");
    (void)set_ok("DIRSETUP", (long long)dir_setup);
    mock_hal_clear_edges();
    result.now_before = mock_hal_now_us64();
    (void)send_expect("MOVE -100", "OK MOVE -100");
    result.move_start = core.move_start_us;
    check(run_until_idle(), "reversal move did not finish");
    check(first_dir_edge(&result.dir_time, &(uint8_t){0}),
          "missing DIR edge on reversal");
    check(mock_hal_dir_level() == 0U, "DIR level wrong on reversal");
    check(first_step_rise_after(result.dir_time, &result.first_rise),
          "missing STEP rise after DIR");
    expected_start = (uint32_t)(result.now_before + dir_setup);
    check(result.dir_time == result.now_before,
          "DIR edge not written at reversal command time");
    check(result.move_start == expected_start,
          "move_start does not include DIRSETUP");
    check(result.first_rise ==
              result.now_before + (uint64_t)dir_setup + t1_us,
          "first rise != move_start + DIRSETUP + T(1) tick");
    return result;
}

int main(void)
{
    reversal_result_t with_one = run_reversal(1U);
    reversal_result_t with_thousand = run_reversal(1000U);

    check(with_one.now_before == with_thousand.now_before,
          "baseline move time differs between DIRSETUP cases");
    check((with_thousand.first_rise - with_one.first_rise) == 999ULL,
          "first rise did not shift by 999 us");
    check(with_thousand.move_start - with_one.move_start == 999U,
          "move_start did not shift by 999 us");
    printf("dir_setup checks=%d failures=%d\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
