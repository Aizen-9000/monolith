#include "mock_hal.h"
#include "stepper_core.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define MAX_RISES 4096U

enum {
    TEST_IDLE = 0,
    TEST_CRUISE = 2
};

static stepper_core_t core;
static char reply[256];
static int checks;
static int failures;

static int send_expect(const char *line, const char *expected)
{
    stepper_core_command(&core, line, reply, sizeof(reply));
    checks++;
    if (strcmp(reply, expected) != 0) {
        failures++;
        printf("FAIL [stop_decel] cmd='%s' got='%s' expected='%s'\n",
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

static size_t collect_rises(uint64_t *out, size_t max)
{
    const mock_edge_t *edges = mock_hal_edges();
    size_t edge_count = mock_hal_edge_count();
    size_t i;
    size_t n = 0U;

    for (i = 0U; i < edge_count; ++i) {
        if ((edges[i].pin == 0U) && (edges[i].level == 1U)) {
            if (n < max) {
                out[n] = edges[i].time_us;
            }
            n++;
        }
    }
    return n;
}

static double reference_rise_us(uint64_t n_ref, uint32_t accel,
                                double t_total, uint64_t j)
{
    double remaining = (double)(n_ref - j);

    return (t_total - sqrt((2.0 * remaining) / (double)accel)) * 1000000.0;
}

static void run_case(uint32_t speed, uint32_t accel, uint32_t dist)
{
    static uint64_t rises[MAX_RISES];
    char line[64];
    uint64_t guard = 0U;
    uint64_t n_expected = ((uint64_t)speed * (uint64_t)speed) /
                          (2ULL * (uint64_t)accel);
    size_t n_emitted;
    uint64_t decel_start;
    double t_total = (double)speed / (double)accel;
    double expected_duration = t_total * 1000000.0;
    double one_step_us = 1000000.0 / (double)speed;
    double duration_tol = one_step_us + 2.0;
    double prev_actual = 0.0;
    double prev_expected = 0.0;
    size_t j;

    reset_all();
    (void)set_ok("SPEED", (long long)speed);
    (void)set_ok("ACCEL", (long long)accel);
    (void)set_ok("PULSE", 2);
    (void)set_ok("DIRINV", 1);
    (void)snprintf(line, sizeof(line), "MOVE %lu", (unsigned long)dist);
    {
        char expected[64];
        (void)snprintf(expected, sizeof(expected), "OK MOVE %lu",
                       (unsigned long)dist);
        (void)send_expect(line, expected);
    }
    while ((core.state == 1U || core.state == 2U || core.state == 3U ||
            core.state == 4U) && (core.state != (uint8_t)TEST_CRUISE) &&
           mock_hal_has_pending() && (guard < 10000000ULL)) {
        mock_hal_advance_next();
        guard++;
    }
    checks++;
    if (core.state != (uint8_t)TEST_CRUISE) {
        failures++;
        printf("FAIL [stop_decel] speed=%lu accel=%lu did not reach cruise\n",
               (unsigned long)speed, (unsigned long)accel);
        return;
    }

    mock_hal_clear_edges();
    (void)send_expect("STOP", "OK STOPPING");
    {
        int idle = run_until_idle();

        checks++;
        if (!idle) {
            failures++;
            printf("FAIL [stop_decel] speed=%lu accel=%lu STOP did not idle\n",
                   (unsigned long)speed, (unsigned long)accel);
            return;
        }
    }
    decel_start = (uint64_t)core.decel_start_us;
    n_emitted = collect_rises(rises, MAX_RISES);
    checks++;
    if (n_emitted > MAX_RISES) {
        failures++;
        printf("FAIL [stop_decel] speed=%lu accel=%lu too many rises\n",
               (unsigned long)speed, (unsigned long)accel);
        return;
    }
    checks++;
    if (core.faults != 0U) {
        failures++;
        printf("FAIL [stop_decel] speed=%lu accel=%lu fault=0x%02x\n",
               (unsigned long)speed, (unsigned long)accel,
               (unsigned int)core.faults);
    }
    checks++;
    if ((n_emitted < (size_t)(n_expected - 1ULL)) ||
        (n_emitted > (size_t)(n_expected + 1ULL)) || (n_emitted == 0U)) {
        failures++;
        printf("FAIL [stop_decel] speed=%lu accel=%lu steps got=%lu "
               "expected=%llu\n",
               (unsigned long)speed, (unsigned long)accel,
               (unsigned long)n_emitted, (unsigned long long)n_expected);
        return;
    }
    {
        double actual_duration =
            (double)(rises[n_emitted - 1U] - decel_start);
        double err = fabs(actual_duration - expected_duration);

        checks++;
        if (err > duration_tol) {
            failures++;
            printf("FAIL [stop_decel] speed=%lu accel=%lu duration got=%.3f "
                   "expected=%.3f err=%.3f tol=%.3f\n",
                   (unsigned long)speed, (unsigned long)accel,
                   actual_duration, expected_duration, err, duration_tol);
        }
    }
    for (j = 1U; (j <= (size_t)n_expected) && (j <= n_emitted); ++j) {
        double actual_abs = (double)(rises[j - 1U] - decel_start);
        double expected_abs =
            reference_rise_us(n_expected, accel, t_total, (uint64_t)j);
        double actual_interval = actual_abs - prev_actual;
        double expected_interval = expected_abs - prev_expected;
        double abs_err = fabs(actual_interval - expected_interval);

        checks++;
        if (abs_err > 1.01) {
            failures++;
            printf("FAIL [stop_decel] speed=%lu accel=%lu j=%lu interval "
                   "got=%.3f expected=%.3f abs=%.3f\n",
                   (unsigned long)speed, (unsigned long)accel,
                   (unsigned long)j, actual_interval, expected_interval,
                   abs_err);
            break;
        }
        prev_actual = actual_abs;
        prev_expected = expected_abs;
    }
}


static void run_latency_case(uint32_t delay)
{
    char line[96];
    char expected[96];
    uint64_t guard = 0U;
    int late = (delay > 10U) ? 1 : 0;

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("DIRSETUP", 1);
    (void)set_ok("DIRHOLD", 1);
    (void)set_ok("DIRINV", 1);
    mock_hal_clear_edges();
    mock_hal_inject_kind_latency_every(MOCK_CB_STEP_RISE, delay);
    (void)snprintf(line, sizeof(line), "MOVE %lu", 100000UL);
    (void)snprintf(expected, sizeof(expected), "OK MOVE %lu", 100000UL);
    (void)send_expect(line, expected);
    while ((core.state == 1U || core.state == 2U || core.state == 3U ||
            core.state == 4U) && (core.state != (uint8_t)TEST_CRUISE) &&
           mock_hal_has_pending() && (guard < 2000000ULL)) {
        mock_hal_advance_next();
        guard++;
    }
    checks++;
    if (core.state != (uint8_t)TEST_CRUISE) {
        failures++;
        printf("FAIL [stop_decel latency] delay=%lu did not reach cruise\n",
               (unsigned long)delay);
        return;
    }
    (void)send_expect("STOP", "OK STOPPING");
    checks++;
    if (!run_until_idle()) {
        failures++;
        printf("FAIL [stop_decel latency] delay=%lu did not idle\n",
               (unsigned long)delay);
        return;
    }
    checks++;
    if (core.faults !=
        (uint8_t)(late ? STEPPER_FAULT_LATE_CALLBACK : 0U)) {
        failures++;
        printf("FAIL [stop_decel latency] delay=%lu faults=0x%02x\n",
               (unsigned long)delay, (unsigned int)core.faults);
    }
    /* Cruise starts at n=51 (n_acc cap=50). With v0=1000 and a=10000,
       decel distance is 1000^2/(2*10000)=50, so exact total steps and
       position are 51+50=101 for both below/above-threshold rise latency. */
    checks++;
    if (core.position != 101) {
        failures++;
        printf("FAIL [stop_decel latency] delay=%lu position=%ld\n",
               (unsigned long)delay, (long)core.position);
    }
    checks++;
    if (core.step_count != 101U) {
        failures++;
        printf("FAIL [stop_decel latency] delay=%lu steps=%llu\n",
               (unsigned long)delay, (unsigned long long)core.step_count);
    }
    checks++;
    if ((core.late_count !=
         (uint32_t)(late ? core.step_count : 0U)) ||
        (core.late_max != delay)) {
        failures++;
        printf("FAIL [stop_decel latency] delay=%lu late=%lu max=%lu\n",
               (unsigned long)delay, (unsigned long)core.late_count,
               (unsigned long)core.late_max);
    }
}

int main(void)
{
    static const struct {
        uint32_t speed;
        uint32_t accel;
    } cases[] = {
        {100U, 100U},
        {250U, 100U},
        {500U, 1000U},
        {1000U, 10000U},
        {2000U, 10000U},
        {4000U, 100000U}
    };
    size_t i;

    for (i = 0U; i < (sizeof(cases) / sizeof(cases[0])); ++i) {
        run_case(cases[i].speed, cases[i].accel, 100000U);
    }
    run_latency_case(5U);
    run_latency_case(11U);
    printf("stop_decel checks=%d failures=%d\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
