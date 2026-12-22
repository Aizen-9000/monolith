#include "mock_hal.h"
#include "stepper_core.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static stepper_core_t core;
static uint64_t rng_state = 0xA5A5C3C3F00D1234ULL;
static uint64_t last_rise;
static uint64_t last_fall;
static uint64_t last_dir;
static bool have_rise;
static bool have_fall;
static bool have_dir;
static bool step_high;
static uint64_t violations;
static int failures;

static uint64_t rnd64(void)
{
    uint64_t x = rng_state;

    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    rng_state = x;
    return x;
}

static void send_ok(const char *line)
{
    char reply[128];

    stepper_core_command(&core, line, reply, sizeof(reply));
    if (strncmp(reply, "OK", 2U) != 0) {
        if (failures == 0) {
            printf("FAIL cmd='%s' reply='%s'\n", line, reply);
        }
        failures++;
    }
}

static int run_move_to_idle(void)
{
    uint64_t guard = 0U;

    while ((core.state == 1U || core.state == 2U || core.state == 3U ||
            core.state == 4U) && mock_hal_has_pending() &&
           (guard < 1000000ULL)) {
        mock_hal_advance_next();
        guard++;
    }
    return (core.state == 0U) && (guard < 1000000ULL);
}

static void scan_edges(uint32_t pulse, uint32_t setup, uint32_t hold)
{
    const mock_edge_t *edges = mock_hal_edges();
    size_t count = mock_hal_edge_count();
    size_t i;

    for (i = 0U; i < count; ++i) {
        uint64_t t = edges[i].time_us;

        if (edges[i].pin == 1U) {
            if (have_rise && (t - last_rise) < hold) {
                violations++;
            }
            last_dir = t;
            have_dir = true;
        } else if (edges[i].level != 0U) {
            if (step_high) {
                violations++;
            }
            if (have_fall) {
                if ((t - last_fall) < pulse) {
                    violations++;
                }
            } else if (t < pulse) {
                violations++;
            }
            if (have_dir && (t - last_dir) < setup) {
                violations++;
            }
            last_rise = t;
            have_rise = true;
            step_high = true;
        } else {
            if (!step_high) {
                violations++;
            }
            if ((t - last_rise) < pulse) {
                violations++;
            }
            last_fall = t;
            have_fall = true;
            step_high = false;
        }
    }
    if (step_high) {
        violations++;
    }
    mock_hal_clear_edges();
}

int main(void)
{
    static const uint32_t speeds[] = {100U, 250U, 500U, 1000U, 2000U, 4000U};
    static const uint32_t accels[] = {100U, 1000U, 10000U, 100000U};
    int64_t ref_pos = 0;
    uint64_t ref_steps = 0U;
    uint32_t i;

    mock_hal_reset();
    stepper_core_init(&core);
    send_ok("SET HOMESPEED 100");
    mock_hal_clear_edges();

    for (i = 0U; i < 200000U; ++i) {
        uint32_t speed = speeds[(size_t)(rnd64() % 6U)];
        uint32_t accel = accels[(size_t)(rnd64() % 4U)];
        uint32_t q = 1000000U / speed;
        uint32_t maxp = (q - 1U) / 2U;
        uint32_t pulse;
        uint32_t setup;
        uint32_t hold;
        long long dirinv;
        int mag;
        int target;
        char line[64];
        uint64_t r0;
        uint64_t delta;

        if (maxp > 1000U) {
            maxp = 1000U;
        }
        pulse = 1U + (uint32_t)(rnd64() % (uint64_t)maxp);
        setup = 1U + (uint32_t)(rnd64() % 1000ULL);
        hold = 1U + (uint32_t)(rnd64() % 1000ULL);
        dirinv = (long long)(rnd64() & 1ULL);

        send_ok("SET PULSE 1");
        (void)snprintf(line, sizeof(line), "SET SPEED %lu",
                       (unsigned long)speed);
        send_ok(line);
        (void)snprintf(line, sizeof(line), "SET PULSE %lu",
                       (unsigned long)pulse);
        send_ok(line);
        (void)snprintf(line, sizeof(line), "SET DIRSETUP %lu",
                       (unsigned long)setup);
        send_ok(line);
        (void)snprintf(line, sizeof(line), "SET DIRHOLD %lu",
                       (unsigned long)hold);
        send_ok(line);
        (void)snprintf(line, sizeof(line), "SET DIRINV %lld", dirinv);
        send_ok(line);
        (void)snprintf(line, sizeof(line), "SET ACCEL %lu",
                       (unsigned long)accel);
        send_ok(line);
        if (failures != 0) {
            break;
        }

        mag = 1 + (int)(rnd64() % 8ULL);
        target = ((rnd64() & 1ULL) != 0ULL) ? mag : -mag;
        r0 = mock_hal_step_rise_count();
        (void)snprintf(line, sizeof(line), "MOVE %d", target);
        send_ok(line);
        if (failures != 0) {
            break;
        }
        if (!run_move_to_idle()) {
            printf("FAIL move stuck at %lu\n", (unsigned long)i);
            failures++;
            break;
        }
        delta = mock_hal_step_rise_count() - r0;
        if (delta != (uint64_t)((target < 0) ? -target : target)) {
            printf("FAIL rise count at %lu\n", (unsigned long)i);
            failures++;
            break;
        }
        ref_pos += target;
        ref_steps += delta;
        if ((core.position != (int32_t)ref_pos) ||
            (core.step_count != ref_steps)) {
            printf("FAIL position at %lu\n", (unsigned long)i);
            failures++;
            break;
        }
        scan_edges(pulse, setup, hold);
        if (violations != 0U) {
            printf("FAIL timing violation at %lu\n", (unsigned long)i);
            failures++;
            break;
        }
    }

    printf("pulse_variation moves=%lu steps=%llu violations=%llu "
           "failures=%d\n", (unsigned long)i,
           (unsigned long long)core.step_count,
           (unsigned long long)violations, failures);
    return (failures == 0 && violations == 0U) ? 0 : 1;
}
