#include "mock_hal.h"
#include "stepper_core.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define PULSE_US 1U
#define DIR_SETUP_US 1U
#define DIR_HOLD_US 1U

static stepper_core_t core;
static uint64_t rng_state = 0x1234ABCD9876FEDCULL;
static uint64_t rise_count_before;
static uint64_t last_rise_time;
static uint64_t last_fall_time;
static uint64_t last_dir_time;
static bool have_rise;
static bool have_fall;
static bool have_dir;
static bool step_is_high;
static uint64_t total_violations;

static uint64_t rnd64(void)
{
    uint64_t x = rng_state;

    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    rng_state = x;
    return x;
}

static int run_until_idle(void)
{
    uint64_t guard = 0U;

    while ((core.state == 1U || core.state == 2U || core.state == 3U ||
            core.state == 4U) && mock_hal_has_pending() &&
           guard < 1000000ULL) {
        mock_hal_advance_next();
        guard++;
    }
    return core.state == 0U;
}

static void note_violation(const char *what, uint64_t got_min)
{
    total_violations++;
    if (total_violations <= 10U) {
        printf("VIOLATION %s got=%llu\n", what,
               (unsigned long long)got_min);
    }
}

static void scan_and_clear_edges(void)
{
    const mock_edge_t *edges = mock_hal_edges();
    size_t count = mock_hal_edge_count();
    size_t i;

    for (i = 0U; i < count; ++i) {
        uint64_t t = edges[i].time_us;

        if (edges[i].pin == 1U) {
            if (have_rise && (t - last_rise_time) < DIR_HOLD_US) {
                note_violation("DIRHOLD", t - last_rise_time);
            }
            last_dir_time = t;
            have_dir = true;
        } else if (edges[i].level != 0U) {
            if (step_is_high) {
                note_violation("duplicate STEP rise", 0U);
            }
            if (have_fall) {
                if ((t - last_fall_time) < PULSE_US) {
                    note_violation("STEP LOW", t - last_fall_time);
                }
            } else if (t < PULSE_US) {
                note_violation("initial STEP LOW", t);
            }
            if (have_dir && (t - last_dir_time) < DIR_SETUP_US) {
                note_violation("DIRSETUP", t - last_dir_time);
            }
            last_rise_time = t;
            have_rise = true;
            step_is_high = true;
        } else {
            if (!step_is_high) {
                note_violation("STEP fall without rise", 0U);
            }
            if ((t - last_rise_time) < PULSE_US) {
                note_violation("STEP HIGH", t - last_rise_time);
            }
            last_fall_time = t;
            have_fall = true;
            step_is_high = false;
        }
    }
    if (step_is_high) {
        note_violation("move ended with STEP high", 0U);
    }
    mock_hal_clear_edges();
}

int main(void)
{
    static const uint32_t speeds[] = {4000U, 2000U, 1000U, 500U, 250U, 100U};
    static const uint32_t accels[] = {100000U, 10000U, 1000U};
    int64_t ref_pos = 0;
    uint64_t ref_steps = 0U;
    uint32_t i;
    uint64_t golden_steps;
    uint64_t golden_moves;
    int failures = 0;

    mock_hal_reset();
    stepper_core_init(&core);
    (void)stepper_core_command(&core, "SET PULSE 1",
                               (char[32]){0}, 32U);
    (void)stepper_core_command(&core, "SET DIRSETUP 1",
                               (char[32]){0}, 32U);
    (void)stepper_core_command(&core, "SET DIRHOLD 1",
                               (char[32]){0}, 32U);
    (void)stepper_core_command(&core, "SET SPEED 4000",
                               (char[32]){0}, 32U);
    (void)stepper_core_command(&core, "SET ACCEL 100000",
                               (char[32]){0}, 32U);
    mock_hal_clear_edges();

    for (i = 0U; i < 1000000U; ++i) {
        char line[64];
        char reply[128];
        char expected[64];
        uint64_t pick;
        int target;

        if ((i % 1000U) == 0U) {
            uint32_t speed = speeds[(i / 1000U) % 6U];
            uint32_t accel = accels[(i / 1000U) % 3U];
            int ret = 0;

            (void)snprintf(line, sizeof(line), "SET SPEED %lu",
                           (unsigned long)speed);
            stepper_core_command(&core, line, reply, sizeof(reply));
            if (strncmp(reply, "OK SPEED ", 9U) != 0) {
                ret = 1;
            }
            (void)snprintf(line, sizeof(line), "SET ACCEL %lu",
                           (unsigned long)accel);
            stepper_core_command(&core, line, reply, sizeof(reply));
            if (ret || strncmp(reply, "OK ACCEL ", 9U) != 0) {
                printf("SET failed at %lu: %s\n", (unsigned long)i, reply);
                failures++;
                break;
            }
        }

        pick = rnd64() % 100U;
        if (pick < 90U) {
            target = (int)(rnd64() % 11U) - 5;
        } else if (pick < 95U) {
            target = 0;
        } else if (pick < 98U) {
            target = ((rnd64() & 1ULL) != 0ULL) ? 1000001 : -1000001;
        } else {
            target = (int)(rnd64() % 21U) - 10;
        }

        (void)snprintf(line, sizeof(line), "MOVE %d", target);
        stepper_core_command(&core, line, reply, sizeof(reply));
        if ((target > 1000000) || (target < -1000000)) {
            if (strcmp(reply, "ERR RANGE") != 0) {
                printf("expected ERR RANGE at %lu got %s\n",
                       (unsigned long)i, reply);
                failures++;
                break;
            }
            continue;
        }
        (void)snprintf(expected, sizeof(expected), "OK MOVE %d", target);
        if (strcmp(reply, expected) != 0) {
            printf("expected '%s' at %lu got '%s'\n", expected,
                   (unsigned long)i, reply);
            failures++;
            break;
        }
        if (target == 0) {
            if (mock_hal_edge_count() != 0U) {
                scan_and_clear_edges();
                printf("zero move emitted edges at %lu\n", (unsigned long)i);
                failures++;
                break;
            }
            continue;
        }
        rise_count_before = mock_hal_step_rise_count();
        if (!run_until_idle()) {
            printf("move stuck at %lu state=%u\n", (unsigned long)i,
                   (unsigned int)core.state);
            failures++;
            break;
        }
        if ((mock_hal_step_rise_count() - rise_count_before) !=
            (uint64_t)((target < 0) ? -target : target)) {
            printf("wrong rise count at %lu\n", (unsigned long)i);
            failures++;
            break;
        }
        ref_pos += target;
        ref_steps += (uint64_t)((target < 0) ? -target : target);
        scan_and_clear_edges();
        if (total_violations != 0U) {
            failures++;
            break;
        }
        if ((core.position != (int32_t)ref_pos) ||
            (core.step_count != ref_steps)) {
            printf("position mismatch at %lu pos=%ld ref=%lld steps=%llu "
                   "ref_steps=%llu\n", (unsigned long)i,
                   (long)core.position, (long long)ref_pos,
                   (unsigned long long)core.step_count,
                   (unsigned long long)ref_steps);
            failures++;
            break;
        }
    }

    golden_steps = core.step_count;
    golden_moves = (uint64_t)i;
    if (failures == 0) {
        static const uint8_t lat_kinds[] = {
            MOCK_CB_DIR, MOCK_CB_STEP_RISE, MOCK_CB_STEP_FALL
        };
        static const uint32_t lat_delays[] = {5U, 10U, 11U, 100U};
        int64_t lat_pos = core.position;
        uint64_t lat_steps = core.step_count;
        size_t k;
        size_t d;

        (void)stepper_core_command(&core, "SET SPEED 1000",
                                   (char[32]){0}, 32U);
        (void)stepper_core_command(&core, "SET ACCEL 10000",
                                   (char[32]){0}, 32U);
        (void)stepper_core_command(&core, "SET PULSE 1",
                                   (char[32]){0}, 32U);
        (void)stepper_core_command(&core, "SET DIRSETUP 1",
                                   (char[32]){0}, 32U);
        (void)stepper_core_command(&core, "SET DIRHOLD 1",
                                   (char[32]){0}, 32U);
        for (k = 0U; (k < 3U) && (failures == 0); ++k) {
            for (d = 0U; (d < 4U) && (failures == 0); ++d) {
                char line[64];
                char expected[64];
                char reply[128];
                int magnitude = 1 + (int)((k * 4U + d) % 5U);
                int target = (((k + d) % 2U) == 0U) ? magnitude : -magnitude;
                uint64_t rise_before = mock_hal_step_rise_count();

                mock_hal_clear_latencies();
                mock_hal_inject_kind_latency_next(lat_kinds[k],
                                                  lat_delays[d]);
                (void)snprintf(line, sizeof(line), "MOVE %d", target);
                (void)snprintf(expected, sizeof(expected), "OK MOVE %d",
                               target);
                stepper_core_command(&core, line, reply, sizeof(reply));
                if (strcmp(reply, expected) != 0) {
                    printf("latency move rejected kind=%lu delay=%lu got=%s\n",
                           (unsigned long)lat_kinds[k],
                           (unsigned long)lat_delays[d], reply);
                    failures++;
                    break;
                }
                if (!run_until_idle()) {
                    printf("latency move stuck kind=%lu delay=%lu state=%u\n",
                           (unsigned long)lat_kinds[k],
                           (unsigned long)lat_delays[d],
                           (unsigned int)core.state);
                    failures++;
                    break;
                }
                if ((mock_hal_step_rise_count() - rise_before) !=
                    (uint64_t)magnitude) {
                    printf("latency move rise count kind=%lu delay=%lu\n",
                           (unsigned long)lat_kinds[k],
                           (unsigned long)lat_delays[d]);
                    failures++;
                    break;
                }
                lat_pos += target;
                lat_steps += (uint64_t)magnitude;
                scan_and_clear_edges();
                if (total_violations != 0U) {
                    failures++;
                    break;
                }
                if ((core.position != (int32_t)lat_pos) ||
                    (core.step_count != lat_steps)) {
                    printf("latency move state mismatch kind=%lu delay=%lu\n",
                           (unsigned long)lat_kinds[k],
                           (unsigned long)lat_delays[d]);
                    failures++;
                    break;
                }
            }
        }
        mock_hal_clear_latencies();
    }
    printf("pulse_stress moves=%lu steps=%llu violations=%llu "
           "failures=%d\n",
           (unsigned long)golden_moves, (unsigned long long)golden_steps,
           (unsigned long long)total_violations, failures);
    return (failures == 0 && total_violations == 0U) ? 0 : 1;
}
