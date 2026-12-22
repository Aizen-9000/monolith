#include "mock_hal.h"
#include "stepper_core.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define MAX_D 64U

static stepper_core_t core;
static uint64_t rises[MAX_D];
static int failures;
static uint64_t moves_run;
static uint64_t intervals_run;
static double worst_abs;
static double worst_rel;
static double worst_cum;

static double reference_time_us(uint32_t dist, uint32_t step,
                                uint32_t vmax, uint32_t accel)
{
    uint64_t cap = ((uint64_t)vmax * (uint64_t)vmax) /
                   (2ULL * (uint64_t)accel);
    uint64_t n_acc;
    uint64_t n_dec;
    double total;
    double t;

    if ((uint64_t)dist <= 2ULL * cap) {
        n_acc = (uint64_t)dist / 2ULL;
        n_dec = (uint64_t)dist - n_acc;
        total = 2.0 * sqrt((double)dist / (double)accel);
    } else {
        n_acc = cap;
        n_dec = cap;
        total = ((double)dist / (double)vmax) +
                ((double)vmax / (double)accel);
    }

    if (step == 0U) {
        t = 0.0;
    } else if ((uint64_t)step <= n_acc) {
        t = sqrt((2.0 * (double)step) / (double)accel);
    } else if ((uint64_t)step > ((uint64_t)dist - n_dec)) {
        uint64_t remaining = (uint64_t)dist - (uint64_t)step;
        t = total - sqrt((2.0 * (double)remaining) / (double)accel);
    } else {
        t = ((double)step / (double)vmax) +
            ((double)vmax / (2.0 * (double)accel));
    }
    return t * 1000000.0;
}

static void set_param(const char *name, uint32_t value)
{
    char line[64];
    char reply[128];

    (void)snprintf(line, sizeof(line), "SET %s %lu", name,
                   (unsigned long)value);
    stepper_core_command(&core, line, reply, sizeof(reply));
    if (strncmp(reply, "OK ", 3U) != 0) {
        printf("SET failed: %s -> %s\n", line, reply);
        failures++;
    }
}

static void check_move(uint32_t speed, uint32_t accel, uint32_t dist)
{
    char line[64];
    char reply[128];
    uint64_t guard = 0U;
    const mock_edge_t *edges;
    size_t edge_count;
    size_t ri = 0U;
    size_t ei;
    uint64_t k;
    double prev_actual = 0.0;
    double prev_ideal = 0.0;

    mock_hal_reset();
    stepper_core_init(&core);
    set_param("SPEED", speed);
    set_param("ACCEL", accel);
    set_param("PULSE", 1U);
    set_param("DIRINV", 1U);
    (void)snprintf(line, sizeof(line), "MOVE %lu", (unsigned long)dist);
    stepper_core_command(&core, line, reply, sizeof(reply));
    if (strncmp(reply, "OK MOVE ", 8U) != 0) {
        printf("MOVE rejected: speed=%lu accel=%lu D=%lu reply=%s\n",
               (unsigned long)speed, (unsigned long)accel,
               (unsigned long)dist, reply);
        failures++;
        return;
    }
    while ((core.state != 0U) && mock_hal_has_pending() &&
           (guard < 10000000ULL)) {
        mock_hal_advance_next();
        guard++;
    }
    if (core.state != 0U) {
        printf("move stuck: speed=%lu accel=%lu D=%lu\n",
               (unsigned long)speed, (unsigned long)accel,
               (unsigned long)dist);
        failures++;
        return;
    }
    if ((core.position != (int32_t)dist) ||
        (core.step_count != (uint64_t)dist)) {
        printf("counter mismatch: speed=%lu accel=%lu D=%lu\n",
               (unsigned long)speed, (unsigned long)accel,
               (unsigned long)dist);
        failures++;
        return;
    }

    edge_count = mock_hal_edge_count();
    edges = mock_hal_edges();
    for (ei = 0U; ei < edge_count; ++ei) {
        if ((edges[ei].pin == 0U) && (edges[ei].level != 0U)) {
            if (ri >= MAX_D) {
                printf("too many rises\n");
                failures++;
                return;
            }
            rises[ri++] = edges[ei].time_us;
        }
    }
    if (ri != (size_t)dist) {
        printf("rise count mismatch: speed=%lu accel=%lu D=%lu got=%lu\n",
               (unsigned long)speed, (unsigned long)accel,
               (unsigned long)dist, (unsigned long)ri);
        failures++;
        return;
    }

    for (k = 1U; k <= (uint64_t)dist; ++k) {
        double actual_time = (double)rises[k - 1U];
        double ideal_time = reference_time_us(dist, (uint32_t)k,
                                              speed, accel);
        double actual_interval = actual_time - prev_actual;
        double ideal_interval = ideal_time - prev_ideal;
        double abs_err = fabs(actual_interval - ideal_interval);
        double rel_err = (ideal_interval > 0.0) ?
                         ((abs_err / ideal_interval) * 100.0) : 0.0;

        intervals_run++;
        if (abs_err > worst_abs) {
            worst_abs = abs_err;
        }
        if (rel_err > worst_rel) {
            worst_rel = rel_err;
        }
        if ((abs_err > 1.01) || (rel_err >= 1.0)) {
            printf("interval violation: speed=%lu accel=%lu D=%lu n=%llu "
                   "abs=%.9f rel=%.9f\n", (unsigned long)speed,
                   (unsigned long)accel, (unsigned long)dist,
                   (unsigned long long)k, abs_err, rel_err);
            failures++;
        }
        prev_actual = actual_time;
        prev_ideal = ideal_time;
    }
    {
        double cum = fabs((double)rises[dist - 1U] -
                          reference_time_us(dist, dist, speed, accel));
        if (cum > worst_cum) {
            worst_cum = cum;
        }
        if (cum > 1.0) {
            printf("cumulative violation: speed=%lu accel=%lu D=%lu "
                   "err=%.9f\n", (unsigned long)speed,
                   (unsigned long)accel, (unsigned long)dist, cum);
            failures++;
        }
    }
    moves_run++;
}

int main(void)
{
    static const uint32_t sample_accels[] = {
        1U, 2U, 3U, 100U, 1000U, 10000U, 99999U, 100000U
    };
    uint32_t accel;
    uint32_t speed;
    size_t ai;

    for (accel = 1U; accel <= 100000U; ++accel) {
        uint32_t dist = 1U + (accel % 20U);
        check_move(4000U, accel, dist);
        if (failures != 0) {
            break;
        }
    }
    if (failures == 0) {
        for (ai = 0U;
             ai < (sizeof(sample_accels) / sizeof(sample_accels[0]));
             ++ai) {
            for (speed = 1U; speed <= 4000U; ++speed) {
                uint32_t dist = 1U + (speed % 20U);
                check_move(speed, sample_accels[ai], dist);
                if (failures != 0) {
                    break;
                }
            }
            if (failures != 0) {
                break;
            }
        }
    }

    printf("range_sweep moves=%llu intervals=%llu worst_abs=%.9f "
           "worst_rel=%.9f worst_cum=%.9f failures=%d\n",
           (unsigned long long)moves_run,
           (unsigned long long)intervals_run,
           worst_abs, worst_rel, worst_cum, failures);
    return (failures == 0) ? 0 : 1;
}
