#include "mock_hal.h"
#include "stepper_core.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define MAX_RISE 200000U

static stepper_core_t core;
static uint64_t rises[MAX_RISE];
static uint64_t rng_state = 0xC0FFEE123456789ULL;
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

static int run_move(uint32_t dist)
{
    char line[64];
    char reply[128];
    uint64_t guard = 0U;

    (void)snprintf(line, sizeof(line), "MOVE %lu", (unsigned long)dist);
    stepper_core_command(&core, line, reply, sizeof(reply));
    if (strncmp(reply, "OK MOVE ", 8U) != 0) {
        printf("MOVE failed: %s -> %s\n", line, reply);
        return 0;
    }
    while ((core.state != 0U) && mock_hal_has_pending() &&
           (guard < 200000000ULL)) {
        mock_hal_advance_next();
        guard++;
    }
    return core.state == 0U;
}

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

typedef struct timing_stat {
    uint64_t moves;
    uint64_t intervals;
    double worst_abs;
    double worst_rel;
    double sum_rel_sq;
    double worst_cum;
    double peak_speed;
} timing_stat_t;

int main(void)
{
    static const uint32_t speeds[] = {100U, 250U, 500U, 1000U, 2000U, 4000U};
    static const uint32_t accels[] = {100U, 1000U, 10000U, 100000U};
    timing_stat_t per_speed[6];
    uint64_t total_steps = 0U;
    uint64_t total_last_ticks = 0U;
    uint64_t total_rise_ticks = 0U;
    size_t si;

    memset(per_speed, 0, sizeof(per_speed));

    for (si = 0U; si < 6U; ++si) {
        uint32_t speed = speeds[si];
        uint32_t ai;
        timing_stat_t *stat = &per_speed[si];

        for (ai = 0U; ai < 1000U; ++ai) {
            uint32_t accel = accels[ai % 4U];
            uint32_t j = ai / 4U;
            uint64_t cap = ((uint64_t)speed * (uint64_t)speed) /
                           (2ULL * (uint64_t)accel);
            uint64_t crit = 2ULL * cap;
            uint32_t dist;
            uint64_t edge_count;
            const mock_edge_t *edges;
            size_t ri = 0U;
            uint64_t k;
            double prev_actual = 0.0;
            double prev_ideal = 0.0;
            double peak = 0.0;

            if (crit == 0ULL) {
                dist = 1U + (uint32_t)(rnd64() % 1000ULL);
            } else if (crit > 8000ULL) {
                if (j < 2U) {
                    dist = (uint32_t)(crit + 1ULL + (rnd64() % 101ULL));
                } else {
                    uint64_t limit = (crit < 2000ULL) ? crit : 2000ULL;
                    dist = 1U + (uint32_t)(rnd64() % limit);
                }
            } else if ((j & 1U) == 0U) {
                dist = 1U + (uint32_t)(rnd64() % crit);
            } else {
                dist = (uint32_t)(crit + 1ULL + (rnd64() % 501ULL));
            }
            if (dist == 0U || dist >= MAX_RISE) {
                printf("invalid dist generated: %lu\n", (unsigned long)dist);
                return 2;
            }

            mock_hal_reset();
            stepper_core_init(&core);
            set_param("SPEED", speed);
            set_param("ACCEL", accel);
            set_param("PULSE", 2U);
            set_param("DIRINV", 1U);
            if (failures != 0) {
                return 2;
            }
            if (!run_move(dist)) {
                printf("move did not finish: speed=%lu accel=%lu dist=%lu "
                       "state=%u\n", (unsigned long)speed,
                       (unsigned long)accel, (unsigned long)dist,
                       (unsigned int)core.state);
                return 2;
            }

            edge_count = mock_hal_edge_count();
            edges = mock_hal_edges();
            for (k = 0U; k < edge_count; ++k) {
                if ((edges[k].pin == 0U) && (edges[k].level != 0U)) {
                    if (ri >= MAX_RISE) {
                        printf("too many rises\n");
                        return 2;
                    }
                    rises[ri++] = edges[k].time_us;
                }
            }
            if (ri != (size_t)dist ||
                mock_hal_step_rise_count() != (uint64_t)dist ||
                core.position != (int32_t)dist) {
                printf("rise/position mismatch: speed=%lu accel=%lu D=%lu "
                       "rises=%lu pos=%ld\n", (unsigned long)speed,
                       (unsigned long)accel, (unsigned long)dist,
                       (unsigned long)ri, (long)core.position);
                return 2;
            }

            stat->moves++;
            total_steps += (uint64_t)dist;
            total_last_ticks += rises[dist - 1U];
            for (k = 1U; k <= (uint64_t)dist; ++k) {
                double actual_time = (double)rises[k - 1U];
                total_rise_ticks += rises[k - 1U];
                double ideal_time = reference_time_us(dist, (uint32_t)k,
                                                      speed, accel);
                double actual_interval = actual_time - prev_actual;
                double ideal_interval = ideal_time - prev_ideal;
                double abs_err = fabs(actual_interval - ideal_interval);
                double rel_err = (ideal_interval > 0.0) ?
                                 ((abs_err / ideal_interval) * 100.0) : 0.0;

                stat->intervals++;
                if (abs_err > stat->worst_abs) {
                    stat->worst_abs = abs_err;
                }
                if (rel_err > stat->worst_rel) {
                    stat->worst_rel = rel_err;
                }
                stat->sum_rel_sq += rel_err * rel_err;
                if (k >= 2U) {
                    double dt = (double)(rises[k - 1U] - rises[k - 2U]);
                    if (dt > 0.0) {
                        double v = 1000000.0 / dt;
                        if (v > peak) {
                            peak = v;
                        }
                    }
                }
                prev_actual = actual_time;
                prev_ideal = ideal_time;
            }
            {
                double actual_last = (double)rises[dist - 1U];
                double ideal_last = reference_time_us(dist, dist,
                                                      speed, accel);
                double cum = fabs(actual_last - ideal_last);
                if (cum > stat->worst_cum) {
                    stat->worst_cum = cum;
                }
            }
            if (peak > stat->peak_speed) {
                stat->peak_speed = peak;
            }
            if (peak > ((double)speed * 1.01 + 1.0)) {
                printf("peak speed violation: speed=%lu accel=%lu D=%lu "
                       "peak=%.6f\n", (unsigned long)speed,
                       (unsigned long)accel, (unsigned long)dist, peak);
                failures++;
            }
        }
    }

    printf("speed   moves  intervals  worst_abs_us  worst_rel_pct  "
           "rms_rel_pct  worst_cum_us  peak_speed\n");
    for (si = 0U; si < 6U; ++si) {
        timing_stat_t *st = &per_speed[si];
        double rms = (st->intervals > 0U) ?
                     sqrt(st->sum_rel_sq / (double)st->intervals) : 0.0;

        printf("%5lu %7llu %10llu %13.9f %14.9f %12.9f %13.9f %12.6f\n",
               (unsigned long)speeds[si],
               (unsigned long long)st->moves,
               (unsigned long long)st->intervals,
               st->worst_abs, st->worst_rel, rms, st->worst_cum,
               st->peak_speed);
        if ((st->worst_abs > 1.01) || (st->worst_rel >= 1.0) ||
            (rms >= 0.5) || (st->worst_cum > 1.0)) {
            failures++;
        }
    }
    if (total_steps != 4360509ULL) {
        printf("FAIL [timing_sweep] golden step total got=%llu "
               "expected=4360509\n",
               (unsigned long long)total_steps);
        failures++;
    }
    if (total_last_ticks != 14846441324ULL) {
        printf("FAIL [timing_sweep] golden tick total got=%llu "
               "expected=14846441324\n",
               (unsigned long long)total_last_ticks);
        failures++;
    }
    if (total_rise_ticks != 23541665085444ULL) {
        printf("FAIL [timing_sweep] golden rise tick total got=%llu "
               "expected=23541665085444\n",
               (unsigned long long)total_rise_ticks);
        failures++;
    }
    printf("timing_sweep moves=6000 status=%s failures=%d\n",
           (failures == 0) ? "PASS" : "FAIL", failures);
    return (failures == 0) ? 0 : 1;
}
