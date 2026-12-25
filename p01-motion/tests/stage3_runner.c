#include "mock_hal.h"
#include "stepper_core.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

/*
 * Zero-latency reference oracle only: the reference timing model assumes exact
 * scheduled ticks and does not model injected callback dispatch latency or
 * modeled pin-write delay. Latency coverage lives in
 * tests/test_latency_limit.c and the latency runs in the regression tests.
 */
static stepper_core_t core;

static int run_set(const char *name, unsigned long value)
{
    char cmd[96];
    char reply[128];

    (void)snprintf(cmd, sizeof(cmd), "SET %s %lu", name, value);
    stepper_core_command(&core, cmd, reply, sizeof(reply));
    if (strncmp(reply, "OK ", 3) != 0) {
        fprintf(stderr, "SET failed: %s -> %s\n", cmd, reply);
        return 0;
    }
    return 1;
}

static int run_move(unsigned long dist)
{
    char cmd[96];
    char reply[128];

    (void)snprintf(cmd, sizeof(cmd), "MOVE %lu", dist);
    stepper_core_command(&core, cmd, reply, sizeof(reply));
    if (strncmp(reply, "OK ", 3) != 0) {
        fprintf(stderr, "MOVE failed: %s -> %s\n", cmd, reply);
        return 0;
    }
    return 1;
}

int main(void)
{
    char line[256];
    unsigned long move_id = 0U;

    while (fgets(line, sizeof(line), stdin) != NULL) {
        char mode = '\0';
        unsigned long speed = 0U;
        unsigned long accel = 0U;
        unsigned long dist = 0U;
        const mock_edge_t *edges;
        size_t edge_count;
        size_t i;
        uint64_t guard = 0U;

        if (sscanf(line, " %c %lu %lu %lu", &mode, &speed, &accel, &dist) != 4) {
            continue;
        }
        if ((mode != 'F') && (mode != 'L')) {
            fprintf(stderr, "bad mode '%c'\n", mode);
            return 1;
        }

        mock_hal_reset();
        stepper_core_init(&core);
        if (mode == 'L') {
            mock_hal_set_record(false);
        }

        if (!run_set("SPEED", speed) ||
            !run_set("ACCEL", accel) ||
            !run_set("PULSE", 2UL) ||
            !run_set("DIRINV", 1UL) ||
            !run_move(dist)) {
            return 1;
        }

        while ((core.state != 0U) && mock_hal_has_pending() &&
               (guard < 200000000ULL)) {
            mock_hal_advance_next();
            guard++;
        }
        if (core.state != 0U) {
            fprintf(stderr, "move %lu did not finish (state=%u)\n",
                    move_id + 1U, (unsigned int)core.state);
            return 1;
        }
        move_id++;

        if (mode == 'F') {
            printf("M %lu\n", move_id);
            edges = mock_hal_edges();
            edge_count = mock_hal_edge_count();
            for (i = 0U; i < edge_count; ++i) {
                if ((edges[i].pin == 0U) && (edges[i].level == 1U)) {
                    printf("T %llu\n",
                           (unsigned long long)edges[i].time_us);
                }
            }
        }
        printf("E %lu %llu %llu\n", move_id,
               (unsigned long long)mock_hal_step_rise_count(),
               (unsigned long long)mock_hal_last_step_rise_us64());
    }
    printf("DONE\n");
    return 0;
}
