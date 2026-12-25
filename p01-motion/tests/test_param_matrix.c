#include "mock_hal.h"
#include "stepper_core.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static stepper_core_t core;
static int checks;
static int failures;

static void reset_all(void)
{
    mock_hal_reset();
    stepper_core_init(&core);
}

static void expect_set(const char *name, long long value, int ok,
                       long long after)
{
    char line[96];
    char reply[128];
    char expected[128];

    (void)snprintf(line, sizeof(line), "SET %s %lld", name, value);
    stepper_core_command(&core, line, reply, sizeof(reply));
    if (ok) {
        (void)snprintf(expected, sizeof(expected), "OK %s %lld", name,
                       value);
    } else {
        (void)snprintf(expected, sizeof(expected), "ERR RANGE %s", name);
    }
    checks++;
    if (strcmp(reply, expected) != 0) {
        failures++;
        printf("FAIL SET %s %lld reply='%s' expected='%s'\n", name, value,
               reply, expected);
        return;
    }

    (void)snprintf(line, sizeof(line), "GET %s", name);
    stepper_core_command(&core, line, reply, sizeof(reply));
    (void)snprintf(expected, sizeof(expected), "OK %s %lld", name, after);
    checks++;
    if (strcmp(reply, expected) != 0) {
        failures++;
        printf("FAIL GET %s after SET %s %lld reply='%s' expected='%s'\n",
               name, name, value, reply, expected);
    }
}

int main(void)
{
    uint32_t speed;
    uint32_t hs;
    int v;

    reset_all();
    expect_set("HOMESPEED", 1, 1, 1);
    expect_set("PULSE", 1, 1, 1);
    for (speed = 1U; speed <= 4000U; ++speed) {
        uint32_t q = 1000000U / speed;
        uint32_t maxp = (q - 1U) / 2U;

        if (maxp > 1000U) {
            maxp = 1000U;
        }
        expect_set("SPEED", (long long)speed, 1, (long long)speed);
        expect_set("PULSE", (long long)maxp, 1, (long long)maxp);
        expect_set("PULSE", (long long)maxp + 1, 0, (long long)maxp);
        expect_set("PULSE", 1, 1, 1);
    }

    reset_all();
    expect_set("SPEED", 1, 1, 1);
    expect_set("PULSE", 1, 1, 1);
    for (hs = 1U; hs <= 1000U; ++hs) {
        uint32_t q = 1000000U / hs;
        uint32_t maxp = (q - 1U) / 2U;

        if (maxp > 1000U) {
            maxp = 1000U;
        }
        expect_set("HOMESPEED", (long long)hs, 1, (long long)hs);
        expect_set("PULSE", (long long)maxp, 1, (long long)maxp);
        expect_set("PULSE", (long long)maxp + 1, 0, (long long)maxp);
        expect_set("PULSE", 1, 1, 1);
    }

    reset_all();
    expect_set("HOMESPEED", 1000, 1, 1000);
    expect_set("SPEED", 4000, 1, 4000);
    expect_set("PULSE", 124, 1, 124);
    expect_set("PULSE", 125, 0, 124);
    expect_set("PULSE", 499, 0, 124);

    reset_all();
    expect_set("SPEED", 100, 1, 100);
    expect_set("HOMESPEED", 1000, 1, 1000);
    expect_set("PULSE", 499, 1, 499);
    expect_set("PULSE", 500, 0, 499);

    for (v = -5; v <= 25; ++v) {
        int ok = (v == 1) || (v == 2) || (v == 4) || (v == 8) ||
                 (v == 16);
        reset_all();
        expect_set("MICROSTEP", (long long)v, ok, ok ? (long long)v : 16LL);
    }
    for (v = -2; v <= 3; ++v) {
        int ok = (v == 0) || (v == 1);
        reset_all();
        expect_set("DIRINV", (long long)v, ok, ok ? (long long)v : 0LL);
        reset_all();
        expect_set("DRYRUN", (long long)v, ok, ok ? (long long)v : 0LL);
        reset_all();
        expect_set("LIMITEN", (long long)v, ok, ok ? (long long)v : 1LL);
    }
    for (v = -3; v <= 3; ++v) {
        int ok = (v == -1) || (v == 1);
        reset_all();
        expect_set("HOMEDIR", (long long)v, ok, ok ? (long long)v : -1LL);
        reset_all();
        ok = (v == 0) || (v == 1);
        expect_set("LIMITPOL", (long long)v, ok, ok ? (long long)v : 0LL);
    }
    reset_all();
    expect_set("LATETHRESH", -1, 0, 10);
    expect_set("LATETHRESH", 0, 1, 0);
    expect_set("LATETHRESH", 1, 1, 1);
    expect_set("LATETHRESH", 10, 1, 10);
    expect_set("LATETHRESH", 1000000, 1, 1000000);
    expect_set("LATETHRESH", 1000001, 0, 1000000);

    printf("param_matrix checks=%d failures=%d\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
