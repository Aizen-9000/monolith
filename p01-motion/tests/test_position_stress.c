#include "mock_hal.h"
#include "stepper_core.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static stepper_core_t core;
static uint64_t rng_state = 0x0F1E2D3C4B5A6978ULL;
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

static int run_until_idle(void)
{
    uint64_t guard = 0U;

    while ((core.state == 1U || core.state == 2U || core.state == 3U ||
            core.state == 4U) && mock_hal_has_pending() &&
           guard < 10000000ULL) {
        mock_hal_advance_next();
        guard++;
    }
    return core.state == 0U;
}

static void fail(const char *where, uint32_t i, const char *detail)
{
    if (failures == 0) {
        printf("FAIL [%s] iteration=%lu %s pos=%ld steps=%llu state=%u "
               "faults=0x%02x\n", where, (unsigned long)i, detail,
               (long)core.position, (unsigned long long)core.step_count,
               (unsigned int)core.state, (unsigned int)core.faults);
    }
    failures++;
}

static int command(const char *line, char *reply, size_t reply_size)
{
    stepper_core_command(&core, line, reply, reply_size);
    return reply[0] != '\0';
}

static void check_equal(const char *where, uint32_t i, int64_t ref_pos,
                        uint64_t ref_steps)
{
    if ((core.position != (int32_t)ref_pos) ||
        (core.step_count != ref_steps)) {
        fail(where, i, "reference mismatch");
    }
}

static int homing_failure(uint32_t i, int64_t *ref_pos, uint64_t *ref_steps)
{
    char reply[128];
    uint64_t r0;
    uint64_t delta;

    mock_hal_set_limit(false);
    r0 = mock_hal_step_rise_count();
    (void)command("HOME", reply, sizeof(reply));
    if (strcmp(reply, "OK HOMING") != 0) {
        fail("home fail", i, "HOME not accepted");
        return 0;
    }
    (void)run_until_idle();
    if ((core.state != 5U) ||
        ((core.faults & STEPPER_FAULT_HOMING_FAILED) == 0U)) {
        fail("home fail", i, "wrong terminal state");
        return 0;
    }
    delta = mock_hal_step_rise_count() - r0;
    if (delta != 70000ULL) {
        fail("home fail", i, "wrong approach step count");
        return 0;
    }
    *ref_pos += -70000LL;
    *ref_steps += delta;
    check_equal("home fail", i, *ref_pos, *ref_steps);

    (void)command("MOVE 1", reply, sizeof(reply));
    if (strcmp(reply, "ERR POSITION") != 0) {
        fail("home fail", i, "motion not refused in FAULT");
        return 0;
    }
    check_equal("home fail", i, *ref_pos, *ref_steps);
    (void)command("CLEARFAULT", reply, sizeof(reply));
    if ((strcmp(reply, "OK") != 0) || (core.state != 0U) ||
        (core.faults != 0U)) {
        fail("home fail", i, "CLEARFAULT failed");
        return 0;
    }
    if (!core.position_valid) {
        stepper_core_force_valid(&core);
        *ref_pos = 0;
        check_equal("home fail revalidate", i, *ref_pos, *ref_steps);
    } else {
        fail("home fail", i, "CLEARFAULT left position valid");
        return 0;
    }
    return 1;
}

static int homing_success(uint32_t i, int64_t *ref_pos, uint64_t *ref_steps)
{
    char reply[128];
    const uint64_t k = 100ULL;
    const uint64_t backoff = 50ULL;
    uint64_t r0;
    uint64_t delta;
    uint64_t guard = 0U;
    bool asserted = false;
    bool released = false;

    mock_hal_set_limit(false);
    r0 = mock_hal_step_rise_count();
    (void)command("HOME", reply, sizeof(reply));
    if (strcmp(reply, "OK HOMING") != 0) {
        fail("home ok", i, "HOME not accepted");
        return 0;
    }
    while ((core.state == 1U || core.state == 2U || core.state == 3U ||
            core.state == 4U) && mock_hal_has_pending() &&
           guard < 10000000ULL) {
        uint64_t progressed;

        mock_hal_advance_next();
        guard++;
        progressed = mock_hal_step_rise_count() - r0;
        if (!asserted && (progressed >= k)) {
            mock_hal_set_limit(true);
            asserted = true;
        } else if (asserted && !released && (progressed >= (k + 2ULL))) {
            mock_hal_set_limit(false);
            released = true;
        }
    }
    if (core.state != 0U) {
        fail("home ok", i, "did not return to IDLE");
        return 0;
    }
    delta = mock_hal_step_rise_count() - r0;
    if (delta != (k + 1ULL + backoff)) {
        fail("home ok", i, "wrong total homing step count");
        return 0;
    }
    *ref_pos = 0;
    *ref_steps += delta;
    check_equal("home ok", i, *ref_pos, *ref_steps);
    return 1;
}


static int run_latency_cases(void)
{
    static const uint8_t kinds[] = {
        MOCK_CB_DIR, MOCK_CB_STEP_RISE, MOCK_CB_STEP_FALL
    };
    static const int targets[] = {
        1, -7, 20, -100, 5, 3, -2, 50, -1, 9, 12, -25
    };
    static const char *const setup[] = {
        "SET SPEED 1000", "SET ACCEL 10000", "SET PULSE 2",
        "SET DIRSETUP 1", "SET DIRHOLD 1", "SET LIMITEN 1"
    };
    char reply[128];
    int64_t ref_pos = 0;
    uint64_t ref_steps = 0U;
    int local_failures = 0;
    size_t i;

    mock_hal_reset();
    stepper_core_init(&core);
    mock_hal_set_record(false);
    for (i = 0U; i < (sizeof(setup) / sizeof(setup[0])); ++i) {
        stepper_core_command(&core, setup[i], reply, sizeof(reply));
        if (strncmp(reply, "OK ", 3U) != 0) {
            printf("FAIL [latency setup] cmd='%s' got='%s'\n", setup[i],
                   reply);
            return 1;
        }
    }

    for (i = 0U; i < (sizeof(targets) / sizeof(targets[0])); ++i) {
        char line[64];
        char expected[64];
        uint32_t delay = ((i & 1U) == 0U) ? 5U : 11U;
        uint8_t kind = kinds[i % 3U];
        int target = targets[i];
        int magnitude = (target < 0) ? -target : target;
        uint64_t r0 = mock_hal_step_rise_count();

        mock_hal_clear_latencies();
        if ((i % 4U) == 0U) {
            mock_hal_inject_kind_latency_every(kind, delay);
        } else {
            mock_hal_inject_kind_latency_next(kind, delay);
        }
        (void)snprintf(line, sizeof(line), "MOVE %d", target);
        (void)snprintf(expected, sizeof(expected), "OK MOVE %d", target);
        stepper_core_command(&core, line, reply, sizeof(reply));
        if (strcmp(reply, expected) != 0) {
            printf("FAIL [latency move] cmd='%s' got='%s'\n", line, reply);
            local_failures++;
            break;
        }
        if (!run_until_idle()) {
            printf("FAIL [latency move] cmd='%s' stuck state=%u faults=0x%02x\n",
                   line, (unsigned int)core.state, (unsigned int)core.faults);
            local_failures++;
            break;
        }
        if ((mock_hal_step_rise_count() - r0) != (uint64_t)magnitude) {
            printf("FAIL [latency move] cmd='%s' wrong rise count\n", line);
            local_failures++;
            break;
        }
        if ((core.faults & (STEPPER_FAULT_LIMIT_HIT |
                            STEPPER_FAULT_PULSE_TOO_SHORT |
                            STEPPER_FAULT_HOMING_FAILED)) != 0U) {
            printf("FAIL [latency move] cmd='%s' blocking faults=0x%02x\n",
                   line, (unsigned int)core.faults);
            local_failures++;
            break;
        }
        ref_pos += target;
        ref_steps += (uint64_t)magnitude;
        if ((core.position != (int32_t)ref_pos) ||
            (core.step_count != ref_steps)) {
            printf("FAIL [latency move] cmd='%s' position or steps mismatch\n",
                   line);
            local_failures++;
            break;
        }
    }
    mock_hal_clear_latencies();
    return local_failures;
}

int main(void)
{
    static const long long microsteps[] = {1, 2, 4, 8, 16};
    static const char *const param_commands[] = {
        "STATUS", "GET SPEED", "GET DIRINV", "GET MICROSTEP"
    };
    int64_t ref_pos = 0;
    uint64_t ref_steps = 0U;
    uint64_t accepted_moves = 0U;
    uint64_t zero_moves = 0U;
    uint64_t rejected_moves = 0U;
    uint64_t stop_commands = 0U;
    uint64_t home_success = 0U;
    uint64_t home_failure = 0U;
    uint64_t golden_steps;
    uint32_t i;

    mock_hal_reset();
    stepper_core_init(&core);
    mock_hal_set_record(false);
    {
        char reply[128];
        (void)command("SET SPEED 4000", reply, sizeof(reply));
        (void)command("SET ACCEL 100000", reply, sizeof(reply));
        (void)command("SET PULSE 1", reply, sizeof(reply));
        (void)command("SET DIRSETUP 1", reply, sizeof(reply));
        (void)command("SET DIRHOLD 1", reply, sizeof(reply));
        (void)command("SET HOMESPEED 1000", reply, sizeof(reply));
        (void)command("SET HOMEBACKOFF 50", reply, sizeof(reply));
        (void)command("SET HOMELIMIT 70000", reply, sizeof(reply));
        (void)command("SET HOMEDIR -1", reply, sizeof(reply));
        (void)command("SET LIMITEN 1", reply, sizeof(reply));
        mock_hal_set_limit(false);
    }

    for (i = 0U; i < 1000000U; ++i) {
        char line[64];
        char reply[128];
        uint64_t pick;

        if ((i % 5000U) == 0U) {
            long long dirinv = (long long)((i / 5000U) % 2U);
            long long micro = microsteps[(i / 5000U) % 5U];

            (void)snprintf(line, sizeof(line), "SET DIRINV %lld", dirinv);
            (void)command(line, reply, sizeof(reply));
            if (strncmp(reply, "OK DIRINV ", 10U) != 0) {
                fail("set dirinv", i, reply);
                break;
            }
            (void)snprintf(line, sizeof(line), "SET MICROSTEP %lld", micro);
            (void)command(line, reply, sizeof(reply));
            if (strncmp(reply, "OK MICROSTEP ", 13U) != 0) {
                fail("set microstep", i, reply);
                break;
            }
            check_equal("set param", i, ref_pos, ref_steps);
        }

        if ((i % 100000U) == 50000U) {
            if (((i / 100000U) % 2U) == 0U) {
                if (!homing_failure(i, &ref_pos, &ref_steps)) {
                    break;
                }
                home_failure++;
            } else {
                if (!homing_success(i, &ref_pos, &ref_steps)) {
                    break;
                }
                home_success++;
            }
            if (failures != 0) {
                break;
            }
            continue;
        }

        pick = rnd64() % 1000U;
        if (pick < 5U) {
            int target = (int)(rnd64() % 20U) + 1;
            uint64_t r0;
            uint64_t delta;

            if ((rnd64() & 1ULL) == 0ULL) {
                target = -target;
            }
            (void)snprintf(line, sizeof(line), "MOVE %d", target);
            (void)command(line, reply, sizeof(reply));
            if (strncmp(reply, "OK MOVE ", 8U) != 0) {
                fail("stop setup", i, reply);
                break;
            }
            r0 = mock_hal_step_rise_count();
            mock_hal_advance_us((uint32_t)(rnd64() % 10000U));
            (void)command("STOP", reply, sizeof(reply));
            if ((strcmp(reply, "OK STOPPING") != 0) &&
                (strcmp(reply, "OK IDLE") != 0)) {
                fail("STOP", i, reply);
                break;
            }
            if (!run_until_idle()) {
                fail("STOP", i, "did not return to IDLE");
                break;
            }
            delta = mock_hal_step_rise_count() - r0;
            ref_pos += (target > 0) ? (int64_t)delta : -(int64_t)delta;
            ref_steps += delta;
            stop_commands++;
            check_equal("STOP", i, ref_pos, ref_steps);
            if (failures != 0) {
                break;
            }
        } else if (pick < 30U) {
            (void)command("MOVE 0", reply, sizeof(reply));
            if (strcmp(reply, "OK MOVE 0") != 0) {
                fail("MOVE 0", i, reply);
                break;
            }
            zero_moves++;
            check_equal("MOVE 0", i, ref_pos, ref_steps);
        } else if (pick < 45U) {
            int target = ((rnd64() & 1ULL) != 0ULL) ? 1000001 : -1000001;

            (void)snprintf(line, sizeof(line), "MOVE %d", target);
            (void)command(line, reply, sizeof(reply));
            if (strcmp(reply, "ERR RANGE") != 0) {
                fail("MOVE reject", i, reply);
                break;
            }
            rejected_moves++;
            check_equal("MOVE reject", i, ref_pos, ref_steps);
        } else if (pick < 55U) {
            const char *cmd = param_commands[(size_t)(rnd64() % 4U)];
            (void)command(cmd, reply, sizeof(reply));
            if (strncmp(reply, "OK", 2U) != 0 &&
                strncmp(reply, "STATUS ", 7U) != 0) {
                fail("query", i, reply);
                break;
            }
            check_equal("query", i, ref_pos, ref_steps);
        } else {
            int magnitude = (int)(rnd64() % 10U) + 1;
            int target = (((rnd64() & 1ULL) != 0ULL) ? magnitude : -magnitude);
            uint64_t r0 = mock_hal_step_rise_count();
            uint64_t delta;

            (void)snprintf(line, sizeof(line), "MOVE %d", target);
            (void)command(line, reply, sizeof(reply));
            if (strncmp(reply, "OK MOVE ", 8U) != 0) {
                fail("MOVE", i, reply);
                break;
            }
            if (!run_until_idle()) {
                fail("MOVE", i, "did not return to IDLE");
                break;
            }
            delta = mock_hal_step_rise_count() - r0;
            if (delta != (uint64_t)magnitude) {
                fail("MOVE", i, "rise count mismatch");
                break;
            }
            ref_pos += target;
            ref_steps += delta;
            accepted_moves++;
            check_equal("MOVE", i, ref_pos, ref_steps);
            if (failures != 0) {
                break;
            }
        }
    }

    if ((core.faults & (STEPPER_FAULT_LIMIT_HIT |
                        STEPPER_FAULT_PULSE_TOO_SHORT |
                        STEPPER_FAULT_HOMING_FAILED)) != 0U) {
        fail("final", i, "blocking fault set");
    }
    if (core.state != 0U) {
        fail("final", i, "not IDLE");
    }
    check_equal("final", i, ref_pos, ref_steps);
    if (core.step_count != 5554518ULL) {
        fail("final", i, "golden step total");
    }
    /* Ten HOME commands (5 success, 5 failure) each seed the filter and take
       one distinct second sample at t+1 us before homing starts, shifting the
       final tick by 10*1=10 us: 13816216803+10=13816216813. Moves accept their
       scheduled rise sample without shifting, and homing step counts stay
       151/70000, so steps remain 5554518. */
    if (mock_hal_now_us64() != 13816216813ULL) {
        fail("final", i, "golden tick total");
    }
    golden_steps = core.step_count;
    failures += run_latency_cases();
    printf("position_stress commands=%lu moves=%llu zero=%llu rejected=%llu "
           "stops=%llu home_ok=%llu home_fail=%llu steps=%llu "
           "failures=%d\n",
           (unsigned long)i, (unsigned long long)accepted_moves,
           (unsigned long long)zero_moves, (unsigned long long)rejected_moves,
           (unsigned long long)stop_commands,
           (unsigned long long)home_success,
           (unsigned long long)home_failure,
           (unsigned long long)golden_steps, failures);
    return (failures == 0) ? 0 : 1;
}
