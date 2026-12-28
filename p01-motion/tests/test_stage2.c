#include "mock_hal.h"
#include "stepper_core.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

enum {
    TEST_IDLE = 0,
    TEST_ACCEL = 1,
    TEST_CRUISE = 2,
    TEST_DECEL = 3,
    TEST_HOMING = 4,
    TEST_FAULT = 5
};

#define MAX_RISES 200000U
#define MAX_EVENTS 50000000ULL

static stepper_core_t core;
static char reply[256];
static uint64_t rng_state = 0x9e3779b97f4a7c15ULL;
static int checks;
static int failures;
static uint64_t rises[MAX_RISES];

static uint64_t rnd64(void)
{
    uint64_t x = rng_state;

    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    rng_state = x;
    return x * 2685821657736338717ULL;
}

static uint32_t rnd_range(uint32_t limit)
{
    return (uint32_t)(rnd64() % (uint64_t)limit);
}

static void fail_detail(const char *test, const char *detail)
{
    failures++;
    printf("FAIL [%s] %s\n", test, detail);
}

static void check(int condition, const char *test, const char *detail)
{
    checks++;
    if (!condition) {
        fail_detail(test, detail);
    }
}

static void check_i64(int condition, const char *test, const char *detail,
                      long long got, long long expected)
{
    checks++;
    if (!condition) {
        failures++;
        printf("FAIL [%s] %s got=%lld expected=%lld\n",
               test, detail, got, expected);
    }
}

static int is_motion(uint8_t state)
{
    return (state == TEST_ACCEL) || (state == TEST_CRUISE) ||
           (state == TEST_DECEL) || (state == TEST_HOMING);
}

static void reset_all(void)
{
    mock_hal_reset();
    stepper_core_init(&core);
    mock_hal_clear_edges();
}

static int send_expect(const char *line, const char *expected,
                       const char *test)
{
    stepper_core_command(&core, line, reply, sizeof(reply));
    checks++;
    if (strcmp(reply, expected) != 0) {
        failures++;
        printf("FAIL [%s] cmd='%s' got='%s' expected='%s'\n",
               test, line, reply, expected);
        return 0;
    }
    return 1;
}

static void send_cmd(const char *line)
{
    stepper_core_command(&core, line, reply, sizeof(reply));
}

static int set_ok(const char *name, long long value)
{
    char line[96];
    char expected[96];

    (void)snprintf(line, sizeof(line), "SET %s %lld", name, value);
    (void)snprintf(expected, sizeof(expected), "OK %s %lld", name, value);
    return send_expect(line, expected, "SET");
}

static int get_expect(const char *name, long long value, const char *test)
{
    char line[96];
    char expected[96];

    (void)snprintf(line, sizeof(line), "GET %s", name);
    (void)snprintf(expected, sizeof(expected), "OK %s %lld", name, value);
    return send_expect(line, expected, test);
}

static uint8_t run_events(void)
{
    uint64_t events = 0U;

    while (is_motion(core.state) && mock_hal_has_pending() &&
           (events < MAX_EVENTS)) {
        mock_hal_advance_next();
        events++;
    }
    return core.state;
}

static int run_until_idle(void)
{
    return run_events() == TEST_IDLE;
}

static size_t count_step_rises(void)
{
    size_t i;
    size_t count = 0U;
    const mock_edge_t *edges = mock_hal_edges();
    size_t n = mock_hal_edge_count();

    for (i = 0U; i < n; ++i) {
        if ((edges[i].pin == 0U) && (edges[i].level == 1U)) {
            count++;
        }
    }
    return count;
}

static size_t count_dir_edges(void)
{
    return mock_hal_dir_edges();
}

static size_t collect_rises(void)
{
    size_t i;
    size_t n = 0U;
    const mock_edge_t *edges = mock_hal_edges();
    size_t edge_count = mock_hal_edge_count();

    for (i = 0U; i < edge_count; ++i) {
        if ((edges[i].pin == 0U) && (edges[i].level == 1U)) {
            if (n < MAX_RISES) {
                rises[n] = edges[i].time_us;
            }
            n++;
        }
    }
    return n;
}

static int last_step_rise_time(uint64_t *out)
{
    size_t i;
    const mock_edge_t *edges = mock_hal_edges();
    size_t n = mock_hal_edge_count();

    for (i = n; i > 0U; --i) {
        if ((edges[i - 1U].pin == 0U) && (edges[i - 1U].level == 1U)) {
            *out = edges[i - 1U].time_us;
            return 1;
        }
    }
    return 0;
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

static int first_step_rise_after(uint64_t start, uint64_t *out)
{
    size_t i;
    const mock_edge_t *edges = mock_hal_edges();
    size_t n = mock_hal_edge_count();

    for (i = 0U; i < n; ++i) {
        if ((edges[i].pin == 0U) && (edges[i].level == 1U) &&
            (edges[i].time_us > start)) {
            *out = edges[i].time_us;
            return 1;
        }
    }
    return 0;
}

static void check_pulse_timing(uint32_t pulse, uint32_t dir_setup,
                               uint32_t dir_hold, const char *test)
{
    size_t i;
    size_t nr;
    size_t violations = 0U;
    size_t dir_violations = 0U;
    int step_level = 0;
    int have_rise = 0;
    int have_fall = 0;
    uint64_t rise_time = 0U;
    uint64_t fall_time = 0U;
    const mock_edge_t *edges = mock_hal_edges();
    size_t n = mock_hal_edge_count();

    nr = collect_rises();
    if (nr > MAX_RISES) {
        fail_detail(test, "rise buffer overflow");
        return;
    }

    for (i = 0U; i < n; ++i) {
        if (edges[i].pin != 0U) {
            continue;
        }
        if (edges[i].level == 1U) {
            if (step_level != 0) {
                violations++;
            }
            if (have_fall) {
                uint64_t low = edges[i].time_us - fall_time;
                if ((low < pulse) || (low < 1U)) {
                    violations++;
                }
            }
            rise_time = edges[i].time_us;
            have_rise = 1;
            step_level = 1;
        } else {
            if (step_level != 1) {
                violations++;
            }
            if (have_rise) {
                uint64_t high = edges[i].time_us - rise_time;
                if ((high < pulse) || (high < 1U)) {
                    violations++;
                }
            }
            fall_time = edges[i].time_us;
            have_fall = 1;
            step_level = 0;
        }
    }
    if (step_level != 0) {
        violations++;
    }

    for (i = 0U; i < n; ++i) {
        size_t lo = 0U;
        size_t hi = nr;
        uint64_t t;

        if (edges[i].pin != 1U) {
            continue;
        }
        t = edges[i].time_us;
        while (lo < hi) {
            size_t mid = lo + ((hi - lo) / 2U);
            if (rises[mid] < t) {
                lo = mid + 1U;
            } else {
                hi = mid;
            }
        }
        if (lo > 0U) {
            uint64_t hold = t - rises[lo - 1U];
            if (hold < dir_hold) {
                dir_violations++;
            }
        }
        if (lo < nr) {
            uint64_t setup = rises[lo] - t;
            if (setup < dir_setup) {
                dir_violations++;
            }
        } else {
            dir_violations++;
        }
    }

    checks++;
    if (violations != 0U) {
        failures++;
        printf("FAIL [%s] pulse width violations=%llu\n", test,
               (unsigned long long)violations);
    }
    checks++;
    if (dir_violations != 0U) {
        failures++;
        printf("FAIL [%s] DIR timing violations=%llu\n", test,
               (unsigned long long)dir_violations);
    }
}

static void analyze_peak(size_t n, double *peak_speed, double *peak_accel)
{
    static double v10[MAX_RISES];
    size_t i;

    *peak_speed = 0.0;
    *peak_accel = 0.0;
    for (i = 1U; i < n; ++i) {
        double dt = (double)(rises[i] - rises[i - 1U]);
        if (dt > 0.0) {
            double speed = 1000000.0 / dt;
            if (speed > *peak_speed) {
                *peak_speed = speed;
            }
        }
    }
    if (n < 21U) {
        return;
    }
    for (i = 10U; i < n; ++i) {
        double dt = (double)(rises[i] - rises[i - 10U]);
        v10[i] = (dt > 0.0) ? (10000000.0 / dt) : 0.0;
    }
    for (i = 20U; i < n; ++i) {
        double dv = v10[i] - v10[i - 10U];
        double mid_dt_us = (double)(rises[i] - rises[i - 20U]) / 2.0;
        if (mid_dt_us > 0.0) {
            double accel = fabs(dv / (mid_dt_us / 1000000.0));
            if (accel > *peak_accel) {
                *peak_accel = accel;
            }
        }
    }
}

static void test_exact_targets(void)
{
    static const int targets[] = {
        0, 1, -1, 2, -2, 3, -3, 7, -7, 100, -100, 1000, -1000, 10000, -10000
    };
    size_t i;
    int64_t ref_pos = 0;

    reset_all();
    for (i = 0U; i < (sizeof(targets) / sizeof(targets[0])); ++i) {
        char line[64];
        char expected[64];
        int target = targets[i];
        uint64_t before_steps = core.step_count;

        mock_hal_clear_edges();
        (void)snprintf(line, sizeof(line), "MOVE %d", target);
        (void)snprintf(expected, sizeof(expected), "OK MOVE %d", target);
        (void)send_expect(line, expected, "exact targets");
        if (target == 0) {
            check(core.state == TEST_IDLE, "exact targets", "zero move not idle");
            check_i64(core.position == ref_pos, "exact targets",
                      "zero move position", core.position, ref_pos);
            check(core.step_count == before_steps, "exact targets",
                  "zero move changed step count");
            check(count_step_rises() == 0U, "exact targets",
                  "zero move emitted edges");
        } else {
            int magnitude = (target < 0) ? -target : target;
            size_t emitted;
            check(run_until_idle(), "exact targets", "move did not finish");
            emitted = count_step_rises();
            ref_pos += target;
            check_i64(core.position == ref_pos, "exact targets",
                      "position", core.position, ref_pos);
            check(core.step_count == (before_steps + (uint64_t)magnitude),
                  "exact targets", "step count mismatch");
            check_i64(emitted == (size_t)magnitude, "exact targets",
                      "emitted rises", (long long)emitted, magnitude);
        }
    }

    reset_all();
    (void)set_ok("SPEED", 4000);
    (void)set_ok("ACCEL", 100000);
    (void)set_ok("PULSE", 1);
    (void)set_ok("DRYRUN", 1);
    check(stepper_core_force_valid(&core) == STEPPER_RESULT_OK_FORCEVALID,
          "exact targets", "dry-run revalidation failed");
    mock_hal_clear_edges();
    (void)send_expect("MOVE 1000000", "OK MOVE 1000000", "exact targets");
    check(run_until_idle(), "exact targets", "max move did not finish");
    check_i64(core.position == 1000000, "exact targets",
              "max move position", core.position, 1000000);
    check(core.step_count == 1000000U, "exact targets",
          "max move step count");
    check(mock_hal_edge_count() == 0U, "exact targets",
          "dry-run max move emitted edges");
}

static void test_pulse_and_dir(void)
{
    size_t i;
    int64_t ref_pos = 0;
    uint64_t total_steps = 0U;

    reset_all();
    (void)set_ok("SPEED", 4000);
    (void)set_ok("ACCEL", 100000);
    (void)set_ok("PULSE", 1);
    (void)set_ok("DIRSETUP", 3);
    (void)set_ok("DIRHOLD", 5);
    mock_hal_clear_edges();

    for (i = 0U; i < 200U; ++i) {
        char line[64];
        char expected[64];
        int dist = 1 + (int)rnd_range(300U);
        int target = ((i % 2U) == 0U) ? dist : -dist;

        (void)snprintf(line, sizeof(line), "MOVE %d", target);
        (void)snprintf(expected, sizeof(expected), "OK MOVE %d", target);
        (void)send_expect(line, expected, "pulse/dir");
        check(run_until_idle(), "pulse/dir", "move did not finish");
        ref_pos += target;
        total_steps += (uint64_t)dist;
        check_i64(core.position == ref_pos, "pulse/dir",
                  "position", core.position, ref_pos);
    }
    check(core.step_count == total_steps, "pulse/dir", "step count mismatch");
    check_i64(count_step_rises() == (size_t)total_steps, "pulse/dir",
              "recorded rises", (long long)count_step_rises(),
              (long long)total_steps);
    check(count_dir_edges() >= 199U, "pulse/dir", "reversals not tested");
    check_pulse_timing(1U, 3U, 5U, "pulse/dir");
}

static void test_zero_length(void)
{
    int32_t before_pos;
    uint64_t before_steps;
    uint32_t before_interval;
    uint8_t before_faults;
    uint8_t before_dir;

    reset_all();
    (void)send_expect("MOVE 25", "OK MOVE 25", "zero length");
    check(run_until_idle(), "zero length", "setup move did not finish");
    before_pos = core.position;
    before_steps = core.step_count;
    before_interval = core.last_interval_us;
    before_faults = core.faults;
    before_dir = mock_hal_dir_level();
    mock_hal_clear_edges();

    (void)send_expect("MOVE 0", "OK MOVE 0", "zero length");
    check(core.state == TEST_IDLE, "zero length", "not idle");
    check(mock_hal_edge_count() == 0U, "zero length", "emitted edges");
    check_i64(core.position == before_pos, "zero length",
              "position changed", core.position, before_pos);
    check(core.step_count == before_steps, "zero length", "steps changed");
    check(core.last_interval_us == before_interval, "zero length",
          "last interval changed");
    check(core.faults == before_faults, "zero length", "fault changed");
    check(mock_hal_dir_level() == before_dir, "zero length", "DIR changed");
}

static void test_reversal(void)
{
    uint64_t prev_last_rise = 0U;
    uint64_t dir_time = 0U;
    uint64_t first_rise = 0U;
    uint8_t dir_level = 0U;

    reset_all();
    (void)set_ok("SPEED", 500);
    (void)set_ok("ACCEL", 1000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("DIRSETUP", 5);
    (void)set_ok("DIRHOLD", 7);

    mock_hal_clear_edges();
    (void)send_expect("MOVE 100", "OK MOVE 100", "reversal");
    check(run_until_idle(), "reversal", "first move did not finish");
    check(last_step_rise_time(&prev_last_rise), "reversal",
          "missing first move rise");

    mock_hal_clear_edges();
    (void)send_expect("MOVE -100", "OK MOVE -100", "reversal");
    check(run_until_idle(), "reversal", "second move did not finish");
    check(first_dir_edge(&dir_time, &dir_level), "reversal",
          "missing DIR edge on reversal");
    check(dir_level == 0U, "reversal", "DIR level wrong");
    check_i64((dir_time - prev_last_rise) >= 7U, "reversal",
              "DIR hold", (long long)(dir_time - prev_last_rise), 7);
    check(first_step_rise_after(dir_time, &first_rise), "reversal",
          "missing rise after DIR");
    check_i64((first_rise - dir_time) >= 5U, "reversal",
              "DIR setup", (long long)(first_rise - dir_time), 5);
    check_i64(core.position == 0, "reversal", "position", core.position, 0);
    check(core.step_count == 200U, "reversal", "step count");
    check(count_step_rises() == 100U, "reversal", "second move rises");

    mock_hal_clear_edges();
    (void)send_expect("MOVE -50", "OK MOVE -50", "reversal");
    check(run_until_idle(), "reversal", "same-direction move did not finish");
    check(count_dir_edges() == 0U, "reversal",
          "same-direction move changed DIR");
    check_i64(core.position == -50, "reversal", "position", core.position, -50);
}

static void test_busy_and_stop(void)
{
    int32_t stopped_pos;
    int32_t pos_at_stop;
    size_t rises_at_stop;

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    mock_hal_clear_edges();
    (void)send_expect("MOVE 10000", "OK MOVE 10000", "busy");
    mock_hal_advance_us(500000U);
    check(is_motion(core.state), "busy", "move not active");
    (void)send_expect("MOVE -10", "ERR BUSY", "busy");
    check((core.faults & STEPPER_FAULT_MOVE_REJECTED) != 0U, "busy",
          "MOVE_REJECTED not set");
    (void)send_expect("HOME", "ERR BUSY", "busy");
    check((core.faults & STEPPER_FAULT_MOVE_REJECTED) != 0U, "busy",
          "HOME rejection did not set MOVE_REJECTED");
    check(run_until_idle(), "busy", "original move did not finish");
    check_i64(core.position == 10000, "busy", "position", core.position, 10000);
    check(core.step_count == 10000U, "busy", "step count");
    check(core.faults == STEPPER_FAULT_MOVE_REJECTED, "busy",
          "unexpected faults");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    mock_hal_clear_edges();
    (void)send_expect("MOVE 10000", "OK MOVE 10000", "stop");
    mock_hal_advance_us(500000U);
    pos_at_stop = core.position;
    rises_at_stop = count_step_rises();
    check(pos_at_stop > 0, "stop", "no steps before STOP");
    (void)send_expect("STOP", "OK STOPPING", "stop");
    check(run_until_idle(), "stop", "stop deceleration did not finish");
    stopped_pos = core.position;
    check_i64(stopped_pos > pos_at_stop, "stop", "no deceleration steps",
              stopped_pos, pos_at_stop);
    check_i64(stopped_pos < 10000, "stop", "stop did not abandon target",
              stopped_pos, 10000);
    check(core.step_count == (uint64_t)count_step_rises(), "stop",
          "step count does not match rises");
    check_i64((size_t)stopped_pos == count_step_rises(), "stop",
              "position does not match rises", stopped_pos,
              (long long)count_step_rises());
    check(count_step_rises() >= rises_at_stop, "stop", "rise count decreased");
    (void)send_expect("MOVE 10", "OK MOVE 10", "stop");
    check(run_until_idle(), "stop", "post-stop move did not finish");
    check_i64(core.position == (stopped_pos + 10), "stop",
              "post-stop position", core.position, stopped_pos + 10);
}

static void run_homing_with_limit_profile(int keep_asserted_at_end,
                                          const char *test)
{
    int released = 0;
    int triggered = 0;
    int released_for_backoff = 0;
    uint64_t guard = 0U;
    size_t rises_now;

    reset_all();
    (void)set_ok("SPEED", 4000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 1);
    (void)set_ok("HOMESPEED", 1000);
    (void)set_ok("HOMEBACKOFF", 20);
    (void)set_ok("HOMELIMIT", 70000);
    (void)set_ok("HOMEDIR", -1);
    mock_hal_set_limit(true);
    mock_hal_clear_edges();
    (void)send_expect("HOME", "OK HOMING", test);

    while (is_motion(core.state) && mock_hal_has_pending() &&
           (guard < 2000000U)) {
        mock_hal_advance_next();
        guard++;
        rises_now = count_step_rises();
        if ((released == 0) && (rises_now >= 5U)) {
            mock_hal_set_limit(false);
            released = 1;
        }
        if ((released != 0) && (triggered == 0) && (rises_now >= 40U)) {
            mock_hal_set_limit(true);
            triggered = 1;
        }
        if ((triggered != 0) && (released_for_backoff == 0) &&
            (rises_now >= 45U)) {
            if (keep_asserted_at_end == 0) {
                mock_hal_set_limit(false);
            }
            released_for_backoff = 1;
        }
    }
    check(guard < 2000000U, test, "homing event guard exceeded");
}

static void test_homing_success(void)
{
    uint64_t steps;

    run_homing_with_limit_profile(0, "homing success");
    check(core.state == TEST_IDLE, "homing success", "not idle");
    check(core.faults == 0U, "homing success", "fault set");
    check_i64(core.position == 0, "homing success", "position",
              core.position, 0);
    steps = core.step_count;
    check(steps > 0U, "homing success", "no steps");
    check(core.step_count == (uint64_t)count_step_rises(), "homing success",
          "step count mismatch");
}

static void test_homing_failures(void)
{
    reset_all();
    (void)set_ok("HOMESPEED", 1000);
    (void)set_ok("HOMELIMIT", 70000);
    (void)set_ok("HOMEBACKOFF", 20);
    (void)set_ok("PULSE", 1);
    mock_hal_set_limit(false);
    mock_hal_clear_edges();
    (void)send_expect("HOME", "OK HOMING", "homing failure");
    check(run_events() == TEST_FAULT, "homing failure", "not FAULT");
    check(core.faults == STEPPER_FAULT_HOMING_FAILED, "homing failure",
          "wrong faults");
    check_i64(core.position == -70000, "homing failure", "position",
              core.position, -70000);
    check(core.step_count == 70000U, "homing failure", "step count");
    (void)send_expect("MOVE 1", "ERR POSITION", "homing failure");
    check(core.faults == (STEPPER_FAULT_HOMING_FAILED |
                          STEPPER_FAULT_MOVE_REJECTED), "homing failure",
          "MOVE_REJECTED not set");
    (void)send_expect("CLEARFAULT", "OK", "homing failure");
    check(core.state == TEST_IDLE, "homing failure", "clear did not idle");
    check(core.faults == 0U, "homing failure", "clear did not clear faults");
    check(!core.position_valid, "homing failure", "position left valid");
    (void)send_expect("MOVE 1", "ERR POSITION", "homing failure");
    check(core.state == TEST_IDLE, "homing failure",
          "post-clear rejected move left idle");
    check_i64(core.position == -70000, "homing failure",
              "post-clear position", core.position, -70000);

    reset_all();
    (void)set_ok("HOMEBACKOFF", 0);
    mock_hal_set_limit(true);
    (void)send_expect("HOME", "OK HOMING", "homing failure");
    check(core.state == TEST_HOMING, "homing failure",
          "zero backoff not waiting for debounce");
    check(run_events() == TEST_FAULT, "homing failure",
          "zero backoff not FAULT");
    check(core.faults == STEPPER_FAULT_HOMING_FAILED, "homing failure",
          "zero backoff wrong faults");
    check_i64(core.position == 0, "homing failure", "zero backoff position",
              core.position, 0);
    check(core.step_count == 0U, "homing failure", "zero backoff steps");

    run_homing_with_limit_profile(1, "homing failure");
    check(core.state == TEST_FAULT, "homing failure",
          "asserted final backoff not FAULT");
    check(core.faults == STEPPER_FAULT_HOMING_FAILED, "homing failure",
          "final backoff wrong faults");
    check(core.position != 0, "homing failure",
          "failed homing zeroed position");
}

static void test_random_position(void)
{
    int64_t ref_pos = 0;
    uint64_t ref_steps = 0U;
    uint32_t i;

    reset_all();
    (void)set_ok("SPEED", 4000);
    (void)set_ok("ACCEL", 100000);
    (void)set_ok("PULSE", 1);
    (void)set_ok("DRYRUN", 1);
    check(stepper_core_force_valid(&core) == STEPPER_RESULT_OK_FORCEVALID,
          "random position", "dry-run revalidation failed");
    mock_hal_clear_edges();

    for (i = 0U; i < 1000000U; ++i) {
        char line[64];
        uint64_t pick = rnd64() % 100U;
        int target;
        int64_t new_pos;

        if (pick < 90U) {
            target = (int)rnd_range(41U) - 20;
        } else if (pick < 95U) {
            target = 0;
        } else {
            target = ((rnd64() & 1ULL) != 0ULL) ? 1000001 : -1000001;
        }
        (void)snprintf(line, sizeof(line), "MOVE %d", target);
        send_cmd(line);

        if ((target > 1000000) || (target < -1000000)) {
            if (strcmp(reply, "ERR RANGE") != 0) {
                checks++;
                fail_detail("random position", "oversize move not rejected");
                break;
            }
            continue;
        }
        new_pos = ref_pos + (int64_t)target;
        if ((new_pos < (int64_t)INT32_MIN) ||
            (new_pos > (int64_t)INT32_MAX)) {
            if (strcmp(reply, "ERR RANGE") != 0) {
                checks++;
                fail_detail("random position", "overflow move not rejected");
                break;
            }
            continue;
        }
        if (target == 0) {
            if (strcmp(reply, "OK MOVE 0") != 0) {
                checks++;
                fail_detail("random position", "zero move rejected");
                break;
            }
            continue;
        }
        if (strncmp(reply, "OK MOVE ", 8U) != 0) {
            checks++;
            fail_detail("random position", "valid move rejected");
            break;
        }
        ref_pos = new_pos;
        ref_steps += (uint64_t)((target < 0) ? -target : target);
        if (!run_until_idle()) {
            checks++;
            fail_detail("random position", "move did not finish");
            break;
        }
        if ((core.position != (int32_t)ref_pos) ||
            (core.step_count != ref_steps)) {
            checks++;
            failures++;
            printf("FAIL [random position] iteration=%lu pos=%ld ref=%lld "
                   "steps=%llu ref_steps=%llu\n",
                   (unsigned long)i, (long)core.position,
                   (long long)ref_pos,
                   (unsigned long long)core.step_count,
                   (unsigned long long)ref_steps);
            break;
        }
    }
    checks++;
    check_i64(core.position == (int32_t)ref_pos, "random position",
              "final position", core.position, ref_pos);
    check(core.step_count == ref_steps, "random position",
          "final step count");
    check((core.faults & (STEPPER_FAULT_LIMIT_HIT |
                          STEPPER_FAULT_PULSE_TOO_SHORT |
                          STEPPER_FAULT_HOMING_FAILED)) == 0U,
          "random position", "blocking fault set");
}

static long long default_value(const char *name)
{
    if (strcmp(name, "SPEED") == 0) return 200;
    if (strcmp(name, "ACCEL") == 0) return 400;
    if (strcmp(name, "PULSE") == 0) return 10;
    if (strcmp(name, "DIRSETUP") == 0) return 2;
    if (strcmp(name, "DIRHOLD") == 0) return 2;
    if (strcmp(name, "DIRINV") == 0) return 0;
    if (strcmp(name, "MICROSTEP") == 0) return 16;
    if (strcmp(name, "DRYRUN") == 0) return 0;
    if (strcmp(name, "HOMESPEED") == 0) return 1000;
    if (strcmp(name, "HOMEBACKOFF") == 0) return 50;
    if (strcmp(name, "HOMELIMIT") == 0) return 70000;
    if (strcmp(name, "HOMEDIR") == 0) return -1;
    if (strcmp(name, "LIMITEN") == 0) return 1;
    if (strcmp(name, "LATETHRESH") == 0) return 10;
    if (strcmp(name, "LIMITPOL") == 0) return 0;
    return 0;
}

static void test_param_rejection(void)
{
    static const struct {
        const char *name;
        long long min;
        long long max;
    } cases[] = {
        {"SPEED", 1, 4000},
        {"ACCEL", 1, 100000},
        {"PULSE", 1, 1000},
        {"DIRSETUP", 1, 1000},
        {"DIRHOLD", 1, 1000},
        {"DIRINV", 0, 1},
        {"MICROSTEP", 1, 16},
        {"DRYRUN", 0, 1},
        {"HOMESPEED", 1, 1000},
        {"HOMEBACKOFF", 0, 100000},
        {"HOMELIMIT", 70000, 1000000},
        {"HOMEDIR", -1, 1},
        {"LIMITEN", 0, 1},
        {"LATETHRESH", 0, 1000000},
        {"LIMITPOL", 0, 1}
    };
    size_t i;
    char line[96];
    char expected[96];
    long long def;
    static const struct {
        const char *name;
        long long value;
    } invalid_discrete[] = {
        {"MICROSTEP", 0}, {"MICROSTEP", 3}, {"MICROSTEP", 5},
        {"MICROSTEP", 15}, {"MICROSTEP", 32},
        {"DIRINV", -1}, {"DIRINV", 2},
        {"DRYRUN", -1}, {"DRYRUN", 2},
        {"HOMEDIR", 0}, {"HOMEDIR", 2}, {"HOMEDIR", -2},
        {"LIMITEN", -1}, {"LIMITEN", 2},
        {"LIMITPOL", -1}, {"LIMITPOL", 2}
    };
    static const char *const bad_numbers[] = {
        "abc", "12x", "+", "-", "1.5", "9223372036854775808",
        "-9223372036854775809", "0x10"
    };

    for (i = 0U; i < (sizeof(cases) / sizeof(cases[0])); ++i) {
        const char *name = cases[i].name;
        def = default_value(name);

        reset_all();
        (void)snprintf(line, sizeof(line), "SET %s %lld", name,
                       cases[i].min - 1);
        (void)snprintf(expected, sizeof(expected), "ERR RANGE %s", name);
        (void)send_expect(line, expected, "param reject");
        (void)get_expect(name, def, "param reject");
        check(mock_hal_edge_count() == 0U, "param reject", "edge emitted");
        check(core.state == TEST_IDLE, "param reject", "not idle");

        reset_all();
        (void)set_ok(name, cases[i].min);
        (void)get_expect(name, cases[i].min, "param accept min");

        reset_all();
        if (strcmp(name, "PULSE") == 0) {
            (void)set_ok("SPEED", 1);
            (void)set_ok("HOMESPEED", 1);
        }
        (void)set_ok(name, cases[i].max);
        (void)get_expect(name, cases[i].max, "param accept max");

        reset_all();
        (void)snprintf(line, sizeof(line), "SET %s %lld", name,
                       cases[i].max + 1);
        (void)snprintf(expected, sizeof(expected), "ERR RANGE %s", name);
        (void)send_expect(line, expected, "param reject");
        (void)get_expect(name, def, "param reject");
    }

    for (i = 0U; i < (sizeof(invalid_discrete) / sizeof(invalid_discrete[0]));
         ++i) {
        const char *name = invalid_discrete[i].name;
        def = default_value(name);
        reset_all();
        (void)snprintf(line, sizeof(line), "SET %s %lld", name,
                       invalid_discrete[i].value);
        (void)snprintf(expected, sizeof(expected), "ERR RANGE %s", name);
        (void)send_expect(line, expected, "param reject");
        (void)get_expect(name, def, "param reject");
    }

    for (i = 0U; i < (sizeof(bad_numbers) / sizeof(bad_numbers[0])); ++i) {
        reset_all();
        (void)snprintf(line, sizeof(line), "SET SPEED %s", bad_numbers[i]);
        (void)send_expect(line, "ERR RANGE SPEED", "param reject");
        (void)get_expect("SPEED", 200, "param reject");
        check(mock_hal_edge_count() == 0U, "param reject", "edge emitted");
    }

    reset_all();
    (void)set_ok("HOMESPEED", 1);
    (void)set_ok("SPEED", 4000);
    (void)send_expect("SET PULSE 1000", "ERR RANGE PULSE", "param reject");
    (void)get_expect("PULSE", 10, "param reject");

    reset_all();
    (void)set_ok("HOMESPEED", 1);
    (void)set_ok("PULSE", 1000);
    (void)send_expect("SET SPEED 4000", "ERR RANGE SPEED", "param reject");
    (void)get_expect("SPEED", 200, "param reject");

    reset_all();
    (void)set_ok("HOMESPEED", 1);
    (void)set_ok("PULSE", 1000);
    (void)send_expect("SET HOMESPEED 1000", "ERR RANGE HOMESPEED",
                      "param reject");
    (void)get_expect("HOMESPEED", 1, "param reject");

    reset_all();
    (void)set_ok("HOMESPEED", 1000);
    (void)send_expect("SET PULSE 1000", "ERR RANGE PULSE", "param reject");
    (void)get_expect("PULSE", 10, "param reject");

    reset_all();
    (void)send_expect("SET BOGUS 1", "ERR UNKNOWN", "param reject");
    (void)send_expect("GET BOGUS", "ERR UNKNOWN", "param reject");
    (void)send_expect("MOVE", "ERR SYNTAX", "param reject");
    (void)send_expect("SET SPEED", "ERR SYNTAX", "param reject");
    (void)send_expect("NOTACOMMAND", "ERR UNKNOWN", "param reject");

    reset_all();
    (void)send_expect("MOVE 1000001", "ERR RANGE", "param reject");
    check((core.faults & STEPPER_FAULT_MOVE_REJECTED) != 0U, "param reject",
          "oversize move did not set MOVE_REJECTED");
    (void)send_expect("MOVE -1000001", "ERR RANGE", "param reject");
    check(core.step_count == 0U, "param reject", "rejected move emitted steps");

    reset_all();
    core.position = INT32_MAX;
    (void)send_expect("MOVE 1", "ERR RANGE", "param reject");
    check_i64(core.position == INT32_MAX, "param reject",
              "overflow move changed position", core.position, INT32_MAX);
    core.position = INT32_MIN;
    (void)send_expect("MOVE -1", "ERR RANGE", "param reject");
    check_i64(core.position == INT32_MIN, "param reject",
              "negative overflow move changed position",
              core.position, INT32_MIN);

    reset_all();
    for (i = 0U; i < 10000U; ++i) {
        size_t pick = (size_t)(rnd64() % (uint64_t)(sizeof(cases) /
                                                    sizeof(cases[0])));
        long long bad = cases[pick].max + 1 +
                        (long long)rnd_range(1000000U);
        reset_all();
        (void)snprintf(line, sizeof(line), "SET %s %lld",
                       cases[pick].name, bad);
        (void)snprintf(expected, sizeof(expected), "ERR RANGE %s",
                       cases[pick].name);
        (void)send_expect(line, expected, "param reject");
        check(mock_hal_edge_count() == 0U, "param reject", "edge emitted");
    }
}

static void test_peak_profile(void)
{
    static const uint32_t speeds[] = {100U, 250U, 500U, 1000U, 2000U, 4000U};
    static const uint32_t accels[] = {100U, 1000U, 10000U, 100000U};
    size_t si;
    size_t ai;
    size_t mi;

    for (si = 0U; si < (sizeof(speeds) / sizeof(speeds[0])); ++si) {
        for (ai = 0U; ai < (sizeof(accels) / sizeof(accels[0])); ++ai) {
            uint32_t speed = speeds[si];
            uint32_t accel = accels[ai];

            reset_all();
            (void)set_ok("SPEED", (long long)speed);
            (void)set_ok("ACCEL", (long long)accel);
            (void)set_ok("PULSE", 1);
            (void)set_ok("DIRSETUP", 2);
            (void)set_ok("DIRHOLD", 2);

            for (mi = 0U; mi < 12U; ++mi) {
                char line[64];
                char expected[64];
                uint32_t dist = 100U + rnd_range(701U);
                int target = ((mi % 2U) == 0U) ? (int)dist : -(int)dist;
                size_t nr;
                double peak_speed;
                double peak_accel;
                char detail[160];

                mock_hal_clear_edges();
                (void)snprintf(line, sizeof(line), "MOVE %d", target);
                (void)snprintf(expected, sizeof(expected), "OK MOVE %d",
                               target);
                (void)send_expect(line, expected, "peak profile");
                if (!run_until_idle()) {
                    fail_detail("peak profile", "move did not finish");
                    continue;
                }
                nr = collect_rises();
                check(nr == (size_t)dist, "peak profile", "rise count");
                if (nr != (size_t)dist) {
                    continue;
                }
                analyze_peak(nr, &peak_speed, &peak_accel);
                (void)snprintf(detail, sizeof(detail),
                               "speed=%lu accel=%lu D=%lu peak_speed=%.3f "
                               "peak_accel=%.3f",
                               (unsigned long)speed, (unsigned long)accel,
                               (unsigned long)dist, peak_speed, peak_accel);
                check(peak_speed <= ((double)speed * 1.01 + 1.0),
                      "peak profile", detail);
                if (dist >= 21U) {
                    check(peak_accel <= ((double)accel * 1.05),
                          "peak profile", detail);
                }
            }
        }
    }
}

static void test_short_triangles(void)
{
    static const uint32_t lengths[] = {1U, 2U, 3U, 7U};
    size_t i;

    reset_all();
    (void)set_ok("SPEED", 4000);
    (void)set_ok("ACCEL", 100000);
    (void)set_ok("PULSE", 1);
    (void)set_ok("DIRSETUP", 2);
    (void)set_ok("DIRHOLD", 2);

    for (i = 0U; i < (sizeof(lengths) / sizeof(lengths[0])); ++i) {
        char line[64];
        char expected[64];
        size_t nr;
        double peak_speed;
        double peak_accel;
        uint32_t dist = lengths[i];

        mock_hal_clear_edges();
        (void)snprintf(line, sizeof(line), "MOVE %lu",
                       (unsigned long)dist);
        (void)snprintf(expected, sizeof(expected), "OK MOVE %lu",
                       (unsigned long)dist);
        (void)send_expect(line, expected, "short triangle");
        check(run_until_idle(), "short triangle", "move did not finish");
        nr = collect_rises();
        check(nr == (size_t)dist, "short triangle", "rise count");
        analyze_peak(nr, &peak_speed, &peak_accel);
        check(peak_speed <= 2000.0, "short triangle",
              "peak speed reached trapezoid range");
    }
}

int main(void)
{
    test_exact_targets();
    test_pulse_and_dir();
    test_zero_length();
    test_reversal();
    test_busy_and_stop();
    test_homing_success();
    test_homing_failures();
    test_random_position();
    test_param_rejection();
    test_peak_profile();
    test_short_triangles();

    printf("stage2 checks=%d failures=%d\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
