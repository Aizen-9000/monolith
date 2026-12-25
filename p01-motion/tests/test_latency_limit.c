#include "mock_hal.h"
#include "stepper_core.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define OP_WRITE 1U
#define OP_READ 2U

typedef struct edge_scan {
    bool have_rise;
    bool have_fall;
    bool have_dir;
    bool step_high;
    uint64_t last_rise;
    uint64_t last_fall;
    uint64_t last_dir;
    int violations;
} edge_scan_t;

static stepper_core_t core;
static char reply[256];
static int checks;
static int failures;
static edge_scan_t scan;

static void check(int condition, const char *test, const char *detail)
{
    checks++;
    if (!condition) {
        failures++;
        printf("FAIL [%s] %s\n", test, detail);
    }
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

static int set_ok(const char *name, long long value)
{
    char line[96];
    char expected[96];

    (void)snprintf(line, sizeof(line), "SET %s %lld", name, value);
    (void)snprintf(expected, sizeof(expected), "OK %s %lld", name, value);
    return send_expect(line, expected, "setup");
}

static void reset_all(void)
{
    mock_hal_reset();
    stepper_core_init(&core);
    mock_hal_clear_edges();
    mock_hal_clear_ops();
}

static int run_motion(void)
{
    uint64_t guard = 0U;

    while (((core.state == 1U) || (core.state == 2U) ||
            (core.state == 3U) || (core.state == 4U)) &&
           mock_hal_has_pending() && (guard < 50000000ULL)) {
        mock_hal_advance_next();
        guard++;
    }
    return core.state == 0U;
}

static void scan_reset(void)
{
    (void)memset(&scan, 0, sizeof(scan));
}

static void scan_edges(uint32_t pulse, uint32_t setup, uint32_t hold)
{
    const mock_edge_t *edges = mock_hal_edges();
    size_t count = mock_hal_edge_count();
    size_t i;

    scan_reset();
    for (i = 0U; i < count; ++i) {
        uint64_t t = edges[i].time_us;

        if (edges[i].pin == 1U) {
            if (scan.have_rise && ((t - scan.last_rise) < (uint64_t)hold)) {
                scan.violations++;
            }
            scan.last_dir = t;
            scan.have_dir = true;
        } else if (edges[i].level != 0U) {
            if (scan.step_high) {
                scan.violations++;
            }
            if (!scan.have_fall) {
                if (t < (uint64_t)pulse) {
                    scan.violations++;
                }
            } else if ((t - scan.last_fall) < (uint64_t)pulse) {
                scan.violations++;
            }
            if (scan.have_dir &&
                ((t - scan.last_dir) < (uint64_t)setup)) {
                scan.violations++;
            }
            scan.last_rise = t;
            scan.have_rise = true;
            scan.step_high = true;
        } else {
            if (!scan.step_high) {
                scan.violations++;
            }
            if ((t - scan.last_rise) < (uint64_t)pulse) {
                scan.violations++;
            }
            scan.last_fall = t;
            scan.have_fall = true;
            scan.step_high = false;
        }
    }
    if (scan.step_high) {
        scan.violations++;
    }
}

static uint64_t first_edge_time(uint8_t pin, uint8_t level)
{
    const mock_edge_t *edges = mock_hal_edges();
    size_t count = mock_hal_edge_count();
    size_t i;

    for (i = 0U; i < count; ++i) {
        if ((edges[i].pin == pin) && (edges[i].level == level)) {
            return edges[i].time_us;
        }
    }
    return UINT64_MAX;
}

static void test_parameters(void)
{
    reset_all();
    (void)send_expect("GET LATETHRESH", "OK LATETHRESH 10", "defaults");
    (void)send_expect("GET LIMITPOL", "OK LIMITPOL 0", "defaults");
    (void)send_expect("GET PULSE", "OK PULSE 10", "defaults");
    (void)send_expect("SET LATETHRESH 25", "OK LATETHRESH 25", "params");
    (void)send_expect("GET LATETHRESH", "OK LATETHRESH 25", "params");
    (void)send_expect("SET LATETHRESH 0", "OK LATETHRESH 0", "params");
    (void)send_expect("SET LATETHRESH 1000000", "OK LATETHRESH 1000000",
                      "params");
    (void)send_expect("SET LATETHRESH -1", "ERR RANGE LATETHRESH", "params");
    (void)send_expect("SET LATETHRESH 1000001", "ERR RANGE LATETHRESH",
                      "params");
    (void)send_expect("GET LATETHRESH", "OK LATETHRESH 1000000", "params");
    (void)send_expect("SET LIMITPOL 1", "OK LIMITPOL 1", "params");
    (void)send_expect("GET LIMITPOL", "OK LIMITPOL 1", "params");
    (void)send_expect("SET LIMITPOL -1", "ERR RANGE LIMITPOL", "params");
    (void)send_expect("SET LIMITPOL 2", "ERR RANGE LIMITPOL", "params");
    (void)send_expect("GET LIMITPOL", "OK LIMITPOL 1", "params");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    mock_hal_set_limit_raw(0U, false);
    (void)send_expect("MOVE 1", "OK MOVE 1", "busy params");
    (void)send_expect("SET LATETHRESH 20", "ERR BUSY", "busy params");
    (void)send_expect("SET LIMITPOL 1", "ERR BUSY", "busy params");
    (void)send_expect("GET LATETHRESH", "OK LATETHRESH 10", "busy params");
    (void)send_expect("GET LIMITPOL", "OK LIMITPOL 0", "busy params");
    (void)send_expect("STOP", "OK STOPPING", "busy params");
    check(run_motion(), "busy params", "stop did not finish");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("LIMITPOL", 1);
    (void)set_ok("LATETHRESH", 30);
    mock_hal_set_limit_raw(0U, true);
    (void)send_expect("MOVE 1", "OK MOVE 1", "clear params");
    check(!run_motion(), "clear params", "limit did not fault");
    check(core.limit_deb_state == 2U, "clear params",
          "filter not asserted before clear");
    check(core.have_limit_sample, "clear params",
          "filter sample missing before clear");
    (void)send_expect("CLEARFAULT", "OK", "clear params");
    check(core.limit_deb_state == 2U, "clear params",
          "CLEARFAULT reset filter state");
    check(core.have_limit_sample, "clear params",
          "CLEARFAULT reset filter sample");
    (void)send_expect("GET LATETHRESH", "OK LATETHRESH 30", "clear params");
    (void)send_expect("GET LIMITPOL", "OK LIMITPOL 1", "clear params");
    (void)send_expect("RESET", "OK RESET", "reset params");
    (void)send_expect("GET LATETHRESH", "OK LATETHRESH 10", "reset params");
    (void)send_expect("GET LIMITPOL", "OK LIMITPOL 0", "reset params");
    check(core.limit_deb_state == 0U, "reset params",
          "RESET kept filter state");
    check(!core.have_limit_sample, "reset params",
          "RESET kept filter sample");
}

static void limit_initial_case(int polarity, int raw0, int raw1, int enable,
                               int expect_asserted, const char *label)
{
    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("LIMITPOL", polarity);
    mock_hal_set_limit_raw(0U, raw0 != 0);
    mock_hal_set_limit_raw(1U, raw1 != 0);
    (void)set_ok("LIMITEN", enable);
    mock_hal_clear_edges();
    (void)send_expect("MOVE 1", "OK MOVE 1", label);
    if (expect_asserted != 0) {
        check(!run_motion(), label, "asserted limit did not fault");
        check(core.state == 5U, label, "not FAULT");
        check(core.faults == STEPPER_FAULT_LIMIT_HIT, label, "wrong fault");
        check(core.step_count == 0U, label, "emitted steps");
        check(core.position == 0, label, "moved position");
        check(mock_hal_step_edges() == 0U, label, "step edges");
    } else {
        check(run_motion(), label, "move did not finish");
        check(core.state == 0U, label, "not IDLE");
        check(core.faults == 0U, label, "fault set");
        check(core.step_count == 1U, label, "wrong steps");
        check(core.position == 1, label, "wrong position");
    }
}

static void test_limit_values(void)
{
    limit_initial_case(0, 1, 1, 1, 0, "active low idle");
    limit_initial_case(0, 0, 1, 1, 1, "channel zero asserted");
    limit_initial_case(0, 1, 0, 1, 1, "channel one asserted");
    limit_initial_case(0, 0, 0, 1, 1, "both channels asserted");
    limit_initial_case(1, 1, 1, 1, 1, "active high floating");
    limit_initial_case(1, 1, 0, 1, 1, "active high channel zero");
    limit_initial_case(1, 0, 1, 1, 1, "active high channel one");
    limit_initial_case(1, 0, 0, 1, 0, "active high idle");
    limit_initial_case(0, 0, 0, 0, 0, "limit disabled");
    limit_initial_case(1, 1, 1, 0, 0, "limit disabled active high");

    reset_all();
    mock_hal_set_limit_raw(0U, true);
    mock_hal_set_limit_raw(1U, false);
    check(mock_hal_limit_raw_mask() == 0x01U, "raw mask", "wrong raw mask");
    (void)set_ok("HOMESPEED", 1000);
    (void)set_ok("HOMEBACKOFF", 5);
    (void)set_ok("HOMELIMIT", 70000);
    (void)set_ok("HOMEDIR", -1);
    (void)set_ok("LIMITPOL", 1);
    (void)send_expect("HOME", "OK HOMING", "floating active high home");
    check(!run_motion(), "floating active high home", "did not fault");
    check(core.state == 5U, "floating active high home", "not FAULT");
    check(core.faults == STEPPER_FAULT_HOMING_FAILED,
          "floating active high home", "wrong fault");
    check(core.step_count == 5U, "floating active high home",
          "wrong release steps");
    check(core.position == 5, "floating active high home",
          "wrong release position");
}

static void test_filter_reset(void)
{
    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("LIMITPOL", 0);
    (void)set_ok("LIMITEN", 1);
    mock_hal_set_limit_raw(0U, true);
    mock_hal_set_limit_raw(1U, true);
    (void)send_expect("MOVE 1", "OK MOVE 1", "filter reset");
    check(run_motion(), "filter reset", "move did not finish");
    check(core.limit_deb_state == 1U, "filter reset", "filter not inactive");
    check(core.have_limit_sample, "filter reset", "missing sample");
    (void)set_ok("LIMITPOL", 0);
    check(core.limit_deb_state == 1U, "filter same polarity",
          "same polarity reset filter");
    check(core.have_limit_sample, "filter same polarity",
          "same polarity dropped sample");
    (void)set_ok("LIMITPOL", 1);
    check(core.limit_deb_state == 0U, "filter changed polarity",
          "changed polarity kept state");
    check(!core.have_limit_sample, "filter changed polarity",
          "changed polarity kept sample");
    check(core.limit_sample_state == 0U, "filter changed polarity",
          "changed polarity kept sample state");
    check(core.limit_sample_us == 0U, "filter changed polarity",
          "changed polarity kept sample timestamp");
}

static void test_debounce(void)
{
    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("LIMITEN", 1);
    mock_hal_set_limit_raw(0U, true);
    mock_hal_set_limit_raw(1U, true);
    mock_hal_clear_edges();
    (void)send_expect("MOVE 100", "OK MOVE 100", "duplicate timestamp");
    mock_hal_set_limit_raw(0U, false);
    mock_hal_advance_to(1U);
    check(core.state != 5U, "duplicate timestamp", "faulted too early");
    check(core.faults == 0U, "duplicate timestamp", "fault set early");
    check(core.limit_deb_state == 0U, "duplicate timestamp",
          "duplicate sample accepted");
    check(core.have_limit_sample, "duplicate timestamp", "lost sample");
    check(core.limit_sample_us == 1U, "duplicate timestamp",
          "wrong sample timestamp");
    check(core.limit_sample_state == 1U, "duplicate timestamp",
          "wrong sample state");
    check(core.step_count == 0U, "duplicate timestamp", "steps emitted");
    mock_hal_advance_to(2U);
    check(core.state == 5U, "duplicate timestamp", "not FAULT at second time");
    check(core.faults == STEPPER_FAULT_LIMIT_HIT, "duplicate timestamp",
          "wrong fault");
    check(core.step_count == 0U, "duplicate timestamp", "steps after fault");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("LIMITEN", 1);
    mock_hal_set_limit_raw(0U, true);
    mock_hal_set_limit_raw(1U, true);
    mock_hal_clear_edges();
    (void)send_expect("MOVE 100", "OK MOVE 100", "single glitch");
    {
        uint64_t guard = 0U;

        while ((core.state != 0U) && (core.state != 5U) &&
               (mock_hal_step_rise_count() < 1U) && mock_hal_has_pending() &&
               (guard < 100000U)) {
            mock_hal_advance_next();
            guard++;
        }
        check(guard < 100000U, "single glitch", "first rise guard");
    }
    mock_hal_set_limit_raw(0U, false);
    mock_hal_advance_next();
    check(core.limit_sample_state == 1U, "single glitch",
          "first asserted sample missing");
    check(core.limit_deb_state == 1U, "single glitch",
          "single sample changed debounce");
    check((core.state >= 1U) && (core.state <= 3U), "single glitch",
          "motion paused while confirmation pending");
    check(mock_hal_has_pending(), "single glitch",
          "next step not scheduled while confirmation pending");
    mock_hal_set_limit_raw(0U, true);
    check(run_motion(), "single glitch", "move did not finish");
    check(core.state == 0U, "single glitch", "not IDLE");
    check(core.faults == 0U, "single glitch", "fault set");
    check(core.limit_deb_state == 1U, "single glitch", "debounce not inactive");
    check(core.step_count == 100U, "single glitch", "wrong steps");
    check(core.position == 100, "single glitch", "wrong position");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("LIMITEN", 1);
    mock_hal_set_limit_raw(0U, true);
    mock_hal_set_limit_raw(1U, true);
    mock_hal_clear_edges();
    (void)send_expect("MOVE 1000", "OK MOVE 1000", "stable asserted");
    {
        uint64_t guard = 0U;

        while ((core.state != 0U) && (core.state != 5U) &&
               (mock_hal_step_rise_count() < 1U) && mock_hal_has_pending() &&
               (guard < 100000U)) {
            mock_hal_advance_next();
            guard++;
        }
        check(guard < 100000U, "stable asserted", "first rise guard");
    }
    mock_hal_set_limit_raw(0U, false);
    check(!run_motion(), "stable asserted", "move did not fault");
    check(core.state == 5U, "stable asserted", "not FAULT");
    check(core.faults == STEPPER_FAULT_LIMIT_HIT, "stable asserted",
          "wrong fault");
    check(core.step_count == 2U, "stable asserted", "wrong faulted steps");
    check(core.position == 2, "stable asserted", "wrong faulted position");
}

static void latency_case(uint8_t kind, uint32_t delay, const char *label)
{
    int late = (delay > 10U) ? 1 : 0;
    char detail[128];

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("DIRSETUP", 3);
    (void)set_ok("DIRHOLD", 5);
    mock_hal_clear_edges();
    if (delay > 0U) {
        mock_hal_inject_kind_latency_next(kind, delay);
    }
    (void)snprintf(detail, sizeof(detail), "%s delay=%lu", label,
                   (unsigned long)delay);
    (void)send_expect("MOVE 20", "OK MOVE 20", detail);
    check(run_motion(), detail, "move did not finish");
    scan_edges(2U, 3U, 5U);
    check(scan.violations == 0, detail, "timing violation");
    check(core.state == 0U, detail, "not IDLE");
    check(core.position == 20, detail, "wrong position");
    check(core.step_count == 20U, detail, "wrong steps");
    check(core.faults == (late ? STEPPER_FAULT_LATE_CALLBACK : 0U),
          detail, "wrong faults");
    check(core.late_count == (late ? 1U : 0U), detail, "wrong late count");
    check(core.late_max == delay, detail, "wrong late max");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("DIRSETUP", 3);
    (void)set_ok("DIRHOLD", 5);
    if ((kind == MOCK_CB_STEP_RISE) || (kind == MOCK_CB_STEP_FALL)) {
        mock_hal_clear_edges();
        mock_hal_inject_kind_latency_next(kind, delay);
        (void)snprintf(detail, sizeof(detail), "%s long delay=%lu", label,
                       (unsigned long)delay);
        (void)send_expect("MOVE 1", "OK MOVE 1", detail);
        check(run_motion(), detail, "move did not finish");
        scan_edges(2U, 3U, 5U);
        check(scan.violations == 0, detail, "timing violation");
        check(core.state == 0U, detail, "not IDLE");
        check(core.position == 1, detail, "wrong position");
        check(core.step_count == 1U, detail, "wrong steps");
        check(core.faults == (late ? STEPPER_FAULT_LATE_CALLBACK : 0U),
              detail, "wrong faults");
        check(core.late_count == (late ? 1U : 0U), detail,
              "wrong late count");
        check(core.late_max == delay, detail, "wrong late max");
    }
}

static void latency_threshold_case(uint32_t threshold, uint32_t delay,
                                   const char *label)
{
    int late = (delay > threshold) ? 1 : 0;

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("DIRSETUP", 3);
    (void)set_ok("DIRHOLD", 5);
    (void)set_ok("LATETHRESH", threshold);
    mock_hal_clear_edges();
    if (delay > 0U) {
        mock_hal_inject_kind_latency_next(MOCK_CB_STEP_RISE, delay);
    }
    (void)send_expect("MOVE 1", "OK MOVE 1", label);
    check(run_motion(), label, "move did not finish");
    scan_edges(2U, 3U, 5U);
    check(scan.violations == 0, label, "timing violation");
    check(core.state == 0U, label, "not IDLE");
    check(core.position == 1, label, "wrong position");
    check(core.step_count == 1U, label, "wrong steps");
    check(core.faults == (late ? STEPPER_FAULT_LATE_CALLBACK : 0U),
          label, "wrong faults");
    check(core.late_count == (late ? 1U : 0U), label, "wrong late count");
    check(core.late_max == delay, label, "wrong late max");
}

static void test_latency_matrix(void)
{
    /* Threshold cases: strict > means 0/0 is on time, 0/1 is late, and the
       maximum threshold stays on time at equality and faults one microsecond past it. */
    latency_threshold_case(0U, 0U, "threshold zero equal");
    latency_threshold_case(0U, 1U, "threshold zero above");
    latency_threshold_case(1000000U, 1000000U, "threshold max equal");
    latency_threshold_case(1000000U, 1000001U, "threshold max above");

    static const struct {
        uint8_t kind;
        const char *name;
    } kinds[] = {
        {MOCK_CB_DIR, "dir"},
        {MOCK_CB_STEP_RISE, "step rise"},
        {MOCK_CB_STEP_FALL, "step fall"}
    };
    static const uint32_t delays[] = {0U, 1U, 2U, 10U, 11U, 100U, 1000U, 1001U};
    size_t i;
    size_t j;

    for (i = 0U; i < (sizeof(kinds) / sizeof(kinds[0])); ++i) {
        for (j = 0U; j < (sizeof(delays) / sizeof(delays[0])); ++j) {
            latency_case(kinds[i].kind, delays[j], kinds[i].name);
        }
    }

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    mock_hal_clear_edges();
    mock_hal_inject_kind_latency_repeat(MOCK_CB_STEP_RISE, 11U, 2U);
    (void)send_expect("MOVE 5", "OK MOVE 5", "latency repeat");
    check(run_motion(), "latency repeat", "move did not finish");
    scan_edges(2U, 2U, 2U);
    check(scan.violations == 0, "latency repeat", "timing violation");
    check(core.state == 0U, "latency repeat", "not IDLE");
    check(core.position == 5, "latency repeat", "wrong position");
    check(core.step_count == 5U, "latency repeat", "wrong steps");
    check(core.faults == STEPPER_FAULT_LATE_CALLBACK, "latency repeat",
          "wrong faults");
    check(core.late_count == 2U, "latency repeat", "wrong late count");
    check(core.late_max == 11U, "latency repeat", "wrong late max");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    mock_hal_clear_edges();
    mock_hal_inject_kind_latency_every(MOCK_CB_STEP_RISE, 5U);
    (void)send_expect("MOVE 5", "OK MOVE 5", "latency every below");
    check(run_motion(), "latency every below", "move did not finish");
    scan_edges(2U, 2U, 2U);
    check(scan.violations == 0, "latency every below", "timing violation");
    check(core.state == 0U, "latency every below", "not IDLE");
    check(core.faults == 0U, "latency every below", "fault set");
    check(core.late_count == 0U, "latency every below", "wrong late count");
    check(core.late_max == 5U, "latency every below", "wrong late max");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    mock_hal_clear_edges();
    mock_hal_inject_kind_latency_every(MOCK_CB_STEP_RISE, 11U);
    (void)send_expect("MOVE 3", "OK MOVE 3", "latency every above");
    check(run_motion(), "latency every above", "move did not finish");
    scan_edges(2U, 2U, 2U);
    check(scan.violations == 0, "latency every above", "timing violation");
    check(core.state == 0U, "latency every above", "not IDLE");
    check(core.faults == STEPPER_FAULT_LATE_CALLBACK, "latency every above",
          "wrong faults");
    check(core.late_count == 3U, "latency every above", "wrong late count");
    check(core.late_max == 11U, "latency every above", "wrong late max");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    core.late_count = UINT32_MAX;
    mock_hal_inject_kind_latency_next(MOCK_CB_STEP_RISE, 11U);
    (void)send_expect("MOVE 1", "OK MOVE 1", "late saturation");
    check(run_motion(), "late saturation", "move did not finish");
    check(core.state == 0U, "late saturation", "not IDLE");
    check(core.faults == STEPPER_FAULT_LATE_CALLBACK, "late saturation",
          "wrong faults");
    check(core.late_count == UINT32_MAX, "late saturation",
          "late count wrapped");
    check(core.late_max == 11U, "late saturation", "wrong late max");
}

static void test_write_delay(void)
{
    uint64_t baseline_rise;
    uint64_t baseline_dir;
    uint64_t rise_time;
    uint64_t fall_time;
    const mock_op_t *ops;
    size_t op_count;
    size_t i;
    int found = 0;

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("DIRSETUP", 1);
    (void)set_ok("DIRHOLD", 1);
    mock_hal_clear_edges();
    (void)send_expect("MOVE 1", "OK MOVE 1", "write baseline");
    check(run_motion(), "write baseline", "move did not finish");
    baseline_rise = first_edge_time(0U, 1U);
    baseline_dir = first_edge_time(1U, 1U);
    check(baseline_dir == 0U, "write baseline", "unexpected DIR edge time");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("DIRSETUP", 1);
    (void)set_ok("DIRHOLD", 1);
    mock_hal_set_write_delay_us(MOCK_CB_DIR, 5U);
    mock_hal_set_write_delay_us(MOCK_CB_STEP_RISE, 7U);
    mock_hal_inject_kind_latency_next(MOCK_CB_DIR, 3U);
    mock_hal_inject_kind_latency_next(MOCK_CB_STEP_RISE, 3U);
    mock_hal_clear_edges();
    mock_hal_clear_ops();
    (void)send_expect("MOVE 1", "OK MOVE 1", "write delay");
    check(run_motion(), "write delay", "move did not finish");
    /* The DIR write delay advances dir_post/move_start by 5 us. STEP-rise
       dispatch latency 3 and write delay 7 add 10 us to the scheduled rise
       target, so the rise is baseline + 5 + 3 + 7 = baseline + 15 us; the
       fall is scheduled from the post-write timestamp plus PULSE = +2 us. */
    scan_edges(2U, 1U, 1U);
    check(scan.violations == 0, "write delay", "timing violation");
    check(core.state == 0U, "write delay", "not IDLE");
    check(core.faults == 0U, "write delay", "fault set");
    check(core.late_count == 0U, "write delay", "wrong late count");
    check(core.late_max == 3U, "write delay", "wrong late max");
    check(first_edge_time(1U, 1U) == 5U, "write delay", "DIR write time");
    rise_time = first_edge_time(0U, 1U);
    fall_time = first_edge_time(0U, 0U);
    check(rise_time == baseline_rise + 15U, "write delay",
          "DIR write, STEP dispatch, and STEP write delays not additive");
    check(fall_time - rise_time == 2U, "write delay",
          "pulse high did not use post-write timestamp");
    check(core.prev_rise_us == (uint32_t)rise_time, "write delay",
          "core rise timestamp mismatch");
    ops = mock_hal_ops();
    op_count = mock_hal_op_count();
    found = 0;
    for (i = 0U; i < op_count; ++i) {
        if ((ops[i].kind == OP_WRITE) && ((ops[i].value >> 4) == 1U)) {
            found = 1;
            check(i + 1U < op_count, "write delay", "missing DIR post-write read");
            if (i + 1U < op_count) {
                check(ops[i + 1U].kind == OP_READ, "write delay",
                      "DIR post-write read missing");
                check(ops[i + 1U].time_us == ops[i].time_us, "write delay",
                      "DIR read timestamp differs from post-write");
            }
            check(ops[i].time_us == 5U, "write delay", "DIR write op timestamp");
            break;
        }
    }
    check(found != 0, "write delay", "DIR write op missing");
    found = 0;
    for (i = 0U; i < op_count; ++i) {
        if ((ops[i].kind == OP_WRITE) && (ops[i].value == 1U)) {
            found = 1;
            check(i + 1U < op_count, "write delay", "missing post-write read");
            if (i + 1U < op_count) {
                check(ops[i + 1U].kind == OP_READ, "write delay",
                      "post-write read missing");
                check(ops[i + 1U].time_us == ops[i].time_us, "write delay",
                      "read timestamp differs from post-write");
            }
            check(ops[i].time_us == rise_time, "write delay",
                  "STEP write op timestamp");
            break;
        }
    }
    check(found != 0, "write delay", "step rise op missing");
    found = 0;
    {
        int read_after_fall = 0;

        for (i = 0U; i < op_count; ++i) {
            if ((ops[i].kind == OP_WRITE) && ((ops[i].value >> 4) == 0U) &&
                ((ops[i].value & 1U) == 0U)) {
                found = 1;
                continue;
            }
            if ((found != 0) && (ops[i].kind == OP_READ)) {
                read_after_fall = 1;
            }
        }
        check(found != 0, "write delay", "STEP fall op missing");
        check(read_after_fall == 0, "write delay",
              "STEP fall performed a post-write time read");
    }

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("DIRSETUP", 1);
    (void)set_ok("DIRHOLD", 1);
    mock_hal_set_write_delay_us(MOCK_CB_STEP_RISE, 7U);
    mock_hal_inject_kind_latency_next(MOCK_CB_STEP_RISE, 3U);
    mock_hal_clear_edges();
    (void)send_expect("MOVE 1", "OK MOVE 1", "step write latency");
    check(run_motion(), "step write latency", "move did not finish");
    rise_time = first_edge_time(0U, 1U);
    fall_time = first_edge_time(0U, 0U);
    check(rise_time == baseline_rise + 10U, "step write latency",
          "dispatch and write delay not additive");
    check(fall_time - rise_time == 2U, "step write latency",
          "pulse width damaged by write delay");
}

static void test_stop_latency(void)
{
    static const uint32_t delays[] = {5U, 11U};
    size_t i;

    for (i = 0U; i < (sizeof(delays) / sizeof(delays[0])); ++i) {
        uint32_t delay = delays[i];
        int late = (delay > 10U) ? 1 : 0;
        char detail[96];
        uint64_t guard = 0U;

        reset_all();
        (void)set_ok("SPEED", 1000);
        (void)set_ok("ACCEL", 10000);
        (void)set_ok("PULSE", 2);
        (void)set_ok("DIRSETUP", 1);
        (void)set_ok("DIRHOLD", 1);
        mock_hal_clear_edges();
        mock_hal_inject_kind_latency_every(MOCK_CB_STEP_RISE, delay);
        (void)snprintf(detail, sizeof(detail), "stop latency=%lu",
                       (unsigned long)delay);
        (void)send_expect("MOVE 5000", "OK MOVE 5000", detail);
        while (((core.state == 1U) || (core.state == 2U) ||
                (core.state == 3U)) && (core.step_count < 50U) &&
               mock_hal_has_pending() && (guard < 1000000ULL)) {
            mock_hal_advance_next();
            guard++;
        }
        check(guard < 1000000ULL, detail, "stop guard");
        check(core.state != 0U, detail, "motion ended before STOP");
        (void)send_expect("STOP", "OK STOPPING", detail);
        check(run_motion(), detail, "stop did not finish");
        scan_edges(2U, 1U, 1U);
        check(scan.violations == 0, detail, "timing violation");
        check(core.state == 0U, detail, "not IDLE");
        /* STOP at n=50 during acceleration (v0=1000, a=10000):
           decel distance is 1000^2/(2*10000)=50, so total steps and
           position are 50+50=100 in both zero and injected latency runs. */
        check(core.position == 100, detail, "wrong stopped position");
        check(core.step_count == 100U, detail, "wrong stopped step count");
        check(core.faults == (late ? STEPPER_FAULT_LATE_CALLBACK : 0U),
              detail, "wrong faults");
        check(core.late_count == (late ? core.step_count : 0U), detail,
              "wrong late count");
        check(core.late_max == delay, detail, "wrong late max");
    }
}

/* Release is confirmed after 5+1=6 steps; approach starts at rise 6 and is
   confirmed at rise 41, contributing 41-6=35 steps; back-off adds 20 steps.
   Total 6+35+20=61, unchanged by below/above-threshold callback latency. */
static void home_latency_case(uint32_t delay, int late, const char *label)
{
    uint64_t guard = 0U;
    bool released = false;
    bool triggered = false;
    bool released_backoff = false;

    reset_all();
    (void)set_ok("SPEED", 4000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("DIRSETUP", 3);
    (void)set_ok("DIRHOLD", 5);
    (void)set_ok("HOMESPEED", 1000);
    (void)set_ok("HOMEBACKOFF", 20);
    (void)set_ok("HOMELIMIT", 70000);
    (void)set_ok("HOMEDIR", 1);
    mock_hal_set_limit(true);
    mock_hal_clear_edges();
    if (delay > 0U) {
        mock_hal_inject_kind_latency_every(MOCK_CB_STEP_RISE, delay);
    }
    (void)send_expect("HOME", "OK HOMING", label);
    while (((core.state == 1U) || (core.state == 2U) ||
            (core.state == 3U) || (core.state == 4U)) &&
           mock_hal_has_pending() && (guard < 2000000ULL)) {
        uint64_t r;

        mock_hal_advance_next();
        guard++;
        r = mock_hal_step_rise_count();
        if (!released && (r >= 5U)) {
            mock_hal_set_limit(false);
            released = true;
        }
        if (released && !triggered && (r >= 40U)) {
            mock_hal_set_limit(true);
            triggered = true;
        }
        if (triggered && !released_backoff && (r >= 45U)) {
            mock_hal_set_limit(false);
            released_backoff = true;
        }
    }
    check(guard < 2000000ULL, label, "event guard");
    check(core.state == 0U, label, "not IDLE");
    check(core.faults == (late ? STEPPER_FAULT_LATE_CALLBACK : 0U),
          label, "wrong faults");
    check(core.position == 0, label, "position not zero");
    check(core.step_count == 61U, label, "wrong homing total");
    check(core.step_count == mock_hal_step_rise_count(), label,
          "step count mismatch");
    check(core.late_count == (late ? core.step_count : 0U), label,
          "wrong late count");
    check(core.late_max == delay, label, "wrong late max");
    scan_edges(2U, 3U, 5U);
    check(scan.violations == 0, label, "timing violation");
}

static void test_home_failure_glitch(void)
{
    uint64_t guard = 0U;
    bool injected = false;
    bool reverted = false;

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("HOMESPEED", 1000);
    (void)set_ok("HOMEBACKOFF", 20);
    (void)set_ok("HOMELIMIT", 70000);
    (void)set_ok("HOMEDIR", 1);
    (void)set_ok("LIMITPOL", 0);
    mock_hal_set_limit_raw(0U, true);
    mock_hal_set_limit_raw(1U, true);
    mock_hal_clear_edges();
    (void)send_expect("HOME", "OK HOMING", "home failure glitch");
    while ((core.state == 1U || core.state == 2U || core.state == 3U ||
            core.state == 4U) && mock_hal_has_pending() &&
           (guard < 1000000ULL)) {
        mock_hal_advance_next();
        guard++;
        if (!injected && (mock_hal_step_rise_count() >= 10U)) {
            mock_hal_set_limit_raw(0U, false);
            injected = true;
        } else if (injected && !reverted) {
            mock_hal_set_limit_raw(0U, true);
            reverted = true;
        }
    }
    check(guard < 1000000ULL, "home failure glitch", "event guard");
    check(core.state == 5U, "home failure glitch", "not FAULT");
    check(core.faults == STEPPER_FAULT_HOMING_FAILED,
          "home failure glitch", "wrong fault");
    check(core.position == 70000, "home failure glitch", "wrong position");
    check(core.step_count == 70000U, "home failure glitch", "wrong step count");
}

static void test_homing_approach_debounce(void)
{
    uint64_t guard;
    bool injected;
    bool reverted;
    bool asserted;
    bool released;

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("HOMESPEED", 1000);
    (void)set_ok("HOMEBACKOFF", 20);
    (void)set_ok("HOMELIMIT", 70000);
    (void)set_ok("HOMEDIR", 1);
    (void)set_ok("LIMITPOL", 0);
    mock_hal_set_limit_raw(0U, true);
    mock_hal_set_limit_raw(1U, true);
    mock_hal_clear_edges();
    (void)send_expect("HOME", "OK HOMING", "approach glitch rejected");
    guard = 0U;
    injected = false;
    reverted = false;
    while ((core.state == 1U || core.state == 2U || core.state == 3U ||
            core.state == 4U) && mock_hal_has_pending() &&
           (guard < 1000000ULL)) {
        mock_hal_advance_next();
        guard++;
        if (!injected && (mock_hal_step_rise_count() >= 10U)) {
            mock_hal_set_limit_raw(0U, false);
            injected = true;
        } else if (injected && !reverted) {
            mock_hal_set_limit_raw(0U, true);
            reverted = true;
        }
    }
    check(guard < 1000000ULL, "approach glitch rejected", "event guard");
    check(core.state == 5U, "approach glitch rejected", "not FAULT");
    check(core.faults == STEPPER_FAULT_HOMING_FAILED,
          "approach glitch rejected", "wrong fault");
    check(core.position == 70000, "approach glitch rejected",
          "wrong failure position");
    check(core.step_count == 70000U, "approach glitch rejected",
          "single asserted sample accepted");

    reset_all();
    (void)set_ok("SPEED", 1000);
    (void)set_ok("ACCEL", 10000);
    (void)set_ok("PULSE", 2);
    (void)set_ok("HOMESPEED", 1000);
    (void)set_ok("HOMEBACKOFF", 20);
    (void)set_ok("HOMELIMIT", 70000);
    (void)set_ok("HOMEDIR", 1);
    (void)set_ok("LIMITPOL", 0);
    mock_hal_set_limit_raw(0U, true);
    mock_hal_set_limit_raw(1U, true);
    mock_hal_clear_edges();
    (void)send_expect("HOME", "OK HOMING", "approach two-sample accept");
    guard = 0U;
    asserted = false;
    released = false;
    while ((core.state == 1U || core.state == 2U || core.state == 3U ||
            core.state == 4U) && mock_hal_has_pending() &&
           (guard < 1000000ULL)) {
        uint64_t rises;

        mock_hal_advance_next();
        guard++;
        rises = mock_hal_step_rise_count();
        if (!asserted && (rises >= 10U)) {
            mock_hal_set_limit_raw(0U, false);
            asserted = true;
        } else if (asserted && !released && (rises >= 12U)) {
            mock_hal_set_limit_raw(0U, true);
            released = true;
        }
    }
    check(guard < 1000000ULL, "approach two-sample accept", "event guard");
    check(core.state == 0U, "approach two-sample accept", "not IDLE");
    check(core.faults == 0U, "approach two-sample accept", "fault set");
    check(core.position == 0, "approach two-sample accept", "position not zero");
    check(core.step_count == 31U, "approach two-sample accept",
          "wrong approach plus backoff steps");
}

int main(void)
{
    test_parameters();
    test_limit_values();
    test_filter_reset();
    test_debounce();
    test_latency_matrix();
    test_write_delay();
    test_stop_latency();
    home_latency_case(5U, 0, "home latency below");
    home_latency_case(11U, 1, "home latency above");
    test_home_failure_glitch();
    test_homing_approach_debounce();
    printf("latency_limit checks=%d failures=%d\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
