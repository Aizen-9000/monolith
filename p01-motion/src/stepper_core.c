#include "stepper_core.h"
#include "stepper_hal.h"

#include <stdio.h>
#include <string.h>

enum {
    ST_IDLE = 0,
    ST_ACCEL = 1,
    ST_CRUISE = 2,
    ST_DECEL = 3,
    ST_HOMING = 4,
    ST_FAULT = 5
};

enum {
    EV_NONE = 0,
    EV_DIR_THEN_STEP = 1,
    EV_STEP_RISE = 2,
    EV_STEP_FALL = 3,
    EV_DIR_SETUP = 4,
    EV_INIT_SAMPLE = 5
};

enum {
    LIM_UNKNOWN = 0,
    LIM_INACTIVE = 1,
    LIM_ASSERTED = 2
};

enum {
    PM_NORMAL = 0,
    PM_HOME_RELEASE = 1,
    PM_HOME_APPROACH = 2,
    PM_HOME_BACKOFF = 3
};

enum {
    P_SPEED = 0,
    P_ACCEL = 1,
    P_PULSE = 2,
    P_DIRSETUP = 3,
    P_DIRHOLD = 4,
    P_DIRINV = 5,
    P_MICROSTEP = 6,
    P_DRYRUN = 7,
    P_HOMESPEED = 8,
    P_HOMEBACKOFF = 9,
    P_HOMELIMIT = 10,
    P_HOMEDIR = 11,
    P_LIMITEN = 12,
    P_LATETHRESH = 13,
    P_LIMITPOL = 14,
    P_COUNT = 15
};

static const char *const param_names[P_COUNT] = {
    "SPEED", "ACCEL", "PULSE", "DIRSETUP", "DIRHOLD", "DIRINV",
    "MICROSTEP", "DRYRUN", "HOMESPEED", "HOMEBACKOFF", "HOMELIMIT",
    "HOMEDIR", "LIMITEN", "LATETHRESH", "LIMITPOL"
};

static stepper_core_t *g_core = NULL;

static void timer_callback(uint32_t now_us);

static bool is_motion_state(uint8_t state)
{
    return (state == ST_ACCEL) || (state == ST_CRUISE) ||
           (state == ST_DECEL) || (state == ST_HOMING);
}

static bool has_blocking_fault(const stepper_core_t *core)
{
    return (core->faults & (STEPPER_FAULT_LIMIT_HIT |
                            STEPPER_FAULT_PULSE_TOO_SHORT |
                            STEPPER_FAULT_HOMING_FAILED)) != 0U;
}

static bool limit_read_asserted(const stepper_core_t *core)
{
    uint32_t raw_high = hal_limit_read() & HAL_LIMIT_CHANNEL_MASK;
    uint32_t logical;

    if (core->limit_pol != 0U) {
        logical = raw_high;
    } else {
        logical = (~raw_high) & HAL_LIMIT_CHANNEL_MASK;
    }
    return logical != 0U;
}

static void limit_filter_reset(stepper_core_t *core)
{
    core->limit_deb_state = (uint8_t)LIM_UNKNOWN;
    core->have_limit_sample = false;
    core->limit_sample_state = 0U;
    core->limit_sample_us = 0U;
}

static void limit_filter_seed(stepper_core_t *core, uint32_t timestamp_us)
{
    core->have_limit_sample = true;
    core->limit_sample_us = timestamp_us;
    core->limit_sample_state = limit_read_asserted(core) ? 1U : 0U;
}

static bool limit_filter_sample(stepper_core_t *core, uint32_t timestamp_us)
{
    bool asserted;

    if (!core->have_limit_sample) {
        limit_filter_seed(core, timestamp_us);
        return false;
    }
    if (timestamp_us == core->limit_sample_us) {
        return false;
    }
    asserted = limit_read_asserted(core);
    if ((asserted ? 1U : 0U) == core->limit_sample_state) {
        core->limit_deb_state = (uint8_t)(asserted ? LIM_ASSERTED : LIM_INACTIVE);
    }
    core->limit_sample_state = asserted ? 1U : 0U;
    core->limit_sample_us = timestamp_us;
    return true;
}

static bool limit_state_known(const stepper_core_t *core)
{
    return core->limit_deb_state != (uint8_t)LIM_UNKNOWN;
}

static bool limit_is_asserted(const stepper_core_t *core)
{
    return core->limit_deb_state == (uint8_t)LIM_ASSERTED;
}

static void enter_idle(stepper_core_t *core)
{
    core->profile_active = false;
    core->decel_active = false;
    core->homing_active = false;
    core->state = (uint8_t)ST_IDLE;
    core->event_kind = (uint8_t)EV_NONE;
    core->stop_requested = false;
    core->limit_consec = 0U;
    core->startup_stage = 0U;
    core->startup_home_pending = false;
}

static void enter_fault(stepper_core_t *core, uint8_t fault)
{
    core->faults = (uint8_t)(core->faults | fault);
    core->profile_active = false;
    core->decel_active = false;
    core->homing_active = false;
    core->state = (uint8_t)ST_FAULT;
    core->event_kind = (uint8_t)EV_NONE;
    core->stop_requested = false;
    core->limit_consec = 0U;
    core->startup_stage = 0U;
    core->startup_home_pending = false;
}

static void set_defaults(stepper_core_t *core)
{
    core->speed = 200U;
    core->accel = 400U;
    core->pulse = 10U;
    core->dir_setup = 2U;
    core->dir_hold = 2U;
    core->dir_inv = 0U;
    core->microstep = 16U;
    core->dry_run = 0U;
    core->home_speed = 100U;
    core->home_backoff = 50U;
    core->home_limit = 100000U;
    core->home_dir = (int8_t)-1;
    core->limit_en = 1U;
    core->late_thresh = 10U;
    core->limit_pol = 0U;
}

static void reset_core_state(stepper_core_t *core)
{
    hal_cancel_schedule();
    memset(core, 0, sizeof(*core));
    set_defaults(core);
    core->state = (uint8_t)ST_IDLE;
    core->event_kind = (uint8_t)EV_NONE;
    core->profile_mode = (uint8_t)PM_NORMAL;
    core->dir_level_written = false;
    core->step_high = false;
    hal_step_write(false);
    hal_dir_write(false);
    hal_microstep_write(core->microstep);
}

/* Restoring digit-by-digit integer square root returning Q16.16. */
static uint64_t isqrt_q16(uint64_t radicand)
{
    uint64_t root = 0U;
    uint64_t rem = 0U;
    uint64_t bit = 1ULL << 62;
    int i;

    while (bit > radicand) {
        bit >>= 2;
    }
    while (bit != 0U) {
        uint64_t pair = (radicand / bit) & 3ULL;
        uint64_t trial = (root << 2) | 1ULL;

        rem = (rem << 2) | pair;
        if (rem >= trial) {
            rem -= trial;
            root = (root << 1) | 1ULL;
        } else {
            root <<= 1;
        }
        bit >>= 2;
    }
    for (i = 0; i < 16; ++i) {
        uint64_t trial = (root << 2) | 1ULL;

        rem <<= 2;
        if (rem >= trial) {
            rem -= trial;
            root = (root << 1) | 1ULL;
        } else {
            root <<= 1;
        }
    }
    return root;
}

static uint64_t profile_time_q16(const stepper_core_t *core, uint32_t n)
{
    if (n == 0U) {
        return 0U;
    }
    if (n <= core->move_n_acc) {
        uint64_t radicand = (2ULL * (uint64_t)n * 1000000000000ULL) /
                            (uint64_t)core->move_accel;
        return isqrt_q16(radicand);
    }
    if (n > (core->move_D - core->move_n_dec)) {
        uint64_t remaining = (uint64_t)(core->move_D - n);
        uint64_t radicand = (2ULL * remaining * 1000000000000ULL) /
                            (uint64_t)core->move_accel;
        uint64_t square = isqrt_q16(radicand);
        return core->move_t_total_q16 - square;
    }
    {
        uint64_t step_term = ((uint64_t)n * 1000000ULL * 65536ULL) /
                             (uint64_t)core->move_vmax;
        uint64_t accel_term = ((uint64_t)core->move_vmax * 1000000ULL *
                               65536ULL) /
                              (2ULL * (uint64_t)core->move_accel);
        return step_term + accel_term;
    }
}

static uint8_t phase_for_step(const stepper_core_t *core, uint32_t n)
{
    if (n <= core->move_n_acc) {
        return (uint8_t)ST_ACCEL;
    }
    if (n > (core->move_D - core->move_n_dec)) {
        return (uint8_t)ST_DECEL;
    }
    return (uint8_t)ST_CRUISE;
}

static uint8_t hal_kind_for_event(uint8_t event_kind)
{
    switch (event_kind) {
    case (uint8_t)EV_DIR_THEN_STEP:
    case (uint8_t)EV_DIR_SETUP:
        return (uint8_t)HAL_CB_DIR;
    case (uint8_t)EV_STEP_RISE:
        return (uint8_t)HAL_CB_STEP_RISE;
    case (uint8_t)EV_STEP_FALL:
        return (uint8_t)HAL_CB_STEP_FALL;
    case (uint8_t)EV_INIT_SAMPLE:
        return (uint8_t)HAL_CB_SAMPLE;
    default:
        return (uint8_t)HAL_CB_NONE;
    }
}

static void schedule_event_at(stepper_core_t *core, uint32_t target_tick,
                              uint8_t event_kind)
{
    uint32_t now = hal_time_us();
    int32_t diff = (int32_t)(target_tick - now);
    uint32_t delay = (diff > 0) ? (uint32_t)diff : 0U;

    core->event_kind = event_kind;
    core->event_target_us = now + delay;
    hal_schedule_kind_us(hal_kind_for_event(event_kind), delay, timer_callback);
}

static void schedule_init_sample(stepper_core_t *core)
{
    uint32_t target = core->limit_sample_us + 1U;

    schedule_event_at(core, target, (uint8_t)EV_INIT_SAMPLE);
}

static void schedule_step_rise(stepper_core_t *core, uint32_t step)
{
    uint64_t t_q16 = profile_time_q16(core, step);
    uint64_t rounded_us = (t_q16 + 32768ULL) >> 16;
    uint32_t target_tick = core->move_start_us + (uint32_t)rounded_us;

    schedule_event_at(core, target_tick, (uint8_t)EV_STEP_RISE);
}

static uint64_t decel_time_q16(const stepper_core_t *core, uint32_t j)
{
    uint32_t remaining;
    uint64_t radicand;
    uint64_t square;

    if (j == 0U) {
        return 0U;
    }
    remaining = core->decel_N - j;
    radicand = (2ULL * (uint64_t)remaining * 1000000000000ULL) /
               (uint64_t)core->move_accel;
    square = isqrt_q16(radicand);
    return core->decel_t_total_q16 - square;
}

static void schedule_decel_rise(stepper_core_t *core, uint32_t j)
{
    uint64_t t_q16 = decel_time_q16(core, j);
    uint64_t rounded_us = (t_q16 + 32768ULL) >> 16;
    uint32_t target_tick = core->decel_start_us + (uint32_t)rounded_us;

    schedule_event_at(core, target_tick, (uint8_t)EV_STEP_RISE);
}

static void start_stop_decel(stepper_core_t *core, uint32_t now)
{
    uint64_t v0_q16;
    uint64_t vmax_q16;
    uint64_t distance;
    uint32_t n = core->move_n;

    core->stop_requested = false;
    core->decel_active = false;
    if (core->homing_active || (core->profile_mode != (uint8_t)PM_NORMAL) ||
        !core->profile_active) {
        enter_idle(core);
        return;
    }
    if ((n == 0U) || (n >= core->move_D)) {
        enter_idle(core);
        return;
    }

    if (n <= core->move_n_acc) {
        uint64_t radicand = 2ULL * (uint64_t)core->move_accel * (uint64_t)n;
        v0_q16 = isqrt_q16(radicand);
    } else if (n > (core->move_D - core->move_n_dec)) {
        uint32_t remaining = core->move_D - n;
        uint64_t radicand = 2ULL * (uint64_t)core->move_accel *
                            (uint64_t)remaining;
        v0_q16 = isqrt_q16(radicand);
    } else {
        v0_q16 = (uint64_t)core->move_vmax << 16;
    }

    vmax_q16 = (uint64_t)core->move_vmax << 16;
    if (v0_q16 > vmax_q16) {
        v0_q16 = vmax_q16;
    }
    if (v0_q16 == 0U) {
        enter_idle(core);
        return;
    }

    distance = (v0_q16 * v0_q16) /
               (2ULL * (uint64_t)core->move_accel * (1ULL << 32));
    if (distance == 0U) {
        enter_idle(core);
        return;
    }

    core->decel_active = true;
    core->profile_active = false;
    core->homing_active = false;
    core->decel_N = (uint32_t)distance;
    core->decel_j = 0U;
    core->decel_v0_q16 = v0_q16;
    core->decel_start_us = now;
    core->decel_t_total_q16 = (v0_q16 * 1000000ULL) /
                              (uint64_t)core->move_accel;
    core->state = (uint8_t)ST_DECEL;
    schedule_decel_rise(core, 1U);
}

static void begin_profile(stepper_core_t *core, int8_t dir, uint32_t dist,
                          uint32_t vmax, uint32_t accel, uint8_t mode,
                          bool gate_first_step)
{
    uint64_t n_acc_cap = ((uint64_t)vmax * (uint64_t)vmax) /
                         (2ULL * (uint64_t)accel);

    core->profile_active = true;
    core->move_D = dist;
    core->move_n = 0U;
    core->move_dir = dir;
    core->move_vmax = vmax;
    core->move_accel = accel;
    core->profile_mode = mode;
    core->stop_requested = false;
    core->startup_stage = 0U;
    core->startup_home_pending = false;

    if ((uint64_t)dist <= (2ULL * n_acc_cap)) {
        uint64_t radicand = (4ULL * (uint64_t)dist * 1000000000000ULL) /
                            (uint64_t)accel;
        core->move_n_acc = dist / 2U;
        core->move_n_dec = dist - core->move_n_acc;
        core->move_t_total_q16 = isqrt_q16(radicand);
    } else {
        core->move_n_acc = (uint32_t)n_acc_cap;
        core->move_n_dec = (uint32_t)n_acc_cap;
        core->move_t_total_q16 =
            ((uint64_t)dist * 1000000ULL * 65536ULL) / (uint64_t)vmax +
            ((uint64_t)vmax * 1000000ULL * 65536ULL) / (uint64_t)accel;
    }

    if (mode == (uint8_t)PM_NORMAL) {
        core->state = phase_for_step(core, 1U);
    } else {
        core->state = (uint8_t)ST_HOMING;
    }

    if (core->dry_run != 0U) {
        core->move_start_us = hal_time_us();
        core->startup_stage = gate_first_step ? 1U : 0U;
        schedule_step_rise(core, 1U);
        return;
    }

    {
        bool desired = ((dir > 0) ? true : false) ^ (core->dir_inv != 0U);
        uint32_t now = hal_time_us();

        if (desired == core->dir_level_written) {
            core->move_start_us = now;
            core->startup_stage = gate_first_step ? 1U : 0U;
            schedule_step_rise(core, 1U);
        } else {
            uint32_t change_tick = now;

            if (core->have_hw_rise) {
                uint32_t elapsed = now - core->hw_last_rise_us;
                if (elapsed < core->dir_hold) {
                    change_tick = now + (core->dir_hold - elapsed);
                }
            }
            if (change_tick == now) {
                uint32_t post_write;
                hal_dir_write(desired);
                post_write = hal_time_us();
                core->dir_level_written = desired;
                core->dir_post_us = post_write;
                core->move_start_us = post_write + core->dir_setup;
                if (gate_first_step) {
                    core->startup_stage = 2U;
                    schedule_event_at(core, post_write,
                                      (uint8_t)EV_DIR_SETUP);
                } else {
                    schedule_step_rise(core, 1U);
                }
            } else {
                core->pending_dir_level = desired;
                core->startup_stage = gate_first_step ? 2U : 0U;
                schedule_event_at(core, change_tick,
                                  (uint8_t)EV_DIR_THEN_STEP);
            }
        }
    }
}

static void begin_homing_approach(stepper_core_t *core)
{
    begin_profile(core, core->home_dir, core->home_limit, core->home_speed,
                  core->accel, (uint8_t)PM_HOME_APPROACH, false);
}

static void home_start_after_filter(stepper_core_t *core)
{
    core->startup_home_pending = false;
    if (limit_is_asserted(core)) {
        if (core->home_backoff == 0U) {
            enter_fault(core, (uint8_t)STEPPER_FAULT_HOMING_FAILED);
        } else {
            begin_profile(core, (int8_t)(-core->home_dir),
                          core->home_backoff, core->home_speed,
                          core->accel, (uint8_t)PM_HOME_RELEASE, false);
        }
    } else {
        begin_homing_approach(core);
    }
}

static void homing_after_pulse(stepper_core_t *core)
{
    if (core->profile_mode == (uint8_t)PM_HOME_RELEASE) {
        if (core->limit_deb_state == (uint8_t)LIM_INACTIVE) {
            core->profile_active = false;
            begin_homing_approach(core);
        } else if (core->move_n >= core->move_D) {
            enter_fault(core, (uint8_t)STEPPER_FAULT_HOMING_FAILED);
        } else {
            schedule_step_rise(core, core->move_n + 1U);
        }
    } else if (core->profile_mode == (uint8_t)PM_HOME_APPROACH) {
        if (limit_is_asserted(core)) {
            core->profile_active = false;
            if (core->home_backoff == 0U) {
                enter_fault(core, (uint8_t)STEPPER_FAULT_HOMING_FAILED);
            } else {
                begin_profile(core, (int8_t)(-core->home_dir),
                              core->home_backoff, core->home_speed,
                              core->accel, (uint8_t)PM_HOME_BACKOFF, false);
            }
        } else if (core->move_n >= core->move_D) {
            enter_fault(core, (uint8_t)STEPPER_FAULT_HOMING_FAILED);
        } else {
            schedule_step_rise(core, core->move_n + 1U);
        }
    } else if (core->profile_mode == (uint8_t)PM_HOME_BACKOFF) {
        if (core->move_n >= core->move_D) {
            if (limit_is_asserted(core)) {
                enter_fault(core, (uint8_t)STEPPER_FAULT_HOMING_FAILED);
            } else {
                core->position = 0;
                enter_idle(core);
            }
        } else {
            schedule_step_rise(core, core->move_n + 1U);
        }
    }
}

static uint32_t pulse_floor_us(const stepper_core_t *core)
{
    return (core->pulse < 1U) ? 1U : core->pulse;
}

static void on_step_rise(stepper_core_t *core, uint32_t now)
{
    uint32_t write_ts = now;
    uint32_t pulse_min;

    core->event_kind = (uint8_t)EV_NONE;

    if (core->stop_requested) {
        if (core->homing_active || !core->profile_active) {
            enter_idle(core);
        } else {
            start_stop_decel(core, now);
        }
        return;
    }

    if (core->startup_stage == 1U) {
        (void)limit_filter_sample(core, now);
        if (!limit_state_known(core)) {
            core->startup_stage = 3U;
            schedule_init_sample(core);
            return;
        }
        core->startup_stage = 0U;
        if ((core->profile_mode == (uint8_t)PM_NORMAL) &&
            (core->limit_en != 0U) && limit_is_asserted(core)) {
            enter_fault(core, (uint8_t)STEPPER_FAULT_LIMIT_HIT);
            return;
        }
    }

    if (core->dry_run == 0U) {
        hal_step_write(true);
        core->step_high = true;
        write_ts = hal_time_us();
        core->hw_last_rise_us = write_ts;
        core->have_hw_rise = true;
    }

    if (core->have_last_fall) {
        uint32_t low_time = write_ts - core->last_fall_us;
        pulse_min = pulse_floor_us(core);
        if ((low_time < pulse_min) || (low_time < 1U)) {
            if ((core->dry_run == 0U) && core->step_high) {
                hal_step_write(false);
                core->step_high = false;
            }
            enter_fault(core, (uint8_t)STEPPER_FAULT_PULSE_TOO_SHORT);
            return;
        }
    }

    core->move_n++;
    if (core->decel_active) {
        core->decel_j++;
        core->state = (uint8_t)ST_DECEL;
    } else if (core->profile_mode == (uint8_t)PM_NORMAL) {
        core->state = phase_for_step(core, core->move_n);
    } else {
        core->state = (uint8_t)ST_HOMING;
    }

    core->position = (int32_t)((int64_t)core->position +
                               ((core->move_dir > 0) ? 1 : -1));
    core->step_count++;
    if (core->have_prev_rise) {
        core->last_interval_us = write_ts - core->prev_rise_us;
    } else {
        core->last_interval_us = 0U;
    }
    core->have_prev_rise = true;
    core->prev_rise_us = write_ts;
    core->rise_time_us = write_ts;

    pulse_min = pulse_floor_us(core);
    schedule_event_at(core, write_ts + pulse_min, (uint8_t)EV_STEP_FALL);
}

static void on_step_fall(stepper_core_t *core, uint32_t now)
{
    uint32_t high_time = now - core->rise_time_us;
    uint32_t pulse_min = pulse_floor_us(core);

    core->event_kind = (uint8_t)EV_NONE;
    if (core->dry_run == 0U) {
        hal_step_write(false);
        core->step_high = false;
    }
    core->last_fall_us = now;
    core->have_last_fall = true;

    if ((high_time < pulse_min) || (high_time < 1U)) {
        enter_fault(core, (uint8_t)STEPPER_FAULT_PULSE_TOO_SHORT);
        return;
    }

    (void)limit_filter_sample(core, now);

    if (core->stop_requested) {
        if (core->homing_active || !core->profile_active) {
            enter_idle(core);
        } else {
            start_stop_decel(core, now);
        }
        return;
    }
    if (core->homing_active) {
        homing_after_pulse(core);
        return;
    }
    if (!core->decel_active && !core->profile_active) {
        return;
    }
    if ((core->limit_en != 0U) && limit_is_asserted(core)) {
        enter_fault(core, (uint8_t)STEPPER_FAULT_LIMIT_HIT);
        return;
    }
    if (core->decel_active) {
        if (core->decel_j >= core->decel_N) {
            enter_idle(core);
        } else {
            schedule_decel_rise(core, core->decel_j + 1U);
        }
        return;
    }
    if (core->move_n >= core->move_D) {
        enter_idle(core);
        return;
    }
    schedule_step_rise(core, core->move_n + 1U);
}

static void on_dir_then_step(stepper_core_t *core, uint32_t now)
{
    uint32_t post_write;

    (void)now;
    core->event_kind = (uint8_t)EV_NONE;
    if (core->stop_requested) {
        enter_idle(core);
        return;
    }
    hal_dir_write(core->pending_dir_level);
    post_write = hal_time_us();
    core->dir_level_written = core->pending_dir_level;
    core->dir_post_us = post_write;
    core->move_start_us = post_write + core->dir_setup;

    if (core->startup_stage == 2U) {
        (void)limit_filter_sample(core, post_write);
        if (!limit_state_known(core)) {
            core->startup_stage = 3U;
            schedule_init_sample(core);
            return;
        }
        core->startup_stage = 0U;
        if ((core->profile_mode == (uint8_t)PM_NORMAL) &&
            (core->limit_en != 0U) && limit_is_asserted(core)) {
            enter_fault(core, (uint8_t)STEPPER_FAULT_LIMIT_HIT);
            return;
        }
    }
    schedule_step_rise(core, 1U);
}

static void on_dir_setup(stepper_core_t *core, uint32_t now)
{
    (void)now;
    core->event_kind = (uint8_t)EV_NONE;
    if (core->stop_requested) {
        enter_idle(core);
        return;
    }
    if (core->startup_stage == 2U) {
        (void)limit_filter_sample(core, core->dir_post_us);
        if (!limit_state_known(core)) {
            core->startup_stage = 3U;
            schedule_init_sample(core);
            return;
        }
        core->startup_stage = 0U;
        if ((core->profile_mode == (uint8_t)PM_NORMAL) &&
            (core->limit_en != 0U) && limit_is_asserted(core)) {
            enter_fault(core, (uint8_t)STEPPER_FAULT_LIMIT_HIT);
            return;
        }
    }
    schedule_step_rise(core, 1U);
}

static void on_init_sample(stepper_core_t *core, uint32_t now)
{
    core->event_kind = (uint8_t)EV_NONE;

    if (core->stop_requested) {
        if (core->homing_active || !core->profile_active) {
            enter_idle(core);
        } else {
            start_stop_decel(core, now);
        }
        return;
    }

    if (core->startup_home_pending) {
        (void)limit_filter_sample(core, now);
        if (!limit_state_known(core)) {
            schedule_init_sample(core);
            return;
        }
        home_start_after_filter(core);
        return;
    }

    if ((core->startup_stage == 1U) || (core->startup_stage == 3U)) {
        (void)limit_filter_sample(core, now);
        if (!limit_state_known(core)) {
            schedule_init_sample(core);
            return;
        }
        core->startup_stage = 0U;
        if ((core->profile_mode == (uint8_t)PM_NORMAL) &&
            (core->limit_en != 0U) && limit_is_asserted(core)) {
            enter_fault(core, (uint8_t)STEPPER_FAULT_LIMIT_HIT);
            return;
        }
        schedule_step_rise(core, 1U);
    }
}

static void timer_callback(uint32_t now_us)
{
    stepper_core_t *core = g_core;
    int32_t lateness;

    if (core == NULL) {
        return;
    }
    lateness = (int32_t)(now_us - core->event_target_us);
    if (lateness > 0) {
        uint32_t positive = (uint32_t)lateness;

        if (positive > core->late_max) {
            core->late_max = positive;
        }
        if (positive > core->late_thresh) {
            core->faults = (uint8_t)(core->faults |
                                     STEPPER_FAULT_LATE_CALLBACK);
            if (core->late_count < UINT32_MAX) {
                core->late_count++;
            }
        }
    }
    switch (core->event_kind) {
    case (uint8_t)EV_DIR_THEN_STEP:
        on_dir_then_step(core, now_us);
        break;
    case (uint8_t)EV_DIR_SETUP:
        on_dir_setup(core, now_us);
        break;
    case (uint8_t)EV_INIT_SAMPLE:
        on_init_sample(core, now_us);
        break;
    case (uint8_t)EV_STEP_RISE:
        on_step_rise(core, now_us);
        break;
    case (uint8_t)EV_STEP_FALL:
        on_step_fall(core, now_us);
        break;
    default:
        break;
    }
}

static char ascii_upper(char ch)
{
    if ((ch >= 'a') && (ch <= 'z')) {
        return (char)(ch - ('a' - 'A'));
    }
    return ch;
}

static bool parse_i64(const char *text, int64_t *out)
{
    size_t i = 0U;
    bool negative = false;
    uint64_t limit;
    uint64_t value = 0U;

    if ((text == NULL) || (text[0] == '\0')) {
        return false;
    }
    if ((text[0] == '+') || (text[0] == '-')) {
        negative = (text[0] == '-');
        i = 1U;
    }
    if (text[i] == '\0') {
        return false;
    }
    limit = negative ? ((uint64_t)INT64_MAX + 1ULL) : (uint64_t)INT64_MAX;
    for (; text[i] != '\0'; ++i) {
        char ch = text[i];
        uint64_t digit;

        if ((ch < '0') || (ch > '9')) {
            return false;
        }
        digit = (uint64_t)(ch - '0');
        if (value > ((limit - digit) / 10ULL)) {
            return false;
        }
        value = (value * 10ULL) + digit;
    }
    if (negative) {
        if (value == ((uint64_t)INT64_MAX + 1ULL)) {
            *out = INT64_MIN;
        } else {
            *out = -(int64_t)value;
        }
    } else {
        *out = (int64_t)value;
    }
    return true;
}

static int find_param(const char *name)
{
    int i;

    for (i = 0; i < (int)P_COUNT; ++i) {
        if (strcmp(name, param_names[i]) == 0) {
            return i;
        }
    }
    return -1;
}

static int64_t get_param_value(const stepper_core_t *core, int id)
{
    switch (id) {
    case P_SPEED: return (int64_t)core->speed;
    case P_ACCEL: return (int64_t)core->accel;
    case P_PULSE: return (int64_t)core->pulse;
    case P_DIRSETUP: return (int64_t)core->dir_setup;
    case P_DIRHOLD: return (int64_t)core->dir_hold;
    case P_DIRINV: return (int64_t)core->dir_inv;
    case P_MICROSTEP: return (int64_t)core->microstep;
    case P_DRYRUN: return (int64_t)core->dry_run;
    case P_HOMESPEED: return (int64_t)core->home_speed;
    case P_HOMEBACKOFF: return (int64_t)core->home_backoff;
    case P_HOMELIMIT: return (int64_t)core->home_limit;
    case P_HOMEDIR: return (int64_t)core->home_dir;
    case P_LIMITEN: return (int64_t)core->limit_en;
    case P_LATETHRESH: return (int64_t)core->late_thresh;
    case P_LIMITPOL: return (int64_t)core->limit_pol;
    default: return 0;
    }
}

static bool set_param_value(stepper_core_t *core, int id, int64_t value)
{
    switch (id) {
    case P_SPEED:
        if ((value < 1) || (value > 4000)) {
            return false;
        }
        if ((1000000U / (uint32_t)value) < (2U * core->pulse + 1U)) {
            return false;
        }
        core->speed = (uint32_t)value;
        return true;
    case P_ACCEL:
        if ((value < 1) || (value > 100000)) {
            return false;
        }
        core->accel = (uint32_t)value;
        return true;
    case P_PULSE:
        if ((value < 1) || (value > 1000)) {
            return false;
        }
        if ((1000000U / core->speed) < (2U * (uint32_t)value + 1U)) {
            return false;
        }
        if ((1000000U / core->home_speed) < (2U * (uint32_t)value + 1U)) {
            return false;
        }
        core->pulse = (uint32_t)value;
        return true;
    case P_DIRSETUP:
        if ((value < 1) || (value > 1000)) {
            return false;
        }
        core->dir_setup = (uint32_t)value;
        return true;
    case P_DIRHOLD:
        if ((value < 1) || (value > 1000)) {
            return false;
        }
        core->dir_hold = (uint32_t)value;
        return true;
    case P_DIRINV:
        if ((value != 0) && (value != 1)) {
            return false;
        }
        core->dir_inv = (uint8_t)value;
        return true;
    case P_MICROSTEP:
        if ((value != 1) && (value != 2) && (value != 4) &&
            (value != 8) && (value != 16)) {
            return false;
        }
        core->microstep = (uint8_t)value;
        hal_microstep_write(core->microstep);
        return true;
    case P_DRYRUN:
        if ((value != 0) && (value != 1)) {
            return false;
        }
        core->dry_run = (uint8_t)value;
        return true;
    case P_HOMESPEED:
        if ((value < 1) || (value > 1000)) {
            return false;
        }
        if ((1000000U / (uint32_t)value) < (2U * core->pulse + 1U)) {
            return false;
        }
        core->home_speed = (uint32_t)value;
        return true;
    case P_HOMEBACKOFF:
        if ((value < 0) || (value > 100000)) {
            return false;
        }
        core->home_backoff = (uint32_t)value;
        return true;
    case P_HOMELIMIT:
        if ((value < 70000) || (value > 1000000)) {
            return false;
        }
        core->home_limit = (uint32_t)value;
        return true;
    case P_HOMEDIR:
        if ((value != -1) && (value != 1)) {
            return false;
        }
        core->home_dir = (int8_t)value;
        return true;
    case P_LIMITEN:
        if ((value != 0) && (value != 1)) {
            return false;
        }
        core->limit_en = (uint8_t)value;
        return true;
    case P_LATETHRESH:
        if ((value < 0) || (value > 1000000)) {
            return false;
        }
        core->late_thresh = (uint32_t)value;
        return true;
    case P_LIMITPOL:
        if ((value != 0) && (value != 1)) {
            return false;
        }
        if ((uint8_t)value != core->limit_pol) {
            core->limit_pol = (uint8_t)value;
            limit_filter_reset(core);
        }
        return true;
    default:
        return false;
    }
}

static const char *state_name(uint8_t state)
{
    switch (state) {
    case ST_IDLE: return "IDLE";
    case ST_ACCEL: return "ACCEL";
    case ST_CRUISE: return "CRUISE";
    case ST_DECEL: return "DECEL";
    case ST_HOMING: return "HOMING";
    case ST_FAULT: return "FAULT";
    default: return "IDLE";
    }
}

static void reply_text(char *reply, size_t reply_size, const char *text)
{
    if (reply_size > 0U) {
        (void)snprintf(reply, reply_size, "%s", text);
    }
}

void stepper_core_init(stepper_core_t *core)
{
    g_core = core;
    reset_core_state(core);
}

void stepper_core_command(stepper_core_t *core, const char *line,
                          char *reply, size_t reply_size)
{
    char buffer[66];
    char *tokens[8];
    int token_count = 0;
    size_t len;
    char *cursor;

    if ((reply != NULL) && (reply_size > 0U)) {
        reply[0] = '\0';
    }
    if ((line == NULL) || (reply == NULL) || (reply_size == 0U)) {
        return;
    }

    len = strlen(line);
    if ((len > 0U) && (line[len - 1U] == '\n')) {
        len--;
    }
    if ((len > 0U) && (line[len - 1U] == '\r')) {
        len--;
    }
    if (len > 64U) {
        reply_text(reply, reply_size, "ERR SYNTAX");
        return;
    }
    memcpy(buffer, line, len);
    buffer[len] = '\0';

    for (cursor = strtok(buffer, " \t"); cursor != NULL;
         cursor = strtok(NULL, " \t")) {
        size_t i;
        if (token_count >= 8) {
            token_count = 9;
            break;
        }
        for (i = 0U; cursor[i] != '\0'; ++i) {
            cursor[i] = ascii_upper(cursor[i]);
        }
        tokens[token_count] = cursor;
        token_count++;
    }

    if (token_count == 0) {
        reply_text(reply, reply_size, "ERR SYNTAX");
        return;
    }

    if (strcmp(tokens[0], "MOVE") == 0) {
        int64_t target;
        int64_t new_position;
        uint32_t dist;
        int8_t dir;

        if (token_count != 2) {
            reply_text(reply, reply_size, "ERR SYNTAX");
            return;
        }
        if (has_blocking_fault(core)) {
            core->faults = (uint8_t)(core->faults | STEPPER_FAULT_MOVE_REJECTED);
            reply_text(reply, reply_size, "ERR FAULT");
            return;
        }
        if (core->state != (uint8_t)ST_IDLE) {
            core->faults = (uint8_t)(core->faults | STEPPER_FAULT_MOVE_REJECTED);
            reply_text(reply, reply_size, "ERR BUSY");
            return;
        }
        if (!parse_i64(tokens[1], &target) ||
            (target > 1000000) || (target < -1000000)) {
            core->faults = (uint8_t)(core->faults | STEPPER_FAULT_MOVE_REJECTED);
            reply_text(reply, reply_size, "ERR RANGE");
            return;
        }
        new_position = (int64_t)core->position + target;
        if ((new_position < (int64_t)INT32_MIN) ||
            (new_position > (int64_t)INT32_MAX)) {
            core->faults = (uint8_t)(core->faults | STEPPER_FAULT_MOVE_REJECTED);
            reply_text(reply, reply_size, "ERR RANGE");
            return;
        }
        if (target == 0) {
            (void)snprintf(reply, reply_size, "OK MOVE 0");
            return;
        }
        dir = (target > 0) ? (int8_t)1 : (int8_t)-1;
        dist = (target > 0) ? (uint32_t)target : (uint32_t)(-target);
        core->homing_active = false;
        core->startup_home_pending = false;
        limit_filter_reset(core);
        limit_filter_seed(core, hal_time_us());
        begin_profile(core, dir, dist, core->speed, core->accel,
                      (uint8_t)PM_NORMAL, true);
        (void)snprintf(reply, reply_size, "OK MOVE %lld", (long long)target);
        return;
    }

    if (strcmp(tokens[0], "HOME") == 0) {
        if (token_count != 1) {
            reply_text(reply, reply_size, "ERR SYNTAX");
            return;
        }
        if (has_blocking_fault(core)) {
            core->faults = (uint8_t)(core->faults | STEPPER_FAULT_MOVE_REJECTED);
            reply_text(reply, reply_size, "ERR FAULT");
            return;
        }
        if (core->state != (uint8_t)ST_IDLE) {
            core->faults = (uint8_t)(core->faults | STEPPER_FAULT_MOVE_REJECTED);
            reply_text(reply, reply_size, "ERR BUSY");
            return;
        }
        core->homing_active = true;
        core->profile_active = false;
        core->limit_consec = 0U;
        core->state = (uint8_t)ST_HOMING;
        core->event_kind = (uint8_t)EV_NONE;
        core->startup_stage = 0U;
        core->startup_home_pending = true;
        limit_filter_reset(core);
        limit_filter_seed(core, hal_time_us());
        schedule_init_sample(core);
        reply_text(reply, reply_size, "OK HOMING");
        return;
    }

    if (strcmp(tokens[0], "STOP") == 0) {
        if (token_count != 1) {
            reply_text(reply, reply_size, "ERR SYNTAX");
            return;
        }
        if (!is_motion_state(core->state)) {
            reply_text(reply, reply_size, "OK IDLE");
            return;
        }
        if (core->decel_active) {
            reply_text(reply, reply_size, "OK STOPPING");
            return;
        }
        if (core->homing_active) {
            if (!core->step_high) {
                hal_cancel_schedule();
                enter_idle(core);
            } else {
                core->stop_requested = true;
            }
            reply_text(reply, reply_size, "OK STOPPING");
            return;
        }
        if (!core->step_high) {
            hal_cancel_schedule();
            start_stop_decel(core, hal_time_us());
        } else {
            core->stop_requested = true;
        }
        reply_text(reply, reply_size, "OK STOPPING");
        return;
    }

    if (strcmp(tokens[0], "SET") == 0) {
        int id;
        int64_t value;

        if (token_count != 3) {
            reply_text(reply, reply_size, "ERR SYNTAX");
            return;
        }
        if (is_motion_state(core->state)) {
            reply_text(reply, reply_size, "ERR BUSY");
            return;
        }
        id = find_param(tokens[1]);
        if (id < 0) {
            reply_text(reply, reply_size, "ERR UNKNOWN");
            return;
        }
        if (!parse_i64(tokens[2], &value) ||
            !set_param_value(core, id, value)) {
            (void)snprintf(reply, reply_size, "ERR RANGE %s",
                           param_names[id]);
            return;
        }
        (void)snprintf(reply, reply_size, "OK %s %lld",
                       param_names[id], (long long)value);
        return;
    }

    if (strcmp(tokens[0], "GET") == 0) {
        int id;

        if (token_count != 2) {
            reply_text(reply, reply_size, "ERR SYNTAX");
            return;
        }
        id = find_param(tokens[1]);
        if (id < 0) {
            reply_text(reply, reply_size, "ERR UNKNOWN");
            return;
        }
        (void)snprintf(reply, reply_size, "OK %s %lld",
                       param_names[id],
                       (long long)get_param_value(core, id));
        return;
    }

    if (strcmp(tokens[0], "STATUS") == 0) {
        if (token_count != 1) {
            reply_text(reply, reply_size, "ERR SYNTAX");
            return;
        }
        (void)snprintf(reply, reply_size,
                       "STATUS state=%s pos=%ld steps=%llu "
                       "last_interval_us=%lu late=%lu late_max=%lu "
                       "faults=0x%02x",
                       state_name(core->state),
                       (long)core->position,
                       (unsigned long long)core->step_count,
                       (unsigned long)core->last_interval_us,
                       (unsigned long)core->late_count,
                       (unsigned long)core->late_max,
                       (unsigned int)core->faults);
        return;
    }

    if (strcmp(tokens[0], "CLEARFAULT") == 0) {
        if (token_count != 1) {
            reply_text(reply, reply_size, "ERR SYNTAX");
            return;
        }
        if (is_motion_state(core->state)) {
            reply_text(reply, reply_size, "ERR BUSY");
            return;
        }
        hal_cancel_schedule();
        core->faults = 0U;
        core->profile_active = false;
        core->decel_active = false;
        core->homing_active = false;
        core->stop_requested = false;
        core->event_kind = (uint8_t)EV_NONE;
        core->startup_stage = 0U;
        core->startup_home_pending = false;
        core->state = (uint8_t)ST_IDLE;
        reply_text(reply, reply_size, "OK");
        return;
    }

    if (strcmp(tokens[0], "RESET") == 0) {
        if (token_count != 1) {
            reply_text(reply, reply_size, "ERR SYNTAX");
            return;
        }
        if (is_motion_state(core->state)) {
            reply_text(reply, reply_size, "ERR BUSY");
            return;
        }
        reset_core_state(core);
        reply_text(reply, reply_size, "OK RESET");
        return;
    }

    reply_text(reply, reply_size, "ERR UNKNOWN");
}
