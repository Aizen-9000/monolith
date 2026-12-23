#include "pins.h"
#include "hal_rp2040.h"
#include "stepper_hal.h"

#include <hardware/gpio.h>
#include <hardware/sync.h>
#include <pico/stdlib.h>
#include <pico/time.h>

static alarm_pool_t *hal_alarm_pool;
static alarm_id_t hal_pending_alarm;
static void (*hal_pending_callback)(uint32_t now_us);

static volatile bool hal_profile_active;
static bool hal_profile_in_alarm;
static uint32_t hal_profile_pulse_us;
static uint32_t hal_profile_alarm_start_us;
static uint32_t hal_profile_target_us;
static bool hal_profile_target_valid;
static hal_profile_stats_t hal_profile_stats;

static void set_gpio_output(unsigned int pin, bool level)
{
    gpio_init(pin);
    gpio_put(pin, level ? 1U : 0U);
    gpio_set_dir(pin, GPIO_OUT);
}

static void set_enable(bool enabled)
{
    if (PIN_ENABLE_ACTIVE_LOW != 0) {
        gpio_put(PIN_ENABLE, enabled ? 0U : 1U);
    } else {
        gpio_put(PIN_ENABLE, enabled ? 1U : 0U);
    }
}

static int64_t alarm_callback(alarm_id_t id, void *user_data)
{
    void (*callback)(uint32_t now_us);

    (void)id;
    (void)user_data;

    hal_pending_alarm = 0;
    callback = hal_pending_callback;
    hal_pending_callback = NULL;
    if (callback != NULL) {
        callback(time_us_32());
    }
    return 0;
}

static void profile_record_next(uint32_t duration_us)
{
    if ((hal_profile_stats.next_count == 0U) ||
        (duration_us < hal_profile_stats.next_min_us)) {
        hal_profile_stats.next_min_us = duration_us;
    }
    if ((hal_profile_stats.next_count == 0U) ||
        (duration_us > hal_profile_stats.next_max_us)) {
        hal_profile_stats.next_max_us = duration_us;
    }
    hal_profile_stats.next_total_us += (uint64_t)duration_us;
    hal_profile_stats.next_count++;
}

static void profile_record_callback(uint32_t duration_us)
{
    if ((hal_profile_stats.callback_count == 0U) ||
        (duration_us < hal_profile_stats.callback_min_us)) {
        hal_profile_stats.callback_min_us = duration_us;
    }
    if ((hal_profile_stats.callback_count == 0U) ||
        (duration_us > hal_profile_stats.callback_max_us)) {
        hal_profile_stats.callback_max_us = duration_us;
    }
    hal_profile_stats.callback_total_us += (uint64_t)duration_us;
    hal_profile_stats.callback_count++;
}

static int64_t alarm_callback_profiled(alarm_id_t id, void *user_data)
{
    void (*callback)(uint32_t now_us);
    uint32_t entry_us = time_us_32();
    uint32_t duration_us;

    (void)id;
    (void)user_data;

    hal_pending_alarm = 0;
    callback = hal_pending_callback;
    hal_pending_callback = NULL;

    if (hal_profile_target_valid) {
        if ((int32_t)(entry_us - hal_profile_target_us) > 0) {
            hal_profile_stats.late_count++;
        }
        hal_profile_target_valid = false;
    }

    hal_profile_alarm_start_us = entry_us;
    hal_profile_in_alarm = true;
    if (callback != NULL) {
        callback(entry_us);
    }
    hal_profile_in_alarm = false;
    duration_us = time_us_32() - entry_us;
    profile_record_callback(duration_us);
    return 0;
}

void hal_profile_begin(uint32_t pulse_us)
{
    hal_profile_stats_t empty = {0};

    hal_profile_active = false;
    hal_profile_stats = empty;
    hal_profile_pulse_us = pulse_us;
    hal_profile_alarm_start_us = 0U;
    hal_profile_target_us = 0U;
    hal_profile_target_valid = false;
    hal_profile_in_alarm = false;
    set_enable(false);
    hal_profile_active = true;
}

void hal_profile_end(void)
{
    hal_profile_active = false;
    hal_profile_in_alarm = false;
    hal_profile_target_valid = false;
}

void hal_profile_read(hal_profile_stats_t *stats)
{
    if (stats != NULL) {
        *stats = hal_profile_stats;
    }
}

void hal_rp2040_init(void)
{
    set_gpio_output(PIN_STEP, false);
    set_gpio_output(PIN_DIR, false);
    set_gpio_output(PIN_ENABLE, PIN_ENABLE_ACTIVE_LOW != 0);
    set_gpio_output(PIN_MS1, false);
    set_gpio_output(PIN_MS2, false);
    set_gpio_output(PIN_MS3, false);

    gpio_init(PIN_LIMIT_A);
    gpio_set_dir(PIN_LIMIT_A, GPIO_IN);
    gpio_pull_up(PIN_LIMIT_A);

    gpio_init(PIN_LIMIT_B);
    gpio_set_dir(PIN_LIMIT_B, GPIO_IN);
    gpio_pull_up(PIN_LIMIT_B);

    hal_pending_alarm = 0;
    hal_pending_callback = NULL;
    hal_alarm_pool = alarm_pool_create_with_unused_hardware_alarm(1U);
}

void hal_step_write(bool level)
{
    gpio_put(PIN_STEP, level ? 1U : 0U);
}

void hal_dir_write(bool level)
{
    gpio_put(PIN_DIR, level ? 1U : 0U);
}

bool hal_limit_read(void)
{
    return (!gpio_get(PIN_LIMIT_A)) || (!gpio_get(PIN_LIMIT_B));
}

uint32_t hal_time_us(void)
{
    return time_us_32();
}

static void hal_schedule_profiled_us(uint32_t delay_us,
                                     void (*callback)(uint32_t now_us))
{
    uint32_t irq_state;
    uint32_t now_us;

    if ((hal_alarm_pool == NULL) || (callback == NULL)) {
        return;
    }

    irq_state = save_and_disable_interrupts();
    now_us = time_us_32();
    if (hal_profile_in_alarm && (delay_us > hal_profile_pulse_us)) {
        profile_record_next(now_us - hal_profile_alarm_start_us);
    }
    if (hal_pending_alarm > 0) {
        (void)alarm_pool_cancel_alarm(hal_alarm_pool, hal_pending_alarm);
        hal_pending_alarm = 0;
    }
    hal_pending_callback = callback;
    hal_profile_target_us = now_us + delay_us;
    hal_profile_target_valid = true;
    hal_pending_alarm = alarm_pool_add_alarm_in_us(hal_alarm_pool,
                                                    (uint64_t)delay_us,
                                                    alarm_callback_profiled,
                                                    NULL, true);
    if (hal_pending_alarm <= 0) {
        hal_pending_alarm = 0;
        hal_pending_callback = NULL;
        hal_profile_target_valid = false;
    }
    restore_interrupts(irq_state);
}

void hal_schedule_us(uint32_t delay_us, void (*callback)(uint32_t now_us))
{
    uint32_t irq_state;

    if (hal_profile_active) {
        hal_schedule_profiled_us(delay_us, callback);
        return;
    }

    if ((hal_alarm_pool == NULL) || (callback == NULL)) {
        return;
    }

    irq_state = save_and_disable_interrupts();
    set_enable(true);
    if (hal_pending_alarm > 0) {
        (void)alarm_pool_cancel_alarm(hal_alarm_pool, hal_pending_alarm);
        hal_pending_alarm = 0;
    }
    hal_pending_callback = callback;
    hal_pending_alarm = alarm_pool_add_alarm_in_us(hal_alarm_pool,
                                                    (uint64_t)delay_us,
                                                    alarm_callback, NULL, true);
    if (hal_pending_alarm <= 0) {
        hal_pending_alarm = 0;
        hal_pending_callback = NULL;
    }
    restore_interrupts(irq_state);
}

void hal_cancel_schedule(void)
{
    uint32_t irq_state = save_and_disable_interrupts();

    if ((hal_alarm_pool != NULL) && (hal_pending_alarm > 0)) {
        (void)alarm_pool_cancel_alarm(hal_alarm_pool, hal_pending_alarm);
    }
    hal_pending_alarm = 0;
    hal_pending_callback = NULL;
    set_enable(false);
    restore_interrupts(irq_state);
}

void hal_microstep_write(uint8_t microsteps)
{
    bool ms1 = false;
    bool ms2 = false;
    bool ms3 = false;

    switch (microsteps) {
    case 1U:
        break;
    case 2U:
        ms1 = true;
        break;
    case 4U:
        ms2 = true;
        break;
    case 8U:
        ms1 = true;
        ms2 = true;
        break;
    case 16U:
        ms1 = true;
        ms2 = true;
        ms3 = true;
        break;
    default:
        break;
    }

    gpio_put(PIN_MS1, ms1 ? 1U : 0U);
    gpio_put(PIN_MS2, ms2 ? 1U : 0U);
    gpio_put(PIN_MS3, ms3 ? 1U : 0U);
}
