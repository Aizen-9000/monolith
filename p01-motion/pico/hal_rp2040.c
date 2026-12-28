#include "pins.h"
#include "hal_rp2040.h"
#include "stepper_hal.h"

#include <hardware/gpio.h>
#include <hardware/structs/nvic.h>
#include <hardware/sync.h>
#include <hardware/timer.h>
#include <pico/stdlib.h>
#include <pico/time.h>

#define HAL_ALARM_POOL_ENTRIES 2U

_Static_assert(HAL_ALARM_POOL_ENTRIES >= 2U,
               "HAL alarm pool requires at least two entries");

static alarm_pool_t *hal_alarm_pool;
static alarm_id_t hal_pending_alarm;
static void (*hal_pending_callback)(uint32_t now_us);
static bool hal_callback_active;
static bool hal_callback_scheduled;
static volatile bool hal_driver_on;
static uint32_t hal_alarm_irq = 0xFFU;
static uint32_t hal_lock_start_us;

static volatile bool hal_profile_active;
static bool hal_profile_in_alarm;
static uint32_t hal_profile_pulse_us;
static uint32_t hal_profile_alarm_start_us;
static uint32_t hal_profile_target_us;
static bool hal_profile_target_valid;
static hal_profile_stats_t hal_profile_stats;

static void set_gpio_output(unsigned int pin, bool level)
{
    gpio_set_function(pin, GPIO_FUNC_SIO);
    gpio_put(pin, level ? 1U : 0U);
    gpio_set_dir(pin, GPIO_OUT);
}

static void __not_in_flash_func(set_enable)(bool enabled)
{
    if (PIN_ENABLE_ACTIVE_LOW != 0) {
        gpio_put(PIN_ENABLE, enabled ? 0U : 1U);
    } else {
        gpio_put(PIN_ENABLE, enabled ? 1U : 0U);
    }
    hal_driver_on = enabled;
}

void __not_in_flash_func(hal_driver_enable)(void)
{
    if (!hal_driver_on) {
        set_enable(true);
    }
}

void __not_in_flash_func(hal_driver_disable)(void)
{
    if (hal_driver_on) {
        set_enable(false);
    }
}

bool __not_in_flash_func(hal_driver_enabled)(void)
{
    return hal_driver_on;
}

bool __not_in_flash_func(hal_alarm_pool_ready)(void)
{
    return hal_alarm_pool != NULL;
}

bool __not_in_flash_func(hal_alarm_scheduled)(void)
{
    return hal_pending_alarm > 0;
}

uint32_t __not_in_flash_func(hal_core_lock)(void)
{
    uint32_t bit;
    uint32_t start;

    if ((hal_alarm_pool == NULL) || (hal_alarm_irq >= 32U)) {
        return 0U;
    }
    bit = 1UL << hal_alarm_irq;
    if ((nvic_hw->iser & bit) == 0U) {
        return 0U;
    }
    start = time_us_32();
    nvic_hw->icer = bit;
    hal_lock_start_us = start;
    return 1U;
}

void __not_in_flash_func(hal_core_unlock)(uint32_t token)
{
    uint32_t bit;
    uint32_t duration;

    if (token == 0U) {
        return;
    }
    if ((hal_alarm_pool == NULL) || (hal_alarm_irq >= 32U)) {
        return;
    }
    bit = 1UL << hal_alarm_irq;
    duration = time_us_32() - hal_lock_start_us;
    nvic_hw->iser = bit;
    if (hal_profile_active) {
        if ((hal_profile_stats.critical_count == 0U) ||
            (duration < hal_profile_stats.critical_min_us)) {
            hal_profile_stats.critical_min_us = duration;
        }
        if ((hal_profile_stats.critical_count == 0U) ||
            (duration > hal_profile_stats.critical_max_us)) {
            hal_profile_stats.critical_max_us = duration;
        }
        hal_profile_stats.critical_total_us += (uint64_t)duration;
        hal_profile_stats.critical_count++;
    }
}

static int64_t __not_in_flash_func(alarm_callback)(alarm_id_t id,
                                                    void *user_data)
{
    void (*callback)(uint32_t now_us);

    (void)id;
    (void)user_data;

    hal_pending_alarm = 0;
    callback = hal_pending_callback;
    hal_pending_callback = NULL;
    hal_callback_active = true;
    hal_callback_scheduled = false;
    if (callback != NULL) {
        callback(time_us_32());
    }
    hal_callback_active = false;
    if ((callback != NULL) && !hal_callback_scheduled) {
        hal_step_write(false);
        hal_driver_disable();
    }
    return 0;
}

static void __not_in_flash_func(profile_record_next)(uint32_t duration_us)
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

static void __not_in_flash_func(profile_record_callback)(uint32_t duration_us)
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

static int64_t __not_in_flash_func(alarm_callback_profiled)(alarm_id_t id,
                                                            void *user_data)
{
    void (*callback)(uint32_t now_us);
    uint32_t entry_us = time_us_32();
    uint32_t duration_us;

    (void)id;
    (void)user_data;

    hal_pending_alarm = 0;
    callback = hal_pending_callback;
    hal_pending_callback = NULL;
    hal_callback_active = true;
    hal_callback_scheduled = false;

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
    hal_callback_active = false;
    if ((callback != NULL) && !hal_callback_scheduled) {
        hal_step_write(false);
        hal_driver_disable();
    }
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
    hal_callback_scheduled = false;
    hal_step_write(false);
    hal_driver_disable();
    hal_profile_active = true;
}

void hal_profile_end(void)
{
    hal_profile_active = false;
    hal_profile_in_alarm = false;
    hal_profile_target_valid = false;
    hal_callback_active = false;
    hal_callback_scheduled = false;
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
    hal_driver_on = false;

    gpio_init(PIN_LIMIT_A);
    gpio_set_dir(PIN_LIMIT_A, GPIO_IN);
    gpio_pull_up(PIN_LIMIT_A);

    gpio_init(PIN_LIMIT_B);
    gpio_set_dir(PIN_LIMIT_B, GPIO_IN);
    gpio_pull_up(PIN_LIMIT_B);

    hal_pending_alarm = 0;
    hal_pending_callback = NULL;
    hal_callback_active = false;
    hal_callback_scheduled = false;
    hal_alarm_pool =
        alarm_pool_create_with_unused_hardware_alarm(HAL_ALARM_POOL_ENTRIES);
    if (hal_alarm_pool != NULL) {
        uint alarm_num = alarm_pool_timer_alarm_num(hal_alarm_pool);
        hal_alarm_irq = hardware_alarm_get_irq_num(alarm_num);
    }
}

void __not_in_flash_func(hal_step_write)(bool level)
{
    gpio_put(PIN_STEP, level ? 1U : 0U);
}

void __not_in_flash_func(hal_dir_write)(bool level)
{
    gpio_put(PIN_DIR, level ? 1U : 0U);
}

uint32_t __not_in_flash_func(hal_limit_read)(void)
{
    uint32_t raw = 0U;

    if (gpio_get(PIN_LIMIT_A)) {
        raw |= 1U;
    }
    if (gpio_get(PIN_LIMIT_B)) {
        raw |= 2U;
    }
    return raw;
}

uint32_t __not_in_flash_func(hal_time_us)(void)
{
    return time_us_32();
}

static void __not_in_flash_func(hal_schedule_profiled_us)(
    uint32_t delay_us, void (*callback)(uint32_t now_us))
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
    if (hal_callback_active) {
        hal_callback_scheduled = (hal_pending_alarm > 0);
    }
    restore_interrupts(irq_state);
}

void __not_in_flash_func(hal_schedule_us)(uint32_t delay_us,
                                           void (*callback)(uint32_t now_us))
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
    if (hal_callback_active) {
        hal_callback_scheduled = (hal_pending_alarm > 0);
    }
    restore_interrupts(irq_state);
}

void __not_in_flash_func(hal_schedule_kind_us)(uint8_t kind, uint32_t delay_us,
                                                void (*callback)(uint32_t now_us))
{
    (void)kind;
    hal_schedule_us(delay_us, callback);
}

void __not_in_flash_func(hal_cancel_schedule)(void)
{
    uint32_t irq_state = save_and_disable_interrupts();

    if ((hal_alarm_pool != NULL) && (hal_pending_alarm > 0)) {
        (void)alarm_pool_cancel_alarm(hal_alarm_pool, hal_pending_alarm);
    }
    hal_pending_alarm = 0;
    hal_pending_callback = NULL;
    hal_profile_target_valid = false;
    hal_callback_scheduled = false;
    hal_step_write(false);
    restore_interrupts(irq_state);
}

void __not_in_flash_func(hal_microstep_write)(uint8_t microsteps)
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
