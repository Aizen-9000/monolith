#include "mock_hal.h"
#include "stepper_hal.h"

#include <stdlib.h>

#define MOCK_PIN_STEP 0U
#define MOCK_PIN_DIR 1U

static uint64_t mock_now;
static bool mock_pending;
static uint64_t mock_pending_time;
static void (*mock_pending_cb)(uint32_t now_us);
static uint64_t mock_late_next;

static bool mock_step;
static bool mock_dir;
static bool mock_limit;
static uint8_t mock_microstep_value;
static uint64_t mock_step_rise_count_value;
static uint64_t mock_last_step_rise_us;

static bool mock_record;
static mock_edge_t *mock_edges;
static size_t mock_edge_count_value;
static size_t mock_edge_capacity;
static bool mock_overflow;

static void mock_record_edge(uint8_t pin, bool level)
{
    mock_edge_t *grown;
    size_t new_cap;

    if (!mock_record) {
        return;
    }
    if (mock_edge_count_value == mock_edge_capacity) {
        new_cap = (mock_edge_capacity == 0U) ? 4096U : (mock_edge_capacity * 2U);
        grown = (mock_edge_t *)realloc(mock_edges, new_cap * sizeof(*mock_edges));
        if (grown == NULL) {
            mock_overflow = true;
            mock_record = false;
            return;
        }
        mock_edges = grown;
        mock_edge_capacity = new_cap;
    }
    mock_edges[mock_edge_count_value].time_us = mock_now;
    mock_edges[mock_edge_count_value].pin = pin;
    mock_edges[mock_edge_count_value].level = level ? 1U : 0U;
    mock_edge_count_value++;
}

void mock_hal_reset(void)
{
    mock_now = 0U;
    mock_pending = false;
    mock_pending_time = 0U;
    mock_pending_cb = NULL;
    mock_late_next = 0U;
    mock_step = false;
    mock_dir = false;
    mock_limit = false;
    mock_microstep_value = 0U;
    mock_step_rise_count_value = 0U;
    mock_last_step_rise_us = 0U;
    mock_record = true;
    mock_edge_count_value = 0U;
    mock_overflow = false;
}

void mock_hal_set_record(bool enabled)
{
    mock_record = enabled;
}

void mock_hal_clear_edges(void)
{
    mock_edge_count_value = 0U;
}

void mock_hal_advance_to(uint64_t target_us)
{
    void (*cb)(uint32_t now_us);

    if (target_us < mock_now) {
        target_us = mock_now;
    }
    while (mock_pending && mock_pending_time <= target_us) {
        mock_now = mock_pending_time;
        cb = mock_pending_cb;
        mock_pending = false;
        mock_pending_cb = NULL;
        if (cb != NULL) {
            cb((uint32_t)mock_now);
        }
    }
    if (mock_now < target_us) {
        mock_now = target_us;
    }
}

void mock_hal_advance_us(uint32_t delta_us)
{
    mock_hal_advance_to(mock_now + (uint64_t)delta_us);
}

void mock_hal_advance_next(void)
{
    if (mock_pending) {
        mock_hal_advance_to(mock_pending_time);
    }
}

bool mock_hal_has_pending(void)
{
    return mock_pending;
}

uint64_t mock_hal_next_event_us64(void)
{
    return mock_pending ? mock_pending_time : UINT64_MAX;
}

void mock_hal_inject_late_us(uint32_t extra_delay_us)
{
    if (mock_pending) {
        mock_pending_time += (uint64_t)extra_delay_us;
    } else {
        mock_late_next += (uint64_t)extra_delay_us;
    }
}

uint32_t mock_hal_now_us32(void)
{
    return (uint32_t)mock_now;
}

uint64_t mock_hal_now_us64(void)
{
    return mock_now;
}

void mock_hal_set_limit(bool asserted)
{
    mock_limit = asserted;
}

bool mock_hal_limit(void)
{
    return mock_limit;
}

uint8_t mock_hal_step_level(void)
{
    return mock_step ? 1U : 0U;
}

uint8_t mock_hal_dir_level(void)
{
    return mock_dir ? 1U : 0U;
}

uint8_t mock_hal_microstep(void)
{
    return mock_microstep_value;
}

size_t mock_hal_edge_count(void)
{
    return mock_edge_count_value;
}

const mock_edge_t *mock_hal_edges(void)
{
    return mock_edges;
}

size_t mock_hal_step_edges(void)
{
    size_t i;
    size_t count = 0U;

    for (i = 0U; i < mock_edge_count_value; ++i) {
        if (mock_edges[i].pin == MOCK_PIN_STEP) {
            count++;
        }
    }
    return count;
}

size_t mock_hal_dir_edges(void)
{
    size_t i;
    size_t count = 0U;

    for (i = 0U; i < mock_edge_count_value; ++i) {
        if (mock_edges[i].pin == MOCK_PIN_DIR) {
            count++;
        }
    }
    return count;
}

uint64_t mock_hal_step_rise_count(void)
{
    return mock_step_rise_count_value;
}

uint64_t mock_hal_last_step_rise_us64(void)
{
    return mock_last_step_rise_us;
}

void hal_step_write(bool level)
{
    if (level != mock_step) {
        if (level) {
            mock_step_rise_count_value++;
            mock_last_step_rise_us = mock_now;
        }
        mock_record_edge(MOCK_PIN_STEP, level);
        mock_step = level;
    }
}

void hal_dir_write(bool level)
{
    if (level != mock_dir) {
        mock_record_edge(MOCK_PIN_DIR, level);
        mock_dir = level;
    }
}

bool hal_limit_read(void)
{
    return mock_limit;
}

uint32_t hal_time_us(void)
{
    return (uint32_t)mock_now;
}

void hal_schedule_us(uint32_t delay_us, void (*callback)(uint32_t now_us))
{
    mock_pending = (callback != NULL);
    mock_pending_cb = callback;
    mock_pending_time = mock_now + (uint64_t)delay_us + mock_late_next;
    mock_late_next = 0U;
}

void hal_cancel_schedule(void)
{
    mock_pending = false;
    mock_pending_cb = NULL;
}

void hal_microstep_write(uint8_t microsteps)
{
    mock_microstep_value = microsteps;
}
