#include "mock_hal.h"
#include "stepper_hal.h"

#include <stdlib.h>

#define MOCK_PIN_STEP 0U
#define MOCK_PIN_DIR 1U
#define MOCK_LATENCY_KINDS 5U
#define MOCK_OP_WRITE 1U
#define MOCK_OP_READ 2U

typedef struct mock_kind_latency {
    uint64_t next;
    uint64_t repeat_extra;
    uint32_t repeat_remaining;
    uint64_t every;
} mock_kind_latency_t;

static uint64_t mock_now;
static bool mock_pending;
static uint64_t mock_pending_target;
static uint64_t mock_pending_time;
static uint8_t mock_pending_kind;
static void (*mock_pending_cb)(uint32_t now_us);
static bool mock_in_callback;
static uint32_t mock_pool_entries;
static uint32_t mock_pool_failures;
static uint64_t mock_late_next;
static mock_kind_latency_t mock_latency[MOCK_LATENCY_KINDS];

static bool mock_step;
static bool mock_dir;
static uint32_t mock_limit_raw_high;
static uint32_t mock_write_delay_dir;
static uint32_t mock_write_delay_step_rise;
static uint8_t mock_microstep_value;
static uint64_t mock_step_rise_count_value;
static uint64_t mock_last_step_rise_us;

static bool mock_record;
static mock_edge_t *mock_edges;
static size_t mock_edge_count_value;
static size_t mock_edge_capacity;
static bool mock_overflow;
static mock_op_t *mock_ops;
static size_t mock_op_count_value;
static size_t mock_op_capacity;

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

static void mock_record_op(uint8_t kind, uint8_t value)
{
    mock_op_t *grown;
    size_t new_cap;

    if (!mock_record) {
        return;
    }
    if (mock_op_count_value == mock_op_capacity) {
        new_cap = (mock_op_capacity == 0U) ? 8192U : (mock_op_capacity * 2U);
        grown = (mock_op_t *)realloc(mock_ops, new_cap * sizeof(*mock_ops));
        if (grown == NULL) {
            mock_overflow = true;
            mock_record = false;
            return;
        }
        mock_ops = grown;
        mock_op_capacity = new_cap;
    }
    mock_ops[mock_op_count_value].time_us = mock_now;
    mock_ops[mock_op_count_value].kind = kind;
    mock_ops[mock_op_count_value].value = value;
    mock_op_count_value++;
}

static mock_kind_latency_t *kind_latency(uint8_t kind)
{
    if (kind >= MOCK_LATENCY_KINDS) {
        return &mock_latency[0];
    }
    return &mock_latency[kind];
}

static void mock_clear_kind_data(uint8_t kind)
{
    mock_kind_latency_t *entry = kind_latency(kind);

    entry->next = 0U;
    entry->repeat_extra = 0U;
    entry->repeat_remaining = 0U;
    entry->every = 0U;
}

void mock_hal_reset(void)
{
    uint8_t i;

    mock_now = 0U;
    mock_pending = false;
    mock_pending_target = 0U;
    mock_pending_time = 0U;
    mock_pending_kind = 0U;
    mock_pending_cb = NULL;
    mock_in_callback = false;
    mock_pool_entries = 0U;
    mock_pool_failures = 0U;
    mock_late_next = 0U;
    for (i = 0U; i < MOCK_LATENCY_KINDS; ++i) {
        mock_clear_kind_data(i);
    }
    mock_step = false;
    mock_dir = false;
    mock_limit_raw_high = HAL_LIMIT_CHANNEL_MASK;
    mock_write_delay_dir = 0U;
    mock_write_delay_step_rise = 0U;
    mock_microstep_value = 0U;
    mock_step_rise_count_value = 0U;
    mock_last_step_rise_us = 0U;
    mock_record = true;
    mock_edge_count_value = 0U;
    mock_op_count_value = 0U;
    mock_overflow = false;
}

void mock_hal_set_record(bool enabled)
{
    mock_record = enabled;
}

void mock_hal_clear_edges(void)
{
    mock_edge_count_value = 0U;
    mock_op_count_value = 0U;
}

void mock_hal_clear_ops(void)
{
    mock_op_count_value = 0U;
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
        mock_in_callback = true;
        if (cb != NULL) {
            cb((uint32_t)mock_now);
        }
        mock_in_callback = false;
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

uint64_t mock_hal_next_target_us64(void)
{
    return mock_pending ? mock_pending_target : UINT64_MAX;
}

void mock_hal_inject_late_us(uint32_t extra_delay_us)
{
    if (mock_pending) {
        mock_pending_time += (uint64_t)extra_delay_us;
    } else {
        mock_late_next += (uint64_t)extra_delay_us;
    }
}

void mock_hal_inject_kind_latency_next(uint8_t kind, uint32_t extra_delay_us)
{
    if (mock_pending && (mock_pending_kind == kind)) {
        mock_pending_time += (uint64_t)extra_delay_us;
    } else {
        kind_latency(kind)->next += (uint64_t)extra_delay_us;
    }
}

void mock_hal_inject_kind_latency_repeat(uint8_t kind, uint32_t extra_delay_us,
                                         uint32_t count)
{
    mock_kind_latency_t *entry = kind_latency(kind);
    uint32_t remaining = count;

    if (remaining == 0U) {
        return;
    }
    if (mock_pending && (mock_pending_kind == kind)) {
        mock_pending_time += (uint64_t)extra_delay_us;
        remaining--;
    }
    if (remaining > 0U) {
        if (entry->repeat_remaining == 0U) {
            entry->repeat_extra = (uint64_t)extra_delay_us;
        }
        entry->repeat_remaining += remaining;
    }
}

void mock_hal_inject_kind_latency_every(uint8_t kind, uint32_t extra_delay_us)
{
    mock_kind_latency_t *entry = kind_latency(kind);

    if (mock_pending && (mock_pending_kind == kind)) {
        mock_pending_time += (uint64_t)extra_delay_us;
    }
    entry->every = (uint64_t)extra_delay_us;
}

void mock_hal_clear_kind_latency(uint8_t kind)
{
    mock_clear_kind_data(kind);
}

void mock_hal_clear_latencies(void)
{
    uint8_t i;

    mock_late_next = 0U;
    for (i = 0U; i < MOCK_LATENCY_KINDS; ++i) {
        mock_clear_kind_data(i);
    }
}

void mock_hal_set_alarm_pool_entries(uint32_t entries)
{
    mock_pool_entries = entries;
}

uint32_t mock_hal_alarm_pool_failures(void)
{
    return mock_pool_failures;
}

void mock_hal_set_write_delay_us(uint8_t kind, uint32_t delay_us)
{
    if (kind == MOCK_CB_DIR) {
        mock_write_delay_dir = delay_us;
    } else if (kind == MOCK_CB_STEP_RISE) {
        mock_write_delay_step_rise = delay_us;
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
    if (asserted) {
        mock_limit_raw_high &= ~1U;
    } else {
        mock_limit_raw_high |= 1U;
    }
    mock_limit_raw_high &= HAL_LIMIT_CHANNEL_MASK;
}

void mock_hal_set_limit_raw(uint8_t channel, bool high)
{
    if (channel >= HAL_LIMIT_CHANNELS) {
        return;
    }
    if (high) {
        mock_limit_raw_high |= (1U << channel);
    } else {
        mock_limit_raw_high &= ~(1U << channel);
    }
    mock_limit_raw_high &= HAL_LIMIT_CHANNEL_MASK;
}

uint32_t mock_hal_limit_raw_mask(void)
{
    return mock_limit_raw_high & HAL_LIMIT_CHANNEL_MASK;
}

bool mock_hal_limit(void)
{
    return ((~mock_limit_raw_high) & HAL_LIMIT_CHANNEL_MASK) != 0U;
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

size_t mock_hal_op_count(void)
{
    return mock_op_count_value;
}

const mock_op_t *mock_hal_ops(void)
{
    return mock_ops;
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
    if (level && (mock_write_delay_step_rise > 0U)) {
        mock_now += (uint64_t)mock_write_delay_step_rise;
    }
    mock_record_op(MOCK_OP_WRITE, (uint8_t)((level ? 1U : 0U) |
                  ((uint8_t)MOCK_PIN_STEP << 4)));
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
    if (mock_write_delay_dir > 0U) {
        mock_now += (uint64_t)mock_write_delay_dir;
    }
    mock_record_op(MOCK_OP_WRITE, (uint8_t)((level ? 1U : 0U) |
                  ((uint8_t)MOCK_PIN_DIR << 4)));
    if (level != mock_dir) {
        mock_record_edge(MOCK_PIN_DIR, level);
        mock_dir = level;
    }
}

uint32_t hal_limit_read(void)
{
    return mock_limit_raw_high & HAL_LIMIT_CHANNEL_MASK;
}

uint32_t hal_time_us(void)
{
    mock_record_op(MOCK_OP_READ, 0U);
    return (uint32_t)mock_now;
}

void hal_schedule_kind_us(uint8_t kind, uint32_t delay_us,
                          void (*callback)(uint32_t now_us))
{
    mock_kind_latency_t *entry = kind_latency(kind);
    uint64_t latency = mock_late_next;

    if (callback == NULL) {
        mock_pending = false;
        mock_pending_cb = NULL;
        return;
    }
    if (mock_pool_entries != 0U) {
        uint32_t used = (mock_in_callback ? 1U : 0U) +
                        (mock_pending ? 1U : 0U);

        if (used >= mock_pool_entries) {
            mock_pending = false;
            mock_pending_cb = NULL;
            mock_pool_failures++;
            return;
        }
    }
    mock_pending = false;
    mock_pending_cb = NULL;
    mock_late_next = 0U;
    latency += entry->next;
    entry->next = 0U;
    if (entry->repeat_remaining > 0U) {
        latency += entry->repeat_extra;
        entry->repeat_remaining--;
    }
    latency += entry->every;

    mock_pending = true;
    mock_pending_kind = kind;
    mock_pending_cb = callback;
    mock_pending_target = mock_now + (uint64_t)delay_us;
    mock_pending_time = mock_pending_target + latency;
}

void hal_schedule_us(uint32_t delay_us, void (*callback)(uint32_t now_us))
{
    hal_schedule_kind_us(HAL_CB_NONE, delay_us, callback);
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