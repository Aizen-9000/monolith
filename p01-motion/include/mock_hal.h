#ifndef MOCK_HAL_H
#define MOCK_HAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MOCK_CB_DIR 1U
#define MOCK_CB_STEP_RISE 2U
#define MOCK_CB_STEP_FALL 3U
#define MOCK_CB_SAMPLE 4U

typedef struct mock_edge {
    uint64_t time_us;
    uint8_t pin;
    uint8_t level;
} mock_edge_t;

typedef struct mock_op {
    uint64_t time_us;
    uint8_t kind;
    uint8_t value;
} mock_op_t;

void mock_hal_reset(void);
void mock_hal_advance_to(uint64_t target_us);
void mock_hal_advance_us(uint32_t delta_us);
void mock_hal_advance_next(void);
void mock_hal_inject_late_us(uint32_t extra_delay_us);
void mock_hal_inject_kind_latency_next(uint8_t kind, uint32_t extra_delay_us);
void mock_hal_inject_kind_latency_repeat(uint8_t kind, uint32_t extra_delay_us,
                                         uint32_t count);
void mock_hal_inject_kind_latency_every(uint8_t kind, uint32_t extra_delay_us);
void mock_hal_clear_kind_latency(uint8_t kind);
void mock_hal_clear_latencies(void);
void mock_hal_set_alarm_pool_entries(uint32_t entries);
uint32_t mock_hal_alarm_pool_failures(void);
void mock_hal_set_write_delay_us(uint8_t kind, uint32_t delay_us);
bool mock_hal_has_pending(void);
uint64_t mock_hal_next_event_us64(void);
uint64_t mock_hal_next_target_us64(void);
uint32_t mock_hal_now_us32(void);
uint64_t mock_hal_now_us64(void);
void mock_hal_set_limit(bool asserted);
void mock_hal_set_limit_raw(uint8_t channel, bool high);
uint32_t mock_hal_limit_raw_mask(void);
bool mock_hal_limit(void);
uint8_t mock_hal_step_level(void);
uint8_t mock_hal_dir_level(void);
uint8_t mock_hal_microstep(void);
void mock_hal_set_record(bool enabled);
void mock_hal_clear_edges(void);
void mock_hal_clear_ops(void);
size_t mock_hal_edge_count(void);
const mock_edge_t *mock_hal_edges(void);
size_t mock_hal_op_count(void);
const mock_op_t *mock_hal_ops(void);
size_t mock_hal_step_edges(void);
size_t mock_hal_dir_edges(void);
uint64_t mock_hal_step_rise_count(void);
uint64_t mock_hal_last_step_rise_us64(void);

#endif