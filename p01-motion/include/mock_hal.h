#ifndef MOCK_HAL_H
#define MOCK_HAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct mock_edge {
    uint64_t time_us;
    uint8_t pin;
    uint8_t level;
} mock_edge_t;

void mock_hal_reset(void);
void mock_hal_advance_to(uint64_t target_us);
void mock_hal_advance_us(uint32_t delta_us);
void mock_hal_advance_next(void);
void mock_hal_inject_late_us(uint32_t extra_delay_us);
bool mock_hal_has_pending(void);
uint64_t mock_hal_next_event_us64(void);
uint32_t mock_hal_now_us32(void);
uint64_t mock_hal_now_us64(void);
void mock_hal_set_limit(bool asserted);
bool mock_hal_limit(void);
uint8_t mock_hal_step_level(void);
uint8_t mock_hal_dir_level(void);
uint8_t mock_hal_microstep(void);
void mock_hal_set_record(bool enabled);
void mock_hal_clear_edges(void);
size_t mock_hal_edge_count(void);
const mock_edge_t *mock_hal_edges(void);
size_t mock_hal_step_edges(void);
size_t mock_hal_dir_edges(void);
uint64_t mock_hal_step_rise_count(void);
uint64_t mock_hal_last_step_rise_us64(void);

#endif
