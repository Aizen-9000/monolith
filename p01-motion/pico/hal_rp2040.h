#ifndef PICO_HAL_RP2040_H
#define PICO_HAL_RP2040_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t callback_min_us;
    uint32_t callback_max_us;
    uint64_t callback_total_us;
    uint32_t callback_count;
    uint32_t next_min_us;
    uint32_t next_max_us;
    uint64_t next_total_us;
    uint32_t next_count;
    uint32_t late_count;
    uint32_t critical_min_us;
    uint32_t critical_max_us;
    uint64_t critical_total_us;
    uint32_t critical_count;
} hal_profile_stats_t;

void hal_rp2040_init(void);
void hal_profile_begin(uint32_t pulse_us);
void hal_profile_end(void);
void hal_profile_read(hal_profile_stats_t *stats);
void hal_driver_enable(void);
void hal_driver_disable(void);
bool hal_driver_enabled(void);
bool hal_alarm_pool_ready(void);
bool hal_alarm_scheduled(void);
uint32_t hal_core_lock(void);
void hal_core_unlock(uint32_t token);

#endif
