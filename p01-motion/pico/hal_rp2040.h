#ifndef PICO_HAL_RP2040_H
#define PICO_HAL_RP2040_H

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
} hal_profile_stats_t;

void hal_rp2040_init(void);
void hal_profile_begin(uint32_t pulse_us);
void hal_profile_end(void);
void hal_profile_read(hal_profile_stats_t *stats);

#endif
