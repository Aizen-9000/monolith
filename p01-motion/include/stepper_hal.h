#ifndef STEPPER_HAL_H
#define STEPPER_HAL_H

#include <stdbool.h>
#include <stdint.h>

#define HAL_LIMIT_CHANNELS 2U
#define HAL_LIMIT_CHANNEL_MASK ((1U << HAL_LIMIT_CHANNELS) - 1U)

typedef enum {
    HAL_CB_NONE = 0,
    HAL_CB_DIR = 1,
    HAL_CB_STEP_RISE = 2,
    HAL_CB_STEP_FALL = 3,
    HAL_CB_SAMPLE = 4
} hal_callback_kind_t;

void hal_step_write(bool level);
void hal_dir_write(bool level);
uint32_t hal_limit_read(void);
uint32_t hal_time_us(void);
void hal_schedule_us(uint32_t delay_us, void (*callback)(uint32_t now_us));
void hal_schedule_kind_us(uint8_t kind, uint32_t delay_us,
                          void (*callback)(uint32_t now_us));
void hal_cancel_schedule(void);
void hal_microstep_write(uint8_t microsteps);

#endif