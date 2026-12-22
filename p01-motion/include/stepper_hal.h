#ifndef STEPPER_HAL_H
#define STEPPER_HAL_H

#include <stdbool.h>
#include <stdint.h>

void hal_step_write(bool level);
void hal_dir_write(bool level);
bool hal_limit_read(void);
uint32_t hal_time_us(void);
void hal_schedule_us(uint32_t delay_us, void (*callback)(uint32_t now_us));
void hal_cancel_schedule(void);
void hal_microstep_write(uint8_t microsteps);

#endif
