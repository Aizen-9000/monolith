#ifndef STEPPER_CORE_H
#define STEPPER_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define STEPPER_FAULT_MOVE_REJECTED 0x01U
#define STEPPER_FAULT_LIMIT_HIT 0x02U
#define STEPPER_FAULT_PULSE_TOO_SHORT 0x04U
#define STEPPER_FAULT_HOMING_FAILED 0x08U
#define STEPPER_FAULT_LATE_CALLBACK 0x10U

typedef struct stepper_core {
    uint32_t speed;
    uint32_t accel;
    uint32_t pulse;
    uint32_t dir_setup;
    uint32_t dir_hold;
    uint8_t dir_inv;
    uint8_t microstep;
    uint8_t dry_run;
    uint32_t home_speed;
    uint32_t home_backoff;
    uint32_t home_limit;
    int8_t home_dir;
    uint8_t limit_en;
    uint32_t late_thresh;
    uint8_t limit_pol;

    int32_t position;
    uint64_t step_count;
    uint32_t last_interval_us;
    uint32_t late_count;
    uint32_t late_max;
    uint8_t faults;
    uint8_t state;

    bool have_prev_rise;
    uint32_t prev_rise_us;
    bool have_hw_rise;
    uint32_t hw_last_rise_us;
    bool have_last_fall;
    uint32_t last_fall_us;
    bool dir_level_written;
    bool step_high;
    uint32_t rise_time_us;
    uint32_t event_target_us;
    uint32_t dir_post_us;

    bool profile_active;
    bool decel_active;
    uint32_t decel_start_us;
    uint32_t decel_j;
    uint32_t decel_N;
    uint64_t decel_v0_q16;
    uint64_t decel_t_total_q16;
    uint32_t move_start_us;
    uint32_t move_D;
    uint32_t move_n;
    int8_t move_dir;
    uint32_t move_vmax;
    uint32_t move_accel;
    uint32_t move_n_acc;
    uint32_t move_n_dec;
    uint64_t move_t_total_q16;
    uint8_t profile_mode;

    uint8_t event_kind;
    bool pending_dir_level;
    bool stop_requested;

    bool homing_active;
    uint8_t homing_phase;
    uint8_t limit_consec;

    uint8_t startup_stage;
    bool startup_home_pending;
    uint8_t limit_deb_state;
    uint8_t limit_sample_state;
    bool have_limit_sample;
    uint32_t limit_sample_us;
} stepper_core_t;

void stepper_core_init(stepper_core_t *core);
void stepper_core_command(stepper_core_t *core, const char *line,
                          char *reply, size_t reply_size);

#endif