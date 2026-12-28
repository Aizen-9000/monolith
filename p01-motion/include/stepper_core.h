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
    bool position_valid;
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

typedef enum {
    STEPPER_CMD_NONE = 0,
    STEPPER_CMD_MOVE,
    STEPPER_CMD_HOME,
    STEPPER_CMD_STOP,
    STEPPER_CMD_SET,
    STEPPER_CMD_GET,
    STEPPER_CMD_STATUS,
    STEPPER_CMD_CLEARFAULT,
    STEPPER_CMD_RESET
} stepper_core_cmd_kind_t;

typedef enum {
    STEPPER_RESULT_NONE = 0,
    STEPPER_RESULT_OK_MOVE,
    STEPPER_RESULT_OK_MOVE_ZERO,
    STEPPER_RESULT_OK_HOMING,
    STEPPER_RESULT_OK_STOPPING,
    STEPPER_RESULT_OK_IDLE,
    STEPPER_RESULT_OK_SET,
    STEPPER_RESULT_OK_GET,
    STEPPER_RESULT_OK_STATUS,
    STEPPER_RESULT_OK_CLEARFAULT,
    STEPPER_RESULT_OK_RESET,
    STEPPER_RESULT_OK_FORCEVALID,
    STEPPER_RESULT_ERR_SYNTAX,
    STEPPER_RESULT_ERR_UNKNOWN,
    STEPPER_RESULT_ERR_RANGE,
    STEPPER_RESULT_ERR_BUSY,
    STEPPER_RESULT_ERR_FAULT,
    STEPPER_RESULT_ERR_POSITION
} stepper_core_result_code_t;

typedef struct {
    stepper_core_cmd_kind_t kind;
    int param_id;
    int64_t value;
    stepper_core_result_code_t pending_error;
} stepper_core_parsed_command_t;

typedef struct {
    stepper_core_result_code_t code;
    int param_id;
    int64_t value;
    uint8_t state;
    uint8_t faults;
    bool position_valid;
    int32_t position;
    uint64_t step_count;
    uint32_t last_interval_us;
    uint32_t late_count;
    uint32_t late_max;
} stepper_core_result_t;

void stepper_core_init(stepper_core_t *core);
void stepper_core_abort(stepper_core_t *core);
stepper_core_result_code_t stepper_core_force_valid(stepper_core_t *core);
bool stepper_core_driver_should_disable(uint8_t state, uint8_t faults);
bool stepper_core_motion_preflight(const stepper_core_t *core, const char *line);
bool stepper_core_motion_preflight_parsed(
    const stepper_core_t *core, const stepper_core_parsed_command_t *command);
bool stepper_core_parse_command(const char *line,
                                stepper_core_parsed_command_t *command,
                                char *reply, size_t reply_size);
void stepper_core_apply_command(stepper_core_t *core,
                                const stepper_core_parsed_command_t *command,
                                stepper_core_result_t *result);
void stepper_core_format_reply(const stepper_core_parsed_command_t *command,
                               const stepper_core_result_t *result,
                               char *reply, size_t reply_size);
void stepper_core_command(stepper_core_t *core, const char *line,
                          char *reply, size_t reply_size);

#endif