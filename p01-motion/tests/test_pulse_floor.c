#include "mock_hal.h"

#define stepper_core_init internal_core_init
#define stepper_core_abort internal_core_abort
#define stepper_core_force_valid internal_core_force_valid
#define stepper_core_driver_should_disable internal_core_driver_should_disable
#define stepper_core_motion_preflight internal_core_motion_preflight
#define stepper_core_motion_preflight_parsed internal_core_motion_preflight_parsed
#define stepper_core_parse_command internal_core_parse_command
#define stepper_core_apply_command internal_core_apply_command
#define stepper_core_format_reply internal_core_format_reply
#define stepper_core_command internal_core_command
#include "../src/stepper_core.c"
#undef stepper_core_init
#undef stepper_core_abort
#undef stepper_core_force_valid
#undef stepper_core_driver_should_disable
#undef stepper_core_motion_preflight
#undef stepper_core_motion_preflight_parsed
#undef stepper_core_parse_command
#undef stepper_core_apply_command
#undef stepper_core_format_reply
#undef stepper_core_command

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static stepper_core_t core;
static int checks;
static int failures;

static void check(int condition, const char *detail)
{
    checks++;
    if (!condition) {
        failures++;
        printf("FAIL [pulse_floor] %s\n", detail);
    }
}

static void prepare_zero_pulse(void)
{
    mock_hal_reset();
    internal_core_init(&core);
    core.pulse = 0U;
    core.move_dir = 1;
    core.move_accel = 10000U;
    core.move_vmax = 1000U;
    core.move_D = 100U;
    core.move_n_acc = 10U;
    core.move_n_dec = 10U;
    core.profile_active = true;
    core.state = (uint8_t)ST_ACCEL;
    core.have_last_fall = false;
    core.step_high = false;
}

static void test_zero_width_high(void)
{
    prepare_zero_pulse();
    mock_hal_advance_to(1000U);
    on_step_rise(&core, 1000U);
    check(core.faults == 0U, "zero-width HIGH setup faulted early");
    on_step_fall(&core, 1000U);
    check(core.state == (uint8_t)ST_FAULT,
          "zero-width HIGH did not enter FAULT");
    check((core.faults & STEPPER_FAULT_PULSE_TOO_SHORT) != 0U,
          "zero-width HIGH did not set PULSE_TOO_SHORT");
}

static void test_zero_width_low(void)
{
    prepare_zero_pulse();
    core.have_last_fall = true;
    core.last_fall_us = 2000U;
    mock_hal_advance_to(2000U);
    on_step_rise(&core, 2000U);
    check(core.state == (uint8_t)ST_FAULT,
          "zero-width LOW did not enter FAULT");
    check((core.faults & STEPPER_FAULT_PULSE_TOO_SHORT) != 0U,
          "zero-width LOW did not set PULSE_TOO_SHORT");
}

int main(void)
{
    test_zero_width_high();
    test_zero_width_low();
    printf("pulse_floor checks=%d failures=%d\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
