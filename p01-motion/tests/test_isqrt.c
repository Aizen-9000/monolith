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

static int checks;
static int failures;

static void check_value(uint64_t radicand, uint64_t expected)
{
    uint64_t got = isqrt_q16(radicand);

    checks++;
    if (got != expected) {
        failures++;
        printf("FAIL [isqrt] radicand=%llu got=%llu expected=%llu\n",
               (unsigned long long)radicand,
               (unsigned long long)got,
               (unsigned long long)expected);
    }
}

int main(void)
{
    static const struct {
        uint64_t radicand;
        uint64_t expected;
    } cases[] = {
        {0ULL, 0ULL},
        {1ULL, 65536ULL},
        {2ULL, 92681ULL},
        {3ULL, 113511ULL},
        {4ULL, 131072ULL},
        {8ULL, 185363ULL},
        {9ULL, 196608ULL},
        {10ULL, 207243ULL},
        {15ULL, 253819ULL},
        {16ULL, 262144ULL},
        {17ULL, 270211ULL},
        {24ULL, 321059ULL},
        {25ULL, 327680ULL},
        {26ULL, 334169ULL},
        {99ULL, 652074ULL},
        {100ULL, 655360ULL},
        {101ULL, 658628ULL},
        {9999ULL, 6553272ULL},
        {10000ULL, 6553600ULL},
        {10001ULL, 6553927ULL},
        {999999ULL, 65535967ULL},
        {1000000ULL, 65536000ULL},
        {1000001ULL, 65536032ULL},
        {99999999ULL, 655359996ULL},
        {100000000ULL, 655360000ULL},
        {100000001ULL, 655360003ULL},
        {999999999999ULL, 65535999999ULL},
        {1000000000000ULL, 65536000000ULL},
        {1000000000001ULL, 65536000000ULL}
    };
    size_t i;

    for (i = 0U; i < (sizeof(cases) / sizeof(cases[0])); ++i) {
        check_value(cases[i].radicand, cases[i].expected);
    }
    printf("isqrt checks=%d failures=%d\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
