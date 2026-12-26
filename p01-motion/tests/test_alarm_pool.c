#include "mock_hal.h"
#include "stepper_core.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static stepper_core_t core;

static int parse_entries(const char *text, uint32_t *entries)
{
    char *end = NULL;
    unsigned long value;

    if ((text == NULL) || (text[0] == '\0')) {
        return 0;
    }
    value = strtoul(text, &end, 10);
    if ((end == NULL) || (*end != '\0') || (value < 1UL) || (value > 1000UL)) {
        return 0;
    }
    *entries = (uint32_t)value;
    return 1;
}

int main(int argc, char **argv)
{
    char reply[128];
    uint32_t entries = 2U;
    uint64_t guard = 0U;
    int failures = 0;

    if ((argc > 2) || ((argc == 2) && !parse_entries(argv[1], &entries))) {
        fprintf(stderr, "usage: %s [pool_entries]\n", argv[0]);
        return 2;
    }

    mock_hal_reset();
    mock_hal_set_alarm_pool_entries(entries);
    stepper_core_init(&core);

    stepper_core_command(&core, "MOVE 4", reply, sizeof(reply));
    if (strcmp(reply, "OK MOVE 4") != 0) {
        printf("FAIL [alarm_pool] MOVE reply got='%s' expected='OK MOVE 4'\n",
               reply);
        failures++;
    }

    while ((core.state != 0U) && mock_hal_has_pending() &&
           (guard < 1000000ULL)) {
        mock_hal_advance_next();
        guard++;
    }

    if (core.state != 0U) {
        printf("FAIL [alarm_pool] move did not complete pool_entries=%lu "
               "state=%u position=%ld steps=%llu schedule_failures=%lu\n",
               (unsigned long)entries, (unsigned int)core.state,
               (long)core.position, (unsigned long long)core.step_count,
               (unsigned long)mock_hal_alarm_pool_failures());
        failures++;
    }
    if (core.position != 4) {
        printf("FAIL [alarm_pool] position got=%ld expected=4\n",
               (long)core.position);
        failures++;
    }
    if (core.step_count != 4U) {
        printf("FAIL [alarm_pool] steps got=%llu expected=4\n",
               (unsigned long long)core.step_count);
        failures++;
    }
    if (mock_hal_alarm_pool_failures() != 0U) {
        printf("FAIL [alarm_pool] schedule failures=%lu expected=0\n",
               (unsigned long)mock_hal_alarm_pool_failures());
        failures++;
    }

    printf("alarm_pool pool_entries=%lu checks=4 failures=%d\n",
           (unsigned long)entries, failures);
    return (failures == 0) ? 0 : 1;
}
