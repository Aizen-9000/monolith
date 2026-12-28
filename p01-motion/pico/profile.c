#include "profile.h"
#include "hal_rp2040.h"
#include "stepper_hal.h"

#include <hardware/watchdog.h>
#include <pico/stdio_usb.h>
#include <pico/stdlib.h>

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifndef P01_MOTION_WATCHDOG
#define P01_MOTION_WATCHDOG 1
#endif

#define PROFILE_STEPS 200U
#define PROFILE_SPEED 4000U
#define PROFILE_ACCEL 100000U
#define PROFILE_PULSE 2U
#define PROFILE_TIMEOUT_US 2000000U

static bool profile_command_token(const char *line, bool *has_extra)
{
    static const char name[] = "PROFILE";
    size_t i = 0U;
    size_t j = 0U;

    while ((line[i] == ' ') || (line[i] == '\t')) {
        i++;
    }
    while ((line[i] != '\0') && (line[i] != '\r') && (line[i] != '\n') &&
           (line[i] != ' ') && (line[i] != '\t')) {
        char ch = line[i];

        if ((ch >= 'a') && (ch <= 'z')) {
            ch = (char)(ch - 'a' + 'A');
        }
        if (ch != name[j]) {
            return false;
        }
        j++;
        i++;
    }
    if (j != 7U) {
        return false;
    }
    while ((line[i] == ' ') || (line[i] == '\t')) {
        i++;
    }
    *has_extra = (line[i] != '\0') && (line[i] != '\r') && (line[i] != '\n');
    return true;
}

static bool core_is_idle(stepper_core_t *core)
{
    uint8_t state;
    uint32_t token = hal_core_lock();

    state = core->state;
    hal_core_unlock(token);
    return state == 0U;
}

static void format_mean(char *buffer, size_t buffer_size, uint64_t total_us,
                        uint32_t count)
{
    uint64_t mean_x100;

    if (count == 0U) {
        (void)snprintf(buffer, buffer_size, "0.00");
        return;
    }
    mean_x100 = (total_us * 100ULL + ((uint64_t)count / 2ULL)) /
                (uint64_t)count;
    (void)snprintf(buffer, buffer_size, "%llu.%02llu",
                   (unsigned long long)(mean_x100 / 100ULL),
                   (unsigned long long)(mean_x100 % 100ULL));
}

bool profile_try_handle(stepper_core_t *core, const char *line, char *reply,
                        size_t reply_size)
{
    stepper_core_t saved;
    hal_profile_stats_t stats;
    char move_command[24];
    char expected_reply[24];
    char move_reply[64];
    stepper_core_parsed_command_t parsed_move;
    stepper_core_result_t move_result;
    char next_mean[24];
    char callback_mean[24];
    char critical_mean[24];
    bool has_extra = false;
    bool timed_out = false;
    bool disconnected = false;
    uint32_t deadline;
    uint32_t token;

    if ((line == NULL) || (reply == NULL) || (reply_size == 0U)) {
        return false;
    }
    if (!profile_command_token(line, &has_extra)) {
        return false;
    }
    if (has_extra) {
        (void)snprintf(reply, reply_size, "ERR SYNTAX");
        return true;
    }
    if ((core == NULL) || !core_is_idle(core)) {
        (void)snprintf(reply, reply_size, "ERR BUSY");
        return true;
    }

    hal_cancel_schedule();
    hal_profile_begin(PROFILE_PULSE);
    token = hal_core_lock();
    saved = *core;
    hal_core_unlock(token);

    token = hal_core_lock();
    core->dry_run = 1U;
    core->limit_en = 0U;
    core->speed = PROFILE_SPEED;
    core->accel = PROFILE_ACCEL;
    core->pulse = PROFILE_PULSE;
    core->dir_setup = PROFILE_PULSE;
    core->dir_hold = PROFILE_PULSE;
    core->dir_inv = 0U;
    hal_core_unlock(token);

    (void)snprintf(move_command, sizeof(move_command), "MOVE %u",
                   (unsigned int)PROFILE_STEPS);
    (void)snprintf(expected_reply, sizeof(expected_reply), "OK MOVE %u",
                   (unsigned int)PROFILE_STEPS);
    if (stepper_core_parse_command(move_command, &parsed_move, move_reply,
                                   sizeof(move_reply))) {
        token = hal_core_lock();
        stepper_core_apply_command(core, &parsed_move, &move_result);
        hal_core_unlock(token);
        stepper_core_format_reply(&parsed_move, &move_result, move_reply,
                                  sizeof(move_reply));
    }
    if (strcmp(move_reply, expected_reply) != 0) {
        hal_cancel_schedule();
        token = hal_core_lock();
        *core = saved;
        hal_core_unlock(token);
        hal_profile_end();
        (void)snprintf(reply, reply_size, "ERR PROFILE");
        return true;
    }

    deadline = hal_time_us() + PROFILE_TIMEOUT_US;
    for (;;) {
#if P01_MOTION_WATCHDOG
        watchdog_update();
#endif
        if (core_is_idle(core)) {
            break;
        }
        if (!stdio_usb_connected()) {
            disconnected = true;
            break;
        }
        if ((int32_t)(hal_time_us() - deadline) >= 0) {
            timed_out = true;
            break;
        }
        tight_loop_contents();
    }

    if (disconnected || timed_out) {
        hal_cancel_schedule();
        token = hal_core_lock();
        *core = saved;
        hal_core_unlock(token);
        hal_profile_end();
        if (disconnected) {
            (void)snprintf(reply, reply_size, "ERR PROFILE DISCONNECT");
        } else {
            (void)snprintf(reply, reply_size, "ERR PROFILE TIMEOUT");
        }
        return true;
    }

    token = hal_core_lock();
    *core = saved;
    hal_core_unlock(token);
    hal_profile_end();
    hal_profile_read(&stats);

    format_mean(next_mean, sizeof(next_mean), stats.next_total_us,
                stats.next_count);
    format_mean(callback_mean, sizeof(callback_mean),
                stats.callback_total_us, stats.callback_count);
    format_mean(critical_mean, sizeof(critical_mean),
                stats.critical_total_us, stats.critical_count);
    (void)snprintf(reply, reply_size,
                   "PROFILE steps=%u alarms=%lu late_alarms=%lu "
                   "next_min_us=%lu next_mean_us=%s next_max_us=%lu "
                   "next_samples=%lu callback_min_us=%lu "
                   "callback_mean_us=%s callback_max_us=%lu "
                   "critical_min_us=%lu critical_mean_us=%s "
                   "critical_max_us=%lu critical_samples=%lu",
                   (unsigned int)PROFILE_STEPS,
                   (unsigned long)stats.callback_count,
                   (unsigned long)stats.late_count,
                   (unsigned long)stats.next_min_us, next_mean,
                   (unsigned long)stats.next_max_us,
                   (unsigned long)stats.next_count,
                   (unsigned long)stats.callback_min_us, callback_mean,
                   (unsigned long)stats.callback_max_us,
                   (unsigned long)stats.critical_min_us, critical_mean,
                   (unsigned long)stats.critical_max_us,
                   (unsigned long)stats.critical_count);
    return true;
}
