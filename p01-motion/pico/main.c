#include "hal_rp2040.h"
#include "profile.h"
#include "stepper_core.h"
#include "stepper_hal.h"

#include <hardware/watchdog.h>
#include <pico/stdio.h>
#include <pico/stdio_usb.h>
#include <pico/stdlib.h>

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define MOTION_ENABLE_DELAY_US 1000U
#define DRAIN_USB_MAX_CHARS 64U
#define HEARTBEAT_MAX_MS 3600000U
#define HEARTBEAT_DEFAULT_MS 2000U
/* stdout can wait up to 1000 ms on a mutex plus 500 ms on USB output. */
#define WATCHDOG_TIMEOUT_MS 3000U

#ifndef P01_MOTION_WATCHDOG
#define P01_MOTION_WATCHDOG 1
#endif

static void watchdog_kick(void)
{
#if P01_MOTION_WATCHDOG
    watchdog_update();
#endif
}

static void write_stdout_line(const char *text)
{
    watchdog_kick();
    (void)puts(text);
    watchdog_kick();
}

static char ascii_upper(char ch)
{
    if ((ch >= 'a') && (ch <= 'z')) {
        return (char)(ch - 'a' + 'A');
    }
    return ch;
}

static int split_tokens(char *buffer, char *tokens[], int max_tokens)
{
    int count = 0;
    char *cursor = buffer;

    while (*cursor != '\0') {
        while ((*cursor == ' ') || (*cursor == '\t')) {
            cursor++;
        }
        if (*cursor == '\0') {
            break;
        }
        if (count >= max_tokens) {
            return max_tokens + 1;
        }
        tokens[count] = cursor;
        count++;
        while ((*cursor != '\0') && (*cursor != ' ') && (*cursor != '\t')) {
            *cursor = ascii_upper(*cursor);
            cursor++;
        }
        if (*cursor != '\0') {
            *cursor = '\0';
            cursor++;
        }
    }
    return count;
}

static bool parse_u32_decimal(const char *text, uint32_t *value)
{
    uint32_t result = 0U;
    const char *cursor = text;

    if ((text == NULL) || (value == NULL) || (*cursor == '\0')) {
        return false;
    }
    while (*cursor != '\0') {
        uint32_t digit;

        if ((*cursor < '0') || (*cursor > '9')) {
            return false;
        }
        digit = (uint32_t)(*cursor - '0');
        if (result > ((UINT32_MAX - digit) / 10U)) {
            return false;
        }
        result = (result * 10U) + digit;
        cursor++;
    }
    *value = result;
    return true;
}

static bool command_starts_motion(const char *line)
{
    char token[8];
    size_t i = 0U;
    size_t len = 0U;

    while ((line[i] == ' ') || (line[i] == '\t')) {
        i++;
    }
    while ((line[i] != '\0') && (line[i] != '\r') && (line[i] != '\n') &&
           (line[i] != ' ') && (line[i] != '\t')) {
        if (len >= (sizeof(token) - 1U)) {
            return false;
        }
        token[len] = ascii_upper(line[i]);
        len++;
        i++;
    }
    token[len] = '\0';
    return (strcmp(token, "MOVE") == 0) || (strcmp(token, "HOME") == 0);
}

static void format_banner(char *buffer, size_t buffer_size, uint8_t limit_pol,
                          uint32_t heartbeat_ms, bool include_ok)
{
    int written;
    size_t used;

    written = snprintf(buffer, buffer_size,
                       "NOTE LIMITPOL=%u HEARTBEAT_MS=%lu",
                       (unsigned int)limit_pol,
                       (unsigned long)heartbeat_ms);
    if ((written < 0) || ((size_t)written >= buffer_size)) {
        buffer[0] = '\0';
        return;
    }
    used = (size_t)written;
    if (limit_pol == 0U) {
        written = snprintf(buffer + used, buffer_size - used,
                           "\nNOTE LIMITPOL=0 is not fail-safe for a broken "
                           "normally-closed wire");
        if ((written < 0) || ((size_t)written >= (buffer_size - used))) {
            buffer[used] = '\0';
            return;
        }
        used += (size_t)written;
    }
    if (include_ok) {
        (void)snprintf(buffer + used, buffer_size - used, "\nOK BANNER");
    }
}

static bool handle_local_command(stepper_core_t *core, const char *line,
                                 char *reply, size_t reply_size,
                                 uint32_t *heartbeat_ms)
{
    char buffer[66];
    char *tokens[4];
    int count;
    size_t line_len = strlen(line);

    if (line_len >= sizeof(buffer)) {
        line_len = sizeof(buffer) - 1U;
    }
    memcpy(buffer, line, line_len);
    buffer[line_len] = '\0';
    count = split_tokens(buffer, tokens, 4);

    if (count == 0) {
        return false;
    }
    if (strcmp(tokens[0], "KEEPALIVE") == 0) {
        if (count != 1) {
            (void)snprintf(reply, reply_size, "ERR SYNTAX");
            return true;
        }
        (void)snprintf(reply, reply_size, "OK KEEPALIVE");
        return true;
    }
    if ((strcmp(tokens[0], "SET") == 0) && (count >= 2) &&
        (strcmp(tokens[1], "HEARTBEAT") == 0)) {
        uint32_t value;

        if (count != 3) {
            (void)snprintf(reply, reply_size, "ERR SYNTAX");
            return true;
        }
        if (!parse_u32_decimal(tokens[2], &value)) {
            (void)snprintf(reply, reply_size, "ERR SYNTAX");
            return true;
        }
        if (value > HEARTBEAT_MAX_MS) {
            (void)snprintf(reply, reply_size, "ERR RANGE");
            return true;
        }
        *heartbeat_ms = value;
        (void)snprintf(reply, reply_size, "OK HEARTBEAT %lu",
                       (unsigned long)*heartbeat_ms);
        return true;
    }
    if ((strcmp(tokens[0], "GET") == 0) && (count >= 2) &&
        (strcmp(tokens[1], "HEARTBEAT") == 0)) {
        if (count != 2) {
            (void)snprintf(reply, reply_size, "ERR SYNTAX");
            return true;
        }
        (void)snprintf(reply, reply_size, "OK HEARTBEAT %lu",
                       (unsigned long)*heartbeat_ms);
        return true;
    }
    if (strcmp(tokens[0], "BANNER") == 0) {
        uint8_t limit_pol;
        uint32_t token;

        if (count != 1) {
            (void)snprintf(reply, reply_size, "ERR SYNTAX");
            return true;
        }
        token = hal_core_lock();
        limit_pol = core->limit_pol;
        hal_core_unlock(token);
        format_banner(reply, reply_size, limit_pol, *heartbeat_ms, true);
        return true;
    }
    if (strcmp(tokens[0], "FORCEVALID") == 0) {
        stepper_core_result_code_t result;
        uint32_t token;

        if (count != 1) {
            (void)snprintf(reply, reply_size, "ERR SYNTAX");
            return true;
        }
        token = hal_core_lock();
        result = stepper_core_force_valid(core);
        hal_core_unlock(token);
        if (result == STEPPER_RESULT_OK_FORCEVALID) {
            (void)snprintf(reply, reply_size,
                           "WARN position assumed 0, not homed\n"
                           "OK FORCEVALID 0");
        } else if (result == STEPPER_RESULT_ERR_BUSY) {
            (void)snprintf(reply, reply_size, "ERR BUSY");
        } else if (result == STEPPER_RESULT_ERR_FAULT) {
            (void)snprintf(reply, reply_size, "ERR FAULT");
        } else {
            (void)snprintf(reply, reply_size, "ERR UNKNOWN");
        }
        return true;
    }
    return false;
}

static void get_core_state(stepper_core_t *core, uint8_t *state,
                           uint8_t *faults)
{
    uint32_t token = hal_core_lock();

    *state = core->state;
    *faults = core->faults;
    hal_core_unlock(token);
}

static void enforce_driver_state(stepper_core_t *core)
{
    uint8_t state;
    uint8_t faults;

    get_core_state(core, &state, &faults);
    if (stepper_core_driver_should_disable(state, faults)) {
        hal_driver_disable();
    }
}

static bool motion_preflight_parsed(
    stepper_core_t *core, const stepper_core_parsed_command_t *command)
{
    bool accepted;
    uint32_t token = hal_core_lock();

    accepted = stepper_core_motion_preflight_parsed(core, command);
    hal_core_unlock(token);
    return accepted;
}

static void dispatch_core_command(stepper_core_t *core, const char *line,
                                  char *reply, size_t reply_size)
{
    stepper_core_parsed_command_t command;
    stepper_core_result_t result;

    if (!stepper_core_parse_command(line, &command, reply, reply_size)) {
        return;
    }
    {
        uint32_t token = hal_core_lock();

        stepper_core_apply_command(core, &command, &result);
        hal_core_unlock(token);
    }
    stepper_core_format_reply(&command, &result, reply, reply_size);
}

static void abort_motion(stepper_core_t *core)
{
    uint32_t token;

    hal_driver_disable();
    token = hal_core_lock();
    stepper_core_abort(core);
    hal_core_unlock(token);
}

static void drain_usb_input(void)
{
    uint32_t count = 0U;

    while (count < DRAIN_USB_MAX_CHARS) {
        watchdog_kick();
        if (getchar_timeout_us(0U) == PICO_ERROR_TIMEOUT) {
            break;
        }
        count++;
    }
}

int main(void)
{
    stepper_core_t core;
    char line[66];
    char reply[512];
    size_t len = 0U;
    uint32_t heartbeat_ms = HEARTBEAT_DEFAULT_MS;
    uint32_t last_activity_us;
    bool heartbeat_stop_sent = false;
    bool usb_was_connected = false;
    bool watchdog_reset_pending = false;
    uint32_t token;

    hal_rp2040_init();
    stdio_init_all();
    token = hal_core_lock();
    stepper_core_init(&core);
    stepper_core_abort(&core);
    hal_core_unlock(token);
    last_activity_us = hal_time_us();
#if P01_MOTION_WATCHDOG
    watchdog_reset_pending = watchdog_enable_caused_reboot();
    watchdog_enable(WATCHDOG_TIMEOUT_MS, true);
#endif

    for (;;) {
        bool connected;

        watchdog_kick();
        connected = stdio_usb_connected();

        if (!connected) {
            if (usb_was_connected) {
                abort_motion(&core);
            }
            drain_usb_input();
            len = 0U;
            heartbeat_stop_sent = false;
            last_activity_us = hal_time_us();
            usb_was_connected = false;
            tight_loop_contents();
            continue;
        }
        if (!usb_was_connected) {
            uint8_t limit_pol;

            len = 0U;
            if (watchdog_reset_pending) {
                write_stdout_line("NOTE reset by watchdog");
                watchdog_reset_pending = false;
            }
            token = hal_core_lock();
            limit_pol = core.limit_pol;
            hal_core_unlock(token);
            format_banner(reply, sizeof(reply), limit_pol, heartbeat_ms,
                          false);
            write_stdout_line(reply);
            usb_was_connected = true;
        }

        if ((heartbeat_ms != 0U) && hal_driver_enabled() &&
            !heartbeat_stop_sent) {
            uint32_t now_us = hal_time_us();

            if ((uint32_t)(now_us - last_activity_us) >=
                (heartbeat_ms * 1000U)) {
                char heartbeat_reply[64];

                dispatch_core_command(&core, "STOP", heartbeat_reply,
                                      sizeof(heartbeat_reply));
                enforce_driver_state(&core);
                len = 0U;
                write_stdout_line(heartbeat_reply);
                heartbeat_stop_sent = true;
            }
        }

        {
            int ch = getchar_timeout_us(0U);

            if (ch == PICO_ERROR_TIMEOUT) {
                tight_loop_contents();
                continue;
            }
            if (ch == '\r') {
                continue;
            }
            if (ch == '\n') {
                line[len] = '\0';
                last_activity_us = hal_time_us();
                heartbeat_stop_sent = false;
                if (handle_local_command(&core, line, reply, sizeof(reply),
                                         &heartbeat_ms)) {
                    enforce_driver_state(&core);
                    len = 0U;
                    write_stdout_line(reply);
                    continue;
                }
                if (command_starts_motion(line) && !hal_alarm_pool_ready()) {
                    hal_driver_disable();
                    (void)snprintf(reply, sizeof(reply), "ERR ALARM");
                    len = 0U;
                    write_stdout_line(reply);
                    continue;
                }
                if (!profile_try_handle(&core, line, reply, sizeof(reply))) {
                    stepper_core_parsed_command_t command;
                    stepper_core_result_t result;

                    if (stepper_core_parse_command(line, &command, reply,
                                                   sizeof(reply))) {
                        bool alarm_failed = false;

                        if (command_starts_motion(line) &&
                            motion_preflight_parsed(&core, &command) &&
                            !hal_driver_enabled()) {
                            uint32_t enable_start_us;

                            hal_driver_enable();
                            enable_start_us = hal_time_us();
                            while ((uint32_t)(hal_time_us() - enable_start_us) <
                                   MOTION_ENABLE_DELAY_US) {
                                if (!stdio_usb_connected()) {
                                    break;
                                }
                                tight_loop_contents();
                            }
                            if (!stdio_usb_connected()) {
                                abort_motion(&core);
                                usb_was_connected = false;
                                len = 0U;
                                continue;
                            }
                        }
                        if (!stdio_usb_connected()) {
                            abort_motion(&core);
                            usb_was_connected = false;
                            len = 0U;
                            continue;
                        }
                        token = hal_core_lock();
                        stepper_core_apply_command(&core, &command, &result);
                        if (((result.code == STEPPER_RESULT_OK_MOVE) ||
                             (result.code == STEPPER_RESULT_OK_HOMING)) &&
                            !hal_alarm_scheduled()) {
                            stepper_core_abort(&core);
                            alarm_failed = true;
                        }
                        hal_core_unlock(token);
                        if (alarm_failed) {
                            hal_driver_disable();
                            (void)snprintf(reply, sizeof(reply), "ERR ALARM");
                        } else {
                            stepper_core_format_reply(&command, &result, reply,
                                                      sizeof(reply));
                        }
                    }
                }
                if (!stdio_usb_connected()) {
                    abort_motion(&core);
                    usb_was_connected = false;
                    len = 0U;
                    continue;
                }
                len = 0U;
                write_stdout_line(reply);
                enforce_driver_state(&core);
                continue;
            }
            if (len < 65U) {
                line[len] = (char)ch;
                len++;
            }
        }
    }
}
