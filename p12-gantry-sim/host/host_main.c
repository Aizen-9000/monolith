/*
 * p12-gantry-sim host program (Part A, Stage 1).
 *
 * Links the unchanged p01 motion core and mock HAL.  All p01 commands are
 * passed through the core's own parser, apply path, and formatter.
 */

#include "mock_hal.h"
#include "stepper_core.h"
#include "stepper_hal.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

#define HOST_MAX_LINE 64U
#define HOST_DEFAULT_HEARTBEAT_MS 2000U
#define HOST_HEARTBEAT_MAX_MS 3600000U
#define HOST_RUNIDLE_DEFAULT_US 120000000U

#define HOST_PIN_STEP 0U
#define HOST_PIN_DIR 1U

/* Optional overflow accessor supplied by the mock HAL in test builds.  The
   production mock HAL does not expose it, so provide a weak fallback that
   reports no overflow. */
extern bool mock_hal_overflow(void);
extern size_t mock_hal_lost_count(void);

__attribute__((weak)) bool mock_hal_overflow(void)
{
    return false;
}

__attribute__((weak)) size_t mock_hal_lost_count(void)
{
    return 0U;
}

static stepper_core_t g_core;

static uint32_t g_heartbeat_ms;
static uint8_t g_limit_logical[2];
static uint64_t g_keepalive_us;

static uint64_t g_seq_next;
static uint8_t g_trace_dir_level;
static bool g_edges_overflow;

static bool host_edge_overflow_pending(void)
{
    if (mock_hal_overflow()) {
        g_edges_overflow = true;
    }
    return g_edges_overflow;
}

typedef struct {
    uint64_t first_seq;
    uint8_t dirinv;
} host_dirinv_note_t;

static host_dirinv_note_t *g_dirinv_notes;
static size_t g_dirinv_note_count;
static size_t g_dirinv_note_cap;

static const char *host_state_name(uint8_t state)
{
    switch (state) {
    case 0U: return "IDLE";
    case 1U: return "ACCEL";
    case 2U: return "CRUISE";
    case 3U: return "DECEL";
    case 4U: return "HOMING";
    case 5U: return "FAULT";
    default: return "IDLE";
    }
}

static void host_emit(const char *line)
{
    (void)printf("%s\n", line);
}

static void host_emit_reply(const stepper_core_parsed_command_t *command,
                            const stepper_core_result_t *result)
{
    char reply[160];

    stepper_core_format_reply(command, result, reply, sizeof(reply));
    host_emit(reply);
}

static void host_record_dirinv_note(uint8_t dirinv)
{
    uint64_t threshold = g_seq_next + (uint64_t)mock_hal_edge_count();

    if (g_dirinv_note_count == g_dirinv_note_cap) {
        size_t new_cap = (g_dirinv_note_cap == 0U) ? 64U
                                                   : (g_dirinv_note_cap * 2U);
        host_dirinv_note_t *grown =
            (host_dirinv_note_t *)realloc(g_dirinv_notes,
                                          new_cap * sizeof(*grown));

        if (grown == NULL) {
            return;
        }
        g_dirinv_notes = grown;
        g_dirinv_note_cap = new_cap;
    }
    g_dirinv_notes[g_dirinv_note_count].first_seq = threshold;
    g_dirinv_notes[g_dirinv_note_count].dirinv = dirinv;
    g_dirinv_note_count++;
}

static uint8_t host_dirinv_for_seq(uint64_t seq)
{
    uint8_t value = 0U;
    size_t i;

    for (i = 0U; i < g_dirinv_note_count; ++i) {
        if (g_dirinv_notes[i].first_seq <= seq) {
            value = g_dirinv_notes[i].dirinv;
        } else {
            break;
        }
    }
    return value;
}

static void host_write_limit_raw(void)
{
    uint8_t pol = (g_core.limit_pol != 0U) ? 1U : 0U;
    uint8_t channel;

    for (channel = 0U; channel < 2U; ++channel) {
        uint8_t logical = g_limit_logical[channel] ? 1U : 0U;
        uint8_t raw_high = (pol != 0U) ? logical
                                       : (uint8_t)((logical != 0U) ? 0U : 1U);

        mock_hal_set_limit_raw(channel, raw_high != 0U);
    }
}

static void host_ascii_upper(char *text)
{
    size_t i;

    for (i = 0U; text[i] != '\0'; ++i) {
        if ((text[i] >= 'a') && (text[i] <= 'z')) {
            text[i] = (char)(text[i] - ('a' - 'A'));
        }
    }
}

/* Returns false when more than max_tokens tokens are present. */
static bool host_tokenize(const char *line, char *buffer, size_t buffer_size,
                          char *tokens[], int max_tokens, int *token_count)
{
    size_t len = strlen(line);
    size_t i = 0U;
    int count = 0;

    *token_count = 0;
    if (len >= buffer_size) {
        return false;
    }
    memcpy(buffer, line, len + 1U);

    while (i < len) {
        size_t start;

        while ((i < len) && ((buffer[i] == ' ') || (buffer[i] == '\t'))) {
            ++i;
        }
        if (i >= len) {
            break;
        }
        start = i;
        while ((i < len) && (buffer[i] != ' ') && (buffer[i] != '\t')) {
            ++i;
        }
        if (i < len) {
            buffer[i] = '\0';
            ++i;
        }
        host_ascii_upper(&buffer[start]);
        if (count >= max_tokens) {
            *token_count = max_tokens + 1;
            return false;
        }
        tokens[count] = &buffer[start];
        ++count;
    }
    *token_count = count;
    return true;
}

static bool host_all_digits(const char *text)
{
    size_t i;

    if (text[0] == '\0') {
        return false;
    }
    for (i = 0U; text[i] != '\0'; ++i) {
        if ((text[i] < '0') || (text[i] > '9')) {
            return false;
        }
    }
    return true;
}

/* Parse unsigned decimal with overflow detection.  Returns false on overflow. */
static bool host_parse_u64(const char *text, uint64_t *out)
{
    uint64_t value = 0U;
    size_t i;

    if (!host_all_digits(text)) {
        return false;
    }
    for (i = 0U; text[i] != '\0'; ++i) {
        uint64_t digit = (uint64_t)(text[i] - '0');

        if (value > ((UINT64_MAX - digit) / 10U)) {
            return false;
        }
        value = (value * 10U) + digit;
    }
    *out = value;
    return true;
}

/* Parse unsigned decimal in 0..UINT32_MAX.  Returns 0 ok, 1 syntax, 2 range. */
static int host_parse_u32_cmd(const char *text, uint32_t *out)
{
    uint64_t value = 0U;
    bool over = false;
    size_t i;

    if (!host_all_digits(text)) {
        return 1;
    }
    for (i = 0U; text[i] != '\0'; ++i) {
        uint64_t digit = (uint64_t)(text[i] - '0');

        if (!over) {
            if (value > (((uint64_t)UINT32_MAX - digit) / 10U)) {
                over = true;
            } else {
                value = (value * 10U) + digit;
            }
        }
    }
    if (over || (value > (uint64_t)UINT32_MAX)) {
        return 2;
    }
    *out = (uint32_t)value;
    return 0;
}

static void host_set_fault_result(stepper_core_result_t *result,
                                  stepper_core_result_code_t code)
{
    memset(result, 0, sizeof(*result));
    result->code = code;
}

static void host_cmd_advance(int token_count, char *tokens[])
{
    uint32_t us;
    int r;
    uint64_t target;
    char reply[80];

    if (token_count != 2) {
        host_emit("ERR SYNTAX");
        return;
    }
    r = host_parse_u32_cmd(tokens[1], &us);
    if (r == 1) {
        host_emit("ERR SYNTAX");
        return;
    }
    if (r == 2) {
        host_emit("ERR RANGE");
        return;
    }
    target = mock_hal_now_us64() + (uint64_t)us;
    mock_hal_advance_to(target);
    if (host_edge_overflow_pending()) {
        host_emit("ERR EDGES OVERFLOW");
        return;
    }
    (void)snprintf(reply, sizeof(reply), "OK ADVANCE now_us=%llu",
                   (unsigned long long)mock_hal_now_us64());
    host_emit(reply);
}

static void host_cmd_runidle(int token_count, char *tokens[])
{
    uint32_t max_us;
    uint64_t start_us;
    uint64_t deadline;
    char reply[160];
    const char *state_text;
    int r;

    if (token_count == 1) {
        max_us = HOST_RUNIDLE_DEFAULT_US;
    } else if (token_count == 2) {
        r = host_parse_u32_cmd(tokens[1], &max_us);
        if (r == 1) {
            host_emit("ERR SYNTAX");
            return;
        }
        if (r == 2) {
            host_emit("ERR RANGE");
            return;
        }
    } else {
        host_emit("ERR SYNTAX");
        return;
    }

    start_us = mock_hal_now_us64();
    deadline = start_us + (uint64_t)max_us;

    for (;;) {
        uint8_t state = g_core.state;
        uint64_t now = mock_hal_now_us64();
        uint64_t elapsed = now - start_us;

        if ((state == 0U) || (state == 5U)) {
            if (host_edge_overflow_pending()) {
                host_emit("ERR EDGES OVERFLOW");
                return;
            }
            state_text = host_state_name(state);
            (void)snprintf(reply, sizeof(reply),
                           "OK RUNIDLE elapsed_us=%llu now_us=%llu state=%s",
                           (unsigned long long)elapsed,
                           (unsigned long long)now, state_text);
            host_emit(reply);
            return;
        }
        if (!mock_hal_has_pending()) {
            if (host_edge_overflow_pending()) {
                host_emit("ERR EDGES OVERFLOW");
                return;
            }
            state_text = host_state_name(state);
            (void)snprintf(reply, sizeof(reply),
                           "ERR RUNIDLE STALLED elapsed_us=%llu now_us=%llu "
   
                           "state=%s",
                           (unsigned long long)elapsed,
                           (unsigned long long)now, state_text);
            host_emit(reply);
            return;
        }
        {
            uint64_t next_time = mock_hal_next_event_us64();

            if (next_time <= deadline) {
                mock_hal_advance_to(next_time);
                continue;
            }
        }
        mock_hal_advance_to(deadline);
        now = mock_hal_now_us64();
        elapsed = now - start_us;
        if (host_edge_overflow_pending()) {
            host_emit("ERR EDGES OVERFLOW");
            return;
        }
        state_text = host_state_name(g_core.state);
        (void)snprintf(reply, sizeof(reply),
                       "ERR RUNIDLE TIMEOUT elapsed_us=%llu now_us=%llu "
                       "state=%s",
                       (unsigned long long)elapsed,
                       (unsigned long long)now, state_text);
        host_emit(reply);
        return;
    }
}

static void host_cmd_edges(int token_count)
{
    size_t count;
    const mock_edge_t *edges;
    size_t i;
    char reply[200];
    char pos_text[16];

    if (token_count != 1) {
        host_emit("ERR SYNTAX");
        return;
    }

    if (host_edge_overflow_pending()) {
        (void)printf("EDGE LOST %llu\n",
                     (unsigned long long)mock_hal_lost_count());
        g_edges_overflow = false;
    }

    count = mock_hal_edge_count();
    edges = mock_hal_edges();
    for (i = 0U; i < count; ++i) {
        uint64_t seq = g_seq_next + (uint64_t)i;
        const mock_edge_t *edge = &edges[i];
        const char *signal = (edge->pin == HOST_PIN_STEP) ? "STEP" : "DIR";
        int level = (edge->level != 0U) ? 1 : 0;
        int direction = 0;

        if (edge->pin == HOST_PIN_DIR) {
            g_trace_dir_level = (edge->level != 0U) ? 1U : 0U;
        } else if ((edge->pin == HOST_PIN_STEP) && (edge->level != 0U)) {
            uint8_t dirinv = host_dirinv_for_seq(seq);
            uint8_t logical = (uint8_t)(g_trace_dir_level ^ dirinv);

            direction = (logical != 0U) ? 1 : -1;
        }
        (void)printf("EDGE %llu %llu %s %d %d\n",
                     (unsigned long long)seq,
                     (unsigned long long)edge->time_us,
                     signal, level, direction);
    }

    g_seq_next += (uint64_t)count;

    if (g_core.position_valid) {
        (void)snprintf(pos_text, sizeof(pos_text), "%ld",
                       (long)g_core.position);
    } else {
        (void)snprintf(pos_text, sizeof(pos_text), "INVALID");
    }
    (void)snprintf(reply, sizeof(reply),
                   "OK EDGES %llu now_us=%llu seq_next=%llu step=%u dir=%u "
                   "dirinv=%u pos=%s steps=%llu",
                   (unsigned long long)count,
                   (unsigned long long)mock_hal_now_us64(),
                   (unsigned long long)g_seq_next,
                   (unsigned int)mock_hal_step_level(),
                   (unsigned int)mock_hal_dir_level(),
                   (unsigned int)g_core.dir_inv,
                   pos_text,
                   (unsigned long long)g_core.step_count);
    host_emit(reply);
    mock_hal_clear_edges();
}

static void host_cmd_forcevalid(int token_count)
{
    stepper_core_parsed_command_t command;
    stepper_core_result_t result;
    stepper_core_result_code_t code;

    if (token_count != 1) {
        host_emit("ERR SYNTAX");
        return;
    }
    memset(&command, 0, sizeof(command));
    code = stepper_core_force_valid(&g_core);
    if (code == STEPPER_RESULT_OK_FORCEVALID) {
        host_emit("WARN position assumed 0, not homed");
    }
    host_set_fault_result(&result, code);
    host_emit_reply(&command, &result);
}

static void host_dispatch_core(const char *line, char *tokens[])
{
    stepper_core_parsed_command_t command;
    stepper_core_result_t result;
    char reply[200];
    uint8_t old_limit_pol = g_core.limit_pol;
    uint8_t old_dir_inv = g_core.dir_inv;

    if (!stepper_core_parse_command(line, &command, reply, sizeof(reply))) {
        host_emit(reply);
        return;
    }
    stepper_core_apply_command(&g_core, &command, &result);
    stepper_core_format_reply(&command, &result, reply, sizeof(reply));

    if ((result.code == STEPPER_RESULT_OK_SET) &&
        (tokens[0] != NULL) && (tokens[1] != NULL)) {
        if (strcmp(tokens[1], "DIRINV") == 0) {
            host_record_dirinv_note(g_core.dir_inv);
        }
        if (strcmp(tokens[1], "LIMITPOL") == 0) {
            host_write_limit_raw();
        }
    }
    if (result.code == STEPPER_RESULT_OK_RESET) {
        if (g_core.dir_inv != old_dir_inv) {
            host_record_dirinv_note(g_core.dir_inv);
        } else {
            host_record_dirinv_note(g_core.dir_inv);
        }
        host_write_limit_raw();
    }
    (void)old_limit_pol;
    if (host_edge_overflow_pending()) {
        host_emit("ERR EDGES OVERFLOW");
        return;
    }
    host_emit(reply);
}

static void host_process_line(const char *line)
{
    char copy[70];
    char *tokens[8];
    int token_count = 0;
    bool ok;

    ok = host_tokenize(line, copy, sizeof(copy), tokens, 8, &token_count);
    if (!ok || (token_count == 0)) {
        host_emit("ERR SYNTAX");
        return;
    }

    if ((strcmp(tokens[0], "SET") == 0) && (token_count >= 2) &&
        (strcmp(tokens[1], "HEARTBEAT") == 0)) {
        uint64_t value;

        if (token_count != 3) {
            host_emit("ERR SYNTAX");
            return;
        }
        if (!host_all_digits(tokens[2]) ||
            !host_parse_u64(tokens[2], &value)) {
            host_emit("ERR SYNTAX");
            return;
        }
        if (value > (uint64_t)HOST_HEARTBEAT_MAX_MS) {
            host_emit("ERR RANGE");
            return;
        }
        g_heartbeat_ms = (uint32_t)value;
        (void)printf("OK HEARTBEAT %u\n", (unsigned int)g_heartbeat_ms);
        return;
    }
    if ((strcmp(tokens[0], "GET") == 0) && (token_count >= 2) &&
        (strcmp(tokens[1], "HEARTBEAT") == 0)) {
        if (token_count != 2) {
            host_emit("ERR SYNTAX");
            return;
        }
        (void)printf("OK HEARTBEAT %u\n", (unsigned int)g_heartbeat_ms);
        return;
    }
    if ((strcmp(tokens[0], "GET") == 0) && (token_count >= 2) &&
        (strcmp(tokens[1], "LIMIT") == 0)) {
        if (token_count != 2) {
            host_emit("ERR SYNTAX");
            return;
        }
        (void)printf("OK LIMIT %u\n", (unsigned int)g_limit_logical[0]);
        return;
    }
    if (strcmp(tokens[0], "KEEPALIVE") == 0) {
        if (token_count != 1) {
            host_emit("ERR SYNTAX");
            return;
        }
        g_keepalive_us = mock_hal_now_us64();
        host_emit("OK KEEPALIVE");
        return;
    }
    if (strcmp(tokens[0], "BANNER") == 0) {
        if (token_count != 1) {
            host_emit("ERR SYNTAX");
            return;
        }
        (void)printf("NOTE LIMITPOL=%u HEARTBEAT_MS=%u\n",
                     (unsigned int)g_core.limit_pol,
                     (unsigned int)g_heartbeat_ms);
        if (g_core.limit_pol == 0U) {
            host_emit("NOTE LIMITPOL=0 is not fail-safe for a broken "
                      "normally-closed wire");
        }
        host_emit("OK BANNER");
        return;
    }
    if (strcmp(tokens[0], "FORCEVALID") == 0) {
        host_cmd_forcevalid(token_count);
        return;
    }
    if (strcmp(tokens[0], "ADVANCE") == 0) {
        host_cmd_advance(token_count, tokens);
        return;
    }
    if (strcmp(tokens[0], "RUNIDLE") == 0) {
        host_cmd_runidle(token_count, tokens);
        return;
    }
    if (strcmp(tokens[0], "EDGES") == 0) {
        host_cmd_edges(token_count);
        return;
    }
    if (strcmp(tokens[0], "LIMIT") == 0) {
        if (token_count != 2) {
            host_emit("ERR SYNTAX");
            return;
        }
        if (strcmp(tokens[1], "0") == 0) {
            g_limit_logical[0] = 0U;
        } else if (strcmp(tokens[1], "1") == 0) {
            g_limit_logical[0] = 1U;
        } else {
            host_emit("ERR SYNTAX");
            return;
        }
        host_write_limit_raw();
        (void)printf("OK LIMIT %u\n", (unsigned int)g_limit_logical[0]);
        return;
    }

    host_dispatch_core(line, tokens);
}

static bool host_read_line(char *out, size_t out_size, bool *have_command)
{
    char raw[72];
    uint64_t raw_len = 0U;
    int ch;

    *have_command = false;
    for (;;) {
        ch = getchar();
        if (ch == EOF) {
            /* A line without a terminator at EOF is not a command. */
            return false;
        }
        if (ch == '\n') {
            uint64_t content_len = raw_len;
            uint64_t i;

            if ((content_len > 0U) && (raw[content_len - 1U] == '\r')) {
                content_len--;
            }
            *have_command = true;
            if (content_len > (uint64_t)HOST_MAX_LINE) {
                out[0] = '\0';
                return true;
            }
            for (i = 0U; i < content_len; ++i) {
                out[i] = raw[i];
            }
            out[content_len] = '\0';
            (void)out_size;
            return true;
        }
        if (raw_len < (uint64_t)sizeof(raw)) {
            raw[raw_len] = (char)ch;
        }
        raw_len++;
    }
}

int main(void)
{
    char line[70];
    bool have_command = false;

#ifdef _WIN32
    (void)_setmode(_fileno(stdout), _O_BINARY);
    (void)_setmode(_fileno(stdin), _O_BINARY);
#endif

    mock_hal_reset();
    stepper_core_init(&g_core);
    stepper_core_abort(&g_core);
    g_heartbeat_ms = HOST_DEFAULT_HEARTBEAT_MS;
    g_limit_logical[0] = 0U;
    g_limit_logical[1] = 0U;
    g_keepalive_us = 0U;
    g_seq_next = 0U;
    g_trace_dir_level = 0U;
    host_write_limit_raw();

    while (host_read_line(line, sizeof(line), &have_command)) {
        if (!have_command) {
            break;
        }
        host_process_line(line);
        (void)fflush(stdout);
    }
    return 0;
}
