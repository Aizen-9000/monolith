#include <ctype.h>
#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "serial_proto.h"

#define CLI_MAX_BYTES 4096u
#define CLI_LINE_CAP 16384u

static const char *skip_space(const char *p)
{
    while (*p != '\0' && isspace((unsigned char)*p) != 0) {
        p++;
    }
    return p;
}

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

static bool parse_hex(const char *arg, uint8_t *buf, size_t cap, size_t *out_len)
{
    const char *start = skip_space(arg);
    const char *end = start + strlen(start);

    while (end > start && isspace((unsigned char)end[-1]) != 0) {
        end--;
    }

    *out_len = 0u;
    if (start == end) {
        return true;
    }
    if ((end - start) == 1 && *start == '-') {
        return true;
    }

    size_t nchars = (size_t)(end - start);
    if ((nchars % 2u) != 0u) {
        return false;
    }

    size_t nbytes = nchars / 2u;
    if (nbytes > cap) {
        return false;
    }

    for (size_t i = 0u; i < nbytes; i++) {
        int hi = hex_nibble(start[2u * i]);
        int lo = hex_nibble(start[2u * i + 1u]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        buf[i] = (uint8_t)((hi << 4) | lo);
    }

    *out_len = nbytes;
    return true;
}

static bool parse_uint(const char **pp, uint64_t *out)
{
    const char *p = skip_space(*pp);
    if (*p == '\0' || *p == '-') {
        return false;
    }

    errno = 0;
    char *end = NULL;
    unsigned long long v = strtoull(p, &end, 10);
    if (end == p || errno == ERANGE) {
        return false;
    }
    if (*end != '\0' && isspace((unsigned char)*end) == 0) {
        return false;
    }

    *pp = end;
    *out = (uint64_t)v;
    return true;
}

static bool parse_i32(const char **pp, int32_t *out)
{
    const char *p = skip_space(*pp);
    if (*p == '\0') {
        return false;
    }

    errno = 0;
    char *end = NULL;
    long long v = strtoll(p, &end, 10);
    if (end == p || errno == ERANGE) {
        return false;
    }
    if (*end != '\0' && isspace((unsigned char)*end) == 0) {
        return false;
    }
    if (v < (long long)INT32_MIN || v > (long long)INT32_MAX) {
        return false;
    }

    *pp = end;
    *out = (int32_t)v;
    return true;
}

static void print_hex(const uint8_t *data, size_t len)
{
    for (size_t i = 0u; i < len; i++) {
        printf("%02x", (unsigned)data[i]);
    }
    putchar('\n');
}

int main(void)
{
    char line[CLI_LINE_CAP];
    static uint8_t input[CLI_MAX_BYTES];
    static uint8_t output[CLI_MAX_BYTES];

    while (fgets(line, (int)sizeof(line), stdin) != NULL) {
        char *p = line;
        while (*p != '\0' && isspace((unsigned char)*p) != 0) {
            p++;
        }
        if (*p == '\0') {
            continue;
        }

        char *cmd = p;
        while (*p != '\0' && isspace((unsigned char)*p) == 0) {
            p++;
        }
        if (*p != '\0') {
            *p = '\0';
            p++;
        }
        const char *rest = p;

        if (strcmp(cmd, "cobs_enc") == 0) {
            size_t in_len = 0u;
            if (!parse_hex(rest, input, sizeof(input), &in_len)) {
                puts("FAIL");
                continue;
            }

            size_t out_len = serial_cobs_encode(input, in_len, output, sizeof(output));
            if (out_len == 0u) {
                puts("FAIL");
                continue;
            }
            print_hex(output, out_len);
        } else if (strcmp(cmd, "cobs_dec") == 0) {
            size_t in_len = 0u;
            if (!parse_hex(rest, input, sizeof(input), &in_len)) {
                puts("FAIL");
                continue;
            }

            size_t out_len = 0u;
            if (!serial_cobs_decode(input, in_len, output, sizeof(output), &out_len)) {
                puts("FAIL");
                continue;
            }
            print_hex(output, out_len);
        } else if (strcmp(cmd, "sample") == 0) {
            const char *arg = rest;
            uint64_t seq = 0u;
            uint64_t ts = 0u;
            int32_t x = 0;
            int32_t y = 0;
            int32_t adc = 0;

            if (!parse_uint(&arg, &seq) || seq > 255u ||
                !parse_uint(&arg, &ts) || ts > 0xFFFFFFFFu ||
                !parse_i32(&arg, &x) ||
                !parse_i32(&arg, &y) ||
                !parse_i32(&arg, &adc)) {
                puts("FAIL");
                continue;
            }

            serial_sample_t sample;
            memset(&sample, 0, sizeof(sample));
            sample.type = (uint8_t)SERIAL_PKT_TYPE_SAMPLE;
            sample.seq = (uint8_t)seq;
            sample.timestamp_us = (uint32_t)ts;
            sample.x = x;
            sample.y = y;
            sample.adc = adc;

            uint8_t frame[SERIAL_WIRE_FRAME_LEN];
            size_t frame_len = serial_encode_sample(&sample, frame, sizeof(frame));
            if (frame_len != SERIAL_WIRE_FRAME_LEN) {
                puts("FAIL");
                continue;
            }
            print_hex(frame, frame_len);
        } else if (strcmp(cmd, "crc") == 0) {
            size_t in_len = 0u;
            if (!parse_hex(rest, input, sizeof(input), &in_len)) {
                puts("FAIL");
                continue;
            }

            uint16_t crc = serial_crc16_ccitt_false(input, in_len);
            printf("%04x\n", (unsigned)crc);
        } else if (strcmp(cmd, "gap") == 0) {
            const char *arg = rest;
            uint64_t prev = 0u;
            uint64_t curr = 0u;
            if (!parse_uint(&arg, &prev) || prev > 255u ||
                !parse_uint(&arg, &curr) || curr > 255u) {
                puts("FAIL");
                continue;
            }

            uint8_t gap = serial_seq_gap((uint8_t)prev, (uint8_t)curr);
            printf("%u\n", (unsigned)gap);
        } else {
            puts("FAIL");
        }
    }

    return 0;
}
