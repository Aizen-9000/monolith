#define _CRT_SECURE_NO_WARNINGS
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "serial_proto.h"

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL at %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            exit(1);                                                           \
        }                                                                      \
    } while (0)

#define MAX_VECTORS 16

typedef struct {
    char            label[64];
    bool            is_sample;
    serial_sample_t sample;
    uint16_t        crc;
    uint8_t         raw[32];
    size_t          raw_len;
    uint8_t         wire[32];
    size_t          wire_len;
} test_vector_t;

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return 10 + (c - 'A');
    }
    if (c >= 'a' && c <= 'f') {
        return 10 + (c - 'a');
    }
    return -1;
}

static size_t parse_hex_bytes(const char *s, uint8_t *out, size_t out_cap)
{
    size_t count = 0u;
    const char *p = s;

    while (*p != '\0') {
        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        int hi = hex_nibble(p[0]);
        int lo = (p[1] != '\0') ? hex_nibble(p[1]) : -1;
        CHECK(hi >= 0 && lo >= 0);
        CHECK(count < out_cap);
        out[count++] = (uint8_t)((hi << 4) | lo);
        p += 2;
    }
    return count;
}

static void trim_inplace(char *s)
{
    size_t len = strlen(s);
    while (len > 0u && (s[len - 1u] == '\n' || s[len - 1u] == '\r' ||
                        s[len - 1u] == ' ' || s[len - 1u] == '\t')) {
        s[--len] = '\0';
    }
}

static size_t load_vectors(const char *path, test_vector_t *vecs, size_t max_vecs)
{
    FILE *fp = fopen(path, "r");
    CHECK(fp != NULL);

    char line[512];
    size_t count = 0u;

    while (fgets(line, (int)sizeof(line), fp) != NULL) {
        trim_inplace(line);
        if (line[0] == '\0' || line[0] == '#') {
            continue;
        }
        CHECK(count < max_vecs);

        /* Split by '|' into 6 columns: label | kind | fields | crc | raw | wire */
        char *cols[6];
        size_t col_idx = 0u;
        char *cur = line;
        for (col_idx = 0u; col_idx < 6u; col_idx++) {
            cols[col_idx] = cur;
            if (col_idx < 5u) {
                char *bar = strchr(cur, '|');
                CHECK(bar != NULL);
                *bar = '\0';
                cur = bar + 1;
            }
        }

        test_vector_t *v = &vecs[count];
        memset(v, 0, sizeof(*v));

        char kind[16];
        CHECK(sscanf(cols[0], " %63s", v->label) == 1);
        CHECK(sscanf(cols[1], " %15s", kind) == 1);
        v->is_sample = (strcmp(kind, "sample") == 0);

        CHECK(sscanf(cols[2],
                     " %" SCNu8 " %" SCNu8 " %" SCNu32 " %" SCNd32 " %" SCNd32 " %" SCNd32,
                     &v->sample.type,
                     &v->sample.seq,
                     &v->sample.timestamp_us,
                     &v->sample.x,
                     &v->sample.y,
                     &v->sample.adc) == 6);

        unsigned int crc_val = 0u;
        CHECK(sscanf(cols[3], " 0x%x", &crc_val) == 1);
        v->crc = (uint16_t)crc_val;

        v->raw_len = parse_hex_bytes(cols[4], v->raw, sizeof(v->raw));
        v->wire_len = parse_hex_bytes(cols[5], v->wire, sizeof(v->wire));
        CHECK(v->raw_len > 0u && v->wire_len > 0u);
        count++;
    }

    fclose(fp);
    CHECK(count > 0u);
    return count;
}

static bool samples_match(const serial_sample_t *a, const serial_sample_t *b)
{
    return a->type == b->type &&
           a->seq == b->seq &&
           a->timestamp_us == b->timestamp_us &&
           a->x == b->x &&
           a->y == b->y &&
           a->adc == b->adc;
}

static void put_u32_le(uint8_t *dst, uint32_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8) & 0xFFu);
    dst[2] = (uint8_t)((v >> 16) & 0xFFu);
    dst[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void build_raw_from_sample(const serial_sample_t *s, uint8_t *raw)
{
    raw[0] = s->type;
    raw[1] = s->seq;
    put_u32_le(&raw[2], s->timestamp_us);
    put_u32_le(&raw[6], (uint32_t)s->x);
    put_u32_le(&raw[10], (uint32_t)s->y);
    put_u32_le(&raw[14], (uint32_t)s->adc);
}

static uint16_t read_crc_from_raw(const uint8_t *raw)
{
    return (uint16_t)((uint16_t)raw[18] | ((uint16_t)raw[19] << 8));
}

static size_t build_wire_frame(const uint8_t *raw, size_t raw_len,
                               uint8_t *out, size_t out_cap)
{
    CHECK(out_cap >= 2u);
    size_t n = serial_cobs_encode(raw, raw_len, out, out_cap - 1u);
    CHECK(n > 0u);
    out[n] = 0x00u;
    return n + 1u;
}

static void test_crc_check_value(void)
{
    const uint8_t msg[] = "123456789";
    uint16_t crc = serial_crc16_ccitt_false(msg, 9u);
    CHECK(crc == 0x29B1u);
    printf("[PASS] CRC-16/CCITT-FALSE('123456789') == 0x%04X\n", crc);
}

static void test_vectors_encode_and_decode(const test_vector_t *vecs, size_t count)
{
    bool saw_trailing_zero = false;

    for (size_t i = 0u; i < count; i++) {
        const test_vector_t *v = &vecs[i];
        uint8_t out_wire[32];

        if (v->is_sample) {
            /* Check vector raw bytes and CRC column against vector sample fields. */
            uint8_t expected_raw[32];
            memset(expected_raw, 0, sizeof(expected_raw));
            build_raw_from_sample(&v->sample, expected_raw);
            uint16_t computed_crc = serial_crc16_ccitt_false(expected_raw, SERIAL_RAW_BODY_LEN);
            CHECK(v->raw_len == SERIAL_RAW_PKT_LEN);
            CHECK(memcmp(v->raw, expected_raw, SERIAL_RAW_BODY_LEN) == 0);
            CHECK(v->crc == computed_crc);
            CHECK(read_crc_from_raw(v->raw) == v->crc);
            if (v->raw[v->raw_len - 1u] == 0x00u) {
                saw_trailing_zero = true;
            }

            /* Check encoder output matches vector wire bytes exactly. */
            size_t n = serial_encode_sample(&v->sample, out_wire, sizeof(out_wire));
            CHECK(n == v->wire_len);
            CHECK(memcmp(out_wire, v->wire, v->wire_len) == 0);

            /* Check decoder accepts vector fed one byte at a time. */
            serial_decoder_t dec;
            serial_decoder_init(&dec);
            serial_sample_t decoded;
            serial_decode_status_t final_st = SERIAL_DECODE_NONE;

            for (size_t b = 0u; b < v->wire_len; b++) {
                final_st = serial_decoder_feed(&dec, v->wire[b], &decoded);
                if (b + 1u < v->wire_len) {
                    CHECK(final_st == SERIAL_DECODE_NONE);
                }
            }
            CHECK(final_st == SERIAL_DECODE_OK);
            CHECK(samples_match(&decoded, &v->sample));
            CHECK(decoded.type == SERIAL_PKT_TYPE_SAMPLE);

            /* Check decoded fields rebuild the vector raw bytes. */
            uint8_t decoded_raw[32];
            memset(decoded_raw, 0, sizeof(decoded_raw));
            build_raw_from_sample(&decoded, decoded_raw);
            CHECK(memcmp(decoded_raw, expected_raw, SERIAL_RAW_BODY_LEN) == 0);
            CHECK(dec.packet_count == 1u);
            CHECK(dec.error_count == 0u);
        } else {
            /* 4-byte COBS vector: check COBS encode/decode and packet length rejection. */
            size_t cobs_n = serial_cobs_encode(v->raw, v->raw_len, out_wire, sizeof(out_wire) - 1u);
            CHECK(cobs_n > 0u);
            out_wire[cobs_n] = 0x00u;
            CHECK(cobs_n + 1u == v->wire_len);
            CHECK(memcmp(out_wire, v->wire, v->wire_len) == 0);

            uint8_t round_raw[32];
            size_t round_len = 0u;
            CHECK(serial_cobs_decode(out_wire, cobs_n, round_raw, sizeof(round_raw), &round_len));
            CHECK(round_len == v->raw_len);
            CHECK(memcmp(round_raw, v->raw, v->raw_len) == 0);

            /* Feeding the 4-byte COBS frame into the sample decoder must return BAD_LENGTH. */
            serial_decoder_t dec;
            serial_decoder_init(&dec);
            serial_sample_t decoded;
            serial_decode_status_t st = SERIAL_DECODE_NONE;
            for (size_t b = 0u; b < v->wire_len; b++) {
                st = serial_decoder_feed(&dec, v->wire[b], &decoded);
            }
            CHECK(st == SERIAL_DECODE_BAD_LENGTH);
            CHECK(dec.error_count == 1u);
        }

        printf("[PASS] vector %-16s (%zu wire bytes)\n", v->label, v->wire_len);
    }

    CHECK(saw_trailing_zero);
    printf("[PASS] vector raw bytes and CRC columns verified (trailing-zero vector present)\n");
}

static void test_error_status_codes(const test_vector_t *good_vec)
{
    serial_decoder_t dec;
    serial_sample_t out;
    serial_decode_status_t st = SERIAL_DECODE_NONE;

    uint8_t good_raw[SERIAL_RAW_PKT_LEN];
    CHECK(good_vec->raw_len == SERIAL_RAW_PKT_LEN);
    memcpy(good_raw, good_vec->raw, sizeof(good_raw));

    /* 1. BAD_COBS: code byte 0x10 claims 15 bytes follow, but only 2 bytes exist before 0x00. */
    serial_decoder_init(&dec);
    CHECK(serial_decoder_feed(&dec, 0x10u, &out) == SERIAL_DECODE_NONE);
    CHECK(serial_decoder_feed(&dec, 0x01u, &out) == SERIAL_DECODE_NONE);
    CHECK(serial_decoder_feed(&dec, 0x02u, &out) == SERIAL_DECODE_NONE);
    st = serial_decoder_feed(&dec, 0x00u, &out);
    CHECK(st == SERIAL_DECODE_BAD_COBS);
    CHECK(dec.error_count == 1u);
    CHECK(dec.packet_count == 0u);

    /* 2. BAD_LENGTH: valid COBS encoding of 5 bytes followed by 0x00. */
    serial_decoder_init(&dec);
    const uint8_t short_cobs[] = {0x06u, 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x00u};
    for (size_t i = 0u; i < sizeof(short_cobs); i++) {
        st = serial_decoder_feed(&dec, short_cobs[i], &out);
    }
    CHECK(st == SERIAL_DECODE_BAD_LENGTH);
    CHECK(dec.error_count == 1u);
    CHECK(dec.packet_count == 0u);

    /* Recovery after BAD_LENGTH: a good frame decodes afterwards. */
    st = SERIAL_DECODE_NONE;
    for (size_t i = 0u; i < good_vec->wire_len; i++) {
        st = serial_decoder_feed(&dec, good_vec->wire[i], &out);
    }
    CHECK(st == SERIAL_DECODE_OK);
    CHECK(samples_match(&out, &good_vec->sample));
    CHECK(dec.packet_count == 1u);
    CHECK(dec.error_count == 1u);

    /* 3. BAD_TYPE: hand-built raw packet with type=0x02, correct CRC, COBS encoded. */
    uint8_t wrong_type_raw[SERIAL_RAW_PKT_LEN];
    memcpy(wrong_type_raw, good_raw, sizeof(wrong_type_raw));
    wrong_type_raw[0] = 0x02u;
    uint16_t wrong_type_crc = serial_crc16_ccitt_false(wrong_type_raw, SERIAL_RAW_BODY_LEN);
    wrong_type_raw[18] = (uint8_t)(wrong_type_crc & 0xFFu);
    wrong_type_raw[19] = (uint8_t)((wrong_type_crc >> 8) & 0xFFu);
    uint8_t wrong_type_frame[32];
    size_t wrong_type_len = build_wire_frame(wrong_type_raw, sizeof(wrong_type_raw),
                                             wrong_type_frame, sizeof(wrong_type_frame));
    CHECK(wrong_type_len == SERIAL_WIRE_FRAME_LEN);
    serial_decoder_init(&dec);
    for (size_t i = 0u; i < wrong_type_len; i++) {
        st = serial_decoder_feed(&dec, wrong_type_frame[i], &out);
    }
    CHECK(st == SERIAL_DECODE_BAD_TYPE);
    CHECK(dec.error_count == 1u);
    CHECK(dec.packet_count == 0u);

    /* 4. BAD_CRC: flip a payload byte (not the CRC bytes) and keep the old CRC. */
    uint8_t bad_crc_raw[SERIAL_RAW_PKT_LEN];
    memcpy(bad_crc_raw, good_raw, sizeof(bad_crc_raw));
    bad_crc_raw[6] ^= 0x01u; /* payload byte x, CRC bytes untouched */
    uint8_t bad_crc_frame[32];
    size_t bad_crc_len = build_wire_frame(bad_crc_raw, sizeof(bad_crc_raw),
                                          bad_crc_frame, sizeof(bad_crc_frame));
    CHECK(bad_crc_len == SERIAL_WIRE_FRAME_LEN);
    serial_decoder_init(&dec);
    for (size_t i = 0u; i < bad_crc_len; i++) {
        st = serial_decoder_feed(&dec, bad_crc_frame[i], &out);
    }
    CHECK(st == SERIAL_DECODE_BAD_CRC);
    CHECK(dec.error_count == 1u);
    CHECK(dec.packet_count == 0u);

    /* Recovery after BAD_CRC: a good frame decodes afterwards. */
    st = SERIAL_DECODE_NONE;
    for (size_t i = 0u; i < good_vec->wire_len; i++) {
        st = serial_decoder_feed(&dec, good_vec->wire[i], &out);
    }
    CHECK(st == SERIAL_DECODE_OK);
    CHECK(samples_match(&out, &good_vec->sample));
    CHECK(dec.packet_count == 1u);
    CHECK(dec.error_count == 1u);

    /* 5. OVERFLOW: 22 non-zero bytes without 0x00. */
    serial_decoder_init(&dec);
    for (size_t i = 0u; i < SERIAL_COBS_LEN; i++) {
        CHECK(serial_decoder_feed(&dec, 0x01u, &out) == SERIAL_DECODE_NONE);
    }
    st = serial_decoder_feed(&dec, 0x01u, &out);
    CHECK(st == SERIAL_DECODE_OVERFLOW);
    CHECK(dec.error_count == 1u);
    CHECK(dec.packet_count == 0u);

    printf("[PASS] split error codes (BAD_COBS, BAD_LENGTH, BAD_TYPE, BAD_CRC, OVERFLOW)\n");
}

static void test_single_bit_flips(const test_vector_t *good_vec)
{
    for (size_t pos = 0u; pos < good_vec->wire_len; pos++) {
        for (unsigned int bit = 0u; bit < 8u; bit++) {
            uint8_t bad[SERIAL_WIRE_FRAME_LEN];
            memcpy(bad, good_vec->wire, sizeof(bad));
            bad[pos] ^= (uint8_t)(1u << bit);

            serial_decoder_t dec;
            serial_decoder_init(&dec);
            serial_sample_t out;
            bool saw_ok = false;

            for (size_t i = 0u; i < sizeof(bad); i++) {
                serial_decode_status_t st = serial_decoder_feed(&dec, bad[i], &out);
                if (st == SERIAL_DECODE_OK) {
                    saw_ok = true;
                }
            }

            /*
             * A valid frame with any single bit flipped must never decode as OK.
             * If the delimiter bit was flipped, the run overflows at byte 22.
             */
            CHECK(!saw_ok);
            CHECK(dec.packet_count == 0u);
            CHECK(dec.error_count >= 1u);
        }
    }
    printf("[PASS] single-bit flip rejected at all %zu positions x 8 bits\n",
           good_vec->wire_len);
}

static void test_midstream_resync(const test_vector_t *v1, const test_vector_t *v2)
{
    serial_decoder_t dec;
    serial_decoder_init(&dec);
    serial_sample_t out;

    /* Start feeding v1 from offset 10 (mid-frame), then immediately feed v2. */
    size_t ok_count = 0u;
    for (size_t i = 10u; i < v1->wire_len; i++) {
        if (serial_decoder_feed(&dec, v1->wire[i], &out) == SERIAL_DECODE_OK) {
            ok_count++;
        }
    }
    CHECK(ok_count == 0u);
    CHECK(dec.error_count == 1u);

    serial_decode_status_t last_st = SERIAL_DECODE_NONE;
    for (size_t i = 0u; i < v2->wire_len; i++) {
        last_st = serial_decoder_feed(&dec, v2->wire[i], &out);
        if (i + 1u < v2->wire_len) {
            CHECK(last_st == SERIAL_DECODE_NONE);
        }
    }
    CHECK(last_st == SERIAL_DECODE_OK);
    CHECK(samples_match(&out, &v2->sample));
    printf("[PASS] mid-frame start resynchronized and decoded next good frame\n");
}

static void test_empty_frames_and_back_to_back(const test_vector_t *v1,
                                               const test_vector_t *v2)
{
    serial_decoder_t dec;
    serial_sample_t out;

    /* Leading 0x00 and consecutive 0x00 bytes are ignored. */
    serial_decoder_init(&dec);
    CHECK(serial_decoder_feed(&dec, 0x00u, &out) == SERIAL_DECODE_NONE);
    CHECK(serial_decoder_feed(&dec, 0x00u, &out) == SERIAL_DECODE_NONE);
    CHECK(serial_decoder_feed(&dec, 0x00u, &out) == SERIAL_DECODE_NONE);
    CHECK(dec.error_count == 0u);
    CHECK(dec.packet_count == 0u);
    CHECK(dec.len == 0u);

    for (size_t i = 0u; i < v1->wire_len; i++) {
        serial_decode_status_t st = serial_decoder_feed(&dec, v1->wire[i], &out);
        if (i + 1u == v1->wire_len) {
            CHECK(st == SERIAL_DECODE_OK);
        } else {
            CHECK(st == SERIAL_DECODE_NONE);
        }
    }
    CHECK(samples_match(&out, &v1->sample));
    CHECK(dec.packet_count == 1u);
    CHECK(dec.error_count == 0u);

    /* Two clean frames back to back in one decoder: packet_count == 2. */
    serial_decoder_init(&dec);
    size_t ok_count = 0u;
    for (size_t i = 0u; i < v1->wire_len; i++) {
        if (serial_decoder_feed(&dec, v1->wire[i], &out) == SERIAL_DECODE_OK) {
            ok_count++;
        }
    }
    for (size_t i = 0u; i < v2->wire_len; i++) {
        if (serial_decoder_feed(&dec, v2->wire[i], &out) == SERIAL_DECODE_OK) {
            ok_count++;
            CHECK(samples_match(&out, &v2->sample));
        }
    }
    CHECK(ok_count == 2u);
    CHECK(dec.packet_count == 2u);
    CHECK(dec.error_count == 0u);
    printf("[PASS] empty frames ignored; two back-to-back frames decoded (packet_count == 2)\n");
}

static void test_injected_zero_split(const test_vector_t *good_vec,
                                     const test_vector_t *next_vec)
{
    /* Inject a 0x00 in the middle of a good frame after byte 4. */
    uint8_t stream[64];
    size_t n = 0u;
    for (size_t i = 0u; i < 5u; i++) {
        stream[n++] = good_vec->wire[i];
    }
    stream[n++] = 0x00u;
    for (size_t i = 5u; i < good_vec->wire_len; i++) {
        stream[n++] = good_vec->wire[i];
    }

    serial_decoder_t dec;
    serial_decoder_init(&dec);
    serial_sample_t out;
    size_t ok_count = 0u;
    for (size_t i = 0u; i < n; i++) {
        serial_decode_status_t st = serial_decoder_feed(&dec, stream[i], &out);
        if (st == SERIAL_DECODE_OK) {
            ok_count++;
        }
    }
    CHECK(ok_count == 0u);
    CHECK(dec.packet_count == 0u);
    CHECK(dec.error_count >= 2u);
    CHECK(dec.len == 0u);

    /* Next good frame still decodes. */
    serial_decode_status_t last_st = SERIAL_DECODE_NONE;
    for (size_t i = 0u; i < next_vec->wire_len; i++) {
        last_st = serial_decoder_feed(&dec, next_vec->wire[i], &out);
        if (i + 1u < next_vec->wire_len) {
            CHECK(last_st == SERIAL_DECODE_NONE);
        }
    }
    CHECK(last_st == SERIAL_DECODE_OK);
    CHECK(samples_match(&out, &next_vec->sample));
    printf("[PASS] injected 0x00 split frame into two invalid fragments; next good frame decoded\n");
}

static void test_seq_gap(void)
{
    CHECK(serial_seq_gap(255u, 0u) == 0u);
    CHECK(serial_seq_gap(0u, 1u) == 0u);
    CHECK(serial_seq_gap(5u, 9u) == 3u);
    CHECK(serial_seq_gap(254u, 0u) == 1u);
    CHECK(serial_seq_gap(0u, 0u) == 255u);
    CHECK(serial_seq_gap(255u, 255u) == 255u);
    printf("[PASS] serial_seq_gap (wraparound 255->0 gives 0; gap of 3 gives 3)\n");
}

static void test_api_arguments_and_capacity(void)
{
    serial_decoder_t dec;
    serial_decoder_init(NULL); /* Must not crash. */
    serial_decoder_init(&dec);

    serial_sample_t out;
    CHECK(serial_decoder_feed(NULL, 0x00u, &out) == SERIAL_DECODE_INVALID_ARG);
    CHECK(serial_decoder_feed(&dec, 0x00u, NULL) == SERIAL_DECODE_INVALID_ARG);
    CHECK(dec.packet_count == 0u);
    CHECK(dec.error_count == 0u);

    /* Cobs encode and decode with in_len == 0. */
    uint8_t small_out[8];
    CHECK(serial_cobs_encode(NULL, 0u, NULL, 0u) == 0u);
    CHECK(serial_cobs_encode(NULL, 0u, small_out, sizeof(small_out)) == 1u);
    CHECK(small_out[0] == 0x01u);
    CHECK(serial_cobs_encode(NULL, 1u, small_out, sizeof(small_out)) == 0u);

    size_t out_len = 99u;
    uint8_t empty_out[1];
    CHECK(serial_cobs_decode(NULL, 0u, empty_out, sizeof(empty_out), &out_len));
    CHECK(out_len == 0u);
    CHECK(!serial_cobs_decode(NULL, 1u, empty_out, sizeof(empty_out), &out_len));
    CHECK(out_len == 0u);

    /* Exact and too-small output capacity for COBS encode/decode. */
    const uint8_t raw4[] = {0x11u, 0x00u, 0x22u, 0x33u};
    const uint8_t enc5[] = {0x02u, 0x11u, 0x03u, 0x22u, 0x33u};
    uint8_t enc_buf[8];
    CHECK(serial_cobs_encode(raw4, sizeof(raw4), NULL, 8u) == 0u);
    CHECK(serial_cobs_encode(raw4, sizeof(raw4), enc_buf, 4u) == 0u);
    CHECK(serial_cobs_encode(raw4, sizeof(raw4), enc_buf, 5u) == 5u);
    CHECK(memcmp(enc_buf, enc5, 5u) == 0);

    uint8_t dec_buf[8];
    CHECK(!serial_cobs_decode(enc5, sizeof(enc5), NULL, 8u, &out_len));
    CHECK(out_len == 0u);
    CHECK(!serial_cobs_decode(enc5, sizeof(enc5), dec_buf, 3u, &out_len));
    CHECK(out_len == 0u);
    CHECK(!serial_cobs_decode(enc5, sizeof(enc5), dec_buf, 4u, NULL));
    CHECK(serial_cobs_decode(enc5, sizeof(enc5), dec_buf, 4u, &out_len));
    CHECK(out_len == 4u);
    CHECK(memcmp(dec_buf, raw4, 4u) == 0);

    /* Decoder rejects a code byte that points past the frame end. */
    serial_decoder_init(&dec);
    serial_decode_status_t st = SERIAL_DECODE_NONE;
    const uint8_t past_end[] = {0x10u, 0x01u, 0x02u, 0x00u};
    for (size_t i = 0u; i < sizeof(past_end); i++) {
        st = serial_decoder_feed(&dec, past_end[i], &out);
    }
    CHECK(st == SERIAL_DECODE_BAD_COBS);

    /* Encoder capacity and forced type byte 0x01. */
    serial_sample_t s = {0x01u, 7u, 123u, -1, 2, 3};
    uint8_t frame[SERIAL_WIRE_FRAME_LEN];
    CHECK(serial_encode_sample(NULL, frame, sizeof(frame)) == 0u);
    CHECK(serial_encode_sample(&s, NULL, sizeof(frame)) == 0u);
    CHECK(serial_encode_sample(&s, frame, SERIAL_WIRE_FRAME_LEN - 1u) == 0u);
    CHECK(serial_encode_sample(&s, frame, SERIAL_WIRE_FRAME_LEN) == SERIAL_WIRE_FRAME_LEN);

    serial_sample_t typed = s;
    typed.type = 0x02u;
    uint8_t typed_frame[SERIAL_WIRE_FRAME_LEN];
    CHECK(serial_encode_sample(&typed, typed_frame, sizeof(typed_frame)) == SERIAL_WIRE_FRAME_LEN);
    CHECK(memcmp(typed_frame, frame, sizeof(frame)) == 0);
    serial_decoder_init(&dec);
    for (size_t i = 0u; i < sizeof(typed_frame); i++) {
        st = serial_decoder_feed(&dec, typed_frame[i], &out);
    }
    CHECK(st == SERIAL_DECODE_OK);
    CHECK(out.type == SERIAL_PKT_TYPE_SAMPLE);
    CHECK(samples_match(&out, &s));

    printf("[PASS] NULL args, in_len==0, exact/too-small capacities, code past end, forced type\n");
}

static void test_pathological_runs(const test_vector_t *good_vec)
{
    serial_decoder_t dec;
    serial_decoder_init(&dec);
    serial_sample_t out;

    /* 21-byte frame of all 0x01 followed by 0x00 -> decodes to 20 zeros -> BAD_TYPE. */
    serial_decode_status_t st = SERIAL_DECODE_NONE;
    for (size_t i = 0u; i < SERIAL_COBS_LEN; i++) {
        st = serial_decoder_feed(&dec, 0x01u, &out);
        CHECK(st == SERIAL_DECODE_NONE);
    }
    st = serial_decoder_feed(&dec, 0x00u, &out);
    CHECK(st == SERIAL_DECODE_BAD_TYPE);
    CHECK(dec.len == 0u);

    /* 30-byte run without 0x00 -> OVERFLOW on byte 22, RESYNC for bytes 23..30, then 0x00 resets. */
    size_t overflow_count = 0u;
    for (size_t i = 0u; i < 30u; i++) {
        st = serial_decoder_feed(&dec, (uint8_t)(0x10u + i), &out);
        if (st == SERIAL_DECODE_OVERFLOW) {
            overflow_count++;
        } else {
            CHECK(st == SERIAL_DECODE_NONE);
        }
        CHECK(dec.len <= SERIAL_COBS_LEN);
    }
    CHECK(overflow_count == 1u);

    /* Next 0x00 exits RESYNC, then good_vec decodes cleanly. */
    CHECK(serial_decoder_feed(&dec, 0x00u, &out) == SERIAL_DECODE_NONE);
    for (size_t i = 0u; i < good_vec->wire_len; i++) {
        st = serial_decoder_feed(&dec, good_vec->wire[i], &out);
    }
    CHECK(st == SERIAL_DECODE_OK);
    CHECK(samples_match(&out, &good_vec->sample));

    printf("[PASS] 21x0x01 frame and 30-byte non-zero run handled safely + recovered\n");
}

static uint32_t xorshift32(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static void test_fuzz(void)
{
    uint32_t rng = 0xC0FFEE42u;
    serial_decoder_t dec;
    serial_decoder_init(&dec);
    serial_sample_t out;

    uint8_t frame_buf[SERIAL_COBS_LEN];
    size_t frame_len = 0u;
    bool resync = false;
    uint32_t ok_count = 0u;
    uint32_t bad_ok_count = 0u;

    for (uint32_t i = 0u; i < 1000000u; i++) {
        uint32_t r = xorshift32(&rng);
        uint8_t b = ((r % 4u) == 0u) ? 0x00u : (uint8_t)((r >> 8) & 0xFFu);

        serial_decode_status_t st = serial_decoder_feed(&dec, b, &out);
        CHECK(dec.len <= SERIAL_COBS_LEN);

        /* Mirror received bytes in a small buffer to verify any OK independently. */
        if (resync) {
            if (b == 0x00u) {
                resync = false;
                frame_len = 0u;
            }
        } else if (b != 0x00u) {
            if (frame_len < SERIAL_COBS_LEN) {
                frame_buf[frame_len++] = b;
            } else {
                frame_len = 0u;
                resync = true;
            }
        } else {
            if (frame_len > 0u) {
                CHECK(st != SERIAL_DECODE_OK || b == 0x00u);
                if (st == SERIAL_DECODE_OK) {
                    uint8_t raw[SERIAL_RAW_PKT_LEN];
                    size_t raw_len = 0u;
                    if (serial_cobs_decode(frame_buf, frame_len, raw, sizeof(raw), &raw_len) &&
                        raw_len == SERIAL_RAW_PKT_LEN &&
                        raw[0] == SERIAL_PKT_TYPE_SAMPLE &&
                        serial_crc16_ccitt_false(raw, SERIAL_RAW_BODY_LEN) == read_crc_from_raw(raw)) {
                        ok_count++;
                    } else {
                        bad_ok_count++;
                    }
                }
                frame_len = 0u;
            }
        }
    }

    CHECK(bad_ok_count == 0u);
    printf("[PASS] fuzz 1,000,000 bytes (fixed seed, 0x00 mixed in): no crash, %" PRIu32
           " OK (all CRC-valid), %" PRIu32 " errors\n",
           ok_count, dec.error_count);
}

int main(void)
{
    test_vector_t vecs[MAX_VECTORS];
    size_t count = load_vectors("test_vectors.txt", vecs, MAX_VECTORS);

    test_crc_check_value();
    test_vectors_encode_and_decode(vecs, count);
    test_error_status_codes(&vecs[0]);
    test_single_bit_flips(&vecs[0]);
    test_midstream_resync(&vecs[0], &vecs[2]);
    test_empty_frames_and_back_to_back(&vecs[0], &vecs[2]);
    test_injected_zero_split(&vecs[0], &vecs[2]);
    test_seq_gap();
    test_api_arguments_and_capacity();
    test_pathological_runs(&vecs[0]);
    test_fuzz();

    printf("ALL test_serial CHECKS PASSED\n");
    return 0;
}
