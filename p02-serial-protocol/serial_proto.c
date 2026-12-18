#include "serial_proto.h"

/* Writes a 16-bit unsigned integer in little-endian byte order. */
static void write_u16_le(uint8_t *dst, uint16_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8) & 0xFFu);
}

/* Writes a 32-bit unsigned integer in little-endian byte order. */
static void write_u32_le(uint8_t *dst, uint32_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8) & 0xFFu);
    dst[2] = (uint8_t)((v >> 16) & 0xFFu);
    dst[3] = (uint8_t)((v >> 24) & 0xFFu);
}

/* Writes a 32-bit signed integer in two's complement little-endian order. */
static void write_i32_le(uint8_t *dst, int32_t v)
{
    /* Cast to uint32_t so bit shifts operate strictly on unsigned bits. */
    write_u32_le(dst, (uint32_t)v);
}

/* Reads a 16-bit unsigned integer from little-endian bytes. */
static uint16_t read_u16_le(const uint8_t *src)
{
    return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8));
}

/* Reads a 32-bit unsigned integer from little-endian bytes. */
static uint32_t read_u32_le(const uint8_t *src)
{
    return ((uint32_t)src[0]) |
           ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}

/* Reads a 32-bit signed two's complement integer from little-endian bytes. */
static int32_t read_i32_le(const uint8_t *src)
{
    uint32_t u = read_u32_le(src);
    if (u <= 0x7FFFFFFFu) {
        return (int32_t)u;
    }
    /* Portable two's complement conversion without signed overflow. */
    return -(int32_t)(~u) - 1;
}

size_t serial_cobs_encode(const uint8_t *in,
                          size_t in_len,
                          uint8_t *out,
                          size_t out_cap)
{
    if (out == NULL || out_cap < 1u || (in == NULL && in_len > 0u)) {
        return 0u;
    }

    size_t code_idx = 0u;
    size_t write_idx = 1u;
    uint8_t code = 1u;

    for (size_t i = 0u; i < in_len; i++) {
        uint8_t byte = in[i];
        if (byte == 0u) {
            /* Close the current run and reserve the next code byte slot. */
            out[code_idx] = code;
            if (write_idx >= out_cap) {
                return 0u;
            }
            code_idx = write_idx++;
            code = 1u;
        } else {
            if (write_idx >= out_cap) {
                return 0u;
            }
            out[write_idx++] = byte;
            code++;

            /* Every 254 non-zero bytes needs a 0xFF block with no implicit 0x00. */
            if (code == 0xFFu && (i + 1u) < in_len) {
                out[code_idx] = code;
                if (write_idx >= out_cap) {
                    return 0u;
                }
                code_idx = write_idx++;
                code = 1u;
            }
        }
    }

    out[code_idx] = code;
    return write_idx;
}

bool serial_cobs_decode(const uint8_t *in,
                        size_t in_len,
                        uint8_t *out,
                        size_t out_cap,
                        size_t *out_len)
{
    if (out_len == NULL) {
        return false;
    }
    *out_len = 0u;
    if ((in == NULL && in_len > 0u) || (out == NULL && out_cap > 0u)) {
        return false;
    }

    size_t r = 0u;
    size_t w = 0u;

    while (r < in_len) {
        uint8_t code = in[r++];
        if (code == 0u) {
            return false;
        }

        size_t data_len = (size_t)(code - 1u);
        if (data_len > (in_len - r)) {
            return false;
        }

        for (size_t i = 0u; i < data_len; i++) {
            uint8_t byte = in[r++];
            if (byte == 0u || w >= out_cap) {
                return false;
            }
            out[w++] = byte;
        }

        /* Restore implicit 0x00 unless this was a 0xFF block or end of frame. */
        if (code < 0xFFu && r < in_len) {
            if (w >= out_cap) {
                return false;
            }
            out[w++] = 0u;
        }
    }

    *out_len = w;
    return true;
}

uint16_t serial_crc16_ccitt_false(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;

    if (data == NULL) {
        return crc;
    }

    for (size_t i = 0u; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t bit = 0u; bit < 8u; bit++) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)(((unsigned int)crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)((unsigned int)crc << 1);
            }
        }
    }

    return crc;
}

size_t serial_encode_sample(const serial_sample_t *sample,
                            uint8_t *out_buf,
                            size_t out_cap)
{
    if (sample == NULL || out_buf == NULL || out_cap < SERIAL_WIRE_FRAME_LEN) {
        return 0u;
    }

    uint8_t raw[SERIAL_RAW_PKT_LEN];
    /* Sample frames always carry the sample type byte. */
    raw[0] = SERIAL_PKT_TYPE_SAMPLE;
    raw[1] = sample->seq;
    write_u32_le(&raw[2], sample->timestamp_us);
    write_i32_le(&raw[6], sample->x);
    write_i32_le(&raw[10], sample->y);
    write_i32_le(&raw[14], sample->adc);

    uint16_t crc = serial_crc16_ccitt_false(raw, SERIAL_RAW_BODY_LEN);
    write_u16_le(&raw[18], crc);

    /* Encode 20 raw bytes -> 21 COBS bytes, then append 0x00 delimiter. */
    size_t cobs_len = serial_cobs_encode(raw, SERIAL_RAW_PKT_LEN, out_buf, out_cap - 1u);
    if (cobs_len != SERIAL_COBS_LEN) {
        return 0u;
    }

    out_buf[cobs_len] = 0x00u;
    return cobs_len + 1u;
}

void serial_decoder_init(serial_decoder_t *dec)
{
    if (dec == NULL) {
        return;
    }
    for (size_t i = 0u; i < SERIAL_COBS_LEN; i++) {
        dec->buf[i] = 0u;
    }
    dec->len = 0u;
    dec->state = SERIAL_RX_COLLECTING;
    dec->packet_count = 0u;
    dec->error_count = 0u;
}

uint8_t serial_seq_gap(uint8_t prev, uint8_t curr)
{
    return (uint8_t)((uint8_t)(curr - prev - 1u) & 0xFFu);
}

serial_decode_status_t serial_decoder_feed(serial_decoder_t *dec,
                                           uint8_t byte,
                                           serial_sample_t *out_sample)
{
    if (dec == NULL || out_sample == NULL) {
        return SERIAL_DECODE_INVALID_ARG;
    }

    /* If a prior frame overflowed the buffer, discard bytes until the next 0x00. */
    if (dec->state == SERIAL_RX_RESYNC) {
        if (byte == 0x00u) {
            dec->len = 0u;
            dec->state = SERIAL_RX_COLLECTING;
        }
        return SERIAL_DECODE_NONE;
    }

    /* Non-zero byte: append to current frame, or enter resync on overflow. */
    if (byte != 0x00u) {
        if (dec->len < SERIAL_COBS_LEN) {
            dec->buf[dec->len++] = byte;
            return SERIAL_DECODE_NONE;
        }

        /* Received > 21 non-zero bytes without a 0x00 delimiter. */
        dec->len = 0u;
        dec->state = SERIAL_RX_RESYNC;
        dec->error_count++;
        return SERIAL_DECODE_OVERFLOW;
    }

    /*
     * Delimiter 0x00 arrived. Ignore empty frames (leading or consecutive
     * 0x00s).
     */
    if (dec->len == 0u) {
        return SERIAL_DECODE_NONE;
    }

    /*
     * Frame boundary: save the length for decoding and immediately reset the
     * receive state for the next frame. dec->len becomes 0 here, before any
     * validation runs, so every exit path below (OK, BAD_COBS, BAD_LENGTH,
     * BAD_TYPE, BAD_CRC) leaves the decoder in SERIAL_RX_COLLECTING with an
     * empty buffer. The next byte after this 0x00 is therefore byte 0 of the
     * next frame. An overflow instead resets dec->len at once and sets
     * SERIAL_RX_RESYNC; that state discards bytes until the next 0x00 is seen,
     * which returns the decoder to SERIAL_RX_COLLECTING with len == 0.
     */
    size_t frame_len = dec->len;
    dec->len = 0u;

    uint8_t raw[SERIAL_RAW_PKT_LEN];
    size_t raw_len = 0u;
    if (!serial_cobs_decode(dec->buf, frame_len, raw, SERIAL_RAW_PKT_LEN, &raw_len)) {
        dec->error_count++;
        return SERIAL_DECODE_BAD_COBS;
    }

    if (raw_len != SERIAL_RAW_PKT_LEN) {
        dec->error_count++;
        return SERIAL_DECODE_BAD_LENGTH;
    }

    if (raw[0] != SERIAL_PKT_TYPE_SAMPLE) {
        dec->error_count++;
        return SERIAL_DECODE_BAD_TYPE;
    }

    uint16_t expected_crc = serial_crc16_ccitt_false(raw, SERIAL_RAW_BODY_LEN);
    uint16_t actual_crc = read_u16_le(&raw[18]);
    if (expected_crc != actual_crc) {
        dec->error_count++;
        return SERIAL_DECODE_BAD_CRC;
    }

    out_sample->type = raw[0];
    out_sample->seq = raw[1];
    out_sample->timestamp_us = read_u32_le(&raw[2]);
    out_sample->x = read_i32_le(&raw[6]);
    out_sample->y = read_i32_le(&raw[10]);
    out_sample->adc = read_i32_le(&raw[14]);

    dec->packet_count++;
    return SERIAL_DECODE_OK;
}
