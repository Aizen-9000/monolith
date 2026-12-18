#ifndef SERIAL_PROTO_H
#define SERIAL_PROTO_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Packet constants matching SPEC.md */
#define SERIAL_PKT_TYPE_SAMPLE  0x01u
#define SERIAL_RAW_BODY_LEN     18u  /* type(1) + seq(1) + ts(4) + x(4) + y(4) + adc(4) */
#define SERIAL_RAW_PKT_LEN      20u  /* body(18) + crc16(2) */
#define SERIAL_COBS_LEN         21u  /* 20 raw bytes + 1 COBS overhead byte (no 0x00s) */
#define SERIAL_WIRE_FRAME_LEN   22u  /* 21 COBS bytes + 1 trailing 0x00 delimiter */

/* Decoded sensor sample (CRC is verified internally and not exposed here). */
typedef struct {
    uint8_t  type;
    uint8_t  seq;
    uint32_t timestamp_us;
    int32_t  x;
    int32_t  y;
    int32_t  adc;
} serial_sample_t;

/* Result returned by serial_decoder_feed() for each input byte. */
typedef enum {
    SERIAL_DECODE_NONE       = 0,  /* Need more bytes (or ignored empty/resync byte) */
    SERIAL_DECODE_OK         = 1,  /* Valid packet decoded into *out_sample */
    SERIAL_DECODE_BAD_COBS   = -1, /* Invalid COBS block structure */
    SERIAL_DECODE_BAD_LENGTH = -2, /* Decoded length != SERIAL_RAW_PKT_LEN (20) */
    SERIAL_DECODE_BAD_TYPE   = -3, /* Decoded type != SERIAL_PKT_TYPE_SAMPLE (0x01) */
    SERIAL_DECODE_BAD_CRC    = -4, /* CRC-16/CCITT-FALSE mismatch */
    SERIAL_DECODE_OVERFLOW   = -5, /* More than 21 non-zero bytes without 0x00 */
    SERIAL_DECODE_INVALID_ARG = -6 /* NULL decoder or output sample pointer */
} serial_decode_status_t;

/* Internal states of the byte-at-a-time receiver state machine. */
typedef enum {
    SERIAL_RX_COLLECTING = 0, /* Accumulating non-zero COBS bytes until 0x00 */
    SERIAL_RX_RESYNC     = 1  /* Buffer overflowed; skipping bytes until next 0x00 */
} serial_rx_state_t;

/* Caller-allocated decoder context (zero malloc). */
typedef struct {
    uint8_t           buf[SERIAL_COBS_LEN];
    size_t            len;
    serial_rx_state_t state;
    uint32_t          packet_count;
    uint32_t          error_count;
} serial_decoder_t;

/* Computes CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection/xor). */
uint16_t serial_crc16_ccitt_false(const uint8_t *data, size_t len);

/*
 * Encodes `in_len` raw bytes using COBS (without trailing 0x00 delimiter).
 * Returns encoded byte count, or 0 on invalid arguments or insufficient out_cap.
 * This library supports packets of at most 254 bytes, so the 0xFF code path
 * is never needed for valid sample packets (20 raw bytes).
 */
size_t serial_cobs_encode(const uint8_t *in,
                          size_t in_len,
                          uint8_t *out,
                          size_t out_cap);

/*
 * Decodes a whole COBS body (without trailing 0x00 delimiter).
 * Returns true on valid COBS structure fitting in `out_cap`.
 * On failure, *out_len is set to 0. This library supports packets of at most
 * 254 bytes, so the 0xFF code path is never needed for valid sample packets.
 */
bool serial_cobs_decode(const uint8_t *in,
                        size_t in_len,
                        uint8_t *out,
                        size_t out_cap,
                        size_t *out_len);

/*
 * Encodes one sample into a 22-byte COBS frame terminated by 0x00.
 * Returns SERIAL_WIRE_FRAME_LEN (22) on success, or 0 if arguments are invalid
 * or out_cap < SERIAL_WIRE_FRAME_LEN.
 */
size_t serial_encode_sample(const serial_sample_t *sample,
                            uint8_t *out_buf,
                            size_t out_cap);

/* Initializes (or resets) a decoder state machine. */
void serial_decoder_init(serial_decoder_t *dec);

/* Returns the number of missed packets between prev and curr ((curr - prev - 1) & 0xFF). */
uint8_t serial_seq_gap(uint8_t prev, uint8_t curr);

/*
 * Feeds one byte from the serial stream into the decoder state machine.
 * When SERIAL_DECODE_OK is returned, *out_sample holds the verified packet.
 * Returns SERIAL_DECODE_INVALID_ARG if dec or out_sample is NULL.
 */
serial_decode_status_t serial_decoder_feed(serial_decoder_t *dec,
                                           uint8_t byte,
                                           serial_sample_t *out_sample);

#ifdef __cplusplus
}
#endif

#endif /* SERIAL_PROTO_H */
