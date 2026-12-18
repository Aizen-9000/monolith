#include <inttypes.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

#include "serial_proto.h"

static const char *status_name(serial_decode_status_t st)
{
    switch (st) {
    case SERIAL_DECODE_OK: return "OK";
    case SERIAL_DECODE_BAD_COBS: return "BAD_COBS";
    case SERIAL_DECODE_BAD_LENGTH: return "BAD_LENGTH";
    case SERIAL_DECODE_BAD_TYPE: return "BAD_TYPE";
    case SERIAL_DECODE_BAD_CRC: return "BAD_CRC";
    case SERIAL_DECODE_OVERFLOW: return "OVERFLOW";
    case SERIAL_DECODE_NONE: return "NONE";
    default: return "UNKNOWN";
    }
}

int main(void)
{
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif

    serial_decoder_t dec;
    serial_sample_t sample;
    size_t offset = 0u;
    int ch;

    serial_decoder_init(&dec);
    while ((ch = fgetc(stdin)) != EOF) {
        serial_decode_status_t st = serial_decoder_feed(&dec, (uint8_t)ch, &sample);
        if (st == SERIAL_DECODE_OK) {
            printf("%zu OK seq=%u timestamp_us=%" PRIu32 " x=%" PRId32
                   " y=%" PRId32 " adc=%" PRId32 "\n",
                   offset,
                   (unsigned)sample.seq,
                   sample.timestamp_us,
                   sample.x,
                   sample.y,
                   sample.adc);
        } else if (st != SERIAL_DECODE_NONE) {
            printf("%zu %s\n", offset, status_name(st));
        }
        offset++;
    }
    return 0;
}
