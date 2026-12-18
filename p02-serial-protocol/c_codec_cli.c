#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "serial_proto.h"

/*
 * Small C99 CLI wrapper around serial_proto.c used for cross-checking against
 * the Python reference decoder:
 *   c_codec_cli encode <samples.txt> <out.bin>
 *   c_codec_cli decode <in.bin>
 */

static int cmd_encode(const char *in_path, const char *out_path)
{
    FILE *fin = fopen(in_path, "r");
    if (fin == NULL) {
        fprintf(stderr, "Failed to open input text file: %s\n", in_path);
        return 1;
    }

    FILE *fout = fopen(out_path, "wb");
    if (fout == NULL) {
        fprintf(stderr, "Failed to open output binary file: %s\n", out_path);
        fclose(fin);
        return 1;
    }

    uint8_t type = 0u;
    uint8_t seq = 0u;
    uint32_t ts = 0u;
    int32_t x = 0;
    int32_t y = 0;
    int32_t adc = 0;

    while (fscanf(fin,
                  "%" SCNu8 " %" SCNu8 " %" SCNu32 " %" SCNd32 " %" SCNd32 " %" SCNd32,
                  &type,
                  &seq,
                  &ts,
                  &x,
                  &y,
                  &adc) == 6) {
        serial_sample_t sample = {type, seq, ts, x, y, adc};
        uint8_t frame[SERIAL_WIRE_FRAME_LEN];
        size_t n = serial_encode_sample(&sample, frame, sizeof(frame));
        if (n != SERIAL_WIRE_FRAME_LEN) {
            fprintf(stderr, "serial_encode_sample failed\n");
            fclose(fin);
            fclose(fout);
            return 1;
        }
        if (fwrite(frame, 1u, n, fout) != n) {
            fprintf(stderr, "Failed writing encoded frame\n");
            fclose(fin);
            fclose(fout);
            return 1;
        }
    }

    fclose(fin);
    fclose(fout);
    return 0;
}

static int cmd_decode(const char *in_path)
{
    FILE *fin = fopen(in_path, "rb");
    if (fin == NULL) {
        fprintf(stderr, "Failed to open input binary file: %s\n", in_path);
        return 1;
    }

    serial_decoder_t dec;
    serial_decoder_init(&dec);

    int ch = 0;
    while ((ch = fgetc(fin)) != EOF) {
        serial_sample_t sample;
        serial_decode_status_t st = serial_decoder_feed(&dec, (uint8_t)ch, &sample);
        if (st == SERIAL_DECODE_OK) {
            printf("OK %" PRIu8 " %" PRIu8 " %" PRIu32 " %" PRId32 " %" PRId32 " %" PRId32 "\n",
                   sample.type,
                   sample.seq,
                   sample.timestamp_us,
                   sample.x,
                   sample.y,
                   sample.adc);
        } else if (st == SERIAL_DECODE_ERROR) {
            printf("ERR\n");
        }
    }

    printf("SUMMARY %" PRIu32 " %" PRIu32 "\n", dec.packet_count, dec.error_count);
    fclose(fin);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc == 4 && strcmp(argv[1], "encode") == 0) {
        return cmd_encode(argv[2], argv[3]);
    }
    if (argc == 3 && strcmp(argv[1], "decode") == 0) {
        return cmd_decode(argv[2]);
    }

    fprintf(stderr,
            "Usage:\n"
            "  %s encode <samples.txt> <out.bin>\n"
            "  %s decode <in.bin>\n",
            argv[0],
            argv[0]);
    return 2;
}
