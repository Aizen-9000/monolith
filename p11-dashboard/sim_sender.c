/*
 * sim_sender.c - synthetic sensor stream generator for p11-dashboard.
 *
 * Includes ../p02-serial-protocol/serial_proto.c and uses
 * serial_encode_sample() to emit COBS-framed sample packets on stdout.
 *
 * Options:
 *   --pps N          packets per second (default 100)
 *   --seed N         unsigned seed for the random generators (default 1)
 *   --corrupt P      probability [0..1] to corrupt each wire byte (default 0)
 *   --corrupt-min N  first wire byte index (0..21) that can be corrupted (default 0)
 *   --corrupt-max N  last wire byte index (0..21) that can be corrupted (default 21)
 *   --drop P         probability [0..1] to drop each wire byte (default 0)
 *   --skip P         probability [0..1] to skip a whole packet (default 0)
 *   --count N        number of sample packets to generate (default 100)
 *   --interval-us N  timestamp_us step per packet (default 1000000/pps)
 *   --start-ts N     first timestamp_us value (default 0)
 *   --manifest FILE  write generated samples and each packet's fate to FILE
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

#include "../p02-serial-protocol/serial_proto.h"
#include "../p02-serial-protocol/serial_proto.c"

typedef struct {
    uint64_t state;
} rng_t;

static uint64_t rng_next_u64(rng_t *rng)
{
    uint64_t x = rng->state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    rng->state = x;
    return x * 2685821657736338717ULL;
}

static uint32_t rng_next_u32(rng_t *rng)
{
    return (uint32_t)(rng_next_u64(rng) >> 32);
}

static void rng_seed(rng_t *rng, uint64_t seed, uint64_t salt)
{
    uint64_t s = seed ^ salt;
    if (s == 0u) {
        s = 0x9E3779B97F4A7C15ULL;
    }
    rng->state = s;
    (void)rng_next_u64(rng);
}

/* Convert a probability in [0,1] to a threshold in [0, 2^32]. */
static uint64_t prob_threshold(double p)
{
    double scaled;
    if (p <= 0.0) {
        return 0u;
    }
    if (p >= 1.0) {
        return 4294967296ULL;
    }
    scaled = p * 4294967296.0;
    return (uint64_t)scaled;
}

static int prob_hit(rng_t *rng, uint64_t threshold)
{
    return (uint64_t)rng_next_u32(rng) < threshold;
}

/* Triangle wave in [-amp, +amp] with the given period in samples. */
static int32_t tri_wave(int64_t t, int64_t period, int32_t amp)
{
    int64_t span = 2 * period;
    int64_t phase = t % span;
    int64_t up;
    int64_t v;
    if (phase < 0) {
        phase += span;
    }
    up = (phase < period) ? phase : (span - phase);
    v = (up * 2 * (int64_t)amp) / period - (int64_t)amp;
    return (int32_t)v;
}

static void usage(FILE *out, const char *prog)
{
    fprintf(out,
            "usage: %s [--pps N] [--seed N] [--corrupt P] [--corrupt-min N]\n"
            "          [--corrupt-max N] [--drop P] [--skip P] [--count N]\n"
            "          [--interval-us N] [--start-ts N] [--manifest FILE]\n",
            prog);
}

/* Append one fault token (kind = 'c' or 'd', index = wire byte index). */
static void append_fault(char *buf, size_t cap, size_t *len, char kind, size_t index)
{
    int n;
    if (*len >= cap) {
        return;
    }
    n = snprintf(buf + *len, cap - *len, "%s%c%u",
                 (*len > 0u) ? "," : "", kind, (unsigned int)index);
    if (n > 0) {
        *len += (size_t)n;
        if (*len >= cap) {
            *len = cap - 1u;
        }
    }
}

int main(int argc, char **argv)
{
    double pps = 100.0;
    uint64_t seed = 1u;
    double p_corrupt = 0.0;
    size_t corrupt_min = 0u;
    size_t corrupt_max = SERIAL_WIRE_FRAME_LEN - 1u;
    double p_drop = 0.0;
    double p_skip = 0.0;
    long long count_ll = 100;
    long long interval_ll = -1;
    unsigned long long start_ts_ull = 0u;
    const char *manifest_path = NULL;

    rng_t rng_data;
    rng_t rng_fault;
    uint64_t th_corrupt;
    uint64_t th_drop;
    uint64_t th_skip;
    long long i;
    long long generated = 0;
    long long skipped = 0;
    long long emitted = 0;
    long long corrupted_bytes = 0;
    long long dropped_bytes = 0;
    long long bytes_written = 0;
    uint32_t interval_us;
    uint32_t timestamp_us;
    FILE *manifest = NULL;
    int merge_pending = 0;
    int argi;

    for (argi = 1; argi < argc; argi++) {
        const char *a = argv[argi];
        const char *v = (argi + 1 < argc) ? argv[argi + 1] : NULL;
        if (strcmp(a, "--help") == 0 || strcmp(a, "-h") == 0) {
            usage(stdout, argv[0]);
            return 0;
        }
        if (v == NULL) {
            fprintf(stderr, "error: missing value for %s\n", a);
            usage(stderr, argv[0]);
            return 2;
        }
        if (strcmp(a, "--pps") == 0) {
            pps = strtod(v, NULL);
            if (!(pps > 0.0)) {
                fprintf(stderr, "error: --pps must be > 0\n");
                return 2;
            }
        } else if (strcmp(a, "--seed") == 0) {
            seed = (uint64_t)strtoull(v, NULL, 0);
        } else if (strcmp(a, "--corrupt") == 0) {
            p_corrupt = strtod(v, NULL);
            if (!(p_corrupt >= 0.0 && p_corrupt <= 1.0)) {
                fprintf(stderr, "error: --corrupt must be in [0,1]\n");
                return 2;
            }
        } else if (strcmp(a, "--corrupt-min") == 0) {
            long v2 = strtol(v, NULL, 0);
            if (v2 < 0 || v2 >= (long)SERIAL_WIRE_FRAME_LEN) {
                fprintf(stderr, "error: --corrupt-min must be in [0,21]\n");
                return 2;
            }
            corrupt_min = (size_t)v2;
        } else if (strcmp(a, "--corrupt-max") == 0) {
            long v2 = strtol(v, NULL, 0);
            if (v2 < 0 || v2 >= (long)SERIAL_WIRE_FRAME_LEN) {
                fprintf(stderr, "error: --corrupt-max must be in [0,21]\n");
                return 2;
            }
            corrupt_max = (size_t)v2;
        } else if (strcmp(a, "--drop") == 0) {
            p_drop = strtod(v, NULL);
            if (!(p_drop >= 0.0 && p_drop <= 1.0)) {
                fprintf(stderr, "error: --drop must be in [0,1]\n");
                return 2;
            }
        } else if (strcmp(a, "--skip") == 0) {
            p_skip = strtod(v, NULL);
            if (!(p_skip >= 0.0 && p_skip <= 1.0)) {
                fprintf(stderr, "error: --skip must be in [0,1]\n");
                return 2;
            }
        } else if (strcmp(a, "--count") == 0) {
            count_ll = strtoll(v, NULL, 0);
            if (count_ll < 0) {
                fprintf(stderr, "error: --count must be >= 0\n");
                return 2;
            }
        } else if (strcmp(a, "--interval-us") == 0) {
            interval_ll = strtoll(v, NULL, 0);
            if (interval_ll < 0) {
                fprintf(stderr, "error: --interval-us must be >= 0\n");
                return 2;
            }
        } else if (strcmp(a, "--start-ts") == 0) {
            start_ts_ull = strtoull(v, NULL, 0);
        } else if (strcmp(a, "--manifest") == 0) {
            manifest_path = v;
        } else {
            fprintf(stderr, "error: unknown option %s\n", a);
            usage(stderr, argv[0]);
            return 2;
        }
        argi++;
    }

    if (corrupt_min > corrupt_max) {
        fprintf(stderr, "error: --corrupt-min must be <= --corrupt-max\n");
        return 2;
    }

    if (interval_ll < 0) {
        double iv = 1000000.0 / pps;
        if (iv < 1.0) {
            iv = 1.0;
        }
        interval_ll = (long long)(iv + 0.5);
    }
    interval_us = (uint32_t)((unsigned long long)interval_ll & 0xFFFFFFFFULL);
    timestamp_us = (uint32_t)(start_ts_ull & 0xFFFFFFFFULL);

#ifdef _WIN32
    /* Keep stdout in binary mode so 0x0A bytes are not changed to CR LF. */
    if (_setmode(_fileno(stdout), _O_BINARY) == -1) {
        fprintf(stderr, "error: cannot set stdout to binary mode\n");
        return 1;
    }
#endif

    rng_seed(&rng_data, seed, 0x123456789ABCDEF0ULL);
    rng_seed(&rng_fault, seed, 0x0F1E2D3C4B5A6978ULL);
    th_corrupt = prob_threshold(p_corrupt);
    th_drop = prob_threshold(p_drop);
    th_skip = prob_threshold(p_skip);

    if (manifest_path != NULL) {
        manifest = fopen(manifest_path, "wb");
        if (manifest == NULL) {
            fprintf(stderr, "error: cannot open manifest %s\n", manifest_path);
            return 2;
        }
    }

    for (i = 0; i < count_ll; i++) {
        serial_sample_t s;
        uint8_t frame[SERIAL_WIRE_FRAME_LEN];
        uint8_t wire[SERIAL_WIRE_FRAME_LEN];
        size_t frame_len = 0;
        size_t wire_len = 0;
        size_t b;
        int is_skipped;
        int delim_missing = 0;
        int data_dropped = 0;
        int data_corrupted = 0;
        const char *fate;
        uint32_t n;
        char faults_buf[512];
        size_t faults_len = 0u;

        faults_buf[0] = '\0';
        s.type = SERIAL_PKT_TYPE_SAMPLE;
        s.seq = (uint8_t)((uint64_t)i & 0xFFu);
        s.timestamp_us = timestamp_us;
        s.x = tri_wave(i, 200, 10000);
        s.y = tri_wave(i, 500, 5000);
        n = rng_next_u32(&rng_data) % 401u;
        s.adc = (int32_t)(2048 + (int32_t)n) - 200;

        generated++;
        is_skipped = prob_hit(&rng_fault, th_skip);

        if (is_skipped) {
            skipped++;
            fate = "skipped";
        } else {
            frame_len = serial_encode_sample(&s, frame, sizeof(frame));
            if (frame_len != SERIAL_WIRE_FRAME_LEN) {
                fprintf(stderr, "error: serial_encode_sample failed\n");
                if (manifest != NULL) {
                    fclose(manifest);
                }
                return 1;
            }
            emitted++;
            for (b = 0; b < frame_len; b++) {
                uint8_t out_byte = frame[b];
                int is_delim = (b == frame_len - 1u);
                if (prob_hit(&rng_fault, th_drop)) {
                    dropped_bytes++;
                    append_fault(faults_buf, sizeof(faults_buf), &faults_len,
                                 'd', b);
                    if (is_delim) {
                        delim_missing = 1;
                    } else {
                        data_dropped = 1;
                    }
                    continue;
                }
                if (b >= corrupt_min && b <= corrupt_max &&
                    prob_hit(&rng_fault, th_corrupt)) {
                    uint32_t off = rng_next_u32(&rng_fault) % 255u;
                    out_byte = (uint8_t)(out_byte + 1u + (uint8_t)off);
                    corrupted_bytes++;
                    append_fault(faults_buf, sizeof(faults_buf), &faults_len,
                                 'c', b);
                    if (is_delim) {
                        delim_missing = 1;
                    } else {
                        data_corrupted = 1;
                    }
                }
                wire[wire_len++] = out_byte;
            }
            /* A missing delimiter merges frames until the next intact
             * delimiter. All frames in that merged run are lost. */
            if (merge_pending) {
                fate = "merged_delimiter";
                if (!delim_missing) {
                    merge_pending = 0;
                }
            } else if (delim_missing) {
                fate = "merged_delimiter";
                merge_pending = 1;
            } else if (data_dropped) {
                fate = "dropped_byte";
            } else if (data_corrupted) {
                fate = "corruption";
            } else {
                fate = "accepted";
            }
        }

        if (manifest != NULL) {
            fprintf(manifest, "%u %u %d %d %d %s %s\n",
                    (unsigned int)s.seq,
                    (unsigned int)s.timestamp_us,
                    (int)s.x, (int)s.y, (int)s.adc,
                    fate,
                    (faults_len > 0u) ? faults_buf : "-");
        }

        if (!is_skipped) {
            for (b = 0; b < wire_len; b++) {
                if (fputc((int)wire[b], stdout) == EOF) {
                    fprintf(stderr, "error: write to stdout failed\n");
                    if (manifest != NULL) {
                        fclose(manifest);
                    }
                    return 1;
                }
                bytes_written++;
            }
        }
        timestamp_us = (uint32_t)(timestamp_us + interval_us);
    }

    if (fflush(stdout) != 0) {
        fprintf(stderr, "error: flush of stdout failed\n");
        if (manifest != NULL) {
            fclose(manifest);
        }
        return 1;
    }
    if (manifest != NULL) {
        fclose(manifest);
    }

    fprintf(stderr,
            "generated=%lld skipped=%lld emitted=%lld corrupted_bytes=%lld "
            "dropped_bytes=%lld bytes_written=%lld\n",
            generated, skipped, emitted, corrupted_bytes, dropped_bytes,
            bytes_written);
    return 0;
}
