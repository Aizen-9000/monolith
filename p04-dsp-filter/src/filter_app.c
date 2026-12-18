/*
 * Stage 2: C99 filter program for the DSP filter pipeline.
 *
 * Reads a two-column CSV file (time_s,amplitude), applies ONE filter,
 * and writes a two-column CSV file (time_s,amplitude) with the result.
 *
 * Usage:
 *   filter_app <input.csv> <output.csv> <ma|fir|iir|notch>
 *
 * Rules:
 *   - C99 only, no external libraries. Only the C standard library is used.
 *   - Fixed-size buffers, no malloc / calloc / realloc.
 *   - All filter coefficients come from the generated header
 *     "filter_coeffs.h" (made by tools/gen_coeffs.py). No hand-typed
 *     coefficients.
 *   - Every filter is causal and starts from rest (all past samples and
 *     past outputs are 0). The time column of the input is copied as is.
 *
 * Data from this program is processed SYNTHETIC data.
 */

/* fopen/fprintf are standard C99; this define only stops a warning on MSVC. */
#define _CRT_SECURE_NO_WARNINGS

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "filter_coeffs.h"

/* ---- Fixed-size storage (no malloc) ---- */
#define MAX_SAMPLES 16384   /* > 5000 samples used by the 5 s test signal */
#define LINE_BUF 256        /* one CSV line is about 25 characters */

static double g_time[MAX_SAMPLES];   /* time in seconds from the CSV */
static double g_in[MAX_SAMPLES];     /* input samples x[n] */
static double g_out[MAX_SAMPLES];    /* filtered samples y[n] */

/* ------------------------------------------------------------------ */
/* CSV reading                                                         */
/* ------------------------------------------------------------------ */

/*
 * Reads "time_s,amplitude" rows into t[] and x[].
 * The first line may be the text header; it is skipped when the first
 * field is not a number. Returns the number of samples, or -1 on error.
 */
static int read_csv(const char *path, double *t, double *x, int capacity)
{
    FILE *f;
    char line[LINE_BUF];
    int n = 0;

    f = fopen(path, "r");
    if (f == NULL) {
        fprintf(stderr, "error: cannot open input file '%s'\n", path);
        return -1;
    }

    while (fgets(line, sizeof line, f) != NULL) {
        char *end_time;
        char *end_amp;
        double tv;
        double xv;

        tv = strtod(line, &end_time);
        if (end_time == line) {
            continue;               /* header or blank line: skip */
        }
        if (*end_time != ',') {
            fprintf(stderr, "error: missing comma after time in '%s'\n", path);
            fclose(f);
            return -1;
        }
        xv = strtod(end_time + 1, &end_amp);
        if (end_amp == end_time + 1) {
            fprintf(stderr, "error: bad amplitude in '%s'\n", path);
            fclose(f);
            return -1;
        }
        if (n >= capacity) {
            fprintf(stderr, "error: input has more than %d samples\n", capacity);
            fclose(f);
            return -1;
        }
        t[n] = tv;
        x[n] = xv;
        n++;
    }

    fclose(f);
    if (n == 0) {
        fprintf(stderr, "error: no samples found in '%s'\n", path);
        return -1;
    }
    return n;
}

/* ------------------------------------------------------------------ */
/* CSV writing                                                         */
/* ------------------------------------------------------------------ */

static int write_csv(const char *path, const double *t, const double *y, int n)
{
    FILE *f;
    int i;

    f = fopen(path, "w");
    if (f == NULL) {
        fprintf(stderr, "error: cannot open output file '%s'\n", path);
        return -1;
    }

    fprintf(f, "time_s,amplitude\n");
    for (i = 0; i < n; i++) {
        /* Same 8 decimals as the generator, so values round-trip cleanly. */
        fprintf(f, "%.8f,%.8f\n", t[i], y[i]);
    }

    if (fclose(f) != 0) {
        fprintf(stderr, "error: cannot close output file '%s'\n", path);
        return -1;
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* Filter 1: moving average                                           */
/* ------------------------------------------------------------------ */
/*
 * Difference equation:
 *   y[n] = sum_{k=0}^{M-1} h[k] * x[n-k],   h[k] = 1/M
 * Transfer function:
 *   H(z) = (1/M) * (1 - z^-M) / (1 - z^-1)
 *
 * Implementation: keep the last M samples in a ring buffer.
 * "hist[idx]" is the oldest sample in the window. Before x[n] enters,
 * the window is x[n-M] .. x[n-1]. Each step replaces the oldest sample
 * with x[n], so the window becomes x[n-M+1] .. x[n].
 * The running sum is updated by subtract-oldest, add-newest.
 */
static void filter_moving_average(const double *x, double *y, int n)
{
    static double hist[MA_TAPS];
    double sum = 0.0;
    int idx = 0;
    int i;
    int k;

    for (k = 0; k < MA_TAPS; k++) {
        hist[k] = 0.0;              /* start from rest: past samples are 0 */
    }

    for (i = 0; i < n; i++) {
        sum -= hist[idx];           /* remove oldest sample from the sum */
        hist[idx] = x[i];           /* store new sample in its place */
        sum += x[i];                /* add newest sample to the sum */
        idx++;
        if (idx == MA_TAPS) {
            idx = 0;                /* wrap the ring buffer */
        }
        y[i] = sum * MA_COEFFS[0];  /* MA_COEFFS[0] = 1/M */
    }
}

/* ------------------------------------------------------------------ */
/* Filter 2: windowed-sinc FIR low-pass                               */
/* ------------------------------------------------------------------ */
/*
 * Difference equation (direct form FIR):
 *   y[n] = sum_{k=0}^{N-1} h[k] * x[n-k]
 * Transfer function:
 *   H(z) = sum_{k=0}^{N-1} h[k] * z^-k
 *
 * h[k] = FIR_COEFFS[k] comes from the Hamming-windowed sinc design.
 * N is odd and h is symmetric, so the phase is linear and the group
 * delay is exactly (N-1)/2 = 50 samples. The output is the input shifted
 * by 50 samples, filtered.
 *
 * Implementation: ring buffer "hist" holds the last N samples.
 * hist[idx] is overwritten with x[n], then we read backwards from idx:
 * hist[idx] = x[n], hist[idx-1] = x[n-1], ... (indices wrap mod N).
 * Each hist[...] is multiplied by the matching coefficient h[k].
 */
static void filter_fir(const double *x, double *y, int n)
{
    static double hist[FIR_TAPS];
    int idx = 0;
    int i;
    int k;
    int p;

    for (k = 0; k < FIR_TAPS; k++) {
        hist[k] = 0.0;              /* start from rest: past samples are 0 */
    }

    for (i = 0; i < n; i++) {
        double acc = 0.0;

        hist[idx] = x[i];           /* newest sample goes at hist[idx] */
        p = idx;
        for (k = 0; k < FIR_TAPS; k++) {
            acc += FIR_COEFFS[k] * hist[p];   /* h[k] * x[n-k] */
            p--;
            if (p < 0) {
                p = FIR_TAPS - 1;   /* wrap backwards in the ring buffer */
            }
        }
        idx++;
        if (idx == FIR_TAPS) {
            idx = 0;
        }
        y[i] = acc;
    }
}

/* ------------------------------------------------------------------ */
/* Filter 3: first-order IIR low-pass                                 */
/* ------------------------------------------------------------------ */
/*
 * Difference equation:
 *   y[n] = b0 * x[n] - a1 * y[n-1]
 *        = alpha * x[n] + (1 - alpha) * y[n-1]
 * Transfer function:
 *   H(z) = alpha / (1 - (1 - alpha) * z^-1)
 * with alpha = 1 - exp(-2*pi*fc/fs), fc = 5 Hz.
 *
 * yprev holds y[n-1]. It starts at 0 (rest condition).
 */
static void filter_iir(const double *x, double *y, int n)
{
    double yprev = 0.0;
    int i;

    for (i = 0; i < n; i++) {
        double yn = IIR_B0 * x[i] - IIR_A1 * yprev;
        y[i] = yn;
        yprev = yn;                 /* become y[n-1] for the next step */
    }
}

/* ------------------------------------------------------------------ */
/* Filter 4: 50 Hz biquad notch                                       */
/* ------------------------------------------------------------------ */
/*
 * Difference equation (direct form I):
 *   y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2]
 *                    - a1*y[n-1] - a2*y[n-2]
 * Transfer function:
 *   H(z) = (b0 + b1*z^-1 + b2*z^-2) / (1 + a1*z^-1 + a2*z^-2)
 *
 * Coefficients come from scipy.signal.iirnotch(50 Hz, Q=5, fs=1000).
 * The numerator has zeros on the unit circle at +/-50 Hz, so the gain
 * at 50 Hz is exactly 0. x1,x2,y1,y2 hold the two past inputs/outputs
 * and start at 0 (rest condition).
 */
static void filter_notch(const double *x, double *y, int n)
{
    double x1 = 0.0, x2 = 0.0;
    double y1 = 0.0, y2 = 0.0;
    int i;

    for (i = 0; i < n; i++) {
        double yn = NOTCH_B0 * x[i] + NOTCH_B1 * x1 + NOTCH_B2 * x2
                  - NOTCH_A1 * y1 - NOTCH_A2 * y2;
        y[i] = yn;
        x2 = x1;
        x1 = x[i];                  /* shift the input history */
        y2 = y1;
        y1 = yn;                    /* shift the output history */
    }
}

/* ------------------------------------------------------------------ */
/* Main                                                                */
/* ------------------------------------------------------------------ */

static void usage(const char *prog)
{
    fprintf(stderr,
            "usage: %s <input.csv> <output.csv> <ma|fir|iir|notch>\n"
            "  ma    = moving average, M = %d taps\n"
            "  fir   = windowed-sinc FIR low-pass, N = %d taps\n"
            "  iir   = first-order IIR low-pass\n"
            "  notch = 50 Hz biquad notch\n",
            prog, MA_TAPS, FIR_TAPS);
}

int main(int argc, char **argv)
{
    const char *in_path;
    const char *out_path;
    const char *filter_name;
    int n;

    if (argc != 4) {
        usage(argv[0]);
        return 1;
    }
    in_path = argv[1];
    out_path = argv[2];
    filter_name = argv[3];

    n = read_csv(in_path, g_time, g_in, MAX_SAMPLES);
    if (n < 0) {
        return 1;
    }

    if (strcmp(filter_name, "ma") == 0) {
        filter_moving_average(g_in, g_out, n);
    } else if (strcmp(filter_name, "fir") == 0) {
        filter_fir(g_in, g_out, n);
    } else if (strcmp(filter_name, "iir") == 0) {
        filter_iir(g_in, g_out, n);
    } else if (strcmp(filter_name, "notch") == 0) {
        filter_notch(g_in, g_out, n);
    } else {
        fprintf(stderr, "error: unknown filter '%s'\n", filter_name);
        usage(argv[0]);
        return 1;
    }

    if (write_csv(out_path, g_time, g_out, n) != 0) {
        return 1;
    }

    printf("filter=%s samples=%d output=%s\n", filter_name, n, out_path);
    return 0;
}
