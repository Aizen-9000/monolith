#!/usr/bin/env python3
"""Stage 2 (design step): compute filter coefficients in Python and write
them to a generated C header (src/filter_coeffs.h).

No coefficient in the C program is typed by hand. The C program only
includes the header this script produces. The same design function,
design_filters(), is imported by tools/evaluate.py so that the plots
and numbers use exactly the coefficients the C program uses.

Filter designs
--------------
1. Moving average, M = 20 taps.
   H(f) = sin(pi*f*M/fs) / (M*sin(pi*f/fs)) * exp(-j*pi*f*(M-1)/fs)
   The magnitude has exact zeros at f = k*fs/M = k*50 Hz, so 50 Hz hum
   falls on the first zero. Delay is (M-1)/2 = 9.5 samples = 9.5 ms.
   (M = 20 also keeps 2 Hz almost untouched: gain ~ 0.983.)

2. Windowed-sinc FIR low-pass, N = 101 taps, fc = 10 Hz, Hamming window.
   h[n] = (2*fc/fs) * sinc(2*fc/fs * (n - (N-1)/2)) * w[n]
   with w[n] = 0.54 - 0.46*cos(2*pi*n/(N-1)) and 0 <= n <= N-1.
   Choice: N odd -> symmetric impulse response -> linear phase, integer
   group delay of (N-1)/2 = 50 samples (50 ms). Hamming window sidelobes
   are about -53 dB, so stopband rejection is about 53 dB. Hamming
   transition width is about 3.3*fs/N = 32.7 Hz; with fc = 10 Hz the
   stopband starts near 26 Hz, so 50 Hz hum is well inside the stopband.
   fc = 10 Hz keeps the 2 Hz sine in the passband (gain ~ 1.000) and
   removes most of the white noise above 10 Hz.

3. First-order IIR low-pass (exponential smoothing), fc = 5 Hz.
   alpha = 1 - exp(-2*pi*fc/fs)
   y[n] = alpha*x[n] + (1 - alpha)*y[n-1]
   H(z) = alpha / (1 - (1 - alpha)*z^-1).
   Choice: fc = 5 Hz gives gain ~ 0.93 at 2 Hz (small loss) and about
   -20 dB at 50 Hz. A first-order filter is weak but simple, and it is
   included for comparison.

4. Biquad notch at 50 Hz, Q = 5 (bandwidth = f0/Q = 10 Hz).
   Designed with scipy.signal.iirnotch (RBJ cookbook formulas):
   w0 = 2*pi*f0/fs, alpha_n = sin(w0)/(2*Q)
   b = [1, -2*cos(w0), 1] / (1 + alpha_n)
   a = [1 + alpha_n, -2*cos(w0), 1 - alpha_n] / (1 + alpha_n)
   Gain at 2 Hz is ~ 1.000, gain at 50 Hz is exactly 0.
"""

import os
import numpy as np
from scipy import signal

# --- Sample rate (must match the generated test data) ---
FS = 1000.0

# --- Design parameters ---
MA_TAPS = 20
FIR_TAPS = 101
FIR_CUTOFF_HZ = 10.0
IIR_CUTOFF_HZ = 5.0
NOTCH_F0_HZ = 50.0
NOTCH_Q = 5.0

OUT_PATH = os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src", "filter_coeffs.h")
)


def design_filters():
    """Compute all filter coefficients. Returns one dict with numpy arrays.

    b and a are transfer-function polynomials in z^-1:
      H(z) = (b[0] + b[1] z^-1 + ...) / (a[0] + a[1] z^-1 + ...), a[0] = 1.
    """
    # 1. Moving average: all taps equal 1/M.
    ma = np.ones(MA_TAPS) / MA_TAPS

    # 2. Windowed-sinc FIR (Hamming window, unity DC gain from firwin).
    fir = signal.firwin(FIR_TAPS, FIR_CUTOFF_HZ, window="hamming", fs=FS, scale=True)

    # 3. First-order IIR low-pass.
    iir_b0 = 1.0 - np.exp(-2.0 * np.pi * IIR_CUTOFF_HZ / FS)
    iir_a1 = -(1.0 - iir_b0)  # a1 in a[0]*y[n] + a1*y[n-1] = b0*x[n]
    iir_b = np.array([iir_b0])
    iir_a = np.array([1.0, iir_a1])

    # 4. Biquad notch at 50 Hz.
    notch_b, notch_a = signal.iirnotch(NOTCH_F0_HZ, NOTCH_Q, fs=FS)
    notch_b = notch_b / notch_a[0]
    notch_a = notch_a / notch_a[0]

    return {
        "fs": FS,
        "ma_taps": MA_TAPS, "ma": ma,
        "fir_taps": FIR_TAPS, "fir_cutoff_hz": FIR_CUTOFF_HZ, "fir": fir,
        "iir_cutoff_hz": IIR_CUTOFF_HZ, "iir_b": iir_b, "iir_a": iir_a,
        "notch_f0_hz": NOTCH_F0_HZ, "notch_q": NOTCH_Q,
        "notch_b": notch_b, "notch_a": notch_a,
    }


def gain_db(b, a, f_hz, fs=FS):
    """Magnitude response in dB at one frequency, from the transfer function."""
    w = 2.0 * np.pi * f_hz / fs
    z1 = np.exp(-1j * w)
    h = np.polyval(b[::-1], z1) / np.polyval(a[::-1], z1)
    return 20.0 * np.log10(max(abs(h), 1e-300))


def fmt_array(values, per_line=4):
    """Format a C array initializer, one indent level, wrapped lines."""
    parts = [f"{v:.17g}" for v in values]
    lines = []
    for i in range(0, len(parts), per_line):
        lines.append("    " + ", ".join(parts[i:i + per_line]))
    return ",\n".join(lines)


def main():
    d = design_filters()
    ma, fir = d["ma"], d["fir"]
    iir_b, iir_a = d["iir_b"], d["iir_a"]
    notch_b, notch_a = d["notch_b"], d["notch_a"]
    iir_b0, iir_a1 = iir_b[0], iir_a[1]

    # --- Report the designed responses (computed, not guessed) ---
    print("Designed filter coefficients (fs = 1000 Hz)")
    print(f"moving average: M = {MA_TAPS} taps   "
          f"gain@2Hz = {gain_db(ma, [1.0], 2.0):+.2f} dB   "
          f"gain@50Hz = {gain_db(ma, [1.0], 50.0):+.2f} dB")
    print(f"FIR low-pass:   N = {FIR_TAPS} taps, fc = {FIR_CUTOFF_HZ} Hz, Hamming   "
          f"gain@2Hz = {gain_db(fir, [1.0], 2.0):+.2f} dB   "
          f"gain@50Hz = {gain_db(fir, [1.0], 50.0):+.2f} dB")
    print(f"IIR low-pass:   fc = {IIR_CUTOFF_HZ} Hz   "
          f"b0 = {iir_b0:.8f}   "
          f"gain@2Hz = {gain_db(iir_b, iir_a, 2.0):+.2f} dB   "
          f"gain@50Hz = {gain_db(iir_b, iir_a, 50.0):+.2f} dB")
    print(f"Notch biquad:   f0 = {NOTCH_F0_HZ} Hz, Q = {NOTCH_Q}   "
          f"gain@2Hz = {gain_db(notch_b, notch_a, 2.0):+.2f} dB   "
          f"gain@50Hz = {gain_db(notch_b, notch_a, 50.0):+.2f} dB")

    # --- Write the C header ---
    os.makedirs(os.path.dirname(OUT_PATH), exist_ok=True)
    text = f"""/* AUTO-GENERATED FILE - DO NOT EDIT BY HAND.
 * Made by tools/gen_coeffs.py with numpy/scipy.
 * Regenerate with:  python tools/gen_coeffs.py
 *
 * Sample rate: {FS:.0f} Hz
 * Moving average:  M = {MA_TAPS} taps, h[k] = 1/{MA_TAPS}.  Nulls at k*50 Hz.
 * FIR low-pass:    N = {FIR_TAPS} taps, fc = {FIR_CUTOFF_HZ} Hz, Hamming window.
 * First-order IIR: fc = {IIR_CUTOFF_HZ} Hz, alpha = 1 - exp(-2*pi*fc/fs).
 *                  y[n] = IIR_B0*x[n] - IIR_A1*y[n-1]
 * Notch biquad:    f0 = {NOTCH_F0_HZ} Hz, Q = {NOTCH_Q} (scipy.signal.iirnotch).
 *                  y[n] = B0*x[n] + B1*x[n-1] + B2*x[n-2]
 *                         - A1*y[n-1] - A2*y[n-2]
 */
#ifndef FILTER_COEFFS_H
#define FILTER_COEFFS_H

#define FS_HZ {FS:.1f}

#define MA_TAPS {MA_TAPS}
static const double MA_COEFFS[MA_TAPS] = {{
{fmt_array(ma)}
}};

#define FIR_TAPS {FIR_TAPS}
static const double FIR_COEFFS[FIR_TAPS] = {{
{fmt_array(fir)}
}};

/* First-order IIR low-pass */
#define IIR_B0 ({iir_b0:.17g})
#define IIR_A1 ({iir_a1:.17g})

/* 50 Hz notch biquad (a[0] = 1) */
#define NOTCH_B0 ({notch_b[0]:.17g})
#define NOTCH_B1 ({notch_b[1]:.17g})
#define NOTCH_B2 ({notch_b[2]:.17g})
#define NOTCH_A1 ({notch_a[1]:.17g})
#define NOTCH_A2 ({notch_a[2]:.17g})

#endif /* FILTER_COEFFS_H */
"""
    with open(OUT_PATH, "w", encoding="ascii", newline="\n") as f:
        f.write(text)
    print(f"wrote {OUT_PATH}")


if __name__ == "__main__":
    main()
