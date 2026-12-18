#!/usr/bin/env python3
"""Stage 1: generate a SYNTHETIC test signal for the DSP filter pipeline.

All data from this script is synthetic. It is not a recording.

Output (in data/):
  synthetic_noisy.csv - 2 Hz sine + 50 Hz hum + white noise
  synthetic_clean.csv - the clean 2 Hz sine only (reference)

Both files have a header line "time_s,amplitude" and 5000 rows.
Row n is sample n at time t = n / fs seconds.
"""

import os
import numpy as np

# --- Signal parameters (synthetic) ---
FS = 1000.0                 # Sample rate in Hz = samples per second
DURATION_S = 5.0            # Length of the signal in seconds
N = int(FS * DURATION_S)    # 5000 samples

F_SIGNAL = 2.0              # Target sine frequency in Hz
A_SIGNAL = 1.0              # Target sine amplitude

F_HUM = 50.0                # Mains hum frequency in Hz
A_HUM = 0.5                 # Mains hum amplitude

NOISE_STD = 0.2             # Standard deviation of the white noise
SEED = 42                   # Fixed seed -> same data every run

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "data")


def save_csv(path, t, x):
    """Write two columns: time in seconds and amplitude."""
    header = "time_s,amplitude"
    # %.8f keeps enough digits so the C reader can parse values exactly.
    np.savetxt(path, np.column_stack((t, x)), delimiter=",",
               header=header, comments="", fmt="%.8f")


def main():
    os.makedirs(OUT_DIR, exist_ok=True)

    # Discrete time axis: t[n] = n / fs, n = 0 .. N-1.
    t = np.arange(N) / FS

    # Clean reference: x_clean[n] = A * sin(2*pi*f*t[n]).
    x_clean = A_SIGNAL * np.sin(2.0 * np.pi * F_SIGNAL * t)

    # Mains hum: h[n] = A_hum * sin(2*pi*f_hum*t[n]).
    hum = A_HUM * np.sin(2.0 * np.pi * F_HUM * t)

    # White noise: independent Gaussian samples, mean 0, std NOISE_STD.
    rng = np.random.default_rng(SEED)
    noise = rng.normal(loc=0.0, scale=NOISE_STD, size=N)

    # Noisy signal: sum of the three parts.
    x_noisy = x_clean + hum + noise

    noisy_path = os.path.normpath(os.path.join(OUT_DIR, "synthetic_noisy.csv"))
    clean_path = os.path.normpath(os.path.join(OUT_DIR, "synthetic_clean.csv"))
    save_csv(noisy_path, t, x_noisy)
    save_csv(clean_path, t, x_clean)

    # Summary of the generated synthetic data.
    def rms(v):
        return float(np.sqrt(np.mean(v ** 2)))

    p_signal = float(np.mean(x_clean ** 2))
    err = x_noisy - x_clean
    p_err = float(np.mean(err ** 2))
    snr_db = 10.0 * np.log10(p_signal / p_err)

    print("SYNTHETIC DATA (not a real recording)")
    print(f"  fs = {FS:.0f} Hz, duration = {DURATION_S:.1f} s, samples = {N}")
    print(f"  signal: {A_SIGNAL} * sin(2*pi*{F_SIGNAL} Hz*t)")
    print(f"  hum:    {A_HUM} * sin(2*pi*{F_HUM} Hz*t)")
    print(f"  noise:  Gaussian, std = {NOISE_STD}, seed = {SEED}")
    print(f"  clean RMS = {rms(x_clean):.6f}")
    print(f"  noisy RMS = {rms(x_noisy):.6f}")
    print(f"  noise+hum RMS = {rms(err):.6f}")
    print(f"  input SNR (signal vs hum+noise) = {snr_db:.2f} dB")
    print(f"  wrote {noisy_path}")
    print(f"  wrote {clean_path}")


if __name__ == "__main__":
    main()
