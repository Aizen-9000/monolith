#!/usr/bin/env python3
"""Stage 3b: (a) pure-sine gain check through the C program, and
(b) SNR improvement over 20 different noise seeds.

ALL DATA IS SYNTHETIC. Nothing here is a real recording.

(a) Pure-sine gain check
  For f = 2, 10, 50 Hz: make a 2 s sine x[n] = 1.0 * sin(2*pi*f*t[n]) at
  fs = 1000 Hz, write it to a temporary CSV, and run build/filter_app.exe
  for each filter. Skip the first 1.0 s (the start transient; the longest
  transient is the FIR delay of 0.05 s and the IIR time constant of about
  0.032 s). Fit the steady-state part, t >= 1.0 s, by least squares:
      y[n] ~ A*cos(w*n/fs) + B*sin(w*n/fs) + C,  w = 2*pi*f
  The fitted sine amplitude is sqrt(A^2 + B^2). With input amplitude 1.0:
      measured gain (dB) = 20 * log10(amplitude)
  Designed gain (dB) = 20 * log10(|H(e^{j w})|) from gen_coeffs.gain_db.
  Writes data/measured_gain.csv and redraws plots/freq_response.png with
  the measured gains as markers.

  Note: the CSV files keep 8 decimals, so a sample smaller than 1e-8 is
  written as 0. A filter output that is almost 0 (moving average and notch
  at 50 Hz) rounds to all zeros. For such a case the table prints the
  measured gain as "< -160.00" dB (1e-8 = -160 dB is the CSV resolution
  floor), and data/measured_gain.csv stores -160.0 for it. This is a limit
  of the measurement, not of the filter math.

(b) SNR over 20 noise seeds
  Seeds 1 to 20. For each seed:
      noisy = clean + hum + N(0, 0.2)     (same clean and hum as Stage 1)
  Run all four filters, align each output by its phase delay at 2 Hz
  (same method as Stage 3), and compute on 0.5 s <= t < 4.9 s:
      SNR = 10 * log10( mean(clean^2) / mean((y - clean)^2) )
      improvement = SNR(after) - SNR(before, same seed)
  Report mean and standard deviation (sample std, ddof = 1) of the
  improvement for each filter.
"""

import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)

import evaluate  # noqa: E402
from gen_coeffs import design_filters, gain_db, FS  # noqa: E402

EXE = os.path.join(ROOT, "build", "filter_app.exe")
DATA_DIR = os.path.join(ROOT, "data")
PLOT_DIR = os.path.join(ROOT, "plots")

FILTER_KEYS = ["ma", "fir", "iir", "notch"]
FILTER_LABELS = {
    "ma": "Moving average, M=20",
    "fir": "FIR low-pass, N=101, fc=10 Hz",
    "iir": "First-order IIR low-pass, fc=5 Hz",
    "notch": "50 Hz notch biquad, Q=5",
}

SINE_FREQS_HZ = [2.0, 10.0, 50.0]
SINE_DURATION_S = 2.0
SINE_A = 1.0
SINE_SKIP_S = 1.0

SWEEP_SEEDS = list(range(1, 21))
DURATION_S = 5.0
F_SIGNAL = 2.0
F_HUM = 50.0
A_HUM = 0.5
NOISE_STD = 0.2
EVAL_START_S = 0.5
EVAL_END_S = 4.9


def save_csv(path, t, x):
    """Two columns time_s,amplitude with 8 decimals (same as Stage 1)."""
    np.savetxt(path, np.column_stack((t, x)), delimiter=",",
               header="time_s,amplitude", comments="", fmt="%.8f")


def load_csv_path(path):
    data = np.loadtxt(path, delimiter=",", skiprows=1)
    return data[:, 0], data[:, 1]


def run_filter(in_path, out_path, key):
    """Run the C program for one filter."""
    subprocess.run([EXE, in_path, out_path, key], check=True,
                   stdout=subprocess.DEVNULL)


def fit_amplitude(t, y, f_hz):
    """Least-squares fit y ~ A*cos + B*sin + C; return sqrt(A^2 + B^2)."""
    w = 2.0 * np.pi * f_hz
    m = np.column_stack((np.cos(w * t), np.sin(w * t), np.ones_like(t)))
    coef, *_ = np.linalg.lstsq(m, y, rcond=None)
    return float(np.hypot(coef[0], coef[1]))


def part_a(d):
    print("PART (a): pure-sine gain check (SYNTHETIC data, fs = 1000 Hz)")
    print(f"Input: {SINE_A:.1f} * sin(2*pi*f*t), {SINE_DURATION_S:.0f} s. "
          f"Fit uses t >= {SINE_SKIP_S:.1f} s (transient skipped).")
    print()
    floor_amp = 1e-7   # below this the 8-decimal CSV rounds the output to ~0
    floor_db = 20.0 * np.log10(1e-8)
    print(f"{'filter':<34} {'f(Hz)':>6} {'amp out':>12} {'designed(dB)':>13} "
          f"{'measured(dB)':>13} {'diff(dB)':>9}")

    rows = []          # (key, f_hz, designed_db, measured_db) for the plot
    n = int(SINE_DURATION_S * FS)
    t = np.arange(n) / FS
    with tempfile.TemporaryDirectory() as tmp:
        for f_hz in SINE_FREQS_HZ:
            x = SINE_A * np.sin(2.0 * np.pi * f_hz * t)
            in_path = os.path.join(tmp, f"sine_{f_hz:g}hz.csv")
            save_csv(in_path, t, x)
            for key in FILTER_KEYS:
                out_path = os.path.join(tmp, f"sine_{f_hz:g}hz_{key}.csv")
                run_filter(in_path, out_path, key)
                _, y = load_csv_path(out_path)
                keep = t >= SINE_SKIP_S - 1e-12
                amp = fit_amplitude(t[keep], y[keep], f_hz)
                b, a = evaluate_response(d)[key]
                designed_db = gain_db(b, a, f_hz)
                below_floor = amp < floor_amp
                if below_floor:
                    measured_db = floor_db
                    meas_txt = f"< {floor_db:+9.2f}" + "  "
                    diff_txt = f"{'n/a':>9}"
                else:
                    measured_db = 20.0 * np.log10(amp)
                    meas_txt = f"{measured_db:>+13.2f}"
                    diff_txt = f"{measured_db - designed_db:>+9.2f}"
                rows.append((key, f_hz, designed_db, measured_db))
                print(f"{FILTER_LABELS[key]:<34} {f_hz:>6.0f} {amp:>12.6f} "
                      f"{designed_db:>+13.2f} {meas_txt:>13} {diff_txt}")
            if f_hz != SINE_FREQS_HZ[-1]:
                print()

    meas_path = os.path.join(DATA_DIR, "measured_gain.csv")
    header = "filter,freq_hz,designed_db,measured_db"
    with open(meas_path, "w", encoding="ascii", newline="\n") as fh:
        fh.write(header + "\n")
        for key, f_hz, designed_db, measured_db in rows:
            fh.write(f"{key},{f_hz:.1f},{designed_db:.6f},{measured_db:.6f}\n")
    print()
    print(f"wrote {meas_path}  (-160.0 = output below CSV resolution, 1e-8)")

    out_png = os.path.join(PLOT_DIR, "freq_response.png")
    evaluate.plot_freq_response(d, evaluate_response(d), out_png)
    print(f"wrote {out_png} (with measured-gain markers)")


def evaluate_response(d):
    """Transfer functions (b, a) per filter, same as tools/evaluate.py."""
    return {
        "ma": (d["ma"], [1.0]),
        "fir": (d["fir"], [1.0]),
        "iir": (d["iir_b"], d["iir_a"]),
        "notch": (d["notch_b"], d["notch_a"]),
    }


def part_b(d):
    response = evaluate_response(d)
    fs = d["fs"]
    n = int(DURATION_S * FS)
    t = np.arange(n) / FS
    x_clean = 1.0 * np.sin(2.0 * np.pi * F_SIGNAL * t)
    hum = A_HUM * np.sin(2.0 * np.pi * F_HUM * t)

    start = int(round(EVAL_START_S * fs))
    end = int(round(EVAL_END_S * fs))
    clean_win = x_clean[start:end]

    taus = {key: evaluate.phase_delay_seconds(*response[key], F_SIGNAL, fs)
            for key in FILTER_KEYS}

    imp = {key: [] for key in FILTER_KEYS}
    snr_before_list = []
    with tempfile.TemporaryDirectory() as tmp:
        for seed in SWEEP_SEEDS:
            rng = np.random.default_rng(seed)
            noise = rng.normal(loc=0.0, scale=NOISE_STD, size=n)
            x_noisy = x_clean + hum + noise
            in_path = os.path.join(tmp, "noisy.csv")
            save_csv(in_path, t, x_noisy)

            # Stage 3 reads the gen_coeffs clean reference from data/. Here the
            # clean signal is the same formula; compute SNR before per seed.
            p_ref = np.mean(clean_win ** 2)
            p_err_before = np.mean((x_noisy[start:end] - clean_win) ** 2)
            snr_before = 10.0 * np.log10(p_ref / p_err_before)
            snr_before_list.append(snr_before)

            for key in FILTER_KEYS:
                out_path = os.path.join(tmp, f"out_{key}.csv")
                run_filter(in_path, out_path, key)
                _, y = load_csv_path(out_path)
                y_al = evaluate.advance(y, taus[key], fs)
                snr_after = evaluate.snr_db(clean_win, y_al[start:end])
                imp[key].append(snr_after - snr_before)

    print()
    print("PART (b): SNR improvement over 20 noise seeds "
          f"(SYNTHETIC data, seeds {SWEEP_SEEDS[0]} to {SWEEP_SEEDS[-1]})")
    print(f"Clean and hum are the same as Stage 1; noise std = {NOISE_STD}, "
          "one new noise draw per seed.")
    print(f"SNR window: {EVAL_START_S:.1f} s to {EVAL_END_S:.1f} s. "
          "Outputs aligned by phase delay at 2 Hz (as in Stage 3).")
    print()
    sb = np.array(snr_before_list)
    print(f"SNR before filtering over the 20 seeds: "
          f"mean = {sb.mean():.2f} dB, std = {sb.std(ddof=1):.2f} dB, "
          f"min = {sb.min():.2f} dB, max = {sb.max():.2f} dB")
    print()
    print(f"{'filter':<34} {'mean(dB)':>10} {'std(dB)':>9} {'min(dB)':>9} "
          f"{'max(dB)':>9}")
    for key in FILTER_KEYS:
        v = np.array(imp[key])
        print(f"{FILTER_LABELS[key]:<34} {v.mean():>+10.2f} {v.std(ddof=1):>9.2f} "
              f"{v.min():>+9.2f} {v.max():>+9.2f}")
    print()
    print("mean +/- std (sample std, ddof = 1):")
    for key in FILTER_KEYS:
        v = np.array(imp[key])
        print(f"  {FILTER_LABELS[key]:<34} {v.mean():+.2f} +/- {v.std(ddof=1):.2f} dB")


def main():
    if not os.path.exists(EXE):
        raise SystemExit(f"missing {EXE}; run tools\\build.bat first")
    d = design_filters()
    part_a(d)
    part_b(d)


if __name__ == "__main__":
    main()
