#!/usr/bin/env python3
"""Stage 3: evaluate the C filter outputs on the SYNTHETIC test signal.

Inputs (all synthetic data, made by tools/generate_signal.py and
build/filter_app.exe):
  data/synthetic_clean.csv   clean 2 Hz sine (reference)
  data/synthetic_noisy.csv   sine + 50 Hz hum + white noise
  data/filtered_<name>.csv   C output for ma, fir, iir, notch

Outputs:
  plots/before_after.png     time plots before and after each filter
  plots/freq_response.png    magnitude response of each filter
  stdout                     SNR table and delays

Math
----
SNR in dB:
  SNR = 10 * log10( sum(clean[n]^2) / sum((y[n] - clean[n])^2) )
The sums run over the evaluation window 0.5 s <= t < 4.9 s (4400 samples).
The window drops the start transient (filters start from zero state) and
keeps a margin at the end of the record.

Delay alignment:
  A causal filter delays the signal. Delay does not change signal quality,
  so each output is first moved back in time by the filter's phase delay
  at 2 Hz before the SNR is computed.
  Phase delay at frequency f0:
      H(e^{jw0}) = |H| * exp(j*phi),  w0 = 2*pi*f0/fs
      tau = -phi / w0            (in samples),  tau_s = tau / fs
  For the FIR filter tau = 50 samples exactly (linear phase).
  The time shift is fractional (for example 9.5 samples for the moving
  average), so it is applied in the frequency domain:
      Y_aligned(f) = Y(f) * exp(+j*2*pi*f*tau_s)
  (advancing a signal multiplies its spectrum by exp(+j*2*pi*f*tau_s),
  because delaying it multiplies the spectrum by exp(-j*2*pi*f*tau_s)).
"""

import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")          # write PNG files, no window needed
import matplotlib.pyplot as plt
from scipy import signal

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
from gen_coeffs import design_filters, FS  # noqa: E402

DATA_DIR = os.path.join(ROOT, "data")
PLOT_DIR = os.path.join(ROOT, "plots")

# Evaluation window in seconds (see module docstring).
EVAL_START_S = 0.5
EVAL_END_S = 4.9
# Time range shown in the time plots (seconds) for a clear view of the sine.
PLOT_START_S = 0.5
PLOT_END_S = 2.5

FILTERS = [
    ("ma", "Moving average, M=20"),
    ("fir", "FIR low-pass, N=101, fc=10 Hz"),
    ("iir", "First-order IIR low-pass, fc=5 Hz"),
    ("notch", "50 Hz notch biquad, Q=5"),
]


def load_csv(name):
    """Read a two-column CSV (time_s,amplitude) and skip the header line."""
    path = os.path.join(DATA_DIR, name)
    data = np.loadtxt(path, delimiter=",", skiprows=1)
    return data[:, 0], data[:, 1]


def phase_delay_seconds(b, a, f_hz, fs):
    """Phase delay at f_hz from H(z) (see module docstring)."""
    w = 2.0 * np.pi * f_hz / fs
    z1 = np.exp(-1j * w)
    h = np.polyval(b[::-1], z1) / np.polyval(a[::-1], z1)
    return -np.angle(h) / w / fs


def advance(y, tau_s, fs):
    """Move y forward in time by tau_s seconds (fractional delay allowed)."""
    n = len(y)
    spectrum = np.fft.rfft(y)
    freqs = np.fft.rfftfreq(n, d=1.0 / fs)
    spectrum *= np.exp(1j * 2.0 * np.pi * freqs * tau_s)
    return np.fft.irfft(spectrum, n=n)


def snr_db(ref, test):
    """SNR in dB of test with respect to ref (see module docstring)."""
    p_ref = np.mean(ref ** 2)
    p_err = np.mean((test - ref) ** 2)
    return 10.0 * np.log10(p_ref / p_err)


def main():
    os.makedirs(PLOT_DIR, exist_ok=True)
    d = design_filters()
    fs = d["fs"]

    t, x_clean = load_csv("synthetic_clean.csv")
    _, x_noisy = load_csv("synthetic_noisy.csv")

    # Transfer functions (b, a) for each filter, from the same design
    # function that generates the C header.
    response = {
        "ma": (d["ma"], [1.0]),
        "fir": (d["fir"], [1.0]),
        "iir": (d["iir_b"], d["iir_a"]),
        "notch": (d["notch_b"], d["notch_a"]),
    }

    start = int(round(EVAL_START_S * fs))
    end = int(round(EVAL_END_S * fs))
    clean_win = x_clean[start:end]
    noisy_win = x_noisy[start:end]
    snr_before = snr_db(clean_win, noisy_win)

    results = []
    aligned = {}
    for key, label in FILTERS:
        _, y_raw = load_csv(f"filtered_{key}.csv")
        b, a = response[key]
        tau_s = phase_delay_seconds(b, a, 2.0, fs)
        y_al = advance(y_raw, tau_s, fs)
        aligned[key] = y_al
        snr_after = snr_db(clean_win, y_al[start:end])
        results.append({
            "key": key,
            "label": label,
            "delay_ms": tau_s * 1000.0,
            "snr_after": snr_after,
            "improvement": snr_after - snr_before,
        })

    # ---------------- Console table ----------------
    print("SYNTHETIC DATA evaluation (fs = 1000 Hz)")
    print(f"Evaluation window: {EVAL_START_S:.1f} s to {EVAL_END_S:.1f} s "
          f"({end - start} samples)")
    print(f"SNR before filtering (noisy vs clean): {snr_before:.2f} dB")
    print()
    print(f"{'filter':<34} {'delay(ms)':>10} {'SNR after(dB)':>14} {'improvement(dB)':>16}")
    for r in results:
        print(f"{r['label']:<34} {r['delay_ms']:>10.2f} {r['snr_after']:>14.2f} "
              f"{r['improvement']:>+16.2f}")
    print()
    print(f"wrote {os.path.join(PLOT_DIR, 'before_after.png')}")
    print(f"wrote {os.path.join(PLOT_DIR, 'freq_response.png')}")

    # ---------------- Plot 1: before / after ----------------
    fig, axes = plt.subplots(3, 2, figsize=(13, 10), constrained_layout=True)
    p0 = int(round(PLOT_START_S * fs))
    p1 = int(round(PLOT_END_S * fs))
    t_plot = t[p0:p1]

    ax = axes[0, 0]
    ax.plot(t_plot, x_clean[p0:p1], "k--", lw=1.2, label="clean 2 Hz reference")
    ax.plot(t_plot, x_noisy[p0:p1], color="gray", lw=0.8, label="noisy input")
    ax.set_title(f"Before filtering (SNR = {snr_before:.2f} dB)")
    ax.set_ylabel("amplitude")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    panels = [axes[0, 1], axes[1, 0], axes[1, 1], axes[2, 0]]
    for ax, r in zip(panels, results):
        y_al = aligned[r["key"]]
        ax.plot(t_plot, x_clean[p0:p1], "k--", lw=1.2, label="clean 2 Hz reference")
        ax.plot(t_plot, y_al[p0:p1], color="tab:blue", lw=1.2, label="filtered output")
        ax.set_title(f"{r['label']}\nSNR = {r['snr_after']:.2f} dB "
                     f"(improvement {r['improvement']:+.2f} dB)")
        ax.set_ylabel("amplitude")
        ax.legend(loc="upper right", fontsize=8)
        ax.grid(True, alpha=0.3)

    ax = axes[2, 1]
    keys = [r["key"] for r in results]
    vals = [r["snr_after"] for r in results]
    bars = ax.bar(keys, vals, color="tab:blue", alpha=0.8)
    ax.axhline(snr_before, color="gray", ls="--", lw=1.2,
               label=f"before filtering = {snr_before:.2f} dB")
    for bar, v in zip(bars, vals):
        ax.text(bar.get_x() + bar.get_width() / 2.0, v + 0.5, f"{v:.2f}",
                ha="center", va="bottom", fontsize=8)
    ax.set_ylim(0, max(vals) * 1.20)
    ax.set_ylabel("SNR after filtering (dB)")
    ax.set_title("SNR after filtering, aligned outputs")
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(True, axis="y", alpha=0.3)

    for ax in axes.flat:
        ax.set_xlabel("time (s)")
    fig.suptitle("SYNTHETIC data: before and after filtering "
                 f"(time plots show {PLOT_START_S:.1f} to {PLOT_END_S:.1f} s)")
    fig.savefig(os.path.join(PLOT_DIR, "before_after.png"), dpi=120)
    plt.close(fig)

    # ---------------- Plot 2: frequency responses ----------------
    plot_freq_response(d, response, os.path.join(PLOT_DIR, "freq_response.png"))


# Fixed colour per filter, so the measured markers match the curves.
COLORS = {"ma": "tab:blue", "fir": "tab:orange", "iir": "tab:green",
          "notch": "tab:red"}


def plot_freq_response(d, response, out_path):
    """Draw the designed magnitude curves. If data/measured_gain.csv exists
    (made by tools/stage3b.py, pure-sine test through the C program), overlay
    the measured gains as open-circle markers at the tested frequencies."""
    fs = d["fs"]
    measured = None
    meas_path = os.path.join(DATA_DIR, "measured_gain.csv")
    if os.path.exists(meas_path):
        measured = np.genfromtxt(meas_path, delimiter=",", names=True,
                                 dtype=None, encoding="ascii")

    fig, axes = plt.subplots(1, 2, figsize=(13, 5), constrained_layout=True)
    freqs = np.linspace(0.0, fs / 2.0, 8193)
    for key, label in FILTERS:
        b, a = response[key]
        _, h = signal.freqz(b, a, worN=freqs, fs=fs)
        mag_db = np.clip(20.0 * np.log10(np.maximum(np.abs(h), 1e-12)), -100.0, 10.0)
        for ax in axes:
            ax.plot(freqs, mag_db, lw=1.6, color=COLORS[key], label=key)
    if measured is not None:
        # The plot stops at -100 dB, so a marker deeper than that is drawn
        # at -100 dB with a different shape (down triangle) to show the clip.
        for key, label in FILTERS:
            rows = measured[measured["filter"] == key]
            for ax in axes:
                for i, row in enumerate(rows):
                    m_db = float(row["measured_db"])
                    clipped = m_db < -100.0
                    ax.plot(float(row["freq_hz"]), max(m_db, -100.0),
                            linestyle="none",
                            marker="v" if clipped else "o",
                            markersize=8 if clipped else 9,
                            markerfacecolor="none",
                            markeredgecolor=COLORS[key],
                            markeredgewidth=1.8,
                            label=f"{key} measured" if i == 0 else None)
        for ax in axes:
            ax.plot([], [], linestyle="none", marker="v", markersize=8,
                    markerfacecolor="none", markeredgecolor="k",
                    label="measured < -100 dB (drawn at -100)")
    axes[0].set_xlim(0.0, fs / 2.0)
    axes[1].set_xlim(0.0, 60.0)
    for ax in axes:
        ax.axvline(2.0, color="k", ls=":", lw=1.0)
        ax.axvline(50.0, color="k", ls=":", lw=1.0)
        ax.text(2.0, 6.0, " 2 Hz", fontsize=8)
        ax.text(50.0, 6.0, " 50 Hz", fontsize=8)
        ax.set_xlabel("frequency (Hz)")
        ax.set_ylabel("magnitude (dB)")
        ax.set_ylim(-100.0, 10.0)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="lower left", fontsize=7, ncol=2)
    axes[0].set_title("Frequency response, 0 to 500 Hz (Nyquist)")
    axes[1].set_title("Frequency response, zoom 0 to 60 Hz")
    note = ""
    if measured is not None:
        note = ("\nMarkers: gain measured with pure sines through the C program. "
                "Down triangle = measured value below -100 dB (drawn at -100 dB).")
    fig.suptitle("SYNTHETIC data: filter frequency responses "
                 "(values clipped at -100 dB for display)" + note)
    fig.savefig(out_path, dpi=120)
    plt.close(fig)


if __name__ == "__main__":
    main()
