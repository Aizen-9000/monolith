"""Truth-side helpers: seeded streams and split observation/truth records.

Truth-side module: it imports sim.params, sim.model, and sim.sensor. It builds
the estimator-visible observation record and, separately, the scoring truth
record (SPEC Sections 1.3, 1.4, 5.1).

Seed policy: every stream is NumPy Generator(PCG64) seeded from the base seed
and a fixed ASCII label, hashed with SHA-256. No Python hash randomisation,
wall-clock time, or dictionary order is used. Labels are independent for X
residual, Y residual, sensor noise, and each test scenario.
"""

import hashlib
from dataclasses import dataclass
from fractions import Fraction

import numpy as np

from . import model
from . import params as _params
from .sensor import SpotSensor

RNG_STREAM_LABELS = (
    "residual_x",
    "residual_y",
    "sensor_noise",
    "caliper_noise",
    "caliper_quantization",
    "indicator_noise",
    "indicator_quantization",
    "block_squareness",
    "temperature_log",
    "scenario_baseline",
)


def stream_seed(base_seed, label):
    """Deterministic 63-bit seed from base seed and fixed ASCII stream label."""
    text = f"{int(base_seed)}:{label}".encode("ascii")
    digest = hashlib.sha256(text).digest()
    return int.from_bytes(digest[:8], "big") & ((1 << 63) - 1)


def stream_rng(base_seed, label):
    """Fresh independent NumPy Generator(PCG64) for one labeled stream."""
    return np.random.Generator(np.random.PCG64(stream_seed(base_seed, label)))


def sample_point(n_x, n_y, q_x, q_y, v_x, T, sensor, rng_x, rng_y,
                 p=_params.DEFAULTS, tables=None):
    """Evaluate one observation at commanded counts and play states.

    Returns (observation, truth). The observation holds only estimator-visible
    data: commanded counts, commanded coordinates, signed speed, raw reading.
    The truth record holds true carriage and sensor positions, clean target
    value, no-noise reading, residual draws, and noise draw.
    """
    tx = tables[0] if tables else model.periodic_table("x", p)
    ty = tables[1] if tables else model.periodic_table("y", p)
    kx = model.scale_k("x", T, p)
    ky = model.scale_k("y", T, p)
    x_cmd = float(Fraction(n_x) * p.s)
    y_cmd = float(Fraction(n_y) * p.s)
    r_x = float(rng_x.normal(0.0, float(p.sigma_r)))
    r_y = float(rng_y.normal(0.0, float(p.sigma_r)))
    xc, yc = model.carriage_position(q_x, q_y, p, v_x=v_x, r_x=r_x, r_y=r_y)
    xs, ys = model.sensor_position(xc, yc, p)
    clean = sensor.clean(xs, ys)
    reading = clean + float(sensor.rng.normal(0.0, sensor.sigma_sensor))
    observation = {
        "n_x": n_x, "n_y": n_y,
        "x_cmd": x_cmd, "y_cmd": y_cmd,
        "v_x": v_x,
        "reading": reading,
        "temperature": float(T),
    }
    truth = {
        "x_true_carriage": xc, "y_true_carriage": yc,
        "x_true_sensor": xs, "y_true_sensor": ys,
        "clean_value": clean, "no_noise_reading": clean,
        "r_x": r_x, "r_y": r_y,
        "noise": reading - clean,
        "k_x": kx, "k_y": ky,
    }
    return observation, truth


def make_sensor(base_seed, p=_params.DEFAULTS):
    """SpotSensor whose noise stream is the labeled 'sensor_noise' stream."""
    return SpotSensor(stream_rng(base_seed, "sensor_noise"),
                      float(p.sigma_spot), float(p.sigma_sensor))


@dataclass(frozen=True)
class ScanScore:
    """Truth-side scoring object for one completed scan run.

    It is held only in the truth registry and is never passed to an estimator.
    The estimator-visible result carries only the opaque `result_id`.
    """

    result_id: str
    base_seed: int
    truth_records: tuple


_SCAN_RUNS = {}
_NEXT_RUN = 0


def record_scan(base_seed, truth_records):
    """Store a separate run record and return its opaque result id."""
    global _NEXT_RUN
    _NEXT_RUN += 1
    result_id = f"scan-{_NEXT_RUN}"
    _SCAN_RUNS[result_id] = ScanScore(
        result_id=result_id,
        base_seed=int(base_seed),
        truth_records=tuple(truth_records),
    )
    return result_id


def score_scan(result_id):
    """Return the truth-side ScanScore object for `result_id`."""
    try:
        return _SCAN_RUNS[result_id]
    except KeyError:
        raise KeyError(f"unknown scan result id {result_id!r}") from None
