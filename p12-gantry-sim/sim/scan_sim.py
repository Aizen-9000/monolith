"""Truth-side simulation support for the position-triggered scan.

This module imports sim.params, sim.model, and sim.truth.  It builds the
simulated guides and truth generators, samples readings plus separate truth
records, and stores the truth-side run record under an opaque result id.

Client scan code calls this helper so client modules never expose or import
sim.params, sim.truth, or sim.model.
"""

from dataclasses import dataclass
from fractions import Fraction

from . import model
from . import params as _params
from . import truth


@dataclass
class ScanSim:
    """Simulation state for one scan run (truth side)."""

    seed: int
    temperature: Fraction
    s: Fraction
    d_x_mm: float
    d_y_mm: float
    guide_x: list
    guide_y: list
    half_b: dict
    _p: object
    _tx: object
    _ty: object
    _sensor: object
    _rng_x: object
    _rng_y: object

    def sample(self, n_x, n_y, q_x, q_y, v_x):
        """Return (observation, truth) for one commanded trigger point."""
        return truth.sample_point(
            n_x, n_y, q_x, q_y, v_x, self.temperature,
            self._sensor, self._rng_x, self._rng_y, self._p,
            tables=(self._tx, self._ty),
        )

    def record(self, truth_records):
        """Store the separate truth run record; return opaque result_id."""
        return truth.record_scan(self.seed, tuple(truth_records))


def prepare_scan(spec, line_end_count, y_last_count):
    """Build guides, sensors, residual streams and metadata constants."""
    p = _params.DEFAULTS
    temperature = spec.temperature
    s = spec.s_mm
    tx = model.periodic_table("x", p)
    ty = model.periodic_table("y", p)
    guide_x = [model.guide(n, "x", p, temperature, tx)
               for n in range(line_end_count + 1)]
    guide_y = [model.guide(n, "y", p, temperature, ty)
               for n in range(y_last_count + 1)]
    return ScanSim(
        seed=spec.seed,
        temperature=temperature,
        s=s,
        d_x_mm=float(p.d_x),
        d_y_mm=float(p.d_y),
        guide_x=guide_x,
        guide_y=guide_y,
        half_b={"x": float(p.b_x) / 2.0, "y": float(p.b_y) / 2.0},
        _p=p,
        _tx=tx,
        _ty=ty,
        _sensor=truth.make_sensor(spec.seed, p),
        _rng_x=truth.stream_rng(spec.seed, "residual_x"),
        _rng_y=truth.stream_rng(spec.seed, "residual_y"),
    )
