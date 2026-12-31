"""Synthetic 2D target (SPEC Section 3.4).

Estimator-agnostic module: it does not import sim.params. The target is a
dimensionless piecewise-constant reflectance-like field on the true sensor
plane:
- value 0 outside the regions;
- value 1.0 in [10.3, 13.7] x [10.4, 17.8] mm;
- value 0.5 in [15.1, 17.6] x [11.2, 16.9] mm.
"""

DEFAULT_RECTS = (
    ((10.3, 13.7), (10.4, 17.8), 1.0),
    ((15.1, 17.6), (11.2, 16.9), 0.5),
)


def target_value(x, y, rects=DEFAULT_RECTS):
    """Sharp target value at point (x, y) in mm (point sample, no spot)."""
    value = 0.0
    for (x0, x1), (y0, y1), v in rects:
        if x0 <= x <= x1 and y0 <= y <= y1:
            value += v
    return value
