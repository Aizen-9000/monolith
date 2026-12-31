"""Finite-spot Gaussian sensor with additive iid noise (SPEC Section 3.4).

Does not import sim.params. Every call to SpotSensor.read draws one fresh
independent noise sample N(0, sigma_sensor) from the seeded generator passed
to the constructor. The spot convolution of each axis-aligned rectangle is
exact, using normal CDF differences along each axis; the background is zero.
"""

import math

from .target import DEFAULT_RECTS

_INV_SQRT2 = 1.0 / math.sqrt(2.0)


def norm_cdf(z):
    """Standard normal CDF."""
    return 0.5 * (1.0 + math.erf(z * _INV_SQRT2))


def axis_fraction(a, b, center, sigma):
    """Integral of the 1D Gaussian spot over [a, b] centred at `center`."""
    return norm_cdf((b - center) / sigma) - norm_cdf((a - center) / sigma)


def spot_value(x, y, sigma_spot, rects=DEFAULT_RECTS):
    """Exact Gaussian-spot convolution of the piecewise-constant target."""
    total = 0.0
    for (x0, x1), (y0, y1), v in rects:
        fx = axis_fraction(x0, x1, x, sigma_spot)
        fy = axis_fraction(y0, y1, y, sigma_spot)
        total += v * fx * fy
    return total


class SpotSensor:
    """Normalised isotropic Gaussian spot plus iid N(0, sigma_sensor) noise."""

    def __init__(self, rng, sigma_spot=0.10, sigma_sensor=0.01, rects=DEFAULT_RECTS):
        self.rng = rng
        self.sigma_spot = float(sigma_spot)
        self.sigma_sensor = float(sigma_sensor)
        self.rects = rects

    def clean(self, x_s, y_s):
        """Clean convolved target value at true sensor position (x_s, y_s)."""
        return spot_value(x_s, y_s, self.sigma_spot, self.rects)

    def read(self, x_s, y_s):
        """Convolved target value plus fresh independent Gaussian noise."""
        return self.clean(x_s, y_s) + float(self.rng.normal(0.0, self.sigma_sensor))
