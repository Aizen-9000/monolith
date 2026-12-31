"""Default simulated parameters for p12-gantry-sim (SPEC Section 3.1).

Every value in this module is ASSUMED. None is measured.

Observation/truth firewall (SPEC Section 1.4):
this module holds TRUE parameters. No estimator-facing module may import it.
The estimator-facing simulator module is sim.scan (it produces observation
records). Allowed importers are the truth-side modules sim.model and
sim.truth. The test tests/sim/test_sim.py::test_params_importers checks the
importer list and fails if another module imports params.
"""

from dataclasses import dataclass, replace
from fractions import Fraction


@dataclass(frozen=True)
class SimParams:
    """Frozen set of true parameters, SPEC Section 3.1. All values ASSUMED."""

    s: Fraction = Fraction(25, 10000)            # ASSUMED 0.0025 mm nominal microstep
    n_rev: int = 3200                            # ASSUMED microsteps per revolution
    n_elec: int = 64                             # ASSUMED microsteps per electrical cycle
    k_x0: Fraction = Fraction(400, 1000000)      # ASSUMED +400e-6 X scale at T0
    k_y0: Fraction = Fraction(-250, 1000000)     # ASSUMED -250e-6 Y scale at T0
    alpha: Fraction = Fraction(14, 1000000)      # ASSUMED +14e-6 /K thermal coefficient
    T0: Fraction = Fraction(20)                  # ASSUMED 20.0 C reference temperature
    T_base: Fraction = Fraction(20)              # ASSUMED 20.0 C baseline scan temperature
    T_hot: Fraction = Fraction(25)               # ASSUMED 25.0 C thermal-test temperature
    epsilon: Fraction = Fraction(1, 1000)        # ASSUMED +1.0 mrad skew
    b_x: Fraction = Fraction(80, 1000)           # ASSUMED 0.080 mm X lost motion
    b_y: Fraction = Fraction(60, 1000)           # ASSUMED 0.060 mm Y lost motion
    delta_t: Fraction = Fraction(15, 10000)      # ASSUMED +1.5 ms X sampling delay
    d_x: Fraction = Fraction(30, 100)            # ASSUMED +0.30 mm sensor offset X
    d_y: Fraction = Fraction(20, 100)            # ASSUMED +0.20 mm sensor offset Y
    sigma_r: Fraction = Fraction(1, 1000)        # ASSUMED 1.0 um residual SD per axis
    sigma_spot: Fraction = Fraction(1, 10)       # ASSUMED 0.10 mm spot SD
    sigma_sensor: Fraction = Fraction(1, 100)    # ASSUMED 0.01 sensor noise SD
    n_xmax: int = 56000                          # ASSUMED 140 mm calibration travel limit
    n_ymax: int = 56000                          # ASSUMED 140 mm calibration travel limit
    seed: int = 1234                             # ASSUMED base PCG64 seed
    # ASSUMED periodic table definition, SPEC Section 3.1:
    # p_x[n] = ax1 sin(2 pi n / n_rev + px1) + ax2 sin(2 pi n / n_elec + px2)
    p_x_lead_amp: Fraction = Fraction(12, 1000)    # ASSUMED 0.012 mm
    p_x_lead_phase: Fraction = Fraction(3, 10)     # ASSUMED 0.3 rad
    p_x_elec_amp: Fraction = Fraction(8, 1000)     # ASSUMED 0.008 mm
    p_x_elec_phase: Fraction = Fraction(11, 10)    # ASSUMED 1.1 rad
    p_y_lead_amp: Fraction = Fraction(10, 1000)    # ASSUMED 0.010 mm
    p_y_lead_phase: Fraction = Fraction(17, 10)    # ASSUMED 1.7 rad
    p_y_elec_amp: Fraction = Fraction(7, 1000)     # ASSUMED 0.007 mm
    p_y_elec_phase: Fraction = Fraction(-4, 10)    # ASSUMED -0.4 rad


# ASSUMED baseline defaults, frozen in one structure.
DEFAULTS = SimParams()

# ASSUMED alternative with zero periodic tables, for tests that isolate scale,
# thermal, backlash, skew, and timing terms by hand.
ZERO_TABLES = replace(
    DEFAULTS,
    p_x_lead_amp=Fraction(0),
    p_x_lead_phase=Fraction(0),
    p_x_elec_amp=Fraction(0),
    p_x_elec_phase=Fraction(0),
    p_y_lead_amp=Fraction(0),
    p_y_lead_phase=Fraction(0),
    p_y_elec_amp=Fraction(0),
    p_y_elec_phase=Fraction(0),
)
