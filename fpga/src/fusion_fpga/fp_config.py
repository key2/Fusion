"""Floating-point format configuration for Fusion FPGA.

We use IEEE single-precision floating-point format to match the C reference
implementation's float32 precision exactly.

Format: we=8, wf=23 (35-bit FloPoCo internal)
- 8-bit exponent: full IEEE 754 single-precision range
- 23-bit fraction: ~24 bits of mantissa precision (~7.2 decimal digits)
- Total FloPoCo width: 2 + 1 + 8 + 23 = 34 bits

For reduced precision (saves DSPs), switch to we=6, wf=13.
"""

from amaranth_fp.format import FPFormat

# Reduced precision format (saves DSPs)
FP_REDUCED = FPFormat.custom(we=6, wf=13)

# Full single precision (exact C algorithm equivalence)
FP_SINGLE = FPFormat.single()

# Active format — change this to switch precision
FP_FMT = FP_SINGLE

# Sensor input parameters
SENSOR_BITS = 20        # ADC resolution (default; configurable per-instance
                        # via the ``sensor_bits`` parameter on SensorInterface,
                        # FusionCore, and FusionTop).  Common values: 12, 16,
                        # 20, 22, 24.
SAMPLE_RATE = 20_000    # Hz
FPGA_CLOCK = 100_000_000  # Hz
CYCLES_PER_SAMPLE = FPGA_CLOCK // SAMPLE_RATE  # 5000

# Pre-computed constants (as Python floats, will be encoded to FP at elaboration time)
import math

HALF_DEG_TO_RAD = math.pi / 360.0          # 0.008726646...
DELTA_TIME = 1.0 / SAMPLE_RATE             # 5e-5
GYRO_SCALE = HALF_DEG_TO_RAD * DELTA_TIME  # Combined constant: 4.363e-7
BIAS_FILTER_COEFF = 2 * math.pi * 0.02 / SAMPLE_RATE  # 6.283e-6
BIAS_TIMEOUT = 5 * SAMPLE_RATE             # 100000 samples
BIAS_THRESHOLD = 3.0                        # degrees/second

# Default AHRS settings
DEFAULT_CONVENTION = 0  # NWU
DEFAULT_GAIN = 0.5
DEFAULT_GYRO_RANGE = 0.0  # 0 = unlimited
DEFAULT_ACCEL_REJECTION = 10.0  # degrees
DEFAULT_MAG_REJECTION = 10.0    # degrees
DEFAULT_RECOVERY_TRIGGER_PERIOD = 5 * SAMPLE_RATE  # samples

# Initialisation gain ramp (matches FusionAhrs.c)
INITIAL_GAIN = 10.0
INITIALISATION_PERIOD = 3.0  # seconds
# Per-sample gain step: (INITIAL_GAIN - DEFAULT_GAIN) / INITIALISATION_PERIOD / SAMPLE_RATE
# But note: the C code computes rampedGainStep = (INITIAL_GAIN - gain) / INITIALISATION_PERIOD
# and then applies: rampedGain -= rampedGainStep * deltaTime
# So per-sample decrement = rampedGainStep * deltaTime
#                         = (INITIAL_GAIN - gain) / INITIALISATION_PERIOD * (1/SAMPLE_RATE)
GAIN_RAMP_STEP_PER_SAMPLE = (INITIAL_GAIN - DEFAULT_GAIN) / INITIALISATION_PERIOD * DELTA_TIME
