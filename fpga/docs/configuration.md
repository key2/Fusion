# Configuration Guide

This document covers all configuration options for the Fusion FPGA AHRS implementation.

## Table of Contents

- [Floating-Point Format](#floating-point-format)
- [Sensor Bit Width](#sensor-bit-width)
- [Sample Rate and Delta Time](#sample-rate-and-delta-time)
- [Multi-Rate Magnetometer](#multi-rate-magnetometer)
- [AHRS Settings](#ahrs-settings)
- [Calibration Matrices](#calibration-matrices)
- [Algorithm Constants](#algorithm-constants)

---

## Floating-Point Format

The FP format controls precision and resource usage. Two pre-defined formats are available:

### FP32 — Full Single Precision (Default)

```python
from fusion_fpga import FP_SINGLE, FusionTop

top = FusionTop(fmt=FP_SINGLE)  # or just FusionTop()
```

| Property | Value |
|---|---|
| Exponent bits (`we`) | 8 |
| Fraction bits (`wf`) | 23 |
| FloPoCo total width | 34 bits |
| Mantissa precision | ~24 bits (~7.2 decimal digits) |
| Dynamic range | ±3.4 × 10³⁸ |
| DSP48 per multiplier | 2 |

**Use when:** Bit-exact equivalence with the C reference is required, or for certification purposes.

### FP_REDUCED — Reduced Precision

```python
from fusion_fpga import FP_REDUCED, FusionTop

top = FusionTop(fmt=FP_REDUCED)
```

| Property | Value |
|---|---|
| Exponent bits (`we`) | 6 |
| Fraction bits (`wf`) | 13 |
| FloPoCo total width | 22 bits |
| Mantissa precision | ~14 bits (~4.2 decimal digits) |
| Dynamic range | ±2.1 × 10⁹ |
| DSP48 per multiplier | 1 |

**Use when:** DSP resources are limited (e.g., iCE40 UP5K) and ~14-bit precision is sufficient.

### Custom Format

You can define any FP format:

```python
from amaranth_fp.format import FPFormat

# Custom: 5-bit exponent, 10-bit fraction (IEEE half-precision equivalent)
fmt = FPFormat.custom(we=5, wf=10)
top = FusionTop(fmt=fmt)
```

### Changing the Global Default

The module-level default is set in [`fp_config.py`](../src/fusion_fpga/fp_config.py):

```python
# In fp_config.py:
FP_FMT = FP_SINGLE    # Change to FP_REDUCED for global switch
```

All modules that don't receive an explicit `fmt` parameter will use `FP_FMT`.

---

## Sensor Bit Width

The `sensor_bits` parameter controls the width of all 9 sensor input ports (gyro x/y/z, accel x/y/z, mag x/y/z). Each port is a signed integer of the specified width.

### Setting Sensor Bit Width

```python
from fusion_fpga import FusionTop

# At the top level:
top = FusionTop(sensor_bits=16)

# Or at the core level:
from fusion_fpga import FusionCore
core = FusionCore(sensor_bits=16)

# Or at the sensor interface level:
from fusion_fpga import SensorInterface
si = SensorInterface(sensor_bits=16)
```

### Common Values

| Bit Width | Signed Range | Typical Sensors |
|---|---|---|
| 12 | ±2048 | Low-cost MEMS (older MPU-6050 modes) |
| 16 | ±32768 | Most modern IMUs (BMI160, ICM-20948, LSM6DSO) |
| 20 | ±524288 | Default; good for scaled sensor data |
| 22 | ±2097152 | High-resolution industrial sensors |
| 24 | ±8388608 | Precision ADCs |

### How It Works

The `SensorInterface` module uses a single time-multiplexed `Fix2FP` converter to convert each signed integer channel to the internal FloPoCo FP format. The conversion takes 9 × (3 + 1) = 36 cycles — well within the cycle budget.

The `sensor_bits` parameter is passed through the hierarchy:

```
FusionTop(sensor_bits=N)
  → FusionCore(sensor_bits=N)
    → SensorInterface(sensor_bits=N)
      → Fix2FP(int_width=N, frac_width=0, signed=True)
```

### Default Value

The default is defined in [`fp_config.py`](../src/fusion_fpga/fp_config.py):

```python
SENSOR_BITS = 20  # Default ADC resolution
```

---

## Sample Rate and Delta Time

The AHRS algorithm needs to know the time between samples (`delta_time`) for quaternion integration. This also affects the gain ramp during initialisation.

### Setting Delta Time

```python
from fusion_fpga import FusionCore

# For 1 kHz sample rate
core = FusionCore(delta_time=1/1000)

# For 4 kHz sample rate
core = FusionCore(delta_time=1/4000)

# For 100 Hz (e.g., matching a CSV file)
core = FusionCore(delta_time=0.01)
```

### What Gets Recomputed

When you set `delta_time`, the `Sequencer` automatically recomputes:

1. **`DELTA_TIME` constant** — used in quaternion integration (`v = adjustedHalfGyro × deltaTime`)
2. **`GAIN_STEP` constant** — per-sample gain ramp decrement:
   ```
   GAIN_STEP = (INITIAL_GAIN - DEFAULT_GAIN) / INITIALISATION_PERIOD × delta_time
   ```

### Default Values

| Parameter | Default | Source |
|---|---|---|
| `SAMPLE_RATE` | 20,000 Hz | `fp_config.py` |
| `DELTA_TIME` | 5 × 10⁻⁵ s | `1 / SAMPLE_RATE` |
| `FPGA_CLOCK` | 100 MHz | `fp_config.py` |
| `CYCLES_PER_SAMPLE` | 5000 | `FPGA_CLOCK / SAMPLE_RATE` |

### Important Note

The `delta_time` parameter is set at **elaboration time** (when the hardware is generated). It cannot be changed at runtime. If you need runtime-configurable sample rates, you would need to extend the `ConfigBus` to write the `DELTA_TIME` constant register.

---

## Multi-Rate Magnetometer

### The Problem

Many IMU sensors run the gyroscope and accelerometer at a high rate (1–20 kHz) but the magnetometer at a much lower rate (8–100 Hz). The AHRS needs to handle samples where magnetometer data is not available.

### The Solution

The `mag_valid` signal on `FusionCore` and `FusionTop` controls whether magnetometer data is used for each sample:

```python
# In your top-level design:
m.d.comb += [
    top.sample_valid.eq(gyro_accel_ready),  # High-rate strobe
    top.mag_valid.eq(mag_ready),            # Low-rate strobe
]
```

### How It Works

1. When `sample_valid` is asserted, the `FusionCore` latches the `mag_valid` signal.
2. After sensor conversion completes:
   - If `mag_valid` was **high**: proceed normally (9-axis fusion).
   - If `mag_valid` was **low**: zero out magnetometer registers (R10, R11, R12) before starting the sequencer. This causes the mag cross-product to produce zero, effectively disabling mag feedback for that sample.
3. The FSM goes through an extra `LOAD_MAG` state to write zeros (3 cycles).

### Timing Impact

The `LOAD_MAG` state adds 3 cycles when `mag_valid` is low. This is negligible compared to the ~1400-cycle computation.

---

## AHRS Settings

### Gain

The complementary filter gain controls how much the accelerometer and magnetometer feedback corrects the gyroscope integration:

| Value | Effect |
|---|---|
| 0.0 | Pure gyroscope integration (no correction) |
| 0.5 | Default — balanced correction |
| 1.0 | Strong correction (faster convergence, more noise) |
| 10.0 | Initial gain during startup (ramps down to 0.5) |

The gain is stored as a constant in the sequencer's constant table and is applied during Phase 7 (Gyro Scale + Combine).

### Gain Ramp (Initialisation)

On startup, the gain starts at `INITIAL_GAIN` (10.0) and ramps down to `DEFAULT_GAIN` (0.5) over `INITIALISATION_PERIOD` (3 seconds). This allows the filter to converge quickly from an unknown initial orientation.

The ramp is implemented in the sequencer's `GAIN_RAMP` state, which executes before each microcode run during the initialisation period:

1. Subtract `GAIN_STEP` from `ramped_gain` using the FP adder
2. Compare result against `settings_gain` using the FP comparator
3. If `ramped_gain < settings_gain`, clamp and stop initialising
4. Otherwise, use the new `ramped_gain` for this sample

### Runtime Configuration via ConfigBus

The `ConfigBus` allows a host processor to modify AHRS settings at runtime:

```python
# Write gain = 0.3 (as FP32 bit pattern)
m.d.comb += [
    top.cfg_addr.eq(0x00),
    top.cfg_wr_data.eq(0x3E99999A),  # IEEE 754 encoding of 0.3
    top.cfg_wr_en.eq(1),
]
```

See the [Configuration Bus section in the README](../README.md#configuration-bus) for the full register map.

---

## Calibration Matrices

The `ConfigBus` provides registers for sensor calibration. Each sensor type has three calibration components:

### Gyroscope Calibration (Addresses 0x10–0x1E)

| Component | Registers | Size | Description |
|---|---|---|---|
| Misalignment | `0x10`–`0x18` | 3×3 matrix | Cross-axis alignment correction |
| Sensitivity | `0x19`–`0x1B` | 3-vector | Per-axis scale factors |
| Offset | `0x1C`–`0x1E` | 3-vector | Bias correction |

### Accelerometer Calibration (Addresses 0x20–0x2E)

| Component | Registers | Size | Description |
|---|---|---|---|
| Misalignment | `0x20`–`0x28` | 3×3 matrix | Cross-axis alignment correction |
| Sensitivity | `0x29`–`0x2B` | 3-vector | Per-axis scale factors |
| Offset | `0x2C`–`0x2E` | 3-vector | Bias correction |

### Magnetometer Calibration (Addresses 0x30–0x3B)

| Component | Registers | Size | Description |
|---|---|---|---|
| Soft-iron | `0x30`–`0x38` | 3×3 matrix | Soft-iron distortion correction |
| Hard-iron | `0x39`–`0x3B` | 3-vector | Hard-iron offset correction |

### Matrix Layout

The 3×3 matrices are stored in row-major order:

```
Address offset:  0  1  2  3  4  5  6  7  8
Matrix element: [0,0] [0,1] [0,2] [1,0] [1,1] [1,2] [2,0] [2,1] [2,2]
```

For an identity calibration (no correction), set the diagonal to 1.0 and off-diagonal to 0.0.

---

## Algorithm Constants

The following constants are pre-computed at elaboration time and stored in the sequencer's constant table:

| Constant | ID | Default Value | Description |
|---|---|---|---|
| `HALF` | 0 | 0.5 | Used in HalfGravity/HalfMagnetic |
| `HALF_DEG_TO_RAD` | 1 | π/360 ≈ 0.008727 | Gyroscope scaling factor |
| `DELTA_TIME` | 2 | 1/20000 = 5×10⁻⁵ | Sample period (configurable) |
| `GAIN` | 3 | 0.5 | Complementary filter gain |
| `ZERO` | 4 | 0.0 | Zero constant |
| `ONE` | 5 | 1.0 | Unity constant |
| `INITIAL_GAIN` | 6 | 10.0 | Startup gain for ramp |
| `GAIN_STEP` | 7 | ~1.58×10⁻⁷ | Per-sample gain decrement |

These constants are encoded to the FloPoCo FP format at elaboration time using `FPNumber.encode()`. The `GAIN` constant is dynamically updated by the gain ramp logic during initialisation.
