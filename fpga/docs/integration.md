# FPGA Integration Guide

This guide explains how to integrate the Fusion AHRS module into a real FPGA design, including connecting to sensor controllers, clock domain considerations, and examples for common FPGA platforms.

## Table of Contents

- [Overview](#overview)
- [Port Interface](#port-interface)
- [Connecting to Sensor Controllers](#connecting-to-sensor-controllers)
- [Clock Domain Considerations](#clock-domain-considerations)
- [Timing Constraints](#timing-constraints)
- [Platform Examples](#platform-examples)
- [Output Handling](#output-handling)
- [Resource Optimization Tips](#resource-optimization-tips)

---

## Overview

The `FusionTop` module is the primary integration point. It provides:

- **9 sensor input ports** — signed integers of configurable width
- **Control signals** — `sample_valid`, `mag_valid`, `busy`, `quat_valid`
- **4 quaternion output ports** — in FloPoCo FP format
- **Configuration bus** — Wishbone-lite for runtime parameter changes

### Typical System Architecture

```
┌─────────────┐     ┌──────────────┐     ┌─────────────┐
│  SPI/I2C    │────►│  FusionTop   │────►│  Output     │
│  Controller │     │              │     │  Interface  │
│  (sensor)   │     │  ┌────────┐  │     │  (UART/SPI/ │
│             │     │  │ Core   │  │     │   AXI)      │
└─────────────┘     │  └────────┘  │     └─────────────┘
                    │  ┌────────┐  │
    Host ──────────►│  │ConfigBus│ │
    (MCU/SoC)       │  └────────┘  │
                    └──────────────┘
```

---

## Port Interface

### Sensor Inputs

All sensor inputs are signed integers of width `sensor_bits` (default: 20):

```python
top = FusionTop(sensor_bits=16)

# Ports created:
# top.gyro_x   : Signal(signed(16))  — Gyroscope X (deg/s, raw)
# top.gyro_y   : Signal(signed(16))  — Gyroscope Y
# top.gyro_z   : Signal(signed(16))  — Gyroscope Z
# top.accel_x  : Signal(signed(16))  — Accelerometer X (g, raw)
# top.accel_y  : Signal(signed(16))  — Accelerometer Y
# top.accel_z  : Signal(signed(16))  — Accelerometer Z
# top.mag_x    : Signal(signed(16))  — Magnetometer X (raw)
# top.mag_y    : Signal(signed(16))  — Magnetometer Y
# top.mag_z    : Signal(signed(16))  — Magnetometer Z
```

### Control Signals

```python
# top.sample_valid : Signal, in  — Pulse high for 1 cycle when new data ready
# top.mag_valid    : Signal, in  — Assert with sample_valid when mag data is fresh
# top.quat_valid   : Signal, out — Pulse high for 1 cycle when quaternion is ready
# top.busy         : Signal, out — High while processing
```

### Quaternion Output

```python
# top.quat_w : Signal(34)  — Quaternion W in FloPoCo FP format
# top.quat_x : Signal(34)  — Quaternion X
# top.quat_y : Signal(34)  — Quaternion Y
# top.quat_z : Signal(34)  — Quaternion Z
```

The width depends on the FP format: `2 + 1 + we + wf` bits.

### Configuration Bus

```python
# top.cfg_addr    : Signal(8),  in  — Register address
# top.cfg_wr_data : Signal(32), in  — Write data
# top.cfg_rd_data : Signal(32), out — Read data
# top.cfg_wr_en   : Signal,     in  — Write enable
# top.cfg_rd_en   : Signal,     in  — Read enable
```

---

## Connecting to Sensor Controllers

### SPI Sensor Controller Example

A typical SPI-based IMU connection:

```python
from amaranth import *
from fusion_fpga import FusionTop

class IMUSystem(Elaboratable):
    def __init__(self):
        self.top = FusionTop(sensor_bits=16)

    def elaborate(self, platform):
        m = Module()
        m.submodules.fusion = top = self.top

        # Assume you have an SPI controller that provides:
        #   spi.gyro_x, spi.gyro_y, spi.gyro_z   (16-bit signed)
        #   spi.accel_x, spi.accel_y, spi.accel_z (16-bit signed)
        #   spi.mag_x, spi.mag_y, spi.mag_z       (16-bit signed)
        #   spi.data_ready                          (1-cycle pulse)
        #   spi.mag_ready                           (1-cycle pulse, lower rate)

        m.submodules.spi = spi = MySPIController()

        # Wire sensor data
        m.d.comb += [
            top.gyro_x.eq(spi.gyro_x),
            top.gyro_y.eq(spi.gyro_y),
            top.gyro_z.eq(spi.gyro_z),
            top.accel_x.eq(spi.accel_x),
            top.accel_y.eq(spi.accel_y),
            top.accel_z.eq(spi.accel_z),
            top.mag_x.eq(spi.mag_x),
            top.mag_y.eq(spi.mag_y),
            top.mag_z.eq(spi.mag_z),
            top.sample_valid.eq(spi.data_ready),
            top.mag_valid.eq(spi.mag_ready),
        ]

        return m
```

### Data Timing Requirements

The sensor data must be **stable** when `sample_valid` is asserted:

```
         ┌───┐
valid ───┘   └───────────────────────────────
         ▲
         │ Data must be stable here
         │
gyro_x ──╳═══════════════════════════════════
accel_x ─╳═══════════════════════════════════
mag_x ───╳═══════════════════════════════════
```

The data is latched on the rising edge of the clock when `sample_valid` is high. After that, the inputs can change freely — the sensor interface captures all 9 channels internally.

### Multi-Rate Magnetometer Timing

```
         ┌─┐ ┌─┐ ┌─┐ ┌─┐ ┌─┐ ┌─┐ ┌─┐ ┌─┐
valid ───┘ └─┘ └─┘ └─┘ └─┘ └─┘ └─┘ └─┘ └─  (4 kHz)

         ┌─┐                         ┌─┐
mag_v ───┘ └─────────────────────────┘ └──  (100 Hz)

         │ 9-axis │ 6-axis │ 6-axis │ ... │ 9-axis │
```

---

## Clock Domain Considerations

### Single Clock Domain

The Fusion AHRS module operates entirely in the default `sync` clock domain. All internal logic is synchronous to this single clock.

```python
# The module uses Amaranth's default sync domain
# No explicit clock domain crossing is needed within the module
```

### Sensor Clock Domain Crossing

If your sensor SPI controller runs in a different clock domain, you need a CDC (Clock Domain Crossing) synchronizer:

```python
from amaranth import *
from amaranth.lib.cdc import FFSynchronizer

class SensorCDC(Elaboratable):
    def elaborate(self, platform):
        m = Module()

        # Sensor data in "fast" domain
        sensor_data = Signal(16)
        sensor_valid = Signal()

        # Synchronized to "sync" domain
        sensor_data_sync = Signal(16)
        sensor_valid_sync = Signal()

        # Use FFSynchronizer for the valid pulse
        m.submodules += FFSynchronizer(sensor_valid, sensor_valid_sync)

        # For multi-bit data, use a register with enable
        # (data must be stable when valid is asserted)
        with m.If(sensor_valid_sync):
            m.d.sync += sensor_data_sync.eq(sensor_data)

        return m
```

### Recommended Clock Frequency

| Clock | Sample Rate | Cycles/Sample | Fits? |
|---|---|---|---|
| 12 MHz | 1 kHz | 12,000 | ✅ Comfortable |
| 48 MHz | 4 kHz | 12,000 | ✅ Comfortable |
| 100 MHz | 20 kHz | 5,000 | ✅ Default target |
| 100 MHz | 70 kHz | ~1,400 | ✅ Maximum rate |
| 200 MHz | 140 kHz | ~1,400 | ✅ If timing closes |

The module needs approximately **1,400 clock cycles** per sample. Any clock frequency that provides at least 1,400 cycles between samples will work.

---

## Timing Constraints

### Critical Path

The longest combinatorial path is inside the FP adder (7-stage pipeline). At FP32 precision, the mantissa adder is 24 bits wide. At reduced precision, it's 14 bits wide.

### Estimated Fmax

| FP Format | Mantissa Width | Estimated Fmax |
|---|---|---|
| FP32 (`we=8, wf=23`) | 24 bits | > 100 MHz |
| FP_REDUCED (`we=6, wf=13`) | 14 bits | > 150 MHz |

### Synthesis Constraints (Xilinx)

```tcl
# XDC constraints file
create_clock -period 10.0 -name sys_clk [get_ports clk]

# If using a PLL:
# create_clock -period 10.0 -name pll_clk [get_pins pll/CLKOUT0]
```

### Synthesis Constraints (Lattice)

```lpf
# LPF constraints file
FREQUENCY PORT "clk" 100.0 MHz;
```

---

## Platform Examples

### Lattice iCE40 UP5K (e.g., iCEBreaker)

The iCE40 UP5K has 8 DSP blocks — tight but feasible with reduced precision:

```python
from amaranth import *
from amaranth_boards.icebreaker import ICEBreakerPlatform
from fusion_fpga import FusionTop, FP_REDUCED

class Top(Elaboratable):
    def elaborate(self, platform):
        m = Module()

        # Use reduced precision to fit in 8 DSPs
        m.submodules.fusion = fusion = FusionTop(
            fmt=FP_REDUCED,
            sensor_bits=16,
        )

        # Get platform resources
        # (connect to your SPI controller, LEDs, etc.)

        return m

if __name__ == "__main__":
    platform = ICEBreakerPlatform()
    platform.build(Top())
```

### Lattice ECP5 (e.g., OrangeCrab, ULX3S)

The ECP5 has 28+ DSP blocks — comfortable fit at any precision:

```python
from amaranth import *
from amaranth_boards.orangecrab_r0_2 import OrangeCrabR0_2Platform
from fusion_fpga import FusionTop

class Top(Elaboratable):
    def elaborate(self, platform):
        m = Module()

        # Full precision fits easily
        m.submodules.fusion = fusion = FusionTop(sensor_bits=16)

        return m

if __name__ == "__main__":
    platform = OrangeCrabR0_2Platform()
    platform.build(Top())
```

### Xilinx Artix-7 (e.g., Arty A7)

The Artix-7 has 90+ DSP48 slices — plenty of room:

```python
from amaranth import *
from amaranth_boards.arty_a7 import ArtyA7_35Platform
from fusion_fpga import FusionTop

class Top(Elaboratable):
    def elaborate(self, platform):
        m = Module()

        m.submodules.fusion = fusion = FusionTop(sensor_bits=16)

        # Connect to Pmod SPI for IMU
        # Connect to UART for quaternion output

        return m

if __name__ == "__main__":
    platform = ArtyA7_35Platform()
    platform.build(Top())
```

---

## Output Handling

### Reading Quaternion Output

The quaternion output is in FloPoCo FP format. To convert to IEEE 754 for a host processor, use `OutputIEEE` from amaranth-fp:

```python
from amaranth_fp.conversions import OutputIEEE

class OutputStage(Elaboratable):
    def elaborate(self, platform):
        m = Module()

        # Convert FloPoCo → IEEE 754
        m.submodules.out_w = out_w = OutputIEEE(fmt)
        m.submodules.out_x = out_x = OutputIEEE(fmt)
        m.submodules.out_y = out_y = OutputIEEE(fmt)
        m.submodules.out_z = out_z = OutputIEEE(fmt)

        m.d.comb += [
            out_w.flopoco_in.eq(fusion.quat_w),
            out_x.flopoco_in.eq(fusion.quat_x),
            out_y.flopoco_in.eq(fusion.quat_y),
            out_z.flopoco_in.eq(fusion.quat_z),
        ]

        # out_w.ieee_out, etc. are now IEEE 754 format
        return m
```

### Latching Output

The quaternion output is valid when `quat_valid` pulses high. Latch it for downstream use:

```python
# Latch quaternion on quat_valid
qw_latched = Signal(fmt.width)
qx_latched = Signal(fmt.width)
qy_latched = Signal(fmt.width)
qz_latched = Signal(fmt.width)

with m.If(fusion.quat_valid):
    m.d.sync += [
        qw_latched.eq(fusion.quat_w),
        qx_latched.eq(fusion.quat_x),
        qy_latched.eq(fusion.quat_y),
        qz_latched.eq(fusion.quat_z),
    ]
```

### Backpressure

The module does **not** implement backpressure. If a new `sample_valid` arrives while the module is still `busy`, it will be ignored. Ensure your sensor controller respects the `busy` signal:

```python
# Only assert sample_valid when fusion is not busy
m.d.comb += [
    top.sample_valid.eq(sensor_ready & ~top.busy),
]
```

---

## Resource Optimization Tips

### 1. Use Reduced Precision

If your application doesn't need FP32 accuracy, switch to `FP_REDUCED`:

```python
top = FusionTop(fmt=FP_REDUCED)  # Saves ~50% DSP blocks
```

### 2. Disable Magnetometer

If you don't have a magnetometer, keep `mag_valid` permanently low. The mag feedback computation still runs but produces zero output, so it doesn't affect the result. The microcode could be shortened to skip mag phases for further cycle savings.

### 3. Match Sensor Bits to Your ADC

Don't use more bits than your sensor provides. A 16-bit sensor with `sensor_bits=20` wastes 4 bits of converter width:

```python
# Match to your actual sensor resolution
top = FusionTop(sensor_bits=16)  # For 16-bit IMU
```

### 4. Lower Clock Frequency

If your FPGA runs at a lower clock (e.g., 12 MHz on iCE40), reduce the sample rate accordingly. The module needs ~1,400 cycles per sample:

```
Max sample rate = clock_freq / 1400
  12 MHz → ~8.5 kHz
  48 MHz → ~34 kHz
 100 MHz → ~71 kHz
```
