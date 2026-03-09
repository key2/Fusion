# API Reference

Complete reference for all public classes and their parameters in the `fusion_fpga` package.

## Table of Contents

- [Package Exports](#package-exports)
- [FusionTop](#fusiontop)
- [FusionCore](#fusioncore)
- [Sequencer](#sequencer)
- [SensorInterface](#sensorinterface)
- [ConfigBus](#configbus)
- [FPPool](#fppool)
- [RegisterFile](#registerfile)
- [Microcode](#microcode)
- [FP Configuration](#fp-configuration)

---

## Package Exports

```python
from fusion_fpga import (
    FusionTop,        # Top-level module
    FusionCore,       # Core processing pipeline
    Sequencer,        # Micro-coded sequencer
    SensorInterface,  # Sensor data converter
    ConfigBus,        # Runtime configuration
    FP_FMT,           # Active FP format (default: FP_SINGLE)
    FP_SINGLE,        # IEEE single precision (we=8, wf=23)
    FP_REDUCED,       # Reduced precision (we=6, wf=13)
)
```

---

## FusionTop

**Module:** [`fusion_fpga.fusion_top`](../src/fusion_fpga/fusion_top.py)

Top-level Fusion AHRS FPGA module. Combines `FusionCore` (processing) and `ConfigBus` (configuration) into a single module with all external ports.

### Constructor

```python
FusionTop(fmt=None, *, sensor_bits=SENSOR_BITS)
```

| Parameter | Type | Default | Description |
|---|---|---|---|
| `fmt` | `FPFormat` or `None` | `FP_FMT` | Floating-point format |
| `sensor_bits` | `int` | `20` | Bit width of each signed sensor input |

### Input Ports

| Port | Type | Description |
|---|---|---|
| `gyro_x` | `Signal(signed(sensor_bits))` | Gyroscope X raw data |
| `gyro_y` | `Signal(signed(sensor_bits))` | Gyroscope Y raw data |
| `gyro_z` | `Signal(signed(sensor_bits))` | Gyroscope Z raw data |
| `accel_x` | `Signal(signed(sensor_bits))` | Accelerometer X raw data |
| `accel_y` | `Signal(signed(sensor_bits))` | Accelerometer Y raw data |
| `accel_z` | `Signal(signed(sensor_bits))` | Accelerometer Z raw data |
| `mag_x` | `Signal(signed(sensor_bits))` | Magnetometer X raw data |
| `mag_y` | `Signal(signed(sensor_bits))` | Magnetometer Y raw data |
| `mag_z` | `Signal(signed(sensor_bits))` | Magnetometer Z raw data |
| `sample_valid` | `Signal` | Pulse high for 1 cycle when new sensor data is ready |
| `mag_valid` | `Signal` | Assert with `sample_valid` when mag data is fresh |

### Output Ports

| Port | Type | Description |
|---|---|---|
| `quat_w` | `Signal(fmt.width)` | Quaternion W component (FloPoCo FP) |
| `quat_x` | `Signal(fmt.width)` | Quaternion X component (FloPoCo FP) |
| `quat_y` | `Signal(fmt.width)` | Quaternion Y component (FloPoCo FP) |
| `quat_z` | `Signal(fmt.width)` | Quaternion Z component (FloPoCo FP) |
| `quat_valid` | `Signal` | Pulse high for 1 cycle when new quaternion is ready |
| `busy` | `Signal` | High while processing a sample |

### Configuration Bus Ports

| Port | Type | Description |
|---|---|---|
| `cfg_addr` | `Signal(8)` | Register address |
| `cfg_wr_data` | `Signal(32)` | Write data |
| `cfg_rd_data` | `Signal(32)` | Read data |
| `cfg_wr_en` | `Signal` | Write enable |
| `cfg_rd_en` | `Signal` | Read enable |

### Sub-modules

| Name | Class | Description |
|---|---|---|
| `core` | `FusionCore` | Core processing pipeline |
| `config_bus` | `ConfigBus` | Configuration register interface |

### Example

```python
from fusion_fpga import FusionTop

top = FusionTop(sensor_bits=16)
```

---

## FusionCore

**Module:** [`fusion_fpga.fusion_core`](../src/fusion_fpga/fusion_core.py)

Core AHRS processing pipeline. Orchestrates sensor conversion (`SensorInterface`) and AHRS computation (`Sequencer`) with multi-rate magnetometer support.

### Constructor

```python
FusionCore(fmt=None, program=None, delta_time=None, *, sensor_bits=SENSOR_BITS)
```

| Parameter | Type | Default | Description |
|---|---|---|---|
| `fmt` | `FPFormat` or `None` | `FP_FMT` | Floating-point format |
| `program` | `list[MicroInstr]` or `None` | `AHRS_MICROCODE` | Custom microcode program |
| `delta_time` | `float` or `None` | from `fp_config` | Override sample period |
| `sensor_bits` | `int` | `20` | Bit width of each signed sensor input |

### Input Ports

| Port | Type | Description |
|---|---|---|
| `gyro_x` | `Signal(signed(sensor_bits))` | Gyroscope X raw data |
| `gyro_y` | `Signal(signed(sensor_bits))` | Gyroscope Y raw data |
| `gyro_z` | `Signal(signed(sensor_bits))` | Gyroscope Z raw data |
| `accel_x` | `Signal(signed(sensor_bits))` | Accelerometer X raw data |
| `accel_y` | `Signal(signed(sensor_bits))` | Accelerometer Y raw data |
| `accel_z` | `Signal(signed(sensor_bits))` | Accelerometer Z raw data |
| `mag_x` | `Signal(signed(sensor_bits))` | Magnetometer X raw data |
| `mag_y` | `Signal(signed(sensor_bits))` | Magnetometer Y raw data |
| `mag_z` | `Signal(signed(sensor_bits))` | Magnetometer Z raw data |
| `valid` | `Signal` | Pulse high for 1 cycle when new data is available |
| `mag_valid` | `Signal` | Assert when magnetometer data is fresh |

### Output Ports

| Port | Type | Description |
|---|---|---|
| `quat_w` | `Signal(fmt.width)` | Quaternion W (FloPoCo FP) |
| `quat_x` | `Signal(fmt.width)` | Quaternion X (FloPoCo FP) |
| `quat_y` | `Signal(fmt.width)` | Quaternion Y (FloPoCo FP) |
| `quat_z` | `Signal(fmt.width)` | Quaternion Z (FloPoCo FP) |
| `done` | `Signal` | Pulse when processing is complete |
| `busy` | `Signal` | High while processing |

### FSM States

```
IDLE → CONVERTING → LOAD_MAG → COMPUTING → READ_QUAT → DONE → IDLE
                  ↘ (mag_valid) → COMPUTING
```

| State | Description |
|---|---|
| `IDLE` | Waiting for `valid` pulse |
| `CONVERTING` | SensorInterface is converting raw data to FP |
| `LOAD_MAG` | Zeroing mag registers (only when `mag_valid` was low) |
| `COMPUTING` | Sequencer is running the microcode |
| `READ_QUAT` | Reading quaternion from register file (4 cycles) |
| `DONE` | Asserts `done` for 1 cycle |

### Sub-modules

| Name | Class | Description |
|---|---|---|
| `sensor_if` | `SensorInterface` | Raw sensor → FP conversion |
| `sequencer` | `Sequencer` | Microcode execution engine |

---

## Sequencer

**Module:** [`fusion_fpga.sequencer`](../src/fusion_fpga/sequencer.py)

Micro-coded sequencer FSM that drives the FP pool and register file. Reads micro-instructions from a ROM and dispatches operations to the shared arithmetic units.

### Constructor

```python
Sequencer(program=None, fmt=None, delta_time=None)
```

| Parameter | Type | Default | Description |
|---|---|---|---|
| `program` | `list[MicroInstr]` or `None` | `AHRS_MICROCODE` | Microcode program |
| `fmt` | `FPFormat` or `None` | `FP_FMT` | Floating-point format |
| `delta_time` | `float` or `None` | from `fp_config` | Override sample period (also recomputes `GAIN_STEP`) |

### Input Ports

| Port | Type | Description |
|---|---|---|
| `start` | `Signal` | Pulse high for 1 cycle to begin execution |
| `load_en` | `Signal` | Direct load enable (for sensor interface) |
| `load_addr` | `Signal(range(48))` | Direct load address |
| `load_data` | `Signal(fmt.width)` | Direct load data |
| `reg_rd_addr` | `Signal(range(48))` | External register read address (when not busy) |

### Output Ports

| Port | Type | Description |
|---|---|---|
| `done` | `Signal` | Pulse when program reaches HALT |
| `busy` | `Signal` | High while running |
| `pc` | `Signal` | Current program counter (debug) |
| `reg_rd_data` | `Signal(fmt.width)` | External register read data |

### FSM States

| State | Description |
|---|---|
| `IDLE` | Waiting for `start` pulse |
| `GAIN_RAMP` | Performing initialisation gain ramp (FP subtract + compare) |
| `RUNNING` | Executing micro-instructions |
| `DONE` | Program reached HALT; asserts `done` for 1 cycle |

### Sub-modules

| Name | Class | Description |
|---|---|---|
| `fp_pool` | `FPPool` | Shared FP arithmetic units |
| `reg_file` | `RegisterFile` | 48-entry FP register file |

### Write-Back Queue

The sequencer has a 3-slot write-back queue to handle overlapping FP operations. When multiple operations complete on the same cycle, extra writes are deferred to subsequent cycles.

---

## SensorInterface

**Module:** [`fusion_fpga.sensor_if`](../src/fusion_fpga/sensor_if.py)

Converts 9 channels of signed sensor data to FloPoCo FP format using a single time-multiplexed `Fix2FP` converter.

### Constructor

```python
SensorInterface(fmt=None, *, sensor_bits=SENSOR_BITS)
```

| Parameter | Type | Default | Description |
|---|---|---|---|
| `fmt` | `FPFormat` or `None` | `FP_FMT` | Target floating-point format |
| `sensor_bits` | `int` | `20` | Bit width of each signed sensor input |

### Input Ports

| Port | Type | Description |
|---|---|---|
| `gyro_x` | `Signal(signed(sensor_bits))` | Gyroscope X |
| `gyro_y` | `Signal(signed(sensor_bits))` | Gyroscope Y |
| `gyro_z` | `Signal(signed(sensor_bits))` | Gyroscope Z |
| `accel_x` | `Signal(signed(sensor_bits))` | Accelerometer X |
| `accel_y` | `Signal(signed(sensor_bits))` | Accelerometer Y |
| `accel_z` | `Signal(signed(sensor_bits))` | Accelerometer Z |
| `mag_x` | `Signal(signed(sensor_bits))` | Magnetometer X |
| `mag_y` | `Signal(signed(sensor_bits))` | Magnetometer Y |
| `mag_z` | `Signal(signed(sensor_bits))` | Magnetometer Z |
| `valid` | `Signal` | Pulse high for 1 cycle when new data is available |

### Output Ports

| Port | Type | Description |
|---|---|---|
| `ready` | `Signal` | Pulse when all 9 conversions are complete |
| `load_en` | `Signal` | Register file direct-load enable |
| `load_addr` | `Signal(6)` | Register file direct-load address |
| `load_data` | `Signal(fmt.width)` | Register file direct-load data |

### Conversion Timing

- **Fix2FP latency:** 3 clock cycles per channel
- **Total conversion time:** 9 channels × (3 + 1) = 36 cycles
- **Channel order:** GX, GY, GZ, AX, AY, AZ, MX, MY, MZ

### FSM States

| State | Description |
|---|---|
| `IDLE` | Waiting for `valid` pulse |
| `CONVERT` | Time-multiplexing channels through Fix2FP |
| `DONE` | All 9 channels converted; asserts `ready` for 1 cycle |

---

## ConfigBus

**Module:** [`fusion_fpga.config_bus`](../src/fusion_fpga/config_bus.py)

Simple register-based configuration interface (Wishbone-lite style) for host processor to configure AHRS parameters at runtime.

### Constructor

```python
ConfigBus()
```

No parameters — all configuration is done via the bus interface.

### Bus Interface Ports

| Port | Type | Description |
|---|---|---|
| `addr` | `Signal(8)` | Register address (up to 256 registers) |
| `wr_data` | `Signal(32)` | Write data |
| `rd_data` | `Signal(32)` | Read data |
| `wr_en` | `Signal` | Write enable |
| `rd_en` | `Signal` | Read enable |

### Configuration Output Ports

| Port | Type | Description |
|---|---|---|
| `gain` | `Signal(32)` | AHRS gain (FP32) |
| `gyro_range` | `Signal(32)` | Gyroscope range limit |
| `accel_rejection` | `Signal(32)` | Accelerometer rejection threshold |
| `mag_rejection` | `Signal(32)` | Magnetometer rejection threshold |
| `recovery_trigger` | `Signal(32)` | Recovery trigger period |
| `start` | `Signal` | Start pulse (self-clearing) |
| `reset_quat` | `Signal` | Reset quaternion pulse (self-clearing) |
| `gyro_misalignment` | `list[Signal(32)]` × 9 | 3×3 gyro misalignment matrix |
| `gyro_sensitivity` | `list[Signal(32)]` × 3 | Gyro sensitivity |
| `gyro_offset` | `list[Signal(32)]` × 3 | Gyro offset |
| `accel_misalignment` | `list[Signal(32)]` × 9 | 3×3 accel misalignment matrix |
| `accel_sensitivity` | `list[Signal(32)]` × 3 | Accel sensitivity |
| `accel_offset` | `list[Signal(32)]` × 3 | Accel offset |
| `mag_soft_iron` | `list[Signal(32)]` × 9 | 3×3 mag soft-iron matrix |
| `mag_hard_iron` | `list[Signal(32)]` × 3 | Mag hard-iron offset |

### Register Map

See the [Configuration Bus section in the README](../README.md#configuration-bus) for the complete register map.

---

## FPPool

**Module:** [`fusion_fpga.fp_pool`](../src/fusion_fpga/fp_pool.py)

Shared pool of floating-point arithmetic units. The sequencer drives the input ports and reads results after the appropriate latency.

### Constructor

```python
FPPool(fmt=None)
```

| Parameter | Type | Default | Description |
|---|---|---|---|
| `fmt` | `FPFormat` or `None` | `FP_FMT` | Floating-point format |

### Unit Latencies

| Unit | Latency | Class Constant |
|---|---|---|
| Multiplier (×2) | 5 cycles | `FPPool.MUL_LATENCY` |
| Adder/Subtractor | 7 cycles | `FPPool.ADD_LATENCY` |
| Reciprocal Sqrt | 6 cycles | `FPPool.RSQRT_LATENCY` |
| Absolute Value | 1 cycle | `FPPool.ABS_LATENCY` |
| Comparator | 2 cycles | `FPPool.CMP_LATENCY` |
| Negation | 0 (combinatorial) | — |

### Ports

Each unit has input ports (`*_a`, `*_b`), output port (`*_o`), start signal (`*_start`), and done signal (`*_done`). See the [source code](../src/fusion_fpga/fp_pool.py) for the complete port list.

### Sub-modules

| Name | Class | Description |
|---|---|---|
| `mul0` | `FPMul` | Multiplier instance 0 |
| `mul1` | `FPMul` | Multiplier instance 1 |
| `add0` | `FPAdd` | Adder instance |
| `rsqrt0` | `FPRsqrt` | Reciprocal square root |
| `abs0` | `FPAbs` | Absolute value |
| `cmp0` | `FPComparator` | Comparator |

---

## RegisterFile

**Module:** [`fusion_fpga.register_file`](../src/fusion_fpga/register_file.py)

48-entry register file storing FP values in FloPoCo internal format. Dual-read, single-write port for the sequencer, plus a direct-load port for the sensor interface.

### Constructor

```python
RegisterFile(fmt=None)
```

| Parameter | Type | Default | Description |
|---|---|---|---|
| `fmt` | `FPFormat` or `None` | `FP_FMT` | Floating-point format |

### Ports

| Port | Type | Description |
|---|---|---|
| `rd_addr_a` | `Signal(range(48))` | Read port A address |
| `rd_data_a` | `Signal(width)` | Read port A data (combinatorial) |
| `rd_addr_b` | `Signal(range(48))` | Read port B address |
| `rd_data_b` | `Signal(width)` | Read port B data (combinatorial) |
| `wr_en` | `Signal` | Write enable (synchronous) |
| `wr_addr` | `Signal(range(48))` | Write address |
| `wr_data` | `Signal(width)` | Write data |
| `load_en` | `Signal` | Direct load enable |
| `load_addr` | `Signal(range(48))` | Direct load address |
| `load_data` | `Signal(width)` | Direct load data |

### Register Map

| Address | Name | Description |
|---|---|---|
| 0–3 | `q_w, q_x, q_y, q_z` | Quaternion state (persistent across samples) |
| 4–6 | `gx, gy, gz` | Gyroscope input |
| 7–9 | `ax, ay, az` | Accelerometer input |
| 10–12 | `mx, my, mz` | Magnetometer input |
| 13–15 | `hg_x, hg_y, hg_z` | HalfGravity result |
| 16–18 | `na_x, na_y, na_z` | Normalized accelerometer |
| 19–21 | `af_x, af_y, af_z` | Accelerometer feedback |
| 22–24 | `mc_x, mc_y, mc_z` | Mag cross product |
| 25–27 | `nmc_x, nmc_y, nmc_z` | Normalized mag cross |
| 28–30 | `hm_x, hm_y, hm_z` | HalfMagnetic result |
| 31–33 | `mf_x, mf_y, mf_z` | Mag feedback |
| 34–36 | `hgy_x, hgy_y, hgy_z` | Half gyroscope (scaled) |
| 37–39 | `adj_x, adj_y, adj_z` | Adjusted half gyroscope |
| 40–43 | `dq_w, dq_x, dq_y, dq_z` | Quaternion delta |
| 44–47 | `tmp0, tmp1, tmp2, tmp3` | Scratch registers |

### Write Priority

The write port takes priority over the load port. If both `wr_en` and `load_en` are asserted simultaneously, only the write port's data is stored.

---

## Microcode

**Module:** [`fusion_fpga.microcode`](../src/fusion_fpga/microcode.py)

Defines the micro-instruction format and the complete AHRS microcode program.

### MicroInstr

```python
@dataclass(frozen=True)
class MicroInstr:
    op: Op = Op.NOP
    dst: int = 0
    src_a: int = 0
    src_b: int = 0
    comment: str = ""
```

### Opcodes (Op)

| Opcode | Value | Description |
|---|---|---|
| `NOP` | 0 | No operation (1 cycle) |
| `MUL0` | 1 | Multiply on unit 0: `dst = reg[src_a] × reg[src_b]` |
| `MUL1` | 2 | Multiply on unit 1: `dst = reg[src_a] × reg[src_b]` |
| `ADD` | 3 | Add: `dst = reg[src_a] + reg[src_b]` |
| `SUB` | 4 | Subtract: `dst = reg[src_a] - reg[src_b]` |
| `RSQRT` | 5 | Reciprocal sqrt: `dst = 1/√(reg[src_a])` |
| `NEG` | 6 | Negate (combinatorial): `dst = -reg[src_a]` |
| `WAIT` | 7 | Wait N cycles (N in `src_a` field) |
| `LOAD_CONST` | 8 | Load constant: `dst = CONST_TABLE[src_a]` |
| `MUL0_CONST` | 9 | Multiply reg by constant on unit 0 |
| `MUL1_CONST` | 10 | Multiply reg by constant on unit 1 |
| `HALT` | 15 | End of program |

### Helper Constructors

```python
MUL0(dst, a, b, comment="")       # Multiply on unit 0
MUL1(dst, a, b, comment="")       # Multiply on unit 1
ADD(dst, a, b, comment="")        # Add
SUB(dst, a, b, comment="")        # Subtract
RSQRT(dst, a, comment="")         # Reciprocal square root
NEG(dst, a, comment="")           # Negate
WAIT(n, comment="")               # Wait n cycles
LOAD_CONST(dst, const_id, comment="")  # Load constant
MUL0_CONST(dst, a, const_id, comment="")  # Multiply by constant
MUL1_CONST(dst, a, const_id, comment="")  # Multiply by constant
HALT(comment="")                  # End of program
NOP(comment="")                   # No operation
```

### Pre-built Programs

| Variable | Instructions | Description |
|---|---|---|
| `AHRS_MICROCODE` | 193 | Full AHRS update (10 phases + HALT) |
| `HALF_GRAVITY_MICROCODE` | 14 | Phase 1 only (for testing) |

### Program Builder

```python
from fusion_fpga.microcode import build_microcode, build_half_gravity_only

full_program = build_microcode()           # 193 instructions
test_program = build_half_gravity_only()   # 14 instructions
```

---

## FP Configuration

**Module:** [`fusion_fpga.fp_config`](../src/fusion_fpga/fp_config.py)

### Format Constants

| Constant | Value | Description |
|---|---|---|
| `FP_SINGLE` | `FPFormat.single()` | IEEE single precision (we=8, wf=23) |
| `FP_REDUCED` | `FPFormat.custom(we=6, wf=13)` | Reduced precision |
| `FP_FMT` | `FP_SINGLE` | Active default format |

### Algorithm Constants

| Constant | Value | Description |
|---|---|---|
| `SENSOR_BITS` | 20 | Default sensor bit width |
| `SAMPLE_RATE` | 20,000 | Default sample rate (Hz) |
| `FPGA_CLOCK` | 100,000,000 | FPGA clock frequency (Hz) |
| `CYCLES_PER_SAMPLE` | 5,000 | Clock cycles per sample |
| `HALF_DEG_TO_RAD` | π/360 | Gyroscope scaling constant |
| `DELTA_TIME` | 1/20,000 | Default sample period (s) |
| `DEFAULT_GAIN` | 0.5 | Default AHRS gain |
| `INITIAL_GAIN` | 10.0 | Startup gain |
| `INITIALISATION_PERIOD` | 3.0 | Gain ramp period (s) |
| `DEFAULT_ACCEL_REJECTION` | 10.0 | Accel rejection threshold (°) |
| `DEFAULT_MAG_REJECTION` | 10.0 | Mag rejection threshold (°) |

### ConstID Enumeration

| ID | Name | Default Value |
|---|---|---|
| 0 | `HALF` | 0.5 |
| 1 | `HALF_DEG_TO_RAD` | π/360 |
| 2 | `DELTA_TIME` | 5×10⁻⁵ |
| 3 | `GAIN` | 0.5 |
| 4 | `ZERO` | 0.0 |
| 5 | `ONE` | 1.0 |
| 6 | `INITIAL_GAIN` | 10.0 |
| 7 | `GAIN_STEP` | ~1.58×10⁻⁷ |
