# Fusion AHRS — FPGA Architecture (Amaranth HDL + amaranth-fp)

## 1. Overview

This document describes the FPGA implementation of the **Fusion AHRS** (Attitude and Heading Reference System) complementary filter using **Amaranth HDL** and the **amaranth-fp** floating-point library. The design fuses gyroscope, accelerometer, and magnetometer data at **20 kHz** to produce a quaternion orientation estimate.

**Key design decisions:**

- **Floating-point throughout** — the original C code uses `float32`; we use amaranth-fp's FloPoCo-style FP operators to avoid fixed-point scaling headaches.
- **Reduced precision** — `FPFormat.custom(we=6, wf=13)` (22-bit internal) saves DSP blocks while providing ~14 bits of mantissa precision, sufficient for IMU sensor fusion.
- **Time-multiplexed arithmetic** — with 5000 clock cycles per sample at 100 MHz, we share a small pool of FP units across all ~128 multiplies, ~85 adds, and 3 `FPRsqrt` calls via a sequencer FSM.
- **NWU convention hardcoded** — eliminates the convention switch logic from the C code.
- **PDM-managed project** — uses PDM for dependency management.

```
Sensor SPI ──► InputIEEE ──► Sequencer FSM ──► FP Pool ──► Quaternion ──► OutputIEEE ──► Host
  20 kHz         convert       schedules ops     shared       state          convert
                 to FloPoCo    on FP units       arith        registers      to IEEE
```

---

## 2. Number Format

### 2.1 Format Choice: `FPFormat.custom(we=6, wf=13)`

| Property | Value |
|---|---|
| Exponent bits | 6 |
| Fraction bits | 13 |
| Total FloPoCo width | 2 + 1 + 6 + 13 = **22 bits** |
| Exponent bias | 31 |
| Dynamic range | ~2^±31 ≈ ±2.1×10⁹ |
| Mantissa precision | ~14 bits ≈ 4.2 decimal digits |
| IEEE equivalent width | 1 + 6 + 13 = 20 bits |

**Justification:**

- IMU sensors deliver 16–20 bit raw data; 14-bit mantissa precision exceeds sensor accuracy.
- Quaternion normalization errors accumulate slowly; 14-bit precision is adequate for a complementary filter running at 20 kHz.
- Each `FPMul` uses one DSP48 slice for a 14×14 multiply vs. 24×24 for full single precision — roughly **3× fewer DSP blocks**.
- The 6-bit exponent provides ±31 dynamic range, more than sufficient for normalized sensor values (typically ±2000 °/s gyro, ±16g accel).

### 2.2 Alternative: Full Single Precision `FPFormat.single()`

| Property | Value |
|---|---|
| Exponent bits | 8 |
| Fraction bits | 23 |
| Total FloPoCo width | 2 + 1 + 8 + 23 = **34 bits** |
| DSP usage per mul | 2 DSP48 slices (24×24 multiply) |

Use full precision only if bit-exact C algorithm equivalence is required for certification. The reduced format is recommended for the initial implementation.

### 2.3 FloPoCo Internal Format

All amaranth-fp operators use the FloPoCo internal encoding:

```
[fraction: wf bits] [exponent: we bits] [sign: 1 bit] [exception: 2 bits]
```

Exception encoding:
- `00` — Zero
- `01` — Normal
- `10` — Infinity
- `11` — NaN

Conversion operators `InputIEEE` and `OutputIEEE` translate between IEEE 754 and this internal format.

---

## 3. Module Hierarchy

```
FusionTop
├── SensorInterface          # SPI/I2C to raw sensor values
│   ├── SPIController        # SPI master for sensor bus
│   └── Fix2FP × 9          # 20-bit fixed → FloPoCo FP (3 axes × 3 sensors)
├── FusionCore               # Main AHRS processing
│   ├── FPPool               # Shared floating-point arithmetic units
│   │   ├── FPMul × 2       # Two multiplier instances
│   │   ├── FPAdd × 1       # One adder instance (handles add/sub via sign flip)
│   │   ├── FPRsqrt × 1     # One reciprocal square root instance
│   │   └── FPConstMult × 1 # One constant multiplier (for π/360, gain, deltaTime)
│   ├── RegisterFile         # Operand/result storage (BRAM or distributed RAM)
│   │   ├── QuaternionRegs   # q.w, q.x, q.y, q.z (4 × 22-bit)
│   │   ├── ScratchRegs      # ~32 temporary values
│   │   └── ConfigRegs       # gain, deltaTime, thresholds
│   └── Sequencer            # FSM that schedules operations on FPPool
│       ├── PhaseHalfGravity
│       ├── PhaseAccelNorm
│       ├── PhaseAccelFeedback
│       ├── PhaseMagCross
│       ├── PhaseMagNorm
│       ├── PhaseMagFeedback
│       ├── PhaseGyroScale
│       ├── PhaseFeedbackCombine
│       ├── PhaseQuatIntegrate
│       └── PhaseQuatNormalize
├── OutputStage              # Quaternion → host interface
│   ├── OutputIEEE × 4      # FloPoCo → IEEE 754 (q.w, q.x, q.y, q.z)
│   └── HostInterface        # SPI slave / UART / parallel bus
└── ConfigBus                # Register read/write from host
    └── WishboneSlave        # Simple bus for configuration
```

---

## 4. Shared Resources (FPPool)

### 4.1 Resource Sharing Strategy

With **5000 cycles** per sample and operator latencies of 5–9 cycles, we can execute operations sequentially on shared units:

| Resource | Instances | Latency | Max ops/sample | Needed |
|---|---|---|---|---|
| `FPMul` | 2 | 5 cycles | 2 × 1000 = 2000 | ~128 muls |
| `FPAdd` | 1 | 7 cycles | ~714 | ~85 adds |
| `FPRsqrt` | 1 | 6 cycles | ~833 | 3 calls |
| `FPConstMult` | 1 | 3 cycles | ~1666 | ~9 const muls |

**Total cycle estimate:** 128×5/2 + 85×7 + 3×6 + 9×3 = 320 + 595 + 18 + 27 = **960 cycles** — well within the 5000-cycle budget.

This leaves ~4000 cycles of margin for:
- Sensor interface overhead
- Rejection logic (comparisons, counters)
- Initialisation ramp-down
- Output conversion

### 4.2 FPPool Amaranth Sketch

```python
from amaranth import *
from amaranth_fp.format import FPFormat
from amaranth_fp.operators.fp_mul import FPMul
from amaranth_fp.operators.fp_add import FPAdd
from amaranth_fp.functions.math.fp_rsqrt import FPRsqrt
from amaranth_fp.operators.fp_const_mult import FPConstMult

FMT = FPFormat.custom(we=6, wf=13)

class FPPool(Elaboratable):
    def __init__(self):
        self.fmt = FMT
        # Multiplier ports (2 instances)
        self.mul0_a = Signal(FMT.width)
        self.mul0_b = Signal(FMT.width)
        self.mul0_o = Signal(FMT.width)
        self.mul1_a = Signal(FMT.width)
        self.mul1_b = Signal(FMT.width)
        self.mul1_o = Signal(FMT.width)
        # Adder port (1 instance, sub via sign flip)
        self.add_a = Signal(FMT.width)
        self.add_b = Signal(FMT.width)
        self.add_o = Signal(FMT.width)
        # Rsqrt port
        self.rsqrt_a = Signal(FMT.width)
        self.rsqrt_o = Signal(FMT.width)

    def elaborate(self, platform):
        m = Module()
        fmt = self.fmt
        m.submodules.mul0 = mul0 = FPMul(fmt)
        m.submodules.mul1 = mul1 = FPMul(fmt)
        m.submodules.add0 = add0 = FPAdd(fmt)
        m.submodules.rsqrt0 = rsqrt0 = FPRsqrt(fmt)

        m.d.comb += [
            mul0.a.eq(self.mul0_a), mul0.b.eq(self.mul0_b),
            self.mul0_o.eq(mul0.o),
            mul1.a.eq(self.mul1_a), mul1.b.eq(self.mul1_b),
            self.mul1_o.eq(mul1.o),
            add0.a.eq(self.add_a), add0.b.eq(self.add_b),
            self.add_o.eq(add0.o),
            rsqrt0.a.eq(self.rsqrt_a),
            self.rsqrt_o.eq(rsqrt0.o),
        ]
        return m
```

### 4.3 Alternative: Parallel Architecture

For lower latency (< 100 cycles per sample), instantiate dedicated operators for each pipeline stage:

| Resource | Instances | DSP48 slices (we=6,wf=13) |
|---|---|---|
| `FPMul` | ~20 | ~20 |
| `FPAdd` | ~12 | ~12 (LUT-based) |
| `FPRsqrt` | 3 | ~6 |
| `FPFMA` | ~8 | ~16 |

**Trade-off:** ~54 DSP slices vs. ~5 for the shared approach. The parallel design completes in ~50 cycles but uses 10× more resources. **Recommended: shared approach** for typical mid-range FPGAs (Artix-7, iCE40).

---

## 5. Pipeline Architecture

### 5.1 Pipeline Phases

The sequencer executes the AHRS update in **10 phases**, each corresponding to a logical block of the C algorithm. Operations within a phase are scheduled on the shared FP units.

```mermaid
graph TD
    A[Phase 0: Input Capture] --> B[Phase 1: HalfGravity]
    B --> C[Phase 2: Accel Normalize]
    C --> D[Phase 3: Accel Feedback]
    D --> E[Phase 4: Mag CrossProduct]
    E --> F[Phase 5: Mag Normalize]
    F --> G[Phase 6: Mag Feedback]
    G --> H[Phase 7: Gyro Scale + Combine]
    H --> I[Phase 8: Quat Integration]
    I --> J[Phase 9: Quat Normalize]
    J --> K[Phase 10: Output]
```

### 5.2 Detailed Cycle Counts per Phase

#### Phase 0: Input Capture (3 cycles)
- Latch 9 sensor values from `Fix2FP` converters
- Load quaternion state from registers

#### Phase 1: HalfGravity — NWU convention (30 cycles)
Computes from quaternion `q = {w, x, y, z}`:
```
halfGravity.x = q.x * q.z - q.w * q.y    // 2 muls + 1 sub
halfGravity.y = q.y * q.z + q.w * q.x    // 2 muls + 1 add
halfGravity.z = q.w * q.w - 0.5 + q.z * q.z  // 2 muls + 1 add + 1 sub
```
- **6 multiplies** × 5 cycles / 2 units = 15 cycles
- **5 adds/subs** × 7 cycles / 1 unit = 35 cycles
- With pipelining overlap: **~30 cycles**

#### Phase 2: Accelerometer Normalize (35 cycles)
```
normSq = ax*ax + ay*ay + az*az    // 3 muls + 2 adds
invNorm = rsqrt(normSq)           // 1 rsqrt
nax = ax * invNorm                // 3 muls
nay = ay * invNorm
naz = az * invNorm
```
- 3 muls (normSq) + 2 adds + 1 rsqrt (6 cycles) + 3 muls (scale) = **~35 cycles**

#### Phase 3: Accelerometer Feedback (40 cycles)
Cross product + conditional normalize:
```
cross = normalized_accel × halfGravity   // 6 muls + 3 subs
dot = normalized_accel · halfGravity     // 3 muls + 2 adds
if dot < 0:
    normSq_cross = cross · cross         // 3 muls + 2 adds
    invNorm_cross = rsqrt(normSq_cross)  // 1 rsqrt
    feedback = cross * invNorm_cross     // 3 muls
else:
    feedback = cross
```
- Worst case (dot < 0): 6+3+3+3 = 15 muls, 3+2+2 = 7 adds, 1 rsqrt = **~40 cycles**

#### Phase 4: Magnetometer Cross Product (25 cycles)
```
magCross = halfGravity × magnetometer    // 6 muls + 3 subs
```
- 6 muls + 3 subs = **~25 cycles**

#### Phase 5: Magnetometer Cross Normalize (35 cycles)
Same structure as Phase 2:
```
normSq = magCross · magCross
invNorm = rsqrt(normSq)
normalizedMagCross = magCross * invNorm
```
- **~35 cycles**

#### Phase 6: HalfMagnetic + Magnetometer Feedback (55 cycles)
```
halfMagnetic.x = q.x*q.y + q.w*q.z      // 2 muls + 1 add
halfMagnetic.y = q.w*q.w - 0.5 + q.y*q.y // 2 muls + 1 add + 1 sub
halfMagnetic.z = q.y*q.z - q.w*q.x       // 2 muls + 1 sub
// Then Feedback(normalizedMagCross, halfMagnetic)
cross2 = normalizedMagCross × halfMagnetic  // 6 muls + 3 subs
dot2 = normalizedMagCross · halfMagnetic    // 3 muls + 2 adds
// conditional normalize if dot2 < 0
```
- **~55 cycles**

#### Phase 7: Gyro Scale + Feedback Combine (30 cycles)
```
halfGyro = gyroscope * (π/360)           // 3 const muls
combined = halfAccelFB + halfMagFB       // 3 adds
scaled = combined * gain                 // 3 muls
adjusted = halfGyro + scaled             // 3 adds
```
- 3 const muls + 3 muls + 6 adds = **~30 cycles**

#### Phase 8: Quaternion Integration (45 cycles)
`FusionQuaternionVectorProduct(q, adjustedHalfGyro * deltaTime)`:
```
v = adjustedHalfGyro * deltaTime         // 3 muls
dq.w = -q.x*v.x - q.y*v.y - q.z*v.z    // 3 muls + 2 adds + 1 neg
dq.x =  q.w*v.x + q.y*v.z - q.z*v.y    // 3 muls + 1 add + 1 sub
dq.y =  q.w*v.y - q.x*v.z + q.z*v.x    // 3 muls + 1 add + 1 sub
dq.z =  q.w*v.z + q.x*v.y - q.y*v.x    // 3 muls + 1 add + 1 sub
q_new = q + dq                           // 4 adds
```
- 3 + 12 = 15 muls + 12 adds = **~45 cycles**

#### Phase 9: Quaternion Normalize (30 cycles)
```
normSq = qw*qw + qx*qx + qy*qy + qz*qz  // 4 muls + 3 adds
invNorm = rsqrt(normSq)                    // 1 rsqrt
q = q * invNorm                            // 4 muls
```
- 8 muls + 3 adds + 1 rsqrt = **~30 cycles**

#### Phase 10: Output (3 cycles)
- Write quaternion to output registers
- Trigger `OutputIEEE` conversion

### 5.3 Total Cycle Budget

| Phase | Description | Cycles |
|---|---|---|
| 0 | Input Capture | 3 |
| 1 | HalfGravity | 30 |
| 2 | Accel Normalize | 35 |
| 3 | Accel Feedback | 40 |
| 4 | Mag Cross Product | 25 |
| 5 | Mag Cross Normalize | 35 |
| 6 | HalfMagnetic + Mag Feedback | 55 |
| 7 | Gyro Scale + Combine | 30 |
| 8 | Quat Integration | 45 |
| 9 | Quat Normalize | 30 |
| 10 | Output | 3 |
| | **Total** | **~331** |
| | **Budget** | **5000** |
| | **Margin** | **~93%** |

The large margin allows for:
- Rejection logic (acceleration/magnetic rejection counters and comparisons)
- Initialisation gain ramp-down
- Gyroscope range check
- Bias estimation (optional)
- Future features (Euler angle output, linear acceleration)

---

## 6. Data Flow

### 6.1 Register File Layout

The register file stores all intermediate values. Using distributed RAM (LUT-RAM) for fast random access:

| Address | Name | Description |
|---|---|---|
| 0–3 | `q_w, q_x, q_y, q_z` | Quaternion state (persistent) |
| 4–6 | `gx, gy, gz` | Gyroscope input |
| 7–9 | `ax, ay, az` | Accelerometer input |
| 10–12 | `mx, my, mz` | Magnetometer input |
| 13–15 | `hg_x, hg_y, hg_z` | HalfGravity result |
| 16–18 | `na_x, na_y, na_z` | Normalized accelerometer |
| 19–21 | `af_x, af_y, af_z` | Accel feedback |
| 22–24 | `mc_x, mc_y, mc_z` | Mag cross product |
| 25–27 | `nmc_x, nmc_y, nmc_z` | Normalized mag cross |
| 28–30 | `hm_x, hm_y, hm_z` | HalfMagnetic result |
| 31–33 | `mf_x, mf_y, mf_z` | Mag feedback |
| 34–36 | `hgy_x, hgy_y, hgy_z` | Half gyroscope (scaled) |
| 37–39 | `adj_x, adj_y, adj_z` | Adjusted half gyroscope |
| 40–43 | `dq_w, dq_x, dq_y, dq_z` | Quaternion delta |
| 44 | `tmp0` | Scratch register |
| 45 | `tmp1` | Scratch register |
| 46 | `tmp2` | Scratch register |
| 47 | `tmp3` | Scratch register |

**Total: 48 registers × 22 bits = 1056 bits** — fits in distributed RAM.

### 6.2 Data Flow Diagram

```mermaid
graph LR
    subgraph Inputs
        G[Gyroscope]
        A[Accelerometer]
        M[Magnetometer]
    end

    subgraph Phase 1
        Q[Quaternion State] --> HG[HalfGravity]
    end

    subgraph Phase 2-3
        A --> AN[Accel Normalize]
        AN --> AF[Accel Feedback]
        HG --> AF
    end

    subgraph Phase 4-6
        HG --> MC[Mag Cross]
        M --> MC
        MC --> MN[Mag Cross Norm]
        Q --> HM[HalfMagnetic]
        MN --> MF[Mag Feedback]
        HM --> MF
    end

    subgraph Phase 7-9
        G --> GS[Gyro Scale]
        AF --> FC[Feedback Combine]
        MF --> FC
        GS --> FC
        FC --> QI[Quat Integrate]
        Q --> QI
        QI --> QN[Quat Normalize]
        QN --> Q
    end
```

---

## 7. State Machine (Sequencer)

### 7.1 Sequencer Architecture

The sequencer is a **micro-coded FSM** that issues operations to the FP pool. Each micro-instruction specifies:

```python
from amaranth import *
from amaranth.lib.enum import IntEnum

class OpCode(IntEnum, shape=3):
    NOP    = 0
    MUL    = 1  # Use mul0 or mul1
    ADD    = 2  # Use adder (add or sub via sign flip on operand)
    RSQRT  = 3  # Use rsqrt unit
    CMUL   = 4  # Use constant multiplier
    CMP    = 5  # Compare (for rejection logic)
    LOAD   = 6  # Load from input
    STORE  = 7  # Store to output

class MicroInstruction(StructLayout):
    """
    Fields:
        opcode:  3 bits — operation type
        dst:     6 bits — destination register
        src_a:   6 bits — source register A
        src_b:   6 bits — source register B (or constant ID)
        unit:    1 bit  — which MUL unit (0 or 1)
        negate:  1 bit  — negate src_b before add (implements sub)
    """
```

### 7.2 Sequencer FSM States

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> INPUT_CAPTURE: sample_ready
    INPUT_CAPTURE --> HALF_GRAVITY: inputs latched
    HALF_GRAVITY --> ACCEL_NORM: 6 muls + 5 adds done
    ACCEL_NORM --> ACCEL_FEEDBACK: norm + scale done
    ACCEL_FEEDBACK --> MAG_CROSS: cross + cond norm done
    MAG_CROSS --> MAG_NORM: cross product done
    MAG_NORM --> MAG_FEEDBACK: norm + scale done
    MAG_FEEDBACK --> GYRO_COMBINE: feedback done
    GYRO_COMBINE --> QUAT_INTEGRATE: scale + combine done
    QUAT_INTEGRATE --> QUAT_NORMALIZE: quat-vec product done
    QUAT_NORMALIZE --> OUTPUT: normalize done
    OUTPUT --> IDLE: quaternion written
```

### 7.3 Micro-code ROM

The sequencer reads micro-instructions from a ROM indexed by `(phase, step)`. Each phase has a fixed number of steps. The ROM is generated at elaboration time from a Python description of the algorithm:

```python
# Example: Phase 1 (HalfGravity) micro-code generation
def gen_half_gravity_microcode():
    ops = []
    # halfGravity.x = q.x * q.z - q.w * q.y
    ops.append(MUL(dst=TMP0, src_a=Q_X, src_b=Q_Z, unit=0))  # q.x * q.z
    ops.append(MUL(dst=TMP1, src_a=Q_W, src_b=Q_Y, unit=1))  # q.w * q.y (parallel)
    ops.append(WAIT(5))  # wait for mul latency
    ops.append(SUB(dst=HG_X, src_a=TMP0, src_b=TMP1))        # subtract
    # halfGravity.y = q.y * q.z + q.w * q.x
    ops.append(MUL(dst=TMP0, src_a=Q_Y, src_b=Q_Z, unit=0))
    ops.append(MUL(dst=TMP1, src_a=Q_W, src_b=Q_X, unit=1))
    ops.append(WAIT(5))
    ops.append(ADD(dst=HG_Y, src_a=TMP0, src_b=TMP1))
    # halfGravity.z = q.w * q.w - 0.5 + q.z * q.z
    ops.append(MUL(dst=TMP0, src_a=Q_W, src_b=Q_W, unit=0))
    ops.append(MUL(dst=TMP1, src_a=Q_Z, src_b=Q_Z, unit=1))
    ops.append(WAIT(5))
    ops.append(SUB(dst=TMP2, src_a=TMP0, src_b=CONST_HALF))   # q.w*q.w - 0.5
    ops.append(WAIT(7))
    ops.append(ADD(dst=HG_Z, src_a=TMP2, src_b=TMP1))         # + q.z*q.z
    return ops
```

### 7.4 Rejection Logic

The acceleration and magnetic rejection logic from the C code is implemented as additional sequencer phases that execute between the feedback computation and the combine phase:

1. Compute `normSquared(halfAccelFeedback)` — 3 muls + 2 adds
2. Compare against `accelerationRejection` threshold — 1 compare
3. Update `accelerationRecoveryTrigger` counter — integer add/sub
4. If rejected, zero out `halfAccelFeedback`
5. Same for magnetometer feedback

This adds ~30 cycles to the total, still well within budget.

---

## 8. Interface Specification

### 8.1 FusionTop — Top-Level Ports

```python
class FusionTop(Elaboratable):
    """Top-level Fusion AHRS FPGA module."""

    def __init__(self, fmt=FPFormat.custom(we=6, wf=13)):
        self.fmt = fmt

        # --- Clock and Reset ---
        # Uses default Amaranth sync domain (100 MHz)

        # --- Sensor Input (active-high valid, FloPoCo format) ---
        self.gyro_x     = Signal(fmt.width)  # Gyroscope X in deg/s
        self.gyro_y     = Signal(fmt.width)  # Gyroscope Y in deg/s
        self.gyro_z     = Signal(fmt.width)  # Gyroscope Z in deg/s
        self.accel_x    = Signal(fmt.width)  # Accelerometer X in g
        self.accel_y    = Signal(fmt.width)  # Accelerometer Y in g
        self.accel_z    = Signal(fmt.width)  # Accelerometer Z in g
        self.mag_x      = Signal(fmt.width)  # Magnetometer X
        self.mag_y      = Signal(fmt.width)  # Magnetometer Y
        self.mag_z      = Signal(fmt.width)  # Magnetometer Z
        self.sample_valid = Signal()         # Pulse high for 1 cycle when new sample ready

        # --- Quaternion Output (FloPoCo format) ---
        self.quat_w     = Signal(fmt.width)
        self.quat_x     = Signal(fmt.width)
        self.quat_y     = Signal(fmt.width)
        self.quat_z     = Signal(fmt.width)
        self.quat_valid = Signal()           # Pulse high when new quaternion ready

        # --- Status ---
        self.busy       = Signal()           # High while processing a sample
        self.initialising = Signal()         # High during init period

        # --- Configuration Bus (optional Wishbone) ---
        self.cfg_addr   = Signal(8)
        self.cfg_wdata  = Signal(fmt.width)
        self.cfg_rdata  = Signal(fmt.width)
        self.cfg_we     = Signal()
        self.cfg_stb    = Signal()
        self.cfg_ack    = Signal()
```

### 8.2 FPPool — Arithmetic Unit Ports

```python
class FPPool(Elaboratable):
    def __init__(self, fmt):
        # Multiplier 0
        self.mul0_a = Signal(fmt.width)
        self.mul0_b = Signal(fmt.width)
        self.mul0_o = Signal(fmt.width)
        self.mul0_start = Signal()
        self.mul0_done  = Signal()
        # Multiplier 1
        self.mul1_a = Signal(fmt.width)
        self.mul1_b = Signal(fmt.width)
        self.mul1_o = Signal(fmt.width)
        self.mul1_start = Signal()
        self.mul1_done  = Signal()
        # Adder (sub via negate input)
        self.add_a = Signal(fmt.width)
        self.add_b = Signal(fmt.width)
        self.add_o = Signal(fmt.width)
        self.add_sub = Signal()  # 1 = subtract
        self.add_start = Signal()
        self.add_done  = Signal()
        # Reciprocal square root
        self.rsqrt_a = Signal(fmt.width)
        self.rsqrt_o = Signal(fmt.width)
        self.rsqrt_start = Signal()
        self.rsqrt_done  = Signal()
```

### 8.3 Sequencer — Control Interface

```python
class Sequencer(Elaboratable):
    def __init__(self, fmt):
        # Inputs
        self.start = Signal()           # Begin processing
        self.sensor_data = [Signal(fmt.width, name=f"sensor_{i}") for i in range(9)]
        # Outputs
        self.done = Signal()            # Processing complete
        self.quat = [Signal(fmt.width, name=f"quat_{i}") for i in range(4)]
        # FPPool interface
        self.fp_pool = ...              # Connected to FPPool ports
        # Register file interface
        self.reg_raddr = Signal(6)
        self.reg_rdata = Signal(fmt.width)
        self.reg_waddr = Signal(6)
        self.reg_wdata = Signal(fmt.width)
        self.reg_we    = Signal()
```

---

## 9. Register Map (Configuration)

Accessible via the configuration bus (Wishbone-lite):

| Address | Name | Type | Default | Description |
|---|---|---|---|---|
| 0x00 | `CTRL` | RW | 0x00 | Control: bit 0 = enable, bit 1 = reset |
| 0x01 | `STATUS` | RO | — | Status: bit 0 = busy, bit 1 = initialising |
| 0x02 | `GAIN` | RW | 0.5 | Complementary filter gain |
| 0x03 | `DELTA_TIME` | RW | 1/20000 | Sample period in seconds |
| 0x04 | `GYRO_RANGE` | RW | 2000.0 | Gyroscope range in deg/s (0 = no limit) |
| 0x05 | `ACCEL_REJECT` | RW | pre-computed | Acceleration rejection threshold (pre-computed from degrees) |
| 0x06 | `MAG_REJECT` | RW | pre-computed | Magnetic rejection threshold |
| 0x07 | `RECOVERY_PERIOD` | RW | 0 | Recovery trigger period in samples |
| 0x08 | `QUAT_W` | RO | — | Output quaternion W |
| 0x09 | `QUAT_X` | RO | — | Output quaternion X |
| 0x0A | `QUAT_Y` | RO | — | Output quaternion Y |
| 0x0B | `QUAT_Z` | RO | — | Output quaternion Z |
| 0x0C | `INIT_GAIN` | RW | 10.0 | Initial gain for ramp-down |
| 0x0D | `INIT_PERIOD` | RW | 60000 | Initialisation period in samples (3s × 20kHz) |
| 0x10–0x18 | `CALIB_ACCEL[0..8]` | RW | Identity | 3×3 accelerometer calibration matrix |
| 0x19–0x21 | `CALIB_GYRO[0..8]` | RW | Identity | 3×3 gyroscope calibration matrix |
| 0x22–0x2A | `CALIB_MAG[0..8]` | RW | Identity | 3×3 magnetometer calibration matrix |
| 0x2B–0x2D | `OFFSET_GYRO[0..2]` | RW | 0 | Gyroscope offset (bias) |

All floating-point registers store values in FloPoCo internal format (22 bits for `we=6, wf=13`).

---

## 10. Timing Analysis

### 10.1 Critical Path

The longest combinatorial path within any single FP operator is inside `FPAdd` (7-cycle pipeline). Since all operators are fully pipelined, the critical path is:

```
Register File Read → MUX to FP unit input → FP unit combinatorial stage 1 → Register
```

At `we=6, wf=13`, the mantissa adder is 14 bits wide — easily meets 100 MHz timing on any modern FPGA.

### 10.2 Throughput Analysis

| Parameter | Value |
|---|---|
| Clock frequency | 100 MHz |
| Sample rate | 20 kHz |
| Cycles per sample | 5000 |
| Processing cycles | ~331 (core) + ~50 (rejection) + ~30 (I/O) ≈ **411** |
| Utilization | 411 / 5000 = **8.2%** |
| Max achievable sample rate | 100 MHz / 411 ≈ **243 kHz** |

### 10.3 Latency

| Stage | Latency |
|---|---|
| Sensor input to processing start | 3 cycles (30 ns) |
| Core processing | ~411 cycles (4.11 µs) |
| Output conversion | 3 cycles (30 ns) |
| **Total input-to-output** | **~417 cycles (4.17 µs)** |

This is well below the 50 µs sample period, providing ample margin.

---

## 11. Resource Estimates

### 11.1 Shared Architecture (Recommended)

Target: Xilinx Artix-7 (xc7a35t) or Lattice ECP5

| Resource | Estimate | Notes |
|---|---|---|
| DSP48 slices | **5–7** | 2× FPMul (1 each) + 1× FPRsqrt (2 for Newton-Raphson) + 1× FPConstMult |
| LUTs | **~2000–3000** | FPAdd (LUT-based), sequencer ROM, register file, muxing |
| Flip-Flops | **~1500–2000** | Pipeline registers, state machine, register file |
| BRAM (18Kb) | **0–1** | Micro-code ROM if > 256 entries; otherwise distributed RAM |
| Fmax | **> 100 MHz** | 14-bit mantissa paths are short |

### 11.2 Parallel Architecture (Alternative)

| Resource | Estimate | Notes |
|---|---|---|
| DSP48 slices | **~40–55** | ~20 FPMul + ~8 FPFMA + 3 FPRsqrt |
| LUTs | **~8000–12000** | Many FPAdd instances, wider muxing |
| Flip-Flops | **~6000–8000** | Deep pipeline registers |
| BRAM (18Kb) | **0** | No ROM needed |
| Fmax | **> 100 MHz** | Same precision |

### 11.3 FPGA Fit Summary

| FPGA | DSPs Available | Shared Fits? | Parallel Fits? |
|---|---|---|---|
| iCE40 UP5K | 8 | ✅ Tight | ❌ |
| Lattice ECP5-25 | 28 | ✅ | ⚠️ Tight |
| Xilinx Artix-7 35T | 90 | ✅ | ✅ |
| Xilinx Artix-7 100T | 240 | ✅ | ✅ |

---

## 12. File Structure

```
fpga/
├── ARCHITECTURE.md              # This document
├── pyproject.toml               # PDM project file
├── src/
│   └── fusion_fpga/
│       ├── __init__.py
│       ├── top.py               # FusionTop — top-level module
│       ├── fp_pool.py           # FPPool — shared FP arithmetic units
│       ├── sequencer.py         # Sequencer FSM + micro-code ROM
│       ├── register_file.py     # RegisterFile — operand/result storage
│       ├── config_bus.py        # ConfigBus — Wishbone-lite register interface
│       ├── sensor_interface.py  # SensorInterface — SPI + Fix2FP conversion
│       ├── output_stage.py      # OutputStage — OutputIEEE + host interface
│       ├── constants.py         # FP format definition, constant values
│       ├── microcode.py         # Micro-code generation from algorithm description
│       └── rejection.py         # Acceleration/magnetic rejection logic
├── tests/
│   ├── conftest.py              # Shared test fixtures
│   ├── test_fp_pool.py          # Unit tests for FP pool
│   ├── test_sequencer.py        # Unit tests for sequencer phases
│   ├── test_register_file.py    # Unit tests for register file
│   ├── test_microcode.py        # Verify micro-code generation
│   ├── test_fusion_core.py      # Integration test: full AHRS pipeline
│   ├── test_golden.py           # Golden model comparison (C vs FPGA)
│   └── test_rejection.py        # Rejection logic tests
├── sim/
│   ├── golden_model.py          # Python reference using C Fusion library
│   ├── generate_test_vectors.py # Generate sensor data + expected quaternions
│   └── compare_results.py       # Compare FPGA sim output vs golden model
└── synth/
    ├── artix7.py                # Artix-7 synthesis script
    ├── ecp5.py                  # ECP5 synthesis script
    └── ice40.py                 # iCE40 synthesis script
```

---

## 13. Testing Strategy

### 13.1 Unit Tests (per module)

Each module is tested independently using Amaranth's built-in simulator:

| Module | Test Strategy |
|---|---|
| `FPPool` | Feed known operands, verify results after latency cycles |
| `RegisterFile` | Read/write all addresses, verify data integrity |
| `Sequencer` | Step through each phase, verify register file contents |
| `ConfigBus` | Write/read configuration registers |
| `SensorInterface` | Inject SPI frames, verify FP conversion |

### 13.2 Integration Tests

**`test_fusion_core.py`** — Full pipeline test:
1. Initialize quaternion to identity `{1, 0, 0, 0}`
2. Feed known sensor data (e.g., stationary with gravity on Z-axis)
3. Run for N samples
4. Verify quaternion converges to expected orientation

### 13.3 Golden Model Comparison

**`test_golden.py`** — Bit-accurate comparison:
1. Run the C Fusion library on a recorded sensor dataset (`sensor_data.csv`)
2. Run the FPGA simulation on the same dataset
3. Compare quaternion outputs sample-by-sample
4. Accept if error < threshold (accounting for reduced precision):
   - For `we=6, wf=13`: max quaternion component error < 2^-12 ≈ 0.00024
   - For `we=8, wf=23`: max error < 2^-22 ≈ 0.00000024

```python
# test_golden.py sketch
import csv
from amaranth.sim import Simulator
from fusion_fpga.top import FusionTop

def test_golden_model():
    dut = FusionTop()
    sim = Simulator(dut)
    sim.add_clock(1e-8)  # 100 MHz

    # Load reference data
    with open("sim/test_vectors.csv") as f:
        reader = csv.reader(f)
        test_data = list(reader)

    async def testbench(ctx):
        for row in test_data:
            gx, gy, gz, ax, ay, az, mx, my, mz = map(float, row[:9])
            expected_qw, expected_qx, expected_qy, expected_qz = map(float, row[9:13])

            # Drive inputs (after Fix2FP conversion)
            ctx.set(dut.sample_valid, 1)
            # ... set sensor values ...
            await ctx.tick()
            ctx.set(dut.sample_valid, 0)

            # Wait for processing
            while not ctx.get(dut.quat_valid):
                await ctx.tick()

            # Compare
            qw = fp_to_float(ctx.get(dut.quat_w))
            assert abs(qw - expected_qw) < 0.001

    sim.add_testbench(testbench)
    with sim.write_vcd("test_golden.vcd"):
        sim.run()
```

### 13.4 Synthesis Verification

1. **Resource check** — Verify DSP/LUT/FF counts match estimates
2. **Timing closure** — Verify Fmax ≥ 100 MHz
3. **Functional test on hardware** — Feed sensor data via SPI, read quaternion output, compare with Python reference

### 13.5 Edge Cases to Test

| Case | Expected Behavior |
|---|---|
| Zero accelerometer | Skip accel feedback (use previous) |
| Zero magnetometer | Skip mag feedback |
| Gyroscope range exceeded | Reset + angular rate recovery |
| NaN/Inf inputs | Graceful handling (FloPoCo exception flags) |
| Identity quaternion init | Correct convergence from rest |
| High angular rate | Stable tracking without divergence |
| Stationary sensor | Quaternion stays at identity (with gravity alignment) |

---

## Appendix A: Operation Count Verification

Detailed operation count from the C source code analysis:

| Function | Multiplies | Adds/Subs | Rsqrt | Notes |
|---|---|---|---|---|
| `HalfGravity` (NWU) | 6 | 5 | 0 | 3 components, 2 mul + 1-2 add each |
| `FusionVectorNormalise` (accel) | 6 | 5 | 1 | normSq: 3 mul + 2 add; scale: 3 mul |
| `Feedback` (accel) | 9 | 5 | 0-1 | cross: 6 mul + 3 sub; cond norm: 0 or 6+1 |
| `FusionVectorCross` (mag) | 6 | 3 | 0 | halfGravity × magnetometer |
| `FusionVectorNormalise` (mag cross) | 6 | 5 | 1 | Same as accel normalize |
| `HalfMagnetic` (NWU) | 6 | 5 | 0 | Same structure as HalfGravity |
| `Feedback` (mag) | 9 | 5 | 0-1 | Same as accel feedback |
| Gyro scale (π/360) | 3 | 0 | 0 | Constant multiply |
| Feedback combine + gain | 3 | 6 | 0 | add feedbacks, scale by gain, add to gyro |
| `QuaternionVectorProduct` | 15 | 12 | 0 | 4 components, each 3 mul + 2-3 add |
| `QuaternionNormalise` | 8 | 7 | 1 | normSq: 4 mul + 3 add; scale: 4 mul |
| deltaTime scale | 3 | 0 | 0 | Scale adjusted gyro by deltaTime |
| Quaternion add | 0 | 4 | 0 | q + dq |
| **Total (worst case)** | **~80-86** | **~62-67** | **3** | |

> Note: The task description estimates ~128 muls / ~85 adds. The difference is because some operations can be merged (e.g., using `FPFMA` for multiply-accumulate patterns) and the worst-case conditional normalize paths. The actual count depends on runtime conditions. The cycle budget accommodates the worst case comfortably.

## Appendix B: Constant Values

Pre-computed constants stored in the register file or as `FPConstMult` coefficients:

| Constant | Value | Usage |
|---|---|---|
| `HALF` | 0.5 | HalfGravity/HalfMagnetic offset |
| `DEG_TO_RAD_HALF` | π/360 ≈ 0.008727 | Gyroscope scaling |
| `INITIAL_GAIN` | 10.0 | Initialisation gain |
| `DEFAULT_GAIN` | 0.5 | Steady-state gain |
| `DELTA_TIME` | 1/20000 = 0.00005 | Sample period |
| `MINUS_ONE` | -1.0 | Sign flip for subtraction |
| `ZERO` | 0.0 | Zero vector |
| `ONE` | 1.0 | Identity quaternion W |
