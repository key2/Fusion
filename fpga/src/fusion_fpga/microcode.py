"""Micro-instruction definitions and program for Fusion FPGA.

Defines the micro-instruction format and the complete microcode program
that implements the AHRS algorithm as a sequence of FP operations dispatched
to the shared :class:`~fusion_fpga.fp_pool.FPPool`.

Each micro-instruction specifies:
- An opcode (which FP unit to use)
- Source register addresses (operand A and B)
- Destination register address (result)
- Flags (subtract mode, negate result, etc.)

The microcode is stored as a Python list and converted to ROM constants
at elaboration time by the :class:`~fusion_fpga.sequencer.Sequencer`.
"""
from __future__ import annotations

import enum
import math
from dataclasses import dataclass, field
from typing import List

from .fp_config import (
    DEFAULT_GAIN,
    DELTA_TIME,
    HALF_DEG_TO_RAD,
    INITIAL_GAIN,
    GAIN_RAMP_STEP_PER_SAMPLE,
)


# ──────────────────────────────────────────────────────────────────────
# Register map (matches register_file.py)
# ──────────────────────────────────────────────────────────────────────

# Quaternion state (persistent across samples)
Q_W, Q_X, Q_Y, Q_Z = 0, 1, 2, 3

# Gyroscope input (calibrated, deg/s)
GX, GY, GZ = 4, 5, 6

# Accelerometer input (calibrated, g)
AX, AY, AZ = 7, 8, 9

# Magnetometer input (calibrated)
MX, MY, MZ = 10, 11, 12

# HalfGravity result
HG_X, HG_Y, HG_Z = 13, 14, 15

# Normalized accelerometer
NA_X, NA_Y, NA_Z = 16, 17, 18

# Accelerometer feedback
AF_X, AF_Y, AF_Z = 19, 20, 21

# Magnetometer cross product (halfGravity × magnetometer)
MC_X, MC_Y, MC_Z = 22, 23, 24

# Normalized mag cross
NMC_X, NMC_Y, NMC_Z = 25, 26, 27

# HalfMagnetic result
HM_X, HM_Y, HM_Z = 28, 29, 30

# Magnetometer feedback
MF_X, MF_Y, MF_Z = 31, 32, 33

# Half gyroscope scaled / adjusted half gyroscope
HGY_X, HGY_Y, HGY_Z = 34, 35, 36
ADJ_X, ADJ_Y, ADJ_Z = 37, 38, 39

# Quaternion delta
DQ_W, DQ_X, DQ_Y, DQ_Z = 40, 41, 42, 43

# Scratch registers
TMP0, TMP1, TMP2, TMP3 = 44, 45, 46, 47

# Number of real registers
NUM_REGS = 48

# ──────────────────────────────────────────────────────────────────────
# Constant IDs — stored in a separate constant table, not in the
# register file.  The sequencer maps these to FP-encoded values.
# ──────────────────────────────────────────────────────────────────────

class ConstID(enum.IntEnum):
    """Indices into the constant table."""
    HALF            = 0   # 0.5
    HALF_DEG_TO_RAD = 1   # π / 360
    DELTA_TIME      = 2   # 1 / sample_rate
    GAIN            = 3   # complementary filter gain (settings.gain)
    ZERO            = 4   # 0.0
    ONE             = 5   # 1.0
    INITIAL_GAIN    = 6   # 10.0 (start of gain ramp)
    GAIN_STEP       = 7   # per-sample gain decrement

NUM_CONSTS = len(ConstID)

# Python float values for each constant (encoded at elaboration time)
CONST_VALUES: dict[ConstID, float] = {
    ConstID.HALF:            0.5,
    ConstID.HALF_DEG_TO_RAD: HALF_DEG_TO_RAD,
    ConstID.DELTA_TIME:      DELTA_TIME,
    ConstID.GAIN:            DEFAULT_GAIN,
    ConstID.ZERO:            0.0,
    ConstID.ONE:             1.0,
    ConstID.INITIAL_GAIN:    INITIAL_GAIN,
    ConstID.GAIN_STEP:       GAIN_RAMP_STEP_PER_SAMPLE,
}


# ──────────────────────────────────────────────────────────────────────
# Opcode enumeration
# ──────────────────────────────────────────────────────────────────────

class Op(enum.IntEnum):
    """Micro-instruction opcodes.

    Each opcode maps to a specific FP unit (or pseudo-operation).
    """
    NOP        = 0   # No operation (1 cycle)
    MUL0       = 1   # Multiply on unit 0: dst = reg[src_a] * reg[src_b]
    MUL1       = 2   # Multiply on unit 1: dst = reg[src_a] * reg[src_b]
    ADD        = 3   # Add: dst = reg[src_a] + reg[src_b]
    SUB        = 4   # Subtract: dst = reg[src_a] - reg[src_b]
    RSQRT      = 5   # Reciprocal sqrt: dst = rsqrt(reg[src_a])
    NEG        = 6   # Negate (combinatorial): dst = -reg[src_a]
    WAIT       = 7   # Wait N cycles (N in src_a field)
    LOAD_CONST = 8   # Load constant: dst = CONST_TABLE[src_a]
    MUL0_CONST = 9   # Multiply reg by constant: dst = reg[src_a] * CONST[src_b]
    MUL1_CONST = 10  # Multiply reg by constant: dst = reg[src_a] * CONST[src_b]
    WRITE_BACK = 11  # Write pending result to register (used after WAIT)
    HALT       = 15  # End of program


# ──────────────────────────────────────────────────────────────────────
# Micro-instruction dataclass
# ──────────────────────────────────────────────────────────────────────

@dataclass(frozen=True)
class MicroInstr:
    """A single micro-instruction.

    Parameters
    ----------
    op : Op
        Opcode selecting the FP unit.
    dst : int
        Destination register address (0–47).
    src_a : int
        Source register A (or constant ID, or wait count).
    src_b : int
        Source register B (or constant ID).
    comment : str
        Human-readable description (not synthesised).
    """
    op: Op = Op.NOP
    dst: int = 0
    src_a: int = 0
    src_b: int = 0
    comment: str = ""

    # Bit-field widths for hardware encoding
    OP_BITS = 4
    REG_BITS = 6   # log2(48) rounded up
    WAIT_BITS = 8  # max wait = 255 cycles

    @property
    def hw_width(self) -> int:
        """Total bit-width of the hardware-encoded instruction."""
        return self.OP_BITS + 3 * self.REG_BITS  # op + dst + src_a + src_b = 22 bits


# ──────────────────────────────────────────────────────────────────────
# Helper constructors
# ──────────────────────────────────────────────────────────────────────

def MUL0(dst: int, a: int, b: int, comment: str = "") -> MicroInstr:
    """Multiply on unit 0: ``dst = reg[a] * reg[b]``."""
    return MicroInstr(Op.MUL0, dst, a, b, comment)

def MUL1(dst: int, a: int, b: int, comment: str = "") -> MicroInstr:
    """Multiply on unit 1: ``dst = reg[a] * reg[b]``."""
    return MicroInstr(Op.MUL1, dst, a, b, comment)

def ADD(dst: int, a: int, b: int, comment: str = "") -> MicroInstr:
    """Add: ``dst = reg[a] + reg[b]``."""
    return MicroInstr(Op.ADD, dst, a, b, comment)

def SUB(dst: int, a: int, b: int, comment: str = "") -> MicroInstr:
    """Subtract: ``dst = reg[a] - reg[b]``."""
    return MicroInstr(Op.SUB, dst, a, b, comment)

def RSQRT(dst: int, a: int, comment: str = "") -> MicroInstr:
    """Reciprocal square root: ``dst = 1/sqrt(reg[a])``."""
    return MicroInstr(Op.RSQRT, dst, a, 0, comment)

def NEG(dst: int, a: int, comment: str = "") -> MicroInstr:
    """Negate: ``dst = -reg[a]`` (combinatorial)."""
    return MicroInstr(Op.NEG, dst, a, 0, comment)

def WAIT(n: int, comment: str = "") -> MicroInstr:
    """Wait *n* clock cycles."""
    return MicroInstr(Op.WAIT, 0, n, 0, comment)

def LOAD_CONST(dst: int, const_id: int, comment: str = "") -> MicroInstr:
    """Load constant into register: ``dst = CONST_TABLE[const_id]``."""
    return MicroInstr(Op.LOAD_CONST, dst, const_id, 0, comment)

def MUL0_CONST(dst: int, a: int, const_id: int, comment: str = "") -> MicroInstr:
    """Multiply register by constant on unit 0: ``dst = reg[a] * CONST[const_id]``."""
    return MicroInstr(Op.MUL0_CONST, dst, a, const_id, comment)

def MUL1_CONST(dst: int, a: int, const_id: int, comment: str = "") -> MicroInstr:
    """Multiply register by constant on unit 1: ``dst = reg[a] * CONST[const_id]``."""
    return MicroInstr(Op.MUL1_CONST, dst, a, const_id, comment)

def HALT(comment: str = "") -> MicroInstr:
    """End of program."""
    return MicroInstr(Op.HALT, 0, 0, 0, comment)

def NOP(comment: str = "") -> MicroInstr:
    """No operation (1 cycle)."""
    return MicroInstr(Op.NOP, 0, 0, 0, comment)


# ──────────────────────────────────────────────────────────────────────
# Latency constants (must match FPPool)
# ──────────────────────────────────────────────────────────────────────

MUL_LATENCY   = 5
ADD_LATENCY   = 7
RSQRT_LATENCY = 6


# ──────────────────────────────────────────────────────────────────────
# Microcode program generation
# ──────────────────────────────────────────────────────────────────────

def _phase1_half_gravity() -> List[MicroInstr]:
    """Phase 1: HalfGravity from quaternion (NWU convention).

    From FusionAhrs.c HalfGravity() NWU case::

        halfGravity.x = qx*qz - qw*qy
        halfGravity.y = qy*qz + qw*qx
        halfGravity.z = qw*qw - 0.5 + qz*qz
    """
    ops: List[MicroInstr] = []

    # --- halfGravity.x = qx*qz - qw*qy ---
    ops.append(MUL0(TMP0, Q_X, Q_Z, "tmp0 = qx*qz"))
    ops.append(MUL1(TMP1, Q_W, Q_Y, "tmp1 = qw*qy (parallel)"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(SUB(HG_X, TMP0, TMP1, "hg.x = qx*qz - qw*qy"))

    # --- halfGravity.y = qy*qz + qw*qx ---
    ops.append(MUL0(TMP0, Q_Y, Q_Z, "tmp0 = qy*qz"))
    ops.append(MUL1(TMP1, Q_W, Q_X, "tmp1 = qw*qx (parallel)"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(ADD(HG_Y, TMP0, TMP1, "hg.y = qy*qz + qw*qx"))

    # --- halfGravity.z = qw*qw - 0.5 + qz*qz ---
    # Load 0.5 constant into TMP2
    ops.append(LOAD_CONST(TMP2, ConstID.HALF, "tmp2 = 0.5"))
    ops.append(MUL0(TMP0, Q_W, Q_W, "tmp0 = qw*qw"))
    ops.append(MUL1(TMP1, Q_Z, Q_Z, "tmp1 = qz*qz (parallel)"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(SUB(TMP3, TMP0, TMP2, "tmp3 = qw*qw - 0.5"))
    ops.append(WAIT(ADD_LATENCY, "wait for SUB"))
    ops.append(ADD(HG_Z, TMP3, TMP1, "hg.z = (qw*qw - 0.5) + qz*qz"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))

    return ops


def _phase2_accel_normalize() -> List[MicroInstr]:
    """Phase 2: Normalize accelerometer.

    ::

        normSq = ax*ax + ay*ay + az*az
        invNorm = rsqrt(normSq)
        na = accel * invNorm
    """
    ops: List[MicroInstr] = []

    # normSq = ax*ax + ay*ay + az*az
    ops.append(MUL0(TMP0, AX, AX, "tmp0 = ax*ax"))
    ops.append(MUL1(TMP1, AY, AY, "tmp1 = ay*ay"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(ADD(TMP2, TMP0, TMP1, "tmp2 = ax*ax + ay*ay"))
    # Start az*az while waiting for add
    ops.append(MUL0(TMP0, AZ, AZ, "tmp0 = az*az"))
    ops.append(WAIT(ADD_LATENCY - 1, "wait for ADD (remaining)"))
    # Now tmp2 is ready, and tmp0 (az*az) finished earlier
    ops.append(ADD(TMP2, TMP2, TMP0, "tmp2 = normSq"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))

    # invNorm = rsqrt(normSq)
    ops.append(RSQRT(TMP3, TMP2, "tmp3 = rsqrt(normSq)"))
    ops.append(WAIT(RSQRT_LATENCY, "wait for RSQRT"))

    # na = accel * invNorm
    ops.append(MUL0(NA_X, AX, TMP3, "na.x = ax * invNorm"))
    ops.append(MUL1(NA_Y, AY, TMP3, "na.y = ay * invNorm"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(MUL0(NA_Z, AZ, TMP3, "na.z = az * invNorm"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))

    return ops


def _phase3_accel_feedback() -> List[MicroInstr]:
    """Phase 3: Accelerometer feedback = cross(normalizedAccel, halfGravity).

    From FusionMath.h FusionVectorCross::

        cross.x = a.y*b.z - a.z*b.y
        cross.y = a.z*b.x - a.x*b.z
        cross.z = a.x*b.y - a.y*b.x

    Here sensor=normalizedAccel (NA), reference=halfGravity (HG).

    The Feedback() function also checks dot(sensor, reference) < 0 and
    normalizes if so.  For the simplified first implementation, we skip
    the conditional normalize (assume dot >= 0, which is the common case
    for small errors).
    """
    ops: List[MicroInstr] = []

    # af.x = na.y*hg.z - na.z*hg.y
    ops.append(MUL0(TMP0, NA_Y, HG_Z, "tmp0 = na.y*hg.z"))
    ops.append(MUL1(TMP1, NA_Z, HG_Y, "tmp1 = na.z*hg.y"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(SUB(AF_X, TMP0, TMP1, "af.x = na.y*hg.z - na.z*hg.y"))

    # af.y = na.z*hg.x - na.x*hg.z
    ops.append(MUL0(TMP0, NA_Z, HG_X, "tmp0 = na.z*hg.x"))
    ops.append(MUL1(TMP1, NA_X, HG_Z, "tmp1 = na.x*hg.z"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(SUB(AF_Y, TMP0, TMP1, "af.y = na.z*hg.x - na.x*hg.z"))

    # af.z = na.x*hg.y - na.y*hg.x
    ops.append(MUL0(TMP0, NA_X, HG_Y, "tmp0 = na.x*hg.y"))
    ops.append(MUL1(TMP1, NA_Y, HG_X, "tmp1 = na.y*hg.x"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(SUB(AF_Z, TMP0, TMP1, "af.z = na.x*hg.y - na.y*hg.x"))
    ops.append(WAIT(ADD_LATENCY, "wait for SUB"))

    return ops


def _phase4_half_magnetic() -> List[MicroInstr]:
    """Phase 4: HalfMagnetic from quaternion (NWU convention).

    From FusionAhrs.c HalfMagnetic() NWU case::

        halfMagnetic.x = qx*qy + qw*qz
        halfMagnetic.y = qw*qw - 0.5 + qy*qy
        halfMagnetic.z = qy*qz - qw*qx
    """
    ops: List[MicroInstr] = []

    # --- halfMagnetic.x = qx*qy + qw*qz ---
    ops.append(MUL0(TMP0, Q_X, Q_Y, "tmp0 = qx*qy"))
    ops.append(MUL1(TMP1, Q_W, Q_Z, "tmp1 = qw*qz"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(ADD(HM_X, TMP0, TMP1, "hm.x = qx*qy + qw*qz"))

    # --- halfMagnetic.y = qw*qw - 0.5 + qy*qy ---
    ops.append(LOAD_CONST(TMP2, ConstID.HALF, "tmp2 = 0.5"))
    ops.append(MUL0(TMP0, Q_W, Q_W, "tmp0 = qw*qw"))
    ops.append(MUL1(TMP1, Q_Y, Q_Y, "tmp1 = qy*qy"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(SUB(TMP3, TMP0, TMP2, "tmp3 = qw*qw - 0.5"))
    ops.append(WAIT(ADD_LATENCY, "wait for SUB"))
    ops.append(ADD(HM_Y, TMP3, TMP1, "hm.y = (qw*qw - 0.5) + qy*qy"))

    # --- halfMagnetic.z = qy*qz - qw*qx ---
    ops.append(MUL0(TMP0, Q_Y, Q_Z, "tmp0 = qy*qz"))
    ops.append(MUL1(TMP1, Q_W, Q_X, "tmp1 = qw*qx"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(SUB(HM_Z, TMP0, TMP1, "hm.z = qy*qz - qw*qx"))
    ops.append(WAIT(ADD_LATENCY, "wait for SUB"))

    return ops


def _phase5_mag_cross_normalize() -> List[MicroInstr]:
    """Phase 5: Cross product halfGravity × magnetometer, then normalize.

    From FusionAhrs.c line 177::

        FusionVectorNormalise(FusionVectorCross(halfGravity, magnetometer))

    Cross product::

        mc.x = hg.y*mz - hg.z*my
        mc.y = hg.z*mx - hg.x*mz
        mc.z = hg.x*my - hg.y*mx

    Then normalize::

        normSq = mc.x*mc.x + mc.y*mc.y + mc.z*mc.z
        invNorm = rsqrt(normSq)
        nmc = mc * invNorm
    """
    ops: List[MicroInstr] = []

    # --- Cross product ---
    # mc.x = hg.y*mz - hg.z*my
    ops.append(MUL0(TMP0, HG_Y, MZ, "tmp0 = hg.y*mz"))
    ops.append(MUL1(TMP1, HG_Z, MY, "tmp1 = hg.z*my"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(SUB(MC_X, TMP0, TMP1, "mc.x = hg.y*mz - hg.z*my"))

    # mc.y = hg.z*mx - hg.x*mz
    ops.append(MUL0(TMP0, HG_Z, MX, "tmp0 = hg.z*mx"))
    ops.append(MUL1(TMP1, HG_X, MZ, "tmp1 = hg.x*mz"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(SUB(MC_Y, TMP0, TMP1, "mc.y = hg.z*mx - hg.x*mz"))

    # mc.z = hg.x*my - hg.y*mx
    ops.append(MUL0(TMP0, HG_X, MY, "tmp0 = hg.x*my"))
    ops.append(MUL1(TMP1, HG_Y, MX, "tmp1 = hg.y*mx"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(SUB(MC_Z, TMP0, TMP1, "mc.z = hg.x*my - hg.y*mx"))
    ops.append(WAIT(ADD_LATENCY, "wait for SUB"))

    # --- Normalize ---
    # normSq = mc.x*mc.x + mc.y*mc.y + mc.z*mc.z
    ops.append(MUL0(TMP0, MC_X, MC_X, "tmp0 = mc.x*mc.x"))
    ops.append(MUL1(TMP1, MC_Y, MC_Y, "tmp1 = mc.y*mc.y"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(ADD(TMP2, TMP0, TMP1, "tmp2 = mc.x² + mc.y²"))
    ops.append(MUL0(TMP0, MC_Z, MC_Z, "tmp0 = mc.z*mc.z"))
    ops.append(WAIT(ADD_LATENCY - 1, "wait for ADD (remaining)"))
    ops.append(ADD(TMP2, TMP2, TMP0, "tmp2 = normSq"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))

    # invNorm = rsqrt(normSq)
    ops.append(RSQRT(TMP3, TMP2, "tmp3 = rsqrt(normSq)"))
    ops.append(WAIT(RSQRT_LATENCY, "wait for RSQRT"))

    # nmc = mc * invNorm
    ops.append(MUL0(NMC_X, MC_X, TMP3, "nmc.x = mc.x * invNorm"))
    ops.append(MUL1(NMC_Y, MC_Y, TMP3, "nmc.y = mc.y * invNorm"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(MUL0(NMC_Z, MC_Z, TMP3, "nmc.z = mc.z * invNorm"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))

    return ops


def _phase6_mag_feedback() -> List[MicroInstr]:
    """Phase 6: Magnetometer feedback = cross(normalizedMagCross, halfMagnetic).

    ::

        mf.x = nmc.y*hm.z - nmc.z*hm.y
        mf.y = nmc.z*hm.x - nmc.x*hm.z
        mf.z = nmc.x*hm.y - nmc.y*hm.x
    """
    ops: List[MicroInstr] = []

    # mf.x = nmc.y*hm.z - nmc.z*hm.y
    ops.append(MUL0(TMP0, NMC_Y, HM_Z, "tmp0 = nmc.y*hm.z"))
    ops.append(MUL1(TMP1, NMC_Z, HM_Y, "tmp1 = nmc.z*hm.y"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(SUB(MF_X, TMP0, TMP1, "mf.x = nmc.y*hm.z - nmc.z*hm.y"))

    # mf.y = nmc.z*hm.x - nmc.x*hm.z
    ops.append(MUL0(TMP0, NMC_Z, HM_X, "tmp0 = nmc.z*hm.x"))
    ops.append(MUL1(TMP1, NMC_X, HM_Z, "tmp1 = nmc.x*hm.z"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(SUB(MF_Y, TMP0, TMP1, "mf.y = nmc.z*hm.x - nmc.x*hm.z"))

    # mf.z = nmc.x*hm.y - nmc.y*hm.x
    ops.append(MUL0(TMP0, NMC_X, HM_Y, "tmp0 = nmc.x*hm.y"))
    ops.append(MUL1(TMP1, NMC_Y, HM_X, "tmp1 = nmc.y*hm.x"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(SUB(MF_Z, TMP0, TMP1, "mf.z = nmc.x*hm.y - nmc.y*hm.x"))
    ops.append(WAIT(ADD_LATENCY, "wait for SUB"))

    return ops


def _phase7_gyro_scale_combine() -> List[MicroInstr]:
    """Phase 7: Scale gyroscope and combine with feedback.

    From FusionAhrs.c::

        halfGyroscope = gyroscope * deg_to_rad(0.5)  // = gyro * (π/360)
        totalFeedback = halfAccelFB + halfMagFB
        scaledFeedback = totalFeedback * gain
        adjustedHalfGyro = halfGyro + scaledFeedback
    """
    ops: List[MicroInstr] = []

    # --- Scale gyroscope by HALF_DEG_TO_RAD ---
    # hgy = gyro * HALF_DEG_TO_RAD
    # Load constant into TMP2
    ops.append(LOAD_CONST(TMP2, ConstID.HALF_DEG_TO_RAD, "tmp2 = HALF_DEG_TO_RAD"))
    ops.append(MUL0(HGY_X, GX, TMP2, "hgy.x = gx * HALF_DEG_TO_RAD"))
    ops.append(MUL1(HGY_Y, GY, TMP2, "hgy.y = gy * HALF_DEG_TO_RAD"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(MUL0(HGY_Z, GZ, TMP2, "hgy.z = gz * HALF_DEG_TO_RAD"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))

    # --- Total feedback = accelFeedback + magFeedback ---
    ops.append(ADD(TMP0, AF_X, MF_X, "tmp0 = af.x + mf.x"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))
    # Scale by gain
    ops.append(LOAD_CONST(TMP2, ConstID.GAIN, "tmp2 = gain"))
    ops.append(MUL0(TMP0, TMP0, TMP2, "tmp0 = totalFB.x * gain"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    # adjusted.x = hgy.x + scaled.x
    ops.append(ADD(ADJ_X, HGY_X, TMP0, "adj.x = hgy.x + scaledFB.x"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))

    # Y component
    ops.append(ADD(TMP0, AF_Y, MF_Y, "tmp0 = af.y + mf.y"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))
    ops.append(MUL0(TMP0, TMP0, TMP2, "tmp0 = totalFB.y * gain"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(ADD(ADJ_Y, HGY_Y, TMP0, "adj.y = hgy.y + scaledFB.y"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))

    # Z component
    ops.append(ADD(TMP0, AF_Z, MF_Z, "tmp0 = af.z + mf.z"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))
    ops.append(MUL0(TMP0, TMP0, TMP2, "tmp0 = totalFB.z * gain"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(ADD(ADJ_Z, HGY_Z, TMP0, "adj.z = hgy.z + scaledFB.z"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))

    return ops


def _phase8_quat_integrate() -> List[MicroInstr]:
    """Phase 8: Quaternion integration.

    From FusionAhrs.c::

        v = adjustedHalfGyro * deltaTime
        dq = QuaternionVectorProduct(q, v)
        q_new = q + dq

    QuaternionVectorProduct(q, v) where v is treated as quaternion (0, vx, vy, vz)::

        dq.w = -qx*vx - qy*vy - qz*vz
        dq.x =  qw*vx + qy*vz - qz*vy
        dq.y =  qw*vy - qx*vz + qz*vx
        dq.z =  qw*vz + qx*vy - qy*vx
    """
    ops: List[MicroInstr] = []

    # --- Scale adjusted half gyro by deltaTime ---
    ops.append(LOAD_CONST(TMP2, ConstID.DELTA_TIME, "tmp2 = deltaTime"))
    ops.append(MUL0(ADJ_X, ADJ_X, TMP2, "adj.x *= deltaTime"))
    ops.append(MUL1(ADJ_Y, ADJ_Y, TMP2, "adj.y *= deltaTime"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(MUL0(ADJ_Z, ADJ_Z, TMP2, "adj.z *= deltaTime"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))

    # --- dq.w = -(qx*vx + qy*vy + qz*vz) ---
    # Compute qx*vx and qy*vy in parallel
    ops.append(MUL0(TMP0, Q_X, ADJ_X, "tmp0 = qx*vx"))
    ops.append(MUL1(TMP1, Q_Y, ADJ_Y, "tmp1 = qy*vy"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(ADD(TMP0, TMP0, TMP1, "tmp0 = qx*vx + qy*vy"))
    # Compute qz*vz while waiting
    ops.append(MUL0(TMP1, Q_Z, ADJ_Z, "tmp1 = qz*vz"))
    ops.append(WAIT(ADD_LATENCY - 1, "wait for ADD (remaining)"))
    ops.append(ADD(TMP0, TMP0, TMP1, "tmp0 = qx*vx + qy*vy + qz*vz"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))
    ops.append(NEG(DQ_W, TMP0, "dq.w = -(qx*vx + qy*vy + qz*vz)"))

    # --- dq.x = qw*vx + qy*vz - qz*vy ---
    ops.append(MUL0(TMP0, Q_W, ADJ_X, "tmp0 = qw*vx"))
    ops.append(MUL1(TMP1, Q_Y, ADJ_Z, "tmp1 = qy*vz"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(ADD(TMP0, TMP0, TMP1, "tmp0 = qw*vx + qy*vz"))
    ops.append(MUL0(TMP1, Q_Z, ADJ_Y, "tmp1 = qz*vy"))
    ops.append(WAIT(ADD_LATENCY - 1, "wait for ADD (remaining)"))
    ops.append(SUB(DQ_X, TMP0, TMP1, "dq.x = qw*vx + qy*vz - qz*vy"))
    ops.append(WAIT(ADD_LATENCY, "wait for SUB"))

    # --- dq.y = qw*vy - qx*vz + qz*vx ---
    ops.append(MUL0(TMP0, Q_W, ADJ_Y, "tmp0 = qw*vy"))
    ops.append(MUL1(TMP1, Q_X, ADJ_Z, "tmp1 = qx*vz"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(SUB(TMP0, TMP0, TMP1, "tmp0 = qw*vy - qx*vz"))
    ops.append(MUL0(TMP1, Q_Z, ADJ_X, "tmp1 = qz*vx"))
    ops.append(WAIT(ADD_LATENCY - 1, "wait for SUB (remaining)"))
    ops.append(ADD(DQ_Y, TMP0, TMP1, "dq.y = qw*vy - qx*vz + qz*vx"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))

    # --- dq.z = qw*vz + qx*vy - qy*vx ---
    ops.append(MUL0(TMP0, Q_W, ADJ_Z, "tmp0 = qw*vz"))
    ops.append(MUL1(TMP1, Q_X, ADJ_Y, "tmp1 = qx*vy"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(ADD(TMP0, TMP0, TMP1, "tmp0 = qw*vz + qx*vy"))
    ops.append(MUL0(TMP1, Q_Y, ADJ_X, "tmp1 = qy*vx"))
    ops.append(WAIT(ADD_LATENCY - 1, "wait for ADD (remaining)"))
    ops.append(SUB(DQ_Z, TMP0, TMP1, "dq.z = qw*vz + qx*vy - qy*vx"))
    ops.append(WAIT(ADD_LATENCY, "wait for SUB"))

    return ops


def _phase9_quat_update() -> List[MicroInstr]:
    """Phase 9: Quaternion update: q_new = q + dq.

    Uses the adder for each component sequentially.
    We write results to TMP registers first, then copy back to Q registers
    to avoid read-after-write hazards.
    """
    ops: List[MicroInstr] = []

    # q_new.w = q.w + dq.w
    ops.append(ADD(TMP0, Q_W, DQ_W, "tmp0 = qw + dq.w"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))
    # q_new.x = q.x + dq.x
    ops.append(ADD(TMP1, Q_X, DQ_X, "tmp1 = qx + dq.x"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))
    # q_new.y = q.y + dq.y
    ops.append(ADD(TMP2, Q_Y, DQ_Y, "tmp2 = qy + dq.y"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))
    # q_new.z = q.z + dq.z
    ops.append(ADD(TMP3, Q_Z, DQ_Z, "tmp3 = qz + dq.z"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))

    # Phase 10 uses TMP0-TMP3 directly as the new quaternion.
    # No copy needed — DQ registers are reused as scratch in phase 10.

    return ops


def _phase10_quat_normalize() -> List[MicroInstr]:
    """Phase 10: Quaternion normalization.

    After phase 9, the new quaternion is in TMP0-TMP3::

        normSq = w*w + x*x + y*y + z*z
        invNorm = rsqrt(normSq)
        q = q_new * invNorm
    """
    ops: List[MicroInstr] = []

    # normSq = w*w + x*x + y*y + z*z
    ops.append(MUL0(DQ_W, TMP0, TMP0, "dq.w = w*w"))
    ops.append(MUL1(DQ_X, TMP1, TMP1, "dq.x = x*x"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(ADD(DQ_W, DQ_W, DQ_X, "dq.w = w*w + x*x"))
    ops.append(MUL0(DQ_X, TMP2, TMP2, "dq.x = y*y"))
    ops.append(MUL1(DQ_Y, TMP3, TMP3, "dq.y = z*z"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(ADD(DQ_X, DQ_X, DQ_Y, "dq.x = y*y + z*z"))
    # Wait for both adds
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))
    ops.append(ADD(DQ_W, DQ_W, DQ_X, "dq.w = normSq"))
    ops.append(WAIT(ADD_LATENCY, "wait for ADD"))

    # invNorm = rsqrt(normSq)
    ops.append(RSQRT(DQ_X, DQ_W, "dq.x = rsqrt(normSq)"))
    ops.append(WAIT(RSQRT_LATENCY, "wait for RSQRT"))

    # q = q_new * invNorm  (write directly to Q registers)
    ops.append(MUL0(Q_W, TMP0, DQ_X, "q.w = new_w * invNorm"))
    ops.append(MUL1(Q_X, TMP1, DQ_X, "q.x = new_x * invNorm"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))
    ops.append(MUL0(Q_Y, TMP2, DQ_X, "q.y = new_y * invNorm"))
    ops.append(MUL1(Q_Z, TMP3, DQ_X, "q.z = new_z * invNorm"))
    ops.append(WAIT(MUL_LATENCY, "wait for MUL"))

    return ops


# ──────────────────────────────────────────────────────────────────────
# Complete microcode program
# ──────────────────────────────────────────────────────────────────────

def build_microcode() -> List[MicroInstr]:
    """Build the complete AHRS microcode program.

    Returns a flat list of :class:`MicroInstr` representing the full
    ``FusionAhrsUpdate()`` algorithm for the NWU convention.
    """
    program: List[MicroInstr] = []

    program.extend(_phase1_half_gravity())
    program.extend(_phase2_accel_normalize())
    program.extend(_phase3_accel_feedback())
    program.extend(_phase4_half_magnetic())
    program.extend(_phase5_mag_cross_normalize())
    program.extend(_phase6_mag_feedback())
    program.extend(_phase7_gyro_scale_combine())
    program.extend(_phase8_quat_integrate())
    program.extend(_phase9_quat_update())
    program.extend(_phase10_quat_normalize())
    program.append(HALT("end of AHRS update"))

    return program


def build_half_gravity_only() -> List[MicroInstr]:
    """Build a minimal microcode program that only computes HalfGravity.

    Useful for testing the sequencer with a small program.
    """
    program: List[MicroInstr] = []
    program.extend(_phase1_half_gravity())
    program.append(HALT("end of HalfGravity"))
    return program


# Pre-built program (module-level constant)
AHRS_MICROCODE = build_microcode()
HALF_GRAVITY_MICROCODE = build_half_gravity_only()
