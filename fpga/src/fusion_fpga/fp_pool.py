"""Shared floating-point arithmetic units pool for Fusion FPGA.

Instantiates the shared FP arithmetic units and provides a multiplexed
interface.  The sequencer selects which operation to perform and routes
operands/results.

Units instantiated
------------------
- 2× :class:`~amaranth_fp.operators.fp_mul.FPMul` (latency 5)
- 1× :class:`~amaranth_fp.operators.fp_add.FPAdd` (latency 7)
- 1× :class:`~amaranth_fp.functions.math.fp_rsqrt.FPRsqrt` (latency 6)
- 1× :class:`~amaranth_fp.operators.fp_abs.FPAbs` (latency 1)
- 1× :class:`~amaranth_fp.operators.fp_cmp.FPComparator` (latency 2)

Subtraction is implemented by flipping the sign bit of operand B before
feeding it to the adder.
"""
from __future__ import annotations

from amaranth import *

from amaranth_fp.format import FPFormat
from amaranth_fp.operators.fp_mul import FPMul
from amaranth_fp.operators.fp_add import FPAdd
from amaranth_fp.functions.math.fp_rsqrt import FPRsqrt
from amaranth_fp.operators.fp_abs import FPAbs
from amaranth_fp.operators.fp_cmp import FPComparator

from .fp_config import FP_FMT


class FPPool(Elaboratable):
    """Shared pool of floating-point arithmetic units.

    The sequencer drives the input ports and reads results after the
    appropriate latency.  Pipeline counters track when each unit's
    output is valid.

    Parameters
    ----------
    fmt : :class:`~amaranth_fp.format.FPFormat`, optional
        Floating-point format.  Defaults to :data:`FP_FMT`.

    Attributes (multiplier 0)
    -------------------------
    mul0_a, mul0_b : Signal(fmt.width), in
    mul0_o : Signal(fmt.width), out
    mul0_start : Signal, in
    mul0_done : Signal, out

    Attributes (multiplier 1)
    -------------------------
    mul1_a, mul1_b : Signal(fmt.width), in
    mul1_o : Signal(fmt.width), out
    mul1_start : Signal, in
    mul1_done : Signal, out

    Attributes (adder / subtractor)
    -------------------------------
    add_a, add_b : Signal(fmt.width), in
    add_o : Signal(fmt.width), out
    add_sub : Signal, in
        When high, negate ``add_b`` (subtract mode).
    add_start : Signal, in
    add_done : Signal, out

    Attributes (reciprocal square root)
    ------------------------------------
    rsqrt_a : Signal(fmt.width), in
    rsqrt_o : Signal(fmt.width), out
    rsqrt_start : Signal, in
    rsqrt_done : Signal, out

    Attributes (absolute value)
    ---------------------------
    abs_a : Signal(fmt.width), in
    abs_o : Signal(fmt.width), out
    abs_start : Signal, in
    abs_done : Signal, out

    Attributes (comparator)
    -----------------------
    cmp_a, cmp_b : Signal(fmt.width), in
    cmp_lt, cmp_eq, cmp_gt, cmp_unordered : Signal, out
    cmp_start : Signal, in
    cmp_done : Signal, out

    Attributes (negation — combinatorial)
    --------------------------------------
    neg_a : Signal(fmt.width), in
    neg_o : Signal(fmt.width), out
    """

    # Latencies of each unit (in clock cycles)
    MUL_LATENCY = 5
    ADD_LATENCY = 7
    RSQRT_LATENCY = 6
    ABS_LATENCY = 1
    CMP_LATENCY = 2

    def __init__(self, fmt: FPFormat | None = None):
        self.fmt = fmt or FP_FMT
        w = self.fmt.width

        # --- Multiplier 0 ---
        self.mul0_a = Signal(w, name="mul0_a")
        self.mul0_b = Signal(w, name="mul0_b")
        self.mul0_o = Signal(w, name="mul0_o")
        self.mul0_start = Signal(name="mul0_start")
        self.mul0_done = Signal(name="mul0_done")

        # --- Multiplier 1 ---
        self.mul1_a = Signal(w, name="mul1_a")
        self.mul1_b = Signal(w, name="mul1_b")
        self.mul1_o = Signal(w, name="mul1_o")
        self.mul1_start = Signal(name="mul1_start")
        self.mul1_done = Signal(name="mul1_done")

        # --- Adder (sub via sign flip) ---
        self.add_a = Signal(w, name="add_a")
        self.add_b = Signal(w, name="add_b")
        self.add_o = Signal(w, name="add_o")
        self.add_sub = Signal(name="add_sub")
        self.add_start = Signal(name="add_start")
        self.add_done = Signal(name="add_done")

        # --- Reciprocal square root ---
        self.rsqrt_a = Signal(w, name="rsqrt_a")
        self.rsqrt_o = Signal(w, name="rsqrt_o")
        self.rsqrt_start = Signal(name="rsqrt_start")
        self.rsqrt_done = Signal(name="rsqrt_done")

        # --- Absolute value ---
        self.abs_a = Signal(w, name="abs_a")
        self.abs_o = Signal(w, name="abs_o")
        self.abs_start = Signal(name="abs_start")
        self.abs_done = Signal(name="abs_done")

        # --- Comparator ---
        self.cmp_a = Signal(w, name="cmp_a")
        self.cmp_b = Signal(w, name="cmp_b")
        self.cmp_lt = Signal(name="cmp_lt")
        self.cmp_eq = Signal(name="cmp_eq")
        self.cmp_gt = Signal(name="cmp_gt")
        self.cmp_unordered = Signal(name="cmp_unordered")
        self.cmp_start = Signal(name="cmp_start")
        self.cmp_done = Signal(name="cmp_done")

        # --- Negation (combinatorial, no latency) ---
        self.neg_a = Signal(w, name="neg_a")
        self.neg_o = Signal(w, name="neg_o")

    def elaborate(self, platform) -> Module:
        m = Module()
        fmt = self.fmt
        we = fmt.we
        wf = fmt.wf
        w = fmt.width
        sign_pos = wf + we  # position of sign bit in FloPoCo format

        # ==================================================================
        # Instantiate FP units
        # ==================================================================
        m.submodules.mul0 = mul0 = FPMul(fmt)
        m.submodules.mul1 = mul1 = FPMul(fmt)
        m.submodules.add0 = add0 = FPAdd(fmt)
        m.submodules.rsqrt0 = rsqrt0 = FPRsqrt(fmt)
        m.submodules.abs0 = abs0 = FPAbs(fmt)
        m.submodules.cmp0 = cmp0 = FPComparator(fmt)

        # ==================================================================
        # Wire multiplier 0
        # ==================================================================
        m.d.comb += [
            mul0.a.eq(self.mul0_a),
            mul0.b.eq(self.mul0_b),
            self.mul0_o.eq(mul0.o),
        ]

        # ==================================================================
        # Wire multiplier 1
        # ==================================================================
        m.d.comb += [
            mul1.a.eq(self.mul1_a),
            mul1.b.eq(self.mul1_b),
            self.mul1_o.eq(mul1.o),
        ]

        # ==================================================================
        # Wire adder with optional subtraction (sign flip on B)
        # ==================================================================
        # Subtraction: flip the sign bit of operand B.
        # FloPoCo format: [exc(2)] [sign(1)] [exp(we)] [frac(wf)]
        # sign bit is at position (wf + we).
        add_b_effective = Signal(w, name="add_b_effective")
        with m.If(self.add_sub):
            # Flip sign bit of B
            m.d.comb += [
                add_b_effective[:sign_pos].eq(self.add_b[:sign_pos]),
                add_b_effective[sign_pos].eq(~self.add_b[sign_pos]),
                add_b_effective[sign_pos + 1:].eq(self.add_b[sign_pos + 1:]),
            ]
        with m.Else():
            m.d.comb += add_b_effective.eq(self.add_b)

        m.d.comb += [
            add0.a.eq(self.add_a),
            add0.b.eq(add_b_effective),
            self.add_o.eq(add0.o),
        ]

        # ==================================================================
        # Wire reciprocal square root
        # ==================================================================
        m.d.comb += [
            rsqrt0.a.eq(self.rsqrt_a),
            self.rsqrt_o.eq(rsqrt0.o),
        ]

        # ==================================================================
        # Wire absolute value
        # ==================================================================
        m.d.comb += [
            abs0.a.eq(self.abs_a),
            self.abs_o.eq(abs0.o),
        ]

        # ==================================================================
        # Wire comparator
        # ==================================================================
        m.d.comb += [
            cmp0.a.eq(self.cmp_a),
            cmp0.b.eq(self.cmp_b),
            self.cmp_lt.eq(cmp0.lt),
            self.cmp_eq.eq(cmp0.eq),
            self.cmp_gt.eq(cmp0.gt),
            self.cmp_unordered.eq(cmp0.unordered),
        ]

        # ==================================================================
        # Negation (combinatorial — flip sign bit)
        # ==================================================================
        m.d.comb += [
            self.neg_o[:sign_pos].eq(self.neg_a[:sign_pos]),
            self.neg_o[sign_pos].eq(~self.neg_a[sign_pos]),
            self.neg_o[sign_pos + 1:].eq(self.neg_a[sign_pos + 1:]),
        ]

        # ==================================================================
        # Pipeline latency counters
        # ==================================================================
        # Each counter counts down from the unit's latency to 0.
        # When it reaches 0, the *_done signal is asserted for one cycle.

        mul0_ctr = Signal(range(self.MUL_LATENCY + 1), name="mul0_ctr")
        mul1_ctr = Signal(range(self.MUL_LATENCY + 1), name="mul1_ctr")
        add_ctr = Signal(range(self.ADD_LATENCY + 1), name="add_ctr")
        rsqrt_ctr = Signal(range(self.RSQRT_LATENCY + 1), name="rsqrt_ctr")
        abs_ctr = Signal(range(self.ABS_LATENCY + 1), name="abs_ctr")
        cmp_ctr = Signal(range(self.CMP_LATENCY + 1), name="cmp_ctr")

        # Helper: build a countdown + done pulse for each unit.
        for ctr, start, done, latency in [
            (mul0_ctr, self.mul0_start, self.mul0_done, self.MUL_LATENCY),
            (mul1_ctr, self.mul1_start, self.mul1_done, self.MUL_LATENCY),
            (add_ctr, self.add_start, self.add_done, self.ADD_LATENCY),
            (rsqrt_ctr, self.rsqrt_start, self.rsqrt_done, self.RSQRT_LATENCY),
            (abs_ctr, self.abs_start, self.abs_done, self.ABS_LATENCY),
            (cmp_ctr, self.cmp_start, self.cmp_done, self.CMP_LATENCY),
        ]:
            with m.If(start):
                m.d.sync += ctr.eq(latency)
            with m.Elif(ctr != 0):
                m.d.sync += ctr.eq(ctr - 1)

            m.d.comb += done.eq(ctr == 1)

        return m
