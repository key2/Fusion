"""Micro-coded sequencer FSM for Fusion FPGA.

The sequencer reads micro-instructions from a ROM (generated at elaboration
time from the Python microcode program) and dispatches operations to the
shared :class:`~fusion_fpga.fp_pool.FPPool`, reading operands from and
writing results to the :class:`~fusion_fpga.register_file.RegisterFile`.

States
------
IDLE
    Waiting for ``start`` pulse.
GAIN_RAMP
    Performs the initialisation gain ramp before running the microcode.
    Uses the FP pool to subtract the gain step from the ramped gain,
    then compares against the settings gain.  This matches the C
    reference's ``FusionAhrsUpdate()`` gain ramp logic.
RUNNING
    Executing micro-instructions.  Advances PC each cycle unless a
    WAIT instruction is active (countdown > 0).
DONE
    Program has reached HALT.  Asserts ``done`` for one cycle, then
    returns to IDLE.
"""
from __future__ import annotations

from amaranth import *

from .fp_config import (
    FP_FMT,
    DEFAULT_GAIN,
    INITIAL_GAIN,
    INITIALISATION_PERIOD,
)
from .fp_pool import FPPool
from .register_file import RegisterFile
from .microcode import (
    Op,
    ConstID,
    CONST_VALUES,
    NUM_CONSTS,
    MicroInstr,
    MUL_LATENCY,
    ADD_LATENCY,
    RSQRT_LATENCY,
    AHRS_MICROCODE,
)

from typing import List


class Sequencer(Elaboratable):
    """Micro-coded sequencer that drives the FP pool and register file.

    Parameters
    ----------
    program : list of :class:`MicroInstr`, optional
        Microcode program to execute.  Defaults to the full AHRS program.
    fmt : :class:`~amaranth_fp.format.FPFormat`, optional
        Floating-point format.  Defaults to :data:`FP_FMT`.
    delta_time : float or None, optional
        Override the DELTA_TIME constant (and recompute GAIN_STEP to match).
        When ``None`` (default), uses the value from :mod:`fp_config`.
        Pass e.g. ``0.01`` to match a 100 Hz CSV sample rate for testing.

    Ports
    -----
    start : Signal, in
        Pulse high for one cycle to begin execution.
    done : Signal, out
        Pulsed high for one cycle when the program reaches HALT.
    busy : Signal, out
        High while the sequencer is running.
    pc : Signal, out
        Current program counter (for debug).
    load_en : Signal, in
        Direct load enable (for sensor interface to load values).
    load_addr : Signal(range(48)), in
        Direct load address.
    load_data : Signal(fmt.width), in
        Direct load data.
    reg_rd_addr : Signal(range(48)), in
        External register read address (active when not busy).
    reg_rd_data : Signal(fmt.width), out
        External register read data.
    """

    def __init__(
        self,
        program: List[MicroInstr] | None = None,
        fmt=None,
        delta_time: float | None = None,
    ):
        self.fmt = fmt or FP_FMT
        self.program = program or AHRS_MICROCODE

        # Build the constant values dict, optionally overriding delta_time
        self.const_values = dict(CONST_VALUES)
        if delta_time is not None:
            self.const_values[ConstID.DELTA_TIME] = delta_time
            # Recompute gain step to match: (INITIAL_GAIN - gain) / period * dt
            self.const_values[ConstID.GAIN_STEP] = (
                (INITIAL_GAIN - DEFAULT_GAIN) / INITIALISATION_PERIOD * delta_time
            )

        # --- External control ---
        self.start = Signal(name="seq_start")
        self.done = Signal(name="seq_done")
        self.busy = Signal(name="seq_busy")

        # --- Debug ---
        self.pc = Signal(range(len(self.program) + 1), name="seq_pc")

        # --- Register file load port (for sensor interface) ---
        self.load_en = Signal(name="seq_load_en")
        self.load_addr = Signal(range(48), name="seq_load_addr")
        self.load_data = Signal(self.fmt.width, name="seq_load_data")

        # --- External register read port (for quaternion output) ---
        self.reg_rd_addr = Signal(range(48), name="seq_reg_rd_addr")
        self.reg_rd_data = Signal(self.fmt.width, name="seq_reg_rd_data")

    def elaborate(self, platform) -> Module:
        m = Module()
        fmt = self.fmt
        w = fmt.width
        program = self.program

        # ==================================================================
        # Sub-modules
        # ==================================================================
        m.submodules.fp_pool = fp_pool = FPPool(fmt)
        m.submodules.reg_file = reg_file = RegisterFile(fmt)

        # ==================================================================
        # Connect external load port to register file load port
        # ==================================================================
        m.d.comb += [
            reg_file.load_en.eq(self.load_en),
            reg_file.load_addr.eq(self.load_addr),
            reg_file.load_data.eq(self.load_data),
        ]

        # ==================================================================
        # External register read port
        # ==================================================================
        ext_rd_addr = self.reg_rd_addr
        ext_rd_data = self.reg_rd_data

        # ==================================================================
        # Constant table (encoded at elaboration time)
        # ==================================================================
        from amaranth_fp.testing import FPNumber
        fp_enc = FPNumber(we=fmt.we, wf=fmt.wf)

        cv = self.const_values  # may have overridden DELTA_TIME / GAIN_STEP
        const_table = Array(
            [Signal(w, name=f"const_{c.name}", init=fp_enc.encode(cv[c]))
             for c in ConstID]
        )

        # ==================================================================
        # Gain ramp state
        # ==================================================================
        # The ramped gain is stored as an FP value in a register.
        # It starts at INITIAL_GAIN and ramps down to settings.gain.
        ramped_gain = Signal(w, name="ramped_gain",
                             init=fp_enc.encode(cv[ConstID.INITIAL_GAIN]))
        initialising = Signal(name="initialising", init=1)

        # Pre-encoded constants for gain ramp logic
        gain_step_enc = fp_enc.encode(cv[ConstID.GAIN_STEP])
        settings_gain_enc = fp_enc.encode(cv[ConstID.GAIN])

        # Gain ramp sub-state counter
        gain_ramp_step = Signal(range(32), name="gain_ramp_step")

        # Latched result from FP subtract
        gain_sub_result = Signal(w, name="gain_sub_result")

        # ==================================================================
        # Internal state
        # ==================================================================
        pc = Signal(range(len(program) + 1), name="pc")
        wait_ctr = Signal(range(256), name="wait_ctr")

        # Connect debug output
        m.d.comb += self.pc.eq(pc)

        # ==================================================================
        # Microcode ROM — build as combinatorial lookup from PC
        # ==================================================================
        rom_op    = Array([Signal(4, name=f"rom_op_{i}",    init=int(instr.op))    for i, instr in enumerate(program)])
        rom_dst   = Array([Signal(6, name=f"rom_dst_{i}",   init=instr.dst)        for i, instr in enumerate(program)])
        rom_src_a = Array([Signal(6, name=f"rom_src_a_{i}", init=instr.src_a)      for i, instr in enumerate(program)])
        rom_src_b = Array([Signal(6, name=f"rom_src_b_{i}", init=instr.src_b)      for i, instr in enumerate(program)])

        # Current instruction fields
        cur_op    = Signal(4, name="cur_op")
        cur_dst   = Signal(6, name="cur_dst")
        cur_src_a = Signal(6, name="cur_src_a")
        cur_src_b = Signal(6, name="cur_src_b")

        m.d.comb += [
            cur_op.eq(rom_op[pc]),
            cur_dst.eq(rom_dst[pc]),
            cur_src_a.eq(rom_src_a[pc]),
            cur_src_b.eq(rom_src_b[pc]),
        ]

        # ==================================================================
        # Register file read ports
        # ==================================================================
        m.d.comb += reg_file.rd_addr_a.eq(cur_src_a)

        # Read port B mux: sequencer vs external
        with m.If(self.busy):
            m.d.comb += reg_file.rd_addr_b.eq(cur_src_b)
        with m.Else():
            m.d.comb += reg_file.rd_addr_b.eq(ext_rd_addr)

        # External read data always reflects read port B
        m.d.comb += ext_rd_data.eq(reg_file.rd_data_b)

        rd_a = reg_file.rd_data_a
        rd_b = reg_file.rd_data_b

        # ==================================================================
        # Write-back queue (3 slots)
        # ==================================================================
        # Each slot tracks a pending write-back from an FP unit.
        # Three slots handle patterns like SUB → MUL0 → MUL1 where
        # three operations are in-flight simultaneously.

        wb0_dst     = Signal(6, name="wb0_dst")
        wb0_unit    = Signal(4, name="wb0_unit")
        wb0_pending = Signal(name="wb0_pending")

        wb1_dst     = Signal(6, name="wb1_dst")
        wb1_unit    = Signal(4, name="wb1_unit")
        wb1_pending = Signal(name="wb1_pending")

        wb2_dst     = Signal(6, name="wb2_dst")
        wb2_unit    = Signal(4, name="wb2_unit")
        wb2_pending = Signal(name="wb2_pending")

        # Deferred write: when multiple slots complete on the same cycle,
        # extra writes are deferred to subsequent cycles.
        defer_dst   = Signal(6, name="defer_dst")
        defer_data  = Signal(w, name="defer_data")
        defer_valid = Signal(name="defer_valid")

        # Stall signal: asserted when all write-back slots are full
        wb_stall = Signal(name="wb_stall")
        m.d.comb += wb_stall.eq(wb0_pending & wb1_pending & wb2_pending)

        # ==================================================================
        # Default: no writes, no starts
        # ==================================================================
        m.d.comb += [
            reg_file.wr_en.eq(0),
            reg_file.wr_addr.eq(0),
            reg_file.wr_data.eq(0),
            fp_pool.mul0_start.eq(0),
            fp_pool.mul1_start.eq(0),
            fp_pool.add_start.eq(0),
            fp_pool.add_sub.eq(0),
            fp_pool.rsqrt_start.eq(0),
            fp_pool.abs_start.eq(0),
            fp_pool.cmp_start.eq(0),
        ]

        # ==================================================================
        # Write-back logic
        # ==================================================================
        wb0_done = Signal(name="wb0_done")
        wb1_done = Signal(name="wb1_done")
        wb2_done = Signal(name="wb2_done")
        wb0_result = Signal(w, name="wb0_result")
        wb1_result = Signal(w, name="wb1_result")
        wb2_result = Signal(w, name="wb2_result")

        # Determine if each slot's unit is done and capture result
        for wb_pending, wb_unit, wb_done_sig, wb_result_sig in [
            (wb0_pending, wb0_unit, wb0_done, wb0_result),
            (wb1_pending, wb1_unit, wb1_done, wb1_result),
            (wb2_pending, wb2_unit, wb2_done, wb2_result),
        ]:
            with m.If(wb_pending):
                with m.Switch(wb_unit):
                    with m.Case(Op.MUL0):
                        m.d.comb += [
                            wb_done_sig.eq(fp_pool.mul0_done),
                            wb_result_sig.eq(fp_pool.mul0_o),
                        ]
                    with m.Case(Op.MUL1):
                        m.d.comb += [
                            wb_done_sig.eq(fp_pool.mul1_done),
                            wb_result_sig.eq(fp_pool.mul1_o),
                        ]
                    with m.Case(Op.ADD, Op.SUB):
                        m.d.comb += [
                            wb_done_sig.eq(fp_pool.add_done),
                            wb_result_sig.eq(fp_pool.add_o),
                        ]
                    with m.Case(Op.RSQRT):
                        m.d.comb += [
                            wb_done_sig.eq(fp_pool.rsqrt_done),
                            wb_result_sig.eq(fp_pool.rsqrt_o),
                        ]

        # Priority: deferred write > wb0 > wb1 > wb2
        # Only one write per cycle (single write port)
        with m.If(defer_valid):
            m.d.comb += [
                reg_file.wr_en.eq(1),
                reg_file.wr_addr.eq(defer_dst),
                reg_file.wr_data.eq(defer_data),
            ]
            m.d.sync += defer_valid.eq(0)
        with m.Elif(wb0_done & wb1_done):
            # Both wb0 and wb1 complete simultaneously — write wb0, defer wb1
            m.d.comb += [
                reg_file.wr_en.eq(1),
                reg_file.wr_addr.eq(wb0_dst),
                reg_file.wr_data.eq(wb0_result),
            ]
            m.d.sync += [
                wb0_pending.eq(0),
                wb1_pending.eq(0),
                defer_dst.eq(wb1_dst),
                defer_data.eq(wb1_result),
                defer_valid.eq(1),
            ]
        with m.Elif(wb0_done & wb2_done):
            m.d.comb += [
                reg_file.wr_en.eq(1),
                reg_file.wr_addr.eq(wb0_dst),
                reg_file.wr_data.eq(wb0_result),
            ]
            m.d.sync += [
                wb0_pending.eq(0),
                wb2_pending.eq(0),
                defer_dst.eq(wb2_dst),
                defer_data.eq(wb2_result),
                defer_valid.eq(1),
            ]
        with m.Elif(wb1_done & wb2_done):
            m.d.comb += [
                reg_file.wr_en.eq(1),
                reg_file.wr_addr.eq(wb1_dst),
                reg_file.wr_data.eq(wb1_result),
            ]
            m.d.sync += [
                wb1_pending.eq(0),
                wb2_pending.eq(0),
                defer_dst.eq(wb2_dst),
                defer_data.eq(wb2_result),
                defer_valid.eq(1),
            ]
        with m.Elif(wb0_done):
            m.d.comb += [
                reg_file.wr_en.eq(1),
                reg_file.wr_addr.eq(wb0_dst),
                reg_file.wr_data.eq(wb0_result),
            ]
            m.d.sync += wb0_pending.eq(0)
        with m.Elif(wb1_done):
            m.d.comb += [
                reg_file.wr_en.eq(1),
                reg_file.wr_addr.eq(wb1_dst),
                reg_file.wr_data.eq(wb1_result),
            ]
            m.d.sync += wb1_pending.eq(0)
        with m.Elif(wb2_done):
            m.d.comb += [
                reg_file.wr_en.eq(1),
                reg_file.wr_addr.eq(wb2_dst),
                reg_file.wr_data.eq(wb2_result),
            ]
            m.d.sync += wb2_pending.eq(0)

        # ==================================================================
        # Helper: allocate a write-back slot (inline in each case)
        # Prefer slot 0 if free, then slot 1, then slot 2.
        # If all slots are full, wb_stall prevents execution.
        # ==================================================================

        def _alloc_wb_slot(unit_op):
            """Emit Amaranth logic to allocate a write-back slot."""
            with m.If(~wb0_pending):
                m.d.sync += [
                    wb0_dst.eq(cur_dst),
                    wb0_unit.eq(unit_op),
                    wb0_pending.eq(1),
                ]
            with m.Elif(~wb1_pending):
                m.d.sync += [
                    wb1_dst.eq(cur_dst),
                    wb1_unit.eq(unit_op),
                    wb1_pending.eq(1),
                ]
            with m.Else():
                m.d.sync += [
                    wb2_dst.eq(cur_dst),
                    wb2_unit.eq(unit_op),
                    wb2_pending.eq(1),
                ]

        # ==================================================================
        # Main FSM
        # ==================================================================
        with m.FSM(name="seq_fsm"):

            with m.State("IDLE"):
                m.d.comb += [
                    self.done.eq(0),
                    self.busy.eq(0),
                ]
                with m.If(self.start):
                    m.d.sync += [
                        pc.eq(0),
                        wait_ctr.eq(0),
                        wb0_pending.eq(0),
                        wb1_pending.eq(0),
                        wb2_pending.eq(0),
                        defer_valid.eq(0),
                    ]
                    # If initialising, go to gain ramp state first
                    with m.If(initialising):
                        m.d.sync += gain_ramp_step.eq(0)
                        m.next = "GAIN_RAMP"
                    with m.Else():
                        # Not initialising — gain is already at settings.gain
                        # Write settings gain to the GAIN constant slot
                        m.d.sync += const_table[ConstID.GAIN].eq(ramped_gain)
                        m.next = "RUNNING"

            # ==============================================================
            # GAIN_RAMP: Perform gain ramp using FP pool
            # ==============================================================
            # Sub-steps:
            #   0: Start subtract: ramped_gain - gain_step
            #   1-7: Wait for adder (ADD_LATENCY = 7)
            #   8: Latch result, start compare: result vs settings_gain
            #   9-10: Wait for comparator (CMP_LATENCY = 2)
            #   11: Check compare result, update state, go to RUNNING
            with m.State("GAIN_RAMP"):
                m.d.comb += [
                    self.done.eq(0),
                    self.busy.eq(1),
                ]

                with m.Switch(gain_ramp_step):
                    with m.Case(0):
                        # Start FP subtract: ramped_gain - gain_step
                        m.d.comb += [
                            fp_pool.add_a.eq(ramped_gain),
                            fp_pool.add_b.eq(gain_step_enc),
                            fp_pool.add_sub.eq(1),  # subtract
                            fp_pool.add_start.eq(1),
                        ]
                        m.d.sync += gain_ramp_step.eq(1)

                    with m.Case(ADD_LATENCY):
                        # Adder done — latch result
                        m.d.sync += [
                            gain_sub_result.eq(fp_pool.add_o),
                            gain_ramp_step.eq(ADD_LATENCY + 1),
                        ]

                    with m.Case(ADD_LATENCY + 1):
                        # Start compare: gain_sub_result vs settings_gain
                        m.d.comb += [
                            fp_pool.cmp_a.eq(gain_sub_result),
                            fp_pool.cmp_b.eq(settings_gain_enc),
                            fp_pool.cmp_start.eq(1),
                        ]
                        m.d.sync += gain_ramp_step.eq(ADD_LATENCY + 2)

                    with m.Case(ADD_LATENCY + 1 + FPPool.CMP_LATENCY):
                        # Compare done — check result
                        with m.If(fp_pool.cmp_lt):
                            # ramped_gain < settings_gain → clamp and stop
                            m.d.sync += [
                                ramped_gain.eq(settings_gain_enc),
                                initialising.eq(0),
                                const_table[ConstID.GAIN].eq(settings_gain_enc),
                            ]
                        with m.Else():
                            # ramped_gain >= settings_gain → use new value
                            m.d.sync += [
                                ramped_gain.eq(gain_sub_result),
                                const_table[ConstID.GAIN].eq(gain_sub_result),
                            ]
                        m.next = "RUNNING"

                    with m.Default():
                        # Intermediate wait cycles
                        m.d.sync += gain_ramp_step.eq(gain_ramp_step + 1)

            with m.State("RUNNING"):
                m.d.comb += [
                    self.done.eq(0),
                    self.busy.eq(1),
                ]

                # If waiting, decrement counter
                with m.If(wait_ctr != 0):
                    m.d.sync += wait_ctr.eq(wait_ctr - 1)

                with m.Elif(wb_stall):
                    # All write-back slots full — stall until one frees up
                    pass

                with m.Else():
                    # Decode and execute current instruction
                    with m.Switch(cur_op):

                        with m.Case(Op.NOP):
                            m.d.sync += pc.eq(pc + 1)

                        with m.Case(Op.MUL0):
                            m.d.comb += [
                                fp_pool.mul0_a.eq(rd_a),
                                fp_pool.mul0_b.eq(rd_b),
                                fp_pool.mul0_start.eq(1),
                            ]
                            _alloc_wb_slot(Op.MUL0)
                            m.d.sync += pc.eq(pc + 1)

                        with m.Case(Op.MUL1):
                            m.d.comb += [
                                fp_pool.mul1_a.eq(rd_a),
                                fp_pool.mul1_b.eq(rd_b),
                                fp_pool.mul1_start.eq(1),
                            ]
                            _alloc_wb_slot(Op.MUL1)
                            m.d.sync += pc.eq(pc + 1)

                        with m.Case(Op.ADD):
                            m.d.comb += [
                                fp_pool.add_a.eq(rd_a),
                                fp_pool.add_b.eq(rd_b),
                                fp_pool.add_sub.eq(0),
                                fp_pool.add_start.eq(1),
                            ]
                            _alloc_wb_slot(Op.ADD)
                            m.d.sync += pc.eq(pc + 1)

                        with m.Case(Op.SUB):
                            m.d.comb += [
                                fp_pool.add_a.eq(rd_a),
                                fp_pool.add_b.eq(rd_b),
                                fp_pool.add_sub.eq(1),
                                fp_pool.add_start.eq(1),
                            ]
                            _alloc_wb_slot(Op.SUB)
                            m.d.sync += pc.eq(pc + 1)

                        with m.Case(Op.RSQRT):
                            m.d.comb += [
                                fp_pool.rsqrt_a.eq(rd_a),
                                fp_pool.rsqrt_start.eq(1),
                            ]
                            _alloc_wb_slot(Op.RSQRT)
                            m.d.sync += pc.eq(pc + 1)

                        with m.Case(Op.NEG):
                            # Negation is combinatorial — write immediately
                            m.d.comb += [
                                fp_pool.neg_a.eq(rd_a),
                                reg_file.wr_en.eq(1),
                                reg_file.wr_addr.eq(cur_dst),
                                reg_file.wr_data.eq(fp_pool.neg_o),
                            ]
                            m.d.sync += pc.eq(pc + 1)

                        with m.Case(Op.WAIT):
                            with m.If(cur_src_a > 1):
                                m.d.sync += [
                                    wait_ctr.eq(cur_src_a - 1),
                                    pc.eq(pc + 1),
                                ]
                            with m.Else():
                                m.d.sync += pc.eq(pc + 1)

                        with m.Case(Op.LOAD_CONST):
                            m.d.comb += [
                                reg_file.wr_en.eq(1),
                                reg_file.wr_addr.eq(cur_dst),
                                reg_file.wr_data.eq(const_table[cur_src_a]),
                            ]
                            m.d.sync += pc.eq(pc + 1)

                        with m.Case(Op.MUL0_CONST):
                            m.d.comb += [
                                fp_pool.mul0_a.eq(rd_a),
                                fp_pool.mul0_b.eq(const_table[cur_src_b]),
                                fp_pool.mul0_start.eq(1),
                            ]
                            _alloc_wb_slot(Op.MUL0)
                            m.d.sync += pc.eq(pc + 1)

                        with m.Case(Op.MUL1_CONST):
                            m.d.comb += [
                                fp_pool.mul1_a.eq(rd_a),
                                fp_pool.mul1_b.eq(const_table[cur_src_b]),
                                fp_pool.mul1_start.eq(1),
                            ]
                            _alloc_wb_slot(Op.MUL1)
                            m.d.sync += pc.eq(pc + 1)

                        with m.Case(Op.HALT):
                            m.next = "DONE"

                        with m.Default():
                            m.d.sync += pc.eq(pc + 1)

            with m.State("DONE"):
                m.d.comb += [
                    self.done.eq(1),
                    self.busy.eq(0),
                ]
                m.next = "IDLE"

        return m
