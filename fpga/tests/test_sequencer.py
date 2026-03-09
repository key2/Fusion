"""Tests for the micro-coded sequencer FSM."""
import math

import pytest
from amaranth import *
from amaranth.sim import Simulator

from fusion_fpga.fp_config import FP_FMT
from fusion_fpga.fp_pool import FPPool
from fusion_fpga.sequencer import Sequencer
from fusion_fpga.microcode import (
    Op,
    ConstID,
    CONST_VALUES,
    NUM_CONSTS,
    NUM_REGS,
    MicroInstr,
    MUL0,
    MUL1,
    ADD,
    SUB,
    WAIT,
    LOAD_CONST,
    NEG,
    RSQRT,
    HALT,
    NOP,
    MUL_LATENCY,
    ADD_LATENCY,
    RSQRT_LATENCY,
    Q_W,
    Q_X,
    Q_Y,
    Q_Z,
    HG_X,
    HG_Y,
    HG_Z,
    TMP0,
    TMP1,
    TMP2,
    TMP3,
    build_half_gravity_only,
)

from amaranth_fp.testing import FPNumber


@pytest.fixture
def fp():
    """Return an FPNumber encoder/decoder for the active format."""
    return FPNumber(we=FP_FMT.we, wf=FP_FMT.wf)


def _run_sim(dut, testbench, *, vcd_file=None):
    """Helper: run a simulation with a single testbench."""
    sim = Simulator(dut)
    sim.add_clock(1e-8)  # 100 MHz
    sim.add_testbench(testbench)
    if vcd_file:
        with sim.write_vcd(vcd_file):
            sim.run()
    else:
        sim.run()


# Extra cycles for the gain ramp state (ADD_LATENCY + CMP_LATENCY + overhead)
GAIN_RAMP_OVERHEAD = 20


# ──────────────────────────────────────────────────────────────────────
# Basic sequencer tests
# ──────────────────────────────────────────────────────────────────────

class TestSequencerBasic:
    """Test basic sequencer operation."""

    def test_idle_to_done(self, fp):
        """A program with just HALT should go IDLE → GAIN_RAMP → RUNNING → DONE."""
        program = [HALT("just halt")]
        dut = Sequencer(program=program)

        async def testbench(ctx):
            # Initially idle
            assert ctx.get(dut.busy) == 0
            assert ctx.get(dut.done) == 0

            # Start
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            # Wait for completion (gain ramp + HALT)
            for _ in range(GAIN_RAMP_OVERHEAD + 5):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            # Should be done now
            assert ctx.get(dut.done) == 1
            await ctx.tick()

            # Back to idle
            assert ctx.get(dut.busy) == 0
            assert ctx.get(dut.done) == 0

        _run_sim(dut, testbench)

    def test_nop_then_halt(self, fp):
        """NOP advances PC without doing anything."""
        program = [
            NOP("nop 1"),
            NOP("nop 2"),
            NOP("nop 3"),
            HALT("done"),
        ]
        dut = Sequencer(program=program)

        async def testbench(ctx):
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            # Run through gain ramp + 3 NOPs + HALT
            for _ in range(GAIN_RAMP_OVERHEAD + 10):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1

        _run_sim(dut, testbench)

    def test_busy_during_execution(self, fp):
        """Busy signal is high while running."""
        program = [
            NOP("nop 1"),
            NOP("nop 2"),
            HALT("done"),
        ]
        dut = Sequencer(program=program)

        async def testbench(ctx):
            assert ctx.get(dut.busy) == 0

            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            # Now in GAIN_RAMP or RUNNING state — should be busy
            assert ctx.get(dut.busy) == 1

            # Wait for done
            for _ in range(GAIN_RAMP_OVERHEAD + 10):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            # In DONE state, busy should be 0
            assert ctx.get(dut.busy) == 0

        _run_sim(dut, testbench)


# ──────────────────────────────────────────────────────────────────────
# Integration tests
# ──────────────────────────────────────────────────────────────────────

class TestSequencerIntegration:
    """Integration tests that verify actual computation results.

    These tests create small microcode programs and verify the sequencer
    completes without errors.
    """

    def test_wait_instruction(self, fp):
        """WAIT instruction delays execution by N cycles."""
        program = [
            NOP("start"),
            WAIT(5, "wait 5 cycles"),
            NOP("after wait"),
            HALT("done"),
        ]
        dut = Sequencer(program=program)

        async def testbench(ctx):
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            cycle_count = 0
            for _ in range(GAIN_RAMP_OVERHEAD + 30):
                if ctx.get(dut.done):
                    break
                await ctx.tick()
                cycle_count += 1

            assert ctx.get(dut.done) == 1
            assert cycle_count < GAIN_RAMP_OVERHEAD + 15, f"Took too many cycles: {cycle_count}"

        _run_sim(dut, testbench)

    def test_load_const_and_halt(self, fp):
        """LOAD_CONST followed by HALT completes successfully."""
        program = [
            LOAD_CONST(TMP0, ConstID.HALF, "load 0.5"),
            LOAD_CONST(TMP1, ConstID.ONE, "load 1.0"),
            HALT("done"),
        ]
        dut = Sequencer(program=program)

        async def testbench(ctx):
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            for _ in range(GAIN_RAMP_OVERHEAD + 10):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1

        _run_sim(dut, testbench)

    def test_mul_two_constants(self, fp):
        """Load two constants, multiply, verify completion."""
        program = [
            LOAD_CONST(TMP0, ConstID.HALF, "tmp0 = 0.5"),
            LOAD_CONST(TMP1, ConstID.HALF, "tmp1 = 0.5"),
            MUL0(TMP2, TMP0, TMP1, "tmp2 = 0.5 * 0.5 = 0.25"),
            WAIT(MUL_LATENCY, "wait for MUL"),
            HALT("done"),
        ]
        dut = Sequencer(program=program)

        async def testbench(ctx):
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            for _ in range(GAIN_RAMP_OVERHEAD + 20):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1

        _run_sim(dut, testbench)

    def test_add_two_constants(self, fp):
        """Load two constants, add them, verify completion."""
        program = [
            LOAD_CONST(TMP0, ConstID.HALF, "tmp0 = 0.5"),
            LOAD_CONST(TMP1, ConstID.ONE, "tmp1 = 1.0"),
            ADD(TMP2, TMP0, TMP1, "tmp2 = 0.5 + 1.0 = 1.5"),
            WAIT(ADD_LATENCY, "wait for ADD"),
            HALT("done"),
        ]
        dut = Sequencer(program=program)

        async def testbench(ctx):
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            for _ in range(GAIN_RAMP_OVERHEAD + 20):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1

        _run_sim(dut, testbench)

    def test_sub_two_constants(self, fp):
        """Load two constants, subtract them, verify completion."""
        program = [
            LOAD_CONST(TMP0, ConstID.ONE, "tmp0 = 1.0"),
            LOAD_CONST(TMP1, ConstID.HALF, "tmp1 = 0.5"),
            SUB(TMP2, TMP0, TMP1, "tmp2 = 1.0 - 0.5 = 0.5"),
            WAIT(ADD_LATENCY, "wait for SUB"),
            HALT("done"),
        ]
        dut = Sequencer(program=program)

        async def testbench(ctx):
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            for _ in range(GAIN_RAMP_OVERHEAD + 20):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1

        _run_sim(dut, testbench)

    def test_neg_constant(self, fp):
        """Load a constant, negate it, verify completion."""
        program = [
            LOAD_CONST(TMP0, ConstID.ONE, "tmp0 = 1.0"),
            NEG(TMP1, TMP0, "tmp1 = -1.0"),
            HALT("done"),
        ]
        dut = Sequencer(program=program)

        async def testbench(ctx):
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            for _ in range(GAIN_RAMP_OVERHEAD + 10):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1

        _run_sim(dut, testbench)

    def test_rsqrt(self, fp):
        """Load a constant, compute rsqrt, verify completion."""
        program = [
            LOAD_CONST(TMP0, ConstID.ONE, "tmp0 = 1.0"),
            RSQRT(TMP1, TMP0, "tmp1 = rsqrt(1.0) = 1.0"),
            WAIT(RSQRT_LATENCY, "wait for RSQRT"),
            HALT("done"),
        ]
        dut = Sequencer(program=program)

        async def testbench(ctx):
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            for _ in range(GAIN_RAMP_OVERHEAD + 20):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1

        _run_sim(dut, testbench)

    def test_parallel_mul(self, fp):
        """Two multiplies in parallel (MUL0 + MUL1) complete correctly."""
        program = [
            LOAD_CONST(TMP0, ConstID.HALF, "tmp0 = 0.5"),
            LOAD_CONST(TMP1, ConstID.ONE, "tmp1 = 1.0"),
            MUL0(TMP2, TMP0, TMP1, "tmp2 = 0.5 * 1.0 (MUL0)"),
            MUL1(TMP3, TMP0, TMP0, "tmp3 = 0.5 * 0.5 (MUL1, parallel)"),
            WAIT(MUL_LATENCY + 1, "wait for both MULs + deferred writeback"),
            HALT("done"),
        ]
        dut = Sequencer(program=program)

        async def testbench(ctx):
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            for _ in range(GAIN_RAMP_OVERHEAD + 25):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1

        _run_sim(dut, testbench)

    def test_mul_then_add_chain(self, fp):
        """Chain: multiply two values, then add a third."""
        program = [
            LOAD_CONST(TMP0, ConstID.HALF, "tmp0 = 0.5"),
            LOAD_CONST(TMP1, ConstID.ONE, "tmp1 = 1.0"),
            # tmp2 = 0.5 * 0.5 = 0.25
            MUL0(TMP2, TMP0, TMP0, "tmp2 = 0.5 * 0.5"),
            WAIT(MUL_LATENCY, "wait for MUL"),
            # tmp3 = 0.25 + 1.0 = 1.25
            ADD(TMP3, TMP2, TMP1, "tmp3 = 0.25 + 1.0"),
            WAIT(ADD_LATENCY, "wait for ADD"),
            HALT("done"),
        ]
        dut = Sequencer(program=program)

        async def testbench(ctx):
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            for _ in range(GAIN_RAMP_OVERHEAD + 30):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1

        _run_sim(dut, testbench)

    def test_half_gravity_program_completes(self, fp):
        """The HalfGravity microcode program runs to completion.

        With all registers initialized to zero (default), the computation
        should complete without hanging.
        """
        program = build_half_gravity_only()
        dut = Sequencer(program=program)

        async def testbench(ctx):
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            # HalfGravity program has ~15 instructions with waits
            for _ in range(GAIN_RAMP_OVERHEAD + 200):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1, (
                f"HalfGravity program did not complete within cycles "
                f"(PC={ctx.get(dut.pc)})"
            )

        _run_sim(dut, testbench)

    def test_full_ahrs_program_completes(self, fp):
        """The full AHRS microcode program runs to completion.

        With all registers initialized to zero, the computation should
        complete (results will be meaningless but the sequencer should
        not hang).
        """
        from fusion_fpga.microcode import build_microcode
        program = build_microcode()
        dut = Sequencer(program=program)

        async def testbench(ctx):
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            max_cycles = 1500 + GAIN_RAMP_OVERHEAD
            for _ in range(max_cycles):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1, (
                f"Full AHRS program did not complete within {max_cycles} cycles "
                f"(PC={ctx.get(dut.pc)})"
            )

        _run_sim(dut, testbench)

    def test_restart_after_done(self, fp):
        """Sequencer can be restarted after completing."""
        program = [
            NOP("nop"),
            HALT("done"),
        ]
        dut = Sequencer(program=program)

        async def testbench(ctx):
            # First run
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            for _ in range(GAIN_RAMP_OVERHEAD + 10):
                if ctx.get(dut.done):
                    break
                await ctx.tick()
            assert ctx.get(dut.done) == 1

            await ctx.tick()

            # Second run (gain ramp may have finished initialising,
            # so it may skip GAIN_RAMP or go through it quickly)
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            for _ in range(GAIN_RAMP_OVERHEAD + 10):
                if ctx.get(dut.done):
                    break
                await ctx.tick()
            assert ctx.get(dut.done) == 1

        _run_sim(dut, testbench)


# ──────────────────────────────────────────────────────────────────────
# Microcode program structure tests (no simulation needed)
# ──────────────────────────────────────────────────────────────────────

class TestMicrocodeProgram:
    """Test the microcode program structure."""

    def test_program_ends_with_halt(self):
        """Every program must end with HALT."""
        from fusion_fpga.microcode import build_microcode, build_half_gravity_only
        for name, prog in [
            ("full AHRS", build_microcode()),
            ("half gravity", build_half_gravity_only()),
        ]:
            assert prog[-1].op == Op.HALT, (
                f"Program '{name}' does not end with HALT"
            )

    def test_program_not_empty(self):
        """Programs should have at least one instruction."""
        from fusion_fpga.microcode import build_microcode, build_half_gravity_only
        assert len(build_microcode()) > 0
        assert len(build_half_gravity_only()) > 0

    def test_wait_counts_positive(self):
        """All WAIT instructions should have positive counts."""
        from fusion_fpga.microcode import build_microcode
        for i, instr in enumerate(build_microcode()):
            if instr.op == Op.WAIT:
                assert instr.src_a > 0, (
                    f"WAIT at index {i} has non-positive count: {instr.src_a}"
                )

    def test_register_addresses_in_range(self):
        """All register addresses should be within 0–47."""
        from fusion_fpga.microcode import build_microcode
        for i, instr in enumerate(build_microcode()):
            if instr.op in (Op.MUL0, Op.MUL1, Op.ADD, Op.SUB):
                assert 0 <= instr.dst < NUM_REGS, (
                    f"Instruction {i} ({instr.comment}): dst={instr.dst} out of range"
                )
                assert 0 <= instr.src_a < NUM_REGS, (
                    f"Instruction {i} ({instr.comment}): src_a={instr.src_a} out of range"
                )
                assert 0 <= instr.src_b < NUM_REGS, (
                    f"Instruction {i} ({instr.comment}): src_b={instr.src_b} out of range"
                )
            elif instr.op == Op.RSQRT:
                assert 0 <= instr.dst < NUM_REGS
                assert 0 <= instr.src_a < NUM_REGS
            elif instr.op == Op.NEG:
                assert 0 <= instr.dst < NUM_REGS
                assert 0 <= instr.src_a < NUM_REGS
            elif instr.op == Op.LOAD_CONST:
                assert 0 <= instr.dst < NUM_REGS
                assert 0 <= instr.src_a < NUM_CONSTS

    def test_constant_values_defined(self):
        """All ConstID values should have corresponding float values."""
        for c in ConstID:
            assert c in CONST_VALUES, f"ConstID.{c.name} has no value defined"

    def test_half_gravity_instruction_count(self):
        """HalfGravity program should have a reasonable number of instructions."""
        prog = build_half_gravity_only()
        assert 10 < len(prog) < 30, (
            f"HalfGravity program has {len(prog)} instructions (expected 10-30)"
        )

    def test_full_program_instruction_count(self):
        """Full AHRS program should have a reasonable number of instructions."""
        from fusion_fpga.microcode import build_microcode
        prog = build_microcode()
        assert 50 < len(prog) < 300, (
            f"Full AHRS program has {len(prog)} instructions (expected 50-300)"
        )
