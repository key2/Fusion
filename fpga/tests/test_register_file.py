"""Tests for the operand register file."""
import pytest
from amaranth import *
from amaranth.sim import Simulator

from fusion_fpga.fp_config import FP_FMT
from fusion_fpga.register_file import RegisterFile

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


# ──────────────────────────────────────────────────────────────────────
# Basic read/write tests
# ──────────────────────────────────────────────────────────────────────

class TestRegisterFileBasic:
    """Test basic register file operations."""

    def test_write_and_read_back(self, fp):
        """Write a value to a register and read it back on port A."""
        dut = RegisterFile()
        val = fp.encode(3.14)

        async def testbench(ctx):
            # Write to register 5
            ctx.set(dut.wr_en, 1)
            ctx.set(dut.wr_addr, 5)
            ctx.set(dut.wr_data, val)
            await ctx.tick()
            ctx.set(dut.wr_en, 0)

            # Read back from port A
            ctx.set(dut.rd_addr_a, 5)
            await ctx.tick()
            result = ctx.get(dut.rd_data_a)
            decoded = fp.decode(result)
            assert abs(decoded - 3.14) < 0.01, (
                f"Expected ~3.14, got {decoded}"
            )

        _run_sim(dut, testbench)

    def test_dual_port_read(self, fp):
        """Write two values and read them simultaneously on ports A and B."""
        dut = RegisterFile()
        val_a = fp.encode(1.5)
        val_b = fp.encode(2.5)

        async def testbench(ctx):
            # Write to register 10
            ctx.set(dut.wr_en, 1)
            ctx.set(dut.wr_addr, 10)
            ctx.set(dut.wr_data, val_a)
            await ctx.tick()

            # Write to register 20
            ctx.set(dut.wr_addr, 20)
            ctx.set(dut.wr_data, val_b)
            await ctx.tick()
            ctx.set(dut.wr_en, 0)

            # Read both simultaneously
            ctx.set(dut.rd_addr_a, 10)
            ctx.set(dut.rd_addr_b, 20)
            await ctx.tick()

            result_a = fp.decode(ctx.get(dut.rd_data_a))
            result_b = fp.decode(ctx.get(dut.rd_data_b))

            assert abs(result_a - 1.5) < 0.01, f"Port A: expected ~1.5, got {result_a}"
            assert abs(result_b - 2.5) < 0.01, f"Port B: expected ~2.5, got {result_b}"

        _run_sim(dut, testbench)

    def test_load_port(self, fp):
        """Load port writes when write port is inactive."""
        dut = RegisterFile()
        val = fp.encode(42.0)

        async def testbench(ctx):
            # Use load port (wr_en is 0)
            ctx.set(dut.load_en, 1)
            ctx.set(dut.load_addr, 7)
            ctx.set(dut.load_data, val)
            await ctx.tick()
            ctx.set(dut.load_en, 0)

            # Read back
            ctx.set(dut.rd_addr_a, 7)
            await ctx.tick()
            result = fp.decode(ctx.get(dut.rd_data_a))
            assert abs(result - 42.0) < 0.5, f"Expected ~42.0, got {result}"

        _run_sim(dut, testbench)

    def test_write_port_priority_over_load(self, fp):
        """Write port takes priority over load port on same cycle."""
        dut = RegisterFile()
        wr_val = fp.encode(100.0)
        ld_val = fp.encode(200.0)

        async def testbench(ctx):
            # Both write and load to the same register on the same cycle
            ctx.set(dut.wr_en, 1)
            ctx.set(dut.wr_addr, 3)
            ctx.set(dut.wr_data, wr_val)
            ctx.set(dut.load_en, 1)
            ctx.set(dut.load_addr, 3)
            ctx.set(dut.load_data, ld_val)
            await ctx.tick()
            ctx.set(dut.wr_en, 0)
            ctx.set(dut.load_en, 0)

            # Read back — should be the write port value (100.0)
            ctx.set(dut.rd_addr_a, 3)
            await ctx.tick()
            result = fp.decode(ctx.get(dut.rd_data_a))
            assert abs(result - 100.0) < 1.0, (
                f"Expected ~100.0 (write port priority), got {result}"
            )

        _run_sim(dut, testbench)


# ──────────────────────────────────────────────────────────────────────
# Multiple register tests
# ──────────────────────────────────────────────────────────────────────

class TestRegisterFileMultiple:
    """Test operations across multiple registers."""

    def test_write_multiple_registers(self, fp):
        """Write to several registers and read them all back."""
        dut = RegisterFile()
        values = {0: 1.0, 1: 0.0, 2: 0.0, 3: 0.0, 44: -5.5, 47: 99.0}

        async def testbench(ctx):
            # Write all values
            for addr, val in values.items():
                ctx.set(dut.wr_en, 1)
                ctx.set(dut.wr_addr, addr)
                ctx.set(dut.wr_data, fp.encode(val))
                await ctx.tick()
            ctx.set(dut.wr_en, 0)

            # Read back and verify
            for addr, expected in values.items():
                ctx.set(dut.rd_addr_a, addr)
                await ctx.tick()
                result = fp.decode(ctx.get(dut.rd_data_a))
                assert abs(result - expected) < 0.5, (
                    f"Register {addr}: expected ~{expected}, got {result}"
                )

        _run_sim(dut, testbench)

    def test_overwrite_register(self, fp):
        """Writing to a register overwrites the previous value."""
        dut = RegisterFile()

        async def testbench(ctx):
            # Write first value
            ctx.set(dut.wr_en, 1)
            ctx.set(dut.wr_addr, 15)
            ctx.set(dut.wr_data, fp.encode(10.0))
            await ctx.tick()

            # Overwrite with second value
            ctx.set(dut.wr_addr, 15)
            ctx.set(dut.wr_data, fp.encode(20.0))
            await ctx.tick()
            ctx.set(dut.wr_en, 0)

            # Read back — should be 20.0
            ctx.set(dut.rd_addr_a, 15)
            await ctx.tick()
            result = fp.decode(ctx.get(dut.rd_data_a))
            assert abs(result - 20.0) < 0.5, (
                f"Expected ~20.0 after overwrite, got {result}"
            )

        _run_sim(dut, testbench)

    def test_registers_default_to_zero(self, fp):
        """Unwritten registers should read as zero."""
        dut = RegisterFile()

        async def testbench(ctx):
            # Read an unwritten register
            ctx.set(dut.rd_addr_a, 30)
            await ctx.tick()
            result = ctx.get(dut.rd_data_a)
            # Zero in FloPoCo format is all-zero bits
            assert result == 0, f"Expected 0 bits, got {result:#x}"

        _run_sim(dut, testbench)

    def test_load_multiple_channels(self, fp):
        """Load port can write multiple registers sequentially (like sensor_if)."""
        dut = RegisterFile()
        # Simulate loading 9 sensor channels
        channels = {4: 1.0, 5: 2.0, 6: 3.0, 7: 0.1, 8: 0.2, 9: 0.3,
                    10: 10.0, 11: 20.0, 12: 30.0}

        async def testbench(ctx):
            for addr, val in channels.items():
                ctx.set(dut.load_en, 1)
                ctx.set(dut.load_addr, addr)
                ctx.set(dut.load_data, fp.encode(val))
                await ctx.tick()
            ctx.set(dut.load_en, 0)

            # Verify all channels
            for addr, expected in channels.items():
                ctx.set(dut.rd_addr_a, addr)
                await ctx.tick()
                result = fp.decode(ctx.get(dut.rd_data_a))
                assert abs(result - expected) < 0.5, (
                    f"Channel {addr}: expected ~{expected}, got {result}"
                )

        _run_sim(dut, testbench)
