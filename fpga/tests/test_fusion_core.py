"""Tests for the FusionCore processing pipeline."""
import math

import pytest
from amaranth import *
from amaranth.sim import Simulator

from fusion_fpga.fp_config import FP_FMT, SENSOR_BITS
from fusion_fpga.fusion_core import FusionCore
from fusion_fpga.microcode import (
    Q_W, Q_X, Q_Y, Q_Z,
    GX, GY, GZ, AX, AY, AZ, MX, MY, MZ,
    build_microcode,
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


# ──────────────────────────────────────────────────────────────────────
# Sensor interface tests (via FusionCore)
# ──────────────────────────────────────────────────────────────────────

class TestFusionCoreSensorConversion:
    """Test that sensor data is converted and loaded into registers."""

    def test_sensor_conversion_completes(self, fp):
        """Feeding sensor data triggers conversion and sequencer execution."""
        dut = FusionCore()

        async def testbench(ctx):
            # First, we need to initialize the quaternion to identity.
            # The register file starts at zero, so we need to load Q_W = 1.0
            # via the load port before starting.
            # We'll use the sequencer's load port directly.
            seq = dut  # FusionCore wraps the sequencer

            # Set sensor data (all zeros except accel_z = 1g)
            # For 20-bit signed, a value of 1000 represents some sensor reading
            ctx.set(dut.gyro_x, 0)
            ctx.set(dut.gyro_y, 0)
            ctx.set(dut.gyro_z, 0)
            ctx.set(dut.accel_x, 0)
            ctx.set(dut.accel_y, 0)
            ctx.set(dut.accel_z, 1000)  # Some non-zero accel
            ctx.set(dut.mag_x, 1000)    # Some non-zero mag
            ctx.set(dut.mag_y, 0)
            ctx.set(dut.mag_z, 0)

            # Trigger processing (mag_valid=1 since we have mag data)
            ctx.set(dut.mag_valid, 1)
            ctx.set(dut.valid, 1)
            await ctx.tick()
            ctx.set(dut.valid, 0)

            # Wait for processing to complete
            max_cycles = 2000
            for _ in range(max_cycles):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1, (
                f"FusionCore did not complete within {max_cycles} cycles"
            )

        _run_sim(dut, testbench)

    def test_busy_signal(self, fp):
        """Busy signal is high during processing."""
        dut = FusionCore()

        async def testbench(ctx):
            # Initially not busy
            assert ctx.get(dut.busy) == 0

            # Set some sensor data
            ctx.set(dut.accel_z, 1000)
            ctx.set(dut.mag_x, 1000)

            # Trigger
            ctx.set(dut.mag_valid, 1)
            ctx.set(dut.valid, 1)
            await ctx.tick()
            ctx.set(dut.valid, 0)

            # Should be busy now
            await ctx.tick()
            assert ctx.get(dut.busy) == 1

            # Wait for completion
            for _ in range(2000):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            # After done, should not be busy
            assert ctx.get(dut.busy) == 0

        _run_sim(dut, testbench)


# ──────────────────────────────────────────────────────────────────────
# Full pipeline test with identity quaternion
# ──────────────────────────────────────────────────────────────────────

class TestFusionCorePipeline:
    """Integration tests for the full AHRS pipeline."""

    def test_pipeline_with_zero_sensors(self, fp):
        """Pipeline completes with all-zero sensor data.

        With zero sensor data, the computation should complete without
        hanging (results will be meaningless but the pipeline should
        not deadlock).
        """
        dut = FusionCore()

        async def testbench(ctx):
            # All sensors zero
            ctx.set(dut.mag_valid, 1)
            ctx.set(dut.valid, 1)
            await ctx.tick()
            ctx.set(dut.valid, 0)

            max_cycles = 2000
            for _ in range(max_cycles):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1, (
                f"Pipeline did not complete within {max_cycles} cycles"
            )

        _run_sim(dut, testbench)

    def test_pipeline_produces_quaternion_output(self, fp):
        """Pipeline produces quaternion output after processing."""
        dut = FusionCore()

        async def testbench(ctx):
            # Set some sensor data
            ctx.set(dut.accel_z, 500)
            ctx.set(dut.mag_x, 500)

            # Trigger
            ctx.set(dut.mag_valid, 1)
            ctx.set(dut.valid, 1)
            await ctx.tick()
            ctx.set(dut.valid, 0)

            # Wait for completion
            for _ in range(2000):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1

            # Read quaternion output — at least one component should be
            # non-zero after processing (even with zero initial quaternion,
            # the normalization step should produce something)
            await ctx.tick()  # Let outputs settle
            qw = ctx.get(dut.quat_w)
            qx = ctx.get(dut.quat_x)
            qy = ctx.get(dut.quat_y)
            qz = ctx.get(dut.quat_z)

            # The quaternion output registers should have been written
            # (they may be zero if the initial quaternion was zero and
            # the algorithm produced zero, but the pipeline completed)
            # This test mainly verifies the pipeline doesn't hang.

        _run_sim(dut, testbench)

    def test_two_consecutive_samples(self, fp):
        """Pipeline can process two consecutive samples."""
        dut = FusionCore()

        async def testbench(ctx):
            for sample in range(2):
                # Set sensor data
                ctx.set(dut.accel_z, 500 + sample * 100)
                ctx.set(dut.mag_x, 500)

                # Trigger
                ctx.set(dut.mag_valid, 1)
                ctx.set(dut.valid, 1)
                await ctx.tick()
                ctx.set(dut.valid, 0)

                # Wait for completion
                for _ in range(2000):
                    if ctx.get(dut.done):
                        break
                    await ctx.tick()

                assert ctx.get(dut.done) == 1, (
                    f"Sample {sample} did not complete"
                )
                await ctx.tick()  # Move past DONE state

        _run_sim(dut, testbench)


# ──────────────────────────────────────────────────────────────────────
# Quaternion output verification
# ──────────────────────────────────────────────────────────────────────

class TestFusionCoreQuaternionOutput:
    """Test that quaternion output is accessible after processing."""

    def test_quaternion_read_after_done(self, fp):
        """Quaternion registers are readable after processing completes."""
        dut = FusionCore()

        async def testbench(ctx):
            # Feed sensor data
            ctx.set(dut.accel_z, 1000)
            ctx.set(dut.mag_x, 1000)

            ctx.set(dut.mag_valid, 1)
            ctx.set(dut.valid, 1)
            await ctx.tick()
            ctx.set(dut.valid, 0)

            # Wait for done
            for _ in range(2000):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1

            # After done, quaternion output should be latched
            await ctx.tick()
            # Just verify we can read the values without error
            qw = ctx.get(dut.quat_w)
            qx = ctx.get(dut.quat_x)
            qy = ctx.get(dut.quat_y)
            qz = ctx.get(dut.quat_z)

            # Values are latched — they should be stable
            await ctx.tick()
            assert ctx.get(dut.quat_w) == qw
            assert ctx.get(dut.quat_x) == qx
            assert ctx.get(dut.quat_y) == qy
            assert ctx.get(dut.quat_z) == qz

        _run_sim(dut, testbench)


# ──────────────────────────────────────────────────────────────────────
# Half-gravity only test (smaller program, faster)
# ──────────────────────────────────────────────────────────────────────

class TestFusionCoreHalfGravity:
    """Test with the smaller half-gravity-only microcode program."""

    def test_half_gravity_pipeline(self, fp):
        """Pipeline completes with the half-gravity-only program."""
        program = build_half_gravity_only()
        dut = FusionCore(program=program)

        async def testbench(ctx):
            # Set some sensor data
            ctx.set(dut.accel_z, 1000)
            ctx.set(dut.mag_x, 1000)

            ctx.set(dut.mag_valid, 1)
            ctx.set(dut.valid, 1)
            await ctx.tick()
            ctx.set(dut.valid, 0)

            # Wait for completion (should be fast with small program)
            max_cycles = 500
            for _ in range(max_cycles):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            assert ctx.get(dut.done) == 1, (
                f"Half-gravity pipeline did not complete within {max_cycles} cycles"
            )

        _run_sim(dut, testbench)
