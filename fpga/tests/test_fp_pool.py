"""Tests for the shared FP arithmetic units pool."""
import pytest
from amaranth import *
from amaranth.sim import Simulator

from fusion_fpga.fp_config import FP_FMT
from fusion_fpga.fp_pool import FPPool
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
# Multiply tests
# ──────────────────────────────────────────────────────────────────────

class TestFPPoolMul:
    """Test the multiplier units in the FP pool."""

    def test_mul0_simple(self, fp):
        """2.0 × 3.0 = 6.0 through multiplier 0."""
        dut = FPPool()
        a_enc = fp.encode(2.0)
        b_enc = fp.encode(3.0)

        async def testbench(ctx):
            # Drive inputs
            ctx.set(dut.mul0_a, a_enc)
            ctx.set(dut.mul0_b, b_enc)
            ctx.set(dut.mul0_start, 1)
            await ctx.tick()
            ctx.set(dut.mul0_start, 0)

            # Wait for pipeline latency (5 cycles) + 1 for output register
            for _ in range(FPPool.MUL_LATENCY):
                await ctx.tick()

            result = ctx.get(dut.mul0_o)
            decoded = fp.decode(result)
            assert abs(decoded - 6.0) < 0.01, (
                f"Expected 6.0, got {decoded} (raw=0x{result:06x})"
            )

        _run_sim(dut, testbench)

    def test_mul1_simple(self, fp):
        """4.0 × 0.5 = 2.0 through multiplier 1."""
        dut = FPPool()
        a_enc = fp.encode(4.0)
        b_enc = fp.encode(0.5)

        async def testbench(ctx):
            ctx.set(dut.mul1_a, a_enc)
            ctx.set(dut.mul1_b, b_enc)
            ctx.set(dut.mul1_start, 1)
            await ctx.tick()
            ctx.set(dut.mul1_start, 0)

            for _ in range(FPPool.MUL_LATENCY):
                await ctx.tick()

            result = ctx.get(dut.mul1_o)
            decoded = fp.decode(result)
            assert abs(decoded - 2.0) < 0.01, (
                f"Expected 2.0, got {decoded} (raw=0x{result:06x})"
            )

        _run_sim(dut, testbench)

    def test_mul_parallel(self, fp):
        """Both multipliers running in parallel."""
        dut = FPPool()
        a0 = fp.encode(3.0)
        b0 = fp.encode(5.0)
        a1 = fp.encode(7.0)
        b1 = fp.encode(2.0)

        async def testbench(ctx):
            # Start both multipliers simultaneously
            ctx.set(dut.mul0_a, a0)
            ctx.set(dut.mul0_b, b0)
            ctx.set(dut.mul0_start, 1)
            ctx.set(dut.mul1_a, a1)
            ctx.set(dut.mul1_b, b1)
            ctx.set(dut.mul1_start, 1)
            await ctx.tick()
            ctx.set(dut.mul0_start, 0)
            ctx.set(dut.mul1_start, 0)

            for _ in range(FPPool.MUL_LATENCY):
                await ctx.tick()

            r0 = fp.decode(ctx.get(dut.mul0_o))
            r1 = fp.decode(ctx.get(dut.mul1_o))
            assert abs(r0 - 15.0) < 0.1, f"mul0: expected 15.0, got {r0}"
            assert abs(r1 - 14.0) < 0.1, f"mul1: expected 14.0, got {r1}"

        _run_sim(dut, testbench)

    def test_mul_done_signal(self, fp):
        """Verify the done signal fires at the correct cycle."""
        dut = FPPool()

        async def testbench(ctx):
            ctx.set(dut.mul0_a, fp.encode(1.0))
            ctx.set(dut.mul0_b, fp.encode(1.0))
            ctx.set(dut.mul0_start, 1)
            await ctx.tick()
            ctx.set(dut.mul0_start, 0)

            # done should be low for latency-1 cycles, then high for 1 cycle
            for i in range(FPPool.MUL_LATENCY - 1):
                assert ctx.get(dut.mul0_done) == 0, (
                    f"done asserted too early at cycle {i + 1}"
                )
                await ctx.tick()

            # On the last cycle, done should be high
            assert ctx.get(dut.mul0_done) == 1, "done not asserted at expected cycle"
            await ctx.tick()
            assert ctx.get(dut.mul0_done) == 0, "done stayed high too long"

        _run_sim(dut, testbench)


# ──────────────────────────────────────────────────────────────────────
# Adder tests
# ──────────────────────────────────────────────────────────────────────

class TestFPPoolAdd:
    """Test the adder unit in the FP pool."""

    def test_add_simple(self, fp):
        """1.0 + 2.0 = 3.0."""
        dut = FPPool()

        async def testbench(ctx):
            ctx.set(dut.add_a, fp.encode(1.0))
            ctx.set(dut.add_b, fp.encode(2.0))
            ctx.set(dut.add_sub, 0)
            ctx.set(dut.add_start, 1)
            await ctx.tick()
            ctx.set(dut.add_start, 0)

            for _ in range(FPPool.ADD_LATENCY):
                await ctx.tick()

            result = fp.decode(ctx.get(dut.add_o))
            assert abs(result - 3.0) < 0.01, f"Expected 3.0, got {result}"

        _run_sim(dut, testbench)

    def test_sub_simple(self, fp):
        """5.0 - 3.0 = 2.0 (via add_sub=1)."""
        dut = FPPool()

        async def testbench(ctx):
            ctx.set(dut.add_a, fp.encode(5.0))
            ctx.set(dut.add_b, fp.encode(3.0))
            ctx.set(dut.add_sub, 1)
            ctx.set(dut.add_start, 1)
            await ctx.tick()
            ctx.set(dut.add_start, 0)

            for _ in range(FPPool.ADD_LATENCY):
                await ctx.tick()

            result = fp.decode(ctx.get(dut.add_o))
            assert abs(result - 2.0) < 0.01, f"Expected 2.0, got {result}"

        _run_sim(dut, testbench)

    def test_add_negative_result(self, fp):
        """1.0 + (-3.0) = -2.0."""
        dut = FPPool()

        async def testbench(ctx):
            ctx.set(dut.add_a, fp.encode(1.0))
            ctx.set(dut.add_b, fp.encode(-3.0))
            ctx.set(dut.add_sub, 0)
            ctx.set(dut.add_start, 1)
            await ctx.tick()
            ctx.set(dut.add_start, 0)

            for _ in range(FPPool.ADD_LATENCY):
                await ctx.tick()

            result = fp.decode(ctx.get(dut.add_o))
            assert abs(result - (-2.0)) < 0.01, f"Expected -2.0, got {result}"

        _run_sim(dut, testbench)


# ──────────────────────────────────────────────────────────────────────
# Negation test
# ──────────────────────────────────────────────────────────────────────

class TestFPPoolNeg:
    """Test the combinatorial negation."""

    def test_neg(self, fp):
        """neg(3.0) = -3.0 (combinatorial, no latency)."""
        dut = FPPool()

        async def testbench(ctx):
            ctx.set(dut.neg_a, fp.encode(3.0))
            # Negation is combinatorial — result available immediately
            # but we need one tick for the simulator to settle
            await ctx.tick()
            result = fp.decode(ctx.get(dut.neg_o))
            assert abs(result - (-3.0)) < 0.01, f"Expected -3.0, got {result}"

        _run_sim(dut, testbench)


# ──────────────────────────────────────────────────────────────────────
# Absolute value test
# ──────────────────────────────────────────────────────────────────────

class TestFPPoolAbs:
    """Test the absolute value unit."""

    def test_abs_negative(self, fp):
        """|−4.5| = 4.5."""
        dut = FPPool()

        async def testbench(ctx):
            ctx.set(dut.abs_a, fp.encode(-4.5))
            ctx.set(dut.abs_start, 1)
            await ctx.tick()
            ctx.set(dut.abs_start, 0)

            for _ in range(FPPool.ABS_LATENCY):
                await ctx.tick()

            result = fp.decode(ctx.get(dut.abs_o))
            assert abs(result - 4.5) < 0.01, f"Expected 4.5, got {result}"

        _run_sim(dut, testbench)

    def test_abs_positive(self, fp):
        """|2.5| = 2.5 (no change)."""
        dut = FPPool()

        async def testbench(ctx):
            ctx.set(dut.abs_a, fp.encode(2.5))
            ctx.set(dut.abs_start, 1)
            await ctx.tick()
            ctx.set(dut.abs_start, 0)

            for _ in range(FPPool.ABS_LATENCY):
                await ctx.tick()

            result = fp.decode(ctx.get(dut.abs_o))
            assert abs(result - 2.5) < 0.01, f"Expected 2.5, got {result}"

        _run_sim(dut, testbench)


# ──────────────────────────────────────────────────────────────────────
# Comparator test
# ──────────────────────────────────────────────────────────────────────

class TestFPPoolCmp:
    """Test the comparator unit."""

    def test_cmp_gt(self, fp):
        """5.0 > 3.0."""
        dut = FPPool()

        async def testbench(ctx):
            ctx.set(dut.cmp_a, fp.encode(5.0))
            ctx.set(dut.cmp_b, fp.encode(3.0))
            ctx.set(dut.cmp_start, 1)
            await ctx.tick()
            ctx.set(dut.cmp_start, 0)

            for _ in range(FPPool.CMP_LATENCY):
                await ctx.tick()

            assert ctx.get(dut.cmp_gt) == 1, "Expected gt=1"
            assert ctx.get(dut.cmp_lt) == 0, "Expected lt=0"
            assert ctx.get(dut.cmp_eq) == 0, "Expected eq=0"

        _run_sim(dut, testbench)

    def test_cmp_eq(self, fp):
        """3.0 == 3.0."""
        dut = FPPool()

        async def testbench(ctx):
            ctx.set(dut.cmp_a, fp.encode(3.0))
            ctx.set(dut.cmp_b, fp.encode(3.0))
            ctx.set(dut.cmp_start, 1)
            await ctx.tick()
            ctx.set(dut.cmp_start, 0)

            for _ in range(FPPool.CMP_LATENCY):
                await ctx.tick()

            assert ctx.get(dut.cmp_eq) == 1, "Expected eq=1"
            assert ctx.get(dut.cmp_gt) == 0, "Expected gt=0"
            assert ctx.get(dut.cmp_lt) == 0, "Expected lt=0"

        _run_sim(dut, testbench)

    def test_cmp_lt(self, fp):
        """2.0 < 7.0."""
        dut = FPPool()

        async def testbench(ctx):
            ctx.set(dut.cmp_a, fp.encode(2.0))
            ctx.set(dut.cmp_b, fp.encode(7.0))
            ctx.set(dut.cmp_start, 1)
            await ctx.tick()
            ctx.set(dut.cmp_start, 0)

            for _ in range(FPPool.CMP_LATENCY):
                await ctx.tick()

            assert ctx.get(dut.cmp_lt) == 1, "Expected lt=1"
            assert ctx.get(dut.cmp_gt) == 0, "Expected gt=0"
            assert ctx.get(dut.cmp_eq) == 0, "Expected eq=0"

        _run_sim(dut, testbench)


# ──────────────────────────────────────────────────────────────────────
# Reciprocal square root test
# ──────────────────────────────────────────────────────────────────────

class TestFPPoolRsqrt:
    """Test the reciprocal square root unit."""

    def test_rsqrt_4(self, fp):
        """rsqrt(4.0) = 0.5."""
        dut = FPPool()

        async def testbench(ctx):
            ctx.set(dut.rsqrt_a, fp.encode(4.0))
            ctx.set(dut.rsqrt_start, 1)
            await ctx.tick()
            ctx.set(dut.rsqrt_start, 0)

            for _ in range(FPPool.RSQRT_LATENCY):
                await ctx.tick()

            result = fp.decode(ctx.get(dut.rsqrt_o))
            # FPRsqrt uses table lookup — tolerance is wider
            assert abs(result - 0.5) < 0.05, f"Expected ~0.5, got {result}"

        _run_sim(dut, testbench)

    def test_rsqrt_1(self, fp):
        """rsqrt(1.0) = 1.0."""
        dut = FPPool()

        async def testbench(ctx):
            ctx.set(dut.rsqrt_a, fp.encode(1.0))
            ctx.set(dut.rsqrt_start, 1)
            await ctx.tick()
            ctx.set(dut.rsqrt_start, 0)

            for _ in range(FPPool.RSQRT_LATENCY):
                await ctx.tick()

            result = fp.decode(ctx.get(dut.rsqrt_o))
            assert abs(result - 1.0) < 0.05, f"Expected ~1.0, got {result}"

        _run_sim(dut, testbench)


# ──────────────────────────────────────────────────────────────────────
# Integration: mul then add
# ──────────────────────────────────────────────────────────────────────

class TestFPPoolIntegration:
    """Test chaining operations: multiply then add."""

    def test_mul_then_add(self, fp):
        """Compute 2.0 * 3.0 + 1.0 = 7.0."""
        dut = FPPool()

        async def testbench(ctx):
            # Step 1: multiply 2.0 * 3.0
            ctx.set(dut.mul0_a, fp.encode(2.0))
            ctx.set(dut.mul0_b, fp.encode(3.0))
            ctx.set(dut.mul0_start, 1)
            await ctx.tick()
            ctx.set(dut.mul0_start, 0)

            # Wait for multiply to complete
            for _ in range(FPPool.MUL_LATENCY):
                await ctx.tick()

            # Capture multiply result and feed to adder
            mul_result = ctx.get(dut.mul0_o)
            ctx.set(dut.add_a, mul_result)
            ctx.set(dut.add_b, fp.encode(1.0))
            ctx.set(dut.add_sub, 0)
            ctx.set(dut.add_start, 1)
            await ctx.tick()
            ctx.set(dut.add_start, 0)

            # Wait for add to complete
            for _ in range(FPPool.ADD_LATENCY):
                await ctx.tick()

            result = fp.decode(ctx.get(dut.add_o))
            assert abs(result - 7.0) < 0.1, f"Expected 7.0, got {result}"

        _run_sim(dut, testbench)
