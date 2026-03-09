# Testing Guide

This document explains how to run the test suite, understand the test structure, add new tests, and use the golden model for verification.

## Table of Contents

- [Running Tests](#running-tests)
- [Test Structure](#test-structure)
- [Test Modules](#test-modules)
- [Golden Model](#golden-model)
- [C-vs-FPGA Comparison](#c-vs-fpga-comparison)
- [VCD Waveform Debugging](#vcd-waveform-debugging)
- [Writing New Tests](#writing-new-tests)
- [Continuous Integration](#continuous-integration)

---

## Running Tests

### Run All Tests

```bash
pdm run pytest tests/ -v
```

### Run a Specific Test File

```bash
pdm run pytest tests/test_fp_pool.py -v
pdm run pytest tests/test_sequencer.py -v
pdm run pytest tests/test_golden.py -v
```

### Run a Specific Test

```bash
pdm run pytest tests/test_sequencer.py::TestSequencerIntegration::test_mul_two_constants -v
```

### Run with Coverage

```bash
pdm run pytest tests/ --cov=fusion_fpga --cov-report=term-missing
```

### Run with VCD Output

Some tests generate VCD files for debugging. Check the test output directory for `.vcd` files after running.

---

## Test Structure

```
tests/
├── __init__.py              # Package marker
├── conftest.py              # Shared fixtures (FPNumber encoder)
├── test_fp_pool.py          # FP arithmetic unit tests (16 tests)
├── test_register_file.py    # Register file tests (10 tests)
├── test_sequencer.py        # Sequencer and microcode tests (18 tests)
├── test_fusion_core.py      # Integration tests (6 tests)
└── test_golden.py           # Golden model comparison tests (14 tests)
```

### Test Categories

| File | Tests | Category | Description |
|---|---|---|---|
| `test_fp_pool.py` | 16 | Unit | Individual FP operations (mul, add, sub, rsqrt, neg, cmp) |
| `test_register_file.py` | 10 | Unit | Register file read/write, load port, priority |
| `test_sequencer.py` | 18 | Integration | Microcode execution, instruction types, full programs |
| `test_fusion_core.py` | 6 | Integration | Full pipeline with sensor interface |
| `test_golden.py` | 14 | Verification | FPGA vs Python golden model comparison |

---

## Test Modules

### test_fp_pool.py — FP Arithmetic Units

Tests each FP operation in isolation:

| Test Class | Tests | What It Verifies |
|---|---|---|
| `TestFPMul` | 4 | Multiplication: positive, negative, zero, small values |
| `TestFPAdd` | 4 | Addition and subtraction: positive, negative, mixed |
| `TestFPRsqrt` | 2 | Reciprocal square root: normal values, edge cases |
| `TestFPNeg` | 2 | Negation: positive → negative, negative → positive |
| `TestFPCmp` | 2 | Comparison: less-than, greater-than |
| `TestFPAbs` | 2 | Absolute value: positive, negative |

Each test:
1. Creates an `FPPool` instance
2. Encodes input values using `FPNumber`
3. Drives the inputs and start signal
4. Waits for the appropriate latency
5. Decodes the output and compares against expected value

### test_register_file.py — Register File

| Test Class | Tests | What It Verifies |
|---|---|---|
| `TestRegisterFileBasic` | 4 | Single read/write, dual read, load port, write priority |
| `TestRegisterFileMultiple` | 6 | Multiple registers, overwrite, defaults, multi-channel load |

### test_sequencer.py — Sequencer and Microcode

| Test Class | Tests | What It Verifies |
|---|---|---|
| `TestSequencerBasic` | 3 | HALT-only program, NOP+HALT, busy signal |
| `TestSequencerIntegration` | 9 | WAIT, LOAD_CONST, MUL, ADD, SUB, NEG, RSQRT, parallel MUL, chained ops, HalfGravity program, full AHRS program, restart |
| `TestMicrocodeProgram` | 6 | Program structure: ends with HALT, not empty, valid wait counts, register addresses in range, constants defined, instruction counts |

### test_fusion_core.py — Full Pipeline

Tests the complete `FusionCore` with sensor interface:

| Test | What It Verifies |
|---|---|
| `test_core_completes` | Core processes a sample and asserts `done` |
| `test_core_quaternion_output` | Quaternion output is valid (non-zero, normalized) |
| `test_core_stationary` | Stationary sensor produces near-identity quaternion |
| `test_core_mag_valid_high` | 9-axis mode with magnetometer |
| `test_core_mag_valid_low` | 6-axis mode without magnetometer |
| `test_core_multiple_samples` | Multiple consecutive samples process correctly |

### test_golden.py — Golden Model Comparison

Tests the FPGA simulation against a Python golden model that implements the same algorithm:

| Test | What It Verifies |
|---|---|
| `test_stationary_sensor` | Quaternion stays near identity for stationary data |
| `test_rotation_tracking` | Quaternion tracks a known rotation |
| `test_multi_sample_convergence` | Filter converges over multiple samples |
| `test_gain_ramp` | Initialisation gain ramp matches expected behavior |
| `test_csv_data_*` | Comparison using real sensor data from CSV |

---

## Golden Model

The golden model is a pure-Python implementation of the AHRS algorithm that matches the FPGA microcode exactly. It's used as the reference for verification.

### Location

The golden model is defined in:
- [`tests/test_golden.py`](../tests/test_golden.py) — test-local copy
- [`sim/compare_c_vs_fpga.py`](../sim/compare_c_vs_fpga.py) — standalone copy

### What It Implements

The golden model implements the same 10-phase algorithm as the microcode:

1. HalfGravity (NWU convention)
2. Accelerometer normalize
3. Accelerometer feedback (cross product)
4. HalfMagnetic (NWU convention)
5. Magnetometer cross product + normalize
6. Magnetometer feedback (cross product)
7. Gyroscope scale + feedback combine
8. Quaternion integration (quaternion-vector product)
9. Quaternion update (q + dq)
10. Quaternion normalize

It also includes the initialisation gain ramp.

### What It Does NOT Implement

- Rejection logic (acceleration/magnetic rejection)
- Bias estimation
- Gyroscope range checking
- Recovery trigger

These features are also not yet implemented in the FPGA microcode, so the golden model is a faithful reference.

### Using the Golden Model Directly

```python
from tests.test_golden import GoldenModel  # or from sim/compare_c_vs_fpga.py

model = GoldenModel(gain=0.5, delta_time=0.01)

# Process one sample
gyro = [0.0, 0.0, 0.0]       # deg/s
accel = [0.0, 0.0, 1.0]      # g (gravity on Z)
mag = [20.0, 0.0, 0.0]       # µT

q = model.update(gyro, accel, mag)
print(f"Quaternion: {q}")  # [w, x, y, z]
```

---

## C-vs-FPGA Comparison

The `compare_c_vs_fpga.py` script provides a comprehensive comparison between three implementations:

### Running Comparisons

```bash
# Quick: C vs Python golden model (no Amaranth simulation)
pdm run python sim/compare_c_vs_fpga.py --mode golden --samples 20

# Medium: Python golden model vs FPGA simulation
pdm run python sim/compare_c_vs_fpga.py --mode fpga --samples 20

# Full: All three comparisons
pdm run python sim/compare_c_vs_fpga.py --mode full --samples 20
```

### Comparison Modes

| Mode | Comparisons | Speed | Purpose |
|---|---|---|---|
| `golden` | C vs Golden | Fast (~1s) | Verify algorithm match |
| `fpga` | Golden vs FPGA | Slow (~30s for 20 samples) | Verify FP precision impact |
| `full` | All three | Slow | Complete verification |

### Error Metrics

The comparison reports two error metrics:

1. **Euclidean distance** — `√(Σ(qi - qi')²)` between quaternion components
2. **Geodesic (angular) distance** — minimum rotation angle between orientations, in degrees

### Sample Rate Detection

The script auto-detects the sample rate from the CSV time column and uses the same `delta_time` for all three implementations, ensuring a fair comparison.

---

## VCD Waveform Debugging

### Generating VCD Files

```bash
# From simulation runner
pdm run python sim/run_sim.py --samples 5 --vcd debug.vcd

# Sequencer-only (cleaner signals)
pdm run python sim/run_sim.py --sequencer-only --samples 5 --vcd seq_debug.vcd
```

### Viewing VCD Files

```bash
gtkwave debug.vcd
```

### Key Signals to Monitor

| Signal Path | Description |
|---|---|
| `top.core_fsm` | Main FSM state |
| `top.sensor_fsm` | Sensor interface FSM |
| `top.seq_fsm` | Sequencer FSM |
| `top.seq_pc` | Program counter |
| `top.seq_busy` | Sequencer busy |
| `top.seq_done` | Sequencer done |
| `top.mul0_start` / `top.mul0_done` | Multiplier 0 activity |
| `top.add_start` / `top.add_done` | Adder activity |
| `top.wb0_pending` | Write-back slot 0 status |
| `top.r0` through `top.r3` | Quaternion registers |

---

## Writing New Tests

### Test Template

```python
import pytest
from amaranth.sim import Simulator
from amaranth_fp.testing import FPNumber
from fusion_fpga.fp_config import FP_FMT

# Create FP encoder/decoder
fp = FPNumber(we=FP_FMT.we, wf=FP_FMT.wf)


class TestMyFeature:
    """Tests for my new feature."""

    def test_basic_operation(self):
        """Test that the basic operation works."""
        from fusion_fpga.my_module import MyModule

        dut = MyModule()
        sim = Simulator(dut)
        sim.add_clock(1e-8)  # 100 MHz

        async def testbench(ctx):
            # Setup
            ctx.set(dut.input_a, fp.encode(3.14))
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            # Wait for result
            for _ in range(20):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            # Verify
            result = fp.decode(ctx.get(dut.output))
            assert abs(result - expected) < 1e-4, \
                f"Expected {expected}, got {result}"

        sim.add_testbench(testbench)
        sim.run()
```

### Testing Conventions

1. **Use `FPNumber`** for encoding/decoding FP values
2. **Use `pytest` classes** to group related tests
3. **Use descriptive names** like `test_mul_positive_numbers`
4. **Set reasonable tolerances** — FP32 tests use `1e-4` to `1e-6`
5. **Always wait for `done`** signals with a timeout loop
6. **Add timeout assertions** to catch hangs:
   ```python
   assert ctx.get(dut.done), f"Operation did not complete in {max_cycles} cycles"
   ```

### Shared Fixtures

The `conftest.py` provides shared fixtures:

```python
# conftest.py
import pytest
from amaranth_fp.testing import FPNumber
from fusion_fpga.fp_config import FP_FMT

@pytest.fixture
def fp():
    """FP encoder/decoder for the active format."""
    return FPNumber(we=FP_FMT.we, wf=FP_FMT.wf)
```

Use in tests:

```python
def test_something(self, fp):
    encoded = fp.encode(1.5)
    decoded = fp.decode(encoded)
    assert abs(decoded - 1.5) < 1e-6
```

---

## Continuous Integration

### GitHub Actions Example

```yaml
# .github/workflows/test.yml
name: Tests
on: [push, pull_request]

jobs:
  test:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v4

      - uses: actions/setup-python@v5
        with:
          python-version: '3.11'

      - name: Install PDM
        run: pip install pdm

      - name: Clone amaranth-fp
        run: |
          git clone https://github.com/key2/amaranth-fp.git ../amaranth-fp

      - name: Install dependencies
        working-directory: fpga
        run: pdm install

      - name: Run tests
        working-directory: fpga
        run: pdm run pytest tests/ -v --tb=short

      - name: Run golden comparison
        working-directory: fpga
        run: pdm run python sim/compare_c_vs_fpga.py --mode golden --samples 10
```

### Expected Test Duration

| Test File | Approximate Duration |
|---|---|
| `test_fp_pool.py` | ~0.3s |
| `test_register_file.py` | ~0.2s |
| `test_sequencer.py` | ~1.5s |
| `test_fusion_core.py` | ~0.5s |
| `test_golden.py` | ~0.3s |
| **Total** | **~2.8s** |
