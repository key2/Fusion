# Getting Started

This guide walks you through setting up the Fusion FPGA project, running your first simulation, and understanding the output.

## Prerequisites

### Required Software

| Software | Version | Purpose |
|---|---|---|
| Python | ≥ 3.9 | Runtime |
| [PDM](https://pdm-project.org/) | ≥ 2.0 | Package manager |
| [Amaranth HDL](https://amaranth-lang.org/) | ≥ 0.5 | Hardware description language |
| [amaranth-fp](https://github.com/key2/amaranth-fp) | latest | Floating-point operators |

### Optional Software

| Software | Purpose |
|---|---|
| [GTKWave](http://gtkwave.sourceforge.net/) | VCD waveform viewer |
| [imufusion](https://pypi.org/project/imufusion/) | C reference for comparison tests |
| [Yosys](https://yosyshq.net/yosys/) | Open-source synthesis (for resource estimates) |

### Install PDM

If you don't have PDM installed:

```bash
# Using pip
pip install pdm

# Or using pipx (recommended)
pipx install pdm
```

### Clone amaranth-fp

The project depends on `amaranth-fp`, which must be cloned locally:

```bash
cd ~/Downloads/amaranth  # or wherever you keep your projects
git clone https://github.com/key2/amaranth-fp.git
```

> **Note:** The `pyproject.toml` references `amaranth-fp` via a local file path. If your clone is in a different location, update the path in `pyproject.toml`.

## Installation

### 1. Clone the Repository

```bash
git clone <this-repo> fusion
cd fusion/fpga
```

### 2. Install Dependencies

```bash
pdm install
```

This installs all dependencies into a project-local virtual environment managed by PDM, including:
- `amaranth` — the HDL framework
- `amaranth-boards` — FPGA board definitions
- `amaranth-fp` — floating-point operators (from local path)
- `imufusion` — C reference library (for comparison tests)
- `pytest` — test framework (dev dependency)

### 3. Verify Installation

```bash
pdm run python -c "from fusion_fpga import FusionTop; print('OK')"
```

You should see `OK` printed.

## Running Tests

Run the full test suite to verify everything works:

```bash
pdm run pytest tests/ -v
```

Expected output:

```
tests/test_fp_pool.py::TestFPMul::test_mul_positive ...          PASSED
tests/test_fp_pool.py::TestFPMul::test_mul_negative ...          PASSED
...
tests/test_golden.py::TestGoldenModel::test_stationary_sensor    PASSED
...
============================== 64 passed in 2.73s ==============================
```

All 64 tests should pass. If any fail, check:
1. `amaranth-fp` is correctly installed and importable
2. Python version is ≥ 3.9
3. `imufusion` is installed (needed for golden model tests)

## Your First Simulation

### Option 1: Sequencer-Level Simulation (Recommended for Learning)

This runs the AHRS algorithm on sensor data from a CSV file, bypassing the sensor interface to load FP values directly:

```bash
pdm run python sim/run_sim.py --sequencer-only --samples 5
```

Output:

```
Loaded 5 samples from .../Examples/Python/sensor_data.csv

Running sequencer-level simulation (5 samples)...
  Sample   0 t=0.010s: q=[+0.999998, -0.000087, +0.001745, +0.000000]
  Sample   1 t=0.020s: q=[+0.999993, -0.000174, +0.003490, +0.000001]
  ...

Simulation complete. VCD written to fusion_sim.vcd
Processed 5 samples successfully.
```

### Option 2: Full Pipeline Simulation

This runs the complete pipeline including sensor interface (Fix2FP conversion):

```bash
pdm run python sim/run_sim.py --samples 5
```

### Option 3: C-vs-FPGA Comparison

Compare the FPGA simulation against the C reference implementation:

```bash
pdm run python sim/compare_c_vs_fpga.py --mode golden --samples 10
```

This runs in "golden" mode (fast, no Amaranth simulation) to compare the C library against the Python golden model. For a full comparison including the FPGA simulation:

```bash
pdm run python sim/compare_c_vs_fpga.py --mode full --samples 10
```

## Viewing VCD Waveforms

After running a simulation, open the VCD file in GTKWave:

```bash
gtkwave fusion_sim.vcd
```

Key signals to observe:

| Signal | Description |
|---|---|
| `core_fsm` | Main FSM state (IDLE → CONVERTING → COMPUTING → DONE) |
| `seq_fsm` | Sequencer state (IDLE → GAIN_RAMP → RUNNING → DONE) |
| `seq_pc` | Program counter (0–192) |
| `seq_busy` | High while sequencer is running |
| `seq_done` | Pulse when computation completes |
| `sensor_fsm` | Sensor interface state (IDLE → CONVERT → DONE) |

## Understanding the Output

### Quaternion Output

The AHRS produces a unit quaternion `(w, x, y, z)` representing the sensor's orientation:

- **Identity** `(1, 0, 0, 0)` — sensor is aligned with the reference frame
- **w** — scalar component (close to 1 for small rotations)
- **x, y, z** — vector components (proportional to rotation axis × sin(angle/2))

### FP Encoding

All internal values use the FloPoCo floating-point format:

```
[exception: 2 bits] [sign: 1 bit] [exponent: we bits] [fraction: wf bits]
```

For FP32 (`we=8, wf=23`), the total width is 34 bits. Use `FPNumber` from `amaranth_fp.testing` to encode/decode:

```python
from amaranth_fp.testing import FPNumber

fp = FPNumber(we=8, wf=23)
encoded = fp.encode(3.14)    # Python float → FloPoCo integer
decoded = fp.decode(encoded)  # FloPoCo integer → Python float
```

## Next Steps

- Read the [Configuration Guide](configuration.md) for all available options
- Read the [Integration Guide](integration.md) to connect to real FPGA hardware
- Read the [API Reference](api-reference.md) for detailed class documentation
- Read the [Testing Guide](testing.md) to learn how to write new tests
- Read the [Architecture Document](../ARCHITECTURE.md) for the full design rationale
