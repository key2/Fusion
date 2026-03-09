# Changelog

All notable changes to the Fusion FPGA project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.1.0] — 2026-03-09

### Added

- **FusionTop** — Top-level module with sensor inputs, configuration bus, and quaternion output
- **FusionCore** — Core processing pipeline orchestrating sensor conversion and AHRS computation
- **Sequencer** — Micro-coded sequencer FSM with 193-instruction AHRS program
- **SensorInterface** — Configurable-width sensor data converter (Fix2FP, time-multiplexed)
- **FPPool** — Shared FP arithmetic units (2×MUL, 1×ADD, 1×RSQRT, 1×ABS, 1×CMP)
- **RegisterFile** — 48-entry FP register file with dual-read, single-write ports
- **ConfigBus** — Wishbone-lite configuration interface with calibration registers
- **Microcode** — Complete AHRS algorithm in 10 phases (HalfGravity through quaternion normalize)
- Configurable sensor bit width (12-bit to 24-bit)
- Multi-rate magnetometer support (`mag_valid` signal for 6-axis/9-axis switching)
- Switchable FP precision (FP32 and FP16-like reduced format)
- Initialisation gain ramp matching the C reference implementation
- 64 passing tests covering all modules
- Golden model comparison tests (FPGA vs Python reference)
- C-vs-FPGA comparison script (`sim/compare_c_vs_fpga.py`)
- VCD waveform simulation runner (`sim/run_sim.py`)
- Comprehensive documentation (README, architecture doc, API reference, guides)

### Accuracy

- Max quaternion Euclidean error vs C reference: 6.2 × 10⁻⁴
- Max angular error vs C reference: 0.000°
- FP precision contribution: < 0.001%

[0.1.0]: https://github.com/key2/fusion-fpga/releases/tag/v0.1.0
