"""Simulation runner for Fusion FPGA.

Reads sensor data from CSV, runs through the FPGA simulation,
and outputs VCD waveforms and quaternion results.

Usage::

    pdm run python sim/run_sim.py [--samples N] [--csv PATH]
"""
import argparse
import csv
import math
import sys
from pathlib import Path

# Add project source to path
sys.path.insert(0, str(Path(__file__).parent.parent / "src"))

from amaranth import *
from amaranth.sim import Simulator

from amaranth_fp.testing import FPNumber

from fusion_fpga.fp_config import FP_FMT, SENSOR_BITS
from fusion_fpga.fusion_core import FusionCore
from fusion_fpga.sequencer import Sequencer
from fusion_fpga.microcode import (
    Q_W, Q_X, Q_Y, Q_Z,
    GX, GY, GZ, AX, AY, AZ, MX, MY, MZ,
)


def load_sensor_data(csv_path: Path, max_samples: int = 100):
    """Load sensor data from CSV file.

    The CSV has columns::

        Time (s), Gyroscope X (deg/s), Gyroscope Y (deg/s), Gyroscope Z (deg/s),
        Accelerometer X (g), Accelerometer Y (g), Accelerometer Z (g),
        Magnetometer X (uT), Magnetometer Y (uT), Magnetometer Z (uT)

    Returns a list of dicts with keys: time, gx, gy, gz, ax, ay, az, mx, my, mz.
    All values are Python floats.
    """
    samples = []
    with open(csv_path, newline="") as f:
        reader = csv.reader(f)
        header = next(reader)  # skip header
        for i, row in enumerate(reader):
            if i >= max_samples:
                break
            samples.append({
                "time": float(row[0]),
                "gx": float(row[1]),
                "gy": float(row[2]),
                "gz": float(row[3]),
                "ax": float(row[4]),
                "ay": float(row[5]),
                "az": float(row[6]),
                "mx": float(row[7]),
                "my": float(row[8]),
                "mz": float(row[9]),
            })
    return samples


def float_to_sensor(val: float) -> int:
    """Convert a float sensor value to a 20-bit signed integer.

    The sensor interface uses Fix2FP with int_width=20, frac_width=0,
    so the FP value equals the integer value.  We scale and clamp to
    the 20-bit signed range.

    For gyroscope (deg/s) and accelerometer (g), the values are typically
    small floats.  We scale them to use more of the integer range:
    - Gyro: values up to ~2000 deg/s → scale by 100 → ±200000 (fits 20-bit)
    - Accel: values up to ~16g → scale by 10000 → ±160000 (fits 20-bit)
    - Mag: values up to ~100 uT → scale by 1000 → ±100000 (fits 20-bit)

    However, since the microcode doesn't apply any inverse scaling, we
    pass the raw float values rounded to integers.  This means the
    algorithm sees integer approximations of the sensor values.
    """
    ival = int(round(val))
    max_val = (1 << (SENSOR_BITS - 1)) - 1
    min_val = -(1 << (SENSOR_BITS - 1))
    return max(min_val, min(max_val, ival))


def main():
    parser = argparse.ArgumentParser(description="Fusion FPGA Simulation Runner")
    parser.add_argument(
        "--samples", type=int, default=10,
        help="Number of sensor samples to process (default: 10)",
    )
    parser.add_argument(
        "--csv", type=str, default=None,
        help="Path to sensor_data.csv (default: auto-detect)",
    )
    parser.add_argument(
        "--vcd", type=str, default="fusion_sim.vcd",
        help="VCD output file (default: fusion_sim.vcd)",
    )
    parser.add_argument(
        "--sequencer-only", action="store_true",
        help="Run at sequencer level (pre-load FP values directly)",
    )
    args = parser.parse_args()

    # Find CSV file
    if args.csv:
        csv_path = Path(args.csv)
    else:
        csv_path = Path(__file__).parent.parent.parent / "Examples" / "Python" / "sensor_data.csv"

    if not csv_path.exists():
        print(f"ERROR: CSV file not found: {csv_path}")
        sys.exit(1)

    # Load data
    samples = load_sensor_data(csv_path, max_samples=args.samples)
    print(f"Loaded {len(samples)} samples from {csv_path}")

    # FP encoder/decoder
    fp = FPNumber(we=FP_FMT.we, wf=FP_FMT.wf)

    if args.sequencer_only:
        _run_sequencer_sim(samples, fp, args.vcd)
    else:
        _run_core_sim(samples, fp, args.vcd)


def _run_sequencer_sim(samples, fp, vcd_path):
    """Run simulation at the Sequencer level with pre-loaded FP values.

    This bypasses the sensor interface and loads FP-encoded values
    directly into the register file, giving a cleaner comparison
    with the golden model.
    """
    dut = Sequencer()
    results = []

    async def testbench(ctx):
        # Pre-load identity quaternion
        ctx.set(dut.load_en, 1)
        for addr, val in [(Q_W, 1.0), (Q_X, 0.0), (Q_Y, 0.0), (Q_Z, 0.0)]:
            ctx.set(dut.load_addr, addr)
            ctx.set(dut.load_data, fp.encode(val))
            await ctx.tick()

        for i, sample in enumerate(samples):
            # Load sensor data
            sensor_map = {
                GX: sample["gx"], GY: sample["gy"], GZ: sample["gz"],
                AX: sample["ax"], AY: sample["ay"], AZ: sample["az"],
                MX: sample["mx"], MY: sample["my"], MZ: sample["mz"],
            }
            ctx.set(dut.load_en, 1)
            for addr, val in sensor_map.items():
                ctx.set(dut.load_addr, addr)
                ctx.set(dut.load_data, fp.encode(val))
                await ctx.tick()
            ctx.set(dut.load_en, 0)
            await ctx.tick()

            # Start sequencer
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)

            # Wait for completion
            for _ in range(1500):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            if not ctx.get(dut.done):
                print(f"  WARNING: Sample {i} did not complete!")
                continue

            # Read quaternion
            await ctx.tick()
            q = []
            for reg_addr in [Q_W, Q_X, Q_Y, Q_Z]:
                ctx.set(dut.reg_rd_addr, reg_addr)
                await ctx.tick()
                raw = ctx.get(dut.reg_rd_data)
                q.append(fp.decode(raw))

            results.append((sample["time"], q))
            print(f"  Sample {i:3d} t={sample['time']:.3f}s: "
                  f"q=[{q[0]:+.6f}, {q[1]:+.6f}, {q[2]:+.6f}, {q[3]:+.6f}]")

    sim = Simulator(dut)
    sim.add_clock(1e-8)
    sim.add_testbench(testbench)

    print(f"\nRunning sequencer-level simulation ({len(samples)} samples)...")
    with sim.write_vcd(vcd_path):
        sim.run()

    print(f"\nSimulation complete. VCD written to {vcd_path}")
    print(f"Processed {len(results)} samples successfully.")


def _run_core_sim(samples, fp, vcd_path):
    """Run simulation at the FusionCore level with integer sensor inputs.

    Uses the full pipeline: sensor_if → sequencer → quaternion output.
    """
    dut = FusionCore()
    results = []

    async def testbench(ctx):
        for i, sample in enumerate(samples):
            # Set sensor data (integer values)
            ctx.set(dut.gyro_x, float_to_sensor(sample["gx"]))
            ctx.set(dut.gyro_y, float_to_sensor(sample["gy"]))
            ctx.set(dut.gyro_z, float_to_sensor(sample["gz"]))
            ctx.set(dut.accel_x, float_to_sensor(sample["ax"]))
            ctx.set(dut.accel_y, float_to_sensor(sample["ay"]))
            ctx.set(dut.accel_z, float_to_sensor(sample["az"]))
            ctx.set(dut.mag_x, float_to_sensor(sample["mx"]))
            ctx.set(dut.mag_y, float_to_sensor(sample["my"]))
            ctx.set(dut.mag_z, float_to_sensor(sample["mz"]))

            # Trigger processing
            ctx.set(dut.valid, 1)
            await ctx.tick()
            ctx.set(dut.valid, 0)

            # Wait for completion
            for _ in range(2000):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            if not ctx.get(dut.done):
                print(f"  WARNING: Sample {i} did not complete!")
                continue

            # Read quaternion output
            await ctx.tick()
            q = [
                fp.decode(ctx.get(dut.quat_w)),
                fp.decode(ctx.get(dut.quat_x)),
                fp.decode(ctx.get(dut.quat_y)),
                fp.decode(ctx.get(dut.quat_z)),
            ]

            results.append((sample["time"], q))
            print(f"  Sample {i:3d} t={sample['time']:.3f}s: "
                  f"q=[{q[0]:+.6f}, {q[1]:+.6f}, {q[2]:+.6f}, {q[3]:+.6f}]")

    sim = Simulator(dut)
    sim.add_clock(1e-8)
    sim.add_testbench(testbench)

    print(f"\nRunning FusionCore simulation ({len(samples)} samples)...")
    with sim.write_vcd(vcd_path):
        sim.run()

    print(f"\nSimulation complete. VCD written to {vcd_path}")
    print(f"Processed {len(results)} samples successfully.")


if __name__ == "__main__":
    main()
