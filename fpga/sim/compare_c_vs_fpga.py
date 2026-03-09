#!/usr/bin/env python3
"""Compare Fusion C library (via imufusion) vs FPGA Amaranth simulation.

Runs both the original C reference implementation and the FPGA sequencer
simulation on the same sensor data, then compares quaternion outputs.

Three comparison modes:
  1. C (imufusion) vs Python golden model  — fast, tests algorithm match
  2. Python golden model vs FPGA sim       — tests FP precision impact
  3. C (imufusion) vs FPGA sim             — end-to-end comparison

Usage::

    pdm run python sim/compare_c_vs_fpga.py [--samples N] [--mode MODE]

Modes:
    golden   — C vs Python golden model only (fast, no Amaranth sim)
    fpga     — Python golden model vs FPGA simulation
    full     — All three comparisons (C vs golden vs FPGA)
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from pathlib import Path

import numpy as np

# ──────────────────────────────────────────────────────────────────────
# Paths
# ──────────────────────────────────────────────────────────────────────

PROJECT_ROOT = Path(__file__).resolve().parent.parent.parent  # .../Fusion
FPGA_ROOT = Path(__file__).resolve().parent.parent            # .../Fusion/fpga
CSV_PATH = PROJECT_ROOT / "Examples" / "Python" / "sensor_data.csv"

# Ensure FPGA source is importable
sys.path.insert(0, str(FPGA_ROOT / "src"))


# ──────────────────────────────────────────────────────────────────────
# Sensor data loader
# ──────────────────────────────────────────────────────────────────────

def load_sensor_data(csv_path: Path, max_samples: int = 100):
    """Load sensor data from CSV.

    Returns
    -------
    list of dict
        Each dict has keys: time, gx, gy, gz, ax, ay, az, mx, my, mz.
    """
    samples = []
    with open(csv_path, newline="") as f:
        reader = csv.reader(f)
        next(reader)  # skip header
        for i, row in enumerate(reader):
            if i >= max_samples:
                break
            samples.append({
                "time": float(row[0]),
                "gx": float(row[1]), "gy": float(row[2]), "gz": float(row[3]),
                "ax": float(row[4]), "ay": float(row[5]), "az": float(row[6]),
                "mx": float(row[7]), "my": float(row[8]), "mz": float(row[9]),
            })
    return samples


def detect_sample_rate(samples) -> float:
    """Detect the sample rate from the time column of loaded sensor data.

    Returns the sample rate in Hz, computed from the median time delta
    between consecutive samples.
    """
    if len(samples) < 2:
        return 100.0  # default fallback
    deltas = [samples[i + 1]["time"] - samples[i]["time"]
              for i in range(min(len(samples) - 1, 20))]
    median_dt = sorted(deltas)[len(deltas) // 2]
    if median_dt <= 0:
        return 100.0
    return round(1.0 / median_dt)


# ──────────────────────────────────────────────────────────────────────
# Quaternion error metric
# ──────────────────────────────────────────────────────────────────────

def quat_error(q1, q2):
    """Euclidean distance between two quaternions (w,x,y,z)."""
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(q1, q2)))


def quat_error_geodesic(q1, q2):
    """Geodesic (angular) distance between two unit quaternions, in degrees.

    Returns the minimum rotation angle between the two orientations.
    """
    dot = sum(a * b for a, b in zip(q1, q2))
    dot = max(-1.0, min(1.0, abs(dot)))  # abs handles q ≡ -q
    return math.degrees(2.0 * math.acos(dot))


# ──────────────────────────────────────────────────────────────────────
# Python golden model (copied from test_golden.py for self-containment)
# ──────────────────────────────────────────────────────────────────────

from fusion_fpga.fp_config import (
    FP_FMT,
    HALF_DEG_TO_RAD,
    DEFAULT_GAIN,
    INITIAL_GAIN,
    INITIALISATION_PERIOD,
)


class GoldenModel:
    """Python reference of the AHRS algorithm matching the microcode.

    Includes the initialisation gain ramp from the C reference.
    No rejection logic, no bias correction.
    Uses the NWU convention.
    """

    def __init__(self, gain: float = DEFAULT_GAIN, delta_time: float = 0.01):
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.gain = gain
        self.delta_time = delta_time
        # Gain ramp state (matches C reference)
        self.ramped_gain = INITIAL_GAIN
        # rampedGainStep in C = (INITIAL_GAIN - gain) / INITIALISATION_PERIOD
        # Per-sample decrement = rampedGainStep * deltaTime
        self.gain_step = (INITIAL_GAIN - gain) / INITIALISATION_PERIOD * delta_time
        self.initialising = True

    def half_gravity(self):
        qw, qx, qy, qz = self.q
        return [
            qx * qz - qw * qy,
            qy * qz + qw * qx,
            qw * qw - 0.5 + qz * qz,
        ]

    def half_magnetic(self):
        qw, qx, qy, qz = self.q
        return [
            qx * qy + qw * qz,
            qw * qw - 0.5 + qy * qy,
            qy * qz - qw * qx,
        ]

    @staticmethod
    def normalize_vector(v):
        norm_sq = sum(x * x for x in v)
        if norm_sq < 1e-30:
            return [0.0, 0.0, 0.0]
        inv_norm = 1.0 / math.sqrt(norm_sq)
        return [x * inv_norm for x in v]

    @staticmethod
    def cross_product(a, b):
        return [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]

    @staticmethod
    def quaternion_vector_product(q, v):
        qw, qx, qy, qz = q
        vx, vy, vz = v
        return [
            -(qx * vx + qy * vy + qz * vz),
            qw * vx + qy * vz - qz * vy,
            qw * vy - qx * vz + qz * vx,
            qw * vz + qx * vy - qy * vx,
        ]

    @staticmethod
    def normalize_quaternion(q):
        norm_sq = sum(x * x for x in q)
        if norm_sq < 1e-30:
            return [1.0, 0.0, 0.0, 0.0]
        inv_norm = 1.0 / math.sqrt(norm_sq)
        return [x * inv_norm for x in q]

    def update(self, gyro, accel, mag):
        """One AHRS update step matching the microcode."""
        # Gain ramp (matches C reference)
        if self.initialising:
            self.ramped_gain -= self.gain_step
            if self.ramped_gain < self.gain or self.gain == 0.0:
                self.ramped_gain = self.gain
                self.initialising = False
        current_gain = self.ramped_gain

        hg = self.half_gravity()
        na = self.normalize_vector(accel)
        af = self.cross_product(na, hg)
        hm = self.half_magnetic()
        mc = self.cross_product(hg, mag)
        nmc = self.normalize_vector(mc)
        mf = self.cross_product(nmc, hm)

        hgy = [g * HALF_DEG_TO_RAD for g in gyro]
        total_fb = [af[i] + mf[i] for i in range(3)]
        scaled_fb = [fb * current_gain for fb in total_fb]
        adj = [hgy[i] + scaled_fb[i] for i in range(3)]

        v = [a * self.delta_time for a in adj]
        dq = self.quaternion_vector_product(self.q, v)
        q_new = [self.q[i] + dq[i] for i in range(4)]
        self.q = self.normalize_quaternion(q_new)
        return list(self.q)


# ──────────────────────────────────────────────────────────────────────
# C reference runner (imufusion)
# ──────────────────────────────────────────────────────────────────────

def run_c_reference(samples, sample_rate=100):
    """Run the C Fusion library on sensor data.

    Configures imufusion to match the simplified FPGA algorithm as closely
    as possible:
    - NWU convention
    - Fixed gain = 0.5
    - Gyroscope range = 0 (unlimited)
    - Very high rejection thresholds (effectively disabled)
    - No bias correction

    Parameters
    ----------
    samples : list of dict
        Sensor data from :func:`load_sensor_data`.
    sample_rate : float
        Sample rate in Hz.

    Returns
    -------
    list of tuple
        Each element is (w, x, y, z) quaternion after that sample.
    """
    import imufusion

    ahrs = imufusion.Ahrs()
    ahrs.settings = imufusion.Settings(
        imufusion.CONVENTION_NWU,
        0.5,       # gain
        0.0,       # gyroscope range (0 = unlimited)
        1000.0,    # acceleration rejection (very high = disabled)
        1000.0,    # magnetic rejection (very high = disabled)
        0,         # recovery trigger period (0 = disabled)
    )

    results = []
    for s in samples:
        gyro = np.array([s["gx"], s["gy"], s["gz"]])
        accel = np.array([s["ax"], s["ay"], s["az"]])
        mag = np.array([s["mx"], s["my"], s["mz"]])
        dt = 1.0 / sample_rate

        ahrs.update(gyro, accel, mag, dt)
        q = ahrs.quaternion
        results.append((q.w, q.x, q.y, q.z))

    return results


# ──────────────────────────────────────────────────────────────────────
# Python golden model runner
# ──────────────────────────────────────────────────────────────────────

def run_golden_model(samples, delta_time=0.01):
    """Run the Python golden model on sensor data.

    Parameters
    ----------
    samples : list of dict
        Sensor data.
    delta_time : float
        The deltaTime per sample.  Defaults to 0.01 (100 Hz).
        Pass ``1.0/sample_rate`` to match the CSV sample rate.

    Returns
    -------
    list of tuple
        Each element is (w, x, y, z) quaternion after that sample.
    """
    model = GoldenModel(gain=DEFAULT_GAIN, delta_time=delta_time)

    results = []
    for s in samples:
        gyro = [s["gx"], s["gy"], s["gz"]]
        accel = [s["ax"], s["ay"], s["az"]]
        mag = [s["mx"], s["my"], s["mz"]]
        q = model.update(gyro, accel, mag)
        results.append(tuple(q))
    return results


# ──────────────────────────────────────────────────────────────────────
# FPGA simulation runner
# ──────────────────────────────────────────────────────────────────────

def run_fpga_simulation(samples, delta_time=None, progress=True):
    """Run the FPGA sequencer simulation on sensor data.

    Loads FP-encoded float values directly into the sequencer's register
    file (bypassing the sensor interface / Fix2FP conversion), then runs
    the microcode program for each sample.

    Parameters
    ----------
    samples : list of dict
        Sensor data from :func:`load_sensor_data`.
    delta_time : float or None
        Override the DELTA_TIME constant in the sequencer.
        Pass ``1.0/sample_rate`` to match the CSV sample rate.
    progress : bool
        Print progress to stdout.

    Returns
    -------
    list of tuple
        Each element is (w, x, y, z) quaternion after that sample.
    """
    from amaranth.sim import Simulator
    from amaranth_fp.testing import FPNumber

    from fusion_fpga.sequencer import Sequencer
    from fusion_fpga.microcode import (
        Q_W, Q_X, Q_Y, Q_Z,
        GX, GY, GZ, AX, AY, AZ, MX, MY, MZ,
    )

    fp = FPNumber(we=FP_FMT.we, wf=FP_FMT.wf)
    dut = Sequencer(delta_time=delta_time)
    results = []

    async def testbench(ctx):
        # Pre-load identity quaternion
        ctx.set(dut.load_en, 1)
        for addr, val in [(Q_W, 1.0), (Q_X, 0.0), (Q_Y, 0.0), (Q_Z, 0.0)]:
            ctx.set(dut.load_addr, addr)
            ctx.set(dut.load_data, fp.encode(val))
            await ctx.tick()

        for i, s in enumerate(samples):
            if progress:
                print(f"\r  FPGA sim: sample {i + 1}/{len(samples)}...", end="", flush=True)

            # Load sensor data as FP-encoded floats
            sensor_map = {
                GX: s["gx"], GY: s["gy"], GZ: s["gz"],
                AX: s["ax"], AY: s["ay"], AZ: s["az"],
                MX: s["mx"], MY: s["my"], MZ: s["mz"],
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
            max_cycles = 1500
            for _ in range(max_cycles):
                if ctx.get(dut.done):
                    break
                await ctx.tick()

            if not ctx.get(dut.done):
                print(f"\n  WARNING: Sample {i} did not complete in {max_cycles} cycles!")
                results.append((float("nan"),) * 4)
                continue

            # Read quaternion via external read port
            await ctx.tick()
            q = []
            for reg_addr in [Q_W, Q_X, Q_Y, Q_Z]:
                ctx.set(dut.reg_rd_addr, reg_addr)
                await ctx.tick()
                raw = ctx.get(dut.reg_rd_data)
                q.append(fp.decode(raw))

            results.append(tuple(q))

        if progress:
            print()  # newline after progress

    sim = Simulator(dut)
    sim.add_clock(1e-8)  # 100 MHz
    sim.add_testbench(testbench)
    sim.run()

    return results


# ──────────────────────────────────────────────────────────────────────
# Comparison and reporting
# ──────────────────────────────────────────────────────────────────────

def print_header(title: str):
    """Print a section header."""
    print()
    print("=" * 72)
    print(f"  {title}")
    print("=" * 72)


def print_comparison_table(label_a: str, label_b: str, results_a, results_b,
                           max_rows: int = 50):
    """Print a side-by-side comparison table of quaternion results."""
    n = min(len(results_a), len(results_b))

    # Column widths
    hdr_a = f"{label_a} (w, x, y, z)"
    hdr_b = f"{label_b} (w, x, y, z)"

    print(f"\n{'#':>5} | {hdr_a:<44} | {hdr_b:<44} | {'Err':>10} | {'Deg':>8}")
    print(f"{'-'*5}-+-{'-'*44}-+-{'-'*44}-+-{'-'*10}-+-{'-'*8}")

    errors_eucl = []
    errors_deg = []

    for i in range(n):
        qa = results_a[i]
        qb = results_b[i]

        err_e = quat_error(qa, qb)
        err_d = quat_error_geodesic(qa, qb)
        errors_eucl.append(err_e)
        errors_deg.append(err_d)

        if i < max_rows or i == n - 1:
            sa = f"({qa[0]:+.6f},{qa[1]:+.6f},{qa[2]:+.6f},{qa[3]:+.6f})"
            sb = f"({qb[0]:+.6f},{qb[1]:+.6f},{qb[2]:+.6f},{qb[3]:+.6f})"
            print(f"{i + 1:5d} | {sa:<44} | {sb:<44} | {err_e:10.8f} | {err_d:8.4f}")
        elif i == max_rows:
            print(f"{'...':>5} | {'...':^44} | {'...':^44} | {'...':>10} | {'...':>8}")

    return errors_eucl, errors_deg


def print_statistics(errors_eucl, errors_deg, label: str):
    """Print error statistics."""
    if not errors_eucl:
        print(f"\n  No data for {label}.")
        return

    mean_e = sum(errors_eucl) / len(errors_eucl)
    max_e = max(errors_eucl)
    rms_e = math.sqrt(sum(e * e for e in errors_eucl) / len(errors_eucl))

    mean_d = sum(errors_deg) / len(errors_deg)
    max_d = max(errors_deg)
    rms_d = math.sqrt(sum(d * d for d in errors_deg) / len(errors_deg))

    print(f"\n  {label} — Error Statistics ({len(errors_eucl)} samples):")
    print(f"    Euclidean:  mean={mean_e:.6f}  max={max_e:.6f}  rms={rms_e:.6f}")
    print(f"    Geodesic:   mean={mean_d:.4f}°  max={max_d:.4f}°  rms={rms_d:.4f}°")


# ──────────────────────────────────────────────────────────────────────
# Main
# ──────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description="Compare Fusion C library vs FPGA Amaranth simulation",
    )
    parser.add_argument(
        "--samples", type=int, default=20,
        help="Number of sensor samples to process (default: 20)",
    )
    parser.add_argument(
        "--csv", type=str, default=None,
        help="Path to sensor_data.csv (default: auto-detect)",
    )
    parser.add_argument(
        "--mode", choices=["golden", "fpga", "full"], default="full",
        help="Comparison mode: golden (C vs golden), fpga (golden vs FPGA), "
             "full (all three) (default: full)",
    )
    parser.add_argument(
        "--sample-rate", type=float, default=None,
        help="CSV sample rate in Hz (default: auto-detect from time column)",
    )
    args = parser.parse_args()

    # Resolve CSV path
    csv_path = Path(args.csv) if args.csv else CSV_PATH
    if not csv_path.exists():
        print(f"ERROR: CSV file not found: {csv_path}")
        sys.exit(1)

    # Load data
    samples = load_sensor_data(csv_path, max_samples=args.samples)
    n = len(samples)

    # Detect or use provided sample rate
    if args.sample_rate is not None:
        sample_rate = args.sample_rate
    else:
        sample_rate = detect_sample_rate(samples)

    # Common deltaTime for ALL comparisons (C, golden, FPGA)
    dt = 1.0 / sample_rate

    print_header("Fusion C vs FPGA Comparison")
    print(f"  CSV:         {csv_path}")
    print(f"  Samples:     {n}")
    print(f"  Sample rate: {sample_rate:.0f} Hz (detected from CSV)")
    print(f"  deltaTime:   {dt} s (used by C, golden, AND FPGA)")
    print(f"  FP Format:   we={FP_FMT.we}, wf={FP_FMT.wf} ({FP_FMT.width}-bit)")
    print(f"  Gain:        {DEFAULT_GAIN}")
    print(f"  Mode:        {args.mode}")
    print(f"\n  All three implementations use the SAME deltaTime = {dt} s")
    print(f"  for a fair comparison.  Differences are algorithm/precision only.")

    # ── Run C reference ──
    if args.mode in ("golden", "full"):
        print_header("Running C Reference (imufusion)")
        t0 = time.time()
        c_results = run_c_reference(samples, sample_rate=sample_rate)
        t1 = time.time()
        print(f"  Completed in {t1 - t0:.3f}s  (dt={dt})")

    # ── Run Python golden model (same dt as C) ──
    if args.mode in ("golden", "fpga", "full"):
        print_header("Running Python Golden Model")
        t0 = time.time()
        golden_results = run_golden_model(samples, delta_time=dt)
        t1 = time.time()
        print(f"  Completed in {t1 - t0:.3f}s  (dt={dt})")

    # ── Run FPGA simulation (same dt as C) ──
    if args.mode in ("fpga", "full"):
        print_header(f"Running FPGA Simulation ({n} samples, dt={dt})")
        t0 = time.time()
        fpga_results = run_fpga_simulation(samples, delta_time=dt, progress=True)
        t1 = time.time()
        print(f"  Completed in {t1 - t0:.1f}s")

    # ── Comparison 1: C vs Golden (same dt, same algorithm intent) ──
    if args.mode in ("golden", "full"):
        print_header("Comparison 1: C (imufusion) vs Python Golden Model")
        print(f"  Both use dt = {dt} s ({sample_rate:.0f} Hz)")
        print(f"  C: float32 arithmetic, golden: float64 arithmetic")
        print(f"  Differences: C has rejection logic (disabled), rounding diffs")
        errs_e, errs_d = print_comparison_table(
            "C ref", "Golden", c_results, golden_results,
        )
        print_statistics(errs_e, errs_d, "C vs Golden (same dt)")

    # ── Comparison 2: Golden vs FPGA (same dt, same algorithm) ──
    if args.mode in ("fpga", "full"):
        print_header("Comparison 2: Python Golden Model vs FPGA Simulation")
        print(f"  Both use dt = {dt} s ({sample_rate:.0f} Hz)")
        print(f"  Golden: float64 arithmetic")
        print(f"  FPGA:   {FP_FMT.width}-bit FP (we={FP_FMT.we}, wf={FP_FMT.wf})")
        print(f"  Same algorithm, same dt — differences are FP precision only")
        errs_e, errs_d = print_comparison_table(
            "Golden", "FPGA", golden_results, fpga_results,
        )
        print_statistics(errs_e, errs_d, "Golden vs FPGA (FP precision)")

    # ── Comparison 3: C vs FPGA (end-to-end, same dt) ──
    if args.mode == "full":
        print_header("Comparison 3: C (imufusion) vs FPGA Simulation")
        print(f"  End-to-end comparison, both using dt = {dt} s")
        print(f"  C:    float32 C code")
        print(f"  FPGA: {FP_FMT.width}-bit FP (we={FP_FMT.we}, wf={FP_FMT.wf})")
        errs_e, errs_d = print_comparison_table(
            "C ref", "FPGA", c_results, fpga_results,
        )
        print_statistics(errs_e, errs_d, "C vs FPGA (end-to-end)")

    # ── Summary ──
    print_header("Summary")
    if args.mode in ("golden", "full"):
        max_e = max(quat_error(c_results[i], golden_results[i]) for i in range(n))
        max_d = max(quat_error_geodesic(c_results[i], golden_results[i]) for i in range(n))
        print(f"  C vs Golden (same dt):  max Euclidean = {max_e:.8f}, "
              f"max angular = {max_d:.6f}°")

    if args.mode in ("fpga", "full"):
        max_e = max(quat_error(golden_results[i], fpga_results[i]) for i in range(n))
        max_d = max(quat_error_geodesic(golden_results[i], fpga_results[i]) for i in range(n))
        print(f"  Golden vs FPGA (FP):    max Euclidean = {max_e:.8f}, "
              f"max angular = {max_d:.6f}°")

    if args.mode == "full":
        max_e = max(quat_error(c_results[i], fpga_results[i]) for i in range(n))
        max_d = max(quat_error_geodesic(c_results[i], fpga_results[i]) for i in range(n))
        print(f"  C vs FPGA (end-to-end): max Euclidean = {max_e:.8f}, "
              f"max angular = {max_d:.6f}°")

    print()


if __name__ == "__main__":
    main()
