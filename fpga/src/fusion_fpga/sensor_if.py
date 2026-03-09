"""Sensor interface: converts 9 channels of fixed-point sensor data to FP.

Accepts raw signed sensor data (gyro x/y/z, accel x/y/z, mag x/y/z) of
configurable bit width, converts each channel from fixed-point to the
internal FloPoCo FP format using a single time-multiplexed
:class:`~amaranth_fp.conversions.Fix2FP` converter, and loads the converted
values into the sequencer's register file.

The conversion takes 9 × (3 + 1) = 36 cycles — well within the 5000-cycle
budget per sample at 20 kHz.

Example
-------
Default 20-bit sensors::

    si = SensorInterface()

12-bit ADC::

    si = SensorInterface(sensor_bits=12)

24-bit high-resolution::

    si = SensorInterface(sensor_bits=24, fmt=FP_SINGLE)
"""
from __future__ import annotations

from amaranth import *

from amaranth_fp.conversions import Fix2FP
from amaranth_fp.format import FPFormat

from .fp_config import FP_FMT, SENSOR_BITS
from .microcode import GX, GY, GZ, AX, AY, AZ, MX, MY, MZ


# Register addresses for each sensor channel (matches register_file.py)
_SENSOR_REG_MAP = [GX, GY, GZ, AX, AY, AZ, MX, MY, MZ]
NUM_CHANNELS = 9
FIX2FP_LATENCY = 3


class SensorInterface(Elaboratable):
    """Converts 9 channels of signed sensor data to FP format.

    Uses a single :class:`Fix2FP` converter, time-multiplexed across
    all 9 channels.  A channel counter FSM feeds one channel per
    conversion cycle (3 clock cycles each).

    Parameters
    ----------
    fmt : :class:`~amaranth_fp.format.FPFormat`, optional
        Target floating-point format.  Defaults to :data:`FP_FMT`.
    sensor_bits : int, optional
        Bit width of each signed sensor input channel.  Defaults to
        :data:`SENSOR_BITS` (20).  Common values: 12, 16, 20, 22, 24.

    Ports
    -----
    gyro_x, gyro_y, gyro_z : Signal(signed(sensor_bits)), in
        Gyroscope raw data (deg/s, signed fixed-point).
    accel_x, accel_y, accel_z : Signal(signed(sensor_bits)), in
        Accelerometer raw data (g, signed fixed-point).
    mag_x, mag_y, mag_z : Signal(signed(sensor_bits)), in
        Magnetometer raw data (signed fixed-point).
    valid : Signal, in
        Pulse high for 1 cycle when new sensor data is available.
    ready : Signal, out
        Pulsed high for 1 cycle when all 9 conversions are complete
        and data has been loaded into the register file.
    load_en : Signal, out
        Register file direct-load enable.
    load_addr : Signal(6), out
        Register file direct-load address.
    load_data : Signal(fmt.width), out
        Register file direct-load data.
    """

    def __init__(self, fmt: FPFormat | None = None, *, sensor_bits: int = SENSOR_BITS):
        self.fmt = fmt or FP_FMT
        self.sensor_bits = sensor_bits

        # Input: 9 channels of signed sensor data
        self.gyro_x = Signal(signed(sensor_bits))
        self.gyro_y = Signal(signed(sensor_bits))
        self.gyro_z = Signal(signed(sensor_bits))
        self.accel_x = Signal(signed(sensor_bits))
        self.accel_y = Signal(signed(sensor_bits))
        self.accel_z = Signal(signed(sensor_bits))
        self.mag_x = Signal(signed(sensor_bits))
        self.mag_y = Signal(signed(sensor_bits))
        self.mag_z = Signal(signed(sensor_bits))

        self.valid = Signal()   # Input strobe
        self.ready = Signal()   # Output: conversion complete

        # Register file load interface
        self.load_en = Signal()
        self.load_addr = Signal(6)
        self.load_data = Signal(self.fmt.width)

    def elaborate(self, platform) -> Module:
        m = Module()
        fmt = self.fmt
        sensor_bits = self.sensor_bits

        # ==================================================================
        # Fix2FP converter (single instance, time-multiplexed)
        # ==================================================================
        m.submodules.fix2fp = fix2fp = Fix2FP(
            int_width=sensor_bits,
            frac_width=0,
            signed=True,
            fmt=fmt,
        )

        # ==================================================================
        # Latched sensor inputs (captured on valid strobe)
        # Use Array for dynamic indexing with Signal indices.
        # ==================================================================
        latched_list = [Signal(sensor_bits, name=f"latched_{i}")
                        for i in range(NUM_CHANNELS)]
        latched = Array(latched_list)

        # Input signal array for muxing
        inputs = [
            self.gyro_x, self.gyro_y, self.gyro_z,
            self.accel_x, self.accel_y, self.accel_z,
            self.mag_x, self.mag_y, self.mag_z,
        ]

        # ==================================================================
        # Channel counter and pipeline tracking
        # ==================================================================
        ch_in = Signal(range(NUM_CHANNELS + 1), name="ch_in")    # Next channel to feed
        ch_out = Signal(range(NUM_CHANNELS + 1), name="ch_out")  # Next channel to capture
        pipe_ctr = Signal(range(64), name="pipe_ctr")  # Pipeline cycle counter

        # Register address lookup table
        reg_addr_table = Array(
            [Signal(6, name=f"reg_addr_{i}", init=_SENSOR_REG_MAP[i])
             for i in range(NUM_CHANNELS)]
        )

        # ==================================================================
        # Default outputs
        # ==================================================================
        m.d.comb += [
            self.ready.eq(0),
            self.load_en.eq(0),
            self.load_addr.eq(0),
            self.load_data.eq(0),
            fix2fp.fix_in.eq(0),
        ]

        # ==================================================================
        # FSM
        # ==================================================================
        with m.FSM(name="sensor_fsm"):

            with m.State("IDLE"):
                with m.If(self.valid):
                    # Latch all 9 inputs
                    for i in range(NUM_CHANNELS):
                        m.d.sync += latched_list[i].eq(inputs[i])
                    m.d.sync += [
                        ch_in.eq(0),
                        ch_out.eq(0),
                        pipe_ctr.eq(0),
                    ]
                    m.next = "CONVERT"

            with m.State("CONVERT"):
                # Feed the next channel into the converter if available
                with m.If(ch_in < NUM_CHANNELS):
                    # Drive converter input from latched data
                    m.d.comb += fix2fp.fix_in.eq(latched[ch_in])
                    m.d.sync += ch_in.eq(ch_in + 1)

                # Track pipeline: after FIX2FP_LATENCY cycles from first
                # input, outputs start arriving.
                # We use a simple approach: count cycles since we started
                # feeding, and capture outputs when they're ready.
                m.d.sync += pipe_ctr.eq(pipe_ctr + 1)

                # Output is available FIX2FP_LATENCY cycles after input
                # was fed. First output arrives at pipe_ctr == FIX2FP_LATENCY.
                with m.If((pipe_ctr >= FIX2FP_LATENCY) & (ch_out < NUM_CHANNELS)):
                    m.d.comb += [
                        self.load_en.eq(1),
                        self.load_addr.eq(reg_addr_table[ch_out]),
                        self.load_data.eq(fix2fp.fp_out),
                    ]
                    m.d.sync += ch_out.eq(ch_out + 1)

                    # Check if this was the last channel
                    with m.If(ch_out == NUM_CHANNELS - 1):
                        m.next = "DONE"

            with m.State("DONE"):
                m.d.comb += self.ready.eq(1)
                m.next = "IDLE"

        return m
