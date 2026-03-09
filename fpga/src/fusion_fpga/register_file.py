"""Register file for FP operands.

Stores 48 FP values in FloPoCo internal format.
Dual-read, single-write port for the sequencer, plus a direct-load
port used by the :class:`~fusion_fpga.sensor_if.SensorInterface` to
inject converted sensor values.
"""
from __future__ import annotations

from amaranth import *

from amaranth_fp.format import FPFormat

from .fp_config import FP_FMT


class RegisterFile(Elaboratable):
    """48-entry register file storing FP values.

    Register map (from ARCHITECTURE.md):

    ===  ====  ===================================
    Addr Name  Description
    ===  ====  ===================================
    0-3  q     Quaternion state (w, x, y, z)
    4-6  g     Gyroscope input (x, y, z)
    7-9  a     Accelerometer input (x, y, z)
    10-12 m    Magnetometer input (x, y, z)
    13-15 hg   HalfGravity result (x, y, z)
    16-18 na   Normalized accelerometer (x, y, z)
    19-21 af   Accel feedback (x, y, z)
    22-24 mc   Mag cross product (x, y, z)
    25-27 nmc  Normalized mag cross (x, y, z)
    28-30 hm   HalfMagnetic result (x, y, z)
    31-33 mf   Mag feedback (x, y, z)
    34-36 hgy  Half gyroscope scaled (x, y, z)
    37-39 adj  Adjusted half gyroscope (x, y, z)
    40-43 dq   Quaternion delta (w, x, y, z)
    44   tmp0  Scratch register
    45   tmp1  Scratch register
    46   tmp2  Scratch register
    47   tmp3  Scratch register
    ===  ====  ===================================

    Total: 48 registers × ``FP_FMT.width`` bits.

    Ports
    -----
    rd_addr_a : Signal(range(48)), in
        Read port A address.
    rd_data_a : Signal(width), out
        Read port A data (combinatorial).
    rd_addr_b : Signal(range(48)), in
        Read port B address.
    rd_data_b : Signal(width), out
        Read port B data (combinatorial).
    wr_en : Signal, in
        Write enable (synchronous).
    wr_addr : Signal(range(48)), in
        Write address.
    wr_data : Signal(width), in
        Write data.
    load_en : Signal, in
        Direct load enable (for sensor interface).
    load_addr : Signal(range(48)), in
        Direct load address.
    load_data : Signal(width), in
        Direct load data.
    """

    NUM_REGS = 48

    def __init__(self, fmt: FPFormat | None = None):
        self.fmt = fmt or FP_FMT
        self.width = self.fmt.width  # FloPoCo internal width

        # Read port A
        self.rd_addr_a = Signal(range(self.NUM_REGS))
        self.rd_data_a = Signal(self.width)

        # Read port B
        self.rd_addr_b = Signal(range(self.NUM_REGS))
        self.rd_data_b = Signal(self.width)

        # Write port
        self.wr_en = Signal()
        self.wr_addr = Signal(range(self.NUM_REGS))
        self.wr_data = Signal(self.width)

        # Direct load port (for sensor interface to load calibrated values)
        self.load_en = Signal()
        self.load_addr = Signal(range(self.NUM_REGS))
        self.load_data = Signal(self.width)

    def elaborate(self, platform) -> Module:
        """Build the register file hardware.

        Creates a 48-entry array of FP-width signals with two
        combinatorial read ports and one synchronous write port
        (with a secondary direct-load port for the sensor interface).
        """
        m = Module()

        # Storage array
        regs = Array(
            [Signal(self.width, name=f"r{i}") for i in range(self.NUM_REGS)]
        )

        # Read ports (combinatorial)
        m.d.comb += [
            self.rd_data_a.eq(regs[self.rd_addr_a]),
            self.rd_data_b.eq(regs[self.rd_addr_b]),
        ]

        # Write port (synchronous, write takes priority over load)
        with m.If(self.wr_en):
            m.d.sync += regs[self.wr_addr].eq(self.wr_data)
        with m.Elif(self.load_en):
            m.d.sync += regs[self.load_addr].eq(self.load_data)

        return m
