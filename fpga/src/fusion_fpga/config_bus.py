"""Configuration bus: simple register-based interface for host processor.

Provides a Wishbone-lite style bus for a host processor to configure
AHRS parameters at runtime.  All configuration values are stored as
32-bit registers, addressed by an 8-bit address.

Register Map
------------
===  ============================  ====  ===================================
Addr Name                          R/W   Description
===  ============================  ====  ===================================
0x00 GAIN                          RW    FP gain value
0x01 GYRO_RANGE                    RW    FP gyro range (0 = unlimited)
0x02 ACCEL_REJECTION               RW    FP accel rejection threshold
0x03 MAG_REJECTION                 RW    FP mag rejection threshold
0x04 RECOVERY_TRIGGER              RW    Recovery trigger period (integer)
0x05 CONTROL                       RW    bit 0 = start, bit 1 = reset_quat
0x10–0x18 GYRO_MISALIGNMENT[0..8]  RW    3×3 gyro misalignment matrix
0x19–0x1B GYRO_SENSITIVITY[0..2]   RW    Gyro sensitivity (diagonal)
0x1C–0x1E GYRO_OFFSET[0..2]        RW    Gyro offset (bias)
0x20–0x28 ACCEL_MISALIGNMENT[0..8] RW    3×3 accel misalignment matrix
0x29–0x2B ACCEL_SENSITIVITY[0..2]  RW    Accel sensitivity (diagonal)
0x2C–0x2E ACCEL_OFFSET[0..2]       RW    Accel offset (bias)
0x30–0x38 MAG_SOFT_IRON[0..8]      RW    3×3 mag soft-iron matrix
0x39–0x3B MAG_HARD_IRON[0..2]      RW    Mag hard-iron offset
===  ============================  ====  ===================================
"""
from __future__ import annotations

from amaranth import *


class ConfigBus(Elaboratable):
    """Simple register-based configuration interface.

    Provides a Wishbone-lite style bus for host processor to configure
    AHRS parameters.  All config values are stored as 32-bit registers.

    Ports
    -----
    addr : Signal(8), in
        Register address (up to 256 registers).
    wr_data : Signal(32), in
        Write data.
    rd_data : Signal(32), out
        Read data.
    wr_en : Signal, in
        Write enable.
    rd_en : Signal, in
        Read enable.

    Configuration Outputs
    ---------------------
    gain, gyro_range, accel_rejection, mag_rejection : Signal(32), out
        AHRS settings.
    recovery_trigger : Signal(32), out
        Recovery trigger period (integer).
    start : Signal, out
        Pulse to start processing (from CONTROL register bit 0).
    reset_quat : Signal, out
        Pulse to reset quaternion to identity (from CONTROL register bit 1).
    gyro_misalignment : list of 9 × Signal(32), out
        3×3 gyroscope misalignment matrix.
    gyro_sensitivity : list of 3 × Signal(32), out
        Gyroscope sensitivity.
    gyro_offset : list of 3 × Signal(32), out
        Gyroscope offset.
    accel_misalignment : list of 9 × Signal(32), out
        3×3 accelerometer misalignment matrix.
    accel_sensitivity : list of 3 × Signal(32), out
        Accelerometer sensitivity.
    accel_offset : list of 3 × Signal(32), out
        Accelerometer offset.
    mag_soft_iron : list of 9 × Signal(32), out
        3×3 magnetometer soft-iron matrix.
    mag_hard_iron : list of 3 × Signal(32), out
        Magnetometer hard-iron offset.
    """

    def __init__(self):
        # Bus interface
        self.addr = Signal(8)
        self.wr_data = Signal(32)
        self.rd_data = Signal(32)
        self.wr_en = Signal()
        self.rd_en = Signal()

        # AHRS settings
        self.gain = Signal(32)
        self.gyro_range = Signal(32)
        self.accel_rejection = Signal(32)
        self.mag_rejection = Signal(32)
        self.recovery_trigger = Signal(32)

        # Control (active-high pulses, self-clearing)
        self.start = Signal()
        self.reset_quat = Signal()

        # Gyroscope calibration
        self.gyro_misalignment = [Signal(32, name=f"gyro_mis_{i}") for i in range(9)]
        self.gyro_sensitivity = [Signal(32, name=f"gyro_sens_{i}") for i in range(3)]
        self.gyro_offset = [Signal(32, name=f"gyro_off_{i}") for i in range(3)]

        # Accelerometer calibration
        self.accel_misalignment = [Signal(32, name=f"accel_mis_{i}") for i in range(9)]
        self.accel_sensitivity = [Signal(32, name=f"accel_sens_{i}") for i in range(3)]
        self.accel_offset = [Signal(32, name=f"accel_off_{i}") for i in range(3)]

        # Magnetometer calibration
        self.mag_soft_iron = [Signal(32, name=f"mag_si_{i}") for i in range(9)]
        self.mag_hard_iron = [Signal(32, name=f"mag_hi_{i}") for i in range(3)]

    def elaborate(self, platform) -> Module:
        m = Module()

        # Build a flat list of (address, signal) pairs for the register bank
        reg_map: list[tuple[int, Signal]] = []

        # AHRS settings: 0x00–0x04
        reg_map.append((0x00, self.gain))
        reg_map.append((0x01, self.gyro_range))
        reg_map.append((0x02, self.accel_rejection))
        reg_map.append((0x03, self.mag_rejection))
        reg_map.append((0x04, self.recovery_trigger))
        # 0x05 = CONTROL (handled specially)

        # Gyro calibration: 0x10–0x1E
        for i in range(9):
            reg_map.append((0x10 + i, self.gyro_misalignment[i]))
        for i in range(3):
            reg_map.append((0x19 + i, self.gyro_sensitivity[i]))
        for i in range(3):
            reg_map.append((0x1C + i, self.gyro_offset[i]))

        # Accel calibration: 0x20–0x2E
        for i in range(9):
            reg_map.append((0x20 + i, self.accel_misalignment[i]))
        for i in range(3):
            reg_map.append((0x29 + i, self.accel_sensitivity[i]))
        for i in range(3):
            reg_map.append((0x2C + i, self.accel_offset[i]))

        # Mag calibration: 0x30–0x3B
        for i in range(9):
            reg_map.append((0x30 + i, self.mag_soft_iron[i]))
        for i in range(3):
            reg_map.append((0x39 + i, self.mag_hard_iron[i]))

        # ==================================================================
        # Control register (self-clearing pulses)
        # ==================================================================
        control_reg = Signal(32, name="control_reg")

        # start and reset_quat are single-cycle pulses
        m.d.comb += [
            self.start.eq(control_reg[0]),
            self.reset_quat.eq(control_reg[1]),
        ]
        # Auto-clear control register each cycle
        m.d.sync += control_reg.eq(0)

        # ==================================================================
        # Write logic
        # ==================================================================
        with m.If(self.wr_en):
            with m.Switch(self.addr):
                # Control register
                with m.Case(0x05):
                    m.d.sync += control_reg.eq(self.wr_data)

                # All other registers
                for addr, sig in reg_map:
                    with m.Case(addr):
                        m.d.sync += sig.eq(self.wr_data)

        # ==================================================================
        # Read logic
        # ==================================================================
        with m.If(self.rd_en):
            with m.Switch(self.addr):
                with m.Case(0x05):
                    m.d.comb += self.rd_data.eq(control_reg)

                for addr, sig in reg_map:
                    with m.Case(addr):
                        m.d.comb += self.rd_data.eq(sig)

                with m.Default():
                    m.d.comb += self.rd_data.eq(0)
        with m.Else():
            m.d.comb += self.rd_data.eq(0)

        return m
