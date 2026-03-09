"""Fusion core: orchestrates sensor conversion and AHRS computation.

Ties together the :class:`~fusion_fpga.sensor_if.SensorInterface` (raw
sensor data → FP conversion) and the :class:`~fusion_fpga.sequencer.Sequencer`
(microcode-driven AHRS computation).

Per-sample processing pipeline:

1. When ``valid`` is asserted, latch sensor data and start conversion.
2. When conversion is complete (``SensorInterface.ready``), trigger the
   sequencer.
3. When the sequencer completes, assert ``done`` and expose the quaternion
   output.

Multi-rate magnetometer support
-------------------------------
Many sensor systems run gyro/accel at a high rate (e.g. 20 kHz) but the
magnetometer at a much lower rate (e.g. 100 Hz).  The ``mag_valid`` input
controls whether magnetometer data is used in a given sample:

- When ``mag_valid`` is **high** alongside ``valid``, the actual mag values
  are loaded into registers R10–R12 and the AHRS uses full 9-axis fusion.
- When ``mag_valid`` is **low**, zeros are loaded into R10–R12 so the
  microcode's mag cross-product produces zero feedback, effectively
  running in 6-axis (gyro + accel) mode for that sample.

FSM: ``IDLE → CONVERTING → LOAD_MAG → COMPUTING → READ_QUAT → DONE → IDLE``

Example
-------
::

    core = FusionCore(sensor_bits=16)
    # Wire mag_valid high only when magnetometer has new data
    m.d.comb += core.mag_valid.eq(mag_drdy)
"""
from __future__ import annotations

from amaranth import *

from amaranth_fp.format import FPFormat
from amaranth_fp.testing import FPNumber

from .fp_config import FP_FMT, SENSOR_BITS
from .sensor_if import SensorInterface
from .sequencer import Sequencer
from .microcode import MicroInstr, Q_W, Q_X, Q_Y, Q_Z, MX, MY, MZ


class FusionCore(Elaboratable):
    """Core AHRS processing pipeline.

    Orchestrates sensor conversion and AHRS computation with optional
    multi-rate magnetometer support.

    Parameters
    ----------
    fmt : :class:`~amaranth_fp.format.FPFormat`, optional
        Floating-point format.  Defaults to :data:`FP_FMT`.
    program : list of :class:`MicroInstr` or None, optional
        Custom microcode program.  Defaults to the full AHRS program.
    delta_time : float or None, optional
        Override the DELTA_TIME constant in the sequencer.
        When ``None`` (default), uses the value from :mod:`fp_config`.
    sensor_bits : int, optional
        Bit width of each signed sensor input channel.  Defaults to
        :data:`SENSOR_BITS` (20).

    Ports
    -----
    gyro_x, gyro_y, gyro_z : Signal(signed(sensor_bits)), in
        Gyroscope raw data.
    accel_x, accel_y, accel_z : Signal(signed(sensor_bits)), in
        Accelerometer raw data.
    mag_x, mag_y, mag_z : Signal(signed(sensor_bits)), in
        Magnetometer raw data.
    valid : Signal, in
        Pulse high for 1 cycle when new sensor data is available.
    mag_valid : Signal, in
        Assert high together with ``valid`` when magnetometer data is
        fresh.  When low, zeros are loaded into the mag registers so
        the AHRS runs in 6-axis mode for that sample.
    done : Signal, out
        Pulsed high for 1 cycle when processing is complete.
    busy : Signal, out
        High while processing.
    quat_w, quat_x, quat_y, quat_z : Signal(fmt.width), out
        Quaternion output in FP format.
    """

    def __init__(
        self,
        fmt: FPFormat | None = None,
        program: list[MicroInstr] | None = None,
        delta_time: float | None = None,
        *,
        sensor_bits: int = SENSOR_BITS,
    ):
        self.fmt = fmt or FP_FMT
        self.program = program
        self.delta_time = delta_time
        self.sensor_bits = sensor_bits

        # Sensor inputs (configurable bit width)
        self.gyro_x = Signal(signed(sensor_bits))
        self.gyro_y = Signal(signed(sensor_bits))
        self.gyro_z = Signal(signed(sensor_bits))
        self.accel_x = Signal(signed(sensor_bits))
        self.accel_y = Signal(signed(sensor_bits))
        self.accel_z = Signal(signed(sensor_bits))
        self.mag_x = Signal(signed(sensor_bits))
        self.mag_y = Signal(signed(sensor_bits))
        self.mag_z = Signal(signed(sensor_bits))

        # Control
        self.valid = Signal()       # New sample available
        self.mag_valid = Signal()   # Magnetometer data is fresh this sample
        self.done = Signal()        # Processing complete
        self.busy = Signal()        # Currently processing

        # Quaternion output (FP format)
        self.quat_w = Signal(self.fmt.width)
        self.quat_x = Signal(self.fmt.width)
        self.quat_y = Signal(self.fmt.width)
        self.quat_z = Signal(self.fmt.width)

    def elaborate(self, platform) -> Module:
        m = Module()
        fmt = self.fmt

        # ==================================================================
        # Sub-modules
        # ==================================================================
        m.submodules.sensor_if = sensor_if = SensorInterface(
            fmt, sensor_bits=self.sensor_bits,
        )
        if self.program is not None:
            m.submodules.sequencer = sequencer = Sequencer(
                program=self.program, fmt=fmt, delta_time=self.delta_time
            )
        else:
            m.submodules.sequencer = sequencer = Sequencer(
                fmt=fmt, delta_time=self.delta_time
            )

        # ==================================================================
        # Wire sensor inputs to sensor interface
        # ==================================================================
        m.d.comb += [
            sensor_if.gyro_x.eq(self.gyro_x),
            sensor_if.gyro_y.eq(self.gyro_y),
            sensor_if.gyro_z.eq(self.gyro_z),
            sensor_if.accel_x.eq(self.accel_x),
            sensor_if.accel_y.eq(self.accel_y),
            sensor_if.accel_z.eq(self.accel_z),
            sensor_if.mag_x.eq(self.mag_x),
            sensor_if.mag_y.eq(self.mag_y),
            sensor_if.mag_z.eq(self.mag_z),
        ]

        # ==================================================================
        # Wire sensor interface load port to sequencer register file
        # ==================================================================
        # Default: sensor_if drives the load port
        m.d.comb += [
            sequencer.load_en.eq(sensor_if.load_en),
            sequencer.load_addr.eq(sensor_if.load_addr),
            sequencer.load_data.eq(sensor_if.load_data),
        ]

        # ==================================================================
        # Multi-rate magnetometer: latch mag_valid on sample start
        # ==================================================================
        mag_valid_latched = Signal(name="mag_valid_latched")
        # FP-encoded zero for zeroing mag registers
        fp_enc = FPNumber(we=fmt.we, wf=fmt.wf)
        zero_enc = fp_enc.encode(0.0)
        mag_zero_idx = Signal(range(4), name="mag_zero_idx")

        # ==================================================================
        # Quaternion output latches
        # ==================================================================
        # Read quaternion from register file when sequencer is done.
        # We use a small FSM to read Q_W, Q_X, Q_Y, Q_Z sequentially
        # from the register file's external read port.
        quat_rd_idx = Signal(range(5), name="quat_rd_idx")

        # ==================================================================
        # Default outputs
        # ==================================================================
        m.d.comb += [
            self.done.eq(0),
            sensor_if.valid.eq(0),
            sequencer.start.eq(0),
        ]

        # ==================================================================
        # Main FSM
        # ==================================================================
        with m.FSM(name="core_fsm"):

            with m.State("IDLE"):
                m.d.comb += self.busy.eq(0)
                with m.If(self.valid):
                    m.d.comb += sensor_if.valid.eq(1)
                    m.d.sync += mag_valid_latched.eq(self.mag_valid)
                    m.next = "CONVERTING"

            with m.State("CONVERTING"):
                m.d.comb += self.busy.eq(1)
                with m.If(sensor_if.ready):
                    # If mag is not valid, zero out mag registers
                    with m.If(~mag_valid_latched):
                        m.d.sync += mag_zero_idx.eq(0)
                        m.next = "LOAD_MAG"
                    with m.Else():
                        m.d.comb += sequencer.start.eq(1)
                        m.next = "COMPUTING"

            with m.State("LOAD_MAG"):
                # Zero out mag registers R10, R11, R12 when mag_valid
                # was not asserted.  Takes 3 cycles.
                m.d.comb += [
                    self.busy.eq(1),
                    # Override the sensor_if load port
                    sequencer.load_en.eq(1),
                    sequencer.load_data.eq(zero_enc),
                ]
                mag_addrs = Array([
                    Signal(6, name="ma_x", init=MX),
                    Signal(6, name="ma_y", init=MY),
                    Signal(6, name="ma_z", init=MZ),
                ])
                m.d.comb += sequencer.load_addr.eq(mag_addrs[mag_zero_idx])

                with m.If(mag_zero_idx == 2):
                    m.d.comb += sequencer.start.eq(1)
                    m.next = "COMPUTING"
                with m.Else():
                    m.d.sync += mag_zero_idx.eq(mag_zero_idx + 1)

            with m.State("COMPUTING"):
                m.d.comb += self.busy.eq(1)
                with m.If(sequencer.done):
                    # Start reading quaternion registers
                    m.d.sync += quat_rd_idx.eq(0)
                    m.next = "READ_QUAT"

            with m.State("READ_QUAT"):
                # Read quaternion registers one at a time via the
                # sequencer's external read port.
                m.d.comb += self.busy.eq(1)

                # Drive the read address based on quat_rd_idx
                quat_addrs = Array([
                    Signal(6, name="qa_w", init=Q_W),
                    Signal(6, name="qa_x", init=Q_X),
                    Signal(6, name="qa_y", init=Q_Y),
                    Signal(6, name="qa_z", init=Q_Z),
                ])
                m.d.comb += sequencer.reg_rd_addr.eq(quat_addrs[quat_rd_idx])

                # Capture the read data (1 cycle delay for combinatorial read)
                # Since the register file read is combinatorial, we can
                # capture on the same cycle.
                with m.Switch(quat_rd_idx):
                    with m.Case(0):
                        m.d.sync += self.quat_w.eq(sequencer.reg_rd_data)
                    with m.Case(1):
                        m.d.sync += self.quat_x.eq(sequencer.reg_rd_data)
                    with m.Case(2):
                        m.d.sync += self.quat_y.eq(sequencer.reg_rd_data)
                    with m.Case(3):
                        m.d.sync += self.quat_z.eq(sequencer.reg_rd_data)

                with m.If(quat_rd_idx == 3):
                    m.next = "DONE"
                with m.Else():
                    m.d.sync += quat_rd_idx.eq(quat_rd_idx + 1)

            with m.State("DONE"):
                m.d.comb += [
                    self.done.eq(1),
                    self.busy.eq(0),
                ]
                m.next = "IDLE"

        return m
