"""Top-level Fusion AHRS FPGA module.

Combines the :class:`~fusion_fpga.fusion_core.FusionCore` (processing)
and :class:`~fusion_fpga.config_bus.ConfigBus` (configuration) into a
single top-level module with all external ports.

External Interface
------------------
- Sensor data input ports (9 × configurable-width signed)
- Configuration bus ports (Wishbone-lite)
- Quaternion output ports (4 × FP width)
- Status signals (busy, done)
- Multi-rate magnetometer control (``mag_valid``)

Example
-------
Default 20-bit sensors::

    top = FusionTop()

12-bit ADC with reduced FP precision::

    top = FusionTop(fmt=FP_REDUCED, sensor_bits=12)
"""
from __future__ import annotations

from amaranth import *

from amaranth_fp.format import FPFormat

from .fp_config import FP_FMT, SENSOR_BITS
from .fusion_core import FusionCore
from .config_bus import ConfigBus


class FusionTop(Elaboratable):
    """Top-level Fusion AHRS FPGA module.

    Parameters
    ----------
    fmt : :class:`~amaranth_fp.format.FPFormat`, optional
        Floating-point format.  Defaults to :data:`FP_FMT`.
    sensor_bits : int, optional
        Bit width of each signed sensor input channel.  Defaults to
        :data:`SENSOR_BITS` (20).

    Ports
    -----
    Sensor Inputs (``sensor_bits``-wide signed):
        gyro_x, gyro_y, gyro_z, accel_x, accel_y, accel_z,
        mag_x, mag_y, mag_z

    Control:
        sample_valid : Signal, in — pulse when new sensor data is ready
        mag_valid : Signal, in — assert with ``sample_valid`` when mag
            data is fresh; when low the AHRS runs in 6-axis mode
        quat_valid : Signal, out — pulse when new quaternion is ready
        busy : Signal, out — high while processing

    Quaternion Output (FP format):
        quat_w, quat_x, quat_y, quat_z

    Configuration Bus:
        cfg_addr, cfg_wr_data, cfg_rd_data, cfg_wr_en, cfg_rd_en
    """

    def __init__(self, fmt: FPFormat | None = None, *, sensor_bits: int = SENSOR_BITS):
        self.fmt = fmt or FP_FMT
        self.sensor_bits = sensor_bits

        # --- Sensor inputs ---
        self.gyro_x = Signal(signed(sensor_bits))
        self.gyro_y = Signal(signed(sensor_bits))
        self.gyro_z = Signal(signed(sensor_bits))
        self.accel_x = Signal(signed(sensor_bits))
        self.accel_y = Signal(signed(sensor_bits))
        self.accel_z = Signal(signed(sensor_bits))
        self.mag_x = Signal(signed(sensor_bits))
        self.mag_y = Signal(signed(sensor_bits))
        self.mag_z = Signal(signed(sensor_bits))

        # --- Control ---
        self.sample_valid = Signal()  # Pulse when new sensor data ready
        self.mag_valid = Signal()     # Assert with sample_valid when mag fresh
        self.quat_valid = Signal()    # Pulse when new quaternion ready
        self.busy = Signal()          # High while processing

        # --- Quaternion output ---
        self.quat_w = Signal(self.fmt.width)
        self.quat_x = Signal(self.fmt.width)
        self.quat_y = Signal(self.fmt.width)
        self.quat_z = Signal(self.fmt.width)

        # --- Configuration bus ---
        self.cfg_addr = Signal(8)
        self.cfg_wr_data = Signal(32)
        self.cfg_rd_data = Signal(32)
        self.cfg_wr_en = Signal()
        self.cfg_rd_en = Signal()

    def elaborate(self, platform) -> Module:
        m = Module()
        fmt = self.fmt

        # ==================================================================
        # Sub-modules
        # ==================================================================
        m.submodules.core = core = FusionCore(
            fmt, sensor_bits=self.sensor_bits,
        )
        m.submodules.config_bus = config_bus = ConfigBus()

        # ==================================================================
        # Wire sensor inputs to core
        # ==================================================================
        m.d.comb += [
            core.gyro_x.eq(self.gyro_x),
            core.gyro_y.eq(self.gyro_y),
            core.gyro_z.eq(self.gyro_z),
            core.accel_x.eq(self.accel_x),
            core.accel_y.eq(self.accel_y),
            core.accel_z.eq(self.accel_z),
            core.mag_x.eq(self.mag_x),
            core.mag_y.eq(self.mag_y),
            core.mag_z.eq(self.mag_z),
        ]

        # ==================================================================
        # Wire control signals
        # ==================================================================
        m.d.comb += [
            core.valid.eq(self.sample_valid),
            core.mag_valid.eq(self.mag_valid),
            self.quat_valid.eq(core.done),
            self.busy.eq(core.busy),
        ]

        # ==================================================================
        # Wire quaternion output
        # ==================================================================
        m.d.comb += [
            self.quat_w.eq(core.quat_w),
            self.quat_x.eq(core.quat_x),
            self.quat_y.eq(core.quat_y),
            self.quat_z.eq(core.quat_z),
        ]

        # ==================================================================
        # Wire configuration bus
        # ==================================================================
        m.d.comb += [
            config_bus.addr.eq(self.cfg_addr),
            config_bus.wr_data.eq(self.cfg_wr_data),
            self.cfg_rd_data.eq(config_bus.rd_data),
            config_bus.wr_en.eq(self.cfg_wr_en),
            config_bus.rd_en.eq(self.cfg_rd_en),
        ]

        return m
