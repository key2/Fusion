"""Fusion AHRS algorithm implemented in Amaranth HDL for FPGA.

This package provides a complete FPGA implementation of the Madgwick/Fusion
AHRS (Attitude and Heading Reference System) algorithm using the amaranth-fp
floating-point library.

Key classes:
    FusionTop: Top-level module with sensor inputs, config bus, quaternion output
    FusionCore: Core processing pipeline (sensor conversion + AHRS computation)
    Sequencer: Micro-coded AHRS computation engine
    SensorInterface: Configurable sensor data converter (any bit width)
    ConfigBus: Runtime configuration interface
"""

__version__ = "0.1.0"

from .fusion_top import FusionTop
from .fusion_core import FusionCore
from .sequencer import Sequencer
from .sensor_if import SensorInterface
from .config_bus import ConfigBus
from .fp_config import FP_FMT, FP_SINGLE, FP_REDUCED
