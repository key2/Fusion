"""Pytest configuration for Fusion FPGA tests."""

import pytest
from fusion_fpga.fp_config import FP_FMT


@pytest.fixture
def fp_fmt():
    """Return the active FP format."""
    return FP_FMT
