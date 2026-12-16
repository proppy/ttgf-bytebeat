# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Chipathon 2026 (5.0 V) `cocotbext-ams` (`libngspice0`, `AMS_NGSPICE=1`) pytest suite.

Instantiates the shared AMS mixed-signal & WAV testbases in `stuff/top_cocotb_extams.py`
and `stuff/wav_cocotb_extams.py` for the `chipathon` (`MegaBytebeatChipathon`) target.
"""

from __future__ import annotations

import pytest

from stuff.top_cocotb_extams import (
    run_adc_ams_pvt,
    run_dac_ams_dc_vs_tran,
    run_dac_ams_pvt,
    run_mixed_signal_ams_end_to_end,
)
from stuff.wav_cocotb_extams import run_wav_ams, run_wav_param_sweep_ams

pytestmark = [pytest.mark.cocotb, pytest.mark.cocotb_extams]


def test_chipathon_mixed_signal_ams_end_to_end() -> None:
    """Run live 5.0 V `MixedSignalAmsBridge` end-to-end sweep + clamps + `analog_vcd`."""
    run_mixed_signal_ams_end_to_end("chipathon")


def test_chipathon_dac_ams_dc_vs_tran() -> None:
    """Verify 5.0 V 256-code BSIM3v3 DC LUT vs live transient across 3 windows."""
    run_dac_ams_dc_vs_tran("chipathon")


def test_chipathon_dac_ams_pvt() -> None:
    """Verify 5.0 V DAC transient settling & 127<->128 MSB carry across PVT corners."""
    run_dac_ams_pvt("chipathon")


def test_chipathon_adc_ams_pvt() -> None:
    """Verify 5.0 V 5x 8-bit ramp ADC trip linearity & live transient across PVT corners."""
    run_adc_ams_pvt("chipathon")


def test_chipathon_wav_ams() -> None:
    """Render and golden-verify 5.0 V 8-bit & 16-bit AMS WAVs."""
    run_wav_ams("chipathon")


def test_chipathon_wav_param_sweep_ams() -> None:
    """Render and golden-verify live 5.0 V MixedSignalAmsBridge CV-step WAVs."""
    run_wav_param_sweep_ams("chipathon")
