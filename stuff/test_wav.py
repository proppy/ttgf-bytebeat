# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for pure 8 kHz WAV/PCM I/O helpers in `stuff/wav.py`."""

from __future__ import annotations

from pathlib import Path
import wave

import pytest

import stuff.wav as wav_mod
from stuff.wav import (
    SAMPLE_RATE,
    quantize_voltages_8bit,
    read_wav_8bit,
    write_wav,
    write_wav_16bit,
)


def test_wav_module_pure_io_surface() -> None:
    """Ensure `stuff/wav.py` exposes strictly WAV/PCM I/O and no bytebeat CV-sweep helpers."""
    assert set(wav_mod.__all__) == {
        "SAMPLE_RATE",
        "quantize_voltages_8bit",
        "read_wav_8bit",
        "write_wav",
        "write_wav_16bit",
    }
    for sweep_symbol in (
        "ADC_SWEEP_FRAMES",
        "DEFAULT_PARAM_SWEEP_DWELL",
        "PARAM_SWEEP_INIT",
        "PARAM_SWEEP_STEPS",
        "param_sweep_cv_events",
        "param_sweep_schedule",
        "render_param_sweep_golden",
    ):
        assert not hasattr(wav_mod, sweep_symbol), (
            f"CV-sweep helper {sweep_symbol!r} must live in bytebeat/formulas.py, not stuff/wav.py"
        )


def test_wav_roundtrip_and_16bit_header(tmp_path: Path) -> None:
    """Verify 8-bit WAV roundtrip and 16-bit signed mono header/clamping."""
    samples = bytes([0, 1, 127, 128, 254, 255])
    wav8 = tmp_path / "out8.wav"
    write_wav(wav8, samples)
    assert read_wav_8bit(wav8) == samples

    wav16 = tmp_path / "out16.wav"
    write_wav_16bit(wav16, [-0.5, 0.0, 2.5, 5.0, 5.5], vdd=5.0)
    with wave.open(str(wav16), "rb") as wf:
        assert wf.getnchannels() == 1
        assert wf.getsampwidth() == 2
        assert wf.getframerate() == SAMPLE_RATE
        assert wf.getnframes() == 5
    with pytest.raises(ValueError, match="Expected 8 kHz 8-bit mono WAV"):
        read_wav_8bit(wav16)


def test_quantize_voltages_8bit() -> None:
    """Verify voltage quantization clamps cleanly to `[0, 255]` and rejects non-positive LSB."""
    vdd = 5.0
    lsb = vdd / 256.0
    codes = [0, 1, 64, 127, 128, 254, 255]
    volts = [c * lsb for c in codes]
    assert list(quantize_voltages_8bit(volts, lsb)) == codes
    assert list(quantize_voltages_8bit([-0.2, 5.2], lsb)) == [0, 255]
    with pytest.raises(ValueError, match="lsb_v must be positive"):
        quantize_voltages_8bit([0.0], 0.0)
