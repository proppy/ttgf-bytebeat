# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Minimal 8 kHz mono WAV/PCM I/O helpers shared across all lowering tiers."""

from __future__ import annotations

import array
from pathlib import Path
import wave

SAMPLE_RATE = 8000

__all__ = [
    "SAMPLE_RATE",
    "quantize_voltages_8bit",
    "read_wav_8bit",
    "write_wav",
    "write_wav_16bit",
]


def write_wav(path: Path, samples: bytes) -> None:
    """Write an 8 kHz 8-bit unsigned mono WAV file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(1)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(samples)


def read_wav_8bit(path: Path) -> bytes:
    """Read raw frames from an 8 kHz 8-bit unsigned mono WAV file."""
    with wave.open(str(path), "rb") as wf:
        if wf.getnchannels() != 1 or wf.getsampwidth() != 1 or wf.getframerate() != SAMPLE_RATE:
            raise ValueError(
                f"Expected 8 kHz 8-bit mono WAV at {path}, got "
                f"ch={wf.getnchannels()} width={wf.getsampwidth()} rate={wf.getframerate()}"
            )
        return wf.readframes(wf.getnframes())


def write_wav_16bit(path: Path, voltages: list[float], vdd: float) -> None:
    """Write an 8 kHz 16-bit signed mono WAV file scaled from `[0, vdd]` voltages."""
    path.parent.mkdir(parents=True, exist_ok=True)
    pcm = array.array(
        "h", (max(-32768, min(32767, round((v / vdd - 0.5) * 65536.0))) for v in voltages)
    )
    if array.array("h", [1]).tobytes() != b"\x01\x00":
        pcm.byteswap()
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(pcm.tobytes())


def quantize_voltages_8bit(voltages: list[float], lsb_v: float) -> bytes:
    """Quantize analog voltages into unsigned 8-bit PCM bytes (`0..255`) using `lsb_v`."""
    if lsb_v <= 0.0:
        raise ValueError(f"lsb_v must be positive, got {lsb_v}")
    return bytes(max(0, min(255, round(v / lsb_v))) for v in voltages)
