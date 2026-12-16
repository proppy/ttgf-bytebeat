# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""IEEE SSCS Chipathon 2026 5.0 V VDD/VSS macro target driver, bundle stager, and verification suites."""

from __future__ import annotations

from pathlib import Path

CHIPATHON_DIR = Path(__file__).resolve().parent

__all__ = ["CHIPATHON_DIR"]
