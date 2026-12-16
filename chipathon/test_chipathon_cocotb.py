# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Chipathon 2026 cocotb + pytest verification for `MegaBytebeatChipathon` (RTL & GL/SDF-safe).

Covers Chipathon macro architectural features:
  - All 24 dedicated per-pin pad-control outputs (`<name>_PD == 1`, `<name>_PU == 0`) & quiet clamp
  - `/25` + `/250` `clk_div` + `u_icg`/`u_icg_adc` zero-toggling when disabled, exact half-phase
    stagger when enabled, and single flush pulse + synchronous `input_sync`/core clear on `ena 1 -> 0`
  - Wrapping `track_up`/`track_down` (`0..23`) + chord reset, 1V/Oct quantized Track Needle
    (`ua[4]`, `needle_en`) transpose + wrap mod 24, and independent `adc_en`/`needle_en` clamping
  - Variable grain-size control (`grain_up`/`grain_down`, 64..1792 samples, both-HIGH chord reset)
  - 5-channel 8-bit ramp ADC modulation & 1-LSB digital hysteresis (needle + CV boundary anti-chatter)
"""

from __future__ import annotations

import cocotb
from cocotb.triggers import FallingEdge, RisingEdge, Timer
import pytest

from bytebeat.formulas import eval_track_24, needle_semitone, resolve_track
from stuff.harness import TopDutAdapter, TransportHarness
from stuff.runner import CHIPATHON_DIGITAL_INPUTS, VARIANTS, run_cocotb_test
from stuff.top_cocotb import (
    run_end_to_end_mixed_signal,
    run_reset_and_standby,
    run_transport,
)
from stuff.wav_cocotb import run_wav, run_wav_param_sweep

pytestmark = pytest.mark.cocotb

_SETTLE_COLD_GCLK = 40
_SETTLE_MIDRUN_GCLK = 84


def _assert_all_24_pad_controls(dut, label: str = "") -> None:
    """Assert all 12 `<name>_PD == 1` and all 12 `<name>_PU == 0` pad-control outputs."""
    pfx = f"{label}: " if label else ""
    for name in CHIPATHON_DIGITAL_INPUTS:
        pd_val = getattr(dut, f"{name}_PD").value
        pu_val = getattr(dut, f"{name}_PU").value
        assert pd_val.is_resolvable and int(pd_val) == 1, f"{pfx}{name}_PD != 1 ({pd_val})"
        assert pu_val.is_resolvable and int(pu_val) == 0, f"{pfx}{name}_PU != 0 ({pu_val})"


@cocotb.test()
async def cocotb_standby_ties_and_clamp(dut):
    """Verify all 24 pad-control tie outputs and quiet clamping of 1 DAC & 5x 8-bit ADCs while `ena == 0`."""
    async with TransportHarness(dut, VARIANTS["chipathon"], enable=False) as h:
        await Timer(500, unit="ns")
        _assert_all_24_pad_controls(dut, "standby")
        assert h.adc.ladder_codes() == [0] * 5
        assert h.dac.codes() == [0]


@cocotb.test()
async def cocotb_div250_quiet_when_disabled(dut):
    """Verify `/25` + `/250` `clk_div` + ICGs produce zero `gclk`/`gclk_adc` pulses when `ena == 0`."""
    async with TransportHarness(dut, VARIANTS["chipathon"], enable=False) as h:
        gclk_edges = 0
        gclk_adc_edges = 0

        async def _count_gclk():
            nonlocal gclk_edges
            while True:
                await RisingEdge(dut.u_dut.gclk)
                gclk_edges += 1

        async def _count_gclk_adc():
            nonlocal gclk_adc_edges
            while True:
                await RisingEdge(dut.u_dut.gclk_adc)
                gclk_adc_edges += 1

        mon_core = cocotb.start_soon(_count_gclk())
        mon_adc = cocotb.start_soon(_count_gclk_adc())
        for _ in range(600):
            await RisingEdge(dut.clk)
        mon_core.cancel()
        mon_adc.cancel()
        assert gclk_edges == 0, f"Expected zero gclk pulses while ena=0, got {gclk_edges}"
        assert gclk_adc_edges == 0, (
            f"Expected zero gclk_adc pulses while ena=0, got {gclk_adc_edges}"
        )
        _assert_all_24_pad_controls(dut, "disabled")
        assert h.adc.ladder_codes() == [0] * 5
        assert h.dac.codes() == [0]


@cocotb.test()
async def cocotb_div250_active_and_flush(dut):
    """Verify `/25` `gclk_adc` + `/250` `gclk` half-phase stagger (13-cycle offset) & 1-pulse `ena` flush."""
    async with TransportHarness(dut, VARIANTS["chipathon"], enable=True) as h:
        gclk_cycles: list[int] = []
        gclk_adc_cycles: list[int] = []

        async def _record_clocks():
            cycle = 0
            while True:
                await RisingEdge(dut.clk)
                cycle += 1
                await Timer(25, unit="ns")
                if int(dut.u_dut.gclk.value) == 1:
                    gclk_cycles.append(cycle)
                if int(dut.u_dut.gclk_adc.value) == 1:
                    gclk_adc_cycles.append(cycle)

        mon = cocotb.start_soon(_record_clocks())
        for _ in range(1000):
            await RisingEdge(dut.clk)
        await Timer(30, unit="ns")
        assert len(gclk_cycles) == 4, (
            f"Expected 4 gclk pulses in 1000 clk cycles, got {gclk_cycles}"
        )
        assert [gclk_cycles[i + 1] - gclk_cycles[i] for i in range(len(gclk_cycles) - 1)] == [
            250,
            250,
            250,
        ]
        assert len(gclk_adc_cycles) == 40, (
            f"Expected 40 gclk_adc pulses in 1000 clk cycles, got {len(gclk_adc_cycles)}"
        )
        assert all(
            gclk_adc_cycles[i + 1] - gclk_adc_cycles[i] == 25
            for i in range(len(gclk_adc_cycles) - 1)
        )
        assert set(gclk_cycles).isdisjoint(set(gclk_adc_cycles)), (
            f"gclk and gclk_adc collided: {set(gclk_cycles) & set(gclk_adc_cycles)}"
        )
        adc_phase = gclk_adc_cycles[0] % 25
        for c in gclk_cycles:
            assert (c - adc_phase) % 25 == 13, (
                f"Expected 13-cycle half-phase stagger between gclk ({c}) and gclk_adc phase ({adc_phase})"
            )

        _assert_all_24_pad_controls(dut, "active")

        before_core = len(gclk_cycles)
        before_adc = len(gclk_adc_cycles)
        await FallingEdge(dut.clk)
        dut.ena.value = 0
        for _ in range(600):
            await RisingEdge(dut.clk)
        mon.cancel()
        assert len(gclk_cycles) - before_core == 1, (
            f"Expected 1 flush gclk pulse on ena 1->0, got {len(gclk_cycles) - before_core}"
        )
        assert len(gclk_adc_cycles) - before_adc == 1, (
            f"Expected 1 flush gclk_adc pulse on ena 1->0, got {len(gclk_adc_cycles) - before_adc}"
        )
        _assert_all_24_pad_controls(dut, "post-flush")
        assert h.adc.ladder_codes() == [0] * 5
        assert h.dac.codes() == [0]


@cocotb.test()
async def cocotb_ena_flush_clears_syncs(dut):
    """Verify `ena 1->0` flush clears `input_sync` & `base_track` so re-enabling starts cleanly from `t=0`."""
    async with TransportHarness(dut, VARIANTS["chipathon"]) as h:
        await h.run_ticks(4, step_mode=True)
        await h.run_ticks(2, step_mode=True, track_up=True)
        await h.run_ticks(2, step_mode=True, step_in=True)
        await h.run_ticks(6, step_mode=True)
        assert (h.t >> 8) == 1 and h.base_track == 1

        await h.adapter.set_ena(0)
        for _ in range(10):
            await RisingEdge(dut.clk)
        await Timer(500, unit="ns")
        assert h.dac.codes() == [0]
        assert h.adc.ladder_codes() == [0] * 5

        await h.adapter.set_ena(1)
        h.reset_golden_state()
        await h.run_ticks(8, step_mode=True)
        assert h.base_track == 0
        assert (h.t >> 8) == 0


@cocotb.test()
async def cocotb_track_up_down_wrap_and_chord_reset(dut):
    """Verify `track_up`/`track_down` wrapping mod 24 and both-HIGH chord reset to Track 0."""
    async with TransportHarness(dut, VARIANTS["chipathon"]) as h:
        await h.run_ticks(4)
        # Step down from 0 -> 23 -> 22
        await h.run_ticks(1, track_down=True)
        await h.run_ticks(2)
        await h.run_ticks(1, track_down=True)
        await h.run_ticks(4)
        assert h.base_track == 22

        # Step up 22 -> 23 -> 0 -> 1 -> 2
        for _ in range(4):
            await h.run_ticks(1, track_up=True)
            await h.run_ticks(1)
        await h.run_ticks(4)
        assert h.base_track == 2

        # Chord reset (both track_up & track_down HIGH) snaps immediately to 0
        await h.run_ticks(2, track_up=True, track_down=True)
        await h.run_ticks(4)
        assert h.base_track == 0
        _assert_all_24_pad_controls(dut, "track-wrap")


@cocotb.test()
async def cocotb_needle_and_independent_clamping(dut):
    """Verify 1V/Oct Track Needle transpose + independent `adc_en` (`ua[3:0]`) & `needle_en` (`ua[4]`) clamps."""
    adapter = TopDutAdapter(dut, VARIANTS["chipathon"])
    await adapter.init_in_reset(adc_en=False, needle_en=True)
    # Needle code 51 -> semitone 12 -> Track 12 (with base_track=0)
    assert needle_semitone(51) == 12
    assert resolve_track(0, 51, True) == 12
    adapter.adc.set_codes([0x50, 0x20, 0x30, 0x10, 51])
    adapter.adc.start()
    try:
        await adapter.release_reset(enable=True)
        tick = 0
        t_val = 0
        for _ in range(_SETTLE_COLD_GCLK):
            await RisingEdge(adapter.core_clk)
            tick += 1
            if (tick % 4) == 0:
                t_val = (t_val + 1) & 0xFFFFFFFF
        await Timer(500, unit="ns")
        # adc_en=0 -> ua[3:0] clamped to 0, ua[4] active!
        ladders = adapter.adc.ladder_codes()
        assert ladders[:4] == [0, 0, 0, 0], f"Expected ua[3:0] clamped when adc_en=0: {ladders}"
        exp_t12 = eval_track_24((t_val - 1) & 0xFFFFFFFF, 12, False)
        assert adapter.dac.codes()[0] == exp_t12

        # Flip to adc_en=1, needle_en=0 -> ua[4] clamped to 0, Track 0 with live 8b CV!
        await FallingEdge(dut.clk)
        dut.adc_en.value = 1
        dut.needle_en.value = 0
        for _ in range(_SETTLE_MIDRUN_GCLK):
            await RisingEdge(adapter.core_clk)
            tick += 1
            if (tick % 4) == 0:
                t_val = (t_val + 1) & 0xFFFFFFFF
        await Timer(500, unit="ns")
        assert adapter.adc.ladder_codes()[4] == 0, "Expected ua[4] clamped when needle_en=0"
        exp_t0_cv = eval_track_24((t_val - 1) & 0xFFFFFFFF, 0, True, (0x50, 0x20, 0x30, 0x10))
        assert adapter.dac.codes()[0] == exp_t0_cv
        _assert_all_24_pad_controls(dut, "needle-clamp")
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_grain_size_and_chord_reset(dut):
    """Verify `grain_up`/`grain_down` step sizes, both-HIGH reset to default `3`, and `ena` flush."""
    async with TransportHarness(dut, VARIANTS["chipathon"]) as h:
        await h.run_ticks(4, step_mode=True)
        # Shrink grain_sel 3 -> 0 (64 samples) via 3x grain_down pulses
        for _ in range(3):
            await h.run_ticks(1, step_mode=True, grain_down=True)
            await h.run_ticks(1, step_mode=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 0

        # Step once -> grain_base advances by 64
        await h.run_ticks(1, step_mode=True, step_in=True)
        await h.run_ticks(5, step_mode=True)
        assert h.grain_base == 64

        # Both grain_up & grain_down HIGH -> chord reset to default grain_sel == 3 (256 samples)
        await h.run_ticks(2, step_mode=True, grain_up=True, grain_down=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 3


async def _wait_8b_step0(dut, h: TransportHarness, ch: int = 4, max_ticks: int = 320) -> None:
    """Advance until the 8-bit ramp ADC channel `ch` reaches step 0 (`ladder == 255`), tracking `h.t`."""
    stop = False

    async def _track_core_clk() -> None:
        while not stop:
            await RisingEdge(h.adapter.core_clk)
            if stop:
                break
            h.tick += 1
            if (h.tick % 4) == 0:
                h.t = (h.t + 1) & 0xFFFFFFFF

    tracker = cocotb.start_soon(_track_core_clk())
    try:
        for _ in range(max_ticks):
            await RisingEdge(dut.u_dut.gclk_adc)
            await Timer(200, unit="ns")
            if h.adc.ladder_codes()[ch] == 255:
                return
        raise AssertionError(f"8-bit ADC ch{ch} ladder never reached step 0")
    finally:
        stop = True
        tracker.cancel()


async def _advance_to_odd_frame_and_read(
    h: TransportHarness, *, min_gclk: int = 6
) -> tuple[int, int]:
    """Advance at least `min_gclk` core ticks to a frame boundary with odd `t - 1` and read `(t_sample, dac)`."""
    for _ in range(min_gclk):
        await RisingEdge(h.adapter.core_clk)
        h.tick += 1
        if (h.tick % 4) == 0:
            h.t = (h.t + 1) & 0xFFFFFFFF
    while (h.tick % 4) != 0 or (((h.t - 1) & 1) == 0):
        await RisingEdge(h.adapter.core_clk)
        h.tick += 1
        if (h.tick % 4) == 0:
            h.t = (h.t + 1) & 0xFFFFFFFF
    await Timer(500, unit="ns")
    return (h.t - 1) & 0xFFFFFFFF, h.dac.codes()[0]


@cocotb.test()
async def cocotb_adc_hysteresis_8b_needle_dither_and_steady(dut):
    """Verify 8-bit ADC 1-LSB digital hysteresis suppresses 2<->3 needle dither and commits steady moves."""
    assert needle_semitone(2) == 0 and needle_semitone(3) == 1
    async with TransportHarness(dut, VARIANTS["chipathon"], adc_en=False, needle_en=True) as h:
        h.set_needle(2)
        await _wait_8b_step0(dut, h, ch=4)
        await _wait_8b_step0(dut, h, ch=4)
        # 1-LSB dither 2 -> 3 -> 2 must hold Track 0 (DAC == 0)
        h.set_needle(3)
        t_s, got = await _advance_to_odd_frame_and_read(h)
        assert got == eval_track_24(t_s, 0, False) == 0
        await _wait_8b_step0(dut, h, ch=4)
        h.set_needle(2)
        t_s, got = await _advance_to_odd_frame_and_read(h)
        assert got == 0, f"1-LSB needle dither falsely flipped Track 0 -> Track 1: got {got}"

        # Steady 2-sweep move 2 -> 3 commits Track 1 (fractaltrees != 0 on odd t)
        await _wait_8b_step0(dut, h, ch=4)
        h.set_needle(3)
        await _wait_8b_step0(dut, h, ch=4)
        t_s, got = await _advance_to_odd_frame_and_read(h)
        assert got == 0, f"1st steady 1-LSB sweep committed prematurely: got {got}"
        await _wait_8b_step0(dut, h, ch=4)
        t_s, got = await _advance_to_odd_frame_and_read(h)
        exp_t1 = eval_track_24(t_s, 1, False)
        assert exp_t1 != 0 and got == exp_t1, (
            f"2nd steady 1-LSB sweep failed to commit Track 1: got {got}, exp {exp_t1}"
        )


def test_chipathon_reset_and_standby() -> None:
    """Verify `rst_n=0` clamp, `ena=0 -> 1` resume, and mid-run `rst_n=0 -> 1` recovery."""
    run_reset_and_standby("chipathon")


def test_chipathon_end_to_end_mixed_signal() -> None:
    """Verify end-to-end digital mixed-signal sweep, 8-bit CV, needle, standby & reset."""
    run_end_to_end_mixed_signal("chipathon")


def test_chipathon_transport() -> None:
    """Verify all 7 transport control & CDC corner-case tests."""
    run_transport("chipathon")


def test_chipathon_ties_and_div250() -> None:
    """Verify all 24 pad-control tie outputs, `/25`+`/250` staggered ICGs, quiet/active/flush & sync clear."""
    run_cocotb_test(
        "chipathon",
        test_module="chipathon.test_chipathon_cocotb",
        test_filter=(
            "cocotb_(standby_ties_and_clamp|div250_quiet_when_disabled|"
            "div250_active_and_flush|ena_flush_clears_syncs)"
        ),
        min_tests=4,
    )


def test_chipathon_track_needle_grain_and_hysteresis() -> None:
    """Verify track wrap/chord, 1V/Oct needle, independent clamping, grain control & 8b hysteresis."""
    run_cocotb_test(
        "chipathon",
        test_module="chipathon.test_chipathon_cocotb",
        test_filter=(
            "cocotb_(track_up_down_wrap_and_chord_reset|needle_and_independent_clamping|"
            "grain_size_and_chord_reset|adc_hysteresis_8b_needle_dither_and_steady)"
        ),
        min_tests=4,
    )


def test_chipathon_wav() -> None:
    """Render and golden-verify digital 8 kHz WAV output."""
    run_wav("chipathon")


def test_chipathon_wav_param_sweep() -> None:
    """Render and golden-verify 8-bit CV-step parameter-transition 8 kHz digital WAV."""
    run_wav_param_sweep("chipathon")
