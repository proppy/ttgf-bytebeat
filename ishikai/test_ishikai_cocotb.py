# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""ISHI-KAI-specific cocotb + pytest verification for 19-pad `megabytebeat_macro` (RTL & GL/SDF-safe).

Covers ISHI-KAI macro-only architectural features:
  - Static VDD_BB padring tie outputs (`vdd_bb_hi_s == 1`, `vss_lo_s == 0`) & quiet clamp
  - `/25` + `/250` `clk_div` + `u_icg`/`u_icg_adc` zero-toggling when disabled, exact half-phase
    stagger when enabled, and single flush pulse + synchronous `input_sync`/core clear on `ena 1 -> 0`
  - Wrapping `track_up`/`track_down` (`0..23`) + chord reset, `dmm_staircase` grain stepping, and
    1V/Oct quantized Track Needle (`ua[4]`, `needle_en`) transpose + wrap mod 24
  - Independent `adc_en` (`ua[3:0]`) & `needle_en` (`ua[4]`) clamping and 8-bit CV modulation
  - Variable grain-size control (`grain_up`/`grain_down`, 64..1792 samples, both-HIGH chord reset)
  - 5-channel 8-bit ramp ADC 1-LSB digital hysteresis (CV + 1V/Oct track needle boundary anti-chatter)
"""

from __future__ import annotations

import cocotb
from cocotb.triggers import FallingEdge, RisingEdge, Timer
import pytest

from bytebeat.formulas import eval_ishikai_track, needle_semitone, resolve_track
from stuff.harness import TopDutAdapter, TransportHarness
from stuff.runner import VARIANTS, run_cocotb_test
from stuff.top_cocotb import (
    run_end_to_end_mixed_signal,
    run_reset_and_standby,
    run_transport,
)
from stuff.wav_cocotb import run_wav, run_wav_param_sweep

pytestmark = pytest.mark.cocotb

# Opaque-box convergence margins in `gclk` (32 kHz) ticks:
# - Cold start: 2 gclk (input_sync) + 26 gclk (257 gclk_adc sweep) + 4 gclk (sample_tick) = 32 -> 40
# - Mid-run CV change: 77 gclk (1 in-flight + 2 confirm sweeps for 1-LSB hysteresis) + 4 gclk = 81 -> 84
_SETTLE_COLD_GCLK = 40
_SETTLE_MIDRUN_GCLK = 84


@cocotb.test()
async def cocotb_standby_ties_and_clamp(dut):
    """Verify tie outputs and quiet clamping of 1 DAC & 5x 8-bit ADCs while `ena == 0`."""
    async with TransportHarness(dut, VARIANTS["ishikai"], enable=False) as h:
        await Timer(500, unit="ns")
        assert int(dut.vdd_bb_hi_s.value) == 1
        assert int(dut.vss_lo_s.value) == 0
        assert h.adc.ladder_codes() == [0] * 5
        assert h.dac.codes() == [0]


@cocotb.test()
async def cocotb_div250_quiet_when_disabled(dut):
    """Verify `/25` + `/250` `clk_div` + ICGs produce zero `gclk`/`gclk_adc` pulses when `ena == 0`."""
    async with TransportHarness(dut, VARIANTS["ishikai"], enable=False) as h:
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
        assert h.adc.ladder_codes() == [0] * 5
        assert h.dac.codes() == [0]


@cocotb.test()
async def cocotb_div250_active_and_flush(dut):
    """Verify `/25` `gclk_adc` + `/250` `gclk` half-phase stagger (13-cycle offset) & 1-pulse `ena` flush."""
    async with TransportHarness(dut, VARIANTS["ishikai"], enable=True) as h:
        gclk_cycles: list[int] = []
        gclk_adc_cycles: list[int] = []

        async def _record_clocks():
            cycle = 0
            while True:
                await RisingEdge(dut.clk)
                cycle += 1
                # Sample 25 ns into the 62.5 ns HIGH phase (SDF-safe past icgtp_4 + CTS delay).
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
        # Half-phase stagger: gclk never coincides with gclk_adc and leads by 13 cycles mod 25.
        assert set(gclk_cycles).isdisjoint(set(gclk_adc_cycles)), (
            f"gclk and gclk_adc collided: {set(gclk_cycles) & set(gclk_adc_cycles)}"
        )
        adc_phase = gclk_adc_cycles[0] % 25
        for c in gclk_cycles:
            assert (c - adc_phase) % 25 == 13, (
                f"Expected 13-cycle half-phase stagger between gclk ({c}) and gclk_adc phase ({adc_phase})"
            )

        # Deassert ena: ena_q emits 1 flush pulse on both gclk and gclk_adc, then stops & clamps all ladders.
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
        assert h.adc.ladder_codes() == [0] * 5
        assert h.dac.codes() == [0]


@cocotb.test()
async def cocotb_ena_flush_clears_syncs(dut):
    """Verify `ena 1->0` flush clears `input_sync` & `base_track` so re-enabling starts cleanly from `t=0`."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        await h.run_ticks(4, step_mode=True)
        await h.run_ticks(2, step_mode=True, track_up=True)
        await h.run_ticks(2, step_mode=True, step_in=True)
        await h.run_ticks(6, step_mode=True)
        assert (h.t >> 8) == 1 and h.base_track == 1

        dut.ena.value = 0
        dut.step_in.value = 0
        dut.step_mode.value = 0
        dut.grain_up.value = 0
        dut.grain_down.value = 0
        dut.track_up.value = 0
        dut.track_down.value = 0
        for _ in range(4):
            await RisingEdge(dut.clk)
        await Timer(500, unit="ns")
        assert int(dut.vdd_bb_hi_s.value) == 1
        assert int(dut.vss_lo_s.value) == 0
        assert h.adc.ladder_codes() == [0] * 5
        assert h.dac.codes() == [0]

        await FallingEdge(dut.clk)
        dut.ena.value = 1
        h.reset_golden_state()
        await h.run_ticks(12)
        assert (h.t >> 8) == 0 and h.base_track == 0


@cocotb.test()
async def cocotb_async_rst_n_during_clk_high_and_subcycle_ena_flush(dut):
    """Verify M-01 (`D2-03` + `CDC-1`): `rst_n` release during `clk==1` & sub-cycle `ena 1->0` flush."""
    variant = VARIANTS["ishikai"]
    adapter = TopDutAdapter(dut, variant)
    # 1. D2-03: Release `rst_n` in the middle of `clk == 1` with `adc_en=1, needle_en=1`
    #    (needle code 9 -> Track 2 untitleddroid, CV = (0x50, 0x10, 0x30, 0x20)) and verify Sweep 1
    #    acquires exact CVs and needle cleanly.
    cv8 = (0x50, 0x10, 0x30, 0x20)
    needle_code = 9
    await adapter.init_in_reset(adc_en=True, needle_en=True, ena_during_reset=False)
    adapter.adc.set_codes([*cv8, needle_code])
    adapter.adc.start()
    try:
        await RisingEdge(dut.clk)
        await Timer(30, unit="ns")  # strictly during clk == 1 (62.5 ns high phase)
        dut.rst_n.value = 1
        dut.ena.value = 1

        # Wait through 2-FF sync + 1st complete 256-step 8b sweep + 4-tick audio frame latch.
        await adapter.wait_core_ticks(_SETTLE_COLD_GCLK)
        await Timer(500, unit="ns")
        got = adapter.dac.codes()[0]
        exp = eval_ishikai_track((_SETTLE_COLD_GCLK // 4) - 1, 2, True, cv8)
        assert got == exp, (
            f"D2-03 regression: Sweep 1 corrupted after clk==1 rst_n release: got {got}, exp {exp}"
        )

        # 2. CDC-1: Deassert `ena 1 -> 0` at a sub-cycle offset (1 ns before next `posedge clk`)
        #    while away from a `tick_adc` boundary; verify exactly 1 flush pulse on both `gclk`
        #    and `gclk_adc`, clean clamp to 0, and clean sub-cycle `ena 0 -> 1` recovery.
        await RisingEdge(dut.u_dut.gclk_adc)
        await RisingEdge(dut.clk)

        gclk_pulses = 0
        gclk_adc_pulses = 0

        async def _count_pulses():
            nonlocal gclk_pulses, gclk_adc_pulses
            while True:
                await RisingEdge(dut.clk)
                await Timer(25, unit="ns")
                if int(dut.u_dut.gclk.value) == 1:
                    gclk_pulses += 1
                if int(dut.u_dut.gclk_adc.value) == 1:
                    gclk_adc_pulses += 1

        mon = cocotb.start_soon(_count_pulses())
        await Timer(124, unit="ns")  # 1 ns before next posedge clk (125 ns period)
        dut.ena.value = 0
        for _ in range(600):
            await RisingEdge(dut.clk)
        await Timer(30, unit="ns")
        mon.cancel()

        assert gclk_pulses == 1, (
            f"CDC-1: expected 1 flush gclk pulse on sub-cycle ena=0, got {gclk_pulses}"
        )
        assert gclk_adc_pulses == 1, (
            f"CDC-1: expected 1 flush gclk_adc pulse on sub-cycle ena=0, got {gclk_adc_pulses}"
        )
        assert adapter.adc.ladder_codes() == [0] * 5
        assert adapter.dac.codes() == [0]

        # Sub-cycle `ena 0 -> 1` recovery: must re-acquire exact CVs & needle cleanly with zero X.
        await RisingEdge(dut.clk)
        await Timer(30, unit="ns")
        dut.ena.value = 1
        await adapter.wait_core_ticks(_SETTLE_COLD_GCLK)
        await Timer(500, unit="ns")
        got_rec = adapter.dac.codes()[0]
        assert got_rec == exp, (
            f"CDC-1 regression: sub-cycle ena=1 recovery corrupted: got {got_rec}, exp {exp}"
        )
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_reset_wakeup_held_high_suppressed(dut):
    """Verify M-14 (`CDC-3`): holding `step_in`/`grain_*`/`track_*` HIGH across `rst_n`/`ena` emits 0 spurious edges."""
    adapter = TopDutAdapter(dut, VARIANTS["ishikai"])
    await adapter.init_in_reset(adc_en=False, needle_en=False)
    adapter.adc.set_codes([0, 0, 0, 0, 0])
    adapter.adc.start()

    async def _select_dmm_and_pulse_step_twice() -> int:
        # 1 track_down pulse: 0 -> 23 (dmm_staircase: (t >> 8) & 0xFF)
        await FallingEdge(dut.clk)
        dut.track_down.value = 1
        await adapter.wait_core_ticks(2)
        await FallingEdge(dut.clk)
        dut.track_down.value = 0
        await adapter.wait_core_ticks(4)
        for _ in range(2):
            await FallingEdge(dut.clk)
            dut.step_in.value = 1
            await adapter.wait_core_ticks(2)
            await FallingEdge(dut.clk)
            dut.step_in.value = 0
            await adapter.wait_core_ticks(4)
        await adapter.wait_core_ticks(4)
        await Timer(500, unit="ns")
        return adapter.dac.codes()[0]

    try:
        # 1. Global `rst_n` release with `step_in=1`, `grain_up=1`, `track_up=1` held HIGH:
        #    Must NOT advance `grain_base`, bump `grain_sel` off default 3, or bump `base_track` off 0.
        dut.step_mode.value = 1
        dut.step_in.value = 1
        dut.grain_up.value = 1
        dut.grain_down.value = 0
        dut.track_up.value = 1
        dut.track_down.value = 0
        await adapter.release_reset(enable=True)
        await adapter.wait_core_ticks(16)
        await Timer(500, unit="ns")
        # Track 0 (the42melody) at t < 256 is 0; if track_up had fired (Track 1 fractaltrees), DAC would be non-zero!
        assert adapter.dac.codes() == [0], (
            f"CDC-3: spurious track_up/step_in on rst_n release: got DAC {adapter.dac.codes()}"
        )

        # Release held inputs, step to Track 23 (dmm_staircase) via 1 track_down, and pulse step_in twice:
        #   if grain_sel == 3 (256) and base_track == 0 -> track 23, 2 * 256 = 512 -> DAC == 2!
        await FallingEdge(dut.clk)
        dut.step_in.value = 0
        dut.grain_up.value = 0
        dut.track_up.value = 0
        await adapter.wait_core_ticks(4)
        got = await _select_dmm_and_pulse_step_twice()
        assert got == 2, (
            f"CDC-3: rst_n release with held inputs shifted grain_sel or base_track: got DMM {got}"
        )

        # 2. `ena 1 -> 0 -> 1` standby wake-up with `step_in=1`, `grain_down=1`, `track_down=1` held HIGH:
        await adapter.set_ena(0)
        for _ in range(4):
            await RisingEdge(dut.clk)
        await Timer(500, unit="ns")
        assert adapter.dac.codes() == [0]

        dut.step_mode.value = 1
        dut.step_in.value = 1
        dut.grain_up.value = 0
        dut.grain_down.value = 1
        dut.track_up.value = 0
        dut.track_down.value = 1
        await adapter.set_ena(1)
        await adapter.wait_core_ticks(16)
        await Timer(500, unit="ns")
        assert adapter.dac.codes() == [0], (
            f"CDC-3: spurious edge on ena wake-up: got DAC {adapter.dac.codes()}"
        )

        await FallingEdge(dut.clk)
        dut.step_in.value = 0
        dut.grain_down.value = 0
        dut.track_down.value = 0
        await adapter.wait_core_ticks(4)
        got = await _select_dmm_and_pulse_step_twice()
        assert got == 2, (
            f"CDC-3: ena wake-up with grain_down/track_down=1 shifted state: got DMM {got}"
        )

        # Confirm subsequent real `grain_up` pulse still increments `grain_sel` (3 -> 4, len=384):
        # 512 + 2 * 384 = 1280 -> 1280 >> 8 = 5.
        await FallingEdge(dut.clk)
        dut.grain_up.value = 1
        await adapter.wait_core_ticks(2)
        await FallingEdge(dut.clk)
        dut.grain_up.value = 0
        await adapter.wait_core_ticks(4)
        for _ in range(2):
            await FallingEdge(dut.clk)
            dut.step_in.value = 1
            await adapter.wait_core_ticks(2)
            await FallingEdge(dut.clk)
            dut.step_in.value = 0
            await adapter.wait_core_ticks(4)
        await adapter.wait_core_ticks(4)
        await Timer(500, unit="ns")
        assert adapter.dac.codes() == [5], (
            f"CDC-3: subsequent real grain_up pulse failed to increment grain_sel: got {adapter.dac.codes()}"
        )
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_track_up_down_wrap_and_chord_reset(dut):
    """Verify `track_up`/`track_down` wrapping `0..23`, both-HIGH chord reset to `0`, and `t_reset` preservation."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        # Arm SUPPRESS_RESET_EDGE=1
        await h.run_ticks(4)
        assert h.base_track == 0

        # `track_down` from 0 wraps cleanly to 23 (`dmm_staircase`), then 22 (`dmm_ramp`: t & 0xFF)
        await h.run_ticks(1, track_down=True)
        await h.run_ticks(3)
        assert h.base_track == 23
        await h.run_ticks(1, track_down=True)
        await h.run_ticks(5)
        assert h.base_track == 22

        # `track_up` from 22 -> 23 -> wraps cleanly to 0 -> 1 -> 2 (`untitleddroid`)
        for exp_track in (23, 0, 1, 2):
            await h.run_ticks(1, track_up=True)
            await h.run_ticks(3)
            assert h.base_track == exp_track

        # `t_reset` clears `t` to 0 while preserving `base_track == 2`
        # (2-FF CDC holds `t_reset_sync` high for 2 ticks after deassertion -> +8 ticks = 2 frames).
        await h.run_ticks(4, t_reset=True)
        await h.run_ticks(10)
        assert h.base_track == 2 and h.t == 2

        # Both-HIGH chord (`track_up && track_down`) immediately snaps `base_track = 0`;
        # staggered release leaves `base_track == 0` with no spurious decrement.
        await h.run_ticks(4, track_up=True, track_down=True)
        await h.run_ticks(4, track_down=True)
        await h.run_ticks(4)
        assert h.base_track == 0


@cocotb.test()
async def cocotb_step_in_dmm_staircase(dut):
    """Verify Track 23 (`dmm_staircase`) via `track_down` + held-HIGH `step_in` advances staircase `0 -> 1 -> 2`."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        await h.run_ticks(4, step_mode=True)
        await h.run_ticks(1, step_mode=True, track_down=True)
        await h.run_ticks(3, step_mode=True)
        assert h.base_track == 23 and (h.t >> 8) == 0

        await h.run_ticks(12, step_mode=True, step_in=True)
        assert (h.t >> 8) == 1, (
            f"Expected single grain increment while step_in held, got {h.t >> 8}"
        )
        assert h.dac.codes() == [1]

        await h.run_ticks(4, step_mode=True, step_in=False)
        await h.run_ticks(8, step_mode=True, step_in=True)
        assert (h.t >> 8) == 2
        assert h.dac.codes() == [2]


@cocotb.test()
async def cocotb_needle_1voct_quantization_and_transpose(dut):
    """Verify `needle_en=1` 1V/Oct track needle (C0..B1, wrap mod 24 above 2.0 V, and base_track transpose)."""
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_en=False, needle_en=True) as h:
        # Test representative 1V/Oct voltages across 0..5V (with adc_en=0 -> canonical DEFAULT_PARAMS_24):
        # - code 0   (0.000 V) -> semitone 0  -> track 0  (the42melody)
        # - code 9   (0.176 V) -> semitone 2  -> track 2  (untitleddroid)
        # - code 51  (0.996 V) -> semitone 12 -> track 12 (crowd)
        # - code 94  (1.836 V) -> semitone 22 -> track 22 (dmm_ramp)
        # - code 111 (2.168 V) -> semitone 26 -> 26 % 24 = track 2 (wrap mod 24 above 2.0 V!)
        # - code 255 (4.980 V) -> semitone 60 -> 60 % 24 = track 12 (wrap mod 24 at top rail!)
        test_cases = (
            (0, 0),
            (9, 2),
            (51, 12),
            (94, 22),
            (111, 2),
            (255, 12),
        )
        for idx, (needle_code, exp_track) in enumerate(test_cases):
            assert needle_semitone(needle_code) % 24 == exp_track
            h.set_needle(needle_code)
            wait = _SETTLE_COLD_GCLK if idx == 0 else _SETTLE_MIDRUN_GCLK
            for _ in range(wait):
                await RisingEdge(h.adapter.core_clk)
                h.tick += 1
                if (h.tick % 4) == 0:
                    h.t = (h.t + 1) & 0xFFFFFFFF
            while (h.tick % 4) != 0:
                await RisingEdge(h.adapter.core_clk)
                h.tick += 1
                if (h.tick % 4) == 0:
                    h.t = (h.t + 1) & 0xFFFFFFFF
            # Verify 2 consecutive frames match canonical DEFAULT_PARAMS_24 on `exp_track`
            for _ in range(2):
                await Timer(500, unit="ns")
                got = h.dac.codes()[0]
                exp = eval_ishikai_track((h.t - 1) & 0xFFFFFFFF, exp_track, False)
                assert got == exp, (
                    f"needle={needle_code} (exp track {exp_track}) t={h.t - 1}: got {got}, exp {exp}"
                )
                for _ in range(4):
                    await RisingEdge(h.adapter.core_clk)
                    h.tick += 1
                h.t = (h.t + 1) & 0xFFFFFFFF

        # Verify transpose offset: pulse `track_up` 2x (`base_track = 2`) while needle stays at code 94
        # (semitone 22) -> active_track = (2 + 22) % 24 = 0, then 1 more `track_up` -> active_track = 1,
        # then 1 more `track_up` -> active_track = 2 (untitleddroid).
        h.set_needle(94)
        for _ in range(_SETTLE_MIDRUN_GCLK):
            await RisingEdge(h.adapter.core_clk)
            h.tick += 1
            if (h.tick % 4) == 0:
                h.t = (h.t + 1) & 0xFFFFFFFF
        for _ in range(4):
            await FallingEdge(dut.clk)
            dut.track_up.value = 1
            await RisingEdge(h.adapter.core_clk)
            h.tick += 1
            if (h.tick % 4) == 0:
                h.t = (h.t + 1) & 0xFFFFFFFF
            await FallingEdge(dut.clk)
            dut.track_up.value = 0
            await RisingEdge(h.adapter.core_clk)
            h.tick += 1
            if (h.tick % 4) == 0:
                h.t = (h.t + 1) & 0xFFFFFFFF
        # Flush 2-FF sync + align to next frame: base_track=4, needle=22 -> (4 + 22) % 24 = 2!
        for _ in range(8):
            await RisingEdge(h.adapter.core_clk)
            h.tick += 1
            if (h.tick % 4) == 0:
                h.t = (h.t + 1) & 0xFFFFFFFF
        while (h.tick % 4) != 0:
            await RisingEdge(h.adapter.core_clk)
            h.tick += 1
            if (h.tick % 4) == 0:
                h.t = (h.t + 1) & 0xFFFFFFFF
        await Timer(500, unit="ns")
        assert resolve_track(4, 94, True) == 2
        got_tr = h.dac.codes()[0]
        exp_tr = eval_ishikai_track((h.t - 1) & 0xFFFFFFFF, 2, False)
        assert got_tr == exp_tr, (
            f"Transpose (base=4 + needle=22 -> 2) mismatch: {got_tr} != {exp_tr}"
        )


@cocotb.test()
async def cocotb_adc_en_and_needle_en_independent_clamping(dut):
    """Verify independent gating/clamping of CV ADCs (`adc_en` -> ch0..3) and Needle ADC (`needle_en` -> ch4)."""
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_en=False, needle_en=False) as h:
        h.set_knobs_8b((0x50, 0x10, 0x30, 0x20), needle=9)
        # 1. Both off: all 5 ADC ladders clamped to 0 V
        await h.run_ticks(8)
        assert h.adc.ladder_codes() == [0, 0, 0, 0, 0]

        # 2. `adc_en=1, needle_en=0`: ch0..3 sweep actively, ch4 needle stays clamped to 0
        h.set_adc_en(True)
        h.set_needle_en(False)
        saw_cv_active = False
        for _ in range(16):
            await RisingEdge(h.adapter.core_clk)
            await Timer(200, unit="ns")
            codes = h.adc.ladder_codes()
            if any(c > 0 for c in codes[:4]):
                saw_cv_active = True
            assert codes[4] == 0, f"Needle ADC ch4 not clamped when needle_en=0: {codes}"
        assert saw_cv_active, "CV ADCs ch0..3 did not sweep when adc_en=1"

        # 3. `adc_en=0, needle_en=1`: ch0..3 clamped to 0, ch4 needle sweeps actively
        h.set_adc_en(False)
        h.set_needle_en(True)
        # Wait 4 gclk ticks for 2-FF sync of adc_en=0 / needle_en=1
        for _ in range(4):
            await RisingEdge(h.adapter.core_clk)
        saw_needle_active = False
        for _ in range(16):
            await RisingEdge(h.adapter.core_clk)
            await Timer(200, unit="ns")
            codes = h.adc.ladder_codes()
            assert codes[:4] == [0, 0, 0, 0], f"CV ADCs ch0..3 not clamped when adc_en=0: {codes}"
            if codes[4] > 0:
                saw_needle_active = True
        assert saw_needle_active, "Needle ADC ch4 did not sweep when needle_en=1"


@cocotb.test()
async def cocotb_grain_size_loop_wrap(dut):
    """Verify saturating `grain_down` to `sel=0` (len=64) and full 64-sample loop wrap to offset 0."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        await h.run_ticks(4, step_mode=True)
        for _ in range(4):
            await h.run_ticks(2, step_mode=True, grain_down=True)
            await h.run_ticks(2, step_mode=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 0

        # Loop a full 64-sample grain + wrap around to offset 0 (260 core ticks = 65 samples).
        await h.run_ticks(260, step_mode=True)
        assert h.grain_base == 0


@cocotb.test()
async def cocotb_grain_size_all_lengths_step(dut):
    """Verify contiguous `step_in` across all 8 grain lengths (64..1792) and saturation at `sel=7`."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        await h.run_ticks(4, step_mode=True)
        for _ in range(4):
            await h.run_ticks(2, step_mode=True, grain_down=True)
            await h.run_ticks(2, step_mode=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 0

        expected_base = 0
        for sel_i, expected_len in enumerate((64, 96, 192, 256, 384, 768, 1280, 1792)):
            assert h.grain_sel == sel_i
            await h.run_ticks(2, step_mode=True, step_in=True)
            await h.run_ticks(6, step_mode=True)
            expected_base += expected_len
            assert h.grain_base == expected_base
            if sel_i < 7:
                await h.run_ticks(2, step_mode=True, grain_up=True)
                await h.run_ticks(2, step_mode=True)

        # Extra grain_up pulses saturate cleanly at 7 (1792).
        await h.run_ticks(4, step_mode=True, grain_up=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 7
        await h.run_ticks(2, step_mode=True, step_in=True)
        await h.run_ticks(6, step_mode=True)
        assert h.grain_base == expected_base + 1792


@cocotb.test()
async def cocotb_grain_size_shrink_wrap_and_trst(dut):
    """Verify shrinking `grain_sel` wraps `grain_off >= new_len` immediately and `t_reset` preserves `grain_sel`."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        await h.run_ticks(4, step_mode=True)
        await h.run_ticks(280, step_mode=True)
        assert h.grain_sel == 3 and h.grain_off >= 64

        for _ in range(3):
            await h.run_ticks(2, step_mode=True, grain_down=True)
            await h.run_ticks(2, step_mode=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 0 and h.grain_off < 64

        await h.run_ticks(2, step_mode=True, step_in=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_base == 64
        await h.run_ticks(4, step_mode=True, t_reset=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_base == 0 and h.grain_sel == 0


@cocotb.test()
async def cocotb_grain_size_both_high_chord_reset(dut):
    """Verify simultaneous and staggered `grain_up` + `grain_down` chords snap cleanly to default `3` (256)."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        await h.run_ticks(4, step_mode=True)
        for _ in range(3):
            await h.run_ticks(2, step_mode=True, grain_down=True)
            await h.run_ticks(2, step_mode=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 0

        await h.run_ticks(4, step_mode=True, grain_up=True, grain_down=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 3

        await h.run_ticks(4, step_mode=True, grain_up=True)
        await h.run_ticks(4, step_mode=True, grain_up=True, grain_down=True)
        await h.run_ticks(4, step_mode=True, grain_down=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 3

        await h.run_ticks(2, step_mode=True, step_in=True)
        await h.run_ticks(6, step_mode=True)
        assert h.grain_base == 256


@cocotb.test()
async def cocotb_grain_size_ena_flush_resets_default(dut):
    """Verify `ena 1 -> 0 -> 1` flush resets `grain_sel` cleanly back to default `3` (256)."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        await h.run_ticks(4, step_mode=True)
        for _ in range(2):
            await h.run_ticks(2, step_mode=True, grain_up=True)
            await h.run_ticks(2, step_mode=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 5

        await h.adapter.set_ena(0)
        dut.step_mode.value = 0
        dut.step_in.value = 0
        dut.grain_up.value = 0
        dut.grain_down.value = 0
        for _ in range(4):
            await RisingEdge(dut.clk)
        await Timer(500, unit="ns")
        assert h.dac.codes() == [0]

        await h.adapter.set_ena(1)
        h.reset_golden_state()
        await h.run_ticks(4, step_mode=True)
        await h.run_ticks(2, step_mode=True, step_in=True)
        await h.run_ticks(6, step_mode=True)
        assert h.grain_sel == 3 and h.grain_base == 256


@cocotb.test()
async def cocotb_adc8b_synth_boundary_and_dynamic_toggle(dut):
    """Verify 8-bit CV synth at nominal, `(0,0,0,0)` & `(255,255,255,255)` + live `adc_en` toggle & flush."""
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_en=True, needle_en=True) as h:
        vectors = (
            ((0x2A, 0x37, 0xA0, 0x81), 9, 2),
            ((0, 0, 0, 0), 34, 8),
            ((255, 255, 255, 255), 17, 4),
        )
        for idx, (cv8, needle_code, exp_track) in enumerate(vectors):
            h.set_knobs_8b(cv8, needle=needle_code)
            wait = _SETTLE_COLD_GCLK if idx == 0 else _SETTLE_MIDRUN_GCLK
            for _ in range(wait):
                await RisingEdge(h.adapter.core_clk)
                h.tick += 1
                if (h.tick % 4) == 0:
                    h.t = (h.t + 1) & 0xFFFFFFFF
            while (h.tick % 4) != 0:
                await RisingEdge(h.adapter.core_clk)
                h.tick += 1
                if (h.tick % 4) == 0:
                    h.t = (h.t + 1) & 0xFFFFFFFF
            for _ in range(2):
                await Timer(500, unit="ns")
                got = h.dac.codes()[0]
                exp = eval_ishikai_track((h.t - 1) & 0xFFFFFFFF, exp_track, True, cv8)
                assert got == exp, f"8b vec{idx} track={exp_track} t={h.t - 1}: {got} != {exp}"
                for _ in range(4):
                    await RisingEdge(h.adapter.core_clk)
                    h.tick += 1
                h.t = (h.t + 1) & 0xFFFFFFFF

        # Toggle adc_en -> 0: CV ADCs clamp immediately and track switches back to canonical DEFAULT_PARAMS_24
        h.set_adc_en(False)
        for _ in range(8):
            await RisingEdge(h.adapter.core_clk)
            h.tick += 1
            if (h.tick % 4) == 0:
                h.t = (h.t + 1) & 0xFFFFFFFF
        while (h.tick % 4) != 0:
            await RisingEdge(h.adapter.core_clk)
            h.tick += 1
            if (h.tick % 4) == 0:
                h.t = (h.t + 1) & 0xFFFFFFFF
        await Timer(500, unit="ns")
        assert h.adc.ladder_codes()[:4] == [0, 0, 0, 0]
        got_def = h.dac.codes()[0]
        exp_def = eval_ishikai_track((h.t - 1) & 0xFFFFFFFF, 4, False)
        assert got_def == exp_def


async def _wait_8b_step0(dut, h: TransportHarness, *, ch: int = 0, max_ticks: int = 300) -> None:
    """Wait on `gclk_adc` until channel `ch`'s 8-bit ADC ladder wraps to `step_eff == 0` (`ladder == 255`).

    Tracks `h.tick` / `h.t` across `core_clk` edges in the background so golden `t` stays exact.
    """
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
async def cocotb_adc_hysteresis_8b_needle_and_cv_dither_suppression(dut):
    """Verify 8-bit ADC 1-LSB digital hysteresis suppresses Track Needle boundary (`2<->3`) & CV dither."""
    # Needle code 2 -> semitone 0 (Track 0: the42melody, 0 for t < 1024 when adc_en=0)
    # Needle code 3 -> semitone 1 (Track 1: fractaltrees, non-zero t & 0xFF for odd t!)
    assert needle_semitone(2) == 0 and needle_semitone(3) == 1
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_en=False, needle_en=True) as h:
        h.set_needle(2)
        await _wait_8b_step0(dut, h, ch=4)
        # Sweep 1 commits needle=2 (Track 0 -> DAC==0); stage 1-LSB dither to needle=3 (Track 1)
        await _wait_8b_step0(dut, h, ch=4)
        h.set_needle(3)
        t_s, got = await _advance_to_odd_frame_and_read(h)
        assert got == eval_ishikai_track(t_s, 0, False) == 0
        # Sweep 2 (needle=3, 1-LSB dither): must hold Track 0 (DAC==0); stage return to needle=2
        await _wait_8b_step0(dut, h, ch=4)
        h.set_needle(2)
        t_s, got = await _advance_to_odd_frame_and_read(h)
        assert got == 0, f"1-LSB needle dither falsely flipped Track 0 -> Track 1: got {got}"
        # Sweep 3 (needle=2): alternating 2<->3 dither stays pinned on Track 0!
        await _wait_8b_step0(dut, h, ch=4)
        h.set_needle(3)
        t_s, got = await _advance_to_odd_frame_and_read(h)
        assert got == 0, f"Alternating needle dither escaped hysteresis: got {got}"


@cocotb.test()
async def cocotb_adc_hysteresis_8b_steady_tracking(dut):
    """Verify 8-bit ADC hysteresis holds 1st steady 1-LSB move (`needle 2 -> 3`) and commits on 2nd sweep."""
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_en=False, needle_en=True) as h:
        h.set_needle(2)
        await _wait_8b_step0(dut, h, ch=4)
        # Sweep 1 commits needle=2 (Track 0); stage 1st steady needle=3
        await _wait_8b_step0(dut, h, ch=4)
        h.set_needle(3)
        t_s, got = await _advance_to_odd_frame_and_read(h)
        assert got == 0
        # Sweep 2 (1st consecutive needle=3): arms pending, holds Track 0 (DAC == 0)
        await _wait_8b_step0(dut, h, ch=4)
        t_s, got = await _advance_to_odd_frame_and_read(h)
        assert got == 0, f"1st steady 1-LSB sweep committed prematurely: got {got}"
        # Sweep 3 (2nd consecutive needle=3): commits Track 1 (fractaltrees != 0!)
        await _wait_8b_step0(dut, h, ch=4)
        t_s, got = await _advance_to_odd_frame_and_read(h)
        exp_t1 = eval_ishikai_track(t_s, 1, False)
        assert exp_t1 != 0 and got == exp_t1, (
            f"2nd steady 1-LSB sweep failed to commit Track 1: got {got}, exp {exp_t1}"
        )


@cocotb.test()
async def cocotb_adc_hysteresis_8b_rail_boundaries(dut):
    """Verify 8-bit ADC rail escapes (`0`/`255`) commit in 1 sweep while 1-LSB off-rail moves (`0->1`) hold."""
    # On Track 0 (`the42melody`) with `adc_en=1, p2=0 (sc=0)` at odd `t`:
    #   p0=0 -> DAC == 0; p0=1 -> DAC == t & 0xFF (non-zero!).
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_en=True, needle_en=False) as h:
        h.set_knobs_8b((1, 0, 0, 0))
        await _wait_8b_step0(dut, h, ch=0)
        # Cold-start `out=0 -> 1` is a 1-LSB off-rail move: Sweep 1 arms pending, Sweep 2 commits p0=1.
        await _wait_8b_step0(dut, h, ch=0)
        await _wait_8b_step0(dut, h, ch=0)
        h.set_knobs_8b((0, 0, 0, 0))
        t_s, got = await _advance_to_odd_frame_and_read(h)
        assert got == eval_ishikai_track(t_s, 0, True, (1, 0, 0, 0)) and got != 0
        # Next sweep (1-LSB rail escape `1 -> 0`): commits immediately in 1 sweep; stage 1-LSB off-rail `0 -> 1`
        await _wait_8b_step0(dut, h, ch=0)
        h.set_knobs_8b((1, 0, 0, 0))
        t_s, got = await _advance_to_odd_frame_and_read(h)
        assert got == 0, f"Rail escape to p0=0 failed to commit in 1 sweep: got {got}"
        # Following sweep (1-LSB off-rail `0 -> 1`): holds pinned at 0!
        await _wait_8b_step0(dut, h, ch=0)
        t_s, got = await _advance_to_odd_frame_and_read(h)
        assert got == 0, f"1-LSB off-rail move escaped hysteresis on 1st sweep: got {got}"


def test_ishikai_reset_and_standby() -> None:
    """Verify `rst_n=0` clamp, `ena=0 -> 1` resume, and mid-run `rst_n=0 -> 1` recovery for ISHI-KAI."""
    run_reset_and_standby("ishikai")


def test_ishikai_end_to_end_mixed_signal() -> None:
    """Verify end-to-end digital mixed-signal sweep, 8-bit CV, needle, standby & reset for ISHI-KAI."""
    run_end_to_end_mixed_signal("ishikai")


def test_ishikai_transport() -> None:
    """Verify all 7 transport control & CDC corner-case tests for ISHI-KAI."""
    run_transport("ishikai")


def test_ishikai_ties_and_div250() -> None:
    """Verify ISHI-KAI tie outputs, `/25`+`/250` half-phase clock gates, quiet/active/flush & sync clear."""
    run_cocotb_test(
        "ishikai",
        test_module="ishikai.test_ishikai_cocotb",
        test_filter=(
            "cocotb_(standby_ties_and_clamp|div250_quiet_when_disabled|"
            "div250_active_and_flush|ena_flush_clears_syncs|"
            "async_rst_n_during_clk_high_and_subcycle_ena_flush|"
            "reset_wakeup_held_high_suppressed)"
        ),
        min_tests=6,
    )


def test_ishikai_track_and_needle() -> None:
    """Verify ISHI-KAI `track_up`/`track_down`, DMM staircase, 1V/Oct track needle & independent clamping."""
    run_cocotb_test(
        "ishikai",
        test_module="ishikai.test_ishikai_cocotb",
        test_filter=(
            "cocotb_(track_up_down_wrap_and_chord_reset|step_in_dmm_staircase|"
            "needle_1voct_quantization_and_transpose|"
            "adc_en_and_needle_en_independent_clamping)"
        ),
        min_tests=4,
    )


def test_ishikai_grain_size() -> None:
    """Verify ISHI-KAI `grain_up`/`grain_down` 8-step table, loop wrap, both-HIGH reset & flush."""
    run_cocotb_test(
        "ishikai",
        test_module="ishikai.test_ishikai_cocotb",
        test_filter="cocotb_grain_size_",
        min_tests=5,
    )


def test_ishikai_adc8b() -> None:
    """Verify ISHI-KAI 5x 8-bit ramp ADCs (`adc_en` & `needle_en`) across nominal/boundary CVs & toggles."""
    run_cocotb_test(
        "ishikai",
        test_module="ishikai.test_ishikai_cocotb",
        test_filter="cocotb_adc8b_",
        min_tests=1,
    )


def test_ishikai_adc_hysteresis() -> None:
    """Verify ISHI-KAI 8-bit ADC 1-LSB digital hysteresis on 1V/Oct track needle & CV boundary codes."""
    run_cocotb_test(
        "ishikai",
        test_module="ishikai.test_ishikai_cocotb",
        test_filter="cocotb_adc_hysteresis_",
        min_tests=3,
    )


def test_ishikai_wav() -> None:
    """Render and golden-verify digital 8 kHz WAV output for ISHI-KAI."""
    run_wav("ishikai")


def test_ishikai_wav_param_sweep() -> None:
    """Render and golden-verify 8-bit CV-step parameter-transition 8 kHz digital WAV for ISHI-KAI."""
    run_wav_param_sweep("ishikai")
