# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Shared top-level cocotb testbase spanning all chip/macro variants (`tt` & `ishikai`).

Instantiated per target in `ttgf/test_ttgf_cocotb.py` and `ishikai/test_ishikai_cocotb.py`.
Supports RTL (Verilator/Icarus), post-PnR Gate-Level (Verilator/Icarus), and post-PnR SDF GL
(Icarus `-gspecify -DSDF_ANNOTATE` at `max`/`min` corners).
"""

from __future__ import annotations

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

from bytebeat.formulas import eval_ishikai_track, eval_tracks_24
from stuff.harness import TopDutAdapter, TransportHarness, current_variant
from stuff.runner import (
    INIT_PARAMS,
    SAMPLE_TICKS,
    VariantConfig,
    is_sdf_mode,
    pack_tt_ui,
    run_cocotb_test,
)


def _assert_outputs_resolvable(dut, variant: VariantConfig) -> None:
    """Assert all digital & analog-MSB outputs are fully resolved (zero X/Z in 4-state GL)."""
    if variant.name == "tt":
        assert dut.uo_out.value.is_resolvable, f"uo_out has X/Z: {dut.uo_out.value}"
        assert dut.uio_out.value.is_resolvable, f"uio_out has X/Z: {dut.uio_out.value}"
        assert dut.uio_oe.value.is_resolvable, f"uio_oe has X/Z: {dut.uio_oe.value}"
        assert dut.ua.value[4].is_resolvable, f"ua[4] has X/Z: {dut.ua.value}"
        assert dut.ua.value[5].is_resolvable, f"ua[5] has X/Z: {dut.ua.value}"
    else:
        for sig in (*variant.high_tie_outputs, *variant.low_tie_outputs):
            val = getattr(dut, sig).value
            assert val.is_resolvable, f"{sig} has X/Z: {val}"


def _assert_tie_outputs(dut, variant: VariantConfig, label: str = "") -> None:
    """Assert all high/low pad-control tie outputs match their static logic levels."""
    pfx = f"{label}: " if label else ""
    for sig in variant.high_tie_outputs:
        assert int(getattr(dut, sig).value) == 1, f"{pfx}{sig} != 1"
    for sig in variant.low_tie_outputs:
        assert int(getattr(dut, sig).value) == 0, f"{pfx}{sig} != 0"


def _assert_clamped_zero(dut, adapter: TopDutAdapter, variant: VariantConfig, label: str) -> None:
    """Assert zero-X full clamp of all ADC/DAC ladders and digital outputs."""
    _assert_outputs_resolvable(dut, variant)
    if variant.name == "tt":
        assert int(dut.uio_oe.value) == 0x00, f"{label}: uio_oe not 0"
        assert int(dut.uio_out.value) == 0x00, f"{label}: uio_out not 0"
        assert int(dut.uo_out.value) == 0x00, f"{label}: uo_out not 0"
        assert adapter.read_ua_msbs() == [0, 0], f"{label}: ua MSBs not 0"
        assert adapter.adc.ladder_codes() == [0] * 4, f"{label}: 4b ADC ladders not 0"
    else:
        _assert_tie_outputs(dut, variant, label)
        assert adapter.adc.ladder_codes() == [0] * 5, f"{label}: 5x 8b ADC ladders not 0"
    assert adapter.dac.codes() == [0] * variant.n_dacs, f"{label}: DAC codes not 0"
    assert adapter.dac.voltages() == [0.0] * variant.n_dacs, f"{label}: DAC voltages not 0"


def _expected_default_dacs(variant: VariantConfig, t_idx: int, *, track: int = 2) -> list[int]:
    """Expected power-on DAC codes: `(t_idx, INIT_PARAMS)` on TT, canonical Track 2 on 24-track macros."""
    if variant.name == "tt":
        exp_24 = eval_tracks_24(t_idx, *INIT_PARAMS)
        return [exp_24[2], exp_24[1]]
    return [eval_ishikai_track(t_idx, track, False)]


def _assert_active_dacs(
    dut, adapter: TopDutAdapter, variant: VariantConfig, exp_dacs: list[int], label: str
) -> None:
    """Assert zero-X bit-exact DAC codes (and TT `uo_out`/`ua` MSBs or macro tie outputs)."""
    _assert_outputs_resolvable(dut, variant)
    got_dacs = adapter.dac.codes()
    assert got_dacs == exp_dacs, (
        f"[{variant.name}] {label} DAC mismatch: got {got_dacs}, exp {exp_dacs}"
    )
    if variant.name == "tt":
        assert int(dut.uio_oe.value) == 0x00, f"{label}: uio_oe != 0"
        assert int(dut.uio_out.value) == 0x00, f"{label}: uio_out != 0"
        assert int(dut.uo_out.value) == exp_dacs[0], (
            f"{label} uo_out mismatch: got 0x{int(dut.uo_out.value):02x}, exp 0x{exp_dacs[0]:02x}"
        )
        assert adapter.read_ua_msbs() == [(c >> 7) & 1 for c in exp_dacs]
    else:
        _assert_tie_outputs(dut, variant, label)


@cocotb.test()
async def cocotb_reset_and_standby(dut):
    """Verify `rst_n=0` clamp, `ena=0 -> 1` resume, and mid-run `rst_n=0 -> 1` recovery with zero X-latching."""
    variant = current_variant()
    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=2, dac1_sel=1)
    _assert_clamped_zero(dut, adapter, variant, "initial reset")

    # Frame 2 (t=1): non-zero on both TT ([255, 1]) & 24-track Track 2 untitleddroid ([255]).
    exp_f2 = _expected_default_dacs(variant, 1, track=2)
    assert any(c != 0 for c in exp_f2)

    if variant.name == "tt":
        adapter.adc.set_codes(list(INIT_PARAMS))
    else:
        adapter.adc.set_codes([0, 0, 0, 0, 0])
    adapter.adc.start()
    try:
        await adapter.release_reset(enable=True)
        if variant.name == "tt":
            await adapter.wait_core_ticks(2 * SAMPLE_TICKS)
        else:
            # Select Track 2 (untitleddroid, non-zero 255 at t=1) at t=0, then advance 1 frame -> t=1
            await adapter.select_ishikai_track_at_t0(2)
            await adapter.wait_core_ticks(SAMPLE_TICKS)
        await Timer(500, unit="ns")
        _assert_active_dacs(dut, adapter, variant, exp_f2, "active Frame 2")

        # Standby clamp (`ena=0`): zeroes all ADC/DAC ladders and digital outputs.
        await adapter.set_ena(0)
        if variant.is_24track_macro:
            await ClockCycles(dut.clk, 4)
        await Timer(500, unit="ns")
        _assert_clamped_zero(dut, adapter, variant, "standby ena=0")

        # Standby recovery (`ena=0 -> 1`): verify zero-X bit-exact resumed output.
        if variant.name == "tt":
            dut.ena.value = 1
            await Timer(500, unit="ns")
            _assert_active_dacs(dut, adapter, variant, exp_f2, "ena=1 in-flight Frame 2 recovery")

            await adapter.wait_core_ticks(SAMPLE_TICKS)
            await Timer(500, unit="ns")
            _assert_active_dacs(
                dut, adapter, variant, _expected_default_dacs(variant, 2), "ena=1 resumed Frame 3"
            )
        else:
            # 24-track macro ena=0 synchronously flushes core to Frame 0 / base_track=0; ena=1 restarts cleanly.
            await adapter.set_ena(1)
            await adapter.wait_core_ticks(1)
            await Timer(500, unit="ns")
            _assert_active_dacs(
                dut, adapter, variant, [0] * variant.n_dacs, "ena=1 restart Frame 0"
            )

            # Re-select Track 2 cleanly after ena flush (note 1 tick already elapsed)
            await FallingEdge(dut.clk)
            dut.rst_n.value = 0
            await ClockCycles(dut.clk, 4)
            await adapter.release_reset(enable=True)
            await adapter.select_ishikai_track_at_t0(2)
            await adapter.wait_core_ticks(SAMPLE_TICKS)
            await Timer(500, unit="ns")
            _assert_active_dacs(dut, adapter, variant, exp_f2, "ena=1 restart Frame 2")

        # Mid-run `rst_n=0 -> 1` re-assertion: clamps cleanly and restarts bit-exact with zero X-latching.
        await FallingEdge(dut.clk)
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 4)
        await Timer(500, unit="ns")
        _assert_clamped_zero(dut, adapter, variant, "mid-run rst_n=0")

        await adapter.release_reset(enable=True)
        if variant.name == "tt":
            await adapter.wait_core_ticks(1)
            await Timer(500, unit="ns")
            _assert_active_dacs(
                dut, adapter, variant, [0] * variant.n_dacs, "rst_n=1 restart Frame 0"
            )
            await adapter.wait_core_ticks(2 * SAMPLE_TICKS - 1)
            await Timer(500, unit="ns")
            _assert_active_dacs(dut, adapter, variant, exp_f2, "rst_n=1 restart Frame 2")
        else:
            await adapter.select_ishikai_track_at_t0(2)
            await adapter.wait_core_ticks(SAMPLE_TICKS)
            await Timer(500, unit="ns")
            _assert_active_dacs(dut, adapter, variant, exp_f2, "rst_n=1 restart Frame 2")
    finally:
        adapter.adc.stop()


async def _run_ishikai_sdf_short_window(dut, variant: VariantConfig) -> None:
    """Focused SDF GL check exercising /250, u_icg, track_up/down CDC, and `ena=0 -> 1` recovery."""
    async with TransportHarness(dut, variant) as h:
        # Arm synchronizer (4 ticks), step Track 0 -> 1 -> 2, verify bit-exact non-zero audio.
        await h.run_ticks(4)
        await h.run_ticks(1, track_up=True)
        await h.run_ticks(1)
        await h.run_ticks(1, track_up=True)
        await h.run_ticks(5)
        assert h.base_track == 2
        _assert_outputs_resolvable(dut, variant)
        _assert_tie_outputs(dut, variant, "SDF active")

        # Deassert ena -> 1 flush pulse + full clamp of 1 DAC & 5 ADCs, then bit-exact ena=1 recovery.
        await h.adapter.set_ena(0)
        await ClockCycles(dut.clk, 4)
        await Timer(500, unit="ns")
        _assert_clamped_zero(dut, h.adapter, variant, "SDF ena=0")

        await h.adapter.set_ena(1)
        h.reset_golden_state()
        await h.run_ticks(2 * SAMPLE_TICKS + 1)
        _assert_outputs_resolvable(dut, variant)


async def _run_ishikai_mixed_signal_8b(dut, variant: VariantConfig) -> None:
    """24-track 5V macro end-to-end mixed-signal sweep: 5x 8b ADC, adc_en, needle_en, standby & reset."""
    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(adc_en=True, needle_en=True)

    # Needle code 9 -> semitone = ((9 * 60) + 128) >> 8 = 2 (Track 2 untitleddroid)
    # CV vectors: nominal -> all-zero -> all-ones
    cv_vecs = (
        ((0x50, 0x10, 0x30, 0x20), 9, 2),  # Track 2 (untitleddroid)
        ((0x00, 0x00, 0x00, 0x00), 17, 4),  # semitone=4 -> Track 4 (sierpinskiharmony)
        ((0xFF, 0xFF, 0xFF, 0xFF), 9, 2),  # Track 2 at max 8-bit CV
    )
    adapter.adc.set_codes([*cv_vecs[0][0], cv_vecs[0][1]])
    adapter.adc.start()
    try:
        await adapter.release_reset(enable=True)
        tick = 0
        t_val = 0

        async def _advance(n_ticks: int) -> None:
            nonlocal tick, t_val
            for _ in range(n_ticks):
                await RisingEdge(adapter.core_clk)
                tick += 1
                if (tick % 4) == 0:
                    t_val = (t_val + 1) & 0xFFFFFFFF

        for idx, (cv8, needle_code, exp_track) in enumerate(cv_vecs):
            if idx > 0:
                await FallingEdge(dut.clk)
                adapter.adc.set_codes([*cv8, needle_code])
            # Cold start: 40 gclk ticks; mid-run (with 1-LSB hysteresis settle): 84 gclk ticks
            await _advance(40 if idx == 0 else 84)
            pad = (4 - (tick % 4)) % 4
            if pad:
                await _advance(pad)
            for _ in range(3):
                await Timer(500, unit="ns")
                exp = [eval_ishikai_track((t_val - 1) & 0xFFFFFFFF, exp_track, True, cv8)]
                _assert_active_dacs(dut, adapter, variant, exp, f"8b vec{idx} t={t_val - 1}")
                await _advance(4)

        # Live ena=0 standby clamp + restart cleanly into Frame 0
        await adapter.set_ena(0)
        await Timer(25, unit="us")
        _assert_clamped_zero(dut, adapter, variant, "live ena=0")

        await adapter.set_ena(1)
        await adapter.wait_core_ticks(1)
        await Timer(500, unit="ns")
        _assert_active_dacs(dut, adapter, variant, [0], "ena-restart frame 0")

        # Mid-stream rst_n=0 clamps all 5 ADCs + 1 DAC cleanly
        await FallingEdge(dut.clk)
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 2 * variant.tick_div)
        await Timer(500, unit="ns")
        _assert_clamped_zero(dut, adapter, variant, "mid-stream rst_n=0")

        await adapter.release_reset(enable=True)
        await adapter.wait_core_ticks(1)
        await Timer(500, unit="ns")
        _assert_active_dacs(dut, adapter, variant, [0], "rst_n-restart frame 0")
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_end_to_end_mixed_signal(dut):
    """Bit-exact mixed-signal sweep: ADC CV sweeps, boundary CVs, mux/needle, `ena` & `rst_n` recovery."""
    variant = current_variant()
    if variant.is_24track_macro:
        if is_sdf_mode():
            await _run_ishikai_sdf_short_window(dut, variant)
        else:
            await _run_ishikai_mixed_signal_8b(dut, variant)
        return

    dac0_sel, dac1_sel = 2, 1  # untitleddroid on DAC0, fractaltrees on DAC1 (TT)
    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=dac0_sel, dac1_sel=dac1_sel)

    def _expected_dacs(samples_24: list[int], cur_sels: tuple[int, int]) -> list[int]:
        return [samples_24[cur_sels[0]], samples_24[cur_sels[1]]]

    def _check_frame(
        label: str,
        exp_24: list[int],
        uo_mid: int | None,
        dac_mid: list[int],
        ua_mid: list[int],
        cur_sels: tuple[int, int],
    ) -> None:
        exp_dacs = _expected_dacs(exp_24, cur_sels)
        assert uo_mid == exp_dacs[0], (
            f"{label} uo_out raw 8-bit PCM mismatch: got 0x{uo_mid:02x}, exp 0x{exp_dacs[0]:02x}"
        )
        assert ua_mid == [(c >> 7) & 1 for c in exp_dacs]
        assert dac_mid == exp_dacs, (
            f"[tt] {label} DAC 8-bit mismatch: got {dac_mid}, exp {exp_dacs}"
        )

    async def _run_frame(
        mid_cv: list[int] | None = None, ui_val: int | None = None
    ) -> tuple[int | None, list[int], list[int]]:
        uo_mid: int | None = None
        dac_mid: list[int] = []
        ua_mid: list[int] = []
        for cyc in range(SAMPLE_TICKS):
            if cyc == 0 and (mid_cv is not None or ui_val is not None):
                await FallingEdge(dut.clk)
                if ui_val is not None:
                    dut.ui_in.value = ui_val
                if mid_cv is not None:
                    adapter.adc.set_codes(mid_cv)
            await RisingEdge(adapter.core_clk)
            if cyc == SAMPLE_TICKS // 2:
                await Timer(500, unit="ns")
                _assert_outputs_resolvable(dut, variant)
                assert int(dut.uio_oe.value) == 0x00
                assert int(dut.uio_out.value) == 0x00
                uo_mid = int(dut.uo_out.value)
                ua_mid = adapter.read_ua_msbs()
                dac_mid = adapter.dac.codes()
        return uo_mid, dac_mid, ua_mid

    tt_frame_sels: dict[int, tuple[int, int]] = {
        4: (0, 4),
        9: (0, 1),
        10: (2, 3),
        11: (4, 1),
        12: (3, 0),
        13: (0, 1),
        14: (2, 3),
        15: (4, 1),
        16: (2, 1),
    }

    adapter.adc.set_codes([5, 1, 3, 0])
    adapter.adc.start()
    try:
        await adapter.release_reset(enable=True)

        for frame_idx in range(17):
            mid_cv: list[int] | None = None
            ui_val: int | None = None
            if frame_idx == 4:
                mid_cv = [0, 0, 0, 0]
            elif frame_idx == 8:
                mid_cv = [15, 15, 15, 15]
            if frame_idx in tt_frame_sels:
                dac0_sel, dac1_sel = tt_frame_sels[frame_idx]
                ui_val = pack_tt_ui(dac0_sel, dac1_sel)

            uo_mid, dac_mid, ua_mid = await _run_frame(mid_cv=mid_cv, ui_val=ui_val)
            if frame_idx == 0:
                exp_24 = [0] * 24
            else:
                t_idx = frame_idx - 1
                if frame_idx <= 4:
                    params = INIT_PARAMS
                elif frame_idx <= 8:
                    params = (5, 1, 3, 0)
                elif frame_idx <= 12:
                    params = (0, 0, 0, 0)
                else:
                    params = (15, 15, 15, 15)
                exp_24 = eval_tracks_24(t_idx, *params)

            _check_frame(
                f"Frame {frame_idx}", exp_24, uo_mid, dac_mid, ua_mid, (dac0_sel, dac1_sel)
            )

        await adapter.wait_core_ticks(1)
        await Timer(500, unit="ns")
        _assert_outputs_resolvable(dut, variant)
        active_codes = adapter.dac.codes()
        active_uo = int(dut.uo_out.value)
        assert any(c > 0 for c in active_codes), f"Expected non-zero DAC codes: {active_codes}"

        await adapter.set_ena(0)
        await Timer(500, unit="ns")
        _assert_clamped_zero(dut, adapter, variant, "live ena=0")

        dut.ena.value = 1
        await Timer(500, unit="ns")
        _assert_outputs_resolvable(dut, variant)
        assert int(dut.uo_out.value) == active_uo
        assert adapter.dac.codes() == active_codes, (
            f"ena=1 recovery DAC codes mismatch: got {adapter.dac.codes()}, exp {active_codes}"
        )
        assert adapter.read_ua_msbs() == [(c >> 7) & 1 for c in active_codes]
        await adapter.wait_core_ticks(SAMPLE_TICKS - 1)
        for resume_t in (17, 18):
            uo_mid, dac_mid, ua_mid = await _run_frame()
            _check_frame(
                f"ena-resume t={resume_t}",
                eval_tracks_24(resume_t, 15, 15, 15, 15),
                uo_mid,
                dac_mid,
                ua_mid,
                (dac0_sel, dac1_sel),
            )

        adapter.adc.set_codes([5, 1, 3, 0])
        await FallingEdge(dut.clk)
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 2 * variant.tick_div)
        await Timer(500, unit="ns")
        _assert_clamped_zero(dut, adapter, variant, "mid-stream rst_n=0")

        await adapter.release_reset(enable=True)
        for restart_idx in range(4):
            uo_mid, dac_mid, ua_mid = await _run_frame()
            exp_24 = [0] * 24 if restart_idx == 0 else eval_tracks_24(restart_idx - 1, *INIT_PARAMS)
            _check_frame(
                f"Restart frame {restart_idx}",
                exp_24,
                uo_mid,
                dac_mid,
                ua_mid,
                (dac0_sel, dac1_sel),
            )
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_step_mode_freeze(dut):
    """Verify `step_mode=1` freezes grain while low byte `t[7:0]` keeps advancing."""
    async with TransportHarness(dut, current_variant()) as tr:
        await tr.run_ticks(16, step_mode=False)
        await tr.run_ticks(16, step_mode=True)
        assert tr.seen_grains == {0}
        assert tr.t == 8


@cocotb.test()
async def cocotb_step_in_short_pulse(dut):
    """Verify a 1-tick `step_in` pulse steps grain +1 once after 2-FF CDC."""
    async with TransportHarness(dut, current_variant()) as tr:
        await tr.run_ticks(8, step_mode=True)
        await tr.run_ticks(1, step_mode=True, short_step=True)
        await tr.run_ticks(15, step_mode=True)
        assert tr.seen_grains == {0, 1}
        assert (tr.t >> 8) == 1


@cocotb.test()
async def cocotb_step_in_held_high_single_edge(dut):
    """Verify a multi-tick held-HIGH `step_in` advances grain once per rising edge."""
    async with TransportHarness(dut, current_variant()) as tr:
        await tr.run_ticks(8, step_mode=True)
        await tr.run_ticks(4, step_mode=True, hold_step=True)
        await tr.run_ticks(4, step_mode=True)
        await tr.run_ticks(4, step_mode=True, hold_step=True)
        await tr.run_ticks(8, step_mode=True)
        assert tr.seen_grains == {0, 1, 2}
        assert (tr.t >> 8) == 2


@cocotb.test()
async def cocotb_t_reset_pulse_and_hold(dut):
    """Verify 1-tick `t_reset` pulse and multi-tick hold reset/hold `t = 0` cleanly."""
    async with TransportHarness(dut, current_variant()) as tr:
        await tr.run_ticks(8, step_mode=True)
        await tr.run_ticks(1, step_mode=True, short_step=True)
        await tr.run_ticks(7, step_mode=True)
        await tr.run_ticks(1, step_mode=True, short_rst=True)
        await tr.run_ticks(3, step_mode=True)
        await tr.run_ticks(1, step_mode=True, short_step=True)
        await tr.run_ticks(3, step_mode=True)
        await tr.run_ticks(8, step_mode=True, hold_rst=True)
        await tr.run_ticks(8, step_mode=True)
        assert tr.seen_grains == {0, 1}
        assert tr.t == 2


@cocotb.test()
async def cocotb_transport_step_in_ignored_in_freerun(dut):
    """Verify `step_in` pulses and held-HIGH levels do not step grain while `step_mode=0`."""
    async with TransportHarness(dut, current_variant()) as tr:
        await tr.run_ticks(4, step_mode=False)
        await tr.run_ticks(1, step_mode=False, short_step=True)
        await tr.run_ticks(3, step_mode=False)
        await tr.run_ticks(4, step_mode=False, hold_step=True)
        await tr.run_ticks(8, step_mode=False)
        assert tr.seen_grains == {0}
        assert tr.t == 5


@cocotb.test()
async def cocotb_transport_priority_and_freerun_resume(dut):
    """Verify back-to-back `step_in`, smooth `step_mode 1->0` resume, and `t_reset` priority."""
    variant = current_variant()
    async with TransportHarness(dut, variant) as tr:
        await tr.run_ticks(4, step_mode=True)
        # Back-to-back 1-tick pulses separated by a 1-tick LOW gap -> two distinct grain steps.
        await tr.run_ticks(1, step_mode=True, short_step=True)
        await tr.run_ticks(1, step_mode=True)
        await tr.run_ticks(1, step_mode=True, short_step=True)
        await tr.run_ticks(5, step_mode=True)
        assert tr.seen_grains == {0, 1, 2}
        assert (tr.t >> 8) == 2

        # Exiting step_mode=0 resumes free-run smoothly (+2 samples over 8 ticks) from grain=2.
        # On ISHI-KAI (`GRAIN_CTRL=true`), each `step_rising` resets `grain_off = 0` (leaving 3
        # sample ticks after the 2nd step: `t & 0xFF == 3`); on TT (`GRAIN_CTRL=false`), `t[7:0]`
        # runs continuously across `step_rising` (`t & 0xFF == 5`).
        t_before_resume = tr.t
        await tr.run_ticks(8, step_mode=False)
        assert (tr.t >> 8) == 2
        assert tr.t == t_before_resume + 2
        assert (tr.t & 0xFF) == (3 if variant.is_24track_macro else 5)

        # Simultaneous t_reset + step_mode + step_in: t_reset takes strict priority (`t = 0`).
        await tr.run_ticks(4, step_mode=True, hold_step=True, hold_rst=True)
        await tr.run_ticks(4, step_mode=False)
        assert (tr.t >> 8) == 0
        assert tr.t == 1


@cocotb.test()
async def cocotb_transport_subcycle_glitch_rejection(dut):
    """Verify narrow inter-`core_clk` glitches on `step_in` are rejected by 2-FF CDC, then a valid pulse steps."""
    variant = current_variant()
    async with TransportHarness(dut, variant) as tr:
        await tr.run_ticks(8, step_mode=True)

        # Inject 3 narrow glitches strictly between `core_clk` rising edges (returning LOW well before setup).
        for _ in range(3):
            if variant.name == "tt":
                dut.ui_in.value = pack_tt_ui(tr.dac0_sel, tr.dac1_sel, step_mode=True, step_in=True)
                await Timer(2, unit="us")
                dut.ui_in.value = pack_tt_ui(
                    tr.dac0_sel, tr.dac1_sel, step_mode=True, step_in=False
                )
            else:
                dut.step_in.value = 1
                await ClockCycles(dut.clk, 10)  # 1.25 us inside 31.25 us gclk window
                await FallingEdge(dut.clk)
                dut.step_in.value = 0
            await tr.run_ticks(2, step_mode=True)

        await tr.run_ticks(4, step_mode=True)
        assert tr.seen_grains == {0}, f"Glitch falsely stepped grain: {tr.seen_grains}"
        assert (tr.t >> 8) == 0

        # Confirm transport remains responsive to a valid full-tick `step_in` pulse.
        await tr.run_ticks(1, step_mode=True, short_step=True)
        await tr.run_ticks(7, step_mode=True)
        assert tr.seen_grains == {0, 1}
        assert (tr.t >> 8) == 1


def run_reset_and_standby(variant: str) -> None:
    """Verify `rst_n=0` clamp, `ena=0 -> 1` resume, and mid-run `rst_n=0 -> 1` recovery for `variant`."""
    run_cocotb_test(
        variant,
        test_module="stuff.top_cocotb",
        test_filter="cocotb_reset_and_standby",
        min_tests=1,
    )


def run_end_to_end_mixed_signal(variant: str) -> None:
    """Verify end-to-end digital mixed-signal sweep, CV toggles, standby & reset for `variant`."""
    run_cocotb_test(
        variant,
        test_module="stuff.top_cocotb",
        test_filter="cocotb_end_to_end_mixed_signal",
        min_tests=1,
    )


def run_transport(variant: str) -> None:
    """Verify all 7 transport control & CDC corner-case tests for `variant`."""
    run_cocotb_test(
        variant,
        test_module="stuff.top_cocotb",
        test_filter=(
            "cocotb_(step_mode_freeze|step_in_short_pulse|"
            "step_in_held_high_single_edge|t_reset_pulse_and_hold|"
            "transport_step_in_ignored_in_freerun|"
            "transport_priority_and_freerun_resume|"
            "transport_subcycle_glitch_rejection)"
        ),
        min_tests=7,
    )
