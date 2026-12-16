# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Cocotb-side GL/SDF-safe DUT adapters, transport scoreboard, and WAV frame capture."""

from __future__ import annotations

import os

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

from bytebeat.formulas import (
    GRAIN_SEL_DEFAULT,
    advance_grain,
    eval_ishikai_track,
    eval_tracks_24,
    resolve_track,
    update_base_track,
)
from stuff.analog_model import R2RAdcModel, R2RDacModel
from stuff.runner import (
    INIT_PARAMS,
    SAMPLE_TICKS,
    VARIANTS,
    VariantConfig,
    is_gates_mode,
    is_sdf_mode,
    pack_tt_ui,
)


def current_variant() -> VariantConfig:
    """Return the active `VariantConfig` inside a cocotb test (from `TOP_VARIANT`)."""
    return VARIANTS[os.environ.get("TOP_VARIANT", "tt")]


def core_clock_signal(dut, variant: VariantConfig):
    """Return the 32.000 kHz core clock signal (`dut.clk` for TT, `dut.u_dut.gclk` for ISHI-KAI)."""
    if variant.name == "tt":
        return dut.clk
    return dut.u_dut.gclk


class TopDutAdapter:
    """Unified, GL/SDF-safe async adapter for both `tt` and `ishikai` DUTs inside cocotb."""

    def __init__(self, dut, variant: VariantConfig, *, vdd: float | None = None) -> None:
        self.dut = dut
        self.variant = variant
        self.vdd = variant.vdd if vdd is None else vdd
        if variant.name == "tt":
            self.adc = R2RAdcModel(dut, drive_handle=dut.ua_in, expected_channels=4, vdd=self.vdd)
            self.adc8 = None
        else:
            # 19-pad ISHI-KAI: 5x 8-bit ramp ADCs (ch 0..3 = ua[0..3] CV, ch 4 = ua[4] 1V/Oct needle)
            self.adc = R2RAdcModel(
                dut, drive_handle=dut.ua_in, expected_channels=5, vdd=self.vdd, bits=8
            )
            self.adc8 = self.adc
        self.dac = R2RDacModel(dut, expected_channels=variant.n_dacs, vdd=self.vdd)
        self.core_clk = core_clock_signal(dut, variant)
        self.is_gates = is_gates_mode()
        self.is_sdf = is_sdf_mode()

    async def init_in_reset(
        self,
        *,
        dac0_sel: int = 0,
        dac1_sel: int = 1,
        adc_en: bool = False,
        needle_en: bool = False,
        ena_during_reset: bool | None = None,
    ) -> None:
        """Start the DUT clock and hold `rst_n = 0` for 4 input-clock cycles."""
        clock = Clock(self.dut.clk, self.variant.clk_period_ps, unit="ps", impl="gpi")
        cocotb.start_soon(clock.start())
        self.dut.rst_n.value = 0
        self.dut.ua_in.value = 0
        if self.variant.name == "tt":
            self.dut.ena.value = 1 if ena_during_reset is None else int(ena_during_reset)
            self.dut.ui_in.value = pack_tt_ui(dac0_sel, dac1_sel)
            self.dut.uio_in.value = 0
        else:
            self.dut.ena.value = 0 if ena_during_reset is None else int(ena_during_reset)
            self.dut.adc_en.value = 1 if adc_en else 0
            self.dut.needle_en.value = 1 if needle_en else 0
            self.dut.track_up.value = 0
            self.dut.track_down.value = 0
            self.dut.step_in.value = 0
            self.dut.step_mode.value = 0
            self.dut.t_reset.value = 0
            self.dut.grain_up.value = 0
            self.dut.grain_down.value = 0
        await ClockCycles(self.dut.clk, 4)

    async def release_reset(self, *, enable: bool = True) -> None:
        """Release `rst_n` on `FallingEdge(dut.clk)` (SDF-safe) and optionally assert `ena`."""
        await FallingEdge(self.dut.clk)
        self.dut.rst_n.value = 1
        if self.variant.is_24track_macro:
            # Wait 2 clk edges for the 2-FF `rst_n_s0/s1` reset synchronizer to release cleanly.
            await ClockCycles(self.dut.clk, 2)
            await FallingEdge(self.dut.clk)
            self.dut.ena.value = 1 if enable else 0
            if enable:
                # Wait 2 clk edges for the 2-FF `ena_s0/s1` synchronizer so `u_clk_div` starts cleanly.
                await ClockCycles(self.dut.clk, 2)
                await FallingEdge(self.dut.clk)
        elif not enable:
            self.dut.ena.value = 0

    async def set_ena(self, value: int) -> None:
        """Drive `ena` cleanly on `FallingEdge(dut.clk)`."""
        await FallingEdge(self.dut.clk)
        self.dut.ena.value = value

    async def wait_core_ticks(self, count: int) -> None:
        """Advance `count` 32.000 kHz core clock rising edges."""
        for _ in range(count):
            await RisingEdge(self.core_clk)

    async def wait_frames(self, num_frames: int) -> None:
        """Advance `num_frames` 8 kHz audio frames (`4 * num_frames` core ticks)."""
        await self.wait_core_ticks(num_frames * SAMPLE_TICKS)

    async def select_ishikai_track_at_t0(self, target_track: int) -> None:
        """Step `base_track` to `target_track` (`0..23`) while holding `t_reset=1`, then align to `t=0`.

        Must be called immediately after `release_reset(enable=True)` (at `tick_phase == 0`).
        Returns at `tick_phase == 0` with `pcm == eval(t=0, target_track)` and `t == 1`, matching
        the exact post-Frame-0 alignment of `wait_core_ticks(SAMPLE_TICKS)`.
        """
        assert self.variant.is_24track_macro
        target = target_track % 24
        if target == 0:
            await self.wait_core_ticks(SAMPLE_TICKS)
            return

        ticks = 0
        await FallingEdge(self.dut.clk)
        self.dut.t_reset.value = 1
        # Arm SUPPRESS_RESET_EDGE=1 synchronizer (`sync_arm_cnt == 3`) while t_reset holds t=0
        await self.wait_core_ticks(3)
        ticks += 3

        use_down = target > 12
        steps = (24 - target) if use_down else target
        sig = self.dut.track_down if use_down else self.dut.track_up
        for _ in range(steps):
            await FallingEdge(self.dut.clk)
            sig.value = 1
            await self.wait_core_ticks(1)
            ticks += 1
            await FallingEdge(self.dut.clk)
            sig.value = 0
            await self.wait_core_ticks(1)
            ticks += 1

        # Wait >= 2 ticks for 2-FF track_up/down CDC, then pad to `ticks % 4 == 2` before releasing t_reset
        await self.wait_core_ticks(2)
        ticks += 2
        pad = (2 - (ticks % 4)) % 4
        if pad:
            await self.wait_core_ticks(pad)
            ticks += pad

        # Release t_reset at `tick_phase == 2`: 2 ticks later `t_rst_sync` drops to 0 at `tick_phase == 0`,
        # then 4 ticks (`SAMPLE_TICKS`) latch `pcm = eval(t=0, target)` and advance `t` to `1`.
        await FallingEdge(self.dut.clk)
        self.dut.t_reset.value = 0
        await self.wait_core_ticks(2 + SAMPLE_TICKS)

    select_track_at_t0 = select_ishikai_track_at_t0

    def read_ua_msbs(self) -> list[int]:
        """Read DAC MSB bits directly from `dut.ua[4..]` (TT only; ISHI-KAI exposes `u_r2r`)."""
        if self.variant.name == "tt":
            return [int(self.dut.ua.value[4]), int(self.dut.ua.value[5])]
        return [(c >> 7) & 1 for c in self.dac.codes()]


class TransportHarness:
    """Unified golden-checked transport harness for both `tt` and `ishikai` (RTL & GL/SDF-safe)."""

    def __init__(
        self,
        dut,
        variant: VariantConfig,
        *,
        dac0_sel: int = 0,
        dac1_sel: int = 1,
        adc_en: bool = False,
        needle_en: bool = False,
        enable: bool = True,
    ) -> None:
        self.dut = dut
        self.variant = variant
        self.dac0_sel = dac0_sel
        self.dac1_sel = dac1_sel
        self._init_adc_en = bool(adc_en)
        self._init_needle_en = bool(needle_en)
        self._enable = enable
        self.adapter = TopDutAdapter(dut, variant)
        self.adc = self.adapter.adc
        self.adc8 = self.adapter.adc8
        self.dac = self.adapter.dac
        self.tick = 0
        self.t = 0
        self.grain_base = 0
        self.grain_off = 0
        self.grain_sel = GRAIN_SEL_DEFAULT
        self.base_track = 0
        self._active_params = INIT_PARAMS
        self._in_flight_params = INIT_PARAMS
        self._sweep_params = INIT_PARAMS
        self._params_8b: tuple[int, int, int, int] = (0, 0, 0, 0)
        self._needle_8b: int = 0
        self._held_pcm = [0] * 24
        self._held_ishikai_pcm = 0
        self._step_ff0 = False
        self._step_ff1 = False
        self._step_prev = False
        self._mode_ff0 = False
        self._mode_ff1 = False
        self._trst_ff0 = False
        self._trst_ff1 = False
        self._grain_up_ff0 = False
        self._grain_up_ff1 = False
        self._grain_up_prev = False
        self._grain_down_ff0 = False
        self._grain_down_ff1 = False
        self._grain_down_prev = False
        self._track_up_ff0 = False
        self._track_up_ff1 = False
        self._track_up_prev = False
        self._track_down_ff0 = False
        self._track_down_ff1 = False
        self._track_down_prev = False
        self._adc_en_val = self._init_adc_en
        self._adc_en_ff0 = False
        self._adc_en_ff1 = False
        self._needle_en_val = self._init_needle_en
        self._needle_en_ff0 = False
        self._needle_en_ff1 = False
        self._sync_arm_cnt = 0
        self.seen_grains: set[int] = set()

    def reset_golden_state(self) -> None:
        self.tick = 0
        self.t = 0
        self.grain_base = 0
        self.grain_off = 0
        self.grain_sel = GRAIN_SEL_DEFAULT
        self.base_track = 0
        self._active_params = INIT_PARAMS
        self._in_flight_params = INIT_PARAMS
        self._sweep_params = INIT_PARAMS
        self._held_pcm = [0] * 24
        self._held_ishikai_pcm = 0
        self._step_ff0 = self._step_ff1 = self._step_prev = False
        self._mode_ff0 = self._mode_ff1 = False
        self._trst_ff0 = self._trst_ff1 = False
        self._grain_up_ff0 = self._grain_up_ff1 = self._grain_up_prev = False
        self._grain_down_ff0 = self._grain_down_ff1 = self._grain_down_prev = False
        self._track_up_ff0 = self._track_up_ff1 = self._track_up_prev = False
        self._track_down_ff0 = self._track_down_ff1 = self._track_down_prev = False
        self._adc_en_ff0 = self._adc_en_ff1 = False
        self._needle_en_ff0 = self._needle_en_ff1 = False
        self._sync_arm_cnt = 0
        self.seen_grains.clear()

    async def __aenter__(self) -> TransportHarness:
        await self.adapter.init_in_reset(
            dac0_sel=self.dac0_sel,
            dac1_sel=self.dac1_sel,
            adc_en=self._init_adc_en,
            needle_en=self._init_needle_en,
        )
        if self.variant.name == "tt":
            self.adc.set_codes(list(INIT_PARAMS))
        else:
            self.adc.set_codes([*self._params_8b, self._needle_8b])
        if self._enable:
            self.adc.start()
        await self.adapter.release_reset(enable=self._enable)
        return self

    async def __aexit__(self, exc_type, exc, tb) -> None:
        self.adc.stop()

    def set_knobs(self, params: tuple[int, int, int, int]) -> None:
        self._sweep_params = params
        if self.variant.name == "tt":
            self.adc.set_codes(list(params))
        else:
            self.set_knobs_8b(tuple((p & 0xF) << 4 for p in params))  # type: ignore[arg-type]

    def set_knobs_8b(self, params_8b: tuple[int, int, int, int], needle: int | None = None) -> None:
        assert self.variant.is_24track_macro
        self._params_8b = tuple(x & 0xFF for x in params_8b)  # type: ignore[assignment]
        if needle is not None:
            self._needle_8b = needle & 0xFF
        self.adc.set_codes([*self._params_8b, self._needle_8b])

    def set_needle(self, needle_8b: int) -> None:
        assert self.variant.is_24track_macro
        self._needle_8b = needle_8b & 0xFF
        self.adc.set_codes([*self._params_8b, self._needle_8b])

    def set_adc_en(self, enabled: bool) -> None:
        assert self.variant.is_24track_macro
        self._adc_en_val = bool(enabled)
        self.dut.adc_en.value = 1 if self._adc_en_val else 0

    def set_needle_en(self, enabled: bool) -> None:
        assert self.variant.is_24track_macro
        self._needle_en_val = bool(enabled)
        self.dut.needle_en.value = 1 if self._needle_en_val else 0

    async def run_ticks(
        self,
        count: int,
        *,
        step_mode: bool = False,
        short_step: bool = False,
        hold_step: bool = False,
        step_in: bool = False,
        short_rst: bool = False,
        hold_rst: bool = False,
        t_reset: bool = False,
        grain_up: bool = False,
        grain_down: bool = False,
        track_up: bool = False,
        track_down: bool = False,
    ) -> None:
        """Advance `count` 32.000 kHz core ticks checking DACs (+ TT `uo_out`) bit-exact."""
        step_val = step_in or short_step or hold_step
        trst_val = t_reset or short_rst or hold_rst
        sample_ns = 500

        for _ in range(count):
            if self.variant.name == "tt":
                self.dut.ui_in.value = pack_tt_ui(
                    self.dac0_sel, self.dac1_sel, step_mode=step_mode, step_in=step_val
                )
                self.dut.uio_in.value = 1 if trst_val else 0
            else:
                self.dut.step_in.value = 1 if step_val else 0
                self.dut.step_mode.value = 1 if step_mode else 0
                self.dut.t_reset.value = 1 if trst_val else 0
                self.dut.grain_up.value = 1 if grain_up else 0
                self.dut.grain_down.value = 1 if grain_down else 0
                self.dut.track_up.value = 1 if track_up else 0
                self.dut.track_down.value = 1 if track_down else 0

            await Timer(sample_ns, unit="ns")

            got_dacs = self.dac.codes()
            if self.variant.name == "tt":
                exp_dacs = [self._held_pcm[self.dac0_sel], self._held_pcm[self.dac1_sel]]
                assert got_dacs == exp_dacs, (
                    f"[tt] Transport DAC mismatch at tick={self.tick} t=0x{self.t:08x}: "
                    f"got {got_dacs}, expected {exp_dacs}"
                )
                got_uo = int(self.dut.uo_out.value)
                assert got_uo == exp_dacs[0], (
                    f"[tt] Transport uo_out mismatch at tick={self.tick} t=0x{self.t:08x}: "
                    f"got 0x{got_uo:02x}, expected 0x{exp_dacs[0]:02x}"
                )
            else:
                exp_dacs = [self._held_ishikai_pcm]
                assert got_dacs == exp_dacs, (
                    f"[{self.variant.name}] DAC mismatch (base_track={self.base_track}) "
                    f"at tick={self.tick} t=0x{self.t:08x}: got {got_dacs}, expected {exp_dacs}"
                )

            self.seen_grains.add((self.t >> 8) & 0xFFFFFF)

            await RisingEdge(self.adapter.core_clk)

            sync_armed = (not self.variant.is_24track_macro) or self._sync_arm_cnt == 3
            step_rising = self._step_ff1 and not self._step_prev and sync_armed
            step_mode_now = self._mode_ff1
            t_rst_now = self._trst_ff1

            if self.variant.name == "tt" and (self.tick % 16) == 0:
                if self.tick > 0:
                    self._active_params = self._in_flight_params
                self._in_flight_params = self._sweep_params

            sample_tick = (self.tick % 4) == 3

            if self.variant.is_24track_macro:
                track_up_rising = self._track_up_ff1 and not self._track_up_prev and sync_armed
                track_down_rising = (
                    self._track_down_ff1 and not self._track_down_prev and sync_armed
                )
                track_both_high = self._track_up_ff1 and self._track_down_ff1
                self.base_track = update_base_track(
                    self.base_track,
                    track_up_rising=track_up_rising,
                    track_down_rising=track_down_rising,
                    track_both_high=track_both_high,
                )
                if sample_tick:
                    active_track = resolve_track(
                        self.base_track, self._needle_8b, self._needle_en_ff1
                    )
                    self._held_ishikai_pcm = eval_ishikai_track(
                        self.t, active_track, self._adc_en_ff1, self._params_8b
                    )

                grain_up_rising = self._grain_up_ff1 and not self._grain_up_prev and sync_armed
                grain_down_rising = (
                    self._grain_down_ff1 and not self._grain_down_prev and sync_armed
                )
                grain_both_high = self._grain_up_ff1 and self._grain_down_ff1
                self.grain_base, self.grain_off, self.grain_sel = advance_grain(
                    self.grain_base,
                    self.grain_off,
                    self.grain_sel,
                    sample_tick=sample_tick,
                    step_rising=step_rising,
                    step_mode=step_mode_now,
                    t_rst=t_rst_now,
                    grain_up_rising=grain_up_rising,
                    grain_down_rising=grain_down_rising,
                    grain_both_high=grain_both_high,
                )
                self.t = (self.grain_base + self.grain_off) & 0xFFFFFFFF
            else:
                if sample_tick:
                    self._held_pcm = eval_tracks_24(self.t, *self._active_params)
                if t_rst_now:
                    self.t = 0
                elif step_mode_now:
                    grain = ((self.t >> 8) + (1 if step_rising else 0)) & 0xFFFFFF
                    osc = ((self.t & 0xFF) + (1 if sample_tick else 0)) & 0xFF
                    self.t = (grain << 8) | osc
                else:
                    self.t = (self.t + (1 if sample_tick else 0)) & 0xFFFFFFFF

            self._step_prev = self._step_ff1
            self._step_ff1 = self._step_ff0
            self._step_ff0 = step_val
            self._mode_ff1 = self._mode_ff0
            self._mode_ff0 = step_mode
            self._trst_ff1 = self._trst_ff0
            self._trst_ff0 = trst_val
            self._grain_up_prev = self._grain_up_ff1
            self._grain_up_ff1 = self._grain_up_ff0
            self._grain_up_ff0 = grain_up
            self._grain_down_prev = self._grain_down_ff1
            self._grain_down_ff1 = self._grain_down_ff0
            self._grain_down_ff0 = grain_down
            self._track_up_prev = self._track_up_ff1
            self._track_up_ff1 = self._track_up_ff0
            self._track_up_ff0 = track_up
            self._track_down_prev = self._track_down_ff1
            self._track_down_ff1 = self._track_down_ff0
            self._track_down_ff0 = track_down
            self._adc_en_ff1 = self._adc_en_ff0
            self._adc_en_ff0 = self._adc_en_val
            self._needle_en_ff1 = self._needle_en_ff0
            self._needle_en_ff0 = self._needle_en_val
            if self._sync_arm_cnt < 3:
                self._sync_arm_cnt += 1
            self.tick += 1

            await FallingEdge(self.dut.clk)


async def capture_wav_frame(adapter: TopDutAdapter) -> tuple[list[int], int | None]:
    """Capture held PCM sample(s) in one 4-tick 8 kHz frame (5 TT tracks or 1 active macro track)."""
    dut = adapter.dut
    variant = adapter.variant
    core_clk = adapter.core_clk

    if variant.name == "tt":
        # Cycle the 2 muxed DACs across phases 0..2 of the held 4-tick PCM frame to capture all 5 tracks.
        tracks = [0] * 5
        dut.ui_in.value = pack_tt_ui(0, 1)
        await Timer(500, unit="ns")
        c0 = adapter.dac.codes()
        tracks[0], tracks[1] = c0[0], c0[1]
        uo_byte = int(dut.uo_out.value)
        await RisingEdge(core_clk)

        dut.ui_in.value = pack_tt_ui(2, 3)
        await Timer(500, unit="ns")
        c1 = adapter.dac.codes()
        tracks[2], tracks[3] = c1[0], c1[1]
        await RisingEdge(core_clk)

        dut.ui_in.value = pack_tt_ui(4, 0)
        await Timer(500, unit="ns")
        tracks[4] = adapter.dac.codes()[0]
        await RisingEdge(core_clk)

        await RisingEdge(core_clk)
        return tracks, uo_byte

    # 24-track 5V macro: single audio DAC (`ua[5]`) outputs the active selected track.
    await Timer(500, unit="ns")
    sample = adapter.dac.codes()[0]
    for _ in range(SAMPLE_TICKS):
        await RisingEdge(core_clk)
    return [sample], None


async def capture_wav_tracks(
    adapter: TopDutAdapter,
    num_samples: int,
    params: tuple[int, int, int, int] = INIT_PARAMS,
    *,
    cv_events: dict[int, tuple[int, int, int, int]] | None = None,
    ishikai_track: int = 2,
    ishikai_params_8b: tuple[int, int, int, int] = (0, 0, 0, 0),
    ishikai_cv_events_8b: dict[int, tuple[int, int, int, int]] | None = None,
) -> tuple[list[bytearray], bytearray]:
    """Release reset from `init_in_reset()` state, skip Frame 0, and capture `num_samples` frames."""
    variant = adapter.variant
    dut = adapter.dut
    if variant.name == "tt":
        adapter.adc.set_codes(list(params))
        n_captured = variant.n_tracks
    else:
        adapter.adc.set_codes([*ishikai_params_8b, 0])
        n_captured = 1
    adapter.adc.start()

    captured = [bytearray() for _ in range(n_captured)]
    uo_frames = bytearray()
    try:
        await adapter.release_reset(enable=True)
        if variant.is_24track_macro:
            await adapter.select_ishikai_track_at_t0(ishikai_track)
        else:
            # Skip Frame 0 (4 core ticks: tick 3 latches State.pcm = f(t=0)).
            await adapter.wait_core_ticks(SAMPLE_TICKS)

        for sample_idx in range(num_samples):
            if variant.name == "tt" and cv_events and sample_idx in cv_events:
                await FallingEdge(dut.clk)
                adapter.adc.set_codes(list(cv_events[sample_idx]))
            elif (
                variant.is_24track_macro
                and ishikai_cv_events_8b
                and sample_idx in ishikai_cv_events_8b
            ):
                await FallingEdge(dut.clk)
                adapter.adc.set_codes([*ishikai_cv_events_8b[sample_idx], 0])
            frame, uo_byte = await capture_wav_frame(adapter)
            for idx, sample in enumerate(frame):
                captured[idx].append(sample)
            if uo_byte is not None:
                uo_frames.append(uo_byte)
    finally:
        adapter.adc.stop()
    return captured, uo_frames


async def capture_wav_frame_ams(
    adapter: TopDutAdapter,
    dac_ams,
    *,
    settle_ns: int = 10_000,
) -> tuple[list[int], list[float], int | None]:
    """Capture digital DAC codes and live `DacAmsBridge` voltages across one 4-tick 8 kHz frame."""
    dut = adapter.dut
    variant = adapter.variant
    core_clk = adapter.core_clk

    if variant.name == "tt":
        tracks = [0] * 5
        volts = [0.0] * 5
        dut.ui_in.value = pack_tt_ui(0, 1)
        await Timer(settle_ns, unit="ns")
        c0 = adapter.dac.codes()
        v0 = dac_ams.voltages()
        tracks[0], tracks[1] = c0[0], c0[1]
        volts[0], volts[1] = v0[0], v0[1]
        uo_byte = int(dut.uo_out.value)
        await RisingEdge(core_clk)

        dut.ui_in.value = pack_tt_ui(2, 3)
        await Timer(settle_ns, unit="ns")
        c1 = adapter.dac.codes()
        v1 = dac_ams.voltages()
        tracks[2], tracks[3] = c1[0], c1[1]
        volts[2], volts[3] = v1[0], v1[1]
        await RisingEdge(core_clk)

        dut.ui_in.value = pack_tt_ui(4, 0)
        await Timer(settle_ns, unit="ns")
        tracks[4] = adapter.dac.codes()[0]
        volts[4] = dac_ams.voltages()[0]
        await RisingEdge(core_clk)

        await RisingEdge(core_clk)
        return tracks, volts, uo_byte

    await Timer(settle_ns, unit="ns")
    code = adapter.dac.codes()[0]
    volt = dac_ams.voltages()[0]
    for _ in range(SAMPLE_TICKS):
        await RisingEdge(core_clk)
    return [code], [volt], None


async def capture_wav_tracks_ams(
    adapter: TopDutAdapter,
    adc_ams,
    dac_ams,
    num_samples: int,
    *,
    adc_trips: list[float],
    cv_events: dict[int, tuple[int, int, int, int]] | None = None,
    settle_ns: int = 10_000,
    ishikai_track: int = 2,
) -> tuple[list[bytearray], list[list[float]], bytearray]:
    """Capture digital codes and live `MixedSignalAmsBridge` analog voltages across `num_samples`.

    Caller must initialize `adc_ams.set_codes(...)` and start `MixedSignalAmsBridge` before
    calling this helper, and stop the bridge in a `finally` block.
    """
    variant = adapter.variant
    dut = adapter.dut
    n_captured = variant.n_tracks if variant.name == "tt" else 1
    captured = [bytearray() for _ in range(n_captured)]
    voltages: list[list[float]] = [[] for _ in range(n_captured)]
    uo_frames = bytearray()

    await adapter.release_reset(enable=True)
    if variant.is_24track_macro:
        await adapter.select_ishikai_track_at_t0(ishikai_track)
    else:
        await adapter.wait_core_ticks(SAMPLE_TICKS)

    for sample_idx in range(num_samples):
        if cv_events and sample_idx in cv_events:
            await FallingEdge(dut.clk)
            if variant.name == "tt":
                adc_ams.set_codes(list(cv_events[sample_idx]), trips=adc_trips)
            else:
                adc_ams.set_codes([*cv_events[sample_idx], 0], trips=adc_trips)
        frame, volts, uo_byte = await capture_wav_frame_ams(adapter, dac_ams, settle_ns=settle_ns)
        for idx, (sample, v_val) in enumerate(zip(frame, volts, strict=True)):
            captured[idx].append(sample)
            voltages[idx].append(v_val)
        if uo_byte is not None:
            uo_frames.append(uo_byte)
    return captured, voltages, uo_frames
