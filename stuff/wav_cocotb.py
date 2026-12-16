# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Shared lowering-integrity digital WAV cocotb testbase (`model <-> sv` RTL and `model <-> gl` post-PnR).

Instantiated per target in `ttgf/test_ttgf_cocotb.py` and `ishikai/test_ishikai_cocotb.py`.
Writes `gen/output/<variant>/<track>_{sim,glsim}_dac.wav` and asserts bit-exact `filecmp`
parity against Python reference golden WAVs (`bytebeat/formulas.py`).
"""

from __future__ import annotations

import filecmp
import os

import cocotb

from bytebeat.formulas import (
    DEFAULT_PARAM_SWEEP_DWELL,
    PARAM_SWEEP_STEPS,
    TRACK_NAMES_24,
    eval_ishikai_track,
    eval_tracks_24,
    param_sweep_cv_events,
    param_sweep_schedule,
    render_param_sweep_golden,
)
from stuff.harness import TopDutAdapter, capture_wav_tracks, current_variant
from stuff.runner import (
    INIT_PARAMS,
    OUTPUT_DIR,
    VARIANTS,
    is_gates_mode,
    run_cocotb_test,
    sim_suffix,
)
from stuff.wav import SAMPLE_RATE, write_wav


@cocotb.test()
async def cocotb_render_and_verify_wav(dut):
    """Capture 8 kHz digital WAVs for `TOP_VARIANT` and assert bit-exact golden parity."""
    variant = current_variant()
    num_samples = int(os.environ["WAV_NUM_SAMPLES"])
    suffix = sim_suffix()

    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=0, dac1_sel=1, adc_en=False, needle_en=False)
    ishikai_track = int(os.environ.get("WAV_TRACK", "2"))
    captured, uo_frames = await capture_wav_tracks(
        adapter, num_samples, INIT_PARAMS, ishikai_track=ishikai_track
    )

    out_dir = OUTPUT_DIR / variant.name
    if variant.is_24track_macro:
        golden_buf = bytearray(
            eval_ishikai_track(t, ishikai_track, False) for t in range(num_samples)
        )
        stem = f"{ishikai_track:02d}_{TRACK_NAMES_24[ishikai_track]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        dac_wav = out_dir / f"{stem}_{suffix}_dac.wav"
        write_wav(golden_wav, bytes(golden_buf))
        write_wav(dac_wav, bytes(captured[0]))
        assert filecmp.cmp(dac_wav, golden_wav, shallow=False), (
            f"[{variant.name}] {dac_wav.name} differs from {golden_wav.name} ({num_samples} samples)"
        )
        dut._log.info(
            f"[{variant.name}] Verified track {stem} digital WAV x {num_samples} samples "
            f"({num_samples / SAMPLE_RATE:.3f}s @ {SAMPLE_RATE} Hz, {suffix}) -> {out_dir}"
        )
        return

    golden = [bytearray() for _ in range(variant.n_tracks)]
    for t in range(num_samples):
        vals = eval_tracks_24(t, *INIT_PARAMS)
        for idx in range(variant.n_tracks):
            golden[idx].append(vals[idx])

    for idx in range(variant.n_tracks):
        stem = f"{idx:02d}_{TRACK_NAMES_24[idx]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        dac_wav = out_dir / f"{stem}_{suffix}_dac.wav"
        write_wav(golden_wav, bytes(golden[idx]))
        write_wav(dac_wav, bytes(captured[idx]))
        assert filecmp.cmp(dac_wav, golden_wav, shallow=False), (
            f"[{variant.name}] {dac_wav.name} differs from {golden_wav.name} ({num_samples} samples)"
        )

    assert list(uo_frames) == list(captured[0]), (
        f"[tt] uo_out raw 8-bit PCM diverged from DAC0 across {num_samples} samples"
    )
    stem0 = f"00_{TRACK_NAMES_24[0]}"
    uo_wav = out_dir / f"{stem0}_{suffix}.wav"
    write_wav(uo_wav, bytes(uo_frames))
    assert filecmp.cmp(uo_wav, out_dir / f"{stem0}_golden.wav", shallow=False), (
        f"[tt] {uo_wav.name} differs from {stem0}_golden.wav"
    )

    dut._log.info(
        f"[{variant.name}] Verified {variant.n_tracks} digital track WAVs x {num_samples} samples "
        f"({num_samples / SAMPLE_RATE:.3f}s @ {SAMPLE_RATE} Hz, {suffix}) -> {out_dir}"
    )


@cocotb.test()
async def cocotb_render_and_verify_param_sweep_wav(dut):
    """Capture 8 kHz CV-step parameter-transition digital WAVs and assert bit-exact golden parity."""
    variant = current_variant()
    suffix = sim_suffix()

    if variant.is_24track_macro:
        # 8-bit ADC sweep is 256 gclk_adc ticks (~6.4 audio frames); dwell 16 frames per step
        # and verify settled frames on Track 2 (untitleddroid) against eval_ishikai_track.
        from cocotb.triggers import FallingEdge, RisingEdge, Timer

        track = 2
        steps_8b: tuple[tuple[int, int, int, int], ...] = (
            (0x50, 0x10, 0x20, 0x00),
            (0x50, 0xA0, 0x40, 0xF0),
            (0x00, 0x00, 0x00, 0x00),
            (0xFF, 0xFF, 0xFF, 0xFF),
        )
        adapter = TopDutAdapter(dut, variant)
        await adapter.init_in_reset(adc_en=True, needle_en=False)
        adapter.adc.set_codes([*steps_8b[0], 0])
        adapter.adc.start()
        captured_buf = bytearray()
        golden_buf = bytearray()
        static_buf = bytearray()
        try:
            await adapter.release_reset(enable=True)
            await adapter.select_ishikai_track_at_t0(track)
            t_cur = 1  # select_ishikai_track_at_t0 returns at Frame 1 (pcm holds t=0, t=1)
            tick = 0
            for step_idx, cv8 in enumerate(steps_8b):
                if step_idx > 0:
                    await FallingEdge(dut.clk)
                    adapter.adc.set_codes([*cv8, 0])
                # Wait past 8-bit ADC sweep settle (40 ticks cold / 64 ticks step with >=16 LSB delta)
                settle_frames = 10 if step_idx == 0 else 16
                for _ in range(settle_frames * 4):
                    await RisingEdge(adapter.core_clk)
                    tick += 1
                    if (tick % 4) == 0:
                        t_cur = (t_cur + 1) & 0xFFFFFFFF
                # Capture 8 settled audio frames at this CV step
                for _ in range(8):
                    await Timer(500, unit="ns")
                    sample = adapter.dac.codes()[0]
                    t_sample = (t_cur - 1) & 0xFFFFFFFF
                    exp = eval_ishikai_track(t_sample, track, True, cv8)
                    assert sample == exp, (
                        f"[{variant.name}] param-sweep step={step_idx} t={t_sample}: "
                        f"got {sample}, exp {exp}"
                    )
                    captured_buf.append(sample)
                    golden_buf.append(exp)
                    static_buf.append(eval_ishikai_track(t_sample, track, False))
                    for _ in range(4):
                        await RisingEdge(adapter.core_clk)
                        tick += 1
                    t_cur = (t_cur + 1) & 0xFFFFFFFF
        finally:
            adapter.adc.stop()

        out_dir = OUTPUT_DIR / variant.name / "param_sweep"
        stem = f"{track:02d}_{TRACK_NAMES_24[track]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        dac_wav = out_dir / f"{stem}_{suffix}_dac.wav"
        write_wav(golden_wav, bytes(golden_buf))
        write_wav(dac_wav, bytes(captured_buf))
        assert filecmp.cmp(dac_wav, golden_wav, shallow=False)
        assert bytes(captured_buf) != bytes(static_buf)
        dut._log.info(
            f"[{variant.name}] Verified param-sweep digital WAV ({stem}, {len(steps_8b)}x 8-bit CV steps, "
            f"{len(captured_buf)} settled samples, {suffix}) -> {out_dir}"
        )
        return

    dwell = int(os.environ.get("PARAM_SWEEP_DWELL", str(DEFAULT_PARAM_SWEEP_DWELL)))
    schedule = param_sweep_schedule(frames_per_step=dwell)
    cv_events = param_sweep_cv_events(frames_per_step=dwell)
    num_samples = len(schedule)

    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=0, dac1_sel=1)
    captured, uo_frames = await capture_wav_tracks(
        adapter,
        num_samples,
        PARAM_SWEEP_STEPS[0],
        cv_events=cv_events,
    )

    golden = render_param_sweep_golden(schedule, variant.n_tracks, eval_tracks_24)
    static_golden = render_param_sweep_golden(
        [INIT_PARAMS] * num_samples, variant.n_tracks, eval_tracks_24
    )

    out_dir = OUTPUT_DIR / variant.name / "param_sweep"
    for idx in range(variant.n_tracks):
        stem = f"{idx:02d}_{TRACK_NAMES_24[idx]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        dac_wav = out_dir / f"{stem}_{suffix}_dac.wav"
        write_wav(golden_wav, golden[idx])
        write_wav(dac_wav, bytes(captured[idx]))
        assert filecmp.cmp(dac_wav, golden_wav, shallow=False), (
            f"[{variant.name}] param-sweep {dac_wav.name} differs from {golden_wav.name} "
            f"({num_samples} samples)"
        )
        if idx < 23:
            assert bytes(captured[idx]) != static_golden[idx], (
                f"[{variant.name}] param-sweep track {stem} did not diverge from static INIT_PARAMS"
            )

    assert list(uo_frames) == list(captured[0]), (
        f"[tt] param-sweep uo_out diverged from DAC0 across {num_samples} samples"
    )
    stem0 = f"00_{TRACK_NAMES_24[0]}"
    uo_wav = out_dir / f"{stem0}_{suffix}.wav"
    write_wav(uo_wav, bytes(uo_frames))
    assert filecmp.cmp(uo_wav, out_dir / f"{stem0}_golden.wav", shallow=False), (
        f"[tt] param-sweep {uo_wav.name} differs from {stem0}_golden.wav"
    )

    dut._log.info(
        f"[{variant.name}] Verified {variant.n_tracks} param-sweep digital WAVs x {num_samples} "
        f"samples ({len(PARAM_SWEEP_STEPS)} CV steps, {suffix}) -> {out_dir}"
    )


def run_wav(variant: str) -> None:
    """Render and golden-verify digital 8 kHz WAVs for every track of `variant`."""
    cfg = VARIANTS[variant]
    sim = os.environ.get("SIM", "verilator").strip() or "verilator"
    gates = is_gates_mode()
    default_samples = cfg.default_wav_samples(sim=sim, gates=gates)
    num_samples = int(os.environ.get("NUM_SAMPLES", str(default_samples)))
    run_cocotb_test(
        variant,
        test_module="stuff.wav_cocotb",
        test_filter="cocotb_render_and_verify_wav",
        min_tests=1,
        extra_env={"WAV_NUM_SAMPLES": str(num_samples)},
    )


def run_wav_param_sweep(variant: str) -> None:
    """Render and golden-verify CV-step parameter-transition 8 kHz digital WAVs for `variant`."""
    dwell = int(os.environ.get("PARAM_SWEEP_DWELL", str(DEFAULT_PARAM_SWEEP_DWELL)))
    run_cocotb_test(
        variant,
        test_module="stuff.wav_cocotb",
        test_filter="cocotb_render_and_verify_param_sweep_wav",
        min_tests=1,
        extra_env={"PARAM_SWEEP_DWELL": str(dwell)},
    )
