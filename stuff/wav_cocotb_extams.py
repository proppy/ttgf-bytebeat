# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Shared lowering-integrity analog AMS WAV testbase (`model <-> ams`, `libngspice0`, `AMS_NGSPICE=1`).

Instantiated per target in `ttgf/test_ttgf_cocotb_extams.py` and `ishikai/test_ishikai_cocotb_extams.py`.
Measures a monotonic 256-code BSIM3v3 DC LUT on Magic-extracted `r2r_ladder_8bit.pex.spice` +
post-PnR SPEF, renders 8-bit & 16-bit AMS WAVs into `gen/output/<variant>/`, and asserts bit-exact
8-bit parity with `bytebeat/formulas.py`.
"""

from __future__ import annotations

import filecmp
import math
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
from stuff.analog_model import AdcAmsBridge, DacAmsBridge, MixedSignalAmsBridge
from stuff.harness import (
    TopDutAdapter,
    capture_wav_tracks,
    capture_wav_tracks_ams,
    current_variant,
)
from stuff.runner import (
    CORE_PERIOD_PS,
    INIT_PARAMS,
    OUTPUT_DIR,
    SAMPLE_TICKS,
    VARIANTS,
    is_gates_mode,
    resolve_variant_spef,
    run_cocotb_test,
    sim_suffix,
)
from stuff.wav import (
    SAMPLE_RATE,
    quantize_voltages_8bit,
    write_wav,
    write_wav_16bit,
)


@cocotb.test()
async def cocotb_wav_ams(dut):
    """Verify 256-code monotonic DC LUT + render/verify 8-bit & 16-bit AMS WAVs at variant VDD."""
    variant = current_variant()
    num_samples = int(os.environ["WAV_NUM_SAMPLES"])
    suffix = sim_suffix()
    spef_path = resolve_variant_spef(variant)

    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=0, dac1_sel=1, adc_en=False, needle_en=False)
    ams = DacAmsBridge.create(
        dut,
        expected_channels=variant.n_dacs,
        vdd=variant.vdd,
        spef_path=spef_path,
        auto_spef=False,
        out_nets=variant.dac_out_nets,
    )
    assert ams is not None, f"[{variant.name}] AMS_NGSPICE=1 required: DacAmsBridge returned None"

    dac_luts = ams.measure_dc_luts()
    for ch, lut in enumerate(dac_luts):
        assert all(lut[k + 1] > lut[k] for k in range(255)), (
            f"[{variant.name}] libngspice0 256-code DC LUT is non-monotonic on ch{ch}"
        )

    ishikai_track = int(os.environ.get("WAV_TRACK", "2"))
    captured, _ = await capture_wav_tracks(
        adapter, num_samples, INIT_PARAMS, ishikai_track=ishikai_track
    )

    out_dir = OUTPUT_DIR / variant.name
    lsb = ams.vdd / 256.0
    max_ams_err_lsb = 0.0
    sum_sq_err_lsb = 0.0
    total_ams_pts = 0

    if variant.is_24track_macro:
        golden_buf = bytearray(
            eval_ishikai_track(t, ishikai_track, False) for t in range(num_samples)
        )
        stem = f"{ishikai_track:02d}_{TRACK_NAMES_24[ishikai_track]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        write_wav(golden_wav, bytes(golden_buf))
        v_track: list[float] = []
        for code in captured[0]:
            v_val = dac_luts[0][code]
            v_track.append(v_val)
            err = abs(v_val - code * lsb) / lsb
            max_ams_err_lsb = max(max_ams_err_lsb, err)
            sum_sq_err_lsb += err * err
            total_ams_pts += 1
        ams_wav = out_dir / f"{stem}_{suffix}_ams.wav"
        write_wav(ams_wav, quantize_voltages_8bit(v_track, lsb))
        write_wav_16bit(out_dir / f"{stem}_{suffix}_ams_16bit.wav", v_track, vdd=ams.vdd)
        assert filecmp.cmp(ams_wav, golden_wav, shallow=False), (
            f"[{variant.name}] {ams_wav.name} differs from {golden_wav.name}"
        )
        rms_err_lsb = math.sqrt(sum_sq_err_lsb / total_ams_pts)
        dut._log.info(
            f"[{variant.name}] Verified track {stem} AMS WAV x {num_samples} samples "
            f"({num_samples / SAMPLE_RATE:.3f}s @ {SAMPLE_RATE} Hz, {ams.vdd:.1f}V, {suffix}): "
            f"max|V_ams - V_ideal|={max_ams_err_lsb:.4f} LSB, rms={rms_err_lsb:.4f} LSB -> {out_dir}"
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
        write_wav(golden_wav, bytes(golden[idx]))

        dac_ch = idx % variant.n_dacs
        v_track = []
        for code in captured[idx]:
            v_val = dac_luts[dac_ch][code]
            v_track.append(v_val)
            err = abs(v_val - code * lsb) / lsb
            max_ams_err_lsb = max(max_ams_err_lsb, err)
            sum_sq_err_lsb += err * err
            total_ams_pts += 1

        ams_wav = out_dir / f"{stem}_{suffix}_ams.wav"
        write_wav(ams_wav, quantize_voltages_8bit(v_track, lsb))
        write_wav_16bit(out_dir / f"{stem}_{suffix}_ams_16bit.wav", v_track, vdd=ams.vdd)
        assert filecmp.cmp(ams_wav, golden_wav, shallow=False), (
            f"[{variant.name}] {ams_wav.name} differs from {golden_wav.name}"
        )

    rms_err_lsb = math.sqrt(sum_sq_err_lsb / total_ams_pts)
    dut._log.info(
        f"[{variant.name}] Verified {variant.n_tracks} AMS track WAVs x {num_samples} samples "
        f"({num_samples / SAMPLE_RATE:.3f}s @ {SAMPLE_RATE} Hz, {ams.vdd:.1f}V, {suffix}): "
        f"max|V_ams - V_ideal|={max_ams_err_lsb:.4f} LSB, rms={rms_err_lsb:.4f} LSB -> {out_dir}"
    )


@cocotb.test()
async def cocotb_wav_param_sweep_ams(dut):
    """Live `MixedSignalAmsBridge` (ADC + DAC) CV-step parameter-transition AMS WAV sweep."""
    variant = current_variant()
    suffix = sim_suffix()
    spef_path = resolve_variant_spef(variant)

    if variant.is_24track_macro:
        from cocotb.triggers import FallingEdge, RisingEdge, Timer

        track = 2
        steps_8b: tuple[tuple[int, int, int, int], ...] = (
            (0x54, 0x14, 0x24, 0x04),
            (0x54, 0xA4, 0x44, 0xF4),
        )
        adapter = TopDutAdapter(dut, variant)
        await adapter.init_in_reset(adc_en=True, needle_en=False)
        adc_ams = AdcAmsBridge.create(
            dut,
            drive_handle=dut.ua_in,
            expected_channels=5,
            vdd=variant.vdd,
            spef_path=spef_path,
            auto_spef=False,
            in_nets=variant.adc_in_nets,
            max_sync_interval_ns=600.0,
            tran_step="1u",
            bits=8,
        )
        dac_ams = DacAmsBridge.create(
            dut,
            expected_channels=1,
            vdd=variant.vdd,
            spef_path=spef_path,
            auto_spef=False,
            out_nets=variant.dac_out_nets,
        )
        assert adc_ams is not None and dac_ams is not None
        adc_trips = adc_ams.measure_trip_points()
        dac_luts = dac_ams.measure_dc_luts()
        assert all(adc_trips[k + 1] > adc_trips[k] for k in range(len(adc_trips) - 1))
        assert all(dac_luts[0][k + 1] > dac_luts[0][k] for k in range(255))

        mixed_ams = MixedSignalAmsBridge(dut, adc_ams, dac_ams, max_sync_interval_ns=600.0)
        adc_ams.set_codes([*steps_8b[0], 0], trips=adc_trips)
        captured_buf = bytearray()
        golden_buf = bytearray()
        v_track: list[float] = []
        # 16 (track sel) + 36 (step0: 5 settle + 4 check) + 72 (step1: 14 settle + 4 check) = 124 gclk = 3.875 ms
        await mixed_ams.start(duration_ns=4_200_000.0, analog_vcd=None)
        try:
            await adapter.release_reset(enable=True)
            await adapter.select_ishikai_track_at_t0(track)
            t_cur = 1
            tick = 0
            for step_idx, cv8 in enumerate(steps_8b):
                if step_idx > 0:
                    await FallingEdge(dut.clk)
                    adc_ams.set_codes([*cv8, 0], trips=adc_trips)
                settle_frames = 5 if step_idx == 0 else 14
                for _ in range(settle_frames * 4):
                    await RisingEdge(adapter.core_clk)
                    tick += 1
                    if (tick % 4) == 0:
                        t_cur = (t_cur + 1) & 0xFFFFFFFF
                for _ in range(4):
                    await Timer(10, unit="us")
                    code = adapter.dac.codes()[0]
                    v_val = dac_ams.voltages()[0]
                    t_sample = (t_cur - 1) & 0xFFFFFFFF
                    exp = eval_ishikai_track(t_sample, track, True, cv8)
                    assert code == exp, (
                        f"[{variant.name}] AMS sweep step={step_idx} t={t_sample}: {code} != {exp}"
                    )
                    captured_buf.append(code)
                    golden_buf.append(exp)
                    v_track.append(v_val)
                    for _ in range(4):
                        await RisingEdge(adapter.core_clk)
                        tick += 1
                    t_cur = (t_cur + 1) & 0xFFFFFFFF
        finally:
            await mixed_ams.stop()

        out_dir = OUTPUT_DIR / variant.name / "param_sweep"
        lsb = dac_ams.vdd / 256.0
        for s_idx, (code, v_val) in enumerate(zip(captured_buf, v_track, strict=True)):
            tran_err = abs(v_val - dac_luts[0][code]) / lsb
            assert tran_err < 0.05, (
                f"[{variant.name}] AMS sweep s={s_idx}: tran_err={tran_err:.4f} >= 0.05"
            )
        stem = f"{track:02d}_{TRACK_NAMES_24[track]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        ams_wav = out_dir / f"{stem}_{suffix}_ams.wav"
        write_wav(golden_wav, bytes(golden_buf))
        write_wav(ams_wav, quantize_voltages_8bit(v_track, lsb))
        write_wav_16bit(out_dir / f"{stem}_{suffix}_ams_16bit.wav", v_track, vdd=dac_ams.vdd)
        assert filecmp.cmp(ams_wav, golden_wav, shallow=False)
        return

    dwell = int(os.environ.get("PARAM_SWEEP_DWELL", str(DEFAULT_PARAM_SWEEP_DWELL)))
    schedule = param_sweep_schedule(frames_per_step=dwell)
    cv_events = param_sweep_cv_events(frames_per_step=dwell)
    num_samples = len(schedule)

    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=0, dac1_sel=1)
    adc_ams = AdcAmsBridge.create(
        dut,
        drive_handle=dut.ua_in,
        expected_channels=4,
        vdd=variant.vdd,
        spef_path=spef_path,
        auto_spef=False,
        in_nets=variant.adc_in_nets,
    )
    dac_ams = DacAmsBridge.create(
        dut,
        expected_channels=variant.n_dacs,
        vdd=variant.vdd,
        spef_path=spef_path,
        auto_spef=False,
        out_nets=variant.dac_out_nets,
    )
    assert adc_ams is not None and dac_ams is not None, (
        f"[{variant.name}] AMS_NGSPICE=1 required: AdcAmsBridge/DacAmsBridge returned None"
    )

    adc_trips = adc_ams.measure_trip_points()
    assert all(adc_trips[k + 1] > adc_trips[k] for k in range(len(adc_trips) - 1)), (
        f"[{variant.name}] libngspice0 15-step ADC trip curve is non-monotonic: {adc_trips}"
    )
    dac_luts = dac_ams.measure_dc_luts()
    for ch, lut in enumerate(dac_luts):
        assert all(lut[k + 1] > lut[k] for k in range(255)), (
            f"[{variant.name}] libngspice0 256-code DC LUT is non-monotonic on ch{ch}"
        )

    mixed_ams = MixedSignalAmsBridge(dut, adc_ams, dac_ams)
    adc_ams.set_codes(list(PARAM_SWEEP_STEPS[0]), trips=adc_trips)
    duration_ns = (num_samples + 4) * SAMPLE_TICKS * CORE_PERIOD_PS / 1000.0
    await mixed_ams.start(duration_ns=duration_ns, analog_vcd=None)
    try:
        captured, voltages, uo_frames = await capture_wav_tracks_ams(
            adapter,
            adc_ams,
            dac_ams,
            num_samples,
            adc_trips=adc_trips,
            cv_events=cv_events,
        )
    finally:
        await mixed_ams.stop()

    golden = render_param_sweep_golden(schedule, variant.n_tracks, eval_tracks_24)
    static_golden = render_param_sweep_golden(
        [INIT_PARAMS] * num_samples, variant.n_tracks, eval_tracks_24
    )

    out_dir = OUTPUT_DIR / variant.name / "param_sweep"
    lsb = dac_ams.vdd / 256.0
    max_tran_vs_lut_lsb = 0.0
    max_ams_err_lsb = 0.0
    sum_sq_err_lsb = 0.0
    total_ams_pts = 0

    for idx in range(variant.n_tracks):
        stem = f"{idx:02d}_{TRACK_NAMES_24[idx]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        write_wav(golden_wav, golden[idx])

        dac_ch = idx % variant.n_dacs
        v_track = voltages[idx]
        for s_idx, (code, v_val) in enumerate(zip(captured[idx], v_track, strict=True)):
            v_lut = dac_luts[dac_ch][code]
            tran_err = abs(v_val - v_lut) / lsb
            max_tran_vs_lut_lsb = max(max_tran_vs_lut_lsb, tran_err)
            assert tran_err < 0.05, (
                f"[{variant.name}] param-sweep {stem} s={s_idx} code={code}: "
                f"live V_tran={v_val:.5f}V vs DC LUT={v_lut:.5f}V ({tran_err:.4f} LSB >= 0.05)"
            )
            err = abs(v_val - code * lsb) / lsb
            max_ams_err_lsb = max(max_ams_err_lsb, err)
            sum_sq_err_lsb += err * err
            total_ams_pts += 1

        ams_wav = out_dir / f"{stem}_{suffix}_ams.wav"
        write_wav(ams_wav, quantize_voltages_8bit(v_track, lsb))
        write_wav_16bit(out_dir / f"{stem}_{suffix}_ams_16bit.wav", v_track, vdd=dac_ams.vdd)
        assert filecmp.cmp(ams_wav, golden_wav, shallow=False), (
            f"[{variant.name}] param-sweep {ams_wav.name} differs from {golden_wav.name}"
        )
        if idx < 23:
            assert bytes(captured[idx]) != static_golden[idx], (
                f"[{variant.name}] param-sweep track {stem} did not diverge from static INIT_PARAMS"
            )

    assert list(uo_frames) == list(captured[0]), (
        f"[tt] param-sweep AMS uo_out diverged from DAC0 across {num_samples} samples"
    )

    rms_err_lsb = math.sqrt(sum_sq_err_lsb / total_ams_pts)
    dut._log.info(
        f"[{variant.name}] Verified {variant.n_tracks} live MixedSignalAmsBridge param-sweep WAVs "
        f"x {num_samples} samples ({len(PARAM_SWEEP_STEPS)} CV steps @ {dac_ams.vdd:.1f}V, {suffix}): "
        f"max|V_tran - V_lut|={max_tran_vs_lut_lsb:.4f} LSB, "
        f"max|V_tran - V_ideal|={max_ams_err_lsb:.4f} LSB, rms={rms_err_lsb:.4f} LSB -> {out_dir}"
    )


def run_wav_ams(variant: str) -> None:
    """Render and golden-verify 8-bit & 16-bit AMS WAVs at variant VDD (+ optional SPEF)."""
    cfg = VARIANTS[variant]
    sim = os.environ.get("SIM", "verilator").strip() or "verilator"
    gates = is_gates_mode()
    default_samples = cfg.default_wav_samples(sim=sim, gates=gates)
    num_samples = int(os.environ.get("NUM_SAMPLES", str(default_samples)))
    run_cocotb_test(
        variant,
        test_module="stuff.wav_cocotb_extams",
        test_filter="cocotb_wav_ams",
        min_tests=1,
        extra_env={"AMS_NGSPICE": "1", "WAV_NUM_SAMPLES": str(num_samples)},
    )


def run_wav_param_sweep_ams(variant: str) -> None:
    """Render and golden-verify live `MixedSignalAmsBridge` CV-step parameter-transition AMS WAVs."""
    dwell = int(os.environ.get("PARAM_SWEEP_DWELL", str(DEFAULT_PARAM_SWEEP_DWELL)))
    run_cocotb_test(
        variant,
        test_module="stuff.wav_cocotb_extams",
        test_filter="cocotb_wav_param_sweep_ams",
        min_tests=1,
        extra_env={"AMS_NGSPICE": "1", "PARAM_SWEEP_DWELL": str(dwell)},
    )
