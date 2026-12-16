// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// IEEE SSCS Chipathon 2026 5.0 V 20-pad mixed-signal bytebeat synthesizer (`MegaBytebeatChipathon`):
//   - Consumes registered 5x 8-bit ADC parameters (`params_8b_r: u40` from `AdcRamp8b` on `gclk_adc`):
//       * `params_8b[31:0]`  (`ua[3:0]`): 4x 8-bit CV parameters (`a, b, c, d`), active when `adc_en_r`
//       * `params_8b[39:32]` (`ua[4]`):   5th 8-bit 1V/Oct Track Needle CV, active when `needle_en_r`
//   - Track addressing (`0..23`, 24-track anthology):
//       * `track_cmd_r` (`TrackCmd`: HOLD / UP / DOWN / RESET) updates `base_track: u5` (mod 24)
//       * When `needle_en_r == true`, centered 1V/Oct semitone quantization
//         `((needle_8b * 60) + 128) >> 8` (`83.33 mV/semitone`, `C0..B1 = 0..23`, wrapping mod 24)
//         adds a transpose offset: `active_track = (base_track + needle_track) mod 24`.
//   - Variable-grain transport (`megabytebeat::advance_grain`), `/4` 8.000 kHz sample strobe,
//     single registered 8-bit audio sample (`pcm: u8`) driving 1x 8-bit poly R-2R DAC (`ua[5]`).
//
// Single flat 1-stage proc (61 FFs) with zero internal FIFO wrappers.

#![feature(explicit_state_access)]

import bytebeat;
import dac;
import megabytebeat;

pub const N_DAC: u32 = u32:1;
pub const N_TRACKS: u32 = bytebeat::N_TRACKS_24;

// Exhaustive 2-bit track-stepper command (decoded from synchronized `track_up` / `track_down`):
//   - `HOLD`  (0): hold current `base_track`
//   - `UP`    (1): increment modulo 24 (`23 -> 0`)
//   - `DOWN`  (2): decrement modulo 24 (`0 -> 23`)
//   - `RESET` (3): both inputs high (or simultaneous rising edges) -> snap immediately to `0`
pub enum TrackCmd : u2 {
    HOLD = 0,
    UP = 1,
    DOWN = 2,
    RESET = 3,
}

pub fn update_base_track(sel: u5, cmd: TrackCmd) -> u5 {
    match cmd {
        TrackCmd::HOLD => sel,
        TrackCmd::UP => if sel >= u5:23 { u5:0 } else { sel + u5:1 },
        TrackCmd::DOWN => if sel == u5:0 { u5:23 } else { sel - u5:1 },
        TrackCmd::RESET => u5:0,
    }
}

// Centered 1V/Oct semitone quantization across 0..5 V (60 semitones, 83.33 mV/semitone):
// maps 8-bit ADC code `0..255` -> `0..60` so each semitone sits dead-center in a +-41.7 mV window.
pub fn needle_semitone(adc_8b: u8) -> u6 {
    (((adc_8b as u14) * u14:60 + u14:128) >> u14:8) as u6
}

// Branchless `x % 24` for `x: u6` (`0..63`, zero hardware divider).
pub fn mod24_u6(x: u6) -> u5 {
    if x >= u6:48 {
        (x - u6:48) as u5
    } else if x >= u6:24 {
        (x - u6:24) as u5
    } else {
        x as u5
    }
}

// Resolve active track (`0..23`):
//   - `needle_en == false`: digital `base_track` only (`ua[4]` ADC clamped to 0 V)
//   - `needle_en == true`:  1V/Oct quantized needle added as transpose offset modulo 24
pub fn resolve_track(base: u5, needle_en: bool, needle_8b: u8) -> u5 {
    if needle_en {
        let needle_mod = mod24_u6(needle_semitone(needle_8b));
        mod24_u6((base as u6) + (needle_mod as u6))
    } else {
        base
    }
}

// Resolve per-track parameters: fixed canonical defaults (`adc_en == false`) or live 8-bit CV (`true`).
pub fn track_params_for(adc_en: bool, params_cv: u32) -> bytebeat::TrackParams24 {
    if adc_en {
        bytebeat::broadcast_8b(params_cv)
    } else {
        bytebeat::default_track_params()
    }
}

// Pure reference helper evaluating the single selected track `0..23` for `(t, adc_en, params_cv, track)`.
pub fn sample_for(t: u32, adc_en: bool, params_cv: u32, track: u5) -> u8 {
    let tp = track_params_for(adc_en, params_cv);
    let all = bytebeat::all_samples_with_tracks(t, tp);
    all[track]
}

// Compact single-DAC synthesizer state (61 FFs: 2 sample_cnt + 32 t + 11 grain_off + 3 grain_sel
// + 5 base_track + 8 pcm).
pub struct SynthState {
    sample_cnt: u2,
    t: u32,
    grain_off: u11,
    grain_sel: u3,
    base_track: u5,
    pcm: u8,
}

impl SynthState {
    pub fn new() -> Self {
        SynthState {
            sample_cnt: u2:0,
            t: u32:0,
            grain_off: u11:0,
            grain_sel: megabytebeat::GRAIN_SEL_DEFAULT,
            base_track: u5:0,
            pcm: u8:0,
        }
    }

    pub fn step(
        self,
        adc_en: bool,
        needle_en: bool,
        params_8b: u40,
        step_rising: bool,
        step_mode: bool,
        t_rst: bool,
        track_cmd: TrackCmd,
        grain_cmd: megabytebeat::GrainCmd,
    ) -> (Self, u8) {
        let sample_tick = self.sample_cnt == u2:3;
        let next_base_track = update_base_track(self.base_track, track_cmd);
        let params_cv = params_8b[0+:u32];
        let needle_8b = params_8b[32+:u8];
        let active_track = resolve_track(next_base_track, needle_en, needle_8b);
        let t_eff = self.t + (self.grain_off as u32);
        let sample = sample_for(t_eff, adc_en, params_cv, active_track);
        let next_pcm = if sample_tick { sample } else { self.pcm };
        let (next_t, next_grain_off, next_grain_sel) = megabytebeat::advance_grain(
            self.t, self.grain_off, self.grain_sel, sample_tick, step_rising, step_mode, t_rst,
            grain_cmd);
        (
            SynthState {
                sample_cnt: self.sample_cnt + u2:1,
                t: next_t,
                grain_off: next_grain_off,
                grain_sel: next_grain_sel,
                base_track: next_base_track,
                pcm: next_pcm,
            },
            self.pcm,
        )
    }
}

// Chipathon 2026 5.0 V top-level proc (32.000 kHz `gclk`):
// consumes registered 5x 8-bit ADC parameters (`params_8b_r: u40`), updates `base_track` and
// variable-grain transport, resolves the active 24-track voice (with optional 1V/Oct Track Needle
// transpose), latches `pcm: u8` at 8.000 kHz, and drives 1x 8-bit R-2R DAC (`ua[5]`).
pub proc MegaBytebeatChipathon {
    en_r: chan<bool> in,
    step_r: chan<bool> in,
    step_mode_r: chan<bool> in,
    t_rst_r: chan<bool> in,
    adc_en_r: chan<bool> in,
    needle_en_r: chan<bool> in,
    params_8b_r: chan<u40> in,
    track_cmd_r: chan<u2> in,
    grain_cmd_r: chan<u2> in,
    pcm_s: chan<u8> out,
    dac_s: chan<u1[N_DAC]> out,
    state: SynthState,
}

impl MegaBytebeatChipathon {
    pub fn new(
        en_r: chan<bool> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        adc_en_r: chan<bool> in,
        needle_en_r: chan<bool> in,
        params_8b_r: chan<u40> in,
        track_cmd_r: chan<u2> in,
        grain_cmd_r: chan<u2> in,
        pcm_s: chan<u8> out,
        dac_s: chan<u1[N_DAC]> out,
    ) -> Self {
        Self {
            en_r,
            step_r,
            step_mode_r,
            t_rst_r,
            adc_en_r,
            needle_en_r,
            params_8b_r,
            track_cmd_r,
            grain_cmd_r,
            pcm_s,
            dac_s,
            state: SynthState::new(),
        }
    }

    fn next(self) {
        let state = read(self.state);

        let (tok_e, en) = recv(join(), self.en_r);
        let (tok_st, step_rising) = recv(join(), self.step_r);
        let (tok_sm, step_mode) = recv(join(), self.step_mode_r);
        let (tok_tr, t_rst) = recv(join(), self.t_rst_r);
        let (tok_ae, adc_en) = recv(join(), self.adc_en_r);
        let (tok_ne, needle_en) = recv(join(), self.needle_en_r);
        let (tok_p, params_8b) = recv(join(), self.params_8b_r);
        let (tok_tc, track_cmd_raw) = recv(join(), self.track_cmd_r);
        let (tok_gc, grain_cmd_raw) = recv(join(), self.grain_cmd_r);
        let tok = join(tok_e, tok_st, tok_sm, tok_tr, tok_ae, tok_ne, tok_p, tok_tc, tok_gc);

        let (next_state, pcm) = state.step(
            adc_en, needle_en, params_8b, step_rising, step_mode, t_rst,
            track_cmd_raw as TrackCmd, grain_cmd_raw as megabytebeat::GrainCmd);

        let dacs = dac::r2r_dac_bank<N_DAC>(en, u8[N_DAC]:[pcm]);

        send(tok, self.pcm_s, pcm);
        send(tok, self.dac_s, dacs);
        write(self.state, next_state);
    }
}

#[test]
fn update_base_track_wrap_and_reset_test() {
    assert_eq(update_base_track(u5:0, TrackCmd::HOLD), u5:0);
    assert_eq(update_base_track(u5:0, TrackCmd::UP), u5:1);
    assert_eq(update_base_track(u5:22, TrackCmd::UP), u5:23);
    assert_eq(update_base_track(u5:23, TrackCmd::UP), u5:0);
    assert_eq(update_base_track(u5:0, TrackCmd::DOWN), u5:23);
    assert_eq(update_base_track(u5:1, TrackCmd::DOWN), u5:0);
    assert_eq(update_base_track(u5:17, TrackCmd::RESET), u5:0);
}

#[test]
fn needle_1voct_semitone_and_mod24_test() {
    // Check all 24 notes C0..B1 (0..1.917 V on a 5.0 V 8-bit ADC: ideal code = round(n * 255 / 60)).
    // Verify each ideal semitone code lands dead-center on track `n`, and +-1 LSB stays on `n`.
    for (n, _): (u32, ()) in u32:0..u32:24 {
        let ideal_code = ((n * u32:255 + u32:30) / u32:60) as u8;
        assert_eq(needle_semitone(ideal_code), n as u6);
        assert_eq(resolve_track(u5:0, true, ideal_code), n as u5);
        if ideal_code > u8:0 {
            assert_eq(resolve_track(u5:0, true, ideal_code - u8:1), n as u5);
        } else {
            ()
        };
        assert_eq(resolve_track(u5:0, true, ideal_code + u8:1), n as u5);
    }(());

    // Wrap mod 24 above 2.0 V: C2 (code 102 -> semitone 24) -> 0, C3 (code 153 -> 36) -> 12,
    // C4 (code 204 -> 48) -> 0, C5 (code 255 -> 60) -> 12.
    assert_eq(resolve_track(u5:0, true, u8:102), u5:0);
    assert_eq(resolve_track(u5:0, true, u8:153), u5:12);
    assert_eq(resolve_track(u5:0, true, u8:204), u5:0);
    assert_eq(resolve_track(u5:0, true, u8:255), u5:12);

    // Transpose offset: base_track + needle mod 24 when needle_en=true; ignores needle when false.
    assert_eq(resolve_track(u5:5, false, u8:51), u5:5);
    assert_eq(resolve_track(u5:5, true, u8:51), u5:17);  // 5 + 12 = 17
    assert_eq(resolve_track(u5:20, true, u8:51), u5:8);  // (20 + 12) % 24 = 8
}

#[test]
fn chipathon_sample_for_defaults_and_8b_test() {
    let t0 = u32:0x12345;
    // adc_en == false: canonical DEFAULT_PARAMS_24 across all 24 tracks regardless of params_cv.
    for (i, _): (u32, ()) in u32:0..N_TRACKS {
        let got_a = sample_for(t0, false, u32:0x00_00_00_00, i as u5);
        let got_b = sample_for(t0, false, u32:0xff_aa_55_12, i as u5);
        let exp = megabytebeat::samples<N_TRACKS>(t0, bytebeat::DEFAULT_PARAMS_24[i])[i];
        assert_eq(got_a, exp);
        assert_eq(got_b, exp);
    }(());

    // adc_en == true: full 8-bit on mask/mod/pattern tracks, u4 hi on clamped shift tracks, u5 hi on multipliers.
    let p8 = u32:0x81_a0_37_2a;  // p0=0x2a (u5=5,u4=2), p1=0x37 (u5=6,u4=3), p2=0xa0 (u5=20,u4=10), p3=0x81 (u5=16,u4=8)
    let t = u32:0x123456;
    assert_eq(sample_for(t, true, p8, u5:0), bytebeat::The42Melody::eval(t, u8:0x2a, u4:10));
    assert_eq(sample_for(t, true, p8, u5:1), bytebeat::FractalTrees::eval(t, u8:0x2a, u9:162));
    assert_eq(sample_for(t, true, p8, u5:3), bytebeat::ATuneToShare::eval(t, u4:2, u4:3, u8:0xa0));
    assert_eq(sample_for(t, true, p8, u5:4), bytebeat::SierpinskiHarmony::eval(t, u5:5, u4:3, u5:20, u4:8));
    assert_eq(sample_for(t, true, p8, u5:5), bytebeat::ViznutOrig::eval(t, u4:2, u4:3, u4:10, u8:0x81));
    assert_eq(sample_for(t, true, p8, u5:8), bytebeat::RrrolaCa98::eval(t, p8));
    assert_eq(sample_for(t, true, p8, u5:22), bytebeat::DmmRamp::eval(t, u4:2));
    assert_eq(sample_for(t, true, p8, u5:23), bytebeat::DmmStaircase::sample(t, bytebeat::Params::unpack_8b_hi(p8)));
}

#[test]
proc MegaBytebeatChipathonTrackAndNeedleProcTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_en_s: chan<bool> out,
    needle_en_s: chan<bool> out,
    params_8b_s: chan<u40> out,
    track_cmd_s: chan<u2> out,
    grain_cmd_s: chan<u2> out,
    pcm_r: chan<u8> in,
    dac_r: chan<u1[N_DAC]> in,
}

impl MegaBytebeatChipathonTrackAndNeedleProcTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_en_s, adc_en_r) = chan<bool>("adc_en");
        let (needle_en_s, needle_en_r) = chan<bool>("needle_en");
        let (params_8b_s, params_8b_r) = chan<u40>("params_8b");
        let (track_cmd_s, track_cmd_r) = chan<u2>("track_cmd");
        let (grain_cmd_s, grain_cmd_r) = chan<u2>("grain_cmd");
        let (pcm_s, pcm_r) = chan<u8>("pcm");
        let (dac_s, dac_r) = chan<u1[N_DAC]>("dac");
        MegaBytebeatChipathon::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_en_r, needle_en_r, params_8b_r, track_cmd_r,
            grain_cmd_r, pcm_s, dac_s).spawn();
        Self {
            terminator, en_s, step_s, step_mode_s, t_rst_s, adc_en_s, needle_en_s, params_8b_s,
            track_cmd_s, grain_cmd_s, pcm_r, dac_r,
        }
    }

    fn next(self) {
        // Advance 20 ticks (5 samples t=0..4) on Track 0 with canonical defaults (`adc_en=false`).
        let p_cv = u32:0x81_a0_37_2a;
        let tok = for (tick, tok): (u32, token) in u32:0..u32:20 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_en_s, false);
            let tok = send(tok, self.needle_en_s, false);
            let tok = send(tok, self.params_8b_s, (u8:51 ++ p_cv));
            // Pulse track_up on tick 8 -> base_track becomes 1 (sampled at tick 11 -> observed tick 12+).
            let tcmd = if tick == u32:8 { TrackCmd::UP as u2 } else { TrackCmd::HOLD as u2 };
            let tok = send(tok, self.track_cmd_s, tcmd);
            let tok = send(tok, self.grain_cmd_s, megabytebeat::GrainCmd::HOLD as u2);
            let (tok, pcm) = recv(tok, self.pcm_r);
            let (tok, dacs) = recv(tok, self.dac_r);
            if tick == u32:12 {
                // Sample t=2 latched on tick 11 with base_track=1 (FractalTrees canonical).
                assert_eq(pcm, sample_for(u32:2, false, p_cv, u5:1));
                assert_eq(dacs[0], (pcm >= u8:128) as u1);
            } else {
                ()
            };
            tok
        }(join());

        // Enable both 8-bit CV (`adc_en=true`) and 1V/Oct Track Needle (`needle_en=true`, needle=51 -> +12):
        // active_track = (1 + 12) % 24 = 13 (Neurofunk) sampled at tick 23 (t=5), observed at tick 24.
        let tok = for (i, tok): (u32, token) in u32:0..u32:5 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_en_s, true);
            let tok = send(tok, self.needle_en_s, true);
            let tok = send(tok, self.params_8b_s, (u8:51 ++ p_cv));
            let tok = send(tok, self.track_cmd_s, TrackCmd::HOLD as u2);
            let tok = send(tok, self.grain_cmd_s, megabytebeat::GrainCmd::HOLD as u2);
            let (tok, pcm) = recv(tok, self.pcm_r);
            let (tok, dacs) = recv(tok, self.dac_r);
            if i == u32:4 {
                assert_eq(pcm, sample_for(u32:5, true, p_cv, u5:13));
                assert_eq(dacs[0], (pcm >= u8:128) as u1);
            } else {
                ()
            };
            tok
        }(tok);

        // Standby clamping (`en=false`): DAC output clamped to 0 regardless of registered pcm.
        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_en_s, false);
        let tok = send(tok, self.needle_en_s, false);
        let tok = send(tok, self.params_8b_s, u40:0);
        let tok = send(tok, self.track_cmd_s, TrackCmd::RESET as u2);
        let tok = send(tok, self.grain_cmd_s, megabytebeat::GrainCmd::HOLD as u2);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, dacs_off) = recv(tok, self.dac_r);
        assert_eq(dacs_off[0], u1:0);

        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatChipathonGrainControlProcTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_en_s: chan<bool> out,
    needle_en_s: chan<bool> out,
    params_8b_s: chan<u40> out,
    track_cmd_s: chan<u2> out,
    grain_cmd_s: chan<u2> out,
    pcm_r: chan<u8> in,
    dac_r: chan<u1[N_DAC]> in,
}

impl MegaBytebeatChipathonGrainControlProcTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_en_s, adc_en_r) = chan<bool>("adc_en");
        let (needle_en_s, needle_en_r) = chan<bool>("needle_en");
        let (params_8b_s, params_8b_r) = chan<u40>("params_8b");
        let (track_cmd_s, track_cmd_r) = chan<u2>("track_cmd");
        let (grain_cmd_s, grain_cmd_r) = chan<u2>("grain_cmd");
        let (pcm_s, pcm_r) = chan<u8>("pcm");
        let (dac_s, dac_r) = chan<u1[N_DAC]>("dac");
        MegaBytebeatChipathon::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_en_r, needle_en_r, params_8b_r, track_cmd_r,
            grain_cmd_r, pcm_s, dac_s).spawn();
        Self {
            terminator, en_s, step_s, step_mode_s, t_rst_s, adc_en_s, needle_en_s, params_8b_s,
            track_cmd_s, grain_cmd_s, pcm_r, dac_r,
        }
    }

    fn next(self) {
        // Select Track 22 (DmmRamp = t[0+:u8] when a=0 via adc_en=true, params_cv=0) via TrackCmd::DOWN x2:
        //   tick 0: DOWN (0->23), tick 1: DOWN (23->22) -> Track 22 (`t & 0xff`) for clean phase check!
        // Simultaneously shrink grain_sel 3 -> 0 (64 samples) via 3x GrainCmd::DOWN on ticks 0..2,
        // enter step_mode=true, step once on tick 4 (grain_base += 64), and verify t_eff == 64 on tick 8!
        let tok = for (tick, tok): (u32, token) in u32:0..u32:10 {
            let tcmd = if tick < u32:2 { TrackCmd::DOWN as u2 } else { TrackCmd::HOLD as u2 };
            let gcmd =
                if tick < u32:3 {
                    megabytebeat::GrainCmd::DOWN as u2
                } else {
                    megabytebeat::GrainCmd::HOLD as u2
                };
            let step_pulse = tick == u32:4;
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, step_pulse);
            let tok = send(tok, self.step_mode_s, true);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_en_s, true);
            let tok = send(tok, self.needle_en_s, false);
            let tok = send(tok, self.params_8b_s, u40:0);
            let tok = send(tok, self.track_cmd_s, tcmd);
            let tok = send(tok, self.grain_cmd_s, gcmd);
            let (tok, pcm) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            if tick == u32:8 {
                // Sample at tick 7 evaluates t_eff = 64 on Track 22 (`t & 0xff` = 64), observed at tick 8!
                assert_eq(pcm, u8:64);
            } else {
                ()
            };
            tok
        }(join());
        send(tok, self.terminator, true);
    }
}
