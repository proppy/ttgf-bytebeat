// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Target-Agnostic Pure-Digital Multi-Track Bytebeat Synthesizer Core.
//
// Provides clean, composable, FFI-free XLS building blocks with zero target-specific modes or
// analog macro dependencies:
//   - `MegaBytebeatState<N_TRACKS, GRAIN_CTRL, N_OUT, TRACK_CTRL>`: 8.000 kHz (`/4`) sample strobe
//     (`sample_cnt: u2`, firing on ticks 3, 7, 11, ...) + transport phase (`t: u32`, optional
//     variable-grain `grain_off`/`grain_sel`) + optional single-voice track stepper (`base_track`)
//     and 1V/Oct Track Needle transpose + registered `pcm: u8[N_OUT]` frame (`N_OUT = N_TRACKS`
//     for multi-DAC targets, `N_OUT = 1` for single-DAC 24-track targets and standalone Wasm).
//   - `MegaBytebeat<N_TRACKS, GRAIN_CTRL, N_OUT, TRACK_CTRL>`: pure-digital, zero-FFI synthesizer
//     proc suitable for direct `wasm32` Block IR AOT compilation or child-proc composition inside
//     mixed-signal target wrappers.
//
// Target specializations compose `MegaBytebeat` / `MegaBytebeatState` with their own analog
// ADCs, R-2R DACs, and pin muxes:
//   - `ttgf/tt_megabytebeat.x` (`MegaBytebeatTT`): 5 tracks, 4-bit ADCs, 2 muxed DACs, Modes 5..7.
//   - 5.0 V 24-track macro targets: spawn `MegaBytebeat<24, true, 1, true>` + 1x R-2R DAC.

#![feature(channel_attributes)]
#![feature(explicit_state_access)]

import std;

import bytebeat;

pub const N_TRACKS: u32 = u32:5;
pub const N_TRACKS_24: u32 = bytebeat::N_TRACKS_24;

pub type TrackSel = uN[std::clog2<u32:32>(N_TRACKS)];

// Exhaustive 2-bit track-stepper command (decoded from synchronized `track_up` / `track_down`):
//   - `HOLD`  (0): hold current `base_track`
//   - `UP`    (1): increment modulo `N_TRACKS` (`N_TRACKS - 1 -> 0`)
//   - `DOWN`  (2): decrement modulo `N_TRACKS` (`0 -> N_TRACKS - 1`)
//   - `RESET` (3): both inputs high (or simultaneous rising edges) -> snap immediately to `0`
pub enum TrackCmd : u2 {
    HOLD = 0,
    UP = 1,
    DOWN = 2,
    RESET = 3,
}

// 8-step musical grain-size lookup table for `step_mode` (`grain_sel: u3`, reset default = 3 ->
// 256). All 8 entries are monotonic multiples of 32 (max 1792 < 2048 -> fits in `u11`):
//   0:   64 (  8 ms, 125.0 Hz B2)
//   1:   96 ( 12 ms,  83.3 Hz E2)
//   2:  192 ( 24 ms,  41.7 Hz E1)
//   3:  256 ( 32 ms,  31.25 Hz B0, reset default)
//   4:  384 ( 48 ms, 1.5x)
//   5:  768 ( 96 ms, 3x)
//   6: 1280 (160 ms, 5x)
//   7: 1792 (224 ms, 7x)
pub const GRAIN_SEL_DEFAULT: u3 = u3:3;
pub const GRAIN_LENS: u11[8] = u11[8]:[
    u11:64, u11:96, u11:192, u11:256, u11:384, u11:768, u11:1280, u11:1792,
];

// Exhaustive 2-bit grain-size control command (decoded from synchronized `grain_up` /
// `grain_down`):
//   - `HOLD`  (0): hold current `grain_sel`
//   - `UP`    (1): saturating increment (`grain_sel + 1`, clamped at 7)
//   - `DOWN`  (2): saturating decrement (`grain_sel - 1`, clamped at 0)
//   - `RESET` (3): both inputs high (or simultaneous rising edges) -> snap immediately to `3` (256)
pub enum GrainCmd : u2 {
    HOLD = 0,
    UP = 1,
    DOWN = 2,
    RESET = 3,
}

// Target-agnostic bytebeat synthesizer state:
//   - Free-running `/4` 8 kHz audio strobe (`sample_cnt: u2`) and 32-bit transport phase (`t: u32`).
//   - Optional variable-grain state (`grain_off`, `grain_sel`), dead-state eliminated when
//     `!GRAIN_CTRL`.
//   - Optional track-stepper state (`base_track`), dead-state eliminated when `!TRACK_CTRL`.
//   - Registered `pcm: u8[N_OUT]` output frame (`N_OUT = N_TRACKS` for multi-track parallel
//     outputs; `N_OUT = 1` for single-voice 24-track targets and standalone Wasm -> 61 FFs).
pub struct MegaBytebeatState<N_TRACKS: u32, GRAIN_CTRL: bool = {false}, N_OUT: u32 = {N_TRACKS},
                             TRACK_CTRL: bool = {false},
                             TRACK_W: u32 = {std::clog2<u32:32>(N_TRACKS)}> {
    sample_cnt: u2,
    t: u32,
    grain_off: u11,
    grain_sel: u3,
    base_track: uN[TRACK_W],
    pcm: u8[N_OUT],
}

impl MegaBytebeatState {
    pub fn new() -> Self {
        MegaBytebeatState<N_TRACKS, GRAIN_CTRL, N_OUT, TRACK_CTRL, TRACK_W> {
            sample_cnt: u2:0,
            t: u32:0,
            grain_off: u11:0,
            grain_sel: GRAIN_SEL_DEFAULT,
            base_track: uN[TRACK_W]:0,
            pcm: u8[N_OUT]:[0, ...],
        }
    }

    pub fn grain_len(self) -> u11 { GRAIN_LENS[self.grain_sel] }

    pub fn next_grain_sel(self, cmd: GrainCmd) -> u3 {
        let sel = self.grain_sel;
        match cmd {
            GrainCmd::HOLD => sel,
            GrainCmd::UP => if sel < u3:7 { sel + u3:1 } else { u3:7 },
            GrainCmd::DOWN => if sel > u3:0 { sel - u3:1 } else { u3:0 },
            GrainCmd::RESET => GRAIN_SEL_DEFAULT,
        }
    }

    pub fn next_base_track(self, cmd: TrackCmd) -> uN[TRACK_W] {
        let sel = self.base_track;
        let last = (N_TRACKS - u32:1) as uN[TRACK_W];
        match cmd {
            TrackCmd::HOLD => sel,
            TrackCmd::UP => if sel >= last { uN[TRACK_W]:0 } else { sel + uN[TRACK_W]:1 },
            TrackCmd::DOWN => if sel == uN[TRACK_W]:0 { last } else { sel - uN[TRACK_W]:1 },
            TrackCmd::RESET => uN[TRACK_W]:0,
        }
    }

    // Centered 1V/Oct semitone quantization across 0..5 V (60 semitones, 83.33 mV/semitone):
    // maps 8-bit ADC code `0..255` -> `0..60` so each semitone sits dead-center in a +-41.7 mV window.
    pub fn needle_semitone(adc_8b: u8) -> u6 {
        (((adc_8b as u14) * u14:60 + u14:128) >> u14:8) as u6
    }

    // Branchless `x % 24` for `x: u6` (`0..63`, zero hardware divider).
    fn mod24_u6(x: u6) -> u5 {
        if x >= u6:48 {
            (x - u6:48) as u5
        } else if x >= u6:24 {
            (x - u6:24) as u5
        } else {
            x as u5
        }
    }

    // Resolve active track (`0..23`) from `self.base_track`:
    //   - `needle_en == false`: digital `base_track` only
    //   - `needle_en == true`:  1V/Oct quantized needle added as transpose offset modulo 24
    pub fn resolve_track(self, needle_en: bool, needle_8b: u8) -> u5 {
        let base = self.base_track as u5;
        if needle_en {
            let needle_mod = Self::mod24_u6(Self::needle_semitone(needle_8b));
            Self::mod24_u6((base as u6) + (needle_mod as u6))
        } else {
            base
        }
    }

    // Advance phase counter `t = t_grain: u24 ++ t_osc: u8` (`GRAIN_CTRL == false`):
    //   - `t_rst`: active-HIGH soft reset (`t = 0`) without touching ADCs or DACs.
    //   - `step_mode == false` (free-run): natural `t + 1` on `sample_tick`.
    //   - `step_mode == true` (external step / freeze): low byte `t[0+:u8]` wraps freely (256-sample
    //     grain drone) while upper 24-bit grain index `t[8+:u24]` advances `+1` on `step_rising`.
    pub fn advance_t
        (self, sample_tick: bool, step_rising: bool, step_mode: bool, t_rst: bool) -> u32 {
        if t_rst {
            u32:0
        } else if step_mode {
            let grain = self.t[8+:u24] + (step_rising as u24);
            let osc = self.t[0+:u8] + (sample_tick as u8);
            grain ++ osc
        } else {
            self.t + (sample_tick as u32)
        }
    }

    // Advance variable-grain phase `(grain_base, grain_off, grain_sel)` (`GRAIN_CTRL == true`):
    //   - `grain_cmd` updates `grain_sel: u3` (reset default = 3 -> 256 samples, saturating 0..7,
    //     `GrainCmd::RESET` snaps immediately to 3).
    //   - `t_rst`: resets `(grain_base, grain_off)` to `(0, 0)` while preserving `grain_sel`.
    //   - `step_mode == false` (free-run): `grain_base` tracks `t_eff + sample_tick` with
    //     `grain_off = 0` so entering or leaving `step_mode` is seamless.
    //   - `step_mode == true`: `grain_off` loops `[0 .. grain_len - 1]` around `grain_base`
    //     (`t_eff = grain_base + grain_off`); `step_rising` advances `grain_base += grain_len`
    //     and resets `grain_off = 0`.
    pub fn advance_grain
        (self, sample_tick: bool, step_rising: bool, step_mode: bool, t_rst: bool,
         grain_cmd: GrainCmd) -> (u32, u11, u3) {
        let next_sel = self.next_grain_sel(grain_cmd);
        let len = GRAIN_LENS[next_sel];
        let t_eff = self.t + (self.grain_off as u32);
        if t_rst {
            (u32:0, u11:0, next_sel)
        } else if step_mode {
            if step_rising {
                (self.t + (len as u32), u11:0, next_sel)
            } else if sample_tick {
                let next_off =
                    if (self.grain_off + u11:1) >= len { u11:0 } else { self.grain_off + u11:1 };
                (self.t, next_off, next_sel)
            } else {
                let next_off = if self.grain_off >= len { u11:0 } else { self.grain_off };
                (self.t, next_off, next_sel)
            }
        } else {
            (t_eff + (sample_tick as u32), u11:0, next_sel)
        }
    }

    pub fn step
        (self, tp: bytebeat::TrackParams24, needle_en: bool, needle_8b: u8, step_rising: bool,
         step_mode: bool, t_rst: bool, track_cmd: TrackCmd, grain_cmd: GrainCmd)
        -> (Self, u8[N_OUT]) {
        let sample_tick = self.sample_cnt == u2:3;
        let next_base_track = const if TRACK_CTRL {
            self.next_base_track(track_cmd)
        } else {
            uN[TRACK_W]:0
        };
        let t_eff = const if GRAIN_CTRL { self.t + (self.grain_off as u32) } else { self.t };
        let synth_pcm: u8[N_OUT] = const if TRACK_CTRL {
            let st_track = MegaBytebeatState<N_TRACKS, GRAIN_CTRL, N_OUT, TRACK_CTRL, TRACK_W> {
                base_track: next_base_track, ..self
            };
            let active_track = st_track.resolve_track(needle_en, needle_8b);
            let all = bytebeat::samples_with_tracks<N_TRACKS>(t_eff, tp);
            u8[N_OUT]:[all[active_track], ...]
        } else {
            bytebeat::samples_with_tracks<N_OUT>(t_eff, tp)
        };
        let next_pcm = if sample_tick { synth_pcm } else { self.pcm };
        let (next_t, next_grain_off, next_grain_sel) = const if GRAIN_CTRL {
            self.advance_grain(sample_tick, step_rising, step_mode, t_rst, grain_cmd)
        } else {
            (self.advance_t(sample_tick, step_rising, step_mode, t_rst), u11:0, GRAIN_SEL_DEFAULT)
        };
        (
            MegaBytebeatState<N_TRACKS, GRAIN_CTRL, N_OUT, TRACK_CTRL, TRACK_W> {
                sample_cnt: self.sample_cnt + u2:1,
                t: next_t,
                grain_off: next_grain_off,
                grain_sel: next_grain_sel,
                base_track: next_base_track,
                pcm: next_pcm,
            }, self.pcm,
        )
    }
}

// Pure reference helpers for unit & proc tests.
pub fn samples<N_TRACKS: u32>(t: u32, packed_params: u16) -> u8[N_TRACKS] {
    bytebeat::samples<N_TRACKS>(t, packed_params)
}

pub fn sample_for(t: u32, adc_en: bool, params_cv: u32, track: u5) -> u8 {
    let tp = if adc_en { bytebeat::broadcast_8b(params_cv) } else { bytebeat::default_track_params() };
    let all = bytebeat::all_samples_with_tracks(t, tp);
    all[track]
}

// Target-agnostic pure-digital synthesizer proc (zero ADC/DAC FFI):
// consumes 5x 8-bit CV parameters (`params_8b_r: u40`: `params[31:0]` CV A..D, `params[39:32]`
// 1V/Oct Track Needle), track/grain/transport commands, and emits registered 8-bit PCM (`pcm_s`).
// Compiles directly to standalone `wasm32` Block IR or composes as a child proc inside mixed-signal
// tapeout wrappers.
pub proc MegaBytebeat<N_TRACKS: u32 = {N_TRACKS_24}, GRAIN_CTRL: bool = {true},
                      N_OUT: u32 = {u32:1}, TRACK_CTRL: bool = {true}> {
    step_r: chan<bool> in,
    step_mode_r: chan<bool> in,
    t_rst_r: chan<bool> in,
    adc_en_r: chan<bool> in,
    needle_en_r: chan<bool> in,
    params_8b_r: chan<u40> in,
    track_cmd_r: chan<u2> in,
    grain_cmd_r: chan<u2> in,
    pcm_s: chan<u8[N_OUT]> out,
    state: MegaBytebeatState<N_TRACKS, GRAIN_CTRL, N_OUT, TRACK_CTRL>,
}

impl MegaBytebeat {
    pub fn new
        (step_r: chan<bool> in, step_mode_r: chan<bool> in, t_rst_r: chan<bool> in,
         adc_en_r: chan<bool> in, needle_en_r: chan<bool> in, params_8b_r: chan<u40> in,
         track_cmd_r: chan<u2> in, grain_cmd_r: chan<u2> in, pcm_s: chan<u8[N_OUT]> out) -> Self {
        Self {
            step_r,
            step_mode_r,
            t_rst_r,
            adc_en_r,
            needle_en_r,
            params_8b_r,
            track_cmd_r,
            grain_cmd_r,
            pcm_s,
            state: MegaBytebeatState<N_TRACKS, GRAIN_CTRL, N_OUT, TRACK_CTRL>::new(),
        }
    }

    fn next(self) {
        let state = read(self.state);

        let (tok_st, step_rising) = recv(join(), self.step_r);
        let (tok_sm, step_mode) = recv(join(), self.step_mode_r);
        let (tok_tr, t_rst) = recv(join(), self.t_rst_r);
        let (tok_ae, adc_en) = recv(join(), self.adc_en_r);
        let (tok_ne, needle_en) = recv(join(), self.needle_en_r);
        let (tok_p, params_8b) = recv(join(), self.params_8b_r);
        let (tok_tc, track_cmd_raw) = recv(join(), self.track_cmd_r);
        let (tok_gc, grain_cmd_raw) = recv(join(), self.grain_cmd_r);
        let tok = join(tok_st, tok_sm, tok_tr, tok_ae, tok_ne, tok_p, tok_tc, tok_gc);

        let tp = if adc_en {
            bytebeat::broadcast_8b(params_8b[0+:u32])
        } else {
            bytebeat::default_track_params()
        };
        let (next_state, pcm_out) = state.step(
            tp, needle_en, params_8b[32+:u8], step_rising, step_mode, t_rst,
            track_cmd_raw as TrackCmd, grain_cmd_raw as GrainCmd);

        send(tok, self.pcm_s, pcm_out);
        write(self.state, next_state);
    }
}

// Concrete non-parametric 24-track single-voice top alias (for direct CLI `--top=MegaBytebeat24` /
// Wasm AOT).
pub proc MegaBytebeat24 {
    pcm_in: chan<u8[1]> in,
    pcm_s: chan<u8> out,
}

impl MegaBytebeat24 {
    pub fn new
        (step_r: chan<bool> in, step_mode_r: chan<bool> in, t_rst_r: chan<bool> in,
         adc_en_r: chan<bool> in, needle_en_r: chan<bool> in, params_8b_r: chan<u40> in,
         track_cmd_r: chan<u2> in, grain_cmd_r: chan<u2> in, pcm_s: chan<u8> out) -> Self {
        let (pcm_tx, pcm_rx) = #[channel(depth=0, bypass=true)] chan<u8[1]>("pcm");
        MegaBytebeat<N_TRACKS_24, true, u32:1, true>::new(
            step_r, step_mode_r, t_rst_r, adc_en_r, needle_en_r, params_8b_r, track_cmd_r,
            grain_cmd_r, pcm_tx).spawn();
        Self { pcm_in: pcm_rx, pcm_s }
    }

    fn next(self) {
        let (tok, pcm_arr) = recv(join(), self.pcm_in);
        send(tok, self.pcm_s, pcm_arr[0]);
    }
}

type State24 = MegaBytebeatState<N_TRACKS_24, true, u32:1, true>;

fn state_t(t: u32) -> State24 { State24 { t, ..State24::new() } }
fn state_track(base_track: u5) -> State24 { State24 { base_track, ..State24::new() } }
fn state_grain(t: u32, grain_off: u11, grain_sel: u3) -> State24 {
    State24 { t, grain_off, grain_sel, ..State24::new() }
}

#[test]
fn megabytebeat_advance_t_free_run_test() {
    // Free-run (step_mode=false): bit-exact sequential t = 0..512 via natural low-byte overflow.
    let t = for (i, t): (u32, u32) in u32:0..u32:512 {
        assert_eq(t, i);
        state_t(t).advance_t(true, false, false, false)
    }(u32:0);
    assert_eq(t, u32:512);
    // Without sample_tick, free-run holds t unchanged even if step_rising is asserted.
    assert_eq(state_t(t).advance_t(false, true, false, false), u32:512);
}

#[test]
fn megabytebeat_advance_t_freeze_test() {
    // Step mode (step_mode=true, step_rising=false): holds grain=2 while low byte loops 0..255.
    let t = for (i, t): (u32, u32) in u32:0..u32:300 {
        assert_eq(t, (u32:2 << u32:8) | (i & u32:0xff));
        state_t(t).advance_t(true, false, true, false)
    }(u32:2 << u32:8);
    assert_eq(t[8+:u24], u24:2);
    assert_eq(t[0+:u8], u8:44);
}

#[test]
fn megabytebeat_advance_t_step_rising_test() {
    // Each step_rising pulse increments grain +1 independently of sample_tick.
    let t0 = (u32:2 << u32:8) | u32:44;
    let t1 = state_t(t0).advance_t(false, true, true, false);
    assert_eq(t1[8+:u24], u24:3);
    assert_eq(t1[0+:u8], u8:44);

    let t2 = state_t(t1).advance_t(true, false, true, false);
    assert_eq(t2[8+:u24], u24:3);
    assert_eq(t2[0+:u8], u8:45);

    let t3 = state_t(t2).advance_t(true, true, true, false);
    assert_eq(t3[8+:u24], u24:4);
    assert_eq(t3[0+:u8], u8:46);
}

#[test]
fn megabytebeat_advance_t_reset_test() {
    // Active-HIGH t_rst resets t = 0 and holds t = 0 while asserted; release resumes from 0.
    let t0 = (u32:4 << u32:8) | u32:45;
    let t1 = state_t(t0).advance_t(true, true, true, true);
    assert_eq(t1, u32:0);
    let t2 = state_t(t1).advance_t(true, false, false, true);
    assert_eq(t2, u32:0);
    let t3 = state_t(t2).advance_t(true, false, false, false);
    assert_eq(t3, u32:1);
}

#[test]
fn megabytebeat_samples_test() {
    let params = u16:0x0a2a;  // a=0xa, b=0x2, c=0xa, d=0x0
    assert_eq(samples<u32:5>(u32:0, u16:0x0000), u8[5]:[0, 0, 0, 0, 0]);
    assert_eq(samples<u32:5>(u32:0, params), u8[5]:[0, 0, 0, 0, 0]);
    assert_eq(samples<u32:5>(u32:0, u16:0xffff), u8[5]:[0, 0, 0, 0, 0]);
    let got = samples<u32:5>(u32:2048, params);
    let p = bytebeat::Params::unpack(u16:0x0a2a);
    assert_eq(got[0], bytebeat::The42Melody::sample(u32:2048, p));
    assert_eq(got[1], bytebeat::FractalTrees::sample(u32:2048, p));
    assert_eq(got[2], bytebeat::UntitledDroid::sample(u32:2048, p));
    assert_eq(got[3], bytebeat::ATuneToShare::sample(u32:2048, p));
    assert_eq(got[4], bytebeat::SierpinskiHarmony::sample(u32:2048, p));
}

#[test]
fn megabytebeat_state_sample_tick_cadence_and_registered_pcm_test() {
    let tp = bytebeat::broadcast_4b(u16:0x0a2a);
    // Step 5 frames (t = 0..4) with internal /4 sample_tick; verify registered 1-frame pcm lag.
    let (st, held) =
        for (i, (st, held)): (u32, (MegaBytebeatState<5, false>, u8[5])) in u32:0..u32:20 {
            let sample_tick = (i % u32:4) == u32:3;
            let (next_st, got) =
                st.step(tp, false, u8:0, false, false, false, TrackCmd::HOLD, GrainCmd::HOLD);
            assert_eq(got, held);
            let next_held = if sample_tick { samples<u32:5>(i / u32:4, u16:0x0a2a) } else { held };
            (next_st, next_held)
        }((MegaBytebeatState<5, false>::new(), u8[5]:[0, ...]));
    assert_eq(st.sample_cnt, u2:0);
    assert_eq(st.t, u32:5);
    assert_eq(st.pcm, samples<u32:5>(u32:4, u16:0x0a2a));
    // Soft t_rst clears `t` without disturbing free-running `/4` sample_cnt phase; output is still
    // held.
    let (st_rst, got_rst) =
        st.step(tp, false, u8:0, false, false, true, TrackCmd::HOLD, GrainCmd::HOLD);
    assert_eq(got_rst, held);
    assert_eq(st_rst.sample_cnt, u2:1);
    assert_eq(st_rst.t, u32:0);
}

#[test]
fn update_base_track_wrap_and_reset_test() {
    assert_eq(state_track(u5:0).next_base_track(TrackCmd::HOLD), u5:0);
    assert_eq(state_track(u5:0).next_base_track(TrackCmd::UP), u5:1);
    assert_eq(state_track(u5:22).next_base_track(TrackCmd::UP), u5:23);
    assert_eq(state_track(u5:23).next_base_track(TrackCmd::UP), u5:0);
    assert_eq(state_track(u5:0).next_base_track(TrackCmd::DOWN), u5:23);
    assert_eq(state_track(u5:1).next_base_track(TrackCmd::DOWN), u5:0);
    assert_eq(state_track(u5:17).next_base_track(TrackCmd::RESET), u5:0);
}

#[test]
fn needle_1voct_semitone_and_mod24_test() {
    for (n, _): (u32, ()) in u32:0..u32:24 {
        let ideal_code = ((n * u32:255 + u32:30) / u32:60) as u8;
        assert_eq(State24::needle_semitone(ideal_code), n as u6);
        assert_eq(state_track(u5:0).resolve_track(true, ideal_code), n as u5);
        if ideal_code > u8:0 {
            assert_eq(state_track(u5:0).resolve_track(true, ideal_code - u8:1), n as u5);
        } else {
            ()
        };
        assert_eq(state_track(u5:0).resolve_track(true, ideal_code + u8:1), n as u5);
    }(());

    assert_eq(state_track(u5:0).resolve_track(true, u8:102), u5:0);
    assert_eq(state_track(u5:0).resolve_track(true, u8:153), u5:12);
    assert_eq(state_track(u5:0).resolve_track(true, u8:204), u5:0);
    assert_eq(state_track(u5:0).resolve_track(true, u8:255), u5:12);

    assert_eq(state_track(u5:5).resolve_track(false, u8:51), u5:5);
    assert_eq(state_track(u5:5).resolve_track(true, u8:51), u5:17);
    assert_eq(state_track(u5:20).resolve_track(true, u8:51), u5:8);
}

#[test]
fn sample_for_defaults_and_8b_test() {
    let t0 = u32:0x12345;
    for (i, _): (u32, ()) in u32:0..N_TRACKS_24 {
        let got_a = sample_for(t0, false, u32:0x00_00_00_00, i as u5);
        let got_b = sample_for(t0, false, u32:0xff_aa_55_12, i as u5);
        let exp = samples<N_TRACKS_24>(t0, bytebeat::DEFAULT_PARAMS_24[i])[i];
        assert_eq(got_a, exp);
        assert_eq(got_b, exp);
    }(());

    let p8 = u32:0x81_a0_37_2a;
    let t = u32:0x123456;
    assert_eq(sample_for(t, true, p8, u5:0), bytebeat::The42Melody::eval(t, u8:0x2a, u4:10));
    assert_eq(sample_for(t, true, p8, u5:1), bytebeat::FractalTrees::eval(t, u8:0x2a, u9:162));
    assert_eq(sample_for(t, true, p8, u5:3), bytebeat::ATuneToShare::eval(t, u4:2, u4:3, u8:0xa0));
    assert_eq(
        sample_for(t, true, p8, u5:4), bytebeat::SierpinskiHarmony::eval(t, u5:5, u4:3, u5:20, u4:8));
    assert_eq(
        sample_for(t, true, p8, u5:5), bytebeat::ViznutOrig::eval(t, u4:2, u4:3, u4:10, u8:0x81));
    assert_eq(sample_for(t, true, p8, u5:8), bytebeat::RrrolaCa98::eval(t, p8));
    assert_eq(sample_for(t, true, p8, u5:22), bytebeat::DmmRamp::eval(t, u4:2));
    assert_eq(
        sample_for(t, true, p8, u5:23),
        bytebeat::DmmStaircase::sample(t, bytebeat::Params::unpack_8b_hi(p8)));
}

#[test]
proc MegaBytebeat24TrackAndNeedleProcTest {
    terminator: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_en_s: chan<bool> out,
    needle_en_s: chan<bool> out,
    params_8b_s: chan<u40> out,
    track_cmd_s: chan<u2> out,
    grain_cmd_s: chan<u2> out,
    pcm_r: chan<u8> in,
}

impl MegaBytebeat24TrackAndNeedleProcTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_en_s, adc_en_r) = chan<bool>("adc_en");
        let (needle_en_s, needle_en_r) = chan<bool>("needle_en");
        let (params_8b_s, params_8b_r) = chan<u40>("params_8b");
        let (track_cmd_s, track_cmd_r) = chan<u2>("track_cmd");
        let (grain_cmd_s, grain_cmd_r) = chan<u2>("grain_cmd");
        let (pcm_s, pcm_r) = chan<u8>("pcm");
        MegaBytebeat24::new(
            step_r, step_mode_r, t_rst_r, adc_en_r, needle_en_r, params_8b_r, track_cmd_r,
            grain_cmd_r, pcm_s).spawn();
        Self {
            terminator,
            step_s,
            step_mode_s,
            t_rst_s,
            adc_en_s,
            needle_en_s,
            params_8b_s,
            track_cmd_s,
            grain_cmd_s,
            pcm_r,
        }
    }

    fn next(self) {
        let p_cv = u32:0x81_a0_37_2a;
        let tok = for (tick, tok): (u32, token) in u32:0..u32:20 {
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_en_s, false);
            let tok = send(tok, self.needle_en_s, false);
            let tok = send(tok, self.params_8b_s, (u8:51 ++ p_cv));
            let tcmd = if tick == u32:8 { TrackCmd::UP as u2 } else { TrackCmd::HOLD as u2 };
            let tok = send(tok, self.track_cmd_s, tcmd);
            let tok = send(tok, self.grain_cmd_s, GrainCmd::HOLD as u2);
            let (tok, pcm) = recv(tok, self.pcm_r);
            if tick == u32:12 { assert_eq(pcm, sample_for(u32:2, false, p_cv, u5:1)); } else { () };
            tok
        }(join());

        let tok = for (i, tok): (u32, token) in u32:0..u32:5 {
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_en_s, true);
            let tok = send(tok, self.needle_en_s, true);
            let tok = send(tok, self.params_8b_s, (u8:51 ++ p_cv));
            let tok = send(tok, self.track_cmd_s, TrackCmd::HOLD as u2);
            let tok = send(tok, self.grain_cmd_s, GrainCmd::HOLD as u2);
            let (tok, pcm) = recv(tok, self.pcm_r);
            if i == u32:4 { assert_eq(pcm, sample_for(u32:5, true, p_cv, u5:13)); } else { () };
            tok
        }(tok);
        send(tok, self.terminator, true);
    }
}

#[test]
fn grain_len_table_invariants_test() {
    assert_eq(GRAIN_SEL_DEFAULT, u3:3);
    assert_eq(State24::new().grain_len(), u11:256);
    assert_eq(state_grain(u32:0, u11:0, u3:0).grain_len(), u11:64);
    assert_eq(state_grain(u32:0, u11:0, u3:1).grain_len(), u11:96);
    assert_eq(state_grain(u32:0, u11:0, u3:2).grain_len(), u11:192);
    assert_eq(state_grain(u32:0, u11:0, u3:3).grain_len(), u11:256);
    assert_eq(state_grain(u32:0, u11:0, u3:4).grain_len(), u11:384);
    assert_eq(state_grain(u32:0, u11:0, u3:5).grain_len(), u11:768);
    assert_eq(state_grain(u32:0, u11:0, u3:6).grain_len(), u11:1280);
    assert_eq(state_grain(u32:0, u11:0, u3:7).grain_len(), u11:1792);
    // Strictly monotonic and every entry is a multiple of 32.
    for (i, _): (u32, ()) in u32:0..u32:8 {
        let cur = state_grain(u32:0, u11:0, i as u3).grain_len();
        assert_eq(cur[0+:u5], u5:0);
        if i > u32:0 {
            assert_lt(state_grain(u32:0, u11:0, (i - u32:1) as u3).grain_len(), cur);
        } else {
            ()
        }
    }(());
}

#[test]
fn update_grain_sel_saturating_up_down_test() {
    // Saturating UP from default 3 -> 4 -> 5 -> 6 -> 7 -> 7.
    let s = GRAIN_SEL_DEFAULT;
    let s = state_grain(u32:0, u11:0, s).next_grain_sel(GrainCmd::HOLD);
    assert_eq(s, u3:3);
    let s = state_grain(u32:0, u11:0, s).next_grain_sel(GrainCmd::UP);
    assert_eq(s, u3:4);
    let s = state_grain(u32:0, u11:0, s).next_grain_sel(GrainCmd::UP);
    assert_eq(s, u3:5);
    let s = state_grain(u32:0, u11:0, s).next_grain_sel(GrainCmd::UP);
    assert_eq(s, u3:6);
    let s = state_grain(u32:0, u11:0, s).next_grain_sel(GrainCmd::UP);
    assert_eq(s, u3:7);
    let s = state_grain(u32:0, u11:0, s).next_grain_sel(GrainCmd::UP);
    assert_eq(s, u3:7);

    // Saturating DOWN from 7 -> 0 -> 0.
    let s = for (_, cur): (u32, u3) in u32:0..u32:9 {
        state_grain(u32:0, u11:0, cur).next_grain_sel(GrainCmd::DOWN)
    }(s);
    assert_eq(s, u3:0);
}

#[test]
fn update_grain_sel_reset_snaps_default_test() {
    // RESET snaps immediately to default 3 from every state 0..7.
    for (i, _): (u32, ()) in u32:0..u32:8 {
        assert_eq(
            state_grain(u32:0, u11:0, i as u3).next_grain_sel(GrainCmd::RESET), GRAIN_SEL_DEFAULT);
    }(());
}

#[test]
fn advance_grain_all_sizes_loop_and_step_test() {
    // Verify loop wrap `[0 .. grain_len - 1]` and contiguous `step_rising` for every size 0..7.
    for (sel_i, _): (u32, ()) in u32:0..u32:8 {
        let sel = sel_i as u3;
        let len = state_grain(u32:0, u11:0, sel).grain_len();
        let len32 = len as u32;

        // Loop `len + 5` samples around base=512: wraps cleanly from `len - 1` -> `0`.
        let (base, off, s) = for (i, (b, o, sl)): (u32, (u32, u11, u3)) in u32:0..u32:1800 {
            if i < (len32 + u32:5) {
                let exp_off = (i % len32) as u11;
                assert_eq(b, u32:512);
                assert_eq(o, exp_off);
                assert_eq(sl, sel);
                state_grain(b, o, sl).advance_grain(true, false, true, false, GrainCmd::HOLD)
            } else {
                (b, o, sl)
            }
        }((u32:512, u11:0, sel));
        assert_eq(base, u32:512);
        assert_eq(off, u11:5);
        assert_eq(s, sel);

        // step_rising advances `grain_base += len` and resets `grain_off = 0`.
        let (b2, o2, sel2) =
            state_grain(base, off, s).advance_grain(false, true, true, false, GrainCmd::HOLD);
        assert_eq(b2, u32:512 + len32);
        assert_eq(o2, u11:0);
        assert_eq(sel2, sel);

        // Simultaneous step_rising + sample_tick still lands cleanly at `grain_off = 0` of next
        // slice.
        let (b3, o3, sel3) =
            state_grain(b2, u11:17, sel2).advance_grain(true, true, true, false, GrainCmd::HOLD);
        assert_eq(b3, u32:512 + u32:2 * len32);
        assert_eq(o3, u11:0);
        assert_eq(sel3, sel);
    }(());
}

#[test]
fn advance_grain_shrink_wraps_off_test() {
    // Shrinking grain_sel while grain_off >= new_len immediately wraps grain_off to 0.
    let (b, o, s) =
        state_grain(u32:1024, u11:200, u3:3).advance_grain(false, false, true, false, GrainCmd::DOWN);
    assert_eq(s, u3:2);  // len = 192 <= 200
    assert_eq(b, u32:1024);
    assert_eq(o, u11:0);
}

#[test]
fn advance_grain_freerun_step_mode_transition_test() {
    // Free-run <-> step_mode seamless transitions: freeze at t=100, advance 1 sample, unfreeze.
    let (b, o, s) =
        state_grain(u32:99, u11:0, u3:4).advance_grain(true, false, false, false, GrainCmd::HOLD);
    assert_eq((b, o, s), (u32:100, u11:0, u3:4));
    let (b, o, s) =
        state_grain(b, o, s).advance_grain(true, false, true, false, GrainCmd::HOLD);
    assert_eq((b, o, s), (u32:100, u11:1, u3:4));
    let (b, o, s) =
        state_grain(b, o, s).advance_grain(true, false, false, false, GrainCmd::HOLD);
    assert_eq((b, o, s), (u32:102, u11:0, u3:4));
}

#[test]
fn advance_grain_trst_preserves_sel_test() {
    // t_rst resets (grain_base, grain_off) to (0, 0) while preserving grain_sel.
    let (b, o, s) =
        state_grain(u32:4096, u11:50, u3:6).advance_grain(true, true, true, true, GrainCmd::HOLD);
    assert_eq((b, o, s), (u32:0, u11:0, u3:6));
}

#[test]
fn megabytebeat_state_grain_ctrl_test() {
    let tp = bytebeat::broadcast_4b(u16:0x0a2a);

    // 3x DOWN (3 -> 0 -> len=64), then 2x step_rising (+64, +64 -> base=128), then RESET + step
    // (+256 -> 384). Ticks 0..2: sample_cnt = 0,1,2 -> grain_sel becomes 0 (len=64), base=0.
    let st = for (_, st): (u32, MegaBytebeatState<5, true>) in u32:0..u32:3 {
        let (next_st, _) =
            st.step(tp, false, u8:0, false, true, false, TrackCmd::HOLD, GrainCmd::DOWN);
        next_st
    }(MegaBytebeatState<5, true>::new());
    // Tick 3 (sample_cnt=3): step_rising -> base=64, latches pcm at t=0.
    let (st, _) = st.step(tp, false, u8:0, true, true, false, TrackCmd::HOLD, GrainCmd::HOLD);
    assert_eq(st.t, u32:64);
    // Tick 4 (sample_cnt=0): step_rising -> base=128.
    let (st, _) = st.step(tp, false, u8:0, true, true, false, TrackCmd::HOLD, GrainCmd::HOLD);
    assert_eq(st.t, u32:128);
    // Ticks 5..7: sample_cnt=1,2,3 -> tick 7 latches pcm at t=128 and RESET+step advances base ->
    // 384.
    let (st, _) = st.step(tp, false, u8:0, false, true, false, TrackCmd::HOLD, GrainCmd::HOLD);
    let (st, _) = st.step(tp, false, u8:0, false, true, false, TrackCmd::HOLD, GrainCmd::HOLD);
    let (st, _) = st.step(tp, false, u8:0, true, true, false, TrackCmd::HOLD, GrainCmd::RESET);
    assert_eq(st.t, u32:384);
    assert_eq(st.pcm, samples<u32:5>(u32:128, u16:0x0a2a));
    // Observe registered pcm for t=128 on tick 8, then advance to tick 11 to latch t=384.
    let (st, got128) =
        st.step(tp, false, u8:0, false, true, false, TrackCmd::HOLD, GrainCmd::HOLD);
    assert_eq(got128, samples<u32:5>(u32:128, u16:0x0a2a));
    let (st, _) = st.step(tp, false, u8:0, false, true, false, TrackCmd::HOLD, GrainCmd::HOLD);
    let (st, _) = st.step(tp, false, u8:0, false, true, false, TrackCmd::HOLD, GrainCmd::HOLD);
    let (st, _) = st.step(tp, false, u8:0, false, true, false, TrackCmd::HOLD, GrainCmd::HOLD);
    assert_eq(st.pcm, samples<u32:5>(u32:384, u16:0x0a2a));
}
