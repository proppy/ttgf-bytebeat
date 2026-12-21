// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// IEEE SSCS Chipathon 2026 5.0 V 20-pad mixed-signal bytebeat synthesizer (`MegaBytebeatChipathon`):
//   - Spawns pure-digital `megabytebeat::MegaBytebeat<24, true, 1, true>` over a zero-depth
//     cut-through channel (`#[channel(depth=0, bypass=true)]`), inheriting the 24-track anthology,
//     1V/Oct Track Needle transpose, variable-grain transport, and `/4` 8.000 kHz sample strobe.
//   - Stitches 1x 8-bit poly R-2R DAC (`dac::r2r_dac_bank<1>`, `ua[5]`) with standby gating
//     (`en_r`).

#![feature(channel_attributes)]
#![feature(explicit_state_access)]

import bytebeat;
import dac;
import megabytebeat;

pub const N_DAC: u32 = u32:1;
pub const N_TRACKS: u32 = bytebeat::N_TRACKS_24;

// Chipathon 2026 5.0 V top-level proc (32.000 kHz `gclk`):
// delegates all digital synthesis to `megabytebeat::MegaBytebeat<24, true, 1, true>` and drives
// 1x 8-bit R-2R DAC (`ua[5]`) plus raw registered `pcm_s`.
pub proc MegaBytebeatChipathon {
    en_r: chan<bool> in,
    pcm_in: chan<u8[N_DAC]> in,
    pcm_s: chan<u8> out,
    dac_s: chan<u1[N_DAC]> out,
}

impl MegaBytebeatChipathon {
    pub fn new
        (en_r: chan<bool> in, step_r: chan<bool> in, step_mode_r: chan<bool> in,
         t_rst_r: chan<bool> in, adc_en_r: chan<bool> in, needle_en_r: chan<bool> in,
         params_8b_r: chan<u40> in, track_cmd_r: chan<u2> in, grain_cmd_r: chan<u2> in,
         pcm_s: chan<u8> out, dac_s: chan<u1[N_DAC]> out) -> Self {
        let (pcm_tx, pcm_rx) = #[channel(depth=0, bypass=true)] chan<u8[N_DAC]>("pcm");
        megabytebeat::MegaBytebeat<N_TRACKS, true, N_DAC, true>::new(
            step_r, step_mode_r, t_rst_r, adc_en_r, needle_en_r, params_8b_r, track_cmd_r,
            grain_cmd_r, pcm_tx).spawn();
        Self { en_r, pcm_in: pcm_rx, pcm_s, dac_s }
    }

    fn next(self) {
        let (tok_e, en) = recv(join(), self.en_r);
        let (tok_p, pcm_arr) = recv(join(), self.pcm_in);
        let tok = join(tok_e, tok_p);
        let pcm = pcm_arr[0];
        let dacs = dac::r2r_dac_bank<N_DAC>(en, pcm_arr);
        send(tok, self.pcm_s, pcm);
        send(tok, self.dac_s, dacs);
    }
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
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            adc_en_s,
            needle_en_s,
            params_8b_s,
            track_cmd_s,
            grain_cmd_s,
            pcm_r,
            dac_r,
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
            // Pulse track_up on tick 8 -> base_track becomes 1 (sampled at tick 11 -> observed
            // tick 12+).
            let tcmd = if tick == u32:8 {
                megabytebeat::TrackCmd::UP as u2
            } else {
                megabytebeat::TrackCmd::HOLD as u2
            };
            let tok = send(tok, self.track_cmd_s, tcmd);
            let tok = send(tok, self.grain_cmd_s, megabytebeat::GrainCmd::HOLD as u2);
            let (tok, pcm) = recv(tok, self.pcm_r);
            let (tok, dacs) = recv(tok, self.dac_r);
            if tick == u32:12 {
                // Sample t=2 latched on tick 11 with base_track=1 (FractalTrees canonical).
                assert_eq(pcm, megabytebeat::sample_for(u32:2, false, p_cv, u5:1));
                assert_eq(dacs[0], (pcm >= u8:128) as u1);
            } else {
                ()
            };
            tok
        }(join());

        // Enable both 8-bit CV (`adc_en=true`) and 1V/Oct Track Needle (`needle_en=true`, needle=51
        // -> +12): active_track = (1 + 12) % 24 = 13 (Neurofunk) sampled at tick 23 (t=5), observed
        // at tick 24.
        let tok = for (i, tok): (u32, token) in u32:0..u32:5 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_en_s, true);
            let tok = send(tok, self.needle_en_s, true);
            let tok = send(tok, self.params_8b_s, (u8:51 ++ p_cv));
            let tok = send(tok, self.track_cmd_s, megabytebeat::TrackCmd::HOLD as u2);
            let tok = send(tok, self.grain_cmd_s, megabytebeat::GrainCmd::HOLD as u2);
            let (tok, pcm) = recv(tok, self.pcm_r);
            let (tok, dacs) = recv(tok, self.dac_r);
            if i == u32:4 {
                assert_eq(pcm, megabytebeat::sample_for(u32:5, true, p_cv, u5:13));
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
        let tok = send(tok, self.track_cmd_s, megabytebeat::TrackCmd::RESET as u2);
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
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            adc_en_s,
            needle_en_s,
            params_8b_s,
            track_cmd_s,
            grain_cmd_s,
            pcm_r,
            dac_r,
        }
    }

    fn next(self) {
        // Select Track 22 (DmmRamp = t[0+:u8] when a=0 via adc_en=true, params_cv=0) via
        // megabytebeat::TrackCmd::DOWN x2: tick 0: DOWN (0->23), tick 1: DOWN (23->22) -> Track 22
        //   (`t & 0xff`) for clean phase check! Simultaneously shrink grain_sel 3 -> 0 (64 samples)
        // via 3x GrainCmd::DOWN on ticks 0..2, enter step_mode=true, step once on tick 4
        // (grain_base += 64), and verify t_eff == 64 on tick 8!
        let tok = for (tick, tok): (u32, token) in u32:0..u32:10 {
            let tcmd = if tick < u32:2 {
                megabytebeat::TrackCmd::DOWN as u2
            } else {
                megabytebeat::TrackCmd::HOLD as u2
            };
            let gcmd = if tick < u32:3 {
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
                // Sample at tick 7 evaluates t_eff = 64 on Track 22 (`t & 0xff` = 64), observed at
                // tick 8!
                assert_eq(pcm, u8:64);
            } else {
                ()
            };
            tok
        }(join());
        send(tok, self.terminator, true);
    }
}
