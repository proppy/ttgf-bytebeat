// SPDX-FileCopyrightText: © 2026 GNSS AFE + megabytebeat Authors
// SPDX-License-Identifier: Apache-2.0
//
// Hardened mixed-signal 19-pad macro wrapper around XLS `megabytebeat` (`MegaBytebeatIshikai`:
// 4x 8-bit CV ramp ADC on ua[3:0] + 1x 8-bit 1V/Oct Track Needle ramp ADC on ua[4] + 1x 8-bit
// R-2R audio DAC on ua[5], 24-track bytebeat anthology, `track_up`/`track_down`, `grain_up`/
// `grain_down`, `step_in`/`step_mode`/`t_reset`, `adc_en`, `needle_en`) in a dedicated VDD_BB
// power domain (shared VSS), clocked externally at 8.000 MHz (divided /25 via u_icg_adc to
// 320.000 kHz gclk_adc -> 1.250 kHz 8-bit ADC refresh, and /250 via u_icg to 32.000 kHz gclk ->
// /4 = 8000.000 Hz exact audio).
//
// Enable / quiet-by-default behavior:
//   * The chip_top pad for `ena` (bb_ena_PAD) has internal pull-down (PD=1 driven by
//     VDD_BB-domain `vdd_bb_hi_s`), so when unconnected `ena` defaults to 0.
//   * While `ena == 0` and `rst_n == 1`, `u_clk_div` is held at 0 and the integrated clock gates
//     shut off `gclk` and `gclk_adc` completely (zero dynamic switching during GNSS operation)
//     while `analog_en == 0` combinationally clamps all 5 ADC ladders and the audio DAC to 0 V (< 2 nA/ch).
//   * Independent per-bank ADC clamping (`adc_en` gates `ua[3:0]`; `needle_en` gates `ua[4]`):
//     when `adc_en == 0` (pull-down default), `ua[3:0]` clamp to 0 V and all 24 tracks play their
//     canonical `DEFAULT_PARAMS_24`; when `needle_en == 0` (pull-down default), `ua[4]` clamps to
//     0 V and `track_up`/`track_down` step through all 24 tracks with zero external op-amp buffers.
//   * On a 1 -> 0 transition of `ena`, `ena_q` keeps `gclk` and `gclk_adc` alive for 1 cycle so the
//     synchronous reset inside XLS `megabytebeat` and `adc_ramp_8b` clears all FFs cleanly.
//   * Dedicated VDD_BB-domain constant outputs (vdd_bb_hi_s, vss_lo_s) drive all
//     static control pins (PD, PU) of the megabytebeat digital I/O pads, guaranteeing
//     ZERO GNSS-VDD cells on any megabytebeat net.

`default_nettype none

module megabytebeat_macro (
`ifdef USE_POWER_PINS
    inout  wire       VDD_BB,
    inout  wire       VSS,
`endif
    input  wire       clk,
    input  wire       rst_n,
    input  wire       ena,
    input  wire       adc_en,
    input  wire       needle_en,
    input  wire       track_up,
    input  wire       track_down,
    input  wire       step_in,
    input  wire       step_mode,
    input  wire       t_reset,
    input  wire       grain_up,
    input  wire       grain_down,
    inout  wire [5:0] ua,
    output wire       vdd_bb_hi_s,
    output wire       vss_lo_s
);

    // 2-FF clk-domain reset synchronizer (async-assert, sync-deassert) so external `rst_n`
    // terminates strictly at clk-domain FFs and releases synchronously on `posedge clk` without
    // racing `u_icg`/`u_icg_adc` or the sync-reset FFs on `gclk`/`gclk_adc`.
    (* keep *) reg rst_n_s0, rst_n_s1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_n_s0 <= 1'b0;
            rst_n_s1 <= 1'b0;
        end else begin
            rst_n_s0 <= 1'b1;
            rst_n_s1 <= rst_n_s0;
        end
    end

    // 2-FF clk-domain synchronizer for external `ena` pad (0 dynamic switching while `ena == 0`).
    (* keep *) reg ena_s0, ena_s1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ena_s0 <= 1'b0;
            ena_s1 <= 1'b0;
        end else begin
            ena_s0 <= ena;
            ena_s1 <= ena_s0;
        end
    end

    // 1-cycle flush register so `ena_s1 1 -> 0` delivers 1 final `gclk`/`gclk_adc` pulse for sync reset.
    reg ena_q;
    always @(posedge clk) begin
        if (!rst_n_s1)
            ena_q <= 1'b0;
        else
            ena_q <= ena_s1;
    end

    // Cascaded /25 + /10 clock divider (XLS ClkDiv250):
    //   - tick_adc: 8.000 MHz / 25  = 320.000 kHz gating u_icg_adc (gclk_adc)
    //   - tick_en:  8.000 MHz / 250 =  32.000 kHz gating u_icg     (gclk, half-phase staggered 1.50 us from tick_adc)
    wire tick_en;
    wire tick_adc;
    wire div_en_rdy;
    wire div_tick_en_vld;
    wire div_tick_adc_vld;
    clk_div u_clk_div (
        .clk            (clk),
        .reset          (!rst_n_s1),
        ._en_r          (ena_s1),
        ._en_r_vld      (1'b1),
        ._en_r_rdy      (div_en_rdy),
        ._tick_en_s     (tick_en),
        ._tick_en_s_vld (div_tick_en_vld),
        ._tick_en_s_rdy (1'b1),
        ._tick_adc_s    (tick_adc),
        ._tick_adc_s_vld(div_tick_adc_vld),
        ._tick_adc_s_rdy(1'b1)
    );

    wire clk_en     = tick_en  | (~rst_n_s1) | (ena_q & ~ena_s1);
    wire clk_adc_en = tick_adc | (~rst_n_s1) | (ena_q & ~ena_s1);
    wire gclk;
    wire gclk_adc;

`ifdef SYNTHESIS
    /* verilator lint_off PINMISSING */
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__icgtp_4 u_icg (
        .CLK (clk),
        .E   (clk_en),
        .TE  (1'b0),
        .Q   (gclk)
    );

    (* keep *) gf180mcu_fd_sc_mcu7t5v0__icgtp_4 u_icg_adc (
        .CLK (clk),
        .E   (clk_adc_en),
        .TE  (1'b0),
        .Q   (gclk_adc)
    );

    wire tieh_s_raw, tiel_s_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_s (.Z(tieh_s_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_8 u_bufh_s (.I(tieh_s_raw), .Z(vdd_bb_hi_s));

    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_s (.ZN(tiel_s_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_8 u_bufl_s (.I(tiel_s_raw), .Z(vss_lo_s));
    /* verilator lint_on PINMISSING */
`else
    // Behavioral equivalents of positive-edge integrated clock gates (low-phase latches)
    /* verilator lint_off LATCH */
    reg clk_en_lat;
    always @(*) begin
        if (!clk)
            clk_en_lat = clk_en;
    end
    reg clk_adc_en_lat;
    always @(*) begin
        if (!clk)
            clk_adc_en_lat = clk_adc_en;
    end
    /* verilator lint_on LATCH */
    assign gclk     = clk & clk_en_lat;
    assign gclk_adc = clk & clk_adc_en_lat;

    assign vdd_bb_hi_s = 1'b1;
    assign vss_lo_s    = 1'b0;
`endif

    wire eff_rst_n = rst_n_s1 & ena_s1;
    wire rst       = !eff_rst_n;
    wire analog_en = eff_rst_n;

    // 2-FF CDC synchronizers (`input_sync`, clocked on `gclk` = 32.000 kHz, tick_en=1) for all 9
    // async Eurorack inputs (zero dynamic switching when `ena == 0`):
    //   - adc_en:        static level (`0` = canonical DEFAULT_PARAMS_24 & ua[3:0] clamped, `1` = live 8b CV)
    //   - needle_en:     static level (`0` = ua[4] clamped, `1` = 1V/Oct Track Needle transpose active)
    //   - track_up/down: `sync_edge` wrapping `base_track` (0..23, `SUPPRESS_RESET_EDGE=1`);
    //                    both high (`track_up_lvl & track_down_lvl`) snaps immediately to Track 0
    //   - step_in:       `sync_edge` single-tick rising pulse (`SUPPRESS_RESET_EDGE=1`)
    //   - step_mode:     static mode level (0 = free-run, 1 = external grain-step)
    //   - t_reset:       active-HIGH soft reset of `t`
    //   - grain_up/down: `sync_edge` saturating `grain_sel` (0..7, `SUPPRESS_RESET_EDGE=1`);
    //                    both high snaps immediately to `3` (256)
    wire adc_en_sync, adc_en_edge, adc_en_str;
    wire needle_en_sync, needle_en_edge, needle_en_str;
    wire track_up_lvl, track_up_rising, track_up_str;
    wire track_down_lvl, track_down_rising, track_down_str;
    wire step_sync_lvl, step_rising, step_sync_str;
    wire step_mode_sync, mode_sync_edge, mode_sync_str;
    wire t_rst_sync, trst_sync_edge, trst_sync_str;
    wire grain_up_lvl, grain_up_rising, grain_up_str;
    wire grain_down_lvl, grain_down_rising, grain_down_str;

    input_sync #(.PULSE_STRETCH(0)) u_sync_adc_en (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (adc_en),
        .sync_level     (adc_en_sync),
        .sync_edge      (adc_en_edge),
        .sync_stretched (adc_en_str)
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_needle_en (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (needle_en),
        .sync_level     (needle_en_sync),
        .sync_edge      (needle_en_edge),
        .sync_stretched (needle_en_str)
    );
    input_sync #(.PULSE_STRETCH(1), .SUPPRESS_RESET_EDGE(1)) u_sync_track_up (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (track_up),
        .sync_level     (track_up_lvl),
        .sync_edge      (track_up_rising),
        .sync_stretched (track_up_str)
    );
    input_sync #(.PULSE_STRETCH(1), .SUPPRESS_RESET_EDGE(1)) u_sync_track_down (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (track_down),
        .sync_level     (track_down_lvl),
        .sync_edge      (track_down_rising),
        .sync_stretched (track_down_str)
    );
    input_sync #(.PULSE_STRETCH(1), .SUPPRESS_RESET_EDGE(1)) u_sync_step (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (step_in),
        .sync_level     (step_sync_lvl),
        .sync_edge      (step_rising),
        .sync_stretched (step_sync_str)
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_mode (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (step_mode),
        .sync_level     (step_mode_sync),
        .sync_edge      (mode_sync_edge),
        .sync_stretched (mode_sync_str)
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_trst (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (t_reset),
        .sync_level     (t_rst_sync),
        .sync_edge      (trst_sync_edge),
        .sync_stretched (trst_sync_str)
    );
    input_sync #(.PULSE_STRETCH(1), .SUPPRESS_RESET_EDGE(1)) u_sync_grain_up (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (grain_up),
        .sync_level     (grain_up_lvl),
        .sync_edge      (grain_up_rising),
        .sync_stretched (grain_up_str)
    );
    input_sync #(.PULSE_STRETCH(1), .SUPPRESS_RESET_EDGE(1)) u_sync_grain_down (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (grain_down),
        .sync_level     (grain_down_lvl),
        .sync_edge      (grain_down_rising),
        .sync_stretched (grain_down_str)
    );

    // Encode synchronized track & grain controls into `TrackCmd`/`GrainCmd : u2`:
    //   2'b00 = HOLD, 2'b01 = UP, 2'b10 = DOWN, 2'b11 = RESET (both high or simultaneous rising).
    wire       track_both = (track_up_lvl & track_down_lvl) | (track_up_rising & track_down_rising);
    wire [1:0] track_cmd  = {track_both | track_down_rising, track_both | track_up_rising};

    wire       grain_both = (grain_up_lvl & grain_down_lvl) | (grain_up_rising & grain_down_rising);
    wire [1:0] grain_cmd  = {grain_both | grain_down_rising, grain_both | grain_up_rising};

    // Standalone 5x 8-bit ramp ADC controller on clock-gated 320.000 kHz gclk_adc (8.000 MHz / 25):
    //   - ch[3:0] -> ua[3:0] (4x 8-bit CV params a,b,c,d; clamped to 0 V whenever !analog_en || !adc_en_sync)
    //   - ch[4]   -> ua[4]   (5th 8-bit 1V/Oct Track Needle; clamped to 0 V whenever !analog_en || !needle_en_sync)
    wire [4:0]  adc8_ch_en      = analog_en ? {needle_en_sync, {4{adc_en_sync}}} : 5'b00000;
    wire [39:0] adc8b_in_packed = {7'b0, ua[4], 7'b0, ua[3], 7'b0, ua[2], 7'b0, ua[1], 7'b0, ua[0]};
    wire        adc8_en_rdy;
    wire        adc8_in_rdy;
    wire [39:0] params_8b;
    wire        params_8b_vld;

    adc_ramp_8b u_adc_ramp_8b (
        .clk             (gclk_adc),
        .reset           (rst),
        ._ch_en_r        (adc8_ch_en),
        ._ch_en_r_vld    (1'b1),
        ._ch_en_r_rdy    (adc8_en_rdy),
        ._adc_in_r       (adc8b_in_packed),
        ._adc_in_r_vld   (1'b1),
        ._adc_in_r_rdy   (adc8_in_rdy),
        ._params_8b_s    (params_8b),
        ._params_8b_s_vld(params_8b_vld),
        ._params_8b_s_rdy(1'b1)
    );

    // Fused XLS core runs 1:1 on clock-gated 32.000 kHz gclk (8.000 MHz / 250):
    //   - Consumes registered 5x 8-bit ADC parameters (`params_8b`) from synchronous 320 kHz domain
    //   - 24-track bytebeat synth advances every 4 ticks -> 32.000 kHz / 4 = 8000.000 Hz exact audio
    //   - Drives 1x 8-bit poly R-2R DAC on ua[5]
    wire [7:0] pcm_out;
    wire       pcm_vld;
    wire       dac_vld;
    wire       en_rdy;
    wire       step_rdy;
    wire       step_mode_rdy;
    wire       t_rst_rdy;
    wire       adc_en_rdy;
    wire       needle_en_rdy;
    wire       params_8b_rdy;
    wire       track_cmd_rdy;
    wire       grain_cmd_rdy;

    megabytebeat u_megabytebeat (
        .clk             (gclk),
        .reset           (rst),
        ._en_r           (analog_en),
        ._en_r_vld       (1'b1),
        ._en_r_rdy       (en_rdy),
        ._step_r         (step_rising),
        ._step_r_vld     (1'b1),
        ._step_r_rdy     (step_rdy),
        ._step_mode_r    (step_mode_sync),
        ._step_mode_r_vld(1'b1),
        ._step_mode_r_rdy(step_mode_rdy),
        ._t_rst_r        (t_rst_sync),
        ._t_rst_r_vld    (1'b1),
        ._t_rst_r_rdy    (t_rst_rdy),
        ._adc_en_r       (adc_en_sync),
        ._adc_en_r_vld   (1'b1),
        ._adc_en_r_rdy   (adc_en_rdy),
        ._needle_en_r    (needle_en_sync),
        ._needle_en_r_vld(1'b1),
        ._needle_en_r_rdy(needle_en_rdy),
        ._params_8b_r    (params_8b),
        ._params_8b_r_vld(1'b1),
        ._params_8b_r_rdy(params_8b_rdy),
        ._track_cmd_r    (track_cmd),
        ._track_cmd_r_vld(1'b1),
        ._track_cmd_r_rdy(track_cmd_rdy),
        ._grain_cmd_r    (grain_cmd),
        ._grain_cmd_r_vld(1'b1),
        ._grain_cmd_r_rdy(grain_cmd_rdy),
        ._pcm_s          (pcm_out),
        ._pcm_s_vld      (pcm_vld),
        ._pcm_s_rdy      (1'b1),
        ._dac_s          (ua[5]),
        ._dac_s_vld      (dac_vld),
        ._dac_s_rdy      (1'b1)
    );

    wire _unused = &{
        pcm_out, pcm_vld, dac_vld, en_rdy, step_rdy, step_mode_rdy, t_rst_rdy,
        adc_en_rdy, needle_en_rdy, params_8b_rdy, track_cmd_rdy, grain_cmd_rdy,
        div_en_rdy, div_tick_en_vld, div_tick_adc_vld,
        adc8_en_rdy, adc8_in_rdy, params_8b_vld,
        adc_en_edge, adc_en_str, needle_en_edge, needle_en_str,
        track_up_str, track_down_str,
        step_sync_lvl, step_sync_str, mode_sync_edge, mode_sync_str, trst_sync_edge, trst_sync_str,
        grain_up_str, grain_down_str,
        1'b0
    };

endmodule

`default_nettype wire
