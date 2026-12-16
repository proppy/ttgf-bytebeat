// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Hardened mixed-signal 20-pad Chipathon 2026 macro wrapper (`MegaBytebeatChipathon`):
//   - 4x 8-bit CV ramp ADC on ua[3:0] + 1x 8-bit 1V/Oct Track Needle ramp ADC on ua[4] +
//     1x 8-bit poly R-2R audio DAC on ua[5]
//   - 24-track bytebeat anthology (`track_up`/`track_down`, `grain_up`/`grain_down`,
//     `step_in`/`step_mode`/`t_reset`, `adc_en`, `needle_en`) on 5.0 V VDD / VSS
//   - Clocked externally at 8.000 MHz (divided /25 via u_icg_adc to 320.000 kHz gclk_adc ->
//     1.250 kHz 8-bit ADC refresh, and /250 via u_icg to 32.000 kHz gclk -> /4 = 8000.000 Hz audio)
//   - 24 dedicated per-pin pad-control outputs (`<name>_PD = 1'b1`, `<name>_PU = 1'b0`) for all
//     12 digital input pads (`clk` input_schmitt + 11x input_cmos), each driven by its own
//     `(* keep *)` `tieh`/`tiel` + `buf_4` pair so every output pin is electrically distinct
//     for Magic/Netgen LVS (zero pin-aliasing) with >10x pad-pin capacitance margin.

`default_nettype none

module MegaBytebeatChipathon (
`ifdef USE_POWER_PINS
    inout  wire       VDD,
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
    output wire       clk_PD,
    output wire       clk_PU,
    output wire       rst_n_PD,
    output wire       rst_n_PU,
    output wire       ena_PD,
    output wire       ena_PU,
    output wire       adc_en_PD,
    output wire       adc_en_PU,
    output wire       needle_en_PD,
    output wire       needle_en_PU,
    output wire       track_up_PD,
    output wire       track_up_PU,
    output wire       track_down_PD,
    output wire       track_down_PU,
    output wire       step_in_PD,
    output wire       step_in_PU,
    output wire       step_mode_PD,
    output wire       step_mode_PU,
    output wire       t_reset_PD,
    output wire       t_reset_PU,
    output wire       grain_up_PD,
    output wire       grain_up_PU,
    output wire       grain_down_PD,
    output wire       grain_down_PU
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

    // 24 dedicated per-pin pad-control drivers (12x PD=1 via tieh+buf_4, 12x PU=0 via tiel+buf_4).
    // Each pin has its own tie cell, kept intermediate net, and buf_4 driver to guarantee
    // electrically distinct top-level ports for Magic/Netgen LVS (zero pin-aliasing).
    (* keep *) wire tieh_clk_pd_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_clk_pd (.Z(tieh_clk_pd_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufh_clk_pd (.I(tieh_clk_pd_raw), .Z(clk_PD));
    (* keep *) wire tiel_clk_pu_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_clk_pu (.ZN(tiel_clk_pu_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufl_clk_pu (.I(tiel_clk_pu_raw), .Z(clk_PU));

    (* keep *) wire tieh_rst_n_pd_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_rst_n_pd (.Z(tieh_rst_n_pd_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufh_rst_n_pd (.I(tieh_rst_n_pd_raw), .Z(rst_n_PD));
    (* keep *) wire tiel_rst_n_pu_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_rst_n_pu (.ZN(tiel_rst_n_pu_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufl_rst_n_pu (.I(tiel_rst_n_pu_raw), .Z(rst_n_PU));

    (* keep *) wire tieh_ena_pd_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_ena_pd (.Z(tieh_ena_pd_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufh_ena_pd (.I(tieh_ena_pd_raw), .Z(ena_PD));
    (* keep *) wire tiel_ena_pu_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_ena_pu (.ZN(tiel_ena_pu_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufl_ena_pu (.I(tiel_ena_pu_raw), .Z(ena_PU));

    (* keep *) wire tieh_adc_en_pd_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_adc_en_pd (.Z(tieh_adc_en_pd_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufh_adc_en_pd (.I(tieh_adc_en_pd_raw), .Z(adc_en_PD));
    (* keep *) wire tiel_adc_en_pu_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_adc_en_pu (.ZN(tiel_adc_en_pu_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufl_adc_en_pu (.I(tiel_adc_en_pu_raw), .Z(adc_en_PU));

    (* keep *) wire tieh_needle_en_pd_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_needle_en_pd (.Z(tieh_needle_en_pd_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufh_needle_en_pd (.I(tieh_needle_en_pd_raw), .Z(needle_en_PD));
    (* keep *) wire tiel_needle_en_pu_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_needle_en_pu (.ZN(tiel_needle_en_pu_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufl_needle_en_pu (.I(tiel_needle_en_pu_raw), .Z(needle_en_PU));

    (* keep *) wire tieh_track_up_pd_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_track_up_pd (.Z(tieh_track_up_pd_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufh_track_up_pd (.I(tieh_track_up_pd_raw), .Z(track_up_PD));
    (* keep *) wire tiel_track_up_pu_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_track_up_pu (.ZN(tiel_track_up_pu_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufl_track_up_pu (.I(tiel_track_up_pu_raw), .Z(track_up_PU));

    (* keep *) wire tieh_track_down_pd_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_track_down_pd (.Z(tieh_track_down_pd_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufh_track_down_pd (.I(tieh_track_down_pd_raw), .Z(track_down_PD));
    (* keep *) wire tiel_track_down_pu_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_track_down_pu (.ZN(tiel_track_down_pu_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufl_track_down_pu (.I(tiel_track_down_pu_raw), .Z(track_down_PU));

    (* keep *) wire tieh_step_in_pd_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_step_in_pd (.Z(tieh_step_in_pd_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufh_step_in_pd (.I(tieh_step_in_pd_raw), .Z(step_in_PD));
    (* keep *) wire tiel_step_in_pu_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_step_in_pu (.ZN(tiel_step_in_pu_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufl_step_in_pu (.I(tiel_step_in_pu_raw), .Z(step_in_PU));

    (* keep *) wire tieh_step_mode_pd_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_step_mode_pd (.Z(tieh_step_mode_pd_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufh_step_mode_pd (.I(tieh_step_mode_pd_raw), .Z(step_mode_PD));
    (* keep *) wire tiel_step_mode_pu_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_step_mode_pu (.ZN(tiel_step_mode_pu_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufl_step_mode_pu (.I(tiel_step_mode_pu_raw), .Z(step_mode_PU));

    (* keep *) wire tieh_t_reset_pd_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_t_reset_pd (.Z(tieh_t_reset_pd_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufh_t_reset_pd (.I(tieh_t_reset_pd_raw), .Z(t_reset_PD));
    (* keep *) wire tiel_t_reset_pu_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_t_reset_pu (.ZN(tiel_t_reset_pu_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufl_t_reset_pu (.I(tiel_t_reset_pu_raw), .Z(t_reset_PU));

    (* keep *) wire tieh_grain_up_pd_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_grain_up_pd (.Z(tieh_grain_up_pd_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufh_grain_up_pd (.I(tieh_grain_up_pd_raw), .Z(grain_up_PD));
    (* keep *) wire tiel_grain_up_pu_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_grain_up_pu (.ZN(tiel_grain_up_pu_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufl_grain_up_pu (.I(tiel_grain_up_pu_raw), .Z(grain_up_PU));

    (* keep *) wire tieh_grain_down_pd_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_grain_down_pd (.Z(tieh_grain_down_pd_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufh_grain_down_pd (.I(tieh_grain_down_pd_raw), .Z(grain_down_PD));
    (* keep *) wire tiel_grain_down_pu_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_grain_down_pu (.ZN(tiel_grain_down_pu_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufl_grain_down_pu (.I(tiel_grain_down_pu_raw), .Z(grain_down_PU));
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

    assign clk_PD        = 1'b1;
    assign clk_PU        = 1'b0;
    assign rst_n_PD      = 1'b1;
    assign rst_n_PU      = 1'b0;
    assign ena_PD        = 1'b1;
    assign ena_PU        = 1'b0;
    assign adc_en_PD     = 1'b1;
    assign adc_en_PU     = 1'b0;
    assign needle_en_PD  = 1'b1;
    assign needle_en_PU  = 1'b0;
    assign track_up_PD   = 1'b1;
    assign track_up_PU   = 1'b0;
    assign track_down_PD = 1'b1;
    assign track_down_PU = 1'b0;
    assign step_in_PD    = 1'b1;
    assign step_in_PU    = 1'b0;
    assign step_mode_PD  = 1'b1;
    assign step_mode_PU  = 1'b0;
    assign t_reset_PD    = 1'b1;
    assign t_reset_PU    = 1'b0;
    assign grain_up_PD   = 1'b1;
    assign grain_up_PU   = 1'b0;
    assign grain_down_PD = 1'b1;
    assign grain_down_PU = 1'b0;
`endif

    wire eff_rst_n = rst_n_s1 & ena_s1;
    wire rst       = !eff_rst_n;
    wire analog_en = eff_rst_n;

    // 2-FF CDC synchronizers (`input_sync`, clocked on `gclk` = 32.000 kHz, tick_en=1) for all 9
    // async control inputs (zero dynamic switching when `ena == 0`):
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
