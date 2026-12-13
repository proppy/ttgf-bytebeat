// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Lightweight mock `chip_top` instantiation wrapper used by `ishikai/test_chip_top_smoke.py`
// to verify drop-in `.vh`, `.nl.v`, and `.pnl.v` compilation with Verilator and Icarus Verilog.

`default_nettype none

module chip_top_smoke (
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
    megabytebeat_macro u_megabytebeat_macro (
`ifdef USE_POWER_PINS
        .VDD_BB     (VDD_BB),
        .VSS        (VSS),
`endif
        .clk        (clk),
        .rst_n      (rst_n),
        .ena        (ena),
        .adc_en     (adc_en),
        .needle_en  (needle_en),
        .track_up   (track_up),
        .track_down (track_down),
        .step_in    (step_in),
        .step_mode  (step_mode),
        .t_reset    (t_reset),
        .grain_up   (grain_up),
        .grain_down (grain_down),
        .ua         (ua),
        .vdd_bb_hi_s(vdd_bb_hi_s),
        .vss_lo_s   (vss_lo_s)
    );
endmodule

`default_nettype wire
