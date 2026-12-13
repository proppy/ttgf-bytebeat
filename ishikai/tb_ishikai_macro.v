// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Thin TB wrapper so `ua[3:0]` (4x 8b CV ADC) and `ua[5]` (1V/Oct Track Needle ADC) are driven
// cleanly without contending on `ua[4]` (1x 8b audio DAC out).

`default_nettype none
`timescale 1ns / 1ps

module ishikai_macro_tb (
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
    input  wire [4:0] ua_in,
    output wire       vdd_bb_hi_s,
    output wire       vss_lo_s
);
    wire [5:0] ua;
    assign ua[3:0] = ua_in[3:0];
    assign ua[5]   = ua_in[4];
`ifdef USE_POWER_PINS
    wire VDD_BB = 1'b1;
    wire VSS    = 1'b0;
`endif

    megabytebeat_macro u_dut (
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
    wire _unused = &{ua[4], 1'b0};

`ifdef SDF_ANNOTATE
    // SDF file existence and `(DELAYFILE` header are validated by `stuff/runner.py` before launch.
    string sdf_file;
    initial begin
        if (!$value$plusargs("sdf_file=%s", sdf_file)) begin
            $fatal(1, "SDF_ANNOTATE enabled but +sdf_file=<path> was not provided");
        end
        $display("SDF_ANNOTATE: loading %s into %m.u_dut", sdf_file);
        $sdf_annotate(sdf_file, u_dut);
    end
`endif
endmodule

`default_nettype wire
