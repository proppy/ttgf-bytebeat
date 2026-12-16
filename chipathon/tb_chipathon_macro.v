// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Thin TB wrapper so `ua[4:0]` (4x 8b CV ADC + 1V/Oct Track Needle ADC on `ua[4]`) are driven
// cleanly without contending on `ua[5]` (1x 8b audio DAC out).

`default_nettype none
`timescale 1ns / 1ps

module chipathon_macro_tb (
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
    wire [5:0] ua;
    assign ua[4:0] = ua_in[4:0];
`ifdef USE_POWER_PINS
    wire VDD = 1'b1;
    wire VSS = 1'b0;
`endif

    MegaBytebeatChipathon u_dut (
`ifdef USE_POWER_PINS
        .VDD          (VDD),
        .VSS          (VSS),
`endif
        .clk          (clk),
        .rst_n        (rst_n),
        .ena          (ena),
        .adc_en       (adc_en),
        .needle_en    (needle_en),
        .track_up     (track_up),
        .track_down   (track_down),
        .step_in      (step_in),
        .step_mode    (step_mode),
        .t_reset      (t_reset),
        .grain_up     (grain_up),
        .grain_down   (grain_down),
        .ua           (ua),
        .clk_PD       (clk_PD),
        .clk_PU       (clk_PU),
        .rst_n_PD     (rst_n_PD),
        .rst_n_PU     (rst_n_PU),
        .ena_PD       (ena_PD),
        .ena_PU       (ena_PU),
        .adc_en_PD    (adc_en_PD),
        .adc_en_PU    (adc_en_PU),
        .needle_en_PD (needle_en_PD),
        .needle_en_PU (needle_en_PU),
        .track_up_PD  (track_up_PD),
        .track_up_PU  (track_up_PU),
        .track_down_PD(track_down_PD),
        .track_down_PU(track_down_PU),
        .step_in_PD   (step_in_PD),
        .step_in_PU   (step_in_PU),
        .step_mode_PD (step_mode_PD),
        .step_mode_PU (step_mode_PU),
        .t_reset_PD   (t_reset_PD),
        .t_reset_PU   (t_reset_PU),
        .grain_up_PD  (grain_up_PD),
        .grain_up_PU  (grain_up_PU),
        .grain_down_PD(grain_down_PD),
        .grain_down_PU(grain_down_PU)
    );
    wire _unused = &{ua[5], 1'b0};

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
