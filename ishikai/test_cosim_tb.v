// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Thin Verilator d_cosim testbench wrapper around the 19-pad ISHI-KAI macro
// (`ishikai/megabytebeat_macro.sv`) for closed-loop Eurorack SPICE co-simulation
// (`ishikai/test_cosim.spice`, `test_cosim_clkdiv.spice`, `test_cosim_xpad_clk.spice`).
// Feeds the 5x 8-bit SPICE ADC comparators into `ua[3:0]` (CV a..d) and `ua[5]`
// (1V/Oct Track Needle), taps the real XLS ramp steps (`adc8_step_cv`, `adc8_step_needle`)
// and 1x 8-bit DAC code (`dac_d_0`) out to SPICE, and exposes passive probes for pytest.

`default_nettype none

module test_cosim_tb (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       ena,
    input  wire       bpm_in,
    input  wire       adc_en,
    input  wire       needle_en,
    input  wire       track_up,
    input  wire       track_down,
    input  wire       cmp8_0,
    input  wire       cmp8_1,
    input  wire       cmp8_2,
    input  wire       cmp8_3,
    input  wire       cmp8_4,
    output wire [7:0] adc8_step_cv,
    output wire [7:0] adc8_step_needle,
    output wire       dbg_sample_tick,
    output wire [7:0] dbg_p0,
    output wire [7:0] dbg_p1,
    output wire [7:0] dbg_p2,
    output wire [7:0] dbg_p3,
    output wire [7:0] dbg_needle,
    output wire [7:0] dac_d_0,
    output wire       dbg_gclk,
    output wire       dbg_gclk_adc
);
    // Instantiate the real 5x 8b ADC + 1x 8b DAC 19-pad ISHI-KAI macro
    // (`ishikai/megabytebeat_macro.sv`), driving SPICE comparator outputs onto
    // `ua[3:0]` (CV a..d) and `ua[5]` (1V/Oct Track Needle).
    wire [5:0] ua;
    wire       vdd_bb_hi_s, vss_lo_s;
    assign ua[3:0] = {cmp8_3, cmp8_2, cmp8_1, cmp8_0};
    assign ua[5]   = cmp8_4;

    megabytebeat_macro u_dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .ena        (ena),
        .step_in    (bpm_in),
        .step_mode  (1'b0),
        .t_reset    (1'b0),
        .grain_up   (1'b0),
        .grain_down (1'b0),
        .adc_en     (adc_en),
        .needle_en  (needle_en),
        .track_up   (track_up),
        .track_down (track_down),
        .ua         (ua),
        .vdd_bb_hi_s(vdd_bb_hi_s),
        .vss_lo_s   (vss_lo_s)
    );
    wire _unused_macro = &{ua[4], vdd_bb_hi_s, vss_lo_s, 1'b0};

    // Tap the real XLS 8-bit ramp-ADC steps and South DAC `.d` port directly
    // (instance paths auto-discovered by test_ishikai_ngspice.py via stuff/chip.py).
    assign adc8_step_cv     = `COSIM_ADC8_0_INST.step;
    assign adc8_step_needle = `COSIM_ADC8_4_INST.step;
    assign dac_d_0          = `COSIM_DAC0_INST.d;

    // 4-tick audio frame strobe aligned 1:1 with MegaBytebeatIshikai `tick_phase` wrap (3 -> 0).
    reg [1:0] tick_cnt = 2'd0;
    reg       tick_r   = 1'b0;
    always @(posedge u_dut.gclk) begin
        if (u_dut.rst) begin
            tick_cnt <= 2'd0;
            tick_r   <= 1'b0;
        end else begin
            tick_cnt <= tick_cnt + 2'd1;
            tick_r   <= (tick_cnt == 2'b11);
        end
    end

    assign dbg_sample_tick = tick_r;
    assign dbg_p0          = u_dut.params_8b[7:0];
    assign dbg_p1          = u_dut.params_8b[15:8];
    assign dbg_p2          = u_dut.params_8b[23:16];
    assign dbg_p3          = u_dut.params_8b[31:24];
    assign dbg_needle      = u_dut.params_8b[39:32];
    assign dbg_gclk        = u_dut.gclk;
    assign dbg_gclk_adc    = u_dut.gclk_adc;
endmodule

`default_nettype wire
