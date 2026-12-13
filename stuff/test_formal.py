# Copyright 2025-2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0

"""Unit and Kepler Formal LEC/SEC tests for ``stuff.formal``."""

from __future__ import annotations

import os
from pathlib import Path
import time

import pytest

from stuff import formal

# Minimal GF180MCU-schema Liberty library for fast, PDK-independent Kepler Formal tests.
MOCK_STDCELL_LIB = """\
library(mock_gf180mcu) {
  delay_model : table_lookup;
  cell(gf180mcu_fd_sc_mcu7t5v0__inv_1) {
    pin(I) { direction : input; }
    pin(ZN) { direction : output; function : "!I"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__buf_1) {
    pin(I) { direction : input; }
    pin(Z) { direction : output; function : "I"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__buf_4) {
    pin(I) { direction : input; }
    pin(Z) { direction : output; function : "I"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__clkbuf_4) {
    pin(I) { direction : input; }
    pin(Z) { direction : output; function : "I"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__and2_1) {
    pin(A1) { direction : input; }
    pin(A2) { direction : input; }
    pin(Z) { direction : output; function : "(A1 & A2)"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__or2_1) {
    pin(A1) { direction : input; }
    pin(A2) { direction : input; }
    pin(Z) { direction : output; function : "(A1 | A2)"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__xor2_1) {
    pin(A1) { direction : input; }
    pin(A2) { direction : input; }
    pin(Z) { direction : output; function : "(A1 ^ A2)"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__nand2_1) {
    pin(A1) { direction : input; }
    pin(A2) { direction : input; }
    pin(ZN) { direction : output; function : "!(A1 & A2)"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__nor2_1) {
    pin(A1) { direction : input; }
    pin(A2) { direction : input; }
    pin(ZN) { direction : output; function : "!(A1 | A2)"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__tiel) {
    pin(ZN) { direction : output; function : "0"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__tieh) {
    pin(Z) { direction : output; function : "1"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__dffq_1) {
    ff("IQ", "IQN") {
      clocked_on : "CLK";
      next_state : "D";
    }
    pin(CLK) { direction : input; clock : true; }
    pin(D) { direction : input; }
    pin(Q) { direction : output; function : "IQ"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__dffq_2) {
    ff("IQ", "IQN") {
      clocked_on : "CLK";
      next_state : "D";
    }
    pin(CLK) { direction : input; clock : true; }
    pin(D) { direction : input; }
    pin(Q) { direction : output; function : "IQ"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__latq_1) {
    latch("IQ", "IQN") {
      enable : "E";
      data_in : "D";
    }
    pin(E) { direction : input; }
    pin(D) { direction : input; }
    pin(Q) { direction : output; function : "IQ"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__icgtp_2) {
    statetable("CLK E TE", "IQ2 IQN2") {
      table : "L L L : - - : L H, L H - : - - : H L, L - H : - - : H L, H - - : - - : N N";
    }
    pin(CLK) { direction : input; clock : true; }
    pin(E) { direction : input; }
    pin(TE) { direction : input; }
    pin(Q) { direction : output; state_function : "(CLK & IQ2)"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__icgtp_4) {
    statetable("CLK E TE", "IQ2 IQN2") {
      table : "L L L : - - : L H, L H - : - - : H L, L - H : - - : H L, H - - : - - : N N";
    }
    pin(CLK) { direction : input; clock : true; }
    pin(E) { direction : input; }
    pin(TE) { direction : input; }
    pin(Q) { direction : output; state_function : "(CLK & IQ2)"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__fill_1) {
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__endcap) {
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__antenna) {
    pin(I) { direction : input; }
  }
}
"""

MOCK_MACRO_LIB = """\
library(mock_r2r_macros) {
  delay_model : table_lookup;
  type(bus4) {
    base_type : array;
    data_type : bit;
    bit_width : 4;
    bit_from : 3;
    bit_to : 0;
    downto : true;
  }
  cell(sc_adc_ramp_1ch_4b) {
    bus(step) { bus_type : bus4; direction : input; }
    pin(adc_in) { direction : input; }
    pin(cmp) { direction : output; }
  }
  cell(r2r_ladder_8bit) {
    pin(term) { direction : input; }
    bus(in) { bus_type : bus4; direction : input; }
    pin(out) { direction : output; }
  }
}
"""

POSTSYNTH_MIXED_V = """\
module mixed_top (clk, en, a, b, y, hi, ua);
  input clk;
  input en;
  input a;
  input b;
  output y;
  output hi;
  inout [7:0] ua;

  wire gclk, comb, q0, q1, vsum;

  gf180mcu_fd_sc_mcu7t5v0__icgtp_4 u_icg (.CLK(clk), .E(en), .TE(1'b0), .Q(gclk));
  gf180mcu_fd_sc_mcu7t5v0__and2_1 u_and (.A1(a), .A2(b), .Z(comb));
  gf180mcu_fd_sc_mcu7t5v0__dffq_1 _100_ (.CLK(gclk), .D(comb), .Q(q0));
  gf180mcu_fd_sc_mcu7t5v0__dffq_1 _101_ (.CLK(clk), .D(vsum), .Q(q1));

  sc_adc_ramp_1ch_4b u_adc_4b (
    .step({q0, q0, a, b}),
    .adc_in(ua[0]),
    .cmp(vsum)
  );
  r2r_ladder_8bit u_dac_r2r (
    .term(1'b0),
    .in({q1, q0, a, b}),
    .out(ua[4])
  );

  assign y = q1;
  assign hi = 1'b1;
endmodule
"""

POSTPNR_MIXED_PNL_V = """\
module mixed_top (clk, en, a, b, y, hi, VDD_BB, VSS, ua);
  input clk;
  input en;
  input a;
  input b;
  output y;
  output hi;
  inout VDD_BB;
  inout VSS;
  inout [7:0] ua;

  wire clk_cts, gclk, comb, comb_buf, q0, q1, vsum, t0, t1;

  gf180mcu_fd_sc_mcu7t5v0__clkbuf_4 u_cts (.I(clk), .Z(clk_cts), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__tiel u_tiel (.ZN(t0), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__tieh u_tieh (.Z(t1), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__icgtp_2 u_icg (.CLK(clk_cts), .E(en), .TE(t0), .Q(gclk), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__and2_1 u_and (.A1(a), .A2(b), .Z(comb), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__buf_4 u_rep (.I(comb), .Z(comb_buf), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__dffq_2 _100_ (.CLK(gclk), .D(comb_buf), .Q(q0), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__dffq_1 _101_ (.CLK(clk_cts), .D(vsum), .Q(q1), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__buf_1 u_out_y (.I(q1), .Z(y), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__buf_1 u_out_hi (.I(t1), .Z(hi), .VDD(VDD_BB), .VSS(VSS));

  gf180mcu_fd_sc_mcu7t5v0__fill_1 FILL_0 (.VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__endcap ENDCAP_0 (.VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__antenna ANT_0 (.I(comb), .VDD(VDD_BB), .VSS(VSS));

  sc_adc_ramp_1ch_4b u_adc_4b (
    .step({q0, q0, a, b}),
    .adc_in(ua[0]),
    .cmp(vsum),
    .VDD(VDD_BB),
    .VSS(VSS)
  );
  r2r_ladder_8bit u_dac_r2r (
    .term(t0),
    .in({q1, q0, a, b}),
    .out(ua[4])
  );
endmodule
"""


def _write_mock_libs(tmp_path: Path) -> tuple[Path, Path]:
    pdk = tmp_path / "mock_stdcell.lib"
    mac = tmp_path / "mock_macros.lib"
    pdk.write_text(MOCK_STDCELL_LIB)
    mac.write_text(MOCK_MACRO_LIB)
    return pdk, mac


def test_strip_pg_verilog_removes_ports_and_connections() -> None:
    stripped = formal.strip_pg_verilog(POSTPNR_MIXED_PNL_V)
    assert "VDD_BB" not in stripped
    assert "VSS" not in stripped
    assert ".VDD(" not in stripped
    assert ".VSS(" not in stripped
    assert "module mixed_top (clk, en, a, b, y, hi, ua);" in stripped
    assert "gf180mcu_fd_sc_mcu7t5v0__fill_1 FILL_0 ();" in stripped


def test_strip_liberty_cells_preserves_neighbors() -> None:
    stripped = formal.strip_liberty_cells(MOCK_STDCELL_LIB, {"gf180mcu_fd_sc_mcu7t5v0__icgtp_4"})
    assert "icgtp_4" not in stripped
    assert "icgtp_2" in stripped
    assert "latq_1" in stripped
    assert "fill_1" in stripped


def test_find_postsynth_netlist_picks_newest_run(tmp_path: Path) -> None:
    older = tmp_path / "RUN_2026-01-01_00-00-00" / "06-yosys-synthesis" / "top.nl.v"
    newer = tmp_path / "RUN_2026-01-02_00-00-00" / "05-yosys-synthesis" / "top.nl.v"
    older.parent.mkdir(parents=True)
    newer.parent.mkdir(parents=True)
    older.write_text("module top; endmodule\n")
    newer.write_text("module top; endmodule\n")
    now = time.time()
    os.utime(older, (now - 100, now - 100))
    os.utime(newer, (now, now))
    assert formal.find_postsynth_netlist(tmp_path, "top") == newer.resolve()


def test_gate_lec_mixed_signal_equiv_and_nonvacuous(tmp_path: Path) -> None:
    pdk, mac = _write_mock_libs(tmp_path)
    ref = tmp_path / "mixed_top.postsynth.nl.v"
    impl = tmp_path / "mixed_top.pnl.v"
    mutated = tmp_path / "mixed_top.mutated.pnl.v"
    ref.write_text(POSTSYNTH_MIXED_V)
    impl.write_text(POSTPNR_MIXED_PNL_V)
    mutated.write_text(
        POSTPNR_MIXED_PNL_V.replace(
            "gf180mcu_fd_sc_mcu7t5v0__and2_1 u_and",
            "gf180mcu_fd_sc_mcu7t5v0__or2_1 u_and",
        )
    )

    res_ok = formal.verify_gate_lec(
        ref,
        impl,
        pdk,
        macro_libs=[mac],
        ua_in_bits=(0,),
        ua_out_bits=(4,),
        expected_boundaries=2,
        min_dffs=2,
    )
    assert res_ok.equivalent is True
    assert res_ok.status == "EQUIVALENT"
    assert res_ok.boundary_count == 2
    assert res_ok.dff_count == 2
    assert res_ok.removed_physical_cells == (0, 3)

    # Non-vacuity: flipping one gate (and2_1 -> or2_1) MUST fail LEC.
    res_bad = formal.verify_gate_lec(
        ref,
        mutated,
        pdk,
        macro_libs=[mac],
        ua_in_bits=(0,),
        ua_out_bits=(4,),
        expected_boundaries=2,
        min_dffs=2,
    )
    assert res_bad.equivalent is False
    assert res_bad.status == "DIFFERENT"


def test_gate_lec_cross_synth_dff_qnet_alignment(tmp_path: Path) -> None:
    pdk, mac = _write_mock_libs(tmp_path)
    ref = tmp_path / "ref.nl.v"
    impl = tmp_path / "impl.pnl.v"
    ref.write_text(POSTSYNTH_MIXED_V)
    impl.write_text(POSTPNR_MIXED_PNL_V.replace("_100_", "_900_").replace("_101_", "_901_"))

    res = formal.verify_gate_lec(
        ref,
        impl,
        pdk,
        macro_libs=[mac],
        ua_in_bits=(0,),
        ua_out_bits=(4,),
        expected_boundaries=2,
        min_dffs=2,
    )
    assert res.equivalent is True
    assert res.dff_count == 2


def test_gate_lec_rejects_missing_boundary(tmp_path: Path) -> None:
    pdk, mac = _write_mock_libs(tmp_path)
    ref = tmp_path / "ref.nl.v"
    impl = tmp_path / "impl.nl.v"
    ref.write_text(POSTSYNTH_MIXED_V)
    # Remove DAC boundary in impl
    impl.write_text(
        POSTSYNTH_MIXED_V.replace(
            "r2r_ladder_8bit u_dac_r2r (\n    .term(1'b0),\n    .in({q1, q0, a, b}),\n    .out(ua[4])\n  );",
            "assign ua[4] = q1;",
        )
    )
    with pytest.raises(ValueError, match="Passive boundary mismatch"):
        formal.verify_gate_lec(
            ref,
            impl,
            pdk,
            macro_libs=[mac],
            ua_in_bits=(0,),
            ua_out_bits=(4,),
        )


def test_icgtp_structural_model_sec_equiv(tmp_path: Path) -> None:
    pdk, _ = _write_mock_libs(tmp_path)
    rtl = tmp_path / "icg_ref.sv"
    rtl.write_text(
        "module icg_wrap (input logic clk, input logic en, input logic d, output logic q);\n"
        "  always_ff @(posedge clk) if (en) q <= d;\n"
        "endmodule\n"
    )
    gate = tmp_path / "icg_gate.nl.v"
    gate.write_text(
        "module icg_wrap (input clk, input en, input d, output q);\n"
        "  wire gclk;\n"
        "  gf180mcu_fd_sc_mcu7t5v0__icgtp_4 u_icg (.CLK(clk), .E(en), .TE(1'b0), .Q(gclk));\n"
        "  gf180mcu_fd_sc_mcu7t5v0__dffq_1 u_ff (.CLK(gclk), .D(d), .Q(q));\n"
        "endmodule\n"
    )
    res_ok = formal.verify_rtl_sec([rtl], "icg_wrap", pdk, gate_netlist=gate)
    assert res_ok.equivalent is True
    assert res_ok.proven_outputs == 1
    assert res_ok.total_outputs == 1

    # Non-vacuity: inverting enable must fail SEC.
    gate_bad = tmp_path / "icg_gate_bad.nl.v"
    gate_bad.write_text(
        "module icg_wrap (input clk, input en, input d, output q);\n"
        "  wire en_n, gclk;\n"
        "  gf180mcu_fd_sc_mcu7t5v0__inv_1 u_inv (.I(en), .ZN(en_n));\n"
        "  gf180mcu_fd_sc_mcu7t5v0__icgtp_4 u_icg (.CLK(clk), .E(en_n), .TE(1'b0), .Q(gclk));\n"
        "  gf180mcu_fd_sc_mcu7t5v0__dffq_1 u_ff (.CLK(gclk), .D(d), .Q(q));\n"
        "endmodule\n"
    )
    res_bad = formal.verify_rtl_sec([rtl], "icg_wrap", pdk, gate_netlist=gate_bad)
    assert res_bad.equivalent is False
    assert res_bad.status == "DIFFERENT"


def test_rtl_sec_input_sync_equiv_and_nonvacuous(tmp_path: Path) -> None:
    pdk, _ = _write_mock_libs(tmp_path)
    repo_root = Path(__file__).resolve().parent.parent
    rtl = repo_root / "stuff" / "input_sync.v"
    synth = formal.synthesize_for_sec([rtl], "input_sync", pdk, tmp_path / "input_sync.nl.v")

    res_ok = formal.verify_rtl_sec(
        [rtl],
        "input_sync",
        pdk,
        gate_netlist=synth,
        reset_ports=[("rst", True)],
        reset_cycles=2,
    )
    assert res_ok.equivalent is True
    assert res_ok.total_outputs == 3
    assert res_ok.proven_outputs == 3

    # Non-vacuity: corrupt one combinational gate in the synthesized netlist.
    nl_text = synth.read_text()
    mutated = tmp_path / "input_sync_bad.nl.v"
    if "__and2_1" in nl_text:
        mutated.write_text(nl_text.replace("__and2_1", "__or2_1", 1))
    elif "__nand2_1" in nl_text:
        mutated.write_text(nl_text.replace("__nand2_1", "__nor2_1", 1))
    elif "__nor2_1" in nl_text:
        mutated.write_text(nl_text.replace("__nor2_1", "__nand2_1", 1))
    else:
        mutated.write_text(nl_text.replace("__inv_1", "__buf_1", 1))
    assert mutated.read_text() != nl_text

    res_bad = formal.verify_rtl_sec(
        [rtl],
        "input_sync",
        pdk,
        gate_netlist=mutated,
        reset_ports=[("rst", True)],
        reset_cycles=2,
    )
    assert res_bad.equivalent is False
    assert res_bad.status == "DIFFERENT"


def test_cli_lec_exit_codes_and_summary(tmp_path: Path) -> None:
    pdk, mac = _write_mock_libs(tmp_path)
    ref = tmp_path / "ref.nl.v"
    impl = tmp_path / "impl.pnl.v"
    bad = tmp_path / "bad.pnl.v"
    summary = tmp_path / "summary.md"
    ref.write_text(POSTSYNTH_MIXED_V)
    impl.write_text(POSTPNR_MIXED_PNL_V)
    bad.write_text(POSTPNR_MIXED_PNL_V.replace("__and2_1 u_and", "__or2_1 u_and"))

    rc_ok = formal.main(
        [
            "lec",
            "--top",
            "mixed_top",
            "--ref",
            str(ref),
            "--impl",
            str(impl),
            "--pdk-lib",
            str(pdk),
            "--macro-lib",
            str(mac),
            "--ua-in",
            "0",
            "--ua-out",
            "4",
            "--expected-boundaries",
            "2",
            "--min-dffs",
            "2",
            "--summary-file",
            str(summary),
        ]
    )
    assert rc_ok == 0
    summary_text = summary.read_text()
    assert "EQUIVALENT" in summary_text
    assert "mixed_top" in summary_text

    rc_bad = formal.main(
        [
            "lec",
            "--top",
            "mixed_top",
            "--ref",
            str(ref),
            "--impl",
            str(bad),
            "--pdk-lib",
            str(pdk),
            "--macro-lib",
            str(mac),
            "--ua-in",
            "0",
            "--ua-out",
            "4",
            "--expected-boundaries",
            "2",
            "--min-dffs",
            "2",
        ]
    )
    assert rc_bad == 1


def test_target_min_dffs_floors_and_sec_param_override(tmp_path: Path) -> None:
    """Verify hardened production `min_dffs` floors (100 TT / 350 ISHI-KAI) and `--param` SEC."""
    assert formal.TARGETS["tinytapeout"].min_dffs >= 100
    assert formal.TARGETS["ishikai"].min_dffs >= 350

    pdk, _ = _write_mock_libs(tmp_path)
    repo_root = Path(__file__).resolve().parent.parent
    rtl = repo_root / "stuff" / "input_sync.v"
    res = formal.verify_rtl_sec(
        [rtl],
        "input_sync",
        pdk,
        params=[("PULSE_STRETCH", "0")],
        reset_ports=[("rst", True)],
        reset_cycles=2,
    )
    assert res.equivalent is True
    assert res.total_outputs == 3
    assert res.proven_outputs == 3

    res_sre = formal.verify_rtl_sec(
        [rtl],
        "input_sync",
        pdk,
        params=[("PULSE_STRETCH", "1"), ("SUPPRESS_RESET_EDGE", "1")],
        reset_ports=[("rst", True)],
        reset_cycles=2,
    )
    assert res_sre.equivalent is True
    assert res_sre.total_outputs == 3
    assert res_sre.proven_outputs == 3


def test_sanitize_xls_priority_sel_exhaustive_and_nonvacuous() -> None:
    verilog_psel = """\
module m;
  function automatic [7:0] priority_sel_8b_2way (input reg [1:0] sel, input reg [7:0] case0, input reg [7:0] case1, input reg [7:0] default_value);
    begin
      casez (sel)
        2'b?1: begin
          priority_sel_8b_2way = case0;
        end
        2'b10: begin
          priority_sel_8b_2way = case1;
        end
        2'b00: begin
          priority_sel_8b_2way = default_value;
        end
        default: begin
          // Propagate X
          priority_sel_8b_2way = 8'dx;
        end
      endcase
    end
  endfunction
endmodule
"""
    clean_v, cnt_v = formal.sanitize_xls_priority_sel(verilog_psel)
    assert cnt_v == 1
    assert "8'dx" not in clean_v
    assert "priority_sel_8b_2way = default_value;" in clean_v

    sv_psel = """\
module m;
  function automatic [7:0] priority_sel_8b_3way (input reg [2:0] sel, input reg [7:0] case0, input reg [7:0] case1, input reg [7:0] case2, input reg [7:0] default_value);
    begin
      unique casez (sel)
        3'b??1: begin
          priority_sel_8b_3way = case0;
        end
        3'b?10: begin
          priority_sel_8b_3way = case1;
        end
        3'b100: begin
          priority_sel_8b_3way = case2;
        end
        3'b000: begin
          priority_sel_8b_3way = default_value;
        end
        default: begin
          // Propagate X
          priority_sel_8b_3way = 'X;
        end
      endcase
    end
  endfunction
endmodule
"""
    clean_sv, cnt_sv = formal.sanitize_xls_priority_sel(sv_psel)
    assert cnt_sv == 1
    assert "unique casez" not in clean_sv
    assert "'X" not in clean_sv
    assert "priority_sel_8b_3way = default_value;" in clean_sv

    # Non-vacuity: missing 3'b100 leaves 2-state value 3'b100 uncovered -> MUST NOT rewrite!
    incomplete_psel = sv_psel.replace(
        "3'b100: begin\n          priority_sel_8b_3way = case2;\n        end\n        ", ""
    )
    untouched, cnt_bad = formal.sanitize_xls_priority_sel(incomplete_psel)
    assert cnt_bad == 0
    assert untouched == incomplete_psel


def test_flatten_const_indexed_reg_arrays_and_guards() -> None:
    const_indexed = """\
module arr_ok(input wire clk, input wire [7:0] d, output wire [7:0] y);
  reg [7:0] ____adc_4[0:3];
  always @(posedge clk) begin
    ____adc_4[0] <= d;
    ____adc_4[2'h1] <= ____adc_4[0];
    ____adc_4[2'h2] <= ____adc_4[2'h1];
    ____adc_4[2'h3] <= ____adc_4[2'h2];
  end
  assign y = ____adc_4[2'h3];
endmodule
"""
    flat, cnt = formal.flatten_const_indexed_reg_arrays(const_indexed)
    assert cnt == 1
    assert "reg [7:0] ____adc_4__0;" in flat
    assert "reg [7:0] ____adc_4__3;" in flat
    assert "____adc_4[2'h3]" not in flat
    assert "assign y = ____adc_4__3;" in flat

    # Dynamic index or whole-array assignment must NOT be flattened.
    dynamic_indexed = """\
module arr_dyn(input wire clk, input wire [1:0] idx, input wire [7:0] d, output wire [7:0] y);
  reg [7:0] mem[0:3];
  always @(posedge clk) mem[idx] <= d;
  assign y = mem[0];
endmodule
"""
    untouched_dyn, cnt_dyn = formal.flatten_const_indexed_reg_arrays(dynamic_indexed)
    assert cnt_dyn == 0
    assert untouched_dyn == dynamic_indexed

    whole_array = """\
module arr_whole(input wire clk, input wire [3:0] init_v[4]);
  reg [3:0] vals[4];
  always @(posedge clk) vals <= init_v;
endmodule
"""
    untouched_whole, cnt_whole = formal.flatten_const_indexed_reg_arrays(whole_array)
    assert cnt_whole == 0
    assert untouched_whole == whole_array


def test_rtl_sec_xls_priority_sel_equiv_and_nonvacuous(tmp_path: Path) -> None:
    pdk, _ = _write_mock_libs(tmp_path)
    rtl = tmp_path / "psel_seq.sv"
    rtl.write_text(
        """\
module psel_seq (
  input wire clk,
  input wire reset,
  input wire [2:0] sel,
  input wire [2:0] a,
  input wire [2:0] b,
  input wire [2:0] c,
  input wire [2:0] d,
  output reg [2:0] q
);
  function automatic [2:0] priority_sel_3b_3way (input reg [2:0] sel, input reg [2:0] case0, input reg [2:0] case1, input reg [2:0] case2, input reg [2:0] default_value);
    begin
      unique casez (sel)
        3'b??1: begin
          priority_sel_3b_3way = case0;
        end
        3'b?10: begin
          priority_sel_3b_3way = case1;
        end
        3'b100: begin
          priority_sel_3b_3way = case2;
        end
        3'b000: begin
          priority_sel_3b_3way = default_value;
        end
        default: begin
          // Propagate X
          priority_sel_3b_3way = 'X;
        end
      endcase
    end
  endfunction
  wire [2:0] nxt = priority_sel_3b_3way(sel, a, b, c, d);
  always @(posedge clk) begin
    if (reset) q <= 3'd0;
    else q <= nxt;
  end
endmodule
"""
    )
    nl = formal.synthesize_for_sec([rtl], "psel_seq", pdk, tmp_path / "psel_seq.nl.v")
    res_ok = formal.verify_rtl_sec(
        [rtl],
        "psel_seq",
        pdk,
        gate_netlist=nl,
        reset_ports=[("reset", True)],
        reset_cycles=2,
    )
    assert res_ok.equivalent is True
    assert res_ok.proven_outputs == 3
    assert res_ok.total_outputs == 3

    # Non-vacuity: mutate one gate in the synthesized netlist.
    nl_text = nl.read_text()
    bad_nl = tmp_path / "psel_seq_bad.nl.v"
    for src_cell, dst_cell in (
        ("__and2_1", "__or2_1"),
        ("__nand2_1", "__nor2_1"),
        ("__nor2_1", "__nand2_1"),
        ("__or2_1", "__and2_1"),
        ("__inv_1", "__buf_1"),
    ):
        if src_cell in nl_text:
            bad_nl.write_text(nl_text.replace(src_cell, dst_cell, 1))
            break
    assert bad_nl.exists() and bad_nl.read_text() != nl_text
    res_bad = formal.verify_rtl_sec(
        [rtl],
        "psel_seq",
        pdk,
        gate_netlist=bad_nl,
        reset_ports=[("reset", True)],
        reset_cycles=2,
    )
    assert res_bad.equivalent is False
    assert res_bad.status == "DIFFERENT"


def test_rtl_sec_gate_netlist_pnl_pg_stripping(tmp_path: Path) -> None:
    """Verify `--gate-netlist` SEC strips PG pins and physical cells from post-PnR `.pnl.v`."""
    pdk, _ = _write_mock_libs(tmp_path)
    rtl = tmp_path / "sync_bit.v"
    rtl.write_text(
        """\
module sync_bit (input wire clk, input wire rst, input wire d, output reg q);
  always @(posedge clk) begin
    if (rst) q <= 1'b0;
    else q <= d;
  end
endmodule
"""
    )
    pnl = tmp_path / "sync_bit.pnl.v"
    pnl.write_text(
        """\
module sync_bit (
  inout VDD_BB,
  inout VSS,
  input clk,
  input rst,
  input d,
  output q
);
  wire rst_n, d_gated;
  gf180mcu_fd_sc_mcu7t5v0__inv_1 u_inv (.I(rst), .ZN(rst_n), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__and2_1 u_and (.A1(d), .A2(rst_n), .Z(d_gated), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__dffq_1 u_ff (.CLK(clk), .D(d_gated), .Q(q), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__fill_1 u_fill (.VDD(VDD_BB), .VSS(VSS));
endmodule
"""
    )
    res_ok = formal.verify_rtl_sec(
        [rtl],
        "sync_bit",
        pdk,
        gate_netlist=pnl,
        reset_ports=[("rst", True)],
        reset_cycles=2,
    )
    assert res_ok.equivalent is True
    assert res_ok.proven_outputs == 1
    assert res_ok.total_outputs == 1

    pnl_bad = tmp_path / "sync_bit_bad.pnl.v"
    pnl_bad.write_text(pnl.read_text().replace("__and2_1 u_and", "__or2_1 u_and"))
    res_bad = formal.verify_rtl_sec(
        [rtl],
        "sync_bit",
        pdk,
        gate_netlist=pnl_bad,
        reset_ports=[("rst", True)],
        reset_cycles=2,
    )
    assert res_bad.equivalent is False
    assert res_bad.status == "DIFFERENT"


def test_rtl_sec_dff_aligned_with_boundaries_and_nonvacuous(tmp_path: Path) -> None:
    """Verify DFF-aligned RTL-to-Gate induction on XLS-style reg-array FSM + analog boundary."""
    pdk, mac = _write_mock_libs(tmp_path)
    stub = tmp_path / "sc_adc_ramp_1ch_4b.v"
    stub.write_text(
        """\
(* blackbox, keep *)
module sc_adc_ramp_1ch_4b (
  input wire [3:0] step,
  input wire adc_in,
  output wire cmp
);
endmodule
"""
    )
    rtl = tmp_path / "mini_ramp.v"
    rtl.write_text(
        """\
module mini_ramp (
  input wire clk,
  input wire reset,
  input wire en,
  input wire adc_in,
  output wire [7:0] packed_out
);
  function automatic [3:0] priority_sel_4b_2way (input reg [1:0] sel, input reg [3:0] case0, input reg [3:0] case1, input reg [3:0] default_value);
    begin
      casez (sel)
        2'b?1: begin
          priority_sel_4b_2way = case0;
        end
        2'b10: begin
          priority_sel_4b_2way = case1;
        end
        2'b00: begin
          priority_sel_4b_2way = default_value;
        end
        default: begin
          // Propagate X
          priority_sel_4b_2way = 4'dx;
        end
      endcase
    end
  endfunction
  reg [3:0] cnt;
  reg [3:0] vals[0:1];
  wire cmp_w;
  wire [3:0] step_eff = en ? cnt : 4'hf;
  sc_adc_ramp_1ch_4b u_adc0 (.step(step_eff), .adc_in(adc_in), .cmp(cmp_w));
  wire [3:0] nxt0 = priority_sel_4b_2way({cmp_w, !en}, 4'h0, cnt, vals[0]);
  wire [3:0] nxt1 = en ? vals[0] : 4'h0;
  always @(posedge clk) begin
    if (reset) begin
      cnt <= 4'h0;
      vals[0] <= 4'h0;
      vals[1] <= 4'h0;
    end else begin
      cnt <= en ? (cnt + 4'h1) : 4'h0;
      vals[0] <= nxt0;
      vals[1] <= nxt1;
    end
  end
  assign packed_out = {vals[1], vals[0]};
endmodule
"""
    )
    nl = formal.synthesize_for_sec([stub, rtl], "mini_ramp", pdk, tmp_path / "mini_ramp.nl.v")
    res_ok = formal.verify_rtl_sec(
        [stub, rtl],
        "mini_ramp",
        pdk,
        gate_netlist=nl,
        macro_libs=[mac],
        dff_aligned=True,
    )
    assert res_ok.equivalent is True
    assert res_ok.method == "dff-lec"
    assert res_ok.dff_count == 12
    assert res_ok.boundary_count == 1
    assert res_ok.proven_outputs == 8
    assert res_ok.total_outputs == 8

    # Non-vacuity: mutate one gate -> MUST fail DIFFERENT.
    nl_text = nl.read_text()
    bad_nl = tmp_path / "mini_ramp_bad.nl.v"
    for src_cell, dst_cell in (
        ("__and2_1", "__or2_1"),
        ("__nand2_1", "__nor2_1"),
        ("__nor2_1", "__nand2_1"),
        ("__xor2_1", "__and2_1"),
    ):
        if src_cell in nl_text:
            bad_nl.write_text(nl_text.replace(src_cell, dst_cell, 1))
            break
    assert bad_nl.exists() and bad_nl.read_text() != nl_text
    res_bad = formal.verify_rtl_sec(
        [stub, rtl],
        "mini_ramp",
        pdk,
        gate_netlist=bad_nl,
        macro_libs=[mac],
        dff_aligned=True,
    )
    assert res_bad.equivalent is False
    assert res_bad.status == "DIFFERENT"

    # Safety guard: naja_dffsr (reset-pin FF inferred by Slang->Naja) must be rejected in dff_aligned mode.
    dffsr_rtl = tmp_path / "dffsr_ff.v"
    dffsr_rtl.write_text(
        "module dffsr_ff(input wire clk, input wire rst, input wire d, output reg q);\n"
        "  always @(posedge clk) if (rst) q <= 1'b0; else q <= d;\n"
        "endmodule\n"
    )
    with pytest.raises(ValueError, match="unsupported sequential primitives"):
        formal.verify_rtl_sec([dffsr_rtl], "dffsr_ff", pdk, dff_aligned=True)


def test_cli_sec_dff_aligned_and_ir_equiv(tmp_path: Path) -> None:
    pdk, _ = _write_mock_libs(tmp_path)
    rtl = tmp_path / "cnt4.v"
    rtl.write_text(
        """\
module cnt4(input wire clk, input wire rst, output reg [3:0] q);
  always @(posedge clk) begin
    q <= rst ? 4'd0 : (q + 4'd1);
  end
endmodule
"""
    )
    summary = tmp_path / "summary.md"
    rc = formal.main(
        [
            "sec",
            "--top",
            "cnt4",
            "--rtl",
            str(rtl),
            "--pdk-lib",
            str(pdk),
            "--dff-aligned",
            "--summary-file",
            str(summary),
        ]
    )
    assert rc == 0
    assert "DFF-aligned induction" in summary.read_text()
    assert "EQUIVALENT" in summary.read_text()

    # Exercise ir-equiv CLI against a fake check_ir_equivalence_main binary.
    fake_bin = tmp_path / "check_ir_equivalence_main"
    fake_bin.write_text(
        "#!/usr/bin/env python3\n"
        "import sys\n"
        "args = sys.argv[1:]\n"
        "if any('bad.ir' in a for a in args):\n"
        "    print('Not equivalent')\n"
        "    sys.exit(255)\n"
        "print('Verified equivalent')\n"
        "sys.exit(0)\n"
    )
    fake_bin.chmod(0o755)
    ir_a = tmp_path / "a.ir"
    ir_b = tmp_path / "b.ir"
    ir_bad = tmp_path / "bad.ir"
    ir_a.write_text("package p\n")
    ir_b.write_text("package p\n")
    ir_bad.write_text("package p\n")

    rc_ir_ok = formal.main(
        [
            "ir-equiv",
            "--ref",
            str(ir_a),
            "--impl",
            str(ir_b),
            "--top",
            "__p__top",
            "--activation-count",
            "5",
            "--xls-dir",
            str(tmp_path),
            "--summary-file",
            str(summary),
        ]
    )
    assert rc_ir_ok == 0
    assert (
        "XLS IR Equivalence (`__p__top`)" in summary.read_text()
        or "XLS IR Equivalence (__p__top)" in summary.read_text()
    )

    rc_ir_bad = formal.main(
        [
            "ir-equiv",
            "--ref",
            str(ir_a),
            "--impl",
            str(ir_bad),
            "--top",
            "__p__top",
            "--xls-dir",
            str(tmp_path),
        ]
    )
    assert rc_ir_bad == 1
