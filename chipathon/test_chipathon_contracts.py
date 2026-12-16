# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Pure-Python contract & regression tests for Chipathon `MegaBytebeatChipathon`."""

from __future__ import annotations

import json
from pathlib import Path
import re
import shutil
import sys

import klayout.db as kdb
import pytest
import yaml

CHIPATHON_DIR = Path(__file__).resolve().parent
REPO_ROOT = CHIPATHON_DIR.parent

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from chipathon import (  # noqa: E402
    dieshot as chipathon_dieshot,
    floorplan as chipathon_floorplan,
    lvs_check,
    stage_bundle,
)
from stuff import chip, gf180  # noqa: E402


def _write_synthetic_chipathon_gds(
    gds_path: Path,
    *,
    top_name: str = stage_bundle.TOP_MODULE,
    include_pr_bndry: bool = True,
    pin_texts: set[str] | None = None,
    extra_top_cell: str | None = None,
    extra_subcell_name: str | None = None,
) -> Path:
    """Write a minimal valid KLayout GDSII exercising `validate_chipathon_gds`."""
    ly = kdb.Layout()
    ly.dbu = 0.001
    top = ly.create_cell(top_name)
    if include_pr_bndry:
        top.shapes(ly.layer(0, 0)).insert(kdb.DBox(0.0, 0.0, 896.0, 760.48))
    label_layer = ly.layer(36, 10)
    texts = stage_bundle.EXPECTED_GDS_PIN_TEXTS if pin_texts is None else pin_texts
    for idx, txt in enumerate(sorted(texts)):
        top.shapes(label_layer).insert(kdb.DText(txt, 10.0 + idx * 5.0, 10.0))
    if extra_top_cell is not None:
        ly.create_cell(extra_top_cell)
    if extra_subcell_name is not None:
        sub = ly.create_cell(extra_subcell_name)
        top.insert(kdb.DCellInstArray(sub.cell_index(), kdb.DTrans(0.0, 0.0)))
    ly.write(str(gds_path))
    return gds_path


def _write_synthetic_verilog_for_floorplan(tmp_path: Path) -> tuple[Path, Path]:
    """Write minimal XLS-like `megabytebeat.v` + `adc_ramp_8b.v` with 1x DAC + 5x 8b ADC."""
    core_v = tmp_path / "megabytebeat.v"
    core_v.write_text(
        "module megabytebeat(input clk);\n"
        "  sc_r2r_dac_8bit __dac__r2r_dac_8bit_call_inst (.d(8'h0), .out());\n"
        "endmodule\n",
        encoding="utf-8",
    )
    adc8_v = tmp_path / "adc_ramp_8b.v"
    adc8_v.write_text(
        "module adc_ramp_8b(input clk);\n"
        "  sc_adc_ramp_1ch_8b __adc_ramp__bit__5_inst (.step(8'h0), .adc_in(1'b0), .cmp());\n"
        "  sc_adc_ramp_1ch_8b __adc_ramp__bit__6_inst (.step(8'h0), .adc_in(1'b0), .cmp());\n"
        "  sc_adc_ramp_1ch_8b __adc_ramp__bit__7_inst (.step(8'h0), .adc_in(1'b0), .cmp());\n"
        "  sc_adc_ramp_1ch_8b __adc_ramp__bit__8_inst (.step(8'h0), .adc_in(1'b0), .cmp());\n"
        "  sc_adc_ramp_1ch_8b __adc_ramp__bit__9_inst (.step(8'h0), .adc_in(1'b0), .cmp());\n"
        "endmodule\n",
        encoding="utf-8",
    )
    return core_v, adc8_v


def test_sdc_dual_generated_clocks_stagger_parity_and_vdd() -> None:
    """Guard SDC `-edges` parity with `chipathon/clk_div.x`, 24 pad controls, and `VDD`/`VSS` PSM."""
    sdc = (CHIPATHON_DIR / "MegaBytebeatChipathon.sdc").read_text(encoding="utf-8")
    clk_div = (CHIPATHON_DIR / "clk_div.x").read_text(encoding="utf-8")
    sv = (CHIPATHON_DIR / "MegaBytebeatChipathon.sv").read_text(encoding="utf-8")

    m_div = re.search(r"ClkDivDual\s*<\s*u32:(\d+)\s*,\s*u32:(\d+)\s*>", clk_div)
    assert m_div, "Missing ClkDivDual<u32:SUB, u32:MAIN> in chipathon/clk_div.x"
    sub_div, main_div = int(m_div.group(1)), int(m_div.group(2))
    assert re.search(r"sub_mid\s*=\s*sub_cnt\s*==\s*\(\(SUB_DIV\s*/\s*u32:2\)", clk_div)
    assert re.search(r"tick_en\s*=\s*en\s*&&\s*sub_mid\s*&&\s*main_last", clk_div)

    def _parse_gen_clk(name: str, pin: str) -> tuple[int, int, int]:
        m = re.search(
            rf"create_generated_clock\s+-name\s+{name}\b[\s\S]*?"
            rf"-edges\s*\{{\s*(\d+)\s+(\d+)\s+(\d+)\s*\}}[\s\S]*?"
            rf"\[get_pins\s+{re.escape(pin)}\]",
            sdc,
        )
        assert m, f"Missing create_generated_clock -name {name} on {pin}"
        return int(m.group(1)), int(m.group(2)), int(m.group(3))

    adc_e1, adc_e2, adc_e3 = _parse_gen_clk("gclk_adc", "u_icg_adc/Q")
    core_e1, core_e2, core_e3 = _parse_gen_clk("gclk", "u_icg/Q")

    assert adc_e1 % 2 == 1 and adc_e2 == adc_e1 + 1
    assert core_e1 % 2 == 1 and core_e2 == core_e1 + 1
    assert adc_e3 - adc_e1 == 2 * sub_div
    assert core_e3 - core_e1 == 2 * sub_div * main_div
    assert ((core_e1 - adc_e1) // 2) % sub_div == (sub_div // 2) + 1

    # All 24 pad-control outputs must be in dig_outputs and constrained with set_load
    m_out = re.search(r"set\s+dig_outputs\s+\[get_ports\s+\{([^}]+)\}\]", sdc)
    assert m_out, "Missing dig_outputs in SDC"
    sdc_outputs = set(m_out.group(1).split())
    assert sdc_outputs == set(stage_bundle.PAD_CONTROL_OUTPUT_PORTS)
    assert "set_load $cap_load $dig_outputs" in sdc
    assert "set_pdnsim_net_voltage -net VDD -voltage" in sdc
    assert "set_pdnsim_net_voltage -net VSS -voltage 0" in sdc

    # Synchronizers & dedicated per-pin tieh/tiel + buf_4 drivers in SV
    assert re.search(r"\(\*\s*keep\s*\*\)\s*reg\s+rst_n_s0\s*,\s*rst_n_s1\s*;", sv)
    assert re.search(r"\(\*\s*keep\s*\*\)\s*reg\s+ena_s0\s*,\s*ena_s1\s*;", sv)
    for name in stage_bundle.DIGITAL_INPUT_PORTS:
        assert f"(* keep *) wire tieh_{name}_pd_raw;" in sv
        assert f"(* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_{name}_pd" in sv
        assert f"(* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufh_{name}_pd" in sv
        assert f"(* keep *) wire tiel_{name}_pu_raw;" in sv
        assert f"(* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_{name}_pu" in sv
        assert f"(* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_4 u_bufl_{name}_pu" in sv


def test_config_yaml_dont_touch_regex_and_clean_verilog_files() -> None:
    """Verify `RSZ_DONT_TOUCH_RX` protects all 24 tie/buf cells & nets, excludes `u_icg*`, and omits dead files."""
    cfg = yaml.safe_load((CHIPATHON_DIR / "config.yaml").read_text(encoding="utf-8"))
    assert cfg["DESIGN_NAME"] == "MegaBytebeatChipathon"
    assert cfg["VDD_NETS"] == ["VDD"]
    assert cfg["GND_NETS"] == ["VSS"]
    assert cfg["DIE_AREA"] == [0, 0, 896.0, 760.48]
    assert cfg["CORE_AREA"] == [30, 30, 866.0, 730.48]
    assert cfg["DESIGN_REPAIR_BUFFER_OUTPUT_PORTS"] is False
    assert cfg["ERROR_ON_MAGIC_DRC"] is True
    assert "gf180mcu_fd_sc_mcu7t5v0__nor3_1" in cfg["EXTRA_EXCLUDED_CELLS"]
    assert cfg["DESIGN_REPAIR_MAX_SLEW_PCT"] >= cfg["GRT_DESIGN_REPAIR_MAX_SLEW_PCT"]
    assert cfg["DESIGN_REPAIR_MAX_CAP_PCT"] >= cfg["GRT_DESIGN_REPAIR_MAX_CAP_PCT"]
    assert all("xls_fifo_wrapper" not in f for f in cfg["VERILOG_FILES"])
    assert any("sc_r2r_dac_8bit.v" in f for f in cfg["VERILOG_FILES"])

    rx = re.compile(cfg["RSZ_DONT_TOUCH_RX"])
    for name in stage_bundle.DIGITAL_INPUT_PORTS:
        for must_match in (
            f"u_tieh_{name}_pd",
            f"u_bufh_{name}_pd",
            f"tieh_{name}_pd_raw",
            f"{name}_PD",
            f"u_tiel_{name}_pu",
            f"u_bufl_{name}_pu",
            f"tiel_{name}_pu_raw",
            f"{name}_PU",
        ):
            assert rx.search(must_match), f"RSZ_DONT_TOUCH_RX must match {must_match!r}"

    for must_not_match in ("u_icg", "u_icg_adc", "clk_en", "clk_adc_en", "u_clk_div", "gclk"):
        assert not rx.search(must_not_match), f"RSZ_DONT_TOUCH_RX must NOT match {must_not_match!r}"


def test_pin_order_north_grouping_and_south_analog_contract() -> None:
    """Verify 6 `#S` analog pins (`ua[5..0]`) and 36 `#N` pins grouped side-by-side (`<name>`, `_PD`, `_PU`)."""
    lines = [
        ln.strip()
        for ln in (CHIPATHON_DIR / "pin_order.cfg").read_text(encoding="utf-8").splitlines()
        if ln.strip()
    ]
    s_idx = lines.index("#S")
    n_idx = lines.index("#N")
    south = lines[s_idx + 1 : n_idx]
    north = lines[n_idx + 1 :]
    assert south == [rf"ua\[{i}\]" for i in (5, 4, 3, 2, 1, 0)]
    expected_north = [
        pin
        for name in stage_bundle.DIGITAL_INPUT_PORTS
        for pin in (name, f"{name}_PD", f"{name}_PU")
    ]
    assert north == expected_north
    assert len(north) == 36


def test_floorplan_6macro_south_vsrc_and_def_template_hook(tmp_path: Path) -> None:
    """Verify 6-macro South placement, `VDD`/`VSS` VSRC generation, and optional `--def-template` hook."""
    core_v, adc8_v = _write_synthetic_verilog_for_floorplan(tmp_path)
    out_cfg = tmp_path / "gen/chipathon/config.yaml"
    chipathon_floorplan.generate_config(
        verilog_path=core_v,
        out_path=out_cfg,
        adc8_verilog_path=adc8_v,
    )
    cfg = yaml.safe_load(out_cfg.read_text(encoding="utf-8"))
    assert len(cfg["MACROS"]["sc_adc_ramp_1ch_8b"]["instances"]) == 5
    assert len(cfg["MACROS"]["r2r_ladder_8bit"]["instances"]) == 1
    assert set(cfg["VSRC_LOC_FILES"].keys()) == {"VDD", "VSS"}
    assert (out_cfg.parent / "vsrc_vdd.loc").is_file()
    assert (out_cfg.parent / "vsrc_vss.loc").is_file()
    pdn_text = (out_cfg.parent / "pdn_cfg.tcl").read_text(encoding="utf-8")
    assert 'setPlacementStatus "FIRM"' in pdn_text
    assert cfg["PDN_ENABLE_PINS"] is True

    # Phase 2 optional Block A DEF template hook
    fake_def = tmp_path / "TEAM_A.def"
    fake_def.write_text(
        "VERSION 5.8 ;\nDESIGN MegaBytebeatChipathon ;\nEND DESIGN\n", encoding="utf-8"
    )
    out_cfg_p2 = tmp_path / "gen/chipathon_p2/config.yaml"
    chipathon_floorplan.generate_config(
        verilog_path=core_v,
        out_path=out_cfg_p2,
        adc8_verilog_path=adc8_v,
        def_template_path=fake_def,
    )
    cfg_p2 = yaml.safe_load(out_cfg_p2.read_text(encoding="utf-8"))
    assert cfg_p2["FP_DEF_TEMPLATE"].endswith("TEAM_A.def")
    assert cfg_p2["FP_TEMPLATE_COPY_POWER_PINS"] is True
    assert cfg_p2["PDN_ENABLE_PINS"] is False
    assert "FP_PIN_ORDER_CFG" not in cfg_p2


def _build_synthetic_bundle_inputs(tmp_path: Path) -> tuple[Path, Path, Path, dict]:
    """Build a complete synthetic repo + final view tree for testing `chipathon.stage_bundle`."""
    fake_repo = tmp_path / "repo"
    for rel_src, _ in stage_bundle.REQUIRED_SRC_FILES:
        p = fake_repo / rel_src
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(f"// synthetic {rel_src}\n", encoding="utf-8")

    # Real chipathon collateral copies
    (fake_repo / "chipathon").mkdir(parents=True, exist_ok=True)
    for fn in (
        "MegaBytebeatChipathon.sv",
        "MegaBytebeatChipathon.sdc",
        "pin_order.cfg",
        "pdn_cfg.tcl",
        "config.yaml",
    ):
        shutil.copy2(CHIPATHON_DIR / fn, fake_repo / "chipathon" / fn)

    # Synthetic analog macro collaterals with raw RR_ cards (verifying XR_ rewrite!)
    adc_res_lines = [
        f"RR_r{i} n{i} n{i + 1} VSS {gf180.RES_MODEL} W=1.0e-6 L=19.8e-6" for i in range(26)
    ]
    dac_res_lines = [
        f"RR_r{i} n{i} n{i + 1} VSS {gf180.RES_MODEL} W=1.0e-6 L=19.8e-6" for i in range(25)
    ]
    adc_sp = (
        "* Magic circuit created from sc_adc_ramp_1ch_8b.ext\n"
        ".SUBCKT sc_adc_ramp_1ch_8b VDD VSS step[7] step[6] step[5] step[4] step[3] step[2] step[1] step[0] adc_in cmp\n"
        + "\n".join(adc_res_lines)
        + "\n.ENDS sc_adc_ramp_1ch_8b\n"
    )
    dac_lvs_sp = (
        "* Magic circuit created from r2r_ladder_8bit.ext\n"
        ".GLOBAL VSS\n"
        ".SUBCKT r2r_ladder_8bit term in[7] in[6] in[5] in[4] in[3] in[2] in[1] in[0] out\n"
        + "\n".join(dac_res_lines)
        + "\n.ENDS r2r_ladder_8bit\n"
    )
    for rel in stage_bundle.REQUIRED_MACRO_FILES:
        p = fake_repo / "gen" / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        if rel == "adc/sc_adc_ramp_1ch_8b.spice":
            p.write_text(adc_sp, encoding="utf-8")
        elif rel == "dac/r2r_ladder_8bit.lvs.spice":
            p.write_text(dac_lvs_sp, encoding="utf-8")
        elif rel.endswith(".gds"):
            ly_m = kdb.Layout()
            ly_m.dbu = 0.001
            ly_m.create_cell(Path(rel).stem)
            ly_m.write(str(p))
        else:
            p.write_text(f"synthetic {rel}\n", encoding="utf-8")

    # Generated config + pdn + vsrc in gen/chipathon/
    gen_ch = fake_repo / "gen/chipathon"
    (gen_ch / "vsrc_vdd.loc").write_text("10.000,10.000,8.000,4.500\n", encoding="utf-8")
    (gen_ch / "vsrc_vss.loc").write_text("10.000,10.000,8.000,0.000\n", encoding="utf-8")
    (gen_ch / "pdn_cfg.tcl").write_text(
        '# PDN\n$_inst setPlacementStatus "FIRM"\n', encoding="utf-8"
    )
    cfg_path = gen_ch / "config.yaml"
    cfg_path.write_text(
        yaml.safe_dump(
            {
                "DESIGN_NAME": stage_bundle.TOP_MODULE,
                "VERILOG_FILES": [
                    "dir::adc_ramp_8b.v",
                    "dir::clk_div.v",
                    "dir::../../stuff/input_sync.v",
                    "dir::megabytebeat.v",
                    "dir::../../dac/sc_r2r_dac_8bit.v",
                    "dir::../../chipathon/MegaBytebeatChipathon.sv",
                ],
                "PNR_SDC_FILE": "dir::../../chipathon/MegaBytebeatChipathon.sdc",
                "FP_PIN_ORDER_CFG": "dir::../../chipathon/pin_order.cfg",
                "PDN_CFG": "dir::pdn_cfg.tcl",
                "VSRC_LOC_FILES": {"VDD": "dir::vsrc_vdd.loc", "VSS": "dir::vsrc_vss.loc"},
                "MACROS": {
                    "sc_adc_ramp_1ch_8b": {
                        "gds": ["dir::../adc/sc_adc_ramp_1ch_8b.gds"],
                        "lef": ["dir::../adc/sc_adc_ramp_1ch_8b.lef"],
                        "vh": ["dir::../../adc/sc_adc_ramp_1ch_8b.v"],
                        "lib": {"*": ["dir::../adc/sc_adc_ramp_1ch_8b.lib"]},
                        "spice": ["dir::../adc/sc_adc_ramp_1ch_8b.spice"],
                        "instances": {
                            "u_adc_ramp_8b.ch0": {"location": [100, 47.04], "orientation": "N"}
                        },
                    },
                    "r2r_ladder_8bit": {
                        "gds": ["dir::../dac/r2r_ladder_8bit.gds"],
                        "lef": ["dir::../dac/r2r_ladder_8bit.lef"],
                        "vh": ["dir::../../dac/r2r_ladder_8bit.v"],
                        "lib": {"*": ["dir::../dac/r2r_ladder_8bit.lib"]},
                        "spice": ["dir::../dac/r2r_ladder_8bit.lvs.spice"],
                        "instances": {
                            "u_megabytebeat.dac0.u_r2r": {
                                "location": [40, 47.04],
                                "orientation": "N",
                            }
                        },
                    },
                },
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )

    final_dir = tmp_path / "final"
    for sub in ("def", "gds", "lef", "nl", "pnl", "sdc", "spice", "vh"):
        (final_dir / sub).mkdir(parents=True, exist_ok=True)
    (final_dir / "def/MegaBytebeatChipathon.def").write_text("DESIGN MegaBytebeatChipathon ;\n")
    _write_synthetic_chipathon_gds(final_dir / "gds/MegaBytebeatChipathon.gds")
    (final_dir / "lef/MegaBytebeatChipathon.lef").write_text(
        "MACRO MegaBytebeatChipathon\nEND MegaBytebeatChipathon\n"
    )
    (final_dir / "nl/MegaBytebeatChipathon.nl.v").write_text(
        "module MegaBytebeatChipathon (); endmodule\n"
    )
    # 1200 x fillcap_64 = 1200 * 16 * 5.18 fF = 99.46 pF >= 75 pF
    pnl_lines = [
        f"  gf180mcu_fd_sc_mcu7t5v0__fillcap_64 F{i} (.VDD(VDD), .VSS(VSS));" for i in range(1200)
    ]
    (final_dir / "pnl/MegaBytebeatChipathon.pnl.v").write_text("\n".join(pnl_lines) + "\n")
    (final_dir / "sdc/MegaBytebeatChipathon.sdc").write_text("# sdc\n")
    (final_dir / "spice/MegaBytebeatChipathon.spice").write_text(
        ".subckt sc_adc_ramp_1ch_8b VDD VSS step[7] step[6] step[5] step[4] step[3] step[2] step[1] step[0] adc_in cmp\n"
        ".ends\n"
        ".subckt r2r_ladder_8bit term in[7] in[6] in[5] in[4] in[3] in[2] in[1] in[0] out\n"
        ".ends\n"
        ".subckt MegaBytebeatChipathon VDD VSS clk\n"
        ".ends\n"
    )
    vh_ports = ", ".join(stage_bundle.EXPECTED_VH_PORTS)
    (final_dir / "vh/MegaBytebeatChipathon.vh").write_text(
        f"module MegaBytebeatChipathon ({vh_ports});\nendmodule\n"
    )
    for corner in stage_bundle.REQUIRED_LIB_CORNERS:
        lp = final_dir / f"lib/{corner}/MegaBytebeatChipathon__{corner}.lib"
        lp.parent.mkdir(parents=True, exist_ok=True)
        lp.write_text(
            "library(MegaBytebeatChipathon) {\n"
            "  cell(MegaBytebeatChipathon) {\n"
            "    area : 564685.312\n"
            '    pin("clk") { timing() {} }\n'
            '    pin("ena") { timing() {} }\n'
            '    pin("rst_n") { timing() {} }\n'
            "  }\n"
            "}\n"
        )
    for corner in stage_bundle.REQUIRED_SPEF_CORNERS:
        sp = final_dir / f"spef/{corner}/MegaBytebeatChipathon.{corner}.spef"
        sp.parent.mkdir(parents=True, exist_ok=True)
        sp.write_text('*SPEF "IEEE 1481-1998"\n*DESIGN "MegaBytebeatChipathon"\n')
    for corner in stage_bundle.REQUIRED_SDF_CORNERS:
        dp = final_dir / f"sdf/{corner}/MegaBytebeatChipathon__{corner}.sdf"
        dp.parent.mkdir(parents=True, exist_ok=True)
        dp.write_text('(DELAYFILE\n  (DESIGN "MegaBytebeatChipathon")\n)\n')

    good_metrics: dict[str, object] = {k: 0 for k in stage_bundle.ZERO_METRIC_GATES}
    good_metrics.update(
        {
            "route__antenna_violation__count": 0,
            "timing__setup__wns": 0.0,
            "timing__hold__wns": 0.0,
            "timing__setup__ws": 65.0,
            "timing__hold__ws": 0.30,
            "design__max_slew_violation__count": 0,
            "design__max_cap_violation__count": 0,
            "design__instance__utilization": 0.65,
            "design__instance__count__stdcell": 21400,
            "design__die__bbox": "0.0 0.0 896.0 760.48",
            "ir__drop__worst": 0.021,
            "ir__drop__avg": 0.010,
            "design_powergrid__drop__worst__net:VDD": 0.021,
            "design_powergrid__drop__average__net:VDD": 0.010,
            "design_powergrid__drop__worst__net:VSS": 0.018,
            "design_powergrid__drop__average__net:VSS": 0.009,
        }
    )
    for corner in stage_bundle.REQUIRED_LIB_CORNERS:
        good_metrics[f"timing__setup__wns__corner:{corner}"] = 0.0
        good_metrics[f"timing__hold__wns__corner:{corner}"] = 0.0
        good_metrics[f"timing__setup_vio__count__corner:{corner}"] = 0
        good_metrics[f"timing__hold_vio__count__corner:{corner}"] = 0
        good_metrics[f"design__max_slew_violation__count__corner:{corner}"] = 0
        good_metrics[f"design__max_cap_violation__count__corner:{corner}"] = 0
    (final_dir / "metrics.json").write_text(json.dumps(good_metrics), encoding="utf-8")
    (final_dir / "metrics.csv").write_text("metric,value\n", encoding="utf-8")
    return fake_repo, final_dir, cfg_path, good_metrics


def test_stage_bundle_xr_spice_gds_audit_and_forbid_gate(tmp_path: Path) -> None:
    """Verify `stage_bundle` rewrites `RR_`->`XR_`, passes GDS audit, and enforces `--forbid`."""
    fake_repo, final_dir, cfg_path, _ = _build_synthetic_bundle_inputs(tmp_path / "base")
    bundle_out = tmp_path / "bundle"
    staged = stage_bundle.stage_bundle(
        fake_repo,
        final_dir,
        bundle_out,
        config_path=cfg_path,
        forbid_patterns=("forbidden_legacy_token",),
    )
    assert staged["chipathon__onchip_decap_pf"] >= 75.0
    assert (bundle_out / "vsrc_vdd.loc").is_file()
    assert (bundle_out / "vsrc_vss.loc").is_file()

    # Verify XR_ rewrite & clean schematic header on both analog LVS SPICE views
    dac_sp = (bundle_out / "macros/dac/r2r_ladder_8bit.lvs.spice").read_text(encoding="utf-8")
    adc_sp = (bundle_out / "macros/adc/sc_adc_ramp_1ch_8b.spice").read_text(encoding="utf-8")
    assert (
        "RR_" not in dac_sp and "XR_r0 " in dac_sp and "r_width=1.0e-6 r_length=19.8e-6" in dac_sp
    )
    assert ".GLOBAL VSS" in dac_sp
    assert "created from" not in dac_sp.lower()
    assert "RR_" not in adc_sp and "XR_r0 " in adc_sp and "created from" not in adc_sp.lower()

    # Verify Liberty area semicolon normalization
    lib_txt = (
        bundle_out / "final/lib/nom_tt_025C_5v00/MegaBytebeatChipathon__nom_tt_025C_5v00.lib"
    ).read_text(encoding="utf-8")
    assert "area : 564685.312;" in lib_txt

    # Verify GDS readiness mutations fail closed
    def _clone(tag: str) -> Path:
        dst = tmp_path / tag
        shutil.copytree(bundle_out, dst)
        return dst

    b_unmatched = _clone("b_unmatched")
    _write_synthetic_chipathon_gds(
        b_unmatched / "final/gds/MegaBytebeatChipathon.gds",
        pin_texts=set(stage_bundle.EXPECTED_GDS_PIN_TEXTS) | {"extra_unexpected_pin"},
    )
    with pytest.raises(RuntimeError, match="unmatched top-level pin texts"):
        stage_bundle.validate_bundle(b_unmatched)

    b_no_pr = _clone("b_no_pr")
    _write_synthetic_chipathon_gds(
        b_no_pr / "final/gds/MegaBytebeatChipathon.gds",
        include_pr_bndry=False,
    )
    with pytest.raises(RuntimeError, match="missing PR_bndry"):
        stage_bundle.validate_bundle(b_no_pr)

    b_multi_top = _clone("b_multi_top")
    _write_synthetic_chipathon_gds(
        b_multi_top / "final/gds/MegaBytebeatChipathon.gds",
        extra_top_cell="StrayTopCell",
    )
    with pytest.raises(RuntimeError, match="expected exactly 1 top cell"):
        stage_bundle.validate_bundle(b_multi_top)

    b_bad_cell = _clone("b_bad_cell")
    _write_synthetic_chipathon_gds(
        b_bad_cell / "final/gds/MegaBytebeatChipathon.gds",
        extra_subcell_name="bad-cell-name!",
    )
    with pytest.raises(RuntimeError, match="unsafe subcell names"):
        stage_bundle.validate_bundle(b_bad_cell)

    # Verify raw RR_ regression in staged SPICE fails closed
    b_rr = _clone("b_rr")
    (b_rr / "macros/dac/r2r_ladder_8bit.lvs.spice").write_text(
        dac_sp.replace("XR_r0", "RR_r0"), encoding="utf-8"
    )
    with pytest.raises(RuntimeError, match="raw RR_ resistor cards"):
        stage_bundle.validate_bundle(b_rr)

    # Verify --forbid gate rejects forbidden string in source tree
    (fake_repo / "chipathon/leaky.txt").write_text("contains FORBIDDEN_LEGACY_TOKEN\n")
    with pytest.raises(RuntimeError, match="Zero-contamination gate failed"):
        stage_bundle.stage_bundle(
            fake_repo,
            final_dir,
            tmp_path / "bundle_dirty",
            config_path=cfg_path,
            forbid_patterns=("forbidden_legacy_token",),
        )


def test_stage_bundle_forbid_excludes_runs_only(tmp_path: Path) -> None:
    """Verify `gen/chipathon/runs/` is excluded while `gen/chipathon/*`, `chipathon/`, `final/`, and `bundle/` are audited."""
    fake_repo, final_dir, cfg_path, _ = _build_synthetic_bundle_inputs(tmp_path / "base")
    forbid_tok = "bb" + "_"
    schema_key = "CELL_" + "BB" + "_VERILOG_MODELS"

    # LibreLane internal step config.json under gen/chipathon/runs/ MUST be excluded
    run_cfg = fake_repo / "gen/chipathon/runs/RUN_2026-12-16_17-24-06/01-verilator-lint/config.json"
    run_cfg.parent.mkdir(parents=True, exist_ok=True)
    run_cfg.write_text(json.dumps({schema_key: None}, indent=2) + "\n", encoding="utf-8")

    # Place final_dir & out_dir inside chipathon/ (matching real CI layout)
    ci_final = fake_repo / "chipathon/final"
    shutil.copytree(final_dir, ci_final)
    ci_bundle = fake_repo / "chipathon/bundle"

    metrics = stage_bundle.stage_bundle(
        fake_repo,
        ci_final,
        ci_bundle,
        config_path=cfg_path,
        forbid_patterns=(forbid_tok,),
    )
    assert metrics["chipathon__onchip_decap_pf"] >= 75.0

    # 1. Contamination in generated RTL directly in gen/chipathon/ MUST be caught
    megabytebeat_v = fake_repo / "gen/chipathon/megabytebeat.v"
    orig_v = megabytebeat_v.read_text(encoding="utf-8")
    megabytebeat_v.write_text(orig_v + f"// {schema_key}\n", encoding="utf-8")
    with pytest.raises(RuntimeError, match="Zero-contamination gate failed"):
        stage_bundle.stage_bundle(
            fake_repo, ci_final, ci_bundle, config_path=cfg_path, forbid_patterns=(forbid_tok,)
        )
    megabytebeat_v.write_text(orig_v, encoding="utf-8")

    # 2. Contamination in generated IR directly in gen/chipathon/ MUST be caught
    clk_ir = fake_repo / "gen/chipathon/clk_div.ir"
    clk_ir.write_text(f"// leaked {forbid_tok}net\n", encoding="utf-8")
    with pytest.raises(RuntimeError, match="Zero-contamination gate failed"):
        stage_bundle.stage_bundle(
            fake_repo, ci_final, ci_bundle, config_path=cfg_path, forbid_patterns=(forbid_tok,)
        )
    clk_ir.unlink()

    # 3. Contamination in generated config.yaml directly in gen/chipathon/ MUST be caught
    orig_cfg = cfg_path.read_text(encoding="utf-8")
    cfg_path.write_text(orig_cfg + f"# {forbid_tok}supply\n", encoding="utf-8")
    with pytest.raises(RuntimeError, match="Zero-contamination gate failed"):
        stage_bundle.stage_bundle(
            fake_repo, ci_final, ci_bundle, config_path=cfg_path, forbid_patterns=(forbid_tok,)
        )
    cfg_path.write_text(orig_cfg, encoding="utf-8")

    # 4. Contamination in chipathon/final/ MUST be caught
    final_sdc = ci_final / "sdc/MegaBytebeatChipathon.sdc"
    orig_sdc = final_sdc.read_text(encoding="utf-8")
    final_sdc.write_text(orig_sdc + f"# {forbid_tok}rail\n", encoding="utf-8")
    with pytest.raises(RuntimeError, match="Zero-contamination gate failed"):
        stage_bundle.stage_bundle(
            fake_repo, ci_final, ci_bundle, config_path=cfg_path, forbid_patterns=(forbid_tok,)
        )
    final_sdc.write_text(orig_sdc, encoding="utf-8")

    # 5. Contamination in chipathon/ source tree MUST be caught
    leaky_src = fake_repo / "chipathon/extra_note.txt"
    leaky_src.write_text(f"{forbid_tok}signal\n", encoding="utf-8")
    with pytest.raises(RuntimeError, match="Zero-contamination gate failed"):
        stage_bundle.stage_bundle(
            fake_repo, ci_final, ci_bundle, config_path=cfg_path, forbid_patterns=(forbid_tok,)
        )
    leaky_src.unlink()

    # 6. Contamination appearing only inside staged chipathon/bundle/ (e.g. bundled macro view) MUST be caught
    dac_lib = fake_repo / "gen/dac/r2r_ladder_8bit.lib"
    orig_dac_lib = dac_lib.read_text(encoding="utf-8")
    dac_lib.write_text(orig_dac_lib + f"// {forbid_tok}leak\n", encoding="utf-8")
    with pytest.raises(RuntimeError, match="Zero-contamination gate failed"):
        stage_bundle.stage_bundle(
            fake_repo, ci_final, ci_bundle, config_path=cfg_path, forbid_patterns=(forbid_tok,)
        )
    dac_lib.write_text(orig_dac_lib, encoding="utf-8")


def test_lvs_check_pnl_to_spice_and_strip_stubs(tmp_path: Path) -> None:
    """Verify deterministic 1:1 `.pnl.v` -> SPICE translation, stub stripping, and Netgen verdict parsing."""
    subckt_pins = {
        "gf180mcu_fd_sc_mcu7t5v0__tieh": ["Z", "VDD", "VNW", "VPW", "VSS"],
        "gf180mcu_fd_sc_mcu7t5v0__buf_4": ["I", "Z", "VDD", "VNW", "VPW", "VSS"],
        "gf180mcu_fd_sc_mcu7t5v0__clkbuf_2": ["I", "Z", "VDD", "VNW", "VPW", "VSS"],
        "r2r_ladder_8bit": [
            "term",
            "in[7]",
            "in[6]",
            "in[5]",
            "in[4]",
            "in[3]",
            "in[2]",
            "in[1]",
            "in[0]",
            "out",
        ],
    }
    pnl = (
        "module MegaBytebeatChipathon (inout VDD, inout VSS, output clk_PD, inout [5:0] ua);\n"
        "  wire raw;\n"
        "  gf180mcu_fd_sc_mcu7t5v0__tieh u_tieh_clk_pd (.Z(raw), .VDD(VDD), .VNW(VDD), .VPW(VSS), .VSS(VSS));\n"
        "  gf180mcu_fd_sc_mcu7t5v0__buf_4 \\u_bufh_clk_pd[0] (.I(raw), .Z(clk_PD), .VDD(VDD), .VSS(VSS));\n"
        "  gf180mcu_fd_sc_mcu7t5v0__clkbuf_2 clkload0 (.I(raw), .VDD(VDD), .VSS(VSS));\n"
        "  r2r_ladder_8bit \\u_dac.u_r2r (.term(t0), .in({b7, b6, b5, b4, b3, b2, b1, b0}), .out(ua[5]));\n"
        "endmodule\n"
    )
    sp, count = lvs_check.pnl_verilog_to_spice(
        pnl,
        "MegaBytebeatChipathon",
        subckt_pins,
        top_ports=["VDD", "VSS", "clk_PD", "ua[5]"],
    )
    assert count == 4
    assert "raw VDD VDD VSS VSS gf180mcu_fd_sc_mcu7t5v0__tieh" in sp
    assert "raw clk_PD VDD VDD VSS VSS gf180mcu_fd_sc_mcu7t5v0__buf_4" in sp
    assert "__unconn_1 VDD VDD VSS VSS gf180mcu_fd_sc_mcu7t5v0__clkbuf_2" in sp
    assert "t0 b7 b6 b5 b4 b3 b2 b1 b0 ua[5] r2r_ladder_8bit" in sp

    raw_ext = (
        ".subckt r2r_ladder_8bit term in[7] out\n.ends\n"
        ".subckt MegaBytebeatChipathon VDD VSS\nX0 a b c r2r_ladder_8bit\n.ends\n"
    )
    stripped = lvs_check.strip_empty_subckts(raw_ext, {"r2r_ladder_8bit"})
    assert ".subckt r2r_ladder_8bit" not in stripped
    assert ".subckt MegaBytebeatChipathon" in stripped

    # Verify FET model alignment between 06v0 (analog PDK) and 05v0 (LibreLane 3.1 PDK)
    kl_06 = "XM1 d g s b nfet_06v0 W=1u L=0.6u\nXM2 d g s b pfet_06v0 W=1u L=0.5u\n"
    ref_05 = "X_M1 VSS a b VPW nfet_05v0 W=1u L=0.6u\n"
    ref_06 = "X_M1 VSS a b VPW nfet_06v0 W=1u L=0.6u\n"
    aligned_05 = lvs_check.align_fet_models(kl_06, ref_05)
    assert "nfet_05v0" in aligned_05 and "pfet_05v0" in aligned_05 and "06v0" not in aligned_05
    assert lvs_check.align_fet_models(kl_06, ref_06) == kl_06
    aligned_06 = lvs_check.align_fet_models(aligned_05, ref_06)
    assert aligned_06 == kl_06

    # Verify parse_netgen_lvs_verdict accepts post-flatten retry match and rejects real failures
    good_flatten_rpt = (
        "Subcircuit summary:\n"
        "Circuit 1: sc_adc_ramp_1ch_8b | Circuit 2: sc_adc_ramp_1ch_8b\n"
        "---------------------------------------------------------------\n"
        "Number of devices: 3 **Mismatch** | Number of devices: 2 **Mismatch**\n"
        "---------------------------------------------------------------\n"
        "Flattening instances of gf180mcu_fd_sc_mcu7t5v0__inv_1 in cell sc_adc_ramp_1ch_8b makes a better match\n"
        "Making another compare attempt.\n"
        "Device classes sc_adc_ramp_1ch_8b and sc_adc_ramp_1ch_8b are equivalent.\n"
        "Device classes r2r_ladder_8bit and r2r_ladder_8bit are equivalent.\n"
        "Subcircuit summary:\n"
        "Circuit 1: MegaBytebeatChipathon | Circuit 2: MegaBytebeatChipathon\n"
        "---------------------------------------------------------------\n"
        "Number of devices: 5 | Number of devices: 5\n"
        "---------------------------------------------------------------\n"
        "Subcircuit pins:\n"
        "Circuit 1: MegaBytebeatChipathon | Circuit 2: MegaBytebeatChipathon\n"
        "---------------------------------------------------------------\n"
        "VDD | VDD\n"
        "VSS | VSS\n"
        "---------------------------------------------------------------\n"
        "Device classes MegaBytebeatChipathon and MegaBytebeatChipathon are equivalent.\n"
        "Circuits match uniquely.\n"
    )
    assert lvs_check.parse_netgen_lvs_verdict(good_flatten_rpt, "", "MegaBytebeatChipathon")
    assert not lvs_check.parse_netgen_lvs_verdict(
        good_flatten_rpt.replace("VSS | VSS", "VSS | VDD **Mismatch**"),
        "",
        "MegaBytebeatChipathon",
    )
    assert not lvs_check.parse_netgen_lvs_verdict(
        good_flatten_rpt + "Property errors were found.\n",
        "",
        "MegaBytebeatChipathon",
    )
    assert not lvs_check.parse_netgen_lvs_verdict(
        "Circuit 1 cell gf180mcu_fd_sc_mcu7t5v0__inv_1 is a black box\n" + good_flatten_rpt,
        "",
        "MegaBytebeatChipathon",
    )

    # End-to-end real Netgen LVS check (when netgen + local GF180MCU PDK are installed)
    pdk_root = Path.home() / ".ciel"
    sc_spice = (
        pdk_root / "gf180mcuD/libs.ref/gf180mcu_fd_sc_mcu7t5v0/spice/gf180mcu_fd_sc_mcu7t5v0.spice"
    )
    if (shutil.which("netgen") or shutil.which("netgen-lvs")) and sc_spice.is_file():
        ext_top = tmp_path / "top.spice"
        ext_top.write_text(
            ".subckt gf180mcu_fd_sc_mcu7t5v0__inv_1 I ZN VDD VNW VPW VSS\n.ends\n"
            ".subckt gf180mcu_fd_sc_mcu7t5v0__fillcap_4 VDD VNW VPW VSS\n.ends\n"
            ".subckt sc_adc_ramp_1ch_8b VDD VSS step[0] adc_in cmp\n.ends\n"
            ".subckt r2r_ladder_8bit term in[0] out\n.ends\n"
            ".subckt MegaBytebeatChipathon VDD VSS a y ua[0] ua[5]\n"
            "X0 a y VDD VDD VSS VSS gf180mcu_fd_sc_mcu7t5v0__inv_1\n"
            "X1 VDD VDD VSS VSS gf180mcu_fd_sc_mcu7t5v0__fillcap_4\n"
            "X2 VDD VSS a ua[0] y sc_adc_ramp_1ch_8b\n"
            "X3 VSS a ua[5] r2r_ladder_8bit\n"
            ".ends\n",
            encoding="utf-8",
        )
        pnl_file = tmp_path / "top.pnl.v"
        pnl_file.write_text(
            "module MegaBytebeatChipathon (inout VDD, inout VSS, input a, output y, inout [5:0] ua);\n"
            "  gf180mcu_fd_sc_mcu7t5v0__inv_1 X0 (.I(a), .ZN(y), .VDD(VDD), .VNW(VDD), .VPW(VSS), .VSS(VSS));\n"
            "  gf180mcu_fd_sc_mcu7t5v0__fillcap_4 X1 (.VDD(VDD), .VNW(VDD), .VPW(VSS), .VSS(VSS));\n"
            "  sc_adc_ramp_1ch_8b X2 (.VDD(VDD), .VSS(VSS), .step(a), .adc_in(ua[0]), .cmp(y));\n"
            "  r2r_ladder_8bit X3 (.term(VSS), .in(a), .out(ua[5]));\n"
            "endmodule\n",
            encoding="utf-8",
        )
        ext_adc = tmp_path / "adc.ext.spice"
        ext_adc.write_text(
            ".SUBCKT sc_adc_ramp_1ch_8b VDD VSS step[0] adc_in cmp\n"
            "XM1 cmp step[0] VSS VSS nfet_06v0 W=8.2e-07 L=6e-07\n"
            "XM2 cmp step[0] VDD VDD pfet_06v0 W=1.22e-06 L=5e-07\n"
            "XR_0 step[0] adc_in VSS ppolyf_u_1k_6p0 r_width=1.0e-6 r_length=19.8e-6\n"
            ".ENDS sc_adc_ramp_1ch_8b\n",
            encoding="utf-8",
        )
        stg_adc = tmp_path / "adc.stg.spice"
        stg_adc.write_text(
            ".SUBCKT sc_adc_ramp_1ch_8b VDD VSS step[0] adc_in cmp\n"
            "X_INV step[0] cmp VDD VDD VSS VSS gf180mcu_fd_sc_mcu7t5v0__inv_1\n"
            "XR_0 step[0] adc_in VSS ppolyf_u_1k_6p0 r_width=1.0e-6 r_length=19.8e-6\n"
            ".ENDS sc_adc_ramp_1ch_8b\n",
            encoding="utf-8",
        )
        ext_dac = tmp_path / "dac.ext.spice"
        ext_dac.write_text(
            ".SUBCKT r2r_ladder_8bit VSS term in[0] out\n"
            "XR_0 term in[0] VSS ppolyf_u_1k_6p0 r_width=1.0e-6 r_length=19.8e-6\n"
            "XR_1 in[0] out VSS ppolyf_u_1k_6p0 r_width=1.0e-6 r_length=19.8e-6\n"
            ".ENDS r2r_ladder_8bit\n",
            encoding="utf-8",
        )
        stg_dac = tmp_path / "dac.stg.spice"
        stg_dac.write_text(
            ".GLOBAL VSS\n"
            ".SUBCKT r2r_ladder_8bit term in[0] out\n"
            "XR_0 term in[0] VSS ppolyf_u_1k_6p0 r_width=1.0e-6 r_length=19.8e-6\n"
            "XR_1 in[0] out VSS ppolyf_u_1k_6p0 r_width=1.0e-6 r_length=19.8e-6\n"
            ".ENDS r2r_ladder_8bit\n",
            encoding="utf-8",
        )
        res = lvs_check.verify_flattened_lvs(
            top_module="MegaBytebeatChipathon",
            extracted_top_spice=ext_top,
            pnl_verilog=pnl_file,
            staged_adc_spice=stg_adc,
            staged_dac_spice=stg_dac,
            extracted_adc_spice=ext_adc,
            extracted_dac_spice=ext_dac,
            pdk_root=pdk_root,
            work_dir=tmp_path / "lvs_work",
        )
        assert res.matched, res.report_text


def test_chipathon_dieshot_render_and_workflow_wiring(tmp_path: Path) -> None:
    """Verify `chipathon.dieshot` renders a valid PNG and `.github/workflows/chipathon.yaml` is wired cleanly."""
    gds_path = tmp_path / "mini_chipathon.gds"
    ly = kdb.Layout()
    ly.dbu = 0.001
    top = ly.create_cell("MegaBytebeatChipathon")
    for layer, dt, *_ in gf180.SILICON_LAYER_STACK:
        top.shapes(ly.layer(layer, dt)).insert(kdb.DBox(0.0, 0.0, 20.0, 20.0))
    ly.write(str(gds_path))

    png_path = tmp_path / "mini_chipathon.png"
    rc = chipathon_dieshot.main(
        ["--gds", str(gds_path), "--out", str(png_path), "--width", "256", "--height", "256"]
    )
    assert rc == 0
    assert png_path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"

    wf_path = REPO_ROOT / ".github/workflows/chipathon.yaml"
    wf_text = wf_path.read_text(encoding="utf-8")
    wf = yaml.safe_load(wf_text)
    assert set(wf["jobs"].keys()) == {"macro", "gl_test", "ams_test", "dieshot"}
    assert "dslx-search-path: adc:dac:bytebeat:chipathon" in wf_text
    assert "--target chipathon" in wf_text
    assert "chipathon.stage_bundle" in wf_text
    assert "--forbid" in wf_text
    assert "chipathon.lvs_check" in wf_text
    assert "libs.tech/klayout/tech/drc/gf180mcu.drc" in wf_text
    assert "-rd metal_top=11K" in wf_text and "-rd run_mode=deep" in wf_text
    assert "-rd threads=4" in wf_text

    # Guard against forbidden legacy tokens leaking into chipathon/ or bundled shared sources
    forbid_tokens = tuple(re.findall(r"--forbid\s+(\S+)", wf_text))
    assert len(forbid_tokens) >= 3
    tracked_bundled_srcs = [
        REPO_ROOT / rel_src
        for rel_src, _ in stage_bundle.REQUIRED_SRC_FILES
        if not rel_src.startswith("gen/")
    ]
    assert chip.find_forbidden_strings([CHIPATHON_DIR, *tracked_bundled_srcs], forbid_tokens) == []
