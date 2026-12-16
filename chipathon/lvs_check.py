#!/usr/bin/env python3
# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Real flattened zero-blackbox Netgen LVS verification for `MegaBytebeatChipathon`.

Verifies the staged Chipathon `XR_` analog SPICE views (`r2r_ladder_8bit.lvs.spice` and
`sc_adc_ramp_1ch_8b.spice`) + powered `.pnl.v` netlist against LibreLane's Magic-extracted
`MegaBytebeatChipathon.spice` spliced with extracted analog GDS subcircuits using PDK
`gf180mcuD_setup.tcl` and `gf180mcu_fd_sc_mcu7t5v0.spice`.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import re
import shutil
import subprocess
import sys

_REPO_ROOT = Path(__file__).resolve().parent.parent
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from stuff import analog, chip  # noqa: E402


@dataclass(frozen=True)
class FlattenedLvsResult:
    """Result of a flattened zero-blackbox Netgen LVS check."""

    matched: bool
    report_path: Path
    instance_count: int
    report_text: str


def parse_spice_subckts(spice_text: str) -> dict[str, list[str]]:
    """Parse `.subckt <name> <ports...>` headers (joining `+` continuations) into name -> ports."""
    logical_lines: list[str] = []
    for raw in spice_text.splitlines():
        s = raw.strip()
        if not s or s.startswith("*"):
            continue
        if s.startswith("+") and logical_lines:
            logical_lines[-1] = logical_lines[-1] + " " + s[1:].strip()
        else:
            logical_lines.append(s)
    subckts: dict[str, list[str]] = {}
    for line in logical_lines:
        m = re.match(r"^\.subckt\s+(\S+)\s*(.*)$", line, flags=re.IGNORECASE)
        if m:
            name = m.group(1)
            ports = [tok for tok in m.group(2).split() if "=" not in tok]
            subckts[name] = ports
    return subckts


def strip_empty_subckts(spice_text: str, drop_cells: set[str]) -> str:
    """Remove empty blackbox `.subckt <cell> ... .ends` stubs for cells in `drop_cells`."""
    out: list[str] = []
    skipping = False
    for line in spice_text.splitlines():
        s = line.strip()
        if not skipping:
            m = re.match(r"^\.subckt\s+(\S+)\b", s, flags=re.IGNORECASE)
            if m and m.group(1) in drop_cells:
                skipping = True
                continue
            out.append(line)
        else:
            if re.match(r"^\.ends\b", s, flags=re.IGNORECASE):
                skipping = False
    return "\n".join(out) + "\n"


def align_fet_models(spice_text: str, reference_spice_text: str) -> str:
    """Align 5V/6V FET model names (`nfet_05v0`/`pfet_05v0` vs `nfet_06v0`/`pfet_06v0`) to PDK SPICE."""
    if re.search(r"\bnfet_05v0\b", reference_spice_text) and re.search(
        r"\b(?:nfet|pfet)_06v0\b", spice_text
    ):
        return re.sub(r"\b(nfet|pfet)_06v0\b", r"\1_05v0", spice_text)
    if re.search(r"\bnfet_06v0\b", reference_spice_text) and re.search(
        r"\b(?:nfet|pfet)_05v0\b", spice_text
    ):
        return re.sub(r"\b(nfet|pfet)_05v0\b", r"\1_06v0", spice_text)
    return spice_text


def _expand_verilog_expr(expr: str) -> list[str]:
    """Expand a Verilog port connection expression (scalar or `{a, b, ...}` concat) into net names."""
    s = expr.strip()
    if not s:
        return []
    if s.startswith("{") and s.endswith("}"):
        inner = s[1:-1].strip()
        parts: list[str] = []
        for tok in inner.split(","):
            t = tok.strip()
            if t:
                parts.append(t)
        return parts
    return [s]


def _sanitize_spice_inst(name: str, idx: int) -> str:
    """Convert a Verilog instance identifier (including escaped `\\...`) into a valid SPICE X-name."""
    clean = name.strip().lstrip("\\")
    clean = re.sub(r"[^A-Za-z0-9_.\[\]]+", "_", clean)
    return f"X_{idx}_{clean}"


def _normalize_spice_net(net: str) -> str:
    """Strip leading Verilog escape backslash from a net identifier for SPICE compatibility."""
    s = net.strip()
    if s.startswith("\\"):
        s = s[1:].strip()
    return s


def pnl_verilog_to_spice(
    pnl_text: str,
    top_module: str,
    subckt_pins: dict[str, list[str]],
    *,
    top_ports: list[str],
    vdd_net: str = "VDD",
    vss_net: str = "VSS",
) -> tuple[str, int]:
    """Deterministically translate a gate-level `.pnl.v` module 1:1 into a SPICE `.SUBCKT`.

    Uses exact pin ordering from `subckt_pins` (parsed from PDK stdcell SPICE + analog macro SPICE).
    Every instance is emitted verbatim as an `X...` subcircuit call, bypassing Netgen 1.5.133's
    Verilog escaped-identifier buffer limit while preserving 100% electrical fidelity.
    """
    clean = chip.strip_verilog_comments(pnl_text)
    m_mod = re.search(
        rf"\bmodule\s+{re.escape(top_module)}\s*\([^;]*?\)\s*;([\s\S]*?)\bendmodule\b",
        clean,
    )
    if not m_mod:
        raise ValueError(f"Could not locate module {top_module!r} in powered netlist")
    body = m_mod.group(1)

    lines = [
        f"* 1:1 SPICE translation of {top_module}.pnl.v for flattened Netgen LVS",
        f".SUBCKT {top_module} {' '.join(top_ports)}",
    ]

    # Match gate/macro instantiations: `<cell_type> <inst_name> ( <port_conns> );`
    # Handles both regular identifiers and Verilog escaped identifiers (`\foo.bar[0] `).
    inst_rx = re.compile(
        r"(?:^|\n)\s*([A-Za-z_][A-Za-z0-9_]*)\s+(\\[^\s]+|[A-Za-z_][A-Za-z0-9_$]*)\s*\(([\s\S]*?)\)\s*;",
    )
    conn_rx = re.compile(r"\.([A-Za-z_][A-Za-z0-9_]*)\s*\(([^()]*)\)")
    skip_keywords = {
        "module",
        "input",
        "output",
        "inout",
        "wire",
        "reg",
        "assign",
        "supply0",
        "supply1",
    }

    inst_count = 0
    unconn_idx = 0
    for m in inst_rx.finditer(body):
        cell = m.group(1)
        if cell in skip_keywords:
            continue
        inst_name = m.group(2)
        conn_blob = m.group(3)
        if cell not in subckt_pins:
            raise KeyError(
                f"Cell {cell!r} (instance {inst_name!r}) not found in reference SPICE libraries"
            )
        pin_order = subckt_pins[cell]

        port_map: dict[str, list[str]] = {}
        for cm in conn_rx.finditer(conn_blob):
            pname = cm.group(1)
            nets = [_normalize_spice_net(n) for n in _expand_verilog_expr(cm.group(2))]
            port_map[pname] = nets

        # Build scalar pin->net map (expanding bus ports like `.step({n7,...,n0})` -> `step[7]`..`step[0]`)
        bus_groups: dict[str, list[str]] = {}
        for pin in pin_order:
            bm = re.fullmatch(r"([A-Za-z_][A-Za-z0-9_]*)\[\d+\]", pin)
            if bm:
                bus_groups.setdefault(bm.group(1), []).append(pin)

        scalar_map: dict[str, str] = {}
        for pname, nets in port_map.items():
            if pname in bus_groups:
                bus_pins = bus_groups[pname]
                if len(nets) != len(bus_pins):
                    raise ValueError(
                        f"Bus width mismatch on {cell} {inst_name}.{pname}: "
                        f"expected {len(bus_pins)} nets, got {len(nets)}"
                    )
                for bpin, net in zip(bus_pins, nets, strict=True):
                    scalar_map[bpin] = net
            elif len(nets) == 1:
                scalar_map[pname] = nets[0]
            elif len(nets) == 0:
                unconn_idx += 1
                scalar_map[pname] = f"__unconn_{unconn_idx}"
            else:
                raise ValueError(
                    f"Unexpected multi-net connection on scalar pin {cell} {inst_name}.{pname}: {nets}"
                )

        ordered_nets: list[str] = []
        for pin in pin_order:
            if pin in scalar_map:
                ordered_nets.append(scalar_map[pin])
            elif pin in ("VDD", "VNW"):
                ordered_nets.append(vdd_net)
            elif pin in ("VSS", "VPW"):
                ordered_nets.append(vss_net)
            else:
                unconn_idx += 1
                ordered_nets.append(f"__unconn_{unconn_idx}")

        inst_count += 1
        lines.append(
            f"{_sanitize_spice_inst(inst_name, inst_count)} {' '.join(ordered_nets)} {cell}"
        )

    lines.append(f".ENDS {top_module}")
    lines.append("")
    return "\n".join(lines), inst_count


def parse_netgen_lvs_verdict(
    report: str,
    log: str,
    top_module: str,
    *,
    required_cells: tuple[str, ...] = ("sc_adc_ramp_1ch_8b", "r2r_ladder_8bit"),
) -> bool:
    """Evaluate Netgen LVS report strictly, tolerating benign pre-flatten retry summaries.

    When Netgen compares a flat KLayout-extracted analog macro (`sc_adc_ramp_1ch_8b`) against a
    hierarchical schematic instantiating PDK stdcells, Netgen first logs a pre-flatten
    `Number of devices: ... **Mismatch**` summary, then prints `Flattening instances of ...` and
    `Making another compare attempt.`, and finally concludes `Circuits match uniquely.`. Pin
    mismatches inside any `Subcircuit pins:` table, property errors, black-box cells, non-matching
    netlists, or missing cell equivalence declarations still fail closed.
    """
    has_prop_err = (
        "Property errors were found." in report
        or "There were property errors." in report
        or "Property errors were found." in log
    )
    if has_prop_err:
        return False

    # Check every `Subcircuit pins:` section for pin-level `**Mismatch**` markers.
    pin_blocks = re.findall(
        r"Subcircuit pins:\s*\n[\s\S]*?\n-{10,}\n([\s\S]*?)\n-{10,}",
        report,
    )
    has_pin_mismatch = (
        any("**Mismatch**" in blk for blk in pin_blocks)
        or "Pin matching failed" in report
        or "Netlists match with pin mismatches" in report
    )
    if has_pin_mismatch:
        return False

    # Check the final summary block for `top_module` (after any flattening retry).
    top_summaries = re.findall(
        rf"Subcircuit summary:\s*\nCircuit 1:\s*{re.escape(top_module)}\b[\s\S]*?\n-{{10,}}\n([\s\S]*?)\n-{{10,}}",
        report,
    )
    if not top_summaries or "**Mismatch**" in top_summaries[-1]:
        return False

    has_blackbox = (
        "is a black-box" in report
        or "is a black box" in report
        or "black-box" in log.lower()
        or "is a black box" in log.lower()
        or any(f"Cell {cell} (0)" in report for cell in required_cells)
    )
    if has_blackbox:
        return False

    if "Netlists do not match." in report or "Circuits do not match." in report:
        return False

    for cell in (*required_cells, top_module):
        if f"Device classes {cell} and {cell} are equivalent." not in report:
            return False

    nonempty_lines = [ln.strip() for ln in report.splitlines() if ln.strip() and ln.strip() != "."]
    final_line = nonempty_lines[-1] if nonempty_lines else ""
    return final_line in (
        "Circuits match uniquely.",
        "Final result: Circuits match uniquely.",
    )


def verify_flattened_lvs(
    *,
    top_module: str,
    extracted_top_spice: Path,
    pnl_verilog: Path,
    staged_adc_spice: Path,
    staged_dac_spice: Path,
    extracted_adc_spice: Path,
    extracted_dac_spice: Path,
    pdk_root: Path,
    work_dir: Path,
) -> FlattenedLvsResult:
    """Run real flattened zero-blackbox Netgen LVS on `MegaBytebeatChipathon`."""
    netgen_bin = shutil.which("netgen") or shutil.which("netgen-lvs")
    if netgen_bin is None:
        raise FileNotFoundError("netgen / netgen-lvs binary not found on PATH")

    sc_spice = (
        pdk_root / "gf180mcuD/libs.ref/gf180mcu_fd_sc_mcu7t5v0/spice/gf180mcu_fd_sc_mcu7t5v0.spice"
    )
    setup_tcl = pdk_root / "gf180mcuD/libs.tech/netgen/gf180mcuD_setup.tcl"
    for req in (
        sc_spice,
        setup_tcl,
        extracted_top_spice,
        pnl_verilog,
        staged_adc_spice,
        staged_dac_spice,
        extracted_adc_spice,
        extracted_dac_spice,
    ):
        if not req.is_file():
            raise FileNotFoundError(f"Missing required LVS input: {req}")

    work_abs = work_dir.resolve()
    work_abs.mkdir(parents=True, exist_ok=True)

    # Parse exact subcircuit pin orders from PDK stdcells + staged analog XR_ SPICE files.
    sc_spice_text = sc_spice.read_text(encoding="utf-8", errors="replace")
    subckt_pins: dict[str, list[str]] = {}
    subckt_pins.update(parse_spice_subckts(sc_spice_text))
    for sp in (staged_adc_spice, staged_dac_spice):
        subckt_pins.update(parse_spice_subckts(sp.read_text(encoding="utf-8", errors="replace")))

    top_ext_text = extracted_top_spice.read_text(encoding="utf-8", errors="replace")
    top_subckts = parse_spice_subckts(top_ext_text)
    if top_module not in top_subckts:
        raise RuntimeError(f"{extracted_top_spice} missing .subckt {top_module}")
    top_ports = top_subckts[top_module]

    # Align extracted analog FET model names (`nfet_05v0`/`pfet_05v0` vs `nfet_06v0`/`pfet_06v0`)
    # to the active PDK stdcell SPICE so flattened Netgen LVS works across both PDK snapshots.
    ext_adc_text = align_fet_models(
        extracted_adc_spice.read_text(encoding="utf-8", errors="replace"),
        sc_spice_text,
    )
    ext_adc_prepared = work_abs / "sc_adc_ramp_1ch_8b.extracted.lvs.spice"
    ext_adc_prepared.write_text(ext_adc_text, encoding="utf-8")

    # Ensure extracted DAC SPICE uses `.GLOBAL VSS` and exact 10-pin `.SUBCKT r2r_ladder_8bit`
    ext_dac_text = extracted_dac_spice.read_text(encoding="utf-8", errors="replace")
    ext_dac_subckts = parse_spice_subckts(ext_dac_text)
    if "r2r_ladder_8bit" in ext_dac_subckts and "VSS" in ext_dac_subckts["r2r_ladder_8bit"]:
        ext_dac_text = analog.export_substrate_global_lvs_spice(
            ext_dac_text, "r2r_ladder_8bit", bulk_pin="VSS"
        )
    ext_dac_prepared = work_abs / "r2r_ladder_8bit.extracted.lvs.spice"
    ext_dac_prepared.write_text(ext_dac_text, encoding="utf-8")

    # Strip all empty LEF-abstract `.subckt` stubs (stdcells + analog macros) from LibreLane's
    # Magic-extracted top SPICE so `.include`d PDK stdcells and extracted analog macros are never
    # shadowed by empty blackbox definitions.
    drop_stubs = (set(subckt_pins.keys()) | {"sc_adc_ramp_1ch_8b", "r2r_ladder_8bit"}) - {
        top_module
    }
    stripped_top = work_abs / f"{top_module}.stripped.spice"
    stripped_top.write_text(
        strip_empty_subckts(top_ext_text, drop_stubs),
        encoding="utf-8",
    )

    layout_wrapper = work_abs / f"{top_module}.layout.spice"
    layout_wrapper.write_text(
        "\n".join(
            [
                f"* Flattened layout netlist for {top_module}",
                ".GLOBAL VSS",
                f'.include "{sc_spice.resolve()}"',
                f'.include "{ext_adc_prepared.resolve()}"',
                f'.include "{ext_dac_prepared.resolve()}"',
                f'.include "{stripped_top.resolve()}"',
                "",
            ]
        ),
        encoding="utf-8",
    )

    pnl_spice_text, inst_count = pnl_verilog_to_spice(
        pnl_verilog.read_text(encoding="utf-8", errors="replace"),
        top_module,
        subckt_pins,
        top_ports=top_ports,
    )
    pnl_spice = work_abs / f"{top_module}.pnl.spice"
    pnl_spice.write_text(pnl_spice_text, encoding="utf-8")

    schem_wrapper = work_abs / f"{top_module}.schematic.spice"
    schem_wrapper.write_text(
        "\n".join(
            [
                f"* Flattened schematic netlist for {top_module} (staged XR_ SPICE + .pnl.v)",
                ".GLOBAL VSS",
                f'.include "{sc_spice.resolve()}"',
                f'.include "{staged_adc_spice.resolve()}"',
                f'.include "{staged_dac_spice.resolve()}"',
                f'.include "{pnl_spice.resolve()}"',
                "",
            ]
        ),
        encoding="utf-8",
    )

    report_path = work_abs / f"{top_module}.flattened_lvs.out"
    res = subprocess.run(
        [
            netgen_bin,
            "-batch",
            "lvs",
            f"{layout_wrapper} {top_module}",
            f"{schem_wrapper} {top_module}",
            str(setup_tcl.resolve()),
            str(report_path),
        ],
        cwd=work_abs,
        capture_output=True,
        text=True,
    )
    report = (
        report_path.read_text(encoding="utf-8", errors="replace") if report_path.is_file() else ""
    )
    log = res.stdout + res.stderr

    matched = res.returncode == 0 and parse_netgen_lvs_verdict(report, log, top_module)
    return FlattenedLvsResult(
        matched=matched,
        report_path=report_path,
        instance_count=inst_count,
        report_text=report or log,
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--top", default="MegaBytebeatChipathon")
    parser.add_argument("--extracted-top-spice", type=Path, required=True)
    parser.add_argument("--pnl-verilog", type=Path, required=True)
    parser.add_argument("--staged-adc-spice", type=Path, required=True)
    parser.add_argument("--staged-dac-spice", type=Path, required=True)
    parser.add_argument("--extracted-adc-spice", type=Path, required=True)
    parser.add_argument("--extracted-dac-spice", type=Path, required=True)
    parser.add_argument("--pdk-root", type=Path, required=True)
    parser.add_argument("--work-dir", type=Path, required=True)
    parser.add_argument("--summary-file", type=Path, default=None)
    args = parser.parse_args(argv)

    result = verify_flattened_lvs(
        top_module=args.top,
        extracted_top_spice=args.extracted_top_spice,
        pnl_verilog=args.pnl_verilog,
        staged_adc_spice=args.staged_adc_spice,
        staged_dac_spice=args.staged_dac_spice,
        extracted_adc_spice=args.extracted_adc_spice,
        extracted_dac_spice=args.extracted_dac_spice,
        pdk_root=args.pdk_root,
        work_dir=args.work_dir,
    )
    status = "PASS (Circuits match uniquely, 0 blackboxes)" if result.matched else "FAIL"
    print(
        f"[lvs_check] {args.top} flattened Netgen LVS: {status} "
        f"({result.instance_count} instances, report: {result.report_path})"
    )
    if args.summary_file is not None:
        args.summary_file.parent.mkdir(parents=True, exist_ok=True)
        with args.summary_file.open("a", encoding="utf-8") as fh:
            fh.write(
                f"### Flattened Netgen LVS (`{args.top}` — Staged `XR_` SPICE + `.pnl.v`)\n\n"
                f"- **Result**: `{status}`\n"
                f"- **Translated Instances**: `{result.instance_count}`\n"
                f"- **Report**: `{result.report_path}`\n\n"
            )
    if not result.matched:
        tail = "\n".join(result.report_text.splitlines()[-80:])
        print(tail, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
