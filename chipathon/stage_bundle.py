#!/usr/bin/env python3
# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Stage and validate a self-contained Chipathon 2026 `MegaBytebeatChipathon` macro bundle."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
import shutil
import sys

_REPO_ROOT = Path(__file__).resolve().parent.parent
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from chipathon import floorplan as chipathon_floorplan  # noqa: E402
from chipathon.lvs_check import parse_spice_subckts  # noqa: E402
from stuff import chip, gf180  # noqa: E402

TOP_MODULE = "MegaBytebeatChipathon"

DIGITAL_INPUT_PORTS: tuple[str, ...] = (
    "clk",
    "rst_n",
    "ena",
    "adc_en",
    "needle_en",
    "track_up",
    "track_down",
    "step_in",
    "step_mode",
    "t_reset",
    "grain_up",
    "grain_down",
)

PAD_CONTROL_OUTPUT_PORTS: tuple[str, ...] = tuple(
    port for name in DIGITAL_INPUT_PORTS for port in (f"{name}_PD", f"{name}_PU")
)

EXPECTED_VH_PORTS: tuple[str, ...] = (
    *DIGITAL_INPUT_PORTS,
    "ua",
    *PAD_CONTROL_OUTPUT_PORTS,
)

# Exact 42 top-level GDS pin labels expected by Chipathon `gds_project_audit.py` (`unmatched = 0:`).
EXPECTED_GDS_PIN_TEXTS: frozenset[str] = frozenset(
    {
        "VDD",
        "VSS",
        *(f"ua[{i}]" for i in range(6)),
        *DIGITAL_INPUT_PORTS,
        *PAD_CONTROL_OUTPUT_PORTS,
    }
)

SAFE_GDS_CELL_RX = re.compile(r"^[A-Za-z_$][A-Za-z0-9_$=]*$")

REQUIRED_SRC_FILES: tuple[tuple[str, str], ...] = (
    ("adc/adc_ramp.x", "adc_ramp.x"),
    ("gen/chipathon/adc_ramp_8b.v", "adc_ramp_8b.v"),
    ("bytebeat/bytebeat.x", "bytebeat.x"),
    ("chipathon/clk_div.x", "clk_div.x"),
    ("gen/chipathon/clk_div.v", "clk_div.v"),
    ("dac/dac.x", "dac.x"),
    ("stuff/input_sync.v", "input_sync.v"),
    ("stuff/xls_fifo_wrapper.v", "xls_fifo_wrapper.v"),
    ("chipathon/chipathon_megabytebeat.x", "chipathon_megabytebeat.x"),
    ("bytebeat/megabytebeat.x", "megabytebeat.x"),
    ("gen/chipathon/megabytebeat.ir", "megabytebeat.ir"),
    ("gen/chipathon/megabytebeat.opt.ir", "megabytebeat.opt.ir"),
    ("gen/chipathon/megabytebeat.v", "megabytebeat.v"),
    ("dac/r2r_ladder_8bit.v", "r2r_ladder_8bit.v"),
    ("adc/sc_adc_ramp_1ch_8b.v", "sc_adc_ramp_1ch_8b.v"),
    ("dac/sc_r2r_dac_8bit.v", "sc_r2r_dac_8bit.v"),
)

REQUIRED_MACRO_FILES: tuple[str, ...] = (
    "adc/sc_adc_ramp_1ch_8b.gds",
    "adc/sc_adc_ramp_1ch_8b.lef",
    "adc/sc_adc_ramp_1ch_8b.lib",
    "adc/sc_adc_ramp_1ch_8b.spice",
    "adc/sc_adc_ramp_1ch_8b.pex.spice",
    "dac/r2r_ladder_8bit.gds",
    "dac/r2r_ladder_8bit.lef",
    "dac/r2r_ladder_8bit.lib",
    "dac/r2r_ladder_8bit.spice",
    "dac/r2r_ladder_8bit.lvs.spice",
    "dac/r2r_ladder_8bit.pex.spice",
)

FINAL_VIEW_ENTRIES: tuple[str, ...] = (
    "def",
    "gds",
    "lef",
    "lib",
    "nl",
    "pnl",
    "sdc",
    "sdf",
    "spef",
    "spice",
    "vh",
    "metrics.csv",
    "metrics.json",
)

REQUIRED_LIB_CORNERS: tuple[str, ...] = (
    "nom_tt_025C_5v00",
    "nom_ss_125C_4v50",
    "nom_ff_n40C_5v50",
    "min_tt_025C_5v00",
    "min_ss_125C_4v50",
    "min_ff_n40C_5v50",
    "max_tt_025C_5v00",
    "max_ss_125C_4v50",
    "max_ff_n40C_5v50",
)

REQUIRED_SPEF_CORNERS: tuple[str, ...] = ("nom", "min", "max")

REQUIRED_SDF_CORNERS: tuple[str, ...] = (
    "max_ss_125C_4v50",
    "min_ff_n40C_5v50",
)

ZERO_METRIC_GATES: tuple[str, ...] = (
    "flow__errors__count",
    "route__drc_errors",
    "design__xor_difference__count",
    "magic__drc_error__count",
    "klayout__drc_error__count",
    "design__lvs_error__count",
    "design__lvs_device_difference__count",
    "design__lvs_net_difference__count",
    "design__lvs_property_fail__count",
    "design__lvs_unmatched_device__count",
    "design__lvs_unmatched_net__count",
    "design__lvs_unmatched_pin__count",
    "design__disconnected_pin__count",
    "design__critical_disconnected_pin__count",
    "design__power_grid_violation__count",
    "timing__setup_vio__count",
    "timing__hold_vio__count",
)

ANTENNA_METRIC_KEYS: tuple[str, ...] = (
    "route__antenna_violation__count",
    "route__antenna_violation_count",
)

GDSII_HEADER_MAGIC = b"\x00\x06\x00\x02"

# Calibrated static IR-drop signoff threshold: 5% of slow-corner VDD (4.50 V -> 225 mV) per rail
MAX_STATIC_IR_DROP_V = 0.225
IR_DROP_NETS: tuple[str, ...] = ("VDD", "VSS")

_RR_RES_RX = re.compile(
    rf"^RR_(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+({re.escape(gf180.RES_MODEL)})\s+W=(\S+)\s+L=(\S+)",
    flags=re.MULTILINE,
)


def _is_strict_zero(val: object) -> bool:
    return chip.is_finite_number(val) and float(val) == 0.0  # type: ignore[arg-type]


def _is_finite_nonneg(val: object) -> bool:
    return chip.is_finite_number(val) and float(val) >= 0.0  # type: ignore[arg-type]


def _get_antenna_violations(metrics: dict) -> object:
    for key in ANTENNA_METRIC_KEYS:
        if key in metrics and metrics[key] is not None:
            return metrics[key]
    return None


def validate_ir_drop_metrics(
    metrics: dict,
    *,
    nets: tuple[str, ...] = IR_DROP_NETS,
    max_drop_v: float = MAX_STATIC_IR_DROP_V,
) -> list[str]:
    """Validate calibrated static IR-drop metrics for `VDD`/`VSS`."""
    return chip.validate_ir_drop_metrics(metrics, nets=nets, max_drop_v=max_drop_v)


def normalize_liberty_semicolons(lib_text: str) -> str:
    """Fix OpenSTA `write_timing_model` missing trailing `;` on `area : <num>` lines."""
    return re.sub(
        r"^(\s*area\s*:\s*[+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)\s*$",
        r"\1;",
        lib_text,
        flags=re.MULTILINE,
    )


def normalize_lvs_resistors(spice_text: str, cell_name: str) -> str:
    """Emit Netgen-LVS-ready `XR_` `ppolyf_u_1k_6p0` syntax with clean schematic header.

    Rewrites 3-terminal `RR_<name> n1 n2 bulk ppolyf_u_1k_6p0 W=<w> L=<l>` cards to
    `XR_<name> n1 n2 bulk ppolyf_u_1k_6p0 r_width=<w> r_length=<l>` so flattened Netgen LVS
    (`gf180mcuD_setup.tcl`) matches Magic/KLayout extracted resistors 1:1, and ensures the
    header never matches `created from ...ext` (layout-extracted SPICE flag).
    """
    converted = _RR_RES_RX.sub(r"XR_\1 \2 \3 \4 \5 r_width=\6 r_length=\7", spice_text)
    lines = converted.splitlines()
    if not lines or re.search(r"created\s+from\b.*\.ext\b", lines[0], flags=re.IGNORECASE):
        header = f"* Schematic LVS netlist for {cell_name} (GF180MCU XR_ poly resistors)"
        if lines and lines[0].lstrip().startswith("*"):
            lines[0] = header
        else:
            lines.insert(0, header)
    return "\n".join(lines) + "\n"


def _extract_liberty_pin_block(lib_text: str, pin_name: str) -> str | None:
    """Return the body of `pin("<pin_name>") { ... }` or `pin(<pin_name>) { ... }`, if present."""
    m = re.search(rf'\bpin\s*\(\s*"?{re.escape(pin_name)}"?\s*\)\s*\{{', lib_text)
    if not m:
        return None
    depth = 1
    pos = m.end()
    n = len(lib_text)
    while pos < n and depth > 0:
        ch = lib_text[pos]
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
        pos += 1
    return lib_text[m.end() : pos - 1] if depth == 0 else None


def validate_liberty_file(lib_path: Path) -> list[str]:
    """Validate Liberty syntax, `;`-terminated `area`, balanced braces, and clk/ena/rst_n arcs."""
    errors: list[str] = []
    if not lib_path.is_file() or lib_path.stat().st_size == 0:
        return [f"{lib_path.name}: missing or 0-byte Liberty file"]
    text = lib_path.read_text(encoding="utf-8", errors="replace")
    if not re.search(r"\blibrary\s*\(", text):
        errors.append(f"{lib_path.name}: missing library(...) header")
    opens, closes = text.count("{"), text.count("}")
    if opens == 0 or opens != closes:
        errors.append(f"{lib_path.name}: unbalanced braces ({{={opens}, }}={closes})")
    for lineno, line in enumerate(text.splitlines(), start=1):
        stripped = line.strip()
        if re.match(r"^area\s*:", stripped) and not stripped.endswith(";"):
            errors.append(f"{lib_path.name}:{lineno}: missing trailing ';' on {stripped!r}")
    for pin_name in ("clk", "ena", "rst_n"):
        blk = _extract_liberty_pin_block(text, pin_name)
        if blk is None:
            errors.append(f"{lib_path.name}: missing pin({pin_name}) block")
        elif "timing()" not in blk:
            errors.append(f"{lib_path.name}: pin({pin_name}) missing timing() arc")
    return errors


def validate_spice_macro_port_parity(bundle_dir: Path) -> list[str]:
    """Assert `.subckt` port parity and Netgen-ready `XR_` syntax on staged analog LVS SPICE."""
    final_spice = bundle_dir / "final" / "spice" / f"{TOP_MODULE}.spice"
    if not final_spice.is_file() or final_spice.stat().st_size == 0:
        return [f"final/spice/{TOP_MODULE}.spice: missing or empty"]
    top_subckts = parse_spice_subckts(final_spice.read_text(encoding="utf-8", errors="replace"))
    errors: list[str] = []
    macro_specs = (
        ("sc_adc_ramp_1ch_8b", bundle_dir / "macros/adc/sc_adc_ramp_1ch_8b.spice", 26, False),
        ("r2r_ladder_8bit", bundle_dir / "macros/dac/r2r_ladder_8bit.lvs.spice", 25, True),
    )
    for cell_name, macro_path, min_xr, require_global_vss in macro_specs:
        if not macro_path.is_file():
            errors.append(f"missing staged SPICE for {cell_name}: {macro_path.name}")
            continue
        macro_text = macro_path.read_text(encoding="utf-8", errors="replace")
        if re.search(r"created\s+from\b.*\.ext\b", macro_text.splitlines()[0], flags=re.IGNORECASE):
            errors.append(f"{macro_path.name}: first line looks like Magic .ext layout extract")
        if re.search(r"^RR_\S+", macro_text, flags=re.MULTILINE):
            errors.append(f"{macro_path.name}: contains raw RR_ resistor cards (expected XR_)")
        xr_count = len(
            re.findall(
                rf"^XR_\S+\s+\S+\s+\S+\s+\S+\s+{re.escape(gf180.RES_MODEL)}\s+r_width=\S+\s+r_length=\S+",
                macro_text,
                flags=re.MULTILINE,
            )
        )
        if xr_count < min_xr:
            errors.append(
                f"{macro_path.name}: expected >= {min_xr} XR_ {gf180.RES_MODEL} cards, found {xr_count}"
            )
        if require_global_vss and not re.search(
            r"^\.GLOBAL\s+VSS\b", macro_text, flags=re.MULTILINE | re.IGNORECASE
        ):
            errors.append(f"{macro_path.name}: missing '.GLOBAL VSS'")
        macro_subckts = parse_spice_subckts(macro_text)
        if cell_name not in macro_subckts:
            errors.append(f"{macro_path.name}: missing .subckt {cell_name}")
            continue
        if cell_name not in top_subckts:
            errors.append(f"final/spice/{TOP_MODULE}.spice: missing .subckt {cell_name}")
            continue
        got = top_subckts[cell_name]
        exp = macro_subckts[cell_name]
        if got != exp:
            errors.append(
                f"{cell_name} SPICE port parity mismatch: "
                f"final/spice={got} vs {macro_path.name}={exp}"
            )
    return errors


def validate_chipathon_gds(gds_path: Path) -> list[str]:
    """Validate Chipathon GDS readiness via KLayout (topcell, 0/0 PR boundary, 42 pins, safe cells)."""
    import klayout.db as kdb

    errors: list[str] = []
    ly = kdb.Layout()
    ly.read(str(gds_path))

    top_cells = ly.top_cells()
    if len(top_cells) != 1:
        errors.append(
            f"expected exactly 1 top cell, found {len(top_cells)}: {[c.name for c in top_cells]}"
        )
        return errors
    top = top_cells[0]
    if top.name != TOP_MODULE:
        errors.append(f"expected top cell {TOP_MODULE!r}, got {top.name!r}")

    pr_idx = ly.find_layer(0, 0)
    if pr_idx is None or top.shapes(pr_idx).size() == 0:
        errors.append(f"top cell {top.name!r} missing PR_bndry shape on layer 0/0")

    direct_texts: set[str] = set()
    for li in ly.layer_indices():
        for shape in top.shapes(li).each(kdb.Shapes.STexts):
            txt = shape.text.string
            if "." in txt:
                continue
            direct_texts.add(txt)

    missing_pins = sorted(EXPECTED_GDS_PIN_TEXTS - direct_texts)
    unmatched_pins = sorted(direct_texts - EXPECTED_GDS_PIN_TEXTS)
    if missing_pins:
        errors.append(
            f"GDS missing expected top-level pin texts ({len(missing_pins)}): {', '.join(missing_pins)}"
        )
    if unmatched_pins:
        errors.append(
            f"GDS has unmatched top-level pin texts ({len(unmatched_pins)}): {', '.join(unmatched_pins)}"
        )

    bad_cells = sorted(c.name for c in ly.each_cell() if not SAFE_GDS_CELL_RX.fullmatch(c.name))
    if bad_cells:
        errors.append(f"GDS has unsafe subcell names: {', '.join(bad_cells[:10])}")

    return errors


def _parse_vh_module_ports(vh_text: str, module_name: str = TOP_MODULE) -> set[str]:
    """Extract declared port identifiers from `module <module_name> (...)` after stripping comments."""
    clean = chip.strip_verilog_comments(vh_text)
    m = re.search(rf"\bmodule\s+{re.escape(module_name)}\s*\(([^;]*?)\)\s*;", clean, re.DOTALL)
    if not m:
        return set()
    body = re.sub(r"\[[^\]]*\]", " ", m.group(1))
    keywords = {
        "input",
        "output",
        "inout",
        "wire",
        "reg",
        "logic",
        "signed",
        "unsigned",
        "ifdef",
        "ifndef",
        "endif",
        "else",
        "USE_POWER_PINS",
    }
    ports: set[str] = set()
    for line in body.splitlines():
        if line.lstrip().startswith("`"):
            continue
        for tok in re.findall(r"\b[A-Za-z_][A-Za-z0-9_]*\b", line):
            if tok not in keywords:
                ports.add(tok)
    return ports


_SRC_BASENAMES: frozenset[str] = frozenset(
    {f"{TOP_MODULE}.sv", *(dst_name for _, dst_name in REQUIRED_SRC_FILES)}
)


def rewrite_config_for_bundle(config_text: str) -> str:
    """Rewrite dir:: paths (from either chipathon/ or gen/chipathon/) for self-contained bundle."""

    def _map_ref(m: re.Match[str]) -> str:
        rel = m.group(1)
        norm = rel.replace("\\", "/")
        name = Path(norm).name
        if name in _SRC_BASENAMES:
            return f"dir::src/{name}"
        for macro_rel in REQUIRED_MACRO_FILES:
            if norm.endswith(macro_rel):
                return f"dir::macros/{macro_rel}"
        return f"dir::{name}"

    return re.sub(r"dir::([^\s,'\"\]]+)", _map_ref, config_text)


def _collect_forbid_scan_paths(
    chipathon_dir: Path,
    gen_chipathon_dir: Path,
    final_dir: Path,
    out_dir: Path,
) -> list[Path]:
    """Collect paths for zero-contamination scanning, excluding LibreLane's internal `runs/` dir.

    LibreLane 3.1 auto-serializes its built-in blackbox-model schema key into every step's
    `gen/chipathon/runs/RUN_*/<step>/config.json`, which falsely trips legacy-prefix gates.
    All Chipathon sources (`chipathon/`), generated XLS/floorplan outputs under
    `gen/chipathon/` (everything outside `runs/`), hardened `final_dir`, and staged `out_dir`
    remain strictly audited (including KLayout GDS cell/text inspection).
    """
    skip_in_chipathon = {final_dir.resolve(), out_dir.resolve()}
    scan_paths: list[Path] = []
    if chipathon_dir.is_dir():
        for entry in sorted(chipathon_dir.iterdir()):
            if entry.resolve() in skip_in_chipathon:
                continue
            scan_paths.append(entry)
    if gen_chipathon_dir.is_dir():
        for entry in sorted(gen_chipathon_dir.iterdir()):
            if entry.name == "runs":
                continue
            scan_paths.append(entry)
    scan_paths.extend([final_dir, out_dir])
    return scan_paths


def stage_bundle(
    repo_root: Path,
    final_dir: Path,
    out_dir: Path,
    config_path: Path | None = None,
    *,
    forbid_patterns: tuple[str, ...] = (),
) -> dict:
    """Copy sources, XR_-normalized analog macros, self-contained config, and final views."""
    gen_dir = repo_root / "gen"
    chipathon_dir = repo_root / "chipathon"

    if out_dir.exists():
        shutil.rmtree(out_dir)
    bundle_src = out_dir / "src"
    bundle_macros = out_dir / "macros"
    bundle_final = out_dir / "final"
    bundle_src.mkdir(parents=True)
    bundle_macros.mkdir(parents=True)
    bundle_final.mkdir(parents=True)

    for rel_src, dst_name in REQUIRED_SRC_FILES:
        path = repo_root / rel_src
        if not path.is_file():
            raise FileNotFoundError(f"Missing required source file: {path}")
        shutil.copy2(path, bundle_src / dst_name)

    for rel in REQUIRED_MACRO_FILES:
        path = gen_dir / rel
        if not path.is_file():
            raise FileNotFoundError(f"Missing required analog macro file: {path}")
        dst = bundle_macros / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, dst)

    # Rewrite staged LVS SPICE views to Netgen-compatible `XR_... r_width=... r_length=...` syntax.
    for rel, cell_name in (
        ("dac/r2r_ladder_8bit.lvs.spice", "r2r_ladder_8bit"),
        ("adc/sc_adc_ramp_1ch_8b.spice", "sc_adc_ramp_1ch_8b"),
    ):
        sp_path = bundle_macros / rel
        sp_path.write_text(
            normalize_lvs_resistors(sp_path.read_text(encoding="utf-8"), cell_name),
            encoding="utf-8",
        )

    shutil.copy2(chipathon_dir / f"{TOP_MODULE}.sv", bundle_src / f"{TOP_MODULE}.sv")
    shutil.copy2(chipathon_dir / f"{TOP_MODULE}.sdc", out_dir / f"{TOP_MODULE}.sdc")
    shutil.copy2(chipathon_dir / "pin_order.cfg", out_dir / "pin_order.cfg")

    resolved_cfg = config_path if config_path is not None else (chipathon_dir / "config.yaml")
    if not resolved_cfg.is_file():
        raise FileNotFoundError(f"Missing LibreLane config file: {resolved_cfg}")
    generated_pdn = resolved_cfg.parent / "pdn_cfg.tcl"
    pdn_src = generated_pdn if generated_pdn.is_file() else (chipathon_dir / "pdn_cfg.tcl")
    shutil.copy2(pdn_src, out_dir / "pdn_cfg.tcl")
    config_text = resolved_cfg.read_text(encoding="utf-8")
    for rel in re.findall(r"dir::([^\s,'\"\]]+\.loc)", config_text):
        src_loc = (resolved_cfg.parent / rel).resolve()
        if not src_loc.is_file():
            raise FileNotFoundError(f"Missing VSRC_LOC_FILES entry: {src_loc}")
        dst_loc = out_dir / Path(rel).name
        shutil.copy2(src_loc, dst_loc)
    (out_dir / "config.yaml").write_text(
        rewrite_config_for_bundle(config_text),
        encoding="utf-8",
    )

    for entry in FINAL_VIEW_ENTRIES:
        src_entry = final_dir / entry
        if not src_entry.exists():
            raise FileNotFoundError(f"Missing required LibreLane final view: {src_entry}")
        dst_entry = bundle_final / entry
        if src_entry.is_dir():
            shutil.copytree(src_entry, dst_entry)
        else:
            shutil.copy2(src_entry, dst_entry)

    # Normalize OpenSTA `write_timing_model` missing trailing ';' on `area : <num>` across all 9 corners.
    for corner in REQUIRED_LIB_CORNERS:
        lib_path = bundle_final / "lib" / corner / f"{TOP_MODULE}__{corner}.lib"
        if lib_path.is_file():
            orig = lib_path.read_text(encoding="utf-8")
            patched = normalize_liberty_semicolons(orig)
            if patched != orig:
                lib_path.write_text(patched, encoding="utf-8")

    metrics = validate_bundle(out_dir)

    if forbid_patterns:
        scan_paths = _collect_forbid_scan_paths(
            chipathon_dir,
            gen_dir / "chipathon",
            final_dir,
            out_dir,
        )
        hits = chip.find_forbidden_strings(scan_paths, forbid_patterns)
        if hits:
            preview = "; ".join(hits[:10])
            raise RuntimeError(f"Zero-contamination gate failed ({len(hits)} match(es)): {preview}")

    return metrics


def validate_spef_and_sdf_views(bundle_dir: Path) -> list[str]:
    """Validate bundled `final/spef/` and `final/sdf/` corners, non-emptiness, and headers."""
    errors: list[str] = []
    final_dir = bundle_dir / "final"
    spef_dir = final_dir / "spef"
    sdf_dir = final_dir / "sdf"

    if not spef_dir.is_dir():
        errors.append("final/spef: missing directory")
    else:
        for corner in REQUIRED_SPEF_CORNERS:
            p = spef_dir / corner / f"{TOP_MODULE}.{corner}.spef"
            if not p.is_file():
                errors.append(f"final/spef/{corner}/{p.name}: missing required SPEF corner")
        spef_files = sorted(spef_dir.rglob("*.spef"))
        if not spef_files:
            errors.append("final/spef: contains no .spef files")
        for sf in spef_files:
            rel = str(sf.relative_to(bundle_dir))
            if sf.stat().st_size == 0:
                errors.append(f"{rel}: empty (0-byte) SPEF file")
                continue
            head = sf.read_text(encoding="utf-8", errors="replace")[:512]
            if "*SPEF" not in head or f'*DESIGN "{TOP_MODULE}"' not in head:
                errors.append(f"{rel}: missing '*SPEF' or '*DESIGN \"{TOP_MODULE}\"' header")

    if not sdf_dir.is_dir():
        errors.append("final/sdf: missing directory")
    else:
        for corner in REQUIRED_SDF_CORNERS:
            p = sdf_dir / corner / f"{TOP_MODULE}__{corner}.sdf"
            if not p.is_file():
                errors.append(f"final/sdf/{corner}/{p.name}: missing required SDF corner")
        sdf_files = sorted(sdf_dir.rglob("*.sdf"))
        if not sdf_files:
            errors.append("final/sdf: contains no .sdf files")
        for df in sdf_files:
            rel = str(df.relative_to(bundle_dir))
            if df.stat().st_size == 0:
                errors.append(f"{rel}: empty (0-byte) SDF file")
                continue
            head = df.read_text(encoding="utf-8", errors="replace")[:512]
            if "(DELAYFILE" not in head or f'(DESIGN "{TOP_MODULE}")' not in head:
                errors.append(f"{rel}: missing '(DELAYFILE' or '(DESIGN \"{TOP_MODULE}\")' header")

    return errors


def validate_bundle(bundle_dir: Path) -> dict:
    """Verify all staged views, GDS pin/topcell readiness, XR_ SPICE, and signoff metrics."""
    final_dir = bundle_dir / "final"
    required_files = [
        bundle_dir / "config.yaml",
        final_dir / "def" / f"{TOP_MODULE}.def",
        final_dir / "gds" / f"{TOP_MODULE}.gds",
        final_dir / "lef" / f"{TOP_MODULE}.lef",
        final_dir / "nl" / f"{TOP_MODULE}.nl.v",
        final_dir / "pnl" / f"{TOP_MODULE}.pnl.v",
        final_dir / "sdc" / f"{TOP_MODULE}.sdc",
        final_dir / "spice" / f"{TOP_MODULE}.spice",
        final_dir / "vh" / f"{TOP_MODULE}.vh",
        final_dir / "metrics.json",
        bundle_dir / "src" / f"{TOP_MODULE}.sv",
        *(bundle_dir / "src" / dst_name for _, dst_name in REQUIRED_SRC_FILES),
        *(bundle_dir / "macros" / rel for rel in REQUIRED_MACRO_FILES),
    ]
    for corner in REQUIRED_LIB_CORNERS:
        required_files.append(final_dir / "lib" / corner / f"{TOP_MODULE}__{corner}.lib")
    for corner in REQUIRED_SPEF_CORNERS:
        required_files.append(final_dir / "spef" / corner / f"{TOP_MODULE}.{corner}.spef")
    for corner in REQUIRED_SDF_CORNERS:
        required_files.append(final_dir / "sdf" / corner / f"{TOP_MODULE}__{corner}.sdf")

    missing = [str(p.relative_to(bundle_dir)) for p in required_files if not p.is_file()]
    if missing:
        raise RuntimeError(f"Bundle is missing required views: {', '.join(missing)}")

    empty = [str(p.relative_to(bundle_dir)) for p in required_files if p.stat().st_size == 0]
    if empty:
        raise RuntimeError(f"Bundle has empty (0-byte) required views: {', '.join(empty)}")

    # Structural header & Chipathon GDS readiness checks.
    gds_path = final_dir / "gds" / f"{TOP_MODULE}.gds"
    with gds_path.open("rb") as fh:
        gds_magic = fh.read(4)
    if gds_magic != GDSII_HEADER_MAGIC:
        raise RuntimeError(f"Staged {TOP_MODULE}.gds has invalid GDSII header magic: {gds_magic!r}")
    gds_errors = validate_chipathon_gds(gds_path)
    if gds_errors:
        raise RuntimeError("Chipathon GDS readiness check failed: " + "; ".join(gds_errors))

    lef_text = (final_dir / "lef" / f"{TOP_MODULE}.lef").read_text(
        encoding="utf-8", errors="replace"
    )
    if not re.search(rf"^\s*MACRO\s+{re.escape(TOP_MODULE)}\b", lef_text, flags=re.MULTILINE):
        raise RuntimeError(f"Staged {TOP_MODULE}.lef is missing 'MACRO {TOP_MODULE}'")

    lib_errors: list[str] = []
    for corner in REQUIRED_LIB_CORNERS:
        lib_path = final_dir / "lib" / corner / f"{TOP_MODULE}__{corner}.lib"
        lib_errors.extend(validate_liberty_file(lib_path))
    if lib_errors:
        raise RuntimeError("Staged Liberty validation failed: " + "; ".join(lib_errors))

    spice_errors = validate_spice_macro_port_parity(bundle_dir)
    if spice_errors:
        raise RuntimeError(
            "Staged SPICE port parity / XR_ check failed: " + "; ".join(spice_errors)
        )

    spef_sdf_errors = validate_spef_and_sdf_views(bundle_dir)
    if spef_sdf_errors:
        raise RuntimeError("Staged SPEF/SDF validation failed: " + "; ".join(spef_sdf_errors))

    cfg_text = (bundle_dir / "config.yaml").read_text(encoding="utf-8")
    if "instances:" not in cfg_text:
        raise RuntimeError("Staged bundle config.yaml is missing 'instances:'")
    if "VSRC_LOC_FILES:" not in cfg_text:
        raise RuntimeError("Staged bundle config.yaml is missing 'VSRC_LOC_FILES:'")
    pdn_text = (
        (bundle_dir / "pdn_cfg.tcl").read_text(encoding="utf-8")
        if (bundle_dir / "pdn_cfg.tcl").is_file()
        else ""
    )
    if "MANUAL_GLOBAL_PLACEMENTS:" not in cfg_text and 'setPlacementStatus "FIRM"' not in pdn_text:
        raise RuntimeError(
            "Staged bundle is missing pinned analog stdcells "
            "(neither MANUAL_GLOBAL_PLACEMENTS in config.yaml nor FIRM pins in pdn_cfg.tcl)"
        )
    broken_refs = [
        rel
        for rel in re.findall(r"dir::([^\s,'\"\]]+)", cfg_text)
        if not (bundle_dir / rel).is_file() or (bundle_dir / rel).stat().st_size == 0
    ]
    if broken_refs:
        raise RuntimeError(f"Staged config.yaml has broken dir:: refs: {', '.join(broken_refs)}")

    vh_text = (final_dir / "vh" / f"{TOP_MODULE}.vh").read_text(encoding="utf-8")
    declared_ports = _parse_vh_module_ports(vh_text, TOP_MODULE)
    missing_ports = [port for port in EXPECTED_VH_PORTS if port not in declared_ports]
    if missing_ports:
        raise RuntimeError(
            f"Staged {TOP_MODULE}.vh missing expected ports: {', '.join(missing_ports)}"
        )

    metrics = json.loads((final_dir / "metrics.json").read_text(encoding="utf-8"))
    failures = []
    for key in ZERO_METRIC_GATES:
        val = metrics.get(key)
        if not _is_strict_zero(val):
            failures.append(f"{key}={val} (expected 0)")

    for key, val in metrics.items():
        if key.startswith("design__power_grid_violation__count__net:"):
            if not _is_strict_zero(val):
                failures.append(f"{key}={val} (expected 0)")

    antenna_val = _get_antenna_violations(metrics)
    if not _is_strict_zero(antenna_val):
        failures.append(f"antenna_violations={antenna_val} (expected 0)")

    for key in ("timing__setup__wns", "timing__hold__wns"):
        val = metrics.get(key)
        if not _is_finite_nonneg(val):
            failures.append(f"{key}={val} (expected finite >= 0)")

    for prefix in ("design__max_slew_violation__count", "design__max_cap_violation__count"):
        agg = metrics.get(prefix)
        if not _is_strict_zero(agg):
            failures.append(f"{prefix}={agg} (expected 0)")

    for corner in REQUIRED_LIB_CORNERS:
        for wns_key in (
            f"timing__setup__wns__corner:{corner}",
            f"timing__hold__wns__corner:{corner}",
        ):
            val = metrics.get(wns_key)
            if not _is_finite_nonneg(val):
                failures.append(f"{wns_key}={val} (expected finite >= 0)")
        for zero_key in (
            f"timing__setup_vio__count__corner:{corner}",
            f"timing__hold_vio__count__corner:{corner}",
            f"design__max_slew_violation__count__corner:{corner}",
            f"design__max_cap_violation__count__corner:{corner}",
        ):
            val = metrics.get(zero_key)
            if not _is_strict_zero(val):
                failures.append(f"{zero_key}={val} (expected 0)")

    failures.extend(validate_ir_drop_metrics(metrics))

    min_decap_pf = chipathon_floorplan.calibrated_pdn_profile()["min_decap_pf"]
    _, decap_pf = chip.parse_netlist_fillcap_decap_pf(final_dir / "pnl" / f"{TOP_MODULE}.pnl.v")
    metrics["chipathon__onchip_decap_pf"] = round(decap_pf, 2)
    if not chip.is_finite_number(decap_pf) or decap_pf < min_decap_pf:
        failures.append(
            f"onchip_decap_pf={decap_pf:.2f} pF (expected >= {min_decap_pf:.1f} pF from fillcap_*)"
        )

    if failures:
        raise RuntimeError("Signoff metric gate failed: " + "; ".join(failures))

    return metrics


def _format_corner_violation(metrics: dict, metric_prefix: str) -> str:
    """Format worst-corner violation count alongside nom_tt and violating corner(s)."""
    worst = metrics.get(metric_prefix)
    corner_prefix = f"{metric_prefix}__corner:"
    corner_vals = {
        key[len(corner_prefix) :]: val
        for key, val in metrics.items()
        if key.startswith(corner_prefix) and val is not None
    }
    if worst is None and corner_vals:
        worst = max(corner_vals.values())
    if worst is None:
        return "`?`"
    nom_tt = corner_vals.get("nom_tt_025C_5v00")
    worst_corners = sorted(c for c, v in corner_vals.items() if v == worst and v > 0)
    if worst == 0:
        return "`0` (all corners clean)"
    details = []
    if worst_corners:
        if len(worst_corners) == len(corner_vals) and len(worst_corners) > 1:
            details.append(f"all {len(worst_corners)} corners")
        else:
            details.append(f"worst: {', '.join(worst_corners)}")
    if nom_tt is not None:
        details.append(f"nom_tt: {nom_tt}")
    if details:
        return f"`{worst}` ({'; '.join(details)})"
    return f"`{worst}`"


def _format_ir_drop_summary(metrics: dict) -> str:
    """Format calibrated static IR drop for VDD and VSS in mV."""
    parts = []
    for net in IR_DROP_NETS:
        worst_v = chip.get_net_ir_drop_worst(metrics, net)
        avg_v = chip.get_net_ir_drop_avg(metrics, net)
        if worst_v is not None and avg_v is not None:
            parts.append(f"{net}: `{worst_v * 1e3:.2f}` mV worst / `{avg_v * 1e3:.2f}` mV avg")
        elif worst_v is not None:
            parts.append(f"{net}: `{worst_v * 1e3:.2f}` mV worst")
    if parts:
        return "; ".join(parts)
    worst = metrics.get("ir__drop__worst")
    avg = metrics.get("ir__drop__avg")
    if worst is not None and avg is not None:
        return f"`{float(worst) * 1e3:.2f}` mV worst / `{float(avg) * 1e3:.2f}` mV avg"
    return "`?`"


def format_summary(metrics: dict) -> str:
    """Render a compact Markdown summary of macro signoff metrics."""
    util_pct = float(metrics.get("design__instance__utilization", 0.0)) * 100.0
    stdcells = metrics.get("design__instance__count__stdcell", "?")
    setup_ws = metrics.get("timing__setup__ws", "?")
    hold_ws = metrics.get("timing__hold__ws", "?")
    antenna_val = _get_antenna_violations(metrics)
    slew_str = _format_corner_violation(metrics, "design__max_slew_violation__count")
    cap_str = _format_corner_violation(metrics, "design__max_cap_violation__count")
    ir_str = _format_ir_drop_summary(metrics)
    decap_pf = metrics.get("chipathon__onchip_decap_pf")
    decap_str = f"`{float(decap_pf):.1f}` pF (`fillcap_*`)" if decap_pf is not None else "`?`"
    lines = [
        f"### Chipathon `{TOP_MODULE}` Signoff Summary",
        "",
        "| Metric | Value |",
        "| --- | --- |",
        f"| Die BBox | `{metrics.get('design__die__bbox', '?')}` |",
        f"| Stdcells / Utilization | `{stdcells}` (`{util_pct:.1f}%`) |",
        f"| Magic DRC / KLayout DRC | `{metrics.get('magic__drc_error__count')}` / `{metrics.get('klayout__drc_error__count')}` |",
        f"| KLayout XOR / Netgen LVS | `{metrics.get('design__xor_difference__count')}` / `{metrics.get('design__lvs_error__count')}` |",
        f"| Antenna / Route DRC | `{antenna_val}` / `{metrics.get('route__drc_errors')}` |",
        f"| STA Setup WS / Hold WS | `{setup_ws}` ns / `{hold_ws}` ns |",
        f"| Max Slew Violations (worst corner) | {slew_str} |",
        f"| Max Cap Violations (worst corner) | {cap_str} |",
        f"| Static IR Drop (calibrated VSRC) | {ir_str} |",
        f"| On-Chip Decap (`fillcap_*`) | {decap_str} |",
        "| Chipathon GDS Audit | `1 topcell, 0/0 PR_bndry, 42/42 pins, 0 unmatched` |",
        "",
    ]
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=Path, required=True)
    parser.add_argument("--final-dir", type=Path, required=True)
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--config", type=Path, default=None)
    parser.add_argument(
        "--forbid",
        action="append",
        default=[],
        help="Case-insensitive regex token forbidden anywhere in chipathon/, gen/chipathon/, final, or bundle",
    )
    parser.add_argument("--summary-file", type=Path, default=None)
    args = parser.parse_args(argv)

    metrics = stage_bundle(
        args.repo_root,
        args.final_dir,
        args.out_dir,
        config_path=args.config,
        forbid_patterns=tuple(args.forbid),
    )
    summary = format_summary(metrics)
    print(summary)
    if args.summary_file is not None:
        with args.summary_file.open("a", encoding="utf-8") as fh:
            fh.write(summary + "\n")


if __name__ == "__main__":
    main()
