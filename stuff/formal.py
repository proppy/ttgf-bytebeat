# Copyright 2025-2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0

"""Formal equivalence verification (XLS IR, RTL-to-Gate SEC & Post-PnR LEC).

End-to-end formal verification chain for GF180MCU mixed-signal tapeouts:

```
DSLX (*.x)
  --[ir_converter_main + opt_main]--> XLS IR (.ir -> .opt.ir)
      Checked by XLS `check_ir_equivalence_main` (:func:`verify_xls_ir_equiv`)
      for combinational functions and bounded (`--activation_count`) leaf procs.
  --[codegen_main]--> Behavioral Verilog/SystemVerilog (*.v / *.sv)
      Checked against GF180MCU gates via Kepler Formal (:func:`verify_rtl_sec`):
      - Unbounded PDR dual-rail SEC directly via Slang->Naja for control/CDC/divider
        blocks (`clk_div`, `input_sync`) with zero Yosys passes on the RTL side.
      - Bit-blasted DFF-aligned RTL-to-Gate induction (`dff_aligned=True`) for
        wider synchronous-reset XLS FSMs (`adc_ramp_8b`, `megabytebeat`),
        using ``pyosys`` ``read_slang`` + ``proc; memory_map; opt_clean`` (zero
        ``opt``/``fsm``/``techmap``/``dfflibmap``/``abc`` passes on the reference)
        to lower exhaustive ``priority_sel_*`` and unpacked register arrays cleanly
        without regex RTL rewrites before proving 1:1 ``D``/``CLK``/PO/analog-boundary
        equivalence against GF180MCU gates.
  --[Yosys synthesis (LibreLane)]--> Post-synthesis netlist (*-yosys-synthesis/<top>.nl.v)
  --[OpenROAD PnR]--> Post-PnR netlists (final/nl/<top>.nl.v & final/pnl/<top>.pnl.v)
      Checked by Kepler Formal Gate-Level LEC (:func:`verify_gate_lec`), proving
      exact equivalence across CTS/resizer/PG/physical-cell transforms with
      `allow_boundary_mismatch=False` across all analog macros (`r2r_ladder_*`,
      `sc_adc_ramp_*`) and `min_dffs` non-vacuity floors.
```

GF180MCU mixed-signal handling shared across flows:
- Replaces GF180MCU ``icgtp_{1,2,4}`` Liberty ``statetable`` cells (which Naja
  otherwise leaves uninitialized) with a SEC-verified 4-gate structural model
  (``inv_1`` + ``or2_1`` + ``latq_1`` + ``and2_1``).
- Strips power/ground pins (``VDD``, ``VSS``, ``VNW``, ``VPW``, ``VPWR``,
  ``VGND``, ``VDD_BB``) from ``.pnl.v`` netlists (both LEC and ``--gate-netlist`` SEC).
- Removes physical-only cells (``__fill*``, ``__endcap``, ``__antenna``).
- Splits top-level ``inout ua`` buses into directional ``ua_in_*`` / ``ua_out_*``
  scalar ports so analog macro boundary output pins are single-driver.
- Auto-discovers and pairs all analog macro instances (``r2r_ladder_*`` and
  ``sc_adc_ramp_*``) with ``set_as_boundary`` and ``allow_boundary_mismatch=False``.
"""

from __future__ import annotations

import argparse
from contextlib import contextmanager
from dataclasses import dataclass
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Iterable, Iterator, Sequence

import kepler_formal as kf
import najaeda.naja as naja

PG_PINS: frozenset[str] = frozenset({"VDD", "VSS", "VNW", "VPW", "VPWR", "VGND", "VDD_BB"})
PHYSICAL_CELL_MARKERS: tuple[str, ...] = ("__fill", "__endcap", "__antenna")
ICGTP_CELLS: tuple[str, ...] = (
    "gf180mcu_fd_sc_mcu7t5v0__icgtp_1",
    "gf180mcu_fd_sc_mcu7t5v0__icgtp_2",
    "gf180mcu_fd_sc_mcu7t5v0__icgtp_4",
)
DEFAULT_BOUNDARY_PREFIXES: tuple[str, ...] = ("r2r_ladder_", "sc_adc_ramp_")


@dataclass(frozen=True)
class TargetSpec:
    """Tapeout target metadata for mixed-signal gate-level LEC."""

    name: str
    top_module: str
    ua_in_bits: tuple[int, ...]
    ua_out_bits: tuple[int, ...]
    expected_boundaries: int
    min_dffs: int
    pdk_lib_name: str


TARGETS: dict[str, TargetSpec] = {
    "tinytapeout": TargetSpec(
        name="tinytapeout",
        top_module="tt_um_proppy_megabytebeat",
        ua_in_bits=(0, 1, 2, 3),
        ua_out_bits=(4, 5),
        expected_boundaries=6,
        min_dffs=100,
        pdk_lib_name="gf180mcu_fd_sc_mcu7t5v0__tt_025C_3v30.lib",
    ),
    "ishikai": TargetSpec(
        name="ishikai",
        top_module="megabytebeat_macro",
        ua_in_bits=(0, 1, 2, 3, 4),
        ua_out_bits=(5,),
        expected_boundaries=6,
        min_dffs=180,
        pdk_lib_name="gf180mcu_fd_sc_mcu7t5v0__tt_025C_5v00.lib",
    ),
    "chipathon": TargetSpec(
        name="chipathon",
        top_module="MegaBytebeatChipathon",
        ua_in_bits=(0, 1, 2, 3, 4),
        ua_out_bits=(5,),
        expected_boundaries=6,
        min_dffs=180,
        pdk_lib_name="gf180mcu_fd_sc_mcu7t5v0__tt_025C_5v00.lib",
    ),
}


@dataclass(frozen=True)
class LecResult:
    """Result of a Kepler Formal gate-level LEC proof."""

    equivalent: bool
    status: str
    design1_label: str
    design2_label: str
    boundary_count: int
    dff_count: int
    removed_physical_cells: tuple[int, int]
    elapsed_s: float
    diagnostics: str = ""


@dataclass(frozen=True)
class SecResult:
    """Result of a Kepler Formal RTL-to-Gate SEC (or DFF-aligned induction) proof."""

    equivalent: bool
    status: str
    top_module: str
    proven_outputs: int
    total_outputs: int
    bound: int | None
    elapsed_s: float
    diagnostics: str = ""
    dff_count: int = 0
    boundary_count: int = 0
    method: str = "sec"


@dataclass(frozen=True)
class IrEquivResult:
    """Result of an XLS ``check_ir_equivalence_main`` proof between two ``.ir`` files."""

    equivalent: bool
    status: str
    top: str
    activation_count: int | None
    elapsed_s: float
    diagnostics: str = ""


@contextmanager
def _temp_working_dir() -> Iterator[Path]:
    """Run Naja/Kepler Formal inside a temporary directory so CWD stays clean."""
    orig_cwd = os.getcwd()
    with tempfile.TemporaryDirectory(prefix="kepler_formal_") as td:
        td_path = Path(td)
        os.chdir(td_path)
        try:
            yield td_path
        finally:
            os.chdir(orig_cwd)


def strip_pg_verilog(text: str, pg_pins: Iterable[str] = PG_PINS) -> str:
    """Strip power/ground pins and top-level PG ports from a post-PnR ``.pnl.v`` netlist."""
    pins = sorted(set(pg_pins))
    if not pins:
        return text
    pg_pat = "|".join(re.escape(p) for p in pins)
    # Remove PG connections on cell instances (trailing, leading, or sole pin).
    text = re.sub(rf",\s*\.(?:{pg_pat})\s*\([^)]*\)", "", text)
    text = re.sub(rf"\.(?:{pg_pat})\s*\([^)]*\)\s*,", "", text)
    text = re.sub(rf"\.(?:{pg_pat})\s*\([^)]*\)", "", text)
    # Remove top-level PG port/wire declarations.
    text = re.sub(rf"^\s*(?:inout|input|output|wire)\s+(?:{pg_pat})\s*;\s*$", "", text, flags=re.M)

    # Remove top-level PG ports from the module header port list.
    pin_set = set(pins)

    def _clean_header(match: re.Match[str]) -> str:
        raw_ports = [p.strip() for p in match.group(2).split(",")]
        kept = [p for p in raw_ports if p and p.split()[-1] not in pin_set]
        return f"{match.group(1)}({', '.join(kept)});"

    text = re.sub(r"(module\s+\w+\s*)\(([^;]*?)\)\s*;", _clean_header, text, count=1, flags=re.S)
    return text


def has_pg_ports(text: str, pg_pins: Iterable[str] = PG_PINS) -> bool:
    """Return True if a Verilog netlist contains top-level PG ports or PG pin connections."""
    pg_pat = "|".join(re.escape(p) for p in sorted(set(pg_pins)))
    return bool(re.search(rf"\.(?:{pg_pat})\s*\(", text))


def strip_liberty_cells(lib_text: str, cell_names: set[str]) -> str:
    """Remove named ``cell(...) { ... }`` blocks from a Liberty file using brace matching."""
    out: list[str] = []
    i = 0
    n = len(lib_text)
    pat = re.compile(r'cell\s*\(\s*"?([^\s")]+)"?\s*\)\s*\{')
    while i < n:
        match = pat.search(lib_text, i)
        if not match:
            out.append(lib_text[i:])
            break
        if match.group(1) not in cell_names:
            out.append(lib_text[i : match.end()])
            i = match.end()
            continue
        out.append(lib_text[i : match.start()])
        depth = 1
        j = match.end()
        while j < n and depth > 0:
            ch = lib_text[j]
            if ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
            j += 1
        i = j
    return "".join(out)


def icg_structural_verilog(cell_names: Iterable[str] = ICGTP_CELLS) -> str:
    """Build SEC-verified 4-gate structural Verilog models for GF180MCU ``icgtp_*`` cells.

    GF180MCU Liberty models ``icgtp_{1,2,4}`` via ``statetable("CLK E TE", "IQ2 IQN2")``
    which Naja's Liberty loader leaves uninitialized. This decomposition uses GF180MCU
    ``inv_1`` + ``or2_1`` + ``latq_1`` + ``and2_1`` (low-phase transparent latch + AND gate),
    matching ``latch_posedge_precontrol`` identically.
    """
    blocks: list[str] = []
    for name in cell_names:
        blocks.append(
            f"module {name} (input CLK, input E, input TE, output Q);\n"
            "  wire clk_n, en_or, en_lat;\n"
            "  gf180mcu_fd_sc_mcu7t5v0__inv_1 u_inv (.I(CLK), .ZN(clk_n));\n"
            "  gf180mcu_fd_sc_mcu7t5v0__or2_1 u_or (.A1(E), .A2(TE), .Z(en_or));\n"
            "  gf180mcu_fd_sc_mcu7t5v0__latq_1 u_lat (.D(en_or), .E(clk_n), .Q(en_lat));\n"
            "  gf180mcu_fd_sc_mcu7t5v0__and2_1 u_and (.A1(CLK), .A2(en_lat), .Z(Q));\n"
            "endmodule\n"
        )
    return "\n".join(blocks)


def find_pdk_liberty(lib_name: str, pdk_root: Path | None = None) -> Path:
    """Locate a GF180MCU stdcell Liberty file under ``pdk_root``, ``$PDK_ROOT``, or ``~/.ciel``."""
    rel = Path("gf180mcuD/libs.ref/gf180mcu_fd_sc_mcu7t5v0/lib") / lib_name
    candidates: list[Path] = []
    if pdk_root is not None:
        candidates.append(pdk_root / rel)
    env_pdk = os.environ.get("PDK_ROOT")
    if env_pdk:
        candidates.append(Path(env_pdk) / rel)
    ciel_dir = Path.home() / ".ciel" / "ciel" / "gf180mcu" / "versions"
    if ciel_dir.is_dir():
        for ver in sorted(ciel_dir.iterdir(), reverse=True):
            candidates.append(ver / rel)
    for cand in candidates:
        if cand.is_file():
            return cand.resolve()
    searched = ", ".join(str(c) for c in candidates) or "(none)"
    raise FileNotFoundError(f"Could not find GF180MCU Liberty {lib_name!r}; searched: {searched}")


def find_postsynth_netlist(runs_dir: Path, top_module: str) -> Path:
    """Locate the latest LibreLane ``*-yosys-synthesis/<top_module>.nl.v`` under ``runs_dir``."""
    if not runs_dir.is_dir():
        raise FileNotFoundError(f"LibreLane runs directory does not exist: {runs_dir}")
    matches = sorted(
        runs_dir.glob(f"RUN_*/*-yosys-synthesis/{top_module}.nl.v"),
        key=lambda p: p.stat().st_mtime,
        reverse=True,
    )
    if not matches:
        raise FileNotFoundError(
            f"No post-synthesis netlist matching RUN_*/*-yosys-synthesis/{top_module}.nl.v in {runs_dir}"
        )
    return matches[0].resolve()


def _prepare_liberty_and_icg(
    pdk_lib: Path,
    netlist_text: str,
    work_dir: Path,
    tag: str,
) -> tuple[Path, Path | None]:
    """Strip used ``icgtp_*`` statetable cells from a temp Liberty copy and emit structural models.

    Only emits modules actually referenced in ``netlist_text`` so Naja's single-root
    top-module detection never sees unused uninstantiated ICG modules.
    """
    used_icgs = [c for c in ICGTP_CELLS if re.search(rf"\b{re.escape(c)}\b", netlist_text)]
    if not used_icgs:
        return pdk_lib, None
    lib_text = pdk_lib.read_text()
    present_icgs = [
        c for c in used_icgs if re.search(rf'\bcell\s*\(\s*"?{re.escape(c)}"?\s*\)', lib_text)
    ]
    if not present_icgs:
        return pdk_lib, None
    patched_lib = work_dir / f"{tag}_{pdk_lib.stem}_patched.lib"
    patched_lib.write_text(strip_liberty_cells(lib_text, set(present_icgs)))
    icg_v = work_dir / f"{tag}_gf180mcu_icg_models.v"
    icg_v.write_text(icg_structural_verilog(present_icgs))
    return patched_lib, icg_v


def _remove_physical_cells(top: naja.SNLDesign) -> int:
    """Destroy filler, endcap, and antenna-diode instances in a NajaEDA design."""
    removed = 0
    for inst in list(top.getInstances()):
        model_name = inst.getModel().getName()
        if any(marker in model_name for marker in PHYSICAL_CELL_MARKERS):
            inst.destroy()
            removed += 1
    return removed


def _split_ua_bus(
    top: naja.SNLDesign,
    ua_in_bits: Sequence[int],
    ua_out_bits: Sequence[int],
) -> None:
    """Replace top-level ``inout ua`` bus with directional ``ua_in_*`` / ``ua_out_*`` scalar ports."""
    if not ua_in_bits and not ua_out_bits:
        return
    ua = top.getBusTerm("ua")
    if ua is None:
        return
    in_set = set(ua_in_bits)
    out_set = set(ua_out_bits)
    if in_set & out_set:
        raise ValueError(f"Overlapping ua_in_bits and ua_out_bits: {sorted(in_set & out_set)}")
    bit_nets = {bit.getBit(): bit.getNet() for bit in ua.getBits()}
    ua.destroy()
    for idx in sorted(bit_nets):
        net = bit_nets[idx]
        if idx in in_set:
            term = naja.SNLScalarTerm.create(top, naja.SNLTerm.Direction.Input, f"ua_in_{idx}")
            if net is not None:
                term.setNet(net)
        elif idx in out_set:
            term = naja.SNLScalarTerm.create(top, naja.SNLTerm.Direction.Output, f"ua_out_{idx}")
            if net is not None:
                term.setNet(net)


def _find_boundary_instances(
    top: naja.SNLDesign,
    prefixes: Sequence[str],
    *,
    leaf_only: bool = False,
) -> list[str]:
    """Return sorted top-relative paths of instances whose model matches ``prefixes``."""
    out: list[str] = []

    def _walk(design: naja.SNLDesign, prefix: str) -> None:
        for inst in design.getInstances():
            model = inst.getModel()
            path = f"{prefix}/{inst.getName()}" if prefix else inst.getName()
            has_children = not model.isPrimitive() and any(True for _ in model.getInstances())
            if any(model.getName().startswith(pref) for pref in prefixes):
                if not (leaf_only and has_children):
                    out.append(path)
            if has_children:
                _walk(model, path)

    _walk(top, "")
    return sorted(out)


def _dff_instances(top: naja.SNLDesign) -> list[naja.SNLInstance]:
    """Return all flip-flop instances in a flat GF180MCU design."""
    return [inst for inst in top.getInstances() if "__dff" in inst.getModel().getName()]


def _dff_q_net_name(inst: naja.SNLInstance) -> str | None:
    """Return the Q-pin net name for a flip-flop instance, if uniquely named."""
    for iterm in inst.getInstTerms():
        if iterm.getBitTerm().getName() == "Q":
            net = iterm.getNet()
            return net.getName() if net is not None else None
    return None


def _align_dff_names(d1: naja.SNLDesign, d2: naja.SNLDesign) -> int:
    """Verify DFF count parity and canonicalize by Q-net only if instance names differ."""
    dffs1 = _dff_instances(d1)
    dffs2 = _dff_instances(d2)
    if len(dffs1) != len(dffs2):
        raise ValueError(f"DFF count mismatch: design1 has {len(dffs1)}, design2 has {len(dffs2)}")
    names1 = {inst.getName() for inst in dffs1}
    names2 = {inst.getName() for inst in dffs2}
    if names1 == names2:
        return len(dffs1)

    # Cross-synthesis fallback: rename DFFs by unique Q-net name if both sets match 1-to-1.
    q1 = [_dff_q_net_name(inst) for inst in dffs1]
    q2 = [_dff_q_net_name(inst) for inst in dffs2]
    if None not in q1 and None not in q2 and len(set(q1)) == len(q1) and set(q1) == set(q2):
        for inst, qname in zip(dffs1, q1):
            inst.setName(f"__dff__{qname}")
        for inst, qname in zip(dffs2, q2):
            inst.setName(f"__dff__{qname}")
    return len(dffs1)


def verify_gate_lec(
    design1: Path,
    design2: Path,
    pdk_lib: Path,
    macro_libs: Sequence[Path] = (),
    *,
    ua_in_bits: Sequence[int] = (),
    ua_out_bits: Sequence[int] = (),
    boundary_prefixes: Sequence[str] = DEFAULT_BOUNDARY_PREFIXES,
    expected_boundaries: int | None = None,
    min_dffs: int = 0,
    strip_pg: bool | None = None,
    design1_label: str | None = None,
    design2_label: str | None = None,
) -> LecResult:
    """Run Kepler Formal gate-level LEC between ``design1`` and ``design2``."""
    d1_path = design1.resolve()
    d2_path = design2.resolve()
    pdk_path = pdk_lib.resolve()
    macro_paths = [p.resolve() for p in macro_libs]
    label1 = design1_label or d1_path.name
    label2 = design2_label or d2_path.name

    t0 = time.monotonic()
    with _temp_working_dir() as td:

        def _stage_netlist(src: Path, tag: str) -> tuple[Path, str]:
            text = src.read_text()
            should_strip = (
                strip_pg
                if strip_pg is not None
                else (src.name.endswith(".pnl.v") or has_pg_ports(text))
            )
            if not should_strip:
                return src, text
            stripped = strip_pg_verilog(text)
            out = td / f"{tag}_nopg.v"
            out.write_text(stripped)
            return out, stripped

        staged1, text1 = _stage_netlist(d1_path, "d1")
        staged2, text2 = _stage_netlist(d2_path, "d2")

        universe = naja.NLUniverse.create()
        try:

            def _load(staged: Path, text: str, tag: str) -> tuple[naja.SNLDesign, int]:
                patched_lib, icg_v = _prepare_liberty_and_icg(pdk_path, text, td, tag)
                lib_list = [str(patched_lib), *[str(p) for p in macro_paths]]
                db = naja.NLDB.create(universe)
                db.loadLibertyPrimitives(lib_list)
                v_files = [str(icg_v), str(staged)] if icg_v is not None else [str(staged)]
                db.loadGateLevelVerilog(v_files)
                top = db.getTopDesign()
                if top is None:
                    raise RuntimeError(f"Failed to load top design from {staged}")
                removed = _remove_physical_cells(top)
                _split_ua_bus(top, ua_in_bits, ua_out_bits)
                return top, removed

            top1, rem1 = _load(staged1, text1, "d1")
            top2, rem2 = _load(staged2, text2, "d2")

            b1 = _find_boundary_instances(top1, boundary_prefixes)
            b2 = _find_boundary_instances(top2, boundary_prefixes)
            if b1 != b2:
                only1 = sorted(set(b1) - set(b2))
                only2 = sorted(set(b2) - set(b1))
                raise ValueError(
                    f"Passive boundary mismatch: design1-only={only1}, design2-only={only2}"
                )
            if expected_boundaries is not None and len(b1) != expected_boundaries:
                raise ValueError(
                    f"Expected {expected_boundaries} passive boundaries, found {len(b1)}: {b1}"
                )

            dff_count = _align_dff_names(top1, top2)
            if dff_count < min_dffs:
                raise ValueError(f"Expected at least {min_dffs} DFFs, found {dff_count}")

            opts = kf.VerificationOptions(
                mode=kf.VerificationMode.LEC,
                allow_boundary_mismatch=False,
                set_as_boundary=[(name, name) for name in b1],
                log_file=str(td / "kepler_lec.log"),
            )
            res = kf.verify_designs(kf.from_najaeda(top1), kf.from_najaeda(top2), options=opts)
            elapsed = time.monotonic() - t0
            return LecResult(
                equivalent=bool(res.equivalent),
                status=res.status.name,
                design1_label=label1,
                design2_label=label2,
                boundary_count=len(b1),
                dff_count=dff_count,
                removed_physical_cells=(rem1, rem2),
                elapsed_s=elapsed,
                diagnostics=res.reason or "",
            )
        finally:
            universe.destroy()


def _run_pyosys_subprocess(passes: Sequence[str]) -> None:
    """Execute ``pyosys`` passes in a clean subprocess.

    Isolating ``pyosys`` ``read_slang`` in a child process avoids C++ ``libslang`` global
    symbol collisions with ``najaeda``'s embedded Slang elaborator in the parent process.
    """
    script = (
        "import json, sys\n"
        "from pyosys import libyosys as ys\n"
        "d = ys.Design()\n"
        "for cmd in json.loads(sys.argv[1]):\n"
        "    ys.run_pass(cmd, d)\n"
    )
    proc = subprocess.run(
        [sys.executable, "-c", script, json.dumps(list(passes))],
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        tail = (proc.stderr or proc.stdout)[-2000:]
        raise RuntimeError(f"pyosys subprocess failed (rc={proc.returncode}):\n{tail}")


def elaborate_rtl_with_slang(
    rtl_files: Sequence[Path],
    top_module: str,
    out_v: Path,
    *,
    defines: Sequence[str] = (),
    params: Sequence[tuple[str, str]] = (),
) -> list[Path]:
    """Elaborate SystemVerilog/Verilog RTL via ``pyosys`` ``read_slang`` + ``proc; memory_map``.

    Replaces regex-based RTL transforms (XLS ``priority_sel_*`` X-default rewriting and
    unpacked register-array flattening) with Slang's full AST elaborator and Yosys's
    semantics-preserving ``memory_map`` pass. Intentionally omits ``opt``, ``fsm``,
    ``techmap``, ``dfflibmap``, and ``abc`` so the entire synthesis/optimization pipeline
    remains independently verified against the Slang-elaborated reference.

    Returns the list of staged Verilog files (the elaborated design plus an optional
    ``-blackboxes`` stub file when blackbox analog macros are present).
    """
    def_flags = " ".join(f"-D{d}" for d in defines)
    param_flags = " ".join(f"-G {k}={v}" for k, v in params)
    files_arg = " ".join(str(p.resolve()) for p in rtl_files)
    out_resolved = out_v.resolve()
    bb_resolved = out_resolved.with_name(f"{out_resolved.stem}.bb.v")

    _run_pyosys_subprocess(
        [
            f"read_slang --top {top_module} {def_flags} {param_flags} {files_arg}",
            "proc; memory_map; opt_clean",
            f"write_verilog -noattr {out_resolved}",
            f"write_verilog -noattr -blackboxes {bb_resolved}",
        ]
    )
    staged = [out_resolved]
    if bb_resolved.is_file() and re.search(r"^\s*module\s+", bb_resolved.read_text(), flags=re.M):
        staged.insert(0, bb_resolved)
    return staged


def _count_primary_output_bits(top: naja.SNLDesign) -> int:
    """Count top-level output (and inout) scalar/bus terminal bits."""
    total = 0
    for term in top.getTerms():
        if term.getDirection() == naja.SNLTerm.Direction.Input:
            continue
        if isinstance(term, naja.SNLBusTerm):
            total += len(list(term.getBits()))
        else:
            total += 1
    return total


def _canonical_dff_key(q_net: naja.SNLNet) -> tuple[str, int | None]:
    """Canonicalize a flip-flop Q-net across Slang->Naja RTL and Yosys gate netlists.

    Traces through single-output Naja ``assign`` buffers to detect registers directly
    aliasing a top-level output port (which Yosys folds onto the output port net) and
    normalizes Yosys array-element net names (``\\foo[0]`` / ``foo[0]`` -> ``foo__0``).
    """
    visited: set[int] = set()
    queue: list[naja.SNLNet] = [q_net]
    port_hits: list[tuple[str, int | None]] = []
    while queue:
        cur = queue.pop(0)
        if id(cur) in visited:
            continue
        visited.add(id(cur))
        for bterm in cur.getBitTerms():
            if bterm.getDirection() == naja.SNLTerm.Direction.Output:
                bit = bterm.getBit() if hasattr(bterm, "getBit") else None
                port_hits.append((f"PORT_{bterm.getName()}", bit))
        for iterm in cur.getInstTerms():
            inst = iterm.getInstance()
            if (
                inst.getModel().getName() == "assign"
                and iterm.getBitTerm().getDirection() == naja.SNLTerm.Direction.Input
            ):
                for ot in inst.getInstTerms():
                    if ot.getBitTerm().getDirection() == naja.SNLTerm.Direction.Output:
                        nxt = ot.getNet()
                        if nxt is not None and id(nxt) not in visited:
                            queue.append(nxt)
    if port_hits:
        return min(port_hits, key=lambda item: (item[0], -1 if item[1] is None else item[1]))

    name = q_net.getName()
    m = re.fullmatch(r"\\?(\w+)\[(\d+)\]", name)
    if m:
        name = f"{m.group(1)}__{m.group(2)}"
    bit = q_net.getBit() if hasattr(q_net, "getBit") else None
    return (name, bit)


def _dff_canonical_name(key: tuple[str, int | None]) -> str:
    return f"__dff__{key[0]}_{key[1]}" if key[1] is not None else f"__dff__{key[0]}"


def _align_rtl_and_gate_dffs(
    db1: naja.NLDB,
    top1: naja.SNLDesign,
    top2: naja.SNLDesign,
) -> list[str]:
    """Bit-blast Slang->Naja synchronous ``naja_dff*`` in ``top1`` and pair 1:1 with ``top2`` DFFs.

    Walks both top-level and matching non-primitive child module instances recursively so
    hierarchical XLS wrapper procs (e.g. ``adc_ramp_8b`` wrapping ``__adc_ramp__AdcRamp__8_1_next``)
    align cleanly. Only pure synchronous ``naja_dff`` / ``naja_dff__wN`` primitives (sync reset
    already muxed onto ``D``) are accepted; any ``naja_dffsr``, latch, or ``naja_mem`` raises
    ``ValueError`` so sequential state is never silently skipped.
    """
    prim_lib = naja.NLLibrary.createPrimitives(db1, "rtl_dff_prims")
    dff1_model = naja.SNLDesign.createPrimitive(prim_lib, "rtl_dff_1b")
    t_clk = naja.SNLScalarTerm.create(dff1_model, naja.SNLTerm.Direction.Input, "CLK")
    t_d = naja.SNLScalarTerm.create(dff1_model, naja.SNLTerm.Direction.Input, "D")
    t_q = naja.SNLScalarTerm.create(dff1_model, naja.SNLTerm.Direction.Output, "Q")

    aligned_models: dict[tuple[int, int], list[str]] = {}

    def _align_design_pair(d1: naja.SNLDesign, d2: naja.SNLDesign) -> list[str]:
        pair_key = (id(d1), id(d2))
        if pair_key in aligned_models:
            return aligned_models[pair_key]

        unsupported = sorted(
            {
                inst.getModel().getName()
                for inst in d1.getInstances()
                if inst.getModel()
                .getName()
                .startswith(("naja_dffsr", "naja_dffr", "naja_dffs", "naja_mem", "naja_latch"))
            }
        )
        if unsupported:
            raise ValueError(
                f"DFF-aligned RTL-to-Gate induction requires pure synchronous naja_dff primitives; "
                f"found unsupported sequential primitives in {d1.getName()!r}: {unsupported} "
                f"(use PDR SEC instead)"
            )

        q1_insts: dict[tuple[str, int | None], str] = {}
        for inst in list(d1.getInstances()):
            mname = inst.getModel().getName()
            if mname != "naja_dff" and not mname.startswith("naja_dff__w"):
                continue
            c_net = next(t.getNet() for t in inst.getInstTerms() if t.getBitTerm().getName() == "C")
            d_terms = [t for t in inst.getInstTerms() if t.getBitTerm().getName() == "D"]
            q_terms = [t for t in inst.getInstTerms() if t.getBitTerm().getName() == "Q"]
            pairs = [(dt.getNet(), qt.getNet()) for dt, qt in zip(d_terms, q_terms)]
            inst.destroy()
            for d_net, q_net in pairs:
                if q_net is None or d_net is None or c_net is None:
                    raise ValueError("Unconnected DFF pin encountered in RTL design")
                key = _canonical_dff_key(q_net)
                if key in q1_insts:
                    raise ValueError(f"Duplicate canonical RTL DFF key: {key}")
                cname = _dff_canonical_name(key)
                new_inst = naja.SNLInstance.create(d1, dff1_model, cname)
                new_inst.getInstTerm(t_clk).setNet(c_net)
                new_inst.getInstTerm(t_d).setNet(d_net)
                new_inst.getInstTerm(t_q).setNet(q_net)
                q1_insts[key] = cname

        q2_insts: dict[tuple[str, int | None], str] = {}
        for inst in _dff_instances(d2):
            q_net = next(
                (t.getNet() for t in inst.getInstTerms() if t.getBitTerm().getName() == "Q"),
                None,
            )
            if q_net is None:
                raise ValueError(f"Unconnected Q pin on gate DFF {inst.getName()!r}")
            key = _canonical_dff_key(q_net)
            if key in q2_insts:
                raise ValueError(f"Duplicate canonical gate DFF key: {key}")
            cname = _dff_canonical_name(key)
            inst.setName(cname)
            q2_insts[key] = cname

        if set(q1_insts) != set(q2_insts):
            only1 = sorted(set(q1_insts) - set(q2_insts))[:10]
            only2 = sorted(set(q2_insts) - set(q1_insts))[:10]
            raise ValueError(
                f"RTL vs Gate DFF alignment mismatch in {d1.getName()!r} "
                f"({len(q1_insts)} vs {len(q2_insts)}): rtl-only={only1}, gate-only={only2}"
            )

        local_names = sorted(q1_insts.values())
        aligned_models[pair_key] = local_names
        return local_names

    all_paths: list[str] = []

    def _walk(d1: naja.SNLDesign, d2: naja.SNLDesign, prefix: str) -> None:
        for cname in _align_design_pair(d1, d2):
            all_paths.append(f"{prefix}/{cname}" if prefix else cname)

        def _nonleaf_children(design: naja.SNLDesign) -> dict[str, naja.SNLDesign]:
            out: dict[str, naja.SNLDesign] = {}
            for inst in design.getInstances():
                model = inst.getModel()
                if not model.isPrimitive() and any(True for _ in model.getInstances()):
                    out[inst.getName()] = model
            return out

        c1 = _nonleaf_children(d1)
        c2 = _nonleaf_children(d2)
        if set(c1) != set(c2):
            only1 = sorted(set(c1) - set(c2))
            only2 = sorted(set(c2) - set(c1))
            raise ValueError(
                f"Hierarchical child instance mismatch under {prefix or '<top>'}: "
                f"rtl-only={only1}, gate-only={only2}"
            )
        for child_name in sorted(c1):
            child_prefix = f"{prefix}/{child_name}" if prefix else child_name
            _walk(c1[child_name], c2[child_name], child_prefix)

    _walk(top1, top2, "")
    return sorted(all_paths)


def synthesize_for_sec(
    rtl_files: Sequence[Path],
    top_module: str,
    pdk_lib: Path,
    out_nl: Path,
    defines: Sequence[str] = (),
    params: Sequence[tuple[str, str]] = (),
    *,
    use_slang: bool = False,
    flatten: bool = False,
) -> Path:
    """Synthesize Verilog/SystemVerilog RTL to GF180MCU gates via ``pyosys`` for SEC."""
    def_flags = " ".join(f"-D{d}" for d in defines)
    passes: list[str] = []
    if use_slang:
        param_flags = " ".join(f"-G {k}={v}" for k, v in params)
        files_arg = " ".join(str(p.resolve()) for p in rtl_files)
        passes.append(f"read_slang --top {top_module} {def_flags} {param_flags} {files_arg}")
    else:
        for rtl in rtl_files:
            passes.append(f"read_verilog -sv {def_flags} {rtl.resolve()}")
        for pname, pval in params:
            passes.append(f"chparam -set {pname} {pval} {top_module}")
        passes.append(f"hierarchy -check -top {top_module}")
        if flatten:
            passes.append("flatten")
    passes.extend(
        [
            "proc; opt; fsm; opt; memory; opt; techmap; opt",
            f"dfflibmap -liberty {pdk_lib.resolve()}",
            f"abc -liberty {pdk_lib.resolve()}",
            "opt_clean -purge",
            f"write_verilog -noattr {out_nl.resolve()}",
        ]
    )
    if use_slang:
        _run_pyosys_subprocess(passes)
    else:
        from pyosys import libyosys as ys

        design = ys.Design()
        for cmd in passes:
            ys.run_pass(cmd, design)
    return out_nl


def verify_rtl_sec(
    rtl_files: Sequence[Path],
    top_module: str,
    pdk_lib: Path,
    *,
    gate_netlist: Path | None = None,
    macro_libs: Sequence[Path] = (),
    boundary_prefixes: Sequence[str] = DEFAULT_BOUNDARY_PREFIXES,
    defines: Sequence[str] = (),
    params: Sequence[tuple[str, str]] = (),
    reset_ports: Sequence[tuple[str, bool]] = (),
    reset_cycles: int = 2,
    max_k: int = 20,
    sec_engine: kf.SecEngine = kf.SecEngine.PDR,
    sec_encoding: kf.SecEncoding = kf.SecEncoding.DUAL_RAIL_STEADY,
    slang_prep: bool | None = None,
    dff_aligned: bool = False,
    strip_pg: bool | None = None,
) -> SecResult:
    """Run Kepler Formal SystemVerilog RTL-to-Gate SEC (or DFF-aligned induction) on ``top_module``.

    When ``gate_netlist`` is omitted, gates are synthesized via ``pyosys`` from the original
    untouched ``rtl_files``. When ``gate_netlist`` is provided (e.g. a LibreLane post-synth
    ``.nl.v`` or post-PnR ``.pnl.v`` netlist), power/ground pins and physical-only cells are
    stripped automatically.

    When ``slang_prep=True`` (default when ``dff_aligned=True``; ``False`` for direct PDR SEC),
    the reference RTL is elaborated through ``pyosys`` ``read_slang`` + ``proc; memory_map;
    opt_clean`` (omitting ``opt``/``fsm``/``techmap``/``dfflibmap``/``abc``) so exhaustive XLS
    ``priority_sel_*`` functions and unpacked register arrays lower cleanly without regex RTL
    rewrites. Direct PDR SEC (``clk_div``, ``input_sync``) loads RTL straight into Slang->Naja
    with zero Yosys passes on the reference side.

    When ``dff_aligned=True``, Slang->Naja synchronous ``naja_dff*`` primitives are bit-blasted
    and paired 1:1 with gate-level ``__dff*`` cells by canonical Q-net alongside any passive
    analog macro boundaries, proving unbounded next-state, clock, boundary, and output
    equivalence via Kepler Formal's SAT miter (``allow_boundary_mismatch=False``).
    """
    rtl_paths = [p.resolve() for p in rtl_files]
    pdk_path = pdk_lib.resolve()
    macro_paths = [p.resolve() for p in macro_libs]
    gate_path = gate_netlist.resolve() if gate_netlist is not None else None
    use_slang_prep = dff_aligned if slang_prep is None else slang_prep
    has_sv = any(p.suffix == ".sv" for p in rtl_paths)

    t0 = time.monotonic()
    with _temp_working_dir() as td:
        if gate_path is None:
            gate_path = synthesize_for_sec(
                rtl_paths,
                top_module,
                pdk_path,
                td / f"{top_module}.nl.v",
                defines=defines,
                params=params,
                use_slang=use_slang_prep and has_sv,
                flatten=use_slang_prep,
            )

        gate_text = gate_path.read_text()
        should_strip_pg = (
            strip_pg
            if strip_pg is not None
            else (gate_path.name.endswith(".pnl.v") or has_pg_ports(gate_text))
        )
        if should_strip_pg:
            gate_text = strip_pg_verilog(gate_text)
            staged_gate = td / f"{top_module}_nopg.v"
            staged_gate.write_text(gate_text)
            gate_path = staged_gate

        patched_lib, icg_v = _prepare_liberty_and_icg(pdk_path, gate_text, td, "sec")
        lib_list = [str(patched_lib), *[str(p) for p in macro_paths]]

        if use_slang_prep:
            staged_rtl = elaborate_rtl_with_slang(
                rtl_paths,
                top_module,
                td / f"{top_module}.slang.v",
                defines=defines,
                params=params,
            )
            flist_lines = [f"--top {top_module}", *(f'"{p}"' for p in staged_rtl)]
        else:
            flist_lines = [f"--top {top_module}"]
            for d in defines:
                flist_lines.append(f"-D{d}")
            for pname, pval in params:
                flist_lines.append(f"-G{pname}={pval}")
            for p in rtl_paths:
                flist_lines.append(f'"{p}"')
        flist_path = td / "rtl.f"
        flist_path.write_text("\n".join(flist_lines) + "\n")

        universe = naja.NLUniverse.create()
        try:
            db1 = naja.NLDB.create(universe)
            db1.loadSystemVerilog([], flist=str(flist_path))
            top1 = db1.getTopDesign()
            if top1 is None:
                raise RuntimeError(f"Failed to elaborate RTL top {top_module!r}")

            db2 = naja.NLDB.create(universe)
            db2.loadLibertyPrimitives(lib_list)
            v_files = [str(icg_v), str(gate_path)] if icg_v is not None else [str(gate_path)]
            db2.loadGateLevelVerilog(v_files)
            top2 = db2.getTopDesign()
            if top2 is None:
                raise RuntimeError(f"Failed to load gate netlist {gate_path}")
            _remove_physical_cells(top2)

            b1 = _find_boundary_instances(top1, boundary_prefixes, leaf_only=True)
            b2 = _find_boundary_instances(top2, boundary_prefixes, leaf_only=True)
            if b1 != b2:
                only1 = sorted(set(b1) - set(b2))
                only2 = sorted(set(b2) - set(b1))
                raise ValueError(f"Passive boundary mismatch: rtl-only={only1}, gate-only={only2}")
            macro_boundary_pairs = [(name, name) for name in b1]

            if dff_aligned:
                dff_names = _align_rtl_and_gate_dffs(db1, top1, top2)
                all_boundaries = macro_boundary_pairs + [(name, name) for name in dff_names]
                opts = kf.VerificationOptions(
                    mode=kf.VerificationMode.LEC,
                    allow_boundary_mismatch=False,
                    set_as_boundary=all_boundaries,
                    log_file=str(td / "kepler_rtl_lec.log"),
                )
                res = kf.verify_designs(kf.from_najaeda(top1), kf.from_najaeda(top2), options=opts)
                elapsed = time.monotonic() - t0
                total_po = _count_primary_output_bits(top1)
                is_equiv = bool(res.equivalent) and total_po > 0
                return SecResult(
                    equivalent=is_equiv,
                    status=res.status.name,
                    top_module=top_module,
                    proven_outputs=total_po if is_equiv else 0,
                    total_outputs=total_po,
                    bound=None,
                    elapsed_s=elapsed,
                    diagnostics=res.reason or "",
                    dff_count=len(dff_names),
                    boundary_count=len(b1),
                    method="dff-lec",
                )

            opts = kf.VerificationOptions(
                mode=kf.VerificationMode.SEC,
                sec_engine=sec_engine,
                sec_encoding=sec_encoding,
                max_k=max_k,
                sec_reset_cycles=reset_cycles if reset_ports else None,
                sec_reset_ports=list(reset_ports),
                set_as_boundary=macro_boundary_pairs,
                log_file=str(td / "kepler_sec.log"),
            )
            res = kf.verify_designs(kf.from_najaeda(top1), kf.from_najaeda(top2), options=opts)
            elapsed = time.monotonic() - t0
            total = res.total_outputs or 0
            proven = res.proven_outputs or 0
            skipped = res.skipped_observed_outputs or 0
            is_equiv = bool(res.equivalent) and total > 0 and proven == total and skipped == 0
            return SecResult(
                equivalent=is_equiv,
                status=res.status.name,
                top_module=top_module,
                proven_outputs=proven,
                total_outputs=total,
                bound=res.bound,
                elapsed_s=elapsed,
                diagnostics=res.reason or "",
                dff_count=len(_dff_instances(top2)),
                boundary_count=len(b1),
                method="sec",
            )
        finally:
            universe.destroy()


def find_xls_binary(name: str, xls_dir: Path | None = None) -> Path:
    """Locate an XLS binary (e.g. ``check_ir_equivalence_main``) via ``xls_dir``, ``$XLS_DIR``, or ``PATH``."""
    candidates: list[Path] = []
    if xls_dir is not None:
        candidates.append(xls_dir / name)
    env_xls = os.environ.get("XLS_DIR")
    if env_xls:
        candidates.append(Path(env_xls) / name)
    which = shutil.which(name)
    if which:
        candidates.append(Path(which))
    for cand in candidates:
        if cand.is_file():
            return cand.resolve()
    searched = ", ".join(str(c) for c in candidates) or "(none)"
    raise FileNotFoundError(f"Could not find XLS binary {name!r}; searched: {searched}")


def verify_xls_ir_equiv(
    ir1: Path,
    ir2: Path,
    *,
    top: str | None = None,
    activation_count: int | None = None,
    solver: str = "z3",
    xls_dir: Path | None = None,
) -> IrEquivResult:
    """Prove logical equivalence of two XLS IR files via ``check_ir_equivalence_main``."""
    checker = find_xls_binary("check_ir_equivalence_main", xls_dir=xls_dir)
    cmd = [str(checker), f"--solver={solver}"]
    if top:
        cmd.append(f"--top={top}")
    if activation_count is not None:
        cmd.append(f"--activation_count={activation_count}")
    cmd.extend([str(ir1.resolve()), str(ir2.resolve())])

    t0 = time.monotonic()
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    elapsed = time.monotonic() - t0
    diag = (proc.stdout + "\n" + proc.stderr).strip()
    if proc.returncode == 0:
        status = "EQUIVALENT"
    elif proc.returncode == 255:
        status = "DIFFERENT"
    else:
        status = "ERROR"
    return IrEquivResult(
        equivalent=proc.returncode == 0,
        status=status,
        top=top or "",
        activation_count=activation_count,
        elapsed_s=elapsed,
        diagnostics=diag,
    )


def _parse_bits(spec: str) -> tuple[int, ...]:
    if not spec.strip():
        return ()
    bits: list[int] = []
    for part in spec.split(","):
        part = part.strip()
        if "-" in part:
            lo, hi = (int(x) for x in part.split("-", 1))
            bits.extend(range(lo, hi + 1))
        else:
            bits.append(int(part))
    return tuple(sorted(set(bits)))


def _parse_reset(spec: str) -> tuple[str, bool]:
    if ":" not in spec:
        raise argparse.ArgumentTypeError(f"Reset spec must be <port>:<high|low>, got {spec!r}")
    port, pol = spec.split(":", 1)
    pol_l = pol.strip().lower()
    if pol_l in ("high", "1", "true"):
        return (port.strip(), True)
    if pol_l in ("low", "0", "false"):
        return (port.strip(), False)
    raise argparse.ArgumentTypeError(f"Invalid reset polarity {pol!r}; expected high or low")


def _parse_param(spec: str) -> tuple[str, str]:
    if "=" not in spec:
        raise argparse.ArgumentTypeError(f"Parameter spec must be <name>=<value>, got {spec!r}")
    name, val = spec.split("=", 1)
    name, val = name.strip(), val.strip()
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name) or not val:
        raise argparse.ArgumentTypeError(f"Invalid parameter override: {spec!r}")
    return (name, val)


def _append_summary(summary_file: Path | None, lines: Sequence[str]) -> None:
    if summary_file is None:
        return
    with summary_file.open("a", encoding="utf-8") as fh:
        fh.write("\n".join(lines) + "\n")


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m stuff.formal",
        description="Kepler Formal post-PnR LEC and RTL-to-Gate SEC for GF180MCU mixed-signal macros.",
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_lec = sub.add_parser("lec", help="Prove post-synthesis vs post-PnR gate-level equivalence.")
    p_lec.add_argument(
        "--target", choices=sorted(TARGETS), help="Target preset (tinytapeout or ishikai)"
    )
    p_lec.add_argument("--top", help="Top module name (defaults from --target)")
    p_lec.add_argument("--ref", type=Path, help="Reference post-synthesis netlist (.nl.v)")
    p_lec.add_argument(
        "--runs-dir",
        type=Path,
        help="LibreLane runs/ directory to auto-discover latest *-yosys-synthesis/<top>.nl.v",
    )
    p_lec.add_argument(
        "--impl",
        type=Path,
        action="append",
        required=True,
        help="Post-PnR implementation netlist (.nl.v or .pnl.v); repeatable",
    )
    p_lec.add_argument("--pdk-lib", type=Path, help="GF180MCU stdcell Liberty file")
    p_lec.add_argument(
        "--macro-lib",
        type=Path,
        action="append",
        default=[],
        help="Analog macro Liberty file (r2r_ladder_* / sc_adc_ramp_*); repeatable",
    )
    p_lec.add_argument("--ua-in", help="Comma/range list of ADC input ua bits (e.g. 0-3,12-15)")
    p_lec.add_argument("--ua-out", help="Comma/range list of DAC output ua bits (e.g. 4-11)")
    p_lec.add_argument(
        "--expected-boundaries",
        type=int,
        help="Exact expected analog macro boundary count (r2r_ladder_* + sc_adc_ramp_*)",
    )
    p_lec.add_argument(
        "--min-dffs", type=int, help="Minimum expected DFF count (non-vacuity guard)"
    )
    p_lec.add_argument(
        "--summary-file",
        type=Path,
        help="Optional Markdown summary file (e.g. $GITHUB_STEP_SUMMARY)",
    )

    p_sec = sub.add_parser(
        "sec", help="Prove SystemVerilog/Verilog RTL-to-Gate sequential equivalence."
    )
    p_sec.add_argument("--top", required=True, help="Top module name")
    p_sec.add_argument(
        "--rtl", type=Path, action="append", required=True, help="RTL source file; repeatable"
    )
    p_sec.add_argument(
        "--gate-netlist",
        type=Path,
        help="Pre-synthesized/post-PnR gate netlist (.nl.v or .pnl.v; default: synthesize via pyosys)",
    )
    p_sec.add_argument("--pdk-lib", type=Path, help="GF180MCU stdcell Liberty file")
    p_sec.add_argument(
        "--pdk-lib-name",
        default="gf180mcu_fd_sc_mcu7t5v0__tt_025C_5v00.lib",
        help="GF180MCU Liberty filename if --pdk-lib is omitted",
    )
    p_sec.add_argument(
        "--macro-lib",
        type=Path,
        action="append",
        default=[],
        help="Analog macro Liberty file (r2r_ladder_* / sc_adc_ramp_*); repeatable",
    )
    p_sec.add_argument(
        "--define", action="append", default=[], help="Verilog preprocessor define; repeatable"
    )
    p_sec.add_argument(
        "--param",
        type=_parse_param,
        action="append",
        default=[],
        help="Top-level parameter override <name>=<value>; repeatable",
    )
    p_sec.add_argument(
        "--reset",
        type=_parse_reset,
        action="append",
        default=[],
        help="Reset port specification <name>:<high|low>; repeatable",
    )
    p_sec.add_argument("--reset-cycles", type=int, default=2, help="Reset bootstrap cycles")
    p_sec.add_argument("--max-k", type=int, default=20, help="Maximum PDR/BMC bound")
    p_sec.add_argument(
        "--sec-engine",
        choices=("pdr", "k_induction", "imc"),
        default="pdr",
        help="Kepler Formal SEC engine (default: pdr)",
    )
    p_sec.add_argument(
        "--sec-encoding",
        choices=("dual_rail_steady", "binary"),
        default="dual_rail_steady",
        help="Kepler Formal SEC encoding (default: dual_rail_steady)",
    )
    p_sec.add_argument(
        "--dff-aligned",
        action="store_true",
        help=(
            "Use bit-blasted 1:1 DFF-aligned RTL-to-Gate induction for synchronous-reset "
            "XLS FSMs (e.g. adc_ramp_8b, megabytebeat)"
        ),
    )
    p_sec.add_argument(
        "--slang-prep",
        action=argparse.BooleanOptionalAction,
        default=None,
        help=(
            "Elaborate RTL via pyosys read_slang + proc; memory_map; opt_clean "
            "(default: enabled for --dff-aligned, disabled for direct PDR SEC)"
        ),
    )
    p_sec.add_argument("--summary-file", type=Path, help="Optional Markdown summary file")

    p_ir = sub.add_parser(
        "ir-equiv",
        help="Prove XLS IR equivalence between two .ir/.opt.ir files via check_ir_equivalence_main.",
    )
    p_ir.add_argument("--ref", type=Path, required=True, help="Reference XLS IR file")
    p_ir.add_argument("--impl", type=Path, required=True, help="Implementation XLS IR file")
    p_ir.add_argument("--top", help="Top IR function or leaf proc name")
    p_ir.add_argument(
        "--activation-count",
        type=int,
        help="Bounded proc activation count (required when --top is a proc)",
    )
    p_ir.add_argument("--solver", choices=("z3", "bitwuzla"), default="z3", help="SMT solver")
    p_ir.add_argument("--xls-dir", type=Path, help="Directory containing check_ir_equivalence_main")
    p_ir.add_argument("--summary-file", type=Path, help="Optional Markdown summary file")

    args = parser.parse_args(argv)

    if args.cmd == "lec":
        spec = TARGETS[args.target] if args.target else None
        top_module = args.top or (spec.top_module if spec else None)
        if args.ref is not None:
            ref_path = args.ref
        elif args.runs_dir is not None:
            if not top_module:
                parser.error("--top or --target is required when using --runs-dir")
            ref_path = find_postsynth_netlist(args.runs_dir, top_module)
        else:
            parser.error("Either --ref or --runs-dir is required")

        pdk_lib = args.pdk_lib or find_pdk_liberty(
            spec.pdk_lib_name if spec else "gf180mcu_fd_sc_mcu7t5v0__tt_025C_5v00.lib"
        )
        ua_in = (
            _parse_bits(args.ua_in) if args.ua_in is not None else (spec.ua_in_bits if spec else ())
        )
        ua_out = (
            _parse_bits(args.ua_out)
            if args.ua_out is not None
            else (spec.ua_out_bits if spec else ())
        )
        exp_bnds = (
            args.expected_boundaries
            if args.expected_boundaries is not None
            else (spec.expected_boundaries if spec else None)
        )
        min_dffs = args.min_dffs if args.min_dffs is not None else (spec.min_dffs if spec else 0)

        summary_rows = [
            f"### Kepler Formal Gate-Level LEC ({top_module or ref_path.stem})",
            "",
            "| Reference | Implementation | Boundaries | DFFs | Physical cells stripped | Result | Time |",
            "|---|---|---:|---:|---:|---|---:|",
        ]
        all_ok = True
        for impl_path in args.impl:
            res = verify_gate_lec(
                ref_path,
                impl_path,
                pdk_lib,
                macro_libs=args.macro_lib,
                ua_in_bits=ua_in,
                ua_out_bits=ua_out,
                expected_boundaries=exp_bnds,
                min_dffs=min_dffs,
                design1_label=ref_path.name,
                design2_label=impl_path.name,
            )
            badge = "PASS (`EQUIVALENT`)" if res.equivalent else f"FAIL (`{res.status}`)"
            print(
                f"[LEC] {res.design1_label} vs {res.design2_label}: {res.status} "
                f"(boundaries={res.boundary_count}, dffs={res.dff_count}, "
                f"phys_removed={res.removed_physical_cells}, {res.elapsed_s:.2f}s)"
            )
            summary_rows.append(
                f"| `{res.design1_label}` | `{res.design2_label}` | {res.boundary_count} "
                f"| {res.dff_count} | {res.removed_physical_cells[0]} / {res.removed_physical_cells[1]} "
                f"| {badge} | {res.elapsed_s:.2f}s |"
            )
            if not res.equivalent:
                all_ok = False
        _append_summary(args.summary_file, [*summary_rows, ""])
        return 0 if all_ok else 1

    if args.cmd == "sec":
        pdk_lib = args.pdk_lib or find_pdk_liberty(args.pdk_lib_name)
        res = verify_rtl_sec(
            args.rtl,
            args.top,
            pdk_lib,
            gate_netlist=args.gate_netlist,
            macro_libs=args.macro_lib,
            defines=args.define,
            params=args.param,
            reset_ports=args.reset,
            reset_cycles=args.reset_cycles,
            max_k=args.max_k,
            sec_engine=kf.SecEngine(args.sec_engine),
            sec_encoding=kf.SecEncoding(args.sec_encoding),
            slang_prep=args.slang_prep,
            dff_aligned=args.dff_aligned,
        )
        param_desc = f"({', '.join(f'{k}={v}' for k, v in args.param)})" if args.param else ""
        badge = "PASS (`EQUIVALENT`)" if res.equivalent else f"FAIL (`{res.status}`)"
        if res.method == "dff-lec":
            detail = (
                f"{res.proven_outputs}/{res.total_outputs} outputs, "
                f"dffs={res.dff_count}, boundaries={res.boundary_count}, {res.elapsed_s:.2f}s"
            )
            summary_detail = (
                f"{res.proven_outputs}/{res.total_outputs} outputs, "
                f"{res.dff_count} DFFs, {res.boundary_count} boundaries proved "
                f"(DFF-aligned induction, {res.elapsed_s:.2f}s)"
            )
        else:
            detail = (
                f"{res.proven_outputs}/{res.total_outputs} outputs, "
                f"k={res.bound}, {res.elapsed_s:.2f}s"
            )
            summary_detail = (
                f"{res.proven_outputs}/{res.total_outputs} outputs proved "
                f"(PDR k={res.bound}, {res.elapsed_s:.2f}s)"
            )
        print(f"[SEC] {res.top_module}{param_desc}: {res.status} ({detail})")
        if not res.equivalent and res.diagnostics:
            print(res.diagnostics)
        _append_summary(
            args.summary_file,
            [
                f"- **Kepler Formal RTL-to-Gate SEC (`{res.top_module}{param_desc}`)**: "
                f"{badge} — {summary_detail}",
            ],
        )
        return 0 if res.equivalent else 1

    if args.cmd == "ir-equiv":
        res = verify_xls_ir_equiv(
            args.ref,
            args.impl,
            top=args.top,
            activation_count=args.activation_count,
            solver=args.solver,
            xls_dir=args.xls_dir,
        )
        badge = "PASS (`EQUIVALENT`)" if res.equivalent else f"FAIL (`{res.status}`)"
        act = f", activations={res.activation_count}" if res.activation_count is not None else ""
        top_desc = f" ({res.top})" if res.top else ""
        print(f"[IR-EQUIV]{top_desc}: {res.status} ({res.elapsed_s:.2f}s{act})")
        if not res.equivalent and res.diagnostics:
            print(res.diagnostics)
        _append_summary(
            args.summary_file,
            [
                f"- **XLS IR Equivalence{top_desc}**: {badge} ({res.elapsed_s:.2f}s{act})",
            ],
        )
        return 0 if res.equivalent else 1

    return 2


if __name__ == "__main__":
    sys.exit(main())
