#!/usr/bin/env python3
"""Build the standalone MegaBytebeat24 Wasm32 Block IR compact ELK simulator."""

from __future__ import annotations

import argparse
import base64
import gzip
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

REPO_ROOT = Path(__file__).resolve().parent.parent
DEMO_DIR = Path(__file__).resolve().parent

TRACK_NAMES = [
    "00 The 42 Melody",
    "01 Fractal Trees",
    "02 Untitled Droid",
    "03 A Tune to Share",
    "04 Sierpinski Harmony",
    "05 Viznut Orig",
    "06 Lost in Space",
    "07 Viznut Melody",
    "08 Rrrola CA98",
    "09 Street Surfer",
    "10 Xpansive Varjo",
    "11 Stimmer Melody",
    "12 Crowd",
    "13 Neurofunk",
    "14 Aliens Drums",
    "15 Child Swings",
    "16 Stephth Drums",
    "17 Tejeez 123",
    "18 8-bit Echo",
    "19 Hard Level",
    "20 Stimmer Space",
    "21 Visy Melody",
    "22 DMM Ramp",
    "23 DMM Staircase",
]

DIE_W, DIE_H = 896.0, 760.48
CORE_BOX = [30.0, 30.0, 866.0, 730.48]
DIG_BOX = [38.0, 212.0, 858.0, 718.0]

NORTH_PIN_NAMES = [
    "clk",
    "rst_n",
    "ena",
    "step_in",
    "step_mode",
    "t_reset",
    "grain_up",
    "grain_down",
    "vdd_bb_hi_s",
    "vss_lo_s",
    "adc_en",
    "needle_en",
    "track_up",
    "track_down",
]
NORTH_EXACT_X = [
    32.48,
    96.32,
    160.16,
    224.00,
    287.84,
    351.68,
    415.52,
    479.36,
    543.20,
    607.04,
    670.88,
    734.72,
    798.56,
    862.40,
]
NORTH_PINS = [
    {"name": p, "side": "N", "x": x, "y": DIE_H} for p, x in zip(NORTH_PIN_NAMES, NORTH_EXACT_X)
]

SOUTH_PINS = [
    {"name": "ua[5]", "label": "DAC OUT", "side": "S", "x": 75.04, "y": 0.0, "kind": "dac"},
    {"name": "ua[4]", "label": "NEEDLE", "side": "S", "x": 224.00, "y": 0.0, "kind": "needle"},
    {"name": "ua[3]", "label": "CV D", "side": "S", "x": 372.96, "y": 0.0, "kind": "cv", "cv": 3},
    {"name": "ua[2]", "label": "CV C", "side": "S", "x": 521.92, "y": 0.0, "kind": "cv", "cv": 2},
    {"name": "ua[1]", "label": "CV B", "side": "S", "x": 670.88, "y": 0.0, "kind": "cv", "cv": 1},
    {"name": "ua[0]", "label": "CV A", "side": "S", "x": 819.84, "y": 0.0, "kind": "cv", "cv": 0},
]

MACROS = [
    {
        "id": "dac0",
        "cell": "r2r_ladder_8bit",
        "pin": "ua[5]",
        "label": "R-2R DAC",
        "x": 36.0,
        "y": 36.0,
        "w": 84.0,
        "h": 148.0,
        "kind": "dac",
    },
    {
        "id": "adc4",
        "cell": "sc_adc_ramp_1ch_8b",
        "pin": "ua[4]",
        "label": "ADC Needle",
        "x": 165.0,
        "y": 36.0,
        "w": 118.0,
        "h": 148.0,
        "kind": "needle",
    },
    {
        "id": "adc3",
        "cell": "sc_adc_ramp_1ch_8b",
        "pin": "ua[3]",
        "label": "ADC CV D",
        "x": 314.0,
        "y": 36.0,
        "w": 118.0,
        "h": 148.0,
        "kind": "cv",
        "cv": 3,
    },
    {
        "id": "adc2",
        "cell": "sc_adc_ramp_1ch_8b",
        "pin": "ua[2]",
        "label": "ADC CV C",
        "x": 463.0,
        "y": 36.0,
        "w": 118.0,
        "h": 148.0,
        "kind": "cv",
        "cv": 2,
    },
    {
        "id": "adc1",
        "cell": "sc_adc_ramp_1ch_8b",
        "pin": "ua[1]",
        "label": "ADC CV B",
        "x": 612.0,
        "y": 36.0,
        "w": 118.0,
        "h": 148.0,
        "kind": "cv",
        "cv": 1,
    },
    {
        "id": "adc0",
        "cell": "sc_adc_ramp_1ch_8b",
        "pin": "ua[0]",
        "label": "ADC CV A",
        "x": 744.0,
        "y": 36.0,
        "w": 116.0,
        "h": 148.0,
        "kind": "cv",
        "cv": 0,
    },
]

NODE_RE = re.compile(r"^\s*([A-Za-z0-9_$.]+):\s*([^=\n]+?)\s*=\s*([a-zA-Z0-9_]+)\((.*)\)\s*$")
REG_RE = re.compile(r"^\s*reg\s+([A-Za-z0-9_$.]+)\((bits\[\d+\])")


def find_xls_bin(name: str, xls_dir: Path | None) -> str:
    if xls_dir is not None:
        cand = xls_dir / name
        if cand.is_file():
            return str(cand)
    found = shutil.which(name)
    if found:
        return found
    raise FileNotFoundError(f"Could not find XLS binary '{name}' (pass --xls-dir or set XLS_DIR)")


def run(cmd: list[str], *, cwd: Path = REPO_ROOT) -> subprocess.CompletedProcess[str]:
    proc = subprocess.run(cmd, cwd=cwd, text=True, capture_output=True)
    if proc.returncode != 0:
        sys.stderr.write(f"Command failed ({proc.returncode}): {' '.join(cmd)}\n")
        if proc.stderr:
            sys.stderr.write(proc.stderr)
        raise subprocess.CalledProcessError(proc.returncode, cmd, proc.stdout, proc.stderr)
    return proc


def compile_megabytebeat24_wasm(work: Path, xls_dir: Path | None) -> tuple[Path, Path]:
    ir_converter = find_xls_bin("ir_converter_main", xls_dir)
    opt_main = find_xls_bin("opt_main", xls_dir)
    codegen_main = find_xls_bin("codegen_main", xls_dir)
    aot_compiler = find_xls_bin("aot_compiler_main", xls_dir)

    stdlib = os.environ.get("XLS_STDLIB_PATH", "")
    if not stdlib and xls_dir is not None:
        stdlib = str(xls_dir / "xls" / "dslx" / "stdlib")
    if not stdlib:
        stdlib = str(Path(ir_converter).resolve().parent / "xls" / "dslx" / "stdlib")

    ir_path = work / "mb24.ir"
    opt_ir_path = work / "mb24.opt.ir"
    block_ir_path = work / "mb24.block.ir"
    verilog_path = work / "mb24.v"
    aot_obj_path = work / "mb24.block.obs.wasm.o"
    aot_proto_path = work / "mb24.block.obs.wasm.pb"
    shim_obj_path = work / "observer_shim.o"
    wasm_path = work / "mb24.block.obs.wasm"

    ir_out = run(
        [
            ir_converter,
            "--top=MegaBytebeat24",
            f"--dslx_stdlib_path={stdlib}",
            "--dslx_path=adc:dac:bytebeat:ttgf:ishikai",
            "bytebeat/megabytebeat.x",
        ]
    )
    ir_path.write_text(ir_out.stdout)

    opt_out = run([opt_main, "--delay_model=gf180mcu_5v0", str(ir_path)])
    opt_ir_path.write_text(opt_out.stdout)

    run(
        [
            codegen_main,
            "--module_name=megabytebeat24",
            "--use_system_verilog=false",
            "--clock_period_ps=31250000",
            "--delay_model=gf180mcu_5v0",
            "--reset=reset",
            "--flop_inputs=false",
            "--flop_outputs=false",
            f"--output_verilog_path={verilog_path}",
            f"--output_block_ir_path={block_ir_path}",
            str(opt_ir_path),
        ]
    )

    run(
        [
            aot_compiler,
            "--aot_target=wasm32",
            "--top=megabytebeat24",
            "--top_type=BLOCK",
            "--include_observer_callbacks",
            f"--input={block_ir_path}",
            f"--output_object={aot_obj_path}",
            f"--output_proto={aot_proto_path}",
        ]
    )

    run(
        [
            "clang",
            "--target=wasm32",
            "-O2",
            "-c",
            str(DEMO_DIR / "observer_shim.c"),
            "-o",
            str(shim_obj_path),
        ]
    )

    run(
        [
            "wasm-ld",
            "--no-entry",
            "--export=megabytebeat24",
            "--export=get_observer_ctx",
            "--allow-undefined",
            "--strip-all",
            str(aot_obj_path),
            str(shim_obj_path),
            "-o",
            str(wasm_path),
        ]
    )
    return block_ir_path, wasm_path


def parse_width(ty_str: str) -> int:
    m = re.match(r"bits\[(\d+)\](?:\[(\d+)\])?", ty_str.strip())
    if m:
        w = int(m.group(1))
        arr = int(m.group(2)) if m.group(2) else 1
        return w * arr
    return 1


def build_track_line_map() -> list[tuple[int, int]]:
    lines = (REPO_ROOT / "bytebeat" / "bytebeat.x").read_text().splitlines()
    starts: list[tuple[int, int]] = []
    for idx, ln in enumerate(lines, 1):
        m = re.match(r"//\s*Track\s+(\d+)\b", ln)
        if m:
            starts.append((idx, int(m.group(1))))
    starts.sort()
    return starts


def parse_block_ir(block_ir_path: Path) -> tuple[list[dict], dict]:
    ir_text = block_ir_path.read_text()
    track_starts = build_track_line_map()

    def line_to_track(line_no: int) -> int | None:
        if line_no >= 572:
            return None
        found = None
        for start_ln, tid in track_starts:
            if line_no >= start_ln:
                found = tid
            else:
                break
        return found

    input_ports: list[str] = []
    output_ports: list[str] = []
    regs: list[tuple[str, int]] = []
    nodes: list[dict] = []
    name_to_id: dict[str, int] = {}

    for ln in ir_text.splitlines():
        rm = REG_RE.match(ln)
        if rm:
            regs.append((rm.group(1), parse_width(rm.group(2))))
            continue

        m = NODE_RE.match(ln)
        if not m:
            continue
        name, ty_str, op, args_str = m.groups()
        m_id = re.search(r"\bid=(\d+)", args_str)
        if not m_id:
            continue
        nid = int(m_id.group(1))
        bits = parse_width(ty_str)
        m_reg = re.search(r"\bregister=([A-Za-z0-9_$.]+)", args_str)
        reg_name = m_reg.group(1) if m_reg else ""
        m_start = re.search(r"\bstart=(\d+)", args_str)
        slice_start = int(m_start.group(1)) if m_start else -1
        pos_list = [
            (int(file_id), int(line_no))
            for file_id, line_no in re.findall(r"\((\d+),(\d+),\d+\)", args_str)
        ]

        if op == "input_port":
            input_ports.append(name)
        elif op == "output_port":
            output_ports.append(name)

        arg_head = re.split(r",\s*[a-zA-Z_]+=", args_str, maxsplit=1)[0]
        extra_refs = re.findall(r"(?:cases|elements)=\[([^\]]+)\]", args_str)
        default_refs = re.findall(r"default=([A-Za-z0-9_$.]+)", args_str)
        data_refs = re.findall(r"data=([A-Za-z0-9_$.]+)", args_str)
        load_en_refs = re.findall(r"load_enable=([A-Za-z0-9_$.]+)", args_str)
        raw_ops: list[str] = []
        if "=" not in arg_head:
            raw_ops.extend(re.findall(r"[A-Za-z_][A-Za-z0-9_$.]*", arg_head))
        for er in extra_refs:
            raw_ops.extend(re.findall(r"[A-Za-z_][A-Za-z0-9_$.]*", er))
        raw_ops.extend(default_refs)
        raw_ops.extend(data_refs)
        raw_ops.extend(load_en_refs)

        track_id = -1
        t_hits = [line_to_track(line_no) for file_id, line_no in pos_list if file_id == 0]
        t_hits = [t for t in t_hits if t is not None]
        if t_hits:
            track_id = t_hits[0]

        name_to_id[name] = nid
        nodes.append(
            {
                "id": nid,
                "name": name,
                "op": op,
                "bits": bits,
                "reg": reg_name,
                "slice_start": slice_start,
                "group": "ff"
                if op in ("register_read", "register_write")
                else ("io" if op in ("input_port", "output_port") else "ir"),
                "track": track_id,
                "raw_ops": raw_ops,
            }
        )

    id_to_idx = {n["id"]: i for i, n in enumerate(nodes)}
    for i, n in enumerate(nodes):
        ins = []
        seen = set()
        for ref in n["raw_ops"]:
            if ref in name_to_id:
                src_idx = id_to_idx[name_to_id[ref]]
                if src_idx != i and src_idx not in seen:
                    seen.add(src_idx)
                    ins.append(src_idx)
        n["ins"] = ins
        del n["raw_ops"]

    for n in nodes:
        if n["op"] in ("register_write", "output_port") and n["ins"]:
            n["bits"] = nodes[n["ins"][0]]["bits"]

    required_in = [
        "reset",
        "_step_r",
        "_step_mode_r",
        "_t_rst_r",
        "_adc_en_r",
        "_needle_en_r",
        "_params_8b_r",
        "_track_cmd_r",
        "_grain_cmd_r",
    ]
    in_idx = {name: input_ports.index(name) for name in required_in}
    out_idx = {"_pcm_s": output_ports.index("_pcm_s")}
    always_high_in = [
        i for i, p in enumerate(input_ports) if p.endswith("_vld") or p == "_pcm_s_rdy"
    ]
    reg_in_start = len(input_ports)
    reg_out_start = len(output_ports)
    # Identify the 5-bit base_track register dynamically by width (unique 5-bit state reg)
    five_bit_regs = [i for i, (_, w) in enumerate(regs) if w == 5]
    if len(five_bit_regs) != 1:
        raise RuntimeError(f"Expected unique 5-bit base_track register, found: {regs}")

    abi = {
        "num_inputs": len(input_ports) + len(regs),
        "num_outputs": len(output_ports) + len(regs),
        "temp_size": 4096,
        "reg_in_start": reg_in_start,
        "reg_out_start": reg_out_start,
        "num_regs": len(regs),
        "base_track_in": reg_in_start + five_bit_regs[0],
        "always_high_in": always_high_in,
        "in_idx": in_idx,
        "out_idx": out_idx,
    }
    return nodes, abi


def probe_wasm_and_verify(wasm_path: Path, abi: dict) -> set[int]:
    verify_js = r"""
const fs = require('fs');
const wasmBytes = fs.readFileSync(process.argv[1]);
const abi = JSON.parse(process.argv[2]);
const observed = new Set();
const inst = new WebAssembly.Instance(new WebAssembly.Module(wasmBytes), {
  env: { on_node_result(nodeIdBig) { observed.add(Number(nodeIdBig)); } }
});
const { memory, megabytebeat24, get_observer_ctx } = inst.exports;
let off = memory.grow(4) * 65536;
const u8 = new Uint8Array(memory.buffer);
const dv = new DataView(memory.buffer);
const obsCtx = get_observer_ctx();
const alloc = (sz) => { off = (off + 15) & ~15; const p = off; off += sz; return p; };
const inPtrs = alloc(abi.num_inputs * 4), outPtrs = alloc(abi.num_outputs * 4);
const inBufs = [], outBufs = [];
for (let i = 0; i < abi.num_inputs; i++) { const p = alloc(16); inBufs.push(p); dv.setUint32(inPtrs + i * 4, p, true); }
for (let i = 0; i < abi.num_outputs; i++) { const p = alloc(16); outBufs.push(p); dv.setUint32(outPtrs + i * 4, p, true); }
const tempBuf = alloc(abi.temp_size);
for (const idx of abi.always_high_in) u8[inBufs[idx]] = 1;

function tick(reset, trackCmd, obs) {
  u8[inBufs[abi.in_idx.reset]] = reset;
  u8[inBufs[abi.in_idx._track_cmd_r]] = trackCmd;
  megabytebeat24(inPtrs, outPtrs, tempBuf, 0, obs ? obsCtx : 0, 0, 0n);
  const pcm = u8[outBufs[abi.out_idx._pcm_s]];
  for (let r = 0; r < abi.num_regs; r++) {
    u8.copyWithin(inBufs[abi.reg_in_start + r], outBufs[abi.reg_out_start + r], outBufs[abi.reg_out_start + r] + 8);
  }
  return pcm;
}

tick(1, 0, false);
const samples = new Set();
for (let s = 0; s < 2200; s++) {
  let pcm = 0;
  for (let k = 0; k < 4; k++) pcm = tick(0, 0, s === 2199 && k === 3);
  samples.add(pcm);
}
if (samples.size < 8) {
  throw new Error(`Expected dynamic audio PCM, got only ${samples.size} unique values`);
}
const trk0 = u8[inBufs[abi.base_track_in]] & 0x1f;
tick(0, 1, false);
const trk1 = u8[inBufs[abi.base_track_in]] & 0x1f;
if (trk1 !== ((trk0 + 1) % 24)) {
  throw new Error(`track_up did not advance base_track (${trk0} -> ${trk1})`);
}
console.log(JSON.stringify({ observed: [...observed], uniquePcm: samples.size, trk0, trk1 }));
"""
    res = run(["node", "-e", verify_js, str(wasm_path), json.dumps(abi)])
    info = json.loads(res.stdout)
    print(
        f"[wasm] verified: observed={len(info['observed'])} IR nodes, "
        f"uniquePcm={info['uniquePcm']}, track_up={info['trk0']}->{info['trk1']}"
    )
    return set(info["observed"])


def verify_html_js_syntax(html_path: Path) -> None:
    html = html_path.read_text()
    m = re.search(r"<script>(.*)</script>", html, flags=re.S)
    if not m:
        raise RuntimeError(f"No inline <script> found in {html_path}")
    with tempfile.NamedTemporaryFile("w", suffix=".js", delete=False) as tf:
        tf.write(m.group(1))
        tmp_js = Path(tf.name)
    try:
        run(["node", "--check", str(tmp_js)])
    finally:
        tmp_js.unlink(missing_ok=True)
    if "gstatic.com" in html:
        raise RuntimeError("Unexpected external gstatic.com script reference in production HTML")


def build_demo(out_html: Path, xls_dir: Path | None) -> None:
    with tempfile.TemporaryDirectory(prefix="megabytebeat-demo-") as td:
        work = Path(td)
        block_ir_path, wasm_path = compile_megabytebeat24_wasm(work, xls_dir)
        nodes, abi = parse_block_ir(block_ir_path)
        obs_set = probe_wasm_and_verify(wasm_path, abi)
        for n in nodes:
            n["obs"] = 1 if n["id"] in obs_set else 0

        ir_graph = {
            "die": {"w": DIE_W, "h": DIE_H, "core": CORE_BOX, "dig": DIG_BOX},
            "north_pins": NORTH_PINS,
            "south_pins": SOUTH_PINS,
            "macros": MACROS,
            "tracks": TRACK_NAMES,
            "abi": abi,
            "nodes": nodes,
        }
        ir_json_path = work / "ir_graph.json"
        layout_b64_path = work / "layout_compact.gz.b64"
        ir_json_path.write_text(json.dumps(ir_graph, separators=(",", ":")))

        elk_res = run(
            ["node", str(DEMO_DIR / "layout_elk.mjs"), str(ir_json_path), str(layout_b64_path)],
            cwd=DEMO_DIR,
        )
        sys.stdout.write(elk_res.stdout)

        graph_gz_b64 = layout_b64_path.read_text().strip()
        wasm_gz = gzip.compress(wasm_path.read_bytes(), compresslevel=9)
        wasm_gz_b64 = base64.b64encode(wasm_gz).decode("ascii")

        template = (DEMO_DIR / "template.html").read_text()
        if "__GRAPH_GZ_B64__" not in template or "__WASM_GZ_B64__" not in template:
            raise RuntimeError("demo/template.html missing bundle placeholders")
        rendered = template.replace("__GRAPH_GZ_B64__", graph_gz_b64).replace(
            "__WASM_GZ_B64__", wasm_gz_b64
        )

        out_html.parent.mkdir(parents=True, exist_ok=True)
        out_html.write_text(rendered)
        verify_html_js_syntax(out_html)
        print(
            f"[demo] wrote {out_html} ({out_html.stat().st_size / 1024:.1f} KB, "
            f"wasm.gz={len(wasm_gz) / 1024:.1f} KB)"
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out",
        type=Path,
        default=REPO_ROOT / "gen" / "demo" / "index.html",
        help="Output HTML path (default: gen/demo/index.html)",
    )
    parser.add_argument(
        "--xls-dir",
        type=Path,
        default=Path(os.environ["XLS_DIR"]) if os.environ.get("XLS_DIR") else None,
        help="Directory containing XLS release binaries (defaults to $XLS_DIR or PATH)",
    )
    args = parser.parse_args()
    build_demo(args.out.resolve(), args.xls_dir)


if __name__ == "__main__":
    main()
