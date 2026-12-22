#!/usr/bin/env node
// Build compact netlistsvg-style (ELK.js layered + orthogonal channel routing)
// schematic layout for MegaBytebeat24 Block IR:
//   - Collapses wiring/literal ops (keeping South ADC bus taps)
//   - Folds Track-1 restoring dividers (%m0/%m1) into clean rose umod blocks
//   - Breaks >30-fanout global nets into stubs (netlistsvg idiom)
//   - Maps ELK coordinates cleanly into the 896.00 x 760.48 um ISHI-KAI die core

import fs from 'node:fs';
import zlib from 'node:zlib';
import ELK from 'elkjs/lib/elk.bundled.js';

const [, , inJsonPath, outB64Path] = process.argv;
if (!inJsonPath || !outB64Path) {
  console.error('Usage: node layout_elk.mjs <ir_graph.json> <out_bundle.gz.b64>');
  process.exit(2);
}

const irGraph = JSON.parse(fs.readFileSync(inJsonPath, 'utf8'));

const rawNodes = irGraph.nodes.map((n, idx) => ({
  idx,
  id: n.id,
  name: n.name,
  op: n.op,
  bits: n.bits,
  reg: n.reg || '',
  group: n.group,
  track: n.track,
  obs: n.obs,
  sliceStart: n.slice_start ?? -1,
  ins: n.ins,
  outs: [],
}));
for (const n of rawNodes) {
  for (const s of n.ins) rawNodes[s].outs.push(n.idx);
}

// Dynamically detect 8-bit bit_slice taps directly fed by _params_8b_r (5 South ADCs)
const paramsNode = rawNodes.find((n) => n.name === '_params_8b_r');
const adcTapByStart = new Map();
const keepSliceNames = new Set();
if (paramsNode) {
  for (const dstIdx of paramsNode.outs) {
    const dn = rawNodes[dstIdx];
    if (dn.op === 'bit_slice' && dn.bits === 8 && [0, 8, 16, 24, 32].includes(dn.sliceStart)) {
      if (!adcTapByStart.has(dn.sliceStart)) {
        adcTapByStart.set(dn.sliceStart, dn.name);
        keepSliceNames.add(dn.name);
      }
    }
  }
}

// Identify the two Track 1 restoring-divider subgraphs feeding r__95 (%m0) and r__191 (%m1)
function findDividerCone(sinkName) {
  const sink = rawNodes.find((n) => n.name === sinkName);
  if (!sink) return { sink: null, cone: new Set() };
  const cone = new Set([sink.idx]);
  const q = [sink.idx];
  while (q.length) {
    const cur = q.shift();
    for (const s of rawNodes[cur].ins) {
      const sn = rawNodes[s];
      if (cone.has(s)) continue;
      if (
        sn.track === 1 &&
        ['uge', 'sub', 'sel', 'concat', 'bit_slice'].includes(sn.op) &&
        !sn.name.startsWith('t_eff1_m')
      ) {
        cone.add(s);
        q.push(s);
      }
    }
  }
  for (const idx of [...cone]) {
    if (rawNodes[idx].op === 'bit_slice') {
      const extOther = rawNodes[idx].outs.some((d) => !cone.has(d) && rawNodes[d].track !== 1);
      if (extOther) cone.delete(idx);
    }
  }
  return { sink, cone };
}

const WIRING_OPS = new Set(['bit_slice', 'concat', 'sign_ext', 'array', 'literal', 'assert']);

function nodeSize(op, bits, isMacro = false) {
  if (isMacro) return { w: 46, h: 32 };
  const b = Math.min(bits, 32);
  const sb = Math.sqrt(b);
  if (op === 'register_read' || op === 'register_write') return { w: Math.round(24 + 3 * sb), h: 20 };
  if (['umul', 'smul', 'udiv', 'umod'].includes(op)) return { w: 22, h: 22 };
  if (['add', 'sub', 'neg'].includes(op)) return { w: 18, h: 18 };
  if (['sel', 'priority_sel', 'one_hot_sel', 'one_hot', 'array_index'].includes(op)) return { w: 20, h: 15 };
  if (['input_port', 'output_port'].includes(op)) return { w: 22, h: 14 };
  if (['shrl', 'shll', 'shra', 'eq', 'ne', 'ult', 'ule', 'ugt', 'uge'].includes(op)) return { w: 16, h: 14 };
  return { w: 15, h: 14 };
}

function buildCompactGraph() {
  const kept = new Map();
  const rawToVis = new Map();

  const dividerSpecs = [
    { key: 'umod_0', sinkName: 'r__95', name: 'umod_m0 (%255)', label: '%255' },
    { key: 'umod_1', sinkName: 'r__191', name: 'umod_m1 (%257)', label: '%257' },
  ];
  for (const spec of dividerSpecs) {
    const { sink, cone } = findDividerCone(spec.sinkName);
    if (sink && cone.size >= 16) {
      kept.set(spec.key, {
        key: spec.key,
        id: sink.id,
        name: spec.name,
        op: 'umod',
        bits: 8,
        reg: '',
        group: 'macro',
        track: 1,
        obs: sink.obs,
        isMacro: true,
        label: spec.label,
      });
      for (const idx of cone) rawToVis.set(idx, spec.key);
    }
  }

  for (const n of rawNodes) {
    if (rawToVis.has(n.idx)) continue;
    if (WIRING_OPS.has(n.op) && !keepSliceNames.has(n.name)) continue;
    if (
      (n.name.endsWith('_vld') ||
        n.name.endsWith('_rdy') ||
        n.name === 'active_inputs_valid_0' ||
        n.name === 'p0_stage_done') &&
      !['_pcm_s_vld', '_pcm_s_rdy', '_params_8b_r_vld', '_params_8b_r_rdy'].includes(n.name)
    ) {
      continue;
    }
    const key = `n${n.idx}`;
    rawToVis.set(n.idx, key);
    kept.set(key, {
      key,
      id: n.id,
      name: n.name,
      op: n.op,
      bits: n.bits,
      reg: n.reg,
      group: n.group,
      track: n.track,
      obs: n.obs,
      isMacro: false,
      label: '',
    });
  }

  const memoSources = new Map();
  function resolveDrivers(rawIdx, visited = new Set()) {
    if (memoSources.has(rawIdx)) return memoSources.get(rawIdx);
    if (visited.has(rawIdx)) return [];
    visited.add(rawIdx);
    const n = rawNodes[rawIdx];
    if (n.op === 'literal' || n.op === 'assert') return [];
    const visKey = rawToVis.get(rawIdx);
    if (visKey) return [{ key: visKey, bits: n.bits }];
    const res = [];
    for (const s of n.ins) res.push(...resolveDrivers(s, visited));
    memoSources.set(rawIdx, res);
    return res;
  }

  const edgeMap = new Map();
  function addEdge(srcKey, dstKey, bits) {
    if (srcKey === dstKey) return;
    const ek = `${srcKey}->${dstKey}`;
    const prev = edgeMap.get(ek);
    if (!prev || bits > prev.bits) edgeMap.set(ek, { src: srcKey, dst: dstKey, bits });
  }

  for (const n of rawNodes) {
    const dstKey = rawToVis.get(n.idx);
    if (!dstKey) continue;
    for (const s of n.ins) {
      if (rawToVis.get(s) === dstKey) continue;
      for (const d of resolveDrivers(s)) {
        addEdge(d.key, dstKey, Math.min(rawNodes[s].bits, d.bits));
      }
    }
  }

  const visList = [...kept.values()];
  const keyToIdx = new Map(visList.map((v, i) => [v.key, i]));
  const edges = [...edgeMap.values()].map((e) => ({
    src: keyToIdx.get(e.src),
    dst: keyToIdx.get(e.dst),
    bits: e.bits,
  }));

  const deg = new Int32Array(visList.length);
  for (const e of edges) {
    deg[e.src]++;
    deg[e.dst]++;
  }
  const activeMask = visList.map((v, i) => deg[i] > 0 || v.op === 'input_port' || v.op === 'output_port');
  const oldToNew = new Map();
  const finalNodes = [];
  visList.forEach((v, i) => {
    if (activeMask[i]) {
      oldToNew.set(i, finalNodes.length);
      finalNodes.push(v);
    }
  });
  const finalEdges = edges
    .filter((e) => oldToNew.has(e.src) && oldToNew.has(e.dst))
    .map((e) => ({ src: oldToNew.get(e.src), dst: oldToNew.get(e.dst), bits: e.bits }));

  return { nodes: finalNodes, edges: finalEdges };
}

const { nodes: vNodes, edges: vEdges } = buildCompactGraph();
const elk = new ELK();

const fanout = new Int32Array(vNodes.length);
for (const e of vEdges) fanout[e.src]++;

const elkChildren = vNodes.map((n, i) => {
  const sz = nodeSize(n.op, n.bits, n.isMacro);
  const layoutOptions = {};
  if (n.op === 'input_port' && !['_params_8b_r', '_params_8b_r_vld', '_pcm_s_rdy'].includes(n.name)) {
    layoutOptions['elk.layered.layering.layerConstraint'] = 'FIRST';
  } else if (n.name === '_pcm_s' || n.name === '_pcm_s_vld') {
    layoutOptions['elk.layered.layering.layerConstraint'] = 'LAST';
  }
  return { id: `v${i}`, width: sz.w, height: sz.h, layoutOptions };
});

const GLOBAL_FANOUT = 30;
const globalSrcs = new Set();
for (let i = 0; i < vNodes.length; i++) {
  if (fanout[i] > GLOBAL_FANOUT) globalSrcs.add(i);
}
const routedEdges = vEdges.filter((e) => !globalSrcs.has(e.src));
const elkEdges = routedEdges.map((e, idx) => ({
  id: `e${idx}`,
  sources: [`v${e.src}`],
  targets: [`v${e.dst}`],
}));

const graph = {
  id: 'root',
  layoutOptions: {
    'elk.algorithm': 'layered',
    'elk.direction': 'DOWN',
    'elk.edgeRouting': 'ORTHOGONAL',
    'elk.aspectRatio': '1.62',
    'elk.layered.crossingMinimization.strategy': 'LAYER_SWEEP',
    'elk.layered.thoroughness': '2',
    'elk.layered.nodePlacement.strategy': 'BRANDES_KOEPF',
    'elk.layered.layering.strategy': 'LONGEST_PATH',
    'elk.layered.mergeEdges': 'true',
    'elk.spacing.nodeNode': '6',
    'elk.layered.spacing.nodeNodeBetweenLayers': '72',
    'elk.spacing.edgeNode': '4',
    'elk.spacing.edgeEdge': '3',
    'elk.layered.spacing.edgeNodeBetweenLayers': '5',
    'elk.layered.spacing.edgeEdgeBetweenLayers': '4',
    'elk.padding': '[top=10,left=10,bottom=10,right=10]',
  },
  children: elkChildren,
  edges: elkEdges,
};

const t0 = Date.now();
const laid = await elk.layout(graph);
const ms = Date.now() - t0;

const DIG_X0 = 36;
const DIG_X1 = 860;
const DIG_Y0 = 212;
const DIG_Y1 = 718;
const digW = DIG_X1 - DIG_X0;
const digH = DIG_Y1 - DIG_Y0;
const ew = Math.max(1, laid.width);
const eh = Math.max(1, laid.height);

const scX = Math.min(digW / ew, digH / eh);
const scY = Math.min(digH / eh, scX * 1.85);
const ox = DIG_X0 + (digW - ew * scX) * 0.5;
const oyTop = DIG_Y1 - (digH - eh * scY) * 0.5;

const mapX = (x) => Number((ox + x * scX).toFixed(2));
const mapY = (y) => Number((oyTop - y * scY).toFixed(2));

const outNodes = laid.children.map((ch, i) => {
  const n = vNodes[i];
  const cx = mapX(ch.x + ch.width * 0.5);
  const cy = mapY(ch.y + ch.height * 0.5);
  const w = Number((ch.width * scX).toFixed(2));
  const h = Number((ch.height * scX).toFixed(2));
  const x = Number((cx - w * 0.5).toFixed(2));
  const yBot = Number((cy - h * 0.5).toFixed(2));
  return [n.id, n.name, n.op, n.bits, n.group, n.track, x, yBot, w, h, 0, n.obs, [], n.label || ''];
});

const outEdges = [];
const junctions = [];
const seenJunc = new Set();
for (let i = 0; i < laid.edges.length; i++) {
  const le = laid.edges[i];
  const ve = routedEdges[i];
  if (!le.sections || !le.sections.length) continue;
  for (const sec of le.sections) {
    const pts = [mapX(sec.startPoint.x), mapY(sec.startPoint.y)];
    if (sec.bendPoints) {
      for (const bp of sec.bendPoints) pts.push(mapX(bp.x), mapY(bp.y));
    }
    pts.push(mapX(sec.endPoint.x), mapY(sec.endPoint.y));
    outEdges.push([ve.src, ve.dst, ve.bits, pts]);
  }
  if (le.junctionPoints) {
    for (const jp of le.junctionPoints) {
      const jx = mapX(jp.x);
      const jy = mapY(jp.y);
      const jk = `${jx},${jy}`;
      if (!seenJunc.has(jk)) {
        seenJunc.add(jk);
        junctions.push([jx, jy, ve.src]);
      }
    }
  }
}

// Dynamically match FF register_write -> register_read pairs by IR register name
const regReads = new Map();
const regWrites = new Map();
vNodes.forEach((n, i) => {
  if (!n.reg) return;
  if (n.op === 'register_read') regReads.set(n.reg, i);
  else if (n.op === 'register_write') regWrites.set(n.reg, i);
});
const ffLinks = [];
for (const [reg, rwIdx] of regWrites.entries()) {
  if (regReads.has(reg)) ffLinks.push([rwIdx, regReads.get(reg)]);
}

for (const e of vEdges) outNodes[e.dst][12].push(e.src);

const southTargets = {
  'ua[5]': ['_pcm_s'],
  'ua[4]': [adcTapByStart.get(32), '_params_8b_r'].filter(Boolean),
  'ua[3]': [adcTapByStart.get(24), '_params_8b_r'].filter(Boolean),
  'ua[2]': [adcTapByStart.get(16), '_params_8b_r'].filter(Boolean),
  'ua[1]': [adcTapByStart.get(8), '_params_8b_r'].filter(Boolean),
  'ua[0]': [adcTapByStart.get(0), '_params_8b_r'].filter(Boolean),
};

const bundle = {
  mode: 'netlistsvg',
  variant: 'compact',
  die: irGraph.die,
  north_pins: irGraph.north_pins,
  south_pins: irGraph.south_pins,
  south_targets: southTargets,
  macros: irGraph.macros,
  tracks: irGraph.tracks,
  abi: irGraph.abi,
  ff_links: ffLinks,
  nodes: outNodes,
  edges: outEdges,
  junctions,
};

const gz = zlib.gzipSync(Buffer.from(JSON.stringify(bundle)), { level: 9 });
fs.writeFileSync(outB64Path, gz.toString('base64'));
console.log(
  `[compact] nodes=${outNodes.length}, edges=${outEdges.length}, junctions=${junctions.length}, ` +
    `ff_links=${ffLinks.length}, ELK=${ew.toFixed(0)}x${eh.toFixed(0)}, time=${ms}ms, gz=${(gz.length / 1024).toFixed(1)}KB`
);
