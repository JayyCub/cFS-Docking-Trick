#!/usr/bin/env node
// SPDX-License-Identifier: Apache-2.0
// Build the station the 3D view draws, from two NASA models:
//
//   assets/iss.glb        the US segment's modules: the detailed model converted by
//                         convert_models.sh, with its small parts thinned out
//   assets/iss_outer.glb  what that model lacks: truss, solar arrays, radiators,
//                         Russian segment, robot arm and payloads, from NASA's
//                         full model (3D Resources, "ISS (D) (IGOAL)")
//
//   npm ci
//   node tools/build_station.mjs <core.glb> <full.glb>
//
// core.glb: the unthinned model, `git show e5288d2:ground/viewer/assets/iss.glb`.
// full.glb: the URL is in tools/iss_textures.py.
//
// NASA's full model is a tenth of the size and a mirror image of the station
// (its Kibo is to starboard), so it is turned back here. FIT comes from matching
// 4300 vertices the two models share, to about a centimetre.
//
// Nothing within KEEP of the docking port is thinned: that is what a docking
// crew and the docking camera look at up close.

import { statSync } from 'node:fs';
import { parseArgs } from 'node:util';
import { Document, Logger, NodeIO } from '@gltf-transform/core';
import { ALL_EXTENSIONS, EXTTextureWebP } from '@gltf-transform/extensions';
import { meshopt } from '@gltf-transform/functions';
import draco3d from 'draco3dgltf';
import { MeshoptDecoder, MeshoptEncoder, MeshoptSimplifier } from 'meshoptimizer';

const FIT = { scale: 9.83861, t: [-15.40619, 5.56422, -0.00288] };
const KEEP = { x: -3, radius: 3 };                  // m, in the core model's frame: port at x = 0.7, axis +X
// How far a surface may move, and the smallest separate part kept, m
const CORE = { error: 0.010, smallest: 0.07, flags: ['Permissive'] };
const OUTER = { error: 0.02, smallest: 0.15 };
const DETAIL = { error: 0.04, smallest: 0.5, flags: ['Permissive'] };      // the full model's "Details" parts
const THIN = new Set(['ELC_Base', 'ArgUS_2-1', 'MLI.Generic', 'Truss', 'BishopMaterial', 'STP-H11', 'Columbus.Payloads_01']);
// Materials of the full model joined into one, to save draw calls. PLAIN has no
// texture: experiments and fittings too small to be worth one each.
const SAME = {
  'ELC_Base.001': 'ELC_Base', 'ELC_Base.002': 'ELC_Base', 'ELC_Payloads_03.001': 'ELC_Payloads_03',
  'ELC4_Payloads': 'ELC_Payloads_04', 'Node.MLM1': 'Node.MRM1',
};
const PLAIN = new Set(['GITAI', 'AWE', 'EMIT', 'm_NLP', 'STPH7', 'STP-H8', 'STP-H9', 'AMS', 'BEAM', 'ISS_iSEEP2',
  'JEM_EF_GEDI', 'JEM_EF.Payload', 'JEM_EF.Payload02', 'JEM_EF_Payload03', 'ELC3_Payloads']);
const LEFT_OUT = new Set(['Lettering_1']);          // a few decals
const CELL = { core: 7, outer: 30 };                // m: split so that what is out of view, or casts no shadow on Dragon, is skipped
const CREASE = Math.cos(35 * Math.PI / 180);

// The full model's rotary joints -> their names here; solar_arrays.js turns them
const jointName = (name) => name.replace(/^PORT_ALPHA_ROT$/, 'alpha_port').replace(/^STBD_ALPHA_ROT$/, 'alpha_starboard')
  .replace(/^(?:PORT|STBD)_BETA_ROT_(\w+)$/, 'beta_$1');

const args = parseArgs({ allowPositionals: true, options: { stats: { type: 'boolean' } } });
const [corePath, fullPath] = args.positionals;
if (!fullPath) {
  console.error('usage: build_station.mjs <core.glb> <full.glb>');
  process.exit(2);
}
await Promise.all([MeshoptDecoder.ready, MeshoptEncoder.ready, MeshoptSimplifier.ready]);
MeshoptSimplifier.useExperimentalFeatures = true;
const io = new NodeIO().registerExtensions(ALL_EXTENSIONS).registerDependencies({
  'meshopt.decoder': MeshoptDecoder, 'meshopt.encoder': MeshoptEncoder,
  'draco3d.decoder': await draco3d.createDecoderModule(),
});

// Every primitive as plain arrays in the core model's frame.
function parts(doc, place) {
  const out = [];
  for (const node of doc.getRoot().listNodes()) {
    const W = node.getWorldMatrix();
    const joints = [];                              // outermost first: [{ name, at }]
    for (let n = node; n; n = n.getParentNode()) {
      const name = jointName(n.getName());
      if (place && name !== n.getName()) joints.unshift({ name, at: place(n.getWorldTranslation()) });
    }
    for (const prim of node.getMesh()?.listPrimitives() ?? []) {
      const pos = prim.getAttribute('POSITION'), tex = prim.getAttribute('TEXCOORD_0'), n = pos.getCount(), e = [];
      const P = new Float32Array(3 * n), UV = tex && new Float32Array(2 * n), I = Uint32Array.from(prim.getIndices().getArray());
      for (let i = 0; i < n; i++) {
        pos.getElement(i, e);
        const w = [0, 1, 2].map((k) => W[k] * e[0] + W[4 + k] * e[1] + W[8 + k] * e[2] + W[12 + k]);
        P.set(place ? place(w) : w, 3 * i);
        if (UV) UV.set(tex.getElement(i, e).slice(0, 2), 2 * i);
      }
      if (place) for (let i = 0; i < I.length; i += 3) [I[i], I[i + 1]] = [I[i + 1], I[i]];     // mirrored: turn the faces back out
      out.push({ name: node.getName(), material: prim.getMaterial()?.getName() ?? 'MLI.Generic', joints, P, UV, I });
    }
  }
  return out;
}

// One vertex per distinct position and texture coordinate.
function weld({ P, UV, I }) {
  const seen = new Map(), to = new Uint32Array(P.length / 3), p = [], uv = [];
  for (let i = 0; i < to.length; i++) {
    let key = `${Math.round(P[3 * i] * 5000)},${Math.round(P[3 * i + 1] * 5000)},${Math.round(P[3 * i + 2] * 5000)}`;
    if (UV) key += `,${Math.round(UV[2 * i] * 8192)},${Math.round(UV[2 * i + 1] * 8192)}`;
    let j = seen.get(key);
    if (j === undefined) {
      seen.set(key, j = p.length / 3);
      p.push(P[3 * i], P[3 * i + 1], P[3 * i + 2]);
      if (UV) uv.push(UV[2 * i], UV[2 * i + 1]);
    }
    to[i] = j;
  }
  const index = [];
  for (let i = 0; i < I.length; i += 3) {
    const a = to[I[i]], b = to[I[i + 1]], c = to[I[i + 2]];
    if (a !== b && b !== c && c !== a) index.push(a, b, c);
  }
  return { P: Float32Array.from(p), UV: UV && Float32Array.from(uv), I: Uint32Array.from(index) };
}

// Split into separate pieces by shared position: [{ index, box }].
function pieces({ P, I }) {
  const at = new Map(), id = new Uint32Array(P.length / 3), up = [];
  for (let i = 0; i < id.length; i++) {
    const key = `${Math.round(P[3 * i] * 2000)},${Math.round(P[3 * i + 1] * 2000)},${Math.round(P[3 * i + 2] * 2000)}`;
    if (!at.has(key)) { at.set(key, up.length); up.push(up.length); }
    id[i] = at.get(key);
  }
  const root = (x) => { while (up[x] !== x) x = up[x] = up[up[x]]; return x; };
  for (let i = 0; i < I.length; i += 3) for (const j of [1, 2]) up[root(id[I[i + j]])] = root(id[I[i]]);
  const found = new Map();
  for (let i = 0; i < I.length; i += 3) {
    const r = root(id[I[i]]);
    if (!found.has(r)) found.set(r, { index: [], box: [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity] });
    const f = found.get(r);
    for (let j = 0; j < 3; j++) {
      const v = I[i + j];
      f.index.push(v);
      for (let k = 0; k < 3; k++) {
        f.box[k] = Math.min(f.box[k], P[3 * v + k]);
        f.box[3 + k] = Math.max(f.box[3 + k], P[3 * v + k]);
      }
    }
  }
  return [...found.values()];
}
const size = (b) => Math.hypot(b[3] - b[0], b[4] - b[1], b[5] - b[2]);
const atPort = (b) => b[3] > KEEP.x && Math.hypot(Math.max(b[1], Math.min(0, b[4])), Math.max(b[2], Math.min(0, b[5]))) < KEEP.radius;

// Drop the smallest pieces, simplify the rest, leave those at the port alone.
function thin(part, { error, smallest, flags = [] }) {
  const w = weld(part), keep = [], work = [];
  for (const f of pieces(w)) {
    if (atPort(f.box)) for (const i of f.index) keep.push(i);
    else if (size(f.box) >= smallest) for (const i of f.index) work.push(i);
  }
  let slim = [];
  if (work.length) [slim] = MeshoptSimplifier.simplify(Uint32Array.from(work), w.P, 3, 0, error, ['ErrorAbsolute', 'Prune', ...flags]);
  return { ...part, ...w, I: Uint32Array.from([...keep, ...slim]) };
}

// Vertex normals averaged over faces that meet at less than the crease angle.
function finish({ P, UV, I }) {
  const F = new Float32Array(I.length), around = new Map(), out = { p: [], n: [], uv: [], i: [] }, made = new Map();
  const keyOf = (v) => `${Math.round(P[3 * v] * 5000)},${Math.round(P[3 * v + 1] * 5000)},${Math.round(P[3 * v + 2] * 5000)}`;
  for (let i = 0; i < I.length; i += 3) {
    const [a, b, c] = [I[i], I[i + 1], I[i + 2]].map((v) => [P[3 * v], P[3 * v + 1], P[3 * v + 2]]);
    const u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    F.set([u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]], i);      // length = twice the area
    for (let j = 0; j < 3; j++) { const k = keyOf(I[i + j]); (around.get(k) ?? around.set(k, []).get(k)).push(i); }
  }
  const len = (i) => Math.hypot(F[i], F[i + 1], F[i + 2]);
  for (let i = 0; i < I.length; i += 3) {
    const l = len(i);
    if (l < 1e-12) continue;
    for (let j = 0; j < 3; j++) {
      const v = I[i + j], key = keyOf(v), s = [0, 0, 0];
      for (const f of around.get(key)) {
        const m = len(f);
        if (m > 0 && (F[i] * F[f] + F[i + 1] * F[f + 1] + F[i + 2] * F[f + 2]) / (l * m) >= CREASE) for (let k = 0; k < 3; k++) s[k] += F[f + k];
      }
      const m = Math.hypot(...s) || 1, n = s.map((x) => x / m), id = `${v},${n.map((x) => Math.round(x * 100))}`;
      if (!made.has(id)) {
        made.set(id, out.p.length / 3);
        out.p.push(P[3 * v], P[3 * v + 1], P[3 * v + 2]);
        out.n.push(...n);
        if (UV) out.uv.push(UV[2 * v], UV[2 * v + 1]);
      }
      out.i.push(made.get(id));
    }
  }
  return out;
}

// Join parts of one material, split them by place, and write a GLB.
async function write(path, list, cell, original) {
  const doc = new Document().setLogger(new Logger(Logger.Verbosity.ERROR)), buffer = doc.createBuffer(), scene = doc.createScene('station'), groups = new Map();
  const put = (key, part, tris) => (groups.get(key) ?? groups.set(key, { material: part.material, joints: part.joints, items: [] }).get(key)).items.push({ part, tris });
  for (const part of list) {
    const moving = part.joints.map((j) => j.name).join('/');
    if (moving) {
      put(`${part.material}|${moving}`, part, part.I);
      continue;
    }
    const cells = new Map();
    for (let i = 0; i < part.I.length; i += 3) {
      const key = [0, 1, 2].map((k) => Math.floor((part.P[3 * part.I[i] + k] + part.P[3 * part.I[i + 1] + k] + part.P[3 * part.I[i + 2] + k]) / 3 / cell)).join();
      (cells.get(key) ?? cells.set(key, []).get(key)).push(part.I[i], part.I[i + 1], part.I[i + 2]);
    }
    for (const [key, tris] of cells) put(THIN.has(part.material) ? `${part.material}|${key}` : part.material, part, tris);
  }
  const materials = new Map(), total = {}, nodes = new Map();
  // A joint's node sits at its pivot, so turning the node turns the joint.
  const under = (joints) => {
    let parent = scene, from = [0, 0, 0];
    for (const { name, at } of joints) {
      if (!nodes.has(name)) {
        nodes.set(name, doc.createNode(name).setTranslation(at.map((v, k) => v - from[k])));
        parent.addChild(nodes.get(name));
      }
      parent = nodes.get(name);
      from = at;
    }
    return { parent, from };
  };
  for (const { material, joints, items } of groups.values()) {
    const { parent, from } = under(joints), p = [], n = [], uv = [], index = [], textured = items.every((x) => x.part.UV);
    for (const { part, tris } of items) {
      const f = finish({ P: part.P, UV: textured && part.UV, I: tris }), base = p.length / 3;
      for (let i = 0; i < f.p.length; i++) p.push(f.p[i] - from[i % 3]);
      for (const x of f.n) n.push(x);
      for (const x of f.uv) uv.push(x);
      for (const x of f.i) index.push(base + x);
    }
    if (!index.length) continue;
    if (!materials.has(material)) {
      const made = doc.createMaterial(material);
      const map = original?.getRoot().listMaterials().find((m) => m.getName() === material)?.getNormalTexture();
      if (map) made.setNormalTexture(doc.createTexture(map.getName()).setImage(map.getImage()).setMimeType(map.getMimeType()));
      materials.set(material, made);
    }
    const attribute = (type, data) => doc.createAccessor().setType(type).setArray(Float32Array.from(data)).setBuffer(buffer);
    const prim = doc.createPrimitive().setMaterial(materials.get(material))
      .setIndices(doc.createAccessor().setType('SCALAR').setArray(Uint32Array.from(index)).setBuffer(buffer))
      .setAttribute('POSITION', attribute('VEC3', p)).setAttribute('NORMAL', attribute('VEC3', n));
    if (textured) prim.setAttribute('TEXCOORD_0', attribute('VEC2', uv));
    parent.addChild(doc.createNode(material).setMesh(doc.createMesh(material).addPrimitive(prim)));
    total[material] = (total[material] ?? 0) + index.length / 3;
  }
  await finishDoc(doc, path);
  console.log(path, `${(statSync(path).size / 1e6).toFixed(1)} MB,`, Object.values(total).reduce((a, b) => a + b, 0), 'triangles,', groups.size, 'meshes');
  if (args.values.stats) console.log(total);
}

async function finishDoc(doc, path) {
  doc.createExtension(EXTTextureWebP).setRequired(true);
  // 16 bits: with fewer, decals that sit just off a hull sink into it
  await doc.transform(meshopt({ encoder: MeshoptEncoder, level: 'medium', quantizePosition: 16 }));
  await io.write(path, doc);
}

// Which of the full model's parts the core already has: most of their
// vertices lie on one of its vertices.
function missingFrom(core, list) {
  const cell = 0.03, grid = new Map(), key = (x, y, z) => `${x},${y},${z}`;
  for (const { P } of core) for (let i = 0; i < P.length; i += 3) {
    const k = key(Math.floor(P[i] / cell), Math.floor(P[i + 1] / cell), Math.floor(P[i + 2] / cell));
    const a = grid.get(k) ?? grid.set(k, []).get(k);
    if (a.length < 120) a.push(P[i], P[i + 1], P[i + 2]);
  }
  const touches = (x, y, z) => {
    const [i, j, k] = [x, y, z].map((v) => Math.floor(v / cell));
    for (let a = -1; a < 2; a++) for (let b = -1; b < 2; b++) for (let c = -1; c < 2; c++) {
      const near = grid.get(key(i + a, j + b, k + c)) ?? [];
      for (let q = 0; q < near.length; q += 3) if (Math.hypot(near[q] - x, near[q + 1] - y, near[q + 2] - z) < 0.012) return true;
    }
    return false;
  };
  return list.filter(({ P }) => {
    const step = 3 * Math.ceil(P.length / 600);
    let hit = 0, n = 0;
    for (let i = 0; i < P.length; i += step, n++) hit += touches(P[i], P[i + 1], P[i + 2]);
    return hit < 0.4 * n;
  });
}

const core = parts(await io.read(corePath));
const full = parts(await io.read(fullPath), ([x, y, z]) => [
  FIT.t[0] - FIT.scale * x, FIT.t[1] + FIT.scale * y, FIT.t[2] + FIT.scale * z]);
const outer = missingFrom(core, full).filter((p) => !LEFT_OUT.has(p.material));
for (const p of outer) {
  p.material = PLAIN.has(p.material) ? 'Plain' : SAME[p.material] ?? p.material;
  if (p.material === 'Plain') p.UV = null;
}
// NASA's file wraps the main radiators in the texture's solar cells (its left
// strip). They are white panels.
for (const p of outer.filter((q) => /^[PS]1_Radiator$/.test(q.name) && q.UV)) {
  const cells = [], rest = [];
  for (let i = 0; i < p.I.length; i += 3) {
    const u = (p.UV[2 * p.I[i]] + p.UV[2 * p.I[i + 1]] + p.UV[2 * p.I[i + 2]]) / 3;
    (u - Math.floor(u) < 0.22 ? cells : rest).push(p.I[i], p.I[i + 1], p.I[i + 2]);
  }
  outer.push({ ...p, material: 'Radiator', UV: null, I: Uint32Array.from(cells) });
  p.I = Uint32Array.from(rest);
}
await write('assets/iss_outer.glb', outer.map((p) => thin(p, /Details|GITAI|Payload|STP-H/.test(p.name) ? DETAIL : OUTER)), CELL.outer);

// The core: thinned, and split by place like the outer parts. Its normal maps
// are written out as they were (iss_materials.js supplies the colours).
await write('assets/iss.glb', core.map((p) => (THIN.has(p.material) ? thin(p, CORE) : p)), CELL.core, await io.read(corePath));
