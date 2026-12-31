// SPDX-License-Identifier: Apache-2.0
// Checks the pure parts of the viewer's scenery: the Earth's noise tile and
// ground track (earth.js), the plumes' response to thruster level (plumes.js)
// and the ISS finishes against the model's material names (iss_materials.js).
// Needs Node 20+; nothing to install.
//
//   node --test tests/viewer/scene.test.mjs

import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { readdirSync, readFileSync } from 'node:fs';
import { register } from 'node:module';
import { describe, it } from 'node:test';
import { fileURLToPath } from 'node:url';

const viewer = new URL('../../ground/viewer/', import.meta.url).href;
const vendor = `${viewer}vendor/three/`;

// Map the page's import map onto the vendored files, as crew_dragon.test.mjs does.
const hook = `
export async function resolve(spec, context, next) {
  if (spec === 'three') spec = ${JSON.stringify(`${vendor}build/three.module.js`)};
  else if (spec.startsWith('three/addons/')) spec = ${JSON.stringify(`${vendor}addons/`)} + spec.slice(13);
  const found = await next(spec, context);
  return found.url.startsWith(${JSON.stringify(viewer)}) ? { ...found, format: 'module' } : found;
}`;
register(`data:text/javascript,${encodeURIComponent(hook)}`);

const THREE = await import('three');
const { groundAngle, nominalGround, noiseTile } = await import(`${viewer}earth.js`);
const { buildPlumes, flicker, level01, plumeGlow, plumeLength, plumeWidth } = await import(`${viewer}plumes.js`);
const { buildThrusterMarks, markFor, markPosition } = await import(`${viewer}thruster_marks.js`);
const { arrayAngles, buildArrays } = await import(`${viewer}solar_arrays.js`);
const { ISS_FINISH, ISS_MAPS, OUTER_FINISH, tintPanels } = await import(`${viewer}iss_materials.js`);

describe('thruster marks', () => {
  it('tells weak from dead by more than colour, and leaves healthy ones alone', () => {
    assert.deepEqual(markFor(4, 0, 1), { kind: 'dead', label: 'DEAD' });
    assert.deepEqual(markFor(4, 1, 0), { kind: 'dead', label: 'DEAD' });     // failed by a scenario
    assert.deepEqual(markFor(9, 0.7, 1), { kind: 'weak', label: '70%' });
    assert.equal(markFor(9, 1, 1), null);
    assert.equal(markFor(0, 1, 0), null);                                    // off in every flight
  });
  it('takes a recording without the channel as healthy', () => {
    assert.equal(markFor(4, undefined, undefined), null);
    assert.equal(markFor(4, null, null), null);
    const marks = buildThrusterMarks([[[1, 2, 3], [0, 0, 1]]]);
    marks.set(0, undefined, undefined);
    assert.equal(marks.objects[0].visible, false);
  });
  it('keeps the marks of one pod apart', () => {
    const [a, b, c] = [4, 8, 12].map((i) => markPosition(i, [0, 1.5, -2]));
    assert.ok(a[1] > 1.5 && b[1] - a[1] > 0.4 && c[1] - b[1] > 0.4, `${a} ${b} ${c}`);
    assert.equal(a[2], -2);
  });
});

describe('Earth', () => {
  const size = 128, tile = noiseTile(size);
  const at = (x, y, ch) => tile[4 * (y * size + x) + ch];

  it('makes a repeatable noise tile with four spread-out channels', () => {
    assert.deepEqual(noiseTile(size), tile);
    for (let ch = 0; ch < 4; ch++) {
      const v = Array.from({ length: size * size }, (_, p) => tile[4 * p + ch]);
      const mean = v.reduce((a, b) => a + b) / v.length;
      const dev = Math.sqrt(v.reduce((a, b) => a + (b - mean) ** 2, 0) / v.length);
      assert.ok(Math.abs(mean - 128) < 3, `channel ${ch} mean ${mean}`);
      assert.ok(dev > 40 && dev < 60, `channel ${ch} deviation ${dev}`);
    }
  });

  it('tiles without a seam', () => {
    // the step across the wrap is no bigger than a typical step inside
    for (let ch = 0; ch < 4; ch++) {
      let inside = 0, acrossX = 0, acrossY = 0;
      for (let i = 0; i < size; i++) {
        for (let j = 0; j < size - 1; j++) inside += Math.abs(at(j + 1, i, ch) - at(j, i, ch));
        acrossX += Math.abs(at(0, i, ch) - at(size - 1, i, ch));
        acrossY += Math.abs(at(i, 0, ch) - at(i, size - 1, ch));
      }
      inside /= size * (size - 1);
      assert.ok(acrossX / size < 1.3 * inside && acrossY / size < 1.3 * inside, `channel ${ch}`);
    }
  });

  it('scrolls the ground at the orbit rate, within one turn', () => {
    const n = 0.00113, turn = 2 * Math.PI;
    assert.ok(Math.abs((groundAngle(n, 100) - groundAngle(n, 0) + turn) % turn - 0.113) < 1e-9);
    for (const t of [0, 5000, 1e7]) assert.ok(groundAngle(n, t) >= 0 && groundAngle(n, t) < turn);
  });
});

describe('Earth without a ground_q', () => {
  it('flies an ISS-like track, nadir down and moving ahead', () => {
    const under = (a) => new THREE.Vector3(0, 0, -1).applyQuaternion(nominalGround(a));
    let north = 0;
    for (let a = 0; a < 6.28; a += 0.05) {
      north = Math.max(north, Math.asin(under(a).z) * 180 / Math.PI);
      const ahead = new THREE.Vector3(1, 0, 0).applyQuaternion(nominalGround(a));
      assert.ok(under(a + 1e-4).sub(under(a)).normalize().distanceTo(ahead) < 1e-3);
    }
    assert.ok(Math.abs(north - 51.64) < 0.1, `${north}`);
  });
});

describe('Plumes', () => {
  it('follows the thruster level as given, clamped to 0..1', () => {
    assert.deepEqual([undefined, null, -1, 0, 0.4, 1, 7, NaN].map(level01), [0, 0, 0, 0, 0.4, 1, 1, 0]);
    assert.ok(plumeLength(0.5) > plumeLength(0.1) && plumeWidth(1) === 1);
  });

  it('lifts short pulses, and keeps off dark and full on full', () => {
    assert.deepEqual([0, 1].map(plumeGlow), [0, 1]);
    assert.ok(plumeGlow(0.1) > 0.2 && plumeGlow(0.1) < plumeGlow(0.5));
  });

  it('flickers only slightly', () => {
    for (let s = 0; s < 2; s += 0.001) assert.ok(Math.abs(flicker(s, 3) - 1) <= 0.13 + 1e-9);
  });

  it('draws nothing for a thruster that is off, and flows against the force', () => {
    const plumes = buildPlumes([[[1, 2, 3], [0, 0, -1]], [[0, 0, 0], [1, 0, 0]]]);
    assert.deepEqual(plumes.objects.map((o) => o.visible), [false, false]);
    plumes.setLevel(0, 0.5);
    plumes.setLevel(9, 1);                             // more levels than thrusters: ignored
    plumes.tick(0);
    assert.deepEqual(plumes.objects.map((o) => o.visible), [true, false]);
    const [cone, glow] = plumes.objects[0].children;
    assert.ok(cone.material.uniforms.uGlow.value > 0 && glow.material.opacity > 0);
    const flow = new THREE.Vector3(0, -1, 0).applyQuaternion(cone.quaternion);
    assert.ok(flow.distanceTo(new THREE.Vector3(0, 0, 1)) < 1e-9);
    plumes.setLevel(0, 0);
    plumes.tick(0.1);                                  // fading
    assert.ok(plumes.objects[0].visible && cone.scale.y < plumeLength(0.5));
    plumes.tick(1);
    assert.equal(plumes.objects[0].visible, false);
  });
});

describe('Solar arrays', () => {
  it('points every wing\'s cells at the Sun, wherever it is', () => {
    const model = new THREE.Group(), cells = [];
    for (const [side, inboard, wings] of [['port', 1, ['2A', '4A', '2B', '4B']], ['starboard', -1, ['1A', '3A', '1B', '3B']]]) {
      const alpha = new THREE.Group();
      alpha.name = `alpha_${side}`;
      model.add(alpha);
      for (const wing of wings) {
        const beta = new THREE.Group(), cell = new THREE.Object3D();
        beta.name = `beta_${wing}`;
        cell.position.set(0, 0, inboard);
        alpha.add(beta.add(cell));
        cells.push([beta, cell]);
      }
    }
    const arrays = buildArrays(model);
    for (let k = 0; k < 200; k++) {
      const sun = new THREE.Vector3().setFromSphericalCoords(1, Math.acos(1 - (2 * k + 1) / 200), k * 2.4);
      arrays.point(sun.toArray());
      model.updateMatrixWorld(true);
      for (const [beta, cell] of cells) {
        const facing = cell.getWorldPosition(new THREE.Vector3()).sub(beta.getWorldPosition(new THREE.Vector3()));
        assert.ok(facing.distanceTo(sun) < 1e-6, `${beta.name} at ${sun.toArray()}`);
      }
    }
  });

  it('rolls only the alpha joint as the station goes round', () => {
    const at = (a) => arrayAngles([0.8 * Math.sin(a), 0.8 * Math.cos(a), 0.6]).port;
    assert.ok(Math.abs(at(1).beta - at(2).beta) < 1e-9);
    assert.ok(Math.abs(Math.abs(at(1).alpha - at(2).alpha) - 1) < 1e-9);
  });
});

describe('ISS finishes', () => {
  const read = (file) => {
    const glb = readFileSync(new URL(`${viewer}assets/${file}`));
    return { glb, gltf: JSON.parse(glb.subarray(20, 20 + glb.readUInt32LE(12)).toString('utf8')) };
  };
  const { glb, gltf } = read('iss.glb'), outer = read('iss_outer.glb');

  it('names exactly the materials of the model', () => {
    assert.deepEqual(Object.keys(ISS_FINISH).sort(), gltf.materials.map((m) => m.name).sort());
    assert.deepEqual(Object.keys(OUTER_FINISH).sort(), outer.gltf.materials.map((m) => m.name).sort());
  });

  it('has a texture file for each textured material, which has coordinates for it', () => {
    const files = readdirSync(new URL(`${viewer}assets/iss/`)).filter((f) => f.endsWith('.webp'));
    const worn = [...Object.entries(ISS_MAPS).map(([name, file]) => [gltf, name, file]),
      ...Object.entries(OUTER_FINISH).filter(([, f]) => f[0]).map(([name, f]) => [outer.gltf, name, f[0]])];
    assert.deepEqual(files.sort(), [...new Set(worn.map(([, , file]) => `${file}.webp`))].sort());
    for (const [model, name] of worn) {
      const prims = model.meshes.flatMap((m) => m.primitives).filter((p) => model.materials[p.material].name === name);
      assert.ok(prims.length && prims.every((p) => p.attributes.TEXCOORD_0 !== undefined), name);
    }
  });

  it('has the array joints on the truss, the wings clear of the approach at any angle', async () => {
    const names = outer.gltf.nodes.map((n) => n.name).filter((n) => /^(alpha|beta)_/.test(n)).sort();
    assert.deepEqual(names, ['alpha_port', 'alpha_starboard', ...['1A', '1B', '2A', '2B', '3A', '3B', '4A', '4B'].map((w) => `beta_${w}`)]);
    for (const alpha of outer.gltf.nodes.filter((n) => /^alpha_/.test(n.name))) {
      const wings = alpha.children.map((c) => outer.gltf.nodes[c]).filter((n) => /^beta_/.test(n.name));
      assert.equal(wings.length, 4);
      // a wing is 12 m wide, and turning about the truss does not bring it inboard
      for (const w of wings) assert.ok(Math.abs(alpha.translation[2] + w.translation[2]) - 8 > 20, w.name);
    }
  });

  it('keeps the frame affordable, and the approach clear of scenery', async () => {
    const triangles = (g) => g.meshes.flatMap((m) => m.primitives).reduce((n, p) => n + g.accessors[p.indices].count / 3, 0);
    assert.ok(triangles(gltf) < 300000 && triangles(outer.gltf) < 280000, `${triangles(gltf)} + ${triangles(outer.gltf)}`);
    // nothing within 5 m of the port's axis comes as far forward as the port (x = 0.686)
    const ahead = (await vertices(outer)).filter((v) => v.x > 0.5 && Math.hypot(v.y, v.z) < 5);
    assert.equal(ahead.length, 0);
  });

  // Every vertex of a model, in its scene's frame, with the joints as built.
  const vertices = async ({ glb, gltf }) => {
    const { MeshoptDecoder } = await import('three/addons/libs/meshopt_decoder.module.js');
    await MeshoptDecoder.ready;
    const bin = glb.subarray(20 + glb.readUInt32LE(12) + 8), views = new Map(), out = [];
    const parent = new Map(gltf.nodes.flatMap((n) => (n.children ?? []).map((c) => [gltf.nodes[c], n])));
    for (const node of gltf.nodes.filter((n) => n.mesh !== undefined)) {
      const m = new THREE.Matrix4().compose(new THREE.Vector3(...(node.translation ?? [0, 0, 0])),
        new THREE.Quaternion(...(node.rotation ?? [0, 0, 0, 1])), new THREE.Vector3(...(node.scale ?? [1, 1, 1])));
      if (node.matrix) m.fromArray(node.matrix);
      for (let n = parent.get(node); n; n = parent.get(n)) m.premultiply(new THREE.Matrix4().makeTranslation(...(n.translation ?? [0, 0, 0])));
      for (const prim of gltf.meshes[node.mesh].primitives) {
        const acc = gltf.accessors[prim.attributes.POSITION], view = gltf.bufferViews[acc.bufferView];
        const x = view.extensions.EXT_meshopt_compression;
        if (!views.has(acc.bufferView)) {
          const to = new Uint8Array(x.count * x.byteStride);
          MeshoptDecoder.decodeGltfBuffer(to, x.count, x.byteStride, bin.subarray(x.byteOffset ?? 0, (x.byteOffset ?? 0) + x.byteLength), x.mode, x.filter);
          views.set(acc.bufferView, to);
        }
        const [Type, unit] = { 5122: [Int16Array, 32767], 5123: [Uint16Array, 65535], 5126: [Float32Array, 1] }[acc.componentType];
        const raw = new Type(views.get(acc.bufferView).buffer), step = x.byteStride / Type.BYTES_PER_ELEMENT;
        const from = (acc.byteOffset ?? 0) / Type.BYTES_PER_ELEMENT, k = acc.normalized ? 1 / unit : 1;
        for (let i = 0; i < acc.count; i++) {
          const v = new THREE.Vector3().fromArray(raw, from + i * step).multiplyScalar(k).applyMatrix4(m);
          out.push(v);
        }
      }
    }
    return out;
  };

  // Vertices of the model near the forward port, as [ahead (model +X), port angle, radius]
  // with the angle seen from ahead of the port, +Y up, as in the sim's port frame.
  const portVertices = async () => {
    const near = (await vertices({ glb, gltf })).filter((v) => v.x > 0.6 && Math.hypot(v.y, v.z) < 0.9);
    return near.map((v) => [v.x, (Math.atan2(v.y, -v.z) * 180 / Math.PI + 360) % 360, Math.hypot(v.y, v.z)]);
  };

  it('has the station\'s petals where the sim has them, and its docking face on the sim\'s port', async (t) => {
    const { ALIGN } = await import(`${viewer}model_align.js`);
    const g = JSON.parse(execFileSync('python3', ['-c',
      "import sys,json; sys.path.insert(0,'ground'); import viewer_bridge; print(json.dumps(viewer_bridge.geometry()))"],
    { cwd: fileURLToPath(new URL('../../', import.meta.url)), encoding: 'utf8' }));
    const all = await portVertices(), face = g.ISS_PORT_POS[0] - ALIGN.iss.t[0];
    const tips = all.filter(([x]) => x > face + 0.8 * g.PETAL_HEIGHT);
    const off = (a, b) => Math.abs((a - b + 540) % 360 - 180);
    for (const want of g.TARGET_PETALS_DEG) {
      const near = tips.filter(([, a]) => off(a, want) < 30).map(([, a]) => (a - want + 540) % 360 - 180);
      assert.ok(near.length > 10, `no petal at ${want} deg`);
      const mid = (Math.min(...near) + Math.max(...near)) / 2;
      t.diagnostic(`petal at ${(want + mid).toFixed(1)} deg`);
      assert.ok(Math.abs(mid) < 2, `petal ${mid.toFixed(1)} deg from ${want}`);
    }
    assert.ok(tips.every(([, a]) => g.TARGET_PETALS_DEG.some((p) => off(a, p) < 30)), 'something between the petals');
    const top = Math.max(...all.filter(([, , r]) => r < 0.45).map(([x]) => x));
    t.diagnostic(`petals ${(top - face).toFixed(3)} m high`);
    assert.ok(Math.abs(top - face - g.PETAL_HEIGHT) < 0.01, 'the docking face is not on the sim\'s port');
    // the broad flat ring round the petals lies on the mating plane
    assert.ok(all.filter(([x, , r]) => r > 0.61 && Math.abs(x - face) < 0.002).length > 100, 'no docking face at the port');
  });

  it('adds the panel tint to three.js\'s standard shader', () => {
    const { vertexShader, fragmentShader } = THREE.ShaderLib.physical;
    const shader = { uniforms: {}, vertexShader, fragmentShader };
    tintPanels(shader, 13, 0.1);
    assert.ok(shader.vertexShader.includes('vPanel = position'));
    assert.ok(shader.fragmentShader.includes('diffuseColor.rgb *= 1.0 + uPanelTint'));
    assert.equal(shader.uniforms.uPanelTint.value, 0.1);
  });
});
