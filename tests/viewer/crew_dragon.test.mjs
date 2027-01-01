// SPDX-License-Identifier: Apache-2.0
// Checks the procedural Crew Dragon model (ground/viewer/crew_dragon.js)
// against the sim's geometry: clean normals, render budget, nozzle placement,
// overall size, ring fit and actuator motion, and a clear docking path with the
// nose open. Needs Node 20+ and python3; nothing to install.
//
//   node --test tests/viewer/crew_dragon.test.mjs

import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { register } from 'node:module';
import { describe, it } from 'node:test';
import { fileURLToPath } from 'node:url';

const root = new URL('../../', import.meta.url);
const viewer = new URL('ground/viewer/', root).href;
const vendor = `${viewer}vendor/three/`;

// Map the page's import map onto the vendored files. There is no package.json,
// so Node has to be told that these .js files are ES modules.
const hook = `
export async function resolve(spec, context, next) {
  if (spec === 'three') spec = ${JSON.stringify(`${vendor}build/three.module.js`)};
  else if (spec.startsWith('three/addons/')) spec = ${JSON.stringify(`${vendor}addons/`)} + spec.slice(13);
  const found = await next(spec, context);
  return found.url.startsWith(${JSON.stringify(viewer)}) ? { ...found, format: 'module' } : found;
}`;
register(`data:text/javascript,${encodeURIComponent(hook)}`);

const THREE = await import('three');
const { buildCrewDragon, skinRadius, DIM } = await import(`${viewer}crew_dragon.js`);

const g = JSON.parse(execFileSync('python3', ['-c',
  "import sys,json; sys.path.insert(0,'ground'); import viewer_bridge; print(json.dumps(viewer_bridge.geometry()))"],
{ cwd: fileURLToPath(root), encoding: 'utf8' }));

const E = g.RING_EXTEND;
const T = g.DRAGON_PORT_T, P = g.DRAGON_PORT_POS;
const port = new THREE.Matrix4().set(...T[0], P[0], ...T[1], P[1], ...T[2], P[2], 0, 0, 0, 1);
const toPort = port.clone().invert();
const axis = new THREE.Vector3(T[0][2], T[1][2], T[2][2]);
const along = (d) => new THREE.Matrix4().makeTranslation(axis.clone().multiplyScalar(d));

// The vehicle as the viewer assembles it: the ring under a parent that the sim moves.
function assemble() {
  const craft = buildCrewDragon(g);
  const carrier = new THREE.Group(), scene = new THREE.Group();
  carrier.matrixAutoUpdate = false;
  carrier.add(craft.ring);
  scene.add(craft.body, carrier);
  const move = (m) => {
    carrier.matrix.copy(m);
    carrier.matrixWorldNeedsUpdate = true;
    craft.setRing(m);
    scene.updateMatrixWorld(true);
  };
  move(new THREE.Matrix4());
  return { ...craft, scene, move };
}

function meshes(obj) {
  const out = [];
  obj.traverse(o => { if (o.isMesh) out.push(o); });
  return out;
}

// World-space vertices of every mesh under obj
function vertices(obj) {
  return meshes(obj).flatMap(m => {
    const p = m.geometry.attributes.position;
    return Array.from({ length: p.count }, (_, i) => new THREE.Vector3().fromBufferAttribute(p, i).applyMatrix4(m.matrixWorld));
  });
}

const maxOf = (list, f) => list.reduce((a, v) => Math.max(a, f(v)), -Infinity);
const minOf = (list, f) => -maxOf(list, v => -f(v));
const radial = (v) => Math.hypot(v.x, v.y);
const near = (actual, want, tol, what) =>
  assert.ok(Math.abs(actual - want) <= tol, `${what}: ${actual.toFixed(4)}, want ${want.toFixed(4)} +/- ${tol}`);
const between = (x, lo, hi, what) => assert.ok(x >= lo && x <= hi, `${what}: ${x.toFixed(4)} outside ${lo}..${hi}`);

describe('Crew Dragon model', () => {
  it('has finite vertices and no triangle wound against its normals', (t) => {
    const { scene } = assemble();
    const bad = [];
    let checked = 0;
    for (const m of meshes(scene)) {
      const { position: p, normal: n } = m.geometry.attributes;
      assert.ok(n, `${m.name} has no normals`);
      assert.ok(p.array.every(Number.isFinite), `${m.name}: non-finite position`);
      assert.ok(n.array.every(Number.isFinite), `${m.name}: non-finite normal`);
      const ix = m.geometry.index?.array ?? [...Array(p.count).keys()];
      const tri = new THREE.Triangle(), face = new THREE.Vector3(), sum = new THREE.Vector3(), v = new THREE.Vector3();
      let flipped = 0;
      for (let i = 0; i < ix.length; i += 3) {
        tri.setFromAttributeAndIndices(p, ix[i], ix[i + 1], ix[i + 2]);
        if (tri.getArea() <= 1e-10) continue;
        checked++;
        sum.set(0, 0, 0);
        for (let k = 0; k < 3; k++) sum.add(v.fromBufferAttribute(n, ix[i + k]));
        if (tri.getNormal(face).dot(sum) < 0) flipped++;
      }
      if (flipped) bad.push(`${m.name}: ${flipped}`);
    }
    t.diagnostic(`${checked} triangles checked`);
    assert.deepEqual(bad, [], 'triangles facing against their vertex normals');
  });

  it('stays within the render budget', (t) => {
    const all = meshes(assemble().scene);
    const tris = all.reduce((n, m) => n + (m.geometry.index?.count ?? m.geometry.attributes.position.count) / 3, 0);
    t.diagnostic(`${tris} triangles, ${all.length} meshes`);
    assert.ok(tris < 160000, `${tris} triangles`);
    assert.ok(all.length < 70, `${all.length} meshes`);
  });

  it('puts the drawn Dracos on the hull, in the order and directions of the sim', (t) => {
    const side = g.DRACO.filter(([, d]) => d[2] >= -0.99);
    const fwd = g.DRACO.filter(([, d]) => d[2] < -0.99);
    assert.deepEqual([side.length, fwd.length], [12, 4]);
    const { nozzles } = assemble();
    assert.equal(nozzles.length, g.DRACO.length);
    const moved = [];
    nozzles.forEach(([p, out], i) => {
      const [pos, dir] = g.DRACO[i], sim = new THREE.Vector3(...pos);
      near(out.dot(new THREE.Vector3(...dir).normalize()), -1, 1e-3, `nozzle ${i} exhaust against the sim's force`);
      if (dir[2] < -0.99) return near(p.distanceTo(sim), 0, 1e-6, `forward nozzle ${i} from the sim's`);
      near(radial(p), skinRadius(Math.atan2(p.y, p.x), p.z), 1e-6, `side nozzle ${i} off the skin`);
      moved.push(p.distanceTo(sim));
    });
    t.diagnostic(`side nozzles drawn within ${(1000 * Math.max(...moved)).toFixed(2)} mm of the sim's`);
    assert.ok(Math.max(...moved) < 0.002, 'side nozzle away from the sim position');

    const { scene } = assemble();
    const bells = vertices(scene.getObjectByName('capsule:bell'));
    const bulkhead = scene.getObjectByName('capsule:bulkhead'), map = bulkhead.material.map.image;
    for (const [[x, y, z]] of fwd) {
      between(Math.hypot(x, y), DIM.tunnelRo, DIM.rimR, 'forward nozzle radius');
      // a bell is drawn with its exit ring centred on the sim's nozzle, in its plane
      const exit = bells.filter(v => Math.hypot(v.x - x, v.y - y) < 0.12 && Math.abs(v.z - z) < 1e-3);
      assert.ok(exit.length >= 8, `no bell exit at (${x}, ${y}, ${z})`);
      // looking down on the nozzle, the bulkhead is there but cut open
      const hits = new THREE.Raycaster(new THREE.Vector3(x, y, z + 2), new THREE.Vector3(0, 0, -1)).intersectObject(bulkhead);
      assert.ok(hits.length > 0, 'the bulkhead does not cover the nozzle');
      const alpha = (u, v) => map.data[4 * (Math.floor(v * map.height) * map.width + Math.floor(u * map.width)) + 3];
      assert.equal(alpha(hits[0].uv.x, hits[0].uv.y), 0, `the bulkhead blocks the nozzle at (${x}, ${y})`);
    }
    t.diagnostic(`forward nozzle radius ${Math.hypot(...fwd[0][0].slice(0, 2)).toFixed(4)} m`);
  });

  it('has the published length and diameter', (t) => {
    const craft = assemble();
    craft.setNose(0);
    craft.move(along(-E));
    const tip = maxOf(vertices(craft.nose), v => v.z);
    const aft = minOf(vertices(craft.body.getObjectByName('trunk')), v => v.z);
    let dia = 0;
    for (let j = 0; j <= 400; j++) {
      const z = DIM.shoulderZ + (DIM.rimZ - DIM.shoulderZ) * j / 400;
      for (let i = 0; i < 360; i++) {
        const a = i * Math.PI / 180;
        dia = Math.max(dia, skinRadius(a, z) + skinRadius(a + Math.PI, z));
      }
    }
    t.diagnostic(`length ${(tip - aft).toFixed(3)} m, capsule diameter ${dia.toFixed(3)} m`);
    between(tip - aft, 8.0, 8.4, 'length');
    between(dia, 3.9, 4.2, 'diameter');
  });

  it('encloses the retracted ring with the nose closed', (t) => {
    const craft = assemble();
    craft.setNose(0);
    craft.move(along(-E));
    // [z, r] profile of the revolved nose skin, aft to tip
    const rings = new Map();
    for (const v of vertices(craft.nose.getObjectByName('nose:noseSkin'))) {
      const k = v.z.toFixed(4);
      rings.set(k, Math.max(rings.get(k) ?? 0, radial(v)));
    }
    const prof = [...rings].map(([z, r]) => [Number(z), r]).sort((a, b) => a[0] - b[0]);
    const skinAt = (z) => {
      const i = prof.findIndex(([pz]) => pz >= z);
      if (i < 0) return 0;                      // beyond the tip
      const [z1, r1] = prof[i], [z0, r0] = prof[Math.max(0, i - 1)];
      return z1 === z0 ? r1 : r0 + (r1 - r0) * (z - z0) / (z1 - z0);
    };
    for (const latched of [false, true]) {
      craft.setLatches([latched, latched, latched]);
      craft.scene.updateMatrixWorld(true);
      // aft of the nose rim the ring is inside the capsule, not the cone
      const inCone = vertices(craft.ring).filter(v => v.z >= prof[0][0]);
      assert.ok(inCone.length > 0);
      const margin = minOf(inCone, v => skinAt(v.z) - radial(v));
      t.diagnostic(`latches ${latched ? 'closed' : 'open'}: least clearance ${margin.toFixed(4)} m over ${inCone.length} vertices`);
      assert.ok(margin >= 0, `ring pokes ${(-margin).toFixed(4)} m through the nose`);
    }
  });

  it('keeps the bulkhead and nose hinge under the closed nose', (t) => {
    const craft = assemble();
    craft.setNose(0);
    craft.scene.updateMatrixWorld(true);
    const nose = craft.nose.getObjectByName('nose:noseSkin');
    const inward = new THREE.Vector3();
    let least = Infinity;
    const under = ['capsule:bulkhead', 'capsule:darkMetal', 'nose:darkMetal', 'nose_link0', 'nose_link1'].flatMap(n => vertices(craft.scene.getObjectByName(n)));
    for (const v of under) {
      if (v.z < DIM.rimZ + 0.04) continue;      // below the nose cone's edge
      const r = radial(v), a = Math.atan2(v.y, v.x) + 1e-3;       // off the nose's own mesh edges
      const from = new THREE.Vector3(3 * Math.cos(a), 3 * Math.sin(a), v.z);
      const hit = new THREE.Raycaster(from, inward.set(-Math.cos(a), -Math.sin(a), 0)).intersectObject(nose)[0];
      assert.ok(hit, 'no nose cone outside the bulkhead');
      least = Math.min(least, radial(hit.point) - r);
    }
    t.diagnostic(`least gap ${least.toFixed(4)} m`);
    assert.ok(least > 0, `something pokes ${(-least).toFixed(4)} m through the nose`);
  });

  it('draws the ring where the contact model has it', (t) => {
    const { ring } = assemble();
    const segs = g.chaser_interface;
    const rim = segs.filter(([a, b]) => Math.abs(a[2] - b[2]) < 1e-6);
    const outer = Math.hypot(rim[0][0][0], rim[0][0][1]) + rim[0][2];
    const tipZ = maxOf(segs, ([a, b]) => Math.max(a[2], b[2]));
    // back into the ring's own frame: port axes, origin at the extended face
    const local = vertices(ring).map(v => v.applyMatrix4(toPort));
    const r = maxOf(local, radial), front = maxOf(local, v => v.z) - E;
    t.diagnostic(`outer radius ${r.toFixed(4)} (sim ${outer.toFixed(4)}), front ${front.toFixed(4)} (petal tip ${tipZ.toFixed(4)})`);
    near(r, outer, 0.005, 'ring outer radius');
    near(front, tipZ, 0.05, 'petal tip height');
  });

  it('draws the petals at the sim\'s angles, to the docking standard\'s outline', (t) => {
    const { ring } = assemble();
    const petal = vertices(ring.getObjectByName('ring:petal')).map(v => v.applyMatrix4(toPort)).map(v => v.setZ(v.z - E));
    const angle = (v, deg) => ((Math.atan2(v.y, v.x) * 180 / Math.PI - deg + 540) % 360) - 180;
    for (const deg of g.CHASER_PETALS_DEG) {
      const mine = petal.filter(v => Math.abs(angle(v, deg)) < 60);
      const [lo, hi] = [minOf(mine, v => angle(v, deg)), maxOf(mine, v => angle(v, deg))];
      t.diagnostic(`petal at ${deg}: ${lo.toFixed(1)} to ${hi.toFixed(1)} deg, tip ${maxOf(mine, v => v.z).toFixed(3)} m`);
      near(lo, -30, 0.7, 'petal edge'); near(hi, 30, 0.7, 'petal edge');
      near(maxOf(mine, v => v.z), g.PETAL_HEIGHT, 0.001, 'petal height');
    }
    // clear of the station's petals, which fill the gaps, and of its tunnel
    assert.ok(petal.every(v => g.CHASER_PETALS_DEG.some(d => Math.abs(angle(v, d)) < 30)), 'a petal crosses into a gap');
    assert.ok(petal.every(v => radial(v) + v.z <= g.PETAL_BASE_R + 1e-6), 'a petal pokes out of the 45 deg cone');
    assert.ok(minOf(petal, radial) > 0.38, 'the petals narrow the passage');
  });

  const rest = new THREE.Vector3(0, 0, E).applyMatrix4(port);
  const poses = [
    ['retracted 0.30 m', along(-0.30)],
    ['tilted 3 deg, 5 cm off axis', new THREE.Matrix4()
      .makeTranslation(rest.x + 0.05, rest.y, rest.z)
      .multiply(new THREE.Matrix4().makeRotationX(3 * Math.PI / 180))
      .multiply(new THREE.Matrix4().makeTranslation(-rest.x, -rest.y, -rest.z))],
  ];
  for (const [name, pose] of poses) {
    it(`keeps the actuators on the ring: ${name}`, (t) => {
      const craft = assemble();
      const ends = () => Array.from({ length: 6 }, (_, i) => {
        const m = craft.body.getObjectByName(`actuator${i}:rod`);
        return [0.5, -0.5].map(y => new THREE.Vector3(0, y, 0).applyMatrix4(m.matrixWorld));
      });
      const before = ends();
      craft.move(pose);
      const errs = ends().map(([top, base], i) => {
        const want = before[i][0].clone().applyMatrix4(pose);
        assert.ok(want.distanceTo(before[i][0]) > 0.01, 'pose does not move the attachment');
        return [top.distanceTo(want), base.distanceTo(before[i][1])];
      });
      const [top, base] = [0, 1].map(k => maxOf(errs, e => e[k]));
      t.diagnostic(`upper end error ${top.toExponential(1)} m, lower end drift ${base.toExponential(1)} m`);
      assert.ok(top < 1e-3, `upper end off by ${top} m`);
      assert.ok(base < 1e-3, `lower end moved ${base} m`);
    });
  }

  it('leaves the docking path clear with the nose open', (t) => {
    const craft = assemble();
    craft.setNose(1);
    craft.scene.updateMatrixWorld(true);
    const local = vertices(craft.nose).map(v => v.applyMatrix4(toPort));
    const ahead = local.filter(v => v.z > 0);
    const clear = minOf(ahead, radial);
    t.diagnostic(`${ahead.length} vertices forward of the port plane, nearest at radius ${clear.toFixed(3)} m`);
    assert.ok(clear >= 0.9, `open nose reaches radius ${clear.toFixed(3)} m`);
  });

  // The hull's colour at an azimuth (deg) and z, moved right and up (toward the nose) as seen from outside
  const { data, width, height } = meshes(buildCrewDragon(g).body).map(m => m.material.map?.image).find(m => m?.width === 4096 && m.height === 1024);
  const hull = (az, z, right = 0, up = 0) => {
    const col = Math.round((az * Math.PI / 180 + right / skinRadius(az * Math.PI / 180, z)) / (2 * Math.PI) * width);
    const row = Math.round((z + up * 0.9 - DIM.shoulderZ) / (DIM.rimZ - DIM.shoulderZ) * (height - 1));
    const i = 4 * (row * width + ((col % width) + width) % width);
    return [data[i], data[i + 1], data[i + 2]];
  };
  const isRed = ([r, , b]) => r > 1.8 * b, isBlue = ([r, , b]) => b > 1.4 * r;

  it('wears the NASA insignia on the other two pods', () => {
    for (const az of [153, 333]) for (const [x, y] of [[-0.03, 0.12], [-0.06, -0.12]]) {
      assert.ok(isBlue(hull(az, -1.75, x, y)), `no blue disc at ${az} deg`);
    }
  });

  it('wears a flag on two opposite pods, stripes round the hull and top to the nose', () => {
    for (const az of [27, 207]) {
      assert.ok(isBlue(hull(az, -1.75, -0.205, 0.108)), `no canton at the top left at ${az} deg`);
      for (const x of [-0.2, 0, 0.2]) assert.ok(isRed(hull(az, -1.75, x, -0.112)), `no bottom stripe at ${az} deg`);
      assert.ok(isRed(hull(az, -1.75, 0.2, 0.112)), `no top stripe at ${az} deg`);
    }
  });
});
