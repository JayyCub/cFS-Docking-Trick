// SPDX-License-Identifier: Apache-2.0
// A Crew Dragon style capsule, trunk and docking mechanism, built in code.
//
// Original work of this project: every surface below comes from a formula and
// the dimensions in DIM. Proportions follow published figures (4.0 m diameter,
// about 8.1 m long with trunk and closed nose, 15 deg sidewall) and NASA
// photographs, used as visual reference only. No mesh was imported or traced.
//
// Coordinates are the Dragon structural frame of
// sim/SIM_rpod/Modified_data/geometry.py: +Z out the docking port, +Y crew up,
// +X crew left, metres. Whatever the simulation defines is taken from its
// geometry (the argument of buildCrewDragon), not repeated here: the 16 Draco
// nozzles, the docking port, and the soft-capture ring with its petals and
// latches. So what is drawn is what the contact and thruster models use.
//
// Angles around the hull ("az") are measured from +X toward +Y. The nose hinge
// is at +Y (zenith at the ISS forward port), the side hatch at -Y.

import * as THREE from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

const RAD = Math.PI / 180;
const TAU = 2 * Math.PI;

export const DIM = {
  rimZ: -0.47, rimR: 1.12,          // forward edge of the sidewall (nose cone seal)
  shoulderZ: -3.70, shoulderR: 2.0, // widest point, 15 deg sidewall
  baseZ: -3.98, baseR: 1.80,        // heat shield edge, at the trunk interface
  shieldDepth: 0.24,                // heat shield dome
  trunkR: 1.83, trunkZ0: -4.02, trunkZ1: -7.62,
  finTipR: 2.72,
  noseH: 1.12,
  noseOpenDeg: 118,
  tunnelRi: 0.645, tunnelRo: 0.685, // docking tunnel, around the 0.63 m soft-capture ring
  hatchZ: -0.62,                    // forward hatch, down the tunnel
};
const POD_AZ = [27, 153, 207, 333];      // SuperDraco pods
const DRACO_AZ = [58, 122, 238, 302];    // side Draco clusters

const smooth = (a, b, x) => { const t = Math.min(1, Math.max(0, (x - a) / (b - a))); return t * t * (3 - 2 * t); };
const angDiff = (a, b) => { const d = (a - b) % TAU; return d > Math.PI ? d - TAU : d < -Math.PI ? d + TAU : d; };
const gauss = (x, s) => Math.exp(-0.5 * (x / s) ** 2);

// ---------------------------------------------------------------------------
// The capsule skin: radius as a function of azimuth and height
// ---------------------------------------------------------------------------
export function skinRadius(az, z) {
  const f = (DIM.rimZ - z) / (DIM.rimZ - DIM.shoulderZ);
  let r = DIM.rimR + (DIM.shoulderR - DIM.rimR) * f;
  // SuperDraco pods: flat-topped flutes that rise out of the cone and fade into the round base
  const pod = smooth(0.08, 0.62, f) * (1 - 0.75 * smooth(0.78, 1.0, f));
  for (const a of POD_AZ) r += 0.14 * pod * Math.exp(-((angDiff(az, a * RAD) / (12 * RAD)) ** 4));
  // the housings that carry the side Dracos
  for (const a of DRACO_AZ) r += 0.085 * gauss(angDiff(az, a * RAD), 13 * RAD) * gauss(z + 3.18, 0.32);
  return r;
}

function skinPoint(az, z, lift = 0) {
  const r = skinRadius(az, z);
  const p = new THREE.Vector3(r * Math.cos(az), r * Math.sin(az), z);
  return lift ? p.addScaledVector(skinFrame(az, z).n, lift) : p;
}

// Outward normal n, tangent u (increasing az), tangent v (forward)
function skinFrame(az, z) {
  const e = 1e-3;
  const u = skinPoint(az + e, z).sub(skinPoint(az - e, z)).normalize();
  const v = skinPoint(az, z + e).sub(skinPoint(az, z - e)).normalize();
  const n = u.clone().cross(v).normalize();
  return { n, u, v: n.clone().cross(u) };
}

// ---------------------------------------------------------------------------
// Geometry helpers
// ---------------------------------------------------------------------------
// A grid surface p(i/nu, j/nv); normals averaged from the faces, or given.
function gridSurface(nu, nv, at, normalAt) {
  const pos = [], uv = [], nor = [], idx = [];
  for (let j = 0; j <= nv; j++) for (let i = 0; i <= nu; i++) {
    const s = i / nu, t = j / nv, p = at(s, t);
    pos.push(p.x, p.y, p.z);
    uv.push(s, t);
    if (normalAt) { const n = normalAt(s, t); nor.push(n.x, n.y, n.z); }
  }
  for (let j = 0; j < nv; j++) for (let i = 0; i < nu; i++) {
    const a = j * (nu + 1) + i, b = a + 1, c = a + nu + 1, d = c + 1;
    idx.push(a, b, d, a, d, c);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  g.setIndex(idx);
  if (normalAt) g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3));
  else g.computeVertexNormals();
  return g;
}

// Surface of revolution about +Z from [r, z] points; listed forward to aft, it
// faces outward. Repeat a point to keep a hard edge there.
function lathe(points, seg = 96, a0 = 0, a1 = TAU) {
  const parts = [];
  let run = [points[0]];
  const flush = () => {
    if (run.length < 2) return;
    const pr = run, m = pr.length - 1;
    parts.push(gridSurface(seg, m, (s, t) => {
      const [r, z] = pr[Math.round(t * m)], a = a0 + s * (a1 - a0);
      return new THREE.Vector3(r * Math.cos(a), r * Math.sin(a), z);
    }, (s, t) => {
      const k = Math.round(t * m), a = a0 + s * (a1 - a0);
      const p = pr[Math.max(0, k - 1)], q = pr[Math.min(m, k + 1)];
      const dr = q[0] - p[0], dz = q[1] - p[1], l = Math.hypot(dr, dz) || 1;
      return new THREE.Vector3(-dz / l * Math.cos(a), -dz / l * Math.sin(a), dr / l);
    }));
  };
  for (let i = 1; i < points.length; i++) {
    const [r, z] = points[i], [pr, pz] = points[i - 1];
    if (r === pr && z === pz) { flush(); run = [points[i]]; } else run.push(points[i]);
  }
  flush();
  // gridSurface winds for a profile running aft to forward; these run the other way
  const g = parts.length > 1 ? mergeGeometries(parts) : parts[0];
  const ix = g.index.array;
  for (let i = 0; i < ix.length; i += 3) { const t = ix[i + 1]; ix[i + 1] = ix[i + 2]; ix[i + 2] = t; }
  return g;
}

// Turn a surface inside out
function flip(g) {
  const ix = g.index.array, no = g.attributes.normal.array;
  for (let i = 0; i < ix.length; i += 3) [ix[i], ix[i + 1]] = [ix[i + 1], ix[i]];
  for (let i = 0; i < no.length; i++) no[i] = -no[i];
  return g;
}

function box(w, h, d, matrix, bevel = 0) {
  let g;
  if (bevel) {
    const s = new THREE.Shape(), x = w / 2 - bevel, y = h / 2 - bevel;
    s.moveTo(-x, -y).lineTo(x, -y).lineTo(x, y).lineTo(-x, y).closePath();
    g = new THREE.ExtrudeGeometry(s, { depth: d - 2 * bevel, bevelSize: bevel, bevelThickness: bevel, bevelSegments: 3 });
    g.translate(0, 0, -d / 2 + bevel);
  } else g = new THREE.BoxGeometry(w, h, d);
  return g.applyMatrix4(matrix);
}

// Straight round bar between two points
function bar(a, b, r, seg = 10) {
  const d = b.clone().sub(a), g = new THREE.CylinderGeometry(r, r, d.length(), seg);
  return g.applyMatrix4(new THREE.Matrix4().compose(a.clone().add(b).multiplyScalar(0.5),
    new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.normalize()), new THREE.Vector3(1, 1, 1)));
}

const polar = (r, az, z) => new THREE.Vector3(r * Math.cos(az), r * Math.sin(az), z);
const at = (x, y, z) => new THREE.Matrix4().makeTranslation(x, y, z);
// Local x tangential, y radially outward, z forward, at a polar position
function polarFrame(r, az, z) {
  const c = Math.cos(az), s = Math.sin(az);
  return new THREE.Matrix4().set(s, c, 0, r * c, -c, s, 0, r * s, 0, 0, 1, z, 0, 0, 0, 1);
}

// Patches that follow the skin. Local (x, y) metres about (az, z): x along
// increasing az, y forward. `rot` turns the patch in that plane.
function onSkin(az, z, x, y, rot, lift) {
  const c = Math.cos(rot), s = Math.sin(rot);
  const px = c * x - s * y, py = s * x + c * y;
  const z2 = z + py * Math.cos(15 * RAD);
  return skinPoint(az + px / skinRadius(az, z), z2, lift);
}
const ellipsePatch = (az, z, a, b, rot, lift, seg = 32, rings = 3) =>
  gridSurface(seg, rings, (s, t) => onSkin(az, z, a * t * Math.cos(-s * TAU), b * t * Math.sin(-s * TAU), rot, lift));
const ellipseRing = (az, z, a, b, w, rot, lift) =>
  gridSurface(32, 1, (s, t) => onSkin(az, z, (a + w * (1 - t)) * Math.cos(s * TAU), (b + w * (1 - t)) * Math.sin(s * TAU), rot, lift));
const rectPatch = (az, z, w, h, rot, lift) =>
  gridSurface(10, 6, (s, t) => onSkin(az, z, (s - 0.5) * w, (t - 0.5) * h, rot, lift));

const GAP_LIFT = 0.003;   // drawn just proud of the skin
// Outline of a rounded rectangle on the skin: a panel gap
function panelLine(az, z, w, h, rad, width) {
  const x = w / 2 - rad, y = h / 2 - rad, pts = [];      // centre-line point + outward direction
  [[x, y], [-x, y], [-x, -y], [x, -y]].forEach(([cx, cy], q, c) => {
    for (let k = 0; k <= 5; k++) { const a = (q + k / 5) * Math.PI / 2; pts.push([cx, cy, Math.cos(a), Math.sin(a)]); }
    const [nx, ny] = c[(q + 1) % 4], a = (q + 1) * Math.PI / 2;
    for (let k = 1; k < 8; k++) pts.push([cx + (nx - cx) * k / 8, cy + (ny - cy) * k / 8, Math.cos(a), Math.sin(a)]);
  });
  return gridSurface(pts.length, 1, (s, t) => {
    const [cx, cy, dx, dy] = pts[Math.round(s * pts.length) % pts.length], o = rad + width * (0.5 - t);
    return onSkin(az, z, cx + o * dx, cy + o * dy, 0, GAP_LIFT);
  });
}
// A gap right around the hull, and one along it
const hoopLine = (z, width) =>
  gridSurface(160, 1, (s, t) => skinPoint(s * TAU, z + (t - 0.5) * width, GAP_LIFT));
const meridianLine = (az, z0, z1, width) =>
  gridSurface(1, 24, (s, t) => { const z = z0 + t * (z1 - z0); return skinPoint(az + (s - 0.5) * width / skinRadius(az, z), z, GAP_LIFT); });

// ---------------------------------------------------------------------------
// Textures, computed (no image files; also works without a DOM)
// ---------------------------------------------------------------------------
function makeTexture(w, h, pixel) {
  const d = new Uint8Array(w * h * 4);
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) d.set([...pixel(x, y), 255], 4 * (y * w + x));
  const t = new THREE.DataTexture(d, w, h);
  t.colorSpace = THREE.SRGBColorSpace;
  t.magFilter = THREE.LinearFilter;
  t.minFilter = THREE.LinearMipmapLinearFilter;
  t.generateMipmaps = true;
  t.anisotropy = 8;
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.needsUpdate = true;
  return t;
}
const hash = (a, b) => { const s = Math.sin(a * 127.1 + b * 311.7) * 43758.5453; return s - Math.floor(s); };

// One solar panel: 4 x 8 cells, silver tabs between, a pale frame round the panel
const solarTexture = () => makeTexture(256, 512, (x, y) => {
  if (x < 4 || x > 251 || y < 4 || y > 507) return [168, 172, 178];
  const cx = x % 64, cy = y % 64, k = hash(x >> 6, y >> 6);
  if (cx < 2 || cy < 2) return [126, 138, 156];
  if (cx + cy < 9 || (63 - cx) + (63 - cy) < 7) return [110, 120, 138];
  const bus = cy % 21 === 10 ? 16 : 0;
  return [16 + 9 * k + bus, 27 + 13 * k + bus, 62 + 26 * k + bus];
});

const flagTexture = () => makeTexture(190, 100, (x, y) => {
  const row = Math.min(12, Math.floor((99 - y) / (100 / 13)));     // y up
  if (x < 76 && row < 7) {
    const sx = x / 76 * 12 - 1, sy = (99 - y) / 53.8 * 10 - 1;     // 11 x 9 grid, alternate places
    const ix = Math.round(sx), iy = Math.round(sy);
    const star = ix >= 0 && ix <= 10 && iy >= 0 && iy <= 8 && (ix + iy) % 2 === 0 && Math.hypot(sx - ix, sy - iy) < 0.38;
    return star ? [240, 240, 240] : [40, 48, 92];
  }
  return row % 2 === 0 ? [172, 38, 50] : [240, 240, 240];
});

// Low metalness throughout: the scene has no reflections to light bare metal.
function makeMaterials() {
  const std = (color, roughness, metalness = 0, extra = {}) =>
    new THREE.MeshStandardMaterial({ color, roughness, metalness, ...extra });
  return {
    skin: std(0xe9eaec, 0.36),
    bulkhead: std(0xdedfe0, 0.5),
    noseInner: std(0xb4bab2, 0.7),
    line: std(0x7d8186, 0.8),
    cavity: std(0x070708, 0.9),
    lip: std(0x8f9296, 0.5, 0.15),
    bell: std(0x4a4644, 0.45, 0.3, { side: THREE.DoubleSide }),
    seal: std(0x9c3a22, 0.7),
    metal: std(0xa4a8ad, 0.36, 0.3),
    darkMetal: std(0x3b3e43, 0.5, 0.2),
    gold: std(0xc39a2c, 0.4, 0.2),
    glass: std(0x182634, 0.08, 0.3),
    ablator: std(0x4b3a30, 0.95),
    radiator: std(0xe4e6e8, 0.55),
    trunkInner: std(0x8d9197, 0.75, 0.1, { side: THREE.DoubleSide }),
    solar: std(0xffffff, 0.28, 0.25, { map: solarTexture() }),
    flag: std(0xffffff, 0.6, 0, { map: flagTexture() }),
    navRed: std(0x300000, 0.4, 0, { emissive: 0xff1408, emissiveIntensity: 1.2 }),
    navGreen: std(0x003010, 0.4, 0, { emissive: 0x10ff50, emissiveIntensity: 1.2 }),
  };
}

// Collects geometry by material, then makes one mesh per material: the whole
// vehicle is a few dozen draw calls.
class Builder {
  constructor(materials) { this.mats = materials; this.parts = {}; }
  add(mat, ...geos) {
    if (!this.mats[mat]) throw new Error(`no material ${mat}`);
    for (const g of geos) {
      if (!g.index) g.setIndex([...Array(g.attributes.position.count).keys()]);
      (this.parts[mat] ??= []).push(g);
    }
  }
  group(name) {
    const out = new THREE.Group();
    out.name = name;
    for (const [mat, geos] of Object.entries(this.parts)) {
      const m = new THREE.Mesh(mergeGeometries(geos), this.mats[mat]);
      m.name = `${name}:${mat}`;
      out.add(m);
    }
    return out;
  }
}

// ---------------------------------------------------------------------------
// Parts
// ---------------------------------------------------------------------------
function buildCapsule(b, g) {
  const D = DIM;
  // Sidewall
  b.add('skin', gridSurface(192, 54, (s, t) => skinPoint(s * TAU, D.shoulderZ + t * (D.rimZ - D.shoulderZ)),
    (s, t) => skinFrame(s * TAU, D.shoulderZ + t * (D.rimZ - D.shoulderZ)).n));
  // Shoulder, from the (slightly fluted) end of the sidewall round to the heat shield edge
  b.add('skin', gridSurface(192, 6, (s, t) => {
    const a = s * TAU, q = (1 - t) * Math.PI / 2;
    const r0 = skinRadius(a, D.shoulderZ);
    return polar(D.baseR + (r0 - D.baseR) * Math.cos(q), a, D.shoulderZ + (D.baseZ - D.shoulderZ) * Math.sin(q));
  }));
  // Heat shield: a shallow dome, seen down the open trunk
  const dome = [];
  for (let i = 0; i <= 12; i++) { const f = 1 - i / 12; dome.push([D.baseR * f, D.baseZ - D.shieldDepth * (1 - f * f)]); }
  b.add('ablator', lathe(dome, 96));

  // Forward bulkhead: flat, in the exit plane of the four forward Dracos
  const fwd = g.DRACO.filter(([, dir]) => dir[2] < -0.99);
  const side = g.DRACO.filter(([, dir]) => dir[2] >= -0.99);
  const zb = fwd[0][0][2], holeR = 0.095;
  const face = new THREE.Shape().absarc(0, 0, 1.03, 0, TAU);
  face.holes.push(new THREE.Path().absarc(0, 0, D.tunnelRo - 0.01, 0, TAU, true));
  for (const [p] of fwd) face.holes.push(new THREE.Path().absarc(p[0], p[1], holeR, 0, TAU, true));
  b.add('bulkhead', new THREE.ShapeGeometry(face, 48).translate(0, 0, zb),
    lathe([[1.03, zb], [1.06, zb - 0.01], [1.085, zb - 0.03], [1.09, D.rimZ - 0.01]], 128));
  b.add('seal', new THREE.TorusGeometry(D.rimR - 0.018, 0.02, 10, 128).translate(0, 0, D.rimZ + 0.004));
  for (const [p] of fwd) {
    b.add('cavity', flip(lathe([[holeR, zb], [holeR, zb - 0.22]], 28)).translate(p[0], p[1], 0),
      new THREE.CircleGeometry(holeR, 28).translate(p[0], p[1], zb - 0.22));
    b.add('lip', new THREE.TorusGeometry(holeR, 0.006, 8, 32).translate(p[0], p[1], zb));
    b.add('bell', lathe([[0.082, zb - 0.005], [0.07, zb - 0.05], [0.05, zb - 0.11], [0.028, zb - 0.17]], 28).translate(p[0], p[1], 0));
  }
  // Bulkhead fittings: relative-navigation sensors, cameras, umbilicals
  for (const az of [0, 180]) {
    b.add('darkMetal', box(0.13, 0.10, 0.07, polarFrame(0.79, az * RAD, zb + 0.03), 0.012));
    b.add('gold', box(0.07, 0.05, 0.02, polarFrame(0.79, az * RAD, zb + 0.07)));
  }
  const disc = (r, az, rad, mat, h = 0.012) => b.add(mat,
    new THREE.CylinderGeometry(rad, rad, h, 24).rotateX(Math.PI / 2).applyMatrix4(polarFrame(r, az * RAD, zb + h / 2)));
  disc(0.80, 118, 0.05, 'lip'); disc(0.80, 118, 0.038, 'glass', 0.02);
  disc(0.90, 131, 0.028, 'cavity'); disc(0.83, 134, 0.022, 'cavity'); disc(0.94, 121, 0.02, 'cavity');
  for (let i = 0; i <= 8; i++) disc(0.96, 145 + 2.4 * i, 0.036, 'cavity', 0.008);
  for (let i = 0; i < 36; i++) disc(1.01, i * 10 + 5, 0.008, 'line', 0.005);

  // Side Dracos: a scarfed opening in the skin at each of the sim's nozzles,
  // stretched along the exhaust where it leaves the skin at a shallow angle
  for (const [p, dir] of side) {
    const az = Math.atan2(p[1], p[0]), fr = skinFrame(az, p[2]);
    const ex = new THREE.Vector3(-dir[0], -dir[1], -dir[2]).normalize();
    const cosN = Math.max(0.4, Math.abs(ex.dot(fr.n)));
    const rot = Math.atan2(ex.dot(fr.v), ex.dot(fr.u));
    b.add('cavity', ellipsePatch(az, p[2], 0.062 / cosN, 0.050, rot, 0.006));
    b.add('lip', ellipseRing(az, p[2], 0.062 / cosN, 0.050, 0.010, rot, 0.007));
  }
  // SuperDracos: two covered nozzles low on each pod
  for (const a of POD_AZ) for (const s of [-1, 1]) {
    const az = (a + s * 5.6) * RAD;
    b.add('line', ellipseRing(az, -3.17, 0.135, 0.25, 0.012, 0, 0.004));
    b.add('darkMetal', ellipsePatch(az, -3.23, 0.105, 0.165, 0, 0.005));
  }

  // Side hatch and its two windows
  const H = 270 * RAD, zh = -1.95;
  b.add('line', panelLine(H, zh, 0.98, 0.86, 0.15, 0.014), panelLine(H, zh, 0.80, 0.68, 0.10, 0.007));
  b.add('darkMetal', rectPatch(H - 0.16, zh - 0.1, 0.13, 0.045, 0, 0.006));
  for (const s of [-1, 1]) {
    const az = H + s * 30 * RAD;
    b.add('glass', ellipsePatch(az, -1.92, 0.165, 0.215, 0, 0.007));
    b.add('lip', ellipseRing(az, -1.92, 0.165, 0.215, 0.022, 0, 0.008));
    b.add('line', ellipseRing(az, -1.92, 0.215, 0.265, 0.008, 0, 0.004));
  }
  // Parachute covers under the hinge, access panels, and the seams
  b.add('line', panelLine(90 * RAD, -1.25, 0.92, 0.95, 0.12, 0.010), panelLine(90 * RAD, -2.45, 1.15, 1.05, 0.12, 0.010));
  for (const az of [0, 180]) b.add('line', panelLine(az * RAD, -2.65, 0.42, 0.62, 0.06, 0.008));
  for (const az of [66, 114, 246, 294]) b.add('line', panelLine(az * RAD, -2.72, 0.30, 0.26, 0.04, 0.007));
  b.add('line', hoopLine(-3.56, 0.012), hoopLine(-0.66, 0.008));
  for (const az of [46, 134, 226, 314]) b.add('line', meridianLine(az * RAD, -3.56, -0.66, 0.008));
  for (let i = 0; i < 72; i++) b.add('line', ellipsePatch((i * 5 + 2.5) * RAD, -3.63, 0.009, 0.009, 0, 0.003, 8, 1));

  // Navigation lights: +X is crew left, so red there and green at -X
  b.add('navRed', ellipsePatch(0, -0.80, 0.022, 0.022, 0, 0.012));
  b.add('navGreen', ellipsePatch(Math.PI, -0.80, 0.022, 0.022, 0, 0.012));
  for (const a of [0, Math.PI]) for (const s of [-1, 1]) {
    b.add('cavity', ellipsePatch(a + s * 9 * RAD, -0.82, 0.045, 0.06, 0, 0.006));
    b.add('lip', ellipseRing(a + s * 9 * RAD, -0.82, 0.045, 0.06, 0.01, 0, 0.007));
  }
  for (const az of [47, 214]) b.add('flag', rectPatch(az * RAD, -1.75, 0.46, 0.242, 0, 0.005));

  // Umbilical fairing between capsule and trunk
  b.add('skin', box(0.36, 0.40, 0.62, polarFrame(1.96, 290 * RAD, -3.86), 0.05));
}

function buildTrunk(b) {
  const D = DIM, R = D.trunkR, z0 = D.trunkZ0, z1 = D.trunkZ1, len = z0 - z1;
  // Structure: a white shell with a machined ring at each end
  b.add('radiator', lathe([[R, z0], [R, z1]], 128, Math.PI, TAU));
  b.add('trunkInner', lathe([[R - 0.03, z0], [R - 0.03, z1]], 96));
  b.add('darkMetal', lathe([[R - 0.10, z0 + 0.03], [R + 0.004, z0 + 0.03], [R + 0.004, z0 + 0.03], [R + 0.004, z0 - 0.03]], 128));
  b.add('metal', lathe([[R + 0.012, z1 + 0.09], [R + 0.012, z1], [R + 0.012, z1], [R - 0.09, z1], [R - 0.09, z1], [R - 0.09, z1 + 0.09]], 128));
  // Solar half (+Y) and radiator half (-Y), in flat-looking panels
  const nAz = 10, nZ = 3;
  for (let i = 0; i < nAz; i++) for (let k = 0; k < nZ; k++) {
    const a0 = Math.PI * (i + 0.03) / nAz, a1 = Math.PI * (i + 0.97) / nAz;
    const za = z0 - 0.06 - (len - 0.18) * (k + 0.012) / nZ, zc = z0 - 0.06 - (len - 0.18) * (k + 0.988) / nZ;
    b.add('solar', lathe([[R + 0.012, za], [R + 0.012, zc]], 6, a0, a1));
    if (k < 2) b.add('line', lathe([[R + 0.003, zc - 0.002], [R + 0.003, zc - 0.012]], 6, a0 + Math.PI, a1 + Math.PI));
  }
  b.add('line', lathe([[R + 0.001, z0], [R + 0.001, z1]], 48, 0, Math.PI));
  for (let i = 0; i <= nAz; i++) {
    const a = Math.PI + Math.PI * i / nAz;
    b.add('line', lathe([[R + 0.003, z0 - 0.05], [R + 0.003, z1 + 0.09]], 1, a - 0.003, a + 0.003));
  }
  // Inside: stringers and frames
  for (let i = 0; i < 16; i++) b.add('trunkInner', box(0.05, 0.07, len, polarFrame(R - 0.07, (i + 0.5) * TAU / 16, (z0 + z1) / 2)));
  for (const z of [z0 - 1.2, z0 - 2.4]) b.add('trunkInner', lathe([[R - 0.03, z], [R - 0.13, z], [R - 0.13, z], [R - 0.13, z - 0.05], [R - 0.13, z - 0.05], [R - 0.03, z - 0.05]], 96));

  // Four fins, swept, with a flat tip rail
  for (let i = 0; i < 4; i++) {
    const half = 0.045, s = new THREE.Shape();      // x radial, y along +Z
    s.moveTo(R - 0.02, z1 + 0.10).lineTo(D.finTipR, z1 + 0.10).lineTo(D.finTipR, z1 + 0.85).lineTo(R - 0.02, z1 + 2.35).closePath();
    const fin = new THREE.ExtrudeGeometry(s, { depth: half, bevelEnabled: true, bevelSize: 0.02, bevelThickness: half / 2, bevelSegments: 2 });
    fin.translate(0, 0, -half / 2).rotateX(Math.PI / 2).rotateZ(i * Math.PI / 2);
    b.add('radiator', fin);
    b.add('metal', box(0.13, 0.035, 0.86, polarFrame(D.finTipR + 0.02, i * Math.PI / 2, z1 + 0.49), 0.01));
    b.add('darkMetal', box(0.16, 0.05, 2.3, polarFrame(R + 0.02, i * Math.PI / 2, z1 + 1.23), 0.012));
    if (i !== 3) for (const f of [-1, 1]) {   // cells on the fins of the solar half
      const quad = gridSurface(4, 4, (u, v) => {
        const r = R + 0.09 + u * (D.finTipR - R - 0.17);
        const top = z1 + 2.22 - (r - R) / (D.finTipR - R) * 1.5;
        return new THREE.Vector3(r, f * (half + 0.004), z1 + 0.17 + v * (top - z1 - 0.24));
      });
      if (f > 0) for (let j = 0, ix = quad.index.array; j < ix.length; j += 3) [ix[j], ix[j + 1]] = [ix[j + 1], ix[j]];
      quad.computeVertexNormals();
      b.add('solar', quad.rotateZ(i * Math.PI / 2));
    }
  }
}

// The nose cone, in a frame whose origin is the hinge line; +Z forward when closed.
const HINGE = { y: 1.17, z: DIM.rimZ + 0.02 };
function buildNose(b) {
  const D = DIM, prof = [], inner = [], n = 28;
  for (let i = 0; i <= n; i++) {
    const q = i / n * Math.PI / 2;                  // tip to rim, close points at the tip
    const h = Math.cos(q), r = Math.pow(1 - Math.pow(h, 1.7), 0.80 - 0.30 * h ** 4);   // the exponent falls to 1/2 for a round tip
    prof.push([D.rimR * r, D.noseH * h]);
    inner.push([(D.rimR - 0.05) * r, (D.noseH - 0.05) * h]);
  }
  const shift = (g) => g.translate(0, -HINGE.y, D.rimZ + 0.03 - HINGE.z);
  b.add('skin', shift(lathe(prof, 120)));
  b.add('noseInner', shift(flip(lathe(inner, 96))));
  b.add('bulkhead', shift(lathe([[D.rimR, 0], [D.rimR - 0.05, 0]], 120)));
  // Inner bulkhead: a ring round a dark opening, with its fittings
  const zi = 0.26, ri = 0.985;
  b.add('bulkhead', shift(flip(lathe([[0.70, zi], [ri, zi]], 96))));
  b.add('cavity', shift(flip(lathe([[0, zi + 0.12], [0.70, zi + 0.12]], 64))));
  b.add('line', shift(flip(lathe([[0.70, zi + 0.12], [0.70, zi]], 64))));
  b.add('metal', shift(new THREE.TorusGeometry(0.70, 0.014, 8, 80).translate(0, 0, zi)));
  for (let i = 0; i < 24; i++) b.add('darkMetal', shift(box(0.05, 0.03, 0.02, polarFrame(0.77, i * TAU / 24, zi - 0.008))));
  for (const az of [25, 155]) b.add('gold', shift(box(0.16, 0.10, 0.11, polarFrame(0.86, az * RAD, zi - 0.05), 0.02)));
  // Vent slot on the outside, opposite the hinge
  b.add('cavity', shift(box(0.12, 0.02, 0.035, polarFrame(1.0, 270 * RAD, 0.33))));
  // Hinge arms
  for (const x of [-0.10, 0.10]) {
    b.add('darkMetal', bar(new THREE.Vector3(x, 0, 0), new THREE.Vector3(x, -0.16, 0.02), 0.042),
      bar(new THREE.Vector3(x, -0.16, 0.02), new THREE.Vector3(x * 0.8, -0.27, 0.28), 0.036));
  }
  b.add('darkMetal', bar(new THREE.Vector3(-0.17, 0, 0), new THREE.Vector3(0.17, 0, 0), 0.03, 14));
  b.add('metal', bar(new THREE.Vector3(-0.09, -0.19, 0.09), new THREE.Vector3(0.09, -0.19, 0.09), 0.014));
}

function buildHinge(b, zb) {
  // The bracket on the bulkhead that carries the hinge line
  for (const x of [-0.135, 0.135]) {
    b.add('darkMetal', box(0.035, 0.34, 0.07, at(x, 0.93, zb + 0.03), 0.008));
    b.add('metal', new THREE.CylinderGeometry(0.045, 0.045, 0.045, 18).rotateZ(Math.PI / 2).translate(x * 1.05, 1.06, zb + 0.05));
  }
  b.add('darkMetal', box(0.26, 0.24, 0.05, at(0, 0.90, zb + 0.02), 0.008));
  b.add('metal', bar(new THREE.Vector3(0, 0.80, zb + 0.07), new THREE.Vector3(0, 1.04, zb + 0.07), 0.02));
}

// The part of the docking system fixed to the capsule. Port frame: the
// interface plane is z = 0.
function buildPortStructure(b, zb, portZ) {
  const D = DIM, floor = D.hatchZ - portZ, low = zb - portZ;
  // Tunnel: outer wall, hard-capture face, inner wall
  b.add('metal', lathe([[D.tunnelRi, 0], [D.tunnelRo, 0], [D.tunnelRo, 0], [D.tunnelRo, low]], 128));
  b.add('darkMetal', lathe([[D.tunnelRi, floor], [D.tunnelRi, 0]], 96));
  b.add('seal', new THREE.TorusGeometry(D.tunnelRo + 0.004, 0.007, 8, 128).translate(0, 0, -0.045));
  for (let i = 0; i < 12; i++) {                    // hard-capture hooks
    const a = (i * 30 + 15) * RAD;
    b.add('darkMetal', box(0.10, 0.03, 0.02, polarFrame((D.tunnelRi + D.tunnelRo) / 2, a, 0.002)));
    b.add('metal', box(0.035, 0.022, 0.05, polarFrame(D.tunnelRo + 0.008, a - 0.13, -0.03)),
      box(0.035, 0.022, 0.05, polarFrame(D.tunnelRo + 0.008, a + 0.13, -0.03)));
  }
  // Forward hatch at the bottom of the tunnel
  b.add('bulkhead', lathe([[0, floor + 0.05], [0.44, floor + 0.05], [0.47, floor + 0.03], [0.47, floor]], 72));
  b.add('darkMetal', lathe([[0.47, floor], [D.tunnelRi, floor]], 72));
  b.add('cavity', new THREE.CylinderGeometry(0.095, 0.095, 0.02, 32).rotateX(Math.PI / 2).translate(0, 0, floor + 0.055));
  b.add('metal', new THREE.TorusGeometry(0.10, 0.012, 8, 40).translate(0, 0, floor + 0.06),
    new THREE.TorusGeometry(0.40, 0.008, 6, 64).translate(0, 0, floor + 0.05));
  for (const a of [30, 150, 270]) b.add('line', box(0.24, 0.035, 0.02, polarFrame(0.32, a * RAD, floor + 0.055)));
  b.add('gold', box(0.10, 0.05, 0.02, at(-0.1, 0.22, floor + 0.06)), box(0.06, 0.04, 0.02, at(0.14, -0.2, floor + 0.06)));
}

// The soft-capture ring, in the ring's own frame (origin at the face centre).
function buildSoftCaptureRing(b, segs) {
  const tubes = segs.map(([p0, p1, r]) => ({ p0: new THREE.Vector3(...p0), p1: new THREE.Vector3(...p1), r }));
  // The sim's rim is a polygon of short capsules, its petals are pairs of
  // straight guides that meet at a tip above the face
  const rim = tubes.filter(t => Math.abs(t.p0.z - t.p1.z) < 1e-6);
  const guides = tubes.filter(t => Math.abs(t.p0.z - t.p1.z) >= 1e-6);
  const R = Math.hypot(rim[0].p0.x, rim[0].p0.y), rt = rim[0].r, z = rim[0].p0.z;
  b.add('metal', new THREE.TorusGeometry(R, rt, 14, 120).translate(0, 0, z));
  b.add('darkMetal', lathe([[R - 0.09, z + 0.015], [R - 0.01, z + 0.015], [R - 0.01, z + 0.015], [R - 0.01, z - 0.03],
    [R - 0.01, z - 0.03], [R - 0.09, z - 0.03], [R - 0.09, z - 0.03], [R - 0.09, z + 0.015]], 120));
  for (let i = 0; i < guides.length; i += 2) {
    const a = guides[i], c = guides[i + 1], tip = a.p1;
    // A plate between the two guides, its tip cut square, standing just inside them
    const cut = 0.84, p = [a.p0, c.p0, c.p0.clone().lerp(tip, cut), a.p0.clone().lerp(tip, cut)];
    const nrm = p[1].clone().sub(p[0]).cross(p[3].clone().sub(p[0])).normalize();
    const back = p.map(q => q.clone().addScaledVector(nrm, -0.016));
    const quads = [[p[0], p[1], p[2], p[3]], [back[1], back[0], back[3], back[2]],
      ...[0, 1, 2, 3].map(k => [p[(k + 1) % 4], p[k], back[k], back[(k + 1) % 4]])];
    for (const [q0, q1, q2, q3] of quads) {
      b.add('metal', gridSurface(1, 1, (s, t) => q0.clone().lerp(q1, s).lerp(q3.clone().lerp(q2, s), t)));
    }
    b.add('metal', bar(a.p0, p[3], a.r * 0.75), bar(c.p0, p[2], a.r * 0.75), bar(p[3], p[2], a.r * 0.75));
    const mid = p[0].clone().add(p[1]).multiplyScalar(0.5).lerp(tip, 0.35);
    const inward = new THREE.Matrix4().makeBasis(p[1].clone().sub(p[0]).normalize(),
      nrm.clone().cross(p[1].clone().sub(p[0]).normalize()), nrm).setPosition(mid);
    b.add('darkMetal', box(0.10, 0.055, 0.044, inward, 0.006));
  }
}

// ---------------------------------------------------------------------------
// The vehicle
// ---------------------------------------------------------------------------
/**
 * Build the vehicle from the simulation's geometry (/viewer/geometry.json).
 *
 * Returns:
 *   body     everything fixed to the capsule, and the nose cone
 *   ring     the soft-capture ring at its extended rest position. Move its
 *            parent, then call setRing() with the parent's matrix.
 *   setRing(matrix)      stretch the ring's six actuators to follow it
 *   setLatches(flags)    close (true) or open each capture latch
 *   setNose(fraction)    0 closed, 1 open (as built)
 */
export function buildCrewDragon(g) {
  const mats = makeMaterials();
  const T = g.DRAGON_PORT_T, P = g.DRAGON_PORT_POS;
  const port = new THREE.Matrix4().set(...T[0], P[0], ...T[1], P[1], ...T[2], P[2], 0, 0, 0, 1);
  const zb = g.DRACO.find(([, dir]) => dir[2] < -0.99)[0][2];
  const part = (name, fn) => { const b = new Builder(mats); fn(b); return b.group(name); };

  const body = new THREE.Group();
  body.name = 'crew_dragon';
  body.add(part('capsule', b => { buildCapsule(b, g); buildHinge(b, zb); }), part('trunk', buildTrunk));

  const nose = part('nose', buildNose);
  body.add(nose);
  const rod = new THREE.CylinderGeometry(1, 1, 1, 12), up = new THREE.Vector3(0, 1, 0);
  const place = (mesh, a, b, r) => {      // the unit rod, from a to b
    const d = b.clone().sub(a), len = d.length();
    mesh.position.copy(a).addScaledVector(d, 0.5);
    mesh.quaternion.setFromUnitVectors(up, d.divideScalar(len || 1));
    mesh.scale.set(r, len, r);
  };
  const links = [-0.135, 0.135].map((x, i) => {
    const m = new THREE.Mesh(rod, mats.darkMetal);
    m.name = `nose_link${i}`;
    body.add(m);
    return { x, m };
  });
  const setNose = (f) => {
    nose.rotation.x = -f * DIM.noseOpenDeg * RAD;
    nose.position.set(0, HINGE.y + 0.07 * f, HINGE.z + 0.17 * f);
    for (const { x, m } of links) {
      place(m, new THREE.Vector3(x, 1.06, zb + 0.05), new THREE.Vector3(x, nose.position.y, nose.position.z), 0.042);
    }
  };
  setNose(1);

  const portGroup = part('port', b => buildPortStructure(b, zb, P[2]));
  portGroup.applyMatrix4(port);
  body.add(portGroup);

  // Ring, at its rest position: the port plane plus the extension
  const ring = part('ring', b => buildSoftCaptureRing(b, g.chaser_interface));
  const rest = port.clone().multiply(at(0, 0, g.RING_EXTEND));
  ring.applyMatrix4(rest);

  // Capture latches on the ring
  const latches = g.CHASER_LATCH_DEG.map((deg, i) => {
    const latch = part(`latch${i}`, b => {
      b.add('gold', box(0.07, 0.022, 0.05, at(0, 0, 0.02), 0.005));
      b.add('gold', box(0.07, 0.045, 0.014, at(0, 0.018, 0.042)));
    });
    const mount = new THREE.Group();
    mount.applyMatrix4(polarFrame(g.LATCH_RADIUS, deg * RAD, -0.015));
    mount.add(latch);
    ring.add(mount);
    return latch;
  });
  const setLatches = (flags) => {
    for (let i = 0; i < latches.length; i++) latches[i].rotation.x = flags && flags[i] ? 0 : 50 * RAD;
  };
  setLatches([]);

  // Six actuators in pairs, from the tunnel floor to the ring
  const actuators = [];
  for (let i = 0; i < 6; i++) {
    const pair = Math.floor(i / 2) * 120 + 30, s = i % 2 ? 1 : -1;
    const base = polar(0.57, (pair + s * 48) * RAD, DIM.hatchZ - P[2] + 0.03).applyMatrix4(port);
    const top = polar(0.55, (pair + s * 9) * RAD, -0.05).applyMatrix4(rest);
    const sleeve = new THREE.Mesh(rod, mats.darkMetal), rodMesh = new THREE.Mesh(rod, mats.metal);
    sleeve.name = `actuator${i}:sleeve`; rodMesh.name = `actuator${i}:rod`;
    body.add(sleeve, rodMesh);
    actuators.push({ base, top, sleeve, rodMesh });
  }
  const tip = new THREE.Vector3(), dir = new THREE.Vector3();
  const setRing = (matrix) => {
    for (const a of actuators) {
      tip.copy(a.top).applyMatrix4(matrix);
      dir.copy(tip).sub(a.base);
      const len = dir.length();
      dir.divideScalar(len);
      const sl = Math.min(0.30, 0.85 * len);
      a.sleeve.quaternion.setFromUnitVectors(up, dir);
      a.sleeve.position.copy(a.base).addScaledVector(dir, sl / 2);
      a.sleeve.scale.set(0.024, sl, 0.024);
      a.rodMesh.quaternion.copy(a.sleeve.quaternion);
      a.rodMesh.position.copy(a.base).addScaledVector(dir, len / 2);
      a.rodMesh.scale.set(0.013, len, 0.013);
    }
  };
  setRing(new THREE.Matrix4());

  return { body, ring, nose, setRing, setLatches, setNose };
}
