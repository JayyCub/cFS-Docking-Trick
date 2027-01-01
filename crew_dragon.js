// SPDX-License-Identifier: Apache-2.0
// A Crew Dragon style capsule, trunk and docking mechanism, built in code.
//
// Original work of this project: every surface below comes from a formula and
// the dimensions in DIM. Proportions follow published figures (4.0 m diameter,
// about 8.1 m long with trunk and closed nose, 15 deg sidewall), and the
// formulas' constants were set by comparing the outline with NASA photographs.
// No mesh or image was imported. Paint, panel lines, fasteners and openings are
// textures painted at start-up by surface_paint.js.
//
// Coordinates are the Dragon structural frame of
// sim/SIM_rpod/Modified_data/geometry.py: +Z out the docking port, +Y crew up,
// +X crew left, metres. Whatever the simulation defines is taken from its
// geometry (the argument of buildCrewDragon), not repeated here: the Draco
// nozzles, the docking port, and the soft-capture ring with its petals and
// latches. buildCrewDragon returns the nozzles for the plumes.
//
// Angles around the hull ("az") are measured from +X toward +Y. The nose hinge
// is at +Y (zenith at the ISS forward port), the side hatch at -Y.

import * as THREE from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import * as INSIGNIA from './nasa_insignia.js';
import { Paint, clamp01, dataTexture, hash, noise, sdEllipse, sdRoundRect, smoothMin } from './surface_paint.js';

const RAD = Math.PI / 180;
const TAU = 2 * Math.PI;

export const DIM = {
  rimZ: -0.47, rimR: 1.075,         // forward edge of the sidewall (nose cone seal)
  shoulderZ: -3.80, shoulderR: 2.0, // aft end of the painted sidewall, 15 deg
  baseZ: -4.12, baseR: 1.88,        // metal base band ends here, at the trunk interface
  shieldDepth: 0.24,                // heat shield dome
  trunkR: 1.86, trunkZ0: -4.16, trunkZ1: -7.76,
  finTipR: 2.50,
  noseH: 0.909,
  noseOpenDeg: 118,
  bulkheadR: 1.045, domeH: 0.28,     // forward bulkhead: a dome round the docking tunnel
  tunnelRi: 0.6275, tunnelRo: 0.685, // docking tunnel (IDSS), around the 0.61 m soft-capture ring
  hatchZ: -0.72,                    // forward hatch, down the tunnel
};
const POD_AZ = [27, 153, 207, 333];      // SuperDraco pods
// Markings on the pods, placed from NASA photographs of Demo-1 and Demo-2 from ahead
const FLAG_AZ = [POD_AZ[0], POD_AZ[2]], INSIGNIA_AZ = [POD_AZ[1], POD_AZ[3]], INSIGNIA_H = 0.30;
const MARKING_Z = -1.75, FLAG = { w: 0.46, h: 0.242 };   // m
const DRACO_AZ = [59, 121, 239, 301];    // side Draco clusters
// One cluster's three openings, forward to aft: half length and half width on the skin
const SIDE_DRACO = [
  { a: 0.135, b: 0.062 },
  { a: 0.105, b: 0.068 },
  { a: 0.125, b: 0.060 },
];
const ALCOVE = { top: -2.40, bottom: -3.80 };   // the hollow each SuperDraco pair fires down

// 0 at a, 1 at b
const smooth = (a, b, x) => { const t = Math.min(1, Math.max(0, (x - a) / (b - a))); return t * t * (3 - 2 * t); };
const angDiff = (a, b) => { const d = (a - b) % TAU; return d > Math.PI ? d - TAU : d < -Math.PI ? d + TAU : d; };
const gauss = (x, s) => Math.exp(-0.5 * (x / s) ** 2);

// ---------------------------------------------------------------------------
// The capsule skin: radius as a function of azimuth and height
// ---------------------------------------------------------------------------
const coneRadius = (z) => DIM.rimR + (DIM.shoulderR - DIM.rimR) * (DIM.rimZ - z) / (DIM.rimZ - DIM.shoulderZ);
export function skinRadius(az, z) {
  const f = (DIM.rimZ - z) / (DIM.rimZ - DIM.shoulderZ), cone = coneRadius(z);
  // SuperDraco pods: straight out from the rim to just past half way, then
  // parallel to the axis until the cone catches up
  const left = 1 - f / 0.55, bend = (left + Math.sqrt(left * left + 0.012)) / 2;
  const pod = Math.max(0, 1.99 - (1.99 - DIM.rimR) * bend - cone);
  const half = (16.5 + 7 * smooth(0.45, 1, f)) * RAD;      // they broaden aft, round the hollows
  let r = cone;
  for (const a of POD_AZ) r += pod * Math.exp(-(Math.abs(angDiff(az, a * RAD) / half) ** 6));
  // the hollows below the engines, moulded in: a steep roof, then a floor that
  // runs out to the base
  if (z < ALCOVE.top) {
    const floor = cone - 0.05 * (1 - smooth(-3.0, ALCOVE.bottom, z));
    for (const a of POD_AZ) {
      const inside = alcoveInside(angDiff(az, a * RAD), a * RAD, z);
      if (inside > 0) r += (Math.min(r, floor) - r) * ease(inside / 0.19) * smooth(ALCOVE.top, ALCOVE.top - 0.22, z);
    }
  }
  return r;
}
const ease = (x) => { const t = clamp01(x); return t * t * t * (t * (6 * t - 15) + 10); };   // no crease at either end
// Metres inside the edge of a SuperDraco hollow: an arch that widens aft, more
// so on the side away from the other pod of the pair
function alcoveInside(da, az, z) {
  const t = (ALCOVE.top - z) / (ALCOVE.top - ALCOVE.bottom), q = Math.min(1, t / 0.22);
  const half = (da * Math.sign(Math.sin(2 * az)) > 0 ? 15 + 11 * t : 12 + 8 * t) * RAD * Math.sqrt(1 - (1 - q) ** 2);
  return (half - Math.abs(da)) * coneRadius(z);
}

// Forward bulkhead height above the rim plane at radius r
function domeZ(r) {
  const q = clamp01((r - DIM.tunnelRo) / (DIM.bulkheadR - DIM.tunnelRo));
  return DIM.rimZ + 0.01 + DIM.domeH * Math.pow(1 - Math.pow(q, 1.6), 0.9);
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
  const span = (a, b) => Math.hypot(pos[3 * a] - pos[3 * b], pos[3 * a + 1] - pos[3 * b + 1], pos[3 * a + 2] - pos[3 * b + 2]);
  for (let j = 0; j < nv; j++) for (let i = 0; i < nu; i++) {
    const a = j * (nu + 1) + i, b = a + 1, c = a + nu + 1, d = c + 1;
    // split along the shorter diagonal, so steep folds do not saw-tooth
    if (span(a, d) <= span(b, c)) idx.push(a, b, d, a, d, c); else idx.push(a, b, c, b, d, c);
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

// lathe() runs forward to aft: put v = 0 at the aft end, as the painter does,
// so relief lights the right way up
function flipV(g) {
  const uv = g.attributes.uv;
  for (let i = 0; i < uv.count; i++) uv.setY(i, 1 - uv.getY(i));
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
const ellipsePatch = (az, z, a, b, rot, lift, seg = 32) =>
  gridSurface(seg, 3, (s, t) => onSkin(az, z, a * t * Math.cos(-s * TAU), b * t * Math.sin(-s * TAU), rot, lift));
const ellipseRing = (az, z, a, b, w, rot, lift) =>
  gridSurface(32, 1, (s, t) => onSkin(az, z, (a + w * (1 - t)) * Math.cos(s * TAU), (b + w * (1 - t)) * Math.sin(s * TAU), rot, lift));

// ---------------------------------------------------------------------------
// Textures, painted once and shared by every copy of the model
// ---------------------------------------------------------------------------
// Where each side Draco is drawn, and its opening on the skin, turned to the
// exhaust. n is a [force position, force direction] row of the sim's table, whose
// clusters list the aft, middle and forward nozzle in that order.
function dracoPorts(DRACO) {
  return DRACO.filter(isSide).map(([p, dir], i) => {
    const { a, b } = SIDE_DRACO[2 - Math.floor(i / 4)];
    const az = Math.atan2(p[1], p[0]), z = p[2];
    const fr = skinFrame(az, z), ex = new THREE.Vector3(-dir[0], -dir[1], -dir[2]).normalize();
    return { az, z, a, b, ex, rot: Math.atan2(ex.dot(fr.v), ex.dot(fr.u)) };
  });
}
const isSide = ([, dir]) => dir[2] >= -0.99;
const WINDOW = { az: 29, z: -2.0, a: 0.145, b: 0.250 };

function flagPixel(u, v) {              // u, v in 0..1, v up
  const row = Math.min(12, Math.floor((1 - v) * 13));
  if (u < 0.4 && row < 7) {
    const sx = u / 0.4 * 12 - 1, sy = (1 - v) / (7 / 13) * 10 - 1;
    const ix = Math.round(sx), iy = Math.round(sy);     // 11 x 9 grid, alternate places
    const star = ix >= 0 && ix <= 10 && iy >= 0 && iy <= 8 && (ix + iy) % 2 === 0 && Math.hypot(sx - ix, sy - iy) < 0.36;
    return star ? [226, 226, 226] : [44, 50, 84];
  }
  return row % 2 === 0 ? [158, 44, 50] : [226, 226, 226];
}

// The NASA insignia, averaged from its 0..1 square: u, v as flagPixel's
const insigniaPixel = (() => {
  const { WIDTH: w, HEIGHT: h, RUNS } = INSIGNIA, ink = { b: [11, 61, 145], w: [226, 226, 226], r: [200, 56, 40] };
  const art = [...RUNS.matchAll(/([bwr.])(\d+)/g)].flatMap(([, k, n]) => Array(Number(n)).fill(ink[k]));
  return (u, v) => {
    const sum = [0, 0, 0], x = Math.floor(u * w) - 1, y = Math.floor((1 - v) * h) - 1;
    let n = 0;
    for (let j = 0; j < 3; j++) for (let i = 0; i < 3; i++) {
      const c = x + i >= 0 && x + i < w && y + j >= 0 && y + j < h && art[(y + j) * w + x + i];
      if (c) { n++; for (let k = 0; k < 3; k++) sum[k] += c[k]; }
    }
    return n ? [...sum.map((s) => s / n), n / 9] : null;
  };
})();

function paintSkin(ports) {
  const W = 4096, H = 1024, D = DIM, len = D.rimZ - D.shoulderZ;
  const zAt = (row) => D.shoulderZ + row / (H - 1) * len;
  const slope = Math.cos(15 * RAD);     // onSkin's metres along the wall
  const t = new Paint(W, H, (row) => TAU * coneRadius(zAt(row)) / W, len / (H - 1) / slope, [208, 208, 206]);
  const col = (az) => az / TAU * W, row = (z) => (z - D.shoulderZ) / len * (H - 1);
  const win = (az, z, hw, hh, fn) => t.window(col(az), row(z), hw, hh, fn);

  // Paint: uneven, faintly streaked fore and aft; panels bow by a millimetre
  for (let r = 0, p = 0; r < H; r++) for (let c = 0; c < W; c++, p++) {
    const big = noise(c / 16, r / 5) - 0.5, streak = noise(c / 2.5, r / 40) - 0.5, fine = noise(c, r) - 0.5;
    const k = 1 + 0.13 * big + 0.10 * streak + 0.03 * fine;
    for (let q = 0; q < 3; q++) t.rgba[4 * p + q] *= k;
    t.tint(p, [150, 143, 132], 0.5 * clamp01(4 * (noise(c / 5 + 70, r / 14 + 30) - 0.62)));   // handling and exhaust grime
    t.height[p] = 0.0035 * big + 0.0004 * fine;
  }
  const line = (az, z, w, h, rad, wd, a) => win(az, z, w / 2 + 0.03, h / 2 + 0.03, (x, y, p) => {
    const d = sdRoundRect(x, y, w, h, rad);
    if (d < 0) t.tint(p, [178, 178, 176], 0.03 + 0.14 * hash(az + w, z));      // no two panels quite match
    t.groove(p, d, wd, 0.0015, undefined, a);
  });
  const rivets = (az, z, w, h, n, m) => {       // along the four sides
    for (let i = 0; i <= n; i++) for (const s of [-1, 1]) dot(az, z, (i / n - 0.5) * w, s * h / 2);
    for (let i = 1; i < m; i++) for (const s of [-1, 1]) dot(az, z, s * w / 2, (i / m - 0.5) * h);
  };
  const dot = (az, z, x, y, r = 0.010, rgb, a) => {
    const z2 = z + y * slope;
    t.fastener(col(az + x / skinRadius(az, z)), row(z2), r, rgb, a);
  };
  const dark = [96, 94, 92];

  // Hatch side (-Y): hatch, its frame, the panels above and below, windows
  const Y = 270 * RAD;
  const shape = (az, z, hw, hh, sd, wd, tone = 0.08) => win(az, z, hw, hh, (x, y, p) => {
    const d = sd(x, y);
    if (d < 0) t.tint(p, [178, 178, 176], tone);
    t.groove(p, d, wd, 0.0015);
  });
  const seam = (pts, wd = 0.009) => {           // an open joint through [metres from the hatch line, z]
    for (const m of [-1, 1]) for (let i = 1; i < pts.length; i++) {
      const [[p0, z0], [p1, z1]] = [pts[i - 1], pts[i]], R = coneRadius((z0 + z1) / 2), dy = (z1 - z0) / slope;
      const x0 = p0 * R / coneRadius(z0), x1 = p1 * R / coneRadius(z1);
      win(Y + m * (x0 + x1) / 2 / R, (z0 + z1) / 2, Math.abs(x1 - x0) / 2 + 0.03, Math.abs(z1 - z0) / 2 + 0.03, (x, y, p) => {
        const ux = m * (x1 - x0), k = Math.max(-0.5, Math.min(0.5, (x * ux + y * dy) / (ux * ux + dy * dy)));
        t.groove(p, Math.hypot(x - k * ux, y - k * dy), wd, 0.0015);
      });
    }
  };
  shape(Y, -2.0, 0.55, 0.70, (x, y) => sdRoundRect(x, y, 0.88, 1.18, 0.15), 0.012);
  // the panel over the hatch: broad shoulders curving in to the hatch frame
  shape(Y, -1.05, 0.85, 0.55, (x, y) => smoothMin(sdRoundRect(x, y - 0.14, 1.30, 0.44, 0.17), sdRoundRect(x, y + 0.14, 0.92, 0.44, 0.06), 0.22), 0.010, 0.05);
  shape(Y, -3.22, 0.65, 0.65, (x, y) => (y > 0 ? sdRoundRect(x, y, 1.08, 1.10, 0.30) : sdRoundRect(x, y, 1.08, 1.10, 0.12)), 0.009, 0.05);
  seam([[0.50, -1.42], [0.50, -2.50], [0.53, -2.62], [0.57, -2.75], [0.57, -3.02]]);
  seam([[0.93, -2.16], [0.84, -2.26], [0.73, -2.345], [0.64, -2.44], [0.57, -2.55], [0.54, -2.66]]);
  rivets(Y, -2.0, 1.00, 1.31, 9, 11);
  for (const m of [-1, 1]) {
    const q = Y + m * 0.68 / 1.90;               // service plates beside the lower panel
    line(q, -3.27, 0.21, 0.36, 0.05, 0.008); rivets(q, -3.27, 0.14, 0.28, 2, 4);
    for (const z of [-2.72, -3.60]) { line(Y + m * 0.50 / 1.8, z, 0.07, 0.13, 0.02, 0.005); rivets(Y + m * 0.50 / 1.8, z, 0.035, 0.09, 1, 3); }
  }
  line(Y + 0.17, -2.1, 0.17, 0.17, 0.03, 0.007);
  for (const [x, y] of [[-0.24, 0.42], [0.24, 0.42], [0, 0], [-0.3, -0.45], [0.3, -0.45]]) dot(Y, -2.0, x, y, 0.010, dark);
  for (const s of [-1, 1]) {
    const az = Y + s * WINDOW.az * RAD;
    win(az, WINDOW.z, 0.3, 0.4, (x, y, p) => {
      const d = sdEllipse(x, y, WINDOW.a, WINDOW.b);
      t.cut(p, d);
      t.groove(p, d - 0.055, 0.007, 0.0015);
    });
    for (let i = 0; i < 20; i++) dot(az, WINDOW.z, (WINDOW.a + 0.085) * Math.cos(i * TAU / 20), (WINDOW.b + 0.085) * Math.sin(i * TAU / 20), 0.009, dark, 0.7);
  }
  // Hinge side (+Y): parachute cover panels
  const T = 90 * RAD;
  line(T, -1.35, 1.0, 1.25, 0.12, 0.008);
  line(T, -2.85, 1.45, 1.45, 0.12, 0.008);
  rivets(T, -1.35, 1.10, 1.36, 8, 10);
  for (const s of [-1, 1]) { line(T + s * 0.36, -3.28, 0.24, 0.42, 0.04, 0.008); rivets(T + s * 0.36, -3.28, 0.17, 0.35, 2, 5); }
  // Between the pods: small service panels
  for (const az of [0, Math.PI]) { line(az, -3.15, 0.36, 0.5, 0.05, 0.007); rivets(az, -3.15, 0.29, 0.43, 3, 4); }
  // Fastener rows along the frames, and the long seams
  for (const a of [44.5, 135.5, 224.5, 315.5]) {
    for (let z = -0.75; z > -2.35; z -= 0.088) dot(a * RAD, z, 0, 0);
    for (let r = Math.ceil(row(-2.35)); r < row(-0.62); r++) {
      const c = Math.round(col((a + 1.6) * RAD));
      for (let k = -2; k <= 2; k++) t.groove(r * W + c + k, k * t.mx(r), 0.006, 0.0012, undefined, 0.35);
    }
  }
  for (const z of [-0.56, -3.70]) for (let i = 0; i < 96; i++) dot(i * TAU / 96, z, 0, 0, 0.010, dark, 0.7);
  for (let r = Math.round(row(-0.615)) - 1, e = r + 2; r <= e; r++) for (let c = 0; c < W; c++) t.groove(r * W + c, 0, 1, 0.001, undefined, 0.4);

  // Draco clusters: scarfed openings, taped off as a pair and a single, with a
  // scorched streak down each exhaust
  for (const a of DRACO_AZ) {
    const az = a * RAD, own = ports.filter(q => Math.abs(angDiff(q.az, az)) < 14 * RAD);
    const zc = (own[1].z + own[2].z) / 2, ac = (own[1].az + own[2].az) / 2;
    shape(ac, zc, 0.30, 0.36, (x, y) => sdRoundRect(x, y, 0.40, 0.52, 0.01), 0.006, 0.0);
    shape(own[0].az, own[0].z, 0.2, 0.25, (x, y) => sdRoundRect(x, y, 0.27, 0.32, 0.01), 0.006, 0.0);
    for (const q of own) win(q.az, q.z, 0.55, 0.55, (x, y, p) => {
      const c = Math.cos(q.rot), n = Math.sin(q.rot), u = c * x + n * y, v = c * y - n * x, d = sdEllipse(u, v, q.a, q.b);
      t.cut(p, d);
      t.tint(p, [128, 112, 92], 0.55 * clamp01(1 - d / 0.03));
      if (u > 0) t.tint(p, [146, 134, 116], 0.30 * gauss(v, 0.045 + 0.10 * u) * clamp01(1 - (u - q.a) / 0.34) * (0.5 + noise(u * 200, v * 900)));
    });
  }
  // SuperDracos: two covers flush in the roof of each hollow, a fastener line
  // round it, and a trace of soot down the floor
  for (const a of POD_AZ) {
    const az = a * RAD;
    for (const m of [-1, 1]) win(az + m * 4.1 * RAD, ALCOVE.top - 0.155, 0.2, 0.12, (x, y, p) => {
      const d = sdEllipse(x, y, 0.112, 0.052);
      t.tint(p, [126, 123, 118], 0.42 * clamp01(0.5 - d / 0.006));
      t.groove(p, d, 0.008, 0.002, [52, 50, 48], 0.9);
      t.groove(p, d + 0.020, 0.005, 0.001, [84, 82, 78], 0.5);
    });
    win(az, -3.0, 0.75, 0.75, (x, y, p) => {
      const z = -3.0 + y * slope, e = alcoveInside(x / coneRadius(-3.0), az, z);
      if (z < ALCOVE.top - 0.2 && e > 0) t.tint(p, [150, 143, 133], 0.30 * smooth(0, 0.2, e) * clamp01((z - ALCOVE.bottom) / 1.2) * (0.5 + noise(x * 170, y * 14)));
    });
    for (let z = ALCOVE.top - 0.3; z > -3.7; z -= 0.12) for (const m of [-1, 1]) {
      let da = 0; while (alcoveInside(m * da, az, z) > -0.035) da += 0.003;
      dot(az + m * da, z, 0, 0);
    }
  }
  // Navigation light windows, either side of the lights at +X and -X
  for (const az of [0, Math.PI]) for (const s of [-1, 1]) {
    win(az + s * 9 * RAD, -0.84, 0.12, 0.14, (x, y, p) => { const d = sdEllipse(x, y, 0.045, 0.062); t.tint(p, [18, 18, 20], clamp01(0.5 - d / 0.004)); t.groove(p, d - 0.012, 0.006); });
  }
  win(T, -0.555, 0.17, 0.07, (x, y, p) => {        // slot the nose hinge works through
    const d = sdRoundRect(x, y, 0.27, 0.075, 0.025);
    t.tint(p, [26, 27, 30], clamp01(0.5 - d / 0.004));
    t.groove(p, d - 0.012, 0.007);
  });
  // Markings, w x h metres on the skin, top to the nose: pixel(u, v) with u to
  // the right and v up, both 0..1. The pods stand out from the cone the texture
  // is laid on, so a texel is larger there.
  const marking = (az, z, w, h, pixel) => {
    const kx = skinRadius(az, z) / coneRadius(z);
    const ky = skinPoint(az, z + 0.05).distanceTo(skinPoint(az, z - 0.05)) / 0.1 * slope;
    win(az, z, w / 2 / kx, h / 2 / ky, (x, y, p) => {
      const u = x * kx / w + 0.5, v = y * ky / h + 0.5;
      if (u < 0 || u >= 1 || v < 0 || v >= 1) return;
      const rgb = pixel(u, v);
      if (rgb) t.tint(p, rgb, 0.92 * (rgb[3] ?? 1));
    });
  };
  for (const az of FLAG_AZ) marking(az * RAD, MARKING_Z, FLAG.w, FLAG.h, flagPixel);
  for (const az of INSIGNIA_AZ) marking(az * RAD, MARKING_Z, INSIGNIA_H * INSIGNIA.WIDTH / INSIGNIA.HEIGHT, INSIGNIA_H, insigniaPixel);
  const wrap = { wrapS: THREE.RepeatWrapping };
  return { map: t.colorMap(wrap), normalMap: t.normalMap(wrap) };
}

// Forward bulkhead, seen along the axis: 2.2 m square
function paintBulkhead(fwd) {
  const W = 1024, S = 2.2, m = S / W, t = new Paint(W, W, () => m, m, [206, 206, 204]);
  const at2 = (x, y, h, fn) => t.window((x / S + 0.5) * W - 0.5, (y / S + 0.5) * W - 0.5, h, h, fn);
  for (let r = 0, p = 0; r < W; r++) for (let c = 0; c < W; c++, p++) {
    const n = noise(c / 4, r / 4) - 0.5;
    for (let q = 0; q < 3; q++) t.rgba[4 * p + q] *= 1 + 0.06 * n;
    t.height[p] = 0.002 * n;
  }
  for (const [p] of fwd) at2(p[0], p[1], 0.17, (x, y, i) => {
    const d = Math.hypot(x, y) - NOZZLE_HOLE;
    t.cut(i, d);
    t.tint(i, [116, 104, 92], 0.7 * clamp01(1 - d / 0.022));
  });
  for (const x of [-0.815, 0.815]) at2(x, 0, 0.14, (u, v, i) => {        // relative-navigation sensors
    const d = sdRoundRect(u, v, 0.10, 0.17, 0.045);
    t.tint(i, [22, 20, 18], clamp01(0.5 - d / 0.004));
    t.groove(i, d - 0.012, 0.008);
  });
  at2(0, 0.90, 0.2, (u, v, i) => {              // the well the nose hinge folds into
    const d = sdRoundRect(u, v, 0.31, 0.27, 0.03);
    t.cut(i, d);
    t.groove(i, d - 0.010, 0.006);
  });
  const at3 = (r, a, h, fn) => at2(r * Math.cos(a * RAD), r * Math.sin(a * RAD), h, fn);
  for (const [r, a, q] of [[0.80, 117, 0.042], [0.90, 124, 0.026], [0.80, 126, 0.024], [0.88, 114, 0.018]]) {
    at3(r, a, q + 0.03, (u, v, i) => { const d = Math.hypot(u, v) - q; t.tint(i, [16, 16, 18], clamp01(0.5 - d / 0.004)); t.groove(i, d - 0.010, 0.006); });
  }
  at3(0.93, 140, 0.26, (u, v, i) => {           // sensor slot, following the rim
    const x = 0.93 * Math.cos(140 * RAD) + u, y = 0.93 * Math.sin(140 * RAD) + v;
    const a = Math.max(-0.17, Math.min(0.17, angDiff(Math.atan2(y, x), 140 * RAD))) + 140 * RAD;
    const d = Math.hypot(x - 0.93 * Math.cos(a), y - 0.93 * Math.sin(a)) - 0.048;
    t.tint(i, [14, 14, 16], clamp01(0.5 - d / 0.005));
    t.groove(i, d - 0.012, 0.007);
  });
  for (let i = 0; i < 40; i++) t.fastener((1.015 * Math.cos(i * TAU / 40) / S + 0.5) * W, (1.015 * Math.sin(i * TAU / 40) / S + 0.5) * W, 0.007);
  return { map: t.colorMap(), normalMap: t.normalMap() };
}

function paintNose() {
  const W = 2048, H = 512, t = new Paint(W, H, () => TAU * 1.05 / W, 1.45 / H, [208, 208, 206]);
  for (let r = 0, p = 0; r < H; r++) for (let c = 0; c < W; c++, p++) {
    const n = noise(c / 8, r / 6) - 0.5, s = noise(c / 3, r / 40) - 0.5;
    for (let q = 0; q < 3; q++) t.rgba[4 * p + q] *= 1 + 0.10 * n + 0.05 * s;
    t.height[p] = 0.003 * n;
  }
  // v runs rim (0) to tip (1)
  for (const [n, r, f] of [[48, 12, 0], [20, 120, 0.3], [20, 215, 0.8], [12, 330, 0.1]]) for (let k = 0; k < n; k++) t.fastener((k + f) * W / n, r, 0.011);
  t.window(W * 0.75, H * 0.10, 0.18, 0.10, (x, y, p) => {    // vent in its frame, opposite the hinge
    const d = sdRoundRect(x, y, 0.17, 0.034, 0.016), f = sdRoundRect(x, y, 0.27, 0.115, 0.02);
    t.tint(p, [12, 12, 13], clamp01(0.5 - d / 0.005));
    t.groove(p, f, 0.007);
  });
  for (const x of [-1, 1]) for (const y of [-1, 1]) t.fastener(W * 0.75 + x * 0.113 / t.mx(0), H * 0.10 + y * 0.041 / t.my, 0.006, [60, 58, 56], 0.8);
  return { map: t.colorMap({ wrapS: THREE.RepeatWrapping }), normalMap: t.normalMap({ wrapS: THREE.RepeatWrapping }) };
}

// One solar panel: 4 x 5 dark cells under glass, thin gold interconnects
function paintSolar() {
  const W = 256, H = 320, d = new Uint8Array(W * H * 4);
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    const cx = x % 64, cy = y % 64, k = hash(x >> 6, y >> 6), i = 4 * (y * W + x);
    let c = [22 + 12 * k, 20 + 10 * k, 38 + 20 * k];
    if (cx < 1 || cy < 1) c = [140, 124, 96];
    else if (cy % 8 === 4) c = c.map(v => v + 7);
    if (x < 3 || x > 252 || y < 3 || y > 316) c = [92, 88, 82];
    d.set([...c, 255], i);
  }
  return { map: dataTexture(d, W, H, { srgb: true }) };
}

function paintRadiator() {
  const W = 512, H = 1024, t = new Paint(W, H, () => 1.17 / W, 3.6 / H, [204, 206, 207]);
  for (let r = 0, p = 0; r < H; r++) for (let c = 0; c < W; c++, p++) {
    const n = noise(c / 6, r / 9) - 0.5, s = noise(c / 2, r / 60) - 0.5;
    for (let q = 0; q < 3; q++) t.rgba[4 * p + q] *= 1 + 0.07 * n + 0.04 * s;
    t.height[p] = 0.003 * n;
    t.groove(p, Math.min(c, W - 1 - c, Math.abs(r - H / 2)) * 1.17 / W, 0.010);
  }
  for (const c of [18, W - 18]) for (let r = 20; r < H; r += 41) t.fastener(c, r, 0.007, [165, 165, 165], 0.5);
  return { map: t.colorMap({ wrapS: THREE.RepeatWrapping }), normalMap: t.normalMap({ wrapS: THREE.RepeatWrapping }) };
}

// Base band: brushed metal in 16 sections, one long seam, a row of bolts
function paintBand() {
  const W = 4096, H = 96, t = new Paint(W, H, () => TAU * 2.0 / W, 0.39 / H, [186, 186, 185]);
  for (let r = 0, p = 0; r < H; r++) for (let c = 0; c < W; c++, p++) {
    const k = 1 + 0.10 * (noise(c / 60, r * 2.5) - 0.5) + 0.22 * (noise(c / 14, r / 12) - 0.5) + 0.06 * (hash(Math.floor(c / 256), 7) - 0.5);
    for (let q = 0; q < 3; q++) t.rgba[4 * p + q] *= k;
    const joint = Math.min(c % 256, 256 - c % 256) * t.mx(r);
    t.groove(p, joint, 0.007, 0.001, [104, 102, 100], 0.6);
    t.groove(p, (r - 0.42 * H) * t.my, 0.006, 0.001, [120, 118, 116], 0.5);
  }
  for (let i = 0; i < 128; i++) t.fastener((i + 0.5) * W / 128, H - 9, 0.009, [70, 68, 66], 0.7);
  return { map: t.colorMap({ wrapS: THREE.RepeatWrapping }), normalMap: t.normalMap({ wrapS: THREE.RepeatWrapping }) };
}

// Crinkled blanket relief
function paintBlanket() {
  const W = 512, H = 128, t = new Paint(W, H, () => 3.8 / W, 0.6 / H, [30, 29, 31]);
  for (let r = 0, p = 0; r < H; r++) for (let c = 0; c < W; c++, p++) {
    const a = Math.abs(noise(c / 2, r) - 0.5), b = Math.abs(noise(c + 90, r * 2 + 40) - 0.5);
    t.height[p] = 0.07 * a + 0.03 * b;
    if (noise(c * 2 + 30, r * 2) > 0.74) t.tint(p, [120, 78, 34], 0.6);
  }
  return { map: t.colorMap({ wrapS: THREE.RepeatWrapping }), normalMap: t.normalMap({ wrapS: THREE.RepeatWrapping }) };
}

const NOZZLE_HOLE = 0.098;
let shared = null;
function makeMaterials(g) {
  if (shared) return shared;
  const std = (color, roughness, metalness = 0, extra = {}) =>
    new THREE.MeshStandardMaterial({ color, roughness, metalness, ...extra });
  const white = 0xffffff, both = { side: THREE.DoubleSide };
  shared = {
    skin: std(white, 0.40, 0, { ...paintSkin(dracoPorts(g.DRACO)), alphaTest: 0.5 }),
    bulkhead: std(white, 0.38, 0, { ...paintBulkhead(g.DRACO.filter(([, d]) => d[2] < -0.99)), alphaTest: 0.5 }),
    noseSkin: std(white, 0.42, 0, paintNose()),
    solar: std(white, 0.16, 0.2, paintSolar()),
    radiator: std(white, 0.45, 0, paintRadiator()),
    band: std(white, 0.40, 0.35, paintBand()),
    blanket: std(white, 0.38, 0.25, { ...paintBlanket(), ...both }),
    white: std(0xd9dadb, 0.45),
    plate: std(0xc9cac8, 0.5),
    noseInner: std(0x8f9a8b, 0.65),
    cavity: std(0x060607, 0.95),
    steel: std(0xa9a8a6, 0.38, 0.75),
    nozzle: std(0x6f6a66, 0.42, 0.75, both),
    bell: std(0x3d3936, 0.45, 0.7, both),
    seal: std(0x8e3a26, 0.6),
    metal: std(0x8f9193, 0.42, 0.7),
    petal: std(0xb3a898, 0.36, 0.7),
    darkMetal: std(0x3a3b3e, 0.5, 0.5),
    black: std(0x121214, 0.55, 0.1),
    gold: std(0xa98230, 0.35, 0.8),
    copper: std(0xa5623a, 0.4, 0.75),
    glass: std(0x0b141d, 0.05, 0.1),
    ablator: std(0x4b3a30, 0.95),
    trunkInner: std(0x85888d, 0.7, 0.2, both),
    navRed: std(0x300000, 0.4, 0, { emissive: 0xff1408, emissiveIntensity: 1.2 }),
    navGreen: std(0x003010, 0.4, 0, { emissive: 0x10ff50, emissiveIntensity: 1.2 }),
  };
  return shared;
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
  const D = DIM, len = D.rimZ - D.shoulderZ;
  // Mesh lines, packed where the hollows fold: [from, to, steps] runs
  const runs = (list) => list.flatMap(([a, c, n]) => Array.from({ length: n }, (_, i) => a + (c - a) * i / n)).concat(list.at(-1)[1]);
  const zs = runs([[D.shoulderZ, -3.05, 22], [-3.05, -2.36, 54], [-2.36, D.rimZ, 34]]);
  const as = runs([[-7, 7, 6], [7, 55, 76], [55, 125, 22], [125, 173, 76], [173, 187, 6], [187, 235, 76], [235, 305, 22], [305, 353, 76]]).map(a => a * RAD);
  const nu = as.length - 1, nv = zs.length - 1, pick = (s, t) => [as[Math.round(s * nu)], zs[Math.round(t * nv)]];
  const skin = gridSurface(nu, nv, (s, t) => skinPoint(...pick(s, t)), (s, t) => skinFrame(...pick(s, t)).n);
  const su = skin.attributes.uv;
  for (let i = 0; i < su.count; i++) {
    const [a, z] = pick(su.getX(i), su.getY(i));
    su.setXY(i, a / TAU, (z - D.shoulderZ) / len);
  }
  b.add('skin', skin);
  // Metal base band, and the heat shield seen down the open trunk
  const band = [[D.shoulderR, D.shoulderZ], [2.022, -3.86], [2.03, -3.93], [2.015, -4.01], [1.965, -4.08], [D.baseR, D.baseZ]];
  b.add('band', flipV(lathe(band, 192)));
  const dome = [];
  for (let i = 0; i <= 12; i++) { const f = 1 - i / 12; dome.push([D.baseR * f, D.baseZ - D.shieldDepth * (1 - f * f)]); }
  b.add('ablator', lathe(dome, 96));

  // Forward bulkhead: a dome, open over the four forward Dracos
  const fwd = g.DRACO.filter(([, dir]) => dir[2] < -0.99);
  const top = gridSurface(128, 20, (s, t) => {
    const r = D.bulkheadR + t ** 1.6 * (0 - D.bulkheadR + D.tunnelRo - 0.01);
    return polar(r, s * TAU, domeZ(r));
  });
  const uv = top.attributes.uv, pos = top.attributes.position;
  for (let i = 0; i < uv.count; i++) uv.setXY(i, pos.getX(i) / 2.2 + 0.5, pos.getY(i) / 2.2 + 0.5);
  b.add('bulkhead', top);
  b.add('seal', new THREE.TorusGeometry(D.rimR - 0.016, 0.022, 10, 128).translate(0, 0, D.rimZ + 0.006));
  for (const [p] of fwd) {
    const zn = p[2], hole = (s, z) => {
      const x = p[0] + NOZZLE_HOLE * Math.cos(-s * TAU), y = p[1] + NOZZLE_HOLE * Math.sin(-s * TAU);
      return new THREE.Vector3(x, y, z ?? domeZ(Math.hypot(x, y)));
    };
    b.add('nozzle', gridSurface(32, 1, (s, t) => (t < 0.5 ? hole(s, zn - 0.02) : hole(s))));
    // the bell: its exit plane is the sim's nozzle position
    b.add('bell', lathe([[0.088, zn], [0.074, zn - 0.05], [0.052, zn - 0.11], [0.028, zn - 0.17]], 28).translate(p[0], p[1], 0));
    b.add('cavity', new THREE.CircleGeometry(NOZZLE_HOLE, 28).translate(p[0], p[1], zn - 0.17));
  }

  // Side Dracos: a scarfed cup behind each opening, narrowing to the throat
  for (const q of dracoPorts(g.DRACO)) {
    const c = skinPoint(q.az, q.z), throat = c.clone().addScaledVector(q.ex, -0.17);
    throat.addScaledVector(skinFrame(q.az, q.z).n, -0.04);
    const edge = (s) => onSkin(q.az, q.z, 1.03 * q.a * Math.cos(-s * TAU), 1.03 * q.b * Math.sin(-s * TAU), q.rot, -0.001);
    const cup = (s, t) => { const e = edge(s); return throat.clone().addScaledVector(e.clone().sub(c), 0.38).lerp(e, t); };
    b.add('nozzle', gridSurface(28, 3, cup));
    b.add('steel', gridSurface(28, 1, (s, t) => cup(s, 0.40 + 0.07 * t).lerp(throat, 0.02)));    // the nozzle's lip
    b.add('cavity', gridSurface(28, 1, (s, t) => throat.clone().lerp(cup(s, 0.02), t)));
  }

  // Hatch-side windows, set back in their frames
  for (const s of [-1, 1]) {
    const az = (270 + s * WINDOW.az) * RAD, { z, a, b: h } = WINDOW;
    b.add('glass', ellipsePatch(az, z, a, h, 0, -0.030));
    b.add('steel', gridSurface(40, 1, (u, t) => onSkin(az, z, a * Math.cos(-u * TAU), h * Math.sin(-u * TAU), 0, -0.032 + 0.034 * t)));
    b.add('steel', ellipseRing(az, z, a - 0.002, h - 0.002, 0.022, 0, 0.003));
  }

  // Navigation lights: +X is crew left, so red there and green at -X
  b.add('navRed', ellipsePatch(0, -0.84, 0.016, 0.016, 0, 0.006, 16));
  b.add('navGreen', ellipsePatch(Math.PI, -0.84, 0.016, 0.016, 0, 0.006, 16));
  // Umbilical fairing between capsule and trunk
  // a rounded slab from the skin, over the base band, to the trunk
  const hug = (z) => (z > -3.8 ? skinRadius(292 * RAD, z) - 0.02 : 1.84);
  const face = (z) => 1.95 + 0.18 * smooth(-3.36, -3.80, z) - 0.10 * smooth(-4.12, -4.42, z);
  const slab = gridSurface(48, 48, (s, t) => {
    const pack = (q) => Math.sign(q) * (1 - (1 - Math.abs(q)) ** 2.4), u = pack(2 * s - 1), v = pack(2 * t - 1), z = -3.88 + 0.50 * v;
    const rise = Math.pow(Math.max(0, 1 - Math.abs(u) ** 16), 0.4) * Math.pow(Math.max(0, 1 - Math.abs(v) ** 16), 0.4);
    const w = 0.35 * (1 - 0.14 * Math.abs(v) ** 14), r = hug(z) + Math.max(0, face(z) - hug(z)) * rise;
    return polar(r, 292 * RAD + u * w / 4, z);
  });
  b.add('white', slab);
}

function buildTrunk(b) {
  const D = DIM, R = D.trunkR, z0 = D.trunkZ0, z1 = D.trunkZ1, len = z0 - z1;
  b.add('black', lathe([[R, z0], [R, z1]], 96));
  b.add('trunkInner', lathe([[R - 0.03, z0], [R - 0.03, z1]], 96));
  b.add('seal', lathe([[R - 0.02, z0 + 0.045], [R + 0.012, z0 + 0.035], [R + 0.012, z0 + 0.005], [R - 0.02, z0]], 128));
  b.add('steel', lathe([[R + 0.014, z1 + 0.05], [R + 0.014, z1], [R + 0.014, z1], [R - 0.09, z1], [R - 0.09, z1], [R - 0.09, z1 + 0.09]], 128));
  // Solar cells on the zenith half (+Y), white radiator on the other
  const cols = [0, 9, 24, 41, 60, 80, 100, 120, 139, 156, 171, 180], nZ = 4, zTop = z0 - 0.02, zEnd = z1 + 0.06;
  const h = (zTop - zEnd) / nZ;
  for (let i = 1; i < cols.length; i++) {
    const a0 = (cols[i - 1] + 0.25) * RAD, a1 = (cols[i] - 0.25) * RAD, share = (a1 - a0) / (20 * RAD);
    for (let k = 0; k < nZ; k++) {
      const gap = k === 1 ? 0.03 : 0.010;     // a wider joint half way
      const panel = flipV(lathe([[R + 0.012, zTop - k * h], [R + 0.012, zTop - (k + 1) * h + gap]], 6, a0, a1)), uv = panel.attributes.uv;
      for (let j = 0; j < uv.count; j++) uv.setX(j, uv.getX(j) * share);    // cells stay one size
      b.add('solar', panel);
    }
  }
  b.add('plate', lathe([[R + 0.009, zTop - 2 * h + 0.022], [R + 0.009, zTop - 2 * h + 0.008]], 64, 0, Math.PI));
  for (const a of [45, 135]) {              // connector bays at the forward edge
    b.add('black', lathe([[R + 0.022, zTop], [R + 0.022, zTop - 0.24], [R + 0.022, zTop - 0.24], [R, zTop - 0.24]], 8, (a - 5.5) * RAD, (a + 5.5) * RAD));
    b.add('steel', box(0.10, 0.03, 0.15, polarFrame(R + 0.022, a * RAD, zTop - 0.11), 0.008));
    b.add('black', box(0.05, 0.03, 0.09, polarFrame(R + 0.030, a * RAD, zTop - 0.11)));
  }
  for (let i = 0; i < 5; i++) b.add('radiator', flipV(lathe([[R + 0.012, zTop], [R + 0.012, zEnd]], 12, Math.PI * (1 + i / 5), Math.PI * (1 + (i + 1) / 5))));
  for (const a of [0, Math.PI]) b.add('steel', box(0.03, 0.03, len, polarFrame(R + 0.004, a, (z0 + z1) / 2)));
  // Inside: stringers and frames
  for (let i = 0; i < 16; i++) b.add('trunkInner', box(0.05, 0.07, len, polarFrame(R - 0.07, (i + 0.5) * TAU / 16, (z0 + z1) / 2)));
  for (const z of [z0 - 1.2, z0 - 2.4]) b.add('trunkInner', lathe([[R - 0.03, z], [R - 0.13, z], [R - 0.13, z], [R - 0.13, z - 0.05], [R - 0.13, z - 0.05], [R - 0.03, z - 0.05]], 96));

  // Four fins: swept leading edge, square trailing edge, dark edge members
  const zf = z1 + 0.16, tipC = 1.05, rootC = 2.0;
  for (let i = 0; i < 4; i++) {
    const half = 0.035, s = new THREE.Shape();      // x radial, y along +Z
    s.moveTo(R, zf).lineTo(D.finTipR, zf).lineTo(D.finTipR, zf + tipC).lineTo(R, zf + rootC).closePath();
    const fin = new THREE.ExtrudeGeometry(s, { depth: half, bevelEnabled: true, bevelSize: 0.012, bevelThickness: half / 2, bevelSegments: 2 });
    const turn = (q) => q.rotateZ(i * Math.PI / 2);
    b.add('white', turn(fin.translate(0, 0, -half / 2).rotateX(Math.PI / 2)));
    const e = [[R, zf + rootC], [D.finTipR + 0.01, zf + tipC], [D.finTipR + 0.01, zf]].map(([x, z]) => new THREE.Vector3(x, 0, z));
    b.add('black', turn(bar(e[0], e[1], 0.036)), turn(bar(e[1], e[2], 0.036)));
    // fairing along the root: hollow flanks, and a pointed nose ahead of the fin
    const zn = zf + rootC + 0.42;
    b.add(i === 3 ? 'white' : 'black', turn(gridSurface(20, 30, (u, v) => {
      const x = 2 * u - 1, z = zf + v * (zn - zf), n = Math.sqrt(clamp01((zn - z) / 0.62) * (2 - clamp01((zn - z) / 0.62)));
      return polar(R + 0.008 + 0.17 * n * (1 - Math.abs(x)) ** 1.7, x * n * 0.21 / R, z);
    })));
    if (i !== 3) for (const f of [-1, 1]) for (let c = 0; c < 4; c++) {   // cells, stepped along the leading edge
      const r0 = R + 0.13 + c * 0.118, r1 = r0 + 0.114, cell = 0.118;
      const lead = zf + rootC - (r1 - R) / (D.finTipR - R) * (rootC - tipC) - 0.06;
      const z0c = zf + 0.05, n = Math.floor((lead - z0c) / cell);
      const quad = gridSurface(1, n, (u, v) => new THREE.Vector3(r0 + u * (r1 - r0), f * (half + 0.003), z0c + v * n * cell));
      const q = quad.attributes.uv;
      for (let k = 0; k < q.count; k++) q.setXY(k, 0.02 + (c % 4 + q.getX(k)) * 0.24, q.getY(k) * n / 5 % 1.0001);
      if (f > 0) for (let j = 0, ix = quad.index.array; j < ix.length; j += 3) [ix[j], ix[j + 1]] = [ix[j + 1], ix[j]];
      quad.computeVertexNormals();
      b.add('solar', turn(quad));
    }
  }
}

// The nose cone, in a frame whose origin is the hinge line; +Z forward when closed.
const HINGE = { y: 1.00, z: DIM.rimZ + 0.02 };
const HINGE_FOOT = { y: 0.90, z: -0.36 };   // where the links pivot, down in the bulkhead's well
function buildNose(b) {
  const D = DIM, prof = [], inner = [], n = 28;
  for (let i = 0; i <= n; i++) {
    const q = i / n * Math.PI / 2;                  // tip to rim, close points at the tip
    const h = Math.cos(q);                          // a round tip, and flanks that run on into the sidewall
    const r = Math.sqrt(1 - h) * (1 - 0.038 * h - 0.074 * h * h + 0.139 * h ** 3);
    prof.push([D.rimR * r, D.noseH * h]);
    inner.push([(D.rimR - 0.05) * r, (D.noseH - 0.05) * h]);
  }
  const shift = (g) => g.translate(0, -HINGE.y, D.rimZ + 0.03 - HINGE.z);
  b.add('noseSkin', shift(flipV(lathe(prof, 120))));
  b.add('noseInner', shift(flip(lathe(inner, 96))));
  b.add('plate', shift(lathe([[D.rimR, 0], [D.rimR - 0.05, 0]], 120)));
  // Inner bulkhead: a ring round a dark opening, with its fittings
  const zi = 0.14, ri = 0.90;
  b.add('plate', shift(flip(lathe([[0.70, zi], [ri, zi]], 96))));
  b.add('cavity', shift(flip(lathe([[0, zi + 0.12], [0.70, zi + 0.12]], 64))));
  b.add('darkMetal', shift(flip(lathe([[0.70, zi + 0.12], [0.70, zi]], 64))));
  b.add('metal', shift(new THREE.TorusGeometry(0.70, 0.014, 8, 80).translate(0, 0, zi)));
  for (let i = 0; i < 24; i++) b.add('darkMetal', shift(box(0.05, 0.03, 0.02, polarFrame(0.77, i * TAU / 24, zi - 0.008))));
  for (const az of [25, 155]) b.add('gold', shift(box(0.16, 0.10, 0.11, polarFrame(0.86, az * RAD, zi - 0.05), 0.02)));
  // Hinge arms, inside the cone from the hinge line to the inner ring
  const V = (x, y, z) => new THREE.Vector3(x, y, z);
  for (const x of [-0.085, 0.085]) {
    b.add('darkMetal', bar(V(x, 0, 0), V(x, -0.09, 0.05), 0.026), bar(V(x, -0.09, 0.05), V(x, -0.19, 0.155), 0.024));
    b.add('steel', new THREE.CylinderGeometry(0.030, 0.030, 0.045, 16).rotateZ(Math.PI / 2).translate(x, 0, 0));
  }
  b.add('metal', bar(V(-0.10, 0, 0), V(0.10, 0, 0), 0.014), bar(V(-0.085, -0.12, 0.08), V(0.085, -0.12, 0.08), 0.010));
}

function buildHinge(b) {
  // The well in the bulkhead, and the bracket at the bottom of it
  const { y, z } = HINGE_FOOT;
  const wall = (s) => {
    const a = -s * TAU, k = 1 / Math.max(Math.abs(Math.cos(a)) / 0.158, Math.abs(Math.sin(a)) / 0.138);
    return [k * Math.cos(a), 0.90 + k * Math.sin(a)];
  };
  b.add('black', gridSurface(48, 1, (s, t) => { const [x, v] = wall(s); return new THREE.Vector3(x, v, t ? domeZ(Math.hypot(x, v)) : -0.68); }),
    gridSurface(48, 1, (s, t) => { const [x, v] = wall(s); return new THREE.Vector3(x * t, 0.90 + (v - 0.90) * t, -0.68); }));
  for (const x of [-0.115, 0.115]) {
    b.add('darkMetal', box(0.03, 0.12, 0.20, at(x, y, z - 0.09), 0.006));
    b.add('steel', new THREE.CylinderGeometry(0.026, 0.026, 0.05, 18).rotateZ(Math.PI / 2).translate(x, y, z));
  }
  b.add('steel', bar(new THREE.Vector3(-0.11, y, z), new THREE.Vector3(0.11, y, z), 0.012));
}

// The part of the docking system fixed to the capsule. Port frame: the
// interface plane is z = 0.
function buildPortStructure(b, portZ) {
  const D = DIM, floor = D.hatchZ - portZ, low = domeZ(D.tunnelRo) - portZ - 0.03, ro = D.tunnelRo, ri = D.tunnelRi;
  b.add('metal', lathe([[ri, 0], [ro, 0], [ro, 0], [ro, low]], 128));
  b.add('darkMetal', lathe([[ri, floor], [ri, 0]], 96));
  // Two concentric seals on the interface plane
  for (const r of [ri + 0.007, ri + 0.018]) b.add('seal', new THREE.TorusGeometry(r, 0.0035, 6, 128).translate(0, 0, 0.001));
  for (let i = 0; i < 12; i++) {                    // hard-capture hook pockets
    const a = (i * 30 + 15) * RAD;
    b.add('black', box(0.13, 0.020, 0.012, polarFrame(ro - 0.012, a, 0)));
    b.add('steel', box(0.03, 0.012, 0.012, polarFrame(ro - 0.012, a + 0.03, 0.005)));
  }
  for (let i = 0; i < 48; i++) {                    // guide teeth round the edge
    const a = (i + 0.5) * TAU / 48, tooth = new THREE.CylinderGeometry(0.003, 0.017, 0.028, 4).rotateY(Math.PI / 4);
    b.add('darkMetal', tooth.applyMatrix4(polarFrame(ro + 0.010, a, -0.018)));
  }
  // Inside: crinkled black blankets with boxes and straps over them
  b.add('blanket', gridSurface(96, 8, (s, t) => {
    const n = noise(s * 256, t * 60) + 0.5 * noise(s * 512, 90 + t * 100);
    return polar(ri - 0.013 - 0.05 * n * Math.sin(Math.PI * t), s * TAU, floor + t * (-0.16 - floor));
  }));
  for (let i = 0; i < 9; i++) {
    const a = (i * 40 + 12 + 14 * hash(i, 3)) * RAD, w = 0.10 + 0.09 * hash(i, 1), h = 0.10 + 0.08 * hash(i, 2);
    b.add(i % 3 ? 'black' : 'darkMetal', box(w, 0.05, h, polarFrame(0.585, a, floor + 0.16 + 0.1 * hash(i, 4)), 0.008));
    b.add('steel', box(w * 0.8, 0.008, 0.012, polarFrame(0.556, a, floor + 0.16 + 0.1 * hash(i, 4))));
  }
  for (const a of [52, 171, 292]) b.add('copper', box(0.05, 0.006, 0.22, polarFrame(0.598, a * RAD, floor + 0.28)));

  // Forward hatch at the bottom of the tunnel: a pale plate in a dark, holed ring
  b.add('plate', lathe([[0, floor + 0.05], [0.42, floor + 0.05], [0.45, floor + 0.03], [0.45, floor]], 72));
  b.add('metal', lathe([[0.45, floor + 0.01], [0.55, floor + 0.01], [0.55, floor + 0.01], [ri, floor]], 72));
  const disc = (mat, r, x, y, h = 0.008) => b.add(mat, new THREE.CylinderGeometry(r, r, h, 32).rotateX(Math.PI / 2).translate(x, y, floor + 0.05 + h / 2));
  disc('steel', 0.112, 0, 0, 0.006); disc('cavity', 0.10, 0, 0);
  disc('black', 0.035, 0.02, 0.27);
  for (let i = 0; i < 24; i++) b.add('black', new THREE.CylinderGeometry(0.022, 0.022, 0.006, 14).rotateX(Math.PI / 2).applyMatrix4(polarFrame(0.50, i * TAU / 24, floor + 0.012)));
  for (const [x, y, rz] of [[-0.24, -0.16, 0.9], [0.27, 0.13, 0.9]]) {
    b.add('black', box(0.30, 0.028, 0.02, new THREE.Matrix4().makeRotationZ(rz + Math.PI / 2 - 0.2).setPosition(x, y, floor + 0.062), 0.004));
  }
  b.add('white', box(0.10, 0.045, 0.006, at(-0.05, -0.27, floor + 0.053)), box(0.06, 0.035, 0.006, at(0.15, -0.20, floor + 0.053)));
}

// The soft-capture ring, in the ring's own frame (origin at the face centre, on
// the mating plane). Outline from the docking standard (IDSS IDD Rev F), through
// the sim's geometry; surface details from NASA photograph iss063e021563.
function buildSoftCaptureRing(b, g) {
  const rim = g.chaser_interface[0], R = Math.hypot(rim[0][0], rim[0][1]), rt = rim[2], c = 0.005;
  // Ring: corners broken, open in the middle for the station's petals
  const ri = R - rt, ro = R + rt, back = -0.055;
  b.add('metal', lathe([[ri, -c], [ri + c, 0], [ri + c, 0], [ro - c, 0], [ro - c, 0], [ro, -c], [ro, -c], [ro, back]], 120));
  b.add('darkMetal', lathe([[ro, back], [ri, back], [ri, back], [ri, -c]], 120));
  b.add('seal', new THREE.TorusGeometry(R + 0.004, 0.0025, 6, 120).translate(0, 0, 0));
  for (let i = 0; i < 36; i++) b.add('black', new THREE.CylinderGeometry(0.004, 0.004, 0.004, 8).rotateX(Math.PI / 2).applyMatrix4(polarFrame(R - 0.006, (i + 0.5) * TAU / 36, -0.001)));

  // Petals: plates on a 45 deg cone standing on the ring. Their side edges run
  // straight from the full width at the base to a narrow, blunt tip.
  const H = g.PETAL_HEIGHT, B = g.PETAL_BASE_R, th = 0.012, k = Math.SQRT1_2;
  const [bx, by] = [B * Math.cos(g.PETAL_HALF_SPAN), B * Math.sin(g.PETAL_HALF_SPAN) - 0.002];
  const ty = g.PETAL_TIP_HALF_WIDTH, tx = Math.sqrt((B - H) ** 2 - ty * ty);
  const half = (v) => Math.atan2(by + (ty - by) * v, bx + (tx - bx) * v);
  for (const deg of g.CHASER_PETALS_DEG) {
    // u: -1 to 1 across, v: 0 at the base to 1 at the tip, lift: off the outward face
    const shell = (u, v, lift = 0) => polar(B - H * v + k * lift, deg * RAD + u * half(v), H * v + k * lift);
    const nu = 24, nv = 10;
    b.add('petal', gridSurface(nu, nv, (s, t) => shell(2 * s - 1, t)),                   // the outward face
      gridSurface(nu, nv, (s, t) => shell(1 - 2 * s, t, -th)),                            // the back
      gridSurface(nu, 1, (s, t) => shell(2 * s - 1, 1, -th * t)));                        // tip edge
    for (const m of [-1, 1]) b.add('petal', gridSurface(1, nv, (s, t) => shell(m, t, m > 0 ? -th * s : -th * (1 - s))));
    // Things fixed to the face stand in its frame: x along the arc, y to the tip
    const fix = (mat, u, v, geo) => {
      const p = shell(u, v), y = shell(u, v + 0.02).sub(shell(u, v - 0.02)).normalize();
      const x = shell(u + 0.02, v).sub(shell(u - 0.02, v)).normalize(), n = x.clone().cross(y).normalize();
      b.add(mat, geo.applyMatrix4(new THREE.Matrix4().makeBasis(y.clone().cross(n), y, n).setPosition(p)));
    };
    // The capture latch's slot; the latch itself moves (buildCrewDragon)
    const at0 = g.LATCH_HEIGHT / H;
    fix('black', 0, at0 + 0.14, box(0.062, 0.140, 0.006, at(0, 0, 0.001), 0.002));
    for (const m of [-1, 1]) fix('black', 0, at0 + 0.14 + m * 0.20, box(0.080, 0.030, 0.006, at(0, 0, 0.001), 0.002));
    const bolt = (u, v, r = 0.0050) => fix('steel', u, v, new THREE.CylinderGeometry(r, r, 0.005, 8).rotateX(Math.PI / 2).translate(0, 0, 0.001));
    for (let i = -5; i <= 5; i++) if (i) bolt(i / 5.8, 0.09);
    for (const m of [-1, 1]) for (const [u, v] of [[0.26, 0.34], [0.36, 0.34], [0.26, 0.46], [0.34, 0.60], [0.36, 0.74]]) bolt(m * u, v, 0.0040);
    // Stiffening ribs behind
    for (const m of [-0.42, 0.42]) b.add('darkMetal', gridSurface(1, 8, (s, t) => shell(m, 0.10 + 0.78 * t, -th - 0.022 * s * Math.sin(Math.PI * t))),
      gridSurface(1, 8, (s, t) => shell(m, 0.10 + 0.78 * t, -th - 0.022 * (1 - s) * Math.sin(Math.PI * t))));
    // In the gap facing this petal, the striker the station's latch would catch
    const gap = (deg + 180) * RAD;
    b.add('darkMetal', box(0.110, 0.016, 0.030, polarFrame(ri - 0.006, gap, -0.040), 0.003));
    b.add('steel', box(0.050, 0.022, 0.012, polarFrame(ri - 0.014, gap, -0.040), 0.003));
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
 *   nozzles  [position, exhaust direction] of each Draco as drawn, in the sim's order
 *   setRing(matrix)      stretch the ring's six actuators to follow it
 *   setLatches(flags)    close (true) or open each capture latch
 *   setNose(fraction)    0 closed, 1 open (as built)
 */
export function buildCrewDragon(g) {
  const mats = makeMaterials(g);
  const T = g.DRAGON_PORT_T, P = g.DRAGON_PORT_POS;
  const port = new THREE.Matrix4().set(...T[0], P[0], ...T[1], P[1], ...T[2], P[2], 0, 0, 0, 1);
  const part = (name, fn) => { const b = new Builder(mats); fn(b); return b.group(name); };

  const body = new THREE.Group();
  body.name = 'crew_dragon';
  body.add(part('capsule', b => { buildCapsule(b, g); buildHinge(b); }), part('trunk', buildTrunk));

  const nose = part('nose', buildNose);
  body.add(nose);
  const rod = new THREE.CylinderGeometry(1, 1, 1, 12), up = new THREE.Vector3(0, 1, 0);
  const place = (mesh, a, b, r) => {      // the unit rod, from a to b
    const d = b.clone().sub(a), len = d.length();
    mesh.position.copy(a).addScaledVector(d, 0.5);
    mesh.quaternion.setFromUnitVectors(up, d.divideScalar(len || 1));
    mesh.scale.set(r, len, r);
  };
  const beam = new THREE.BoxGeometry(1, 1, 1);
  const links = [-0.085, 0.085].map((x, i) => {
    const m = new THREE.Mesh(beam, mats.darkMetal);
    m.name = `nose_link${i}`;
    body.add(m);
    return { x, m };
  });
  const setNose = (f) => {
    nose.rotation.x = -f * DIM.noseOpenDeg * RAD;
    nose.position.set(0, HINGE.y + 0.254 * f, HINGE.z + 0.28 * f);     // the links lift it clear as it turns
    for (const { x, m } of links) {
      place(m, new THREE.Vector3(x, HINGE_FOOT.y, HINGE_FOOT.z), new THREE.Vector3(x, nose.position.y, nose.position.z), 0.036);
    }
  };
  setNose(1);

  const portGroup = part('port', b => buildPortStructure(b, P[2]));
  portGroup.applyMatrix4(port);
  body.add(portGroup);

  // Ring, at its rest position: the port plane plus the extension
  const ring = part('ring', b => buildSoftCaptureRing(b, g));
  const rest = port.clone().multiply(at(0, 0, g.RING_EXTEND));
  ring.applyMatrix4(rest);

  // Capture latches, in the slots of the petals: y out of the face, z to the tip
  const latches = g.CHASER_LATCH_DEG.map((deg, i) => {
    const latch = part(`latch${i}`, b => {
      for (const x of [-0.017, 0.017]) b.add('steel', box(0.013, 0.020, 0.052, at(x, 0, 0.022), 0.003));   // a forked hook
      b.add('steel', box(0.047, 0.036, 0.011, at(0, 0.012, 0.045), 0.003));
      b.add('darkMetal', new THREE.CylinderGeometry(0.011, 0.011, 0.060, 14).rotateZ(Math.PI / 2));
    });
    const mount = new THREE.Group();
    mount.applyMatrix4(polarFrame(g.LATCH_RADIUS, deg * RAD, g.LATCH_HEIGHT).multiply(new THREE.Matrix4().makeRotationX(45 * RAD)).multiply(at(0, 0.009, 0)));
    mount.add(latch);
    ring.add(mount);
    return latch;
  });
  const setLatches = (flags) => {
    for (let i = 0; i < latches.length; i++) latches[i].rotation.x = flags && flags[i] ? 0 : 22 * RAD;
  };
  setLatches([]);

  // Six actuators in pairs, from the tunnel floor to the ring
  const actuators = [];
  for (let i = 0; i < 6; i++) {
    const pair = Math.floor(i / 2) * 120, s = i % 2 ? 1 : -1;
    const base = polar(0.575, (pair + s * 48) * RAD, DIM.hatchZ - P[2] + 0.03).applyMatrix4(port);
    const top = polar(0.595, (pair + s * 9) * RAD, -0.055).applyMatrix4(rest);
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

  for (const o of [body, ring]) o.traverse(m => { if (m.isMesh) m.castShadow = m.receiveShadow = true; });

  const ports = dracoPorts(g.DRACO);
  let k = 0;
  const nozzles = g.DRACO.map((n) => {
    if (!isSide(n)) return [new THREE.Vector3(...n[0]), new THREE.Vector3(...n[1]).negate()];
    const q = ports[k++];
    return [skinPoint(q.az, q.z), q.ex];
  });
  return { body, ring, nose, nozzles, setRing, setLatches, setNose };
}
