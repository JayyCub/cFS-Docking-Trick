// SPDX-License-Identifier: Apache-2.0
// Dragon / ISS 3D view. Draws what the Trick/JEOD simulation says is true
// (via the ground console's /viewer/stream) next to what the cFS flight
// software believes (the console's /events telemetry). No physics here.
//
// World frame = the ISS LVLH frame, NASA convention: +X V-bar, +Y negative
// orbit normal, +Z nadir, origin the ISS centre of mass. "Up" on screen is
// zenith (-Z). Vehicle poses arrive as structural-origin positions and
// Hamilton quaternions q_L_body, which three.js uses directly.

import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { MeshoptDecoder } from 'three/addons/libs/meshopt_decoder.module.js';
import { ALIGN } from './model_align.js';
import { buildCrewDragon } from './crew_dragon.js';
import { buildEarth, loadEarthImage } from './earth.js';
import { paintIss, paintOuter } from './iss_materials.js';
import { buildPlumes } from './plumes.js';
import { buildThrusterMarks } from './thruster_marks.js';
import { CAMERAS, routeKey } from './keys.js';
import { buildArrays } from './solar_arrays.js';
import { startScore } from './score_panel.js';

const params = new URLSearchParams(location.search);
// A static replay page (tools/make_replay.py) names its recording here. It has
// no console or sim behind it, so nothing live is requested or sent.
const REPLAY = document.querySelector('meta[name="rpod-replay"]')?.content;
// ?embed=1: the view as a box inside the console page (web/console/view3d.js).
// The page around it already shows navigation and the flight software's numbers.
const EMBED = !REPLAY && params.has('embed');
document.body.classList.toggle('embed', EMBED);
const EARTH_R = 6371000;
const ZENITH = new THREE.Vector3(0, 0, -1);
// GNC phase names from the ground's mission database (ground/mission_db.py,
// served by the console as /defs.json), so they match the flight software.
let PHASES = {};
if (!REPLAY) fetch('/defs.json').then(r => r.json()).then(d => { PHASES = d.phases; }).catch(() => {});
const MECH = ['STOWED', 'CONTACT', 'SOFT CAPTURE', 'RETRACTING', 'HARD MATED',
  'UNLATCHING', 'SEPARATING', 'SEPARATED'];

// ---------------------------------------------------------------------------
// Renderer, scene, lights
// ---------------------------------------------------------------------------
// No logarithmic depth buffer: it makes the GPU shade every hidden surface of
// the station too (48 against 34 ms a frame). updateCamera() sets the near plane
// to suit each camera instead, and nothing is drawn beyond the stars.
const renderer = new THREE.WebGLRenderer({ antialias: true });
// Nearest first, whatever the material, so hidden surfaces are skipped
renderer.setOpaqueSort((a, b) => a.groupOrder - b.groupOrder || a.renderOrder - b.renderOrder || a.z - b.z || a.id - b.id);
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(innerWidth, innerHeight);
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
// Redrawn every third frame: near the station it takes a quarter of the frame
// time, and nothing moves far in between.
renderer.shadowMap.autoUpdate = false;
const SHADOW_FRAMES = 3;
let frame = 0;
document.body.prepend(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x020306);

const camera = new THREE.PerspectiveCamera(50, innerWidth / innerHeight, 0.05, 2e5);
camera.up.copy(ZENITH);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;

const SUN = 3.0;
const sun = new THREE.DirectionalLight(0xfff6ec, SUN);
scene.add(sun, sun.target);
// Shadows: an 11 m half-width box that updateScene() keeps on Dragon, deep
// enough that the station shades it too
sun.castShadow = true;
sun.shadow.mapSize.set(4096, 4096);
Object.assign(sun.shadow.camera, { left: -11, right: 11, top: 11, bottom: -11, near: 1, far: 200 });
sun.shadow.bias = -0.0002;
sun.shadow.normalBias = 0.012;

// What bare metal, glass and paint reflect: Earth filling the sky below, with
// a bright limb, and black space above. LVLH, so nadir is +Z.
{
  const w = 128, h = 64, d = new Float32Array(w * h * 4), limb = Math.cos(70 * Math.PI / 180);
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
    const lat = (y / (h - 1) - 0.5) * Math.PI, lon = (x / w - 0.5) * 2 * Math.PI;
    const nadir = Math.cos(lat) * Math.sin(lon);     // three's equirectangular convention: +Z at u = 3/4
    const cloud = 0.75 + 0.35 * Math.sin(lon * 7 + 3 * Math.sin(lat * 5)) * Math.cos(lat * 9);
    const e = Math.min(1, Math.max(0, (nadir - limb + 0.02) / 0.04)), rim = Math.exp(-(((nadir - limb) / 0.07) ** 2));
    d.set([e * 0.30 * cloud + 0.22 * rim + 0.007, e * 0.36 * cloud + 0.30 * rim + 0.007, e * 0.45 * cloud + 0.42 * rim + 0.008, 1], 4 * (y * w + x));
  }
  const env = new THREE.DataTexture(d, w, h, THREE.RGBAFormat, THREE.FloatType);
  env.mapping = THREE.EquirectangularReflectionMapping;
  env.minFilter = env.magFilter = THREE.LinearFilter;
  env.needsUpdate = true;
  scene.environment = env;
}
scene.add(new THREE.AmbientLight(0xffffff, 0.05));

// Stars: fixed in inertial space, far away. LVLH turns at the orbit rate n
// about the orbit normal (-Y), so inertially fixed directions appear to turn
// about +Y at n: a star on the horizon ahead (+X) climbs to zenith (-Z) in a
// quarter orbit. updateScene() sets the angle from the sim's n and time.
const stars = new THREE.Group();
scene.add(stars);
{
  const n = 3000, pos = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) {
    const v = new THREE.Vector3().randomDirection().multiplyScalar(1e5);
    pos.set([v.x, v.y, v.z], i * 3);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  const points = new THREE.Points(g, new THREE.PointsMaterial({ color: 0xffffff, size: 1.2, sizeAttenuation: false,
    depthWrite: false }));
  points.renderOrder = -1;    // first, so the Earth is painted over them
  stars.add(points);
}

// Earth below (nadir = +Z), drawn in a shader (earth.js): generated land and
// sea at first and with ?earth=generated, NASA's Blue Marble once it has loaded.
const earth = buildEarth(EARTH_R);
scene.add(earth.mesh);
if (params.get('earth') !== 'generated') {
  loadEarthImage(renderer).then(earth.setImage)
    .catch(e => console.warn('no Earth image, keeping the generated one:', e));
}

// ---------------------------------------------------------------------------
// Vehicles
// ---------------------------------------------------------------------------
const dragon = new THREE.Group();   // Dragon structural frame
const iss = new THREE.Group();      // ISS structural frame
scene.add(dragon, iss);
const ring = new THREE.Group();     // soft-capture ring, moved by the sim's ring displacement
ring.matrixAutoUpdate = false;
dragon.add(ring);
const debugGroup = new THREE.Group();
debugGroup.visible = params.has('debug');
scene.add(debugGroup);

let G = null;               // vehicle geometry from the sim (/viewer/geometry.json)
let plumes = null;          // one per Draco thruster (plumes.js)
let marks = null;           // weak and dead thrusters (thruster_marks.js)
let corridor = null;
let arrays = null;          // the station's solar arrays (solar_arrays.js)
let craft = null;           // the Dragon model (crew_dragon.js)

function m4FromRT(R, t, s = 1) {
  return new THREE.Matrix4().set(
    s * R[0][0], s * R[0][1], s * R[0][2], t[0],
    s * R[1][0], s * R[1][1], s * R[1][2], t[1],
    s * R[2][0], s * R[2][1], s * R[2][2], t[2],
    0, 0, 0, 1);
}
const v3 = (a) => new THREE.Vector3(a[0], a[1], a[2]);

// A capsule (segment p0-p1, radius r) as a wireframe, for the debug view.
function capsule(p0, p1, r, color) {
  const a = v3(p0), b = v3(p1), len = a.distanceTo(b);
  const m = new THREE.Mesh(new THREE.CapsuleGeometry(r, Math.max(len, 1e-4), 4, 10),
    new THREE.MeshBasicMaterial({ color, wireframe: true, transparent: true, opacity: 0.6 }));
  m.position.copy(a).add(b).multiplyScalar(0.5);
  m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), b.clone().sub(a).normalize());
  return m;
}

function buildFromGeometry(g) {
  G = g;
  const portT = g.DRAGON_PORT_T;

  // Plumes: one at each nozzle, opposite to its force.
  plumes = buildPlumes(g.DRACO);
  dragon.add(...plumes.objects);
  marks = buildThrusterMarks(g.DRACO);
  dragon.add(...marks.objects);

  // Approach corridor: 15 deg cone out of the ISS port, 30 m long; updateCamera() grows it for a longer approach.
  {
    const len = 30, half = THREE.MathUtils.degToRad(15);
    const geo = new THREE.ConeGeometry(len * Math.tan(half), len, 48, 1, true);
    geo.translate(0, -len / 2, 0);      // apex at the port, opening along -Y
    corridor = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color: 0x6ee7a0, wireframe: true,
      transparent: true, opacity: 0.08 }));
    const T = g.ISS_PORT_T, zOut = new THREE.Vector3(T[0][2], T[1][2], T[2][2]);
    corridor.position.copy(v3(g.ISS_PORT_POS));
    corridor.quaternion.setFromUnitVectors(new THREE.Vector3(0, -1, 0), zOut);
    iss.add(corridor);
  }

  // Debug: the contact geometry the sim actually uses.
  const toStruct = (pos, T, p) => [0, 1, 2].map(i => pos[i] + T[i][0] * p[0] + T[i][1] * p[1] + T[i][2] * p[2]);
  const ringDbg = new THREE.Group();
  g.chaser_interface.forEach(([a, b, r]) => ringDbg.add(capsule(a, b, r, 0x7fd3ff)));
  ringDbg.userData.debug = true;
  ring.add(ringDbg);
  ring.userData.rest = toStruct(g.DRAGON_PORT_POS, portT, [0, 0, g.RING_EXTEND]);
  ringDbg.position.copy(v3(ring.userData.rest));
  const dragonDbg = new THREE.Group();
  g.DRAGON_HULL.forEach(([, c, r]) => {
    const m = new THREE.Mesh(new THREE.SphereGeometry(r, 16, 10),
      new THREE.MeshBasicMaterial({ color: 0xffd27f, wireframe: true, transparent: true, opacity: 0.25 }));
    m.position.copy(v3(c));
    dragonDbg.add(m);
  });
  dragon.add(dragonDbg);
  const issDbg = new THREE.Group();
  g.target_interface.forEach(([a, b, r]) =>
    issDbg.add(capsule(toStruct(g.ISS_PORT_POS, g.ISS_PORT_T, a), toStruct(g.ISS_PORT_POS, g.ISS_PORT_T, b), r, 0xffd27f)));
  g.ISS_HULL.forEach(([, c, ax, len, r]) => {
    const h = ax.map(x => x * len / 2);
    issDbg.add(capsule(c.map((x, i) => x - h[i]), c.map((x, i) => x + h[i]), r, 0x8899aa));
  });
  issDbg.add(new THREE.AxesHelper(5));
  iss.add(issDbg);
  const axes = new THREE.AxesHelper(2);
  dragon.add(axes);
  for (const grp of [ringDbg, dragonDbg, issDbg, axes]) grp.userData.debug = true;
  setDebug(debugGroup.visible);
}

function setDebug(on) {
  debugGroup.visible = on;
  scene.traverse(o => { if (o.userData.debug) o.visible = on; });
}

// Models
const loader = new GLTFLoader().setMeshoptDecoder(MeshoptDecoder);
function loadModel(cfg, parent, paint) {
  loader.load(cfg.url, (gltf) => {
    const holder = new THREE.Group();
    holder.matrixAutoUpdate = false;
    holder.matrix.copy(m4FromRT(cfg.R, cfg.t, cfg.scale));
    holder.add(gltf.scene);
    parent.add(holder);
    gltf.scene.traverse(o => { if (o.isMesh) { o.castShadow = o.receiveShadow = true; } });
    paint?.(gltf.scene);
  }, undefined, (e) => console.error('model load failed', cfg.url, e));
}

fetch('geometry.json').then(r => r.json()).then(g => {
  if (g.error) throw new Error(g.error);
  buildFromGeometry(g);
  craft = buildCrewDragon(g);
  dragon.add(craft.body);
  craft.nozzles.forEach(([pos], i) => { plumes.setPosition(i, pos); marks.setPosition(i, pos); });
  ring.add(craft.ring);       // moves with the simulated ring
  loadModel(ALIGN.iss, iss, paintIss);
  if (params.get('station') !== 'modules') loadModel({ ...ALIGN.iss, url: 'assets/iss_outer.glb' }, iss, (model) => {
    paintOuter(model);
    arrays = buildArrays(model);
    pointArrays();
  });
}).catch(e => banner('Could not load vehicle geometry: ' + e.message));

// ---------------------------------------------------------------------------
// Data
// ---------------------------------------------------------------------------
let truth = null, fsw = {}, lastTruthWall = 0, fswSeenAt = null;
let hudDirty = true, hudAt = 0;     // the HUD redraws on new data, and twice a second for the age markers

let replay = null;          // replay mode's player (replay.js)
if (REPLAY) {
  import('./replay.js').then(m => m.startReplay(REPLAY, {
    phases: (p) => { PHASES = p; },
    show: (d) => { truth = d; hudDirty = true; },
  })).then(r => { replay = r; }).catch(e => banner('Could not load the replay: ' + e.message));
} else {
  const score = startScore();     // manual docking: live aid and scorecard
  const truthSrc = new EventSource('stream');
  truthSrc.addEventListener('error', () => score.disconnected());
  truthSrc.addEventListener('truth', (e) => {
    const d = JSON.parse(e.data);
    score.update(d);
    if (d.connected === false) { truth = null; return; }
    truth = d;
    lastTruthWall = performance.now();
    hudDirty = true;
  });
  // embedded, the console shows this telemetry itself; a second stream would
  // also use up one of the few connections a browser allows to one server
  const fswSrc = EMBED ? null : new EventSource('../events');
  fswSrc?.addEventListener('gnc', (e) => {
    const d = JSON.parse(e.data);
    Object.assign(fsw, d);
    // GNC HK/STATE carry the console's receive time (the snapshot on connect may be old)
    if (d.rx_epoch) fswSeenAt = performance.now() - Math.max(Date.now() / 1000 - d.rx_epoch, 0) * 1000;
    hudDirty = true;
  });
}

// ---------------------------------------------------------------------------
// Pose updates
// ---------------------------------------------------------------------------
const tmpQ = new THREE.Quaternion();
function applyPose(obj, p, q) {
  if (!p || !q || p.includes(null) || q.includes(null)) return;
  obj.position.set(p[0], p[1], p[2]);
  obj.quaternion.copy(tmpQ.set(q[0], q[1], q[2], q[3]));
}

// Scratch objects for the per-frame pose math (no allocation in the render loop)
const ringR0 = new THREE.Vector3(), ringZ = new THREE.Vector3(), ringDisp = new THREE.Vector3();
const ringTilt = new THREE.Vector3(), ringAxis = new THREE.Vector3();
const ringT = new THREE.Matrix3(), ringRot = new THREE.Matrix4(), ringBack = new THREE.Matrix4();
const sunDir = new THREE.Vector3(), toEarth = new THREE.Vector3(0, 0, 1);

function updateRing(d) {
  // a recording has no ring deflection, only the retraction (extend)
  if (!ring.userData.rest || (!d.ring_disp && d.extend === undefined)) return;
  const r0 = ringR0.fromArray(ring.userData.rest);
  // retraction moves the rest point back along the port axis
  const T = G.DRAGON_PORT_T, zAx = ringZ.set(T[0][2], T[1][2], T[2][2]);
  const disp = ringDisp.fromArray(d.ring_disp || [0, 0, 0]).applyMatrix3(ringT.set(...T.flat()));
  disp.addScaledVector(zAx, (d.extend ?? G.RING_EXTEND) - G.RING_EXTEND);
  const tilt = ringTilt.fromArray(d.ring_tilt || [0, 0, 0]), ang = tilt.length();
  const R = ringRot.identity();
  if (ang > 1e-9) R.makeRotationAxis(ringAxis.copy(tilt).normalize(), ang);
  // T(r0 + disp) * R * T(-r0)
  ring.matrix.makeTranslation(r0.x + disp.x, r0.y + disp.y, r0.z + disp.z)
    .multiply(R).multiply(ringBack.makeTranslation(-r0.x, -r0.y, -r0.z));
  if (craft) {
    craft.setRing(ring.matrix);
    craft.setLatches(d.latched || []);
  }
}

// Towards the sim's Sun, or a made-up one for a recording without it. LVLH ->
// ISS structural -> the model's axes (model_align.js).
const sunIss = new THREE.Vector3();
function pointArrays() {
  if (truth?.sun && !truth.sun.includes(null)) sunIss.fromArray(truth.sun).normalize();
  else sunIss.set(-0.3, -0.45, -0.84);
  sunIss.applyQuaternion(tmpQ.copy(iss.quaternion).invert());
  arrays?.point([sunIss.x, -sunIss.z, sunIss.y]);
}

function updateScene() {
  if (!truth) return;
  applyPose(dragon, truth.dragon_p, truth.dragon_q);
  applyPose(iss, truth.iss_p, truth.iss_q);
  updateRing(truth);
  pointArrays();
  (truth.rcs || []).forEach((lvl, i) => plumes?.setLevel(i, lvl, truth.rcs_health?.[i]));
  // older recordings have neither: every thruster counts as healthy
  G?.DRACO.forEach((_, i) => marks.set(i, truth.rcs_health?.[i], truth.rcs_enabled?.[i]));
  if (Number.isFinite(truth.n) && Number.isFinite(truth.t)) stars.rotation.set(0, truth.n * truth.t, 0);
  const alt = truth.alt ?? 418000;
  let sunNow = null;
  // Sun, and whether the station is in Earth's shadow.
  if (truth.sun && !truth.sun.includes(null)) {
    const s = sunDir.fromArray(truth.sun).normalize();
    sun.target.position.copy(local(dragon, [0, 0, -3]));
    sun.position.copy(sun.target.position).addScaledVector(s, 100);
    const eclipsed = s.dot(toEarth) > Math.cos(Math.asin(EARTH_R / (EARTH_R + alt)));
    sun.intensity = eclipsed ? 0.0 : SUN;
    scene.environmentIntensity = eclipsed ? 0.25 : 1;   // dim, but the crew view stays usable
    sunNow = s;
    setText('sunlit', eclipsed ? 'eclipse' : 'sunlit', eclipsed ? 'warn' : 'ok');
  }
  // Earth: centre straight down (nadir) by radius + altitude.
  earth.set(alt, sunNow, truth.ground_q, truth.n, truth.t);
}

// ---------------------------------------------------------------------------
// Cameras
// ---------------------------------------------------------------------------
let camMode = params.get('cam') || 'chase';
const reticle = document.getElementById('reticle');
function setCam(mode) {
  camMode = mode;
  document.querySelectorAll('#cams button').forEach(b => b.classList.toggle('on', b.dataset.cam === mode));
  controls.enabled = mode === 'free';
  reticle.style.display = mode === 'dock' ? 'block' : 'none';
  camera.fov = mode === 'dock' ? 35 : mode === 'iss' ? 40 : 50;
  camera.updateProjectionMatrix();
  if (mode === 'free') {
    controls.target.copy(dragon.position);
    camera.position.copy(dragon.position).add(new THREE.Vector3(12, -6, -10));
    camera.up.copy(ZENITH);
  }
}
document.querySelectorAll('#cams button').forEach(b => b.addEventListener('click', () => setCam(b.dataset.cam)));

const local = (obj, p) => v3(p).applyMatrix4(obj.matrixWorld);
const localDir = (obj, d) => v3(d).transformDirection(obj.matrixWorld);
function updateCamera() {
  if (corridor) {
    const range = dragon.position.distanceTo(local(iss, G.ISS_PORT_POS));
    corridor.scale.setScalar(Math.max(corridor.scale.x, range / 30));
  }
  dragon.updateMatrixWorld(); iss.updateMatrixWorld();
  if (!G) return;
  const port = G.DRAGON_PORT_POS;
  if (camMode === 'chase') {
    camera.position.copy(local(dragon, [0, 3.2, port[2] - 17]));
    camera.up.copy(localDir(dragon, [0, 1, 0]));
    camera.lookAt(local(dragon, [0, 0, port[2] + 6]));
  } else if (camMode === 'dock') {
    camera.position.copy(local(dragon, [0, 0.9, port[2] + 0.2]));
    camera.up.copy(localDir(dragon, [0, 1, 0]));
    camera.lookAt(local(dragon, [0, 0.9, port[2] + 50]));
  } else if (camMode === 'iss') {
    const T = G.ISS_PORT_T, P = G.ISS_PORT_POS;
    const at = (k) => [0, 1, 2].map(i => P[i] + T[i][0] * k[0] + T[i][1] * k[1] + T[i][2] * k[2]);
    // below the port: Dragon's open nose cone comes in above it
    camera.position.copy(local(iss, at([0, -1.6, 0.6])));
    camera.up.copy(localDir(iss, [T[0][1], T[1][1], T[2][1]]));
    camera.lookAt(local(iss, at([0, 0, 5])));
  } else if (camMode === 'wide') {
    const port = local(iss, G.ISS_PORT_POS), mid = dragon.position.clone().lerp(port, 0.5);
    // ahead of the solar arrays, which reach 35 m forward (structural x) and lie
    // 28 to 50 m out to each side
    const back = Math.max(1, dragon.position.distanceTo(port) / 45);      // keep both in the picture
    camera.position.copy(mid).addScaledVector(new THREE.Vector3(34, 30, -13), back);
    camera.up.copy(ZENITH);
    camera.lookAt(mid);
  } else {
    controls.update();
  }
  // As far out as each view allows: depth is finest that way
  const near = camMode === 'dock' || camMode === 'iss' ? 0.05 : camMode === 'free'
    ? Math.min(1, Math.max(0.05, 0.03 * camera.position.distanceTo(controls.target))) : 0.5;
  if (Math.abs(near - camera.near) > 0.05 * camera.near) {
    camera.near = near;
    camera.updateProjectionMatrix();
  }
}

// ---------------------------------------------------------------------------
// HUD
// ---------------------------------------------------------------------------
// HUD cells by id; written only when the text or class actually changes
const hudEls = {};
function setText(id, text, cls) {
  const el = hudEls[id] ??= document.getElementById(id);
  if (!el) return;
  if (el.textContent !== text) el.textContent = text;
  const className = (el.classList.contains('pill') ? 'pill ' : '') + (cls || '');
  if (el.className !== className) el.className = className;
}
const f = (v, d = 2, u = '') => (v === null || v === undefined || Number.isNaN(v)) ? '—' : v.toFixed(d) + u;
const deg = (r) => r * THREE.MathUtils.RAD2DEG;
function banner(msg) {
  const b = document.getElementById('banner');
  b.textContent = msg || '';
  b.style.display = msg ? 'block' : 'none';
}

function updateHud() {
  // FSW column: the values held are the last telemetry received; dim them once it stops
  const fswAge = fswSeenAt === null ? null : (performance.now() - fswSeenAt) / 1000;
  const fswStale = fswAge === null || fswAge > 3;
  // during a scenario change what is held is still the previous flight's
  setText('f_link', fsw.restart ? 'restarting' : fswAge === null ? 'no tlm' : fswStale ? `stale ${fswAge.toFixed(0)} s` : 'live',
    fsw.restart ? 'warn' : fswAge === null ? 'bad' : fswStale ? 'warn' : 'ok');
  document.getElementById('fsw').classList.toggle('stale', fswStale || !!fsw.restart);

  const stale = !truth || (!REPLAY && performance.now() - lastTruthWall > 3000);
  if (stale) {
    banner(REPLAY ? 'Loading the replay…' : 'Waiting for the simulation (Trick variable server on port 7777)…');
    setText('link', 'no sim', 'bad');
    return;
  }
  banner('');
  const d = truth;
  setText('simt', f(d.t, 1, ' s'));
  setText('phase', PHASES[d.phase] ?? '?', d.phase === 6 ? 'bad' : d.phase === 3 ? 'ok' : '');
  setText('mech', MECH[d.mech] ?? '?', d.mech >= 2 && d.mech <= 4 ? 'ok' : d.mech === 1 || d.mech === 5 ? 'warn' : '');
  setText('link', d.engaged ? `lock-step ${f(d.rtt, 1)} ms` : 'free-running', d.engaged ? 'ok' : 'warn');
  setText('t_axial', f(d.axial, 3, ' m'));
  setText('t_lat', f(d.lateral, 3, ' m'));
  setText('t_close', f(d.closing, 4, ' m/s'));
  setText('t_att', f(deg(d.att_err || 0), 2, '°'));
  const rr = d.rate_cp ? Math.hypot(...d.rate_cp) : null;
  setText('t_rate', rr === null ? '—' : f(deg(rr), 3, '°/s'));
  setText('t_prop', f(d.prop, 2, ' kg'));
  setText('t_load', `${f(d.ring_load, 0)} (${f(d.peak_load, 0)}) N`);
  setText('t_latch', (d.latched || []).map(x => x ? '●' : '○').join(' '));
  const ia = d.iss_att_err ? Math.max(...d.iss_att_err.map(Math.abs)) : null;
  setText('t_issatt', ia === null ? '—' : f(deg(ia), 3, '°'));
  const h = d.cmg_h ? Math.hypot(...d.cmg_h) : null;
  setText('t_cmg', h === null ? '—' : `${f(h, 0)} N·m·s${d.iss_desat ? ' (desat)' : ''}`, d.iss_sat ? 'bad' : '');
  setText('t_alt', f((d.alt || 0) / 1000, 2, ' km'));
  setText('t_st', d.st_head >= 0 ? `head ${d.st_head}` : 'blinded', d.st_head >= 0 ? '' : 'warn');

  setText('f_range', f(fsw.range_m, 3, ' m'));
  setText('f_lat', f(fsw.lateral_m, 3, ' m'));
  setText('f_close', f(fsw.closing_ms, 4, ' m/s'));
  const ae = fsw.att_err_deg;   // console field: [pitch, yaw, roll] error, deg
  setText('f_pyr', ae ? `${f(ae[0], 2)} / ${f(ae[1], 2)} / ${f(ae[2], 2)}°` : '—');
  setText('f_sig', fsw.nav_sigma ? `${f(fsw.nav_sigma[0], 3)} m / ${f(fsw.nav_sigma[1], 4)} m/s` : '—');
  setText('f_relnav', fsw.nav_relnav === undefined ? '—' : fsw.nav_relnav ? 'VALID' : 'invalid',
    fsw.nav_relnav ? 'ok' : 'warn');
  setText('f_lvlh', fsw.nav_lvlh === undefined ? '—' : fsw.nav_lvlh ? (fsw.nav_gps ? 'known + rel-GPS' : 'known') : 'no ISS state',
    fsw.nav_lvlh ? 'ok' : 'warn');
  setText('f_attsrc', fsw.nav_status ? (fsw.nav_pose ? 'star tracker + LIDAR pose' : fsw.nav_st ? 'star tracker' : 'gyro only') : '—');
  setText('f_drift', f(fsw.drift_safe_m, 2, ' m'));
  const failing = (fsw.fdir || []).filter(a => a.result === 'FAIL').map(a => a.label);
  setText('f_fdir', fsw.fdir ? (failing.length ? failing.join(', ') : 'all pass') : '—', failing.length ? 'bad' : 'ok');
}

// ---------------------------------------------------------------------------
// Hand controllers -> sim (-> SimLink -> cFS)
// Body axes: +Z forward (out the docking port), +Y up, +X = Y x Z (crew left).
// ---------------------------------------------------------------------------
const keys = new Set();
// Embedded, the sticks do nothing until taken (keys.js), and nothing at all is
// sent to the sim before that.
let armed = false, hcUsed = !EMBED;
addEventListener('keydown', (e) => {
  if (e.repeat) return;
  const to = routeKey(e, { embed: EMBED, armed });
  if (to === 'camera') setCam(CAMERAS[+e.key - 1]);
  else if (to === 'debug') setDebug(!debugGroup.visible);
  else if (to === 'release') release();
  else if (to === 'console') window.parent.consoleShortcut?.(e);
  if (to === 'console' || to === 'ignore' || to === 'release') return;
  if (EMBED && e.key.startsWith('Arrow')) e.preventDefault();   // would scroll the console
  if (armed || !EMBED) keys.add(e.code);
});
addEventListener('keyup', (e) => keys.delete(e.code));
addEventListener('blur', () => { if (EMBED) release(); else keys.clear(); });

// A deflection must never outlive the key press. The sim holds the last
// value set, so: a stick counts as sent only once the bridge answers OK
// (a lost release is retried), a deflected stick is re-sent every
// HC_HEARTBEAT_MS (the bridge centres sticks it stops hearing about), and
// hiding or leaving the page centres them.
const HC_HEARTBEAT_MS = 1000, HC_RETRY_MS = 1000;
const HC_CENTRED = JSON.stringify({ thc: [0, 0, 0], rhc: [0, 0, 0] });
const axis = (pos, neg) => (keys.has(pos) ? 1 : 0) - (keys.has(neg) ? 1 : 0);
let hcSent = '', hcSentAt = 0, hcRetryAt = 0, hcInFlight = false;

function postHc(s, keepalive = false) {
  hcInFlight = true;
  fetch('hc', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: s, keepalive })
    .then(r => r.json())
    .then(j => {
      if (j.status !== 'OK') throw new Error(j.status);
      hcSent = s;
      hcSentAt = performance.now();
    })
    .catch(() => { hcSent = ''; hcRetryAt = performance.now() + HC_RETRY_MS; })
    .finally(() => { hcInFlight = false; });
}

if (!REPLAY) {
  function centreSticks() {
    keys.clear();
    postHc(HC_CENTRED, true);   // keepalive: still delivered as the page unloads
  }
  addEventListener('pagehide', () => { if (hcUsed) centreSticks(); });
  document.addEventListener('visibilitychange', () => { if (document.hidden && hcUsed) centreSticks(); });

  setInterval(() => {
    const thc = [axis('KeyA', 'KeyD'), axis('KeyR', 'KeyF'), axis('KeyW', 'KeyS')];
    const rhc = [axis('ArrowDown', 'ArrowUp'), axis('ArrowLeft', 'ArrowRight'), axis('KeyE', 'KeyQ')];
    const s = JSON.stringify({ thc, rhc });
    setText('hc_t', thc.join(' / '));
    setText('hc_r', rhc.join(' / '));
    if (!hcUsed) return;
    const now = performance.now();
    if (hcInFlight || now < hcRetryAt) return;
    if (s !== hcSent || (s !== HC_CENTRED && now - hcSentAt > HC_HEARTBEAT_MS)) postHc(s);
  }, 100);
}

// ---------------------------------------------------------------------------
// Embedded: taking and giving back the hand controllers
// ---------------------------------------------------------------------------
function showArmed() {
  document.body.classList.toggle('armed', armed);
  const b = document.getElementById('arm');
  b.setAttribute('aria-pressed', String(armed));
  b.textContent = armed ? 'Release hand controls (Esc)' : 'Take hand controls';
  window.parent.view3dArmed?.(armed);
}

// Centre the sticks at once and give the letter keys back to the console
function release() {
  keys.clear();
  if (!armed) return;
  armed = false;
  showArmed();
  postHc(HC_CENTRED, true);
}

if (EMBED) {
  document.getElementById('arm').addEventListener('click', () => {
    if (armed) return release();
    armed = hcUsed = true;
    showArmed();
  });
  const truthBtn = document.getElementById('truth-btn');
  const showTruth = (on) => {
    document.body.classList.toggle('show-truth', on);
    truthBtn.setAttribute('aria-pressed', String(on));
  };
  truthBtn.addEventListener('click', () => showTruth(!document.body.classList.contains('show-truth')));
  showTruth(innerWidth >= 1000 && innerHeight >= 500);   // else it covers the ISS
  // the console calls this before it removes the view
  window.rpodEmbed = { release };
}

addEventListener('resize', () => {
  camera.aspect = innerWidth / innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(innerWidth, innerHeight);
});

setCam(camMode);
renderer.setAnimationLoop((now) => {
  replay?.tick(now);
  updateScene();
  plumes?.tick(now / 1000);
  updateCamera();
  if (hudDirty || now - hudAt > 500) {
    updateHud();
    hudDirty = false;
    hudAt = now;
  }
  if (frame++ % SHADOW_FRAMES === 0) renderer.shadowMap.needsUpdate = true;
  renderer.render(scene, camera);
});

// For calibration / tests
window.rpod = { THREE, renderer, scene, earth, camera, controls, dragon, iss, ring, setCam, setDebug, get truth() { return truth; } };
