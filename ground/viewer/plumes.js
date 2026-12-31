// SPDX-License-Identifier: Apache-2.0
// Draco exhaust in vacuum: a soft, short, widening glow, brightest at the
// nozzle and fading along the flow and toward its edges, with a slight
// flicker. Size and brightness follow the thruster's on-time level (0..1).
// Drawn brighter than the real thing, and short pulses more so, to be seen; it
// fades out over a moment, as a pulse can last a single frame of a fast replay.

import * as THREE from 'three';

const LENGTH = 2.0;                   // m at full level
const EXIT_R = 0.055, END_R = 0.45;   // m

const FADE_S = 0.12;                  // time constant of the fade, wall clock

export const level01 = (lvl) => Math.max(0, Math.min(1, lvl || 0));

// Brightness factor about 1 for thruster i at time s (seconds): two
// incommensurate sines, so no two thrusters or moments quite repeat.
export const flicker = (s, i) => 1 + 0.08 * Math.sin(s * 47 + i * 2.4) + 0.05 * Math.sin(s * 113 + i * 5.1);

// Brightness and length for a level: most firings are pulses of about a tenth of a cycle,
// which would hardly show if it were proportional.
export const plumeGlow = (l) => Math.pow(l, 0.6);

// Across and along scale factors for a level
export const plumeWidth = (l) => 0.6 + 0.4 * l;
export const plumeLength = (l) => 0.001 + LENGTH * plumeGlow(l);

const vertexShader = /* glsl */`
#include <common>
#include <logdepthbuf_pars_vertex>
varying float vAlong;
varying vec3 vNormalV, vViewV;
void main() {
  vAlong = -position.y;                               // 0 at the nozzle, 1 at the end
  vec4 mv = modelViewMatrix * vec4(position, 1.0);
  vNormalV = normalMatrix * normal;
  vViewV = -mv.xyz;
  gl_Position = projectionMatrix * mv;
  #include <logdepthbuf_vertex>
}`;

const fragmentShader = /* glsl */`
#include <logdepthbuf_pars_fragment>
uniform float uGlow;
varying float vAlong;
varying vec3 vNormalV, vViewV;
void main() {
  #include <logdepthbuf_fragment>
  float facing = abs(dot(normalize(vNormalV), normalize(vViewV)));
  float a = uGlow * pow(facing, 2.2) * exp(-2.6 * vAlong) * (1.0 - vAlong);
  gl_FragColor = vec4(mix(vec3(0.82, 0.86, 1.0), vec3(0.32, 0.46, 0.85), vAlong), a);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}`;

function glowTexture() {
  const n = 64, d = new Uint8Array(n * n * 4);
  for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) {
    const r = Math.hypot(x + 0.5 - n / 2, y + 0.5 - n / 2) / (n / 2);
    d.set([255, 255, 255, Math.round(255 * Math.max(0, Math.exp(-5 * r * r) - Math.exp(-5)))], 4 * (y * n + x));
  }
  const t = new THREE.DataTexture(d, n, n);
  t.magFilter = t.minFilter = THREE.LinearFilter;
  t.needsUpdate = true;
  return t;
}

// One plume per [position, force direction] in thrusters. Returns
// { objects, setPosition(i, p), setLevel(i, lvl), tick(seconds) }; a thruster
// that is off draws nothing once its last firing has faded.
export function buildPlumes(thrusters) {
  const geo = new THREE.CylinderGeometry(EXIT_R, END_R, 1, 20, 8, true);
  geo.translate(0, -0.5, 0);          // nozzle at the origin, flowing along -Y
  const map = glowTexture(), down = new THREE.Vector3(0, -1, 0);
  const plumes = thrusters.map(([pos, dir]) => {
    const group = new THREE.Group();
    const cone = new THREE.Mesh(geo, new THREE.ShaderMaterial({
      uniforms: { uGlow: { value: 0 } }, vertexShader, fragmentShader, transparent: true,
      depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.DoubleSide,
    }));
    // exhaust leaves opposite to the force on the vehicle
    cone.quaternion.setFromUnitVectors(down, new THREE.Vector3(...dir).normalize().negate());
    const glow = new THREE.Sprite(new THREE.SpriteMaterial({
      map, color: 0xcfdcff, opacity: 0, depthWrite: false, blending: THREE.AdditiveBlending,
    }));
    group.add(cone, glow);
    group.position.set(...pos);
    group.visible = false;
    return { group, cone, glow, level: 0, shown: 0 };
  });
  let last = null;

  function draw(p, l) {
    const width = plumeWidth(l);
    p.shown = l;
    p.group.visible = l > 0;
    p.cone.scale.set(width, plumeLength(l), width);
    p.glow.scale.setScalar(0.16 + 0.14 * l);
  }

  return {
    objects: plumes.map((p) => p.group),
    setPosition(i, p) { plumes[i].group.position.copy(p); },
    setLevel(i, lvl) {
      if (plumes[i]) plumes[i].level = level01(lvl);
    },
    tick(s) {
      const keep = last === null ? 0 : Math.exp(-Math.max(0, s - last) / FADE_S);
      last = s;
      for (let i = 0; i < plumes.length; i++) {
        const p = plumes[i];
        const faded = p.shown * keep, l = Math.max(p.level, faded > 0.01 ? faded : 0);
        if (l !== p.shown) draw(p, l);
        if (!l) continue;
        const k = plumeGlow(l) * flicker(s, i);
        p.cone.material.uniforms.uGlow.value = 0.95 * k;
        p.glow.material.opacity = 0.8 * k;
      }
    },
  };
}
