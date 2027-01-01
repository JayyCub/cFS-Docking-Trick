// SPDX-License-Identifier: Apache-2.0
// The Earth as seen from the station. Land and sea colours come from NASA's Blue
// Marble (assets/earth.jpg, made by tools/earth_image.sh); finer detail, clouds,
// sun glint, the day/night terminator, night-side city lights and the blue limb
// are generated from a tiling noise made at start-up. Until the image has
// loaded, or without it, the land and sea are generated too.
//
// It is drawn as one screen-filling triangle whose fragment shader intersects
// each view ray with the sphere, so the horizon is exact and there is no
// tessellation or depth-range problem. World frame = ISS LVLH (+Z nadir).
//
// The surface is mapped by longitude and latitude. The visible cap reaches 20
// degrees from the ground track, so the poles are never in view. The sim's orbit
// and clock place the station over the right spot (ground_q, viewer_bridge.py).
// The clouds and city lights are scenery, not weather or geography.

import * as THREE from 'three';

export const CLOUD_HEIGHT = 9000;   // m
const START_ANGLE = 2.2;            // along-track angle at sim time 0, rad

// Along-track angle of the ground below at sim time t (orbit rate n, rad/s),
// kept within one turn so it stays precise as a 32 bit float.
export function groundAngle(n, t) {
  const turn = 2 * Math.PI;
  return ((START_ANGLE + n * t) % turn + turn) % turn;
}

// The LVLH-to-Earth-fixed rotation for a message without ground_q (an old
// recording): a made-up ISS-like orbit over an Earth that does not turn.
const INCLINATION = 51.64 * Math.PI / 180;
export function nominalGround(angle, out = new THREE.Quaternion()) {
  const c = Math.cos(angle), s = Math.sin(angle), ci = Math.cos(INCLINATION), si = Math.sin(INCLINATION);
  const ahead = new THREE.Vector3(-s, c * ci, c * si), down = new THREE.Vector3(-c, -s * ci, -s * si);
  return out.setFromRotationMatrix(new THREE.Matrix4().makeBasis(ahead, down.clone().cross(ahead), down));
}

// Decoded off the main thread; the upload to the GPU happens here, not in the
// middle of a later frame. Row 0 is the north edge (no flip).
export async function loadEarthImage(renderer, url = 'assets/earth.jpg') {
  const reply = await fetch(url);
  if (!reply.ok) throw new Error(`${url}: ${reply.status}`);
  let image = await createImageBitmap(await reply.blob());
  const most = renderer.capabilities.maxTextureSize;
  if (image.width > most) image = await createImageBitmap(image, { resizeWidth: most, resizeHeight: most / 2 });
  const map = new THREE.Texture(image);
  map.colorSpace = THREE.SRGBColorSpace;
  map.flipY = false;
  map.wrapS = THREE.RepeatWrapping;
  map.anisotropy = Math.min(8, renderer.capabilities.getMaxAnisotropy());     // the horizon is seen edge-on
  map.needsUpdate = true;
  renderer.initTexture(map);
  return map;
}

// size x size RGBA bytes: four independent fractal noise fields that tile in
// both directions, each spread about 128. Deterministic.
export function noiseTile(size) {
  let seed = 0x2f6e2b1;
  const random = () => {            // mulberry32
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  const out = new Uint8Array(size * size * 4), field = new Float32Array(size * size);
  for (let ch = 0; ch < 4; ch++) {
    field.fill(0);
    let amp = 1;
    // octaves of value noise, from 8 lattice cells across the tile
    for (let cells = 8; cells <= size / 2; cells *= 2, amp *= 0.58) {
      const lat = Float32Array.from({ length: cells * cells }, random);
      for (let y = 0; y < size; y++) {
        const gy = y * cells / size, y0 = Math.floor(gy), fy = gy - y0, sy = fy * fy * (3 - 2 * fy);
        const r0 = y0 * cells, r1 = ((y0 + 1) % cells) * cells;
        for (let x = 0; x < size; x++) {
          const gx = x * cells / size, x0 = Math.floor(gx), fx = gx - x0, sx = fx * fx * (3 - 2 * fx);
          const x1 = (x0 + 1) % cells;
          const a = lat[r0 + x0] + (lat[r0 + x1] - lat[r0 + x0]) * sx;
          const b = lat[r1 + x0] + (lat[r1 + x1] - lat[r1 + x0]) * sx;
          field[y * size + x] += amp * (a + (b - a) * sy);
        }
      }
    }
    let sum = 0, sq = 0;
    for (const v of field) { sum += v; sq += v * v; }
    const mean = sum / field.length, dev = Math.sqrt(sq / field.length - mean * mean);
    for (let p = 0; p < field.length; p++) {
      out[4 * p + ch] = Math.max(0, Math.min(255, Math.round(128 + (field[p] - mean) / dev * 52)));
    }
  }
  return out;
}

const vertexShader = /* glsl */`
varying vec3 vRay;
void main() {
  gl_Position = vec4(position.xy, 1.0, 1.0);          // on the far plane: the vehicles hide it
  // view-space ray, straight from the projection's terms (inverting the matrix
  // loses all precision with this camera's near and far planes)
  vec3 v = vec3((position.x + projectionMatrix[2][0]) / projectionMatrix[0][0],
                (position.y + projectionMatrix[2][1]) / projectionMatrix[1][1], -1.0);
  vRay = transpose(mat3(viewMatrix)) * v;
}`;

const fragmentShader = /* glsl */`
uniform sampler2D uNoise, uMap;
uniform bool uHasMap;
uniform float uRadius, uAlt, uLon;
uniform mat3 uGround;       // LVLH to Earth-fixed axes turned to the station's longitude
uniform vec3 uSun;
varying vec3 vRay;

const float TURN = 6.28318531;

// (longitude, latitude) as fractions of a turn. Longitude is measured from the
// station's, so it has no jump in view, which would show as a seam.
vec2 mapOf(vec3 n) {
  vec3 e = uGround * n;
  return vec2((atan(e.y, e.x) + uLon) / TURN, asin(clamp(e.z, -1.0, 1.0)) / TURN);
}

void main() {
  vec3 d = normalize(vRay);
  float height = uAlt - cameraPosition.z;             // the camera is metres from the origin
  vec3 oc = vec3(cameraPosition.xy, -(uRadius + height));
  float b = dot(oc, d);
  float disc = b * b - height * (2.0 * uRadius + height) - dot(cameraPosition.xy, cameraPosition.xy);
  vec3 color;
  float alpha = 1.0;

  if (b < 0.0 && disc > 0.0) {
    float t = -b - sqrt(disc);
    vec3 n = normalize(oc + d * t);
    vec2 m = mapOf(n);

    // Land and ocean: continents, broken up by two finer scales for coasts.
    // Whole multiples of u keep the map seamless round the globe.
    vec4 big = texture2D(uNoise, m * 2.0);
    vec4 mid = texture2D(uNoise, m * 11.0 + 0.37);
    vec4 fine = texture2D(uNoise, m * 67.0 + big.ba * 0.4);
    vec4 grain = texture2D(uNoise, m * 331.0 + mid.rg);
    float h = big.r + (mid.r - 0.5) * 0.42 + (fine.r - 0.5) * 0.16 + (grain.r - 0.5) * 0.04;
    float land = smoothstep(0.565, 0.580, h);
    float shelf = smoothstep(0.515, 0.575, h);
    vec3 sea = mix(vec3(0.006, 0.030, 0.095), vec3(0.010, 0.066, 0.128), shelf * shelf * shelf);
    sea *= 0.9 + 0.2 * mid.a;
    float dry = smoothstep(0.42, 0.74, big.g + (mid.g - 0.5) * 0.6 + (fine.a - 0.5) * 0.3);
    vec3 ground = mix(vec3(0.028, 0.062, 0.018), vec3(0.290, 0.185, 0.082), dry);
    ground = mix(ground, vec3(0.095, 0.068, 0.040), smoothstep(0.52, 0.75, mid.b));      // uplands
    float ridge = 1.0 - min(abs(fine.g - 0.5) * 4.0, 1.0);                          // ranges and valleys
    ground *= (0.75 + 0.5 * fine.b) * (0.6 + 0.8 * grain.g) * (1.0 - 0.35 * ridge);
    ground = mix(ground, vec3(0.55, 0.57, 0.6), smoothstep(0.80, 0.90, h + (fine.b - 0.5) * 0.2));
    vec3 albedo = mix(sea, ground, land);
    if (uHasMap) {
      // The map is in geodetic latitude, up to 0.2 degrees from geocentric
      float lat = m.y * TURN;
      lat += 0.003358 * sin(2.0 * lat);
      vec3 photo = texture2D(uMap, vec2(m.x + 0.5, 0.5 - 2.0 * lat / TURN)).rgb;
      // Water is where blue leads red by a wide ratio
      land = 1.0 - smoothstep(1.7, 2.6, (photo.b + 0.002) / (photo.r + 0.002));
      // A map texel is about 5 km, so the noise supplies what is finer
      float detail = (0.80 + 0.4 * fine.b) * (0.70 + 0.6 * grain.g) * (1.0 - 0.15 * ridge);
      // The map paints the sea floor; from orbit only the shallows show
      vec3 water = mix(vec3(0.006, 0.030, 0.095) * (0.9 + 0.2 * mid.a), photo, smoothstep(0.08, 0.30, photo.g));
      albedo = mix(water, photo * detail * 0.8, land);
      h = 0.6;                                        // towns anywhere on land
    }

    // The cloud deck stands above the surface, so it shifts against it
    float cr = uRadius + ${CLOUD_HEIGHT.toFixed(1)};
    float tc = -b - sqrt(max(disc + (cr - uRadius) * (cr + uRadius), 0.0));
    vec2 c = mapOf(normalize(oc + d * tc)) * vec2(1.0, 1.3);          // drawn out along the track
    vec4 warp = texture2D(uNoise, c * vec2(5.0, 3.0) + 0.21);
    vec2 cw = c + (warp.rg - 0.5) * 0.032;
    float weather = texture2D(uNoise, cw * vec2(3.0, 2.0) + 0.63).b;
    float body = texture2D(uNoise, cw * vec2(13.0, 9.0)).a;
    vec4 wisp = texture2D(uNoise, cw * vec2(71.0, 41.0) + (warp.ba - 0.5) * 0.5);
    vec4 puff = texture2D(uNoise, cw * vec2(293.0, 227.0));
    float cloud = smoothstep(0.55, 0.97, weather * 0.55 + body * 0.45 + (wisp.r - 0.5) * 0.40 + (puff.b - 0.5) * 0.16);
    cloud *= 0.78 + 0.22 * wisp.g;

    float sunUp = dot(n, uSun);
    float day = smoothstep(-0.07, 0.12, sunUp);
    vec3 sunlight = mix(vec3(1.0, 0.42, 0.17), vec3(1.0, 0.96, 0.92), smoothstep(-0.02, 0.30, sunUp)) * day;
    float lit = 0.12 + 0.88 * max(sunUp, 0.0);
    color = albedo * sunlight * lit * 2.3;

    // Sun glint on open water, roughened by the waves
    float g = max(dot(reflect(d, n), uSun), 0.0);
    color += sunlight * (pow(g, 420.0) * 1.8 + pow(g, 45.0) * 0.16 * (0.5 + fine.a)) * (1.0 - land) * (1.0 - cloud);
    color = mix(color, vec3(0.82, 0.85, 0.90) * sunlight * lit * 1.35, cloud * 0.93);

    // Night: a little skylight on the clouds, and city lights near the coasts
    float night = 1.0 - smoothstep(-0.12, 0.02, sunUp);
    color += night * (vec3(0.0022, 0.0038, 0.0085) + albedo * 0.018 + cloud * vec3(0.0050, 0.0068, 0.0115));
    float town = smoothstep(0.56, 0.80, fine.b) * smoothstep(0.70, 0.92, grain.a) * land
      * (1.0 - 0.8 * smoothstep(0.62, 0.72, h));
    color += night * town * (1.0 - cloud) * vec3(0.90, 0.52, 0.17);

    // Air between: bluer and brighter the longer the slant path
    float mu = max(dot(n, -d), 0.0);
    float haze = 1.0 - exp(-0.045 / (mu + 0.035));
    color = mix(color, vec3(0.16, 0.36, 0.78) * smoothstep(-0.12, 0.35, sunUp), haze);
  } else {
    // Above the horizon: the atmosphere edge-on, by the ray's lowest height
    if (b >= 0.0) discard;
    float miss = length(cross(oc, d)) - uRadius;
    if (miss > 110000.0) discard;
    vec3 n = normalize(oc - d * b);                   // up from the closest point
    float sunUp = dot(n, uSun);
    float dense = exp(-max(miss, 0.0) / 17000.0) * (1.0 - smoothstep(70000.0, 110000.0, miss));
    vec3 tint = mix(vec3(0.015, 0.075, 0.42), vec3(0.16, 0.36, 0.78), exp(-max(miss, 0.0) / 13000.0));
    float dusk = (1.0 - smoothstep(0.0, 0.3, abs(sunUp))) * exp(-max(miss, 0.0) / 9000.0);
    tint = mix(tint, vec3(0.75, 0.24, 0.05), dusk);
    float glow = smoothstep(-0.18, 0.30, sunUp);
    color = tint * dense * glow + vec3(0.0015, 0.0060, 0.0090) * dense;    // airglow at night
    alpha = dense * (0.25 + 0.75 * glow);
  }
  gl_FragColor = vec4(color, 1.0);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
  gl_FragColor.a = alpha;
}`;

// { mesh, set(alt, sunUnitVector, ground_q, n, t), setImage(texture) }. n and t
// matter only without ground_q. The mesh is opaque-list geometry
// drawn after the vehicles (renderOrder 1), so hidden pixels cost nothing;
// anything behind the Earth (the stars) must be drawn first without writing
// depth.
export function buildEarth(radius) {
  const ground = new THREE.Quaternion(), axes = new THREE.Matrix4(), up = new THREE.Vector3();
  const noise = new THREE.DataTexture(noiseTile(256), 256, 256);
  noise.wrapS = noise.wrapT = THREE.RepeatWrapping;
  noise.magFilter = THREE.LinearFilter;
  noise.minFilter = THREE.LinearMipmapLinearFilter;
  noise.generateMipmaps = true;
  noise.anisotropy = 4;
  noise.needsUpdate = true;

  const uniforms = {
    uNoise: { value: noise }, uRadius: { value: radius }, uAlt: { value: 418000 },
    uMap: { value: null }, uHasMap: { value: false }, uLon: { value: 0 }, uGround: { value: new THREE.Matrix3() }, uSun: { value: new THREE.Vector3(-0.3, -0.45, -0.84).normalize() },
  };
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute([-1, -1, 0, 3, -1, 0, -1, 3, 0], 3));
  const mesh = new THREE.Mesh(geometry, new THREE.ShaderMaterial({
    uniforms, vertexShader, fragmentShader, depthWrite: false,
    // colour is already premultiplied; alpha is how much of the sky it hides
    blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneMinusSrcAlphaFactor,
  }));
  mesh.name = 'earth';
  mesh.frustumCulled = false;
  mesh.renderOrder = 1;

  const place = (q) => {
    const lon = up.set(0, 0, -1).applyQuaternion(q);
    uniforms.uLon.value = Math.atan2(lon.y, lon.x);
    axes.makeRotationZ(-uniforms.uLon.value).multiply(new THREE.Matrix4().makeRotationFromQuaternion(q));
    uniforms.uGround.value.setFromMatrix4(axes);
  };
  place(nominalGround(groundAngle(0, 0), ground));

  return {
    mesh,
    setImage(map) {
      uniforms.uMap.value = map;
      uniforms.uHasMap.value = !!map;
    },
    set(alt, sun, groundQ, n, t) {
      uniforms.uAlt.value = alt;
      if (sun) uniforms.uSun.value.copy(sun);
      if (groundQ && !groundQ.includes(null)) place(ground.fromArray(groundQ));
      else if (Number.isFinite(n) && Number.isFinite(t)) place(nominalGround(groundAngle(n, t), ground));
    },
  };
}
