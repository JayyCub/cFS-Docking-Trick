// SPDX-License-Identifier: Apache-2.0
// Paints a surface's colour, relief and cut-outs into textures, in metres.
// No image files and no DOM, so the model also builds in Node (tests/viewer).
//
// Relief is painted as a height in metres and turned into a normal map; an
// opening is painted into the colour's alpha, which the material tests, so
// whatever is modelled behind the surface shows through.

import * as THREE from 'three';

export const clamp01 = (x) => (x < 0 ? 0 : x > 1 ? 1 : x);

export function dataTexture(data, w, h, { srgb = false, wrapS = THREE.ClampToEdgeWrapping, wrapT = THREE.ClampToEdgeWrapping } = {}) {
  const t = new THREE.DataTexture(data, w, h);
  t.colorSpace = srgb ? THREE.SRGBColorSpace : THREE.NoColorSpace;
  t.magFilter = THREE.LinearFilter;
  t.minFilter = THREE.LinearMipmapLinearFilter;
  t.generateMipmaps = true;
  t.anisotropy = 8;
  t.wrapS = wrapS;
  t.wrapT = wrapT;
  t.needsUpdate = true;
  return t;
}

export const hash = (a, b) => { const s = Math.sin(a * 127.1 + b * 311.7) * 43758.5453; return s - Math.floor(s); };

// Smooth noise in 0..1 that repeats every N samples
const N = 256;
const NOISE = (() => {
  const n = new Float32Array(N * N);
  let amp = 0.5, sum = 0;
  for (let cell = 64; cell >= 4; cell /= 2, amp /= 2) {
    const m = N / cell;
    sum += amp;
    for (let y = 0; y < N; y++) for (let x = 0; x < N; x++) {
      const cx = Math.floor(x / cell), cy = Math.floor(y / cell);
      let fx = x / cell - cx, fy = y / cell - cy;
      fx = fx * fx * (3 - 2 * fx); fy = fy * fy * (3 - 2 * fy);
      const v = (i, j) => hash((cx + i) % m + cell, (cy + j) % m);
      n[y * N + x] += amp * ((v(0, 0) * (1 - fx) + v(1, 0) * fx) * (1 - fy) + (v(0, 1) * (1 - fx) + v(1, 1) * fx) * fy);
    }
  }
  return n.map(v => v / sum);
})();
export function noise(x, y) {
  const x0 = Math.floor(x), y0 = Math.floor(y), fx = x - x0, fy = y - y0;
  const a = ((x0 % N) + N) % N, b = (a + 1) % N, c = (((y0 % N) + N) % N) * N, d = (c + N) % (N * N);
  return (NOISE[c + a] * (1 - fx) + NOISE[c + b] * fx) * (1 - fy) + (NOISE[d + a] * (1 - fx) + NOISE[d + b] * fx) * fy;
}

// Signed distances, metres, negative inside
export const sdRoundRect = (x, y, w, h, r) => {
  const qx = Math.abs(x) - w / 2 + r, qy = Math.abs(y) - h / 2 + r;
  return Math.hypot(Math.max(qx, 0), Math.max(qy, 0)) + Math.min(Math.max(qx, qy), 0) - r;
};
export const sdEllipse = (x, y, a, b) => {        // close enough near the edge
  const k = Math.hypot(x / a, y / b), g = Math.hypot(x / (a * a), y / (b * b));
  return g < 1e-9 ? -Math.min(a, b) : k * (k - 1) / g;
};
export const smoothMin = (a, b, k) => { const h = Math.max(k - Math.abs(a - b), 0) / k; return Math.min(a, b) - h * h * k / 4; };

export class Paint {
  /** w x h texels of base colour rgb; a texel is mx(row) metres across and my along. */
  constructor(w, h, mx, my, rgb) {
    Object.assign(this, { w, h, mx, my });
    this.rgba = new Uint8ClampedArray(w * h * 4);
    this.height = new Float32Array(w * h);
    for (let p = 0; p < w * h; p++) this.rgba.set([rgb[0], rgb[1], rgb[2], 255], 4 * p);
  }

  // fn(x, y, p) for texels within hw x hh metres of (col, row); columns wrap
  window(col, row, hw, hh, fn) {
    const mx = this.mx(Math.min(this.h - 1, Math.max(0, Math.round(row))));
    const nx = Math.min(Math.floor(this.w / 2) - 1, Math.ceil(hw / mx)), ny = Math.ceil(hh / this.my);
    const c0 = Math.round(col), r0 = Math.round(row);
    for (let r = Math.max(0, r0 - ny); r <= Math.min(this.h - 1, r0 + ny); r++) {
      for (let c = c0 - nx; c <= c0 + nx; c++) {
        fn((c - col) * mx, (r - row) * this.my, r * this.w + ((c % this.w) + this.w) % this.w);
      }
    }
  }

  tint(p, rgb, a) {
    for (let k = 0; k < 3; k++) this.rgba[4 * p + k] += (rgb[k] - this.rgba[4 * p + k]) * a;
  }

  // A joint of width wd where the distance d is 0: a groove, slightly dirty
  groove(p, d, wd, depth = 0.0015, rgb = [116, 112, 107], a = 0.65) {
    const k = clamp01(1.5 - Math.abs(d) / (wd / 2));
    if (k > 0) { this.height[p] -= depth * k; this.tint(p, rgb, a * k); }
  }

  // Cut where d < 0, with the edge blended over a texel
  cut(p, d) {
    this.rgba[4 * p + 3] = Math.min(this.rgba[4 * p + 3], 255 * clamp01(0.5 + d / this.my));
  }

  // A painted-over screw head: a low dome with dirt round its edge
  fastener(col, row, r = 0.010, rgb = [118, 114, 108], a = 0.6) {
    this.window(col, row, 2.2 * r, 2.2 * r, (x, y, p) => {
      const d = Math.hypot(x, y) / r;
      this.height[p] += 0.0022 * clamp01(1.4 - d);
      this.tint(p, rgb, a * clamp01(1 - Math.abs(d - 1.05) / 0.5));
    });
  }

  colorMap(opts) { return dataTexture(new Uint8Array(this.rgba.buffer), this.w, this.h, { srgb: true, ...opts }); }

  normalMap(opts) {
    const { w, h, height: H } = this, out = new Uint8Array(w * h * 4);
    for (let r = 0; r < h; r++) {
      const up = Math.min(h - 1, r + 1) * w, dn = Math.max(0, r - 1) * w, sx = 1 / (2 * this.mx(r)), sy = 1 / (2 * this.my);
      for (let c = 0; c < w; c++) {
        const l = c ? c - 1 : w - 1, rt = c < w - 1 ? c + 1 : 0;
        const nx = (H[r * w + l] - H[r * w + rt]) * sx, ny = (H[dn + c] - H[up + c]) * sy;
        const k = 127.5 / Math.sqrt(nx * nx + ny * ny + 1), i = 4 * (r * w + c);
        out[i] = 127.5 + nx * k; out[i + 1] = 127.5 + ny * k; out[i + 2] = 127.5 + k; out[i + 3] = 255;
      }
    }
    return dataTexture(out, w, h, opts);
  }
}
