// SPDX-License-Identifier: Apache-2.0
// Checks the pure parts of the viewer's scenery: the Earth's noise tile and ground track (earth.js).
// Needs Node 20+; nothing to install.
//
//   node --test tests/viewer/scene.test.mjs

import assert from 'node:assert/strict';
import { register } from 'node:module';
import { describe, it } from 'node:test';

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

const { groundAngle, noiseTile } = await import(`${viewer}earth.js`);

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
